#!/usr/bin/env python3
"""Read-only scan of all CAN diagnostic modules (UDS 0x19 / KWP 0x18 Read DTC).

Finds modules beyond the engine ECU (BCM, keyless, ABS, airbag, meter ...)
and prints their B/C/U/P trouble codes.  Sends ONLY read requests.
    python scan_modules.py --port COM4
"""
import argparse
import json
import re
import sys
import time

from obd_server import ELM327, decode_dtc, describe_dtc

STATUS_BITS = ["testFailed", "failedThisCycle", "pending", "confirmed", "notCompletedSinceClear",
               "failedSinceClear", "notCompletedThisCycle", "warningLamp"]


def frames(lines):
    """11-bit CAN lines (headers on, spaces on) -> {rx_id: assembled ISO-TP payload}"""
    raw = {}
    for l in lines:
        t = l.upper().split()
        if len(t) < 2 or len(t[0]) != 3 or not all(re.fullmatch(r"[0-9A-F]+", x) for x in t):
            continue
        raw.setdefault(t[0], []).append([int(x, 16) for x in t[1:]])
    out = {}
    for rx, fs in raw.items():
        msgs, cur, need = [], None, 0
        for f in fs:
            k = f[0] >> 4
            if k == 0:
                msgs.append(f[1:1 + (f[0] & 15)])
            elif k == 1:
                need, cur = ((f[0] & 15) << 8) | f[1], f[2:]
            elif k == 2 and cur is not None:
                cur += f[1:]
                if len(cur) >= need:
                    msgs.append(cur[:need]); cur = None
        if cur:
            msgs.append(cur)
        out[rx] = msgs
    return out


def parse_uds_dtcs(m):
    """59 02 <mask> [DTC_hi DTC_mid DTC_lo status]..."""
    res = []
    body = m[3:]
    for i in range(0, len(body) - 3, 4):
        a, b, c, st = body[i:i + 4]
        if a == b == c == 0:
            continue
        code = decode_dtc(a, b) + (f"-{c:02X}" if c else "")
        d = describe_dtc(decode_dtc(a, b))
        d.update(code=code, status_byte=f"0x{st:02X}",
                 flags=[n for j, n in enumerate(STATUS_BITS) if st & (1 << j)])
        res.append(d)
    return res


def parse_kwp_dtcs(m):
    """58 <n> [hi lo status]..."""
    res = []
    body = m[2:]
    for i in range(0, len(body) - 2, 3):
        a, b, st = body[i:i + 3]
        if a == b == 0:
            continue
        d = describe_dtc(decode_dtc(a, b))
        d.update(status_byte=f"0x{st:02X}")
        res.append(d)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--json", help="write results to this file")
    a = ap.parse_args()
    e = ELM327(a.port)
    for c in ("ATZ", "ATE0", "ATL0", "ATS1", "ATH1", "ATSP6", "ATCAF1", "ATCF700", "ATCM700", "ATST19", "ATAT0"):
        e.cmd(c, 6)
    print("Adapter:", " ".join(e.cmd("ATI")), "| Aki:", " ".join(e.cmd("ATRV")), flush=True)

    found = {}

    def ask(tx, req, wait=3):
        for _ in range(3):
            try:
                e.cmd(f"ATSH{tx:03X}", 2)
                return frames(e.cmd(req, wait))
            except TimeoutError:
                e.recover()
                time.sleep(0.3)
        return {}

    # 1) functional broadcast first
    for req in ("1902FF", "190209"):
        for rx, msgs in ask(0x7DF, req).items():
            found.setdefault(rx, {"tx": None, "msgs": []})["msgs"] += msgs
    # 2) physical scan of every 11-bit diagnostic ID
    print("Memindai ID 0x700-0x7F7 ...", flush=True)
    for tx in range(0x700, 0x7F8):
        if tx in (0x7DF,):
            continue
        res = ask(tx, "3E00", 1.5)  # tester present: UDS + KWP both answer
        if res:
            for req in ("1902FF", "1800FF00", "13"):
                more = ask(tx, req, 3)
                for rx, msgs in more.items():
                    res.setdefault(rx, []).extend(msgs)
        for rx, msgs in res.items():
            if rx == f"{tx:03X}":
                continue
            ent = found.setdefault(rx, {"tx": None, "msgs": []})
            ent["msgs"] += msgs
            if ent["tx"] is None and int(rx, 16) - tx in (8, 0x10, 0x20, 0x40, 0x60, 0x80):
                ent["tx"] = f"{tx:03X}"
            print(f"  respons dari {rx} (request {tx:03X}): {msgs}", flush=True)

    report = []
    for rx, ent in sorted(found.items()):
        mod = {"rx": rx, "tx": ent["tx"], "dtcs": [], "notes": []}
        for m in ent["msgs"]:
            if not m:
                continue
            if m[0] == 0x59 and len(m) >= 3:
                mod["protocol"] = "UDS"
                for d in parse_uds_dtcs(m):
                    if d["code"] not in [x["code"] for x in mod["dtcs"]]:
                        mod["dtcs"].append(d)
            elif m[0] == 0x58:
                mod["protocol"] = "KWP2000"
                mod["dtcs"] += parse_kwp_dtcs(m)
            elif m[0] == 0x53:
                mod["protocol"] = mod.get("protocol", "KWP/OBD 0x13")
                body = m[1:]
                for i in range(0, len(body) - 1, 2):
                    if body[i] or body[i + 1]:
                        d = describe_dtc(decode_dtc(body[i], body[i + 1])); d["status_byte"] = "-"
                        mod["dtcs"].append(d)
            elif m[0] in (0x7E, 0x50):
                mod["alive"] = True
            elif m[0] == 0x7F and len(m) >= 3:
                mod["notes"].append(f"negative response 0x{m[2]:02X} untuk service 0x{m[1]:02X}")
            else:
                mod["notes"].append("data: " + " ".join(f"{x:02X}" for x in m))
        # KWP fallback when UDS was refused
        if ent["tx"] and not mod.get("protocol"):
            for rx2, msgs in ask(int(ent["tx"], 16), "1800FF00", 2).items():
                for m in msgs:
                    if m and m[0] == 0x58:
                        mod["protocol"] = "KWP2000"
                        mod["dtcs"] += parse_kwp_dtcs(m)
        report.append(mod)

    print("\n===== HASIL =====")
    if not report:
        print("Tidak ada modul selain yang merespons OBD standar.")
    for mod in report:
        print(f"\nModul RX {mod['rx']} (TX {mod['tx']}) {mod.get('protocol', '')}")
        for d in mod["dtcs"]:
            print(f"   {d['code']:10} {d['status_byte']}  {d['description']}  {d.get('flags', '')}")
        if not mod["dtcs"]:
            print("   (tidak ada DTC)")
        for n in mod["notes"]:
            print("   note:", n)
    if a.json:
        json.dump(report, open(a.json, "w", encoding="utf-8"), indent=1, ensure_ascii=False)
    e.close()


if __name__ == "__main__":
    sys.exit(main())
