#!/usr/bin/env python3
"""OBD-II (ELM327 over Bluetooth serial) bridge + live web dashboard.

    python obd_server.py              # auto-detect adapter COM port
    python obd_server.py --port COM4  # explicit port
    python obd_server.py --demo       # simulated car (no adapter needed)

Then open http://localhost:8765
"""
import argparse
import json
import math
import os
import queue
import random
import re
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from dtc_codes import describe_dtc

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # demo mode still works
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))
CFG_PATH = os.path.join(HERE, "config.json")
TRIP_PATH = os.path.join(HERE, "trip.json")

# Vehicle / fuel model settings (editable from the dashboard, saved to config.json)
DEFAULT_CFG = {
    "vehicle": "Nissan X-Trail T32 2015",
    "displacement_l": 2.5,      # QR25DE 2.5 L (2.0 L = MR20DD)
    "fuel_price": 12500,        # Rp per liter
    "fuel_density": 745,        # g/L bensin
    "afr": 14.7,                # stoichiometric air/fuel ratio
    "ve": 0.85,                 # volumetric efficiency used for load-based estimate
    "calibration": 1.0,         # multiply fuel estimate (tune with full-to-full fill-ups)
    "tank_l": 60,
    "redline": 6500,
}
CFG_KEYS_NUM = ("displacement_l", "fuel_price", "fuel_density", "afr", "ve", "calibration", "tank_l", "redline")


def load_json(path, default):
    out = dict(default)
    try:
        with open(path, encoding="utf-8") as f:
            out.update(json.load(f))
    except (OSError, ValueError):
        pass
    return out


def save_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1, ensure_ascii=False)
    os.replace(tmp, path)


def new_trip():
    return {"start": time.time(), "km": 0.0, "fuel_l": 0.0, "drive_s": 0.0, "idle_s": 0.0,
            "max_speed": 0.0, "max_rpm": 0.0}


# virtual (computed) channels: key -> spec
VIRTUAL = {
    "VBAT": dict(label="Tegangan aki (adapter)", unit="V", min=10, max=16, group="electrical"),
    "FUEL_LH": dict(label="Konsumsi BBM sesaat", unit="L/h", min=0, max=25, group="trip"),
    "KML": dict(label="Efisiensi sesaat", unit="km/L", min=0, max=40, group="trip"),
    "KML_AVG": dict(label="Rata-rata trip", unit="km/L", min=0, max=30, group="trip"),
    "L100_AVG": dict(label="Rata-rata trip", unit="L/100km", min=0, max=30, group="trip"),
    "TRIP_KM": dict(label="Jarak trip", unit="km", min=0, max=None, group="trip"),
    "TRIP_L": dict(label="BBM terpakai trip", unit="L", min=0, max=None, group="trip"),
    "TRIP_COST": dict(label="Biaya BBM trip", unit="Rp", min=0, max=None, group="trip"),
    "AVG_SPD": dict(label="Kecepatan rata-rata trip", unit="km/h", min=0, max=200, group="trip"),
}

PROTOCOLS = {
    "1": "SAE J1850 PWM (41.6 kbaud)", "2": "SAE J1850 VPW (10.4 kbaud)",
    "3": "ISO 9141-2 (5 baud init)", "4": "ISO 14230-4 KWP (5 baud init)",
    "5": "ISO 14230-4 KWP (fast init)", "6": "ISO 15765-4 CAN (11 bit ID, 500 kbaud)",
    "7": "ISO 15765-4 CAN (29 bit ID, 500 kbaud)", "8": "ISO 15765-4 CAN (11 bit ID, 250 kbaud)",
    "9": "ISO 15765-4 CAN (29 bit ID, 250 kbaud)", "A": "SAE J1939 CAN (29 bit ID, 250 kbaud)",
    "B": "USER1 CAN", "C": "USER2 CAN",
}

OBD_STANDARDS = {
    1: "OBD-II (CARB)", 2: "OBD (EPA)", 3: "OBD + OBD-II", 4: "OBD-I", 5: "Tidak sesuai standar OBD",
    6: "EOBD (Eropa)", 7: "EOBD + OBD-II", 8: "EOBD + OBD", 9: "EOBD, OBD + OBD-II", 10: "JOBD (Jepang)",
    11: "JOBD + OBD-II", 12: "JOBD + EOBD", 13: "JOBD, EOBD + OBD-II", 17: "EMD", 18: "EMD+",
    19: "HD OBD-C", 20: "HD OBD", 21: "WWH OBD", 23: "HD EOBD-I", 24: "HD EOBD-I N",
    25: "HD EOBD-II", 26: "HD EOBD-II N", 28: "OBDBr-1", 29: "OBDBr-2", 30: "KOBD (Korea)",
    31: "IOBD I (India)", 32: "IOBD II (India)", 33: "HD EOBD-IV",
}
FUEL_TYPES = [
    "N/A", "Bensin", "Methanol", "Ethanol", "Diesel", "LPG", "CNG", "Propane", "Listrik",
    "Bifuel bensin", "Bifuel methanol", "Bifuel ethanol", "Bifuel LPG", "Bifuel CNG",
    "Bifuel propane", "Bifuel listrik", "Bifuel listrik+bakar", "Hybrid bensin", "Hybrid ethanol",
    "Hybrid diesel", "Hybrid listrik", "Hybrid listrik+bakar", "Hybrid regeneratif", "Bifuel diesel",
]
FUEL_SYSTEM = {1: "Open loop (mesin belum panas)", 2: "Closed loop (normal)",
               4: "Open loop (beban / deselerasi)", 8: "Open loop (kegagalan sistem)",
               16: "Closed loop (ada fault feedback)"}


def u16(d):
    return d[0] * 256 + d[1]


def pct(d):
    return d[0] * 100 / 255


def trim(d):
    return (d[0] - 128) * 100 / 128


# pid: (label, unit, nbytes, decoder, min, max, group)
PIDS = {}


def P(pid, label, unit, n, fn, lo=None, hi=None, group="engine", text=False):
    PIDS[pid] = dict(label=label, unit=unit, n=n, fn=fn, min=lo, max=hi, group=group, text=text)


P(0x03, "Status sistem bahan bakar", "", 2, lambda d: FUEL_SYSTEM.get(d[0], f"0x{d[0]:02X}"), group="info", text=True)
P(0x04, "Beban mesin (calculated load)", "%", 1, pct, 0, 100)
P(0x05, "Suhu coolant", "°C", 1, lambda d: d[0] - 40, -40, 215, "temp")
P(0x06, "Short term fuel trim B1", "%", 1, trim, -100, 99, "fuel")
P(0x07, "Long term fuel trim B1", "%", 1, trim, -100, 99, "fuel")
P(0x08, "Short term fuel trim B2", "%", 1, trim, -100, 99, "fuel")
P(0x09, "Long term fuel trim B2", "%", 1, trim, -100, 99, "fuel")
P(0x0A, "Tekanan bahan bakar", "kPa", 1, lambda d: d[0] * 3, 0, 765, "fuel")
P(0x0B, "Tekanan intake manifold (MAP)", "kPa", 1, lambda d: d[0], 0, 255, "air")
P(0x0C, "Putaran mesin", "rpm", 2, lambda d: u16(d) / 4, 0, 16383)
P(0x0D, "Kecepatan", "km/h", 1, lambda d: d[0], 0, 255)
P(0x0E, "Timing advance", "°", 1, lambda d: d[0] / 2 - 64, -64, 64)
P(0x0F, "Suhu udara intake", "°C", 1, lambda d: d[0] - 40, -40, 215, "temp")
P(0x10, "Aliran udara (MAF)", "g/s", 2, lambda d: u16(d) / 100, 0, 655, "air")
P(0x11, "Posisi throttle", "%", 1, pct, 0, 100, "throttle")
P(0x12, "Status secondary air", "", 1, lambda d: {1: "Upstream", 2: "Downstream", 4: "Atmosfer/off", 8: "Pump on (diag)"}.get(d[0], f"0x{d[0]:02X}"), group="info", text=True)
P(0x13, "Sensor O2 terpasang", "", 1, lambda d: ", ".join(f"B{1 + i // 4}S{1 + i % 4}" for i in range(8) if d[0] & (1 << i)) or "-", group="info", text=True)
for _i in range(8):
    P(0x14 + _i, f"Tegangan O2 B{1 + _i // 4}S{1 + _i % 4}", "V", 2, lambda d: d[0] / 200, 0, 1.275, "emission")
P(0x1C, "Standar OBD", "", 1, lambda d: OBD_STANDARDS.get(d[0], f"Kode {d[0]}"), group="info", text=True)
P(0x1F, "Waktu sejak mesin hidup", "s", 2, u16, 0, 65535, "time")
P(0x21, "Jarak tempuh dengan MIL menyala", "km", 2, u16, 0, 65535, "distance")
P(0x22, "Tekanan fuel rail (relatif)", "kPa", 2, lambda d: u16(d) * 0.079, 0, 5177, "fuel")
P(0x23, "Tekanan fuel rail (gauge)", "kPa", 2, lambda d: u16(d) * 10, 0, 655350, "fuel")
for _i in range(8):
    P(0x24 + _i, f"Lambda O2 S{_i + 1} (wide band)", "λ", 4, lambda d: u16(d) * 2 / 65536, 0, 2, "emission")
P(0x2C, "EGR yang diperintahkan", "%", 1, pct, 0, 100, "emission")
P(0x2D, "EGR error", "%", 1, trim, -100, 99, "emission")
P(0x2E, "Evap purge yang diperintahkan", "%", 1, pct, 0, 100, "emission")
P(0x2F, "Level bahan bakar", "%", 1, pct, 0, 100, "fuel")
P(0x30, "Warm-up sejak DTC dihapus", "x", 1, lambda d: d[0], 0, 255, "distance")
P(0x31, "Jarak sejak DTC dihapus", "km", 2, u16, 0, 65535, "distance")
P(0x33, "Tekanan barometrik", "kPa", 1, lambda d: d[0], 0, 255, "air")
for _i in range(8):
    P(0x34 + _i, f"Lambda O2 S{_i + 1} (arus)", "λ", 4, lambda d: u16(d) * 2 / 65536, 0, 2, "emission")
P(0x3C, "Suhu katalis B1S1", "°C", 2, lambda d: u16(d) / 10 - 40, -40, 6513, "temp")
P(0x3D, "Suhu katalis B2S1", "°C", 2, lambda d: u16(d) / 10 - 40, -40, 6513, "temp")
P(0x3E, "Suhu katalis B1S2", "°C", 2, lambda d: u16(d) / 10 - 40, -40, 6513, "temp")
P(0x3F, "Suhu katalis B2S2", "°C", 2, lambda d: u16(d) / 10 - 40, -40, 6513, "temp")
P(0x42, "Tegangan modul kontrol (ECU)", "V", 2, lambda d: u16(d) / 1000, 0, 65.5, "electrical")
P(0x43, "Beban absolut", "%", 2, lambda d: u16(d) * 100 / 255, 0, 25700)
P(0x44, "Rasio AFR yang diperintahkan", "λ", 2, lambda d: u16(d) * 2 / 65536, 0, 2, "fuel")
P(0x45, "Posisi throttle relatif", "%", 1, pct, 0, 100, "throttle")
P(0x46, "Suhu udara luar", "°C", 1, lambda d: d[0] - 40, -40, 215, "temp")
P(0x47, "Posisi throttle B (absolut)", "%", 1, pct, 0, 100, "throttle")
P(0x48, "Posisi throttle C (absolut)", "%", 1, pct, 0, 100, "throttle")
P(0x49, "Posisi pedal gas D", "%", 1, pct, 0, 100, "throttle")
P(0x4A, "Posisi pedal gas E", "%", 1, pct, 0, 100, "throttle")
P(0x4B, "Posisi pedal gas F", "%", 1, pct, 0, 100, "throttle")
P(0x4C, "Throttle actuator diperintahkan", "%", 1, pct, 0, 100, "throttle")
P(0x4D, "Waktu dengan MIL menyala", "min", 2, u16, 0, 65535, "time")
P(0x4E, "Waktu sejak DTC dihapus", "min", 2, u16, 0, 65535, "time")
P(0x51, "Jenis bahan bakar", "", 1, lambda d: FUEL_TYPES[d[0]] if d[0] < len(FUEL_TYPES) else f"Kode {d[0]}", group="info", text=True)
P(0x52, "Persentase ethanol", "%", 1, pct, 0, 100, "fuel")
P(0x59, "Tekanan fuel rail (absolut)", "kPa", 2, lambda d: u16(d) * 10, 0, 655350, "fuel")
P(0x5A, "Posisi pedal gas relatif", "%", 1, pct, 0, 100, "throttle")
P(0x5B, "Sisa baterai hybrid", "%", 1, pct, 0, 100, "electrical")
P(0x5C, "Suhu oli mesin", "°C", 1, lambda d: d[0] - 40, -40, 210, "temp")
P(0x5D, "Timing injeksi", "°", 2, lambda d: u16(d) / 128 - 210, -210, 302, "fuel")
P(0x5E, "Konsumsi bahan bakar", "L/h", 2, lambda d: u16(d) / 20, 0, 3277, "fuel")
P(0x61, "Torsi yang diminta pengemudi", "%", 1, lambda d: d[0] - 125, -125, 130)
P(0x62, "Torsi aktual mesin", "%", 1, lambda d: d[0] - 125, -125, 130)
P(0x63, "Torsi referensi mesin", "Nm", 2, u16, 0, 65535)
P(0xA6, "Odometer", "km", 4, lambda d: int.from_bytes(bytes(d[:4]), "big") / 10, 0, 429496729, "distance")

# byte length of every mode-01 PID we may see in a (multi-PID) response
PID_LEN = {p: s["n"] for p, s in PIDS.items()}
PID_LEN.update({0x00: 4, 0x20: 4, 0x40: 4, 0x60: 4, 0x80: 4, 0xA0: 4, 0xC0: 4, 0x01: 4, 0x41: 4, 0x02: 2})

FAST = [0x0C, 0x0D, 0x11, 0x04, 0x45, 0x47, 0x49, 0x4A, 0x4C, 0x5A, 0x10, 0x0B, 0x0E, 0x5E, 0x43, 0x61, 0x62, 0x44, 0x06, 0x07]

SPARK_MONITORS = ["Catalyst", "Heated catalyst", "Evaporative system", "Secondary air system",
                  "A/C refrigerant", "Oxygen sensor", "Oxygen sensor heater", "EGR / VVT system"]
DIESEL_MONITORS = ["NMHC catalyst", "NOx / SCR monitor", None, "Boost pressure", None,
                   "Exhaust gas sensor", "PM filter", "EGR / VVT system"]
COMMON_MONITORS = ["Misfire", "Fuel system", "Components"]

ERR_PREFIXES = ("NO DATA", "ERROR", "UNABLE", "STOPPED", "BUS INIT", "CAN ERROR", "BUFFER FULL",
                "?", "BUS BUSY", "FB ERROR", "DATA ERROR", "LV RESET", "ACT ALERT", "SEARCHING", "OK")


def ecu_name(ecu):
    names = {"7E8": "Engine (ECM)", "7E9": "Transmisi (TCM)", "7EA": "ECU #3", "7EB": "ECU #4",
             "10": "Engine (ECM)", "18": "Transmisi (TCM)"}
    if ecu in names:
        return names[ecu]
    if len(ecu) == 8:  # 29-bit 18DAF1xx
        return {"10": "Engine (ECM)", "18": "Transmisi (TCM)"}.get(ecu[-2:], f"ECU 0x{ecu[-2:]}")
    return f"ECU {ecu}"


def parse_frames(lines, proto):
    """Turn raw ELM327 lines (headers on, spaces on) into {ecu: [message bytes, ...]}."""
    is_can = proto in "6789ABC"
    raw = {}
    for line in lines:
        up = line.upper()
        if up.startswith(ERR_PREFIXES):
            continue
        toks = up.split()
        if not toks or not all(re.fullmatch(r"[0-9A-F]+", t) for t in toks):
            continue
        if is_can:
            if len(toks[0]) == 3:
                ecu, body = toks[0], toks[1:]
            elif len(toks) > 4 and proto in "79A":
                ecu, body = "".join(toks[:4]), toks[4:]
            else:
                ecu, body = "?", toks
        else:
            if len(toks) < 4:
                continue
            ecu, body = toks[2], toks[3:-1]  # drop checksum
        raw.setdefault(ecu, []).append([int(t, 16) for t in body])
    out = {}
    for ecu, frames in raw.items():
        if not is_can:
            out[ecu] = frames
            continue
        msgs, cur, need = [], None, 0
        for f in frames:
            if not f:
                continue
            kind = f[0] >> 4
            if kind == 0:
                msgs.append(f[1:1 + (f[0] & 0x0F)])
            elif kind == 1:
                need = ((f[0] & 0x0F) << 8) | f[1]
                cur = f[2:]
            elif kind == 2 and cur is not None:
                cur += f[1:]
                if len(cur) >= need:
                    msgs.append(cur[:need])
                    cur = None
        if cur:
            msgs.append(cur)
        out[ecu] = msgs
    return out


def split_mode01(msg, service=0x41):
    """[0x41, pid, data..., pid, data...] -> [(pid, data), ...]"""
    res = []
    if not msg or msg[0] != service:
        return res
    i = 1
    while i < len(msg):
        pid = msg[i]
        n = PID_LEN.get(pid)
        if n is None:
            break
        data = msg[i + 1:i + 1 + n]
        if len(data) < n:
            break
        res.append((pid, data))
        i += 1 + n
    return res


def decode_dtc(a, b):
    return f"{'PCBU'[a >> 6]}{(a >> 4) & 3}{a & 0x0F:X}{b:02X}"


class ELM327:
    def __init__(self, port, baud=38400):
        self.port = port
        self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=3)

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def recover(self):
        """After a timeout: interrupt the ELM327 and wait for its prompt again."""
        try:
            self.ser.write(b"\r")
            t0, buf = time.time(), b""
            while time.time() - t0 < 2:
                buf += self.ser.read(256)
                if b">" in buf:
                    break
            self.ser.reset_input_buffer()
        except Exception:  # noqa: BLE001
            pass

    def cmd(self, c, timeout=4.0):
        self.ser.reset_input_buffer()
        self.ser.write((c + "\r").encode())
        buf, t0 = b"", time.time()
        while True:
            chunk = self.ser.read(512)
            if chunk:
                buf += chunk
                if b">" in buf:
                    break
            if time.time() - t0 > timeout:
                raise TimeoutError(f"ELM327 tidak menjawab perintah {c}")
        text = buf.decode("ascii", "ignore").replace(">", "")
        lines = [l.strip() for l in re.split(r"[\r\n]+", text) if l.strip()]
        return [l for l in lines if l.replace(" ", "") != c.replace(" ", "")]


def find_adapter():
    """Return COM ports likely to be an ELM327 (Bluetooth outgoing ports first)."""
    ports = list(serial.tools.list_ports.comports())
    good = []
    for p in ports:
        hw = (p.hwid or "").upper()
        if "BTHENUM" in hw and "&000000000000_" in hw:
            continue  # incoming Bluetooth port, not a device
        good.append(p.device)
    return good


class Worker(threading.Thread):
    daemon = True

    def __init__(self, port=None, baud=38400, demo=False):
        super().__init__()
        self.port_arg, self.baud, self.demo = port, baud, demo
        self.lock = threading.Lock()
        self.requests = queue.Queue()
        self.elm = None
        self.proto = "6"
        self.multi = True
        self.cfg = load_json(CFG_PATH, DEFAULT_CFG)
        self.trip = new_trip() if demo else load_json(TRIP_PATH, new_trip())  # demo never touches real trip
        self.hist = {}
        self.t_derive = self.t_hist = self.t_save = 0
        self.reset_state()

    # ------------------------------------------------------------------ state
    def reset_state(self):
        self.state = {
            "demo": self.demo,
            "connection": {"status": "connecting", "message": "Menghubungkan...", "port": None,
                           "adapter": None, "protocol": None, "protocol_code": None, "voltage": None,
                           "ecus": [], "multi_pid": None},
            "supported": {},
            "live": {},
            "monitors": {"mil": False, "dtc_count": 0, "ignition": None, "items": []},
            "dtc": {"stored": [], "pending": [], "permanent": [], "freeze_frame": None,
                    "last_read": None, "message": None},
            "vehicle": {"vin": None, "ecu_names": {}, "calibration": None},
            "stats": {"hz": 0, "updated": None, "errors": 0},
            "config": self.cfg,
            "trip": {},
        }

    def set(self, path, value):
        with self.lock:
            d = self.state
            for k in path[:-1]:
                d = d[k]
            d[path[-1]] = value

    def snapshot(self):
        with self.lock:
            return json.dumps(self.state, ensure_ascii=False)

    def status(self, status, message):
        with self.lock:
            self.state["connection"]["status"] = status
            self.state["connection"]["message"] = message

    def store(self, pid, value, ecu):
        self.store_spec(f"{pid:02X}", PIDS[pid], value, ecu)

    def store_spec(self, key, spec, value, ecu):
        spec = dict(spec, text=spec.get("text", False))
        with self.lock:
            prev = self.state["live"].get(key)
            item = {"pid": key, "label": spec["label"], "unit": spec["unit"], "group": spec["group"],
                    "text": spec["text"], "ecu": ecu, "ts": time.time(), "min": spec["min"], "max": spec["max"]}
            if spec["text"]:
                item["value"] = value
            else:
                v = round(float(value), 3)
                item["value"] = v
                item["seen_min"] = min(v, prev["seen_min"]) if prev and "seen_min" in prev else v
                item["seen_max"] = max(v, prev["seen_max"]) if prev and "seen_max" in prev else v
            self.state["live"][key] = item

    def store_monitors(self, d):
        a, b, c, dd = d
        diesel = bool(b & 0x08)
        items = []
        for i, name in enumerate(COMMON_MONITORS):
            if b & (1 << i):
                items.append({"name": name, "complete": not (b & (1 << (i + 4)))})
        for i, name in enumerate(DIESEL_MONITORS if diesel else SPARK_MONITORS):
            if name and c & (1 << i):
                items.append({"name": name, "complete": not (dd & (1 << i))})
        with self.lock:
            self.state["monitors"] = {"mil": bool(a & 0x80), "dtc_count": a & 0x7F,
                                      "ignition": "Diesel (compression)" if diesel else "Bensin (spark)",
                                      "items": items}

    # ------------------------------------------------------------------ trip computer
    def fuel_rate(self, g):
        """Fuel flow in L/h (+ source label). Uses the best data the ECU provides."""
        c = self.cfg
        rpm = g("0C")
        if rpm is None:
            return None, None
        if g("5E") is not None:
            return g("5E"), "PID 5E (fuel rate ECU)"
        if rpm < 300:
            return 0.0, "mesin mati"
        afr = c["afr"] * (g("44") or 1.0)
        if g("10") is not None:
            maf, src = g("10"), "MAF (PID 10)"
        elif g("0B") is not None and g("0F") is not None:
            rho = g("0B") * 1000 / (287.05 * (g("0F") + 273.15))  # g/L
            maf, src = rho * c["displacement_l"] * c["ve"] * rpm / 120, "speed-density (MAP+IAT)"
        elif g("04") is not None:
            maf, src = g("04") / 100 * c["displacement_l"] * 1.184 * c["ve"] * rpm / 120, "estimasi load x RPM"
        else:
            return None, None
        return maf / afr * 3600 / c["fuel_density"] * c["calibration"], src

    def derive(self):
        now = time.time()
        with self.lock:
            live = self.state["live"]

            def g(k):
                it = live.get(k)
                return it["value"] if it and not it.get("text") and now - it["ts"] < 10 else None
            volt = self.state["connection"]["voltage"]
            rate, src = self.fuel_rate(g)
        dt = now - self.t_derive if self.t_derive else 0
        self.t_derive = now
        if dt > 5:
            dt = 0  # data gap (reconnect) -> don't integrate
        t, spd, rpm = self.trip, g("0D") or 0, g("0C") or 0
        if rate is not None:
            t["km"] += spd * dt / 3600
            t["fuel_l"] += rate * dt / 3600
            if rpm > 300:
                t["drive_s" if spd > 1 else "idle_s"] += dt
            t["max_speed"] = max(t["max_speed"], spd)
            t["max_rpm"] = max(t["max_rpm"], rpm)
        vals = {"VBAT": volt}
        if rate is not None:
            vals["FUEL_LH"] = rate
            vals["KML"] = min(99.9, spd / rate) if spd > 2 and rate > 0.05 else None
        if t["fuel_l"] > 0.02 and t["km"] > 0.1:
            vals["KML_AVG"] = t["km"] / t["fuel_l"]
            vals["L100_AVG"] = t["fuel_l"] / t["km"] * 100
        vals.update(TRIP_KM=t["km"], TRIP_L=t["fuel_l"], TRIP_COST=t["fuel_l"] * self.cfg["fuel_price"])
        moving = t["drive_s"] + t["idle_s"]
        if moving > 10:
            vals["AVG_SPD"] = t["km"] / (moving / 3600)
        for k, v in vals.items():
            if v is not None:
                self.store_spec(k, VIRTUAL[k], v, "calc")
        with self.lock:
            self.state["trip"] = dict(t, source=src, rate=rate)
            if now - self.t_hist >= 1:  # 1 Hz history, 1 hour
                self.t_hist = now
                for k, it in self.state["live"].items():
                    if not it.get("text") and now - it["ts"] < 5:
                        self.hist.setdefault(k, deque(maxlen=3600)).append((round(now, 1), it["value"]))
        if now - self.t_save > 15 and not self.demo:
            self.t_save = now
            try:
                save_json(TRIP_PATH, t)
            except OSError:
                pass

    def reset_trip(self):
        self.trip = new_trip()
        if not self.demo:
            save_json(TRIP_PATH, self.trip)
        with self.lock:
            for k in ("KML_AVG", "L100_AVG", "AVG_SPD"):
                self.state["live"].pop(k, None)

    def update_config(self, data):
        for k in CFG_KEYS_NUM:
            if k in data:
                self.cfg[k] = float(data[k])
        if isinstance(data.get("vehicle"), str):
            self.cfg["vehicle"] = data["vehicle"][:80]
        save_json(CFG_PATH, self.cfg)
        with self.lock:
            self.state["config"] = self.cfg
        return self.cfg

    def history(self):
        with self.lock:
            meta = {k: {"label": it["label"], "unit": it["unit"], "group": it["group"]}
                    for k, it in self.state["live"].items() if not it.get("text")}
            return {"meta": meta, "series": {k: list(d) for k, d in self.hist.items()}}

    # ------------------------------------------------------------------ main
    def run(self):
        while True:
            try:
                if self.demo:
                    self.run_demo()
                else:
                    self.connect()
                    self.loop()
            except Exception as e:  # noqa: BLE001 - keep the bridge alive
                self.status("error", f"{type(e).__name__}: {e}")
                with self.lock:
                    self.state["stats"]["errors"] += 1
                if self.elm:
                    self.elm.close()
                    self.elm = None
                self.drain_requests("Adapter tidak terhubung")
                time.sleep(3)
                self.status("connecting", "Mencoba menghubungkan ulang...")

    def drain_requests(self, msg):
        while not self.requests.empty():
            r = self.requests.get_nowait()
            r["result"] = {"ok": False, "message": msg}
            r["event"].set()

    def connect(self):
        if serial is None:
            raise RuntimeError("pyserial belum terpasang: pip install pyserial")
        ports = [self.port_arg] if self.port_arg else find_adapter()
        if not ports:
            raise RuntimeError("Tidak ada COM port. Pair adapter OBD2 via Bluetooth dulu.")
        last = None
        for port in ports:
            self.status("connecting", f"Membuka {port}...")
            try:
                elm = ELM327(port, self.baud)
                banner = " ".join(elm.cmd("ATZ", 6))
                if "ELM" not in banner.upper():
                    banner = " ".join(elm.cmd("ATI", 3))
                if "ELM" not in banner.upper() and "OBD" not in banner.upper():
                    elm.close()
                    last = f"{port}: bukan adapter ELM327"
                    continue
                self.elm = elm
                break
            except Exception as e:  # noqa: BLE001
                last = f"{port}: {e}"
        if not self.elm:
            raise RuntimeError(last or "Adapter tidak ditemukan")
        e = self.elm
        for c in ("ATE0", "ATL0", "ATS1", "ATH1", "ATAT1", "ATSP0"):
            e.cmd(c, 3)
        adapter = " ".join(e.cmd("ATI", 3))
        with self.lock:
            self.state["connection"].update(port=e.port, adapter=adapter)
        self.status("connecting", "Mencari protokol mobil (nyalakan kontak / ignition ON)...")
        self.read_voltage()
        probe = e.cmd("0100", 20)  # triggers the automatic protocol search
        if not any("41" in l.replace(" ", "") for l in probe):
            raise RuntimeError("Mobil tidak merespons (" + (" ".join(probe) or "kosong")
                               + "). Pastikan kunci kontak ON / mesin hidup.")
        dpn = " ".join(e.cmd("ATDPN", 3)).strip().upper().lstrip("A")
        self.proto = dpn[:1] or "6"
        supported = {}
        for _ in range(3):  # some ECUs answer late / intermittently -> merge several passes
            for k, v in self.get_supported().items():
                supported.setdefault(k, set()).update(v)
        supported = {k: v for k, v in supported.items() if v} or supported
        if not any(supported.values()):
            raise RuntimeError("Tidak bisa membaca daftar PID yang didukung ECU.")
        self.all_supported = set().union(*supported.values())
        with self.lock:
            c = self.state["connection"]
            c["protocol_code"] = self.proto
            c["protocol"] = PROTOCOLS.get(self.proto, " ".join(e.cmd("ATDP", 3)))
            c["ecus"] = [{"id": k, "name": ("Engine (ECM)" if 0x0C in v else ecu_name(k).replace("Engine (ECM)", "ECU")),
                          "pids": len(v)} for k, v in sorted(supported.items())]
            self.state["supported"] = {k: [f"{p:02X}" for p in sorted(v)] for k, v in supported.items()}
        self.read_vehicle_info()
        names = self.state["vehicle"]["ecu_names"]
        self.labels = {}
        for k, v in supported.items():
            n = names.get(k)
            if n:
                n = n.split("-")[0]
                n = {"ECM": "Engine (ECM)", "TCM": "Transmisi (TCM)"}.get(n, n)
            self.labels[k] = n or ("Engine (ECM)" if 0x0C in v else ecu_name(k))
        with self.lock:
            for e in self.state["connection"]["ecus"]:
                e["name"] = self.labels.get(e["id"], e["name"])
        self.read_dtcs()
        # multi-PID capability check (CAN only)
        is_can = self.proto in "6789ABC"
        self.multi = False
        if is_can:
            test = [p for p in (0x0C, 0x0D, 0x05) if p in self.all_supported]
            if len(test) >= 2:
                got = self.query01(test, force_multi=True)
                self.multi = got >= set(test)
        with self.lock:
            self.state["connection"]["multi_pid"] = self.multi
        self.status("connected", "Terhubung")

    def get_supported(self):
        sup, base = {}, 0
        while base <= 0xC0:
            lines = self.elm.cmd(f"01{base:02X}", 5)
            cont = False
            for ecu, msgs in parse_frames(lines, self.proto).items():
                for m in msgs:
                    for pid, data in split_mode01(m):
                        if pid != base:
                            continue
                        bits = int.from_bytes(bytes(data[:4]), "big")
                        s = sup.setdefault(ecu, set())
                        for i in range(32):
                            if bits & (1 << (31 - i)):
                                s.add(base + i + 1)
                        if bits & 1:
                            cont = True
            if not cont:
                break
            base += 0x20
        return sup

    def read_voltage(self):
        try:
            txt = " ".join(self.elm.cmd("ATRV", 2))
            m = re.search(r"(\d+\.\d+)", txt)
            if m:
                with self.lock:
                    self.state["connection"]["voltage"] = float(m.group(1))
        except TimeoutError:
            pass

    def query01(self, pids, force_multi=False):
        got = set()
        if not pids:
            return got
        multi = self.multi or force_multi
        chunks = [pids[i:i + 3] for i in range(0, len(pids), 3)] if multi else [[p] for p in pids]
        for chunk in chunks:
            try:
                lines = self.elm.cmd("01" + "".join(f"{p:02X}" for p in chunk), 2.5)
                self.timeouts = 0
            except TimeoutError:
                self.elm.recover()
                self.timeouts = getattr(self, "timeouts", 0) + 1
                if len(chunk) > 1:
                    self.multi = False  # adapter can't handle multi-PID -> single requests from now on
                    with self.lock:
                        self.state["connection"]["multi_pid"] = False
                if self.timeouts >= 5:
                    raise
                continue
            for ecu, msgs in sorted(parse_frames(lines, self.proto).items()):
                for m in msgs:
                    for pid, data in split_mode01(m):
                        if pid in got or pid not in chunk:
                            continue
                        got.add(pid)
                        if pid in (0x01,):
                            self.store_monitors(data)
                        elif pid in PIDS:
                            try:
                                self.store(pid, PIDS[pid]["fn"](data), ecu)
                            except Exception:  # noqa: BLE001
                                pass
        return got

    def read_vehicle_info(self):
        info = {"vin": None, "ecu_names": {}, "calibration": None}
        for mode_pid, key in (("0902", "vin"), ("090A", "ecu_names"), ("0904", "calibration")):
            try:
                lines = self.elm.cmd(mode_pid, 5)
            except TimeoutError:
                continue
            for ecu, msgs in parse_frames(lines, self.proto).items():
                data = []
                for m in msgs:
                    if len(m) > 3 and m[0] == 0x49:
                        data += m[3:]
                txt = "".join(chr(b) for b in data if 32 <= b < 127).strip()
                if not txt:
                    continue
                if key == "ecu_names":
                    info["ecu_names"][ecu] = txt
                elif not info[key]:
                    info[key] = txt
        with self.lock:
            self.state["vehicle"] = info

    def read_dtcs(self):
        is_can = self.proto in "6789ABC"
        result = {}
        for mode, key in (("03", "stored"), ("07", "pending"), ("0A", "permanent")):
            try:
                lines = self.elm.cmd(mode, 6)
            except TimeoutError:
                lines = []
            resp, codes = int(mode, 16) + 0x40, []
            for ecu, msgs in sorted(parse_frames(lines, self.proto).items()):
                for m in msgs:
                    if not m or m[0] != resp:
                        continue
                    body = m[2:] if is_can else m[1:]
                    for i in range(0, len(body) - 1, 2):
                        if body[i] == 0 and body[i + 1] == 0:
                            continue
                        code = decode_dtc(body[i], body[i + 1])
                        if not any(c["code"] == code and c["ecu"] == ecu for c in codes):
                            d = describe_dtc(code)
                            d.update(ecu=ecu, ecu_name=getattr(self, "labels", {}).get(ecu, ecu_name(ecu)), status=key)
                            codes.append(d)
            result[key] = codes
        ff = self.read_freeze_frame() if result["stored"] else None
        with self.lock:
            self.state["dtc"].update(result, freeze_frame=ff, last_read=time.time())

    def read_freeze_frame(self):
        frame = {"dtc": None, "values": []}
        try:
            for m in sum(parse_frames(self.elm.cmd("020200", 4), self.proto).values(), []):
                if len(m) >= 5 and m[0] == 0x42 and m[1] == 0x02 and (m[3] or m[4]):
                    frame["dtc"] = decode_dtc(m[3], m[4])
            for pid in (0x04, 0x05, 0x0C, 0x0D, 0x11, 0x0B, 0x0F, 0x06, 0x07, 0x0E, 0x10, 0x03):
                if pid not in self.all_supported:
                    continue
                for m in sum(parse_frames(self.elm.cmd(f"02{pid:02X}00", 3), self.proto).values(), []):
                    if len(m) >= 3 + PIDS[pid]["n"] and m[0] == 0x42 and m[1] == pid:
                        v = PIDS[pid]["fn"](m[3:3 + PIDS[pid]["n"]])
                        frame["values"].append({"pid": f"{pid:02X}", "label": PIDS[pid]["label"],
                                                "unit": PIDS[pid]["unit"],
                                                "value": v if isinstance(v, str) else round(v, 2)})
                        break
        except TimeoutError:
            pass
        return frame if (frame["dtc"] or frame["values"]) else None

    def clear_dtcs(self):
        lines = self.elm.cmd("04", 8)
        ok = any(m and m[0] == 0x44 for m in sum(parse_frames(lines, self.proto).values(), []))
        time.sleep(0.5)
        self.read_dtcs()
        return {"ok": ok, "message": "Kode error berhasil dihapus" if ok else
                f"ECU menolak perintah hapus ({' '.join(lines) or 'tidak ada respons'}). Matikan mesin, kontak ON, lalu coba lagi."}

    def handle_requests(self):
        while not self.requests.empty():
            r = self.requests.get_nowait()
            try:
                if r["op"] == "clear":
                    r["result"] = self.clear_dtcs()
                else:
                    self.read_dtcs()
                    r["result"] = {"ok": True, "message": "Kode error dibaca ulang"}
            except Exception as e:  # noqa: BLE001
                r["result"] = {"ok": False, "message": str(e)}
            r["event"].set()

    def loop(self):
        fast = [p for p in FAST if p in self.all_supported]
        slow = [p for p in sorted(self.all_supported) if (p in PIDS or p == 0x01) and p not in fast]
        t_slow = t_volt = 0
        t_dtc = time.time()
        frames, t_rate = 0, time.time()
        while True:
            self.handle_requests()
            now = time.time()
            self.query01(fast)
            if now - t_slow > 3:
                self.query01(slow)
                t_slow = now
            if now - t_volt > 2:
                self.read_voltage()
                t_volt = now
            if now - t_dtc > 30:
                self.read_dtcs()
                t_dtc = now
            frames += 1
            if now - t_rate >= 2:
                with self.lock:
                    self.state["stats"]["hz"] = round(frames / (now - t_rate), 1)
                frames, t_rate = 0, now
            self.derive()
            with self.lock:
                self.state["stats"]["updated"] = time.time()
            if not fast:
                time.sleep(0.5)

    # ------------------------------------------------------------------ demo
    def run_demo(self):
        demo_pids = [0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x13, 0x14,
                     0x15, 0x1C, 0x1F, 0x21, 0x2F, 0x31, 0x33, 0x3C, 0x42, 0x44, 0x45, 0x46, 0x47, 0x49, 0x4A,
                     0x4C, 0x51, 0x5C, 0x5E, 0x0A]
        with self.lock:
            self.state["connection"].update(status="connected", message="Mode demo (simulasi)", port="DEMO",
                                            adapter="ELM327 v2.1 (simulasi)", protocol=PROTOCOLS["6"],
                                            protocol_code="6", voltage=14.1, multi_pid=True,
                                            ecus=[{"id": "7E8", "name": "Engine (ECM)", "pids": len(demo_pids)},
                                                  {"id": "7E9", "name": "Transmisi (TCM)", "pids": 6}])
            self.state["supported"] = {"7E8": [f"{p:02X}" for p in demo_pids], "7E9": ["01", "0C", "0D", "1C", "51", "05"]}
            self.state["vehicle"] = {"vin": "MHKDEMO0000000001", "ecu_names": {"7E8": "ECM-EngineControl"}, "calibration": "DEMO-CAL-01"}
        demo_dtc = {"stored": ["P0301", "P0171"], "pending": ["P0420"], "permanent": ["P0301"]}

        def put_dtcs():
            res = {}
            for k, codes in demo_dtc.items():
                res[k] = [dict(describe_dtc(c), ecu="7E8", ecu_name="Engine (ECM)", status=k) for c in codes]
            ff = {"dtc": "P0301", "values": [
                {"pid": "0C", "label": "Putaran mesin", "unit": "rpm", "value": 2450},
                {"pid": "0D", "label": "Kecepatan", "unit": "km/h", "value": 62},
                {"pid": "05", "label": "Suhu coolant", "unit": "°C", "value": 88},
                {"pid": "04", "label": "Beban mesin (calculated load)", "unit": "%", "value": 41.2}]} if res["stored"] else None
            with self.lock:
                self.state["dtc"].update(res, freeze_frame=ff, last_read=time.time())
                self.state["monitors"]["mil"] = bool(res["stored"])
                self.state["monitors"]["dtc_count"] = len(res["stored"])

        put_dtcs()
        self.store_monitors([0x82, 0x07, 0x65, 0x21])
        for pid, v in ((0x03, "Closed loop (normal)"), (0x13, "B1S1, B1S2"), (0x1C, "EOBD + OBD-II"), (0x51, "Bensin")):
            self.store(pid, v, "7E8")
        t0, coolant, start, frames, t_rate = time.time(), 34.0, time.time(), 0, time.time()
        while True:
            while not self.requests.empty():
                r = self.requests.get_nowait()
                if r["op"] == "clear":
                    for k in demo_dtc:
                        demo_dtc[k] = []
                    self.store_monitors([0x00, 0x07, 0x65, 0x65])
                    r["result"] = {"ok": True, "message": "Kode error berhasil dihapus (demo)"}
                else:
                    r["result"] = {"ok": True, "message": "Kode error dibaca ulang (demo)"}
                put_dtcs()
                r["event"].set()
            t = time.time() - t0
            phase = (math.sin(t / 6) + 1) / 2
            burst = max(0, math.sin(t / 2.3)) ** 3
            thr = min(100, 8 + 60 * phase * burst + random.uniform(0, 3))
            rpm = 780 + 5200 * phase * (0.4 + 0.6 * burst) + random.uniform(-30, 30)
            speed = max(0, 120 * phase + random.uniform(-1, 1))
            coolant = min(92 + 3 * math.sin(t / 20), coolant + 0.15)
            load = 18 + 70 * thr / 100
            vals = {0x0C: rpm, 0x0D: speed, 0x11: thr, 0x45: thr * 0.9, 0x47: thr * 0.95 + 15, 0x49: thr * 0.8 + 15,
                    0x4A: thr * 0.4 + 7, 0x4C: thr * 0.85, 0x04: load, 0x05: coolant, 0x0F: 32 + 4 * math.sin(t / 30),
                    0x46: 31, 0x0B: 30 + 70 * thr / 100, 0x10: rpm / 250 * (0.3 + thr / 100), 0x0E: 10 + 25 * phase,
                    0x06: random.uniform(-4, 4), 0x07: 3.1, 0x14: 0.1 + 0.8 * (math.sin(t * 3) + 1) / 2,
                    0x15: 0.62 + random.uniform(-0.03, 0.03), 0x1F: time.time() - start, 0x21: 37, 0x2F: 63.5,
                    0x31: 1204, 0x33: 100, 0x3C: 380 + 300 * phase, 0x42: 14.1 + random.uniform(-0.1, 0.1),
                    0x44: 1.0, 0x5C: coolant + 6, 0x5E: 0.8 + 14 * thr / 100, 0x0A: 380}
            for pid, v in vals.items():
                self.store(pid, v, "7E8")
            with self.lock:
                self.state["connection"]["voltage"] = round(14.1 + random.uniform(-0.15, 0.1), 1)
                self.state["stats"]["updated"] = time.time()
            self.derive()
            frames += 1
            if time.time() - t_rate > 2:
                with self.lock:
                    self.state["stats"]["hz"] = round(frames / (time.time() - t_rate), 1)
                frames, t_rate = 0, time.time()
            time.sleep(0.1)


class Handler(BaseHTTPRequestHandler):
    worker: Worker = None
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def send(self, code, body, ctype="application/json; charset=utf-8"):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                self.send(200, f.read(), "text/html; charset=utf-8")
        elif self.path in ("/obd-engine.js", "/dtc-codes.js"):
            with open(os.path.join(HERE, self.path.lstrip("/")), "rb") as f:
                self.send(200, f.read(), "application/javascript; charset=utf-8")
        elif self.path.split("?")[0] in ("/", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                self.send(200, f.read(), "text/html; charset=utf-8")
        elif self.path == "/api/state":
            self.send(200, self.worker.snapshot())
        elif self.path == "/api/history":
            self.send(200, json.dumps(self.worker.history(), ensure_ascii=False))
        elif self.path == "/api/history.csv":
            h = self.worker.history()
            keys = sorted(h["series"])
            rows = {}
            for k in keys:
                for t, v in h["series"][k]:
                    rows.setdefault(t, {})[k] = v
            head = ["waktu"] + [f'{h["meta"].get(k, {}).get("label", k)} ({h["meta"].get(k, {}).get("unit", "")})' for k in keys]
            lines = [",".join('"' + x.replace('"', "'") + '"' for x in head)]
            for t in sorted(rows):
                lines.append(",".join([time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t))]
                                      + [str(rows[t].get(k, "")) for k in keys]))
            self.send(200, "\ufeff" + "\n".join(lines), "text/csv; charset=utf-8")
        elif self.path == "/api/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            try:
                while True:
                    self.wfile.write(f"data: {self.worker.snapshot()}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(0.25)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                return
        else:
            self.send(404, '{"error":"not found"}')

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self.send(400, '{"ok":false,"message":"JSON tidak valid"}')
        if self.path == "/api/trip/reset":
            self.worker.reset_trip()
            return self.send(200, '{"ok":true,"message":"Trip direset"}')
        if self.path == "/api/config":
            try:
                cfg = self.worker.update_config(body)
            except (TypeError, ValueError) as e:
                return self.send(400, json.dumps({"ok": False, "message": str(e)}))
            return self.send(200, json.dumps({"ok": True, "message": "Pengaturan disimpan", "config": cfg}))
        ops = {"/api/dtc/refresh": "refresh", "/api/dtc/clear": "clear"}
        if self.path not in ops:
            return self.send(404, '{"error":"not found"}')
        if ops[self.path] == "clear" and body.get("confirm") is not True:
            return self.send(400, json.dumps({"ok": False, "message": "Konfirmasi diperlukan"}))
        if self.worker.state["connection"]["status"] != "connected":
            return self.send(503, json.dumps({"ok": False, "message": "Adapter belum terhubung"}))
        req = {"op": ops[self.path], "event": threading.Event(), "result": None}
        self.worker.requests.put(req)
        if not req["event"].wait(30):
            return self.send(504, json.dumps({"ok": False, "message": "Timeout"}))
        self.send(200, json.dumps(req["result"], ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser(description="OBD-II ELM327 web dashboard")
    ap.add_argument("--port", help="COM port adapter (default: auto)")
    ap.add_argument("--baud", type=int, default=38400)
    ap.add_argument("--http", type=int, default=8765)
    ap.add_argument("--demo", action="store_true", help="simulasi tanpa adapter")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--lan", action="store_true", help="bisa dibuka dari HP di jaringan/hotspot yang sama")
    a = ap.parse_args()
    w = Worker(a.port, a.baud, a.demo)
    w.start()
    Handler.worker = w
    srv = ThreadingHTTPServer(("0.0.0.0" if a.lan else "127.0.0.1", a.http), Handler)
    srv.daemon_threads = True
    url = f"http://localhost:{a.http}"
    print(f"OBD dashboard: {url}  ({'DEMO' if a.demo else a.port or 'auto-detect port'})  Ctrl+C untuk berhenti")
    if a.lan:
        import socket
        ips = sorted({i[4][0] for i in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
                      if not i[4][0].startswith(("127.", "169.254."))})
        for ip in ips:
            print(f"  Buka di HP (WiFi/hotspot yang sama):  http://{ip}:{a.http}/?drive=1")
    if not a.no_browser:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
