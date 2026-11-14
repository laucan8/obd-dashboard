/* obd-engine.js - browser-only ELM327 engine (no laptop / server needed).
 *
 * Transports:
 *   - Web Bluetooth (BLE ELM327: vLinker, OBDLink CX, Veepeak BLE ...)  -> Android Chrome, iPhone via "Bluefy" app
 *   - Web Serial    (USB / Bluetooth-Classic COM port)                  -> desktop Chrome / Edge
 *   - Demo          (simulated car)
 * Produces exactly the same `state` object as obd_server.py /api/state, so index.html renders it unchanged.
 * Port of obd_server.py - keep both in sync when adding PIDs.
 */
(function () {
  'use strict';
  const BLE_SERVICES = [
    'e7810a71-73ae-499d-8c15-faa9aef0c3f2',   // vLinker / iCar / many iOS-compatible adapters
    '0000fff0-0000-1000-8000-00805f9b34fb',   // common cheap BLE ELM327
    '0000ffe0-0000-1000-8000-00805f9b34fb',   // HM-10 style
    '000018f0-0000-1000-8000-00805f9b34fb',   // some OBD BLE dongles
    '6e400001-b5a3-f393-e0a9-e50e24dcca9e',   // Nordic UART
  ];
  const sleep = ms => new Promise(r => setTimeout(r, ms));
  const enc = new TextEncoder(), dec = new TextDecoder();

  // ------------------------------------------------------------------ transports
  class BleTransport {
    async open() {
      if (!navigator.bluetooth) throw new Error('Browser ini tidak mendukung Web Bluetooth. iPhone: pakai app "Bluefy". Android: pakai Chrome.');
      this.dev = await navigator.bluetooth.requestDevice({ acceptAllDevices: true, optionalServices: BLE_SERVICES });
      const gatt = await this.dev.gatt.connect();
      for (const uuid of BLE_SERVICES) {
        let svc; try { svc = await gatt.getPrimaryService(uuid); } catch (e) { continue; }
        const chars = await svc.getCharacteristics();
        const rx = chars.find(c => c.properties.notify || c.properties.indicate);
        const tx = chars.find(c => c.properties.write || c.properties.writeWithoutResponse);
        if (rx && tx) { this.rx = rx; this.tx = tx; break; }
      }
      if (!this.rx) throw new Error('Adapter ini tidak punya layanan serial BLE yang dikenal (pastikan adapter tipe BLE, bukan Bluetooth Classic).');
      await this.rx.startNotifications();
      this.rx.addEventListener('characteristicvaluechanged', e => this.onData && this.onData(dec.decode(e.target.value)));
      this.dev.addEventListener('gattserverdisconnected', () => this.onClose && this.onClose());
      this.name = this.dev.name || 'BLE OBD';
    }
    async write(s) {
      const d = enc.encode(s);
      for (let i = 0; i < d.length; i += 20) {
        const chunk = d.slice(i, i + 20);
        if (this.tx.properties.writeWithoutResponse) await this.tx.writeValueWithoutResponse(chunk);
        else await this.tx.writeValue(chunk);
      }
    }
    async close() { try { this.dev.gatt.disconnect(); } catch (e) { } }
  }

  class SerialTransport {
    async open() {
      if (!navigator.serial) throw new Error('Web Serial hanya ada di Chrome/Edge desktop.');
      this.port = await navigator.serial.requestPort();
      await this.port.open({ baudRate: 38400 });
      this.reader = this.port.readable.getReader();
      this.writer = this.port.writable.getWriter();
      this.name = 'Serial / COM';
      (async () => {
        try { for (;;) { const { value, done } = await this.reader.read(); if (done) break; this.onData && this.onData(dec.decode(value)); } }
        catch (e) { }
        this.onClose && this.onClose();
      })();
    }
    async write(s) { await this.writer.write(enc.encode(s)); }
    async close() { try { await this.reader.cancel(); this.reader.releaseLock(); this.writer.releaseLock(); await this.port.close(); } catch (e) { } }
  }

  class ELM {
    constructor(t) {
      this.t = t; this.buf = ''; this.waiter = null;
      t.onData = d => {
        this.buf += d;
        if (this.waiter && this.buf.includes('>')) { const w = this.waiter, txt = this.buf; this.waiter = null; this.buf = ''; w(txt); }
      };
    }
    cmd(c, timeout = 4000) {
      return new Promise((res, rej) => {
        this.buf = '';
        const timer = setTimeout(() => { this.waiter = null; rej(new Error('ELM327 tidak menjawab ' + c)); }, timeout);
        this.waiter = txt => {
          clearTimeout(timer);
          res(txt.replace(/>/g, '').split(/[\r\n]+/).map(l => l.trim()).filter(Boolean)
            .filter(l => l.replace(/ /g, '') !== c.replace(/ /g, '')));
        };
        this.t.write(c + '\r').catch(e => { clearTimeout(timer); this.waiter = null; rej(e); });
      });
    }
    async recover() { try { await this.cmd('', 2000); } catch (e) { } this.buf = ''; }
  }

  // ------------------------------------------------------------------ PID table (mirror of obd_server.py)
  const u16 = d => d[0] * 256 + d[1], pct = d => d[0] * 100 / 255, trim = d => (d[0] - 128) * 100 / 128, temp = d => d[0] - 40;
  const OBD_STD = { 1: 'OBD-II (CARB)', 2: 'OBD (EPA)', 3: 'OBD + OBD-II', 4: 'OBD-I', 5: 'Tidak sesuai standar OBD', 6: 'EOBD (Eropa)', 7: 'EOBD + OBD-II', 8: 'EOBD + OBD', 9: 'EOBD, OBD + OBD-II', 10: 'JOBD (Jepang)', 11: 'JOBD + OBD-II', 12: 'JOBD + EOBD', 13: 'JOBD, EOBD + OBD-II' };
  const FUEL = ['N/A', 'Bensin', 'Methanol', 'Ethanol', 'Diesel', 'LPG', 'CNG', 'Propane', 'Listrik', 'Bifuel bensin', 'Bifuel methanol', 'Bifuel ethanol', 'Bifuel LPG', 'Bifuel CNG', 'Bifuel propane', 'Bifuel listrik', 'Bifuel listrik+bakar', 'Hybrid bensin', 'Hybrid ethanol', 'Hybrid diesel', 'Hybrid listrik', 'Hybrid listrik+bakar', 'Hybrid regeneratif', 'Bifuel diesel'];
  const FSYS = { 1: 'Open loop (mesin belum panas)', 2: 'Closed loop (normal)', 4: 'Open loop (beban / deselerasi)', 8: 'Open loop (kegagalan sistem)', 16: 'Closed loop (ada fault feedback)' };
  const PIDS = {};
  const P = (pid, label, unit, n, fn, min = null, max = null, group = 'engine', text = false) => { PIDS[pid] = { label, unit, n, fn, min, max, group, text }; };
  P(0x03, 'Status sistem bahan bakar', '', 2, d => FSYS[d[0]] || '0x' + d[0].toString(16), null, null, 'info', true);
  P(0x04, 'Beban mesin (calculated load)', '%', 1, pct, 0, 100);
  P(0x05, 'Suhu coolant', '°C', 1, temp, -40, 215, 'temp');
  P(0x06, 'Short term fuel trim B1', '%', 1, trim, -100, 99, 'fuel');
  P(0x07, 'Long term fuel trim B1', '%', 1, trim, -100, 99, 'fuel');
  P(0x0A, 'Tekanan bahan bakar', 'kPa', 1, d => d[0] * 3, 0, 765, 'fuel');
  P(0x0B, 'Tekanan intake manifold (MAP)', 'kPa', 1, d => d[0], 0, 255, 'air');
  P(0x0C, 'Putaran mesin', 'rpm', 2, d => u16(d) / 4, 0, 16383);
  P(0x0D, 'Kecepatan', 'km/h', 1, d => d[0], 0, 255);
  P(0x0E, 'Timing advance', '°', 1, d => d[0] / 2 - 64, -64, 64);
  P(0x0F, 'Suhu udara intake', '°C', 1, temp, -40, 215, 'temp');
  P(0x10, 'Aliran udara (MAF)', 'g/s', 2, d => u16(d) / 100, 0, 655, 'air');
  P(0x11, 'Posisi throttle', '%', 1, pct, 0, 100, 'throttle');
  P(0x13, 'Sensor O2 terpasang', '', 1, d => [...Array(8).keys()].filter(i => d[0] & (1 << i)).map(i => `B${1 + (i >> 2)}S${1 + (i & 3)}`).join(', ') || '-', null, null, 'info', true);
  for (let i = 0; i < 8; i++) P(0x14 + i, `Tegangan O2 B${1 + (i >> 2)}S${1 + (i & 3)}`, 'V', 2, d => d[0] / 200, 0, 1.275, 'emission');
  P(0x1C, 'Standar OBD', '', 1, d => OBD_STD[d[0]] || 'Kode ' + d[0], null, null, 'info', true);
  P(0x1F, 'Waktu sejak mesin hidup', 's', 2, u16, 0, 65535, 'time');
  P(0x21, 'Jarak tempuh dengan MIL menyala', 'km', 2, u16, 0, 65535, 'distance');
  P(0x2F, 'Level bahan bakar', '%', 1, pct, 0, 100, 'fuel');
  P(0x30, 'Warm-up sejak DTC dihapus', 'x', 1, d => d[0], 0, 255, 'distance');
  P(0x31, 'Jarak sejak DTC dihapus', 'km', 2, u16, 0, 65535, 'distance');
  P(0x33, 'Tekanan barometrik', 'kPa', 1, d => d[0], 0, 255, 'air');
  P(0x3C, 'Suhu katalis B1S1', '°C', 2, d => u16(d) / 10 - 40, -40, 6513, 'temp');
  P(0x42, 'Tegangan modul kontrol (ECU)', 'V', 2, d => u16(d) / 1000, 0, 65.5, 'electrical');
  P(0x43, 'Beban absolut', '%', 2, d => u16(d) * 100 / 255, 0, 25700);
  P(0x44, 'Rasio AFR yang diperintahkan', 'λ', 2, d => u16(d) * 2 / 65536, 0, 2, 'fuel');
  P(0x45, 'Posisi throttle relatif', '%', 1, pct, 0, 100, 'throttle');
  P(0x46, 'Suhu udara luar', '°C', 1, temp, -40, 215, 'temp');
  for (const [p, l] of [[0x47, 'Posisi throttle B (absolut)'], [0x48, 'Posisi throttle C (absolut)'], [0x49, 'Posisi pedal gas D'], [0x4A, 'Posisi pedal gas E'], [0x4B, 'Posisi pedal gas F'], [0x4C, 'Throttle actuator diperintahkan'], [0x5A, 'Posisi pedal gas relatif']]) P(p, l, '%', 1, pct, 0, 100, 'throttle');
  P(0x4D, 'Waktu dengan MIL menyala', 'min', 2, u16, 0, 65535, 'time');
  P(0x4E, 'Waktu sejak DTC dihapus', 'min', 2, u16, 0, 65535, 'time');
  P(0x51, 'Jenis bahan bakar', '', 1, d => FUEL[d[0]] || 'Kode ' + d[0], null, null, 'info', true);
  P(0x5C, 'Suhu oli mesin', '°C', 1, temp, -40, 210, 'temp');
  P(0x5E, 'Konsumsi bahan bakar', 'L/h', 2, d => u16(d) / 20, 0, 3277, 'fuel');
  P(0x61, 'Torsi yang diminta pengemudi', '%', 1, d => d[0] - 125, -125, 130);
  P(0x62, 'Torsi aktual mesin', '%', 1, d => d[0] - 125, -125, 130);
  P(0xA6, 'Odometer', 'km', 4, d => (d[0] * 16777216 + d[1] * 65536 + d[2] * 256 + d[3]) / 10, 0, 429496729, 'distance');
  const PID_LEN = Object.fromEntries(Object.entries(PIDS).map(([k, v]) => [k, v.n]));
  for (const p of [0x00, 0x20, 0x40, 0x60, 0x80, 0xA0, 0xC0, 0x01, 0x41]) PID_LEN[p] = 4;
  PID_LEN[0x02] = 2;
  const FAST = [0x0C, 0x0D, 0x11, 0x04, 0x45, 0x47, 0x49, 0x4A, 0x4C, 0x5A, 0x10, 0x0B, 0x0E, 0x5E, 0x43, 0x61, 0x62, 0x44, 0x06, 0x07];
  const SPARK = ['Catalyst', 'Heated catalyst', 'Evaporative system', 'Secondary air system', 'A/C refrigerant', 'Oxygen sensor', 'Oxygen sensor heater', 'EGR / VVT system'];
  const DIESEL = ['NMHC catalyst', 'NOx / SCR monitor', null, 'Boost pressure', null, 'Exhaust gas sensor', 'PM filter', 'EGR / VVT system'];
  const PROTOS = { 1: 'SAE J1850 PWM', 2: 'SAE J1850 VPW', 3: 'ISO 9141-2', 4: 'ISO 14230-4 KWP (5 baud)', 5: 'ISO 14230-4 KWP (fast)', 6: 'ISO 15765-4 CAN (11 bit ID, 500 kbaud)', 7: 'ISO 15765-4 CAN (29 bit ID, 500 kbaud)', 8: 'ISO 15765-4 CAN (11 bit ID, 250 kbaud)', 9: 'ISO 15765-4 CAN (29 bit ID, 250 kbaud)' };
  const ERR = ['NO DATA', 'ERROR', 'UNABLE', 'STOPPED', 'BUS INIT', 'CAN ERROR', 'BUFFER FULL', '?', 'BUS BUSY', 'FB ERROR', 'DATA ERROR', 'LV RESET', 'ACT ALERT', 'SEARCHING', 'OK'];
  const ecuName = e => ({ '7E8': 'Engine (ECM)', '7E9': 'Transmisi (TCM)', '10': 'Engine (ECM)', '18': 'Transmisi (TCM)' }[e] || 'ECU ' + e);
  const h2 = n => n.toString(16).toUpperCase().padStart(2, '0');

  function parseFrames(lines, proto) {
    const isCan = '6789ABC'.includes(proto), raw = {};
    for (const line of lines) {
      const up = line.toUpperCase();
      if (ERR.some(e => up.startsWith(e))) continue;
      const t = up.split(/\s+/);
      if (!t.length || !t.every(x => /^[0-9A-F]+$/.test(x))) continue;
      let ecu, body;
      if (isCan) {
        if (t[0].length === 3) { ecu = t[0]; body = t.slice(1); }
        else if (t.length > 4 && '79A'.includes(proto)) { ecu = t.slice(0, 4).join(''); body = t.slice(4); }
        else { ecu = '?'; body = t; }
      } else { if (t.length < 4) continue; ecu = t[2]; body = t.slice(3, -1); }
      (raw[ecu] = raw[ecu] || []).push(body.map(x => parseInt(x, 16)));
    }
    const out = {};
    for (const [ecu, frames] of Object.entries(raw)) {
      if (!isCan) { out[ecu] = frames; continue; }
      const msgs = []; let cur = null, need = 0;
      for (const f of frames) {
        if (!f.length) continue;
        const k = f[0] >> 4;
        if (k === 0) msgs.push(f.slice(1, 1 + (f[0] & 15)));
        else if (k === 1) { need = ((f[0] & 15) << 8) | f[1]; cur = f.slice(2); }
        else if (k === 2 && cur) { cur = cur.concat(f.slice(1)); if (cur.length >= need) { msgs.push(cur.slice(0, need)); cur = null; } }
      }
      if (cur) msgs.push(cur);
      out[ecu] = msgs;
    }
    return out;
  }
  function splitMode01(m) {
    const res = []; if (!m || m[0] !== 0x41) return res;
    let i = 1;
    while (i < m.length) {
      const pid = m[i], n = PID_LEN[pid]; if (n == null) break;
      const d = m.slice(i + 1, i + 1 + n); if (d.length < n) break;
      res.push([pid, d]); i += 1 + n;
    }
    return res;
  }
  const decodeDtc = (a, b) => 'PCBU'[a >> 6] + ((a >> 4) & 3) + (a & 15).toString(16).toUpperCase() + h2(b);
  function describeDtc(code) {
    const sys = (window.DTC_SYSTEMS || {})[code[0]] || 'Unknown';
    const manu = code[0] === 'P' ? '13'.includes(code[1]) : '123'.includes(code[1]);
    let desc = (window.DTC_CODES || {})[code];
    if (!desc) {
      if (manu) desc = `Kode spesifik pabrikan (${sys}) - cek manual servis mobil`;
      else { const r = code[0] === 'P' && (window.DTC_RANGES || []).find(([p]) => code.startsWith(p)); desc = r ? r[1] + ' - kode generik' : 'Kode generik ' + sys; }
    }
    let sev = 'medium';
    if (['P030', 'P052'].includes(code.slice(0, 4)) || ['P0217', 'P0218', 'P0219', 'P2104', 'P2105', 'P2106', 'P2111', 'P2112', 'P0A80'].includes(code)) sev = 'high';
    else if (/^(P044|P045|P046|P0128|P0125|P0126)/.test(code)) sev = 'low';
    return { code, description: desc, system: sys, type: manu ? 'Spesifik pabrikan' : 'Generik (SAE)', severity: sev };
  }

  // ------------------------------------------------------------------ engine
  const DEFAULT_CFG = { vehicle: 'Nissan X-Trail T32 2015', displacement_l: 2.5, fuel_price: 12500, fuel_density: 745, afr: 14.7, ve: 0.85, calibration: 1.0, tank_l: 60, redline: 6500 };
  const VIRTUAL = {
    VBAT: { label: 'Tegangan aki (adapter)', unit: 'V', min: 10, max: 16, group: 'electrical' },
    FUEL_LH: { label: 'Konsumsi BBM sesaat', unit: 'L/h', min: 0, max: 25, group: 'trip' },
    KML: { label: 'Efisiensi sesaat', unit: 'km/L', min: 0, max: 40, group: 'trip' },
    KML_AVG: { label: 'Rata-rata trip', unit: 'km/L', min: 0, max: 30, group: 'trip' },
    L100_AVG: { label: 'Rata-rata trip', unit: 'L/100km', min: 0, max: 30, group: 'trip' },
    TRIP_KM: { label: 'Jarak trip', unit: 'km', min: 0, max: null, group: 'trip' },
    TRIP_L: { label: 'BBM terpakai trip', unit: 'L', min: 0, max: null, group: 'trip' },
    TRIP_COST: { label: 'Biaya BBM trip', unit: 'Rp', min: 0, max: null, group: 'trip' },
    AVG_SPD: { label: 'Kecepatan rata-rata trip', unit: 'km/h', min: 0, max: 200, group: 'trip' },
  };
  const ls = { get(k, d) { try { const v = JSON.parse(localStorage.getItem(k)); return v ? Object.assign({}, d, v) : Object.assign({}, d); } catch (e) { return Object.assign({}, d); } },
               set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch (e) { } } };
  const newTrip = () => ({ start: Date.now() / 1000, km: 0, fuel_l: 0, drive_s: 0, idle_s: 0, max_speed: 0, max_rpm: 0 });

  class LocalEngine {
    constructor() {
      this.cfg = ls.get('obdCfg', DEFAULT_CFG);
      this.trip = ls.get('obdTrip', newTrip());
      this.hist = {}; this.reqs = []; this.running = false; this.onState = null;
      this.tDerive = this.tHist = this.tSave = 0;
      this.reset();
    }
    reset() {
      this.state = {
        demo: false,
        connection: { status: 'idle', message: 'Belum terhubung', port: null, adapter: null, protocol: null, protocol_code: null, voltage: null, ecus: [], multi_pid: null },
        supported: {}, live: {}, monitors: { mil: false, dtc_count: 0, ignition: null, items: [] },
        dtc: { stored: [], pending: [], permanent: [], freeze_frame: null, last_read: null },
        vehicle: { vin: null, ecu_names: {}, calibration: null }, stats: { hz: 0, updated: null, errors: 0 },
        config: this.cfg, trip: {},
      };
    }
    status(st, msg) { this.state.connection.status = st; this.state.connection.message = msg; this.emit(); }
    emit() { this.state.config = this.cfg; if (this.onState) this.onState(JSON.parse(JSON.stringify(this.state))); }
    store(key, spec, value, ecu) {
      const prev = this.state.live[key], it = { pid: key, label: spec.label, unit: spec.unit, group: spec.group, text: !!spec.text, ecu, ts: Date.now() / 1000, min: spec.min, max: spec.max };
      if (spec.text) it.value = value;
      else { const v = Math.round(value * 1000) / 1000; it.value = v; it.seen_min = prev && prev.seen_min != null ? Math.min(v, prev.seen_min) : v; it.seen_max = prev && prev.seen_max != null ? Math.max(v, prev.seen_max) : v; }
      this.state.live[key] = it;
    }
    monitors(d) {
      const [a, b, c, dd] = d, diesel = !!(b & 8), items = [];
      ['Misfire', 'Fuel system', 'Components'].forEach((n, i) => { if (b & (1 << i)) items.push({ name: n, complete: !(b & (1 << (i + 4))) }); });
      (diesel ? DIESEL : SPARK).forEach((n, i) => { if (n && c & (1 << i)) items.push({ name: n, complete: !(dd & (1 << i)) }); });
      this.state.monitors = { mil: !!(a & 0x80), dtc_count: a & 0x7f, ignition: diesel ? 'Diesel (compression)' : 'Bensin (spark)', items };
    }

    // --- public API used by index.html
    async connect(kind) {
      if (this.running) await this.disconnect();
      this.reset();
      this.state.demo = kind === 'demo';
      this.running = true;
      this.emitTimer = setInterval(() => this.emit(), 250);
      try {
        if (kind === 'demo') await this.runDemo();
        else {
          const t = kind === 'serial' ? new SerialTransport() : new BleTransport();
          this.status('connecting', 'Memilih adapter...');
          await t.open();
          this.t = t; this.elm = new ELM(t);
          t.onClose = () => { if (this.running) { this.running = false; this.status('error', 'Koneksi adapter terputus'); } };
          await this.init(t.name);
          await this.loop();
        }
      } catch (e) {
        this.status('error', e.message || String(e)); this.state.stats.errors++;
      } finally {
        this.running = false; clearInterval(this.emitTimer); this.emit();
        for (const r of this.reqs.splice(0)) r.resolve({ ok: false, message: 'Adapter tidak terhubung' });
      }
    }
    async disconnect() { this.running = false; if (this.t) await this.t.close(); this.t = null; }
    request(op) { return new Promise(resolve => { if (!this.running) return resolve({ ok: false, message: 'Adapter belum terhubung' }); this.reqs.push({ op, resolve }); }); }
    async api(url, body) {
      if (url === '/api/dtc/refresh') return this.request('refresh');
      if (url === '/api/dtc/clear') return body.confirm === true ? this.request('clear') : { ok: false, message: 'Konfirmasi diperlukan' };
      if (url === '/api/trip/reset') { this.trip = newTrip(); ls.set('obdTrip', this.trip); for (const k of ['KML_AVG', 'L100_AVG', 'AVG_SPD']) delete this.state.live[k]; return { ok: true, message: 'Trip direset' }; }
      if (url === '/api/config') {
        for (const k of ['displacement_l', 'fuel_price', 'fuel_density', 'afr', 've', 'calibration', 'tank_l', 'redline']) if (k in body) this.cfg[k] = parseFloat(body[k]);
        if (typeof body.vehicle === 'string') this.cfg.vehicle = body.vehicle.slice(0, 80);
        ls.set('obdCfg', this.cfg); this.emit(); return { ok: true, message: 'Pengaturan disimpan', config: this.cfg };
      }
      return { ok: false, message: 'Tidak dikenal' };
    }
    csv() {
      const keys = Object.keys(this.hist).sort(), rows = {};
      for (const k of keys) for (const [t, v] of this.hist[k]) (rows[t] = rows[t] || {})[k] = v;
      const head = ['waktu', ...keys.map(k => { const it = this.state.live[k] || {}; return `${it.label || k} (${it.unit || ''})`; })];
      const lines = [head.map(h => '"' + h.replace(/"/g, "'") + '"').join(',')];
      for (const t of Object.keys(rows).sort()) lines.push([new Date(t * 1000).toLocaleString('sv-SE'), ...keys.map(k => rows[t][k] ?? '')].join(','));
      return '﻿' + lines.join('\n');
    }

    // --- ELM327 session
    async init(name) {
      const e = this.elm;
      this.status('connecting', 'Reset adapter...');
      await e.cmd('ATZ', 6000).catch(() => e.cmd('ATZ', 6000));
      for (const c of ['ATE0', 'ATL0', 'ATS1', 'ATH1', 'ATAT1', 'ATSP0']) await e.cmd(c, 3000);
      const ati = (await e.cmd('ATI', 3000)).join(' ');
      Object.assign(this.state.connection, { port: name, adapter: ati });
      await this.readVoltage();
      this.status('connecting', 'Mencari protokol mobil (kontak ON / mesin hidup)...');
      const probe = await e.cmd('0100', 20000);
      if (!probe.some(l => l.replace(/ /g, '').includes('41'))) throw new Error('Mobil tidak merespons (' + (probe.join(' ') || 'kosong') + '). Pastikan kunci kontak ON.');
      this.proto = ((await e.cmd('ATDPN', 3000)).join('').trim().toUpperCase().replace(/^A/, '')[0]) || '6';
      const sup = {};
      for (let pass = 0; pass < 3; pass++) for (const [k, v] of Object.entries(await this.supported())) { sup[k] = sup[k] || new Set(); v.forEach(p => sup[k].add(p)); }
      for (const k of Object.keys(sup)) if (!sup[k].size) delete sup[k];
      if (!Object.keys(sup).length) throw new Error('Tidak bisa membaca daftar PID ECU.');
      this.all = new Set(); Object.values(sup).forEach(s => s.forEach(p => this.all.add(p)));
      await this.vehicleInfo();
      const names = this.state.vehicle.ecu_names;
      this.labels = {};
      for (const [k, v] of Object.entries(sup)) {
        let n = names[k] ? names[k].split('-')[0] : null; n = n ? ({ ECM: 'Engine (ECM)', TCM: 'Transmisi (TCM)' }[n] || n) : null;
        this.labels[k] = n || (v.has(0x0C) ? 'Engine (ECM)' : ecuName(k));
      }
      Object.assign(this.state.connection, { protocol_code: this.proto, protocol: PROTOS[this.proto] || 'Protokol ' + this.proto,
        ecus: Object.entries(sup).sort().map(([k, v]) => ({ id: k, name: this.labels[k], pids: v.size })) });
      this.state.supported = Object.fromEntries(Object.entries(sup).map(([k, v]) => [k, [...v].sort((a, b) => a - b).map(h2)]));
      await this.readDtcs();
      this.multi = false;
      if ('6789ABC'.includes(this.proto)) {
        const test = [0x0C, 0x0D, 0x05].filter(p => this.all.has(p));
        if (test.length >= 2) { const got = await this.query(test, true); this.multi = test.every(p => got.has(p)); }
      }
      this.state.connection.multi_pid = this.multi;
      this.status('connected', 'Terhubung');
    }
    async supported() {
      const sup = {};
      for (let base = 0; base <= 0xC0; base += 0x20) {
        let cont = false;
        const lines = await this.elm.cmd('01' + h2(base), 5000);
        for (const [ecu, msgs] of Object.entries(parseFrames(lines, this.proto))) for (const m of msgs) for (const [pid, d] of splitMode01(m)) {
          if (pid !== base) continue;
          const s = sup[ecu] = sup[ecu] || new Set(), bits = ((d[0] << 24) >>> 0) + (d[1] << 16) + (d[2] << 8) + d[3];
          for (let i = 0; i < 32; i++) if (bits & (2 ** (31 - i))) s.add(base + i + 1);
          if (bits & 1) cont = true;
        }
        if (!cont) break;
      }
      return sup;
    }
    async readVoltage() { try { const m = (await this.elm.cmd('ATRV', 2000)).join(' ').match(/(\d+\.\d+)/); if (m) this.state.connection.voltage = parseFloat(m[1]); } catch (e) { } }
    async query(pids, forceMulti = false) {
      const got = new Set(), multi = this.multi || forceMulti, chunks = [];
      for (let i = 0; i < pids.length; i += multi ? 3 : 1) chunks.push(pids.slice(i, i + (multi ? 3 : 1)));
      for (const chunk of chunks) {
        let lines;
        try { lines = await this.elm.cmd('01' + chunk.map(h2).join(''), 2500); this.timeouts = 0; }
        catch (e) {
          if (!this.running) throw e;
          await this.elm.recover(); this.timeouts = (this.timeouts || 0) + 1;
          if (chunk.length > 1) { this.multi = false; this.state.connection.multi_pid = false; }
          if (this.timeouts >= 5) throw e;
          continue;
        }
        for (const [ecu, msgs] of Object.entries(parseFrames(lines, this.proto)).sort()) for (const m of msgs) for (const [pid, d] of splitMode01(m)) {
          if (got.has(pid) || !chunk.includes(pid)) continue;
          got.add(pid);
          if (pid === 0x01) this.monitors(d);
          else if (PIDS[pid]) { try { this.store(h2(pid), PIDS[pid], PIDS[pid].fn(d), ecu); } catch (x) { } }
        }
      }
      return got;
    }
    async vehicleInfo() {
      const info = { vin: null, ecu_names: {}, calibration: null };
      for (const [cmd, key] of [['0902', 'vin'], ['090A', 'ecu_names'], ['0904', 'calibration']]) {
        let lines; try { lines = await this.elm.cmd(cmd, 5000); } catch (e) { continue; }
        for (const [ecu, msgs] of Object.entries(parseFrames(lines, this.proto))) {
          let data = []; for (const m of msgs) if (m.length > 3 && m[0] === 0x49) data = data.concat(m.slice(3));
          const txt = data.filter(b => b >= 32 && b < 127).map(b => String.fromCharCode(b)).join('').trim();
          if (!txt) continue;
          if (key === 'ecu_names') info.ecu_names[ecu] = txt; else if (!info[key]) info[key] = txt;
        }
      }
      this.state.vehicle = info;
    }
    async readDtcs() {
      const isCan = '6789ABC'.includes(this.proto), res = {};
      for (const [mode, key] of [['03', 'stored'], ['07', 'pending'], ['0A', 'permanent']]) {
        let lines = []; try { lines = await this.elm.cmd(mode, 6000); } catch (e) { await this.elm.recover(); }
        const resp = parseInt(mode, 16) + 0x40, codes = [];
        for (const [ecu, msgs] of Object.entries(parseFrames(lines, this.proto)).sort()) for (const m of msgs) {
          if (!m.length || m[0] !== resp) continue;
          const body = m.slice(isCan ? 2 : 1);
          for (let i = 0; i + 1 < body.length; i += 2) {
            if (!body[i] && !body[i + 1]) continue;
            const code = decodeDtc(body[i], body[i + 1]);
            if (!codes.some(c => c.code === code && c.ecu === ecu)) codes.push(Object.assign(describeDtc(code), { ecu, ecu_name: (this.labels || {})[ecu] || ecuName(ecu), status: key }));
          }
        }
        res[key] = codes;
      }
      Object.assign(this.state.dtc, res, { freeze_frame: res.stored.length ? await this.freezeFrame() : null, last_read: Date.now() / 1000 });
    }
    async freezeFrame() {
      const f = { dtc: null, values: [] };
      try {
        for (const m of Object.values(parseFrames(await this.elm.cmd('020200', 4000), this.proto)).flat())
          if (m.length >= 5 && m[0] === 0x42 && m[1] === 2 && (m[3] || m[4])) f.dtc = decodeDtc(m[3], m[4]);
        for (const pid of [0x04, 0x05, 0x0C, 0x0D, 0x11, 0x0B, 0x0F, 0x06, 0x07, 0x0E, 0x10, 0x03]) {
          if (!this.all.has(pid)) continue;
          for (const m of Object.values(parseFrames(await this.elm.cmd('02' + h2(pid) + '00', 3000), this.proto)).flat())
            if (m.length >= 3 + PIDS[pid].n && m[0] === 0x42 && m[1] === pid) {
              const v = PIDS[pid].fn(m.slice(3, 3 + PIDS[pid].n));
              f.values.push({ pid: h2(pid), label: PIDS[pid].label, unit: PIDS[pid].unit, value: typeof v === 'string' ? v : Math.round(v * 100) / 100 }); break;
            }
        }
      } catch (e) { }
      return f.dtc || f.values.length ? f : null;
    }
    async handleReqs() {
      while (this.reqs.length) {
        const r = this.reqs.shift();
        try {
          if (r.op === 'clear') {
            const lines = await this.elm.cmd('04', 8000);
            const ok = Object.values(parseFrames(lines, this.proto)).flat().some(m => m[0] === 0x44);
            await sleep(500); await this.readDtcs();
            r.resolve({ ok, message: ok ? 'Kode error berhasil dihapus' : 'ECU menolak perintah hapus. Matikan mesin, kontak ON, lalu coba lagi.' });
          } else { await this.readDtcs(); r.resolve({ ok: true, message: 'Kode error dibaca ulang' }); }
        } catch (e) { r.resolve({ ok: false, message: e.message }); }
      }
    }
    async loop() {
      const fast = FAST.filter(p => this.all.has(p));
      const slow = [...this.all].filter(p => (PIDS[p] || p === 0x01) && !fast.includes(p)).sort((a, b) => a - b);
      let tSlow = 0, tVolt = 0, tDtc = Date.now(), frames = 0, tRate = Date.now();
      while (this.running) {
        await this.handleReqs();
        const now = Date.now();
        await this.query(fast);
        if (now - tSlow > 3000) { await this.query(slow); tSlow = now; }
        if (now - tVolt > 2000) { await this.readVoltage(); tVolt = now; }
        if (now - tDtc > 30000) { await this.readDtcs(); tDtc = now; }
        frames++;
        if (now - tRate >= 2000) { this.state.stats.hz = Math.round(frames / ((now - tRate) / 1000) * 10) / 10; frames = 0; tRate = now; }
        this.derive();
        this.state.stats.updated = Date.now() / 1000;
        if (!fast.length) await sleep(500);
      }
    }

    // --- trip computer (same model as obd_server.py)
    fuelRate(g) {
      const c = this.cfg, rpm = g('0C');
      if (rpm == null) return [null, null];
      if (g('5E') != null) return [g('5E'), 'PID 5E (fuel rate ECU)'];
      if (rpm < 300) return [0, 'mesin mati'];
      const afr = c.afr * (g('44') || 1); let maf, src;
      if (g('10') != null) { maf = g('10'); src = 'MAF (PID 10)'; }
      else if (g('0B') != null && g('0F') != null) { maf = g('0B') * 1000 / (287.05 * (g('0F') + 273.15)) * c.displacement_l * c.ve * rpm / 120; src = 'speed-density (MAP+IAT)'; }
      else if (g('04') != null) { maf = g('04') / 100 * c.displacement_l * 1.184 * c.ve * rpm / 120; src = 'estimasi load x RPM'; }
      else return [null, null];
      return [maf / afr * 3600 / c.fuel_density * c.calibration, src];
    }
    derive() {
      const now = Date.now() / 1000, live = this.state.live;
      const g = k => { const it = live[k]; return it && !it.text && now - it.ts < 10 ? it.value : null; };
      const [rate, src] = this.fuelRate(g);
      let dt = this.tDerive ? now - this.tDerive : 0; this.tDerive = now; if (dt > 5) dt = 0;
      const t = this.trip, spd = g('0D') || 0, rpm = g('0C') || 0;
      if (rate != null) {
        t.km += spd * dt / 3600; t.fuel_l += rate * dt / 3600;
        if (rpm > 300) t[spd > 1 ? 'drive_s' : 'idle_s'] += dt;
        t.max_speed = Math.max(t.max_speed, spd); t.max_rpm = Math.max(t.max_rpm, rpm);
      }
      const vals = { VBAT: this.state.connection.voltage };
      if (rate != null) { vals.FUEL_LH = rate; vals.KML = spd > 2 && rate > 0.05 ? Math.min(99.9, spd / rate) : null; }
      if (t.fuel_l > 0.02 && t.km > 0.1) { vals.KML_AVG = t.km / t.fuel_l; vals.L100_AVG = t.fuel_l / t.km * 100; }
      Object.assign(vals, { TRIP_KM: t.km, TRIP_L: t.fuel_l, TRIP_COST: t.fuel_l * this.cfg.fuel_price });
      const moving = t.drive_s + t.idle_s; if (moving > 10) vals.AVG_SPD = t.km / (moving / 3600);
      for (const [k, v] of Object.entries(vals)) if (v != null) this.store(k, VIRTUAL[k], v, 'calc');
      this.state.trip = Object.assign({}, t, { source: src, rate });
      if (now - this.tHist >= 1) {
        this.tHist = now;
        for (const [k, it] of Object.entries(live)) if (!it.text && now - it.ts < 5) { const a = this.hist[k] = this.hist[k] || []; a.push([Math.round(now * 10) / 10, it.value]); if (a.length > 3600) a.shift(); }
      }
      if (now - this.tSave > 15 && !this.state.demo) { this.tSave = now; ls.set('obdTrip', t); }
    }

    // --- demo (simulated car, also handy for design work on GitHub Pages)
    async runDemo() {
      const tripBackup = this.trip; this.trip = newTrip();
      Object.assign(this.state.connection, { status: 'connected', message: 'Mode demo (simulasi)', port: 'DEMO', adapter: 'ELM327 (simulasi)', protocol: PROTOS[6], protocol_code: '6', voltage: 14.1, multi_pid: true, ecus: [{ id: '7E9', name: 'Transmisi (TCM)', pids: 16 }] });
      this.state.supported = { '7E9': ['01', '04', '05', '0C', '0D', '11', '1C', '1F', '20', '21', '40', '41', '42', '45', '47', '51'] };
      this.state.vehicle = { vin: null, ecu_names: { '7E9': 'TCM-TransmisCtrl' }, calibration: 'DEMO' };
      let dtcs = ['P0301', 'P0171'];
      const putDtc = () => { this.state.dtc = { stored: dtcs.map(c => Object.assign(describeDtc(c), { ecu: '7E8', ecu_name: 'Engine (ECM)', status: 'stored' })), pending: [], permanent: [], freeze_frame: null, last_read: Date.now() / 1000 }; this.monitors([dtcs.length ? 0x80 | dtcs.length : 0, 0x04, 0, 0]); };
      putDtc();
      this.store('1C', PIDS[0x1C], 'JOBD, EOBD + OBD-II', '7E9'); this.store('51', PIDS[0x51], 'Bensin', '7E9');
      const t0 = Date.now(); let coolant = 40, frames = 0, tRate = Date.now();
      try {
        while (this.running) {
          while (this.reqs.length) { const r = this.reqs.shift(); if (r.op === 'clear') dtcs = []; putDtc(); r.resolve({ ok: true, message: r.op === 'clear' ? 'Kode error dihapus (demo)' : 'Dibaca ulang (demo)' }); }
          const t = (Date.now() - t0) / 1000, ph = (Math.sin(t / 6) + 1) / 2, burst = Math.max(0, Math.sin(t / 2.3)) ** 3;
          const thr = Math.min(100, 6 + 60 * ph * burst + Math.random() * 3), rpm = 775 + 4800 * ph * (0.4 + 0.6 * burst) + (Math.random() - .5) * 60;
          coolant = Math.min(88 + 3 * Math.sin(t / 20), coolant + 0.2);
          const v = { 0x0C: rpm, 0x0D: Math.max(0, 110 * ph + Math.random() - .5), 0x11: thr, 0x45: thr * .9, 0x47: thr * .95, 0x04: 20 + 70 * thr / 100, 0x05: coolant, 0x42: 13.9 + Math.random() * .2, 0x1F: t, 0x21: 0 };
          for (const [p, val] of Object.entries(v)) this.store(h2(+p), PIDS[p], val, '7E9');
          this.state.connection.voltage = Math.round((14 + Math.random() * .2) * 10) / 10;
          if (++frames && Date.now() - tRate > 2000) { this.state.stats.hz = Math.round(frames / ((Date.now() - tRate) / 1000) * 10) / 10; frames = 0; tRate = Date.now(); }
          this.derive(); this.state.stats.updated = Date.now() / 1000;
          await sleep(150);
        }
      } finally { this.trip = tripBackup; }
    }
  }

  window.OBDLocalEngine = LocalEngine;
  window.OBD_CAPS = { ble: !!navigator.bluetooth, serial: !!navigator.serial };
})();
