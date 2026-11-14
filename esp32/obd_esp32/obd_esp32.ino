/*
  OBD-II dashboard on ESP32 (starter / prototype - NOT yet tested on the car)

  ESP32 (classic, e.g. ESP32-WROOM DevKit or ESP32-2432S028 "CYD")  --Bluetooth SPP-->  ELM327
  iPhone (Personal Hotspot ON)  <--WiFi--  ESP32 joins the hotspot  ->  Safari: http://obd.local/?drive=1
  Fallback when the hotspot is off: ESP32 makes its own WiFi "OBD-Dashboard" -> http://192.168.4.1/?drive=1
  (same index.html as the laptop version)

  IMPORTANT: Bluetooth Classic SPP only exists on the original ESP32.
             ESP32-S3 / C3 / C6 do NOT support it (use a BLE ELM327 or a CAN transceiver instead).

  Arduino IDE setup:
    - Board package: "esp32" by Espressif (Boards Manager)
    - Partition scheme: one with SPIFFS/LittleFS (e.g. "Default 4MB with spiffs")
    - Upload ../../index.html to LittleFS (tool: "ESP32 LittleFS Data Upload", put it in data/index.html)

  The JSON produced by /api/state follows the same schema as obd_server.py, so the
  web dashboard works unchanged (it falls back to polling when /api/stream is absent).
*/
#include <BluetoothSerial.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <ESPmDNS.h>

// ---- settings --------------------------------------------------------------
uint8_t ELM_MAC[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};   // GANTI: MAC address adapter ELM327 kamu
const char *ELM_PIN = "1234";                                 // usual ELM327 PIN
const char *HOTSPOT_SSID = "iPhone";                          // name of your iPhone Personal Hotspot
const char *HOTSPOT_PASS = "ganti-password-hotspot";
const char *AP_SSID = "OBD-Dashboard";
const char *AP_PASS = "xtrail2015";                           // min 8 chars
const float DISPLACEMENT_L = 2.5, VE = 0.85, AFR = 14.7, FUEL_DENSITY = 745, CALIBRATION = 1.0;

BluetoothSerial bt;
WebServer web(80);

struct Pid { uint8_t pid; const char *key, *label, *unit, *group; uint8_t n; float lo, hi; float value; uint32_t ts; bool ok; };
// PIDs that the X-Trail T32 (ECU 7E9) answers. Extend as needed.
Pid pids[] = {
  {0x0C, "0C", "Putaran mesin", "rpm", "engine", 2, 0, 16383},
  {0x0D, "0D", "Kecepatan", "km/h", "engine", 1, 0, 255},
  {0x05, "05", "Suhu coolant", "\xC2\xB0" "C", "temp", 1, -40, 215},
  {0x04, "04", "Beban mesin (calculated load)", "%", "engine", 1, 0, 100},
  {0x11, "11", "Posisi throttle", "%", "throttle", 1, 0, 100},
  {0x45, "45", "Posisi throttle relatif", "%", "throttle", 1, 0, 100},
  {0x47, "47", "Posisi throttle B (absolut)", "%", "throttle", 1, 0, 100},
  {0x42, "42", "Tegangan modul kontrol (ECU)", "V", "electrical", 2, 0, 65.5},
  {0x1F, "1F", "Waktu sejak mesin hidup", "s", "time", 2, 0, 65535},
};
const int NP = sizeof(pids) / sizeof(pids[0]);

bool elmOk = false;
float voltage = NAN, fuelLh = 0, tripKm = 0, tripL = 0;
uint32_t lastDerive = 0;
String dtcJson = "[]";

// ---- ELM327 ------------------------------------------------------------------
String elm(const String &cmd, uint32_t timeoutMs = 2000) {
  while (bt.available()) bt.read();
  bt.print(cmd + "\r");
  String out;
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (bt.available()) {
      char c = bt.read();
      if (c == '>') return out;
      out += c;
    }
    delay(2);
  }
  return out;  // timeout
}

bool hexBytes(const String &line, uint8_t *b, int &n) {  // "41 0C 1A F8" -> bytes
  n = 0;
  String s = line; s.replace(" ", ""); s.trim();
  if (s.length() < 4) return false;
  for (int i = 0; i + 1 < (int)s.length() && n < 16; i += 2) {
    char h[3] = {s[i], s[i + 1], 0};
    if (!isxdigit(h[0]) || !isxdigit(h[1])) return false;
    b[n++] = strtol(h, nullptr, 16);
  }
  return true;
}

float decode(uint8_t pid, uint8_t *d) {
  switch (pid) {
    case 0x0C: return (d[0] * 256 + d[1]) / 4.0;
    case 0x0D: return d[0];
    case 0x05: return d[0] - 40;
    case 0x04: case 0x11: case 0x45: case 0x47: return d[0] * 100.0 / 255;
    case 0x42: return (d[0] * 256 + d[1]) / 1000.0;
    case 0x1F: return d[0] * 256 + d[1];
  }
  return NAN;
}

void queryPid(Pid &p) {
  char cmd[6]; sprintf(cmd, "01%02X", p.pid);
  String r = elm(cmd, 1500);
  int start = 0;
  while (start < (int)r.length()) {            // response may contain several lines (2 ECUs)
    int end = r.indexOf('\r', start); if (end < 0) end = r.length();
    uint8_t b[16]; int n;
    if (hexBytes(r.substring(start, end), b, n) && n >= 2 + p.n && b[0] == 0x41 && b[1] == p.pid) {
      p.value = decode(p.pid, b + 2); p.ts = millis(); p.ok = true;
    }
    start = end + 1;
  }
}

void readDtcs() {  // Mode 03 (headers off: "43 01 33 00 00 00 00")
  String r = elm("03", 4000), out = "[";
  r.replace(" ", "");
  int idx = 0; bool first = true;
  while ((idx = r.indexOf("43", idx)) >= 0) {
    String body = r.substring(idx + 4);                          // skip "43" + count byte (CAN)
    int end = body.indexOf('\r'); if (end >= 0) body = body.substring(0, end);
    for (int i = 0; i + 3 < (int)body.length(); i += 4) {
      uint8_t a = strtol(body.substring(i, i + 2).c_str(), nullptr, 16), c = strtol(body.substring(i + 2, i + 4).c_str(), nullptr, 16);
      if (!a && !c) continue;
      char code[6]; sprintf(code, "%c%d%X%02X", "PCBU"[a >> 6], (a >> 4) & 3, a & 15, c);
      out += String(first ? "" : ",") + "{\"code\":\"" + code + "\",\"description\":\"Lihat daftar DTC\",\"system\":\"\",\"type\":\"\",\"severity\":\"medium\",\"ecu\":\"\",\"ecu_name\":\"ECU\",\"status\":\"stored\"}";
      first = false;
    }
    idx += 2;
  }
  dtcJson = out + "]";
}

bool connectElm() {
  bt.begin("ESP32-OBD", true);   // master mode
  bt.setPin(ELM_PIN);
  if (!bt.connect(ELM_MAC)) return false;
  for (const char *c : {"ATZ", "ATE0", "ATL0", "ATS1", "ATH0", "ATSP0"}) elm(c, 3000);
  elm("0100", 15000);            // protocol search
  readDtcs();
  return true;
}

// ---- fuel / trip -----------------------------------------------------------
Pid *find(const char *k) { for (auto &p : pids) if (!strcmp(p.key, k)) return &p; return nullptr; }
void derive() {
  uint32_t now = millis();
  float dt = lastDerive ? (now - lastDerive) / 1000.0 : 0; lastDerive = now;
  if (dt > 5) dt = 0;
  Pid *rpm = find("0C"), *load = find("04"), *spd = find("0D");
  if (!rpm->ok || !load->ok) return;
  float maf = load->value / 100 * DISPLACEMENT_L * 1.184 * VE * rpm->value / 120;   // g/s
  fuelLh = rpm->value < 300 ? 0 : maf / AFR * 3600 / FUEL_DENSITY * CALIBRATION;
  tripKm += spd->value * dt / 3600;
  tripL += fuelLh * dt / 3600;
}

// ---- web -------------------------------------------------------------------
void item(String &j, const char *key, const char *label, const char *unit, const char *group, float v, float lo, float hi, bool &first) {
  if (isnan(v)) return;
  j += String(first ? "" : ",") + "\"" + key + "\":{\"pid\":\"" + key + "\",\"label\":\"" + label + "\",\"unit\":\"" + unit +
       "\",\"group\":\"" + group + "\",\"text\":false,\"ecu\":\"7E9\",\"ts\":null" +   // no RTC: browser uses its own clock
       ",\"value\":" + String(v, 3) + ",\"seen_min\":" + String(v, 3) + ",\"seen_max\":" + String(v, 3) +
       ",\"min\":" + String(lo) + ",\"max\":" + String(hi) + "}";
  first = false;
}

void handleState() {
  String j = "{\"demo\":false,\"connection\":{\"status\":\"" + String(elmOk ? "connected" : "error") +
             "\",\"message\":\"" + (elmOk ? "Terhubung (ESP32)" : "ELM327 tidak terhubung") + "\",\"port\":\"ESP32-BT\",\"adapter\":\"ELM327\"," +
             "\"protocol\":\"auto\",\"voltage\":" + (isnan(voltage) ? String("null") : String(voltage, 1)) + ",\"ecus\":[],\"multi_pid\":false}," +
             "\"supported\":{},\"live\":{";
  bool first = true;
  for (auto &p : pids) if (p.ok) item(j, p.key, p.label, p.unit, p.group, p.value, p.lo, p.hi, first);
  item(j, "FUEL_LH", "Konsumsi BBM sesaat", "L/h", "trip", fuelLh, 0, 25, first);
  item(j, "TRIP_KM", "Jarak trip", "km", "trip", tripKm, 0, 9999, first);
  item(j, "TRIP_L", "BBM terpakai trip", "L", "trip", tripL, 0, 999, first);
  Pid *spd = find("0D");
  if (spd->ok && spd->value > 2 && fuelLh > 0.05) item(j, "KML", "Efisiensi sesaat", "km/L", "trip", min(99.9f, spd->value / fuelLh), 0, 40, first);
  j += "},\"monitors\":{\"mil\":false,\"dtc_count\":0,\"ignition\":null,\"items\":[]},";
  j += "\"dtc\":{\"stored\":" + dtcJson + ",\"pending\":[],\"permanent\":[],\"freeze_frame\":null,\"last_read\":null},";
  j += "\"vehicle\":{\"vin\":null,\"ecu_names\":{},\"calibration\":null},\"stats\":{\"hz\":0,\"updated\":null,\"errors\":0},";
  j += "\"config\":{\"vehicle\":\"Nissan X-Trail T32 2015\",\"displacement_l\":" + String(DISPLACEMENT_L) + ",\"fuel_price\":12500,\"calibration\":" + String(CALIBRATION) + ",\"tank_l\":60,\"redline\":6500},";
  j += "\"trip\":{\"km\":" + String(tripKm, 3) + ",\"fuel_l\":" + String(tripL, 3) + ",\"rate\":" + String(fuelLh, 3) + ",\"source\":\"estimasi load x RPM (ESP32)\",\"drive_s\":0,\"idle_s\":0,\"max_speed\":0,\"max_rpm\":0}}";
  web.send(200, "application/json", j);
}

void setup() {
  Serial.begin(115200);
  LittleFS.begin(true);
  // 1) join the iPhone hotspot (phone keeps its mobile internet), 2) else make our own access point
  WiFi.mode(WIFI_STA);
  WiFi.begin(HOTSPOT_SSID, HOTSPOT_PASS);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(250);
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("Joined hotspot %s -> http://%s/?drive=1\n", HOTSPOT_SSID, WiFi.localIP().toString().c_str());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("Own WiFi %s -> http://%s/?drive=1\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  }
  MDNS.begin("obd");  // http://obd.local
  // index.html, obd-engine.js, dtc-codes.js uploaded to LittleFS
  web.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  web.on("/api/state", handleState);
  web.on("/api/history", [] { web.send(200, "application/json", "{\"meta\":{},\"series\":{}}"); });
  web.onNotFound([] { web.send(404, "text/plain", "not found"); });
  web.begin();
  elmOk = connectElm();
  Serial.println(elmOk ? "ELM327 connected" : "ELM327 connect FAILED");
}

void loop() {
  web.handleClient();
  static int i = 0; static uint32_t tV = 0, tD = 0;
  if (!elmOk) { static uint32_t tR = 0; if (millis() - tR > 5000) { tR = millis(); elmOk = connectElm(); } return; }
  queryPid(pids[i]); i = (i + 1) % NP;     // one PID per loop keeps the web server responsive
  derive();
  if (millis() - tV > 2000) { tV = millis(); String r = elm("ATRV", 1000); voltage = r.toFloat(); }
  if (millis() - tD > 30000) { tD = millis(); readDtcs(); }
  if (!bt.connected()) elmOk = false;
}
