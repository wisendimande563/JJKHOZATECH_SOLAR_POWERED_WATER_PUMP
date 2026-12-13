#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

// ---------- Pins (analog inputs must be ADC1: ADC2 does not work with Wi-Fi) ----------
const int PIN_L1 = 34, PIN_L2 = 35, PIN_PRESS = 32, PIN_FLOW = 33, PIN_SUN = 36;
const int PIN_TRIP[2] = {27, 13};
const int PIN_PUMP[2] = {26, 16};
const int PIN_RESET = 17, PIN_ALARM_LED = 25, PIN_BUZZER = 14;
const int PIN_DEMAND = 39;   // water demand pot (auto tank model only)
const int PIN_MODE = 18;     // slide switch: toward pin 3 = AUTO tank model, other side = MANUAL pots

// ---------- Network (the dashboard is read-only: this code only publishes) ----------
const char* WIFI_SSID = "Wokwi-GUEST";
const char* WIFI_PASS = "";
const char* MQTT_HOST = "broker.hivemq.com";
// CHANGE "yourname" (same name as before)
const char* TOPIC_DATA   = "lesedi2020/waterpump/data";
const char* TOPIC_STATUS = "lesedi2020/waterpump/status";

WiFiClient wifi;
PubSubClient mqtt(wifi);

// ---------- Design values (from your documents) ----------
const float PV_KWP = 9.9, SYS_EFF = 0.95, INV_EFF = 0.97;
const float PUMP_KW_IN = 6.17;            // 5.5 kW / 0.892 per pump
const float VMP = 471.9, VOC = 566.5;     // array, 11S
const float FEEDER_V = 400.0, PF = 0.9;
const float MIN_SUN = 200.0;              // W/m2 needed before pumps may run
const float LOW_WARN = 20, HIGH_WARN = 90, CRIT_HIGH = 95;
const float START_LEVEL = 30, STOP_LEVEL = 90;
const float PRESS_MAX_BAR = 10.0, FLOW_MAX = 15.0;
const float LOW_PRESS = 2.0, PRESS_DROP = 1.5;
const float HIGH_FLOW = 14.0, MIN_FLOW = 1.0, LEAK_FLOW = 0.5;

// ---------- Automatic tank model ----------
const float TIME_SCALE = 180.0;   // 1 real second = 3 simulated minutes (change to speed up or slow down)
const float TANK_M3 = 25.0;
const float Q_PUMP_RATED = 6.25;  // m3/h per pump at full power (2 pumps fill 50 m3 in 4 h)
bool autoModel = false;
float vol[2] = {12.5, 12.5}, modelFlow = 0, demand = 0;

// ---------- Live readings ----------
float L1 = 50, L2 = 50, PRESS, FLOW, SUN, prevPress = 0;
bool ok[4] = {true, true, true, true};    // L1, L2, pressure, flow signal healthy
enum PState { P_STOP, P_RUN, P_TRIP, P_NOSUN };
const char* PST_NAME[] = {"STOP", "RUN", "TRIP", "NOSUN"};
PState pst[2] = {P_STOP, P_STOP};
int nRun = 0;
bool callRun = false;
float pKw[2], fV[2], fI[2], fKwh[2] = {0, 0};
float pAvail = 0, pvV = 0, pvI = 0, pvKw = 0, acKw = 0;
const char* invState = "STANDBY";

// ---------- Alarms ----------
struct Alarm {
  const char* name;
  char sev;                 // 'C' critical, 'W' warning
  bool active = false;
  bool latched = false;
  unsigned long since = 0;
  char detail[140] = "";    // trigger text + readings at the moment it was raised
};
enum { A_LOW, A_HIGH, A_CRIT, A_LOWP, A_PDROP, A_NOFLOW, A_HIFLOW, A_LEAK,
       A_TRIP1, A_TRIP2, A_SENS, A_COUNT };
Alarm alarms[A_COUNT] = {
  {"Low tank level", 'W'}, {"High tank level", 'W'}, {"Tank overflow risk", 'C'},
  {"Low pipeline pressure", 'W'}, {"Sudden pressure drop", 'C'},
  {"No flow while pumping", 'C'}, {"High flow", 'W'}, {"Flow with pumps stopped", 'W'},
  {"Pump 1 trip", 'C'}, {"Pump 2 trip", 'C'}, {"Sensor fault", 'W'}
};

void snapshot(Alarm &a, const char* trig) {
  snprintf(a.detail, sizeof(a.detail),
           "%s | T1 %.0f%% T2 %.0f%% | %.1f bar | %.1f m3/h | Sun %.0f W/m2 | P1 %s P2 %s",
           trig, L1, L2, PRESS, FLOW, SUN, PST_NAME[pst[0]], PST_NAME[pst[1]]);
}

void evalAlarm(int id, bool cond, unsigned long delayMs, bool latch, const char* trig) {
  Alarm &a = alarms[id];
  if (cond) {
    if (a.since == 0) a.since = millis();
    if (!a.active && millis() - a.since >= delayMs) {
      a.active = true;
      if (latch) a.latched = true;
      snapshot(a, trig);
      Serial.printf("ALARM: %s -> %s\n", a.name, a.detail);
    }
  } else {
    a.since = 0;
    a.active = false;       // latched flag stays until the reset button is pressed
  }
}

// ---------- Sensor layer: 4-20 mA simulation ----------
// Pot 0..100% = 0..20 mA. Below 3.8 mA = broken wire = sensor fault.
bool readLoop(int pin, float fullScale, float &value) {
  float mA = analogRead(pin) / 4095.0f * 20.0f;
  value = constrain((mA - 4.0f) / 16.0f * fullScale, 0.0f, fullScale);
  return mA >= 3.8f;
}

// ---------- Comms ----------
void connectNetwork() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi: waiting to connect...");
    return;
  }
  if (!mqtt.connected()) {
    String id = "esp32-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    Serial.print("MQTT: connecting... ");
    // Last will: the broker announces "offline" if the gateway disappears
    if (mqtt.connect(id.c_str(), nullptr, nullptr, TOPIC_STATUS, 0, true, "offline")) {
      mqtt.publish(TOPIC_STATUS, "online", true);
      Serial.println("OK");
    } else {
      Serial.printf("failed, rc=%d\n", mqtt.state());
    }
  }
}

float r1(float x) { return roundf(x * 10.0f) / 10.0f; }
float r2(float x) { return roundf(x * 100.0f) / 100.0f; }

void publishData() {
  JsonDocument doc;
  doc["up"] = millis() / 1000;
  doc["mode"] = autoModel ? "AUTO" : "MANUAL";
  doc["dem"] = r1(demand);
  doc["sun"] = r1(SUN); doc["avail"] = r2(pAvail);
  doc["pvv"] = r1(pvV); doc["pvi"] = r1(pvI); doc["pvkw"] = r2(pvKw);
  doc["ackw"] = r2(acKw); doc["inv"] = invState;
  doc["l1"] = r1(L1); doc["l2"] = r1(L2);
  doc["press"] = r2(PRESS); doc["flow"] = r2(FLOW);
  JsonObject s = doc["sens"].to<JsonObject>();
  s["l1"] = ok[0]; s["l2"] = ok[1]; s["p"] = ok[2]; s["f"] = ok[3];
  for (int i = 0; i < 2; i++) {
    JsonObject p = doc[i == 0 ? "p1" : "p2"].to<JsonObject>();
    p["st"] = PST_NAME[pst[i]]; p["kw"] = r2(pKw[i]);
    p["v"] = r1(fV[i]); p["i"] = r1(fI[i]); p["kwh"] = r2(fKwh[i]);
  }
  JsonArray arr = doc["alarms"].to<JsonArray>();
  for (auto &a : alarms) {
    if (!a.active && !a.latched) continue;
    JsonObject o = arr.add<JsonObject>();
    o["n"] = a.name; o["s"] = String(a.sev); o["d"] = a.detail;
    o["act"] = a.active;
  }
  static char buf[3072];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_DATA, (const uint8_t*)buf, n);
}

// ---------- Main ----------
unsigned long lastPublish = 0, lastNetTry = 0, lastLoop = 0;

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 2; i++) {
    pinMode(PIN_PUMP[i], OUTPUT);
    pinMode(PIN_TRIP[i], INPUT_PULLUP);
  }
  pinMode(PIN_RESET, INPUT_PULLUP);
  pinMode(PIN_MODE, INPUT_PULLUP);
  pinMode(PIN_ALARM_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  mqtt.setServer(MQTT_HOST, 1883);
  mqtt.setBufferSize(3072);
  mqtt.setKeepAlive(60);
  WiFi.begin(WIFI_SSID, WIFI_PASS, 6);
}

void loop() {
  mqtt.loop();
  if (millis() - lastNetTry > 5000) { lastNetTry = millis(); connectNetwork(); }
  if (millis() - lastLoop < 500) return;     // control cycle: 2 Hz
  float dtH = (millis() - lastLoop) / 3600000.0f;
  lastLoop = millis();

  // --- Mode switch ---
  bool wasAuto = autoModel;
  autoModel = (digitalRead(PIN_MODE) == LOW);
  if (autoModel != wasAuto) Serial.println(autoModel ? "MODE: AUTO tank model" : "MODE: MANUAL (level pots)");
  float simH = dtH * (autoModel ? TIME_SCALE : 1.0f);   // simulated hours this cycle

  // --- Read inputs ---
  ok[2] = readLoop(PIN_PRESS, PRESS_MAX_BAR, PRESS);
  if (autoModel) {
    if (!wasAuto) { vol[0] = L1 / 100.0f * TANK_M3; vol[1] = L2 / 100.0f * TANK_M3; }  // start from current levels
    L1 = vol[0] / TANK_M3 * 100.0f;
    L2 = vol[1] / TANK_M3 * 100.0f;
    FLOW = modelFlow;
    ok[0] = ok[1] = ok[3] = true;
    demand = analogRead(PIN_DEMAND) / 4095.0f * 10.0f;   // m3/h drawn by the plant
  } else {
    ok[0] = readLoop(PIN_L1, 100.0f, L1);
    ok[1] = readLoop(PIN_L2, 100.0f, L2);
    ok[3] = readLoop(PIN_FLOW, FLOW_MAX, FLOW);
    demand = 0;
  }
  SUN = analogRead(PIN_SUN) / 4095.0f * 1000.0f;           // W/m2

  int nValid = 0; float sum = 0;
  if (ok[0]) { sum += L1; nValid++; }
  if (ok[1]) { sum += L2; nValid++; }
  float avg = nValid ? sum / nValid : 0;
  bool lvl = nValid > 0;

  // Local reset button clears latched alarms whose condition has gone
  if (digitalRead(PIN_RESET) == LOW)
    for (auto &a : alarms) if (!a.active) a.latched = false;

  // --- Trigger texts (used only when an alarm is raised) ---
  char t[A_COUNT][60];
  snprintf(t[A_LOW],    60, "Avg level %.0f%% below %.0f%%", avg, LOW_WARN);
  snprintf(t[A_HIGH],   60, "Avg level %.0f%% above %.0f%%", avg, HIGH_WARN);
  snprintf(t[A_CRIT],   60, "Avg level %.0f%% above %.0f%%", avg, CRIT_HIGH);
  snprintf(t[A_LOWP],   60, "Pressure %.1f bar below %.1f bar", PRESS, LOW_PRESS);
  snprintf(t[A_PDROP],  60, "Pressure fell %.1f bar in 0.5 s (limit %.1f)", prevPress - PRESS, PRESS_DROP);
  snprintf(t[A_NOFLOW], 60, "Flow %.1f m3/h below %.1f with pumps on", FLOW, MIN_FLOW);
  snprintf(t[A_HIFLOW], 60, "Flow %.1f m3/h above %.1f", FLOW, HIGH_FLOW);
  snprintf(t[A_LEAK],   60, "Flow %.1f m3/h with both pumps stopped", FLOW);
  snprintf(t[A_TRIP1],  60, "Pump 1 trip signal received");
  snprintf(t[A_TRIP2],  60, "Pump 2 trip signal received");
  snprintf(t[A_SENS],   60, "4-20 mA signal lost:%s%s%s%s",
           ok[0] ? "" : " Tank1", ok[1] ? "" : " Tank2", ok[2] ? "" : " Pressure", ok[3] ? "" : " Flow");

  // --- Alarms (condition, delay, latch) ---
  evalAlarm(A_LOW,    lvl && avg < LOW_WARN,  2000, false, t[A_LOW]);
  evalAlarm(A_HIGH,   lvl && avg > HIGH_WARN, 2000, false, t[A_HIGH]);
  evalAlarm(A_CRIT,   lvl && avg > CRIT_HIGH, 0,    true,  t[A_CRIT]);
  evalAlarm(A_LOWP,   ok[2] && nRun > 0 && PRESS < LOW_PRESS, 3000, false, t[A_LOWP]);
  evalAlarm(A_PDROP,  ok[2] && nRun > 0 && (prevPress - PRESS) > PRESS_DROP, 0, true, t[A_PDROP]);
  evalAlarm(A_NOFLOW, ok[3] && nRun > 0 && FLOW < MIN_FLOW, 5000, true, t[A_NOFLOW]);
  evalAlarm(A_HIFLOW, ok[3] && FLOW > HIGH_FLOW, 3000, false, t[A_HIFLOW]);
  evalAlarm(A_LEAK,   ok[3] && nRun == 0 && FLOW > LEAK_FLOW, 5000, false, t[A_LEAK]);
  evalAlarm(A_TRIP1,  digitalRead(PIN_TRIP[0]) == LOW, 0, true, t[A_TRIP1]);
  evalAlarm(A_TRIP2,  digitalRead(PIN_TRIP[1]) == LOW, 0, true, t[A_TRIP2]);
  evalAlarm(A_SENS,   !(ok[0] && ok[1] && ok[2] && ok[3]), 1000, false, t[A_SENS]);
  if (ok[2]) prevPress = PRESS;

  // --- Control: safety first ---
  bool sunOK = SUN >= MIN_SUN;
  if (!lvl || alarms[A_CRIT].latched) callRun = false;     // fail-safe: no level = no pumping
  else if (avg < START_LEVEL) callRun = true;
  else if (avg > STOP_LEVEL)  callRun = false;

  nRun = 0;
  for (int i = 0; i < 2; i++) {
    if (alarms[A_TRIP1 + i].latched) pst[i] = P_TRIP;
    else if (callRun && !sunOK)      pst[i] = P_NOSUN;
    else if (callRun)                pst[i] = P_RUN;
    else                             pst[i] = P_STOP;
    digitalWrite(PIN_PUMP[i], pst[i] == P_RUN);
    if (pst[i] == P_RUN) nRun++;
  }

  // --- Solar and electrical model (driven by the sunlight pot) ---
  pAvail = PV_KWP * SYS_EFF * SUN / 1000.0f;               // kW DC available
  acKw = nRun ? min(nRun * PUMP_KW_IN, pAvail * INV_EFF) : 0;
  pvKw = acKw / INV_EFF;
  float sunFactor = 0.88f + 0.12f * min(SUN, 1000.0f) / 1000.0f;
  pvV = SUN < 20 ? 0 : (nRun ? VMP : VOC) * sunFactor;
  pvI = (nRun && pvV > 0) ? pvKw * 1000.0f / pvV : 0;
  invState = !sunOK ? "STANDBY" : (nRun ? "RUNNING" : "IDLE");
  for (int i = 0; i < 2; i++) {
    pKw[i] = (pst[i] == P_RUN) ? acKw / nRun : 0;
    fV[i] = pKw[i] > 0 ? FEEDER_V + random(-20, 21) / 10.0f : 0;
    fI[i] = fV[i] > 0 ? pKw[i] * 1000.0f / (1.732f * fV[i] * PF) : 0;
    fKwh[i] += pKw[i] * simH;
  }

  // --- Automatic tank model: pumps fill the tanks, plant demand drains them ---
  if (autoModel) {
    float q = 0;
    for (int i = 0; i < 2; i++)
      if (pst[i] == P_RUN) q += Q_PUMP_RATED * cbrtf(pKw[i] / PUMP_KW_IN);   // affinity law: Q ~ speed, P ~ speed^3
    modelFlow = q;
    float dV = (q - demand) * simH / 2.0f;                                   // split between the two tanks
    for (int k = 0; k < 2; k++) vol[k] = constrain(vol[k] + dV, 0.0f, TANK_M3);
  } else {
    modelFlow = 0;
  }

  // --- Indications ---
  bool any = false, crit = false;
  for (auto &a : alarms) if (a.active || a.latched) { any = true; if (a.sev == 'C') crit = true; }
  digitalWrite(PIN_ALARM_LED, any);
  if (crit) tone(PIN_BUZZER, 2000); else noTone(PIN_BUZZER);

  // --- Publish every 2 s ---
  if (mqtt.connected() && millis() - lastPublish > 2000) {
    lastPublish = millis();
    publishData();
  }
  Serial.printf("%s T1=%.0f T2=%.0f P=%.1f Q=%.1f Sun=%.0f P1=%s P2=%s\n",
                autoModel ? "AUTO" : "MAN", L1, L2, PRESS, FLOW, SUN, PST_NAME[pst[0]], PST_NAME[pst[1]]);
}