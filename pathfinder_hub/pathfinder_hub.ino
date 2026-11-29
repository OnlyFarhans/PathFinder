// =============================================================
// PATHFINDER — Board #1: SENSOR HUB
// Reads all corridor sensors + the flame sensor, then broadcasts
// the building state to boards #2 and #3 over ESP-NOW.
//
// Tabs in this sketch: pathfinder_hub.ino, protocol.h
//
// Serial Monitor (115200, "No line ending") commands — demo backup:
//   1-6  force-block a corridor  (1 Exit A, 2 NW, 3 NE, 4 SW, 5 SE, 6 Exit B)
//   f    force fire near J2
//   c    clear all forced blocks
//   r    raw sensor printout on/off (for calibration)
//
// Laser tripwire: the hub blinks the laser (GPIO 17) and reads the
// photoresistor (GPIO 1) with the laser ON and OFF. If the two readings
// barely differ, the beam is not reaching the sensor -> NW blocked.
// This works in any room lighting, so no threshold to re-tune.
// =============================================================
#include "protocol.h"

// ================= SENSOR CONFIGURATION =================
// Fill activeLow from your sensor test table:
//   activeLow = true  -> the sensor reads LOW when triggered
//   activeLow = false -> the sensor reads HIGH when triggered
// Set enabled = false for any sensor that is not wired yet.
const int FIRE_INPUT = -1;

struct DSensor { const char* name; int pin; bool activeLow; int edge; bool enabled; };
DSensor SENSORS[] = {
  // name                    pin  activeLow  corridor     enabled
  {"Avoid (Exit A)",          4,  true,     E_EXIT_A,    true},   // idle HIGH
  {"Hall (NE)",               5,  true,      E_NE,        true},   // idle HIGH
  {"Mini reed (SW)",          6,  true,      E_SW,        true},   // idle HIGH
  {"Linear Hall D0 (SE)",     7,  false,     E_SE,        true},   // idle LOW
  {"Light block (Exit B)",   15,  false,      E_EXIT_B,    true},   // idle LOW
  {"Flame D0 (fire J2)",     16,  false,     FIRE_INPUT,  true},   // idle LOW
};
const int NUM_S = sizeof(SENSORS) / sizeof(SENSORS[0]);

// Laser tripwire on the NW corridor (laser emitter + photoresistor)
const bool     PHOTO_ENABLED  = false;
const int      PHOTO_PIN      = 1;     // photoresistor S: must be GPIO 1, 2 or 8 (ADC1)
const int      LASER_PIN      = 17;    // laser emitter S
const int      LASER_MIN_DIFF = 150;   // laser ON vs OFF must differ by at least this, else beam blocked
const uint32_t LASER_ON_MS    = 60;    // time the photoresistor gets to react to each laser state
const uint32_t LASER_OFF_MS   = 40;

// Alarm buzzer
const bool BUZZER_ENABLED    = true;
const int  BUZZER_PIN        = 18;
const bool BUZZER_ACTIVE_LOW = false;

const uint32_t CONFIRM_MS = 300;   // a change must hold this long (stops flicker)
const uint32_t SEND_MS    = 100;   // broadcast 10 times per second
// =========================================================

const int NUM_IN = NUM_S + 1;      // + photoresistor
bool     stable[NUM_IN], rawPrev[NUM_IN];
uint32_t changedAt[NUM_IN];
uint8_t  forcedBlocked = 0;
bool     forcedFire = false, rawMode = false;
uint32_t seq = 0, lastSend = 0, lastRaw = 0;

// Laser blink state: alternates ON and OFF, reading the photoresistor at the end of each
bool     laserOn = true, beamBlocked = false;
uint32_t laserT = 0;
int      litVal = 0, darkVal = 0;

void updateLaser(uint32_t now) {
  if (!PHOTO_ENABLED) return;
  if (laserOn && now - laserT >= LASER_ON_MS) {
    litVal = analogRead(PHOTO_PIN);           // reading with the beam on the sensor
    digitalWrite(LASER_PIN, LOW); laserOn = false; laserT = now;
  } else if (!laserOn && now - laserT >= LASER_OFF_MS) {
    darkVal = analogRead(PHOTO_PIN);          // reading with room light only
    digitalWrite(LASER_PIN, HIGH); laserOn = true; laserT = now;
    beamBlocked = abs(litVal - darkVal) < LASER_MIN_DIFF;
  }
}
bool     radioOk = false;
const uint8_t PF_BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};   // send straight to the broadcast address

bool readRaw(int i) {
  if (i < NUM_S) {
    if (!SENSORS[i].enabled) return false;
    int v = digitalRead(SENSORS[i].pin);
    return SENSORS[i].activeLow ? (v == LOW) : (v == HIGH);
  }
  if (!PHOTO_ENABLED) return false;
  return beamBlocked;
}

const char* inputName(int i) { return i < NUM_S ? SENSORS[i].name : "Laser tripwire (NW)"; }

PfMsg buildMsg() {
  PfMsg m = {};
  m.magic = PF_MAGIC;
  for (int i = 0; i < NUM_S; i++) {
    if (!stable[i]) continue;
    if (SENSORS[i].edge == FIRE_INPUT) m.fire = 1;
    else m.blocked |= (1 << SENSORS[i].edge);
  }
  if (stable[NUM_S]) m.blocked |= (1 << E_NW);
  m.blocked |= forcedBlocked;
  if (forcedFire) m.fire = 1;
  return m;
}

void sendState(PfMsg& m) {
  m.seq = ++seq;
  if (radioOk) esp_now_send(PF_BCAST, (const uint8_t*)&m, sizeof(m));  // nullptr = all peers (broadcast)
}

void printState(const PfMsg& m) {
  const char* names[PF_NUM_EDGES] = {"ExitA", "NW", "NE", "SW", "SE", "ExitB"};
  Serial.print("[STATE] blocked: ");
  bool any = false;
  for (int e = 0; e < PF_NUM_EDGES; e++)
    if (m.blocked & (1 << e)) { Serial.printf("%s ", names[e]); any = true; }
  if (!any) Serial.print("none ");
  Serial.printf("| fire: %s\n", m.fire ? "YES" : "no");
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= '1' && c <= '6') {
      forcedBlocked ^= (1 << (c - '1'));
      Serial.printf("[CMD] forced corridor %c %s\n", c, (forcedBlocked & (1 << (c - '1'))) ? "BLOCKED" : "cleared");
    } else if (c == 'f') {
      forcedFire = !forcedFire;
      Serial.printf("[CMD] forced fire %s\n", forcedFire ? "ON" : "off");
    } else if (c == 'c') {
      forcedBlocked = 0; forcedFire = false;
      Serial.println("[CMD] all forced blocks cleared");
    } else if (c == 'r') {
      rawMode = !rawMode;
      Serial.printf("[CMD] raw mode %s\n", rawMode ? "ON" : "off");
    } else continue;
    PfMsg m = buildMsg(); sendState(m); printState(m);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nPATHFINDER board #1 — sensor hub");

  for (int i = 0; i < NUM_S; i++)
    pinMode(SENSORS[i].pin, SENSORS[i].activeLow ? INPUT_PULLUP : INPUT_PULLDOWN);
  if (PHOTO_ENABLED) { pinMode(LASER_PIN, OUTPUT); digitalWrite(LASER_PIN, HIGH); laserT = millis(); }
  if (BUZZER_ENABLED) { pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LOW ? HIGH : LOW); }
  for (int i = 0; i < NUM_IN; i++) { stable[i] = rawPrev[i] = false; changedAt[i] = 0; }

  radioOk = pfRadioBegin();
  Serial.println(radioOk ? "ESP-NOW ready (broadcast)" : "ESP-NOW FAILED to start");
  pfStatus(0, radioOk ? 20 : 0, radioOk ? 0 : 20);
}

void loop() {
  uint32_t now = millis();
  bool changed = false;
  updateLaser(now);

  for (int i = 0; i < NUM_IN; i++) {
    bool raw = readRaw(i);
    if (raw != rawPrev[i]) { rawPrev[i] = raw; changedAt[i] = now; }
    if (raw != stable[i] && now - changedAt[i] >= CONFIRM_MS) {
      stable[i] = raw;
      changed = true;
      Serial.printf("[%lu ms] %s -> %s\n", (unsigned long)now, inputName(i), raw ? "TRIGGERED" : "clear");
    }
  }

  handleSerial();

  PfMsg m = buildMsg();
  if (changed) { sendState(m); printState(m); lastSend = now; }
  else if (now - lastSend >= SEND_MS) { sendState(m); lastSend = now; }

  // Status LED: green = all clear, amber = something blocked, red = fire
  if (m.fire)         pfStatus(30, 0, 0);
  else if (m.blocked) pfStatus(25, 12, 0);
  else                pfStatus(0, 20, 0);

  // Buzzer beeps while fire is detected
  if (BUZZER_ENABLED) {
    bool on = m.fire && ((now / 300) % 2 == 0);
    digitalWrite(BUZZER_PIN, (on != BUZZER_ACTIVE_LOW) ? HIGH : LOW);
  }

  if (rawMode && now - lastRaw >= 500) {
    lastRaw = now;
    Serial.println("---- raw ----");
    for (int i = 0; i < NUM_S; i++)
      Serial.printf("%-22s GPIO%-2d : %s\n", SENSORS[i].name, SENSORS[i].pin, digitalRead(SENSORS[i].pin) ? "HIGH" : "LOW");
    Serial.printf("%-22s GPIO%-2d : laser ON %d | OFF %d | diff %d (needs %d) -> %s\n", "Laser tripwire (NW)", PHOTO_PIN,
                  litVal, darkVal, abs(litVal - darkVal), LASER_MIN_DIFF, beamBlocked ? "BLOCKED" : "beam OK");
  }
  delay(10);
}