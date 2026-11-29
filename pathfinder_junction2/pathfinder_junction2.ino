// =============================================================
// PATHFINDER — Boards #2 and #3: JUNCTION SIGNS
// Receives the building state from the sensor hub, runs Dijkstra
// and lights the arrow LEDs for two junctions.
//
// Tabs in this sketch: pathfinder_junction.ino, protocol.h, routing.h
//
// >>> Set BOARD_ID before uploading:  2 = J1 + J2,  3 = J4 + J3 <<<
// =============================================================
#define BOARD_ID 3

#include "protocol.h"
#include "routing.h"

// Each board drives two junction signs ("slots").
// Slot A: GPIO 9, 10, 11 arrows + 12 red.  Slot B: GPIO 15, 16 arrows + 17 red.
struct Slot { int junction; int n; int neighbour[3]; int pin[3]; int redPin; };

#if BOARD_ID == 2
Slot SLOTS[2] = {
  {J1, 3, {EXIT_A, J2, J3}, {9, 10, 11}, 12},
  {J2, 2, {J1, J4, -1},     {15, 16, -1}, 17},
};
#elif BOARD_ID == 3
Slot SLOTS[2] = {
  {J4, 3, {EXIT_B, J2, J3}, {9, 10, 11}, 12},
  {J3, 2, {J1, J4, -1},     {15, 16, -1}, 17},
};
#else
#error "BOARD_ID must be 2 or 3"
#endif

const uint32_t HUB_TIMEOUT_MS = 3000;   // no message for this long = hub lost

volatile uint8_t  rxBlocked = 0, rxFire = 0;
volatile uint32_t rxTime = 0, rxSeq = 0;
volatile bool     rxNew = false;

uint8_t  curBlocked = 0;
bool     curFire = false, hubSeen = false, hubLost = false;
uint16_t dist[NUM_NODES];
int      nextHop[NUM_NODES];
int      shownHop[NUM_NODES];

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
#else
void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
#endif
  if (len != sizeof(PfMsg)) return;
  PfMsg m;
  memcpy(&m, data, sizeof(m));
  if (m.magic != PF_MAGIC) return;
  rxBlocked = m.blocked;
  rxFire = m.fire;
  rxSeq = m.seq;
  rxTime = millis();
  rxNew = true;
}

// Evacuation mode: while fire is detected, active arrows FLASH and J2 shows its red hazard light
const uint32_t FIRE_FLASH_MS = 250;
bool flashOn = true;

void updateSigns() {
  for (int s = 0; s < 2; s++) {
    const Slot& sl = SLOTS[s];
    bool arrowsOn = !curFire || flashOn;                       // flash arrows during fire
    for (int i = 0; i < sl.n; i++)
      digitalWrite(sl.pin[i], (nextHop[sl.junction] == sl.neighbour[i] && arrowsOn) ? HIGH : LOW);
    bool red = nextHop[sl.junction] < 0                        // no route at all
            || (curFire && sl.junction == J2);                 // fire hazard at J2
    digitalWrite(sl.redPin, red ? HIGH : LOW);
  }
}

void printRoutes() {
  Serial.printf("---- Routes (blocked mask 0x%02X, fire %s) ----\n", curBlocked, curFire ? "YES" : "no");
  for (int j = J1; j <= J4; j++) {
    bool mine = (j == SLOTS[0].junction || j == SLOTS[1].junction);
    if (nextHop[j] < 0) { Serial.printf("  %s%s : NO ROUTE (red)\n", NODE_NAMES[j], mine ? "*" : " "); continue; }
    Serial.printf("  %s%s : go to %-5s | path ", NODE_NAMES[j], mine ? "*" : " ", NODE_NAMES[nextHop[j]]);
    int n = j, guard = 0;
    while (n >= 0 && n != EXIT_A && n != EXIT_B && guard++ < 8) { Serial.printf("%s > ", NODE_NAMES[n]); n = nextHop[n]; }
    Serial.printf("%s (cost %u)\n", n >= 0 ? NODE_NAMES[n] : "?", dist[j]);
  }
  Serial.println("  (* = sign on this board)");
}

void recompute() {
  uint32_t t0 = micros();
  computeRoutes(curBlocked, curFire, dist, nextHop);
  updateSigns();
  bool changed = false;
  for (int j = 0; j < NUM_NODES; j++) if (shownHop[j] != nextHop[j]) { changed = true; shownHop[j] = nextHop[j]; }
  if (changed) {
    Serial.printf("[%lu ms] routes recomputed in %lu us\n", (unsigned long)millis(), (unsigned long)(micros() - t0));
    printRoutes();
  }
}

void ledSelfTest() {
  for (int s = 0; s < 2; s++) {
    int pins[4] = {SLOTS[s].pin[0], SLOTS[s].pin[1], SLOTS[s].pin[2], SLOTS[s].redPin};
    for (int i = 0; i < 4; i++) {
      if (pins[i] < 0) continue;
      digitalWrite(pins[i], HIGH); delay(150); digitalWrite(pins[i], LOW);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.printf("\nPATHFINDER board #%d — signs %s + %s\n", BOARD_ID,
                NODE_NAMES[SLOTS[0].junction], NODE_NAMES[SLOTS[1].junction]);

  for (int s = 0; s < 2; s++) {
    for (int i = 0; i < SLOTS[s].n; i++) { pinMode(SLOTS[s].pin[i], OUTPUT); digitalWrite(SLOTS[s].pin[i], LOW); }
    pinMode(SLOTS[s].redPin, OUTPUT); digitalWrite(SLOTS[s].redPin, LOW);
  }
  ledSelfTest();   // every LED flashes once: check your wiring here

  for (int j = 0; j < NUM_NODES; j++) shownHop[j] = -2;
  if (pfRadioBegin() && esp_now_register_recv_cb(onRecv) == ESP_OK) Serial.println("ESP-NOW ready, waiting for hub...");
  else Serial.println("ESP-NOW FAILED to start");

  recompute();             // start with normal routes until the hub reports
  pfStatus(0, 0, 20);      // blue = waiting for hub
}

void loop() {
  uint32_t now = millis();

  if (rxNew) {
    rxNew = false;
    uint8_t b = rxBlocked; bool f = rxFire;
    if (!hubSeen) { hubSeen = true; Serial.println("Hub connected"); }
    if (hubLost)  { hubLost = false; Serial.println("Hub back online"); }
    if (b != curBlocked || f != curFire) {
      if (f != curFire) Serial.printf("[%lu ms] FIRE %s\n", (unsigned long)now, f ? "DETECTED: evacuation mode (arrows flash, J2 red)" : "cleared");
      curBlocked = b; curFire = f; flashOn = true; recompute(); updateSigns();
    }
  }

  // Flash the arrows while fire is detected
  static uint32_t lastFlash = 0;
  if (curFire && now - lastFlash >= FIRE_FLASH_MS) { lastFlash = now; flashOn = !flashOn; updateSigns(); }

  // Hub lost: keep the last known routes, flash the status LED red
  int32_t age = (int32_t)(millis() - rxTime);   // signed: a packet arriving mid-loop can't fake "hub lost"
  if (hubSeen && !hubLost && age > (int32_t)HUB_TIMEOUT_MS) {
    hubLost = true;
    Serial.println("WARNING: no message from hub, keeping last routes");
  }

  if (!hubSeen)     pfStatus(0, 0, 20);                                   // blue: waiting
  else if (hubLost) pfStatus((now / 250) % 2 ? 30 : 0, 0, 0);             // flashing red: hub lost
  else              pfStatus(0, 20, 0);                                   // green: live

  delay(10);
}
