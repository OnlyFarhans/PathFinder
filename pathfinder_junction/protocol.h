// =============================================================
// protocol.h — PATHFINDER shared radio settings
// This file must be IDENTICAL in pathfinder_hub and pathfinder_junction.
// =============================================================
#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const uint16_t PF_MAGIC   = 0x50F1;  // ignores stray ESP-NOW packets from other teams
const uint8_t  PF_CHANNEL = 1;       // every board must use the same Wi-Fi channel

// Corridor bit numbers — same order as the routing graph
enum : uint8_t { E_EXIT_A = 0, E_NW, E_NE, E_SW, E_SE, E_EXIT_B, PF_NUM_EDGES };

struct __attribute__((packed)) PfMsg {
  uint16_t magic;
  uint32_t seq;
  uint8_t  blocked;   // bit n = corridor n is blocked
  uint8_t  fire;      // 1 = fire detected near J2
};

// Start Wi-Fi in station mode on PF_CHANNEL and add the broadcast peer
inline bool pfRadioBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(PF_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return false;

  esp_now_peer_info_t peer = {};
  memset(peer.peer_addr, 0xFF, 6);      // FF:FF:FF:FF:FF:FF = broadcast
  peer.channel = PF_CHANNEL;
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer) == ESP_OK;
}

// Onboard RGB LED (GPIO38 on DevKitC-1 v1.1)
const int PF_STATUS_LED = 38;
inline void pfStatus(uint8_t r, uint8_t g, uint8_t b) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(PF_STATUS_LED, r, g, b);
#else
  neopixelWrite(PF_STATUS_LED, r, g, b);
#endif
}