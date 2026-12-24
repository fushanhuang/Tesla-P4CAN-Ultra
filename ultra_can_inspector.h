#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Visual Chinese CAN Inspector (Feature 8)
//   - Compact 200-frame static ring buffer (~4 KB RAM, works without PSRAM)
//   - Captures live frames across BODY (0) / CHASSIS (1) / PARTY (2)
//   - Supports start / stop / clear / JSON snapshot for byte-diff UI & CSV
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define ULTRA_CAN_INSP_CAP 200u

struct UltraCanInspEntry {
  uint32_t ms;
  uint16_t id;
  uint8_t  bus;
  uint8_t  dlc;
  uint8_t  data[8];
};

static portMUX_TYPE ultraInspMux = portMUX_INITIALIZER_UNLOCKED;
static UltraCanInspEntry uInspRing[ULTRA_CAN_INSP_CAP];
static volatile bool     uInspActive = false;
static volatile uint32_t uInspHead = 0;
static volatile uint32_t uInspTotal = 0;

static void ultraInspObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                             const uint8_t *data, uint32_t ms) {
  if (!uInspActive || !data || id > 0x7FFu || dlc > 8u) return;
  portENTER_CRITICAL(&ultraInspMux);
  if (uInspActive) {
    UltraCanInspEntry &e = uInspRing[uInspHead % ULTRA_CAN_INSP_CAP];
    e.ms = ms;
    e.id = (uint16_t)id;
    e.bus = bus;
    e.dlc = dlc;
    memset(e.data, 0, 8);
    memcpy(e.data, data, dlc);
    uInspHead++;
    uInspTotal++;
  }
  portEXIT_CRITICAL(&ultraInspMux);
}

static void ultraInspControl(const String &action) {
  portENTER_CRITICAL(&ultraInspMux);
  if (action == "start") {
    uInspHead = 0;
    uInspTotal = 0;
    uInspActive = true;
  } else if (action == "stop") {
    uInspActive = false;
  } else if (action == "clear") {
    uInspHead = 0;
    uInspTotal = 0;
  }
  portEXIT_CRITICAL(&ultraInspMux);
}

static String ultraInspSnapshotJson() {
  static UltraCanInspEntry snap[ULTRA_CAN_INSP_CAP];
  uint32_t count = 0, total = 0;
  bool active = false;
  portENTER_CRITICAL(&ultraInspMux);
  active = uInspActive;
  total = uInspTotal;
  const uint32_t head = uInspHead;
  count = head < ULTRA_CAN_INSP_CAP ? head : ULTRA_CAN_INSP_CAP;
  const uint32_t start = head >= count ? (head - count) : 0u;
  for (uint32_t i = 0; i < count; ++i) {
    snap[i] = uInspRing[(start + i) % ULTRA_CAN_INSP_CAP];
  }
  portEXIT_CRITICAL(&ultraInspMux);

  String out;
  out.reserve(128 + count * 46);
  out += "{\"ok\":true,\"active\":";
  out += active ? "true" : "false";
  out += ",\"total\":";
  out += String((unsigned long)total);
  out += ",\"count\":";
  out += String((unsigned long)count);
  out += ",\"frames\":[";
  char line[64];
  for (uint32_t i = 0; i < count; ++i) {
    const auto &e = snap[i];
    if (i) out += ',';
    char hex[17];
    for (uint8_t b = 0; b < e.dlc; ++b) snprintf(hex + b * 2, 3, "%02X", e.data[b]);
    hex[e.dlc * 2] = '\0';
    snprintf(line, sizeof(line), "[%lu,%u,%u,%u,\"%s\"]",
             (unsigned long)e.ms, (unsigned)e.bus, (unsigned)e.id, (unsigned)e.dlc, hex);
    out += line;
  }
  out += "]}";
  return out;
}
