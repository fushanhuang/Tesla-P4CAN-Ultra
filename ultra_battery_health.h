#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Read-Only Battery Health / SoH Monitor (Feature 2)
//   100% passive BMS listener on P4_BODY (VehicleBus, zero CAN TX):
//     - 0x132 BMS_hvBusStatus:
//         BattVoltage132       : 0|16@1+  (0.01, 0) V
//         SmoothBattCurrent132 : 16|16@1- (raw signed * 0.1 A:
//                                negative = discharge, positive = regen/charge,
//                                verified against Battery-Emulator real packs)
//     - 0x292 BMS_socStatus:
//         SOCUI292                     : 10|10@1+ (0.1, 0) %   (exact car-screen SOC!)
//         BattBeginningOfLifeEnergy292 : 40|10@1+ (0.1, 0) kWh (legacy BoL capacity)
//     - 0x392 BMS_packConfig (mux 1):
//         New-FW Beginning of Life     : 40|10@1+ (0.1, 0) kWh (2022+ BoL capacity)
//     - 0x352 BMS_energyStatus (AUTO-DETECTS BOTH 2021+ MUXED & <2021 LEGACY!):
//         * Newer BMS (2021+/2022+, mux = d[0] & 0x03):
//             mux 0: d[2..3] full (0.02 kWh), d[4..5] rem (0.02 kWh), d[6..7] ideal (0.02 kWh)
//             mux 1: d[2..3] buffer (0.01 kWh), d[4..5] expected (0.02 kWh)
//             mux 2: auxiliary (ignored)
//         * Legacy BMS (<2021, non-mux):
//             11-bit fields at 0|11, 11|11, 22|11, 33|11 (0.1 kWh) & 55|8 buffer (0.1 kWh)
//     - 0x332 BMS_bmbMinMax:
//         Mux 0: byte2 max temp (0.5 C - 40), byte3 min temp (0.5 C - 40)
//         Mux 1: 2|12@1+ max cell (2 mV/bit), 16|12@1+ min cell (2 mV/bit)
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define ULTRA_BATT_NS        "ultra"
#define ULTRA_BATT_KEY_ORIG  "packX10"   // reference original pack kWh * 10 (default 600 = 60.0 kWh)

static portMUX_TYPE ultraBattMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint16_t uBattOrigKwhX10 = 600; // 60.0 kWh default (2022 M3 LFP)

static volatile bool     uBatt132Seen = false;
static volatile uint32_t uBatt132Ms = 0;
static volatile uint32_t uBatt132BodyMs = 0;
static volatile uint8_t  uBatt132Bus = 0;
static volatile uint8_t  uBatt132Dlc = 0;
static volatile int32_t  uBattVoltMv = 0;      // mV (0x132 u16 * 10)
static volatile int32_t  uBattCurrMa = 0;      // mA (signed: - = discharge, + = charge/regen)

static volatile bool     uBatt292Seen = false;
static volatile uint32_t uBatt292Ms = 0;
static volatile uint16_t uBattSocUiX10 = 0;    // 0..1000 (0.0..100.0 % exact screen SOC)
static volatile uint16_t uBattBolKwhX10 = 0;   // 0.1 kWh factory BoL energy from BMS
static volatile bool     uBattBolFrom392 = false;

static volatile bool     uBatt352Seen = false;
static volatile bool     uBatt352MuxMode = false; // latched true once muxed 0x352 detected
static volatile uint32_t uBatt352Ms = 0;
static volatile uint16_t uBattFullKwhX10 = 0;  // 0.1 kWh
static volatile uint16_t uBattRemKwhX10 = 0;   // 0.1 kWh
static volatile uint16_t uBattExpKwhX10 = 0;   // 0.1 kWh
static volatile uint16_t uBattIdealKwhX10 = 0; // 0.1 kWh
static volatile uint16_t uBattBufKwhX10 = 0;   // 0.1 kWh

static volatile bool     uBattTempSeen = false;
static volatile int16_t  uBattMaxTempX10 = 0;  // 0.1 C
static volatile int16_t  uBattMinTempX10 = 0;  // 0.1 C

static volatile bool     uBattCellSeen = false;
static volatile uint16_t uBattMaxCellMv = 0;   // mV
static volatile uint16_t uBattMinCellMv = 0;   // mV

static void ultraBatteryLoad() {
  Preferences p;
  if (!p.begin(ULTRA_BATT_NS, true)) return;
  uint16_t v = p.getUShort(ULTRA_BATT_KEY_ORIG, 600);
  p.end();
  if (v < 450 || v > 1200) v = 600;
  portENTER_CRITICAL(&ultraBattMux);
  uBattOrigKwhX10 = v;
  portEXIT_CRITICAL(&ultraBattMux);
}

static bool ultraBatterySaveOrigKwh(uint16_t kwhX10) {
  if (kwhX10 < 450 || kwhX10 > 1200) return false;
  Preferences p;
  if (!p.begin(ULTRA_BATT_NS, false)) return false;
  const bool ok = p.putUShort(ULTRA_BATT_KEY_ORIG, kwhX10) == sizeof(uint16_t);
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraBattMux);
    uBattOrigKwhX10 = kwhX10;
    portEXIT_CRITICAL(&ultraBattMux);
  }
  return ok;
}

static inline double ultraBatteryComputeSocPctLocked() {
  if (uBatt292Seen) {
    return (double)uBattSocUiX10 / 10.0;
  }
  if (uBatt352Seen && uBattFullKwhX10 > 0u) {
    const double usableFull = (uBattFullKwhX10 > uBattBufKwhX10)
        ? (double)(uBattFullKwhX10 - uBattBufKwhX10)
        : (double)uBattFullKwhX10;
    const double usableRem = (uBattRemKwhX10 > uBattBufKwhX10)
        ? (double)(uBattRemKwhX10 - uBattBufKwhX10)
        : 0.0;
    double pct = (usableFull > 0.0) ? (100.0 * usableRem / usableFull) : 0.0;
    if (pct < 0.0) pct = 0.0;
    if (pct > 100.0) pct = 100.0;
    return pct;
  }
  return 0.0;
}

static void ultraBatteryObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                                const uint8_t *d, uint32_t ms) {
  // Accept P4_BODY (VehicleBus) and P4_PARTY (Powertrain/BMS); exclude P4_CHASSIS.
  // Prefer P4_BODY whenever fresh on P4_BODY, automatically falling back to P4_PARTY
  // if a frame (such as 0x132 on some Model 3/Y harnesses) arrives on P4_PARTY.
  if (!d || (bus != P4_BODY && bus != P4_PARTY)) return;

  if (id == 0x132u && dlc >= 4u) {
    const uint16_t rawV = (uint16_t)d[0] | ((uint16_t)d[1] << 8);
    const int16_t rawI = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    if (rawV >= 15000u && rawV <= 55000u) {
      portENTER_CRITICAL(&ultraBattMux);
      if (bus == P4_BODY) {
        uBatt132BodyMs = ms ? ms : 1u;
      } else if (uBatt132BodyMs != 0u && (uint32_t)(ms - uBatt132BodyMs) <= 1000u) {
        portEXIT_CRITICAL(&ultraBattMux);
        return;
      }
      uBattVoltMv = (int32_t)rawV * 10;
      // Verified against real Tesla packs (Battery-Emulator TESLA-BATTERY.cpp):
      //   rawI < 0 -> discharging (-A, -kW)
      //   rawI > 0 -> regen / charging (+A, +kW)
      uBattCurrMa = (int32_t)rawI * 100;
      uBatt132Bus = bus;
      uBatt132Dlc = dlc;
      uBatt132Ms = ms;
      uBatt132Seen = true;
      portEXIT_CRITICAL(&ultraBattMux);
    }
    return;
  }

  if (id == 0x292u && dlc >= 7u) {
    uint64_t raw = 0;
    for (uint8_t i = 0; i < dlc && i < 8u; ++i) raw |= ((uint64_t)d[i]) << (i * 8u);
    const uint16_t socUi = (uint16_t)((raw >> 10) & 0x3FFu); // 10|10 (0.1%)
    const uint16_t bol   = (uint16_t)((raw >> 40) & 0x3FFu); // 40|10 (0.1 kWh)
    if (socUi <= 1000u) {
      portENTER_CRITICAL(&ultraBattMux);
      uBattSocUiX10 = socUi;
      if (bol >= 300u && bol <= 1022u && !uBattBolFrom392) uBattBolKwhX10 = bol;
      uBatt292Ms = ms;
      uBatt292Seen = true;
      portEXIT_CRITICAL(&ultraBattMux);
    }
    return;
  }

  // 0x392 BMS_packConfig mux 1: newer Tesla FW (2022+) Beginning-of-Life capacity
  if (id == 0x392u && dlc == 8u && d[0] == 1u) {
    const uint16_t bol = (uint16_t)(((uint16_t)(d[6] & 0x03u) << 8) | d[5]);
    if (bol >= 300u && bol <= 1022u) {
      portENTER_CRITICAL(&ultraBattMux);
      uBattBolKwhX10 = bol;
      uBattBolFrom392 = true;
      portEXIT_CRITICAL(&ultraBattMux);
    }
    return;
  }

  if (id == 0x352u && dlc == 8u) {
    // Auto-detect 2021+/2022+ multiplexed 0x352 vs legacy <2021 un-multiplexed 0x352:
    //   In newer BMS, d[0] is the mux index (0, 1, or 2; upper 6 bits are 0).
    //   In legacy BMS, d[0] holds nominalFullPackEnergy low 8 bits (e.g. 600 -> 0x58).
    const bool looksMuxed = ((d[0] & 0xFCu) == 0u) && (d[0] <= 2u);
    if (looksMuxed || uBatt352MuxMode) {
      const uint8_t mux = d[0] & 0x03u;
      if (mux == 0u) {
        const uint16_t fullRaw  = (uint16_t)d[2] | ((uint16_t)d[3] << 8); // 0.02 kWh
        const uint16_t remRaw   = (uint16_t)d[4] | ((uint16_t)d[5] << 8); // 0.02 kWh
        const uint16_t idealRaw = (uint16_t)d[6] | ((uint16_t)d[7] << 8); // 0.02 kWh
        // Plausibility: full pack 20.0..140.0 kWh (raw 1000..7000)
        if (fullRaw >= 1000u && fullRaw <= 7000u && remRaw <= fullRaw + 500u) {
          portENTER_CRITICAL(&ultraBattMux);
          uBatt352MuxMode = true;
          uBattFullKwhX10  = (uint16_t)((fullRaw + 2u) / 5u);
          uBattRemKwhX10   = (uint16_t)((remRaw + 2u) / 5u);
          if (idealRaw <= 7500u) uBattIdealKwhX10 = (uint16_t)((idealRaw + 2u) / 5u);
          uBatt352Ms = ms;
          uBatt352Seen = true;
          portEXIT_CRITICAL(&ultraBattMux);
        }
      } else if (mux == 1u) {
        const uint16_t bufRaw = (uint16_t)d[2] | ((uint16_t)d[3] << 8); // 0.01 kWh
        const uint16_t expRaw = (uint16_t)d[4] | ((uint16_t)d[5] << 8); // 0.02 kWh
        if (bufRaw <= 2000u) {
          portENTER_CRITICAL(&ultraBattMux);
          uBatt352MuxMode = true;
          uBattBufKwhX10 = (uint16_t)((bufRaw + 5u) / 10u);
          if (expRaw <= 7500u) uBattExpKwhX10 = (uint16_t)((expRaw + 2u) / 5u);
          portEXIT_CRITICAL(&ultraBattMux);
        }
      } else if (mux == 2u) {
        portENTER_CRITICAL(&ultraBattMux);
        uBatt352MuxMode = true;
        portEXIT_CRITICAL(&ultraBattMux);
      }
      return;
    }

    // Legacy (<2021) non-muxed 0x352: 11-bit fields at 0, 11, 22, 33 (0.1 kWh) & 55|8 buffer
    uint64_t raw = 0;
    for (uint8_t i = 0; i < 8u; ++i) raw |= ((uint64_t)d[i]) << (i * 8u);
    const uint16_t full  = (uint16_t)(raw & 0x7FFu);
    const uint16_t rem   = (uint16_t)((raw >> 11) & 0x7FFu);
    const uint16_t expE  = (uint16_t)((raw >> 22) & 0x7FFu);
    const uint16_t ideal = (uint16_t)((raw >> 33) & 0x7FFu);
    const uint16_t bufE  = (uint16_t)((raw >> 55) & 0xFFu);
    if (full >= 200u && full <= 1400u && rem != 0x7FFu && rem <= full + 100u) {
      portENTER_CRITICAL(&ultraBattMux);
      uBattFullKwhX10 = full;
      uBattRemKwhX10 = rem;
      if (expE != 0x7FFu) uBattExpKwhX10 = expE;
      if (ideal != 0x7FFu) uBattIdealKwhX10 = ideal;
      if (bufE != 0xFFu && bufE < full) uBattBufKwhX10 = bufE;
      uBatt352Ms = ms;
      uBatt352Seen = true;
      portEXIT_CRITICAL(&ultraBattMux);
    }
    return;
  }

  if (id == 0x332u && bus == P4_BODY && dlc >= 6u) {
    const uint8_t mux = d[0] & 0x03u;
    if (mux == 0u) {
      // Model 3/Y 0x332 m0: byte2 max temp, byte3 min temp (0.5 C/bit - 40 C)
      if (d[2] == 0xFFu || d[3] == 0xFFu) return;
      const int16_t tMax = (int16_t)d[2] * 5 - 400;
      const int16_t tMin = (int16_t)d[3] * 5 - 400;
      if (tMin > -400 && tMax < 900 && tMax >= tMin) {
        portENTER_CRITICAL(&ultraBattMux);
        uBattMaxTempX10 = tMax;
        uBattMinTempX10 = tMin;
        uBattTempSeen = true;
        portEXIT_CRITICAL(&ultraBattMux);
      }
    } else if (mux == 1u) {
      // Model 3/Y 0x332 m1: max/min brick voltage (2 mV/bit in bits 2..13 and 16..27)
      const uint16_t vMaxRaw = (uint16_t)(((uint16_t)d[0] >> 2) | (((uint16_t)d[1] & 0x3Fu) << 6));
      const uint16_t vMinRaw = (uint16_t)((uint16_t)d[2] | (((uint16_t)d[3] & 0x0Fu) << 8));
      const uint16_t vMaxMv = vMaxRaw * 2u;
      const uint16_t vMinMv = vMinRaw * 2u;
      if (vMaxMv >= 2000u && vMaxMv <= 4500u && vMinMv >= 2000u && vMinMv <= vMaxMv) {
        portENTER_CRITICAL(&ultraBattMux);
        uBattMaxCellMv = vMaxMv;
        uBattMinCellMv = vMinMv;
        uBattCellSeen = true;
        portEXIT_CRITICAL(&ultraBattMux);
      }
    }
  }
}

static String ultraBatteryStatsJson() {
  portENTER_CRITICAL(&ultraBattMux);
  const bool s132 = uBatt132Seen, s292 = uBatt292Seen, s352 = uBatt352Seen;
  const bool sMux = uBatt352MuxMode;
  const bool sTmp = uBattTempSeen, sCell = uBattCellSeen;
  const int32_t vMv = uBattVoltMv, iMa = uBattCurrMa;
  const uint16_t full = uBattFullKwhX10, rem = uBattRemKwhX10, ideal = uBattIdealKwhX10;
  const uint16_t bufE = uBattBufKwhX10, bol = uBattBolKwhX10, orig = uBattOrigKwhX10;
  const double socPct = ultraBatteryComputeSocPctLocked();
  const int16_t tMax = uBattMaxTempX10, tMin = uBattMinTempX10;
  const uint16_t cMax = uBattMaxCellMv, cMin = uBattMinCellMv;
  portEXIT_CRITICAL(&ultraBattMux);

  const double voltV = vMv / 1000.0;
  const double currA = iMa / 1000.0;
  const double powerKw = (voltV * currA) / 1000.0;
  const double fullKwh = full / 10.0;
  const double remKwh = rem / 10.0;
  const double origKwh = orig / 10.0;
  double sohPct = (s352 && orig > 0) ? (100.0 * full / orig) : 0.0;
  if (sohPct > 100.0) sohPct = 100.0;
  const double degPct = s352 ? (100.0 - sohPct) : 0.0;

  char buf[32];
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("hvSeen", s132);
  jw.u32("hvBus", uBatt132Bus);
  jw.u32("hvDlc", uBatt132Dlc);
  jw.boolean("socUiSeen", s292);
  jw.boolean("energySeen", s352);
  jw.boolean("energyMux", sMux);
  jw.boolean("tempSeen", sTmp);
  jw.boolean("cellSeen", sCell);
  snprintf(buf, sizeof(buf), "%.1f", voltV); jw.string("packV", buf);
  snprintf(buf, sizeof(buf), "%.1f", currA); jw.string("packA", buf);
  snprintf(buf, sizeof(buf), "%.2f", powerKw); jw.string("powerKw", buf);
  snprintf(buf, sizeof(buf), "%.1f", fullKwh); jw.string("fullKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", remKwh); jw.string("remKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", ideal / 10.0); jw.string("idealKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", bufE / 10.0); jw.string("bufferKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", bol / 10.0); jw.string("bolKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", origKwh); jw.string("origKwh", buf);
  jw.u32("origKwhX10", orig);
  snprintf(buf, sizeof(buf), "%.1f", socPct); jw.string("socPct", buf);
  snprintf(buf, sizeof(buf), "%.1f", sohPct); jw.string("sohPct", buf);
  snprintf(buf, sizeof(buf), "%.1f", degPct); jw.string("degPct", buf);
  snprintf(buf, sizeof(buf), "%.1f", tMax / 10.0); jw.string("maxTempC", buf);
  snprintf(buf, sizeof(buf), "%.1f", tMin / 10.0); jw.string("minTempC", buf);
  jw.u32("maxCellMv", cMax);
  jw.u32("minCellMv", cMin);
  jw.u32("deltaCellMv", cMax >= cMin ? (uint32_t)(cMax - cMin) : 0u);
  jw.finish();
  return json;
}
