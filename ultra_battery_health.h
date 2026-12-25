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
static bool uBattCalibrated=false;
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

// Ambiguous legacy capacities (low byte 0,1,2) need consecutive evidence
// on one bus. A true mux stream must not qualify by alternating its pages.
struct UltraLegacyCandidate {
  uint16_t full=0;
  uint32_t ms=0;
  uint8_t count=0;
};
static UltraLegacyCandidate uBattCandidate[P4_CAN_COUNT]={};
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
  uint16_t v = p.getUShort(ULTRA_BATT_KEY_ORIG, 0);
  uBattCalibrated=v>=450 && v<=1200;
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
    uBattOrigKwhX10 = kwhX10;uBattCalibrated=true;
    portEXIT_CRITICAL(&ultraBattMux);
  }
  return ok;
}

static uint32_t uBattTempMs=0,uBattCellMs=0;
static void ultraBatteryExpireLocked(uint32_t now) {
  if ((uint32_t)(now-uBatt132Ms)>2000u) uBatt132Seen=false;
  if ((uint32_t)(now-uBatt292Ms)>5000u) uBatt292Seen=false;
  if ((uint32_t)(now-uBatt352Ms)>10000u) uBatt352Seen=false;
  if ((uint32_t)(now-uBattTempMs)>10000u) uBattTempSeen=false;
  if ((uint32_t)(now-uBattCellMs)>10000u) uBattCellSeen=false;
}
static inline double ultraBatteryComputeSocPctLocked() {
  ultraBatteryExpireLocked(millis());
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
    uint64_t raw=0;
    for(unsigned i=0;i<8;i++) raw|=uint64_t(d[i])<<(8*i);
    const uint16_t full=raw&0x7ff, rem=(raw>>11)&0x7ff;
    const uint16_t expected=(raw>>22)&0x7ff, ideal=(raw>>33)&0x7ff;
    const uint16_t buffer=(raw>>55)&0xff;
    const bool legacy=full>=200 && full<=1400 && rem<=full+100;
    const uint16_t fullRaw=(raw>>16)&0xffff, remRaw=(raw>>32)&0xffff;
    const uint16_t idealRaw=(raw>>48)&0xffff;
    const bool muxEnergy=d[0]==0 && fullRaw>=1000 && fullRaw<=7000 && remRaw<=fullRaw+500;
    portENTER_CRITICAL(&ultraBattMux);
    auto &candidate=uBattCandidate[bus];
    const bool muxLive=uBatt352MuxMode && uBatt352Seen && uint32_t(ms-uBatt352Ms)<=10000u;
    const bool uncertain=legacy && d[0]<=2;
    if (uncertain && !muxLive) {
      if (!candidate.count || candidate.full!=full || uint32_t(ms-candidate.ms)>5000u)
        candidate={full,ms,1};
      else if (ms!=candidate.ms) {
        if (candidate.count<3) ++candidate.count;
        candidate.ms=ms;
      }
    } else candidate={};
    if (muxEnergy && (muxLive || !legacy)) {
      if (!muxLive) uBattBufKwhX10=uBattExpKwhX10=0;
      uBatt352MuxMode=true;
      uBattFullKwhX10=(fullRaw+2u)/5u;
      uBattRemKwhX10=(remRaw+2u)/5u;
      uBattIdealKwhX10=idealRaw<=7500u?(idealRaw+2u)/5u:0;
      uBatt352Ms=ms;
      uBatt352Seen=true;
    } else if (muxLive && d[0]==1 && fullRaw<=2000u) {
      uBattBufKwhX10=(fullRaw+5u)/10u;
      if (remRaw<=7500u) uBattExpKwhX10=(remRaw+2u)/5u;
    } else if (!muxLive && legacy && (!uncertain || candidate.count>=3)) {
      uBatt352MuxMode=false;
      uBattFullKwhX10=full;
      uBattRemKwhX10=rem;
      uBattExpKwhX10=expected==0x7ff?0:expected;
      uBattIdealKwhX10=ideal==0x7ff?0:ideal;
      uBattBufKwhX10=(buffer<full && buffer!=0xff)?buffer:0;
      uBatt352Ms=ms;
      uBatt352Seen=true;
    }
    portEXIT_CRITICAL(&ultraBattMux);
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
        uBattTempMs=ms; uBattTempSeen = true;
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
        uBattCellMs=ms; uBattCellSeen = true;
        portEXIT_CRITICAL(&ultraBattMux);
      }
    }
  }
}

static String ultraBatteryStatsJson() {
  portENTER_CRITICAL(&ultraBattMux);
  const uint32_t now=millis();
  ultraBatteryExpireLocked(now);
  const uint32_t hvAge=uBatt132Ms ? now-uBatt132Ms : UINT32_MAX;
  const uint8_t hvBus=uBatt132Bus, hvDlc=uBatt132Dlc;
  const bool s132 = uBatt132Seen, s292 = uBatt292Seen, s352 = uBatt352Seen;
  const bool sMux = uBatt352MuxMode;
  const bool sTmp = uBattTempSeen, sCell = uBattCellSeen;
  const int32_t vMv = s132?uBattVoltMv:0, iMa = s132?uBattCurrMa:0;
  const uint16_t full = uBattFullKwhX10, rem = uBattRemKwhX10, ideal = uBattIdealKwhX10;
  const uint16_t bufE = uBattBufKwhX10, bol = uBattBolKwhX10, orig = uBattOrigKwhX10;
  const bool calibrated=uBattCalibrated;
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
  const uint16_t reference=calibrated ? orig : bol;
  double sohPct = (s352 && reference > 0) ? (100.0 * full / reference) : 0.0;
  if (sohPct > 100.0) sohPct = 100.0;
  const double degPct = s352 && reference ? (100.0 - sohPct) : 0.0;

  char buf[32];
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("hvSeen", s132);
  jw.u32("hvAgeMs",hvAge);
  jw.u32("hvBus",hvBus);
  jw.u32("hvDlc",hvDlc);
  jw.boolean("socUiSeen", s292);
  jw.boolean("energySeen", s352);
  jw.boolean("sohValid",s352 && reference);
  jw.string("sohSource",calibrated?"manual":bol?"bms":"unknown");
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
