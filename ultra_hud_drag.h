#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Cyber HUD Telemetry & 0-100 Drag Timer (Features 1 & 2)
//   - 50 Hz high-precision speed decoding from 0x257 (P4_BODY / P4_PARTY):
//       DI_vehicleSpeed : 12|12@1+ (0.08, -40) km/h (SNA = 4095)
//   - Real turn-signal & hazard decoding from 0x3F5 (P4_BODY VCFRONT_lighting):
//       VCFRONT_indicatorLeftRequest  : 0|2@1+  (1/2 = active)
//       VCFRONT_indicatorRightRequest : 2|2@1+  (1/2 = active)
//       VCFRONT_hazardLightRequest    : 4|4@1+  (1..8 = hazard)
//       VCFRONT_turnSignalLeftStatus  : 50|2@1+ (1 = ON)
//       VCFRONT_turnSignalRightStatus : 52|2@1+ (1 = ON)
//   - Hardware microsecond timer (esp_timer_get_time) for Dragy-grade splits:
//       * 0 - 60 km/h, 0 - 100 km/h, 60 - 120 km/h (standing & rolling)
//       * Peak power (kW & HP), 64-point SVG curve, NVS-persisted PB
//   - Unified /api/ultra/hud fast JSON payload for 5 Hz Fullscreen Cyber HUD
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define ULTRA_DRAG_NS        "ultra"
#define ULTRA_DRAG_PB060     "pb060"
#define ULTRA_DRAG_PB0100    "pb0100"
#define ULTRA_DRAG_PB60120   "pb60120"
#define ULTRA_DRAG_PBKW      "pbKwX10"
#define ULTRA_DRAG_PTS       64u

enum UltraDragState : uint8_t {
  UDRAG_IDLE = 0,
  UDRAG_READY = 1,
  UDRAG_RUNNING = 2,
  UDRAG_DONE = 3
};

struct UltraDragPt {
  uint16_t ms;
  uint16_t kphX10;
};

static portMUX_TYPE ultraDragMux = portMUX_INITIALIZER_UNLOCKED;

static volatile uint16_t uHudSpeedKphX10 = 0; // 0.1 km/h precision (signed clamped >= 0)
static volatile uint32_t uHudSpeedMs = 0;
static volatile uint32_t uHudSpeedBodyMs = 0; // prefer P4_BODY over P4_PARTY when both live

// Real vehicle turn-signal lamp state from 0x3F5 on P4_BODY:
// 0 = off, 1 = left, 2 = right, 3 = both / hazard
static volatile uint8_t  uHudTurnDir = 0;
static volatile uint32_t uHudTurnMs = 0;

static volatile bool     uDragArmed = true;
static volatile uint8_t  uDragState = UDRAG_IDLE;
static volatile int64_t  uDragStartUs = 0;
static volatile int64_t  uDrag60Us = 0;       // timestamp when crossing 60 km/h
static volatile uint32_t uDragT060Ms = 0;
static volatile uint32_t uDragT0100Ms = 0;
static volatile uint32_t uDragT60120Ms = 0;
static volatile uint16_t uDragPeakKwX10 = 0;
static volatile uint16_t uDragMaxKphX10 = 0;

// Rolling 60-120 tracker (works even without standing launch)
static volatile bool     uRollArmed = false;
static volatile int64_t  uRollStartUs = 0;

// Personal bests (NVS persisted; 0 = none)
static volatile uint32_t uPb060Ms = 0;
static volatile uint32_t uPb0100Ms = 0;
static volatile uint32_t uPb60120Ms = 0;
static volatile uint16_t uPbPeakKwX10 = 0;
static volatile bool     uPbDirty = false;

static UltraDragPt       uDragCurve[ULTRA_DRAG_PTS];
static volatile uint8_t  uDragCurveCount = 0;
static volatile uint32_t uDragLastPtMs = 0;

static void ultraDragLoad() {
  Preferences p;
  if (!p.begin(ULTRA_DRAG_NS, true)) return;
  uPb060Ms = p.getUInt(ULTRA_DRAG_PB060, 0);
  uPb0100Ms = p.getUInt(ULTRA_DRAG_PB0100, 0);
  uPb60120Ms = p.getUInt(ULTRA_DRAG_PB60120, 0);
  uPbPeakKwX10 = p.getUShort(ULTRA_DRAG_PBKW, 0);
  p.end();
}

// Called on both the background service and read path so loss of the last
// speed frame terminates a run even with no browser and no following RX.
static bool ultraDragExpireLocked(uint32_t now) {
  if (uHudSpeedMs && int32_t(now-uHudSpeedMs)<=500) return true;
  if (uDragState==UDRAG_RUNNING || uDragState==UDRAG_READY) {
    uDragState=UDRAG_IDLE;
    uDragStartUs=uDrag60Us=0;
  }
  uRollArmed=false;
  uRollStartUs=0;
  uHudSpeedMs=0;
  uHudSpeedKphX10=0;
  return false;
}
static void ultraDragSavePbIfDirty() {
  if (canMaintenanceActive()) return;
  portENTER_CRITICAL(&ultraDragMux);
  ultraDragExpireLocked(millis());
  if (!uPbDirty) {portEXIT_CRITICAL(&ultraDragMux);return;}
  const uint32_t p60 = uPb060Ms, p100 = uPb0100Ms, p60120 = uPb60120Ms;
  const uint16_t pkw = uPbPeakKwX10;
  portEXIT_CRITICAL(&ultraDragMux);
  Preferences p;
  if (!p.begin(ULTRA_DRAG_NS, false)) return;
  const bool ok=p.putUInt(ULTRA_DRAG_PB060,p60)==4 &&
      p.putUInt(ULTRA_DRAG_PB0100,p100)==4 &&
      p.putUInt(ULTRA_DRAG_PB60120,p60120)==4 &&
      p.putUShort(ULTRA_DRAG_PBKW,pkw)==2;
  p.end();
  portENTER_CRITICAL(&ultraDragMux);
  if (ok && p60==uPb060Ms && p100==uPb0100Ms && p60120==uPb60120Ms && pkw==uPbPeakKwX10)
    uPbDirty=false;
  portEXIT_CRITICAL(&ultraDragMux);
}

static void ultraDragControl(const String &action) {
  if (action == "arm" || action == "reset") {
    portENTER_CRITICAL(&ultraDragMux);
    uDragArmed = true;
    uDragState = (uHudSpeedKphX10 < 10u) ? UDRAG_READY : UDRAG_IDLE;
    uDragT060Ms = 0;
    uDragT0100Ms = 0;
    uDragT60120Ms = 0;
    uDragPeakKwX10 = 0;
    uDragMaxKphX10 = 0;
    uDragCurveCount = 0;
    uDragStartUs = 0;
    uDrag60Us = 0;
    uRollArmed = false;
    portEXIT_CRITICAL(&ultraDragMux);
  } else if (action == "clearPb") {
    portENTER_CRITICAL(&ultraDragMux);
    uPb060Ms = 0; uPb0100Ms = 0; uPb60120Ms = 0; uPbPeakKwX10 = 0;
    uPbDirty = true;
    portEXIT_CRITICAL(&ultraDragMux);
    // The background writer owns all PB commits.
  }
}

static uint8_t ultraHudTurnDirLive(uint32_t now, bool &fresh) {
  portENTER_CRITICAL(&ultraDragMux);
  const uint8_t d = uHudTurnDir;
  const uint32_t ts = uHudTurnMs;
  portEXIT_CRITICAL(&ultraDragMux);
  fresh = (ts != 0u && (uint32_t)(now - ts) <= 1500u);
  return fresh ? d : 0u;
}

static void ultraHudDragObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                                const uint8_t *data, uint32_t ms) {
  if (!data) return;

  // 0x3F5 VCFRONT_lighting on P4_BODY -> real vehicle turn signals & hazard
  if (bus == P4_BODY && id == 0x3F5u && dlc == 8u) {
    const uint8_t leftReq   = data[0] & 0x03u;
    const uint8_t rightReq  = (data[0] >> 2) & 0x03u;
    const uint8_t hazardReq = (data[0] >> 4) & 0x0Fu;
    const uint8_t leftLamp  = (data[6] >> 2) & 0x03u;
    const uint8_t rightLamp = (data[6] >> 4) & 0x03u;
    const bool hazard = (hazardReq >= 1u && hazardReq <= 8u);
    const bool leftOn  = hazard || leftReq == 1u || leftReq == 2u || leftLamp == 1u;
    const bool rightOn = hazard || rightReq == 1u || rightReq == 2u || rightLamp == 1u;
    const uint8_t dir = (leftOn && rightOn) ? 3u : leftOn ? 1u : rightOn ? 2u : 0u;
    portENTER_CRITICAL(&ultraDragMux);
    uHudTurnDir = dir;
    uHudTurnMs = ms ? ms : 1u;
    portEXIT_CRITICAL(&ultraDragMux);
    return;
  }

  // 0x257 ID257DIspeed on P4_BODY / P4_PARTY (exclude P4_CHASSIS)
  if ((bus != P4_BODY && bus != P4_PARTY) || id != 0x257u || dlc < 4u) return;

  const uint16_t raw = (uint16_t)(((data[1] >> 4) & 0x0Fu) | ((uint16_t)data[2] << 4));
  if (raw >= 0xFFFu) return; // SNA = 4095

  // Model3CAN.dbc: DI_vehicleSpeed = raw * 0.08 - 40.0 kph (raw=500 -> 0.00 kph)
  int32_t kphX100 = (int32_t)raw * 8 - 4000;
  if (kphX100 < 0) kphX100 = 0; // clamp reverse / standstill noise to 0
  const uint16_t kphX10 = (uint16_t)((kphX100 + 5) / 10);
  if (kphX10 > 3500u) return;

  const int64_t nowUs = esp_timer_get_time();

  // Read live battery discharge power (kW * 10) for peak tracking
  portENTER_CRITICAL(&ultraBattMux);
  ultraBatteryExpireLocked(millis());
  const double kw = (uBatt132Seen && uBattCurrMa<0)
      ? fabs(((double)uBattVoltMv / 1000.0) * ((double)uBattCurrMa / 1000.0) / 1000.0)
      : 0.0;
  portEXIT_CRITICAL(&ultraBattMux);
  const uint16_t kwX10 = kw > 600.0 ? 6000u : (uint16_t)(kw * 10.0 + 0.5);

  portENTER_CRITICAL(&ultraDragMux);
  // Avoid double-sampling jitter when both P4_BODY and P4_PARTY carry 0x257
  if (bus == P4_BODY) {
    uHudSpeedBodyMs = ms ? ms : 1u;
  } else if (uHudSpeedBodyMs != 0u && (uint32_t)(ms - uHudSpeedBodyMs) <= 500u) {
    portEXIT_CRITICAL(&ultraDragMux);
    return;
  }
  if (uHudSpeedMs && (uint32_t)(ms-uHudSpeedMs)>500u) {
    uDragState=UDRAG_IDLE;uRollArmed=false;uRollStartUs=0;
  }
  uHudSpeedKphX10 = kphX10;
  uHudSpeedMs = ms;

  // Standing launch state machine
  if (uDragArmed) {
    if (uDragState == UDRAG_IDLE || uDragState == UDRAG_DONE) {
      if (kphX10 < 10u) {
        uDragState = UDRAG_READY;
      }
    } else if (uDragState == UDRAG_READY) {
      if (kphX10 >= 15u) { // crossed 1.5 km/h -> launch!
        uDragState = UDRAG_RUNNING;
        uDragStartUs = nowUs;
        uDrag60Us = 0;
        uDragT060Ms = 0;
        uDragT0100Ms = 0;
        uDragT60120Ms = 0;
        uDragPeakKwX10 = kwX10;
        uDragMaxKphX10 = kphX10;
        uDragCurveCount = 1;
        uDragCurve[0] = {0u, kphX10};
        uDragLastPtMs = 0;
      }
    } else if (uDragState == UDRAG_RUNNING) {
      const uint32_t elMs = (uint32_t)((nowUs - uDragStartUs) / 1000LL);
      if (elMs>20000u || (uDragT0100Ms && elMs>uDragT0100Ms+4500u)) {
        uDragState=UDRAG_DONE;uRollArmed=false;
        portEXIT_CRITICAL(&ultraDragMux);return;
      }
      if (kwX10 > uDragPeakKwX10) uDragPeakKwX10 = kwX10;
      if (kphX10 > uDragMaxKphX10) uDragMaxKphX10 = kphX10;

      // Record curve point every 200 ms (up to 64 pts = 12.8 s)
      if (uDragCurveCount < ULTRA_DRAG_PTS && (elMs - uDragLastPtMs) >= 200u) {
        uDragCurve[uDragCurveCount++] = {(uint16_t)(elMs > 65000u ? 65000u : elMs), kphX10};
        uDragLastPtMs = elMs;
      }

      if (uDragT060Ms == 0 && kphX10 >= 600u) {
        uDragT060Ms = elMs;
        uDrag60Us = nowUs;
        if (elMs > 800u && (uPb060Ms == 0 || elMs < uPb060Ms)) { uPb060Ms = elMs; uPbDirty = true; }
      }
      if (uDragT0100Ms == 0 && kphX10 >= 1000u) {
        uDragT0100Ms = elMs;
        if (elMs > 1800u && (uPb0100Ms == 0 || elMs < uPb0100Ms)) { uPb0100Ms = elMs; uPbDirty = true; }
        if (uDragPeakKwX10 > uPbPeakKwX10) { uPbPeakKwX10 = uDragPeakKwX10; uPbDirty = true; }
      }
      if (uDrag60Us != 0 && uDragT60120Ms == 0 && kphX10 >= 1200u) {
        const uint32_t s60120 = (uint32_t)((nowUs - uDrag60Us) / 1000LL);
        uDragT60120Ms = s60120;
        if (s60120 > 1200u && (uPb60120Ms == 0 || s60120 < uPb60120Ms)) { uPb60120Ms = s60120; uPbDirty = true; }
        uDragState = UDRAG_DONE;
      }
      // Abort/finish if run timed out (>20 s) or decelerated below 5 km/h after >2 s
      if (elMs > 20000u || (elMs > 2000u && kphX10 < 50u) || (uDragT0100Ms != 0 && elMs > uDragT0100Ms + 4500u)) {
        if (uDragPeakKwX10 > uPbPeakKwX10 && uDragT060Ms != 0) { uPbPeakKwX10 = uDragPeakKwX10; uPbDirty = true; }
        uDragState = UDRAG_DONE;
      }
    }
  }

  // Independent rolling 60-120 km/h overtake timer
  if (uDragState != UDRAG_RUNNING) {
    if (kphX10 >= 500u && kphX10 < 600u) {
      uRollArmed = true;
      uRollStartUs = 0;
    } else if (uRollArmed && uRollStartUs == 0 && kphX10 >= 600u) {
      uRollStartUs = nowUs;
    } else if (uRollArmed && uRollStartUs != 0) {
      const uint32_t rMs = (uint32_t)((nowUs - uRollStartUs) / 1000LL);
      if (rMs<=15000u && kphX10 >= 1200u) {
        uDragT60120Ms = rMs;
        if (rMs > 1200u && (uPb60120Ms == 0 || rMs < uPb60120Ms)) { uPb60120Ms = rMs; uPbDirty = true; }
        uRollArmed = false; uRollStartUs = 0;
      } else if (rMs > 15000u || kphX10 < 550u) {
        uRollArmed = false; uRollStartUs = 0;
      }
    }
  }
  portEXIT_CRITICAL(&ultraDragMux);
}

static String ultraDragStatsJson() {
  UltraDragPt pts[ULTRA_DRAG_PTS];
  uint8_t nPts = 0, st = 0;
  uint16_t kph10 = 0, peakKw10 = 0, maxKph10 = 0, pbKw10 = 0;
  uint32_t t60 = 0, t100 = 0, t60120 = 0, pb60 = 0, pb100 = 0, pb60120 = 0;
  portENTER_CRITICAL(&ultraDragMux);
  const bool speedOk=ultraDragExpireLocked(millis());
  const bool pbPending=uPbDirty;
  st = uDragState;
  kph10 = uHudSpeedKphX10;
  peakKw10 = uDragPeakKwX10;
  maxKph10 = uDragMaxKphX10;
  t60 = uDragT060Ms; t100 = uDragT0100Ms; t60120 = uDragT60120Ms;
  pb60 = uPb060Ms; pb100 = uPb0100Ms; pb60120 = uPb60120Ms; pbKw10 = uPbPeakKwX10;
  nPts = uDragCurveCount;
  if (nPts > ULTRA_DRAG_PTS) nPts = ULTRA_DRAG_PTS;
  memcpy(pts, uDragCurve, nPts * sizeof(UltraDragPt));
  portEXIT_CRITICAL(&ultraDragMux);

  const char *stName = st == UDRAG_READY ? "ready" : st == UDRAG_RUNNING ? "running" : st == UDRAG_DONE ? "done" : "idle";
  String out;
  out.reserve(320 + nPts * 14);
  out += pbPending ? R"({"ok":true,"pbPending":true,)" : R"({"ok":true,"pbPending":false,)";
  out += speedOk ? R"("speedOk":true,)" : R"("speedOk":false,)";
  out += R"("state":")"; out += stName;
  out += "\",\"speedKphX10\":"; out += String(kph10);
  out += ",\"t060Ms\":"; out += String((unsigned long)t60);
  out += ",\"t0100Ms\":"; out += String((unsigned long)t100);
  out += ",\"t60120Ms\":"; out += String((unsigned long)t60120);
  out += ",\"peakKwX10\":"; out += String(peakKw10);
  out += ",\"maxKphX10\":"; out += String(maxKph10);
  out += ",\"pb060Ms\":"; out += String((unsigned long)pb60);
  out += ",\"pb0100Ms\":"; out += String((unsigned long)pb100);
  out += ",\"pb60120Ms\":"; out += String((unsigned long)pb60120);
  out += ",\"pbPeakKwX10\":"; out += String(pbKw10);
  out += ",\"curve\":[";
  for (uint8_t i = 0; i < nPts; ++i) {
    if (i) out += ',';
    out += '['; out += String(pts[i].ms); out += ','; out += String(pts[i].kphX10); out += ']';
  }
  out += "]}";
  return out;
}

// Unified ultra-fast 5 Hz payload for Fullscreen Cyber HUD
static String ultraHudStatsJson() {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraDragMux);
  const uint32_t age=ultraDragExpireLocked(millis()) ? uint32_t(millis()-uHudSpeedMs):UINT32_MAX;
  const uint16_t kph10 = age<=500u ? uHudSpeedKphX10:0;
  portEXIT_CRITICAL(&ultraDragMux);

  bool turnFresh = false;
  const uint8_t turnDir = ultraHudTurnDirLive(now, turnFresh);

  portENTER_CRITICAL(&ultraDrvMux);
  const uint8_t gear = uKdGearMs && (uint32_t)(now-uKdGearMs)<=500u?uKdGear:0;
  const bool pedalOk=uKdPedalMs && (uint32_t)(now-uKdPedalMs)<=500u;
  const uint8_t pedal = pedalOk?uKdPedalPct:0;
  const bool kdAct = uKdActive;
  portEXIT_CRITICAL(&ultraDrvMux);

  portENTER_CRITICAL(&stateMux);
  const bool apAct = gateAPActive && r79ApDasFreshLocked(now);
  const uint8_t dasSt = dasAutopilotState4;
  const bool dasValid = dasAutopilotStateValid && r79ApDasFreshLocked(now);
  portEXIT_CRITICAL(&stateMux);

  portENTER_CRITICAL(&ultraBattMux);
  ultraBatteryExpireLocked(millis());
  const bool powerOk=uBatt132Seen;
  const double v = uBatt132Seen ? (uBattVoltMv / 1000.0) : 0.0;
  const double a = uBatt132Seen ? (uBattCurrMa / 1000.0) : 0.0;
  const double pwr = (v * a) / 1000.0;
  const double soc = ultraBatteryComputeSocPctLocked();
  const double tMax = uBattTempSeen ? (uBattMaxTempX10 / 10.0) : 0.0;
  const bool battOk = uBatt292Seen || uBatt352Seen;
  const bool tempOk = uBattTempSeen;
  portEXIT_CRITICAL(&ultraBattMux);

  uint8_t stockMode = 255;
  const uint8_t driveMode = ultraDriveEffectiveModeSnapshot(stockMode);

  char buf[24];
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.u32("speedKphX10", kph10);
  jw.boolean("speedOk", age<=500u);
  jw.u32("speedAgeMs",age);
  jw.boolean("powerOk",powerOk);
  jw.boolean("pedalOk",pedalOk);
  jw.u32("gear", gear);
  jw.u32("pedalPct", pedal);
  jw.boolean("kdActive", kdAct);
  jw.u32("driveMode", driveMode); // 0=舒适, 1=运动, 2=狂暴, 255=未知
  jw.u32("stockMode", stockMode);
  jw.boolean("apActive", apAct);
  jw.u32("dasState", dasValid ? dasSt : 0u);
  jw.u32("turn", turnDir); // 0=off, 1=left, 2=right, 3=hazard/both
  snprintf(buf, sizeof(buf), "%.1f", pwr); jw.string("powerKw", buf);
  jw.boolean("socOk", battOk);
  snprintf(buf, sizeof(buf), "%.0f", soc); jw.string("socPct", buf);
  jw.boolean("tempOk", tempOk);
  snprintf(buf, sizeof(buf), "%.1f", tMax); jw.string("maxTempC", buf);
  jw.finish();
  return json;
}
