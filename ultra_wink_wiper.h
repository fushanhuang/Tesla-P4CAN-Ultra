#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Wink Thank-You & AP Auto-Wiper Off (Features 4 & 5)
//
// 4) "左右眨眼" 礼貌致谢 / 打招呼 (Wink Thank-You):
//    - Uses requestBlinkerTx(dir, ...) with the EXACT dir convention:
//        dir = 1 (LEFT) / dir = 2 (RIGHT)
//      (internally translated to STALK_DOWN_1 / STALK_UP_1 on stalk cars and
//      0x3C2 left/right button presses on stalkless cars!).
//    - Alternates Left -> Right -> Left -> Right (configurable 1..3 rounds,
//      configurable beat interval 400..1000 ms, default 2 rounds @ 650 ms so
//      each 350 ms Legacy pulse completes cleanly before switching sides).
//    - Final cancel step checks real 0x3F5 lamp state (ultraHudTurnDirLive) so
//      it cancels cleanly only if that side is still blinking!
//
// 5) AP 下强制关闭「自动雨刮」 (AP Auto-Wiper Suppressor):
//    - Based on verified Model 3/Y DBC: 0x3E9 DAS_bodyControls on P4_BODY:
//        byte0 bits 7..4 = DAS_wiperSpeed (0 = OFF)
//        byte6 bits 7..4 = DAS_bodyControlsCounter
//        byte7           = teslaAdditiveChecksumPure(0x3E9, data)
//    - Automatically pauses for 20 s whenever the driver physically presses
//      the wiper button on 0x249:
//        SCCM_washWipeButtonStatus : 14|2@1+ = (data[1] >> 6) & 0x03 (1 or 2)
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include "tesla_can_fields_pure.h"

#define ULTRA_WW_NS             "ultra"
#define ULTRA_WW_KEY_WINK_CYC   "winkCyc"
#define ULTRA_WW_KEY_WINK_MS    "winkMs"
#define ULTRA_WW_KEY_WIPER_ON   "apWiperOff"
#define ULTRA_WW_KEY_WIPER_ALL  "wiperAll"

static portMUX_TYPE ultraWwMux = portMUX_INITIALIZER_UNLOCKED;

// Wink Thank-You state
static volatile uint8_t  uWinkCycles = 2;       // 1..3 rounds (each round = L + R)
static volatile uint16_t uWinkStepMs = 650;     // 400..1000 ms per wink
static volatile bool     uWinkRunning = false;
static volatile uint8_t  uWinkStepIdx = 0;      // 0..totalSteps (last step = cancel tap)
static volatile uint8_t  uWinkTotalSteps = 0;
static volatile uint8_t  uWinkLastDir = 0;      // 0=none, 1=left, 2=right
static volatile uint32_t uWinkNextMs = 0;
static volatile uint32_t uWinkToken = 1000;
static volatile uint32_t uWinkTriggered = 0;
static uint32_t uWinkRejected=0;
static uint8_t  uWinkRetries=0;
static uint32_t uWinkAcceptedToken=0, uWinkAcceptedMs=0;

// AP Auto-Wiper Off state (0x3E9 DAS_bodyControls)
static volatile bool     uWiperOffEnabled = false;
static volatile bool     uWiperAlways = false;   // false=only in AP, true=always
static volatile uint8_t  uWiperLastReq = 0;
static volatile uint32_t uWiperSuppressed = 0;
static volatile uint32_t uWiperManualPauseUntilMs = 0;

static void ultraWinkWiperLoad() {
  Preferences p;
  if (!p.begin(ULTRA_WW_NS, true)) return;
  uint8_t cyc = p.getUChar(ULTRA_WW_KEY_WINK_CYC, 2);
  uint16_t ms = p.getUShort(ULTRA_WW_KEY_WINK_MS, 650);
  const bool wOn = p.getBool(ULTRA_WW_KEY_WIPER_ON, false);
  const bool wAll = p.getBool(ULTRA_WW_KEY_WIPER_ALL, false);
  p.end();
  if (cyc < 1) cyc = 1; else if (cyc > 3) cyc = 3;
  if (ms < 400) ms = 650; else if (ms > 1000) ms = 1000;
  portENTER_CRITICAL(&ultraWwMux);
  uWinkCycles = cyc;
  uWinkStepMs = ms;
  uWiperOffEnabled = wOn;
  uWiperAlways = wAll;
  portEXIT_CRITICAL(&ultraWwMux);
}

static bool ultraWinkSaveConfig(uint8_t cycles, uint16_t stepMs) {
  if (cycles < 1) cycles = 1; else if (cycles > 3) cycles = 3;
  if (stepMs < 400) stepMs = 400; else if (stepMs > 1000) stepMs = 1000;
  Preferences p;
  if (!p.begin(ULTRA_WW_NS, false)) return false;
  const bool ok = p.putUChar(ULTRA_WW_KEY_WINK_CYC, cycles) == 1 &&
                  p.putUShort(ULTRA_WW_KEY_WINK_MS, stepMs) == sizeof(uint16_t);
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraWwMux);
    uWinkCycles = cycles;
    uWinkStepMs = stepMs;
    portEXIT_CRITICAL(&ultraWwMux);
  }
  return ok;
}

static void ultraWinkStop();
static void ultraWinkStart() {
  if (canUsbPassive() || canTxAdministrativeHold || uWinkRunning) return;
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraWwMux);
  uWinkTotalSteps = (uint8_t)(uWinkCycles * 2u); // L, R, L, R... + 1 final cancel step
  uWinkStepIdx = 0;
  uWinkLastDir = 0;
  uWinkRetries = 0;
  uWinkNextMs = now;
  uWinkRunning = true;
  uWinkTriggered++;
  portEXIT_CRITICAL(&ultraWwMux);
}

static void ultraWinkStop() {
  portENTER_CRITICAL(&ultraWwMux);
  uWinkRunning = false;
  ++uWinkToken;
  // Only retract a pending request still owned by this sequence.
  portENTER_CRITICAL(&blinkAMux);
  if (uWinkAcceptedToken && blinkLegacyWinkOwner==uWinkAcceptedToken &&
      oneShotSource==BLINKER_TX_SOURCE_S3XY_PURE) {
    blinkerTxCancelLegacyLocked();
    blinkLegacyWinkOwner=0;
  }
  auto &r=blinkerTxRequestState;
  if (uWinkAcceptedToken && r.pendingSource==BLINKER_TX_SOURCE_S3XY_PURE &&
      r.requestedMs==uWinkAcceptedMs &&
      r.lastToken[BLINKER_TX_SOURCE_S3XY_PURE-BLINKER_TX_SOURCE_AUTO_PURE]==uWinkAcceptedToken) {
    r.pendingDir=0;r.pendingSource=BLINKER_TX_SOURCE_NONE_PURE;r.requestedMs=0;
  }
  portEXIT_CRITICAL(&blinkAMux);
  uWinkAcceptedToken=0;
  uWinkRetries=0;
  portEXIT_CRITICAL(&ultraWwMux);
}

static bool ultraWiperSaveConfig(bool on, bool always) {
  Preferences p;
  if (!p.begin(ULTRA_WW_NS, false)) return false;
  const bool ok = p.putBool(ULTRA_WW_KEY_WIPER_ON, on) == sizeof(bool) &&
                  p.putBool(ULTRA_WW_KEY_WIPER_ALL, always) == sizeof(bool);
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraWwMux);
    uWiperOffEnabled = on;
    uWiperAlways = always;
    portEXIT_CRITICAL(&ultraWwMux);
  }
  return ok;
}

static void ultraWinkWiperObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                                  const uint8_t *data, uint32_t epoch, uint32_t ms) {
  if (!data || bus != P4_BODY) return;

  // Model3CAN.dbc 0x249 ID249SCCMLeftStalk:
  //   SCCM_washWipeButtonStatus : 14|2@1+ = (data[1] >> 6) & 0x03
  //   (0=NOT_PRESSED, 1=1ST_DETENT, 2=2ND_DETENT, 3=SNA)
  if (id == 0x249u && dlc == 4u) {
    const uint8_t ctr = data[1] & 0x0Fu;
    if (data[0] == leftStalkChecksumPure(data, ctr)) {
      const uint8_t washWipe = (uint8_t)((data[1] >> 6) & 0x03u);
      if (washWipe == 1u || washWipe == 2u) {
        portENTER_CRITICAL(&ultraWwMux);
        uWiperManualPauseUntilMs = ms + 20000u; // yield 20 s to human wipe
        portEXIT_CRITICAL(&ultraWwMux);
      }
    }
    return;
  }

  if (id==0x3e9u && dlc==8 && data[7]==teslaAdditiveChecksumPure(id,data)) {
    portENTER_CRITICAL(&ultraWwMux);
    uWiperLastReq=data[0]>>4;
    portEXIT_CRITICAL(&ultraWwMux);
  }
}

// Lighting is the sole body-controls composer. Manual input has priority.
static bool ultraWiperRequested(uint32_t now) {
  portENTER_CRITICAL(&ultraWwMux);
  const bool requested=uWiperOffEnabled && (uWiperAlways || gateAPActive) &&
      !(uWiperManualPauseUntilMs && (int32_t)(uWiperManualPauseUntilMs-now)>0);
  portEXIT_CRITICAL(&ultraWwMux);
  return requested;
}
static void ultraWiperSent() {
  portENTER_CRITICAL(&ultraWwMux);
  ++uWiperSuppressed;
  portEXIT_CRITICAL(&ultraWwMux);
}

static void ultraWinkTick() {
  const uint32_t now=millis();
  bool fresh=false;
  const uint8_t live=ultraHudTurnDirLive(now,fresh);
  portENTER_CRITICAL(&ultraWwMux);
  if (!uWinkRunning || (int32_t)(now-uWinkNextMs)<0) {
    portEXIT_CRITICAL(&ultraWwMux);return;
  }
  const bool cancel=uWinkStepIdx>=uWinkTotalSteps;
  const uint8_t dir=cancel ? uWinkLastDir : (uWinkStepIdx&1u)?2u:1u;
  // On the final cancel step, ALWAYS cancel the last wink direction unless
  // fresh 0x3F5 explicitly proves the driver activated hazards or switched
  // to the opposite direction. Never skip cancel on dark half-cycles or stale
  // 0x3F5 frames (which previously left the last turn signal stuck ON on YL).
  const bool driverTookOver = fresh && (live==3u || (live!=0u && live!=dir));
  if (canUsbPassive() || canTxAdministrativeHold || (cancel && driverTookOver)) {
    portEXIT_CRITICAL(&ultraWwMux);
    ultraWinkStop();return;
  }
  const uint32_t token=++uWinkToken;
  const bool accepted=requestBlinkerTx(dir,BLINKER_TX_SOURCE_S3XY_PURE,token,now,true);
  if(!accepted) {
    // Transiently busy (e.g. previous pulse still releasing): retry cleanly
    // instead of aborting mid-sequence and leaving a turn signal blinking.
    if (++uWinkRetries < 15u) {
      uWinkNextMs = now + 30u;
    } else {
      ++uWinkRejected;
      uWinkRetries = 0;
      uWinkRunning = false;
    }
  } else {
    uWinkRetries = 0;
    uWinkAcceptedToken=token;uWinkAcceptedMs=now;
    if(cancel) {
      uWinkRunning=false;
    } else {
      const uint8_t curIdx = uWinkStepIdx;
      uWinkLastDir=dir;
      ++uWinkStepIdx;
      // Cold-start OFF->LEFT lights ~120 ms sooner than L<->R cross-switches
      // on VCFRONT; compensate beat 0->1 and give the final flash +150 ms hold
      // before cancelling so beat 1->2 is even and the last flash is never cut.
      uint32_t waitMs = uWinkStepMs;
      if (curIdx == 0u) {
        waitMs = (uWinkStepMs > 520u) ? (uint32_t)(uWinkStepMs - 120u) : 400u;
      } else if (uWinkStepIdx >= uWinkTotalSteps) {
        waitMs = (uint32_t)uWinkStepMs + 150u;
      }
      uWinkNextMs=now+waitMs;
    }
  }
  portEXIT_CRITICAL(&ultraWwMux);
}

static String ultraWinkWiperStatsJson() {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraWwMux);
  const uint8_t cyc = uWinkCycles;
  const uint16_t ms = uWinkStepMs;
  const bool run = uWinkRunning;
  const uint32_t trig = uWinkTriggered;
  const bool wOn = uWiperOffEnabled;
  const bool wAll = uWiperAlways;
  const uint8_t wReq = uWiperLastReq;
  const uint32_t wSup = uWiperSuppressed;
  const bool wPaused = (uWiperManualPauseUntilMs != 0 && (int32_t)(uWiperManualPauseUntilMs - now) > 0);
  portEXIT_CRITICAL(&ultraWwMux);

  portENTER_CRITICAL(&stateMux);
  const bool apOn = gateAPActive;
  portEXIT_CRITICAL(&stateMux);

  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.u32("winkCycles", cyc);
  jw.u32("winkStepMs", ms);
  jw.boolean("winkRunning", run);
  jw.u32("winkTriggered", trig);
  jw.u32("winkRejected",uWinkRejected);
  jw.boolean("wiperOff", wOn);
  jw.boolean("wiperAlways", wAll);
  jw.boolean("wiperPaused", wPaused);
  jw.boolean("apActive", apOn);
  jw.u32("wiperLastReq", wReq);
  jw.u32("wiperSuppressed", wSup);
  jw.finish();
  return json;
}
