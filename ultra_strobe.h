#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Configurable High-Beam Strobe (Feature 4)
//   - Dual-path real-car adaptive BODY strobe engine:
//       1) Classic Stalk Path: BODY 0x249 (SCCM_leftStalk, 3-byte or 4-byte)
//          * Auto-detects checksum mode:
//              1 = CRC-8 (poly 0x2F ^ SCCM249_CKSUM_CTR, leftStalkChecksumPure)
//              2 = Additive (0x49 + 0x02 + d[1] + d[2]) & 0xFF  (3-byte Legacy)
//              3 = Additive (0x49 + 0x02 + d[1] + d[2] + d[3]) & 0xFF (4-byte)
//          * Non-repeating rolling counter (stock_ctr + 1, advancing past
//            uStrobeLastTxCtr so half-cycle edges never emit duplicate counters).
//       2) Refresh Steering-Wheel Button Path: BODY 0x3C2 MUX 1 (VCLEFT_switchStatus)
//          * Supports Model YL / Model Y Juniper / Model 3 Highland where the
//            high-beam flash button rides 0x3C2 MUX 1 d5[7:6] = 0b10 (0x80),
//            preserving opaque byte 7 verbatim.
//       * Automatically locks to whichever input (0x249 stalk or 0x3C2 button)
//         triggered the gesture, and selects 0x3C2 by default on refresh profiles
//         (YL / Juniper / Highland) when triggered manually from the Web UI.
//       * Emits 1 clean OFF/IDLE release frame on stop if the last injected
//         frame was ON and the driver is not physically holding the control.
//   - 3 Trigger Modes (NVS persisted, ultra/hbStrMode):
//       0 = 短拉 + 长拉 / 短按 + 长按 (Default! Short 30..500 ms, then within
//           1.2 s hold >= 280 ms to fire; sec=0 -> release-to-stop)
//       1 = 三连拉 / 三连按 (3 presses within 3 s starts, 1 press stops)
//       2 = 仅网页手动 (gestures disabled, Web UI start/stop only)
//   - Configurable half-period (ultra/hbStrHalf): 70 / 110 / 150 ms (default 110 ms)
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include "auto_blinker_pure.h"

#define ULTRA_STR_NS          "ultra"
#define ULTRA_STR_KEY_ON      "hbStrOn"
#define ULTRA_STR_KEY_MODE    "hbStrMode"   // 0=short+long, 1=triple, 2=web-only
#define ULTRA_STR_KEY_SEC     "hbStrSec"    // 0=hold-to-run / manual, 2..15 s
#define ULTRA_STR_KEY_HALF    "hbStrHalf"   // 40..250 ms half-period (default 110 ms)

static portMUX_TYPE ultraStrobeMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     uStrobeAuth = false;      // NVS persisted gesture enable
static volatile uint8_t  uStrobeMode = 0;          // 0=short+long, 1=triple, 2=web-only
static volatile uint8_t  uStrobeSec = 0;           // 0=release-to-stop / manual, 2..15 s
static volatile uint16_t uStrobeHalfMs = 110;      // half-cycle ms (default 110 ms ~= 4.5 Hz)
static volatile bool     uStrobeRunning = false;
static volatile bool     uStrobeHoldToRun = false; // true when active via short+long with sec==0
static uint32_t          uStrobeStartMs = 0;
static uint32_t          uStrobeLevelMs = 0;
static bool              uStrobePullHigh = true;
static uint32_t          uStrobeGestureAtMs = 0;
static bool              uStrobePath3c2 = false;   // false=0x249 stalk, true=0x3C2 mux1 button
static bool              uStrobeLastSentPull = false;
static bool              uStrobeNeedReleaseTx = false;

// 0x249 stalk template
static uint8_t           uStrobeTpl[4] = {0, 0, 0, 0};
static uint8_t           uStrobeTplDlc = 4;
static bool              uStrobeTplValid = false;
static uint32_t          uStrobeTplMs = 0;
static uint8_t           uStrobeStockCtr = 0;
static uint8_t           uStrobeCkMode = 1;        // 1=CRC8(YL/M3), 2=Add3, 3=Add4
static uint8_t           uStrobeLastTx[4] = {0, 0, 0, 0};
static uint32_t          uStrobeLastTxMs = 0;
static uint8_t           uStrobeLastTxCtr = 0;
static bool              uStrobeLastTxCtrValid = false;

// 0x3C2 MUX 1 steering-wheel high-beam template
static uint8_t           uStrobe3c2Tpl[8] = {};
static bool              uStrobe3c2Valid = false;
static uint32_t          uStrobe3c2Ms = 0;
static uint8_t           uStrobe3c2LastTx[8] = {};
static uint32_t          uStrobe3c2LastTxMs = 0;

static volatile bool     uStrobeNeedEdgeTx = false;
static volatile bool     uStrobeNeedRxOverride = false;

// Human input state (tracked separately per source so idle 0x249 never cancels 0x3C2 hold)
static bool              uStrobeHumanPull249 = false;
static bool              uStrobeHumanPull3c2 = false;
static uint32_t          uStrobePullDownMs = 0;
static uint32_t          uStrobeShortReleaseMs = 0;
static bool              uStrobeWaitLong = false;
static bool              uStrobeWaitLong3c2 = false;
static uint32_t          uStrobePrevPullMs = 0;
static uint8_t           uStrobePulls = 0;
static uint32_t          uStrobeWindowMs = 0;

// Diagnostics
static volatile uint32_t uStrobeRx = 0;
static volatile uint32_t uStrobeRx3c2 = 0;
static volatile uint32_t uStrobeCkBad = 0;
static volatile uint32_t uStrobeTxOk = 0;
static volatile uint32_t uStrobeTxFail = 0;
static volatile uint32_t uStrobePullEdges = 0;

static inline bool ultraStrobePrefer3c2Profile() {
  // Model YL (1), Model Y Juniper (2), Model 3 Highland (4) use steering-wheel
  // high-beam buttons on 0x3C2 MUX 1 instead of a 0x249 high-beam stalk pull.
  return activeProfileIsYl() || activeVehicleProfile == 2u || activeVehicleProfile == 4u;
}

static inline uint8_t ultraStrobeCalcChecksum(const uint8_t frame[4], uint8_t dlc,
                                              uint8_t ctr, uint8_t mode) {
  if (mode == 2u) {
    return (uint8_t)((0x49u + 0x02u + frame[1] + frame[2]) & 0xFFu);
  }
  if (mode == 3u) {
    return (uint8_t)((0x49u + 0x02u + frame[1] + frame[2] + (uint8_t(dlc >= 4u ? frame[3] : 0u))) & 0xFFu);
  }
  uint8_t tmp[4] = {frame[0], frame[1], frame[2], uint8_t(dlc >= 4u ? frame[3] : 0u)};
  return leftStalkChecksumPure(tmp, ctr);
}

static inline uint8_t ultraStrobeDetectCkMode(const uint8_t *data, uint8_t dlc) {
  const uint8_t ctr = data[1] & 0x0Fu;
  uint8_t tmp[4] = {data[0], data[1], data[2], uint8_t(dlc >= 4u ? data[3] : 0u)};
  if (data[0] == leftStalkChecksumPure(tmp, ctr)) return 1u;
  if (data[0] == (uint8_t)((0x49u + 0x02u + data[1] + data[2]) & 0xFFu)) return 2u;
  if (dlc >= 4u && data[0] == (uint8_t)((0x49u + 0x02u + data[1] + data[2] + data[3]) & 0xFFu)) return 3u;
  return 0u;
}

static void ultraStrobeLoad() {
  Preferences p;
  if (!p.begin(ULTRA_STR_NS, true)) return;
  const bool on = p.getBool(ULTRA_STR_KEY_ON, false);
  uint8_t mode = p.getUChar(ULTRA_STR_KEY_MODE, 0);
  uint8_t sec = p.getUChar(ULTRA_STR_KEY_SEC, 0);
  uint16_t half = p.getUShort(ULTRA_STR_KEY_HALF, 110);
  p.end();
  if (mode > 2) mode = 0;
  if (sec != 0 && (sec < 2 || sec > 15)) sec = 0;
  if (half < 40 || half > 250) half = 110;
  portENTER_CRITICAL(&ultraStrobeMux);
  uStrobeAuth = on;
  uStrobeMode = mode;
  uStrobeSec = sec;
  uStrobeHalfMs = half;
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static inline void ultraStrobeDisarmLocked(bool emitRelease) {
  const bool wasPull = uStrobeRunning && uStrobeLastSentPull;
  const bool humanHolding = uStrobePath3c2 ? uStrobeHumanPull3c2 : uStrobeHumanPull249;
  uStrobeRunning = false;
  uStrobeHoldToRun = false;
  uStrobeNeedEdgeTx = false;
  uStrobeNeedRxOverride = false;
  uStrobePulls = 0;
  uStrobeWaitLong = false;
  if (emitRelease && wasPull && !humanHolding) {
    uStrobeNeedReleaseTx = true;
  }
}

static bool ultraStrobeSave(bool auth, uint8_t mode, uint8_t sec, uint16_t halfMs) {
  if (mode > 2) mode = 0;
  if (sec != 0 && (sec < 2 || sec > 15)) sec = 0;
  if (halfMs < 40) halfMs = 40; else if (halfMs > 250) halfMs = 250;
  Preferences p;
  if (!p.begin(ULTRA_STR_NS, false)) return false;
  const bool ok = p.putBool(ULTRA_STR_KEY_ON, auth) == sizeof(bool) &&
                  p.putUChar(ULTRA_STR_KEY_MODE, mode) == 1 &&
                  p.putUChar(ULTRA_STR_KEY_SEC, sec) == 1 &&
                  p.putUShort(ULTRA_STR_KEY_HALF, halfMs) == sizeof(uint16_t);
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraStrobeMux);
    uStrobeAuth = auth;
    uStrobeMode = mode;
    uStrobeSec = sec;
    uStrobeHalfMs = halfMs;
    if (!auth) ultraStrobeDisarmLocked(true);
    portEXIT_CRITICAL(&ultraStrobeMux);
  }
  return ok;
}

static void ultraStrobeSetRunning(bool run) {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraStrobeMux);
  if (run) {
    const bool has249 = uStrobeTplValid && (uint32_t)(now - uStrobeTplMs) <= 300u;
    const bool has3c2 = uStrobe3c2Valid && (uint32_t)(now - uStrobe3c2Ms) <= 500u;
    if (has3c2 && (ultraStrobePrefer3c2Profile() || !has249)) {
      uStrobePath3c2 = true;
    } else if (has249) {
      uStrobePath3c2 = false;
    } else if (has3c2) {
      uStrobePath3c2 = true;
    }
    uStrobeRunning = true;
    uStrobeHoldToRun = false;
    uStrobePullHigh = true;
    uStrobeStartMs = now ? now : 1u;
    uStrobeLevelMs = now ? now : 1u;
    uStrobeNeedEdgeTx = true;
    uStrobeNeedReleaseTx = false;
    uStrobeGestureAtMs = 0;
    uStrobePulls = 0;
    uStrobeWaitLong = false;
  } else {
    ultraStrobeDisarmLocked(true);
  }
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static inline void ultraStrobeFeedGestureLocked(bool pulled, bool prevPulled,
                                                bool is3c2, uint32_t ms) {
  const bool rising = pulled && !prevPulled;
  const bool falling = !pulled && prevPulled;

  // If currently strobing on this path and stock disagrees with desired level,
  // arm an immediate stock-synchronized override frame!
  if (uStrobeRunning && uStrobePath3c2 == is3c2) {
    if ((uStrobePullHigh && !pulled) || (!uStrobePullHigh && pulled)) {
      uStrobeNeedRxOverride = true;
    }
  }

  if (rising && (uint32_t)(ms - uStrobePrevPullMs) >= 35u) {
    uStrobePrevPullMs = ms;
    uStrobePullDownMs = ms;
    uStrobePullEdges++;

    if (uStrobeRunning && !uStrobeHoldToRun) {
      if (uStrobeGestureAtMs == 0 || (uint32_t)(ms - uStrobeGestureAtMs) >= 550u) {
        ultraStrobeDisarmLocked(true);
      }
    } else if (uStrobeAuth && uStrobeMode == 1u) {
      if (uStrobePulls == 0 || (uint32_t)(ms - uStrobeWindowMs) > 3000u) {
        uStrobeWindowMs = ms;
        uStrobePulls = 1;
      } else {
        uStrobePulls++;
      }
      if (uStrobePulls >= 3u) {
        uStrobePath3c2 = is3c2;
        uStrobeRunning = true;
        uStrobeHoldToRun = false;
        uStrobePullHigh = true;
        uStrobeStartMs = ms ? ms : 1u;
        uStrobeLevelMs = ms ? ms : 1u;
        uStrobeNeedEdgeTx = true;
        uStrobeNeedReleaseTx = false;
        uStrobeGestureAtMs = ms;
        uStrobePulls = 0;
      }
    }
  }

  // Mode 0: Short press (30..500 ms) followed within 1200 ms by Long press (>= 280 ms)
  if (uStrobeAuth && uStrobeMode == 0u) {
    if (falling) {
      if (uStrobeRunning && uStrobeHoldToRun && uStrobePath3c2 == is3c2) {
        ultraStrobeDisarmLocked(true);
      } else if (!uStrobeRunning) {
        const uint32_t dur = (uint32_t)(ms - uStrobePullDownMs);
        if (dur >= 30u && dur <= 500u) {
          uStrobeWaitLong = true;
          uStrobeWaitLong3c2 = is3c2;
          uStrobeShortReleaseMs = ms;
        } else {
          uStrobeWaitLong = false;
        }
      }
    } else if (pulled && !uStrobeRunning && uStrobeWaitLong && uStrobeWaitLong3c2 == is3c2) {
      if ((uint32_t)(uStrobePullDownMs - uStrobeShortReleaseMs) <= 1200u) {
        if ((uint32_t)(ms - uStrobePullDownMs) >= 280u) {
          uStrobePath3c2 = is3c2;
          uStrobeRunning = true;
          uStrobeHoldToRun = (uStrobeSec == 0u);
          uStrobePullHigh = true;
          uStrobeStartMs = ms ? ms : 1u;
          uStrobeLevelMs = ms ? ms : 1u;
          uStrobeNeedEdgeTx = true;
          uStrobeNeedReleaseTx = false;
          uStrobeGestureAtMs = ms;
          uStrobeWaitLong = false;
        }
      } else {
        uStrobeWaitLong = false;
      }
    }
  }
}

static void ultraStrobeObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                               const uint8_t *data, uint32_t ms) {
  if (bus != P4_BODY || !data) return;

  // Path 2: 0x3C2 MUX 1 (VCLEFT_switchStatus) — steering-wheel high-beam button
  // on Model YL / Model Y Juniper / Model 3 Highland (d5 bits 7..6: 0b10 = ON).
  if (id == 0x3C2u && dlc == 8u && (data[0] & 0x03u) == 1u) {
    portENTER_CRITICAL(&ultraStrobeMux);
    const bool isOwnEcho = (uStrobe3c2LastTxMs != 0u &&
                            (uint32_t)(ms - uStrobe3c2LastTxMs) <= 30u &&
                            memcmp(data, uStrobe3c2LastTx, 8u) == 0);
    if (isOwnEcho) {
      portEXIT_CRITICAL(&ultraStrobeMux);
      return;
    }
    uStrobeRx3c2++;
    memcpy(uStrobe3c2Tpl, data, 8u);
    uStrobe3c2Valid = true;
    uStrobe3c2Ms = ms ? ms : 1u;

    const uint8_t hb = (uint8_t)((data[5] >> 6) & 0x03u);
    const bool pulled = (hb == 1u || hb == 2u);
    const bool prev = uStrobeHumanPull3c2;
    uStrobeHumanPull3c2 = pulled;
    ultraStrobeFeedGestureLocked(pulled, prev, true, ms);
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }

  // Path 1: 0x249 (SCCM_leftStalk) — classic stalk high-beam pull
  if (id != 0x249u || dlc < 3u || dlc > 4u) return;
  const uint8_t ctr = data[1] & 0x0Fu;
  const uint8_t detCk = ultraStrobeDetectCkMode(data, dlc);

  portENTER_CRITICAL(&ultraStrobeMux);
  uStrobeRx++;
  if (detCk == 0u) {
    uStrobeCkBad++;
    uStrobeTplValid = false;
    if (!uStrobePath3c2) ultraStrobeDisarmLocked(false);
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }

  // Ignore loopback echo of our own TX if present
  const bool isOwnEcho = (uStrobeLastTxMs != 0 && (uint32_t)(ms - uStrobeLastTxMs) <= 30u &&
                          memcmp(data, uStrobeLastTx, dlc) == 0);
  if (isOwnEcho) {
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }

  // Latch exact DLC, template bytes, rolling counter, and auto-detected CRC mode!
  memset(uStrobeTpl, 0, sizeof(uStrobeTpl));
  memcpy(uStrobeTpl, data, dlc);
  uStrobeTplDlc = dlc;
  uStrobeTplValid = true;
  uStrobeTplMs = ms ? ms : 1u;
  uStrobeStockCtr = ctr;
  uStrobeCkMode = detCk;

  const uint8_t dir = (data[1] >> 4) & 0x03u; // 1 = PULL (flash), 2 = PUSH (highbeam)
  const bool pulled = (dir == 1u);
  const bool prev = uStrobeHumanPull249;
  uStrobeHumanPull249 = pulled;
  ultraStrobeFeedGestureLocked(pulled, prev, false, ms);
  portEXIT_CRITICAL(&ultraStrobeMux);
}

// Called from P4_BODY CAN task (~1 ms loop):
// Emits stock-synchronized frames on either 0x249 (stalk) or 0x3C2 MUX 1 (button).
static void ultraStrobeTick() {
  const uint32_t now = (uint32_t)millis();
  const uint32_t epoch = canTxEpochSnapshot();
  if (!epoch) return;

  bool sendNow = false;
  bool use3c2 = false;
  bool isRelease = false;
  bool pullVal = false;
  uint8_t frame[8] = {};
  uint8_t dlc = 4u;
  uint8_t txCtr = 0u;

  portENTER_CRITICAL(&ultraStrobeMux);
  if (uStrobeWaitLong) {
    const bool humanHold = uStrobeWaitLong3c2 ? uStrobeHumanPull3c2 : uStrobeHumanPull249;
    if (!humanHold && (uint32_t)(now - uStrobeShortReleaseMs) > 1200u) {
      uStrobeWaitLong = false;
    }
  }

  const bool tpl249Fresh = uStrobeTplValid && (uint32_t)(now - uStrobeTplMs) <= 300u;
  const bool tpl3c2Fresh = uStrobe3c2Valid && (uint32_t)(now - uStrobe3c2Ms) <= 500u;

  if (uStrobeRunning) {
    if ((uStrobePath3c2 && !tpl3c2Fresh) || (!uStrobePath3c2 && !tpl249Fresh)) {
      ultraStrobeDisarmLocked(false);
    } else {
      const uint32_t maxMs = uStrobeSec == 0 ? 30000u : (uint32_t)uStrobeSec * 1000u;
      if ((uint32_t)(now - uStrobeStartMs) >= maxMs) {
        ultraStrobeDisarmLocked(true);
      } else {
        const uint16_t halfMs = uStrobeHalfMs;
        if (uStrobeLevelMs == 0 || (uint32_t)(now - uStrobeLevelMs) >= halfMs) {
          if (uStrobeLevelMs != 0) uStrobePullHigh = !uStrobePullHigh;
          uStrobeLevelMs = now ? now : 1u;
          uStrobeNeedEdgeTx = true;
        }
        if (uStrobeNeedEdgeTx || uStrobeNeedRxOverride) {
          uStrobeNeedEdgeTx = false;
          uStrobeNeedRxOverride = false;
          use3c2 = uStrobePath3c2;
          pullVal = uStrobePullHigh;
          sendNow = true;
        }
      }
    }
  }

  if (!sendNow && uStrobeNeedReleaseTx) {
    uStrobeNeedReleaseTx = false;
    use3c2 = uStrobePath3c2;
    if ((use3c2 && tpl3c2Fresh) || (!use3c2 && tpl249Fresh)) {
      pullVal = false;
      isRelease = true;
      sendNow = true;
    }
  }

  if (sendNow) {
    if (use3c2) {
      dlc = 8u;
      memcpy(frame, uStrobe3c2Tpl, 8u);
      // 0x3C2 MUX 1: d5[7:6] = 0b10 (0x80) ON / 0b00 (0x00) OFF; byte 7 verbatim
      frame[5] = (uint8_t)((frame[5] & 0x3Fu) | (pullVal ? 0x80u : 0x00u));
    } else {
      dlc = uStrobeTplDlc;
      memcpy(frame, uStrobeTpl, dlc);
      // Never repeat the exact same rolling counter on back-to-back TX edges
      txCtr = (uint8_t)((uStrobeStockCtr + 1u) & 0x0Fu);
      if (uStrobeLastTxCtrValid && txCtr == uStrobeLastTxCtr) {
        txCtr = (uint8_t)((uStrobeLastTxCtr + 1u) & 0x0Fu);
      }
      frame[1] = (uint8_t)((frame[1] & 0xC0u) | (pullVal ? 0x10u : 0x00u) | txCtr);
      frame[0] = ultraStrobeCalcChecksum(frame, dlc, txCtr, uStrobeCkMode);
    }
  }
  portEXIT_CRITICAL(&ultraStrobeMux);

  if (!sendNow) return;

  portENTER_CRITICAL(&blinkAMux);
  const bool busy = activeTurn != STALK_IDLE || blinkerTxRequestState.pendingDir != 0u;
  portEXIT_CRITICAL(&blinkAMux);
  if (busy || (!use3c2 && (frame[2] & 15u) != 0u)) return;

  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(1)) != pdTRUE) {
    // Re-arm pending edge/release instead of silently dropping the flash transition
    portENTER_CRITICAL(&ultraStrobeMux);
    if (isRelease) uStrobeNeedReleaseTx = true;
    else if (uStrobeRunning) uStrobeNeedEdgeTx = true;
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }

  bool sentOk = false;
  if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
      canTxBarrierState.epoch == epoch && (uStrobeRunning || isRelease) &&
      (use3c2 ? uStrobe3c2Valid : uStrobeTplValid) &&
      (P4_BODY != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
    CanFrame out = {};
    out.bus = P4_BODY;
    out.can_id = use3c2 ? 0x3C2u : 0x249u;
    out.can_dlc = dlc;
    memcpy(out.data, frame, dlc);
    const esp_err_t err = p4CanSendFrame(&out);
    if (err == ESP_OK) {
      uStrobeTxOk++;
      sentOk = true;
    } else {
      uStrobeTxFail++;
    }
  }
  xSemaphoreGive(canTxBarrierMutex);

  if (sentOk) {
    portENTER_CRITICAL(&ultraStrobeMux);
    uStrobeLastSentPull = pullVal;
    if (use3c2) {
      memcpy(uStrobe3c2LastTx, frame, 8u);
      uStrobe3c2LastTxMs = now ? now : 1u;
    } else {
      memcpy(uStrobeLastTx, frame, dlc);
      uStrobeLastTxMs = now ? now : 1u;
      uStrobeLastTxCtr = txCtr;
      uStrobeLastTxCtrValid = true;
    }
    portEXIT_CRITICAL(&ultraStrobeMux);
  }
}

static String ultraStrobeStatsJson() {
  uint8_t tpl[4] = {};
  uint8_t dlc = 4, ckMode = 1;
  portENTER_CRITICAL(&ultraStrobeMux);
  const bool auth = uStrobeAuth, run = uStrobeRunning, holdRun = uStrobeHoldToRun;
  const uint8_t mode = uStrobeMode, sec = uStrobeSec;
  const uint16_t half = uStrobeHalfMs;
  const bool tplOk = uStrobeTplValid, tpl3c2Ok = uStrobe3c2Valid, waitL = uStrobeWaitLong;
  const bool use3c2 = uStrobePath3c2 || (tpl3c2Ok && (ultraStrobePrefer3c2Profile() || !tplOk));
  dlc = uStrobeTplDlc;
  ckMode = uStrobeCkMode;
  memcpy(tpl, uStrobeTpl, 4);
  portEXIT_CRITICAL(&ultraStrobeMux);

  char hex[13] = {};
  if (tplOk) {
    for (uint8_t i = 0; i < dlc && i < 4u; ++i) snprintf(hex + i * 2, 3, "%02X", tpl[i]);
  }
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("auth", auth);
  jw.u32("mode", mode);
  jw.u32("sec", sec);
  jw.u32("halfMs", half);
  jw.boolean("running", run);
  jw.boolean("holdToRun", holdRun);
  jw.boolean("waitLong", waitL);
  jw.boolean("tplValid", tplOk);
  jw.boolean("tpl3c2Valid", tpl3c2Ok);
  jw.string("path", use3c2 ? "0x3C2" : "0x249");
  jw.u32("tplDlc", dlc);
  jw.u32("ckMode", ckMode);
  jw.string("tplHex", hex);
  jw.u32("rx249", uStrobeRx);
  jw.u32("rx3c2", uStrobeRx3c2);
  jw.u32("ckBad", uStrobeCkBad);
  jw.u32("pullEdges", uStrobePullEdges);
  jw.u32("txOk", uStrobeTxOk);
  jw.u32("txFail", uStrobeTxFail);
  jw.finish();
  return json;
}
