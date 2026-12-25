#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Walk-Away Autopark (Experimental, Closed-Course Only)
//
// Real-vehicle proven CAN path for Model 3 / Y:
//   - RX feedback: 0x399 DAS_status ONLY (bit24 ready, bit25 parked, bit26 waitBrake)
//                  (NEVER let 0x39B DAS_status2 overwrite 0x399 autopark flags!)
//   - RX optional: 0x24E PARK_pscVehSlot (diagnostic display only; never blocks Vision Autopark)
//   - TX command : 0x293 UI_chassisControl (byte3 high nibble: 12=BEGIN or stock 1..4, 7=ABORT)
//   - TX simulate: 0x30A / 0x3A1 / 0x3C2 / 0x102 / 0x2E1 (seat / buckle / door closed)
//                  Active whenever master switch is ON and not DONE/ABORTING so the driver
//                  can unbuckle & exit both BEFORE and DURING autopark (supports both
//                  touchscreen-Start walk-away and phone-triggered remote Start).
//   - Cleanup    : Non-blocking 3-pass stock restoration with advancing counters on DONE,
//                  ABORT, or master OFF so Walk-Away Lock & auto window-close work cleanly.
//   - Safety     : Session-only (boot OFF, never saved to NVS), 120s idle auto-disarm,
//                  drive-mode interlock, zero delay(), zero canTxBarrierMutex re-entry.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

enum UapPhase : uint8_t {
  UAP_IDLE     = 0u,
  UAP_ARMED    = 1u,
  UAP_BEGIN    = 2u,
  UAP_PARKING  = 3u,
  UAP_ABORTING = 4u,
  UAP_DONE     = 5u,
  UAP_FAULT    = 6u
};

enum UapReason : uint8_t {
  UAP_REASON_NONE         = 0u,
  UAP_REASON_ARMED        = 1u,
  UAP_REASON_RUNNING      = 2u,
  UAP_REASON_DONE         = 3u,
  UAP_REASON_ABORTED      = 4u,
  UAP_REASON_TIMEOUT      = 5u,
  UAP_REASON_STOCK_LOST   = 6u,
  UAP_REASON_TX_STALL     = 7u,
  UAP_REASON_DRIVE_MODE   = 8u,
  UAP_REASON_FEEDBACK     = 9u,
  UAP_REASON_PENDING      = 10u,
  UAP_REASON_STOP_PENDING = 11u,
  UAP_REASON_STOP_FAILED  = 12u,
  UAP_REASON_PARK_CONFIRM = 13u,
  UAP_REASON_WAIT_BRAKE   = 14u
};

static constexpr uint8_t  UAP_REQ_NONE             = 0u;
static constexpr uint8_t  UAP_REQ_BEGIN            = 12u;
static constexpr uint8_t  UAP_REQ_ABORT            = 7u;

static constexpr uint32_t UAP_STOCK_FRESH_MS       = 600u;
static constexpr uint32_t UAP_STOCK_LOST_FAULT_MS  = 2000u;
static constexpr uint32_t UAP_DAS_FRESH_MS         = 1200u;
static constexpr uint32_t UAP_SLOT_FRESH_MS        = 1500u;
static constexpr uint32_t UAP_SIM_FRESH_MS         = 3000u;
static constexpr uint32_t UAP_RESEND_293_MS        = 50u;
static constexpr uint32_t UAP_RESEND_293_PARK_MS   = 100u;
static constexpr uint32_t UAP_TX_STALL_MS          = 1800u;
static constexpr uint32_t UAP_ARM_WINDOW_MS        = 30000u;
static constexpr uint32_t UAP_BEGIN_TO_PARK_MS     = 1500u;
static constexpr uint32_t UAP_RUN_TIMEOUT_MS       = 120000u;
static constexpr uint32_t UAP_ENABLE_TIMEOUT_MS    = 120000u;
static constexpr uint32_t UAP_ABORT_HOLD_MS        = 1000u;
static constexpr uint32_t UAP_FAULT_RECOVER_MS     = 3000u;
static constexpr uint32_t UAP_DONE_DISARM_MS       = 1500u;
static constexpr uint32_t UAP_PARKED_CONFIRM_MS    = 400u;
static constexpr uint8_t  UAP_RESTORE_PASSES       = 3u;
static constexpr uint32_t UAP_RESTORE_INTERVAL_MS  = 15u;
static constexpr uint32_t UAP_ECHO_GUARD_MS        = 12u;
static constexpr uint32_t UAP_DUAL_MUX_FRESH_MS    = 500u;
static constexpr uint32_t UAP_REINFORCE_DELAY_MS   = 15u;

struct UapFrameCache {
  bool     valid;
  uint8_t  bus;
  uint8_t  dlc;
  uint32_t ms;
  uint8_t  data[8];
};

struct UapSeedTracker {
  bool     locked;
  bool     havePrev;
  uint8_t  seed;
  uint8_t  prevSeed;
  uint8_t  prevCtr;
  uint32_t lastRxMs;
  uint32_t prevMs;
};

struct UapTxGuard {
  bool     valid;
  uint8_t  lastTxCtr;
  uint8_t  lastTxDlc;
  uint32_t lastTxMs;
  uint8_t  lastTxData[8];
};

static portMUX_TYPE &uApMux = ultraDrvMux;

static volatile bool     uApEnabled          = false;
static volatile uint32_t uApEnabledAtMs      = 0u;
static volatile uint8_t  uApPhase            = UAP_IDLE;
static volatile uint8_t  uApRequest          = UAP_REQ_NONE;
static volatile uint8_t  uApLastReason       = UAP_REASON_NONE;
static volatile uint8_t  uApActiveDir        = 0u; // 1..4 if stock 0x293 had 1..4, else 0 -> sends 12
static volatile uint32_t uApSession          = 0u;
static volatile uint32_t uApArmMs            = 0u;
static volatile uint32_t uApPhaseMs          = 0u;
static volatile uint32_t uApDeadlineMs       = 0u;
static volatile uint32_t uApAbortUntilMs     = 0u;
static volatile uint32_t uApLastTxMs         = 0u;
static volatile uint32_t uApLastAcceptedMs   = 0u;
static volatile uint32_t uApStartedMs        = 0u;
static volatile uint32_t uApSessionTxOk      = 0u;
static volatile uint32_t uApTxOk             = 0u;
static volatile uint32_t uApTxFail           = 0u;
static volatile uint32_t uApSimTxOk          = 0u;
static volatile uint32_t uApSimTxFail        = 0u;
static volatile uint32_t uApRestoreCount     = 0u;
static volatile int32_t  uApLastErr          = 0;

// Per-ID diagnostics for field verification across Model 3 / Y revisions
static volatile uint32_t uApRx3a1Total       = 0u;
static volatile uint32_t uAp3a1CkReject      = 0u;
static volatile uint32_t uApTx3a1Ok          = 0u;
static volatile uint32_t uApRx30aTotal       = 0u;
static volatile uint32_t uApTx30aOk          = 0u;
static volatile uint32_t uApTx3c2Ok          = 0u;
static volatile uint32_t uApTx102Ok          = 0u;
static volatile uint32_t uApTx2e1Ok          = 0u;
static volatile uint8_t  uApBusMask3a1       = 0u;
static volatile uint32_t uAp3a1LastSimTxMs   = 0u;
static volatile uint32_t uAp3a1MaxGapMs      = 0u;

static uint32_t uApEpoch             = 0u;
static bool     uApAbortAccepted     = false;
static bool     uApMayHaveStarted    = false;
static bool     uApSawParkedClear    = false;
static bool     uApMotionSeen        = false;
static uint32_t uApMotionStartMs     = 0u;
static uint32_t uApParkConfirmMs     = 0u;
static uint32_t uApParkedSinceMs     = 0u;

// Non-blocking stock restoration state (0 delay() in CAN tasks)
static volatile uint8_t  uApRestoreRemain    = 0u;
static volatile uint32_t uApRestoreNextMs    = 0u;

// Observed telemetry (0x399 DAS_status ONLY)
static volatile bool     uApDasReady         = false;
static volatile bool     uApDasParked        = false;
static volatile bool     uApDasWaitBrake     = false;
static volatile uint32_t uApDasMs            = 0u;

// Optional diagnostic slot telemetry (0x24E PARK_pscVehSlot)
static volatile uint8_t  uApSlotType         = 0xFFu; // 0..3
static volatile uint32_t uApSlotMs           = 0u;
static volatile uint32_t uApSlotRx           = 0u;

// Per-ID latest real stock frames (per physical bus; never overwritten by our own echoes)
static UapFrameCache  uApStock293[P4_CAN_COUNT] = {};
static UapFrameCache  uApStock30a[P4_CAN_COUNT] = {};
static UapFrameCache  uApStock3a1[P4_CAN_COUNT] = {};
static UapFrameCache  uApStock3c2[P4_CAN_COUNT] = {};
static UapFrameCache  uApStock102[P4_CAN_COUNT] = {};
static UapFrameCache  uApStock2e1[P4_CAN_COUNT] = {};

static UapSeedTracker uApSeed3a1[P4_CAN_COUNT]  = {};
static UapSeedTracker uApSeed30a[P4_CAN_COUNT]  = {};
static uint32_t       uAp3a1OtherMuxMs[P4_CAN_COUNT] = {};
static bool           uAp3a1HaveLast[P4_CAN_COUNT]   = {};
static bool           uAp3a1LastWasDriver[P4_CAN_COUNT] = {};
static uint8_t        uAp3a1LastRxCtr[P4_CAN_COUNT]  = {};
static uint8_t        uAp3a1AltHits[P4_CAN_COUNT]    = {};

static bool           uAp293CtrValid[P4_CAN_COUNT]   = {};
static uint8_t        uAp293LastCtr[P4_CAN_COUNT]    = {};

static UapTxGuard     uApGuard3a1[P4_CAN_COUNT] = {};
static UapTxGuard     uApGuard30a[P4_CAN_COUNT] = {};
static UapTxGuard     uApGuard3c2[P4_CAN_COUNT] = {};
static UapTxGuard     uApGuard102[P4_CAN_COUNT] = {};
static UapTxGuard     uApGuard2e1[P4_CAN_COUNT] = {};
static uint32_t       uAp3c2ReinforcedMs[P4_CAN_COUNT] = {};
static uint32_t       uAp102ReinforcedMs[P4_CAN_COUNT] = {};

// Learned closed-door polarity for 0x102 VCLEFT_frontLatchSwitch (bit 8)
static bool           uApClosedLatchSwKnown     = false;
static bool           uApClosedLatchSwVal       = false;

// ─── Pure Checksum & Field Helpers ───────────────────────────

static inline uint8_t uApAdditiveSeedOf(const uint8_t *d, uint8_t ckIdx) {
  uint16_t s = 0u;
  for (uint8_t i = 0; i < ckIdx; ++i) s += d[i];
  return (uint8_t)(d[ckIdx] - (uint8_t)s);
}

static inline void uApWriteAdditiveChecksum(uint8_t *d, uint8_t ckIdx, uint8_t seed) {
  uint16_t s = seed;
  for (uint8_t i = 0; i < ckIdx; ++i) s += d[i];
  d[ckIdx] = (uint8_t)s;
}

static inline bool uApKnownSeed30a(uint8_t s) {
  return s == 0x0Du; // (0x30A & 0xFF) + (0x30A >> 8)
}

static inline bool uApKnownSeed3a1(uint8_t s) {
  // Model 3 captures use 0x34; Model Y / YL use 0xC0; standard ID sum is 0xA4
  return s == 0x34u || s == 0xC0u || s == 0xA4u;
}

static inline uint8_t uApChecksum30a(const uint8_t *d, uint8_t dlc, uint8_t seed = 0x0Du) {
  uint16_t s = seed;
  const uint8_t n = (dlc == 4u) ? 3u : 7u;
  for (uint8_t i = 0; i < n; ++i) s += d[i];
  return (uint8_t)s;
}

static inline uint8_t uApChecksum3a1(const uint8_t *d, uint8_t seed = 0xC0u) {
  uint16_t s = seed;
  for (uint8_t i = 0; i < 7u; ++i) s += d[i];
  return (uint8_t)s;
}

// Accepts known additive seeds immediately, or auto-learns any constant additive seed
// confirmed across 2 stock frames with advancing rolling counters. Rejects non-additive/CRC.
static inline bool uApAcceptSeedLocked(UapSeedTracker &st, uint8_t obsSeed, uint8_t ctr,
                                       uint32_t now, bool isKnown, uint8_t &seedOut) {
  if (st.locked) {
    if (obsSeed == st.seed) {
      st.lastRxMs = now;
      st.havePrev = true;
      st.prevSeed = obsSeed;
      st.prevCtr = ctr;
      st.prevMs = now;
      seedOut = st.seed;
      return true;
    }
    if (isKnown && (uint32_t)(now - st.lastRxMs) > 2000u) {
      st.seed = obsSeed;
      st.lastRxMs = now;
      st.havePrev = true;
      st.prevSeed = obsSeed;
      st.prevCtr = ctr;
      st.prevMs = now;
      seedOut = obsSeed;
      return true;
    }
    if (st.havePrev && ctr != st.prevCtr && obsSeed == st.prevSeed &&
        (uint32_t)(now - st.prevMs) <= 1500u) {
      st.seed = obsSeed;
      st.lastRxMs = now;
      st.prevMs = now;
      seedOut = obsSeed;
      return true;
    }
    st.havePrev = true;
    st.prevSeed = obsSeed;
    st.prevCtr = ctr;
    st.prevMs = now;
    return false;
  }
  if (isKnown) {
    st.locked = true;
    st.seed = obsSeed;
    st.havePrev = true;
    st.prevSeed = obsSeed;
    st.prevCtr = ctr;
    st.lastRxMs = now;
    st.prevMs = now;
    seedOut = obsSeed;
    return true;
  }
  if (st.havePrev && ctr != st.prevCtr && obsSeed == st.prevSeed &&
      (uint32_t)(now - st.prevMs) <= 1500u) {
    st.locked = true;
    st.seed = obsSeed;
    st.lastRxMs = now;
    st.prevMs = now;
    seedOut = obsSeed;
    return true;
  }
  st.havePrev = true;
  st.prevSeed = obsSeed;
  st.prevCtr = ctr;
  st.prevMs = now;
  return false;
}

static inline bool uApIsOwnEchoLocked(const UapTxGuard &g, const uint8_t *data,
                                      uint8_t dlc, uint32_t now) {
  if (!g.valid || (uint32_t)(now - g.lastTxMs) >= UAP_ECHO_GUARD_MS) return false;
  return g.lastTxDlc == dlc && memcmp(g.lastTxData, data, dlc) == 0;
}

static inline bool uApIsRecentCtrEchoLocked(const UapTxGuard &g, uint8_t ctr, uint32_t now) {
  return g.valid && g.lastTxCtr == ctr && (uint32_t)(now - g.lastTxMs) < UAP_ECHO_GUARD_MS;
}

static inline void uApRecordGuardLocked(UapTxGuard &g, const uint8_t *data, uint8_t dlc,
                                        uint8_t ctr, uint32_t now) {
  g.valid = true;
  g.lastTxCtr = ctr;
  g.lastTxDlc = dlc;
  g.lastTxMs = now ? now : 1u;
  memcpy(g.lastTxData, data, dlc);
}

static inline bool uApIs3a1DriverFrame(const uint8_t *d, uint8_t dlc) {
  if (!d || dlc != 8u) return false;
  if (d[1] == 0xFFu && d[2] == 0xFFu && d[3] == 0xFFu) return false;
  const uint8_t lo = (uint8_t)(d[6] & 0x0Fu);
  // pcsEFuseVoltage top nibble: 2 for 12.8-19.1V (both 12V & 16V LV, all years),
  // or mux 0 (d[0] bit0 == 0) with lo <= 3 (handles 12.xV dip or 0V pcsEFuseVoltage).
  if (lo == 2u) return true;
  if ((d[0] & 0x01u) == 0u && lo <= 3u) return true;
  return false;
}

static inline bool uAp3a1NeedsPatch(const uint8_t *d) {
  return ((d[0] & 0x80u) == 0u) || ((d[1] & 0x20u) != 0u) ||
         ((d[3] & 0xD0u) != 0xC0u) || ((d[4] & 0x03u) != 0u);
}

static inline bool uApPatch293(uint8_t *d, uint8_t dlc, uint8_t req, uint8_t dir,
                               bool useExplicitCtr = false, uint8_t explicitCtr = 0u) {
  if (!d || dlc < 8u) return false;
  uint8_t code = 0u;
  if (req == UAP_REQ_BEGIN) {
    code = (dir >= 1u && dir <= 4u) ? dir : UAP_REQ_BEGIN;
  } else if (req == UAP_REQ_ABORT) {
    code = UAP_REQ_ABORT;
  } else {
    return false;
  }
  d[3] = (uint8_t)((d[3] & 0x0Fu) | ((code & 0x0Fu) << 4));
  const uint8_t ctr = useExplicitCtr ? (uint8_t)(explicitCtr & 0x0Fu)
                                     : (uint8_t)(((d[6] >> 4) + 1u) & 0x0Fu);
  d[6] = (uint8_t)((d[6] & 0x0Fu) | (ctr << 4));
  d[7] = teslaAdditiveChecksumPure(0x293u, d);
  return true;
}

static inline bool uApPatch30a(uint8_t *d, uint8_t dlc, bool bumpCtr,
                               uint8_t seed = 0x0Du, bool alwaysSync = false) {
  if (!d || (dlc != 4u && dlc != 8u)) return false;
  const uint8_t ckIdx = (dlc == 4u) ? 3u : 7u;
  if (uApChecksum30a(d, dlc, seed) != d[ckIdx]) return false;
  const uint8_t before0 = d[0];
  d[0] = (uint8_t)((d[0] & 0xF8u) | 0x01u); // seat occupancy = 1 (occupied)
  d[0] = (uint8_t)((d[0] & 0xE7u) | 0x08u); // driver buckle = 1 (buckled)
  if (!alwaysSync && d[0] == before0) return false;
  if (bumpCtr) {
    const uint8_t ctrIdx = (dlc == 4u) ? 2u : 6u;
    const uint8_t ctr = (uint8_t)(((d[ctrIdx] >> 4) + 1u) & 0x0Fu);
    d[ctrIdx] = (uint8_t)((d[ctrIdx] & 0x0Fu) | (ctr << 4));
  }
  d[ckIdx] = uApChecksum30a(d, dlc, seed);
  return true;
}

static inline bool uApPatch3a1WithCtr(uint8_t *d, uint8_t dlc, uint8_t seed,
                                      uint8_t targetCtr, bool setTargetCtr,
                                      bool bumpCtr, bool alwaysSync) {
  if (!uApIs3a1DriverFrame(d, dlc)) return false;
  if (uApChecksum3a1(d, seed) != d[7]) return false;
  uint8_t before[8];
  memcpy(before, d, 8u);
  d[0] |= 0x80u;                                        // VCFRONT_driverPresent = 1
  d[1] &= (uint8_t)~0x20u;                              // VCFRONT_driverIsLeavingAnySpeed = 0
  d[3] = (uint8_t)((d[3] | 0xC0u) & (uint8_t)~0x10u);   // driverDoorStatus=1, driverBuckleStatus=1, driverIsLeaving=0
  d[4] &= (uint8_t)~0x03u;                              // VCFRONT_driverUnbuckled = 0
  if (!alwaysSync && !setTargetCtr && memcmp(before, d, 8u) == 0) return false;
  if (setTargetCtr) {
    d[6] = (uint8_t)((d[6] & 0x0Fu) | ((targetCtr & 0x0Fu) << 4));
  } else if (bumpCtr) {
    const uint8_t ctr = (uint8_t)(((d[6] >> 4) + 1u) & 0x0Fu);
    d[6] = (uint8_t)((d[6] & 0x0Fu) | (ctr << 4));
  }
  d[7] = uApChecksum3a1(d, seed);
  return true;
}

static inline bool uApPatch3a1(uint8_t *d, uint8_t dlc, bool bumpCtr,
                               uint8_t seed = 0xC0u, bool alwaysSync = false) {
  return uApPatch3a1WithCtr(d, dlc, seed, 0u, false, bumpCtr, alwaysSync);
}

// 0x3C2 mux0: byte6 bit0-1 frontBuckleSwitch (2=ON), bit2-3 frontOccupancySwitch (2=ON -> 0x08)
static inline bool uApPatch3c2(uint8_t *d, uint8_t dlc) {
  if (!d || dlc != 8u || (d[0] & 0x03u) != 0u) return false;
  const uint8_t next6 = (uint8_t)((d[6] & 0xF0u) | 0x0Au);
  if (d[6] == next6) return false;
  d[6] = next6;
  return true;
}

// 0x102 VCLEFT_doorStatus:
//   byte0 bit0-3 = frontLatchStatus (2 = CLOSED; keep rear door bit4-7 intact)
//   byte1 bit0   = frontLatchSwitch (restore learned closed polarity when known)
//   byte1 bit2   = frontHandlePulled -> 0
//   byte1 bit4   = frontRelActuatorSwitch -> 0
//   byte3 bit7   = frontIntSwitchPressed -> 0
//   byte7 bit6   = frontHandlePulledPersist -> 0
static inline bool uApPatch102(uint8_t *d, uint8_t dlc,
                               bool knowLatchSw = false, bool closedLatchSw = false) {
  if (!d || dlc != 8u) return false;
  uint8_t before[8];
  memcpy(before, d, 8u);
  d[0] = (uint8_t)((d[0] & 0xF0u) | 0x02u);
  d[1] &= (uint8_t)~0x14u;
  if (knowLatchSw) {
    d[1] = closedLatchSw ? (uint8_t)(d[1] | 0x01u) : (uint8_t)(d[1] & (uint8_t)~0x01u);
  }
  d[3] &= (uint8_t)~0x80u;
  d[7] &= (uint8_t)~0x40u;
  return memcmp(before, d, 8u) != 0;
}

// 0x2E1 VCFRONT_status mux0: byte6 bit1=anyClosureOpen, bit2=anyDoorOpen -> clear
static inline bool uApPatch2e1(uint8_t *d, uint8_t dlc) {
  if (!d || dlc != 8u || (d[0] & 0x07u) != 0u) return false;
  if ((d[6] & 0x06u) == 0u) return false;
  d[6] &= (uint8_t)~0x06u;
  return true;
}

// ─── State Predicates (caller holds uApMux) ──────────────────

static bool ultraAwayParkBusyLocked() {
  return uApPhase == UAP_ABORTING || (uApEnabled && (uApPhase == UAP_ARMED ||
      uApPhase == UAP_BEGIN || uApPhase == UAP_PARKING));
}

static bool uApModeConflictLocked() {
  return uSlipStartOn || uOffroadOn || uEspOffOn || uBoostOn || uKdActive;
}

// Seat/belt/door simulation is active whenever master switch is ON and not DONE/ABORTING
// and no conflicting drive mode is active. This allows the driver to unbuckle & step out
// BEFORE autopark moves (both touchscreen-Start walk-away and phone-Begin flows!).
static inline bool uApSimActiveLocked() {
  return uApEnabled && !uApModeConflictLocked() &&
      uApPhase != UAP_DONE && uApPhase != UAP_ABORTING;
}

static inline bool ultraAwayParkIsActive() {
  portENTER_CRITICAL(&uApMux);
  const bool a = ultraAwayParkBusyLocked() || uApEnabled;
  portEXIT_CRITICAL(&uApMux);
  return a;
}

static void uApScheduleRestoreLocked(uint32_t now) {
  uApRestoreRemain = UAP_RESTORE_PASSES;
  uApRestoreNextMs = now ? now : 1u;
}

// Picks the freshest cached stock 0x293 across all physical buses.
static bool uApFresh293Locked(uint32_t now, uint8_t dataOut[8], uint8_t &busOut,
                              uint32_t maxAgeMs = UAP_STOCK_FRESH_MS) {
  int best = -1;
  uint32_t bestMs = 0u;
  for (uint8_t b = 0; b < P4_CAN_COUNT; ++b) {
    const UapFrameCache &c = uApStock293[b];
    if (!c.valid || c.dlc < 8u || c.ms == 0u) continue;
    if ((uint32_t)(now - c.ms) > maxAgeMs) continue;
    if (best < 0 || (int32_t)(c.ms - bestMs) > 0) {
      best = (int)b;
      bestMs = c.ms;
    }
  }
  if (best < 0) return false;
  memcpy(dataOut, uApStock293[best].data, 8u);
  busOut = (uint8_t)best;
  return true;
}

static bool uApAny293FreshLocked(uint32_t now, uint32_t maxAgeMs) {
  for (uint8_t b = 0; b < P4_CAN_COUNT; ++b) {
    const UapFrameCache &c = uApStock293[b];
    if (c.valid && c.dlc >= 8u && c.ms != 0u && (uint32_t)(now - c.ms) <= maxAgeMs) {
      return true;
    }
  }
  return false;
}

// Safe single-frame transmit helper: NEVER calls canTxEpochSnapshot() inside lock!
static esp_err_t uApSendFrameSafe(uint8_t bus, uint32_t id, uint8_t dlc,
                                  const uint8_t *data, uint32_t session,
                                  uint8_t request = UAP_REQ_NONE,
                                  bool isRestore = false) {
  if (bus >= P4_CAN_COUNT || dlc < 1u || dlc > 8u || !data || id == 0x331u) {
    return ESP_ERR_INVALID_ARG;
  }
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(2)) != pdTRUE) {
    return ESP_ERR_TIMEOUT;
  }
  esp_err_t err = ESP_ERR_INVALID_STATE;
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&uApMux);
  bool authorized = false;
  if (isRestore) {
    authorized = !uApSimActiveLocked();
  } else if (id != 0x293u) {
    authorized = uApSimActiveLocked();
  } else {
    const bool current = (session == uApSession) &&
        (uApEpoch == 0u || uApEpoch == canTxBarrierState.epoch);
    const bool aborting = (uApPhase == UAP_ABORTING) && !uApAbortAccepted &&
        (int32_t)(now - uApAbortUntilMs) < 0;
    const bool running = uApEnabled && !uApModeConflictLocked() &&
        (uApPhase == UAP_BEGIN || uApPhase == UAP_PARKING) &&
        (uApRequest == UAP_REQ_BEGIN) &&
        (int32_t)(now - uApDeadlineMs) < 0;
    const bool freshControl = uApStock293[bus].valid &&
        (uint32_t)(now - uApStock293[bus].ms) <= UAP_STOCK_LOST_FAULT_MS;
    authorized = current && freshControl && (request == uApRequest) &&
        (request == UAP_REQ_ABORT ? aborting : (request == UAP_REQ_BEGIN && running));
    if (authorized && request == UAP_REQ_BEGIN) uApMayHaveStarted = true;
  }
  portEXIT_CRITICAL(&uApMux);

  if (authorized && !canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
      canTxBarrierState.epoch != 0u &&
      (bus != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
    CanFrame out = {};
    out.bus = bus;
    out.can_id = id;
    out.can_dlc = dlc;
    memcpy(out.data, data, dlc);
    err = p4CanSendFrame(&out);
  }
  if (!isRestore && id == 0x293u && authorized && request == UAP_REQ_BEGIN) {
    portENTER_CRITICAL(&uApMux);
    if (session == uApSession && err != ESP_OK && !uApSessionTxOk) {
      uApMayHaveStarted = false;
    }
    portEXIT_CRITICAL(&uApMux);
  }
  xSemaphoreGive(canTxBarrierMutex);
  return err;
}

static bool uApSend293Now(uint8_t bus, const uint8_t stock[8], uint8_t req,
                          uint8_t dir, uint32_t now, uint32_t session,
                          bool isResend = false) {
  if (bus >= P4_CAN_COUNT) return false;
  uint8_t payload[8];
  memcpy(payload, stock, 8u);
  bool useExp = false;
  uint8_t nextCtr = (uint8_t)(((stock[6] >> 4) + 1u) & 0x0Fu);
  portENTER_CRITICAL(&uApMux);
  if (isResend && uAp293CtrValid[bus]) {
    useExp = true;
    nextCtr = (uint8_t)((uAp293LastCtr[bus] + 1u) & 0x0Fu);
  }
  portEXIT_CRITICAL(&uApMux);
  if (!uApPatch293(payload, 8u, req, dir, useExp, nextCtr)) return false;
  const esp_err_t err = uApSendFrameSafe(bus, 0x293u, 8u, payload, session, req, false);
  portENTER_CRITICAL(&uApMux);
  const bool ok = (err == ESP_OK);
  if (ok) {
    ++uApTxOk;
    uAp293CtrValid[bus] = true;
    uAp293LastCtr[bus] = (uint8_t)(payload[6] >> 4);
  } else {
    ++uApTxFail;
  }
  if (session == uApSession && req == uApRequest) {
    uApLastTxMs = now ? now : 1u;
    uApLastErr = err;
    if (req == UAP_REQ_ABORT && ok) {
      uApAbortAccepted = true;
      uApMayHaveStarted = false;
      uApPhase = UAP_IDLE;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = UAP_REASON_ABORTED;
    } else if (req == UAP_REQ_BEGIN && ok) {
      ++uApSessionTxOk;
      uApLastAcceptedMs = now ? now : 1u;
    }
  }
  portEXIT_CRITICAL(&uApMux);
  return ok;
}

// Non-blocking stock restoration pass (advances rolling counters by +step using learned seeds)
static void uApRunRestorePass(uint8_t step, uint32_t now) {
  UapFrameCache c30a[P4_CAN_COUNT] = {}, c3a1[P4_CAN_COUNT] = {};
  UapFrameCache c3c2[P4_CAN_COUNT] = {}, c102[P4_CAN_COUNT] = {}, c2e1[P4_CAN_COUNT] = {};
  uint8_t s30a[P4_CAN_COUNT] = {}, s3a1[P4_CAN_COUNT] = {};
  uint8_t baseCtr30a[P4_CAN_COUNT] = {}, baseCtr3a1[P4_CAN_COUNT] = {};
  bool l30a[P4_CAN_COUNT] = {}, l3a1[P4_CAN_COUNT] = {};

  portENTER_CRITICAL(&uApMux);
  for (uint8_t b = 0; b < P4_CAN_COUNT; ++b) {
    if (uApStock30a[b].valid && (uint32_t)(now - uApStock30a[b].ms) <= UAP_SIM_FRESH_MS) {
      c30a[b] = uApStock30a[b];
      l30a[b] = uApSeed30a[b].locked;
      s30a[b] = l30a[b] ? uApSeed30a[b].seed : 0x0Du;
      const uint8_t ctrIdx = (c30a[b].dlc == 4u) ? 2u : 6u;
      baseCtr30a[b] = (uApGuard30a[b].valid && (uint32_t)(now - uApGuard30a[b].lastTxMs) <= UAP_SIM_FRESH_MS)
          ? uApGuard30a[b].lastTxCtr : (uint8_t)(c30a[b].data[ctrIdx] >> 4);
    }
    if (uApStock3a1[b].valid && (uint32_t)(now - uApStock3a1[b].ms) <= UAP_SIM_FRESH_MS) {
      c3a1[b] = uApStock3a1[b];
      l3a1[b] = uApSeed3a1[b].locked;
      s3a1[b] = l3a1[b] ? uApSeed3a1[b].seed : 0x34u;
      baseCtr3a1[b] = (uApGuard3a1[b].valid && (uint32_t)(now - uApGuard3a1[b].lastTxMs) <= UAP_SIM_FRESH_MS)
          ? uApGuard3a1[b].lastTxCtr : (uint8_t)(c3a1[b].data[6] >> 4);
    }
    if (uApStock3c2[b].valid && (uint32_t)(now - uApStock3c2[b].ms) <= UAP_SIM_FRESH_MS) {
      c3c2[b] = uApStock3c2[b];
    }
    if (uApStock102[b].valid && (uint32_t)(now - uApStock102[b].ms) <= UAP_SIM_FRESH_MS) {
      c102[b] = uApStock102[b];
    }
    if (uApStock2e1[b].valid && (uint32_t)(now - uApStock2e1[b].ms) <= UAP_SIM_FRESH_MS) {
      c2e1[b] = uApStock2e1[b];
    }
  }
  portEXIT_CRITICAL(&uApMux);

  bool sentAny = false;
  for (uint8_t b = 0; b < P4_CAN_COUNT; ++b) {
    if (c30a[b].valid && l30a[b] && (c30a[b].dlc == 4u || c30a[b].dlc == 8u)) {
      const uint8_t ctrIdx = (c30a[b].dlc == 4u) ? 2u : 6u;
      const uint8_t ckIdx  = (c30a[b].dlc == 4u) ? 3u : 7u;
      const uint8_t ctr = (uint8_t)((baseCtr30a[b] + step) & 0x0Fu);
      c30a[b].data[ctrIdx] = (uint8_t)((c30a[b].data[ctrIdx] & 0x0Fu) | (ctr << 4));
      c30a[b].data[ckIdx] = uApChecksum30a(c30a[b].data, c30a[b].dlc, s30a[b]);
      if (uApSendFrameSafe(b, 0x30Au, c30a[b].dlc, c30a[b].data, 0u, UAP_REQ_NONE, true) == ESP_OK) sentAny = true;
    }
    if (c3a1[b].valid && l3a1[b] && c3a1[b].dlc == 8u) {
      const uint8_t ctr = (uint8_t)((baseCtr3a1[b] + step) & 0x0Fu);
      c3a1[b].data[6] = (uint8_t)((c3a1[b].data[6] & 0x0Fu) | (ctr << 4));
      c3a1[b].data[7] = uApChecksum3a1(c3a1[b].data, s3a1[b]);
      if (uApSendFrameSafe(b, 0x3A1u, 8u, c3a1[b].data, 0u, UAP_REQ_NONE, true) == ESP_OK) sentAny = true;
    }
    if (c3c2[b].valid && c3c2[b].dlc == 8u) {
      if (uApSendFrameSafe(b, 0x3C2u, 8u, c3c2[b].data, 0u, UAP_REQ_NONE, true) == ESP_OK) sentAny = true;
    }
    if (c102[b].valid && c102[b].dlc == 8u) {
      if (uApSendFrameSafe(b, 0x102u, 8u, c102[b].data, 0u, UAP_REQ_NONE, true) == ESP_OK) sentAny = true;
    }
    if (c2e1[b].valid && c2e1[b].dlc == 8u) {
      if (uApSendFrameSafe(b, 0x2E1u, 8u, c2e1[b].data, 0u, UAP_REQ_NONE, true) == ESP_OK) sentAny = true;
    }
  }
  if (sentAny) {
    portENTER_CRITICAL(&uApMux);
    uApRestoreCount++;
    portEXIT_CRITICAL(&uApMux);
  }
}

// ─── CAN RX Observer (called from CAN A, CAN B, and Extra bus paths) ──

static void ultraAwayParkObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                                 const uint8_t *data, uint32_t ms) {
  if (!data || bus >= P4_CAN_COUNT || dlc < 4u || dlc > 8u) return;
  const uint32_t stamp = ms ? ms : 1u;
  uint32_t session = 0u;

  // 1. 0x399 DAS_status ONLY: bit24 ready, bit25 parked, bit26 waitBrake
  //    (NEVER decode 0x39B DAS_status2 here — different bit layout!)
  if (id == 0x399u && dlc >= 4u) {
    const bool ready     = (data[3] & 0x01u) != 0u;
    const bool parked    = (data[3] & 0x02u) != 0u;
    const bool waitBrake = (data[3] & 0x04u) != 0u;
    portENTER_CRITICAL(&uApMux);
    uApDasReady     = ready;
    uApDasParked    = parked;
    uApDasWaitBrake = waitBrake;
    uApDasMs        = stamp;
    if (!parked) {
      uApSawParkedClear = true;
      uApParkedSinceMs = 0u;
    } else if (uApParkedSinceMs == 0u) {
      uApParkedSinceMs = stamp;
    }
    const bool parkedConfirmed = parked && !uKdMoving && uApParkedSinceMs != 0u &&
        (uint32_t)(stamp - uApParkedSinceMs) >= UAP_PARKED_CONFIRM_MS;
    // Also support Touchscreen-Start walk-away (driver only flipped master ON,
    // tapped Start on car screen, and walked out): auto-disarm cleanly when parked!
    if (uApEnabled && uApPhase == UAP_IDLE && parkedConfirmed && uApSawParkedClear) {
      uApPhase = UAP_DONE;
      uApPhaseMs = stamp;
      uApLastReason = UAP_REASON_DONE;
      uApScheduleRestoreLocked(stamp);
    }
    portEXIT_CRITICAL(&uApMux);
    return;
  }

  // 2. 0x24E PARK_pscVehSlot: optional diagnostic slot type (never blocks Vision Autopark)
  if (id == 0x24Eu && dlc == 8u) {
    const uint8_t sx = data[6], sy = data[7];
    const bool valid = (sx > 0u && sy > 0u && sx < 0xFEu && sy < 0xFEu);
    portENTER_CRITICAL(&uApMux);
    uApSlotRx++;
    if (valid) {
      uApSlotType = (uint8_t)(data[0] & 0x03u);
      uApSlotMs = stamp;
    } else {
      uApSlotMs = 0u;
      uApSlotType = 0xFFu;
    }
    portEXIT_CRITICAL(&uApMux);
    return;
  }

  // 3. 0x293 UI_chassisControl: cache stock & immediately echo request when active
  if (id == 0x293u && dlc == 8u) {
    if (data[7] != teslaAdditiveChecksumPure(0x293u, data)) return;
    bool echoNow = false;
    uint8_t req = UAP_REQ_NONE, dir = 0u;
    portENTER_CRITICAL(&uApMux);
    UapFrameCache &c = uApStock293[bus];
    c.valid = true; c.bus = bus; c.dlc = 8u; c.ms = stamp;
    memcpy(c.data, data, 8u);
    if (uApRequest != UAP_REQ_NONE &&
        ((uApEnabled && (uApPhase == UAP_BEGIN || uApPhase == UAP_PARKING)) ||
         uApPhase == UAP_ABORTING)) {
      session = uApSession;
      echoNow = true;
      req = uApRequest;
      dir = uApActiveDir;
    }
    portEXIT_CRITICAL(&uApMux);
    if (echoNow) uApSend293Now(bus, data, req, dir, stamp, session);
    return;
  }

  // 4. Simulation frames (per-bus cache + auto-learned additive seed + E2E counter sync)
  if (id == 0x30Au && (dlc == 4u || dlc == 8u)) {
    const uint8_t ctrIdx = (dlc == 4u) ? 2u : 6u;
    const uint8_t ckIdx  = (dlc == 4u) ? 3u : 7u;
    const uint8_t rxCtr  = (uint8_t)(data[ctrIdx] >> 4);
    const uint8_t obsSeed = uApAdditiveSeedOf(data, ckIdx);
    bool simOn = false, seedOk = false, ignoreEcho = false;
    uint8_t seed = 0x0Du;
    portENTER_CRITICAL(&uApMux);
    uApRx30aTotal++;
    ignoreEcho = uApIsOwnEchoLocked(uApGuard30a[bus], data, dlc, stamp) ||
                 uApIsRecentCtrEchoLocked(uApGuard30a[bus], rxCtr, stamp);
    if (!ignoreEcho) {
      seedOk = uApAcceptSeedLocked(uApSeed30a[bus], obsSeed, rxCtr, stamp,
                                   uApKnownSeed30a(obsSeed), seed);
      if (seedOk) {
        UapFrameCache &c = uApStock30a[bus];
        c.valid = true; c.bus = bus; c.dlc = dlc; c.ms = stamp;
        memcpy(c.data, data, dlc);
        session = uApSession;
        simOn = uApSimActiveLocked();
      }
    }
    portEXIT_CRITICAL(&uApMux);
    if (simOn && seedOk) {
      uint8_t patched[8] = {};
      memcpy(patched, data, dlc);
      if (uApPatch30a(patched, dlc, true, seed, true)) {
        const esp_err_t e = uApSendFrameSafe(bus, 0x30Au, dlc, patched, session);
        portENTER_CRITICAL(&uApMux);
        if (e == ESP_OK) {
          uApSimTxOk++;
          uApTx30aOk++;
          uApRecordGuardLocked(uApGuard30a[bus], patched, dlc, (uint8_t)(patched[ctrIdx] >> 4), stamp);
        } else {
          uApSimTxFail++;
        }
        portEXIT_CRITICAL(&uApMux);
      }
    }
    return;
  }

  if (id == 0x3A1u && dlc == 8u) {
    const uint8_t rxCtr   = (uint8_t)(data[6] >> 4);
    const uint8_t obsSeed = uApAdditiveSeedOf(data, 7u);
    const bool isDriver   = uApIs3a1DriverFrame(data, 8u);
    bool simOn = false, seedOk = false, ignoreEcho = false, sendPatched = false;
    bool useTargetCtr = false;
    uint8_t seed = 0x34u, targetCtr = 0u;
    uint8_t baseData[8] = {};

    portENTER_CRITICAL(&uApMux);
    uApRx3a1Total++;
    ignoreEcho = uApIsOwnEchoLocked(uApGuard3a1[bus], data, 8u, stamp) ||
                 (isDriver && uApIsRecentCtrEchoLocked(uApGuard3a1[bus], rxCtr, stamp));
    if (!ignoreEcho) {
      seedOk = uApAcceptSeedLocked(uApSeed3a1[bus], obsSeed, rxCtr, stamp,
                                   uApKnownSeed3a1(obsSeed), seed);
      if (!seedOk) {
        uAp3a1CkReject++;
      } else {
        session = uApSession;
        simOn = uApSimActiveLocked();
        // Measure whether mux 0 (driver) and mux 1 (thermal) strictly alternate with +1 shared counter
        if (uAp3a1HaveLast[bus] && uAp3a1LastWasDriver[bus] != isDriver) {
          const uint8_t step = (uint8_t)((rxCtr - uAp3a1LastRxCtr[bus]) & 0x0Fu);
          if (step == 1u) {
            if (uAp3a1AltHits[bus] < 8u) uAp3a1AltHits[bus]++;
          } else {
            uAp3a1AltHits[bus] = 0u;
          }
        }
        uAp3a1HaveLast[bus] = true;
        uAp3a1LastWasDriver[bus] = isDriver;
        uAp3a1LastRxCtr[bus] = rxCtr;

        const bool sharedDualMux = (uAp3a1AltHits[bus] >= 2u) &&
            (uAp3a1OtherMuxMs[bus] != 0u) &&
            ((uint32_t)(stamp - uAp3a1OtherMuxMs[bus]) <= UAP_DUAL_MUX_FRESH_MS);

        if (isDriver) {
          UapFrameCache &c = uApStock3a1[bus];
          c.valid = true; c.bus = bus; c.dlc = 8u; c.ms = stamp;
          memcpy(c.data, data, 8u);
          uApBusMask3a1 = (uint8_t)(uApBusMask3a1 | (1u << bus));
          if (simOn) {
            const bool alreadyLocked = sharedDualMux && uApGuard3a1[bus].valid &&
                uApGuard3a1[bus].lastTxCtr == rxCtr &&
                (uint32_t)(stamp - uApGuard3a1[bus].lastTxMs) <= 150u;
            // Single-mux or unproven dual-mux: always advance ctr+1 directly on driver frame.
            // Proven shared-counter dual-mux: only emit immediately if not already pre-locked AND
            // frame needs patching (otherwise upcoming mux-1 triggers ctr+1 cleanly with zero collision).
            if (!sharedDualMux || (!alreadyLocked && uAp3a1NeedsPatch(data))) {
              memcpy(baseData, data, 8u);
              sendPatched = true;
              useTargetCtr = false;
            }
          }
        } else {
          // Alternate mux (e.g. mux 1 thermal/heat-pump): leave it untouched.
          // Only trigger patched mux-0 with ctr = rxCtr + 1 once shared +1/+1 alternation is proven!
          uAp3a1OtherMuxMs[bus] = stamp;
          const bool provenNow = (uAp3a1AltHits[bus] >= 2u);
          if (simOn && provenNow && uApStock3a1[bus].valid &&
              (uint32_t)(stamp - uApStock3a1[bus].ms) <= UAP_SIM_FRESH_MS) {
            memcpy(baseData, uApStock3a1[bus].data, 8u);
            sendPatched = true;
            useTargetCtr = true;
            targetCtr = (uint8_t)((rxCtr + 1u) & 0x0Fu);
          }
        }
      }
    }
    portEXIT_CRITICAL(&uApMux);

    if (sendPatched) {
      if (uApPatch3a1WithCtr(baseData, 8u, seed, targetCtr, useTargetCtr, !useTargetCtr, true)) {
        const esp_err_t e = uApSendFrameSafe(bus, 0x3A1u, 8u, baseData, session);
        portENTER_CRITICAL(&uApMux);
        if (e == ESP_OK) {
          uApSimTxOk++;
          uApTx3a1Ok++;
          if (uAp3a1LastSimTxMs != 0u) {
            const uint32_t gap = (uint32_t)(stamp - uAp3a1LastSimTxMs);
            if (gap > uAp3a1MaxGapMs && gap < 5000u) uAp3a1MaxGapMs = gap;
          }
          uAp3a1LastSimTxMs = stamp;
          uApRecordGuardLocked(uApGuard3a1[bus], baseData, 8u, (uint8_t)(baseData[6] >> 4), stamp);
        } else {
          uApSimTxFail++;
        }
        portEXIT_CRITICAL(&uApMux);
      }
    }
    return;
  }

  if (id == 0x3C2u && dlc == 8u && (data[0] & 0x03u) == 0u) {
    bool simOn = false, ignoreEcho = false;
    portENTER_CRITICAL(&uApMux);
    ignoreEcho = uApIsOwnEchoLocked(uApGuard3c2[bus], data, 8u, stamp);
    if (!ignoreEcho) {
      UapFrameCache &c = uApStock3c2[bus];
      c.valid = true; c.bus = bus; c.dlc = 8u; c.ms = stamp;
      memcpy(c.data, data, 8u);
      session = uApSession;
      simOn = uApSimActiveLocked();
    }
    portEXIT_CRITICAL(&uApMux);
    if (simOn) {
      uint8_t patched[8] = {};
      memcpy(patched, data, 8u);
      if (uApPatch3c2(patched, 8u)) {
        const esp_err_t e = uApSendFrameSafe(bus, 0x3C2u, 8u, patched, session);
        portENTER_CRITICAL(&uApMux);
        if (e == ESP_OK) {
          uApSimTxOk++;
          uApTx3c2Ok++;
          uApRecordGuardLocked(uApGuard3c2[bus], patched, 8u, 0u, stamp);
        } else {
          uApSimTxFail++;
        }
        portEXIT_CRITICAL(&uApMux);
      }
    }
    return;
  }

  if (id == 0x102u && dlc == 8u) {
    bool simOn = false, ignoreEcho = false, knowSw = false, closedSw = false;
    portENTER_CRITICAL(&uApMux);
    ignoreEcho = uApIsOwnEchoLocked(uApGuard102[bus], data, 8u, stamp);
    if (!ignoreEcho) {
      UapFrameCache &c = uApStock102[bus];
      c.valid = true; c.bus = bus; c.dlc = 8u; c.ms = stamp;
      memcpy(c.data, data, 8u);
      // Learn true closed-door polarity of VCLEFT_frontLatchSwitch (byte1 bit0)
      if ((data[0] & 0x0Fu) == 2u && (data[1] & 0x14u) == 0u && (data[3] & 0x80u) == 0u) {
        uApClosedLatchSwKnown = true;
        uApClosedLatchSwVal = (data[1] & 0x01u) != 0u;
      }
      knowSw = uApClosedLatchSwKnown;
      closedSw = uApClosedLatchSwVal;
      session = uApSession;
      simOn = uApSimActiveLocked();
    }
    portEXIT_CRITICAL(&uApMux);
    if (simOn) {
      uint8_t patched[8] = {};
      memcpy(patched, data, 8u);
      if (uApPatch102(patched, 8u, knowSw, closedSw)) {
        const esp_err_t e = uApSendFrameSafe(bus, 0x102u, 8u, patched, session);
        portENTER_CRITICAL(&uApMux);
        if (e == ESP_OK) {
          uApSimTxOk++;
          uApTx102Ok++;
          uApRecordGuardLocked(uApGuard102[bus], patched, 8u, 0u, stamp);
        } else {
          uApSimTxFail++;
        }
        portEXIT_CRITICAL(&uApMux);
      }
    }
    return;
  }

  if (id == 0x2E1u && dlc == 8u && (data[0] & 0x07u) == 0u) {
    bool simOn = false, ignoreEcho = false;
    portENTER_CRITICAL(&uApMux);
    ignoreEcho = uApIsOwnEchoLocked(uApGuard2e1[bus], data, 8u, stamp);
    if (!ignoreEcho) {
      UapFrameCache &c = uApStock2e1[bus];
      c.valid = true; c.bus = bus; c.dlc = 8u; c.ms = stamp;
      memcpy(c.data, data, 8u);
      session = uApSession;
      simOn = uApSimActiveLocked();
    }
    portEXIT_CRITICAL(&uApMux);
    if (simOn) {
      uint8_t patched[8] = {};
      memcpy(patched, data, 8u);
      if (uApPatch2e1(patched, 8u)) {
        const esp_err_t e = uApSendFrameSafe(bus, 0x2E1u, 8u, patched, session);
        portENTER_CRITICAL(&uApMux);
        if (e == ESP_OK) {
          uApSimTxOk++;
          uApTx2e1Ok++;
          uApRecordGuardLocked(uApGuard2e1[bus], patched, 8u, 0u, stamp);
        } else {
          uApSimTxFail++;
        }
        portEXIT_CRITICAL(&uApMux);
      }
    }
    return;
  }
}

// ─── Periodic State Machine Tick (called from canTaskTwai) ───

// Always prefer stock 0x293 direction 1..4 if present; otherwise 0 -> sends proven start code 12.
static void uApStartLocked(uint32_t now) {
  uint8_t data[8] = {}, bus = 0u;
  if (!uApFresh293Locked(now, data, bus, UAP_STOCK_LOST_FAULT_MS)) return;
  const uint8_t stockDir = (uint8_t)(data[3] >> 4);
  uApActiveDir = (stockDir >= 1u && stockDir <= 4u) ? stockDir : 0u;
  uApPhase = UAP_BEGIN;
  uApRequest = UAP_REQ_BEGIN;
  uApLastReason = UAP_REASON_RUNNING;
  uApPhaseMs = uApStartedMs = now ? now : 1u;
  uApLastTxMs = 0u;
  uApLastAcceptedMs = 0u;
  uApSessionTxOk = 0u;
  uApDeadlineMs = now + UAP_RUN_TIMEOUT_MS;
}

static void ultraAwayParkTick() {
  const uint32_t now = (uint32_t)millis();

  // 1. Run non-blocking stock restoration passes if scheduled
  uint8_t restoreStep = 0u;
  portENTER_CRITICAL(&uApMux);
  if (uApRestoreRemain > 0u && !uApSimActiveLocked() &&
      (int32_t)(now - uApRestoreNextMs) >= 0) {
    restoreStep = (uint8_t)((UAP_RESTORE_PASSES - uApRestoreRemain) + 1u);
    uApRestoreRemain--;
    uApRestoreNextMs = uApRestoreRemain > 0u ? (now + UAP_RESTORE_INTERVAL_MS) : 0u;
  }
  portEXIT_CRITICAL(&uApMux);
  if (restoreStep > 0u) uApRunRestorePass(restoreStep, now);

  // 1b. Mid-period single reinforcement for counterless 0x3C2 / 0x102 (+15 ms after stock RX)
  //     Closes any arbitration-loss gap on BODY without flooding the bus.
  bool rein3c2[P4_CAN_COUNT] = {}, rein102[P4_CAN_COUNT] = {};
  uint8_t r3c2Data[P4_CAN_COUNT][8] = {}, r102Data[P4_CAN_COUNT][8] = {};
  bool knowSw = false, closedSw = false;
  uint32_t reinSess = 0u;
  portENTER_CRITICAL(&uApMux);
  if (uApSimActiveLocked()) {
    reinSess = uApSession;
    knowSw = uApClosedLatchSwKnown;
    closedSw = uApClosedLatchSwVal;
    for (uint8_t b = 0; b < P4_CAN_COUNT; ++b) {
      if (uApStock3c2[b].valid && uApStock3c2[b].dlc == 8u &&
          uApStock3c2[b].ms != uAp3c2ReinforcedMs[b]) {
        const uint32_t age = (uint32_t)(now - uApStock3c2[b].ms);
        if (age >= UAP_REINFORCE_DELAY_MS && age <= 45u) {
          memcpy(r3c2Data[b], uApStock3c2[b].data, 8u);
          if (uApPatch3c2(r3c2Data[b], 8u)) {
            rein3c2[b] = true;
            uAp3c2ReinforcedMs[b] = uApStock3c2[b].ms;
          }
        }
      }
      if (uApStock102[b].valid && uApStock102[b].dlc == 8u &&
          uApStock102[b].ms != uAp102ReinforcedMs[b]) {
        const uint32_t age = (uint32_t)(now - uApStock102[b].ms);
        if (age >= UAP_REINFORCE_DELAY_MS && age <= 45u) {
          memcpy(r102Data[b], uApStock102[b].data, 8u);
          if (uApPatch102(r102Data[b], 8u, knowSw, closedSw)) {
            rein102[b] = true;
            uAp102ReinforcedMs[b] = uApStock102[b].ms;
          }
        }
      }
    }
  }
  portEXIT_CRITICAL(&uApMux);
  for (uint8_t b = 0; b < P4_CAN_COUNT; ++b) {
    if (rein3c2[b]) {
      const esp_err_t e = uApSendFrameSafe(b, 0x3C2u, 8u, r3c2Data[b], reinSess);
      portENTER_CRITICAL(&uApMux);
      if (e == ESP_OK) {
        uApSimTxOk++; uApTx3c2Ok++;
        uApRecordGuardLocked(uApGuard3c2[b], r3c2Data[b], 8u, 0u, now);
      } else {
        uApSimTxFail++;
      }
      portEXIT_CRITICAL(&uApMux);
    }
    if (rein102[b]) {
      const esp_err_t e = uApSendFrameSafe(b, 0x102u, 8u, r102Data[b], reinSess);
      portENTER_CRITICAL(&uApMux);
      if (e == ESP_OK) {
        uApSimTxOk++; uApTx102Ok++;
        uApRecordGuardLocked(uApGuard102[b], r102Data[b], 8u, 0u, now);
      } else {
        uApSimTxFail++;
      }
      portEXIT_CRITICAL(&uApMux);
    }
  }

  bool sendResend = false;
  uint8_t txBus = 0u, txReq = UAP_REQ_NONE, txDir = 0u;
  uint8_t txStock[8] = {};
  uint32_t session = 0u;

  portENTER_CRITICAL(&uApMux);
  session = uApSession;

  // Keep master enable alive while vehicle is moving (protects Touchscreen-Start walk-away!)
  if (uApEnabled && uKdMoving) {
    uApEnabledAtMs = now ? now : 1u;
  }

  // 2. Idle 120 s master auto-disarm (never interrupts active parking or moving vehicle!)
  if (uApEnabled && !uKdMoving && uApEnabledAtMs != 0u &&
      (uint32_t)(now - uApEnabledAtMs) >= UAP_ENABLE_TIMEOUT_MS &&
      (uApPhase == UAP_IDLE || uApPhase == UAP_DONE || uApPhase == UAP_FAULT)) {
    uApEnabled = false;
    uApEnabledAtMs = 0u;
    uApPhase = UAP_IDLE;
    uApRequest = UAP_REQ_NONE;
    uApScheduleRestoreLocked(now);
  }

  // 3. DONE -> auto-disarm after 1.5 s so Walk-Away Lock engages cleanly
  if (uApPhase == UAP_DONE && uApEnabled &&
      (uint32_t)(now - uApPhaseMs) >= UAP_DONE_DISARM_MS) {
    uApEnabled = false;
    uApEnabledAtMs = 0u;
    uApPhase = UAP_IDLE;
    uApRequest = UAP_REQ_NONE;
    uApScheduleRestoreLocked(now);
  }

  // 4. FAULT -> auto-recover to IDLE after 3 s so next Begin works without reboot
  if (uApPhase == UAP_FAULT && (uint32_t)(now - uApPhaseMs) >= UAP_FAULT_RECOVER_MS) {
    uApPhase = UAP_IDLE;
    uApRequest = UAP_REQ_NONE;
    uApPhaseMs = now ? now : 1u;
  }

  const bool dasFresh   = (uApDasMs != 0u) && ((uint32_t)(now - uApDasMs) <= UAP_DAS_FRESH_MS);
  if (dasFresh && uApDasParked) {
    if (uApParkedSinceMs == 0u) uApParkedSinceMs = now ? now : 1u;
  } else {
    uApParkedSinceMs = 0u;
  }
  const bool parkedConfirmed = dasFresh && uApDasParked && !uKdMoving &&
      uApParkedSinceMs != 0u && (uint32_t)(now - uApParkedSinceMs) >= UAP_PARKED_CONFIRM_MS;
  const bool stockFresh = uApAny293FreshLocked(now, UAP_STOCK_FRESH_MS);
  const bool stockAlive = uApAny293FreshLocked(now, UAP_STOCK_LOST_FAULT_MS);

  if (uApPhase == UAP_ARMED) {
    if ((uint32_t)(now - uApArmMs) > UAP_ARM_WINDOW_MS || uApModeConflictLocked()) {
      uApPhase = UAP_FAULT;
      uApRequest = UAP_REQ_NONE;
      uApPhaseMs = now ? now : 1u;
      uApLastReason = uApModeConflictLocked() ? UAP_REASON_DRIVE_MODE : UAP_REASON_TIMEOUT;
    } else if (parkedConfirmed) {
      uApPhase = UAP_DONE;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = UAP_REASON_DONE;
      uApPhaseMs = now ? now : 1u;
      uApScheduleRestoreLocked(now);
    } else if (dasFresh && uApDasReady && stockFresh) {
      // Ready! Transition immediately to BEGIN (0x24E is optional, waitBrake does NOT block!)
      uApStartLocked(now);
    } else {
      uApLastReason = (dasFresh && uApDasWaitBrake) ? UAP_REASON_WAIT_BRAKE : UAP_REASON_ARMED;
    }
  } else if (uApPhase == UAP_BEGIN || uApPhase == UAP_PARKING) {
    if (uApModeConflictLocked()) {
      uApPhase = UAP_FAULT;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = UAP_REASON_DRIVE_MODE;
      uApPhaseMs = now ? now : 1u;
      uApScheduleRestoreLocked(now);
    } else if (parkedConfirmed) {
      // Vehicle sustained autopark completion (0x399 bit 25 = DAS_autoParked >= 400 ms & stopped)
      uApPhase = UAP_DONE;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = UAP_REASON_DONE;
      uApMayHaveStarted = false;
      uApPhaseMs = now ? now : 1u;
      uApScheduleRestoreLocked(now);
    } else if ((int32_t)(now - uApDeadlineMs) >= 0) {
      uApPhase = UAP_FAULT;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = UAP_REASON_TIMEOUT;
      uApPhaseMs = now ? now : 1u;
    } else if (!stockAlive) {
      uApPhase = UAP_FAULT;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = UAP_REASON_STOCK_LOST;
      uApPhaseMs = now ? now : 1u;
    } else if ((uint32_t)(now - (uApSessionTxOk ? uApLastAcceptedMs : uApStartedMs)) >= UAP_TX_STALL_MS) {
      uApPhase = UAP_FAULT;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = UAP_REASON_TX_STALL;
      uApPhaseMs = now ? now : 1u;
    } else {
      // Promote BEGIN -> PARKING after 1.5 s of healthy TX (or motion)
      if (uApPhase == UAP_BEGIN && uApSessionTxOk > 0u &&
          ((uint32_t)(now - uApPhaseMs) >= UAP_BEGIN_TO_PARK_MS || uKdMoving)) {
        uApPhase = UAP_PARKING;
        uApPhaseMs = now ? now : 1u;
        uApLastReason = UAP_REASON_RUNNING;
      }
      // Periodic 0x293 resend (50 ms in BEGIN, 100 ms in PARKING) with advancing rolling counter
      const uint32_t resendInt = (uApPhase == UAP_PARKING) ? UAP_RESEND_293_PARK_MS : UAP_RESEND_293_MS;
      if ((uApLastTxMs == 0u || (uint32_t)(now - uApLastTxMs) >= resendInt) &&
          uApFresh293Locked(now, txStock, txBus, UAP_STOCK_LOST_FAULT_MS)) {
        sendResend = true;
        txReq = uApRequest;
        txDir = uApActiveDir;
      }
    }
  } else if (uApPhase == UAP_ABORTING) {
    if ((int32_t)(now - uApAbortUntilMs) >= 0) {
      uApPhase = (dasFresh && uApDasParked) ? UAP_DONE : UAP_IDLE;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = uApAbortAccepted ? UAP_REASON_ABORTED : UAP_REASON_STOP_FAILED;
      if (!uApAbortAccepted && !uApLastErr) uApLastErr = ESP_ERR_TIMEOUT;
      uApPhaseMs = now ? now : 1u;
      uApScheduleRestoreLocked(now);
    } else if ((uApLastTxMs == 0u || (uint32_t)(now - uApLastTxMs) >= UAP_RESEND_293_MS) &&
               uApFresh293Locked(now, txStock, txBus, UAP_STOCK_LOST_FAULT_MS)) {
      sendResend = true;
      txReq = UAP_REQ_ABORT;
      txDir = 0u;
    }
  }

  portEXIT_CRITICAL(&uApMux);

  if (sendResend) uApSend293Now(txBus, txStock, txReq, txDir, now, session, true);
}

// ─── Web Control Actions ─────────────────────────────────────

static bool uApStop(bool disable) {
  const uint32_t now = (uint32_t)millis();
  uint8_t bus = 0u, stock[8] = {};
  portENTER_CRITICAL(&uApMux);
  if (disable) {
    uApEnabled = false;
    uApEnabledAtMs = 0u;
  }
  if (uApPhase == UAP_ABORTING) {
    portEXIT_CRITICAL(&uApMux);
    return false;
  }
  const bool needAbort = uApMayHaveStarted &&
      (uApPhase == UAP_BEGIN || uApPhase == UAP_PARKING || uApPhase == UAP_FAULT);
  const uint32_t session = ++uApSession;
  uApAbortAccepted = false;
  uApActiveDir = 0u;
  uApPhaseMs = now ? now : 1u;
  uApLastTxMs = 0u;
  uApPhase = needAbort ? UAP_ABORTING : UAP_IDLE;
  uApRequest = needAbort ? UAP_REQ_ABORT : UAP_REQ_NONE;
  if (!needAbort) {
    uApLastErr = 0;
    uApMayHaveStarted = false;
  }
  uApLastReason = needAbort ? UAP_REASON_STOP_PENDING : UAP_REASON_ABORTED;
  uApAbortUntilMs = now + UAP_ABORT_HOLD_MS;
  const bool ready = needAbort && uApFresh293Locked(now, stock, bus, UAP_STOCK_LOST_FAULT_MS);
  if (needAbort && !ready) uApLastErr = ESP_ERR_INVALID_STATE;
  if (disable || !needAbort) uApScheduleRestoreLocked(now);
  portEXIT_CRITICAL(&uApMux);
  return !needAbort || (ready && uApSend293Now(bus, stock, UAP_REQ_ABORT, 0u, now, session));
}

static bool ultraAwayParkSetEnabled(bool on) {
  if (!on) return uApStop(true);
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&uApMux);
  const bool ok = (uApPhase != UAP_ABORTING) && !uApModeConflictLocked();
  if (ok && !uApEnabled) {
    uApEnabled = true;
    uApEnabledAtMs = now ? now : 1u;
    uApSawParkedClear = !uApDasParked;
    uApParkedSinceMs = 0u;
    uApRestoreRemain = 0u;
    uApLastReason = UAP_REASON_NONE;
    uAp3a1LastSimTxMs = 0u;
    uAp3a1MaxGapMs = 0u;
    if (uApPhase == UAP_DONE || uApPhase == UAP_FAULT) {
      uApPhase = UAP_IDLE;
      uApRequest = UAP_REQ_NONE;
    }
  }
  portEXIT_CRITICAL(&uApMux);
  return ok;
}

static bool ultraAwayParkBegin(String &errOut) {
  const uint32_t now = (uint32_t)millis();
  const uint32_t epoch = canTxEpochSnapshot();
  if (!epoch) { errOut = "CAN 忙，请重试"; return false; }
  bool ok = false;
  bool immediateTx = false;
  uint8_t txBus = 0u, txDir = 0u, txStock[8] = {};
  uint32_t session = 0u;
  const char *errMsg = nullptr;

  portENTER_CRITICAL(&uApMux);
  const bool dasFresh   = (uApDasMs != 0u) && ((uint32_t)(now - uApDasMs) <= UAP_DAS_FRESH_MS);
  const bool stockFresh = uApAny293FreshLocked(now, UAP_STOCK_FRESH_MS);
  if (uApModeConflictLocked()) {
    uApLastReason = UAP_REASON_DRIVE_MODE;
    errMsg = "请先关闭冲突的动力模式（越野/漂移/脱困）";
  } else if (canUsbPassive() || canTxAdministrativeHold || !p4CanAllRunning()) {
    errMsg = "CAN 暂不可用";
  } else if (!uApEnabled) {
    errMsg = "请先打开离车泊入总开关";
  } else if (dasFresh && uApDasParked) {
    errMsg = "车辆已处于泊车完成状态";
  } else if (!stockFresh) {
    errMsg = "未检测到新鲜的原厂 0x293 报文（请确认车辆已唤醒）";
  } else if (uApPhase == UAP_BEGIN || uApPhase == UAP_PARKING || uApPhase == UAP_ABORTING) {
    errMsg = "当前已在泊车或中止流程中";
  } else {
    uApMayHaveStarted = false;
    uApAbortAccepted = false;
    uApSawParkedClear = true;
    uApRestoreRemain = 0u;
    session = ++uApSession;
    uApEpoch = epoch;
    uApEnabledAtMs = now ? now : 1u;
    uApArmMs = now ? now : 1u;
    uApPhaseMs = now ? now : 1u;
    uApDeadlineMs = now + UAP_RUN_TIMEOUT_MS;
    uApAbortUntilMs = 0u;
    uApLastTxMs = 0u;
    uApLastAcceptedMs = 0u;
    uApSessionTxOk = 0u;
    uApLastErr = 0;
    uApStartedMs = now ? now : 1u;
    uApParkConfirmMs = 0u;
    uApParkedSinceMs = 0u;
    uApActiveDir = 0u;

    if (dasFresh && uApDasReady) {
      uApStartLocked(now);
      if (uApFresh293Locked(now, txStock, txBus, UAP_STOCK_FRESH_MS)) {
        immediateTx = true;
        txDir = uApActiveDir;
      }
    } else {
      // Wait up to 30 s for 0x399 DAS_autoparkReady; seat/belt/door sim is ALREADY active!
      uApPhase = UAP_ARMED;
      uApRequest = UAP_REQ_NONE;
      uApLastReason = (dasFresh && uApDasWaitBrake) ? UAP_REASON_WAIT_BRAKE : UAP_REASON_ARMED;
    }
    ok = true;
  }
  portEXIT_CRITICAL(&uApMux);

  if (immediateTx) uApSend293Now(txBus, txStock, UAP_REQ_BEGIN, txDir, now, session);
  if (errMsg) errOut = errMsg;
  return ok;
}

static bool ultraAwayParkAbort() { return uApStop(false); }

static const char *uApPhaseName(uint8_t ph) {
  switch (ph) {
    case UAP_ARMED:    return "armed";
    case UAP_BEGIN:    return "begin";
    case UAP_PARKING:  return "parking";
    case UAP_ABORTING: return "aborting";
    case UAP_DONE:     return "done";
    case UAP_FAULT:    return "fault";
    case UAP_IDLE:
    default:           return "idle";
  }
}

static const char *uApReasonText(uint8_t r) {
  switch (r) {
    case UAP_REASON_STOP_PENDING: return "本地已停止，正在发送中止请求";
    case UAP_REASON_STOP_FAILED:  return "中止请求未入队，请立即确认车辆状态";
    case UAP_REASON_WAIT_BRAKE:   return "已待命（防离座生效中）· 请在车机选车位或松刹车";
    case UAP_REASON_PARK_CONFIRM: return "已停止输出，等待停车确认";
    case UAP_REASON_ARMED:        return "已待命（防离座生效中）· 等待车机 0x399 就绪信号";
    case UAP_REASON_PENDING:      return "已发起泊入 · 等待车辆开始移动";
    case UAP_REASON_FEEDBACK:     return "车辆反馈不足 · 已停止输出";
    case UAP_REASON_RUNNING:      return "正在离车泊入（在座/关门模拟中）· 请持续监护";
    case UAP_REASON_DONE:         return "车辆反馈泊入完成 · 即将恢复原厂状态并锁车";
    case UAP_REASON_ABORTED:      return "已中止本次泊车，请确认车辆状态";
    case UAP_REASON_TIMEOUT:      return "超时自动退出";
    case UAP_REASON_STOCK_LOST:   return "原厂 0x293 报文中断，已安全退出";
    case UAP_REASON_TX_STALL:     return "发送停滞 · 已安全退出";
    case UAP_REASON_DRIVE_MODE:   return "越野/漂移/脱困模式开启时禁止离车泊入";
    default:                      return "开启总开关后即可在座防中断（支持车机点开始或手机点发起）";
  }
}

static String ultraAwayParkStatsJson() {
  const uint32_t now = (uint32_t)millis();
  bool enabled, simActive, dasFresh, ready, parked, waitBrake, stockFresh, slotFresh;
  bool v30a = false, v3a1 = false, v3c2 = false, v102 = false, v2e1 = false, dual3a1 = false, shared3a1 = false;
  uint8_t phase, reason, slotType, activeDir, bus3a1;
  uint32_t txOk, txFail, simTxOk, simTxFail, restores, slotRx;
  uint32_t rx3a1, rej3a1, tx3a1, rx30a, tx30a, tx3c2, tx102, tx2e1, maxGap3a1Ms;
  uint32_t remainRunMs = 0u, remainEnMs = 0u;
  int32_t lastErr, seed3a1 = -1, seed30a = -1;

  portENTER_CRITICAL(&uApMux);
  enabled    = uApEnabled;
  phase      = uApPhase;
  reason     = uApLastReason;
  simActive  = uApSimActiveLocked();
  dasFresh   = (uApDasMs != 0u) && ((uint32_t)(now - uApDasMs) <= UAP_DAS_FRESH_MS);
  ready      = uApDasReady;
  parked     = uApDasParked;
  waitBrake  = uApDasWaitBrake;
  stockFresh = uApAny293FreshLocked(now, UAP_STOCK_FRESH_MS);
  slotFresh  = (uApSlotMs != 0u) && ((uint32_t)(now - uApSlotMs) <= UAP_SLOT_FRESH_MS);
  slotType   = uApSlotType;
  slotRx     = uApSlotRx;
  activeDir  = uApActiveDir;
  bus3a1     = uApBusMask3a1;
  for (uint8_t b = 0; b < P4_CAN_COUNT; ++b) {
    if (uApStock30a[b].valid && (uint32_t)(now - uApStock30a[b].ms) <= UAP_SIM_FRESH_MS) v30a = true;
    if (uApStock3a1[b].valid && (uint32_t)(now - uApStock3a1[b].ms) <= UAP_SIM_FRESH_MS) v3a1 = true;
    if (uApStock3c2[b].valid && (uint32_t)(now - uApStock3c2[b].ms) <= UAP_SIM_FRESH_MS) v3c2 = true;
    if (uApStock102[b].valid && (uint32_t)(now - uApStock102[b].ms) <= UAP_SIM_FRESH_MS) v102 = true;
    if (uApStock2e1[b].valid && (uint32_t)(now - uApStock2e1[b].ms) <= UAP_SIM_FRESH_MS) v2e1 = true;
    if (uAp3a1OtherMuxMs[b] != 0u && (uint32_t)(now - uAp3a1OtherMuxMs[b]) <= UAP_SIM_FRESH_MS) dual3a1 = true;
    if (uAp3a1AltHits[b] >= 2u && uAp3a1OtherMuxMs[b] != 0u && (uint32_t)(now - uAp3a1OtherMuxMs[b]) <= UAP_SIM_FRESH_MS) shared3a1 = true;
    if (seed3a1 < 0 && uApSeed3a1[b].locked) seed3a1 = (int32_t)uApSeed3a1[b].seed;
    if (seed30a < 0 && uApSeed30a[b].locked) seed30a = (int32_t)uApSeed30a[b].seed;
  }
  txOk       = uApTxOk;
  txFail     = uApTxFail;
  simTxOk    = uApSimTxOk;
  simTxFail  = uApSimTxFail;
  restores   = uApRestoreCount;
  lastErr    = uApLastErr;
  rx3a1      = uApRx3a1Total;
  rej3a1     = uAp3a1CkReject;
  tx3a1      = uApTx3a1Ok;
  rx30a      = uApRx30aTotal;
  tx30a      = uApTx30aOk;
  tx3c2      = uApTx3c2Ok;
  tx102      = uApTx102Ok;
  tx2e1      = uApTx2e1Ok;
  maxGap3a1Ms = uAp3a1MaxGapMs;
  if ((phase == UAP_ARMED || phase == UAP_BEGIN || phase == UAP_PARKING) &&
      uApDeadlineMs != 0u && (int32_t)(uApDeadlineMs - now) > 0) {
    remainRunMs = (uint32_t)(uApDeadlineMs - now);
  }
  if (enabled && uApEnabledAtMs != 0u) {
    const uint32_t el = (uint32_t)(now - uApEnabledAtMs);
    remainEnMs = el >= UAP_ENABLE_TIMEOUT_MS ? 0u : (UAP_ENABLE_TIMEOUT_MS - el);
  }
  portEXIT_CRITICAL(&uApMux);

  String j;
  j.reserve(768);
  JsonWriterArduino jw(j);
  jw.boolean("ok", true);
  jw.boolean("stopPending", phase == UAP_ABORTING);
  jw.boolean("stopFailed", reason == UAP_REASON_STOP_FAILED);
  jw.boolean("enabled", enabled);
  jw.boolean("simActive", simActive);
  jw.string("phase", uApPhaseName(phase));
  jw.u32("reasonCode", reason);
  jw.string("reasonText", uApReasonText(reason));
  jw.boolean("dasFresh", dasFresh);
  jw.boolean("ready", ready);
  jw.boolean("parked", parked);
  jw.boolean("waitBrake", waitBrake);
  jw.boolean("stock293Fresh", stockFresh);
  jw.boolean("slotFresh", slotFresh);
  jw.u32("slotType", slotType);
  jw.u32("slotRx", slotRx);
  jw.u32("activeDir", activeDir);
  jw.boolean("sim30a", v30a);
  jw.boolean("sim3a1", v3a1);
  jw.boolean("sim3c2", v3c2);
  jw.boolean("sim102", v102);
  jw.boolean("sim2e1", v2e1);
  jw.boolean("dual3a1", dual3a1);
  jw.boolean("shared3a1", shared3a1);
  jw.u32("maxGap3a1Ms", maxGap3a1Ms);
  jw.u32("bus3a1", bus3a1);
  jw.i32("seed3a1", seed3a1);
  jw.i32("seed30a", seed30a);
  jw.u32("rx3a1", rx3a1);
  jw.u32("rej3a1", rej3a1);
  jw.u32("tx3a1", tx3a1);
  jw.u32("rx30a", rx30a);
  jw.u32("tx30a", tx30a);
  jw.u32("tx3c2", tx3c2);
  jw.u32("tx102", tx102);
  jw.u32("tx2e1", tx2e1);
  jw.u32("remainRunSec", remainRunMs / 1000u);
  jw.u32("remainEnSec", remainEnMs / 1000u);
  jw.u32("txOk", txOk);
  jw.u32("txFail", txFail);
  jw.u32("simTxOk", simTxOk);
  jw.u32("simTxFail", simTxFail);
  jw.u32("restores", restores);
  jw.i32("lastErr", lastErr);
  jw.finish();
  return j;
}
