#pragma once
// A new controller session starts silent. Only a recent CHASSIS RX observation
// permits cached transmission. Record the first accepted enqueue separately.

#include <Arduino.h>

#define EAP_NR_NS             "features"
#define EAP_NR_KEY_ON         "eapNrOn"    // independent toggle (default true)
#define EAP_NR_KEY_FRAME      "eapFrame"   // cached 0x331 payload (2..16 hex chars)
#define EAP_NR_WINDOW_MS      60000u
#define EAP_NR_BOOT_BLIND_MS  60000u       // cold power-on blind prime window (community 60 s; sleep still gated by 6 s stock confirmation)
#define EAP_NR_FAST_WINDOW_MS 5000u
#define EAP_NR_FAST_PERIOD_MS 50u          // 20 Hz during first 5 s
#define EAP_NR_PERIOD_MS      100u         // 10 Hz during 5..60 s
#define EAP_NR_MAX_FRAME      650u
#define EAP_NR_STOCK_FRESH_MS 2500u
#define EAP_NR_MCU_REBOOT_GAP_MS 6000u
// ── v20：移植 IlikePeace/p4can-universal-noreboot tlssc_norestart.h 的重开窗参数 ──
#define EAP_NR_MAX_FRAMES     600u        // 单窗口硬上限（社区 TLSS_NR_MAX_FRAMES），绝不无限造帧
#define EAP_NR_IDLE_REARM_MS  30000u      // 总线静默这么久再恢复 = 新一轮上电（社区 TLSS_NR_IDLE_REARM_MS）
#define EAP_NR_STOCK_GAP_MS   15000u      // 0x331 静默这么久再恢复 = 车机单独重启/唤醒（社区 TLSS_NR_STOCK_GAP_MS）
#define EAP_NR_BLIND_HOLD_MS  3000u       // 重开窗后的盲窗保持期：覆盖车机重启后那一次读配置
// ── v20：连续启动熔断器（baicyber/P4can-Pure「快速连续重启熔断器」）──
#define EAP_NR_FUSE_STREAK    4u          // 连续 N 次启动都没稳定运行到 20 s 就停手
#define EAP_NR_FUSE_STABLE_MS 20000u

static volatile bool     eapNrEnabled = true;
static uint8_t           eapNrFrame[8] = {};
static volatile uint8_t  eapNrFrameLen = 0;
static volatile bool     eapNrFrameValid = false;
static volatile bool     eapNrPersisted = false;
static volatile bool     eapNrPersistPending = false;
static volatile bool     eapNrBootPrimeOk = false;
static volatile uint32_t eapNrStockRx = 0;
static volatile uint32_t eapNrStockMs = 0;
static volatile uint32_t eapNrReplayOk = 0;
static volatile uint32_t eapNrReplayFail = 0;
static volatile uint32_t eapNrReplayBusy = 0;
static volatile uint32_t eapNrReplaySkip = 0;
static volatile uint32_t eapNrLastReplayMs = 0;
static volatile uint32_t eapNrAttemptMs=0, eapNrConsumedRxMs=0;
static volatile bool eapNrAwaitStock=false;
static volatile bool eapNrWakeConfirmPending=false;
static bool eapNrContinuousRx=false;
static volatile int16_t  eapNrLastErr = 0;
static volatile uint32_t eapNrArmedMs = 0;
static volatile uint16_t eapNrBurst = 0;
// ── v20 重开窗 / 熔断状态 ──
static volatile uint32_t eapNrEpochSeen = 0;    // 上次看到的 recovery epoch
static volatile bool     eapNrIdleLatched = false; // 总线已进入长时间静默（等它恢复）
static volatile uint32_t eapNrWakeRearms = 0;   // 0x331 静默 >15 s 后恢复触发的重开窗次数
static volatile uint32_t eapNrRearms = 0;       // 重开窗总次数（epoch / 静默恢复 / 车机单独重启）
static volatile uint32_t eapNrBlindHoldMs = 0;  // 盲窗保持截止时刻
static volatile bool     eapNrFuseTripped = false; // 连续启动熔断：本轮完全停手
static uint32_t          eapNrFuseBootMs = 0;
static RTC_DATA_ATTR uint32_t eapNrFuseStreak = 0;
static RTC_DATA_ATTR bool     eapNrFuseStable = false;
// 开机抢发状态（提前声明，供重开窗逻辑复位）
static volatile bool     eapNrBootPrimeDone = false;
static volatile uint32_t eapNrBootPrimeOkCount = 0;

static void eapNrLoad() {
  Preferences p;
  if (!p.begin(EAP_NR_NS, true)) return;
  const bool on = p.getBool(EAP_NR_KEY_ON, true);
  const String hex = p.getString(EAP_NR_KEY_FRAME, "");
  p.end();
  portENTER_CRITICAL(&serviceSettingsMux);
  eapNrEnabled = on;
  portEXIT_CRITICAL(&serviceSettingsMux);
  const size_t hexLen = hex.length();
  if (hexLen < 2u || hexLen > 16u || (hexLen & 1u) != 0u) return;
  const uint8_t dlc = (uint8_t)(hexLen / 2u);
  auto nib = [](char c) -> int8_t {
    if (c >= '0' && c <= '9') return (int8_t)(c - '0');
    if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
    if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
    return -1;
  };
  uint8_t tmp[8] = {};
  for (uint8_t i = 0; i < dlc; i++) {
    const int8_t a = nib(hex[i * 2]), b = nib(hex[i * 2 + 1]);
    if (a < 0 || b < 0) return;
    tmp[i] = (uint8_t)((a << 4) | b);
  }
  for (uint8_t i = 0; i < dlc; i++) eapNrFrame[i] = tmp[i];
  eapNrFrameLen = dlc;
  eapNrFrameValid = true;
  eapNrPersisted = true;  // already on disk: do not rewrite this power cycle
}

static bool ultraFastBootSave();

static void eapNrPersistFrame() {
  uint8_t frameCopy[8] = {};
  uint8_t len = 0;
  bool valid = false;
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool alreadyPersisted = eapNrPersisted;
  valid = eapNrFrameValid;
  len = eapNrFrameLen;
  if (valid && len >= 1u && len <= 8u) memcpy(frameCopy, eapNrFrame, len);
  portEXIT_CRITICAL(&serviceSettingsMux);
  if (alreadyPersisted || !valid || len < 1u || len > 8u) return;
  char hex[17];
  for (uint8_t i = 0; i < len; i++)
    snprintf(hex + i * 2, 3, "%02X", frameCopy[i]);
  hex[len * 2] = '\0';
  Preferences p;
  if (!p.begin(EAP_NR_NS, false)) return;
  const size_t n = p.putString(EAP_NR_KEY_FRAME, hex);
  p.end();
  if (n > 0) {
    portENTER_CRITICAL(&serviceSettingsMux);
    // Only mark persisted if eapNrFrame did not change concurrently while writing NVS.
    if (eapNrFrameValid && eapNrFrameLen == len && memcmp(eapNrFrame, frameCopy, len) == 0) {
      eapNrPersisted = true;
      eapNrPersistPending = false;
    }
    portEXIT_CRITICAL(&serviceSettingsMux);
    (void)ultraFastBootSave();
  }
}

static void eapNrReapplyModeOnModeChange(uint8_t mode) {
  bool needPersist = false;
  portENTER_CRITICAL(&serviceSettingsMux);
  if (chinaRestoreLastRawValid && chinaRestoreLastDlc >= 1u && chinaRestoreLastDlc <= 8u) {
    memcpy(eapNrFrame, chinaRestoreLastRaw, chinaRestoreLastDlc);
    eapNrFrame[0] = chinaRestorePatchByte0(chinaRestoreLastRaw[0], mode);
    eapNrFrameLen = chinaRestoreLastDlc;
    eapNrFrameValid = true;
    eapNrPersisted = false;
    eapNrPersistPending = true;
    needPersist = true;
  } else if (eapNrFrameValid && eapNrFrameLen >= 1u && eapNrFrameLen <= 8u) {
    eapNrFrame[0] = chinaRestorePatchByte0(eapNrFrame[0], mode);
    eapNrPersisted = false;
    eapNrPersistPending = true;
    needPersist = true;
  }
  portEXIT_CRITICAL(&serviceSettingsMux);
  if (needPersist) eapNrPersistFrame();
}

static void eapNrServicePersistInLoop() {
  if (canMaintenanceActive()) return;
  if (eapNrPersistPending && !eapNrPersisted) {
    eapNrPersistFrame();
  }
}

static bool eapNrSetEnabled(bool on) {
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(100)) != pdTRUE)
    return false;
  Preferences p;
  bool saved = false;
  if (p.begin(EAP_NR_NS, false)) {
    saved = p.putBool(EAP_NR_KEY_ON, on) == sizeof(bool);
    p.end();
  }
  if (saved) {
    portENTER_CRITICAL(&serviceSettingsMux);
    eapNrEnabled = on;
    portEXIT_CRITICAL(&serviceSettingsMux);
    if (on) {
      if (eapNrFrameValid && !eapNrPersisted) eapNrPersistFrame();
      eapNrArmedMs = 0;
      eapNrBurst = 0;
      eapNrAttemptMs=0;
      eapNrLastReplayMs = 0;
      eapNrWakeConfirmPending = false;
    }
  }
  xSemaphoreGive(canTxBarrierMutex);
  if (saved) (void)ultraFastBootSave();
  return saved;
}

static esp_err_t eapNrTransmitChassisDirect(TickType_t txWait) {
  uint8_t frameCopy[8] = {};
  uint8_t len = 0;
  bool valid = false;
  portENTER_CRITICAL(&serviceSettingsMux);
  valid = eapNrFrameValid;
  len = eapNrFrameLen;
  if (valid && len >= 1u && len <= 8u) memcpy(frameCopy, eapNrFrame, len);
  portEXIT_CRITICAL(&serviceSettingsMux);
  if (!p4CanHandles[P4_CHASSIS] || !p4CanOnline[P4_CHASSIS] ||
      !valid || len < 1u || len > 8u) {
    return ESP_ERR_INVALID_STATE;
  }
  twai_message_t f = {};
  f.identifier = 0x331u;
  f.extd = 0;
  f.rtr = 0;
  f.data_length_code = len;
  for (uint8_t i = 0; i < len; i++) f.data[i] = frameCopy[i];
  const esp_err_t err = twai_transmit_v2(p4CanHandles[P4_CHASSIS], &f, txWait);
  if (err == ESP_OK) __atomic_add_fetch(&p4CanTxAccepted[P4_CHASSIS], 1U, __ATOMIC_RELAXED);
  else __atomic_add_fetch(&p4CanTxRejected[P4_CHASSIS], 1U, __ATOMIC_RELAXED);
  return err;
}

// ── v20 重开窗（移植 IlikePeace/p4can-universal-noreboot tlssc_norestart.h::tlssNrMaybeRearm）──
// 只在「真的发生了一轮新上电」时重开，绝不周期性重开——否则车静默时会一直造帧。
//   ① recovery epoch 变化：CAN 控制器重启/恢复（车机 T 标重启会走到这里）；
//   ② 总线静默 >30 s 后恢复：车睡了一觉又醒了；
//   ③ 0x331 静默 >15 s 后恢复（见 eapNrObserve331）：总线没睡、车机单独重启。
// 重开后进入 boot-prime 盲窗：只要 CHASSIS 有真实流量（车已醒）才补发，
// 总线静默立即停手——本模块从不主动发唤醒帧，也不触碰空调/车身其它报文。
static void eapNrRearmWindow(uint32_t now, bool forceEpoch) {
  // 窗口正在进行中且未补满就不打断（保持补发节奏）；epoch 变化必须按新一轮处理。
  const bool windowActive = eapNrArmedMs != 0u &&
                            (uint32_t)(now - eapNrArmedMs) <= EAP_NR_WINDOW_MS &&
                            eapNrBurst < EAP_NR_MAX_FRAMES;
  if (windowActive && !forceEpoch) return;
  eapNrArmedMs = now ? now : 1u;
  eapNrBurst = 0;
  eapNrLastReplayMs = 0;
  eapNrAttemptMs = 0;
  eapNrConsumedRxMs = 0;
  eapNrContinuousRx = false;
  // 本轮尚未确认车端原厂 0x331：回到 boot-prime 盲窗语义。
  eapNrStockMs = 0;
  eapNrAwaitStock = false;
  eapNrWakeConfirmPending = false;
  eapNrBlindHoldMs = now + EAP_NR_BLIND_HOLD_MS;
  eapNrBootPrimeDone = false;   // 允许下一轮开机抢发再次执行
  if (eapNrRearms != 0xFFFFFFFFu) eapNrRearms++;
}

static void eapNrMaybeRearm(uint32_t now) {
  bool rearm = false;
  bool epochChanged = false;

  const uint32_t epochNow = canTxEpochSnapshot();
  if (epochNow != 0u && epochNow != eapNrEpochSeen) {
    eapNrEpochSeen = epochNow;
    rearm = true;
    epochChanged = true;
  }

  // 静默锁存：只在「进入静默」时置位、在「静默结束」时消费一次。
  const uint32_t lastRx = p4CanLastRxMs[P4_CHASSIS];
  if (lastRx != 0u) {
    const uint32_t gap = (uint32_t)(now - lastRx);
    if (gap > EAP_NR_IDLE_REARM_MS) {
      eapNrIdleLatched = true;
    } else if (eapNrIdleLatched) {
      eapNrIdleLatched = false;
      rearm = true;   // 静默结束：车醒了，重新开窗
    }
  }

  if (rearm) eapNrRearmWindow(now, epochChanged);
}

// ── v20 连续启动熔断器（baicyber/P4can-Pure）──
// 连续 4 次启动都没能稳定运行到 20 s，说明抢发无效甚至在反复打扰车机：
// 本轮彻底停手，不再抢发也不补发，直到某次启动稳定运行 20 s 后自动解除。
static void eapNrFuseBootCheck() {
  if (!eapNrFuseStable) {
    if (eapNrFuseStreak < 0xFFFFu) eapNrFuseStreak++;
  } else {
    eapNrFuseStreak = 0;
  }
  eapNrFuseStable = false;
  eapNrFuseBootMs = millis();
  eapNrFuseTripped = eapNrFuseStreak >= EAP_NR_FUSE_STREAK;
}

static void eapNrFuseMarkStable(uint32_t now) {
  if (!eapNrFuseStable && eapNrFuseBootMs &&
      (uint32_t)(now - eapNrFuseBootMs) >= EAP_NR_FUSE_STABLE_MS) {
    eapNrFuseStable = true;
  }
}

static int64_t eapNrStartUs=0;
static volatile uint32_t uBootPrimeUs=0;
static volatile bool uBootPrimeRecorded=false;

// ── 开机抢发：移植自 P4CAN-PureEdition v3.29.3 eap_norestart.h::eapNrBootPrime() ──
// 手套箱 USB 随车休眠断电，每次开门上车都是模块冷启动；车机 MCU 上电只读一次
// CHASSIS 0x331 DAS 配置并锁存，那一刻总线上没有 SELF_DRIVING 帧就会锁存封禁并
// T 标重启（且会连着再来一次）。PureEdition 的解法：只装好 CAN B（CHASSIS）后，
// 在 RX 任务 / Wi-Fi / 其余配置全未启动前，把 NVS 缓存的 0x331 连续 10 帧直接
// 推入 CAN B 发送队列——不等 RX、不等三路在线、帧间不 delay、不阻塞 setup。
// 之后由 eapNrTick() 接管 20 Hz 窗口；休眠期仍由上游 v3.48.5 门控保持不唤醒。
#define EAP_NR_BOOT_FRAMES 10u

static uint8_t eapNrBootPrimeApply(bool restoreOn, bool nrOn,
                                   bool frameValid, uint8_t frameLen,
                                   const uint8_t *frame) {
  if (eapNrBootPrimeDone) return 0u;
  eapNrBootPrimeDone = true;
  if (eapNrFuseTripped) return 0u;   // 连续启动熔断：本轮不抢发
  if (!restoreOn || !nrOn || !frameValid || !frame ||
      frameLen < 1u || frameLen > 8u) return 0u;
  if (activeProfileIsYl() || canUsbPassive() || canTxAdministrativeHold) return 0u;
  if (!p4CanHandles[P4_CHASSIS] || !p4CanOnline[P4_CHASSIS]) return 0u;

  portENTER_CRITICAL(&serviceSettingsMux);
  eapNrEnabled = nrOn;
  for (uint8_t i = 0; i < frameLen; i++) eapNrFrame[i] = frame[i];
  eapNrFrameLen = frameLen;
  eapNrFrameValid = true;
  portEXIT_CRITICAL(&serviceSettingsMux);

  uint8_t sent = 0u;
  for (uint8_t i = 0; i < EAP_NR_BOOT_FRAMES; ++i) {
    const esp_err_t err = eapNrTransmitChassisDirect(0);
    eapNrLastErr = (int16_t)err;
    if (err != ESP_OK) break;  // TX queue full / controller busy: never spin in setup
    sent++;
    eapNrBootPrimeOkCount++;
  }
  if (sent) {
    const uint32_t now = (uint32_t)millis();
    eapNrArmedMs = now ? now : 1u;
    eapNrBurst = sent;
    eapNrLastReplayMs = eapNrArmedMs;
    eapNrBootPrimeOk = true;
    if (!uBootPrimeRecorded) {
      const int64_t duration = esp_timer_get_time() - eapNrStartUs;
      if (duration > 0 && duration <= UINT32_MAX) {
        uBootPrimeUs = (uint32_t)duration;
        __atomic_store_n(&uBootPrimeRecorded, true, __ATOMIC_RELEASE);
      }
    }
  }
  P4CAN_SERIAL_PRINTF("[P4-CAN] EAP boot prime: %u/%u cached 0x331 queued on CAN B\n",
                      (unsigned)sent, (unsigned)EAP_NR_BOOT_FRAMES);
  return sent;
}

static uint8_t eapNrBootPrime() {
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool restoreOn = chinaRestoreEnabled;
  const bool nrOn = eapNrEnabled;
  const bool valid = eapNrFrameValid;
  const uint8_t len = eapNrFrameLen;
  uint8_t frame[8] = {};
  if (valid && len >= 1u && len <= 8u) memcpy(frame, eapNrFrame, len);
  portEXIT_CRITICAL(&serviceSettingsMux);
  return eapNrBootPrimeApply(restoreOn, nrOn, valid, len, frame);
}

// Called next to chinaRestoreEcho() for every stock 0x331, on both CAN paths.
static void eapNrObserve331(uint8_t bus, uint32_t id, uint8_t dlc,
                            const uint8_t *data, uint32_t ms) {
  if (bus != P4_CHASSIS || id != 0x331u || dlc < 1 || dlc > 8 || !data) return;
  eapNrStockRx++;
  const uint32_t stamp=ms ? ms : 1u;
  // Only renewed source evidence re-arms a lapsed session. Other traffic
  // alone does not establish a restart or validate the cached payload.
  // After a >=6 s sleep gap, require a 2nd stock 0x331 within 2.5 s before
  // starting continuous 20 Hz replay so 1-frame sleep checks never wake the car.
  if (eapNrAwaitStock) {
    eapNrArmedMs=stamp;
    eapNrBurst=0;
    eapNrWakeConfirmPending=false;
  } else if (eapNrStockMs) {
    const uint32_t gap = (uint32_t)(stamp - eapNrStockMs);
    if (gap > EAP_NR_STOCK_GAP_MS) {
      // v20：0x331 静默 >15 s 后恢复的第一帧 = 车机单独重启 / 车辆刚醒（总线没睡）。
      // 立即重开窗（社区 wakeRearms 语义），覆盖车机重启后那一次读配置。
      eapNrRearmWindow(stamp, true);
      if (eapNrWakeRearms != 0xFFFFFFFFu) eapNrWakeRearms++;
    } else if (gap >= EAP_NR_MCU_REBOOT_GAP_MS) {
      eapNrWakeConfirmPending = true;
    } else if (eapNrWakeConfirmPending && gap <= EAP_NR_STOCK_FRESH_MS) {
      eapNrWakeConfirmPending = false;
      eapNrArmedMs = stamp;
      eapNrBurst = 0;
    }
  } else {
    eapNrWakeConfirmPending = false;
  }
  eapNrAwaitStock=false;
  // 盲窗保持期内继续 boot-prime（车已醒、总线活跃），不因看到第一帧原厂 0x331 就立刻让位。
  if (eapNrBlindHoldMs && (int32_t)(stamp - eapNrBlindHoldMs) < 0) {
    // keep boot-prime
  } else {
    eapNrStockMs=stamp;
  }
  uint8_t patched[8] = {};
  for (uint8_t i = 0; i < dlc; i++) patched[i] = data[i];
  portENTER_CRITICAL(&serviceSettingsMux);
  const uint8_t mode = chinaRestoreMode;
  const bool persist = chinaRestoreEnabled && eapNrEnabled;
  patched[0] = chinaRestorePatchByte0(data[0], mode);
  bool changed = (eapNrFrameLen != dlc) || !eapNrFrameValid;
  for (uint8_t i = 0; i < dlc && !changed; i++)
    if (eapNrFrame[i] != patched[i]) changed = true;
  if (changed) {
    for (uint8_t i = 0; i < dlc; i++) eapNrFrame[i] = patched[i];
    eapNrFrameLen = dlc;
    eapNrFrameValid = true;
    // Defer NVS flash write out of the Core 1 CAN RX hot path to prevent cache stalls.
    eapNrPersisted=false;
    eapNrPersistPending=persist;
  }
  portEXIT_CRITICAL(&serviceSettingsMux);
}

// Preserve the initial cached window (capped to EAP_NR_BOOT_BLIND_MS before any
// stock 0x331 is seen). After startup, traffic without a confirmed awake stock
// 0x331 stream is insufficient to extend or re-arm a session during sleep.
static bool eapNrWindowActive(uint32_t now, uint32_t rx) {
  if (activeProfileIsYl() || !rx || uint32_t(now-rx)>EAP_NR_PERIOD_MS ||
      eapNrAwaitStock || canUsbPassive() || canTxAdministrativeHold) return false;
  if (eapNrStockMs) {
    if (eapNrWakeConfirmPending) return false;
    return uint32_t(now-eapNrStockMs)<=EAP_NR_STOCK_FRESH_MS;
  }
  return !eapNrArmedMs || uint32_t(now-eapNrArmedMs)<EAP_NR_BOOT_BLIND_MS;
}

static void eapNrTick() {
  const uint32_t now=millis();
  eapNrFuseMarkStable(now);
  eapNrMaybeRearm(now);
  if (eapNrFuseTripped) return;   // 连续启动熔断：本轮彻底停手
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool active=chinaRestoreEnabled && eapNrEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  const uint32_t rx=p4CanLastRxMs[P4_CHASSIS];
  if (!active || !eapNrWindowActive(now,rx)) return;
  if (eapNrBurst >= EAP_NR_MAX_FRAMES) return;   // v20：单窗口硬上限，绝不无限造帧
  // Cold power-on: the very first CHASSIS RX tick must be able to prime the
  // cached 0x331 immediately. Requiring two distinct RX stamps here made us
  // miss the car's one-shot DAS config read right after ignition.
  if (rx!=eapNrConsumedRxMs) {
    eapNrContinuousRx=(eapNrConsumedRxMs==0u) ||
        (uint32_t(rx-eapNrConsumedRxMs)<=EAP_NR_PERIOD_MS);
    eapNrConsumedRxMs=rx;
  } else if (!eapNrContinuousRx || uint32_t(now-rx)>=EAP_NR_PERIOD_MS) return;
  const uint32_t elapsed=eapNrArmedMs ? uint32_t(now-eapNrArmedMs) : 0u;
  const bool bootPriming = (eapNrStockMs == 0u);
  const bool parkedFast = gateParked || bootPriming;
  const uint32_t periodMs = (elapsed < EAP_NR_FAST_WINDOW_MS || parkedFast)
      ? EAP_NR_FAST_PERIOD_MS : EAP_NR_PERIOD_MS;
  if (eapNrAttemptMs && uint32_t(now-eapNrAttemptMs)<periodMs) return;
  // Throttle failed attempts too, including lock contention and TX backpressure.
  eapNrAttemptMs=now;

  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(2)) != pdTRUE) {
    eapNrReplayBusy++;   // another injector holds the barrier; yield, retry next tick
    return;
  }
  do {
    if (!eapNrWindowActive(millis(),rx) || !chinaRestoreEnabled || !eapNrEnabled ||
        !p4CanOnline[P4_CHASSIS] || !p4CanHandles[P4_CHASSIS] ||
        canTxBarrierState.epoch == 0u) break;
    // During cold boot prime, 0x331 keeps highest TX priority (community
    // 3.35.3.3: wake phase drops non-summon congestion shedding).
    if (!bootPriming && p4CanBusB() == P4_CHASSIS && !twaiNonSummonAdmissionOpen()) break;
    if (eapNrArmedMs == 0u) eapNrArmedMs = now ? now : 1u;
    if (!eapNrFrameValid) { eapNrReplaySkip++; break; }

    const esp_err_t err = eapNrTransmitChassisDirect(pdMS_TO_TICKS(2));
    eapNrLastErr = (int16_t)err;
    if (err == ESP_ERR_TIMEOUT) { eapNrReplayBusy++; break; }
    eapNrLastReplayMs = now ? now : 1u;
    if (eapNrBurst < 65535u) eapNrBurst++;
    if (err == ESP_OK) {
      if (!eapNrBootPrimeOk) {
        const int64_t duration=esp_timer_get_time()-eapNrStartUs;
        if (duration>0 && duration<=UINT32_MAX) {
          uBootPrimeUs=(uint32_t)duration;
          __atomic_store_n(&uBootPrimeRecorded,true,__ATOMIC_RELEASE);
        }
        eapNrBootPrimeOk=true;
      }
      eapNrReplayOk++;
    } else eapNrReplayFail++;
  } while (0);
  xSemaphoreGive(canTxBarrierMutex);
}

static void eapNrStatsAppend(String &json) {
  uint8_t frameCopy[8] = {};
  uint8_t frameLen = 0;
  bool frameValid = false;
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool on = eapNrEnabled;
  const bool prereq = chinaRestoreEnabled;
  frameValid = eapNrFrameValid;
  frameLen = eapNrFrameLen;
  if (frameValid && frameLen >= 1u && frameLen <= 8u) memcpy(frameCopy, eapNrFrame, frameLen);
  portEXIT_CRITICAL(&serviceSettingsMux);
  const uint32_t now = (uint32_t)millis();
  const bool stockFresh = eapNrStockMs != 0 &&
      (uint32_t)(now - eapNrStockMs) <= EAP_NR_STOCK_FRESH_MS;
  const bool windowActive=eapNrWindowActive(now,p4CanLastRxMs[P4_CHASSIS]);

  uint8_t gate = 0u;
  const char *gateName = "off";
  if (!on || !prereq || activeProfileIsYl() || !frameValid) {
    gate = 0u; gateName = "off";
  } else if (windowActive) {
    if (eapNrStockMs != 0u) { gate = 1u; gateName = "stock"; }
    else { gate = 2u; gateName = "boot_prime"; }
  } else {
    gate = 3u; gateName = "sleep_blocked";
  }

  const char *state = "off";
  if (!on) state = "off";
  else if (!prereq) state = "prereq";
  else if (!frameValid) state = "wait_first";
  else if (!windowActive) state = "done";
  else state = "replaying";

  json += ",\"eap\":{\"enabled\":";
  json += on ? "true" : "false";
  json += ",\"prereq\":";
  json += prereq ? "true" : "false";
  json += ",\"state\":\""; json += state;
  json += "\",\"gate\":"; json += String((unsigned)gate);
  json += ",\"gateName\":\""; json += gateName;
  json += "\",\"cacheValid\":";
  json += frameValid ? "true" : "false";
  json += ",\"cacheLen\":"; json += String((unsigned)frameLen);
  json += ",\"cacheHex\":\"";
  if (frameValid && frameLen <= 8u) {
    for (uint8_t i = 0; i < frameLen; i++) {
      char b[3]; snprintf(b, sizeof(b), "%02X", frameCopy[i]); json += b;
    }
  }
  json += "\",\"stockRx\":"; json += String((unsigned long)eapNrStockRx);
  json += ",\"stockFresh\":"; json += stockFresh ? "true" : "false";
  json += ",\"bootPrimeOk\":"; json += eapNrBootPrimeOk ? "true" : "false";
  json += ",\"bootPrimeFrames\":"; json += String((unsigned long)eapNrBootPrimeOkCount);
  json += ",\"windowActive\":"; json += windowActive ? "true" : "false";
  json += ",\"replayOk\":"; json += String((unsigned long)eapNrReplayOk);
  json += ",\"replayFail\":"; json += String((unsigned long)eapNrReplayFail);
  json += ",\"replayBusy\":"; json += String((unsigned long)eapNrReplayBusy);
  json += ",\"replaySkip\":"; json += String((unsigned long)eapNrReplaySkip);
  json += ",\"burst\":"; json += String((unsigned)eapNrBurst);
  json += ",\"maxFrames\":"; json += String((unsigned)EAP_NR_MAX_FRAMES);
  json += ",\"wakeRearms\":"; json += String((unsigned long)eapNrWakeRearms);
  json += ",\"rearms\":"; json += String((unsigned long)eapNrRearms);
  json += ",\"fuseTripped\":"; json += eapNrFuseTripped ? "true" : "false";
  json += ",\"fuseStreak\":"; json += String((unsigned long)eapNrFuseStreak);
  json += ",\"lastErr\":"; json += String((int)eapNrLastErr);
  json += ",\"lastErrName\":\"";
  switch ((uint16_t)eapNrLastErr) {
    case 0: json += "OK"; break;
    case 0x107: json += "TX-busy"; break;
    case 0x103: json += "gate-closed"; break;
    case 0x10B: json += "send-failed"; break;
    default: json += "other"; break;
  }
  json += "\",\"epoch\":\""; json += canTxEpochSnapshot() ? "live" : "boot";
  json += "\"}";
}
