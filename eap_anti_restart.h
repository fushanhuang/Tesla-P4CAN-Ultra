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

static volatile bool     eapNrBootPrimeDone = false;
static volatile uint32_t eapNrBootPrimeOkCount = 0;

static uint8_t eapNrBootPrimeApply(bool restoreOn, bool nrOn,
                                   bool frameValid, uint8_t frameLen,
                                   const uint8_t *frame) {
  if (eapNrBootPrimeDone) return 0u;
  eapNrBootPrimeDone = true;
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
    if (gap >= EAP_NR_MCU_REBOOT_GAP_MS) {
      eapNrWakeConfirmPending = true;
    } else if (eapNrWakeConfirmPending && gap <= EAP_NR_STOCK_FRESH_MS) {
      eapNrWakeConfirmPending = false;
      eapNrArmedMs = stamp;
      eapNrBurst = 0;
    }
  } else {
    eapNrWakeConfirmPending = false;
  }
  eapNrStockMs=stamp;
  eapNrAwaitStock=false;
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
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool active=chinaRestoreEnabled && eapNrEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  const uint32_t now=millis();
  const uint32_t rx=p4CanLastRxMs[P4_CHASSIS];
  if (!active || !eapNrWindowActive(now,rx)) return;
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
