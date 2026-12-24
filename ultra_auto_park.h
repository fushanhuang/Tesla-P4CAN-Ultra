#pragma once
// ─────────────────────────────────────────────────────────────
// 离车泊入辅助 —— 真实 Autopark 状态检测 + 注入门控
//
// 【重要·实现依据修正 2026-12-17】
// 之前本模块宣称「0x331 泊车档位解锁 = 离车泊入」，是自行推测。线上查证：
//
//   hypery11/flipper-tesla-fsd  fsd_logic/fsd_autopark.h (#180 / #176)：
//     DAS_autopilotState (0x39B HW3/HW4 Highland, 0x399 legacy/旧 HW3)
//       byte0 低 4 位: 0 DISABLED, 1 UNAVAILABLE, 2 AVAILABLE,
//                     3 ACTIVE_NOMINAL, 4 ACTIVE_RESTRICTED,
//                     5 ACTIVE_NAV, 6 ACTIVE_FSD(泊车运行态),
//                     8 ABORTING, 9 ABORTED, 14 FAULT, 15 SNA
//       byte3: bit0 DAS_autoparkReady(找到车位/P 图标),
//              bit1 DAS_autoParked, bit2 DAS_autoparkWaitingForBrake
//     车机 Autopark 运行时注入会触发 AEB/牵引力/稳定/能量回收警告，
//     因此真实实现是「检测到 Autopark episode 后暂停所有注入」。
//     关键教训：autoparkReady 单独不能开门控（低速经过路边车位会抖动），
//     必须靠 maneuver bit(autoParked / waitingForBrake) 或 6 从 <=2 的跳变。
//
//   sandey2024/P4can-unlock-more docs/FEATURES.md：
//     a4g「Autopark 拦截」= 泊车时暂停模块注入（证据 B），与本门控一致；
//     a3b「EU 召唤解锁」映射本固件已有 r79 策略（0x3FD mux1 bit19 清 / bit47 置）；
//     d4d「自动强驻车」是 TSL 配置位 autoParkBrake(byte24 bit4)，非 CAN 注入。
//
// 【本模块提供什么】
//   1. 解析 0x399 / 0x39B 的 byte0/byte3，检测真实 Autopark episode；
//   2. episode 期间给出注入门控 autoParkInjectionPaused()，本模块 0x331 回显
//      与新功能注入遵守该门控（不臆造泊车路径/转向/制动指令）；
//   3. 保留 0x331 chinaRestore 0x1B 作为「召唤/TLSSC 配置解锁」辅助（已验证），
//      但不再宣称它能自行完成离车泊入；
//   4. 明确：泊车动作由车机 APA 控制器执行，本模块只做解锁 + 安全门控 + 诊断。
//
// 【诚实边界】不同年款 DAS 帧 ID 可能为 0x399 或 0x39B，两者都监听；
//   位域来自第三方逆向（B/A 级），必须实车抓包确认。本模块不会在门控打开时
//   发送任何可能影响泊车的报文。
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define UAP_NVS_NS        "features"
#define UAP_KEY_ON        "autoParkOn"
#define UAP_DAS_ID_LEGACY 0x399u    // 921, legacy / 旧 HW3
#define UAP_DAS_ID_HW4    0x39Bu    // 923, HW4 / Highland HW3

// DAS_autopilotState (byte0 low nibble)
static constexpr uint8_t UAP_DAS_DISABLED      = 0u;
static constexpr uint8_t UAP_DAS_UNAVAILABLE   = 1u;
static constexpr uint8_t UAP_DAS_AVAILABLE     = 2u;
static constexpr uint8_t UAP_DAS_ACTIVE_NOM    = 3u;
static constexpr uint8_t UAP_DAS_ACTIVE_RESTR  = 4u;
static constexpr uint8_t UAP_DAS_ACTIVE_NAV    = 5u;
static constexpr uint8_t UAP_DAS_ACTIVE_FSD    = 6u;
static constexpr uint8_t UAP_DAS_ABORTING      = 8u;
static constexpr uint8_t UAP_DAS_ABORTED       = 9u;

// DAS_autopark bits (byte3)
static constexpr uint8_t UAP_AP_READY          = 0x01u; // autoparkReady (P icon)
static constexpr uint8_t UAP_AP_PARKED         = 0x02u; // autoParked (maneuver)
static constexpr uint8_t UAP_AP_WAIT_BRAKE     = 0x04u; // waitingForBrake (maneuver)

// episode 释放速度阈值（kph，×100）
static constexpr int32_t UAP_RELEASE_KPH_X100         = 2000; // 有 maneuver 证据
static constexpr int32_t UAP_RELEASE_NO_EVIDENCE_X100 = 1200; // 仅边沿推断
static constexpr uint32_t UAP_SPEED_FRESH_MS          = 1000u;

static portMUX_TYPE       uapMux                 = portMUX_INITIALIZER_UNLOCKED;
static volatile bool      uapEnabled             = false;
static volatile bool      uapDasValid            = false;
static volatile uint8_t   uapDasState            = 0xFFu;
static volatile uint8_t   uapDasBits             = 0u;
static volatile uint32_t  uapDasMs               = 0;
static volatile bool      uapEpisode             = false;
static volatile bool      uapEpisodeEvidence     = false;
static volatile uint32_t  uapEpisodeStartMs      = 0;
static volatile uint32_t  uapGateMs              = 0;
static volatile uint32_t  uapDasRx               = 0;
static volatile uint32_t  uap331Rx               = 0;
static volatile uint32_t  uap331Modified         = 0;
static volatile uint32_t  uapLastMs              = 0;
static volatile bool      uapReady               = false;
static volatile uint32_t  uapGateClosedCount     = 0;

static void autoParkLoad() {
  Preferences p;
  if (!p.begin(UAP_NVS_NS, true)) return;
  const bool on = p.getBool(UAP_KEY_ON, false);
  p.end();
  portENTER_CRITICAL(&uapMux);
  uapEnabled = on;
  portEXIT_CRITICAL(&uapMux);
}

static bool autoParkSetEnabled(bool on) {
  if (activeProfileIsYl()) return false;
  if (!canTxBarrierMutex ||
      xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
  Preferences p;
  bool saved = false;
  if (p.begin(UAP_NVS_NS, false)) {
    saved = (p.putBool(UAP_KEY_ON, on) == sizeof(bool));
    p.end();
  }
  if (saved) {
    portENTER_CRITICAL(&uapMux);
    uapEnabled = on;
    portEXIT_CRITICAL(&uapMux);
    // 开启时确保召唤/TLSSC 配置前提开启；泊车动作仍由车机完成。
    if (on) {
      (void)serviceSettingsSetRestore(true);
      (void)eapNrSetEnabled(true);
    }
  }
  xSemaphoreGive(canTxBarrierMutex);
  return saved;
}

// 供其他新功能注入点查询：Autopark episode 期间应暂停注入。
static inline bool autoParkInjectionPaused() {
  return uapEnabled && uapEpisode;
}

static inline bool uapIsEngagedState(uint8_t s) {
  return s >= UAP_DAS_ACTIVE_NOM && s <= UAP_DAS_ACTIVE_FSD;
}

static inline bool uapIsManeuverBit(uint8_t bits) {
  return (bits & (UAP_AP_PARKED | UAP_AP_WAIT_BRAKE)) != 0u;
}

// 解析 0x399 / 0x39B 的 DAS 状态与 autopark 位，并维护 episode 状态机。
static void autoParkObserveDas(uint8_t bus, uint32_t id, uint8_t dlc,
                               const uint8_t *data, uint32_t epoch, uint32_t ms) {
  (void)bus; (void)epoch;
  if (!data || dlc < 4u) return;
  if (id != UAP_DAS_ID_LEGACY && id != UAP_DAS_ID_HW4) return;
  const uint8_t state = (uint8_t)(data[0] & 0x0Fu);
  const uint8_t bits = data[3];
  const uint32_t now = ms ? ms : (uint32_t)millis();

  portENTER_CRITICAL(&uapMux);
  uapDasRx++;
  const uint8_t prev = uapDasValid ? uapDasState : UAP_DAS_DISABLED;
  const bool maneuver = uapIsManeuverBit(bits);
  const bool enabled = uapEnabled;

  // 新鲜车速（0x257 DI_vehicleSpeed，经 nagCtx 解码，单位 kph×100）
  bool speedValid = nagCtx.vehicleSpeedValid &&
      ((uint32_t)((uint32_t)millis() - nagCtx.lastVehicleSpeedMs) <= UAP_SPEED_FRESH_MS);
  int32_t speedX100 = speedValid ? nagPartySpeedKphX100Pure(nagCtx.vehicleSpeedRaw) : -1;
  speedValid = speedValid && speedX100 >= 0 && speedX100 <= 28496; // 排除 SNA 4095
  const bool standstill = !speedValid || speedX100 <= 800; // <=8 kph

  bool episode = uapEpisode;
  bool evidence = uapEpisodeEvidence;

  if (!uapEpisode) {
    // 进入 6：从 <=2 且静止 跳入，或出现 maneuver bit → 开 episode。
    // autoparkReady(bit0) 单独不触发，避免市区低速经过车位误开。
    if (state == UAP_DAS_ACTIVE_FSD && standstill &&
        ((prev <= UAP_DAS_AVAILABLE && uapDasValid) || maneuver)) {
      episode = true;
      evidence = maneuver;
      uapEpisodeStartMs = now;
    }
  } else {
    // 结束条件：明确的非 engaged 状态，或速度超过阈值。
    const bool aborted = (state == UAP_DAS_ABORTING || state == UAP_DAS_ABORTED ||
                          state == UAP_DAS_DISABLED || state == UAP_DAS_UNAVAILABLE);
    const int32_t release = evidence ? UAP_RELEASE_KPH_X100
                                     : UAP_RELEASE_NO_EVIDENCE_X100;
    const bool tooFast = speedValid && speedX100 > release;
    // 期间见到 maneuver bit 即升级为有证据 episode。
    if (maneuver) evidence = true;
    if (aborted || tooFast) {
      episode = false;
      evidence = false;
    }
  }

  uapDasState = state;
  uapDasBits = bits;
  uapDasValid = true;
  uapDasMs = now;
  const bool wasEpisode = uapEpisode;
  uapEpisode = episode;
  uapEpisodeEvidence = evidence;
  if (episode && !wasEpisode) uapGateMs = now;
  if (enabled && episode && !wasEpisode) uapGateClosedCount++;
  portEXIT_CRITICAL(&uapMux);
}

// 观测 0x331：仅在泊车门控关闭时按 0x1B 模式回显，强化召唤/TLSSC 配置解锁。
static void autoParkObserve331(uint8_t bus, uint32_t id, uint8_t dlc,
                               const uint8_t *data, uint32_t epoch, uint32_t ms) {
  if (!data || bus != P4_CHASSIS || id != 0x331u || dlc < 1u || dlc > 8u) return;
  portENTER_CRITICAL(&uapMux);
  uap331Rx++;
  const bool enabled = uapEnabled;
  const bool paused = uapEpisode;
  portEXIT_CRITICAL(&uapMux);
  if (!enabled || activeProfileIsYl() || paused) return; // 泊车期间不注入

  uint8_t patched[8] = {};
  memcpy(patched, data, dlc);
  patched[0] = chinaRestorePatchByte0(data[0], CHINA_RESTORE_MODE_0X1B);

  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
  if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
      epoch != 0u && epoch == canTxBarrierState.epoch &&
      (uint32_t)((uint32_t)millis() - ms) <= 100u &&
      (bus != p4CanBusB() || twaiNonSummonAdmissionOpen()) &&
      !autoParkInjectionPaused()) {
    CanFrame out = {};
    out.bus = bus; out.can_id = 0x331u; out.can_dlc = dlc;
    memcpy(out.data, patched, dlc);
    if (p4CanSendFrame(&out) == ESP_OK) {
      portENTER_CRITICAL(&uapMux);
      uap331Modified++;
      uapLastMs = ms;
      portEXIT_CRITICAL(&uapMux);
    }
  }
  xSemaphoreGive(canTxBarrierMutex);
}

// 刷新「泊车/召唤前提ready」：P 挡 + 静止。
static void autoParkRefreshReady() {
  bool ready = false;
  if (!activeProfileIsYl()) {
    const int8_t g = gear118State;   // vehicle_logic.h: 1=P, 0=R/N/D, -1=invalid
    const bool parked = (g == 1);
    const bool speedValid = nagCtx.vehicleSpeedValid &&
        ((uint32_t)millis() - nagCtx.lastVehicleSpeedMs) <= 500u;
    const int32_t speedX100 = speedValid ? nagPartySpeedKphX100Pure(nagCtx.vehicleSpeedRaw) : -1;
    const bool stopped = !speedValid || (speedX100 >= 0 && speedX100 <= 100); // <=1.0 km/h
    ready = parked && stopped;
  }
  portENTER_CRITICAL(&uapMux);
  uapReady = ready;
  portEXIT_CRITICAL(&uapMux);
}

static String autoParkStatsJson() {
  const bool supported = !activeProfileIsYl();
  bool enabled = false, ready = false, dasValid = false, episode = false, evidence = false;
  uint8_t dasState = 0xFFu, dasBits = 0u;
  uint32_t dasRx = 0, rx331 = 0, modified = 0, lastMs = 0;
  uint32_t episodeMs = 0, gateMs = 0, gateCount = 0, dasAge = 0;
  portENTER_CRITICAL(&uapMux);
  enabled = uapEnabled; ready = uapReady; dasValid = uapDasValid;
  episode = uapEpisode; evidence = uapEpisodeEvidence;
  dasState = uapDasState; dasBits = uapDasBits;
  dasRx = uapDasRx; rx331 = uap331Rx; modified = uap331Modified; lastMs = uapLastMs;
  episodeMs = uapEpisodeStartMs; gateMs = uapGateMs; gateCount = uapGateClosedCount;
  if (dasValid) dasAge = (uint32_t)millis() - uapDasMs;
  portEXIT_CRITICAL(&uapMux);

  const bool paused = enabled && episode;
  const char *state = !supported ? "unsupported" : !enabled ? "off"
                    : paused ? "autopark-paused"
                    : (dasValid && dasState == UAP_DAS_ACTIVE_FSD) ? "das-fsd"
                    : (ready ? "ready" : "standby");
  const char *dasName = !dasValid ? "unknown"
      : dasState == 0u ? "DISABLED" : dasState == 1u ? "UNAVAILABLE"
      : dasState == 2u ? "AVAILABLE" : dasState == 3u ? "ACTIVE_NOMINAL"
      : dasState == 4u ? "ACTIVE_RESTRICTED" : dasState == 5u ? "ACTIVE_NAV"
      : dasState == 6u ? "ACTIVE_FSD/AUTOPARK" : dasState == 8u ? "ABORTING"
      : dasState == 9u ? "ABORTED" : dasState == 14u ? "FAULT" : "SNA";

  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("supported", supported);
  jw.boolean("enabled", enabled && supported);
  jw.string("state", state);
  jw.boolean("ready", ready && enabled && supported);
  jw.boolean("autoparkEpisode", episode && enabled);
  jw.boolean("injectionPaused", paused);
  jw.boolean("maneuverEvidence", evidence);
  jw.boolean("dasValid", dasValid);
  jw.u32("dasState", dasValid ? dasState : 255u);
  jw.string("dasStateName", dasName);
  jw.boolean("autoparkReady", dasValid && ((dasBits & UAP_AP_READY) != 0u));
  jw.boolean("autoParked", dasValid && ((dasBits & UAP_AP_PARKED) != 0u));
  jw.boolean("waitingForBrake", dasValid && ((dasBits & UAP_AP_WAIT_BRAKE) != 0u));
  jw.boolean("dasFresh", dasValid && dasAge <= 1000u);
  jw.u32("dasAgeMs", dasAge);
  jw.u32("dasRx", dasRx);
  jw.u32("episodeStartMs", episodeMs);
  jw.u32("gateMs", gateMs);
  jw.u32("gateClosedCount", gateCount);
  jw.u32("rx331", rx331);
  jw.u32("patched331", modified);
  jw.u32("last331Ms", lastMs);
  jw.string("dasIds", "0x399 (legacy), 0x39B (HW4/Highland)");
  jw.string("scope", "unlock + injection gate only; vehicle APA performs the park");
  jw.finish();
  return json;
}
