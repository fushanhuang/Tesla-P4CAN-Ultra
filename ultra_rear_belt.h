#pragma once
// ─────────────────────────────────────────────────────────────
// 后排安全带提醒屏蔽 —— 0x3C2 VCLEFT_switchStatus mux0 读改写（CAN 注入）
//
// 【实现依据 v09 / 2026-12-20 — 由用户实测反馈驱动的方向性修正】
//   v04~v08 本模块走 TSL/飞凡 BLE 配置块 rearBuckle（byte34 bit3，0xAB 读 / 0xA3 写），
//   但本板卡不是那个 BLE 设备，transport=local-only、canInjection=false，
//   用户上车实测「开了还是会提醒」——空壳功能，已废弃该路径。
//
//   【线上证据 A】IlikePeace/P4CAN-ProMax README 明确列出：
//       「安全带提醒抑制 · Seatbelt reminder suppression」签名标注 "0x3C2 / 0x3C3"，
//       说明「副驾放重物或短距离挪车时抑制未系安全带报警；后排左/中/右放物品或
//       安装安全座椅时抑制未系报警」——即通过 CAN 读改写座椅占用/安全带位实现，
//       这正是车主手册「点击座椅图标=儿童座椅、临时禁用该座提醒」的等价效果。
//   【线上证据 B】commaai/opendbc tesla_model3_vehicle.dbc，BO_ 962 = 0x3C2
//       VCLEFT_switchStatus（8 字节，mux 在 byte0 低 2 位）：
//         VCLEFT_rearLeftBuckleSwitch   m0  52|2   (byte6 bit4-5)
//         VCLEFT_rearCenterOccupancySwitch m0 54|2 (byte6 bit6-7)
//         VCLEFT_rearLeftOccupancySwitch   m0 56|2 (byte7 bit0-1)
//         VCLEFT_rearRightOccupancySwitch  m0 58|2 (byte7 bit2-3)
//         VCLEFT_frontBuckleSwitch         m0 48|2 (byte6 bit0-1)
//         VCLEFT_frontOccupancySwitch      m0 50|2 (byte6 bit2-3)
//       2-bit 枚举：0=SNA / 1=SWITCH_OFF / 2=SWITCH_ON / 3=FAULT。
//       该帧在 DBC 中无 checksum / counter / CRC 信号（唯一 M 是 mux 选择器），
//       因此读改写后原样回显不需要重算校验，安全可行。
//
// 【本模块做什么】
//   在 BODY 总线收到原厂 0x3C2 mux0 帧时，若功能开启，按 mode 把对应座位的
//   occupancy 2-bit 从 ON(2) 改写为 OFF(1)，模拟"该座椅无人/儿童座椅"，
//   从而让车机不再对该座位触发未系安全带提醒。mux1（方向盘滚轮，被自动转向灯
//   与 TSL9 共用）完全不碰，避免功能冲突。
//     mode 0 = 仅后排左/中/右（默认，对应车主手册后排临时禁用）
//     mode 1 = 前排 + 后排（短距离挪车/放重物场景）
//   改写后通过 canTxBarrierMutex 屏障 + p4CanSendFrame 跟随原厂帧回显，
//   带 freshness(<=100ms) / epoch / 总线就绪 / USB 被动 / 管理保持 门控，
//   与 chinaRestoreEcho / sruObserve 同一安全框架。
//
// 【诚实边界】
//   位域来自 A 级 DBC； ProMax 声称覆盖 0x3C2/0x3C3，本固件只有 0x3C2 的
//   后排三个 occupancy + 左后 buckle 有 DBC 定义，故先实现这些已确证位。
//   不同年款/固件布局可能不同，需实车核对；API 如实报告 transport / 位字段 /
//   TX 计数，便于面板诊断是否真正发出。
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define URB_NVS_NS          "features"
#define URB_KEY_ON          "rearBeltOff"
#define URB_KEY_MODE        "rearBeltMode"

// 0x3C2 帧与位布局
static constexpr uint32_t URB_FRAME_ID        = 0x3C2u;
static constexpr uint8_t  URB_MUX0            = 0u;
static constexpr uint8_t  URB_DLC             = 8u;

// 2-bit switch 枚举（opendbc VAL_ 962）
static constexpr uint8_t  URB_SW_SNA          = 0u;
static constexpr uint8_t  URB_SW_OFF          = 1u;
static constexpr uint8_t  URB_SW_ON           = 2u;
static constexpr uint8_t  URB_SW_FAULT        = 3u;

// 位起始（bit index，readBitsLE/writeBitsLE 语义）
static constexpr int URB_FL_BUCKLE_BIT    = 48; // frontBuckleSwitch
static constexpr int URB_FR_OCC_BIT       = 50; // frontOccupancySwitch（DBC 无前排右独立 buckle，用占位近似）
static constexpr int URB_RL_BUCKLE_BIT    = 52; // rearLeftBuckleSwitch
static constexpr int URB_RC_OCC_BIT       = 54; // rearCenterOccupancySwitch
static constexpr int URB_RL_OCC_BIT       = 56; // rearLeftOccupancySwitch
static constexpr int URB_RR_OCC_BIT       = 58; // rearRightOccupancySwitch

static portMUX_TYPE       urbMux               = portMUX_INITIALIZER_UNLOCKED;
static volatile bool      urbEnabled           = false;
static volatile uint8_t   urbMode              = 0u;     // 0=仅后排, 1=前排+后排
static volatile uint32_t  urbRx                = 0;      // 收到的原厂 mux0 帧数
static volatile uint32_t  urbTxOk              = 0;      // 成功回显帧数
static volatile uint32_t  urbTxFail            = 0;
static volatile uint32_t  urbBlocked           = 0;      // 被门控阻止次数
static uint8_t            urbLastStock[8]      = {};     // 最近原厂 mux0 载荷
static uint8_t            urbLastTx[8]         = {};     // 最近实际发出的改写载荷
static volatile bool      urbStockValid        = false;
static volatile bool      urbLastTxValid       = false;
static volatile uint32_t  urbStockMs           = 0;
static volatile uint32_t  urbEpoch             = 0;

static inline uint8_t urbSanitizeMode(uint8_t m) { return m <= 1u ? m : 0u; }

static inline uint8_t urbRead2(const uint8_t *data, int bit) {
  return (uint8_t)readBitsLE(data, bit, 2);
}
static inline void urbWrite2(uint8_t *data, int bit, uint8_t val) {
  writeBitsLE(data, bit, 2, (uint32_t)(val & 0x03u));
}

static void rearBeltLoad() {
  Preferences p;
  if (!p.begin(URB_NVS_NS, true)) return;
  const bool on = p.getBool(URB_KEY_ON, false);
  const uint8_t mode = urbSanitizeMode(p.getUChar(URB_KEY_MODE, 0u));
  p.end();
  portENTER_CRITICAL(&urbMux);
  urbEnabled = on;
  urbMode = mode;
  portEXIT_CRITICAL(&urbMux);
}

static bool rearBeltPersistLocked() {
  Preferences p;
  if (!p.begin(URB_NVS_NS, false)) return false;
  const bool okOn = (p.putBool(URB_KEY_ON, urbEnabled) == sizeof(bool));
  const bool okMode = (p.putUChar(URB_KEY_MODE, urbMode) == sizeof(uint8_t));
  p.end();
  return okOn && okMode;
}

static bool rearBeltSetEnabled(bool on) {
  if (activeProfileIsYl()) return false;
  portENTER_CRITICAL(&urbMux);
  urbEnabled = on;
  const bool saved = rearBeltPersistLocked();
  portEXIT_CRITICAL(&urbMux);
  return saved;
}

static bool rearBeltSetMode(uint8_t mode) {
  mode = urbSanitizeMode(mode);
  portENTER_CRITICAL(&urbMux);
  urbMode = mode;
  const bool saved = rearBeltPersistLocked();
  portEXIT_CRITICAL(&urbMux);
  return saved;
}

// 把 2-bit occupancy 从 ON 改成 OFF（模拟座椅无人/儿童座椅），返回是否改动。
static inline bool urbClearOccupancy(uint8_t *data, int bit) {
  const uint8_t v = urbRead2(data, bit);
  if (v == URB_SW_ON) { urbWrite2(data, bit, URB_SW_OFF); return true; }
  return false;
}

// 在 BODY 总线收到原厂 0x3C2 mux0 时调用：读改写并跟随回显。
static void rearBeltObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                            const uint8_t *data, uint32_t epoch, uint32_t ms) {
  (void)epoch;
  if (!data || dlc < URB_DLC || bus != P4_BODY || id != URB_FRAME_ID) return;
  if ((data[0] & 0x03u) != URB_MUX0) return;   // 只处理 mux0，mux1 归自动转向灯/TSL9

  bool enabled, changed = false;
  uint8_t mode;
  portENTER_CRITICAL(&urbMux);
  enabled = urbEnabled; mode = urbMode;
  portEXIT_CRITICAL(&urbMux);

  // 记录原厂帧（供面板诊断）
  portENTER_CRITICAL(&urbMux);
  memcpy(urbLastStock, data, URB_DLC);
  urbStockValid = true;
  urbStockMs = ms ? ms : 1u;
  urbEpoch = epoch;
  urbRx++;
  portEXIT_CRITICAL(&urbMux);

  // 上游 v3.48.x 离车泊入（ultra_away_park.h）也会伪装 0x3C2 在座/安全带位，
  // 激活期间必须让位，避免两处对同一帧读改写互相打架。
  if (!enabled || activeProfileIsYl() || ultraAwayParkIsActive()) return;

  uint8_t patched[URB_DLC];
  memcpy(patched, data, URB_DLC);
  // 后排三个占用位：ON(有人) -> OFF(无人)，模拟"儿童座椅/放物品"抑制提醒
  changed |= urbClearOccupancy(patched, URB_RL_OCC_BIT);
  changed |= urbClearOccupancy(patched, URB_RC_OCC_BIT);
  changed |= urbClearOccupancy(patched, URB_RR_OCC_BIT);
  if (mode == 1u) {
    // 前排+后排模式：前排占位也清掉（短距离挪车场景）
    changed |= urbClearOccupancy(patched, URB_FR_OCC_BIT);
  }
  if (!changed) return;   // 原厂已全为 OFF/SNA，无需注入

  // 与 chinaRestoreEcho 同一安全框架：屏障 + freshness + epoch + 就绪门控
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(2)) != pdTRUE) {
    portENTER_CRITICAL(&urbMux); urbBlocked++; portEXIT_CRITICAL(&urbMux);
    return;
  }
  bool sent = false;
  do {
    // [v17] 与上游 v3.48.0 chinaRestoreEcho 一致：只要求 BODY 在线，
    // 不被 P 挡部分唤醒时休眠的 PARTY 总线阻塞。
    if (canTxAdministrativeHold || canUsbPassive() ||
        !p4CanHandles[P4_BODY] || !p4CanOnline[P4_BODY]) break;
    if (epoch == 0u || epoch != canTxBarrierState.epoch) break;
    if ((uint32_t)((uint32_t)millis() - ms) > 100u) break;
    if (bus == p4CanBusB() && !twaiNonSummonAdmissionOpen()) break;

    CanFrame out;
    out.bus = bus; out.can_id = id; out.can_dlc = URB_DLC;
    memcpy(out.data, patched, URB_DLC);
    // 跟随原厂帧连续发 2 帧，提高车机采样命中率（同 chinaRestoreEcho 策略）
    const esp_err_t e1 = p4CanSendFrame(&out);
    const esp_err_t e2 = p4CanSendFrame(&out);
    sent = (e1 == ESP_OK) || (e2 == ESP_OK);
    portENTER_CRITICAL(&urbMux);
    if (e1 == ESP_OK) urbTxOk++; else urbTxFail++;
    if (e2 == ESP_OK) urbTxOk++; else urbTxFail++;
    portEXIT_CRITICAL(&urbMux);
  } while (0);
  xSemaphoreGive(canTxBarrierMutex);

  if (sent) {
    portENTER_CRITICAL(&urbMux);
    memcpy(urbLastTx, patched, URB_DLC);
    urbLastTxValid = true;
    portEXIT_CRITICAL(&urbMux);
  } else {
    portENTER_CRITICAL(&urbMux); urbBlocked++; portEXIT_CRITICAL(&urbMux);
  }
}

// 保留调用点兼容：CAN 注入随原厂帧在 observe 中完成，无需周期心跳。
static void rearBeltTick() { /* CAN read-modify-write happens in rearBeltObserve() */ }

static String rearBeltStatsJson() {
  const bool supported = !activeProfileIsYl();
  bool enabled = false, stockValid = false, lastTxValid = false;
  uint8_t mode = 0;
  uint8_t stock[URB_DLC] = {}, lastTx[URB_DLC] = {};
  uint32_t rx = 0, txOk = 0, txFail = 0, blocked = 0, age = 0, epoch = 0;
  portENTER_CRITICAL(&urbMux);
  enabled = urbEnabled; mode = urbMode;
  stockValid = urbStockValid; lastTxValid = urbLastTxValid;
  memcpy(stock, urbLastStock, URB_DLC);
  memcpy(lastTx, urbLastTx, URB_DLC);
  rx = urbRx; txOk = urbTxOk; txFail = urbTxFail; blocked = urbBlocked;
  epoch = urbEpoch;
  if (stockValid) age = (uint32_t)millis() - urbStockMs;
  portEXIT_CRITICAL(&urbMux);

  // 当前原厂占用位（诊断）
  const uint8_t rlOcc = stockValid ? urbRead2(stock, URB_RL_OCC_BIT) : URB_SW_SNA;
  const uint8_t rcOcc = stockValid ? urbRead2(stock, URB_RC_OCC_BIT) : URB_SW_SNA;
  const uint8_t rrOcc = stockValid ? urbRead2(stock, URB_RR_OCC_BIT) : URB_SW_SNA;
  const uint8_t rlBuckle = stockValid ? urbRead2(stock, URB_RL_BUCKLE_BIT) : URB_SW_SNA;

  String stockHex, txHex;
  stockHex.reserve(2u * URB_DLC);
  txHex.reserve(2u * URB_DLC);
  static const char hexDigits[] = "0123456789ABCDEF";
  for (uint8_t i = 0; i < URB_DLC; i++) {
    stockHex += hexDigits[stock[i] >> 4]; stockHex += hexDigits[stock[i] & 0x0Fu];
    if (lastTxValid) { txHex += hexDigits[lastTx[i] >> 4]; txHex += hexDigits[lastTx[i] & 0x0Fu]; }
  }

  const char *state = !supported ? "unsupported"
                    : !enabled ? "off"
                    : stockValid ? "armed" : "waiting-stock";
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("supported", supported);
  jw.boolean("enabled", enabled && supported);
  jw.string("state", state);
  jw.u32("mode", mode);
  jw.string("modeName", mode == 0u ? "rear only" : "front + rear");
  // 位字段（A 级 DBC）
  jw.string("frame", "0x3C2 VCLEFT_switchStatus mux0 (BODY)");
  jw.string("bitField", "rearLeft occ bit56/57, rearCenter occ bit54/55, rearRight occ bit58/59 (2-bit: 1=OFF)");
  jw.u32("rearLeftOccupancy", rlOcc);
  jw.u32("rearCenterOccupancy", rcOcc);
  jw.u32("rearRightOccupancy", rrOcc);
  jw.u32("rearLeftBuckle", rlBuckle);
  // 传输层：真实 CAN 注入
  jw.string("transport", "can-0x3C2-mux0");
  jw.boolean("canInjection", true);
  jw.boolean("needsTslDongle", false);
  jw.string("protocol", "read-modify-rewrite 0x3C2 occupancy ON->OFF (mimics child-seat icon tap)");
  jw.string("evidence", "A (opendbc DBC 962) + ProMax seatbelt suppression 0x3C2/0x3C3");
  jw.u32("stockRx", rx);
  jw.boolean("stockFresh", stockValid && age <= 5000u);
  jw.u32("stockAgeMs", age);
  jw.u32("txOk", txOk);
  jw.u32("txFail", txFail);
  jw.u32("blocked", blocked);
  jw.u32("epoch", epoch);
  jw.string("stockFrameHex", stockHex);
  jw.string("txFrameHex", lastTxValid ? txHex : String("-"));
  jw.finish();
  return json;
}
