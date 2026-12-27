// P4-CAN Universal v3.35.0 - Model 3/Y / Model YL firmware

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <nvs_flash.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <freertos/semphr.h>
#include <Update.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>
#include <BLESecurity.h>
#if defined(CONFIG_BLUEDROID_ENABLED)
#include <esp_gap_ble_api.h>
#elif defined(CONFIG_NIMBLE_ENABLED)
#include <host/ble_gap.h>
#include <host/ble_store.h>
#include <nimble/nimble_port.h>
#endif
#include "driver/twai.h"
#include "pin_config.h"

#ifndef P4CAN_SERIAL_DIAGNOSTICS
#define P4CAN_SERIAL_DIAGNOSTICS 0
#endif
#include "serial_diag.h"
#if P4CAN_SERIAL_DIAGNOSTICS
#error "USB CAN logger requires diagnostics disabled to preserve protocol framing"
#endif
#if !ARDUINO_USB_MODE || !ARDUINO_USB_CDC_ON_BOOT
#error "USB CAN logger requires Hardware CDC and JTAG with CDC on boot"
#endif
#include "index_html.h"
#include "lab_fonts.h"
#include "dashboard_icon.h"
#include "p4_twai_diag.h"
#include "p4_twai_error_decode_pure.h"
#include "can_error_hooks.h"
#include "vehicle_profile.h"
#include "r79_timing_capture.h"
#define P4_R79_TIMING_GATE_REJECTED(bus, frame, wait, result) p4R79TimingGateRejected(bus, frame, wait, result)
#define P4_R79_TIMING_GATE_REASON(bus, frame, wait, result, reason) p4R79TimingGateRejected(bus, frame, wait, result, reason, p4CanReadinessMask())
#define P4_R79_TIMING_RX(bus, frame) p4R79TimingRx(bus, frame)
#define P4_R79_TIMING_TX_BEGIN(bus, frame, wait) p4R79TimingTxBegin(bus, frame, wait, p4CanReadinessMask())
#define P4_R79_TIMING_TX_END(token, frame, result, called) p4R79TimingTxEnd(token, frame, result, called)
#include "p4_can.h"
#include "can_gpio_runtime.h"
#include "r79_timing_driver.h"
#include "esp32-hal-hosted.h"
#include "p4_network.h"
#include "summon_state_pure.h"
#include "auto_blinker_pure.h"
#include "runtime_gate_pure.h"
#include "can_task_diagnostics_pure.h"
#include "can_research_capture_pure.h"
#include "das_status_pure.h"
#include "ap_display_hold_pure.h"
#include "mode_h_pure.h"
#include "pedal_map_session_pure.h"
#include "ulc_compositor_pure.h"
#include "feature_config_migration_pure.h"
#include "can_busoff_persistence_pure.h"
#include "auto_lane_change_enable_pure.h"
#include "country_override_pure.h"
#include "nvs_keep_ble_reset_pure.h"
#include "tsl9_input_scheduler_pure.h"
#include "driver_window_lab_pure.h"
#include "preheat_pure.h"
#include "driver_monitor_capture_pure.h"
#include "r79_fixed_policy_pure.h"
#include "r79_dms_composition_pure.h"
#include "tsl9_hands_on_0x399_pure.h"
#include "fixed_point_pure.h"
#include "text_format_arduino.h"
#include "json_writer_arduino.h"

// ── 固件版本标识（v06 起）─────────────────────────────────────────────────────
// 刷入后可从三处读到完全一致的完整版本串：
//   1) 启动串口 115200 横幅   2) 面板「关于」页   3) /api/system/stats?section=system
// 构成：上游基线 + 皇也补丁序号 + 开发者 + 面板语言 + 芯片版本
//   v3.48.7-Ultra+hy-v20-huangye-zhCN-C5
// 宏值由编译脚本按变体注入（FW_BUILD_LANG / FW_BUILD_CHIP）；默认值为本地直编兜底。
// 注意：FW_VERSION 参与 fast-boot NVS blob 的 FNV1a 校验，改串会让旧快照失效一次，
//       固件会自动重建，属预期安全行为。
#define FW_UPSTREAM_VERSION "v3.48.7-Ultra"
#define FW_STR_(x) #x
#define FW_XSTR(x) FW_STR_(x)
#ifndef FW_PATCH_LEVEL
#define FW_PATCH_LEVEL hy-v20
#endif
#ifndef FW_DEVELOPER
#define FW_DEVELOPER huangye
#endif
#ifndef FW_BUILD_LANG
#define FW_BUILD_LANG zhCN
#endif
#ifndef FW_BUILD_CHIP
#define FW_BUILD_CHIP C5
#endif
#define FW_VERSION FW_UPSTREAM_VERSION "+" FW_XSTR(FW_PATCH_LEVEL) "-" FW_XSTR(FW_DEVELOPER) "-" FW_XSTR(FW_BUILD_LANG) "-" FW_XSTR(FW_BUILD_CHIP)
#define FW_BUILD_DATE __DATE__ " " __TIME__

#include "continuous_ap_fsm_pure.h"
#include "p4can_core_state.h"
#include "p4can_forward.h"
#include "can_usb_logger.h"
#include "can_research_capture.h"
#include "driver_monitor_capture.h"
#include "s3xy_ble.h"
#include "can_core.h"
#include "can_busoff_persistence.h"
#include "vehicle_logic.h"
#include "automatic_shift/gear_shift_runtime.h"
#include "continuous_ap_runtime.h"
#include "preheat_runtime.h"
#include "lighting/lighting_runtime.h"
#include "ultra_hud_drag.h"
#include "ultra_wink_wiper.h"
#include "ultra_away_park.h"
#include "ultra_rear_belt.h"      // 后排安全带提醒屏蔽（0x3C2 mux0 占用位读改写，模拟儿童座椅图标）
#include "ultra_fast_boot.h"
#include "ultra_storage_guard.h"
#include "ultra_board_diag.h"
#include "ultra_ambient_ble.h"
#include "web_api.h"
#include "ultra_recovery.h"
#include "can_runtime.h"
#include "can_usb_logger_task.h"

void setup() {
  const int64_t bootStartUs = esp_timer_get_time();
  eapNrStartUs=bootStartUs;
  const uint32_t diagnosticBootId = esp_random();
  p4TwaiDiagInit(diagnosticBootId);
  canDiagInit(diagnosticBootId);
  bootTime = millis();
  Serial.begin(115200);
#if P4CAN_SERIAL_DIAGNOSTICS
  delay(300);
#endif
  // 无条件打印固件版本与开发者标识（115200），不干扰 @HELLO/@CTRL 协议帧。
  Serial.printf("\n[FIRMWARE] %s\n", FW_VERSION);
  Serial.printf("[DEVELOPER] %s | REPO https://github.com/fushanhuang/Tesla-P4CAN-Ultra\n", FW_XSTR(FW_DEVELOPER));
  setCanTxAdministrativeHold(false);
  // v20 连续启动熔断器：连续 4 次启动都没稳定运行到 20 s，本轮彻底停手不抢发。
  eapNrFuseBootCheck();

  rtcBootCount++;
#if P4CAN_SERIAL_DIAGNOSTICS
  esp_reset_reason_t reset_reason = esp_reset_reason();
  Serial.printf("\n=== P4-CAN Unified BOOT ===\n");
  Serial.printf("Reset reason: %d (%s)\n", reset_reason, resetReasonName(reset_reason));
  Serial.printf("RTC boot count: %lu\n", (unsigned long)rtcBootCount);
  if (reset_reason == ESP_RST_BROWNOUT) {
    Serial.println("WARNING: Brownout detected!");
  }
  Serial.printf("IDF version: %s\n", esp_get_idf_version());
#endif

  canTxBarrierMutex = xSemaphoreCreateMutex();
  if (!canTxBarrierMutex) {
    P4CAN_SERIAL_PRINTLN("CAN TX recovery barrier allocation failed! Rebooting...");
    restartP4CanSafely();
  }

  // NVS init. Universal v3.x never auto-erases a configured profile because of an
  // initialization error. An explicit first-Universal migration or Factory
  // Reset is the only path that erases the full NVS partition.
  bool fastBootApplied = false;
  bool canInstalledEarly = false;
  esp_err_t err = nvs_flash_init();
  if (err != ESP_OK) {
    vehicleProfileNvsError = true;
    vehicleProfileSetupMode = true;
    P4CAN_SERIAL_PRINTF("NVS: Init failed %d (%s) -> SAFE SETUP MODE, no CAN/BLE\n",
                  (int)err, esp_err_to_name(err));
  } else {
    bool keepBleResetGuardActive = false;
    const bool keepBleResetGuardReadOk =
        resetNvsKeepBleGuardRead(keepBleResetGuardActive);
    const NvsKeepBleGuardBootActionPure keepBleBootAction =
        nvsKeepBleGuardBootActionPure(
            keepBleResetGuardReadOk, keepBleResetGuardActive);
    if (keepBleBootAction == NVS_KEEP_BLE_GUARD_SAFE_ERROR_PURE) {
      vehicleProfileNvsError = true;
      vehicleProfileSetupMode = true;
      P4CAN_SERIAL_PRINTLN("BLE-preserving reset guard unreadable -> SAFE SETUP MODE");
    } else if (keepBleBootAction == NVS_KEEP_BLE_GUARD_RECOVER_PURE) {
      if (!resetNvsKeepBleRecoverIfNeeded()) {
        vehicleProfileNvsError = true;
        P4CAN_SERIAL_PRINTLN("BLE-preserving reset recovery failed -> SAFE SETUP MODE");
      } else {
        P4CAN_SERIAL_PRINTLN("BLE-preserving reset recovered after interrupted reset");
      }
      vehicleProfileSetupMode = true;
    } else {
      // Policy and wiring are authoritative even if deletion of the old blob failed.
      canUsbLoadMode();
      UltraFastBootBlob fb{};
      if (ultraFastBootTryLoad(fb) && vehicleProfileLoadFromNvs() &&
          p4CanGpioLoadAtBoot() && ultraFastBootMatches(fb)) {
        fastBootApplied = true;
        uFastBootHit = uFastBootSnapshotOk = true;

        bool allCanReady = true;
        for (uint8_t bus = 0; bus < P4_CAN_COUNT; ++bus) {
          const bool ready = p4CanInstall(bus, canUsbPassive(),
              bus == p4CanBusB() ? TWAI_TX_QUEUE_LEN : 32);
          allCanReady = ready && allCanReady;
        }
        nativeAReady = p4CanOnline[p4CanBusA()];
        twaiReady = p4CanOnline[p4CanBusB()];
        if (!allCanReady && !(activeProfileIsYl() && nativeAReady && twaiReady))
          restartP4CanSafely();
        canTwaiResetErrorAlertWindow();
        // P4CAN-PureEdition v3.29.3 开机抢发：CAN B 已上线，RX 任务 / Wi-Fi /
        // 其余配置全未启动前，直接用 fast-boot 快照里的缓存 0x331 连发 10 帧，
        // 抢在车机 MCU 上电读 DAS 配置之前（手套箱 USB 断电冷启动的关键窗口）。
        (void)eapNrBootPrimeApply(fb.chinaRestore != 0u, fb.eapNrOn != 0u,
                                  fb.eapFrameValid != 0u, fb.eapFrameLen, fb.eapFrame);
        canInitTime = millis();
        uBootCanReadyUs = (uint32_t)(esp_timer_get_time() - bootStartUs);
        bootCaptureMarkOnce(&bootCapCanInitDoneMs);
        canInstalledEarly = true;
      } else {
        CheckedPreferences profileProbe;
        bool universalInitialized = false;
        uint8_t storedProfile = VEHICLE_PROFILE_NONE;
        const bool profileProbeOpened =
            profileProbe.begin(VEHICLE_PROFILE_NAMESPACE, true);
        if (profileProbeOpened) {
          universalInitialized = profileProbe.getBool(VEHICLE_UNIVERSAL_INIT_KEY, false);
          storedProfile = profileProbe.getUChar(VEHICLE_PROFILE_KEY, VEHICLE_PROFILE_NONE);
          vehicleProfileMigrationNotice = profileProbe.getBool(VEHICLE_MIGRATION_NOTICE_KEY, false);
        }
        const bool profileProbeReadOk = profileProbeOpened && profileProbe.ok();
        profileProbe.end();

        if (!profileProbeReadOk) {
          vehicleProfileNvsError = true;
          vehicleProfileSetupMode = true;
          P4CAN_SERIAL_PRINTLN("Vehicle profile read failed -> SAFE SETUP MODE, preserving NVS");
        } else if (!vehicleProfileValid(storedProfile)) {
          if (!universalInitialized) {
            P4CAN_SERIAL_PRINTLN("Universal first boot: erasing previous NVS configuration...");
            if (P4_CAN_DIAG_NVS_WRITE(5, nvs_flash_erase()) == ESP_OK && nvs_flash_init() == ESP_OK &&
                vehicleProfileWriteBootstrapMarker(true)) {
              vehicleProfileMigrationNotice = true;
            } else {
              vehicleProfileNvsError = true;
              P4CAN_SERIAL_PRINTLN("Universal migration erase/re-init failed -> SAFE SETUP MODE");
            }
          }
          vehicleProfileSetupMode = true;
        } else if (!vehicleProfileLoadFromNvs()) {
          vehicleProfileSetupMode = true;
          P4CAN_SERIAL_PRINTLN("Vehicle profile invalid/incomplete -> SAFE SETUP MODE");
        }
      }
    }
  }

  if (!fastBootApplied) {
    (void)p4CanGpioLoadAtBoot();
  }

  // No valid profile means fail-closed setup mode: Wi-Fi/Web/OTA/profile
  // selection only. CAN controllers, CAN tasks, recovery supervisor and BLE
  // are not initialized.
  if (vehicleProfileSetupMode || vehicleProfileNvsError) {
    P4CAN_SERIAL_PRINTF("PROFILE SETUP MODE profile=%u nvsError=%s migrationNotice=%s\n",
                  (unsigned)activeVehicleProfile, vehicleProfileNvsError ? "YES" : "NO",
                  vehicleProfileMigrationNotice ? "YES" : "NO");
    ultraBoardTempInit();
    if (!vehicleProfileNvsError) ultraBoardRecordBoot();
    if (!p4NetworkPrepare())
      Serial.println("[P4-CAN WiFi] HOSTED_PINS_FAILED: WiFi/BLE initialization blocked");
    wifiApBootStart();
    BaseType_t retWeb = xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, &webTaskHandle, 0);
    if (retWeb != pdPASS) {
      P4CAN_SERIAL_PRINTF("Web task creation failed in setup mode: %d\n", retWeb);
      restartP4CanSafely();
    }
    P4CAN_SERIAL_PRINTLN("BOOT SAFE SETUP MODE");
    return;
  }

  P4CAN_SERIAL_PRINTF("Vehicle Profile=%s CAN A=%s CAN B=%s Turn=%s\n",
                vehicleProfileName(activeVehicleProfile),
                activeProfileCanAName(),
                activeProfileCanBName(),
                turnSignalVariantName(activeTurnSignalVariant));

  // Load authoritative feature configs. On fast-boot hits, all 3 CAN controllers
  // are already online buffering RX. Do not transmit before real traffic.
  nvsSchemaRead();
  (void)(featureConfigMigrateToSchema2() && featureConfigMigrateToSchema3());
  featureCfgLoad();
  fsdSettingsLoad();
  gearShiftConfigLoad();
  serviceSettingsLoad();
  eapNrLoad();
  rearBeltLoad();
  sruLoad();
  ultraDriveLoad();
  ultraBatteryLoad();
  ultraWifiSleepLoad();
  ultraStrobeLoad();
  ultraDragLoad();
  ultraWinkWiperLoad();
  ultraAmbientLoad();
  lightingSettingsLoad();
  continuousApControlLoad();
  nagCfgLoad();
  summonCfgLoad();
  ulcCfgLoadAndMigrate();
  retiredLabSpeedSettingsCleanup();
  visionControlCfgLoad();
  autoLaneChangeLabCfgLoadAndMigrate();
  countryOverrideCfgLoad();
  r79CfgLoad();
  s3xyAutoLoadConfig();
  nvsSchemaFinalize();
  canBusOffPersistenceLoad();
  preheatMenuLoad();
  if (labMenuEnabled) {
    researchCaptureInit();
    driverMonitorCaptureInit();
  } else {
    P4CAN_SERIAL_PRINTLN("CAN Research Capture: LAB OFF · resources not allocated");
    P4CAN_SERIAL_PRINTLN("Driver Monitoring Capture: LAB OFF · resources not allocated");
  }

  P4CAN_SERIAL_PRINTF("Nag mode=%u id=0x%03X torqueCount=%u enabled=%u\n",
    nagCfg.mode, nagCfg.targetId, nagCfg.torqueCount, nagCfg.enabled);
  P4CAN_SERIAL_PRINTLN("Summon Monitor=ALWAYS_ON (state/capture/priority only)");
  P4CAN_SERIAL_PRINTF("TLSSC enabled=%s highwayGate=%s (0x3FD mux0 bit38/39)\n",
                tlsscEnabled ? "true" : "false",
                tlsscHighwayGateEnabled ? "true" : "false");
  P4CAN_SERIAL_PRINTF("LAB enabled=%s ULC alcOff=%u blind=%u ulcOff=%u confirmTiming=%u legacyGate=AUTOSTEER policyGate=AP_ACTIVE\n",
                labMenuEnabled ? "ON" : "OFF",
                (unsigned)lab3f8AlcMode, (unsigned)lab3f8UlcBlindMode,
                (unsigned)lab3f8UlcOffHighwayMode, (unsigned)ulcNoConfirmTimingMode);
  P4CAN_SERIAL_PRINTF("R79 mode=1 bit19=0 bit47=%s bit18Mode=%u mode1WaitMode=%u mode1DelayMs=%u policy=DEFAULT_ON_MANUAL_DR_SUSPEND\n",
                r79Hw3Active() ? "STOCK" : "1", (unsigned)r79Bit18Policy,
                (unsigned)r79Mode1TxWaitMode, (unsigned)r79Mode1DelayMs);
  P4CAN_SERIAL_PRINTF("S3XY bluetooth=%s auto-connect=%s registry=%u/%u\n",
                s3xyBluetoothEnabled ? "ON" : "OFF",
                s3xyAutoEnabled ? "true" : "false",
                (unsigned)s3xyRegisteredCount(), (unsigned)S3XY_MAX_DEVICES);

  // Board power-on is treated as the wake signal for RX.
  // Existing per-feature validity gates still control every injection/TX path.
  // GPIO faults are separate from profile setup so the ordinary Settings page
  // remains available to repair wiring; never install CAN/start its tasks or BLE.
  if (!p4CanGpioValid) {
    Serial.printf("[P4-CAN] %s; WiFi/dashboard recovery only\n", p4CanGpioLastError);
    ultraBoardTempInit();
    ultraBoardRecordBoot();
    if (!p4NetworkPrepare())
      Serial.println("[P4-CAN WiFi] HOSTED_PINS_FAILED: WiFi/BLE initialization blocked");
    wifiApBootStart();
    const BaseType_t retWeb = xTaskCreatePinnedToCore(webTask, "web", 12288, nullptr, 1, &webTaskHandle, 0);
    if (retWeb != pdPASS) restartP4CanSafely();
    return;
  }
  P4CAN_SERIAL_PRINTLN("Driver-wake power detected. Starting CAN init immediately...");

  if (!canInstalledEarly) {
    bool allCanReady = true;
    for (uint8_t bus = 0; bus < P4_CAN_COUNT; ++bus) {
      const bool ready = p4CanInstall(bus, canUsbPassive(),
          bus == p4CanBusB() ? TWAI_TX_QUEUE_LEN : 32);
      allCanReady = ready && allCanReady;
      Serial.printf("[P4-CAN] CAN%u %s TWAI%u TX%d RX%d %s: %s\n", bus + 1,
          p4CanRoleName(bus), bus, p4CanTxPins[bus], p4CanRxPins[bus],
          p4CanPassive[bus] ? "LISTEN_ONLY" : "NORMAL", esp_err_to_name(p4CanInitError[bus]));
    }
    nativeAReady = p4CanOnline[p4CanBusA()];
    twaiReady = p4CanOnline[p4CanBusB()];
    if (!allCanReady && !(activeProfileIsYl() && nativeAReady && twaiReady))
      restartP4CanSafely();
    canTwaiResetErrorAlertWindow();
    canInitTime = millis();
    uBootCanReadyUs = (uint32_t)(esp_timer_get_time() - bootStartUs);
    bootCaptureMarkOnce(&bootCapCanInitDoneMs);
    // 常规冷启动路径同样在 CAN B 上线瞬间抢发（P4CAN-PureEdition eapNrBootPrime）。
    serviceSettingsLoad();
    eapNrLoad();
    (void)eapNrBootPrime();
  }
  if (!recoveryStartCanTasks()) restartP4CanSafely();
  if(xTaskCreatePinnedToCore(gearShiftTask,"autoShift",12288,nullptr,2,nullptr,0)!=pdPASS)restartP4CanSafely();
  if(xTaskCreatePinnedToCore(lightingTask,"lighting",4096,nullptr,1,nullptr,0)!=pdPASS)restartP4CanSafely();
  bootCaptureMarkOnce(&bootCapCanTasksStartedMs);

  BaseType_t retSup = xTaskCreatePinnedToCore(canSupervisorTask, "canSup", 6144, nullptr, 3, &canSupervisorHandle, 0);
  if (retSup != pdPASS) {
    P4CAN_SERIAL_PRINTF("CAN supervisor task creation failed: %d\n", retSup);
    restartP4CanSafely();
  }

  // Board thermal sensor, persistent 12-entry reboot black-box, and fast-boot
  // snapshot creation run AFTER CAN RX/TX tasks are live (0 ms CAN penalty).
  ultraBoardTempInit();
  ultraBoardRecordBoot();
  if (!fastBootApplied) {
    (void)ultraFastBootSave();
  }
  uBootFullSetupUs = (uint32_t)(esp_timer_get_time() - bootStartUs);

  P4CAN_SERIAL_PRINTF("[BOOT] CAN RX tasks started at %lu ms\n", (unsigned long)(millis() - bootTime));

  // Start ESP-Hosted SDIO pins & Wi-Fi/web after the CAN receive path is live.
  if (!p4NetworkPrepare())
    Serial.println("[P4-CAN WiFi] HOSTED_PINS_FAILED: WiFi/BLE initialization blocked");
  wifiApBootStart();
  BaseType_t retWeb = xTaskCreatePinnedToCore(webTask, "web", 12288, nullptr, 1, &webTaskHandle, 0);
  if (retWeb != pdPASS) {
    P4CAN_SERIAL_PRINTF("Web task creation failed: %d\n", retWeb);
    restartP4CanSafely();
  }

  // S3XY BLE task runs independently on core 0. If Bluetooth Master is OFF it
  // never initializes BLEDevice at all. If ON, the mapper remains lazy with no
  // saved target and auto-initializes for saved targets or explicit commands.
  if (s3xyBluetoothEnabled) {
    BaseType_t retS3xy = xTaskCreatePinnedToCore(s3xyMapperTask, "s3xyMap", 8192, nullptr, 1, &s3xyTaskHandle, 0);
    if (retS3xy != pdPASS) {
      P4CAN_SERIAL_PRINTF("S3XY mapper task creation failed: %d\n", retS3xy);
      // Mapping is diagnostic only; do not reboot or disturb proven CAN logic.
    }
  } else {
    s3xyTaskHandle = nullptr;
    P4CAN_SERIAL_PRINTLN("S3XY: OFF · BLE task not started");
  }

  P4CAN_SERIAL_PRINTLN("BOOT OK");
  ultraAmbientStartTask();
  canUsbStartTask();
  __atomic_fetch_add(&canUsbControllerEpoch, 1U, __ATOMIC_RELAXED);
}

void loop() {
  eapNrFuseMarkStable(millis());
  otaFailsafeRebootTick();
  if (!otaInProgress && !canMaintenanceActive()) {
    ultraBoardDiagTick();
    eapNrServicePersistInLoop();
    ultraDragSavePbIfDirty();
    webServerWatchdogTick();
  }
#if P4CAN_SERIAL_DIAGNOSTICS
  static unsigned long lastBeatLog = 0;
  static uint32_t loopBeat = 0;
  loopBeat++;
  const unsigned long now = millis();

  if (now - lastBeatLog >= 5000) {
    lastBeatLog = now;
    const unsigned long canAgeMs = (lastCanFrameMs == 0) ? 999999 : (now - lastCanFrameMs);
    Serial.printf(
      "[BEAT] uptime=%lu loop=%lu canBeat=%lu canRxTotal=%lu webBeat=%lu canFrames=%lu canAgeMs=%lu nativeATxOk=%lu nativeATxFail=%lu sumTxOk=%lu sumTxFail=%lu heap=%u\n",
      now / 1000,
      (unsigned long)loopBeat,
      (unsigned long)canBeat,
      (unsigned long)canRxTotal(),
      (unsigned long)webBeat,
      (unsigned long)canRxTotal(),
      canAgeMs,
      (unsigned long)nativeATxOk,
      (unsigned long)nativeATxFail,
      (unsigned long)sumTxOk,
      (unsigned long)sumTxFail,
      ESP.getFreeHeap()
    );
  }
#endif
  vTaskDelay(pdMS_TO_TICKS(1000));
}
