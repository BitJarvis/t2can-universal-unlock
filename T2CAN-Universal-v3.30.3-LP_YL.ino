// T2CAN Universal v3.30.0 - Model 3/Y / Model YL firmware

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
#endif
#include "driver/twai.h"
#include "pin_config.h"
#include <mcp2515.h>
#include <SPI.h>

#ifndef T2CAN_SERIAL_DIAGNOSTICS
#define T2CAN_SERIAL_DIAGNOSTICS 0
#endif
#include "serial_diag.h"
#if T2CAN_SERIAL_DIAGNOSTICS
#error "USB CAN logger requires diagnostics disabled to preserve protocol framing"
#endif
#if !ARDUINO_USB_MODE || !ARDUINO_USB_CDC_ON_BOOT
#error "USB CAN logger requires Hardware CDC and JTAG with CDC on boot"
#endif
#include "index_html.h"
#include "lab_fonts.h"
#include "dashboard_icon.h"
#include "mcp2518fd_can_a_pure.h"
#include "tlssc_replay_pure.h"
#include "vehicle_profile.h"
#include "summon_state_pure.h"
#include "auto_blinker_pure.h"
#include "preheat_pure.h"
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
#include "driver_monitor_capture_pure.h"
#include "r79_fixed_policy_pure.h"
#include "r79_dms_composition_pure.h"
#include "tsl9_hands_on_0x399_pure.h"
#include "fixed_point_pure.h"
#include "text_format_arduino.h"
#include "json_writer_arduino.h"

#define FW_VERSION "v3.30.3"

#include "continuous_ap_fsm_pure.h"
#include "t2can_core_state.h"
#include "t2can_forward.h"
#include "can_usb_logger.h"
#include "can_research_capture.h"
#include "driver_monitor_capture.h"
#include "s3xy_ble.h"
#include "can_core.h"
#include "tlssc_replay.h"
#include "can_busoff_persistence.h"
#include "vehicle_logic.h"
#include "continuous_ap_runtime.h"
#include "preheat_runtime.h"
#include "web_api.h"
#include "can_runtime.h"
#include "can_usb_logger_task.h"

void setup() {
  bootTime = millis();
#if T2CAN_CAN_A_FD
  (void)mcp2518fdAnchorFirmwareSignature();
#endif
  Serial.begin(115200);
  canUsbLoadMode();
  setCanTxAdministrativeHold(false);
  delay(100); // Boot settle retained for behavior compatibility; CAN startup is not held here

  rtcBootCount++;
#if T2CAN_SERIAL_DIAGNOSTICS
  esp_reset_reason_t reset_reason = esp_reset_reason();
  Serial.printf("\n=== T2CAN Unified BOOT ===\n");
  Serial.printf("Reset reason: %d (%s)\n", reset_reason, resetReasonName(reset_reason));
  Serial.printf("RTC boot count: %lu\n", (unsigned long)rtcBootCount);
  if (reset_reason == ESP_RST_BROWNOUT) {
    Serial.println("WARNING: Brownout detected!");
  }
  Serial.printf("IDF version: %s\n", esp_get_idf_version());
#endif

  // NVS init. Universal v3.x never auto-erases a configured profile because of an
  // initialization error. An explicit first-Universal migration or Factory
  // Reset is the only path that erases the full NVS partition.
  esp_err_t err = nvs_flash_init();
  if (err != ESP_OK) {
    vehicleProfileNvsError = true;
    vehicleProfileSetupMode = true;
    T2CAN_SERIAL_PRINTF("NVS: Init failed %d (%s) -> SAFE SETUP MODE, no CAN/BLE\n",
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
      T2CAN_SERIAL_PRINTLN("BLE-preserving reset guard unreadable -> SAFE SETUP MODE");
    } else if (keepBleBootAction == NVS_KEEP_BLE_GUARD_RECOVER_PURE) {
      if (!resetNvsKeepBleRecoverIfNeeded()) {
        vehicleProfileNvsError = true;
        T2CAN_SERIAL_PRINTLN("BLE-preserving reset recovery failed -> SAFE SETUP MODE");
      } else {
        T2CAN_SERIAL_PRINTLN("BLE-preserving reset recovered after interrupted reset");
      }
      vehicleProfileSetupMode = true;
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
        T2CAN_SERIAL_PRINTLN("Vehicle profile read failed -> SAFE SETUP MODE, preserving NVS");
      } else if (!vehicleProfileValid(storedProfile)) {
        if (!universalInitialized) {
          T2CAN_SERIAL_PRINTLN("Universal first boot: erasing previous NVS configuration...");
          if (nvs_flash_erase() == ESP_OK && nvs_flash_init() == ESP_OK &&
              vehicleProfileWriteBootstrapMarker(true)) {
            vehicleProfileMigrationNotice = true;
          } else {
            vehicleProfileNvsError = true;
            T2CAN_SERIAL_PRINTLN("Universal migration erase/re-init failed -> SAFE SETUP MODE");
          }
        }
        vehicleProfileSetupMode = true;
      } else if (!vehicleProfileLoadFromNvs()) {
        vehicleProfileSetupMode = true;
        T2CAN_SERIAL_PRINTLN("Vehicle profile invalid/incomplete -> SAFE SETUP MODE");
      }
    }
  }

#if T2CAN_CAN_A_FD
  // 启动期完成 NVS 初始化、首次迁移擦除或 Keep-BLE 重置恢复后重新同步总线只听状态与发送屏障，
  // 确保任何擦除/恢复路径后 canUsbPassiveMode 与 canTxAdministrativeHold 均与当前 NVS 100% 一致
  canUsbLoadMode();
  setCanTxAdministrativeHold(false);
#endif

  canTxBarrierMutex = xSemaphoreCreateMutex();
  if (!canTxBarrierMutex) {
    T2CAN_SERIAL_PRINTLN("CAN TX recovery barrier allocation failed! Rebooting...");
    restartT2CanSafely();
  }

  // No valid profile means fail-closed setup mode: Wi-Fi/Web/OTA/profile
  // selection only. CAN controllers, CAN tasks, recovery supervisor and BLE
  // are not initialized.
  if (vehicleProfileSetupMode || vehicleProfileNvsError) {
    T2CAN_SERIAL_PRINTF("PROFILE SETUP MODE profile=%u nvsError=%s migrationNotice=%s\n",
                  (unsigned)activeVehicleProfile, vehicleProfileNvsError ? "YES" : "NO",
                  vehicleProfileMigrationNotice ? "YES" : "NO");
    BaseType_t retWeb = xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, &webTaskHandle, 0);
    if (retWeb != pdPASS) {
      T2CAN_SERIAL_PRINTF("Web task creation failed in setup mode: %d\n", retWeb);
      restartT2CanSafely();
    }
    T2CAN_SERIAL_PRINTLN("BOOT SAFE SETUP MODE");
    return;
  }

  T2CAN_SERIAL_PRINTF("Vehicle Profile=%s CAN A=%s CAN B=%s Turn=%s\n",
                vehicleProfileName(activeVehicleProfile),
                activeProfileCanAName(),
                activeProfileCanBName(),
                turnSignalVariantName(activeTurnSignalVariant));

  // Load configs. Universal v3.x starts from a full fresh NVS on first Universal boot,
  // so only the Universal schema/default interpretation is required here.
  nvsSchemaRead();
  (void)(featureConfigMigrateToSchema2() && featureConfigMigrateToSchema3());
  featureCfgLoad();
  tlsNrLoad();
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
  preheatMenuLoad();
  nvsSchemaFinalize();
  canBusOffPersistenceLoad();
  if (labMenuEnabled) {
    researchCaptureInit();
    driverMonitorCaptureInit();
  } else {
    T2CAN_SERIAL_PRINTLN("CAN Research Capture: LAB OFF · resources not allocated");
    T2CAN_SERIAL_PRINTLN("Driver Monitoring Capture: LAB OFF · resources not allocated");
  }

  T2CAN_SERIAL_PRINTF("Nag mode=%u id=0x%03X torqueCount=%u enabled=%u\n",
    nagCfg.mode, nagCfg.targetId, nagCfg.torqueCount, nagCfg.enabled);
  T2CAN_SERIAL_PRINTLN("Summon Monitor=ALWAYS_ON (state/capture/priority only)");
  T2CAN_SERIAL_PRINTF("TLSSC enabled=%s highwayGate=%s (0x3FD mux0 bit38/39)\n",
                tlsscEnabled ? "true" : "false",
                tlsscHighwayGateEnabled ? "true" : "false");
  T2CAN_SERIAL_PRINTF("LAB enabled=%s ULC alcOff=%u blind=%u ulcOff=%u confirmTiming=%u legacyGate=AUTOSTEER policyGate=AP_ACTIVE\n",
                labMenuEnabled ? "ON" : "OFF",
                (unsigned)lab3f8AlcMode, (unsigned)lab3f8UlcBlindMode,
                (unsigned)lab3f8UlcOffHighwayMode, (unsigned)ulcNoConfirmTimingMode);
  T2CAN_SERIAL_PRINTF("R79 mode=%u bit19=0 bit47=%s bit18Mode=%u mode1WaitMode=%u mode1DelayMs=%u mode2Reinject=%u mode2DelayMs=%u policy=DEFAULT_ON_MANUAL_DR_SUSPEND\n",
                (unsigned)r79TransportMode, r79Hw3Active() ? "STOCK" : "1",
                (unsigned)r79Bit18Policy,
                (unsigned)r79Mode1TxWaitMode, (unsigned)r79Mode1DelayMs,
                r79Mode2ReinjectEnabled ? 1u : 0u,
                (unsigned)r79Mode2DelayMs);
  T2CAN_SERIAL_PRINTF("S3XY bluetooth=%s auto-connect=%s registry=%u/%u\n",
                s3xyBluetoothEnabled ? "ON" : "OFF",
                s3xyAutoEnabled ? "true" : "false",
                (unsigned)s3xyRegisteredCount(), (unsigned)S3XY_MAX_DEVICES);

  // Board power-on is treated as the wake signal for RX.
  // Existing per-feature validity gates still control every injection/TX path.
  T2CAN_SERIAL_PRINTLN("Driver-wake power detected. Starting CAN init immediately...");

#if T2CAN_CAN_A_FD
  // ══ LILYGO T-2CAN FD (H784-A) 安全启动序列 ══
  // 闭环审查问题 #6/#8/#10/#15：
  // 1. 严禁将 GPIO9(MCP2515_RST) 设为 OUTPUT 或翻转；
  // 2. 一旦进入 CAN 初始化序列（触碰硬件前）立即置位 canMaintenanceObservedCanRuntime=true 与
  //    canTwaiNeverInstalledOnBoot=true，严禁借用 setupOnly 掩盖已触碰硬件的历史事实，严格区分
  //    never_installed / partial_init_quiesced / stop_unconfirmed 三态；
  // 3. 任一阶段 CAN A / CAN B / 任务启动失败时，严禁调用 restartT2CanSafely() 陷入维护死循环，
  //    改为“就地安全驻留 (In-Place Safe Park)”：停机清理已触碰外设并核验静默确认态、保留 NVS 车型配置、
  //    内存置 vehicleProfileSetupMode=true + canTxAdministrativeHold=true，仅拉起 webTask 供诊断与离车救砖。
  canMaintenanceObservedCanRuntime = true;
  canTwaiNeverInstalledOnBoot = true;
  const auto enterInPlaceSafePark = [](Mcp2518fdBootParkReason reason, bool allQuiesced) {
    mcpReady = false;
    twaiReady = false;
    canMaintenanceObservedCanRuntime = true;
    setCanTxAdministrativeHold(true);
    vehicleProfileSetupMode = true;
    Can_A.recordInPlaceSafePark(reason, allQuiesced);
    BaseType_t retParkWeb = xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, &webTaskHandle, 0);
    if (retParkWeb != pdPASS) {
      webTaskHandle = nullptr;
    }
  };

  T2CAN_SERIAL_PRINTLN("[CAN A] Initializing MCP2518FD...");
  if (!mcpInitChecked()) {
    const bool aQuiesced = Can_A.quiesce(true);
    mcpSpiStarted = Can_A.isSpiStarted();
    T2CAN_SERIAL_PRINTLN("[CAN A] MCP2518FD init failed -> In-Place Safe Park");
    enterInPlaceSafePark(MCP2518FD_PARK_CAN_A_INIT_FAILED, aQuiesced);
    return;
  }
  T2CAN_SERIAL_PRINTLN("[CAN A] MCP2518FD ready (500 kbps)");

  T2CAN_SERIAL_PRINTLN("[CAN B] Initializing TWAI...");
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX,
      canUsbPassive() ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  g.rx_queue_len = 256;
  g.tx_queue_len = TWAI_TX_QUEUE_LEN;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err1 = twai_driver_install(&g, &t, &f);
  if (err1 == ESP_OK) {
    canTwaiNeverInstalledOnBoot = false;
    canTwaiUninstalledConfirmed = false;
  }
  esp_err_t err2 = (err1 == ESP_OK) ? twai_start() : err1;
  T2CAN_SERIAL_PRINTF("[CAN B] TWAI: %s / %s\n", esp_err_to_name(err1), esp_err_to_name(err2));

  if (err1 != ESP_OK || err2 != ESP_OK) {
    const bool aQuiesced = Can_A.quiesce(true);
    mcpSpiStarted = Can_A.isSpiStarted();
    bool bQuiesced = (err1 != ESP_OK);
    if (err1 == ESP_OK) {
      twai_status_info_t bst = {};
      bool stopOk = true;
      if (twai_get_status_info(&bst) == ESP_OK && bst.state == TWAI_STATE_RUNNING) {
        stopOk = (twai_stop() == ESP_OK);
      }
      const bool uninstOk = stopOk && (twai_driver_uninstall() == ESP_OK);
      if (uninstOk) {
        canTwaiUninstalledConfirmed = true;
      }
      bQuiesced = uninstOk;
    }
    pinMode(CAN_TX, INPUT);
    pinMode(CAN_RX, INPUT);
    T2CAN_SERIAL_PRINTLN("[CAN B] TWAI init failed -> In-Place Safe Park");
    enterInPlaceSafePark(MCP2518FD_PARK_CAN_B_INIT_FAILED, aQuiesced && bQuiesced);
    return;
  }

  uint32_t alerts_to_enable = TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS |
                              TWAI_ALERT_BUS_ERROR | TWAI_ALERT_BUS_OFF |
                              TWAI_ALERT_RX_DATA | TWAI_ALERT_RX_QUEUE_FULL;
  if (twai_reconfigure_alerts(alerts_to_enable, NULL) == ESP_OK) {
    T2CAN_SERIAL_PRINTLN("[CAN B] TWAI alerts configured");
  }

  canTwaiResetErrorAlertWindow();
  canInitTime = millis();
  twaiReady = true;
  bootCaptureMarkOnce(&bootCapCanInitDoneMs);

  BaseType_t retMcp = xTaskCreatePinnedToCore(canTaskMcp, "canA", 8192, nullptr, 5, &canTaskMcpHandle, 1);
  BaseType_t retTwai = (retMcp == pdPASS)
      ? xTaskCreatePinnedToCore(canTaskTwai, "canB", 8192, nullptr, 4, &canTaskTwaiHandle, 1)
      : pdFAIL;
  BaseType_t retSup = (retMcp == pdPASS && retTwai == pdPASS)
      ? xTaskCreatePinnedToCore(canSupervisorTask, "canSup", 6144, nullptr, 3, &canSupervisorHandle, 0)
      : pdFAIL;
  if (retMcp != pdPASS || retTwai != pdPASS || retSup != pdPASS) {
    if (retMcp != pdPASS) canTaskMcpHandle = nullptr;
    if (retTwai != pdPASS) canTaskTwaiHandle = nullptr;
    if (retSup != pdPASS) canSupervisorHandle = nullptr;
    const bool tasksStopped = recoveryStopCanTasksChecked();
    const bool aQuiesced = tasksStopped && Can_A.quiesce(true);
    mcpSpiStarted = Can_A.isSpiStarted();
    twai_status_info_t bst = {};
    bool bStopOk = true;
    if (twai_get_status_info(&bst) == ESP_OK && bst.state == TWAI_STATE_RUNNING) {
      bStopOk = (twai_stop() == ESP_OK);
    }
    const bool bUninstOk = bStopOk && (twai_driver_uninstall() == ESP_OK);
    if (bUninstOk) {
      canTwaiUninstalledConfirmed = true;
    }
    pinMode(CAN_TX, INPUT);
    pinMode(CAN_RX, INPUT);
    enterInPlaceSafePark(MCP2518FD_PARK_TASK_CREATE_FAILED,
                         tasksStopped && aQuiesced && bUninstOk);
    return;
  }
  bootCaptureMarkOnce(&bootCapCanTasksStartedMs);
#else
  // ══ Init CAN A (MCP2515) ══
  T2CAN_SERIAL_PRINTLN("[CAN A] Initializing MCP2515...");
  pinMode(MCP2515_RST, OUTPUT);
  digitalWrite(MCP2515_RST, HIGH);
  delay(1);
  digitalWrite(MCP2515_RST, LOW);
  delay(2);
  digitalWrite(MCP2515_RST, HIGH);
  delay(2);

  SPI.begin(MCP2515_SCLK, MCP2515_MISO, MCP2515_MOSI, MCP2515_CS);
  mcpSpiStarted = true;

  if (!mcpInitChecked()) {
    T2CAN_SERIAL_PRINTLN("[CAN A] MCP2515 init failed! Rebooting...");
    restartT2CanSafely();
  }
  T2CAN_SERIAL_PRINTF("[CAN A] MCP2515 ready (500 kbps, clk=%s)\n",
                (MCP_CLOCK == MCP_16MHZ) ? "16MHz" :
                (MCP_CLOCK == MCP_8MHZ)  ? "8MHz" : "20MHz");

  // ══ Init CAN B (TWAI) ══
  T2CAN_SERIAL_PRINTLN("[CAN B] Initializing TWAI...");
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX,
      canUsbPassive() ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  g.rx_queue_len = 256;
  g.tx_queue_len = TWAI_TX_QUEUE_LEN;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err1 = twai_driver_install(&g, &t, &f);
  esp_err_t err2 = twai_start();
  T2CAN_SERIAL_PRINTF("[CAN B] TWAI: %s / %s\n", esp_err_to_name(err1), esp_err_to_name(err2));

  if (err1 != ESP_OK || err2 != ESP_OK) {
    T2CAN_SERIAL_PRINTLN("[CAN B] TWAI init failed! Rebooting...");
    restartT2CanSafely();
  }

  uint32_t alerts_to_enable = TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS |
                              TWAI_ALERT_BUS_ERROR | TWAI_ALERT_BUS_OFF |
                              TWAI_ALERT_RX_DATA | TWAI_ALERT_RX_QUEUE_FULL;
  if (twai_reconfigure_alerts(alerts_to_enable, NULL) == ESP_OK) {
    T2CAN_SERIAL_PRINTLN("[CAN B] TWAI alerts configured");
  }

  canTwaiResetErrorAlertWindow();
  canInitTime = millis();
  twaiReady = true;
  bootCaptureMarkOnce(&bootCapCanInitDoneMs);

  // Start CAN tasks immediately after both controllers are ready/running.
  BaseType_t retMcp = xTaskCreatePinnedToCore(canTaskMcp, "canA", 8192, nullptr, 5, &canTaskMcpHandle, 1);
  if (retMcp != pdPASS) {
    T2CAN_SERIAL_PRINTF("CAN A task creation failed: %d\n", retMcp);
    restartT2CanSafely();
  }

  BaseType_t retTwai = xTaskCreatePinnedToCore(canTaskTwai, "canB", 8192, nullptr, 4, &canTaskTwaiHandle, 1);
  if (retTwai != pdPASS) {
    T2CAN_SERIAL_PRINTF("CAN B task creation failed: %d\n", retTwai);
    restartT2CanSafely();
  }
  bootCaptureMarkOnce(&bootCapCanTasksStartedMs);

  BaseType_t retSup = xTaskCreatePinnedToCore(canSupervisorTask, "canSup", 6144, nullptr, 3, &canSupervisorHandle, 0);
  if (retSup != pdPASS) {
    T2CAN_SERIAL_PRINTF("CAN supervisor task creation failed: %d\n", retSup);
    restartT2CanSafely();
  }
#endif

  T2CAN_SERIAL_PRINTF("[BOOT] CAN RX tasks started at %lu ms\n", (unsigned long)(millis() - bootTime));

  // Start Wi-Fi/web after the CAN receive path is live.
  BaseType_t retWeb = xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, &webTaskHandle, 0);
  if (retWeb != pdPASS) {
    T2CAN_SERIAL_PRINTF("Web task creation failed: %d\n", retWeb);
    restartT2CanSafely();
  }

  // S3XY BLE task runs independently on core 0. If Bluetooth Master is OFF it
  // never initializes BLEDevice at all. If ON, the mapper remains lazy with no
  // saved target and auto-initializes for saved targets or explicit commands.
  if (s3xyBluetoothEnabled) {
    BaseType_t retS3xy = xTaskCreatePinnedToCore(s3xyMapperTask, "s3xyMap", 8192, nullptr, 1, &s3xyTaskHandle, 0);
    if (retS3xy != pdPASS) {
      T2CAN_SERIAL_PRINTF("S3XY mapper task creation failed: %d\n", retS3xy);
      // Mapping is diagnostic only; do not reboot or disturb proven CAN logic.
    }
  } else {
    s3xyTaskHandle = nullptr;
    T2CAN_SERIAL_PRINTLN("S3XY: OFF · BLE task not started");
  }

  T2CAN_SERIAL_PRINTLN("BOOT OK");
  canUsbStartTask();
  __atomic_fetch_add(&canUsbControllerEpoch, 1U, __ATOMIC_RELAXED);
}

void loop() {
#if T2CAN_SERIAL_DIAGNOSTICS
  static unsigned long lastBeatLog = 0;
  static uint32_t loopBeat = 0;
  loopBeat++;
  const unsigned long now = millis();

  if (now - lastBeatLog >= 5000) {
    lastBeatLog = now;
    const unsigned long canAgeMs = (lastCanFrameMs == 0) ? 999999 : (now - lastCanFrameMs);
    Serial.printf(
      "[BEAT] uptime=%lu loop=%lu canBeat=%lu canRxTotal=%lu webBeat=%lu canFrames=%lu canAgeMs=%lu mcpTxOk=%lu mcpTxFail=%lu sumTxOk=%lu sumTxFail=%lu heap=%u\n",
      now / 1000,
      (unsigned long)loopBeat,
      (unsigned long)canBeat,
      (unsigned long)canRxTotal(),
      (unsigned long)webBeat,
      (unsigned long)canRxTotal(),
      canAgeMs,
      (unsigned long)mcpTxOk,
      (unsigned long)mcpTxFail,
      (unsigned long)sumTxOk,
      (unsigned long)sumTxFail,
      ESP.getFreeHeap()
    );
  }
#endif
  vTaskDelay(pdMS_TO_TICKS(1000));
}
