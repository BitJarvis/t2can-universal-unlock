#pragma once

// ============================================================================
// TLSSC 0x331 免重启车机主动补发模块（ESP32-S3 运行时安全加固版）
// ----------------------------------------------------------------------------
// 核心机制与相对 baicyber/t2can-no-reboot 原版的关键安全修复：
// 1. [自动后台落盘] 原版仅在手动请求 GET /api/tlssc-replay/status 时才写 NVS，日常行车不连网页
//    导致缓存永不落盘；本版改为在 Core 0 webTask 后台循环按脏标记节流落盘（每轮上电最多写 2 次，
//    CAN 实时任务零 Flash IO，GET 诊断接口保持 100% 纯只读）。
// 2. [标准重置白名单对齐] 存储于既有 "features" NVS 命名空间 ("331replay" 键)，执行“重置固件设置”
//    或“重置 NVS (保留 BLE)”时自动随白名单一并清空，同时兼容迁移原版只读遗留的 "t2can/331replay"。
// 3. [单次持锁全门禁校验] 在 canTxBarrierMutex 锁内二次复核 !canTxAdministrativeHold、
//    !canUsbTxHeld()、!canMaintenanceActive()、twaiReady 与 CAN_TX_FRESH_VH，杜绝跨维护/只听切换
//    边界漏发，并调用 twaiNonSummonAdmissionOpen() 让路召唤队列、写入 canBTraceRecordTx 审计轨迹。
// 4. [总线级休眠唤醒重开窗] 同时监听 CAN B 整体唤醒间隔 (>=15s) 与 0x331 帧间隔 (>=15s)，解决原版
//    仅在收到首帧 0x331 时重开窗却立即被 2s 真帧让位规则吞掉的死锁问题，确保车机唤醒第一时间读到 0x1B。
// ============================================================================

#include "tlssc_replay_pure.h"

static constexpr const char *TLS_NR_NVS_NAMESPACE = "features";
static constexpr const char *TLS_NR_LEGACY_NVS_NAMESPACE = "t2can";
static constexpr const char *TLS_NR_NVS_KEY_HEX = "331replay";

static constexpr bool TLS_NR_REBOOTFIX = true;
static constexpr bool TLS_NR_VH_ONLY_BARRIER = true;
static constexpr uint8_t TLS_NR_TX_MASK =
    TLS_NR_VH_ONLY_BARRIER ? CAN_TX_FRESH_VH : CAN_TX_FRESH_BOTH;

struct TlsNrRuntimeState {
  uint8_t frame[TLS_NR_EXPECTED_DLC] = {};
  uint8_t savedFrame[TLS_NR_EXPECTED_DLC] = {};
  uint8_t frameLen = 0u;
  bool frameValid = false;
  bool savedValid = false;
  bool dirty = false;
  uint8_t savesThisBoot = 0u;
  uint32_t lastPersistCheckMs = 0u;
  uint32_t lastPersistWriteMs = 0u;
  uint32_t persistRetryAtMs = 0u;
  uint32_t stockRx = 0u;
  uint32_t stockMs = 0u;
  uint32_t replayOk = 0u;
  uint32_t replayFail = 0u;
  uint32_t replayBusy = 0u;
  uint32_t replaySkip = 0u;
  uint32_t gateReject = 0u;
  uint32_t queueBusy = 0u;
  uint32_t yielded = 0u;
  uint32_t firstReplayMs = 0u;
  uint32_t lastReplayMs = 0u;
  int16_t lastErr = 0;
  uint32_t armedMs = 0u;
  uint16_t burst = 0u;
  uint32_t wakeRearms = 0u;
};

static portMUX_TYPE tlsNrMux = portMUX_INITIALIZER_UNLOCKED;
static TlsNrRuntimeState tlsNrState = {};

// 严格车型与拓扑门控：仅在支持 BannedCar + TLSSC Restore 的标准 3/Y 底盘 CAN B 拓扑且双开关开启时激活
// （排除 Model Y L 与 2017 Model S/X 等 0x331 走 CAN A 或未验证路由的车型）
static inline bool tlsNrProfileEligible() {
  return !activeProfileUsesYlTopology() &&
         activeProfileBannedCarSupported() &&
         activeProfileTlsscRestoreSupported() &&
         activeCanBIsChassis();
}

static inline bool tlsNrActive() {
  return bannedCar && tlsscRestoreEnabled && tlsNrProfileEligible();
}

// 启动期从 NVS 加载上次缓存的 8 字节已补丁 0x331 载荷（优先读取 "features"，只读兼容迁移旧 "t2can"）
static void tlsNrLoad() {
  uint8_t loaded[TLS_NR_EXPECTED_DLC] = {};
  bool valid = false;
  bool fromLegacyNamespace = false;

  {
    Preferences p;
    if (p.begin(TLS_NR_NVS_NAMESPACE, true)) {
      if (p.isKey(TLS_NR_NVS_KEY_HEX)) {
        String hex = p.getString(TLS_NR_NVS_KEY_HEX, "");
        valid = tlsNrHexDecode8Pure(hex.c_str(), hex.length(), loaded);
      }
      p.end();
    }
  }

  if (!valid) {
    Preferences legacy;
    if (legacy.begin(TLS_NR_LEGACY_NVS_NAMESPACE, true)) {
      if (legacy.isKey(TLS_NR_NVS_KEY_HEX)) {
        String hex = legacy.getString(TLS_NR_NVS_KEY_HEX, "");
        if (tlsNrHexDecode8Pure(hex.c_str(), hex.length(), loaded)) {
          valid = true;
          fromLegacyNamespace = true;
        }
      }
      legacy.end();
    }
  }

  portENTER_CRITICAL(&tlsNrMux);
  tlsNrState = {};
  if (valid) {
    memcpy(tlsNrState.frame, loaded, TLS_NR_EXPECTED_DLC);
    tlsNrState.frameLen = TLS_NR_EXPECTED_DLC;
    tlsNrState.frameValid = true;
    if (!fromLegacyNamespace) {
      memcpy(tlsNrState.savedFrame, loaded, TLS_NR_EXPECTED_DLC);
      tlsNrState.savedValid = true;
      tlsNrState.dirty = false;
    } else {
      // 从旧 "t2can" 只读迁移成功后标记 dirty，由后台任务转存至受管 "features" 命名空间
      tlsNrState.dirty = true;
    }
  }
  portEXIT_CRITICAL(&tlsNrMux);
}

// 后台异步 NVS 持久化服务：仅由 Core 0 webTask 在非维护态调用，CAN 任务绝不触碰 Flash
static void tlsNrPersistenceService(uint32_t nowMs) {
  if (canMaintenanceActive() || vehicleProfileSetupMode || vehicleProfileNvsError) {
    return;
  }

  uint8_t candidate[TLS_NR_EXPECTED_DLC] = {};
  bool shouldWrite = false;

  portENTER_CRITICAL(&tlsNrMux);
  if ((nowMs - tlsNrState.lastPersistCheckMs) >= TLS_NR_PERSIST_CHECK_MS) {
    tlsNrState.lastPersistCheckMs = nowMs;
    const bool retryReady =
        (tlsNrState.persistRetryAtMs == 0u) ||
        (static_cast<int32_t>(nowMs - tlsNrState.persistRetryAtMs) >= 0);
    const bool intervalReady =
        (tlsNrState.lastPersistWriteMs == 0u) ||
        ((nowMs - tlsNrState.lastPersistWriteMs) >= TLS_NR_PERSIST_MIN_INTERVAL_MS);
    if (tlsNrState.dirty && tlsNrState.frameValid &&
        tlsNrState.savesThisBoot < TLS_NR_MAX_SAVES_PER_BOOT &&
        retryReady && intervalReady) {
      memcpy(candidate, tlsNrState.frame, TLS_NR_EXPECTED_DLC);
      shouldWrite = true;
    }
  }
  portEXIT_CRITICAL(&tlsNrMux);

  if (!shouldWrite) {
    return;
  }

  char hex[TLS_NR_HEX_LEN + 1u] = {};
  if (!tlsNrHexEncode8Pure(candidate, hex)) {
    return;
  }

  bool writeOk = false;
  Preferences p;
  if (p.begin(TLS_NR_NVS_NAMESPACE, false)) {
    const size_t written = p.putString(TLS_NR_NVS_KEY_HEX, hex);
    const String readBack = p.getString(TLS_NR_NVS_KEY_HEX, "");
    p.end();
    writeOk = (written == TLS_NR_HEX_LEN) && (readBack == hex);
  }

  portENTER_CRITICAL(&tlsNrMux);
  if (writeOk) {
    memcpy(tlsNrState.savedFrame, candidate, TLS_NR_EXPECTED_DLC);
    tlsNrState.savedValid = true;
    tlsNrState.savesThisBoot++;
    tlsNrState.lastPersistWriteMs = (nowMs != 0u) ? nowMs : 1u;
    tlsNrState.persistRetryAtMs = 0u;
    // 若写盘期间 CAN 任务未收到更新的载荷，则清除 dirty 标志
    if (memcmp(tlsNrState.frame, candidate, TLS_NR_EXPECTED_DLC) == 0) {
      tlsNrState.dirty = false;
    }
  } else {
    tlsNrState.persistRetryAtMs = nowMs + TLS_NR_PERSIST_RETRY_MS;
  }
  portEXIT_CRITICAL(&tlsNrMux);
}

// 监听 CAN B (Chassis CAN) 休眠唤醒：总线静默 >=15s 后首帧唤醒立即重开 60s 补发窗口，抢在 DAS/MCU 锁存前铺底
static void tlsNrObserveCanBWakeGap(uint32_t previousCanBFrameMs, uint32_t nowMs) {
  if (!tlsNrActive()) {
    return;
  }
  portENTER_CRITICAL(&tlsNrMux);
  if (tlsNrShouldRearmOnGapPure(true, tlsNrState.frameValid,
                                previousCanBFrameMs, nowMs)) {
    tlsNrState.armedMs = (nowMs != 0u) ? nowMs : 1u;
    tlsNrState.burst = 0u;
    tlsNrState.lastReplayMs = 0u;
    if (tlsNrState.wakeRearms != UINT32_MAX) {
      tlsNrState.wakeRearms++;
    }
  }
  portEXIT_CRITICAL(&tlsNrMux);
}

// 观察原车 CAN B 0x331 帧：更新真帧新鲜度时间戳，并将打过 SELF_DRIVING (0x1B) 补丁的 8B 载荷缓存至 RAM
static void tlsNrObserve331(const twai_message_t &f) {
  if (f.extd || f.rtr || f.data_length_code != TLS_NR_EXPECTED_DLC) {
    return;
  }
  if (!tlsNrProfileEligible()) {
    return;
  }

  const uint32_t nowMs = static_cast<uint32_t>(millis());
  uint8_t patched[TLS_NR_EXPECTED_DLC] = {};
  tlsNrPatchPayloadPure(f.data, patched);
  const bool activeNow = tlsNrActive();

  portENTER_CRITICAL(&tlsNrMux);
  tlsNrState.stockRx++;
  if (tlsNrShouldRearmOnGapPure(activeNow, tlsNrState.frameValid,
                                tlsNrState.stockMs, nowMs)) {
    tlsNrState.armedMs = (nowMs != 0u) ? nowMs : 1u;
    tlsNrState.burst = 0u;
    tlsNrState.lastReplayMs = 0u;
    if (tlsNrState.wakeRearms != UINT32_MAX) {
      tlsNrState.wakeRearms++;
    }
  }
  tlsNrState.stockMs = (nowMs != 0u) ? nowMs : 1u;

  if (!tlsNrState.frameValid ||
      memcmp(tlsNrState.frame, patched, TLS_NR_EXPECTED_DLC) != 0) {
    memcpy(tlsNrState.frame, patched, TLS_NR_EXPECTED_DLC);
    tlsNrState.frameLen = TLS_NR_EXPECTED_DLC;
    tlsNrState.frameValid = true;
  }
  tlsNrState.dirty =
      !tlsNrState.savedValid ||
      (memcmp(tlsNrState.savedFrame, patched, TLS_NR_EXPECTED_DLC) != 0);
  portEXIT_CRITICAL(&tlsNrMux);
}

// 周期性主动补发入口（由 CAN B 任务在 refreshSummonState() 之后调用）
static void tlsNrTick() {
  if (!tlsNrActive()) {
    return;
  }
  if (!twaiReady || canTxAdministrativeHold || canUsbTxHeld() ||
      canMaintenanceActive()) {
    return;
  }

  const uint32_t nowMs = static_cast<uint32_t>(millis());
  twai_message_t out = {};
  out.identifier = TLS_NR_CAN_ID;
  out.extd = 0;
  out.rtr = 0;
  out.data_length_code = TLS_NR_EXPECTED_DLC;

  TlsNrTickActionPure action = TlsNrTickActionPure::Inactive;
  portENTER_CRITICAL(&tlsNrMux);
  action = tlsNrEvaluateTickPure(true, tlsNrState.frameValid, nowMs,
                                 tlsNrState.armedMs, tlsNrState.burst,
                                 tlsNrState.stockMs, tlsNrState.lastReplayMs);
  if (action == TlsNrTickActionPure::NoValidCache) {
    tlsNrState.replaySkip++;
  } else if (action == TlsNrTickActionPure::YieldToFreshStock) {
    tlsNrState.yielded++;
  } else if (action == TlsNrTickActionPure::TransmitNow) {
    memcpy(out.data, tlsNrState.frame, TLS_NR_EXPECTED_DLC);
  }
  portEXIT_CRITICAL(&tlsNrMux);

  if (action != TlsNrTickActionPure::TransmitNow) {
    return;
  }

  // 尊重召唤高优先级队列准入控制，绝不挤占 Summon 心跳发送槽位
  if (!twaiNonSummonAdmissionOpen()) {
    portENTER_CRITICAL(&tlsNrMux);
    tlsNrState.replayBusy++;
    portEXIT_CRITICAL(&tlsNrMux);
    return;
  }

  esp_err_t err = ESP_ERR_INVALID_STATE;
  bool gateRejected = false;
  if (TLS_NR_REBOOTFIX) {
    if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) {
      portENTER_CRITICAL(&tlsNrMux);
      tlsNrState.replayBusy++;
      tlsNrState.lastErr = static_cast<int16_t>(ESP_ERR_TIMEOUT);
      portEXIT_CRITICAL(&tlsNrMux);
      return;
    }
    // 单次持锁原子校验：在屏障互斥锁内复核停发门禁、只听态、维护态与 VH 新鲜度后再提交 TWAI
    if (canTxAdministrativeHold || canUsbTxHeld() || canMaintenanceActive() ||
        !twaiReady) {
      gateRejected = true;
      err = ESP_ERR_INVALID_STATE;
    } else if (!canTxBarrierAllowsMaskedPure(
                   canTxBarrierState, canTxBarrierState.epoch, TLS_NR_TX_MASK)) {
      gateRejected = true;
      err = ESP_ERR_INVALID_STATE;
    } else {
      err = twai_transmit(&out, 0);
    }
    xSemaphoreGive(canTxBarrierMutex);
    canBTraceRecordTx(&out, err, CAN_TX_TRACE_SOURCE_DEFAULT);
  } else {
    const uint32_t epoch = canTxEpochSnapshot();
    err = canTxTwaiTransmit(&out, epoch);
  }

  portENTER_CRITICAL(&tlsNrMux);
  tlsNrState.lastErr = static_cast<int16_t>(err);
  if (gateRejected) {
    tlsNrState.gateReject++;
  }
  if (err == ESP_ERR_TIMEOUT) {
    tlsNrState.replayBusy++;
    tlsNrState.queueBusy++;
  } else {
    const uint32_t stampedMs = (nowMs != 0u) ? nowMs : 1u;
    tlsNrState.lastReplayMs = stampedMs;
    tlsNrState.burst++;
    if (err == ESP_OK) {
      tlsNrState.replayOk++;
      if (tlsNrState.firstReplayMs == 0u) {
        tlsNrState.firstReplayMs = stampedMs;
      }
    } else {
      tlsNrState.replayFail++;
    }
  }
  portEXIT_CRITICAL(&tlsNrMux);
}

// 重置运行期统计计数（保留已缓存的 0x331 有效载荷与持久化状态）
static void tlsNrResetRuntimeStats() {
  portENTER_CRITICAL(&tlsNrMux);
  tlsNrState.stockRx = 0u;
  tlsNrState.replayOk = 0u;
  tlsNrState.replayFail = 0u;
  tlsNrState.replayBusy = 0u;
  tlsNrState.replaySkip = 0u;
  tlsNrState.gateReject = 0u;
  tlsNrState.queueBusy = 0u;
  tlsNrState.yielded = 0u;
  tlsNrState.firstReplayMs = 0u;
  tlsNrState.lastErr = 0;
  tlsNrState.wakeRearms = 0u;
  portEXIT_CRITICAL(&tlsNrMux);
}

// 纯只读 JSON 状态序列化（使用共享 JsonWriterArduino，零 Flash 写入副作用）
static String tlsNrStatusJson() {
  TlsNrRuntimeState snap;
  portENTER_CRITICAL(&tlsNrMux);
  snap = tlsNrState;
  portEXIT_CRITICAL(&tlsNrMux);

  String out;
  out.reserve(448);
  JsonWriterArduino jw(out);
  jw.boolean("active", tlsNrActive());
  jw.boolean("banned", bannedCar);
  jw.boolean("restore", tlsscRestoreEnabled);
  jw.boolean("cacheValid", snap.frameValid);
  jw.u32("cacheLen", snap.frameLen);
  jw.boolean("persisted", snap.savedValid && !snap.dirty);
  jw.u32("savesThisBoot", snap.savesThisBoot);
  jw.u32("stockRx", snap.stockRx);
  jw.u32("replayOk", snap.replayOk);
  jw.u32("replayFail", snap.replayFail);
  jw.u32("replayBusy", snap.replayBusy);
  jw.u32("replaySkip", snap.replaySkip);
  jw.u32("gateReject", snap.gateReject);
  jw.u32("queueBusy", snap.queueBusy);
  jw.u32("yielded", snap.yielded);
  jw.u32("firstReplayMs", snap.firstReplayMs);
  jw.u32("txMask", TLS_NR_TX_MASK);
  jw.u32("burst", snap.burst);
  jw.u32("wakeRearms", snap.wakeRearms);
  jw.i32("lastErr", snap.lastErr);
  jw.boolean("rebootfix", TLS_NR_REBOOTFIX);
  jw.finish();
  return out;
}
