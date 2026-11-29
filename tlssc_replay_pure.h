#pragma once

// ============================================================================
// TLSSC 0x331 免重启车机主动补发模块 —— 纯算法与状态机契约头（无平台依赖）
// ----------------------------------------------------------------------------
// 设计背景（源自 baicyber/t2can-no-reboot 思路并针对实车与 T-2CAN FD 安全加固）：
// 1. 原有 doInjectTlsscRestore() 仅在收到车端 DAS 发出的 0x331 (DAS_autopilotConfig) 后
//    被动改写 byte0[5:0]=0x1B (SELF_DRIVING) 补发；但车机 (MCU) 在冷启动或休眠唤醒时只读取
//    一次 0x331 并锁存能力位，若读取瞬间早于首帧被改写的 0x331，车机即锁存封禁态，需人工重启车机。
// 2. 本纯头文件封装 8 字节载荷补丁校验、十六进制编解码、60s/10Hz/600帧有界窗口状态机、
//    车端真帧 2s 新鲜让位以及 15s 休眠唤醒重开窗纯函数，供宿主 C++17 单测与固件共用。
// ============================================================================

#include <stddef.h>
#include <stdint.h>
#include <string.h>

static constexpr uint16_t TLS_NR_CAN_ID = 0x331u;
static constexpr uint8_t TLS_NR_EXPECTED_DLC = 8u;
static constexpr size_t TLS_NR_HEX_LEN = 16u;

// 0x331 byte0 位域：高 2 位保留原车状态，低 6 位强制设为 0x1B (SELF_DRIVING)
static constexpr uint8_t TLS_NR_HIGH_BITS_MASK = 0xC0u;
static constexpr uint8_t TLS_NR_CAPABILITY_MASK = 0x3Fu;
static constexpr uint8_t TLS_NR_SELF_DRIVING_RAW = 0x1Bu;

// 补发窗口、频率、帧数上限、真帧让位阈值与休眠唤醒静默阈值
static constexpr uint32_t TLS_NR_WINDOW_MS = 60000u;
static constexpr uint32_t TLS_NR_PERIOD_MS = 100u;
static constexpr uint16_t TLS_NR_MAX_FRAMES = 600u;
static constexpr uint32_t TLS_NR_STOCK_FRESH_MS = 2000u;
static constexpr uint32_t TLS_NR_WAKE_GAP_MS = 15000u;

// 后台 NVS 持久化节流与每轮上电最大写盘次数（保护 Flash 寿命）
static constexpr uint32_t TLS_NR_PERSIST_CHECK_MS = 1000u;
static constexpr uint32_t TLS_NR_PERSIST_MIN_INTERVAL_MS = 30000u;
static constexpr uint32_t TLS_NR_PERSIST_RETRY_MS = 5000u;
static constexpr uint8_t TLS_NR_MAX_SAVES_PER_BOOT = 2u;

enum class TlsNrTickActionPure : uint8_t {
  Inactive = 0u,
  WindowExpired = 1u,
  BurstExhausted = 2u,
  NoValidCache = 3u,
  YieldToFreshStock = 4u,
  PeriodThrottled = 5u,
  TransmitNow = 6u,
};

// 将原车 8 字节 0x331 载荷打上 SELF_DRIVING (0x1B) 补丁，保留 byte0 高 2 位与 bytes 1..7
static inline void tlsNrPatchPayloadPure(const uint8_t inData[TLS_NR_EXPECTED_DLC],
                                         uint8_t outData[TLS_NR_EXPECTED_DLC]) noexcept {
  if (inData == nullptr || outData == nullptr) {
    return;
  }
  memcpy(outData, inData, TLS_NR_EXPECTED_DLC);
  outData[0] = static_cast<uint8_t>((outData[0] & TLS_NR_HIGH_BITS_MASK) |
                                    TLS_NR_SELF_DRIVING_RAW);
}

// 校验缓存载荷是否为合法的 8 字节已打补丁 SELF_DRIVING 帧（拒绝未补丁、截断或损坏数据）
constexpr bool tlsNrCachedPayloadValidPure(const uint8_t *data, size_t len) noexcept {
  return data != nullptr && len == TLS_NR_EXPECTED_DLC &&
         ((data[0] & TLS_NR_CAPABILITY_MASK) == TLS_NR_SELF_DRIVING_RAW);
}

// 将单个十六进制字符解码为 0..15，非法字符返回 -1
constexpr int8_t tlsNrHexNibblePure(char ch) noexcept {
  if (ch >= '0' && ch <= '9') {
    return static_cast<int8_t>(ch - '0');
  }
  if (ch >= 'a' && ch <= 'f') {
    return static_cast<int8_t>(ch - 'a' + 10);
  }
  if (ch >= 'A' && ch <= 'F') {
    return static_cast<int8_t>(ch - 'A' + 10);
  }
  return -1;
}

// 将 8 字节载荷编码为 16 字节大写 HEX 字符串（含结尾 '\0' 共 17 字节）
static inline bool tlsNrHexEncode8Pure(const uint8_t inData[TLS_NR_EXPECTED_DLC],
                                       char outHex[TLS_NR_HEX_LEN + 1u]) noexcept {
  if (!tlsNrCachedPayloadValidPure(inData, TLS_NR_EXPECTED_DLC) || outHex == nullptr) {
    return false;
  }
  static constexpr char kHexDigits[16] = {
      '0', '1', '2', '3', '4', '5', '6', '7',
      '8', '9', 'A', 'B', 'C', 'D', 'E', 'F',
  };
  for (size_t i = 0u; i < TLS_NR_EXPECTED_DLC; ++i) {
    outHex[i * 2u] = kHexDigits[(inData[i] >> 4u) & 0x0Fu];
    outHex[i * 2u + 1u] = kHexDigits[inData[i] & 0x0Fu];
  }
  outHex[TLS_NR_HEX_LEN] = '\0';
  return true;
}

// 解码并校验 NVS 中的 16 字符 HEX 字符串，仅在长度、字符与 0x1B 补丁位全部合法时返回 true
static inline bool tlsNrHexDecode8Pure(const char *hexStr, size_t hexLen,
                                       uint8_t outData[TLS_NR_EXPECTED_DLC]) noexcept {
  if (hexStr == nullptr || outData == nullptr || hexLen != TLS_NR_HEX_LEN) {
    return false;
  }
  uint8_t decoded[TLS_NR_EXPECTED_DLC] = {};
  for (size_t i = 0u; i < TLS_NR_EXPECTED_DLC; ++i) {
    const int8_t hi = tlsNrHexNibblePure(hexStr[i * 2u]);
    const int8_t lo = tlsNrHexNibblePure(hexStr[i * 2u + 1u]);
    if (hi < 0 || lo < 0) {
      return false;
    }
    decoded[i] = static_cast<uint8_t>((static_cast<uint8_t>(hi) << 4u) |
                                      static_cast<uint8_t>(lo));
  }
  if (!tlsNrCachedPayloadValidPure(decoded, TLS_NR_EXPECTED_DLC)) {
    return false;
  }
  memcpy(outData, decoded, TLS_NR_EXPECTED_DLC);
  return true;
}

// 判定总线或报文静默恢复是否满足休眠唤醒重开窗条件 (>= 15s 间隔)
constexpr bool tlsNrShouldRearmOnGapPure(bool featureActive, bool cacheValid,
                                         uint32_t previousSeenMs,
                                         uint32_t nowMs) noexcept {
  return featureActive && cacheValid && previousSeenMs != 0u &&
         (static_cast<uint32_t>(nowMs - previousSeenMs) >= TLS_NR_WAKE_GAP_MS);
}

// 评估单次周期性补发决策（若尚未初始化 armedMs 则在激活态首次评估时自动锚定非零时间戳）
constexpr TlsNrTickActionPure tlsNrEvaluateTickPure(bool featureActive,
                                                    bool cacheValid,
                                                    uint32_t nowMs,
                                                    uint32_t &ioArmedMs,
                                                    uint16_t burstCount,
                                                    uint32_t lastStockRxMs,
                                                    uint32_t lastReplayTxMs) noexcept {
  if (!featureActive) {
    return TlsNrTickActionPure::Inactive;
  }
  if (ioArmedMs == 0u) {
    ioArmedMs = (nowMs != 0u) ? nowMs : 1u;
  }
  if (static_cast<uint32_t>(nowMs - ioArmedMs) > TLS_NR_WINDOW_MS) {
    return TlsNrTickActionPure::WindowExpired;
  }
  if (burstCount >= TLS_NR_MAX_FRAMES) {
    return TlsNrTickActionPure::BurstExhausted;
  }
  if (!cacheValid) {
    return TlsNrTickActionPure::NoValidCache;
  }
  if (lastStockRxMs != 0u &&
      static_cast<uint32_t>(nowMs - lastStockRxMs) < TLS_NR_STOCK_FRESH_MS) {
    return TlsNrTickActionPure::YieldToFreshStock;
  }
  if (lastReplayTxMs != 0u &&
      static_cast<uint32_t>(nowMs - lastReplayTxMs) < TLS_NR_PERIOD_MS) {
    return TlsNrTickActionPure::PeriodThrottled;
  }
  return TlsNrTickActionPure::TransmitNow;
}
