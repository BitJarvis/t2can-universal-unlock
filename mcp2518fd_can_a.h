#pragma once

// ============================================================================
// LILYGO T-2CAN FD (H784-A / MCP2518FD) 硬件驱动与安全控制层
// ----------------------------------------------------------------------------
// 编译门控宏 T2CAN_CAN_A_FD：
// - 默认值为 0（经典版 T-2CAN MCP2515 编译路径 100% 保持原样，零行为变更）；
// - 显式注入 -DT2CAN_CAN_A_FD=1 时启用 H784-A 板载 MCP2518FD 安全驱动。
//
// 关键硬件红线（依据 T-2Can-Fd_V1.0.pdf 原理图与安全审查报告）：
// 1. 严禁触碰 GPIO 9 (直连 MCP2518FD Pin 9 INT0#/GPIO0/XSTBY) 与 GPIO 3 (经 SW 连 Pin 8)；
// 2. SPI 速率锁定 8 MHz (<=10 MHz，留足数字隔离器 UY2 MS4553S 传播延迟裕量)，单笔 CS 连续传输；
// 3. SPI.begin() / SPI.end() 与全部寄存器/RAM 事务统一纳入 spiMutex_ 互斥锁保护；
// 4. 严禁盲发 0x00 0x00 SPI RESET，必须先确认进入 OPMOD==0x04 后才允许发 RESET；
// 5. 实车仅允许 Listen-Only (0x03) 与 Normal CAN 2.0 (0x06)，禁用 FD/BRS/TXQ/TEF/无限重传；
// 6. Web 诊断接口仅读取 portMUX_TYPE 自旋锁保护的内存快照，严禁跨核直接发起 SPI 访问。
// ============================================================================

#ifndef T2CAN_CAN_A_FD
#define T2CAN_CAN_A_FD 0
#endif

#include "mcp2518fd_can_a_pure.h"

#if T2CAN_CAN_A_FD

#include <Arduino.h>
#include <SPI.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <mcp2515.h>

// ─── 16 字节实车 FD 固件板型签名（仅 T2CAN_CAN_A_FD=1 编译进 .rodata） ────────
alignas(4) __attribute__((used))
static const uint8_t kT2CanFdBoardFirmwareSignature[MCP2518FD_OTA_SIGNATURE_LEN] = {
    0x54u, 0x32u, 0x43u, 0x41u, 0x4Eu, 0x46u, 0x44u, 0x2Du,
    0x48u, 0x37u, 0x38u, 0x34u, 0x41u, 0x25u, 0x18u, 0xFDu,
};

// 在 setup() 入口调用，通过 volatile 读锚定签名防止 --gc-sections 裁剪并自检一致性
static inline bool mcp2518fdAnchorFirmwareSignature() noexcept {
  uint8_t localCopy[MCP2518FD_OTA_SIGNATURE_LEN] = {};
  const volatile uint8_t *sigPtr = kT2CanFdBoardFirmwareSignature;
  for (size_t i = 0u; i < MCP2518FD_OTA_SIGNATURE_LEN; ++i) {
    localCopy[i] = sigPtr[i];
  }
  return mcp2518fdOtaWindowMatchesPure(localCopy);
}

// ─── H784-A 板载 MCP2518FD 专用引脚与时序常量（严禁污染 pin_config.h） ──────
static constexpr int MCP2518FD_PIN_SCLK = 12;
static constexpr int MCP2518FD_PIN_MOSI = 11;
static constexpr int MCP2518FD_PIN_MISO = 13;
static constexpr int MCP2518FD_PIN_CS = 10;
static constexpr int MCP2518FD_PIN_INT = 8;
static constexpr uint32_t MCP2518FD_SPI_CLOCK_HZ = 8000000UL;

static constexpr uint32_t MCP2518FD_OSC_TIMEOUT_US = 30000u;
static constexpr uint32_t MCP2518FD_MODE_TIMEOUT_US = 20000u;
static constexpr uint32_t MCP2518FD_CAL_WINDOW_US = 25000u;
static constexpr TickType_t MCP2518FD_MUTEX_INIT_TICKS = pdMS_TO_TICKS(500);
static constexpr TickType_t MCP2518FD_MUTEX_IO_TICKS = pdMS_TO_TICKS(20);

// 初始化失败阶段枚举（用于 /api/fd_diag 精确排障）
enum Mcp2518fdInitFailStage : uint8_t {
  MCP2518FD_STAGE_OK = 0u,
  MCP2518FD_STAGE_SIGNATURE_SELFCHECK = 1u,
  MCP2518FD_STAGE_MUTEX_TIMEOUT = 2u,
  MCP2518FD_STAGE_WAKE_OSC_TIMEOUT = 3u,
  MCP2518FD_STAGE_PRE_RESET_CONFIG_TIMEOUT = 4u,
  MCP2518FD_STAGE_POST_RESET_CONFIG_TIMEOUT = 5u,
  MCP2518FD_STAGE_IOCON_VERIFY_FAIL = 6u,
  MCP2518FD_STAGE_ECC_RAM_INIT_FAIL = 7u,
  MCP2518FD_STAGE_CLOCK_CALIBRATION_FAIL = 8u,
  MCP2518FD_STAGE_BITTIMING_VERIFY_FAIL = 9u,
  MCP2518FD_STAGE_FIFO_FILTER_VERIFY_FAIL = 10u,
  MCP2518FD_STAGE_TARGET_OPMOD_TIMEOUT = 11u,
};

// 启动/恢复异常就地安全驻留原因枚举
enum Mcp2518fdBootParkReason : uint8_t {
  MCP2518FD_PARK_NONE = 0u,
  MCP2518FD_PARK_CAN_A_INIT_FAILED = 1u,
  MCP2518FD_PARK_CAN_B_INIT_FAILED = 2u,
  MCP2518FD_PARK_TASK_CREATE_FAILED = 3u,
  MCP2518FD_PARK_RECOVERY_UNQUIESCED = 4u,
};

static inline const char *mcp2518fdInitFailStageName(uint8_t stage) noexcept {
  switch (stage) {
    case MCP2518FD_STAGE_OK: return "ok";
    case MCP2518FD_STAGE_SIGNATURE_SELFCHECK: return "signature_selfcheck";
    case MCP2518FD_STAGE_MUTEX_TIMEOUT: return "spi_mutex_timeout";
    case MCP2518FD_STAGE_WAKE_OSC_TIMEOUT: return "wake_osc_timeout";
    case MCP2518FD_STAGE_PRE_RESET_CONFIG_TIMEOUT: return "pre_reset_config_timeout";
    case MCP2518FD_STAGE_POST_RESET_CONFIG_TIMEOUT: return "post_reset_config_timeout";
    case MCP2518FD_STAGE_IOCON_VERIFY_FAIL: return "iocon_verify_fail";
    case MCP2518FD_STAGE_ECC_RAM_INIT_FAIL: return "ecc_ram_init_fail";
    case MCP2518FD_STAGE_CLOCK_CALIBRATION_FAIL: return "clock_calibration_fail";
    case MCP2518FD_STAGE_BITTIMING_VERIFY_FAIL: return "bittiming_verify_fail";
    case MCP2518FD_STAGE_FIFO_FILTER_VERIFY_FAIL: return "fifo_filter_verify_fail";
    case MCP2518FD_STAGE_TARGET_OPMOD_TIMEOUT: return "target_opmod_timeout";
    default: return "unknown";
  }
}

static inline const char *mcp2518fdBootParkReasonName(uint8_t reason) noexcept {
  switch (reason) {
    case MCP2518FD_PARK_NONE: return "none";
    case MCP2518FD_PARK_CAN_A_INIT_FAILED: return "can_a_init_failed";
    case MCP2518FD_PARK_CAN_B_INIT_FAILED: return "can_b_init_failed";
    case MCP2518FD_PARK_TASK_CREATE_FAILED: return "can_task_create_failed";
    case MCP2518FD_PARK_RECOVERY_UNQUIESCED: return "recovery_task_unquiesced";
    default: return "unknown";
  }
}

static inline const char *mcp2518fdOpmodName(uint8_t opmod) noexcept {
  switch (opmod) {
    case MCP2518FD_MODE_MIXED_FORBIDDEN: return "mixed_canfd_forbidden";
    case MCP2518FD_MODE_SLEEP: return "sleep";
    case MCP2518FD_MODE_INT_LOOPBACK: return "internal_loopback";
    case MCP2518FD_MODE_LISTEN_ONLY: return "listen_only";
    case MCP2518FD_MODE_CONFIG: return "config";
    case MCP2518FD_MODE_EXT_LOOPBACK_FORBIDDEN: return "external_loopback_forbidden";
    case MCP2518FD_MODE_NORMAL_CAN20: return "normal_can20";
    case MCP2518FD_MODE_RESTRICTED: return "restricted";
    default: return "uninitialized";
  }
}

// 跨核只读诊断快照结构体（由 diagMux_ 自旋锁保护，Web 任务零 SPI 访问）
struct Mcp2518fdDiagSnapshot {
  bool initialized = false;
  bool calibrated = false;
  bool quiesceConfirmed = false;
  bool inPlaceSafePark = false;
  bool allBusesQuiescedOnPark = false;
  bool realBusOffLatched = false;
  uint8_t lastKnownOpmod = 0xFFu;
  uint8_t targetOpmod = MCP2518FD_MODE_LISTEN_ONLY;
  uint8_t lastInitFailStage = MCP2518FD_STAGE_OK;
  uint8_t bootParkReason = MCP2518FD_PARK_NONE;
  uint32_t measuredSysclkHz = 0u;
  uint32_t nominalSysclkHz = 0u;
  uint32_t cachedCiNbtcfg = 0u;
  uint32_t lastCiCon = 0u;
  uint32_t lastOsc = 0u;
  uint32_t lastIocon = 0u;
  uint32_t lastCiTrec = 0u;
  uint32_t lastDevId = 0u;
  uint32_t spiCrcErrorCount = 0u;
  uint32_t eccSecCount = 0u;
  uint32_t eccDedCount = 0u;
  uint16_t lastEccErrAddr = 0u;
  uint32_t fdfRejectedCount = 0u;
  uint32_t dlcRejectedCount = 0u;
  uint32_t fifoUaFaultCount = 0u;
  uint32_t txBlockedPassiveOrModeCount = 0u;
  uint32_t quiesceFailCount = 0u;
  uint32_t lastFaultUptimeMs = 0u;
};

class Mcp2518fdCanA {
 public:
  Mcp2518fdCanA(uint8_t csPin, uint32_t spiClockHz, SPIClass *spiBus) noexcept
      : spi_(spiBus != nullptr ? spiBus : &SPI),
        spiSettings_(spiClockHz, MSBFIRST, SPI_MODE0),
        csPin_(csPin) {}

  // 获取跨核线程安全的只读诊断快照（绝不访问 SPI 硬件）
  Mcp2518fdDiagSnapshot snapshotDiagnostics() const noexcept {
    Mcp2518fdDiagSnapshot copy;
    portENTER_CRITICAL(&diagMux_);
    copy = diag_;
    portEXIT_CRITICAL(&diagMux_);
    return copy;
  }

  // 记录启动或硬恢复失败时的就地安全驻留证据
  void recordInPlaceSafePark(Mcp2518fdBootParkReason reason,
                             bool allQuiesced) noexcept {
    const uint32_t nowMs = static_cast<uint32_t>(millis());
    portENTER_CRITICAL(&diagMux_);
    diag_.inPlaceSafePark = true;
    diag_.bootParkReason = static_cast<uint8_t>(reason);
    diag_.allBusesQuiescedOnPark = allQuiesced;
    diag_.lastFaultUptimeMs = nowMs;
    portEXIT_CRITICAL(&diagMux_);
  }

  // 完整受检硬件初始化（冷启动与软恢复共用）
  [[nodiscard]] bool initChecked(bool passiveMode) noexcept {
    if (!mcp2518fdAnchorFirmwareSignature()) {
      recordInitFailure(MCP2518FD_STAGE_SIGNATURE_SELFCHECK);
      return false;
    }
    if (!acquireSpiMutex(MCP2518FD_MUTEX_INIT_TICKS)) {
      recordInitFailure(MCP2518FD_STAGE_MUTEX_TIMEOUT);
      return false;
    }

    const bool ok = initCheckedLocked(passiveMode);
    if (!ok) {
      // 初始化任一环节失败时，在锁内尽力退回 Configuration(0x04) 并如实记录静默确认结果
      (void)quiesceLocked(false);
    }
    releaseSpiMutex();
    return ok;
  }

  // 冷恢复入口：在 spiMutex_ 保护下安全重启 SPI 外设并完成受检初始化
  [[nodiscard]] bool coldReinitChecked(bool passiveMode) noexcept {
    if (!acquireSpiMutex(MCP2518FD_MUTEX_INIT_TICKS)) {
      recordInitFailure(MCP2518FD_STAGE_MUTEX_TIMEOUT);
      return false;
    }
    if (spiStarted_) {
      (void)quiesceLocked(false);
      spi_->end();
      spiStarted_ = false;
      delay(10);
    }
    startSpiBusLocked();
    delay(5);
    const bool ok = initCheckedLocked(passiveMode);
    if (!ok) {
      (void)quiesceLocked(false);
    }
    releaseSpiMutex();
    return ok;
  }

  // 可验证安全停机：置 ABAT=1 + REQOP=0x04 并轮询确认 OPMOD==0x04；未确认绝不返回 true
  [[nodiscard]] bool quiesce(bool releaseSpiBus) noexcept {
    if (!acquireSpiMutex(MCP2518FD_MUTEX_INIT_TICKS)) {
      noteQuiesceFailure();
      return false;
    }
    const bool ok = quiesceLocked(releaseSpiBus);
    releaseSpiMutex();
    return ok;
  }

  bool isSpiStarted() const noexcept {
    return __atomic_load_n(&spiStarted_, __ATOMIC_ACQUIRE);
  }

  // 接收单帧 Classical CAN 2.0 报文（含 READ_CRC 校验、FIFOUA 边界拦截、ECC 检测与 FDF 丢弃）
  MCP2515::ERROR readMessage(struct can_frame *frame) noexcept {
    if (frame == nullptr) {
      return MCP2515::ERROR_FAIL;
    }
    if (!acquireSpiMutex(MCP2518FD_MUTEX_IO_TICKS)) {
      return MCP2515::ERROR_NOMSG;
    }
    const MCP2515::ERROR err = readMessageLocked(frame);
    releaseSpiMutex();
    return err;
  }

  // 发送单帧 Classical CAN 2.0 报文（Listen-Only 或非 0x06 模式硬阻断；WRITE_CRC 零错后才置 TXREQ）
  MCP2515::ERROR sendMessage(const struct can_frame *frame) noexcept {
    if (frame == nullptr || canUsbPassive()) {
      noteTxBlocked();
      return MCP2515::ERROR_FAIL;
    }
    uint8_t rawObj[MCP2518FD_MSG_OBJ_BYTES] = {};
    if (!mcp2518fdEncodeTxObjectPure(*frame, rawObj)) {
      return MCP2515::ERROR_FAIL;
    }
    if (!acquireSpiMutex(MCP2518FD_MUTEX_IO_TICKS)) {
      return MCP2515::ERROR_FAIL;
    }
    const MCP2515::ERROR err = sendMessageLocked(rawObj);
    releaseSpiMutex();
    return err;
  }

  // 读取控制器健康与错误标志并映射为上层兼容的 EFLG 位图
  uint8_t getErrorFlags() noexcept {
    if (!acquireSpiMutex(MCP2518FD_MUTEX_IO_TICKS)) {
      return MCP2518FD_EFLG_EWARN;
    }
    const uint8_t flags = getErrorFlagsLocked();
    releaseSpiMutex();
    return flags;
  }

  // 清除 FIFO1 接收溢出标志
  void clearRXnOVR() noexcept {
    if (!acquireSpiMutex(MCP2518FD_MUTEX_IO_TICKS)) {
      return;
    }
    if (spiStarted_) {
      (void)writeSafeByteLocked(MCP2518FD_REG_CIFIFOSTA1_FLAG_BYTE,
                                MCP2518FD_FIFOSTA1_CLEAR_RXOVIF_BYTE);
    }
    rxOverflowLatched_ = false;
    releaseSpiMutex();
  }

  // ── 供经典接口签名兼容的受检包装（内部统一走安全受检流程） ──
  MCP2515::ERROR reset() noexcept {
    return quiesce(false) ? MCP2515::ERROR_OK : MCP2515::ERROR_FAIL;
  }

  MCP2515::ERROR setBitrate(CAN_SPEED speed, CAN_CLOCK /*clock*/ = MCP_16MHZ) noexcept {
    return speed == CAN_500KBPS ? MCP2515::ERROR_OK : MCP2515::ERROR_FAIL;
  }

  MCP2515::ERROR setListenOnlyMode() noexcept {
    return initChecked(true) ? MCP2515::ERROR_OK : MCP2515::ERROR_FAIL;
  }

  MCP2515::ERROR setNormalMode() noexcept {
    if (canUsbPassive()) {
      noteTxBlocked();
      return MCP2515::ERROR_FAIL;
    }
    return initChecked(false) ? MCP2515::ERROR_OK : MCP2515::ERROR_FAIL;
  }

 private:
  SPIClass *spi_ = nullptr;
  SPISettings spiSettings_;
  uint8_t csPin_ = MCP2518FD_PIN_CS;

  SemaphoreHandle_t spiMutex_ = nullptr;
  mutable portMUX_TYPE diagMux_ = portMUX_INITIALIZER_UNLOCKED;
  Mcp2518fdDiagSnapshot diag_ = {};

  bool spiStarted_ = false;
  bool hasTouchedHardware_ = false;
  bool initialized_ = false;
  bool needReinit_ = false;
  bool eccFaultLatched_ = false;
  bool rxOverflowLatched_ = false;
  bool clockCalibrated_ = false;
  uint32_t cachedCiNbtcfg_ = 0u;
  uint32_t measuredSysclkHz_ = 0u;
  uint32_t nominalSysclkHz_ = 0u;

  bool acquireSpiMutex(TickType_t waitTicks) noexcept {
    if (spiMutex_ == nullptr) {
      portENTER_CRITICAL(&diagMux_);
      const bool needCreate = (spiMutex_ == nullptr);
      portEXIT_CRITICAL(&diagMux_);
      if (needCreate) {
        SemaphoreHandle_t created = xSemaphoreCreateMutex();
        if (created == nullptr) {
          return false;
        }
        portENTER_CRITICAL(&diagMux_);
        if (spiMutex_ == nullptr) {
          spiMutex_ = created;
          created = nullptr;
        }
        portEXIT_CRITICAL(&diagMux_);
        if (created != nullptr) {
          vSemaphoreDelete(created);
        }
      }
    }
    return xSemaphoreTake(spiMutex_, waitTicks) == pdTRUE;
  }

  void releaseSpiMutex() noexcept {
    if (spiMutex_ != nullptr) {
      xSemaphoreGive(spiMutex_);
    }
  }

  void startSpiBusLocked() noexcept {
    // 严格仅配置 CS=10 与 INT#=8 (INPUT_PULLUP)，绝不触碰 GPIO 9 或 GPIO 3
    pinMode(csPin_, OUTPUT);
    digitalWrite(csPin_, HIGH);
    pinMode(MCP2518FD_PIN_INT, INPUT_PULLUP);
    if (!spiStarted_) {
      spi_->begin(MCP2518FD_PIN_SCLK, MCP2518FD_PIN_MISO, MCP2518FD_PIN_MOSI,
                  csPin_);
      spiStarted_ = true;
    }
    hasTouchedHardware_ = true;
  }

  // 单次 CS 窗口内单笔连续 SPI.transferBytes() 原子事务
  void spiTransferFrameLocked(const uint8_t *txBuf, uint8_t *rxBuf,
                              size_t totalLen) noexcept {
    spi_->beginTransaction(spiSettings_);
    digitalWrite(csPin_, LOW);
    spi_->transferBytes(txBuf, rxBuf, static_cast<uint32_t>(totalLen));
    digitalWrite(csPin_, HIGH);
    spi_->endTransaction();
  }

  // 发送 2 字节 SPI RESET (0x00 0x00) —— 仅允许在确认 OPMOD==0x04 后由 initCheckedLocked 调用
  void sendCheckedSpiResetCmdLocked() noexcept {
    const uint8_t tx[2] = {0x00u, 0x00u};
    uint8_t rx[2] = {};
    spiTransferFrameLocked(tx, rx, sizeof(tx));
  }

  // 普通无 CRC 32-bit 写（仅用于首次睡眠唤醒写 OSC 寄存器）
  void writeReg32WakeNoCrcLocked(uint16_t addr, uint32_t val) noexcept {
    uint8_t tx[6] = {};
    uint8_t rx[6] = {};
    const uint16_t cmd =
        static_cast<uint16_t>(MCP2518FD_SPI_CMD_WRITE |
                              (addr & MCP2518FD_SPI_ADDR_MASK));
    tx[0] = static_cast<uint8_t>(cmd >> 8u);
    tx[1] = static_cast<uint8_t>(cmd & 0xFFu);
    mcp2518fdPutLe32Pure(tx + 2u, val);
    spiTransferFrameLocked(tx, rx, sizeof(tx));
  }

  // 带硬件 CRC-16 校验的任意对齐块读取（遇到瞬态毛刺最多重试 3 次）
  bool readBytesCrcLocked(uint16_t addr, uint8_t *outData,
                          size_t nBytes) noexcept {
    if (!spiStarted_ || outData == nullptr || nBytes == 0u || nBytes > 64u) {
      return false;
    }
    uint8_t txBuf[72] = {};
    uint8_t rxBuf[72] = {};
    const size_t frameLen =
        mcp2518fdBuildReadCrcTxFramePure(addr, nBytes, txBuf, sizeof(txBuf));
    if (frameLen == 0u) {
      return false;
    }
    for (uint8_t attempt = 0u; attempt < 3u; ++attempt) {
      spiTransferFrameLocked(txBuf, rxBuf, frameLen);
      if (mcp2518fdVerifyReadCrcRxFramePure(txBuf, rxBuf, nBytes, outData)) {
        return true;
      }
      // Linux mcp251xfd-regmap.c 已知硅片特性：读取实时递增的 CiTBC 最低字节跨越
      // 0x00/0x80 时可能翻转最高位，微秒级退避后重试即可获得稳定 CRC 快照
      noteSpiCrcError();
      if ((attempt + 1u) < 3u) {
        delayMicroseconds(15);
      }
    }
    return false;
  }

  bool readReg32CrcLocked(uint16_t addr, uint32_t &outVal) noexcept {
    uint8_t raw[4] = {};
    if (!readBytesCrcLocked(addr, raw, sizeof(raw))) {
      return false;
    }
    outVal = mcp2518fdGetLe32Pure(raw);
    return true;
  }

  // 带硬件 CRC-16 的写入，并立即回读 CRC (0xE08) 确认从机未检出 CRCERRIF / FERRIF
  bool writeBytesCrcVerifiedLocked(uint16_t addr, const uint8_t *data,
                                   size_t nBytes) noexcept {
    if (!spiStarted_ || data == nullptr || nBytes == 0u || nBytes > 64u) {
      return false;
    }
    uint8_t txBuf[72] = {};
    uint8_t rxBuf[72] = {};
    const size_t frameLen = mcp2518fdBuildWriteCrcFramePure(
        addr, data, nBytes, txBuf, sizeof(txBuf));
    if (frameLen == 0u) {
      return false;
    }
    spiTransferFrameLocked(txBuf, rxBuf, frameLen);
    return checkAndClearChipSpiCrcFaultLocked();
  }

  bool writeReg32CrcVerifiedLocked(uint16_t addr, uint32_t val) noexcept {
    uint8_t raw[4] = {};
    mcp2518fdPutLe32Pure(raw, val);
    return writeBytesCrcVerifiedLocked(addr, raw, sizeof(raw));
  }

  // 使用 WRITE_SAFE (0x0C) 安全写入关键单字节控制位，并校验从机 CRC 状态寄存器
  bool writeSafeByteLocked(uint16_t addr, uint8_t dataByte) noexcept {
    if (!spiStarted_) {
      return false;
    }
    uint8_t tx[5] = {};
    uint8_t rx[5] = {};
    if (!mcp2518fdBuildWriteSafeFramePure(addr, dataByte, tx)) {
      return false;
    }
    spiTransferFrameLocked(tx, rx, sizeof(tx));
    return checkAndClearChipSpiCrcFaultLocked();
  }

  // 检查芯片侧 CRC 状态寄存器 (0xE08) 是否置位 CRCERRIF 或 FERRIF；若有错误立即清标志并返回 false
  bool checkAndClearChipSpiCrcFaultLocked() noexcept {
    uint32_t crcReg = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_CRC, crcReg)) {
      return false;
    }
    if ((crcReg & MCP2518FD_CRC_ERR_MASK) != 0u) {
      // 向 0xE0A (CRC[23:16]) 写 0 清除 FERRIF|CRCERRIF，保留 0xE0B 中断使能位
      uint8_t clearTx[5] = {};
      uint8_t clearRx[5] = {};
      if (mcp2518fdBuildWriteSafeFramePure(MCP2518FD_REG_CRC_IF_BYTE, 0x00u,
                                           clearTx)) {
        spiTransferFrameLocked(clearTx, clearRx, sizeof(clearTx));
      }
      noteSpiCrcError();
      return false;
    }
    return true;
  }

  bool waitOscReadyLocked(uint32_t timeoutUs) noexcept {
    const uint64_t startUs = static_cast<uint64_t>(esp_timer_get_time());
    for (;;) {
      uint32_t osc = 0u;
      if (readReg32CrcLocked(MCP2518FD_REG_OSC, osc)) {
        portENTER_CRITICAL(&diagMux_);
        diag_.lastOsc = osc;
        portEXIT_CRITICAL(&diagMux_);
        if (mcp2518fdOscReadyPure(osc)) {
          return true;
        }
      }
      if ((static_cast<uint64_t>(esp_timer_get_time()) - startUs) >= timeoutUs) {
        return false;
      }
      delayMicroseconds(250);
    }
  }

  bool requestAndConfirmOpmodLocked(uint8_t targetMode, bool abortTx,
                                    uint32_t timeoutUs) noexcept {
    if (!mcp2518fdVehicleTargetModeAllowedPure(targetMode)) {
      return false;
    }
    const uint32_t desiredCiCon = mcp2518fdBuildCiConPure(targetMode, abortTx);
    if (!writeReg32CrcVerifiedLocked(MCP2518FD_REG_CICON, desiredCiCon)) {
      return false;
    }
    const uint64_t startUs = static_cast<uint64_t>(esp_timer_get_time());
    for (;;) {
      uint32_t cicon = 0u;
      if (readReg32CrcLocked(MCP2518FD_REG_CICON, cicon)) {
        const uint8_t curMode = mcp2518fdOpmodPure(cicon);
        portENTER_CRITICAL(&diagMux_);
        diag_.lastCiCon = cicon;
        diag_.lastKnownOpmod = curMode;
        portEXIT_CRITICAL(&diagMux_);
        if (mcp2518fdOpmodConfirmedPure(cicon, targetMode)) {
          return true;
        }
      }
      if ((static_cast<uint64_t>(esp_timer_get_time()) - startUs) >= timeoutUs) {
        return false;
      }
      delayMicroseconds(100);
    }
  }

  // DS80000789E Errata #5：避开 0xE06 只读 GPIO 字节配置 IOCON 并回读核验
  bool configureAndVerifyIoconLocked() noexcept {
    const uint8_t lowBytes[2] = {MCP2518FD_IOCON_BYTE0_SAFE,
                                 MCP2518FD_IOCON_BYTE1_SAFE};
    if (!writeBytesCrcVerifiedLocked(MCP2518FD_REG_IOCON, lowBytes,
                                     sizeof(lowBytes))) {
      return false;
    }
    if (!writeSafeByteLocked(MCP2518FD_REG_IOCON_PM_BYTE,
                             MCP2518FD_IOCON_BYTE3_SAFE)) {
      return false;
    }
    uint32_t iocon = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_IOCON, iocon)) {
      return false;
    }
    portENTER_CRITICAL(&diagMux_);
    diag_.lastIocon = iocon;
    portEXIT_CRITICAL(&diagMux_);
    return mcp2518fdIoconReadbackValidPure(iocon);
  }

  // 开启 ECC 检测并按 64B 对齐块将 2048B Message RAM (0x400..0xBFF) 全片清零
  bool initEccAndZeroMessageRamLocked() noexcept {
    const uint32_t crcEnable =
        MCP2518FD_CRC_CRCERRIE | MCP2518FD_CRC_FERRIE;
    if (!writeReg32CrcVerifiedLocked(MCP2518FD_REG_CRC, crcEnable)) {
      return false;
    }
    if (!writeSafeByteLocked(MCP2518FD_REG_ECCCON,
                             static_cast<uint8_t>(MCP2518FD_ECCCON_SAFE_ENABLE))) {
      return false;
    }
    uint32_t eccCon = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_ECCCON, eccCon) ||
        ((eccCon & MCP2518FD_ECCCON_SAFE_ENABLE) !=
         MCP2518FD_ECCCON_SAFE_ENABLE)) {
      return false;
    }

    uint8_t zeroBlock[MCP2518FD_RAM_ZERO_BLOCK_BYTES] = {};
    for (uint16_t offset = 0u; offset < MCP2518FD_RAM_SIZE;
         offset = static_cast<uint16_t>(offset + MCP2518FD_RAM_ZERO_BLOCK_BYTES)) {
      const uint16_t addr =
          static_cast<uint16_t>(MCP2518FD_RAM_BASE + offset);
      if (!writeBytesCrcVerifiedLocked(addr, zeroBlock, sizeof(zeroBlock))) {
        return false;
      }
    }

    // 清除上电随机态可能遗留的 ECC 标志并确认无持续故障
    if (!writeSafeByteLocked(MCP2518FD_REG_ECCSTA_IF_BYTE, 0x00u)) {
      return false;
    }
    uint32_t eccSta = 0u;
    return readReg32CrcLocked(MCP2518FD_REG_ECCSTA, eccSta) &&
           ((eccSta & MCP2518FD_ECCSTA_ERR_MASK) == 0u);
  }

  // 首次上电在 Listen-Only (0x03) 零总线驱动静默态下实测 CiTBC 频率自动分类 20MHz / 40MHz
  bool calibrateCrystalInListenOnlyLocked() noexcept {
    if (clockCalibrated_ &&
        (cachedCiNbtcfg_ == MCP2518FD_NBTCFG_500K_20MHZ ||
         cachedCiNbtcfg_ == MCP2518FD_NBTCFG_500K_40MHZ)) {
      return waitOscReadyLocked(MCP2518FD_OSC_TIMEOUT_US);
    }

    // 在进入 Listen-Only 前先写入合法占位位时序，Listen-Only 下绝不输出 TXCAN/ACK/错误帧
    if (!writeReg32CrcVerifiedLocked(MCP2518FD_REG_CINBTCFG,
                                     MCP2518FD_NBTCFG_500K_40MHZ)) {
      return false;
    }
    if (!writeReg32CrcVerifiedLocked(MCP2518FD_REG_CITBC, 0u)) {
      return false;
    }
    if (!writeReg32CrcVerifiedLocked(MCP2518FD_REG_CITSCON,
                                     MCP2518FD_TSCON_CAL_ENABLE)) {
      return false;
    }
    if (!requestAndConfirmOpmodLocked(MCP2518FD_MODE_LISTEN_ONLY, false,
                                      MCP2518FD_MODE_TIMEOUT_US)) {
      return false;
    }

    uint32_t tbc0 = 0u;
    uint32_t tbc1 = 0u;
    uint64_t t0Us = 0ULL;
    uint64_t t1Us = 0ULL;
    bool sampleWindowOk = false;
    // 首尾均在 readReg32CrcLocked 紧后对称采样 esp_timer，且要求单笔 SPI 读耗时 <=500us 排除抢占失真
    for (uint8_t round = 0u; round < 3u; ++round) {
      const uint64_t r0BeforeUs = static_cast<uint64_t>(esp_timer_get_time());
      const bool readStartOk = readReg32CrcLocked(MCP2518FD_REG_CITBC, tbc0);
      t0Us = static_cast<uint64_t>(esp_timer_get_time());
      if (!readStartOk) {
        break;
      }
      if ((t0Us - r0BeforeUs) > 500ULL) {
        continue;
      }

      while ((static_cast<uint64_t>(esp_timer_get_time()) - t0Us) <
             MCP2518FD_CAL_WINDOW_US) {
        delayMicroseconds(500);
      }

      const uint64_t r1BeforeUs = static_cast<uint64_t>(esp_timer_get_time());
      const bool readEndOk = readReg32CrcLocked(MCP2518FD_REG_CITBC, tbc1);
      t1Us = static_cast<uint64_t>(esp_timer_get_time());
      if (!readEndOk) {
        break;
      }
      if ((t1Us - r1BeforeUs) <= 500ULL && t1Us > t0Us) {
        sampleWindowOk = true;
        break;
      }
    }

    // 测量结束立即切回 Configuration (0x04) 并关闭 TBC
    const bool backToCfg = requestAndConfirmOpmodLocked(
        MCP2518FD_MODE_CONFIG, true, MCP2518FD_MODE_TIMEOUT_US);
    (void)writeReg32CrcVerifiedLocked(MCP2518FD_REG_CITSCON, 0u);
    if (!sampleWindowOk || !backToCfg) {
      return false;
    }

    const uint32_t deltaTicks = static_cast<uint32_t>(tbc1 - tbc0);
    const uint64_t elapsedUs = t1Us - t0Us;
    const Mcp2518fdClockCalResultPure cal =
        mcp2518fdClassifySysclkPure(deltaTicks, elapsedUs);

    portENTER_CRITICAL(&diagMux_);
    diag_.measuredSysclkHz = cal.measuredSysclkHz;
    diag_.nominalSysclkHz = cal.nominalSysclkHz;
    diag_.cachedCiNbtcfg = cal.ciNbtcfg;
    diag_.calibrated = cal.valid;
    portEXIT_CRITICAL(&diagMux_);

    if (!cal.valid) {
      return false;
    }
    clockCalibrated_ = true;
    cachedCiNbtcfg_ = cal.ciNbtcfg;
    measuredSysclkHz_ = cal.measuredSysclkHz;
    nominalSysclkHz_ = cal.nominalSysclkHz;
    return true;
  }

  bool initCheckedLocked(bool passiveMode) noexcept {
    initialized_ = false;
    needReinit_ = false;
    eccFaultLatched_ = false;
    rxOverflowLatched_ = false;
    const uint8_t targetMode =
        passiveMode ? MCP2518FD_MODE_LISTEN_ONLY : MCP2518FD_MODE_NORMAL_CAN20;

    portENTER_CRITICAL(&diagMux_);
    diag_.initialized = false;
    diag_.quiesceConfirmed = false;
    diag_.targetOpmod = targetMode;
    portEXIT_CRITICAL(&diagMux_);

    startSpiBusLocked();

    // 1. 唤醒振荡器并确认外部晶振稳定就绪
    writeReg32WakeNoCrcLocked(MCP2518FD_REG_OSC, MCP2518FD_OSC_SAFE_INIT);
    delayMicroseconds(500);
    if (!waitOscReadyLocked(MCP2518FD_OSC_TIMEOUT_US)) {
      recordInitFailure(MCP2518FD_STAGE_WAKE_OSC_TIMEOUT);
      return false;
    }
    uint32_t devId = 0u;
    if (readReg32CrcLocked(MCP2518FD_REG_DEVID, devId)) {
      portENTER_CRITICAL(&diagMux_);
      diag_.lastDevId = devId;
      portEXIT_CRITICAL(&diagMux_);
    }

    // 2. 安全软复位前置条件（DS20006027B §4.1.1 & 审查问题 #9/#16）：
    //    先请求 ABAT=1 + REQOP=0x04 并轮询确认 OPMOD==0x04；若超时严禁发 0x00 0x00！
    if (!requestAndConfirmOpmodLocked(MCP2518FD_MODE_CONFIG, true,
                                      MCP2518FD_MODE_TIMEOUT_US)) {
      recordInitFailure(MCP2518FD_STAGE_PRE_RESET_CONFIG_TIMEOUT);
      return false;
    }
    sendCheckedSpiResetCmdLocked();
    delay(3);
    if (!waitOscReadyLocked(MCP2518FD_OSC_TIMEOUT_US)) {
      recordInitFailure(MCP2518FD_STAGE_POST_RESET_CONFIG_TIMEOUT);
      return false;
    }
    uint32_t postResetCiCon = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_CICON, postResetCiCon) ||
        !mcp2518fdOpmodConfirmedPure(postResetCiCon, MCP2518FD_MODE_CONFIG)) {
      recordInitFailure(MCP2518FD_STAGE_POST_RESET_CONFIG_TIMEOUT);
      return false;
    }

    // 3. 立即锁定 IOCON（保护 GPIO9 / GPIO3 高阻输入，强制 TXCAN 推挽输出）
    if (!configureAndVerifyIoconLocked()) {
      recordInitFailure(MCP2518FD_STAGE_IOCON_VERIFY_FAIL);
      return false;
    }

    // 4. 开启 ECC 与 SPI CRC 监控，并将 2048B Message RAM 全片对齐清零
    if (!initEccAndZeroMessageRamLocked()) {
      recordInitFailure(MCP2518FD_STAGE_ECC_RAM_INIT_FAIL);
      return false;
    }

    // 5. 晶振频率实测校准（首次 Listen-Only 实测 20MHz / 40MHz，运行期软恢复复用已验分频）
    if (!calibrateCrystalInListenOnlyLocked()) {
      recordInitFailure(MCP2518FD_STAGE_CLOCK_CALIBRATION_FAIL);
      return false;
    }

    // 6. 写入并回读核验 CiCON 与 CiNBTCFG (精确 500.0 kbps @ 80.0%)
    const uint32_t cfgCiCon =
        mcp2518fdBuildCiConPure(MCP2518FD_MODE_CONFIG, false);
    uint32_t verifyCiCon = 0u;
    uint32_t verifyNbtcfg = 0u;
    if (!writeReg32CrcVerifiedLocked(MCP2518FD_REG_CICON, cfgCiCon) ||
        !readReg32CrcLocked(MCP2518FD_REG_CICON, verifyCiCon) ||
        !mcp2518fdCiConSafetyBitsValidPure(verifyCiCon) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CINBTCFG, cachedCiNbtcfg_) ||
        !readReg32CrcLocked(MCP2518FD_REG_CINBTCFG, verifyNbtcfg) ||
        verifyNbtcfg != cachedCiNbtcfg_) {
      recordInitFailure(MCP2518FD_STAGE_BITTIMING_VERIFY_FAIL);
      return false;
    }

    // 7. 在 Configuration(0x04) 下配置并回读核验 FIFO1(RX 32x8B)、FIFO2(TX 8x8B 受限重传) 与 Filter 0
    // 注意 (DS20006027B / DS20005678B)：CiFIFOUAm 用户地址指针仅在退出 Configuration(0x04)
    // 进入工作模式时由芯片硬件装填，因此控制字在步 7 校验，CiFIFOUA1/2 在步 9 切入工作态后立即校验
    if (!writeReg32CrcVerifiedLocked(MCP2518FD_REG_CITEFCON, 0u) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CITXQCON, 0u) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CIFIFOCON1,
                                     MCP2518FD_FIFOCON1_RX_CONFIG) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CIFIFOCON2,
                                     MCP2518FD_FIFOCON2_TX_CONFIG) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CIFLTCON0, 0u) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CIFLTOBJ0, 0u) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CIMASK0, 0u) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CIFLTCON0,
                                     MCP2518FD_FLTCON0_ACCEPT_ALL_FIFO1) ||
        !writeReg32CrcVerifiedLocked(MCP2518FD_REG_CIINT,
                                     MCP2518FD_CIINT_ENABLE_DEFAULT)) {
      recordInitFailure(MCP2518FD_STAGE_FIFO_FILTER_VERIFY_FAIL);
      return false;
    }

    uint32_t fcon1 = 0u, fcon2 = 0u, flt0 = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_CIFIFOCON1, fcon1) ||
        !readReg32CrcLocked(MCP2518FD_REG_CIFIFOCON2, fcon2) ||
        !readReg32CrcLocked(MCP2518FD_REG_CIFLTCON0, flt0) ||
        ((fcon1 & MCP2518FD_FIFOCON1_VERIFY_MASK) !=
         MCP2518FD_FIFOCON1_RX_CONFIG) ||
        ((fcon2 & MCP2518FD_FIFOCON2_VERIFY_MASK) !=
         MCP2518FD_FIFOCON2_TX_CONFIG) ||
        ((flt0 & 0xFFu) != MCP2518FD_FLTCON0_ACCEPT_ALL_FIFO1)) {
      recordInitFailure(MCP2518FD_STAGE_FIFO_FILTER_VERIFY_FAIL);
      return false;
    }

    // 8. 切入目标运行模式：Listen-Only (0x03) 或 Normal CAN 2.0 (0x06)，轮询确认到位
    if (!requestAndConfirmOpmodLocked(targetMode, false,
                                      MCP2518FD_MODE_TIMEOUT_US)) {
      recordInitFailure(MCP2518FD_STAGE_TARGET_OPMOD_TIMEOUT);
      return false;
    }

    // 9. 退出 Config(0x04) 后硬件已完成 RAM 基址装填（软件尚未发任何 UINC/TXREQ），立即核验初始 FIFOUA
    uint32_t ua1 = 0xFFFFu, ua2 = 0xFFFFu;
    if (!readReg32CrcLocked(MCP2518FD_REG_CIFIFOUA1, ua1) ||
        !readReg32CrcLocked(MCP2518FD_REG_CIFIFOUA2, ua2) ||
        ua1 != MCP2518FD_FIFO1_UA_BEGIN ||
        ua2 != MCP2518FD_FIFO2_UA_BEGIN) {
      noteFifoUaFault();
      (void)quiesceLocked(false);
      recordInitFailure(MCP2518FD_STAGE_FIFO_FILTER_VERIFY_FAIL);
      return false;
    }

    initialized_ = true;
    portENTER_CRITICAL(&diagMux_);
    diag_.initialized = true;
    diag_.quiesceConfirmed = false;
    diag_.inPlaceSafePark = false;
    diag_.bootParkReason = MCP2518FD_PARK_NONE;
    diag_.realBusOffLatched = false;
    diag_.lastInitFailStage = MCP2518FD_STAGE_OK;
    diag_.lastKnownOpmod = targetMode;
    portEXIT_CRITICAL(&diagMux_);
    return true;
  }

  bool quiesceLocked(bool releaseSpiBus) noexcept {
    initialized_ = false;
    // 从未触碰过 SPI/MCP2518FD 的纯 Setup 态无需发起外设通信即可确认未激活
    if (!hasTouchedHardware_ && !spiStarted_) {
      portENTER_CRITICAL(&diagMux_);
      diag_.initialized = false;
      diag_.quiesceConfirmed = true;
      portEXIT_CRITICAL(&diagMux_);
      return true;
    }

    // 若此前已确认停入 Config(0x04) 且释放了 SPI 总线，无条件幂等保持停机确认态，绝不重启 SPI
    bool alreadyConfirmed = false;
    portENTER_CRITICAL(&diagMux_);
    alreadyConfirmed = diag_.quiesceConfirmed && !spiStarted_;
    portEXIT_CRITICAL(&diagMux_);
    if (alreadyConfirmed) {
      return true;
    }

    if (!spiStarted_) {
      startSpiBusLocked();
    }

    (void)writeReg32CrcVerifiedLocked(MCP2518FD_REG_CIINT, 0u);
    const bool inConfig = requestAndConfirmOpmodLocked(
        MCP2518FD_MODE_CONFIG, true, MCP2518FD_MODE_TIMEOUT_US);
    if (!inConfig) {
      if (releaseSpiBus && spiStarted_) {
        spi_->end();
        spiStarted_ = false;
        pinMode(csPin_, OUTPUT);
        digitalWrite(csPin_, HIGH);
      }
      noteQuiesceFailure();
      return false;
    }

    // 停入 Config 后复位收发 FIFO，彻底清空待发槽位
    (void)writeSafeByteLocked(MCP2518FD_REG_CIFIFOCON2_CMD_BYTE,
                              MCP2518FD_FIFOCON_BYTE1_FRESET);
    (void)writeSafeByteLocked(MCP2518FD_REG_CIFIFOCON1_CMD_BYTE,
                              MCP2518FD_FIFOCON_BYTE1_FRESET);

    if (releaseSpiBus && spiStarted_) {
      spi_->end();
      spiStarted_ = false;
      pinMode(csPin_, OUTPUT);
      digitalWrite(csPin_, HIGH);
    }

    portENTER_CRITICAL(&diagMux_);
    diag_.initialized = false;
    diag_.quiesceConfirmed = true;
    diag_.lastKnownOpmod = MCP2518FD_MODE_CONFIG;
    portEXIT_CRITICAL(&diagMux_);
    return true;
  }

  bool inspectAndClearEccLocked(bool &outAnyEccFault,
                                bool &outDedFault) noexcept {
    outAnyEccFault = false;
    outDedFault = false;
    uint32_t eccSta = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_ECCSTA, eccSta)) {
      return false;
    }
    if ((eccSta & MCP2518FD_ECCSTA_ERR_MASK) == 0u) {
      return true;
    }
    outAnyEccFault = true;
    outDedFault = (eccSta & MCP2518FD_ECCSTA_DEDIF) != 0u;
    eccFaultLatched_ = true;
    const uint16_t errAddr = static_cast<uint16_t>(
        (eccSta >> MCP2518FD_ECCSTA_ERRADDR_SHIFT) &
        MCP2518FD_ECCSTA_ERRADDR_MASK);
    const uint32_t nowMs = static_cast<uint32_t>(millis());
    portENTER_CRITICAL(&diagMux_);
    if ((eccSta & MCP2518FD_ECCSTA_SECIF) != 0u) {
      diag_.eccSecCount++;
    }
    if (outDedFault) {
      diag_.eccDedCount++;
    }
    diag_.lastEccErrAddr = errAddr;
    diag_.lastFaultUptimeMs = nowMs;
    portEXIT_CRITICAL(&diagMux_);

    (void)writeSafeByteLocked(MCP2518FD_REG_ECCSTA_IF_BYTE, 0x00u);
    return true;
  }

  MCP2515::ERROR readMessageLocked(struct can_frame *frame) noexcept {
    if (!initialized_ || !spiStarted_ || needReinit_ || eccFaultLatched_) {
      return MCP2515::ERROR_FAIL;
    }

    // 有界遍历 FIFO1：若遇到被拒绝的 FDF/非法 DLC 帧，弹出该槽后继续读取后续合法 Classical CAN 帧，
    // 防止单帧异常报文提前中断 canTaskMcp 的整轮批量接收预算
    for (uint32_t slotScan = 0u; slotScan < MCP2518FD_FIFO1_RX_DEPTH; ++slotScan) {
      uint32_t fifoSta1 = 0u;
      if (!readReg32CrcLocked(MCP2518FD_REG_CIFIFOSTA1, fifoSta1)) {
        needReinit_ = true;
        (void)quiesceLocked(false);
        return MCP2515::ERROR_FAIL;
      }
      if ((fifoSta1 & MCP2518FD_FIFOSTA_RXOVIF) != 0u) {
        rxOverflowLatched_ = true;
        (void)writeSafeByteLocked(MCP2518FD_REG_CIFIFOSTA1_FLAG_BYTE,
                                  MCP2518FD_FIFOSTA1_CLEAR_RXOVIF_BYTE);
      }
      if ((fifoSta1 & MCP2518FD_FIFOSTA_TFNRFNIF) == 0u) {
        return MCP2515::ERROR_NOMSG;
      }

      uint32_t ua = 0xFFFFFFFFu;
      if (!readReg32CrcLocked(MCP2518FD_REG_CIFIFOUA1, ua) ||
          !mcp2518fdRxFifoUaValidPure(ua)) {
        noteFifoUaFault();
        needReinit_ = true;
        (void)quiesceLocked(false);
        return MCP2515::ERROR_FAIL;
      }

      uint8_t rawObj[MCP2518FD_MSG_OBJ_BYTES] = {};
      const uint16_t ramAddr = mcp2518fdFifoUaToRamAddrPure(ua);
      const bool readOk = readBytesCrcLocked(ramAddr, rawObj, sizeof(rawObj));
      bool eccFault = false;
      bool eccDed = false;
      const bool eccReadOk = inspectAndClearEccLocked(eccFault, eccDed);

      if (!readOk || !eccReadOk || eccFault) {
        // DS80000789E Errata #2 & 审查问题 #12：SEC 单比特自动纠错在硅片上不可靠，
        // 发生任何 SEC/DED 或 SPI CRC 失败一律停入 Config(0x04) 并触发全片 2KB RAM 清零重初始化，
        // 绝不送入业务层，也绝不在 1Hz 健康检查中继续报告 OK
        needReinit_ = true;
        (void)quiesceLocked(false);
        return MCP2515::ERROR_FAIL;
      }

      const Mcp2518fdRxDecodeStatusPure dec =
          mcp2518fdDecodeRxObjectPure(rawObj, *frame);
      if (!writeSafeByteLocked(MCP2518FD_REG_CIFIFOCON1_CMD_BYTE,
                               MCP2518FD_FIFOCON_BYTE1_UINC)) {
        needReinit_ = true;
        (void)quiesceLocked(false);
        return MCP2515::ERROR_FAIL;
      }

      if (dec == Mcp2518fdRxDecodeStatusPure::RejectedFdOrBrs) {
        portENTER_CRITICAL(&diagMux_);
        diag_.fdfRejectedCount++;
        diag_.lastFaultUptimeMs = static_cast<uint32_t>(millis());
        portEXIT_CRITICAL(&diagMux_);
        continue;
      }
      if (dec != Mcp2518fdRxDecodeStatusPure::Ok) {
        portENTER_CRITICAL(&diagMux_);
        diag_.dlcRejectedCount++;
        diag_.lastFaultUptimeMs = static_cast<uint32_t>(millis());
        portEXIT_CRITICAL(&diagMux_);
        continue;
      }
      return MCP2515::ERROR_OK;
    }
    return MCP2515::ERROR_NOMSG;
  }

  MCP2515::ERROR sendMessageLocked(
      const uint8_t rawObj[MCP2518FD_MSG_OBJ_BYTES]) noexcept {
    if (!initialized_ || !spiStarted_ || needReinit_ || eccFaultLatched_ ||
        canUsbPassive()) {
      noteTxBlocked();
      return MCP2515::ERROR_FAIL;
    }

    // 确认硬件当前确实处于 Normal CAN 2.0 (0x06)，防止 SERR2LOM 已退只听仍盲排队列
    uint32_t cicon = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_CICON, cicon)) {
      needReinit_ = true;
      (void)quiesceLocked(false);
      return MCP2515::ERROR_FAIL;
    }
    const uint8_t opmod = mcp2518fdOpmodPure(cicon);
    portENTER_CRITICAL(&diagMux_);
    diag_.lastCiCon = cicon;
    diag_.lastKnownOpmod = opmod;
    portEXIT_CRITICAL(&diagMux_);
    if (!mcp2518fdOpmodConfirmedPure(cicon, MCP2518FD_MODE_NORMAL_CAN20)) {
      noteTxBlocked();
      if (opmod != MCP2518FD_MODE_LISTEN_ONLY) {
        needReinit_ = true;
        (void)quiesceLocked(false);
      }
      return MCP2515::ERROR_FAIL;
    }

    uint32_t fifoSta2 = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_CIFIFOSTA2, fifoSta2)) {
      needReinit_ = true;
      (void)quiesceLocked(false);
      return MCP2515::ERROR_FAIL;
    }
    if ((fifoSta2 & MCP2518FD_FIFOSTA_TFNRFNIF) == 0u) {
      return MCP2515::ERROR_ALLTXBUSY;
    }

    uint32_t ua = 0u;
    if (!readReg32CrcLocked(MCP2518FD_REG_CIFIFOUA2, ua) ||
        !mcp2518fdTxFifoUaValidPure(ua)) {
      noteFifoUaFault();
      needReinit_ = true;
      (void)quiesceLocked(false);
      return MCP2515::ERROR_FAIL;
    }

    // 用 WRITE_CRC 写入 16B 槽位并校验 CRC(0xE08) 与 ECCSTA(0xE10) 零错后才允许触发 TXREQ！
    const uint16_t ramAddr = mcp2518fdFifoUaToRamAddrPure(ua);
    const bool writeOk =
        writeBytesCrcVerifiedLocked(ramAddr, rawObj, MCP2518FD_MSG_OBJ_BYTES);
    bool eccFault = false;
    bool eccDed = false;
    const bool eccReadOk = inspectAndClearEccLocked(eccFault, eccDed);
    if (!writeOk || !eccReadOk || eccFault) {
      // 严禁置位 TXREQ！立即中止进入 Config(0x04) 并置位恢复标志
      needReinit_ = true;
      (void)quiesceLocked(false);
      return MCP2515::ERROR_FAIL;
    }

    if (!writeSafeByteLocked(MCP2518FD_REG_CIFIFOCON2_CMD_BYTE,
                             MCP2518FD_FIFOCON_BYTE1_UINC_TXREQ)) {
      needReinit_ = true;
      (void)quiesceLocked(false);
      return MCP2515::ERROR_FAIL;
    }
    return MCP2515::ERROR_OK;
  }

  uint8_t getErrorFlagsLocked() noexcept {
    if (!initialized_ || !spiStarted_ || needReinit_ || eccFaultLatched_) {
      return MCP2518FD_EFLG_TXBO;
    }
    uint32_t cicon = 0u, trec = 0u, fifoSta1 = 0u;
    bool eccFault = false, eccDed = false;
    if (!readReg32CrcLocked(MCP2518FD_REG_CICON, cicon) ||
        !readReg32CrcLocked(MCP2518FD_REG_CITREC, trec) ||
        !readReg32CrcLocked(MCP2518FD_REG_CIFIFOSTA1, fifoSta1) ||
        !inspectAndClearEccLocked(eccFault, eccDed)) {
      needReinit_ = true;
      (void)quiesceLocked(false);
      return MCP2518FD_EFLG_TXBO;
    }

    const uint8_t opmod = mcp2518fdOpmodPure(cicon);
    if ((fifoSta1 & MCP2518FD_FIFOSTA_RXOVIF) != 0u) {
      rxOverflowLatched_ = true;
    }
    const bool unexpectedModeDrop =
        (opmod == MCP2518FD_MODE_RESTRICTED) ||
        (!canUsbPassive() && opmod != MCP2518FD_MODE_NORMAL_CAN20) ||
        (canUsbPassive() && opmod != MCP2518FD_MODE_LISTEN_ONLY);

    bool realBusOff = false;
    portENTER_CRITICAL(&diagMux_);
    diag_.lastCiCon = cicon;
    diag_.lastCiTrec = trec;
    diag_.lastKnownOpmod = opmod;
    if (opmod != MCP2518FD_MODE_CONFIG &&
        (trec & MCP2518FD_TREC_TXBO) != 0u) {
      diag_.realBusOffLatched = true;
    }
    realBusOff = diag_.realBusOffLatched;
    portEXIT_CRITICAL(&diagMux_);

    if (eccFault || eccFaultLatched_ || unexpectedModeDrop) {
      needReinit_ = true;
      (void)quiesceLocked(false);
      return MCP2518FD_EFLG_TXBO;
    }

    return mcp2518fdMapTrecToEflgPure(trec, opmod, realBusOff,
                                      rxOverflowLatched_);
  }

  void recordInitFailure(Mcp2518fdInitFailStage stage) noexcept {
    const uint32_t nowMs = static_cast<uint32_t>(millis());
    portENTER_CRITICAL(&diagMux_);
    diag_.initialized = false;
    diag_.lastInitFailStage = static_cast<uint8_t>(stage);
    diag_.lastFaultUptimeMs = nowMs;
    portEXIT_CRITICAL(&diagMux_);
  }

  void noteSpiCrcError() noexcept {
    const uint32_t nowMs = static_cast<uint32_t>(millis());
    portENTER_CRITICAL(&diagMux_);
    diag_.spiCrcErrorCount++;
    diag_.lastFaultUptimeMs = nowMs;
    portEXIT_CRITICAL(&diagMux_);
  }

  void noteFifoUaFault() noexcept {
    const uint32_t nowMs = static_cast<uint32_t>(millis());
    portENTER_CRITICAL(&diagMux_);
    diag_.fifoUaFaultCount++;
    diag_.lastFaultUptimeMs = nowMs;
    portEXIT_CRITICAL(&diagMux_);
  }

  void noteTxBlocked() noexcept {
    portENTER_CRITICAL(&diagMux_);
    diag_.txBlockedPassiveOrModeCount++;
    portEXIT_CRITICAL(&diagMux_);
  }

  void noteQuiesceFailure() noexcept {
    const uint32_t nowMs = static_cast<uint32_t>(millis());
    portENTER_CRITICAL(&diagMux_);
    diag_.quiesceConfirmed = false;
    diag_.quiesceFailCount++;
    diag_.lastFaultUptimeMs = nowMs;
    portEXIT_CRITICAL(&diagMux_);
  }
};

#endif // T2CAN_CAN_A_FD
