// ============================================================================
// [WARNING / 严正安全警告] LILYGO T-2CAN FD (H784-A) 独立离线台架验证程序
// ----------------------------------------------------------------------------
// OFF-VEHICLE BENCH USE ONLY — NEVER FLASH OR CONNECT TO A VEHICLE!
// 本 Sketch 与实车固件物理隔离，仅限在完全脱离车辆线束的独立实验台架上运行！
// 严禁将本程序刷入任何准备接车的板卡，严禁在连接车辆OBD/X179线束时上电运行！
//
// 台架必检前置项（闭环安全审查报告第 1/2/4/5/6/7/13/14/31 条）：
// 1. 断电无外接状态下先实测板载终端电阻 RZ1/RZ2 (标称各 120 Ω) 及四线绝缘/导通；
// 2. 使用带限流保护的独立可调稳压电源供电，分别实测 U6 反馈点(D2前)、VCC_5V 及
//    U1/U2 (TD501MCAN, 规格 4.75V-5.25V) 实际带载管脚电压，勿仅凭 USB 供电签收发器；
// 3. 明确区分收发器隔离地 CANG(直连 SGNDA/SGNDB)、DGNDA/DGNDB(经 1MΩ||1nF) 与主控 GND；
// 4. 记录 MCP2518FD Pin 8 <-> ESP32-S3 IO3 间触点 SW 通断状态；本程序绝不驱动 GPIO9/GPIO3；
// 5. Internal Loopback (0x02) 仅验证芯片内部数字链路与 SPI/ECC，不代表物理收发器合格；
//    收发器、差分波形与 Listen-Only 零 ACK 必须配合外部已知良好的独立 USB-CAN 节点与示波器核验。
// ============================================================================

#include <Arduino.h>
#include <SPI.h>
#include <driver/twai.h>
#include <esp_timer.h>

#include "../../mcp2518fd_can_a_pure.h"

namespace {

// H784-A 板载引脚常量（严禁触碰 GPIO 9 与 GPIO 3）
constexpr int kPinMcpSclk = 12;
constexpr int kPinMcpMosi = 11;
constexpr int kPinMcpMiso = 13;
constexpr int kPinMcpCs = 10;
constexpr int kPinMcpInt = 8;
constexpr uint32_t kMcpSpiHz = 8000000UL;

constexpr gpio_num_t kPinTwaiTx = GPIO_NUM_7;
constexpr gpio_num_t kPinTwaiRx = GPIO_NUM_6;

struct BenchCanFrame {
  uint32_t can_id;
  uint8_t can_dlc;
  uint8_t data[8];
};

SPISettings gSpiSettings(kMcpSpiHz, MSBFIRST, SPI_MODE0);
bool gBenchListenOnly = true;
bool gClockValid = false;
uint32_t gNominalSysclkHz = 0u;
uint32_t gMeasuredSysclkHz = 0u;
uint32_t gActiveCiNbtcfg = 0u;
bool gTwaiInstalled = false;
uint32_t gCanARxTotal = 0u;
uint32_t gCanBRxTotal = 0u;

void spiTransferFrame(const uint8_t *tx, uint8_t *rx, size_t len) {
  SPI.beginTransaction(gSpiSettings);
  digitalWrite(kPinMcpCs, LOW);
  SPI.transferBytes(tx, rx, static_cast<uint32_t>(len));
  digitalWrite(kPinMcpCs, HIGH);
  SPI.endTransaction();
}

void writeWakeOscNoCrc(uint32_t val) {
  uint8_t tx[6] = {};
  uint8_t rx[6] = {};
  const uint16_t cmd = static_cast<uint16_t>(MCP2518FD_SPI_CMD_WRITE | MCP2518FD_REG_OSC);
  tx[0] = static_cast<uint8_t>(cmd >> 8u);
  tx[1] = static_cast<uint8_t>(cmd & 0xFFu);
  mcp2518fdPutLe32Pure(tx + 2u, val);
  spiTransferFrame(tx, rx, sizeof(tx));
}

bool readBytesCrc(uint16_t addr, uint8_t *out, size_t nBytes) {
  uint8_t tx[72] = {};
  uint8_t rx[72] = {};
  const size_t frameLen = mcp2518fdBuildReadCrcTxFramePure(addr, nBytes, tx, sizeof(tx));
  if (frameLen == 0u) {
    return false;
  }
  for (uint8_t attempt = 0u; attempt < 3u; ++attempt) {
    spiTransferFrame(tx, rx, frameLen);
    if (mcp2518fdVerifyReadCrcRxFramePure(tx, rx, nBytes, out)) {
      return true;
    }
    if ((attempt + 1u) < 3u) {
      delayMicroseconds(15);
    }
  }
  return false;
}

bool readReg32Crc(uint16_t addr, uint32_t &outVal) {
  uint8_t raw[4] = {};
  if (!readBytesCrc(addr, raw, sizeof(raw))) {
    return false;
  }
  outVal = mcp2518fdGetLe32Pure(raw);
  return true;
}

bool checkChipCrcClean() {
  uint32_t crcReg = 0u;
  if (!readReg32Crc(MCP2518FD_REG_CRC, crcReg)) {
    return false;
  }
  if ((crcReg & MCP2518FD_CRC_ERR_MASK) != 0u) {
    uint8_t clrTx[5] = {};
    uint8_t clrRx[5] = {};
    if (mcp2518fdBuildWriteSafeFramePure(MCP2518FD_REG_CRC_IF_BYTE, 0x00u, clrTx)) {
      spiTransferFrame(clrTx, clrRx, sizeof(clrTx));
    }
    return false;
  }
  return true;
}

bool writeBytesCrc(uint16_t addr, const uint8_t *data, size_t nBytes) {
  uint8_t tx[72] = {};
  uint8_t rx[72] = {};
  const size_t frameLen = mcp2518fdBuildWriteCrcFramePure(addr, data, nBytes, tx, sizeof(tx));
  if (frameLen == 0u) {
    return false;
  }
  spiTransferFrame(tx, rx, frameLen);
  return checkChipCrcClean();
}

bool writeReg32Crc(uint16_t addr, uint32_t val) {
  uint8_t raw[4] = {};
  mcp2518fdPutLe32Pure(raw, val);
  return writeBytesCrc(addr, raw, sizeof(raw));
}

bool writeSafeByte(uint16_t addr, uint8_t val) {
  uint8_t tx[5] = {};
  uint8_t rx[5] = {};
  if (!mcp2518fdBuildWriteSafeFramePure(addr, val, tx)) {
    return false;
  }
  spiTransferFrame(tx, rx, sizeof(tx));
  return checkChipCrcClean();
}

// 台架专用模式切换（允许台架自检使用 Internal Loopback 0x02，仍严禁 External Loopback 0x05）
bool setBenchOpmod(uint8_t mode, bool abortTx = false) {
  if (mode == MCP2518FD_MODE_MIXED_FORBIDDEN ||
      mode == MCP2518FD_MODE_EXT_LOOPBACK_FORBIDDEN) {
    return false;
  }
  const uint32_t ciconReq =
      (abortTx ? MCP2518FD_CICON_ABAT : 0u) |
      (static_cast<uint32_t>(mode & 0x07u) << MCP2518FD_CICON_REQOP_SHIFT) |
      MCP2518FD_CICON_SAFE_FLAGS;
  if (!writeReg32Crc(MCP2518FD_REG_CICON, ciconReq)) {
    return false;
  }
  const uint64_t startUs = static_cast<uint64_t>(esp_timer_get_time());
  while ((static_cast<uint64_t>(esp_timer_get_time()) - startUs) < 25000ULL) {
    uint32_t cicon = 0u;
    if (readReg32Crc(MCP2518FD_REG_CICON, cicon) &&
        mcp2518fdOpmodConfirmedPure(cicon, mode)) {
      return true;
    }
    delayMicroseconds(100);
  }
  return false;
}

bool waitOscReady() {
  const uint64_t startUs = static_cast<uint64_t>(esp_timer_get_time());
  while ((static_cast<uint64_t>(esp_timer_get_time()) - startUs) < 30000ULL) {
    uint32_t osc = 0u;
    if (readReg32Crc(MCP2518FD_REG_OSC, osc) && mcp2518fdOscReadyPure(osc)) {
      return true;
    }
    delayMicroseconds(250);
  }
  return false;
}

// 在 Configuration (0x04) 下配置并回读核验控制字；CiFIFOUA 必须在退出 Config 进入工作态后调用 verifyInitialFifoUserAddresses() 校验
bool configureFifosAndFilterInConfig(uint32_t ciNbtcfg) {
  if (!writeReg32Crc(MCP2518FD_REG_CINBTCFG, ciNbtcfg) ||
      !writeReg32Crc(MCP2518FD_REG_CITEFCON, 0u) ||
      !writeReg32Crc(MCP2518FD_REG_CITXQCON, 0u) ||
      !writeReg32Crc(MCP2518FD_REG_CIFIFOCON1, MCP2518FD_FIFOCON1_RX_CONFIG) ||
      !writeReg32Crc(MCP2518FD_REG_CIFIFOCON2, MCP2518FD_FIFOCON2_TX_CONFIG) ||
      !writeReg32Crc(MCP2518FD_REG_CIFLTCON0, 0u) ||
      !writeReg32Crc(MCP2518FD_REG_CIFLTOBJ0, 0u) ||
      !writeReg32Crc(MCP2518FD_REG_CIMASK0, 0u) ||
      !writeReg32Crc(MCP2518FD_REG_CIFLTCON0, MCP2518FD_FLTCON0_ACCEPT_ALL_FIFO1) ||
      !writeReg32Crc(MCP2518FD_REG_CIINT, MCP2518FD_CIINT_ENABLE_DEFAULT)) {
    return false;
  }
  uint32_t fcon1 = 0u, fcon2 = 0u, flt0 = 0u, nbtRead = 0u;
  return readReg32Crc(MCP2518FD_REG_CINBTCFG, nbtRead) &&
         readReg32Crc(MCP2518FD_REG_CIFIFOCON1, fcon1) &&
         readReg32Crc(MCP2518FD_REG_CIFIFOCON2, fcon2) &&
         readReg32Crc(MCP2518FD_REG_CIFLTCON0, flt0) &&
         (nbtRead == ciNbtcfg) &&
         ((fcon1 & MCP2518FD_FIFOCON1_VERIFY_MASK) == MCP2518FD_FIFOCON1_RX_CONFIG) &&
         ((fcon2 & MCP2518FD_FIFOCON2_VERIFY_MASK) == MCP2518FD_FIFOCON2_TX_CONFIG) &&
         ((flt0 & 0xFFu) == MCP2518FD_FLTCON0_ACCEPT_ALL_FIFO1);
}

bool verifyInitialFifoUserAddresses() {
  uint32_t ua1 = 0xFFFFu, ua2 = 0xFFFFu;
  return readReg32Crc(MCP2518FD_REG_CIFIFOUA1, ua1) &&
         readReg32Crc(MCP2518FD_REG_CIFIFOUA2, ua2) &&
         (ua1 == MCP2518FD_FIFO1_UA_BEGIN) &&
         (ua2 == MCP2518FD_FIFO2_UA_BEGIN);
}

bool reconfigureTwai(bool listenOnly) {
  if (gTwaiInstalled) {
    twai_status_info_t st = {};
    if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_RUNNING) {
      (void)twai_stop();
    }
    (void)twai_driver_uninstall();
    gTwaiInstalled = false;
  }
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      kPinTwaiTx, kPinTwaiRx,
      listenOnly ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL);
  g.rx_queue_len = 128;
  g.tx_queue_len = 16;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) {
    return false;
  }
  gTwaiInstalled = true;
  if (twai_start() != ESP_OK) {
    (void)twai_driver_uninstall();
    gTwaiInstalled = false;
    return false;
  }
  return true;
}

bool sendCanAFrame(const BenchCanFrame &frame) {
  if (gBenchListenOnly) {
    Serial.println("[BENCH] Refused TX on CAN A: currently in Listen-Only mode ('L').");
    return false;
  }
  uint32_t cicon = 0u, sta2 = 0u, ua2 = 0u, eccSta = 0u;
  if (!readReg32Crc(MCP2518FD_REG_CICON, cicon) ||
      !mcp2518fdOpmodConfirmedPure(cicon, MCP2518FD_MODE_NORMAL_CAN20)) {
    Serial.println("[BENCH] CAN A TX aborted: OPMOD is not Normal CAN 2.0 (0x06)!");
    return false;
  }
  if (!readReg32Crc(MCP2518FD_REG_CIFIFOSTA2, sta2) ||
      ((sta2 & MCP2518FD_FIFOSTA_TFNRFNIF) == 0u)) {
    Serial.println("[BENCH] CAN A TX FIFO2 full!");
    return false;
  }
  if (!readReg32Crc(MCP2518FD_REG_CIFIFOUA2, ua2) ||
      !mcp2518fdTxFifoUaValidPure(ua2)) {
    Serial.printf("[BENCH] CAN A invalid FIFOUA2=0x%03lX!\n", (unsigned long)ua2);
    return false;
  }
  uint8_t rawObj[16] = {};
  if (!mcp2518fdEncodeTxObjectPure(frame, rawObj)) {
    return false;
  }
  if (!writeBytesCrc(mcp2518fdFifoUaToRamAddrPure(ua2), rawObj, sizeof(rawObj)) ||
      !readReg32Crc(MCP2518FD_REG_ECCSTA, eccSta) ||
      ((eccSta & MCP2518FD_ECCSTA_ERR_MASK) != 0u)) {
    Serial.println("[BENCH] CAN A WRITE_CRC / ECC fault; TXREQ NOT set!");
    (void)setBenchOpmod(MCP2518FD_MODE_CONFIG, true);
    return false;
  }
  return writeSafeByte(MCP2518FD_REG_CIFIFOCON2_CMD_BYTE,
                       MCP2518FD_FIFOCON_BYTE1_UINC_TXREQ);
}

bool pollCanAFrame(BenchCanFrame &outFrame) {
  for (uint32_t slotScan = 0u; slotScan < MCP2518FD_FIFO1_RX_DEPTH; ++slotScan) {
    uint32_t sta1 = 0u;
    if (!readReg32Crc(MCP2518FD_REG_CIFIFOSTA1, sta1)) {
      return false;
    }
    if ((sta1 & MCP2518FD_FIFOSTA_RXOVIF) != 0u) {
      (void)writeSafeByte(MCP2518FD_REG_CIFIFOSTA1_FLAG_BYTE,
                          MCP2518FD_FIFOSTA1_CLEAR_RXOVIF_BYTE);
      Serial.println("[BENCH-WARN] CAN A FIFO1 RXOVIF cleared");
    }
    if ((sta1 & MCP2518FD_FIFOSTA_TFNRFNIF) == 0u) {
      return false;
    }
    uint32_t ua1 = 0xFFFFu, eccSta = 0u;
    if (!readReg32Crc(MCP2518FD_REG_CIFIFOUA1, ua1) ||
        !mcp2518fdRxFifoUaValidPure(ua1)) {
      Serial.printf("[BENCH-ERR] Invalid RX FIFOUA1=0x%03lX\n", (unsigned long)ua1);
      return false;
    }
    uint8_t rawObj[16] = {};
    const bool okRead = readBytesCrc(mcp2518fdFifoUaToRamAddrPure(ua1), rawObj, sizeof(rawObj));
    const bool okEcc = readReg32Crc(MCP2518FD_REG_ECCSTA, eccSta) &&
                       ((eccSta & MCP2518FD_ECCSTA_ERR_MASK) == 0u);
    (void)writeSafeByte(MCP2518FD_REG_CIFIFOCON1_CMD_BYTE, MCP2518FD_FIFOCON_BYTE1_UINC);
    if (!okRead || !okEcc) {
      (void)writeSafeByte(MCP2518FD_REG_ECCSTA_IF_BYTE, 0x00u);
      Serial.println("[BENCH-ERR] RX READ_CRC or ECC error — frame discarded");
      return false;
    }
    const Mcp2518fdRxDecodeStatusPure dec = mcp2518fdDecodeRxObjectPure(rawObj, outFrame);
    if (dec == Mcp2518fdRxDecodeStatusPure::Ok) {
      return true;
    }
    Serial.printf("[BENCH-WARN] Rejected non-Classical CAN 2.0 frame (status=%u)\n",
                  static_cast<unsigned>(dec));
  }
  return false;
}

void printSafetyBanner() {
  Serial.println();
  Serial.println("========================================================================");
  Serial.println("  [WARNING / 严正安全警告] T-2CAN FD (H784-A) 离车独立台架验证程序");
  Serial.println("  OFF-VEHICLE BENCH USE ONLY — NEVER FLASH OR CONNECT TO A VEHICLE!");
  Serial.println("  严禁接车使用！GPIO9(Pin9 XSTBY/INT0#) 与 GPIO3(Pin8 INT1#) 全程高阻不触碰");
  Serial.println("========================================================================");
  Serial.println("  串口交互命令 (115200):");
  Serial.println("    H / ? : 打印本帮助菜单与物理层必检清单");
  Serial.println("    S     : 重新执行离线控制器自检 (SPI CRC + 2KB ECC + CiTBC 测频 + 内部回环 0x02)");
  Serial.println("    L     : 切换双路至硬件只听模式 Listen-Only (CAN A=0x03, CAN B=LISTEN_ONLY) [默认]");
  Serial.println("    N     : 切换双路至 Normal CAN 2.0 @ 500kbps (仅限配合独立外部 USB-CAN 分析仪对测)");
  Serial.println("    A     : 在 Normal 模式下由 CAN A 发送 1 帧 0x518 并核验外部节点 ACK 与错误计数");
  Serial.println("    B     : 在 Normal 模式下由 CAN B 发送 1 帧 0x519 并核验外部节点 ACK 与错误计数");
  Serial.println("    D     : 打印 CAN A (MCP2518FD) 与 CAN B (TWAI) 实时寄存器诊断快照");
  Serial.println("========================================================================");
}

bool runOfflineControllerSuite() {
  Serial.println("\n[STAGE 1] SPI SFR 唤醒、受检软复位与 IOCON 引脚禁区核验...");
  writeWakeOscNoCrc(MCP2518FD_OSC_SAFE_INIT);
  delay(1);
  if (!waitOscReady()) {
    Serial.println("  [FAIL] OSC 未就绪 (检查供电与 SPI 连线)");
    return false;
  }
  uint32_t osc = 0u, devId = 0u;
  (void)readReg32Crc(MCP2518FD_REG_OSC, osc);
  (void)readReg32Crc(MCP2518FD_REG_DEVID, devId);
  Serial.printf("  OSC=0x%08lX DEVID=0x%08lX\n", (unsigned long)osc, (unsigned long)devId);

  if (!setBenchOpmod(MCP2518FD_MODE_CONFIG, true)) {
    Serial.println("  [FAIL] 复位前未能确认进入 Configuration(0x04)，已拒绝发送 SPI RESET！");
    return false;
  }
  const uint8_t rstCmd[2] = {0x00u, 0x00u};
  uint8_t rstRx[2] = {};
  spiTransferFrame(rstCmd, rstRx, sizeof(rstCmd));
  delay(3);
  uint32_t postCiCon = 0u;
  if (!waitOscReady() || !readReg32Crc(MCP2518FD_REG_CICON, postCiCon) ||
      !mcp2518fdOpmodConfirmedPure(postCiCon, MCP2518FD_MODE_CONFIG)) {
    Serial.println("  [FAIL] SPI RESET 后未能确认处于 Configuration(0x04)");
    return false;
  }

  const uint8_t ioconLow[2] = {MCP2518FD_IOCON_BYTE0_SAFE, MCP2518FD_IOCON_BYTE1_SAFE};
  uint32_t ioconRead = 0u;
  if (!writeBytesCrc(MCP2518FD_REG_IOCON, ioconLow, sizeof(ioconLow)) ||
      !writeSafeByte(MCP2518FD_REG_IOCON_PM_BYTE, MCP2518FD_IOCON_BYTE3_SAFE) ||
      !readReg32Crc(MCP2518FD_REG_IOCON, ioconRead) ||
      !mcp2518fdIoconReadbackValidPure(ioconRead)) {
    Serial.printf("  [FAIL] IOCON 回读校验失败: 0x%08lX\n", (unsigned long)ioconRead);
    return false;
  }
  Serial.printf("  [PASS] Stage 1 通过: CiCON=0x%08lX IOCON=0x%08lX (PM0/1=1, TRIS0/1=1, TXCANOD=0)\n",
                (unsigned long)postCiCon, (unsigned long)ioconRead);

  Serial.println("[STAGE 2] 2048B ECC Message RAM (0x400..0xBFF) 全片清零与读写校验...");
  if (!writeReg32Crc(MCP2518FD_REG_CRC, MCP2518FD_CRC_CRCERRIE | MCP2518FD_CRC_FERRIE) ||
      !writeSafeByte(MCP2518FD_REG_ECCCON, static_cast<uint8_t>(MCP2518FD_ECCCON_SAFE_ENABLE))) {
    Serial.println("  [FAIL] CRC/ECCCON 使能失败");
    return false;
  }
  uint8_t patBlock[64] = {};
  memset(patBlock, 0xA5, sizeof(patBlock));
  for (uint16_t off = 0u; off < MCP2518FD_RAM_SIZE; off = static_cast<uint16_t>(off + 64u)) {
    if (!writeBytesCrc(static_cast<uint16_t>(MCP2518FD_RAM_BASE + off), patBlock, sizeof(patBlock))) {
      Serial.printf("  [FAIL] RAM 图案写入失败 @ 0x%03X\n", (unsigned)(MCP2518FD_RAM_BASE + off));
      return false;
    }
  }
  (void)writeSafeByte(MCP2518FD_REG_ECCSTA_IF_BYTE, 0x00u);
  uint8_t zeroBlock[64] = {};
  uint8_t verifyBlock[64] = {};
  for (uint16_t off = 0u; off < MCP2518FD_RAM_SIZE; off = static_cast<uint16_t>(off + 64u)) {
    const uint16_t addr = static_cast<uint16_t>(MCP2518FD_RAM_BASE + off);
    if (!readBytesCrc(addr, verifyBlock, sizeof(verifyBlock)) ||
        memcmp(verifyBlock, patBlock, sizeof(patBlock)) != 0 ||
        !writeBytesCrc(addr, zeroBlock, sizeof(zeroBlock)) ||
        !readBytesCrc(addr, verifyBlock, sizeof(verifyBlock)) ||
        memcmp(verifyBlock, zeroBlock, sizeof(zeroBlock)) != 0) {
      Serial.printf("  [FAIL] RAM 回读校验失败 @ 0x%03X\n", (unsigned)addr);
      return false;
    }
  }
  uint32_t eccSta = 0u;
  if (!readReg32Crc(MCP2518FD_REG_ECCSTA, eccSta) ||
      ((eccSta & MCP2518FD_ECCSTA_ERR_MASK) != 0u)) {
    Serial.printf("  [FAIL] ECCSTA 存在异常标志: 0x%08lX\n", (unsigned long)eccSta);
    return false;
  }
  Serial.println("  [PASS] Stage 2 通过: 2048B Message RAM 0xA5/0x00 双向带 CRC 校验零错误");

  Serial.println("[STAGE 3] Listen-Only (0x03) 静默态 CiTBC 晶振频率实测...");
  (void)writeReg32Crc(MCP2518FD_REG_CINBTCFG, MCP2518FD_NBTCFG_500K_40MHZ);
  (void)writeReg32Crc(MCP2518FD_REG_CITBC, 0u);
  (void)writeReg32Crc(MCP2518FD_REG_CITSCON, MCP2518FD_TSCON_CAL_ENABLE);
  if (!setBenchOpmod(MCP2518FD_MODE_LISTEN_ONLY, false)) {
    Serial.println("  [FAIL] 无法切入 Listen-Only (0x03) 进行测频");
    return false;
  }
  uint32_t tbc0 = 0u, tbc1 = 0u;
  uint64_t t0Us = 0ULL, t1Us = 0ULL;
  bool sampleWindowOk = false;
  // 首尾均在 readReg32Crc 紧后对称采样 esp_timer，且要求单笔 SPI 读耗时 <=500us 排除抢占失真（对齐实车驱动）
  for (uint8_t round = 0u; round < 3u; ++round) {
    const uint64_t r0BeforeUs = static_cast<uint64_t>(esp_timer_get_time());
    const bool readStartOk = readReg32Crc(MCP2518FD_REG_CITBC, tbc0);
    t0Us = static_cast<uint64_t>(esp_timer_get_time());
    if (!readStartOk) {
      break;
    }
    if ((t0Us - r0BeforeUs) > 500ULL) {
      continue;
    }

    while ((static_cast<uint64_t>(esp_timer_get_time()) - t0Us) < 25000ULL) {
      delayMicroseconds(500);
    }

    const uint64_t r1BeforeUs = static_cast<uint64_t>(esp_timer_get_time());
    const bool readEndOk = readReg32Crc(MCP2518FD_REG_CITBC, tbc1);
    t1Us = static_cast<uint64_t>(esp_timer_get_time());
    if (!readEndOk) {
      break;
    }
    if ((t1Us - r1BeforeUs) <= 500ULL && t1Us > t0Us) {
      sampleWindowOk = true;
      break;
    }
  }
  const bool backToCfg = setBenchOpmod(MCP2518FD_MODE_CONFIG, true);
  (void)writeReg32Crc(MCP2518FD_REG_CITSCON, 0u);
  if (!sampleWindowOk || !backToCfg) {
    Serial.println("  [FAIL] CiTBC 采样窗口异常或退回 Config(0x04) 失败");
    return false;
  }
  const uint32_t deltaTicks = static_cast<uint32_t>(tbc1 - tbc0);
  const uint64_t elapsedUs = t1Us - t0Us;
  const Mcp2518fdClockCalResultPure cal = mcp2518fdClassifySysclkPure(deltaTicks, elapsedUs);
  Serial.printf("  实测窗口=%llu us, CiTBC增量=%lu ticks -> 折算 SYSCLK=%lu Hz\n",
                (unsigned long long)elapsedUs, (unsigned long)deltaTicks,
                (unsigned long)cal.measuredSysclkHz);
  if (!cal.valid) {
    gClockValid = false;
    Serial.println("  [FAIL] 晶振频率超出 20MHz±2% / 40MHz±2% 安全窗口 -> Fail-Closed！");
    return false;
  }
  gClockValid = true;
  gMeasuredSysclkHz = cal.measuredSysclkHz;
  gNominalSysclkHz = cal.nominalSysclkHz;
  gActiveCiNbtcfg = cal.ciNbtcfg;
  Serial.printf("  [PASS] Stage 3 通过: 识别为 %lu MHz 晶振 -> CiNBTCFG=0x%08lX (500.0 kbps @ 80.0%%)\n",
                (unsigned long)(cal.nominalSysclkHz / 1000000u),
                (unsigned long)cal.ciNbtcfg);

  Serial.println("[STAGE 4] 控制器内部数字回环 Internal Loopback (0x02) 自检 (不驱动外部收发器)...");
  if (!configureFifosAndFilterInConfig(gActiveCiNbtcfg) ||
      !setBenchOpmod(MCP2518FD_MODE_INT_LOOPBACK, false) ||
      !verifyInitialFifoUserAddresses()) {
    Serial.println("  [FAIL] 无法进入 Internal Loopback (0x02) 或初始 CiFIFOUA1/2 偏移异常");
    (void)setBenchOpmod(MCP2518FD_MODE_CONFIG, true);
    return false;
  }
  const BenchCanFrame txStd = {0x123u, 8u, {0xDEu, 0xADu, 0xBEu, 0xEFu, 0x25u, 0x18u, 0xFDu, 0x01u}};
  const BenchCanFrame txExt = {MCP2518FD_CAN_EFF_FLAG | 0x18DAF110u, 4u, {0x55u, 0xAAu, 0x5Au, 0xA5u}};
  for (int idx = 0; idx < 2; ++idx) {
    const BenchCanFrame &src = (idx == 0) ? txStd : txExt;
    uint32_t ua2 = 0u;
    uint8_t obj[16] = {};
    if (!readReg32Crc(MCP2518FD_REG_CIFIFOUA2, ua2) ||
        !mcp2518fdTxFifoUaValidPure(ua2) ||
        !mcp2518fdEncodeTxObjectPure(src, obj) ||
        !writeBytesCrc(mcp2518fdFifoUaToRamAddrPure(ua2), obj, sizeof(obj)) ||
        !writeSafeByte(MCP2518FD_REG_CIFIFOCON2_CMD_BYTE, MCP2518FD_FIFOCON_BYTE1_UINC_TXREQ)) {
      Serial.println("  [FAIL] Internal Loopback 入队失败");
      (void)setBenchOpmod(MCP2518FD_MODE_CONFIG, true);
      return false;
    }
    delay(2);
    BenchCanFrame rx = {};
    if (!pollCanAFrame(rx) || rx.can_id != src.can_id || rx.can_dlc != src.can_dlc ||
        memcmp(rx.data, src.data, src.can_dlc) != 0) {
      Serial.println("  [FAIL] Internal Loopback 回读帧不匹配");
      (void)setBenchOpmod(MCP2518FD_MODE_CONFIG, true);
      return false;
    }
  }
  // 自检完毕立即退回 Config -> Listen-Only (0x03)，并在退出 Config 后核验初始 CiFIFOUA1/2
  if (!setBenchOpmod(MCP2518FD_MODE_CONFIG, true) ||
      !configureFifosAndFilterInConfig(gActiveCiNbtcfg) ||
      !setBenchOpmod(MCP2518FD_MODE_LISTEN_ONLY, false) ||
      !verifyInitialFifoUserAddresses() ||
      !reconfigureTwai(true)) {
    Serial.println("  [FAIL] 自检后切回双路 Listen-Only 失败");
    (void)setBenchOpmod(MCP2518FD_MODE_CONFIG, true);
    return false;
  }
  gBenchListenOnly = true;
  Serial.println("  [PASS] Stage 4 通过: 11-bit SID 与 29-bit EID 数字回环一致，双路已锁定 Listen-Only！");
  Serial.println("  [NOTE] 请接入独立外部 USB-CAN 分析仪验证：(1) 'L' 态零 ACK；(2) 'N' 态 500kbps 真实带载收发。");
  return true;
}

void dumpLiveDiagnostics() {
  uint32_t cicon = 0u, osc = 0u, iocon = 0u, trec = 0u, bdiag0 = 0u, bdiag1 = 0u, ecc = 0u, crc = 0u;
  (void)readReg32Crc(MCP2518FD_REG_CICON, cicon);
  (void)readReg32Crc(MCP2518FD_REG_OSC, osc);
  (void)readReg32Crc(MCP2518FD_REG_IOCON, iocon);
  (void)readReg32Crc(MCP2518FD_REG_CITREC, trec);
  (void)readReg32Crc(MCP2518FD_REG_CIBDIAG0, bdiag0);
  (void)readReg32Crc(MCP2518FD_REG_CIBDIAG1, bdiag1);
  (void)readReg32Crc(MCP2518FD_REG_ECCSTA, ecc);
  (void)readReg32Crc(MCP2518FD_REG_CRC, crc);

  twai_status_info_t tw = {};
  const esp_err_t twErr = gTwaiInstalled ? twai_get_status_info(&tw) : ESP_ERR_INVALID_STATE;
  Serial.printf(
      "[DIAG] mode=%s SYSCLK=%luHz(nom %luHz) rxA=%lu rxB=%lu\n"
      "       CAN-A: OPMOD=%u CiCON=0x%08lX OSC=0x%08lX IOCON=0x%08lX TREC=0x%08lX BDIAG0=0x%08lX BDIAG1=0x%08lX ECCSTA=0x%08lX CRC=0x%08lX\n"
      "       CAN-B: status=%s state=%d txErr=%lu rxErr=%lu toTx=%lu toRx=%lu txFail=%lu busErr=%lu\n",
      gBenchListenOnly ? "LISTEN_ONLY" : "NORMAL_CAN20",
      (unsigned long)gMeasuredSysclkHz, (unsigned long)gNominalSysclkHz,
      (unsigned long)gCanARxTotal, (unsigned long)gCanBRxTotal,
      (unsigned)mcp2518fdOpmodPure(cicon), (unsigned long)cicon,
      (unsigned long)osc, (unsigned long)iocon, (unsigned long)trec,
      (unsigned long)bdiag0, (unsigned long)bdiag1, (unsigned long)ecc, (unsigned long)crc,
      esp_err_to_name(twErr), gTwaiInstalled ? (int)tw.state : -1,
      (unsigned long)tw.tx_error_counter, (unsigned long)tw.rx_error_counter,
      (unsigned long)tw.msgs_to_tx, (unsigned long)tw.msgs_to_rx,
      (unsigned long)tw.tx_failed_count, (unsigned long)tw.bus_error_count);
}

void switchBusMode(bool listenOnly) {
  if (!gClockValid) {
    Serial.println("[BENCH] 尚未完成有效晶振校准，禁止切换模式 (请先按 'S')");
    return;
  }
  const uint8_t target = listenOnly ? MCP2518FD_MODE_LISTEN_ONLY : MCP2518FD_MODE_NORMAL_CAN20;
  if (!setBenchOpmod(MCP2518FD_MODE_CONFIG, true) ||
      !configureFifosAndFilterInConfig(gActiveCiNbtcfg) ||
      !setBenchOpmod(target, false) ||
      !verifyInitialFifoUserAddresses() ||
      !reconfigureTwai(listenOnly)) {
    Serial.println("[BENCH-ERR] 双路模式切换失败！正在强制退回 Config/Listen-Only");
    (void)setBenchOpmod(MCP2518FD_MODE_CONFIG, true);
    gBenchListenOnly = true;
    return;
  }
  gBenchListenOnly = listenOnly;
  Serial.printf("[BENCH] 双路已切换至: %s\n",
                listenOnly ? "LISTEN-ONLY (零 ACK / 零总线驱动)" : "NORMAL CAN 2.0 @ 500.0 kbps");
}

void handleSerialCommand(char ch) {
  switch (ch) {
    case 'h':
    case 'H':
    case '?':
      printSafetyBanner();
      break;
    case 's':
    case 'S':
      (void)runOfflineControllerSuite();
      break;
    case 'l':
    case 'L':
      switchBusMode(true);
      break;
    case 'n':
    case 'N':
      switchBusMode(false);
      break;
    case 'a':
    case 'A': {
      const BenchCanFrame f = {0x518u, 8u, {0x54u, 0x32u, 0x46u, 0x44u, 0xCAu, 0xFEu, 0x05u, 0x00u}};
      if (sendCanAFrame(f)) {
        delay(5);
        uint32_t trec = 0u, txreq = 0u, bdiag1 = 0u;
        (void)readReg32Crc(MCP2518FD_REG_CITREC, trec);
        (void)readReg32Crc(MCP2518FD_REG_CITXREQ, txreq);
        (void)readReg32Crc(MCP2518FD_REG_CIBDIAG1, bdiag1);
        Serial.printf("[TX CAN-A] ID=0x518 已排入硬件 -> 5ms后 TXREQ=0x%08lX TREC=0x%08lX BDIAG1=0x%08lX (需结合外部独立节点确认线上实收)\n",
                      (unsigned long)txreq, (unsigned long)trec, (unsigned long)bdiag1);
      }
      break;
    }
    case 'b':
    case 'B': {
      if (gBenchListenOnly || !gTwaiInstalled) {
        Serial.println("[BENCH] Refused TX on CAN B: currently in Listen-Only mode ('L').");
        break;
      }
      twai_message_t msg = {};
      msg.identifier = 0x519u;
      msg.data_length_code = 8u;
      const uint8_t payload[8] = {0x54u, 0x57u, 0x41u, 0x49u, 0x50u, 0x00u, 0xAAu, 0x55u};
      memcpy(msg.data, payload, sizeof(payload));
      const esp_err_t txErr = twai_transmit(&msg, pdMS_TO_TICKS(20));
      delay(5);
      twai_status_info_t st = {};
      (void)twai_get_status_info(&st);
      Serial.printf("[TX CAN-B] ID=0x519 transmit=%s -> 5ms后 msgs_to_tx=%lu txErr=%lu txFailed=%lu\n",
                    esp_err_to_name(txErr), (unsigned long)st.msgs_to_tx,
                    (unsigned long)st.tx_error_counter, (unsigned long)st.tx_failed_count);
      break;
    }
    case 'd':
    case 'D':
      dumpLiveDiagnostics();
      break;
    default:
      break;
  }
}

void printRxFrame(const char *busTag, uint32_t id, uint8_t dlc, const uint8_t *data) {
  const bool ext = (id & MCP2518FD_CAN_EFF_FLAG) != 0u;
  const bool rtr = (id & MCP2518FD_CAN_RTR_FLAG) != 0u;
  const uint32_t cleanId = id & (ext ? MCP2518FD_CAN_EFF_MASK : MCP2518FD_CAN_SFF_MASK);
  Serial.printf("[RX %s] t=%lluus %s %s ID=0x%lX DLC=%u DATA=",
                busTag, (unsigned long long)esp_timer_get_time(),
                ext ? "EXT" : "STD", rtr ? "RTR" : "DAT",
                (unsigned long)cleanId, (unsigned)dlc);
  for (uint8_t i = 0u; i < dlc && i < 8u; ++i) {
    Serial.printf("%02X%s", data[i], (i + 1u < dlc) ? " " : "");
  }
  Serial.println();
}

} // namespace

void setup() {
  Serial.begin(115200);
  const uint32_t waitStart = millis();
  while (!Serial && (millis() - waitStart) < 2500u) {
    delay(20);
  }
  printSafetyBanner();

  pinMode(kPinMcpCs, OUTPUT);
  digitalWrite(kPinMcpCs, HIGH);
  pinMode(kPinMcpInt, INPUT_PULLUP);
  SPI.begin(kPinMcpSclk, kPinMcpMiso, kPinMcpMosi, kPinMcpCs);

  (void)runOfflineControllerSuite();
}

void loop() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch > 0) {
      handleSerialCommand(static_cast<char>(ch));
    }
  }

  BenchCanFrame rxA = {};
  while (pollCanAFrame(rxA)) {
    gCanARxTotal++;
    printRxFrame("CAN-A", rxA.can_id, rxA.can_dlc, rxA.data);
    // 在 Normal 双节点对测模式下收到外部节点发来的 0x501 时回显 0x581
    if (!gBenchListenOnly && rxA.can_id == 0x501u && rxA.can_dlc <= 8u) {
      BenchCanFrame echo = rxA;
      echo.can_id = 0x581u;
      (void)sendCanAFrame(echo);
    }
  }

  if (gTwaiInstalled) {
    twai_message_t rxB = {};
    while (twai_receive(&rxB, 0) == ESP_OK) {
      gCanBRxTotal++;
      uint32_t id = rxB.identifier;
      if (rxB.extd) id |= MCP2518FD_CAN_EFF_FLAG;
      if (rxB.rtr) id |= MCP2518FD_CAN_RTR_FLAG;
      printRxFrame("CAN-B", id, rxB.data_length_code, rxB.data);
      if (!gBenchListenOnly && !rxB.extd && !rxB.rtr && rxB.identifier == 0x502u) {
        twai_message_t echo = rxB;
        echo.identifier = 0x582u;
        (void)twai_transmit(&echo, pdMS_TO_TICKS(10));
      }
    }
  }

  delay(1);
}
