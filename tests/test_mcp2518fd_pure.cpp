// LILYGO T-2CAN FD (MCP2518FD) 纯算法与协议头宿主单元测试
// 编译要求: clang++ -std=c++17 -Wall -Wextra -Werror -Werror=parentheses

#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <vector>

#include "../mcp2518fd_can_a_pure.h"

namespace {

// 宿主侧标准 Classical CAN 帧测试桩（与 autowp-mcp2515 can_frame 布局一致）
struct HostCanFrame {
  uint32_t can_id;
  uint8_t can_dlc;
  uint8_t data[8];
};

// Linux 主线 drivers/net/can/spi/mcp251xfd/mcp251xfd-crc16.c 前 16 项查找表真值对照
static constexpr uint16_t kLinuxMcp251xfdCrcTableFirst16[16] = {
    0x0000u, 0x8005u, 0x800Fu, 0x000Au, 0x801Bu, 0x001Eu, 0x0014u, 0x8011u,
    0x8033u, 0x0036u, 0x003Cu, 0x8039u, 0x0028u, 0x802Du, 0x8027u, 0x0022u,
};

void testOperatorPrecedenceAndModes() {
  // 审查问题 #16：复位デフォルト Configuration 态 CiCON=0x04980760 (OPMOD=0x04)
  const uint32_t configCiCon = 0x04980760u;
  assert(mcp2518fdOpmodPure(configCiCon) == MCP2518FD_MODE_CONFIG);
  assert(mcp2518fdOpmodConfirmedPure(configCiCon, MCP2518FD_MODE_CONFIG));
  assert(!mcp2518fdOpmodConfirmedPure(configCiCon, MCP2518FD_MODE_LISTEN_ONLY));
  assert(!mcp2518fdOpmodConfirmedPure(configCiCon, MCP2518FD_MODE_NORMAL_CAN20));

  // 非配置态：Listen-Only (OPMOD=0x03) 与 Normal CAN 2.0 (OPMOD=0x06)
  const uint32_t listenCiCon = (0x03u << 24u) | (0x03u << 21u) | MCP2518FD_CICON_SAFE_FLAGS;
  const uint32_t can20CiCon = (0x06u << 24u) | (0x06u << 21u) | MCP2518FD_CICON_SAFE_FLAGS;
  assert(mcp2518fdOpmodPure(listenCiCon) == MCP2518FD_MODE_LISTEN_ONLY);
  assert(mcp2518fdOpmodConfirmedPure(listenCiCon, MCP2518FD_MODE_LISTEN_ONLY));
  assert(!mcp2518fdOpmodConfirmedPure(listenCiCon, MCP2518FD_MODE_CONFIG));
  assert(mcp2518fdOpmodPure(can20CiCon) == MCP2518FD_MODE_NORMAL_CAN20);
  assert(mcp2518fdOpmodConfirmedPure(can20CiCon, MCP2518FD_MODE_NORMAL_CAN20));

  // 全 0 / 全 F 浮空读数一律判定为未确认
  assert(!mcp2518fdOpmodConfirmedPure(0x00000000u, MCP2518FD_MODE_MIXED_FORBIDDEN));
  assert(!mcp2518fdOpmodConfirmedPure(0xFFFFFFFFu, MCP2518FD_MODE_RESTRICTED));

  // 非法实车目标模式 (0x00 Mixed FD / 0x05 Ext Loopback / 0x02 Int Loopback) 自动钳位回 Config(0x04)
  const uint32_t clampedMixed = mcp2518fdBuildCiConPure(MCP2518FD_MODE_MIXED_FORBIDDEN);
  const uint32_t clampedExtLb = mcp2518fdBuildCiConPure(MCP2518FD_MODE_EXT_LOOPBACK_FORBIDDEN);
  const uint32_t clampedIntLb = mcp2518fdBuildCiConPure(MCP2518FD_MODE_INT_LOOPBACK);
  assert(mcp2518fdReqopPure(clampedMixed) == MCP2518FD_MODE_CONFIG);
  assert(mcp2518fdReqopPure(clampedExtLb) == MCP2518FD_MODE_CONFIG);
  assert(mcp2518fdReqopPure(clampedIntLb) == MCP2518FD_MODE_CONFIG);

  const uint32_t builtCan20 = mcp2518fdBuildCiConPure(MCP2518FD_MODE_NORMAL_CAN20, false);
  assert(mcp2518fdReqopPure(builtCan20) == MCP2518FD_MODE_NORMAL_CAN20);
  assert(mcp2518fdCiConSafetyBitsValidPure(builtCan20));

  const uint32_t builtAbortCfg = mcp2518fdBuildCiConPure(MCP2518FD_MODE_CONFIG, true);
  assert((builtAbortCfg & MCP2518FD_CICON_ABAT) != 0u);
  assert(mcp2518fdReqopPure(builtAbortCfg) == MCP2518FD_MODE_CONFIG);
}

void testCrc16AndSpiSafeFraming() {
  // 对照 Linux 内核 mcp251xfd-crc16.c 查找表逐项核验
  for (uint8_t idx = 0u; idx < 16u; ++idx) {
    assert(mcp2518fdCrc16BytePure(0x0000u, idx) == kLinuxMcp251xfdCrcTableFirst16[idx]);
  }
  // 标准 CRC-16/CMS ("123456789", poly=0x8005, init=0xFFFF, refin=false, refout=false, xorout=0) = 0xAEE7
  const uint8_t asciiVec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  assert(mcp2518fdCrc16Pure(asciiVec, sizeof(asciiVec)) == 0xAEE7u);

  // SFR 区长度编码必须为字节数 (4)，Message RAM 区 (0x400..0xBFF) 必须为 32-bit 字数 (16B -> 4 words)
  uint8_t lenField = 0u;
  assert(mcp2518fdEncodeCrcLenFieldPure(MCP2518FD_REG_CICON, 4u, lenField));
  assert(lenField == 4u);
  assert(mcp2518fdEncodeCrcLenFieldPure(MCP2518FD_REG_OSC, 4u, lenField));
  assert(lenField == 4u);
  assert(mcp2518fdEncodeCrcLenFieldPure(MCP2518FD_RAM_BASE, 16u, lenField));
  assert(lenField == 4u);
  assert(mcp2518fdEncodeCrcLenFieldPure(MCP2518FD_RAM_BASE + 0x200u, 64u, lenField));
  assert(lenField == 16u);

  // 非 4B 对齐的 RAM 读写或越过 0xBFF 边界必须拒绝
  assert(!mcp2518fdEncodeCrcLenFieldPure(MCP2518FD_RAM_BASE + 2u, 16u, lenField));
  assert(!mcp2518fdEncodeCrcLenFieldPure(MCP2518FD_RAM_BASE, 6u, lenField));
  assert(!mcp2518fdEncodeCrcLenFieldPure(0xBF4u, 16u, lenField));
  assert(!mcp2518fdEncodeCrcLenFieldPure(0x300u, 4u, lenField));

  // DS80000789E Errata #5：任何覆盖 0xE06 (IOCON 只读字节) 的 WRITE_CRC 或 WRITE_SAFE 必须拒绝
  uint8_t frameBuf[32] = {};
  const uint8_t dummy4[4] = {0x03u, 0x00u, 0x00u, 0x03u};
  assert(mcp2518fdBuildWriteCrcFramePure(MCP2518FD_REG_IOCON, dummy4, 4u, frameBuf, sizeof(frameBuf)) == 0u);
  assert(mcp2518fdBuildWriteCrcFramePure(MCP2518FD_REG_IOCON, dummy4, 2u, frameBuf, sizeof(frameBuf)) == 7u);
  uint8_t safe5[5] = {};
  assert(!mcp2518fdBuildWriteSafeFramePure(MCP2518FD_REG_IOCON_READONLY_GPIO_BYTE, 0x00u, safe5));
  assert(mcp2518fdBuildWriteSafeFramePure(MCP2518FD_REG_IOCON_PM_BYTE, MCP2518FD_IOCON_BYTE3_SAFE, safe5));
  assert(safe5[0] == 0xCEu && safe5[1] == 0x07u && safe5[2] == 0x03u);

  // READ_CRC 闭环校验与单比特篡改检测
  uint8_t txFrame[24] = {};
  assert(mcp2518fdBuildReadCrcTxFramePure(0x400u, 16u, txFrame, sizeof(txFrame)) == 21u);
  assert(txFrame[0] == 0xB4u && txFrame[1] == 0x00u && txFrame[2] == 4u);

  uint8_t rxFrame[21] = {};
  for (size_t i = 0u; i < 16u; ++i) {
    rxFrame[3u + i] = static_cast<uint8_t>(0x10u + i);
  }
  uint16_t rxCrc = mcp2518fdCrc16Pure(txFrame, 3u);
  rxCrc = mcp2518fdCrc16UpdatePure(rxCrc, rxFrame + 3u, 16u);
  rxFrame[19] = static_cast<uint8_t>(rxCrc >> 8u);
  rxFrame[20] = static_cast<uint8_t>(rxCrc & 0xFFu);

  uint8_t extracted[16] = {};
  assert(mcp2518fdVerifyReadCrcRxFramePure(txFrame, rxFrame, 16u, extracted));
  assert(memcmp(extracted, rxFrame + 3u, 16u) == 0);

  // 翻转任意 1 bit 数据或 CRC 均必须校验失败
  rxFrame[7] ^= 0x01u;
  assert(!mcp2518fdVerifyReadCrcRxFramePure(txFrame, rxFrame, 16u, extracted));
}

void testIoconAndOscValidation() {
  // 合法 IOCON：PM1=1, PM0=1, TRIS1=1, TRIS0=1, XSTBYEN=0, TXCANOD=0, SOF=0, INTOD=0
  assert(mcp2518fdIoconReadbackValidPure(0x03030003u));
  // GPIO0/1 被误设为中断模式(PM0=0)、输出(TRIS0=0)、开启 XSTBYEN 或开启 TXCANOD 开漏均须拦截
  assert(!mcp2518fdIoconReadbackValidPure(0x02030003u)); // PM0=0 -> 驱动 GPIO9!
  assert(!mcp2518fdIoconReadbackValidPure(0x01030003u)); // PM1=0 -> 驱动 GPIO3!
  assert(!mcp2518fdIoconReadbackValidPure(0x03030002u)); // TRIS0=0 -> 驱动 GPIO9!
  assert(!mcp2518fdIoconReadbackValidPure(0x03030043u)); // XSTBYEN=1 -> 驱动 GPIO9!
  assert(!mcp2518fdIoconReadbackValidPure(0x13030003u)); // TXCANOD=1 -> MS4553S 悬空!

  // OSC 就绪校验（含 LPMEN 低功耗位拦截）
  assert(mcp2518fdOscReadyPure(MCP2518FD_OSC_OSCRDY | MCP2518FD_OSC_CLKODIV_10));
  assert(!mcp2518fdOscReadyPure(MCP2518FD_OSC_CLKODIV_10)); // OSCRDY=0
  assert(!mcp2518fdOscReadyPure(MCP2518FD_OSC_OSCRDY | MCP2518FD_OSC_PLLEN));
  assert(!mcp2518fdOscReadyPure(MCP2518FD_OSC_OSCRDY | MCP2518FD_OSC_LPMEN));
  assert(!mcp2518fdOscReadyPure(0xFFFFFFFFu));
  assert(MCP2518FD_FIFOSTA1_CLEAR_RXOVIF_BYTE == 0xF7u);
}

void testClockCalibrationClassifier() {
  // 25,000 us 窗口下，20 MHz / 1024 = 19,531.25 Hz -> ~488 ticks -> 19,988,480 Hz
  const auto cal20 = mcp2518fdClassifySysclkPure(488u, 25000ULL);
  assert(cal20.valid);
  assert(cal20.nominalSysclkHz == 20000000u);
  assert(cal20.ciNbtcfg == MCP2518FD_NBTCFG_500K_20MHZ);

  // 25,000 us 窗口下，40 MHz / 1024 = 39,062.5 Hz -> ~977 ticks -> 40,017,920 Hz
  const auto cal40 = mcp2518fdClassifySysclkPure(977u, 25000ULL);
  assert(cal40.valid);
  assert(cal40.nominalSysclkHz == 40000000u);
  assert(cal40.ciNbtcfg == MCP2518FD_NBTCFG_500K_40MHZ);

  // 异常读数：0、0xFFFFFFFF、8 MHz、16 MHz、30 MHz、超出 ±2% (19.5MHz / 20.5MHz / 39.0MHz / 41.0MHz)、窗口过短
  assert(!mcp2518fdClassifySysclkPure(0u, 25000ULL).valid);
  assert(!mcp2518fdClassifySysclkPure(0xFFFFFFFFu, 25000ULL).valid);
  assert(!mcp2518fdClassifySysclkPure(488u, 0ULL).valid);
  assert(!mcp2518fdClassifySysclkPure(488u, 1000ULL).valid);
  assert(!mcp2518fdClassifySysclkPure(195u, 25000ULL).valid);  // ~8 MHz
  assert(!mcp2518fdClassifySysclkPure(390u, 25000ULL).valid);  // ~16 MHz
  assert(!mcp2518fdClassifySysclkPure(476u, 25000ULL).valid);  // ~19.49 MHz (< -2%)
  assert(!mcp2518fdClassifySysclkPure(501u, 25000ULL).valid);  // ~20.52 MHz (> +2%)
  assert(!mcp2518fdClassifySysclkPure(732u, 25000ULL).valid);  // ~30 MHz
  assert(!mcp2518fdClassifySysclkPure(952u, 25000ULL).valid);  // ~38.99 MHz (< -2%)
  assert(!mcp2518fdClassifySysclkPure(1002u, 25000ULL).valid); // ~41.04 MHz (> +2%)
}

void testFifoUaBoundsAndCodec() {
  // FIFO1 (RX): 32 槽 [0x000, 0x1F0]
  for (uint32_t slot = 0u; slot < 32u; ++slot) {
    const uint32_t ua = slot * 16u;
    assert(mcp2518fdRxFifoUaValidPure(ua));
    assert(!mcp2518fdTxFifoUaValidPure(ua));
  }
  assert(!mcp2518fdRxFifoUaValidPure(0x008u));
  assert(!mcp2518fdRxFifoUaValidPure(0x200u));

  // FIFO2 (TX): 8 槽 [0x200, 0x270]
  for (uint32_t slot = 0u; slot < 8u; ++slot) {
    const uint32_t ua = 0x200u + slot * 16u;
    assert(mcp2518fdTxFifoUaValidPure(ua));
    assert(!mcp2518fdRxFifoUaValidPure(ua));
  }
  assert(!mcp2518fdTxFifoUaValidPure(0x204u));
  assert(!mcp2518fdTxFifoUaValidPure(0x280u));

  // 标准帧 11-bit 编解码往返
  HostCanFrame txStd = {0x3FDu, 8u, {0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u, 0x77u, 0x88u}};
  uint8_t rawObj[16] = {};
  assert(mcp2518fdEncodeTxObjectPure(txStd, rawObj));
  HostCanFrame rxStd = {};
  assert(mcp2518fdDecodeRxObjectPure(rawObj, rxStd) == Mcp2518fdRxDecodeStatusPure::Ok);
  assert(rxStd.can_id == 0x3FDu && rxStd.can_dlc == 8u);
  assert(memcmp(rxStd.data, txStd.data, 8u) == 0);

  // 扩展帧 29-bit + RTR 往返
  HostCanFrame txExt = {MCP2518FD_CAN_EFF_FLAG | 0x18DAF110u, 5u, {1u, 2u, 3u, 4u, 5u, 9u, 9u, 9u}};
  assert(mcp2518fdEncodeTxObjectPure(txExt, rawObj));
  HostCanFrame rxExt = {};
  assert(mcp2518fdDecodeRxObjectPure(rawObj, rxExt) == Mcp2518fdRxDecodeStatusPure::Ok);
  assert(rxExt.can_id == (MCP2518FD_CAN_EFF_FLAG | 0x18DAF110u));
  assert(rxExt.can_dlc == 5u);
  assert(rxExt.data[0] == 1u && rxExt.data[4] == 5u && rxExt.data[5] == 0u && rxExt.data[7] == 0u);

  HostCanFrame txRtr = {MCP2518FD_CAN_RTR_FLAG | 0x123u, 4u, {0xAAu, 0xBBu}};
  assert(mcp2518fdEncodeTxObjectPure(txRtr, rawObj));
  HostCanFrame rxRtr = {};
  assert(mcp2518fdDecodeRxObjectPure(rawObj, rxRtr) == Mcp2518fdRxDecodeStatusPure::Ok);
  assert(rxRtr.can_id == (MCP2518FD_CAN_RTR_FLAG | 0x123u) && rxRtr.can_dlc == 4u);
  assert(rxRtr.data[0] == 0u);

  // 非法发送参数拦截
  HostCanFrame badDlc = {0x100u, 9u, {}};
  HostCanFrame badSff = {0x800u, 2u, {}};
  HostCanFrame badErr = {MCP2518FD_CAN_ERR_FLAG | 0x01u, 1u, {}};
  assert(!mcp2518fdEncodeTxObjectPure(badDlc, rawObj));
  assert(!mcp2518fdEncodeTxObjectPure(badSff, rawObj));
  assert(!mcp2518fdEncodeTxObjectPure(badErr, rawObj));

  // 收到 FDF=1 或 DLC>8 必须拒绝丢弃
  mcp2518fdPutLe32Pure(rawObj, 0x229u);
  mcp2518fdPutLe32Pure(rawObj + 4u, MCP2518FD_OBJ_FLAGS_FDF | 8u);
  assert(mcp2518fdDecodeRxObjectPure(rawObj, rxStd) == Mcp2518fdRxDecodeStatusPure::RejectedFdOrBrs);

  mcp2518fdPutLe32Pure(rawObj + 4u, 9u);
  assert(mcp2518fdDecodeRxObjectPure(rawObj, rxStd) == Mcp2518fdRxDecodeStatusPure::RejectedInvalidDlc);
}

void testTrecConfigTxboMasking() {
  // Configuration 态下复位默认 CiTREC = 0x00200000 (TXBO=1)：未锁存真实 Bus-Off 时必须屏蔽
  assert(mcp2518fdMapTrecToEflgPure(0x00200000u, MCP2518FD_MODE_CONFIG, false, false) == 0u);
  // 若已锁存真实 Bus-Off，即使退回 Config 态也必须保留 EFLG_TXBO
  assert((mcp2518fdMapTrecToEflgPure(0x00200000u, MCP2518FD_MODE_CONFIG, true, false) &
          MCP2518FD_EFLG_TXBO) != 0u);
  // Normal CAN 2.0 (0x06) 下出现 TXBO=1 必须如实上报 EFLG_TXBO
  assert((mcp2518fdMapTrecToEflgPure(0x00200000u, MCP2518FD_MODE_NORMAL_CAN20, false, true) &
          (MCP2518FD_EFLG_TXBO | MCP2518FD_EFLG_RX0OVR)) ==
         (MCP2518FD_EFLG_TXBO | MCP2518FD_EFLG_RX0OVR));
}

void testOtaSignatureSlidingWindow() {
  uint8_t sig[MCP2518FD_OTA_SIGNATURE_LEN] = {};
  for (size_t i = 0u; i < MCP2518FD_OTA_SIGNATURE_LEN; ++i) {
    sig[i] = mcp2518fdOtaSignatureBytePure(i);
  }

  // 构造模拟固件流：前缀噪声 + 16B 签名 + 后缀噪声
  std::vector<uint8_t> image(4096u, 0x5Au);
  const size_t sigOffset = 1430u; // 模拟跨越 1436B TCP 分片边界
  memcpy(image.data() + sigOffset, sig, MCP2518FD_OTA_SIGNATURE_LEN);

  // 测试多种极端分片大小: 1B 逐字节、2B、7B、15B、16B、17B、1436B (跨边界 6+10)、整包
  const size_t chunkSizes[] = {1u, 2u, 3u, 7u, 15u, 16u, 17u, 64u, 1431u, 1436u, 1445u, 4096u};
  for (size_t chunkSz : chunkSizes) {
    Mcp2518fdOtaSignatureScannerPure scanner;
    size_t pos = 0u;
    while (pos < image.size()) {
      const size_t n = (image.size() - pos) < chunkSz ? (image.size() - pos) : chunkSz;
      scanner.feed(image.data() + pos, n);
      pos += n;
    }
    assert(scanner.matched);
    assert(scanner.scannedBytes == image.size());
  }

  // 15+1 与 1+15 精确切分测试
  {
    Mcp2518fdOtaSignatureScannerPure s15_1;
    assert(!s15_1.feed(sig, 15u));
    assert(s15_1.feed(sig + 15u, 1u));
  }
  {
    Mcp2518fdOtaSignatureScannerPure s1_15;
    assert(!s1_15.feed(sig, 1u));
    assert(s1_15.feed(sig + 1u, 15u));
  }

  // 篡改签名最后 1 字节的经典版镜像必须 100% 拒绝
  image[sigOffset + 15u] ^= 0x01u;
  for (size_t chunkSz : chunkSizes) {
    Mcp2518fdOtaSignatureScannerPure scanner;
    size_t pos = 0u;
    while (pos < image.size()) {
      const size_t n = (image.size() - pos) < chunkSz ? (image.size() - pos) : chunkSz;
      scanner.feed(image.data() + pos, n);
      pos += n;
    }
    assert(!scanner.matched);
  }
}

} // namespace

int main() {
  testOperatorPrecedenceAndModes();
  testCrc16AndSpiSafeFraming();
  testIoconAndOscValidation();
  testClockCalibrationClassifier();
  testFifoUaBoundsAndCodec();
  testTrecConfigTxboMasking();
  testOtaSignatureSlidingWindow();
  return 0;
}
