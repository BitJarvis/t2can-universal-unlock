#pragma once

// ============================================================================
// LILYGO T-2CAN FD (H784-A / MCP2518FD) 纯算法与协议契约头（无平台依赖）
// ----------------------------------------------------------------------------
// 适用范围：
// 1. 宿主侧 clang++/g++ (-std=c++17 -Wall -Wextra -Werror -Werror=parentheses) 单元测试；
// 2. ESP32-S3 实车候选固件 (mcp2518fd_can_a.h / web_api.h) 与离车台架验证程序。
//
// 权威硬件依据：
// - Microchip MCP2518FD 数据手册 DS20006027B
// - Microchip MCP251XXFD 系列参考手册 DS20005678B
// - Microchip MCP2518FD 硅片勘误表 DS80000789E
// - LILYGO T-2Can-Fd_V1.0 (H784-A) 板卡原理图
// ============================================================================

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// ─── SPI 指令集高 4 位编码 (DS20006027B Table 4-1) ──────────────────────────
// 16-bit 命令字格式: [15:12] = 指令编码, [11:0] = 12-bit 字节地址
static constexpr uint16_t MCP2518FD_SPI_CMD_RESET = 0x0000u;
static constexpr uint16_t MCP2518FD_SPI_CMD_WRITE = 0x2000u;
static constexpr uint16_t MCP2518FD_SPI_CMD_READ = 0x3000u;
static constexpr uint16_t MCP2518FD_SPI_CMD_WRITE_CRC = 0xA000u;
static constexpr uint16_t MCP2518FD_SPI_CMD_READ_CRC = 0xB000u;
static constexpr uint16_t MCP2518FD_SPI_CMD_WRITE_SAFE = 0xC000u;
static constexpr uint16_t MCP2518FD_SPI_ADDR_MASK = 0x0FFFu;

// ─── CAN FD 控制器核心 SFR 地址 (0x000..0x2EC, DS20006027B Table 3-2) ──────
static constexpr uint16_t MCP2518FD_REG_CICON = 0x000u;
static constexpr uint16_t MCP2518FD_REG_CINBTCFG = 0x004u;
static constexpr uint16_t MCP2518FD_REG_CIDBTCFG = 0x008u;
static constexpr uint16_t MCP2518FD_REG_CITDC = 0x00Cu;
static constexpr uint16_t MCP2518FD_REG_CITBC = 0x010u;
static constexpr uint16_t MCP2518FD_REG_CITSCON = 0x014u;
static constexpr uint16_t MCP2518FD_REG_CIVEC = 0x018u;
static constexpr uint16_t MCP2518FD_REG_CIINT = 0x01Cu;
static constexpr uint16_t MCP2518FD_REG_CIRXIF = 0x020u;
static constexpr uint16_t MCP2518FD_REG_CITXIF = 0x024u;
static constexpr uint16_t MCP2518FD_REG_CIRXOVIF = 0x028u;
static constexpr uint16_t MCP2518FD_REG_CITXATIF = 0x02Cu;
static constexpr uint16_t MCP2518FD_REG_CITXREQ = 0x030u;
static constexpr uint16_t MCP2518FD_REG_CITREC = 0x034u;
static constexpr uint16_t MCP2518FD_REG_CIBDIAG0 = 0x038u;
static constexpr uint16_t MCP2518FD_REG_CIBDIAG1 = 0x03Cu;
static constexpr uint16_t MCP2518FD_REG_CITEFCON = 0x040u;
static constexpr uint16_t MCP2518FD_REG_CITXQCON = 0x050u;

// FIFO1 作为唯一 RX 通道，FIFO2 作为唯一 TX 通道 (0x50 + 0x0C * m)
static constexpr uint16_t MCP2518FD_REG_CIFIFOCON1 = 0x05Cu;
static constexpr uint16_t MCP2518FD_REG_CIFIFOSTA1 = 0x060u;
static constexpr uint16_t MCP2518FD_REG_CIFIFOUA1 = 0x064u;
static constexpr uint16_t MCP2518FD_REG_CIFIFOCON2 = 0x068u;
static constexpr uint16_t MCP2518FD_REG_CIFIFOSTA2 = 0x06Cu;
static constexpr uint16_t MCP2518FD_REG_CIFIFOUA2 = 0x070u;

// 验收过滤器 0 控制字、对象字与掩码字（全接收路由至 FIFO1）
static constexpr uint16_t MCP2518FD_REG_CIFLTCON0 = 0x1D0u;
static constexpr uint16_t MCP2518FD_REG_CIFLTOBJ0 = 0x1F0u;
static constexpr uint16_t MCP2518FD_REG_CIMASK0 = 0x1F4u;
static constexpr uint16_t MCP2518FD_CAN_SFR_MAX_ADDR = 0x2ECu;

// ─── 芯片级外设 SFR 地址 (0xE00..0xE14, DS20006027B Table 3-1) ─────────────
static constexpr uint16_t MCP2518FD_REG_OSC = 0xE00u;
static constexpr uint16_t MCP2518FD_REG_IOCON = 0xE04u;
// DS80000789E Errata #5：单次多字节写跨越 0xE06 (IOCON[23:16] 只读 GPIO 状态字节)
// 会意外清零 LAT0/LAT1，因此严禁向字节地址 0xE06 发起任何写操作
static constexpr uint16_t MCP2518FD_REG_IOCON_READONLY_GPIO_BYTE = 0xE06u;
static constexpr uint16_t MCP2518FD_REG_IOCON_PM_BYTE = 0xE07u;
static constexpr uint16_t MCP2518FD_REG_CRC = 0xE08u;
static constexpr uint16_t MCP2518FD_REG_CRC_IF_BYTE = 0xE0Au;
static constexpr uint16_t MCP2518FD_REG_ECCCON = 0xE0Cu;
static constexpr uint16_t MCP2518FD_REG_ECCSTA = 0xE10u;
static constexpr uint16_t MCP2518FD_REG_ECCSTA_IF_BYTE = 0xE10u;
static constexpr uint16_t MCP2518FD_REG_DEVID = 0xE14u;
static constexpr uint16_t MCP2518FD_DEV_SFR_MIN_ADDR = 0xE00u;
static constexpr uint16_t MCP2518FD_DEV_SFR_MAX_ADDR = 0xE17u;

// ─── Message RAM 空间与静态分区契约 (0x400..0xBFF, 共 2048 字节) ───────────
static constexpr uint16_t MCP2518FD_RAM_BASE = 0x400u;
static constexpr uint16_t MCP2518FD_RAM_SIZE = 0x800u;
static constexpr uint16_t MCP2518FD_RAM_END_EXCLUSIVE = 0xC00u;
static constexpr size_t MCP2518FD_RAM_ZERO_BLOCK_BYTES = 64u;
static constexpr size_t MCP2518FD_MSG_OBJ_BYTES = 16u;

// FIFO1 (RX): 32 槽 * 16B = 512B，相对 RAM 起始偏移 [0x000, 0x200)
static constexpr uint32_t MCP2518FD_FIFO1_RX_DEPTH = 32u;
static constexpr uint32_t MCP2518FD_FIFO1_UA_BEGIN = 0x000u;
static constexpr uint32_t MCP2518FD_FIFO1_UA_END_EXCLUSIVE = 0x200u;

// FIFO2 (TX): 8 槽 * 16B = 128B，相对 RAM 起始偏移 [0x200, 0x280)
static constexpr uint32_t MCP2518FD_FIFO2_TX_DEPTH = 8u;
static constexpr uint32_t MCP2518FD_FIFO2_UA_BEGIN = 0x200u;
static constexpr uint32_t MCP2518FD_FIFO2_UA_END_EXCLUSIVE = 0x280u;

// ─── CiCON 控制寄存器位域与工作模式常量 (Register 3-1) ─────────────────────
// 实车运行严禁使用 0x00 (Mixed CAN FD) 或 0x05 (External Loopback)
static constexpr uint8_t MCP2518FD_MODE_MIXED_FORBIDDEN = 0x00u;
static constexpr uint8_t MCP2518FD_MODE_SLEEP = 0x01u;
static constexpr uint8_t MCP2518FD_MODE_INT_LOOPBACK = 0x02u;
static constexpr uint8_t MCP2518FD_MODE_LISTEN_ONLY = 0x03u;
static constexpr uint8_t MCP2518FD_MODE_CONFIG = 0x04u;
static constexpr uint8_t MCP2518FD_MODE_EXT_LOOPBACK_FORBIDDEN = 0x05u;
static constexpr uint8_t MCP2518FD_MODE_NORMAL_CAN20 = 0x06u;
static constexpr uint8_t MCP2518FD_MODE_RESTRICTED = 0x07u;

static constexpr uint32_t MCP2518FD_CICON_ABAT = (1u << 27);
static constexpr uint32_t MCP2518FD_CICON_REQOP_SHIFT = 24u;
static constexpr uint32_t MCP2518FD_CICON_OPMOD_SHIFT = 21u;
static constexpr uint32_t MCP2518FD_CICON_MODE_MASK = 0x07u;
static constexpr uint32_t MCP2518FD_CICON_TXQEN = (1u << 20);
static constexpr uint32_t MCP2518FD_CICON_STEF = (1u << 19);
static constexpr uint32_t MCP2518FD_CICON_SERR2LOM = (1u << 18);
static constexpr uint32_t MCP2518FD_CICON_ESIGM = (1u << 17);
static constexpr uint32_t MCP2518FD_CICON_RTXAT = (1u << 16);
static constexpr uint32_t MCP2518FD_CICON_BRSDIS = (1u << 12);
static constexpr uint32_t MCP2518FD_CICON_BUSY = (1u << 11);
static constexpr uint32_t MCP2518FD_CICON_WFT_T11 = (0x03u << 9);
static constexpr uint32_t MCP2518FD_CICON_WAKFIL = (1u << 8);
static constexpr uint32_t MCP2518FD_CICON_PXEDIS = (1u << 6);
static constexpr uint32_t MCP2518FD_CICON_ISOCRCEN = (1u << 5);

// CiCON 安全基线配置掩码（不含 REQOP/OPMOD/ABAT/BUSY）：
// TXQEN=0, STEF=0, SERR2LOM=1(系统错误自动退只听), RTXAT=1(受限重传),
// BRSDIS=1(禁止速率切换), WFT=T11+WAKFIL=1, PXEDIS=1, ISOCRCEN=1
static constexpr uint32_t MCP2518FD_CICON_SAFE_FLAGS =
    MCP2518FD_CICON_SERR2LOM | MCP2518FD_CICON_RTXAT | MCP2518FD_CICON_BRSDIS |
    MCP2518FD_CICON_WFT_T11 | MCP2518FD_CICON_WAKFIL | MCP2518FD_CICON_PXEDIS |
    MCP2518FD_CICON_ISOCRCEN;

static constexpr uint32_t MCP2518FD_CICON_VERIFY_MASK =
    MCP2518FD_CICON_TXQEN | MCP2518FD_CICON_STEF | MCP2518FD_CICON_SERR2LOM |
    MCP2518FD_CICON_ESIGM | MCP2518FD_CICON_RTXAT | MCP2518FD_CICON_BRSDIS |
    MCP2518FD_CICON_PXEDIS | MCP2518FD_CICON_ISOCRCEN;

static constexpr uint32_t MCP2518FD_CICON_VERIFY_EXPECTED =
    MCP2518FD_CICON_SERR2LOM | MCP2518FD_CICON_RTXAT | MCP2518FD_CICON_BRSDIS |
    MCP2518FD_CICON_PXEDIS | MCP2518FD_CICON_ISOCRCEN;

// ─── OSC / IOCON / CRC / ECC / TREC / FIFO 关键位域常量 ────────────────────
static constexpr uint32_t MCP2518FD_OSC_PLLEN = (1u << 0);
static constexpr uint32_t MCP2518FD_OSC_OSCDIS = (1u << 2);
static constexpr uint32_t MCP2518FD_OSC_LPMEN = (1u << 3);
static constexpr uint32_t MCP2518FD_OSC_SCLKDIV = (1u << 4);
static constexpr uint32_t MCP2518FD_OSC_CLKODIV_10 = (0x03u << 5);
static constexpr uint32_t MCP2518FD_OSC_PLLRDY = (1u << 8);
static constexpr uint32_t MCP2518FD_OSC_OSCRDY = (1u << 10);
static constexpr uint32_t MCP2518FD_OSC_SCLKRDY = (1u << 12);
// 外部无源晶振直驱 (PLLEN=0, OSCDIS=0, SCLKDIV=0, CLKODIV=/10)
static constexpr uint32_t MCP2518FD_OSC_SAFE_INIT = MCP2518FD_OSC_CLKODIV_10;

// IOCON (0xE04): H784-A 引脚禁区硬件锁定
// Pin 9 (GPIO0/INT0#/XSTBY) 直连 ESP32-S3 IO9；Pin 8 (GPIO1/INT1#) 经 SW 触点连 IO3。
// 必须保持 PM0=1, PM1=1 (GPIO 模式，禁用分离中断 INT0#/INT1#)，
// TRIS0=1, TRIS1=1 (高阻输入)，XSTBYEN=0，TXCANOD=0 (MS4553S 输入无上拉，强制推挽)
static constexpr uint32_t MCP2518FD_IOCON_TRIS0 = (1u << 0);
static constexpr uint32_t MCP2518FD_IOCON_TRIS1 = (1u << 1);
static constexpr uint32_t MCP2518FD_IOCON_XSTBYEN = (1u << 6);
static constexpr uint32_t MCP2518FD_IOCON_LAT0 = (1u << 8);
static constexpr uint32_t MCP2518FD_IOCON_LAT1 = (1u << 9);
static constexpr uint32_t MCP2518FD_IOCON_PM0 = (1u << 24);
static constexpr uint32_t MCP2518FD_IOCON_PM1 = (1u << 25);
static constexpr uint32_t MCP2518FD_IOCON_TXCANOD = (1u << 28);
static constexpr uint32_t MCP2518FD_IOCON_SOF = (1u << 29);
static constexpr uint32_t MCP2518FD_IOCON_INTOD = (1u << 30);

static constexpr uint8_t MCP2518FD_IOCON_BYTE0_SAFE = 0x03u; // TRIS1|TRIS0, XSTBYEN=0
static constexpr uint8_t MCP2518FD_IOCON_BYTE1_SAFE = 0x00u; // LAT1=0, LAT0=0
static constexpr uint8_t MCP2518FD_IOCON_BYTE3_SAFE = 0x03u; // PM1|PM0, TXCANOD=0, SOF=0, INTOD=0

static constexpr uint32_t MCP2518FD_IOCON_VERIFY_MASK =
    MCP2518FD_IOCON_INTOD | MCP2518FD_IOCON_SOF | MCP2518FD_IOCON_TXCANOD |
    MCP2518FD_IOCON_PM1 | MCP2518FD_IOCON_PM0 | MCP2518FD_IOCON_XSTBYEN |
    MCP2518FD_IOCON_TRIS1 | MCP2518FD_IOCON_TRIS0;

static constexpr uint32_t MCP2518FD_IOCON_VERIFY_EXPECTED =
    MCP2518FD_IOCON_PM1 | MCP2518FD_IOCON_PM0 |
    MCP2518FD_IOCON_TRIS1 | MCP2518FD_IOCON_TRIS0;

// CRC 寄存器 (0xE08)
static constexpr uint32_t MCP2518FD_CRC_MASK = 0x0000FFFFu;
static constexpr uint32_t MCP2518FD_CRC_CRCERRIF = (1u << 16);
static constexpr uint32_t MCP2518FD_CRC_FERRIF = (1u << 17);
static constexpr uint32_t MCP2518FD_CRC_ERR_MASK =
    MCP2518FD_CRC_CRCERRIF | MCP2518FD_CRC_FERRIF;
static constexpr uint32_t MCP2518FD_CRC_CRCERRIE = (1u << 24);
static constexpr uint32_t MCP2518FD_CRC_FERRIE = (1u << 25);

// ECCCON (0xE0C) 与 ECCSTA (0xE10)
static constexpr uint32_t MCP2518FD_ECCCON_ECCEN = (1u << 0);
static constexpr uint32_t MCP2518FD_ECCCON_SECIE = (1u << 1);
static constexpr uint32_t MCP2518FD_ECCCON_DEDIE = (1u << 2);
static constexpr uint32_t MCP2518FD_ECCCON_SAFE_ENABLE =
    MCP2518FD_ECCCON_ECCEN | MCP2518FD_ECCCON_SECIE | MCP2518FD_ECCCON_DEDIE;

static constexpr uint32_t MCP2518FD_ECCSTA_SECIF = (1u << 1);
static constexpr uint32_t MCP2518FD_ECCSTA_DEDIF = (1u << 2);
static constexpr uint32_t MCP2518FD_ECCSTA_ERR_MASK =
    MCP2518FD_ECCSTA_SECIF | MCP2518FD_ECCSTA_DEDIF;
static constexpr uint32_t MCP2518FD_ECCSTA_ERRADDR_SHIFT = 16u;
static constexpr uint32_t MCP2518FD_ECCSTA_ERRADDR_MASK = 0x0FFFu;

// CiTSCON (0x014) 晶振频率测量预分频配置：TBCPRE=1023 -> 分频比 1:1024, TBCEN=1
static constexpr uint32_t MCP2518FD_TSCON_TBCPRE_1024 = 1023u;
static constexpr uint32_t MCP2518FD_TSCON_TBCEN = (1u << 16);
static constexpr uint32_t MCP2518FD_TSCON_CAL_ENABLE =
    MCP2518FD_TSCON_TBCEN | MCP2518FD_TSCON_TBCPRE_1024;
static constexpr uint32_t MCP2518FD_TBC_PRESCALER_DIV = 1024u;

// 500.0 kbps @ 80.0% 采样点标称位时序 (40 TQ = 1 + 31 + 8, SJW = 8)
// 20 MHz: BRP=0(/1), TSEG1=30(31 TQ), TSEG2=7(8 TQ), SJW=7(8 TQ) -> 0x001E0707
// 40 MHz: BRP=1(/2), TSEG1=30(31 TQ), TSEG2=7(8 TQ), SJW=7(8 TQ) -> 0x011E0707
static constexpr uint32_t MCP2518FD_NBTCFG_500K_20MHZ = 0x001E0707u;
static constexpr uint32_t MCP2518FD_NBTCFG_500K_40MHZ = 0x011E0707u;
static constexpr uint32_t MCP2518FD_SYSCLK_20MHZ = 20000000u;
static constexpr uint32_t MCP2518FD_SYSCLK_40MHZ = 40000000u;
static constexpr uint32_t MCP2518FD_SYSCLK_20MHZ_MIN = 19600000u; // -2.0%
static constexpr uint32_t MCP2518FD_SYSCLK_20MHZ_MAX = 20400000u; // +2.0%
static constexpr uint32_t MCP2518FD_SYSCLK_40MHZ_MIN = 39200000u; // -2.0%
static constexpr uint32_t MCP2518FD_SYSCLK_40MHZ_MAX = 40800000u; // +2.0%

// CiFIFOCONm / CiFIFOSTAm 位域 (Register 3-17 / 3-18)
static constexpr uint32_t MCP2518FD_FIFOCON_TFNRFNIE = (1u << 0);
static constexpr uint32_t MCP2518FD_FIFOCON_RXOVIE = (1u << 3);
static constexpr uint32_t MCP2518FD_FIFOCON_TXATIE = (1u << 4);
static constexpr uint32_t MCP2518FD_FIFOCON_RXTSEN = (1u << 5);
static constexpr uint32_t MCP2518FD_FIFOCON_RTREN = (1u << 6);
static constexpr uint32_t MCP2518FD_FIFOCON_TXEN = (1u << 7);
static constexpr uint32_t MCP2518FD_FIFOCON_UINC = (1u << 8);
static constexpr uint32_t MCP2518FD_FIFOCON_TXREQ = (1u << 9);
static constexpr uint32_t MCP2518FD_FIFOCON_FRESET = (1u << 10);
static constexpr uint32_t MCP2518FD_FIFOCON_TXAT_THREE_SHOT = (1u << 21);
static constexpr uint32_t MCP2518FD_FIFOCON_TXAT_MASK = (3u << 21);
static constexpr uint32_t MCP2518FD_FIFOCON_FSIZE_SHIFT = 24u;
static constexpr uint32_t MCP2518FD_FIFOCON_FSIZE_MASK = (0x1Fu << 24);
static constexpr uint32_t MCP2518FD_FIFOCON_PLSIZE_MASK = (0x07u << 29);

// WRITE_SAFE 作用于 CiFIFOCONm + 1 字节地址 (bits 15:8) 的安全单字节掩码
static constexpr uint16_t MCP2518FD_REG_CIFIFOCON1_CMD_BYTE = 0x05Du;
static constexpr uint16_t MCP2518FD_REG_CIFIFOCON2_CMD_BYTE = 0x069u;
static constexpr uint8_t MCP2518FD_FIFOCON_BYTE1_UINC = 0x01u;
static constexpr uint8_t MCP2518FD_FIFOCON_BYTE1_UINC_TXREQ = 0x03u;
static constexpr uint8_t MCP2518FD_FIFOCON_BYTE1_FRESET = 0x04u;

// FIFO1 (RX): PLSIZE=0(8B), FSIZE=31(32槽), TXEN=0, RXTSEN=0(16B对象), RXOVIE=1, TFNRFNIE=1
static constexpr uint32_t MCP2518FD_FIFOCON1_RX_CONFIG =
    (31u << MCP2518FD_FIFOCON_FSIZE_SHIFT) |
    MCP2518FD_FIFOCON_RXOVIE | MCP2518FD_FIFOCON_TFNRFNIE;

static constexpr uint32_t MCP2518FD_FIFOCON1_VERIFY_MASK =
    MCP2518FD_FIFOCON_PLSIZE_MASK | MCP2518FD_FIFOCON_FSIZE_MASK |
    MCP2518FD_FIFOCON_TXEN | MCP2518FD_FIFOCON_RXTSEN |
    MCP2518FD_FIFOCON_RXOVIE | MCP2518FD_FIFOCON_TFNRFNIE;

// FIFO2 (TX): PLSIZE=0(8B), FSIZE=7(8槽), TXAT=1(受限3次重传), TXEN=1
static constexpr uint32_t MCP2518FD_FIFOCON2_TX_CONFIG =
    (7u << MCP2518FD_FIFOCON_FSIZE_SHIFT) |
    MCP2518FD_FIFOCON_TXAT_THREE_SHOT | MCP2518FD_FIFOCON_TXEN;

static constexpr uint32_t MCP2518FD_FIFOCON2_VERIFY_MASK =
    MCP2518FD_FIFOCON_PLSIZE_MASK | MCP2518FD_FIFOCON_FSIZE_MASK |
    MCP2518FD_FIFOCON_TXAT_MASK | MCP2518FD_FIFOCON_TXEN;

// CiFIFOSTA 状态位：RX 下 TFNRFNIF=1 表示非空；TX 下 TFNRFNIF=1 表示未满可写
static constexpr uint32_t MCP2518FD_FIFOSTA_TFNRFNIF = (1u << 0);
static constexpr uint32_t MCP2518FD_FIFOSTA_RXOVIF = (1u << 3);
static constexpr uint32_t MCP2518FD_FIFOSTA_TXATIF = (1u << 4);
static constexpr uint32_t MCP2518FD_FIFOSTA_TXERR = (1u << 5);
static constexpr uint32_t MCP2518FD_FIFOSTA_TXLARB = (1u << 6);
static constexpr uint32_t MCP2518FD_FIFOSTA_TXABT = (1u << 7);
static constexpr uint16_t MCP2518FD_REG_CIFIFOSTA1_FLAG_BYTE = 0x060u;
// RXOVIF 为 R/W-0 位（写 0 清零、写 1 不变），仅清除 bit3 保留其余状态位语义
static constexpr uint8_t MCP2518FD_FIFOSTA1_CLEAR_RXOVIF_BYTE =
    static_cast<uint8_t>(~MCP2518FD_FIFOSTA_RXOVIF);

// Filter 0 全接收路由至 FIFO1: FLTEN0=1 (bit7), F0BP=1 (FIFO1) -> 0x00000081
static constexpr uint32_t MCP2518FD_FLTCON0_ACCEPT_ALL_FIFO1 = 0x00000081u;

// CiINT (0x01C): 仅启用总 INT# 引脚 (Pin 4 -> ESP32-S3 GPIO8) 的接收/溢出/错误通知
static constexpr uint32_t MCP2518FD_CIINT_RXIF = (1u << 1);
static constexpr uint32_t MCP2518FD_CIINT_MODIF = (1u << 3);
static constexpr uint32_t MCP2518FD_CIINT_ECCIF = (1u << 8);
static constexpr uint32_t MCP2518FD_CIINT_SPICRCIF = (1u << 9);
static constexpr uint32_t MCP2518FD_CIINT_RXOVIF = (1u << 11);
static constexpr uint32_t MCP2518FD_CIINT_SERRIF = (1u << 12);
static constexpr uint32_t MCP2518FD_CIINT_CERRIF = (1u << 13);
static constexpr uint32_t MCP2518FD_CIINT_RXIE = (1u << 17);
static constexpr uint32_t MCP2518FD_CIINT_ECCIE = (1u << 24);
static constexpr uint32_t MCP2518FD_CIINT_SPICRCIE = (1u << 25);
static constexpr uint32_t MCP2518FD_CIINT_RXOVIE = (1u << 27);
static constexpr uint32_t MCP2518FD_CIINT_SERRIE = (1u << 28);
static constexpr uint32_t MCP2518FD_CIINT_CERRIE = (1u << 29);
static constexpr uint32_t MCP2518FD_CIINT_ENABLE_DEFAULT =
    MCP2518FD_CIINT_RXIE | MCP2518FD_CIINT_ECCIE | MCP2518FD_CIINT_SPICRCIE |
    MCP2518FD_CIINT_RXOVIE | MCP2518FD_CIINT_SERRIE | MCP2518FD_CIINT_CERRIE;

// CiTREC (0x034) 错误计数与状态位，映射至现有架构兼容的 MCP2515 EFLG 位图
static constexpr uint32_t MCP2518FD_TREC_REC_MASK = 0x000000FFu;
static constexpr uint32_t MCP2518FD_TREC_TEC_SHIFT = 8u;
static constexpr uint32_t MCP2518FD_TREC_TEC_MASK = 0x0000FF00u;
static constexpr uint32_t MCP2518FD_TREC_EWARN = (1u << 16);
static constexpr uint32_t MCP2518FD_TREC_RXWARN = (1u << 17);
static constexpr uint32_t MCP2518FD_TREC_TXWARN = (1u << 18);
static constexpr uint32_t MCP2518FD_TREC_RXBP = (1u << 19);
static constexpr uint32_t MCP2518FD_TREC_TXBP = (1u << 20);
static constexpr uint32_t MCP2518FD_TREC_TXBO = (1u << 21);

static constexpr uint8_t MCP2518FD_EFLG_EWARN = 0x01u;
static constexpr uint8_t MCP2518FD_EFLG_RXWAR = 0x02u;
static constexpr uint8_t MCP2518FD_EFLG_TXWAR = 0x04u;
static constexpr uint8_t MCP2518FD_EFLG_RXEP = 0x08u;
static constexpr uint8_t MCP2518FD_EFLG_TXEP = 0x10u;
static constexpr uint8_t MCP2518FD_EFLG_TXBO = 0x20u;
static constexpr uint8_t MCP2518FD_EFLG_RX0OVR = 0x40u;
static constexpr uint8_t MCP2518FD_EFLG_RX1OVR = 0x80u;

// ─── Classical CAN 2.0 消息对象字与 can_frame 标志位 (DS20006027B §4.2) ────
static constexpr uint32_t MCP2518FD_OBJ_ID_SID_MASK = 0x000007FFu;
static constexpr uint32_t MCP2518FD_OBJ_ID_EID_SHIFT = 11u;
static constexpr uint32_t MCP2518FD_OBJ_ID_EID_MASK = 0x0003FFFFu;

static constexpr uint32_t MCP2518FD_OBJ_FLAGS_DLC_MASK = 0x0Fu;
static constexpr uint32_t MCP2518FD_OBJ_FLAGS_IDE = (1u << 4);
static constexpr uint32_t MCP2518FD_OBJ_FLAGS_RTR = (1u << 5);
static constexpr uint32_t MCP2518FD_OBJ_FLAGS_BRS = (1u << 6);
static constexpr uint32_t MCP2518FD_OBJ_FLAGS_FDF = (1u << 7);
static constexpr uint32_t MCP2518FD_OBJ_FLAGS_ESI = (1u << 8);

static constexpr uint32_t MCP2518FD_CAN_EFF_FLAG = 0x80000000UL;
static constexpr uint32_t MCP2518FD_CAN_RTR_FLAG = 0x40000000UL;
static constexpr uint32_t MCP2518FD_CAN_ERR_FLAG = 0x20000000UL;
static constexpr uint32_t MCP2518FD_CAN_SFF_MASK = 0x000007FFUL;
static constexpr uint32_t MCP2518FD_CAN_EFF_MASK = 0x1FFFFFFFUL;
static constexpr uint32_t MCP2518FD_CAN_EFF_SID_SHIFT = 18u;
static constexpr uint32_t MCP2518FD_CAN_EFF_EID_MASK = 0x0003FFFFUL;

// ─── 1. 模式提取与安全寄存器判定（闭环审查问题 #16 运算符优先级缺陷） ───────

// 从 CiCON 安全提取当前实际工作模式 OPMOD[23:21]，显式括号彻底杜绝 & 与 == 优先级问题
constexpr uint8_t mcp2518fdOpmodPure(uint32_t cicon) noexcept {
  return static_cast<uint8_t>((cicon >> MCP2518FD_CICON_OPMOD_SHIFT) &
                              MCP2518FD_CICON_MODE_MASK);
}

// 从 CiCON 提取请求模式 REQOP[26:24]
constexpr uint8_t mcp2518fdReqopPure(uint32_t cicon) noexcept {
  return static_cast<uint8_t>((cicon >> MCP2518FD_CICON_REQOP_SHIFT) &
                              MCP2518FD_CICON_MODE_MASK);
}

// 判断 32-bit 寄存器读值是否为全 0 或全 1 的总线浮空/断线无效态
constexpr bool mcp2518fdRegAllZeroOrOnesPure(uint32_t reg) noexcept {
  return reg == 0x00000000u || reg == 0xFFFFFFFFu;
}

// 判断 CiCON 读回是否非浮空且严格进入了期望的 OPMOD
constexpr bool mcp2518fdOpmodConfirmedPure(uint32_t cicon,
                                           uint8_t expectedMode) noexcept {
  return !mcp2518fdRegAllZeroOrOnesPure(cicon) &&
         (mcp2518fdOpmodPure(cicon) == expectedMode);
}

// 实车固件运行目标模式白名单：仅允许 Config(0x04)、Listen-Only(0x03)、Normal CAN 2.0(0x06)
constexpr bool mcp2518fdVehicleTargetModeAllowedPure(uint8_t mode) noexcept {
  return mode == MCP2518FD_MODE_CONFIG ||
         mode == MCP2518FD_MODE_LISTEN_ONLY ||
         mode == MCP2518FD_MODE_NORMAL_CAN20;
}

// 构造实车安全 CiCON 寄存器值（若请求非法模式则强制降级为 Config 0x04）
constexpr uint32_t mcp2518fdBuildCiConPure(uint8_t reqop,
                                           bool abortAllTx = false) noexcept {
  const uint8_t safeReqop = mcp2518fdVehicleTargetModeAllowedPure(reqop)
                                ? reqop
                                : MCP2518FD_MODE_CONFIG;
  return (abortAllTx ? MCP2518FD_CICON_ABAT : 0u) |
         (static_cast<uint32_t>(safeReqop) << MCP2518FD_CICON_REQOP_SHIFT) |
         MCP2518FD_CICON_SAFE_FLAGS;
}

// 校验 CiCON 读回的关键安全控制位是否与预期一致
constexpr bool mcp2518fdCiConSafetyBitsValidPure(uint32_t cicon) noexcept {
  return !mcp2518fdRegAllZeroOrOnesPure(cicon) &&
         ((cicon & MCP2518FD_CICON_VERIFY_MASK) ==
          MCP2518FD_CICON_VERIFY_EXPECTED);
}

// 校验 OSC 时钟稳定就绪位（外部晶振直驱、无 PLL、无分频、未进低功耗休眠 LPMEN=0）
constexpr bool mcp2518fdOscReadyPure(uint32_t osc) noexcept {
  return !mcp2518fdRegAllZeroOrOnesPure(osc) &&
         ((osc & MCP2518FD_OSC_OSCRDY) != 0u) &&
         ((osc & (MCP2518FD_OSC_OSCDIS | MCP2518FD_OSC_LPMEN |
                  MCP2518FD_OSC_PLLEN | MCP2518FD_OSC_SCLKDIV)) == 0u);
}

// 校验 IOCON 引脚保护位（锁定 PM0/1=1, TRIS0/1=1, XSTBYEN=0, TXCANOD=0, SOF=0, INTOD=0）
constexpr bool mcp2518fdIoconReadbackValidPure(uint32_t iocon) noexcept {
  return !mcp2518fdRegAllZeroOrOnesPure(iocon) &&
         ((iocon & MCP2518FD_IOCON_VERIFY_MASK) ==
          MCP2518FD_IOCON_VERIFY_EXPECTED);
}

// ─── 2. Microchip SPI CRC-16 与安全指令封装 (DS20006027B §4.1.6-4.1.8) ──────
// 多项式 0x8005 (x^16 + x^15 + x^2 + 1)，初值 0xFFFF，MSB-first 左移非反射，xorOut=0x0000

constexpr uint16_t mcp2518fdCrc16BytePure(uint16_t crc, uint8_t data) noexcept {
  crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data) << 8u);
  for (uint8_t bit = 0u; bit < 8u; ++bit) {
    if ((crc & 0x8000u) != 0u) {
      crc = static_cast<uint16_t>((crc << 1u) ^ 0x8005u);
    } else {
      crc = static_cast<uint16_t>(crc << 1u);
    }
  }
  return crc;
}

constexpr uint16_t mcp2518fdCrc16UpdatePure(uint16_t crc, const uint8_t *data,
                                            size_t len) noexcept {
  if (data == nullptr) {
    return crc;
  }
  for (size_t i = 0u; i < len; ++i) {
    crc = mcp2518fdCrc16BytePure(crc, data[i]);
  }
  return crc;
}

constexpr uint16_t mcp2518fdCrc16Pure(const uint8_t *data, size_t len) noexcept {
  return mcp2518fdCrc16UpdatePure(0xFFFFu, data, len);
}

// 判断地址是否位于 2KB Message RAM [0x400, 0xC00)
constexpr bool mcp2518fdAddrInRamPure(uint16_t addr) noexcept {
  return addr >= MCP2518FD_RAM_BASE && addr < MCP2518FD_RAM_END_EXCLUSIVE;
}

// 判断地址是否位于合法 SFR 区间
constexpr bool mcp2518fdAddrInSfrPure(uint16_t addr) noexcept {
  return (addr <= (MCP2518FD_CAN_SFR_MAX_ADDR + 3u)) ||
         (addr >= MCP2518FD_DEV_SFR_MIN_ADDR &&
          addr <= MCP2518FD_DEV_SFR_MAX_ADDR);
}

// 计算 READ_CRC (0x0B) / WRITE_CRC (0x0A) 第 3 字节长度字段：
// 硬件规则：访问 SFR 区传字节数 nBytes；访问 Message RAM (0x400..0xBFF) 传 32-bit 字数 (nBytes >> 2)
constexpr bool mcp2518fdEncodeCrcLenFieldPure(uint16_t addr, size_t nBytes,
                                              uint8_t &outLenField) noexcept {
  if (nBytes == 0u) {
    return false;
  }
  if (mcp2518fdAddrInRamPure(addr)) {
    if (((addr & 0x03u) != 0u) || ((nBytes & 0x03u) != 0u)) {
      return false;
    }
    if ((static_cast<size_t>(addr) + nBytes) > MCP2518FD_RAM_END_EXCLUSIVE) {
      return false;
    }
    const size_t nWords = nBytes >> 2u;
    if (nWords == 0u || nWords > 0xFFu) {
      return false;
    }
    outLenField = static_cast<uint8_t>(nWords);
    return true;
  }
  if (!mcp2518fdAddrInSfrPure(addr) || nBytes > 0xFFu) {
    return false;
  }
  const size_t endAddr = static_cast<size_t>(addr) + nBytes - 1u;
  const bool inCanSfr = (addr <= (MCP2518FD_CAN_SFR_MAX_ADDR + 3u)) &&
                        (endAddr <= (MCP2518FD_CAN_SFR_MAX_ADDR + 3u));
  const bool inDevSfr = (addr >= MCP2518FD_DEV_SFR_MIN_ADDR) &&
                        (endAddr <= MCP2518FD_DEV_SFR_MAX_ADDR);
  if (!inCanSfr && !inDevSfr) {
    return false;
  }
  outLenField = static_cast<uint8_t>(nBytes);
  return true;
}

// 构造 WRITE_CRC (0x0A) 完整单帧缓冲: [cmd_hi, cmd_lo, lenField, data..., crc_hi, crc_lo]
static inline size_t mcp2518fdBuildWriteCrcFramePure(uint16_t addr,
                                                     const uint8_t *data,
                                                     size_t nBytes,
                                                     uint8_t *outBuf,
                                                     size_t outCap) noexcept {
  if (data == nullptr || outBuf == nullptr || outCap < (nBytes + 5u)) {
    return 0u;
  }
  // DS80000789E Errata #5：禁止任何写事务覆盖 0xE06 只读 GPIO 状态字节
  if (addr <= MCP2518FD_REG_IOCON_READONLY_GPIO_BYTE &&
      (static_cast<size_t>(addr) + nBytes) >
          MCP2518FD_REG_IOCON_READONLY_GPIO_BYTE) {
    return 0u;
  }
  uint8_t lenField = 0u;
  if (!mcp2518fdEncodeCrcLenFieldPure(addr, nBytes, lenField)) {
    return 0u;
  }
  const uint16_t cmdWord =
      static_cast<uint16_t>(MCP2518FD_SPI_CMD_WRITE_CRC |
                            (addr & MCP2518FD_SPI_ADDR_MASK));
  outBuf[0] = static_cast<uint8_t>(cmdWord >> 8u);
  outBuf[1] = static_cast<uint8_t>(cmdWord & 0xFFu);
  outBuf[2] = lenField;
  memcpy(outBuf + 3u, data, nBytes);
  const uint16_t crc = mcp2518fdCrc16Pure(outBuf, 3u + nBytes);
  outBuf[3u + nBytes] = static_cast<uint8_t>(crc >> 8u);
  outBuf[4u + nBytes] = static_cast<uint8_t>(crc & 0xFFu);
  return nBytes + 5u;
}

// 构造 READ_CRC (0x0B) 全双工发送缓冲: [cmd_hi, cmd_lo, lenField, 0x00 * (nBytes + 2)]
static inline size_t mcp2518fdBuildReadCrcTxFramePure(uint16_t addr,
                                                      size_t nBytes,
                                                      uint8_t *outTxBuf,
                                                      size_t outCap) noexcept {
  if (outTxBuf == nullptr || outCap < (nBytes + 5u)) {
    return 0u;
  }
  uint8_t lenField = 0u;
  if (!mcp2518fdEncodeCrcLenFieldPure(addr, nBytes, lenField)) {
    return 0u;
  }
  const uint16_t cmdWord =
      static_cast<uint16_t>(MCP2518FD_SPI_CMD_READ_CRC |
                            (addr & MCP2518FD_SPI_ADDR_MASK));
  outTxBuf[0] = static_cast<uint8_t>(cmdWord >> 8u);
  outTxBuf[1] = static_cast<uint8_t>(cmdWord & 0xFFu);
  outTxBuf[2] = lenField;
  memset(outTxBuf + 3u, 0, nBytes + 2u);
  return nBytes + 5u;
}

// 校验 READ_CRC (0x0B) 全双工接收缓冲并提取有效负载
// CRC 覆盖范围：主机发出的 3 字节头 [cmd_hi, cmd_lo, lenField] + 从机返回的 nBytes 数据字节
static inline bool mcp2518fdVerifyReadCrcRxFramePure(const uint8_t *txHdr3,
                                                     const uint8_t *rxFrame,
                                                     size_t nBytes,
                                                     uint8_t *outData) noexcept {
  if (txHdr3 == nullptr || rxFrame == nullptr || nBytes == 0u) {
    return false;
  }
  uint16_t expectedCrc = mcp2518fdCrc16Pure(txHdr3, 3u);
  expectedCrc = mcp2518fdCrc16UpdatePure(expectedCrc, rxFrame + 3u, nBytes);
  const uint16_t receivedCrc =
      static_cast<uint16_t>((static_cast<uint16_t>(rxFrame[3u + nBytes]) << 8u) |
                            static_cast<uint16_t>(rxFrame[4u + nBytes]));
  if (expectedCrc != receivedCrc) {
    return false;
  }
  if (outData != nullptr) {
    memcpy(outData, rxFrame + 3u, nBytes);
  }
  return true;
}

// 构造 WRITE_SAFE (0x0C) 5 字节单字节安全写指令: [cmd_hi, cmd_lo, dataByte, crc_hi, crc_lo]
// 芯片硬件仅在 CRC-16 完全匹配时才提交该字节，用于安全触发 UINC / TXREQ 及 IOCON 单字节写
constexpr bool mcp2518fdBuildWriteSafeFramePure(uint16_t addr, uint8_t dataByte,
                                                uint8_t outFrame[5]) noexcept {
  if (outFrame == nullptr || !mcp2518fdAddrInSfrPure(addr) ||
      addr == MCP2518FD_REG_IOCON_READONLY_GPIO_BYTE) {
    return false;
  }
  const uint16_t cmdWord =
      static_cast<uint16_t>(MCP2518FD_SPI_CMD_WRITE_SAFE |
                            (addr & MCP2518FD_SPI_ADDR_MASK));
  outFrame[0] = static_cast<uint8_t>(cmdWord >> 8u);
  outFrame[1] = static_cast<uint8_t>(cmdWord & 0xFFu);
  outFrame[2] = dataByte;
  const uint16_t crc = mcp2518fdCrc16Pure(outFrame, 3u);
  outFrame[3] = static_cast<uint8_t>(crc >> 8u);
  outFrame[4] = static_cast<uint8_t>(crc & 0xFFu);
  return true;
}

// ─── 3. 小端序 32-bit 读写辅助函数 ──────────────────────────────────────────

constexpr void mcp2518fdPutLe32Pure(uint8_t out[4], uint32_t v) noexcept {
  out[0] = static_cast<uint8_t>(v & 0xFFu);
  out[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
  out[2] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
  out[3] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
}

constexpr uint32_t mcp2518fdGetLe32Pure(const uint8_t in[4]) noexcept {
  return static_cast<uint32_t>(in[0]) |
         (static_cast<uint32_t>(in[1]) << 8u) |
         (static_cast<uint32_t>(in[2]) << 16u) |
         (static_cast<uint32_t>(in[3]) << 24u);
}

// ─── 4. 晶振频率实测分类器 (CiTSCON 1:1024 + CiTBC + esp_timer 窗口) ────────
// 闭环审查问题 #14：严禁盲猜 20MHz 或 40MHz，仅接受 20MHz±2% 或 40MHz±2%，其余一律 Fail-Closed

struct Mcp2518fdClockCalResultPure {
  bool valid;               // 是否命中合法候选晶振窗口
  uint32_t measuredSysclkHz; // 实测折算系统时钟 (Hz)
  uint32_t nominalSysclkHz;  // 归类标称时钟 (20000000 或 40000000，失败为 0)
  uint32_t ciNbtcfg;         // 对应的 500.0 kbps @ 80.0% 采样点寄存器值
};

constexpr Mcp2518fdClockCalResultPure mcp2518fdClassifySysclkPure(
    uint32_t deltaTicks, uint64_t elapsedUs) noexcept {
  Mcp2518fdClockCalResultPure res = {false, 0u, 0u, 0u};
  // 拒绝异常测量窗口 (< 5ms 或 > 1s) 及全零/全一异常读数
  if (elapsedUs < 5000ULL || elapsedUs > 1000000ULL ||
      deltaTicks == 0u || deltaTicks == 0xFFFFFFFFu) {
    return res;
  }
  const uint64_t numerator =
      static_cast<uint64_t>(deltaTicks) *
      static_cast<uint64_t>(MCP2518FD_TBC_PRESCALER_DIV) * 1000000ULL;
  const uint64_t measuredHz64 = (numerator + (elapsedUs / 2ULL)) / elapsedUs;
  if (measuredHz64 > 0xFFFFFFFFULL) {
    return res;
  }
  res.measuredSysclkHz = static_cast<uint32_t>(measuredHz64);
  if (res.measuredSysclkHz >= MCP2518FD_SYSCLK_20MHZ_MIN &&
      res.measuredSysclkHz <= MCP2518FD_SYSCLK_20MHZ_MAX) {
    res.valid = true;
    res.nominalSysclkHz = MCP2518FD_SYSCLK_20MHZ;
    res.ciNbtcfg = MCP2518FD_NBTCFG_500K_20MHZ;
    return res;
  }
  if (res.measuredSysclkHz >= MCP2518FD_SYSCLK_40MHZ_MIN &&
      res.measuredSysclkHz <= MCP2518FD_SYSCLK_40MHZ_MAX) {
    res.valid = true;
    res.nominalSysclkHz = MCP2518FD_SYSCLK_40MHZ;
    res.ciNbtcfg = MCP2518FD_NBTCFG_500K_40MHZ;
    return res;
  }
  return res;
}

// ─── 5. 严格的 FIFO 用户地址 (CiFIFOUA) 边界与 16B 对齐校验（闭环审查问题 #12） ─

// FIFO1 (RX) 用户偏移必须位于 [0x000, 0x200) 且 16 字节对齐
constexpr bool mcp2518fdRxFifoUaValidPure(uint32_t ua) noexcept {
  return ua < MCP2518FD_FIFO1_UA_END_EXCLUSIVE && ((ua & 0x0Fu) == 0u);
}

// FIFO2 (TX) 用户偏移必须位于 [0x200, 0x280) 且 16 字节对齐
constexpr bool mcp2518fdTxFifoUaValidPure(uint32_t ua) noexcept {
  return ua >= MCP2518FD_FIFO2_UA_BEGIN &&
         ua < MCP2518FD_FIFO2_UA_END_EXCLUSIVE &&
         ((ua & 0x0Fu) == 0u);
}

constexpr uint16_t mcp2518fdFifoUaToRamAddrPure(uint32_t ua) noexcept {
  return static_cast<uint16_t>(MCP2518FD_RAM_BASE + ua);
}

// ─── 6. Classical CAN 2.0 16 字节消息对象编解码（禁用并拦截 FD 帧） ─────────

enum class Mcp2518fdRxDecodeStatusPure : uint8_t {
  Ok = 0u,
  NullArg = 1u,
  RejectedFdOrBrs = 2u,
  RejectedInvalidDlc = 3u,
};

template <typename CanFrameT>
static inline bool mcp2518fdEncodeTxObjectPure(const CanFrameT &frame,
                                               uint8_t outObj[16]) noexcept {
  if (outObj == nullptr || frame.can_dlc > 8u) {
    return false;
  }
  if ((frame.can_id & MCP2518FD_CAN_ERR_FLAG) != 0u) {
    return false;
  }
  const bool isEff = (frame.can_id & MCP2518FD_CAN_EFF_FLAG) != 0u;
  const bool isRtr = (frame.can_id & MCP2518FD_CAN_RTR_FLAG) != 0u;
  const uint32_t rawId =
      frame.can_id & ~(MCP2518FD_CAN_EFF_FLAG | MCP2518FD_CAN_RTR_FLAG);

  uint32_t idWord = 0u;
  uint32_t flagsWord = static_cast<uint32_t>(frame.can_dlc & 0x0Fu);
  if (isEff) {
    if (rawId > MCP2518FD_CAN_EFF_MASK) {
      return false;
    }
    // 29-bit EID 映射：can_id[28:18] -> SID[10:0], can_id[17:0] -> EID[17:0]
    const uint32_t sid =
        (rawId >> MCP2518FD_CAN_EFF_SID_SHIFT) & MCP2518FD_OBJ_ID_SID_MASK;
    const uint32_t eid = rawId & MCP2518FD_CAN_EFF_EID_MASK;
    idWord = sid | (eid << MCP2518FD_OBJ_ID_EID_SHIFT);
    flagsWord |= MCP2518FD_OBJ_FLAGS_IDE;
  } else {
    if (rawId > MCP2518FD_CAN_SFF_MASK) {
      return false;
    }
    idWord = rawId & MCP2518FD_OBJ_ID_SID_MASK;
  }

  memset(outObj, 0, MCP2518FD_MSG_OBJ_BYTES);
  if (isRtr) {
    flagsWord |= MCP2518FD_OBJ_FLAGS_RTR;
  } else if (frame.can_dlc > 0u) {
    memcpy(outObj + 8u, frame.data, frame.can_dlc);
  }
  // FDF=0, BRS=0, ESI=0 恒为 0，硬件级仅封装 Classical CAN 2.0 帧
  mcp2518fdPutLe32Pure(outObj, idWord);
  mcp2518fdPutLe32Pure(outObj + 4u, flagsWord);
  return true;
}

template <typename CanFrameT>
static inline Mcp2518fdRxDecodeStatusPure mcp2518fdDecodeRxObjectPure(
    const uint8_t inObj[16], CanFrameT &outFrame) noexcept {
  if (inObj == nullptr) {
    return Mcp2518fdRxDecodeStatusPure::NullArg;
  }
  const uint32_t idWord = mcp2518fdGetLe32Pure(inObj);
  const uint32_t flagsWord = mcp2518fdGetLe32Pure(inObj + 4u);

  // Listen-Only 模式下控制器可能接收到总线上的 FD 帧；一旦发现 FDF 或 BRS 立即拒绝并丢弃
  if ((flagsWord & (MCP2518FD_OBJ_FLAGS_FDF | MCP2518FD_OBJ_FLAGS_BRS)) != 0u) {
    return Mcp2518fdRxDecodeStatusPure::RejectedFdOrBrs;
  }
  const uint8_t dlc = static_cast<uint8_t>(flagsWord & MCP2518FD_OBJ_FLAGS_DLC_MASK);
  if (dlc > 8u) {
    return Mcp2518fdRxDecodeStatusPure::RejectedInvalidDlc;
  }

  uint32_t canId = 0u;
  if ((flagsWord & MCP2518FD_OBJ_FLAGS_IDE) != 0u) {
    const uint32_t sid = idWord & MCP2518FD_OBJ_ID_SID_MASK;
    const uint32_t eid =
        (idWord >> MCP2518FD_OBJ_ID_EID_SHIFT) & MCP2518FD_OBJ_ID_EID_MASK;
    canId = MCP2518FD_CAN_EFF_FLAG |
            (sid << MCP2518FD_CAN_EFF_SID_SHIFT) | eid;
  } else {
    canId = idWord & MCP2518FD_OBJ_ID_SID_MASK;
  }

  memset(outFrame.data, 0, 8u);
  if ((flagsWord & MCP2518FD_OBJ_FLAGS_RTR) != 0u) {
    canId |= MCP2518FD_CAN_RTR_FLAG;
  } else if (dlc > 0u) {
    memcpy(outFrame.data, inObj + 8u, dlc);
  }
  outFrame.can_id = canId;
  outFrame.can_dlc = dlc;
  return Mcp2518fdRxDecodeStatusPure::Ok;
}

// ─── 7. CiTREC 状态映射（闭环审查问题 #13：屏蔽 Config 态默认假 TXBO） ───────
// DS20006027B Register 3-13：复位/Configuration 态 (OPMOD==0x04) 下 CiTREC 默认值为
// 0x00200000 (TXBO=1)。若此时并未锁存真实运行期 Bus-Off，必须屏蔽该假 TXBO 位以免误报

constexpr uint8_t mcp2518fdMapTrecToEflgPure(uint32_t trec, uint8_t opmod,
                                             bool realBusOffLatched,
                                             bool rxOverflowLatched) noexcept {
  uint8_t eflg = 0u;
  if (!mcp2518fdRegAllZeroOrOnesPure(trec)) {
    if ((trec & MCP2518FD_TREC_EWARN) != 0u) {
      eflg |= MCP2518FD_EFLG_EWARN;
    }
    if ((trec & MCP2518FD_TREC_RXWARN) != 0u) {
      eflg |= MCP2518FD_EFLG_RXWAR;
    }
    if ((trec & MCP2518FD_TREC_TXWARN) != 0u) {
      eflg |= MCP2518FD_EFLG_TXWAR;
    }
    if ((trec & MCP2518FD_TREC_RXBP) != 0u) {
      eflg |= MCP2518FD_EFLG_RXEP;
    }
    if ((trec & MCP2518FD_TREC_TXBP) != 0u) {
      eflg |= MCP2518FD_EFLG_TXEP;
    }
    const bool suppressConfigTxbo =
        (opmod == MCP2518FD_MODE_CONFIG) && !realBusOffLatched;
    if (!suppressConfigTxbo &&
        (((trec & MCP2518FD_TREC_TXBO) != 0u) || realBusOffLatched)) {
      eflg |= MCP2518FD_EFLG_TXBO;
    }
  } else if (realBusOffLatched) {
    eflg |= MCP2518FD_EFLG_TXBO;
  }
  if (rxOverflowLatched) {
    eflg |= MCP2518FD_EFLG_RX0OVR;
  }
  return eflg;
}

// ─── 8. 16 字节板卡固件签名与 15 字节跨块重叠滑窗扫描器（闭环审查问题 #15） ──
// 重要设计：扫描器内部使用异或掩码逐字节还原期望签名，绝不在纯头文件的 .rodata 中留下
// 连续明文 16 字节特征串，从而保证 T2CAN_CAN_A_FD=0 经典固件二进制绝不会误含 FD 签名！
// 仅 T2CAN_CAN_A_FD=1 编译产物在 mcp2518fd_can_a.h 中显式嵌入连续 16 字节明文 .rodata 签名。
//
// 明文 16 字节签名定义：
//   "T2CANFD-H784A\x25\x18\xFD" (16 bytes: 54 32 43 41 4E 46 44 2D 48 37 38 34 41 25 18 FD)

static constexpr size_t MCP2518FD_OTA_SIGNATURE_LEN = 16u;
static constexpr size_t MCP2518FD_OTA_OVERLAP_LEN = 15u;
static constexpr uint8_t MCP2518FD_OTA_SIG_XOR_KEY = 0xA5u;

static constexpr uint8_t MCP2518FD_OTA_SIG_MASKED[MCP2518FD_OTA_SIGNATURE_LEN] = {
    static_cast<uint8_t>(0x54u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 'T'
    static_cast<uint8_t>(0x32u ^ MCP2518FD_OTA_SIG_XOR_KEY), // '2'
    static_cast<uint8_t>(0x43u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 'C'
    static_cast<uint8_t>(0x41u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 'A'
    static_cast<uint8_t>(0x4Eu ^ MCP2518FD_OTA_SIG_XOR_KEY), // 'N'
    static_cast<uint8_t>(0x46u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 'F'
    static_cast<uint8_t>(0x44u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 'D'
    static_cast<uint8_t>(0x2Du ^ MCP2518FD_OTA_SIG_XOR_KEY), // '-'
    static_cast<uint8_t>(0x48u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 'H'
    static_cast<uint8_t>(0x37u ^ MCP2518FD_OTA_SIG_XOR_KEY), // '7'
    static_cast<uint8_t>(0x38u ^ MCP2518FD_OTA_SIG_XOR_KEY), // '8'
    static_cast<uint8_t>(0x34u ^ MCP2518FD_OTA_SIG_XOR_KEY), // '4'
    static_cast<uint8_t>(0x41u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 'A'
    static_cast<uint8_t>(0x25u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 0x25
    static_cast<uint8_t>(0x18u ^ MCP2518FD_OTA_SIG_XOR_KEY), // 0x18
    static_cast<uint8_t>(0xFDu ^ MCP2518FD_OTA_SIG_XOR_KEY)  // 0xFD
};

constexpr uint8_t mcp2518fdOtaSignatureBytePure(size_t index) noexcept {
  return index < MCP2518FD_OTA_SIGNATURE_LEN
             ? static_cast<uint8_t>(MCP2518FD_OTA_SIG_MASKED[index] ^
                                    MCP2518FD_OTA_SIG_XOR_KEY)
             : 0u;
}

constexpr bool mcp2518fdOtaWindowMatchesPure(const uint8_t *window16) noexcept {
  if (window16 == nullptr) {
    return false;
  }
  if (window16[0] != mcp2518fdOtaSignatureBytePure(0u)) {
    return false;
  }
  for (size_t i = 1u; i < MCP2518FD_OTA_SIGNATURE_LEN; ++i) {
    if (window16[i] != mcp2518fdOtaSignatureBytePure(i)) {
      return false;
    }
  }
  return true;
}

// 15 字节重叠滑窗流式扫描器：支持任意分片粒度（含逐字节 1B、15+1、1+15、TCP MSS 分片）
struct Mcp2518fdOtaSignatureScannerPure {
  uint8_t tail[MCP2518FD_OTA_OVERLAP_LEN] = {};
  uint8_t tailLen = 0u;
  bool matched = false;
  uint64_t scannedBytes = 0u;

  constexpr void reset() noexcept {
    for (size_t i = 0u; i < MCP2518FD_OTA_OVERLAP_LEN; ++i) {
      tail[i] = 0u;
    }
    tailLen = 0u;
    matched = false;
    scannedBytes = 0u;
  }

  inline bool feed(const uint8_t *chunk, size_t len) noexcept {
    if (chunk == nullptr || len == 0u) {
      return matched;
    }
    scannedBytes += static_cast<uint64_t>(len);
    if (matched) {
      return true;
    }

    // 1) 检查跨越上一分片尾部 tail[0..tailLen-1] 与当前分片前 15 字节的所有跨界窗口
    if (tailLen > 0u) {
      uint8_t boundary[MCP2518FD_OTA_OVERLAP_LEN + MCP2518FD_OTA_OVERLAP_LEN] = {};
      const size_t headCopy =
          len < MCP2518FD_OTA_OVERLAP_LEN ? len : MCP2518FD_OTA_OVERLAP_LEN;
      memcpy(boundary, tail, tailLen);
      memcpy(boundary + tailLen, chunk, headCopy);
      const size_t total = static_cast<size_t>(tailLen) + headCopy;
      if (total >= MCP2518FD_OTA_SIGNATURE_LEN) {
        const size_t maxStart = total - MCP2518FD_OTA_SIGNATURE_LEN;
        for (size_t s = 0u; s <= maxStart; ++s) {
          if (mcp2518fdOtaWindowMatchesPure(boundary + s)) {
            matched = true;
            return true;
          }
        }
      }
    }

    // 2) 检查当前分片内部完整包含的 16 字节连续窗口
    if (len >= MCP2518FD_OTA_SIGNATURE_LEN) {
      const size_t maxStart = len - MCP2518FD_OTA_SIGNATURE_LEN;
      for (size_t s = 0u; s <= maxStart; ++s) {
        if (mcp2518fdOtaWindowMatchesPure(chunk + s)) {
          matched = true;
          return true;
        }
      }
    }

    // 3) 更新 15 字节尾部重叠缓存，供下一包跨分片匹配
    if (len >= MCP2518FD_OTA_OVERLAP_LEN) {
      memcpy(tail, chunk + (len - MCP2518FD_OTA_OVERLAP_LEN),
             MCP2518FD_OTA_OVERLAP_LEN);
      tailLen = static_cast<uint8_t>(MCP2518FD_OTA_OVERLAP_LEN);
    } else {
      const size_t combined = static_cast<size_t>(tailLen) + len;
      if (combined <= MCP2518FD_OTA_OVERLAP_LEN) {
        memcpy(tail + tailLen, chunk, len);
        tailLen = static_cast<uint8_t>(combined);
      } else {
        const size_t drop = combined - MCP2518FD_OTA_OVERLAP_LEN;
        const size_t keepFromTail = static_cast<size_t>(tailLen) - drop;
        memmove(tail, tail + drop, keepFromTail);
        memcpy(tail + keepFromTail, chunk, len);
        tailLen = static_cast<uint8_t>(MCP2518FD_OTA_OVERLAP_LEN);
      }
    }
    return false;
  }
};

// ─── 编译期静态自检断言 ─────────────────────────────────────────────────────
static_assert(mcp2518fdOpmodPure(0x04800760u) == MCP2518FD_MODE_CONFIG,
              "OPMOD extraction must decode Configuration mode (0x04)");
static_assert(mcp2518fdOpmodPure(0x04600760u) == MCP2518FD_MODE_LISTEN_ONLY,
              "OPMOD extraction must decode Listen-Only mode (0x03)");
static_assert(mcp2518fdOpmodPure(0x06C00760u) == MCP2518FD_MODE_NORMAL_CAN20,
              "OPMOD extraction must decode Normal CAN 2.0 mode (0x06)");
static_assert(!mcp2518fdVehicleTargetModeAllowedPure(MCP2518FD_MODE_MIXED_FORBIDDEN),
              "Mixed CAN FD mode (0x00) must be forbidden in vehicle runtime");
static_assert(!mcp2518fdVehicleTargetModeAllowedPure(MCP2518FD_MODE_EXT_LOOPBACK_FORBIDDEN),
              "External Loopback mode (0x05) must be forbidden in vehicle runtime");
static_assert(mcp2518fdCrc16BytePure(0xFFFFu, 0xFFu) == 0xFF00u,
              "CRC-16/CMS single-byte vector check");
static_assert(mcp2518fdRxFifoUaValidPure(0x000u) &&
                  mcp2518fdRxFifoUaValidPure(0x1F0u) &&
                  !mcp2518fdRxFifoUaValidPure(0x200u) &&
                  !mcp2518fdRxFifoUaValidPure(0x004u),
              "FIFO1 RX UA bounds and 16B alignment check");
static_assert(mcp2518fdTxFifoUaValidPure(0x200u) &&
                  mcp2518fdTxFifoUaValidPure(0x270u) &&
                  !mcp2518fdTxFifoUaValidPure(0x1F0u) &&
                  !mcp2518fdTxFifoUaValidPure(0x280u) &&
                  !mcp2518fdTxFifoUaValidPure(0x208u),
              "FIFO2 TX UA bounds and 16B alignment check");
