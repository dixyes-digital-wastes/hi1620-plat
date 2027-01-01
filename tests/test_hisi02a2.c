// SPDX-License-Identifier: AGPL-3.0-or-later
//
// test_hisi02a2.c — Pure-C unit tests for Synopsys DesignWare APB I2C logic (HISI02A2).

#include "test_framework.h"
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winioctl.h>
#endif
#include "plat_i2c_ioctl.h"
#include "../hisi02a2/hisi02a2_logic.h"

static void TestRegisterOffsetsAndConstants(void) {
    ASSERT_EQ(DW_I2C_REG_CON, 0x00u);
    ASSERT_EQ(DW_I2C_REG_TAR, 0x04u);
    ASSERT_EQ(DW_I2C_REG_DATA_CMD, 0x10u);
    ASSERT_EQ(DW_I2C_REG_SS_SCL_HCNT, 0x14u);
    ASSERT_EQ(DW_I2C_REG_SS_SCL_LCNT, 0x18u);
    ASSERT_EQ(DW_I2C_REG_FS_SCL_HCNT, 0x1Cu);
    ASSERT_EQ(DW_I2C_REG_FS_SCL_LCNT, 0x20u);
    ASSERT_EQ(DW_I2C_REG_INTR_STAT, 0x2Cu);
    ASSERT_EQ(DW_I2C_REG_INTR_MASK, 0x30u);
    ASSERT_EQ(DW_I2C_REG_RAW_INTR_STAT, 0x34u);
    ASSERT_EQ(DW_I2C_REG_RX_TL, 0x38u);
    ASSERT_EQ(DW_I2C_REG_TX_TL, 0x3Cu);
    ASSERT_EQ(DW_I2C_REG_CLR_INTR, 0x40u);
    ASSERT_EQ(DW_I2C_REG_CLR_TX_ABRT, 0x54u);
    ASSERT_EQ(DW_I2C_REG_CLR_STOP_DET, 0x60u);
    ASSERT_EQ(DW_I2C_REG_ENABLE, 0x6Cu);
    ASSERT_EQ(DW_I2C_REG_STATUS, 0x70u);
    ASSERT_EQ(DW_I2C_REG_TXFLR, 0x74u);
    ASSERT_EQ(DW_I2C_REG_RXFLR, 0x78u);
    ASSERT_EQ(DW_I2C_REG_SDA_HOLD, 0x7Cu);
    ASSERT_EQ(DW_I2C_REG_TX_ABRT_SOURCE, 0x80u);
    ASSERT_EQ(DW_I2C_REG_ENABLE_STATUS, 0x9Cu);
    ASSERT_EQ(DW_I2C_REG_FS_SPKLEN, 0xA0u);
    ASSERT_EQ(DW_I2C_REG_COMP_PARAM_1, 0xF4u);
    ASSERT_EQ(DW_I2C_REG_COMP_VERSION, 0xF8u);
    ASSERT_EQ(DW_I2C_REG_COMP_TYPE, 0xFCu);
    ASSERT_EQ(DW_I2C_COMP_TYPE_EXPECTED, 0x44570140u);
}

static void TestTimingHi1620Standard100kHz(void) {
    HISI02A2_TIMING t;
    // Hi1620 S10/L11 DSDT preset: 250 MHz, 100 kHz, sda-fall=913, scl-fall=303, sda-hold=1000
    ASSERT_TRUE(Hisi02a2ComputeTiming(
        250000000u, 100000u, 913u, 303u, 1000u, 0u, &t));
    ASSERT_EQ(t.speedMode, DW_I2C_CON_SPEED_STD);
    // ceil(250e6 * (4000 + 913) / 1e9) - 8 - 0 = 1229 - 8 = 1221
    ASSERT_EQ(t.ssHcnt, 1221u);
    // ceil(250e6 * (4700 + 303) / 1e9) - 1 = 1251 - 1 = 1250
    ASSERT_EQ(t.ssLcnt, 1250u);
    // ceil(250e6 * 1000 / 1e9) = 250
    ASSERT_EQ(t.sdaHold, 250u);
    // Verify fallback FS registers are also valid
    ASSERT_TRUE(t.fsHcnt >= DW_I2C_SCL_HCNT_MIN);
    ASSERT_TRUE(t.fsLcnt >= DW_I2C_SCL_LCNT_MIN);

    // With non-zero spklen = 5
    ASSERT_TRUE(Hisi02a2ComputeTiming(
        0u, 100000u, 913u, 303u, 1000u, 5u, &t));
    ASSERT_EQ(t.ssHcnt, 1216u);
    ASSERT_EQ(t.ssLcnt, 1250u);
    ASSERT_EQ(t.sdaHold, 250u);
}

static void TestTimingHi1620Fast400kHz(void) {
    HISI02A2_TIMING t;
    // Hi1620 S10/L11 DSDT preset: 250 MHz, 400 kHz, sda-fall=500, scl-fall=100, sda-hold=250
    ASSERT_TRUE(Hisi02a2ComputeTiming(
        250000000u, 400000u, 500u, 100u, 250u, 0u, &t));
    ASSERT_EQ(t.speedMode, DW_I2C_CON_SPEED_FAST);
    // ceil(250e6 * (600 + 500) / 1e9) - 8 = 275 - 8 = 267
    ASSERT_EQ(t.fsHcnt, 267u);
    // ceil(250e6 * (1300 + 100) / 1e9) - 1 = 350 - 1 = 349
    ASSERT_EQ(t.fsLcnt, 349u);
    // ceil(250e6 * 250 / 1e9) = ceil(62.5) = 63
    ASSERT_EQ(t.sdaHold, 63u);

    // With spklen = 5
    ASSERT_TRUE(Hisi02a2ComputeTiming(
        250000000u, 400000u, 500u, 100u, 250u, 5u, &t));
    ASSERT_EQ(t.fsHcnt, 262u);
    ASSERT_EQ(t.fsLcnt, 349u);
    ASSERT_EQ(t.sdaHold, 63u);
}

static void TestTimingFastPlus1MHz(void) {
    HISI02A2_TIMING t;
    uint32_t sdaFall = 0u, sclFall = 0u, sdaHold = 0u;
    Hisi02a2GetDefaultFallHoldNs(1000000u, &sdaFall, &sclFall, &sdaHold);
    ASSERT_EQ(sdaFall, 120u);
    ASSERT_EQ(sclFall, 120u);
    ASSERT_EQ(sdaHold, 100u);

    ASSERT_TRUE(Hisi02a2ComputeTiming(
        250000000u, 1000000u, sdaFall, sclFall, sdaHold, 0u, &t));
    ASSERT_EQ(t.speedMode, DW_I2C_CON_SPEED_FAST);
    // ceil(250e6 * (260 + 120) / 1e9) - 8 = 95 - 8 = 87
    ASSERT_EQ(t.fsHcnt, 87u);
    // ceil(250e6 * (500 + 120) / 1e9) - 1 = 155 - 1 = 154
    ASSERT_EQ(t.fsLcnt, 154u);
    // ceil(250e6 * 100 / 1e9) = 25
    ASSERT_EQ(t.sdaHold, 25u);
}

static void TestTimingClampingAndValidation(void) {
    HISI02A2_TIMING t;

    // Invalid parameters rejected
    ASSERT_FALSE(Hisi02a2ComputeTiming(250000000u, 100000u, 0u, 0u, 0u, 0u, NULL));
    ASSERT_FALSE(Hisi02a2ComputeTiming(250000000u, 0u, 0u, 0u, 0u, 0u, &t));
    ASSERT_FALSE(Hisi02a2ComputeTiming(250000000u, 1000001u, 0u, 0u, 0u, 0u, &t));
    ASSERT_FALSE(Hisi02a2ComputeTiming(500000u, 100000u, 0u, 0u, 0u, 0u, &t));

    // Low clock + huge spklen clamps HCNT/LCNT to HW minimums (no unsigned underflow)
    ASSERT_TRUE(Hisi02a2ComputeTiming(1000000u, 1000000u, 0u, 0u, 0u, 255u, &t));
    ASSERT_EQ(t.fsHcnt, DW_I2C_SCL_HCNT_MIN);
    ASSERT_EQ(t.fsLcnt, DW_I2C_SCL_LCNT_MIN);
    ASSERT_EQ(t.sdaHold, 0u);

    // Huge sdaHoldNs clamps safely to activeLcnt - 2
    ASSERT_TRUE(Hisi02a2ComputeTiming(250000000u, 400000u, 500u, 100u, 500000u, 0u, &t));
    ASSERT_EQ(t.sdaHold, t.fsLcnt - 2u);

    // Huge fall time clamps HCNT/LCNT to 0xFFFF
    ASSERT_TRUE(Hisi02a2ComputeTiming(250000000u, 100000u, 5000000u, 5000000u, 1000u, 0u, &t));
    ASSERT_EQ(t.ssHcnt, DW_I2C_SCL_CNT_MAX);
    ASSERT_EQ(t.ssLcnt, DW_I2C_SCL_CNT_MAX);
}

static void TestDefaultPresets(void) {
    uint32_t sdaFall = 0u, sclFall = 0u, sdaHold = 0u;
    Hisi02a2GetDefaultFallHoldNs(100000u, &sdaFall, &sclFall, &sdaHold);
    ASSERT_EQ(sdaFall, 913u);
    ASSERT_EQ(sclFall, 303u);
    ASSERT_EQ(sdaHold, 1000u);

    Hisi02a2GetDefaultFallHoldNs(400000u, &sdaFall, &sclFall, &sdaHold);
    ASSERT_EQ(sdaFall, 500u);
    ASSERT_EQ(sclFall, 100u);
    ASSERT_EQ(sdaHold, 250u);

    // Speed tier classification covers Standard (<=100k), Fast (100k..400k), Fast-Mode Plus (>400k)
    ASSERT_EQ(Hisi02a2SpeedTier(100000u), 0u);
    ASSERT_EQ(Hisi02a2SpeedTier(100001u), 1u);
    ASSERT_EQ(Hisi02a2SpeedTier(400000u), 1u);
    ASSERT_EQ(Hisi02a2SpeedTier(400001u), 2u);
    ASSERT_EQ(Hisi02a2SpeedTier(1000000u), 2u);
}

static void TestAddressValidationAndConTarBuilders(void) {
    // 7-bit boundaries
    ASSERT_FALSE(Hisi02a2IsValidAddress(0x00u, false));
    ASSERT_TRUE(Hisi02a2IsValidAddress(0x01u, false));
    ASSERT_TRUE(Hisi02a2IsValidAddress(0x32u, false)); // RX8900
    ASSERT_TRUE(Hisi02a2IsValidAddress(0x4Du, false)); // SC16IS750
    ASSERT_TRUE(Hisi02a2IsValidAddress(0x7Fu, false));
    ASSERT_FALSE(Hisi02a2IsValidAddress(0x80u, false));
    ASSERT_FALSE(Hisi02a2IsValidAddress(0x3FFu, false));

    // 10-bit boundaries
    ASSERT_TRUE(Hisi02a2IsValidAddress(0x000u, true));
    ASSERT_TRUE(Hisi02a2IsValidAddress(0x123u, true));
    ASSERT_TRUE(Hisi02a2IsValidAddress(0x3FFu, true));
    ASSERT_FALSE(Hisi02a2IsValidAddress(0x400u, true));

    // IC_CON 7-bit Standard
    uint32_t conStd7 = Hisi02a2BuildCon(DW_I2C_CON_SPEED_STD, false);
    ASSERT_EQ(conStd7, DW_I2C_CON_MASTER_MODE | DW_I2C_CON_SLAVE_DISABLE |
                       DW_I2C_CON_RESTART_EN | DW_I2C_CON_SPEED_STD);
    ASSERT_EQ(conStd7 & DW_I2C_CON_10BITADDR_MASTER, 0u);

    // IC_CON 10-bit Fast
    uint32_t conFast10 = Hisi02a2BuildCon(DW_I2C_CON_SPEED_FAST, true);
    ASSERT_EQ(conFast10, DW_I2C_CON_MASTER_MODE | DW_I2C_CON_SLAVE_DISABLE |
                         DW_I2C_CON_RESTART_EN | DW_I2C_CON_SPEED_FAST |
                         DW_I2C_CON_10BITADDR_MASTER);

    // Invalid speed falls back to STD
    uint32_t conBadSpeed = Hisi02a2BuildCon(0u, false);
    ASSERT_EQ(conBadSpeed & DW_I2C_CON_SPEED_MASK, DW_I2C_CON_SPEED_STD);

    // IC_TAR 7-bit vs 10-bit
    ASSERT_EQ(Hisi02a2BuildTar(0x32u, false), 0x32u);
    ASSERT_EQ(Hisi02a2BuildTar(0x2ABu, true), 0x2ABu | DW_I2C_TAR_10BITADDR_MASTER);
}

static void TestDataCmdSingleTransfers(void) {
    // Single 1-byte write (unlocked): STOP set, no RESTART, CMD=0
    uint32_t w1 = Hisi02a2BuildDataCmd(
        0x5Au, HISI02A2_DIR_WRITE, HISI02A2_DIR_NONE,
        true, true, true, false, false);
    ASSERT_EQ(w1, 0x5Au | DW_I2C_DATA_CMD_STOP);

    // Single 3-byte read (unlocked)
    uint32_t r0 = Hisi02a2BuildDataCmd(
        0u, HISI02A2_DIR_READ, HISI02A2_DIR_NONE,
        true, false, true, false, false);
    uint32_t r1 = Hisi02a2BuildDataCmd(
        0u, HISI02A2_DIR_READ, HISI02A2_DIR_NONE,
        false, false, true, false, false);
    uint32_t r2 = Hisi02a2BuildDataCmd(
        0u, HISI02A2_DIR_READ, HISI02A2_DIR_NONE,
        false, true, true, false, false);
    ASSERT_EQ(r0, DW_I2C_DATA_CMD_READ);
    ASSERT_EQ(r1, DW_I2C_DATA_CMD_READ);
    ASSERT_EQ(r2, DW_I2C_DATA_CMD_READ | DW_I2C_DATA_CMD_STOP);
}

static void TestDataCmdRx8900WriteThenReadSequence(void) {
    // RX8900 sequence: Transfer 0 = Write 1B reg (0x00), Transfer 1 = Read 7B
    uint32_t t0b0 = Hisi02a2BuildDataCmd(
        0x00u, HISI02A2_DIR_WRITE, HISI02A2_DIR_NONE,
        true, true, false, false, false);
    ASSERT_EQ(t0b0, 0x00u); // No RESTART, no STOP

    // Transfer 1 byte 0: direction changed W -> R => MUST set RESTART
    uint32_t t1b0 = Hisi02a2BuildDataCmd(
        0u, HISI02A2_DIR_READ, HISI02A2_DIR_WRITE,
        true, false, true, false, false);
    ASSERT_EQ(t1b0, DW_I2C_DATA_CMD_READ | DW_I2C_DATA_CMD_RESTART);

    // Transfer 1 middle byte
    uint32_t t1b3 = Hisi02a2BuildDataCmd(
        0u, HISI02A2_DIR_READ, HISI02A2_DIR_WRITE,
        false, false, true, false, false);
    ASSERT_EQ(t1b3, DW_I2C_DATA_CMD_READ);

    // Transfer 1 final byte (byte 6): STOP set
    uint32_t t1b6 = Hisi02a2BuildDataCmd(
        0u, HISI02A2_DIR_READ, HISI02A2_DIR_WRITE,
        false, true, true, false, false);
    ASSERT_EQ(t1b6, DW_I2C_DATA_CMD_READ | DW_I2C_DATA_CMD_STOP);
}

static void TestDataCmdSc16Is750WriteWriteAndLockedSequence(void) {
    // SC16IS750: Transfer 0 = Write 1B subaddr, Transfer 1 = Write 2B payload (same direction)
    uint32_t subaddr = Hisi02a2BuildDataCmd(
        0x18u, HISI02A2_DIR_WRITE, HISI02A2_DIR_NONE,
        true, true, false, false, false);
    ASSERT_EQ(subaddr, 0x18u);

    // Same direction W -> W without forceRestart => NO RESTART (continuous payload stream)
    uint32_t data0 = Hisi02a2BuildDataCmd(
        0xA5u, HISI02A2_DIR_WRITE, HISI02A2_DIR_WRITE,
        true, false, true, false, false);
    ASSERT_EQ(data0, 0xA5u);

    uint32_t data1 = Hisi02a2BuildDataCmd(
        0x3Cu, HISI02A2_DIR_WRITE, HISI02A2_DIR_WRITE,
        false, true, true, false, false);
    ASSERT_EQ(data1, 0x3Cu | DW_I2C_DATA_CMD_STOP);

    // Same direction W -> W WITH forceRestart => RESTART set
    uint32_t forced = Hisi02a2BuildDataCmd(
        0xA5u, HISI02A2_DIR_WRITE, HISI02A2_DIR_WRITE,
        true, false, true, false, true);
    ASSERT_EQ(forced, 0xA5u | DW_I2C_DATA_CMD_RESTART);

    // Locked controller suppresses STOP even on final byte of final transfer
    uint32_t lockedEnd = Hisi02a2BuildDataCmd(
        0x77u, HISI02A2_DIR_WRITE, HISI02A2_DIR_NONE,
        true, true, true, true, false);
    ASSERT_EQ(lockedEnd, 0x77u);
    ASSERT_EQ(lockedEnd & DW_I2C_DATA_CMD_STOP, 0u);

    // Locked continuation with Read after Write emits RESTART and still suppresses STOP
    uint32_t lockedRead1 = Hisi02a2BuildDataCmd(
        0u, HISI02A2_DIR_READ, HISI02A2_DIR_WRITE,
        true, true, true, true, false);
    ASSERT_EQ(lockedRead1, DW_I2C_DATA_CMD_READ | DW_I2C_DATA_CMD_RESTART);
    ASSERT_EQ(lockedRead1 & DW_I2C_DATA_CMD_STOP, 0u);
}

static void TestAbortClassifier(void) {
    ASSERT_EQ(Hisi02a2ClassifyAbort(0u), HISI02A2_ERR_NONE);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_7B_ADDR_NOACK), HISI02A2_ERR_ADDR_7BIT_NACK);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_10ADDR1_NOACK), HISI02A2_ERR_ADDR_10BIT_NACK);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_10ADDR2_NOACK), HISI02A2_ERR_ADDR_10BIT_NACK);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_TXDATA_NOACK), HISI02A2_ERR_TXDATA_NACK);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_GCALL_NOACK), HISI02A2_ERR_GCALL_NACK);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_ARB_LOST), HISI02A2_ERR_ARB_LOST);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_MASTER_DIS), HISI02A2_ERR_MASTER_DISABLED);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_10B_RD_NORSTRT), HISI02A2_ERR_NO_RESTART);
    ASSERT_EQ(Hisi02a2ClassifyAbort(DW_I2C_ABRT_USER_ABRT), HISI02A2_ERR_USER_ABORT);
    ASSERT_EQ(Hisi02a2ClassifyAbort(1u << 15), HISI02A2_ERR_UNKNOWN);

    // Arbitration lost takes precedence over secondary NACK bits
    ASSERT_EQ(
        Hisi02a2ClassifyAbort(DW_I2C_ABRT_ARB_LOST | DW_I2C_ABRT_7B_ADDR_NOACK),
        HISI02A2_ERR_ARB_LOST);

    // TX_FLUSH_CNT extraction from bits [31:23]
    ASSERT_EQ(Hisi02a2ExtractTxFlushCnt(DW_I2C_ABRT_TXDATA_NOACK), 0u);
    ASSERT_EQ(Hisi02a2ExtractTxFlushCnt(DW_I2C_ABRT_TXDATA_NOACK | (7u << 23)), 7u);
    ASSERT_EQ(Hisi02a2ExtractTxFlushCnt(0xFFFFFFFFu), 0x1FFu);
}

static void TestFifoDepthAndBudgets(void) {
    // IC_COMP_PARAM_1 == 0 -> safe fallback depth
    HISI02A2_FIFO_DEPTH d0 = Hisi02a2DecodeFifoDepth(0u);
    ASSERT_EQ(d0.rxDepth, DW_I2C_FALLBACK_FIFO_DEPTH);
    ASSERT_EQ(d0.txDepth, DW_I2C_FALLBACK_FIFO_DEPTH);

    // RX=16 (encoded 15), TX=32 (encoded 31)
    uint32_t param = (15u << 8) | (31u << 16);
    HISI02A2_FIFO_DEPTH d1 = Hisi02a2DecodeFifoDepth(param);
    ASSERT_EQ(d1.rxDepth, 16u);
    ASSERT_EQ(d1.txDepth, 32u);

    // Max encoded 255 -> 256
    HISI02A2_FIFO_DEPTH dMax = Hisi02a2DecodeFifoDepth((255u << 8) | (255u << 16));
    ASSERT_EQ(dMax.rxDepth, 256u);
    ASSERT_EQ(dMax.txDepth, 256u);

    // Thresholds
    ASSERT_EQ(Hisi02a2ComputeTxThreshold(16u), 8u);
    ASSERT_EQ(Hisi02a2ComputeTxThreshold(1u), 0u);
    ASSERT_EQ(Hisi02a2ComputeRxThreshold(1u, 16u), 0u);
    ASSERT_EQ(Hisi02a2ComputeRxThreshold(7u, 16u), 6u);
    ASSERT_EQ(Hisi02a2ComputeRxThreshold(32u, 16u), 7u);

    // TX budget for write ignores RX FIFO
    ASSERT_EQ(Hisi02a2ComputeTxBudget(16u, 8u, 4u, 8u, 0u, false), 12u);
    ASSERT_EQ(Hisi02a2ComputeTxBudget(16u, 8u, 16u, 0u, 0u, false), 0u);

    // TX budget for read prevents RX FIFO overflow without double-counting arrived RX bytes
    ASSERT_EQ(Hisi02a2ComputeTxBudget(32u, 16u, 0u, 2u, 10u, true), 6u);
    ASSERT_EQ(Hisi02a2ComputeTxBudget(32u, 16u, 0u, 6u, 10u, true), 6u);
    ASSERT_EQ(Hisi02a2ComputeTxBudget(32u, 16u, 0u, 12u, 4u, true), 4u);
    ASSERT_EQ(Hisi02a2ComputeTxBudget(32u, 16u, 0u, 6u, 16u, true), 0u);
    ASSERT_EQ(Hisi02a2ComputeTxBudget(32u, 16u, 0u, 16u, 4u, true), 0u);
    ASSERT_EQ(Hisi02a2ComputeTxBudget(8u, 16u, 5u, 0u, 0u, true), 3u);
}

static void TestParseAcpiI2cDescriptor(void) {
    // Valid 7-bit RX8900 @ 0x32, 100 kHz
    const uint8_t rx8900Desc[18] = {
        0x8Eu,             // Tag = SERIAL_BUS_DESCRIPTOR
        0x0Fu, 0x00u,      // Length
        0x01u,             // RevisionId
        0x00u,             // ResourceSourceIndex
        0x01u,             // SerialBusType = I2C
        0x00u,             // GeneralFlags
        0x00u, 0x00u,      // TypeSpecificFlags (7-bit)
        0x01u,             // TypeSpecificRevisionId
        0x06u, 0x00u,      // TypeDataLength = 6
        0xA0u, 0x86u, 0x01u, 0x00u, // ConnectionSpeed = 100000 Hz
        0x32u, 0x00u       // SlaveAddress = 0x32
    };
    HISI02A2_TARGET_CONFIG cfg;
    ASSERT_TRUE(Hisi02a2ParseConnectionDescriptor(rx8900Desc, sizeof(rx8900Desc), &cfg));
    ASSERT_EQ(cfg.connectionSpeedHz, 100000u);
    ASSERT_EQ(cfg.slaveAddress, 0x32u);
    ASSERT_FALSE(cfg.is10BitAddress);

    // Valid 10-bit @ 0x2AB, 400 kHz
    uint8_t desc10Bit[18];
    memcpy(desc10Bit, rx8900Desc, sizeof(desc10Bit));
    desc10Bit[7] = 0x01u; // 10-bit addressing
    desc10Bit[12] = 0x80u; desc10Bit[13] = 0x1Au; desc10Bit[14] = 0x06u; desc10Bit[15] = 0x00u; // 400000 Hz
    desc10Bit[16] = 0xABu; desc10Bit[17] = 0x02u; // 0x2AB
    ASSERT_TRUE(Hisi02a2ParseConnectionDescriptor(desc10Bit, sizeof(desc10Bit), &cfg));
    ASSERT_EQ(cfg.connectionSpeedHz, 400000u);
    ASSERT_EQ(cfg.slaveAddress, 0x2ABu);
    ASSERT_TRUE(cfg.is10BitAddress);

    // Invalid: truncated buffer
    ASSERT_FALSE(Hisi02a2ParseConnectionDescriptor(rx8900Desc, 17u, &cfg));
    ASSERT_FALSE(Hisi02a2ParseConnectionDescriptor(NULL, 18u, &cfg));

    // Invalid: wrong bus type (SPI = 2)
    uint8_t badType[18];
    memcpy(badType, rx8900Desc, sizeof(badType));
    badType[5] = 0x02u;
    ASSERT_FALSE(Hisi02a2ParseConnectionDescriptor(badType, sizeof(badType), &cfg));

    // Invalid: 7-bit address > 0x7F
    uint8_t badAddr[18];
    memcpy(badAddr, rx8900Desc, sizeof(badAddr));
    badAddr[16] = 0x80u;
    ASSERT_FALSE(Hisi02a2ParseConnectionDescriptor(badAddr, sizeof(badAddr), &cfg));

    // Invalid: zero speed
    uint8_t badSpeed[18];
    memcpy(badSpeed, rx8900Desc, sizeof(badSpeed));
    badSpeed[12] = 0u; badSpeed[13] = 0u; badSpeed[14] = 0u; badSpeed[15] = 0u;
    ASSERT_FALSE(Hisi02a2ParseConnectionDescriptor(badSpeed, sizeof(badSpeed), &cfg));
}

static void TestDiagNormalizeScanRange(void) {
    PLAT_I2C_SCAN_REQ req;
    uint16_t start = 0u, end = 0u;
    uint32_t speed = 0u;

    // Default range (0, 0) -> 0x03..0x77, default speed falls back to controller default
    memset(&req, 0, sizeof(req));
    req.AbiVersion = PLAT_I2C_ABI_VERSION;
    req.Size = (uint32_t)sizeof(req);
    req.ProbeMode = PLAT_I2C_PROBE_READ_1B;
    ASSERT_TRUE(Hisi02a2NormalizeScanRange(&req, 400000u, &start, &end, &speed));
    ASSERT_EQ(start, 0x03u);
    ASSERT_EQ(end, 0x77u);
    ASSERT_EQ(speed, 400000u);

    // If both req.SpeedHz and defaultSpeedHz are 0, fall back to 100 kHz
    ASSERT_TRUE(Hisi02a2NormalizeScanRange(&req, 0u, &start, &end, &speed));
    ASSERT_EQ(speed, HISI02A2_SPEED_STANDARD_HZ);

    // Explicit full 7-bit range 0x00..0x7F and custom speed
    req.StartAddr = 0x00u;
    req.EndAddr = 0x7Fu;
    req.SpeedHz = 100000u;
    ASSERT_TRUE(Hisi02a2NormalizeScanRange(&req, 400000u, &start, &end, &speed));
    ASSERT_EQ(start, 0x00u);
    ASSERT_EQ(end, 0x7Fu);
    ASSERT_EQ(speed, 100000u);

    // Single-address probe (start == end)
    req.StartAddr = 0x32u;
    req.EndAddr = 0x32u;
    ASSERT_TRUE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));
    ASSERT_EQ(start, 0x32u);
    ASSERT_EQ(end, 0x32u);

    // Reject start > end
    req.StartAddr = 0x50u;
    req.EndAddr = 0x40u;
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));

    // Reject end > 0x7F
    req.StartAddr = 0x03u;
    req.EndAddr = 0x80u;
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));

    // Reject unsupported probe mode (WRITE_0B and unknown)
    req.StartAddr = 0x03u;
    req.EndAddr = 0x77u;
    req.ProbeMode = PLAT_I2C_PROBE_WRITE_0B;
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));
    req.ProbeMode = 99u;
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));

    // Reject invalid speed (> 1 MHz)
    req.ProbeMode = PLAT_I2C_PROBE_READ_1B;
    req.SpeedHz = HISI02A2_SPEED_FAST_PLUS_HZ + 1u;
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));

    // Reject bad ABI / size / unknown flags / NULL pointers
    req.SpeedHz = 100000u;
    req.Flags = 1u;
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));
    req.Flags = 0u;
    req.AbiVersion = 99u;
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));
    req.AbiVersion = PLAT_I2C_ABI_VERSION;
    req.Size = 4u;
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, &speed));
    req.Size = (uint32_t)sizeof(req);
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(NULL, 100000u, &start, &end, &speed));
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, NULL, &end, &speed));
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, NULL, &speed));
    ASSERT_FALSE(Hisi02a2NormalizeScanRange(&req, 100000u, &start, &end, NULL));
}

static void TestDiagClassifyProbeOutcome(void) {
    // ACK with sample byte received and STOP detected -> PRESENT
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(true, DW_I2C_INTR_STOP_DET, 0u, false),
        PLAT_I2C_ADDR_PRESENT);

    // Normal 7-bit address NACK (with or without TX_FLUSH_CNT bits) -> NONE
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, DW_I2C_INTR_TX_ABRT | DW_I2C_INTR_STOP_DET,
            DW_I2C_ABRT_7B_ADDR_NOACK, false),
        PLAT_I2C_ADDR_NONE);
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, DW_I2C_INTR_TX_ABRT,
            DW_I2C_ABRT_7B_ADDR_NOACK | (1u << DW_I2C_ABRT_TX_FLUSH_CNT_SHIFT), false),
        PLAT_I2C_ADDR_NONE);

    // Arbitration lost -> BUS_ERROR (even if 7B_ADDR_NOACK also set)
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, DW_I2C_INTR_TX_ABRT,
            DW_I2C_ABRT_ARB_LOST, false),
        PLAT_I2C_ADDR_BUS_ERROR);
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, DW_I2C_INTR_TX_ABRT,
            DW_I2C_ABRT_ARB_LOST | DW_I2C_ABRT_7B_ADDR_NOACK, false),
        PLAT_I2C_ADDR_BUS_ERROR);

    // Other abort without 7B_ADDR_NOACK (e.g., TXDATA_NOACK, MASTER_DIS, 0) -> BUS_ERROR
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, DW_I2C_INTR_TX_ABRT,
            DW_I2C_ABRT_TXDATA_NOACK, false),
        PLAT_I2C_ADDR_BUS_ERROR);
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, DW_I2C_INTR_TX_ABRT, 0u, false),
        PLAT_I2C_ADDR_BUS_ERROR);

    // Timeout always -> BUS_ERROR (even if hasRxData or 7B_ADDR_NOACK passed)
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, 0u, 0u, true),
        PLAT_I2C_ADDR_BUS_ERROR);
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(true, DW_I2C_INTR_STOP_DET, 0u, true),
        PLAT_I2C_ADDR_BUS_ERROR);
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, DW_I2C_INTR_TX_ABRT,
            DW_I2C_ABRT_7B_ADDR_NOACK, true),
        PLAT_I2C_ADDR_BUS_ERROR);

    // No TX_ABRT and no RX data -> BUS_ERROR
    ASSERT_EQ(
        Hisi02a2ClassifyProbeOutcome(false, DW_I2C_INTR_STOP_DET, 0u, false),
        PLAT_I2C_ADDR_BUS_ERROR);
}

static void TestDiagValidateXfer(void) {
    PLAT_I2C_XFER xfer;
    uint32_t speed = 0u;

    // Valid write-only 7-bit transfer
    memset(&xfer, 0, sizeof(xfer));
    xfer.AbiVersion = PLAT_I2C_ABI_VERSION;
    xfer.Size = (uint32_t)sizeof(xfer);
    xfer.Address = 0x32u;
    xfer.TxBytes = 2u;
    xfer.RxBytes = 0u;
    ASSERT_TRUE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));
    ASSERT_EQ(speed, 100000u);

    // Valid read-only 7-bit transfer with explicit speed
    xfer.TxBytes = 0u;
    xfer.RxBytes = 7u;
    xfer.SpeedHz = 400000u;
    ASSERT_TRUE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));
    ASSERT_EQ(speed, 400000u);

    // Valid combined write+read at max payload sizes
    xfer.TxBytes = PLAT_I2C_MAX_XFER_BYTES;
    xfer.RxBytes = PLAT_I2C_MAX_XFER_BYTES;
    xfer.SpeedHz = 0u;
    ASSERT_TRUE(Hisi02a2ValidateDiagXfer(&xfer, 0u, &speed));
    ASSERT_EQ(speed, HISI02A2_SPEED_STANDARD_HZ);

    // Valid 10-bit address boundary
    xfer.Address = 0x3FFu;
    xfer.Flags = PLAT_I2C_XFER_FLAG_10BIT;
    xfer.TxBytes = 1u;
    xfer.RxBytes = 1u;
    ASSERT_TRUE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));

    // Reject TxBytes == 0 && RxBytes == 0
    xfer.TxBytes = 0u;
    xfer.RxBytes = 0u;
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));

    // Reject TxBytes > MAX or RxBytes > MAX
    xfer.TxBytes = PLAT_I2C_MAX_XFER_BYTES + 1u;
    xfer.RxBytes = 0u;
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));
    xfer.TxBytes = 0u;
    xfer.RxBytes = PLAT_I2C_MAX_XFER_BYTES + 1u;
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));

    // Reject 7-bit address > 0x7F
    xfer.Flags = 0u;
    xfer.TxBytes = 1u;
    xfer.RxBytes = 0u;
    xfer.Address = 0x80u;
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));

    // Reject 10-bit address > 0x3FF
    xfer.Flags = PLAT_I2C_XFER_FLAG_10BIT;
    xfer.Address = 0x400u;
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));

    // Reject unknown flags, bad speed, bad ABI/size, NULL args
    xfer.Address = 0x32u;
    xfer.Flags = (uint16_t)(1u << 1);
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));
    xfer.Flags = 0u;
    xfer.SpeedHz = HISI02A2_SPEED_FAST_PLUS_HZ + 1u;
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));
    xfer.SpeedHz = 100000u;
    xfer.AbiVersion = 2u;
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));
    xfer.AbiVersion = PLAT_I2C_ABI_VERSION;
    xfer.Size = 16u;
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, &speed));
    xfer.Size = (uint32_t)sizeof(xfer);
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(NULL, 100000u, &speed));
    ASSERT_FALSE(Hisi02a2ValidateDiagXfer(&xfer, 100000u, NULL));
}

static void TestDiagBitmapAndUidHelpers(void) {
    uint8_t bm[16];
    memset(bm, 0, sizeof(bm));
    Hisi02a2SetPresentBit(bm, 0x00u);
    Hisi02a2SetPresentBit(bm, 0x32u);
    Hisi02a2SetPresentBit(bm, 0x7Fu);
    Hisi02a2SetPresentBit(bm, 0x80u); // out of range, ignored
    Hisi02a2SetPresentBit(NULL, 0x32u);
    ASSERT_EQ(bm[0], 0x01u);
    ASSERT_EQ(bm[0x32u >> 3], (uint8_t)(1u << (0x32u & 7u)));
    ASSERT_EQ(bm[15], 0x80u);

    uint32_t uid = 0xFFFFFFFFu;
    const uint8_t s0[] = "0";
    const uint8_t s4[] = "4";
    const uint8_t s123[] = "123";
    const uint8_t sBad[] = "1a";
    const uint8_t sEmpty[] = "";
    const uint8_t sOverflow[] = "4294967296";
    ASSERT_TRUE(Hisi02a2ParseDecimalUid(s0, sizeof(s0), &uid));
    ASSERT_EQ(uid, 0u);
    ASSERT_TRUE(Hisi02a2ParseDecimalUid(s4, sizeof(s4), &uid));
    ASSERT_EQ(uid, 4u);
    ASSERT_TRUE(Hisi02a2ParseDecimalUid(s123, 3u, &uid));
    ASSERT_EQ(uid, 123u);
    ASSERT_FALSE(Hisi02a2ParseDecimalUid(sBad, sizeof(sBad), &uid));
    ASSERT_FALSE(Hisi02a2ParseDecimalUid(sEmpty, sizeof(sEmpty), &uid));
    ASSERT_FALSE(Hisi02a2ParseDecimalUid(sOverflow, sizeof(sOverflow), &uid));
    ASSERT_FALSE(Hisi02a2ParseDecimalUid(NULL, 1u, &uid));
    ASSERT_FALSE(Hisi02a2ParseDecimalUid(s0, 0u, &uid));
    ASSERT_FALSE(Hisi02a2ParseDecimalUid(s0, sizeof(s0), NULL));
}

int main(void) {
    RUN_TEST(TestRegisterOffsetsAndConstants);
    RUN_TEST(TestTimingHi1620Standard100kHz);
    RUN_TEST(TestTimingHi1620Fast400kHz);
    RUN_TEST(TestTimingFastPlus1MHz);
    RUN_TEST(TestTimingClampingAndValidation);
    RUN_TEST(TestDefaultPresets);
    RUN_TEST(TestAddressValidationAndConTarBuilders);
    RUN_TEST(TestDataCmdSingleTransfers);
    RUN_TEST(TestDataCmdRx8900WriteThenReadSequence);
    RUN_TEST(TestDataCmdSc16Is750WriteWriteAndLockedSequence);
    RUN_TEST(TestAbortClassifier);
    RUN_TEST(TestFifoDepthAndBudgets);
    RUN_TEST(TestParseAcpiI2cDescriptor);
    RUN_TEST(TestDiagNormalizeScanRange);
    RUN_TEST(TestDiagClassifyProbeOutcome);
    RUN_TEST(TestDiagValidateXfer);
    RUN_TEST(TestDiagBitmapAndUidHelpers);
    TEST_SUMMARY();
    return gTestsFailed ? 1 : 0;
}
