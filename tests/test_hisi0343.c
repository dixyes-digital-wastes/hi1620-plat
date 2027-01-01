// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Unit tests for hisi0343_logic.h (HiSilicon SFC v3xx SPI NOR, Phase 1 Read-Only)

#include "test_framework.h"
#include "../hisi0343/hisi0343_logic.h"
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winioctl.h>
#endif
#include "plat_sfc_ioctl.h"

static void TestOpcodeAllowlistPermitted(void) {
    ASSERT_TRUE(Hisi0343IsReadOnlyOpcodeAllowed(0x9Fu)); // RDID
    ASSERT_TRUE(Hisi0343IsReadOnlyOpcodeAllowed(0x5Au)); // RDSFDP
    ASSERT_TRUE(Hisi0343IsReadOnlyOpcodeAllowed(0x03u)); // READ
    ASSERT_TRUE(Hisi0343IsReadOnlyOpcodeAllowed(0x0Bu)); // FAST_READ
    ASSERT_TRUE(Hisi0343IsReadOnlyOpcodeAllowed(0x13u)); // READ_4B
    ASSERT_TRUE(Hisi0343IsReadOnlyOpcodeAllowed(0x0Cu)); // FAST_READ_4B
    ASSERT_TRUE(Hisi0343IsReadOnlyOpcodeAllowed(0x05u)); // RDSR
}

static void TestOpcodeAllowlistRejectsWriteAndErase(void) {
    static const uint8_t kForbidden[] = {
        0x06u, // WREN
        0x02u, // PP (Page Program)
        0x20u, // SE (4K Sector Erase)
        0x52u, // BE_32K
        0xD8u, // BE_64K
        0xC7u, // CE (Chip Erase)
        0x60u, // CE2 (Chip Erase)
        0x01u, // WRSR (Write Status Reg)
        0xB7u, // EN4B (Enter 4-Byte Mode)
        0xE9u, // EX4B (Exit 4-Byte Mode)
        0x12u, // PP_4B
        0x21u, // SE_4B
        0xDCu, // BE_64K_4B
        0x04u, // WRDI
        0x00u,
        0xFFu
    };

    for (size_t i = 0u; i < sizeof(kForbidden) / sizeof(kForbidden[0]); i++) {
        ASSERT_FALSE(Hisi0343IsReadOnlyOpcodeAllowed(kForbidden[i]));
    }

    // Exhaustive check across all 256 opcodes: exactly 7 are allowed.
    uint32_t allowedCount = 0u;
    for (uint32_t op = 0u; op <= 0xFFu; op++) {
        if (Hisi0343IsReadOnlyOpcodeAllowed((uint8_t)op)) {
            allowedCount++;
        }
    }
    ASSERT_EQ(allowedCount, 7u);
}

static void TestVerifiedRegisterOffsetsAndConstants(void) {
    ASSERT_EQ(HISI0343_REG_GLB_CFG, 0x0100u);
    ASSERT_EQ(HISI0343_GLB_CFG_CS0_ADDR_MODE_4B, (1u << 2));
    ASSERT_EQ(HISI0343_REG_RAW_INT_STAT, 0x0120u);
    ASSERT_EQ(HISI0343_REG_INT_STAT, 0x0124u);
    ASSERT_EQ(HISI0343_REG_INT_MASK, 0x0128u);
    ASSERT_EQ(HISI0343_REG_INT_CLR, 0x012Cu);
    ASSERT_EQ(HISI0343_REG_VERSION, 0x01F8u);
    ASSERT_EQ(HISI0343_REG_CMD_CFG, 0x0300u);
    ASSERT_EQ(HISI0343_REG_CMD_INS, 0x0308u);
    ASSERT_EQ(HISI0343_REG_CMD_ADDR, 0x030Cu);
    ASSERT_EQ(HISI0343_REG_CMD_DATABUF0, 0x0400u);
    ASSERT_EQ(HISI0343_REG_CMD_DATABUF63, 0x04FCu);
    ASSERT_EQ(HISI0343_MIN_MMIO_LEN, 0x0500u);

    ASSERT_EQ(HISI0343_INT_MASK_DISABLE, 0x000u);
    ASSERT_EQ(HISI0343_INT_MASK_ALL, 0x1FFu);
    ASSERT_EQ(HISI0343_INT_BIT_CPLT, (1u << 0));
    ASSERT_EQ(HISI0343_INT_BIT_PP_ERR, (1u << 2));
    ASSERT_EQ(HISI0343_INT_BIT_IACCES, (1u << 5));
}

static void TestBuildCmdCfgValidCases(void) {
    uint32_t reg = 0u;

    // 1. RDID (0x9F), CS0, no addr, 6 bytes data, 0 dummy, 1-1-1 SPI
    // Bit layout: START(0) | DATA_EN(7) | RW(8) | DATA_CNT=(6-1)<<9
    Hisi0343CmdConfig rdidCfg = {
        .opcode = HISI0343_OP_RDID,
        .chipSelect = 0u,
        .addrEnable = false,
        .dataEnable = true,
        .dataLen = 6u,
        .dummyCnt = 0u,
        .memIfType = 0u
    };
    ASSERT_TRUE(Hisi0343BuildCmdCfg(&rdidCfg, &reg));
    ASSERT_EQ(reg, (1u << 0) | (1u << 7) | (1u << 8) | ((6u - 1u) << 9));
    ASSERT_EQ((reg & HISI0343_CMD_CFG_RW_READ), (1u << 8));

    // 2. READ_4B (0x13), CS1, addr enabled, max 256 bytes data, 0 dummy
    // Bit layout: START(0) | CS_SEL=1<<1 | ADDR_EN(3) | DATA_EN(7) | RW(8) | DATA_CNT=255<<9
    Hisi0343CmdConfig readMaxCfg = {
        .opcode = HISI0343_OP_READ_4B,
        .chipSelect = 1u,
        .addrEnable = true,
        .dataEnable = true,
        .dataLen = 256u,
        .dummyCnt = 0u,
        .memIfType = 0u
    };
    ASSERT_TRUE(Hisi0343BuildCmdCfg(&readMaxCfg, &reg));
    ASSERT_EQ(reg, (1u << 0) | (1u << 1) | (1u << 3) | (1u << 7) | (1u << 8) | (255u << 9));

    // 3. RDSFDP (0x5A), CS0, addr enabled, 16 bytes, 1 dummy byte (8 cycles), ifType 0
    // Bit layout: START(0) | ADDR_EN(3) | DUMMY_CNT=1<<4 | DATA_EN(7) | RW(8) | DATA_CNT=15<<9
    Hisi0343CmdConfig sfdpCfg = {
        .opcode = HISI0343_OP_RDSFDP,
        .chipSelect = 0u,
        .addrEnable = true,
        .dataEnable = true,
        .dataLen = 16u,
        .dummyCnt = 1u,
        .memIfType = 0u
    };
    ASSERT_TRUE(Hisi0343BuildCmdCfg(&sfdpCfg, &reg));
    ASSERT_EQ(reg, (1u << 0) | (1u << 3) | (1u << 4) | (1u << 7) | (1u << 8) | (15u << 9));

    // 4. Max dummyCnt=7 (3-bit dummy byte field) and memIfType=7, 1 byte data
    Hisi0343CmdConfig maxFieldsCfg = {
        .opcode = HISI0343_OP_FAST_READ_4B,
        .chipSelect = 0u,
        .addrEnable = true,
        .dataEnable = true,
        .dataLen = 1u,
        .dummyCnt = 7u,
        .memIfType = 7u
    };
    ASSERT_TRUE(Hisi0343BuildCmdCfg(&maxFieldsCfg, &reg));
    ASSERT_EQ(reg, (1u << 0) | (1u << 3) | (7u << 4) | (1u << 7) | (1u << 8) |
                   (0u << 9) | (7u << 17));

    // 5. Verify no field overlaps across every valid bitfield
    Hisi0343CmdConfig allSetCfg = {
        .opcode = HISI0343_OP_FAST_READ,
        .chipSelect = 1u,
        .addrEnable = true,
        .dataEnable = true,
        .dataLen = 256u,
        .dummyCnt = 7u,
        .memIfType = 7u
    };
    ASSERT_TRUE(Hisi0343BuildCmdCfg(&allSetCfg, &reg));
    ASSERT_EQ(reg, 0x000FFFFBu); // Bits [19:0] all set except bit 2 (CS_SEL MSB=0 for CS1)
}

static void TestBuildCmdCfgRejectsInvalid(void) {
    uint32_t reg = 0xDEADBEEFu;

    // NULL pointers
    ASSERT_FALSE(Hisi0343BuildCmdCfg(NULL, &reg));
    Hisi0343CmdConfig valid = {
        .opcode = HISI0343_OP_READ,
        .chipSelect = 0u,
        .addrEnable = true,
        .dataEnable = true,
        .dataLen = 4u,
        .dummyCnt = 0u,
        .memIfType = 0u
    };
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&valid, NULL));

    // Forbidden write opcode
    Hisi0343CmdConfig badOp = valid;
    badOp.opcode = 0x02u;
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&badOp, &reg));

    // Out-of-range CS
    Hisi0343CmdConfig badCs = valid;
    badCs.chipSelect = 2u;
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&badCs, &reg));

    // dataEnable with dataLen == 0 or dataLen == 257
    Hisi0343CmdConfig zeroLen = valid;
    zeroLen.dataLen = 0u;
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&zeroLen, &reg));

    Hisi0343CmdConfig overLen = valid;
    overLen.dataLen = 257u;
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&overLen, &reg));

    // !dataEnable with non-zero dataLen
    Hisi0343CmdConfig mismatchData = valid;
    mismatchData.dataEnable = false;
    mismatchData.dataLen = 1u;
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&mismatchData, &reg));

    // Out-of-range dummyCnt (> 7, 3-bit field) and memIfType (> 7)
    Hisi0343CmdConfig badDummy = valid;
    badDummy.dummyCnt = 8u;
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&badDummy, &reg));

    badDummy.dummyCnt = 15u;
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&badDummy, &reg));

    Hisi0343CmdConfig badIf = valid;
    badIf.memIfType = 8u;
    ASSERT_FALSE(Hisi0343BuildCmdCfg(&badIf, &reg));

    // Ensure failed calls never clobber outCmdCfg
    ASSERT_EQ(reg, 0xDEADBEEFu);
}

static void TestParseJedecDensityAndVendors(void) {
    uint32_t size = 0u;
    const char *vendor = NULL;

    // Winbond W25Q128 (16 MiB)
    const uint8_t w25q128[3] = { 0xEFu, 0x40u, 0x18u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(w25q128, 3u, &size, &vendor));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Winbond") == 0);

    // Macronix MX25L256 (32 MiB)
    const uint8_t mx25l256[3] = { 0xC2u, 0x20u, 0x19u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mx25l256, 3u, &size, &vendor));
    ASSERT_EQ(size, 32u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Macronix") == 0);

    // GigaDevice GD25Q80 (1 MiB)
    const uint8_t gd25q80[3] = { 0xC8u, 0x40u, 0x14u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(gd25q80, 3u, &size, &vendor));
    ASSERT_EQ(size, 1u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "GigaDevice") == 0);

    // Micron MT25QL512 (64 MiB via 0x20 density code)
    const uint8_t mt25ql512[3] = { 0x20u, 0xBAu, 0x20u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mt25ql512, 3u, &size, &vendor));
    ASSERT_EQ(size, 64u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Micron") == 0);

    // Infineon/Spansion S25FL512S (64 MiB via 0x1A density code)
    const uint8_t s25fl512[3] = { 0x01u, 0x02u, 0x1Au };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(s25fl512, 3u, &size, &vendor));
    ASSERT_EQ(size, 64u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Infineon/Spansion") == 0);

    // EON EN25Q64 (8 MiB)
    const uint8_t en25q64[3] = { 0x1Cu, 0x30u, 0x17u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(en25q64, 3u, &size, &vendor));
    ASSERT_EQ(size, 8u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "EON") == 0);

    // Unknown vendor with valid density
    const uint8_t unknown[3] = { 0x9Du, 0x60u, 0x16u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(unknown, 3u, &size, &vendor));
    ASSERT_EQ(size, 4u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Unknown") == 0);

    // Reject floating bus 0x00 / 0xFF and invalid capacity codes
    const uint8_t allZero[3] = { 0x00u, 0x00u, 0x00u };
    const uint8_t allFf[3] = { 0xFFu, 0xFFu, 0xFFu };
    const uint8_t ffMfg[3] = { 0xFFu, 0x40u, 0x18u };
    const uint8_t zeroMfg[3] = { 0x00u, 0x40u, 0x18u };
    const uint8_t badCapLow[3] = { 0xEFu, 0x40u, 0x13u };
    const uint8_t badCapGap[3] = { 0xEFu, 0x40u, 0x1Du };
    const uint8_t badCapHigh[3] = { 0xEFu, 0x40u, 0x21u };

    ASSERT_FALSE(Hisi0343ParseJedecDensity(allZero, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(allFf, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(ffMfg, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(zeroMfg, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(badCapLow, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(badCapGap, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(badCapHigh, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(w25q128, 2u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(NULL, 3u, &size, NULL));
}

static void TestParseJedecMacronixLowVoltageAndOctal(void) {
    uint32_t size = 0u;
    const char *vendor = NULL;

    // Real W510 hardware 6-byte RDID capture: Macronix MX25U12835F/MX25U12873F (16 MiB)
    const uint8_t w510Mx25u128[6] = { 0xC2u, 0x25u, 0x38u, 0xC2u, 0x25u, 0x38u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(w510Mx25u128, sizeof(w510Mx25u128), &size, &vendor));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Macronix") == 0);

    // Full Macronix MX25U/MX66U (memType 0x25) +0x20 density range: 0x34..0x3C (1..256 MiB)
    static const struct {
        uint8_t capCode;
        uint32_t expectedBytes;
    } kMx25uCases[] = {
        { 0x34u,   1u * 1024u * 1024u }, // MX25U8035   (8 Mbit)
        { 0x35u,   2u * 1024u * 1024u }, // MX25U1635   (16 Mbit)
        { 0x36u,   4u * 1024u * 1024u }, // MX25U3235   (32 Mbit)
        { 0x37u,   8u * 1024u * 1024u }, // MX25U6435F  (64 Mbit)
        { 0x38u,  16u * 1024u * 1024u }, // MX25U12835F (128 Mbit)
        { 0x39u,  32u * 1024u * 1024u }, // MX25U25635F (256 Mbit)
        { 0x3Au,  64u * 1024u * 1024u }, // MX25U51245G (512 Mbit)
        { 0x3Bu, 128u * 1024u * 1024u }, // MX66U1G45G  (1 Gbit)
        { 0x3Cu, 256u * 1024u * 1024u }  // MX66U2G45G  (2 Gbit)
    };
    for (size_t i = 0u; i < sizeof(kMx25uCases) / sizeof(kMx25uCases[0]); i++) {
        const uint8_t id[3] = { 0xC2u, 0x25u, kMx25uCases[i].capCode };
        size = 0u;
        vendor = NULL;
        ASSERT_TRUE(Hisi0343ParseJedecDensity(id, 3u, &size, &vendor));
        ASSERT_EQ(size, kMx25uCases[i].expectedBytes);
        ASSERT_TRUE(strcmp(vendor, "Macronix") == 0);
    }

    // Other Macronix +0x20 families: MX25UM/MX66UM (0x80), MX25UW/MX66UW (0x81),
    // MX25LM/MX66LM (0x85), MX25U RWW/low-voltage variants (0x95).
    const uint8_t mx25um512[3] = { 0xC2u, 0x80u, 0x3Au };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mx25um512, 3u, &size, &vendor));
    ASSERT_EQ(size, 64u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Macronix") == 0);

    const uint8_t mx66uw1g[3] = { 0xC2u, 0x81u, 0x3Bu };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mx66uw1g, 3u, &size, &vendor));
    ASSERT_EQ(size, 128u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Macronix") == 0);

    const uint8_t mx66lm2g[3] = { 0xC2u, 0x85u, 0x3Cu };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mx66lm2g, 3u, &size, &vendor));
    ASSERT_EQ(size, 256u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Macronix") == 0);

    const uint8_t mx25u51279g[3] = { 0xC2u, 0x95u, 0x3Au };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mx25u51279g, 3u, &size, &vendor));
    ASSERT_EQ(size, 64u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Macronix") == 0);

    // Negative tests: reject +0x20 codes for non-Macronix vendors, non-offset Macronix
    // memTypes (e.g. 0x20 MX25L uses standard 0x14..0x1C), and out-of-range codes.
    const uint8_t nonMacronixWinbond[3] = { 0xEFu, 0x25u, 0x38u };
    const uint8_t nonMacronixGd[3]      = { 0xC8u, 0x25u, 0x38u };
    const uint8_t nonMacronixMicron[3]  = { 0x20u, 0x25u, 0x38u };
    const uint8_t mx25lBad38[3]         = { 0xC2u, 0x20u, 0x38u };
    const uint8_t mxUnknownMemType[3]   = { 0xC2u, 0x40u, 0x38u };
    const uint8_t mx25uTooSmall[3]      = { 0xC2u, 0x25u, 0x33u };
    const uint8_t mx25uTooLarge[3]      = { 0xC2u, 0x25u, 0x3Du };
    const uint8_t mx25uZero[3]          = { 0xC2u, 0x25u, 0x00u };
    const uint8_t mx25uFf[3]            = { 0xC2u, 0x25u, 0xFFu };

    ASSERT_FALSE(Hisi0343ParseJedecDensity(nonMacronixWinbond, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(nonMacronixGd, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(nonMacronixMicron, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(mx25lBad38, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(mxUnknownMemType, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(mx25uTooSmall, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(mx25uTooLarge, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(mx25uZero, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(mx25uFf, 3u, &size, NULL));
}

static void TestParseJedecOtherFamiliesAndMicronHighDensity(void) {
    uint32_t size = 0u;
    const char *vendor = NULL;

    // Micron MT25QL/MT25QU 1 Gbit (0x21) and 2 Gbit (0x22)
    const uint8_t mt25ql01g[3] = { 0x20u, 0xBAu, 0x21u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mt25ql01g, 3u, &size, &vendor));
    ASSERT_EQ(size, 128u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Micron") == 0);

    const uint8_t mt25qu01g[3] = { 0x20u, 0xBBu, 0x21u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mt25qu01g, 3u, &size, &vendor));
    ASSERT_EQ(size, 128u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Micron") == 0);

    const uint8_t mt25ql02g[3] = { 0x20u, 0xBAu, 0x22u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mt25ql02g, 3u, &size, &vendor));
    ASSERT_EQ(size, 256u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Micron") == 0);

    const uint8_t mt25qu02g[3] = { 0x20u, 0xBBu, 0x22u };
    ASSERT_TRUE(Hisi0343ParseJedecDensity(mt25qu02g, 3u, &size, &vendor));
    ASSERT_EQ(size, 256u * 1024u * 1024u);
    ASSERT_TRUE(strcmp(vendor, "Micron") == 0);

    // Reject 0x21/0x22 on non-Micron or non-MT25Q memTypes, and 0x23 on Micron
    const uint8_t gdBad21[3]       = { 0xC8u, 0x40u, 0x21u };
    const uint8_t mxBad21[3]       = { 0xC2u, 0x20u, 0x21u };
    const uint8_t wbBad22[3]       = { 0xEFu, 0x40u, 0x22u };
    const uint8_t xmcBad21[3]      = { 0x20u, 0x40u, 0x21u };
    const uint8_t micronBad23[3]   = { 0x20u, 0xBAu, 0x23u };
    ASSERT_FALSE(Hisi0343ParseJedecDensity(gdBad21, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(mxBad21, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(wbBad22, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(xmcBad21, 3u, &size, NULL));
    ASSERT_FALSE(Hisi0343ParseJedecDensity(micronBad23, 3u, &size, NULL));

    // Common 1.8V / 3V SPI NOR families using standard 0x14..0x1C & 0x20 codes
    const uint8_t w25q128jw[3]   = { 0xEFu, 0x60u, 0x18u }; // Winbond 1.8V 16 MiB
    const uint8_t w25q128jwIm[3] = { 0xEFu, 0x80u, 0x18u }; // Winbond 1.8V 16 MiB
    const uint8_t w25q512jv[3]   = { 0xEFu, 0x40u, 0x20u }; // Winbond 3V 64 MiB
    const uint8_t gd25lq128[3]   = { 0xC8u, 0x60u, 0x18u }; // GigaDevice 1.8V 16 MiB
    const uint8_t gd25q512[3]    = { 0xC8u, 0x40u, 0x20u }; // GigaDevice 3V 64 MiB
    const uint8_t is25wp128[3]   = { 0x9Du, 0x70u, 0x18u }; // ISSI 1.8V 16 MiB
    const uint8_t xm25qh128a[3]  = { 0x20u, 0x70u, 0x18u }; // XMC 16 MiB
    const uint8_t by25q128[3]    = { 0x68u, 0x40u, 0x18u }; // Boya 16 MiB
    const uint8_t p25q128h[3]    = { 0x85u, 0x60u, 0x18u }; // Puya 16 MiB

    ASSERT_TRUE(Hisi0343ParseJedecDensity(w25q128jw, 3u, &size, NULL));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
    ASSERT_TRUE(Hisi0343ParseJedecDensity(w25q128jwIm, 3u, &size, NULL));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
    ASSERT_TRUE(Hisi0343ParseJedecDensity(w25q512jv, 3u, &size, NULL));
    ASSERT_EQ(size, 64u * 1024u * 1024u);
    ASSERT_TRUE(Hisi0343ParseJedecDensity(gd25lq128, 3u, &size, NULL));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
    ASSERT_TRUE(Hisi0343ParseJedecDensity(gd25q512, 3u, &size, NULL));
    ASSERT_EQ(size, 64u * 1024u * 1024u);
    ASSERT_TRUE(Hisi0343ParseJedecDensity(is25wp128, 3u, &size, NULL));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
    ASSERT_TRUE(Hisi0343ParseJedecDensity(xm25qh128a, 3u, &size, NULL));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
    ASSERT_TRUE(Hisi0343ParseJedecDensity(by25q128, 3u, &size, NULL));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
    ASSERT_TRUE(Hisi0343ParseJedecDensity(p25q128h, 3u, &size, NULL));
    ASSERT_EQ(size, 16u * 1024u * 1024u);
}

static void TestParseSfdpHeaderAndBfp(void) {
    // Valid SFDP 1.6 header with BFP at offset 0x80, length 16 dwords
    const uint8_t sfdpHdr[16] = {
        'S', 'F', 'D', 'P',
        0x06u, 0x01u, 0x01u, 0xFFu,
        0x00u, 0x06u, 0x01u, 0x10u,
        0x80u, 0x00u, 0x00u, 0xFFu
    };

    Hisi0343SfdpHeader hdr;
    ASSERT_TRUE(Hisi0343ParseSfdpHeader(sfdpHdr, sizeof(sfdpHdr), &hdr));
    ASSERT_EQ(hdr.sfdpMajorRev, 1u);
    ASSERT_EQ(hdr.sfdpMinorRev, 6u);
    ASSERT_EQ(hdr.paramHeaderCount, 2u);
    ASSERT_EQ(hdr.bfpMajorRev, 1u);
    ASSERT_EQ(hdr.bfpMinorRev, 6u);
    ASSERT_EQ(hdr.bfpDwordCount, 16u);
    ASSERT_EQ(hdr.bfpTableOffset, 0x80u);

    // Reject bad magic, truncated header, and nph == 0xFF wraparound
    uint8_t badMagic[16];
    memcpy(badMagic, sfdpHdr, sizeof(badMagic));
    badMagic[0] = 'X';
    ASSERT_FALSE(Hisi0343ParseSfdpHeader(badMagic, sizeof(badMagic), &hdr));
    ASSERT_FALSE(Hisi0343ParseSfdpHeader(sfdpHdr, 12u, &hdr));

    uint8_t badNph[16];
    memcpy(badNph, sfdpHdr, sizeof(badNph));
    badNph[6] = 0xFFu;
    ASSERT_FALSE(Hisi0343ParseSfdpHeader(badNph, sizeof(badNph), &hdr));

    // BFP case 1: 32 MiB (256 Mbit = 0x0FFFFFFF), 3B/4B addressing (bits[18:17] = 1),
    // 4 KiB erase (bits[1:0] = 1), 256-byte page (dw10 bits[7:4] = 8)
    uint32_t bfp32m[16];
    memset(bfp32m, 0, sizeof(bfp32m));
    bfp32m[0] = (1u << 17) | 0x01u;
    bfp32m[1] = 0x0FFFFFFFu;
    bfp32m[10] = (8u << 4);

    Hisi0343SfdpBfpInfo info;
    ASSERT_TRUE(Hisi0343ParseSfdpBfp(bfp32m, 16u, &info));
    ASSERT_EQ(info.flashSizeBytes, 32u * 1024u * 1024u);
    ASSERT_EQ(info.pageSizeBytes, 256u);
    ASSERT_EQ(info.sectorSizeBytes, 4096u);
    ASSERT_EQ(info.addrMode, HISI0343_ADDR_MODE_3B_OR_4B);
    ASSERT_TRUE(info.supports4ByteAddr);
    ASSERT_TRUE(info.requires4ByteAddr);

    // BFP case 2: 16 MiB (128 Mbit = 0x07FFFFFF), 3B only (bits[18:17] = 0),
    // short 9-dword JESD216 table (no dw10 -> default 256 B page)
    uint32_t bfp16m[9];
    memset(bfp16m, 0, sizeof(bfp16m));
    bfp16m[0] = 0x01u;
    bfp16m[1] = 0x07FFFFFFu;
    ASSERT_TRUE(Hisi0343ParseSfdpBfp(bfp16m, 9u, &info));
    ASSERT_EQ(info.flashSizeBytes, 16u * 1024u * 1024u);
    ASSERT_EQ(info.pageSizeBytes, 256u);
    ASSERT_EQ(info.addrMode, HISI0343_ADDR_MODE_3B_ONLY);
    ASSERT_FALSE(info.supports4ByteAddr);
    ASSERT_FALSE(info.requires4ByteAddr);

    // BFP case 3: Power-of-two density encoding (bit 31 = 1, N = 29 -> 2^29 bits = 64 MiB),
    // 512-byte page (exp = 9), 4B only (bits[18:17] = 2)
    uint32_t bfpPow2[11];
    memset(bfpPow2, 0, sizeof(bfpPow2));
    bfpPow2[0] = (2u << 17) | 0x03u; // no 4K erase -> 64K sector
    bfpPow2[1] = 0x80000000u | 29u;
    bfpPow2[10] = (9u << 4);
    ASSERT_TRUE(Hisi0343ParseSfdpBfp(bfpPow2, 11u, &info));
    ASSERT_EQ(info.flashSizeBytes, 64u * 1024u * 1024u);
    ASSERT_EQ(info.pageSizeBytes, 512u);
    ASSERT_EQ(info.sectorSizeBytes, 65536u);
    ASSERT_EQ(info.addrMode, HISI0343_ADDR_MODE_4B_ONLY);
    ASSERT_TRUE(info.supports4ByteAddr);
    ASSERT_TRUE(info.requires4ByteAddr);

    // BFP case 4: Macronix MX25U12835F JESD216 v1.0 header & 9-dword BFP (16 MiB)
    const uint8_t mx25uSfdpHdr[16] = {
        'S', 'F', 'D', 'P',
        0x00u, 0x01u, 0x01u, 0xFFu,
        0x00u, 0x00u, 0x01u, 0x09u,
        0x30u, 0x00u, 0x00u, 0xFFu
    };
    ASSERT_TRUE(Hisi0343ParseSfdpHeader(mx25uSfdpHdr, sizeof(mx25uSfdpHdr), &hdr));
    ASSERT_EQ(hdr.sfdpMajorRev, 1u);
    ASSERT_EQ(hdr.sfdpMinorRev, 0u);
    ASSERT_EQ(hdr.bfpDwordCount, 9u);
    ASSERT_EQ(hdr.bfpTableOffset, 0x30u);

    uint32_t mx25uBfp[9];
    memset(mx25uBfp, 0, sizeof(mx25uBfp));
    mx25uBfp[0] = 0xFFF120E5u;
    mx25uBfp[1] = 0x07FFFFFFu;
    ASSERT_TRUE(Hisi0343ParseSfdpBfp(mx25uBfp, 9u, &info));
    ASSERT_EQ(info.flashSizeBytes, 16u * 1024u * 1024u);
    ASSERT_EQ(info.pageSizeBytes, 256u);
    ASSERT_EQ(info.sectorSizeBytes, 4096u);
    ASSERT_EQ(info.addrMode, HISI0343_ADDR_MODE_3B_ONLY);
    ASSERT_FALSE(info.supports4ByteAddr);
    ASSERT_FALSE(info.requires4ByteAddr);

    // Reject reserved addrMode=3, all-0xFF density, zero density, too few dwords
    uint32_t bfpBad[2] = { (3u << 17), 0x07FFFFFFu };
    ASSERT_FALSE(Hisi0343ParseSfdpBfp(bfpBad, 2u, &info));

    uint32_t bfpFf[2] = { 0x01u, 0xFFFFFFFFu };
    ASSERT_FALSE(Hisi0343ParseSfdpBfp(bfpFf, 2u, &info));

    uint32_t bfpZero[2] = { 0x01u, 0x00000000u };
    ASSERT_FALSE(Hisi0343ParseSfdpBfp(bfpZero, 2u, &info));
    ASSERT_FALSE(Hisi0343ParseSfdpBfp(bfp16m, 1u, &info));
}

static void TestReadRangeValidationAndChunking(void) {
    const uint32_t flash32m = 32u * 1024u * 1024u;

    // Ensure our pure-C constant matches the MIT IOCTL header constant
    ASSERT_EQ(HISI0343_MAX_READ_CHUNK_BYTES, PLAT_SFC_MAX_READ_CHUNK);

    // Valid boundary reads
    ASSERT_TRUE(Hisi0343ValidateReadRange(0u, 1u, flash32m));
    ASSERT_TRUE(Hisi0343ValidateReadRange(0u, PLAT_SFC_MAX_READ_CHUNK, flash32m));
    ASSERT_TRUE(Hisi0343ValidateReadRange(flash32m - 1u, 1u, flash32m));
    ASSERT_TRUE(Hisi0343ValidateReadRange(flash32m - PLAT_SFC_MAX_READ_CHUNK,
                                          PLAT_SFC_MAX_READ_CHUNK, flash32m));

    // Invalid reads: zero flash, zero length, > max chunk, past end, u32 wraparound
    ASSERT_FALSE(Hisi0343ValidateReadRange(0u, 16u, 0u));
    ASSERT_FALSE(Hisi0343ValidateReadRange(0u, 0u, flash32m));
    ASSERT_FALSE(Hisi0343ValidateReadRange(0u, PLAT_SFC_MAX_READ_CHUNK + 1u, flash32m));
    ASSERT_FALSE(Hisi0343ValidateReadRange(flash32m, 1u, flash32m));
    ASSERT_FALSE(Hisi0343ValidateReadRange(flash32m - 10u, 11u, flash32m));
    ASSERT_FALSE(Hisi0343ValidateReadRange(0xFFFFFFF0u, 32u, flash32m));
    ASSERT_FALSE(Hisi0343ValidateReadRange(0xFFFFFFFFu, 1u, flash32m));

    // 256-byte register-mode chunking (v351+) and 64-byte chunking (< v351)
    ASSERT_EQ(Hisi0343NextChunkLen(0u), 0u);
    ASSERT_EQ(Hisi0343NextChunkLen(1u), 1u);
    ASSERT_EQ(Hisi0343NextChunkLen(255u), 255u);
    ASSERT_EQ(Hisi0343NextChunkLen(256u), 256u);
    ASSERT_EQ(Hisi0343NextChunkLen(257u), 256u);
    ASSERT_EQ(Hisi0343NextChunkLen(65536u), 256u);

    ASSERT_EQ(Hisi0343MaxXferBytesForVersion(0x300u), 64u);
    ASSERT_EQ(Hisi0343MaxXferBytesForVersion(0x350u), 64u);
    ASSERT_EQ(Hisi0343MaxXferBytesForVersion(0x351u), 256u);
    ASSERT_EQ(Hisi0343MaxXferBytesForVersion(0x352u), 256u);

    ASSERT_EQ(Hisi0343NextChunkLenWithCap(100u, 64u), 64u);
    ASSERT_EQ(Hisi0343NextChunkLenWithCap(64u, 64u), 64u);
    ASSERT_EQ(Hisi0343NextChunkLenWithCap(32u, 64u), 32u);
    ASSERT_EQ(Hisi0343NextChunkLenWithCap(300u, 256u), 256u);
}

static void TestSelectReadParamsAndGlbCfg(void) {
    uint8_t op = 0u, dummy = 0xFFu, width = 0u;

    // 16 MiB, 3B only -> 0x03 READ, 0 dummy, 3B
    Hisi0343SelectReadParams(16u * 1024u * 1024u, false, false, &op, &dummy, &width);
    ASSERT_EQ(op, HISI0343_OP_READ);
    ASSERT_EQ(dummy, 0u);
    ASSERT_EQ(width, 3u);

    // 32 MiB, 3B/4B -> 0x13 READ_4B, 0 dummy, 4B
    Hisi0343SelectReadParams(32u * 1024u * 1024u, true, true, &op, &dummy, &width);
    ASSERT_EQ(op, HISI0343_OP_READ_4B);
    ASSERT_EQ(dummy, 0u);
    ASSERT_EQ(width, 4u);

    // Read-only GLB_CFG (0x0100) bit 2 address mode decoding
    ASSERT_EQ(Hisi0343GetAddrWidthFromGlbCfg(0x00000000u), 3u);
    ASSERT_EQ(Hisi0343GetAddrWidthFromGlbCfg(0xFFFFFFFBu), 3u);
    ASSERT_EQ(Hisi0343GetAddrWidthFromGlbCfg(0x00000004u), 4u);
    ASSERT_EQ(Hisi0343GetAddrWidthFromGlbCfg(0xA5A50005u), 4u);

    // Hardware-width-matched read params
    Hisi0343SelectReadParamsForHwWidth(3u, &op, &dummy, &width);
    ASSERT_EQ(op, HISI0343_OP_READ);
    ASSERT_EQ(dummy, 0u);
    ASSERT_EQ(width, 3u);

    Hisi0343SelectReadParamsForHwWidth(4u, &op, &dummy, &width);
    ASSERT_EQ(op, HISI0343_OP_READ_4B);
    ASSERT_EQ(dummy, 0u);
    ASSERT_EQ(width, 4u);

    // Dummy bytes -> clock cycles conversion (1-1-1 SPI: 8 cycles/byte, overflow-clamped)
    ASSERT_EQ(Hisi0343DummyBytesToCycles(0u), 0u);
    ASSERT_EQ(Hisi0343DummyBytesToCycles(1u), 8u);
    ASSERT_EQ(Hisi0343DummyBytesToCycles(7u), 56u);
    ASSERT_EQ(Hisi0343DummyBytesToCycles(31u), 248u);
    ASSERT_EQ(Hisi0343DummyBytesToCycles(32u), 255u);
    ASSERT_EQ(Hisi0343DummyBytesToCycles(255u), 255u);
}

static void TestUnpackDataBufAndIrqStatus(void) {
    const uint32_t words[2] = { 0x44332211u, 0x88776655u };
    uint8_t out[8];
    memset(out, 0xAA, sizeof(out));

    // Unpack 6 bytes (typical RDID)
    ASSERT_TRUE(Hisi0343UnpackDataBuf(words, 6u, out));
    const uint8_t expected[6] = { 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u };
    ASSERT_MEM_EQ(out, expected, 6u);
    ASSERT_EQ(out[6], 0xAAu); // Must not overwrite past byteLen

    // Boundary cases
    ASSERT_TRUE(Hisi0343UnpackDataBuf(NULL, 0u, NULL));
    ASSERT_FALSE(Hisi0343UnpackDataBuf(words, 257u, out));
    ASSERT_FALSE(Hisi0343UnpackDataBuf(NULL, 4u, out));
    ASSERT_FALSE(Hisi0343UnpackDataBuf(words, 4u, NULL));

    // CVE-2024-26776 ISR predicate
    ASSERT_FALSE(Hisi0343IsIrqPending(0u));
    ASSERT_TRUE(Hisi0343IsIrqPending(1u));
    ASSERT_TRUE(Hisi0343IsIrqPending(0x00000002u));
    ASSERT_TRUE(Hisi0343IsIrqPending(0x80000000u));

    // RAW_INT_STAT completion evaluation
    ASSERT_TRUE(Hisi0343IsCompletionOk(HISI0343_INT_BIT_CPLT));
    ASSERT_FALSE(Hisi0343IsCompletionOk(0u));
    ASSERT_FALSE(Hisi0343IsCompletionOk(HISI0343_INT_BIT_CPLT | HISI0343_INT_BIT_IACCES));
    ASSERT_FALSE(Hisi0343IsCompletionOk(HISI0343_INT_BIT_CPLT | HISI0343_INT_BIT_PP_ERR));
    ASSERT_FALSE(Hisi0343IsCompletionOk(HISI0343_INT_BIT_IACCES));
}

int main(void) {
    RUN_TEST(TestVerifiedRegisterOffsetsAndConstants);
    RUN_TEST(TestOpcodeAllowlistPermitted);
    RUN_TEST(TestOpcodeAllowlistRejectsWriteAndErase);
    RUN_TEST(TestBuildCmdCfgValidCases);
    RUN_TEST(TestBuildCmdCfgRejectsInvalid);
    RUN_TEST(TestParseJedecDensityAndVendors);
    RUN_TEST(TestParseJedecMacronixLowVoltageAndOctal);
    RUN_TEST(TestParseJedecOtherFamiliesAndMicronHighDensity);
    RUN_TEST(TestParseSfdpHeaderAndBfp);
    RUN_TEST(TestReadRangeValidationAndChunking);
    RUN_TEST(TestSelectReadParamsAndGlbCfg);
    RUN_TEST(TestUnpackDataBufAndIrqStatus);
    TEST_SUMMARY();
    return (gTestsFailed == 0) ? 0 : 1;
}
