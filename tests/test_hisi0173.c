// SPDX-License-Identifier: AGPL-3.0-or-later
//
// test_hisi0173.c — Unit tests for Hi1620 DW APB SSI (HISI0173) pure-C logic

#include "test_framework.h"
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winioctl.h>
#endif
#include "../../platctl/include/plat_spi_ioctl.h"
#include "../hisi0173/hisi0173_logic.h"

static void TestRegisterOffsets(void) {
    ASSERT_EQ(DW_SSI_REG_CTRLR0, 0x00u);
    ASSERT_EQ(DW_SSI_REG_CTRLR1, 0x04u);
    ASSERT_EQ(DW_SSI_REG_SSIENR, 0x08u);
    ASSERT_EQ(DW_SSI_REG_MWCR, 0x0Cu);
    ASSERT_EQ(DW_SSI_REG_SER, 0x10u);
    ASSERT_EQ(DW_SSI_REG_BAUDR, 0x14u);
    ASSERT_EQ(DW_SSI_REG_TXFTLR, 0x18u);
    ASSERT_EQ(DW_SSI_REG_RXFTLR, 0x1Cu);
    ASSERT_EQ(DW_SSI_REG_TXFLR, 0x20u);
    ASSERT_EQ(DW_SSI_REG_RXFLR, 0x24u);
    ASSERT_EQ(DW_SSI_REG_SR, 0x28u);
    ASSERT_EQ(DW_SSI_REG_IMR, 0x2Cu);
    ASSERT_EQ(DW_SSI_REG_ISR, 0x30u);
    ASSERT_EQ(DW_SSI_REG_RISR, 0x34u);
    ASSERT_EQ(DW_SSI_REG_TXOICR, 0x38u);
    ASSERT_EQ(DW_SSI_REG_RXOICR, 0x3Cu);
    ASSERT_EQ(DW_SSI_REG_RXUICR, 0x40u);
    ASSERT_EQ(DW_SSI_REG_ICR, 0x48u);
    ASSERT_EQ(DW_SSI_REG_SSI_VERSION_ID, 0x5Cu);
    ASSERT_EQ(DW_SSI_REG_DR0, 0x60u);
}

static void TestBaudrNominal250MHz(void) {
    // 1 MHz (TPM on L11): 250M / 250 = 1 MHz exact
    uint32_t d1m = Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 1000000u);
    ASSERT_EQ(d1m, 250u);
    ASSERT_EQ(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, d1m), 1000000u);

    // 10 MHz: ceil(250/10) = 25 (odd) -> rounded up to even 26 -> 9.615 MHz <= 10 MHz
    uint32_t d10m = Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 10000000u);
    ASSERT_EQ(d10m, 26u);
    ASSERT_TRUE(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, d10m) <= 10000000u);

    // 64 MHz (SC16IS750 SPI max): ceil(250/64) = 4 -> 62.5 MHz <= 64 MHz
    uint32_t d64m = Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 64000000u);
    ASSERT_EQ(d64m, 4u);
    ASSERT_EQ(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, d64m), 62500000u);

    // 125 MHz (exact hardware maximum): divisor 2
    uint32_t d125m = Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 125000000u);
    ASSERT_EQ(d125m, 2u);
    ASSERT_EQ(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, d125m), 125000000u);

    // 100 MHz: ceil(250/100) = 3 -> rounded up to even 4 -> 62.5 MHz <= 100 MHz
    uint32_t d100m = Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 100000000u);
    ASSERT_EQ(d100m, 4u);
    ASSERT_TRUE(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, d100m) <= 100000000u);

    // 400 kHz: ceil(250000000/400000) = 625 -> even 626
    uint32_t d400k = Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 400000u);
    ASSERT_EQ(d400k, 626u);
    ASSERT_TRUE(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, d400k) <= 400000u);
}

static void TestBaudrBoundariesAndInvalid(void) {
    // Target 0 -> slowest safe even divisor
    ASSERT_EQ(Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 0u), 65534u);

    // Source clk 0 -> slowest safe even divisor
    ASSERT_EQ(Hisi0173ComputeBaudr(0u, 1000000u), 65534u);

    // Target > max achievable (250 MHz and 500 MHz) -> clamped to 2
    ASSERT_EQ(Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 250000000u), 2u);
    ASSERT_EQ(Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 500000000u), 2u);

    // Target below minimum achievable (250M / 65534 ~= 3814 Hz) -> clamped to 65534
    ASSERT_EQ(Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 100u), 65534u);
    ASSERT_EQ(Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, 1u), 65534u);

    // Never overclock across a sweep of target frequencies
    const uint32_t targets[] = {
        4000u, 10000u, 50000u, 100000u, 250000u, 500000u,
        1500000u, 3333333u, 12000000u, 20000000u, 33000000u, 50000000u, 80000000u
    };
    for (size_t i = 0u; i < sizeof(targets) / sizeof(targets[0]); i++) {
        uint32_t div = Hisi0173ComputeBaudr(HISI0173_DEFAULT_CLK_HZ, targets[i]);
        ASSERT_TRUE(div >= 2u && div <= 65534u);
        ASSERT_EQ(div & 1u, 0u);
        uint32_t actual = Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, div);
        ASSERT_TRUE(actual <= targets[i]);
    }

    // Invalid odd/zero BAUDR returns 0 Hz
    ASSERT_EQ(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, 0u), 0u);
    ASSERT_EQ(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, 1u), 0u);
    ASSERT_EQ(Hisi0173EffectiveClockHz(HISI0173_DEFAULT_CLK_HZ, 3u), 0u);
}

static void TestVersionAndFifoHelpers(void) {
    // v3.23a ("323*") -> DFS [3:0]
    ASSERT_FALSE(Hisi0173VersionUsesDfs32(0x3332332Au));
    // v4.00a ("400*") -> DFS_32 [20:16]
    ASSERT_TRUE(Hisi0173VersionUsesDfs32(0x3430302Au));
    // v4.02a ("402*") -> DFS_32 [20:16]
    ASSERT_TRUE(Hisi0173VersionUsesDfs32(0x3430322Au));
    // Invalid / unimplemented version IDs -> false
    ASSERT_FALSE(Hisi0173VersionUsesDfs32(0u));
    ASSERT_FALSE(Hisi0173VersionUsesDfs32(0xFFFFFFFFu));

    // Probe fallback when version ID is 0 but DFS_32 bits stick in CTRLR0
    ASSERT_TRUE(Hisi0173DetectDfs32(0u, 7u << 16));
    ASSERT_FALSE(Hisi0173DetectDfs32(0u, 7u));
    ASSERT_TRUE(Hisi0173DetectDfs32(0x3430302Au, 0u));

    // FIFO depth sanitization
    ASSERT_EQ(Hisi0173SanitizeFifoDepth(0u), HISI0173_FALLBACK_FIFO_DEPTH);
    ASSERT_EQ(Hisi0173SanitizeFifoDepth(1u), HISI0173_FALLBACK_FIFO_DEPTH);
    ASSERT_EQ(Hisi0173SanitizeFifoDepth(16u), 16u);
    ASSERT_EQ(Hisi0173SanitizeFifoDepth(32u), 32u);
    ASSERT_EQ(Hisi0173SanitizeFifoDepth(256u), 256u);
    ASSERT_EQ(Hisi0173SanitizeFifoDepth(512u), 256u);
}

static void TestCtrlr0ModesV3AndV4(void) {
    uint32_t reg = 0u;

    // Mode 0..3 with 8-bit v3 DFS [3:0]
    for (uint8_t mode = 0u; mode < 4u; mode++) {
        uint8_t cpol = 0u;
        uint8_t cpha = 0u;
        ASSERT_TRUE(Hisi0173PolPhaseFromMode(mode, &cpol, &cpha));
        ASSERT_EQ(Hisi0173ModeFromPolPhase(cpol, cpha), mode);

        ASSERT_TRUE(Hisi0173BuildCtrlr0(8u, cpol, cpha, DW_SSI_TMOD_TX_AND_RX, false, &reg));
        ASSERT_EQ(reg & DW_SSI_CTRLR0_DFS_MASK, 7u);
        ASSERT_EQ(reg & DW_SSI_CTRLR0_DFS32_MASK, 0u);
        ASSERT_EQ((reg & DW_SSI_CTRLR0_SCPOL) != 0u, cpol != 0u);
        ASSERT_EQ((reg & DW_SSI_CTRLR0_SCPH) != 0u, cpha != 0u);
        ASSERT_EQ((reg & DW_SSI_CTRLR0_TMOD_MASK) >> DW_SSI_CTRLR0_TMOD_SHIFT,
                  DW_SSI_TMOD_TX_AND_RX);
    }

    // Mode 3, 16-bit, v3 DFS
    ASSERT_TRUE(Hisi0173BuildCtrlr0(16u, 1u, 1u, DW_SSI_TMOD_TX_ONLY, false, &reg));
    ASSERT_EQ(reg, 15u | DW_SSI_CTRLR0_SCPOL | DW_SSI_CTRLR0_SCPH | (1u << 8));

    // Mode 2, 8-bit, v4 DFS_32 [20:16]
    ASSERT_TRUE(Hisi0173BuildCtrlr0(8u, 1u, 0u, DW_SSI_TMOD_RX_ONLY, true, &reg));
    ASSERT_EQ(reg, (7u << 16) | DW_SSI_CTRLR0_SCPOL | (2u << 8));

    // Mode 1, 16-bit, v4 DFS_32 [20:16], EEPROM_READ
    ASSERT_TRUE(Hisi0173BuildCtrlr0(16u, 0u, 1u, DW_SSI_TMOD_EEPROM_READ, true, &reg));
    ASSERT_EQ(reg, (15u << 16) | DW_SSI_CTRLR0_SCPH | (3u << 8));

    // Reject invalid inputs
    ASSERT_FALSE(Hisi0173BuildCtrlr0(0u, 0u, 0u, 0u, false, &reg));
    ASSERT_FALSE(Hisi0173BuildCtrlr0(7u, 0u, 0u, 0u, false, &reg));
    ASSERT_FALSE(Hisi0173BuildCtrlr0(32u, 0u, 0u, 0u, true, &reg));
    ASSERT_FALSE(Hisi0173BuildCtrlr0(8u, 2u, 0u, 0u, false, &reg));
    ASSERT_FALSE(Hisi0173BuildCtrlr0(8u, 0u, 2u, 0u, false, &reg));
    ASSERT_FALSE(Hisi0173BuildCtrlr0(8u, 0u, 0u, 4u, false, &reg));
    ASSERT_FALSE(Hisi0173BuildCtrlr0(8u, 0u, 0u, 0u, false, NULL));

    uint8_t dummy = 0u;
    ASSERT_FALSE(Hisi0173PolPhaseFromMode(4u, &dummy, &dummy));
    ASSERT_FALSE(Hisi0173PolPhaseFromMode(0u, NULL, &dummy));

    // CTRLR1 NDF helper
    uint32_t ndf = 0u;
    ASSERT_TRUE(Hisi0173ComputeCtrlr1Ndf(1u, &ndf));
    ASSERT_EQ(ndf, 0u);
    ASSERT_TRUE(Hisi0173ComputeCtrlr1Ndf(65536u, &ndf));
    ASSERT_EQ(ndf, 0xFFFFu);
    ASSERT_FALSE(Hisi0173ComputeCtrlr1Ndf(0u, &ndf));
    ASSERT_FALSE(Hisi0173ComputeCtrlr1Ndf(65537u, &ndf));
}

static void TestSerAndGpioCsBoards(void) {
    // Inactive transfer -> SER = 0
    ASSERT_EQ(Hisi0173BuildSer(false, true, 0u), 0u);
    ASSERT_EQ(Hisi0173BuildSer(false, false, 1u), 0u);

    // Active transfer with GPIO CS -> SER MUST always be 1 (bit 0) for any CS index!
    ASSERT_EQ(Hisi0173BuildSer(true, true, 0u), 1u);
    ASSERT_EQ(Hisi0173BuildSer(true, true, 1u), 1u);
    ASSERT_EQ(Hisi0173BuildSer(true, true, 5u), 1u);

    // Active transfer with native CS -> bit N
    ASSERT_EQ(Hisi0173BuildSer(true, false, 0u), 1u);
    ASSERT_EQ(Hisi0173BuildSer(true, false, 1u), 2u);
    ASSERT_EQ(Hisi0173BuildSer(true, false, 32u), 0u);

    // 1) New S10: 1 GPIO CS (GPO0 pin 6), num-cs = 1
    HISI0173_CS_RESOLUTION r = Hisi0173ResolveChipSelect(0u, 1u, 1u, false);
    ASSERT_TRUE(r.valid);
    ASSERT_EQ(r.mode, HISI0173_CS_GPIO);
    ASSERT_EQ(r.gpioIndex, 0u);
    ASSERT_EQ(r.serMask, 1u);

    r = Hisi0173ResolveChipSelect(1u, 1u, 1u, false);
    ASSERT_FALSE(r.valid);
    ASSERT_EQ(r.mode, HISI0173_CS_INVALID);

    // 2) Old S10: 2 GPIO CS (GPO0 pins 6 & 9), num-cs = 2
    r = Hisi0173ResolveChipSelect(0u, 2u, 2u, false);
    ASSERT_TRUE(r.valid);
    ASSERT_EQ(r.mode, HISI0173_CS_GPIO);
    ASSERT_EQ(r.gpioIndex, 0u);
    ASSERT_EQ(r.serMask, 1u);

    r = Hisi0173ResolveChipSelect(1u, 2u, 2u, false);
    ASSERT_TRUE(r.valid);
    ASSERT_EQ(r.mode, HISI0173_CS_GPIO);
    ASSERT_EQ(r.gpioIndex, 1u);
    ASSERT_EQ(r.serMask, 1u);

    r = Hisi0173ResolveChipSelect(2u, 2u, 2u, false);
    ASSERT_FALSE(r.valid);

    // 3) L11 quirk: _DSD num-cs = 2, but _CRS only exposes 1 GpioIo (pin 6)
    r = Hisi0173ResolveChipSelect(0u, 1u, 2u, false);
    ASSERT_TRUE(r.valid);
    ASSERT_EQ(r.mode, HISI0173_CS_GPIO);
    ASSERT_EQ(r.gpioIndex, 0u);
    ASSERT_EQ(r.serMask, 1u);

    // Without native fallback, CS1 fails cleanly instead of indexing OOB
    r = Hisi0173ResolveChipSelect(1u, 1u, 2u, false);
    ASSERT_FALSE(r.valid);
    ASSERT_EQ(r.mode, HISI0173_CS_INVALID);

    // With explicit native fallback, CS1 maps to native SER bit 1, while CS2 still fails
    r = Hisi0173ResolveChipSelect(1u, 1u, 2u, true);
    ASSERT_TRUE(r.valid);
    ASSERT_EQ(r.mode, HISI0173_CS_NATIVE);
    ASSERT_EQ(r.serMask, 2u);

    r = Hisi0173ResolveChipSelect(2u, 1u, 2u, true);
    ASSERT_FALSE(r.valid);

    // 4) Native-only controller (no GpioIo resources): gpioCsCount=0, declaredNumCs=1, fallback=true
    r = Hisi0173ResolveChipSelect(0u, 0u, 1u, true);
    ASSERT_TRUE(r.valid);
    ASSERT_EQ(r.mode, HISI0173_CS_NATIVE);
    ASSERT_EQ(r.serMask, 1u);

    r = Hisi0173ResolveChipSelect(1u, 0u, 1u, true);
    ASSERT_FALSE(r.valid);

    // GPIO CS active-low and active-high polarity output levels
    ASSERT_EQ(Hisi0173GpioCsOutputValue(true, false), 0u);   // active-low assert -> 0
    ASSERT_EQ(Hisi0173GpioCsOutputValue(false, false), 1u);  // active-low deassert -> 1
    ASSERT_EQ(Hisi0173GpioCsOutputValue(true, true), 1u);    // active-high assert -> 1
    ASSERT_EQ(Hisi0173GpioCsOutputValue(false, true), 0u);   // active-high deassert -> 0
}

static void TestParseRealAcpiSpiDescriptor(void) {
    // Exact SpiSerialBusV2 bytes from D920L11 / D920S10 DSDT (\_SB.SPI0.TPM):
    // 1 MHz, 8-bit, PolarityLow, FourWireMode, ClockPolarityLow, ClockPhaseFirst, CS 0
    const uint8_t l11TpmDesc[] = {
        0x8Eu, 0x1Cu, 0x00u, 0x01u, 0x00u, 0x02u, 0x02u,
        0x00u, 0x00u, // TypeSpecificFlags: 4-wire, PolarityLow
        0x01u, 0x09u, 0x00u, // TypeSpecificRev=1, TypeDataLen=9
        0x40u, 0x42u, 0x0Fu, 0x00u, // ConnectionSpeed = 1,000,000 Hz
        0x08u, // DataBitLength = 8
        0x00u, // ClockPhase = 0 (First)
        0x00u, // ClockPolarity = 0 (Low)
        0x00u, 0x00u, // DeviceSelection = 0
        '\\', '_', 'S', 'B', '.', 'S', 'P', 'I', '0', 0x00u
    };

    HISI0173_TARGET_CONFIG cfg;
    ASSERT_TRUE(Hisi0173ParseAcpiDescriptor(l11TpmDesc, sizeof(l11TpmDesc), &cfg));
    ASSERT_EQ(cfg.connectionSpeedHz, 1000000u);
    ASSERT_EQ(cfg.dataBitLength, 8u);
    ASSERT_EQ(cfg.clockPhase, 0u);
    ASSERT_EQ(cfg.clockPolarity, 0u);
    ASSERT_EQ(cfg.deviceSelection, 0u);
    ASSERT_FALSE(cfg.csActiveHigh);
    ASSERT_FALSE(cfg.threeWire);

    // Custom 16-bit, Mode 3, ActiveHigh CS 1, 16 MHz
    uint8_t customDesc[21] = {
        0x8Eu, 0x12u, 0x00u, 0x01u, 0x00u, 0x02u, 0x02u,
        0x02u, 0x00u, // PolarityHigh (bit 1), FourWireMode (bit 0 = 0)
        0x01u, 0x09u, 0x00u,
        0x00u, 0x24u, 0xF4u, 0x00u, // 16,000,000 Hz
        0x10u, // 16-bit
        0x01u, // CPHA=1
        0x01u, // CPOL=1
        0x01u, 0x00u // CS 1
    };
    ASSERT_TRUE(Hisi0173ParseAcpiDescriptor(customDesc, sizeof(customDesc), &cfg));
    ASSERT_EQ(cfg.connectionSpeedHz, 16000000u);
    ASSERT_EQ(cfg.dataBitLength, 16u);
    ASSERT_EQ(cfg.clockPhase, 1u);
    ASSERT_EQ(cfg.clockPolarity, 1u);
    ASSERT_EQ(cfg.deviceSelection, 1u);
    ASSERT_TRUE(cfg.csActiveHigh);

    // Reject truncated, wrong tag, wrong bus type (I2C=1), 3-wire, bad bit length, 0 Hz
    ASSERT_FALSE(Hisi0173ParseAcpiDescriptor(customDesc, 20u, &cfg));
    customDesc[0] = 0x8Cu;
    ASSERT_FALSE(Hisi0173ParseAcpiDescriptor(customDesc, sizeof(customDesc), &cfg));
    customDesc[0] = 0x8Eu;
    customDesc[5] = 0x01u; // I2C instead of SPI
    ASSERT_FALSE(Hisi0173ParseAcpiDescriptor(customDesc, sizeof(customDesc), &cfg));
    customDesc[5] = 0x02u;
    customDesc[7] = 0x01u; // Three-wire unsupported
    ASSERT_FALSE(Hisi0173ParseAcpiDescriptor(customDesc, sizeof(customDesc), &cfg));
    customDesc[7] = 0x00u;
    customDesc[16] = 12u; // 12-bit unsupported
    ASSERT_FALSE(Hisi0173ParseAcpiDescriptor(customDesc, sizeof(customDesc), &cfg));
    customDesc[16] = 8u;
    customDesc[12] = 0u; customDesc[13] = 0u; customDesc[14] = 0u; customDesc[15] = 0u;
    ASSERT_FALSE(Hisi0173ParseAcpiDescriptor(customDesc, sizeof(customDesc), &cfg));
}

static void TestFifoTransferPlannerOverflowSafety(void) {
    HISI0173_XFER_STATE st;

    // 100-byte full-duplex transfer over a 16-entry FIFO
    ASSERT_TRUE(Hisi0173XferInit(&st, 100u, 100u, 8u, 16u));
    ASSERT_EQ(st.totalFrames, 100u);
    ASSERT_EQ(st.bytesPerFrame, 1u);
    ASSERT_FALSE(Hisi0173XferIsComplete(&st));

    size_t iterations = 0u;
    while (!Hisi0173XferIsComplete(&st)) {
        // Suppose TX FIFO currently has 0 pending (all shifted out into RX),
        // but we only drained half previously — RX headroom must STILL bound TX!
        size_t burst = Hisi0173PlanTxBurst(&st, 0u);
        if (st.txIssued < st.totalFrames && (st.txIssued - st.rxCompleted) < st.fifoDepth) {
            ASSERT_TRUE(burst > 0u);
        } else {
            ASSERT_EQ(burst, 0u);
        }
        ASSERT_TRUE((st.txIssued - st.rxCompleted) + burst <= st.fifoDepth);
        st.txIssued += burst;

        uint32_t rxTh = Hisi0173ComputeRxThreshold(&st);
        ASSERT_TRUE(rxTh < st.fifoDepth);
        ASSERT_EQ(rxTh, (uint32_t)((st.txIssued - st.rxCompleted) - 1u));

        // Simulate partial drain of 7 frames when possible
        uint32_t availableRx = (uint32_t)(st.txIssued - st.rxCompleted);
        uint32_t simulatedRxflr = (availableRx > 7u) ? 7u : availableRx;
        size_t drained = Hisi0173PlanRxDrain(&st, simulatedRxflr);
        ASSERT_EQ(drained, (size_t)simulatedRxflr);
        st.rxCompleted += drained;

        // Verify in-flight NEVER exceeds fifoDepth
        ASSERT_TRUE((st.txIssued - st.rxCompleted) <= st.fifoDepth);
        iterations++;
        ASSERT_TRUE(iterations < 100u);
    }

    // Verify TXFLR and in-flight saturation bounds directly
    ASSERT_TRUE(Hisi0173XferInit(&st, 32u, 32u, 8u, 16u));
    ASSERT_EQ(Hisi0173PlanTxBurst(&st, 12u), 4u);
    ASSERT_EQ(Hisi0173PlanTxBurst(&st, 16u), 0u);
    st.txIssued = 16u;
    st.rxCompleted = 0u;
    ASSERT_EQ(Hisi0173PlanTxBurst(&st, 0u), 0u); // RX headroom == 0 even if TX FIFO empty!

    // Complete state returns 0 for both plan functions
    ASSERT_TRUE(Hisi0173XferInit(&st, 100u, 100u, 8u, 16u));
    st.txIssued = 100u;
    st.rxCompleted = 100u;
    ASSERT_EQ(Hisi0173PlanTxBurst(&st, 0u), 0u);
    ASSERT_EQ(Hisi0173PlanRxDrain(&st, 16u), 0u);

    // Asymmetric full-duplex (4-byte TX, 10-byte RX) in 16-bit mode -> 2 TX, 5 RX -> 5 total frames
    ASSERT_TRUE(Hisi0173XferInit(&st, 4u, 10u, 16u, 32u));
    ASSERT_EQ(st.txFrames, 2u);
    ASSERT_EQ(st.rxFrames, 5u);
    ASSERT_EQ(st.totalFrames, 5u);
    ASSERT_EQ(st.bytesPerFrame, 2u);
    ASSERT_EQ(Hisi0173PlanTxBurst(&st, 0u), 5u);

    // Reject odd byte count in 16-bit mode
    ASSERT_FALSE(Hisi0173XferInit(&st, 3u, 0u, 16u, 32u));
    ASSERT_FALSE(Hisi0173XferInit(&st, 0u, 5u, 16u, 32u));
    // Reject bad FIFO depth
    ASSERT_FALSE(Hisi0173XferInit(&st, 4u, 4u, 8u, 1u));
    ASSERT_FALSE(Hisi0173XferInit(&st, 4u, 4u, 8u, 512u));

    // Zero-length transfer starts complete
    ASSERT_TRUE(Hisi0173XferInit(&st, 0u, 0u, 8u, 16u));
    ASSERT_TRUE(Hisi0173XferIsComplete(&st));
}

static void TestIsrAndTimeoutHelpers(void) {
    // Spurious / idle interrupt
    HISI0173_ISR_INFO info = Hisi0173ClassifyIsr(0u);
    ASSERT_FALSE(info.hasInterrupt);
    ASSERT_FALSE(info.hasError);
    ASSERT_FALSE(info.needsIcrClear);

    // Normal RXFI
    info = Hisi0173ClassifyIsr(DW_SSI_INT_RXFI);
    ASSERT_TRUE(info.hasInterrupt);
    ASSERT_TRUE(info.rxReady);
    ASSERT_FALSE(info.hasError);
    ASSERT_FALSE(info.needsIcrClear);

    // RX overflow error -> requires ICR clear
    info = Hisi0173ClassifyIsr(DW_SSI_INT_RXOI | DW_SSI_INT_RXFI);
    ASSERT_TRUE(info.hasInterrupt);
    ASSERT_TRUE(info.hasError);
    ASSERT_TRUE(info.rxReady);
    ASSERT_TRUE(info.needsIcrClear);

    // Timeout helper bounds
    ASSERT_EQ(Hisi0173ComputeTimeoutUs(16u, 8u, 10000000u), 50052u);
    ASSERT_EQ(Hisi0173ComputeTimeoutUs(0u, 8u, 1000000u), 50000u);
    ASSERT_EQ(Hisi0173ComputeTimeoutUs(1000000u, 8u, 4000u), 5000000u);
}

static void TestDiagClassifySpiProbe(void) {
    // 1. All-0xFF floating MISO (no slave / pull-up)
    const uint8_t ffJedec[6] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
    const uint8_t ffStatus[4] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu };
    const uint8_t ffCustom[4] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu };

    uint32_t flags = Hisi0173ClassifySpiProbe(ffJedec, ffStatus, NULL, 0u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ALL_FF);

    flags = Hisi0173ClassifySpiProbe(ffJedec, ffStatus, ffCustom, sizeof(ffCustom));
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ALL_FF);

    // 2. All-0x00 grounded MISO
    const uint8_t zeroJedec[6] = { 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u };
    const uint8_t zeroStatus[4] = { 0x00u, 0x00u, 0x00u, 0x00u };
    const uint8_t zeroCustom[3] = { 0x00u, 0x00u, 0x00u };

    flags = Hisi0173ClassifySpiProbe(zeroJedec, zeroStatus, NULL, 0u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ALL_00);

    flags = Hisi0173ClassifySpiProbe(zeroJedec, zeroStatus, zeroCustom, sizeof(zeroCustom));
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ALL_00);

    // 3. Valid JEDEC ID (GigaDevice GD25LQ128: C8 60 18) -> JEDEC_VALID + MISO_ACTIVE
    const uint8_t gdJedec[6] = { 0xC8u, 0x60u, 0x18u, 0xC8u, 0x60u, 0x18u };
    flags = Hisi0173ClassifySpiProbe(gdJedec, zeroStatus, NULL, 0u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_JEDEC_VALID | PLAT_SPI_CS_FLAG_MISO_ACTIVE);

    // 4. Valid JEDEC ID with 0xFF status bytes -> still JEDEC_VALID + MISO_ACTIVE
    const uint8_t wbJedec[6] = { 0xEFu, 0x40u, 0x18u, 0x00u, 0x00u, 0x00u };
    flags = Hisi0173ClassifySpiProbe(wbJedec, ffStatus, NULL, 0u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_JEDEC_VALID | PLAT_SPI_CS_FLAG_MISO_ACTIVE);

    // 5. Non-JEDEC active slave (jedec[0] is 0x00 or 0xFF, but later bytes non-trivial)
    const uint8_t nonJedec00[6] = { 0x00u, 0x42u, 0x00u, 0x00u, 0x00u, 0x00u };
    flags = Hisi0173ClassifySpiProbe(nonJedec00, zeroStatus, NULL, 0u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ACTIVE);

    const uint8_t nonJedecFF[6] = { 0xFFu, 0x55u, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
    flags = Hisi0173ClassifySpiProbe(nonJedecFF, ffStatus, NULL, 0u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ACTIVE);

    // 6. Activity only in statusRx (e.g. non-flash slave ignoring 0x9F)
    const uint8_t activeStatus[4] = { 0xFFu, 0x02u, 0xFFu, 0xFFu };
    flags = Hisi0173ClassifySpiProbe(ffJedec, activeStatus, NULL, 0u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ACTIVE);

    // 7. Activity only in customRx (e.g. TPM / custom register read)
    const uint8_t activeCustom[4] = { 0xFFu, 0xFFu, 0xA5u, 0x5Au };
    flags = Hisi0173ClassifySpiProbe(ffJedec, ffStatus, activeCustom, sizeof(activeCustom));
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ACTIVE);

    // 8. Mixed all-0xFF jedec and all-0x00 status -> MISO transitioned -> MISO_ACTIVE
    flags = Hisi0173ClassifySpiProbe(ffJedec, zeroStatus, NULL, 0u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ACTIVE);

    // 9. NULL customRx with non-zero customLen safely ignored; NULL jedec/status safe
    flags = Hisi0173ClassifySpiProbe(ffJedec, ffStatus, NULL, 8u);
    ASSERT_EQ(flags, PLAT_SPI_CS_FLAG_MISO_ALL_FF);

    flags = Hisi0173ClassifySpiProbe(NULL, NULL, NULL, 0u);
    ASSERT_EQ(flags, 0u);
}

static void TestDiagValidateScanReq(void) {
    uint32_t outStart = 99u;
    uint32_t outEnd = 99u;

    // Nominal single CS and multi-CS
    ASSERT_TRUE(Hisi0173ValidateDiagScanReq(0u, 0u, 1u, 0u, 0u, 0u, &outStart, &outEnd));
    ASSERT_EQ(outStart, 0u);
    ASSERT_EQ(outEnd, 0u);

    ASSERT_TRUE(Hisi0173ValidateDiagScanReq(0u, 1u, 2u, 3u, PLAT_SPI_MAX_CUSTOM_PROBE, 0u, &outStart, &outEnd));
    ASSERT_EQ(outStart, 0u);
    ASSERT_EQ(outEnd, 1u);

    // Default platctl scan 0..7 clamps cleanly to maxCs - 1
    ASSERT_TRUE(Hisi0173ValidateDiagScanReq(0u, 7u, 1u, 0u, 0u, 0u, &outStart, &outEnd));
    ASSERT_EQ(outStart, 0u);
    ASSERT_EQ(outEnd, 0u);

    ASSERT_TRUE(Hisi0173ValidateDiagScanReq(0u, 7u, 2u, 1u, 4u, 0u, &outStart, &outEnd));
    ASSERT_EQ(outStart, 0u);
    ASSERT_EQ(outEnd, 1u);

    // Clamp to PLAT_SPI_MAX_SCAN_CS - 1 when maxCs exceeds PLAT_SPI_MAX_SCAN_CS
    ASSERT_TRUE(Hisi0173ValidateDiagScanReq(1u, 15u, 16u, 2u, 0u, 0u, &outStart, &outEnd));
    ASSERT_EQ(outStart, 1u);
    ASSERT_EQ(outEnd, PLAT_SPI_MAX_SCAN_CS - 1u);

    // Reject invalid spiMode (> 3)
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 1u, 2u, 4u, 0u, 0u, &outStart, &outEnd));
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 1u, 2u, 255u, 0u, 0u, &outStart, &outEnd));

    // Reject invalid customTxLen (> PLAT_SPI_MAX_CUSTOM_PROBE)
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 1u, 2u, 0u, PLAT_SPI_MAX_CUSTOM_PROBE + 1u, 0u, &outStart, &outEnd));

    // Reject non-zero unknown flags
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 1u, 2u, 0u, 0u, 1u, &outStart, &outEnd));
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 1u, 2u, 0u, 0u, 0x8000u, &outStart, &outEnd));
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 1u, 2u, 0u, 0u, 0xFFFFu, &outStart, &outEnd));

    // Reject startCs > endCs
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(2u, 1u, 4u, 0u, 0u, 0u, &outStart, &outEnd));

    // Reject maxCs == 0
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 0u, 0u, 0u, 0u, 0u, &outStart, &outEnd));

    // Reject startCs out of range (>= maxCs or >= PLAT_SPI_MAX_SCAN_CS)
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(2u, 7u, 2u, 0u, 0u, 0u, &outStart, &outEnd));
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(PLAT_SPI_MAX_SCAN_CS, PLAT_SPI_MAX_SCAN_CS + 1u, 16u, 0u, 0u, 0u, &outStart, &outEnd));

    // Reject NULL output pointers
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 0u, 1u, 0u, 0u, 0u, NULL, &outEnd));
    ASSERT_FALSE(Hisi0173ValidateDiagScanReq(0u, 0u, 1u, 0u, 0u, 0u, &outStart, NULL));
}

static void TestDiagValidateXferReq(void) {
    // Valid 8-bit transfers across all modes 0..3
    for (uint8_t mode = 0u; mode < 4u; mode++) {
        ASSERT_TRUE(Hisi0173ValidateDiagXferReq(0u, 2u, mode, 8u, 1u, 0u));
        ASSERT_TRUE(Hisi0173ValidateDiagXferReq(1u, 2u, mode, 8u, 7u, 0u));
        ASSERT_TRUE(Hisi0173ValidateDiagXferReq(0u, 1u, mode, 8u, PLAT_SPI_MAX_XFER_BYTES, 0u));
    }

    // Valid 16-bit transfers (even lengths only)
    ASSERT_TRUE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 16u, 2u, 0u));
    ASSERT_TRUE(Hisi0173ValidateDiagXferReq(1u, 2u, 3u, 16u, 10u, 0u));
    ASSERT_TRUE(Hisi0173ValidateDiagXferReq(0u, 1u, 1u, 16u, PLAT_SPI_MAX_XFER_BYTES, 0u));

    // Reject non-zero unknown flags
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 8u, 4u, 1u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 8u, 4u, 0x80000000u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 8u, 4u, 0xFFFFFFFFu));

    // Reject invalid CS / maxCs
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 0u, 0u, 8u, 4u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(1u, 1u, 0u, 8u, 4u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(2u, 2u, 0u, 8u, 4u, 0u));

    // Reject invalid SPI mode
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 4u, 8u, 4u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0xFFu, 8u, 4u, 0u));

    // Reject invalid bitsPerWord
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 0u, 4u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 7u, 4u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 12u, 4u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 32u, 4u, 0u));

    // Reject invalid length (0 or > PLAT_SPI_MAX_XFER_BYTES)
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 8u, 0u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 16u, 0u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 8u, PLAT_SPI_MAX_XFER_BYTES + 1u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 16u, PLAT_SPI_MAX_XFER_BYTES + 2u, 0u));

    // Reject odd byte count in 16-bit mode
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 16u, 1u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 16u, 3u, 0u));
    ASSERT_FALSE(Hisi0173ValidateDiagXferReq(0u, 2u, 0u, 16u, 255u, 0u));
}

static void TestDiagAbiAlignment(void) {
    ASSERT_EQ(HISI0173_DIAG_MAX_SCAN_CS, PLAT_SPI_MAX_SCAN_CS);
    ASSERT_EQ(HISI0173_DIAG_MAX_XFER_BYTES, PLAT_SPI_MAX_XFER_BYTES);
    ASSERT_EQ(HISI0173_DIAG_MAX_CUSTOM_PROBE, PLAT_SPI_MAX_CUSTOM_PROBE);
    ASSERT_EQ(HISI0173_DIAG_JEDEC_LEN, PLAT_SPI_JEDEC_LEN);
    ASSERT_EQ(HISI0173_DIAG_FLAG_MISO_ACTIVE, PLAT_SPI_CS_FLAG_MISO_ACTIVE);
    ASSERT_EQ(HISI0173_DIAG_FLAG_JEDEC_VALID, PLAT_SPI_CS_FLAG_JEDEC_VALID);
    ASSERT_EQ(HISI0173_DIAG_FLAG_MISO_ALL_FF, PLAT_SPI_CS_FLAG_MISO_ALL_FF);
    ASSERT_EQ(HISI0173_DIAG_FLAG_MISO_ALL_00, PLAT_SPI_CS_FLAG_MISO_ALL_00);
}

int main(void) {
    RUN_TEST(TestRegisterOffsets);
    RUN_TEST(TestBaudrNominal250MHz);
    RUN_TEST(TestBaudrBoundariesAndInvalid);
    RUN_TEST(TestVersionAndFifoHelpers);
    RUN_TEST(TestCtrlr0ModesV3AndV4);
    RUN_TEST(TestSerAndGpioCsBoards);
    RUN_TEST(TestParseRealAcpiSpiDescriptor);
    RUN_TEST(TestFifoTransferPlannerOverflowSafety);
    RUN_TEST(TestIsrAndTimeoutHelpers);
    RUN_TEST(TestDiagClassifySpiProbe);
    RUN_TEST(TestDiagValidateScanReq);
    RUN_TEST(TestDiagValidateXferReq);
    RUN_TEST(TestDiagAbiAlignment);

    TEST_SUMMARY();
    return (gTestsFailed == 0) ? 0 : 1;
}
