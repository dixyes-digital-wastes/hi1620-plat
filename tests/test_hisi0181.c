// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Unit tests for hisi0181 pure-C hardware logic (hisi0181/hisi0181_logic.h).

#include "test_framework.h"
#include "../hisi0181/hisi0181_logic.h"

static void TestRegisterOffsetsAndGeometry(void) {
    ASSERT_EQ(HISI0181_REG_SWPORTA_DR, 0x000u);
    ASSERT_EQ(HISI0181_REG_SWPORTA_DDR, 0x004u);
    ASSERT_EQ(HISI0181_REG_INTEN, 0x030u);
    ASSERT_EQ(HISI0181_REG_INTMASK, 0x034u);
    ASSERT_EQ(HISI0181_REG_INTTYPE_LEVEL, 0x038u);
    ASSERT_EQ(HISI0181_REG_INT_POLARITY, 0x03Cu);
    ASSERT_EQ(HISI0181_REG_INTSTATUS, 0x040u);
    ASSERT_EQ(HISI0181_REG_RAW_INTSTATUS, 0x044u);
    ASSERT_EQ(HISI0181_REG_PORTA_DEBOUNCE, 0x048u);
    ASSERT_EQ(HISI0181_REG_PORTA_EOI, 0x04Cu);
    ASSERT_EQ(HISI0181_REG_EXT_PORTA, 0x050u);
    ASSERT_EQ(HISI0181_REG_WRAPPER_IRQ_EN, 0xFFCu);
    ASSERT_EQ(HISI0181_WRAPPER_IRQ_EN_BIT, 0x00000001u);

    ASSERT_EQ(HISI0181_PIN_COUNT, 32u);
    ASSERT_EQ(HISI0181_BANK_COUNT, 1u);

    ASSERT_FALSE(Hisi0181HasSufficientMmioLength(0u));
    ASSERT_FALSE(Hisi0181HasSufficientMmioLength(0xFFCu));
    ASSERT_FALSE(Hisi0181HasSufficientMmioLength(0xFFFu));
    ASSERT_TRUE(Hisi0181HasSufficientMmioLength(0x1000u));
    ASSERT_TRUE(Hisi0181HasSufficientMmioLength(0x10000u));
}

static void TestBankAndPinRangeValidation(void) {
    ASSERT_TRUE(Hisi0181IsValidBank(0u));
    ASSERT_FALSE(Hisi0181IsValidBank(1u));
    ASSERT_FALSE(Hisi0181IsValidBank(0xFFFFu));

    ASSERT_TRUE(Hisi0181IsValidPin(0u));
    ASSERT_TRUE(Hisi0181IsValidPin(6u));
    ASSERT_TRUE(Hisi0181IsValidPin(9u));
    ASSERT_TRUE(Hisi0181IsValidPin(31u));
    ASSERT_FALSE(Hisi0181IsValidPin(32u));
    ASSERT_FALSE(Hisi0181IsValidPin(63u));
    ASSERT_FALSE(Hisi0181IsValidPin(0xFFFFu));

    ASSERT_EQ(Hisi0181PinBit(0u), 0x00000001u);
    ASSERT_EQ(Hisi0181PinBit(6u), 0x00000040u);
    ASSERT_EQ(Hisi0181PinBit(9u), 0x00000200u);
    ASSERT_EQ(Hisi0181PinBit(31u), 0x80000000u);
    ASSERT_EQ(Hisi0181PinBit(32u), 0x00000000u);
    ASSERT_EQ(Hisi0181PinBit(100u), 0x00000000u);

    ASSERT_TRUE(Hisi0181IsValidMask64(0ULL));
    ASSERT_TRUE(Hisi0181IsValidMask64(0x00000000FFFFFFFFULL));
    ASSERT_FALSE(Hisi0181IsValidMask64(0x0000000100000000ULL));
    ASSERT_FALSE(Hisi0181IsValidMask64(0xFFFFFFFFFFFFFFFFULL));
}

static void TestBuildPinMask(void) {
    uint32_t mask = 0xDEADBEEFu;

    // Single pin (SPI0 CS0 on GPO0 pin 6)
    const uint16_t singlePin[1] = { 6u };
    ASSERT_TRUE(Hisi0181BuildPinMask(singlePin, 1u, &mask));
    ASSERT_EQ(mask, 1u << 6u);

    // Multi-pin (pins 0, 6, 15, 31)
    const uint16_t multiPins[4] = { 0u, 6u, 15u, 31u };
    ASSERT_TRUE(Hisi0181BuildPinMask(multiPins, 4u, &mask));
    ASSERT_EQ(mask, (1u << 0u) | (1u << 6u) | (1u << 15u) | (1u << 31u));

    // All 32 pins
    uint16_t allPins[32];
    for (uint16_t i = 0u; i < 32u; i++) {
        allPins[i] = i;
    }
    ASSERT_TRUE(Hisi0181BuildPinMask(allPins, 32u, &mask));
    ASSERT_EQ(mask, 0xFFFFFFFFu);

    // Error cases
    ASSERT_FALSE(Hisi0181BuildPinMask(NULL, 1u, &mask));
    ASSERT_FALSE(Hisi0181BuildPinMask(singlePin, 1u, NULL));
    ASSERT_FALSE(Hisi0181BuildPinMask(singlePin, 0u, &mask));
    ASSERT_FALSE(Hisi0181BuildPinMask(allPins, 33u, &mask));

    const uint16_t badPinTable[3] = { 1u, 32u, 5u };
    mask = 0xCAFEBABEu;
    ASSERT_FALSE(Hisi0181BuildPinMask(badPinTable, 3u, &mask));
    ASSERT_EQ(mask, 0xCAFEBABEu);
}

static void TestOutputWriteMasksAndReadSelection(void) {
    uint32_t outDr = 0u;

    // Preserves unowned pin 9 (GED1) and pin 0 while setting pin 6 and clearing pin 15
    uint32_t curDr = (1u << 0u) | (1u << 9u) | (1u << 15u);
    ASSERT_TRUE(Hisi0181ApplyOutputWrite(curDr, 1ULL << 6u, 1ULL << 15u, &outDr));
    ASSERT_EQ(outDr, (1u << 0u) | (1u << 6u) | (1u << 9u));

    // Set bit 31 only
    ASSERT_TRUE(Hisi0181ApplyOutputWrite(0x00000200u, 1ULL << 31u, 0ULL, &outDr));
    ASSERT_EQ(outDr, 0x80000200u);

    // Clear bit 31 only
    ASSERT_TRUE(Hisi0181ApplyOutputWrite(0x80000200u, 0ULL, 1ULL << 31u, &outDr));
    ASSERT_EQ(outDr, 0x00000200u);

    // No-op write
    ASSERT_TRUE(Hisi0181ApplyOutputWrite(0x12345678u, 0ULL, 0ULL, &outDr));
    ASSERT_EQ(outDr, 0x12345678u);

    // Reject overlapping set/clear bits
    ASSERT_FALSE(Hisi0181ValidateWriteMasks(1ULL << 6u, 1ULL << 6u));
    ASSERT_FALSE(Hisi0181ApplyOutputWrite(curDr, 1ULL << 6u, 1ULL << 6u, &outDr));

    // Reject upper-32 bits
    ASSERT_FALSE(Hisi0181ApplyOutputWrite(curDr, 1ULL << 32u, 0ULL, &outDr));
    ASSERT_FALSE(Hisi0181ApplyOutputWrite(curDr, 0ULL, 1ULL << 32u, &outDr));

    // Reject NULL output
    ASSERT_FALSE(Hisi0181ApplyOutputWrite(curDr, 1ULL << 6u, 0ULL, NULL));

    // Read register selection: output latch vs external pin state
    ASSERT_EQ(Hisi0181SelectReadRegisterOffset(false), HISI0181_REG_EXT_PORTA);
    ASSERT_EQ(Hisi0181SelectReadRegisterOffset(true), HISI0181_REG_SWPORTA_DR);
}

static void TestDirectionAndDebouncePreserveUnownedPins(void) {
    // GED1 owns pin 9 (bit 9); pre-populate bit 9 and bit 20
    uint32_t ddr = (1u << 9u) | (1u << 20u);

    // Set pins 6 and 18 as outputs -> bits 9 & 20 must remain untouched
    ddr = Hisi0181ApplyDirection(ddr, (1u << 6u) | (1u << 18u), Hisi0181DirectionOutput);
    ASSERT_EQ(ddr, (1u << 6u) | (1u << 9u) | (1u << 18u) | (1u << 20u));

    // Return pin 6 to input -> bits 9, 18, 20 untouched
    ddr = Hisi0181ApplyDirection(ddr, 1u << 6u, Hisi0181DirectionInput);
    ASSERT_EQ(ddr, (1u << 9u) | (1u << 18u) | (1u << 20u));

    // Debounce: GED1 pin 9 has debounce enabled
    uint32_t debounce = 1u << 9u;
    debounce = Hisi0181ApplyDebounce(debounce, 1u << 15u, 500u); // 5.00 ms
    ASSERT_EQ(debounce, (1u << 9u) | (1u << 15u));

    debounce = Hisi0181ApplyDebounce(debounce, 1u << 18u, 1u);   // 0.01 ms
    ASSERT_EQ(debounce, (1u << 9u) | (1u << 15u) | (1u << 18u));

    // Disable debounce on pin 15 only -> pin 9 and pin 18 untouched
    debounce = Hisi0181ApplyDebounce(debounce, 1u << 15u, 0u);
    ASSERT_EQ(debounce, (1u << 9u) | (1u << 18u));
}

static void TestInterruptValidationAndEncoding(void) {
    // Supported combinations
    ASSERT_TRUE(Hisi0181ValidateInterruptConfig(Hisi0181TriggerLevel, Hisi0181PolarityActiveLow));
    ASSERT_TRUE(Hisi0181ValidateInterruptConfig(Hisi0181TriggerLevel, Hisi0181PolarityActiveHigh));
    ASSERT_TRUE(Hisi0181ValidateInterruptConfig(Hisi0181TriggerEdge, Hisi0181PolarityActiveLow));
    ASSERT_TRUE(Hisi0181ValidateInterruptConfig(Hisi0181TriggerEdge, Hisi0181PolarityActiveHigh));

    // ActiveBoth must be rejected cleanly
    ASSERT_FALSE(Hisi0181ValidateInterruptConfig(Hisi0181TriggerEdge, Hisi0181PolarityActiveBoth));
    ASSERT_FALSE(Hisi0181ValidateInterruptConfig(Hisi0181TriggerLevel, Hisi0181PolarityActiveBoth));

    // Invalid enum values rejected
    ASSERT_FALSE(Hisi0181ValidateInterruptConfig((HISI0181_TRIGGER_MODE)99, Hisi0181PolarityActiveHigh));
    ASSERT_FALSE(Hisi0181ValidateInterruptConfig(Hisi0181TriggerEdge, (HISI0181_POLARITY)99));

    // Register encoding preserving GED1 pin 9 (suppose pin 9 is Edge + ActiveHigh)
    uint32_t intType = 1u << 9u;
    uint32_t intPol = 1u << 9u;
    uint32_t edgeMask = 0u;

    // Pin 15: Edge + ActiveLow (falling edge)
    intType = Hisi0181ApplyIntTypeLevel(intType, 15u, Hisi0181TriggerEdge);
    intPol = Hisi0181ApplyIntPolarity(intPol, 15u, Hisi0181PolarityActiveLow);
    edgeMask = Hisi0181UpdateEdgeMask(edgeMask, 15u, Hisi0181TriggerEdge);
    ASSERT_EQ(intType, (1u << 9u) | (1u << 15u));
    ASSERT_EQ(intPol, 1u << 9u);
    ASSERT_EQ(edgeMask, 1u << 15u);

    // Pin 18: Level + ActiveHigh
    intType = Hisi0181ApplyIntTypeLevel(intType, 18u, Hisi0181TriggerLevel);
    intPol = Hisi0181ApplyIntPolarity(intPol, 18u, Hisi0181PolarityActiveHigh);
    edgeMask = Hisi0181UpdateEdgeMask(edgeMask, 18u, Hisi0181TriggerLevel);
    ASSERT_EQ(intType, (1u << 9u) | (1u << 15u));
    ASSERT_EQ(intPol, (1u << 9u) | (1u << 18u));
    ASSERT_EQ(edgeMask, 1u << 15u);

    // Reconfigure pin 15 to Level + ActiveHigh
    intType = Hisi0181ApplyIntTypeLevel(intType, 15u, Hisi0181TriggerLevel);
    intPol = Hisi0181ApplyIntPolarity(intPol, 15u, Hisi0181PolarityActiveHigh);
    edgeMask = Hisi0181UpdateEdgeMask(edgeMask, 15u, Hisi0181TriggerLevel);
    ASSERT_EQ(intType, 1u << 9u);
    ASSERT_EQ(intPol, (1u << 9u) | (1u << 15u) | (1u << 18u));
    ASSERT_EQ(edgeMask, 0u);

    // Out-of-range pin leaves registers unchanged
    ASSERT_EQ(Hisi0181ApplyIntTypeLevel(intType, 32u, Hisi0181TriggerEdge), intType);
    ASSERT_EQ(Hisi0181ApplyIntPolarity(intPol, 32u, Hisi0181PolarityActiveLow), intPol);
    ASSERT_EQ(Hisi0181UpdateEdgeMask(edgeMask, 32u, Hisi0181TriggerEdge), edgeMask);
}

static void TestIntEnableMaskAndWrapperIrqEn(void) {
    // GED1 owns pin 9: enabled in INTEN, unmasked (0) in INTMASK
    uint32_t intEn = 1u << 9u;
    uint32_t intMask = 0xFFFFFDFFu; // bit 9 = 0 (unmasked), all others masked

    // Enable & unmask pin 18
    intEn = Hisi0181ApplyIntEnable(intEn, 1u << 18u, true);
    intMask = Hisi0181ApplyIntMask(intMask, 1u << 18u, false);
    ASSERT_EQ(intEn, (1u << 9u) | (1u << 18u));
    ASSERT_EQ(intMask, 0xFFFBFDFFu);

    // Mask pin 18 -> bit 18 becomes 1, bit 9 stays 0
    intMask = Hisi0181ApplyIntMask(intMask, 1u << 18u, true);
    ASSERT_EQ(intMask, 0xFFFFFDFFu);

    // Disable pin 18 -> bit 9 remains enabled
    intEn = Hisi0181ApplyIntEnable(intEn, 1u << 18u, false);
    ASSERT_EQ(intEn, 1u << 9u);

    // HiSilicon +0xFFC wrapper global IRQ unmask preserves bits [31:1]
    ASSERT_EQ(Hisi0181ApplyWrapperIrqEnable(0x00000000u), 0x00000001u);
    ASSERT_EQ(Hisi0181ApplyWrapperIrqEnable(0xA5A5A5A0u), 0xA5A5A5A1u);
    ASSERT_EQ(Hisi0181ApplyWrapperIrqEnable(0xFFFFFFFEu), 0xFFFFFFFFu);
    ASSERT_EQ(Hisi0181ApplyWrapperIrqEnable(0x12345679u), 0x12345679u);
}

static void TestActiveInterruptFilteringAndEdgeOnlyEoi(void) {
    // INTSTATUS reports GED1 pin 9 + owned pins 15 (edge) and 18 (level)
    uint32_t intStatus = (1u << 9u) | (1u << 15u) | (1u << 18u);
    uint64_t gpioclxEnabled = (1ULL << 15u) | (1ULL << 18u);

    // Must filter out GED1 pin 9
    uint64_t active = Hisi0181ComputeActiveInterrupts(intStatus, gpioclxEnabled);
    ASSERT_U64_EQ(active, (1ULL << 15u) | (1ULL << 18u));

    // Upper 32 bits in enabledMask ignored safely
    active = Hisi0181ComputeActiveInterrupts(intStatus, 0xFFFFFFFF00000000ULL | (1ULL << 15u));
    ASSERT_U64_EQ(active, 1ULL << 15u);

    // EOI clearing: only edge-configured owned pins (pin 15) should be cleared,
    // never level-triggered pin 18 or unowned GED1 pin 9!
    uint32_t edgeMask = 1u << 15u;
    uint32_t eoiMask = 0xDEADBEEFu;

    ASSERT_TRUE(Hisi0181ComputeEoiMask((1ULL << 15u) | (1ULL << 18u), edgeMask, &eoiMask));
    ASSERT_EQ(eoiMask, 1u << 15u);

    // Clearing only level pin produces 0 (no PORTA_EOI write needed)
    ASSERT_TRUE(Hisi0181ComputeEoiMask(1ULL << 18u, edgeMask, &eoiMask));
    ASSERT_EQ(eoiMask, 0u);

    // Attempting to clear GED1 pin 9 produces 0 because it is not in edgeMask
    ASSERT_TRUE(Hisi0181ComputeEoiMask(1ULL << 9u, edgeMask, &eoiMask));
    ASSERT_EQ(eoiMask, 0u);

    // Reject upper-32 bits or NULL output
    ASSERT_FALSE(Hisi0181ComputeEoiMask(1ULL << 32u, edgeMask, &eoiMask));
    ASSERT_FALSE(Hisi0181ComputeEoiMask(1ULL << 15u, edgeMask, NULL));
}

static void TestGed1EndToEndCoexistenceSimulation(void) {
    // Simulated GPOA register bank with GED1 actively owning pin 9:
    //   pin 9: input (DDR[9]=0), DR[9]=1, INTEN[9]=1, INTMASK[9]=0,
    //   INTTYPE_LEVEL[9]=0 (level), INT_POLARITY[9]=0 (active-low),
    //   PORTA_DEBOUNCE[9]=1, wrapper +0xFFC = 0xDEAD0000 (bit 0 initially 0).
    uint32_t regDr = 1u << 9u;
    uint32_t regDdr = 0u;
    uint32_t regIntEn = 1u << 9u;
    uint32_t regIntMask = ~(1u << 9u);
    uint32_t regIntType = 0u;
    uint32_t regIntPol = 0u;
    uint32_t regDebounce = 1u << 9u;
    uint32_t regWrapper = 0xDEAD0000u;
    uint32_t edgeMask = 0u;
    const uint32_t ged1Bit = 1u << 9u;

    // 1. Connect SPI0 CS0 on pin 6 as output and toggle it high -> low -> high
    uint16_t csPins[1] = { 6u };
    uint32_t csMask = 0u;
    ASSERT_TRUE(Hisi0181BuildPinMask(csPins, 1u, &csMask));
    regDdr = Hisi0181ApplyDirection(regDdr, csMask, Hisi0181DirectionOutput);
    ASSERT_TRUE(Hisi0181ApplyOutputWrite(regDr, csMask, 0ULL, &regDr));
    ASSERT_EQ(regDr & csMask, csMask);
    ASSERT_TRUE(Hisi0181ApplyOutputWrite(regDr, 0ULL, csMask, &regDr));
    ASSERT_EQ(regDr & csMask, 0u);

    // 2. Enable edge/falling IRQ on pin 15 with debounce (e.g., UART GpioInt)
    const uint16_t irqPin = 15u;
    const uint32_t irqBit = Hisi0181PinBit(irqPin);
    ASSERT_TRUE(Hisi0181ValidateInterruptConfig(Hisi0181TriggerEdge, Hisi0181PolarityActiveLow));
    regIntMask = Hisi0181ApplyIntMask(regIntMask, irqBit, true);
    regIntEn = Hisi0181ApplyIntEnable(regIntEn, irqBit, false);
    regDdr = Hisi0181ApplyDirection(regDdr, irqBit, Hisi0181DirectionInput);
    regIntType = Hisi0181ApplyIntTypeLevel(regIntType, irqPin, Hisi0181TriggerEdge);
    regIntPol = Hisi0181ApplyIntPolarity(regIntPol, irqPin, Hisi0181PolarityActiveLow);
    regDebounce = Hisi0181ApplyDebounce(regDebounce, irqBit, 200u);
    edgeMask = Hisi0181UpdateEdgeMask(edgeMask, irqPin, Hisi0181TriggerEdge);
    regWrapper = Hisi0181ApplyWrapperIrqEnable(regWrapper);
    regIntMask = Hisi0181ApplyIntMask(regIntMask, irqBit, false);
    regIntEn = Hisi0181ApplyIntEnable(regIntEn, irqBit, true);

    // 3. Fire both GED1 pin 9 and pin 15 simultaneously in INTSTATUS
    uint32_t intStatus = ged1Bit | irqBit;
    uint64_t active = Hisi0181ComputeActiveInterrupts(intStatus, (uint64_t)irqBit);
    ASSERT_U64_EQ(active, (uint64_t)irqBit);

    uint32_t eoi = 0u;
    ASSERT_TRUE(Hisi0181ComputeEoiMask(active, edgeMask, &eoi));
    ASSERT_EQ(eoi, irqBit);

    // 4. Disable pin 15 and disconnect pin 6
    regIntEn = Hisi0181ApplyIntEnable(regIntEn, irqBit, false);
    regIntMask = Hisi0181ApplyIntMask(regIntMask, irqBit, true);
    regDebounce = Hisi0181ApplyDebounce(regDebounce, irqBit, 0u);
    edgeMask = Hisi0181UpdateEdgeMask(edgeMask, irqPin, Hisi0181TriggerLevel);
    regDdr = Hisi0181ApplyDirection(regDdr, csMask, Hisi0181DirectionInput);

    // 5. Verify GED1 pin 9 bits and wrapper upper bits [31:1] were NEVER disturbed!
    ASSERT_EQ(regDr & ged1Bit, ged1Bit);
    ASSERT_EQ(regDdr & ged1Bit, 0u);
    ASSERT_EQ(regIntEn & ged1Bit, ged1Bit);
    ASSERT_EQ(regIntMask & ged1Bit, 0u);
    ASSERT_EQ(regIntType & ged1Bit, 0u);
    ASSERT_EQ(regIntPol & ged1Bit, 0u);
    ASSERT_EQ(regDebounce & ged1Bit, ged1Bit);
    ASSERT_EQ(regWrapper, 0xDEAD0001u);
    ASSERT_EQ(edgeMask, 0u);
}

int main(void) {
    RUN_TEST(TestRegisterOffsetsAndGeometry);
    RUN_TEST(TestBankAndPinRangeValidation);
    RUN_TEST(TestBuildPinMask);
    RUN_TEST(TestOutputWriteMasksAndReadSelection);
    RUN_TEST(TestDirectionAndDebouncePreserveUnownedPins);
    RUN_TEST(TestInterruptValidationAndEncoding);
    RUN_TEST(TestIntEnableMaskAndWrapperIrqEn);
    RUN_TEST(TestActiveInterruptFilteringAndEdgeOnlyEoi);
    RUN_TEST(TestGed1EndToEndCoexistenceSimulation);
    TEST_SUMMARY();
    return gTestsFailed ? 1 : 0;
}
