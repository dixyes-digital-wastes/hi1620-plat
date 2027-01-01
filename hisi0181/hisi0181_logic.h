// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi0181 — Pure-C Hardware Logic for Hi1620 DW APB GPIO V1 (ACPI\HISI0181)
//
// OS-independent register definitions, pin/mask validation, strict per-pin
// read-modify-write (RMW) helpers, and interrupt configuration math.
//
// Hardware quirk (L11 GPOA / GED1):
//   ACPI GED1 (Power Button) accesses GPOA pin 9 directly via an ACPI
//   OperationRegion. All helpers below strictly preserve bits outside the
//   caller-owned pin mask (and preserve bits [31:1] of +0xFFC).

#ifndef HISI0181_LOGIC_H
#define HISI0181_LOGIC_H

#ifdef _KERNEL_MODE
#ifndef PLAT_KERNEL_STDINT_DEFINED
#define PLAT_KERNEL_STDINT_DEFINED
typedef INT8   int8_t;
typedef UINT8  uint8_t;
typedef INT16  int16_t;
typedef UINT16 uint16_t;
typedef INT32  int32_t;
typedef UINT32 uint32_t;
typedef INT64  int64_t;
typedef UINT64 uint64_t;
#ifndef _INTPTR_T_DEFINED
#define _INTPTR_T_DEFINED
typedef LONG_PTR intptr_t;
#endif
#ifndef _UINTPTR_T_DEFINED
#define _UINTPTR_T_DEFINED
typedef ULONG_PTR uintptr_t;
#endif
#ifndef _SIZE_T_DEFINED
#define _SIZE_T_DEFINED
typedef SIZE_T size_t;
#endif
#ifndef INT32_MIN
#define INT32_MIN   (-2147483647 - 1)
#endif
#ifndef INT32_MAX
#define INT32_MAX   2147483647
#endif
#ifndef UINT32_MAX
#define UINT32_MAX  0xFFFFFFFFu
#endif
#ifndef INT64_MIN
#define INT64_MIN   (-9223372036854775807LL - 1)
#endif
#ifndef INT64_MAX
#define INT64_MAX   9223372036854775807LL
#endif
#ifndef UINT64_MAX
#define UINT64_MAX  0xFFFFFFFFFFFFFFFFULL
#endif
#if !defined(__cplusplus) && !defined(bool) && !defined(__bool_true_false_are_defined) && (!defined(__STDC_VERSION__) || __STDC_VERSION__ < 202311L)
#define bool  _Bool
#define true  1
#define false 0
#define __bool_true_false_are_defined 1
#endif
#endif
#else
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#endif

// Synopsys DesignWare APB GPIO V1 (Port A, 32 pins) register offsets
#define HISI0181_REG_SWPORTA_DR         0x000u
#define HISI0181_REG_SWPORTA_DDR        0x004u
#define HISI0181_REG_INTEN              0x030u
#define HISI0181_REG_INTMASK            0x034u
#define HISI0181_REG_INTTYPE_LEVEL      0x038u
#define HISI0181_REG_INT_POLARITY       0x03Cu
#define HISI0181_REG_INTSTATUS          0x040u
#define HISI0181_REG_RAW_INTSTATUS      0x044u
#define HISI0181_REG_PORTA_DEBOUNCE     0x048u
#define HISI0181_REG_PORTA_EOI          0x04Cu
#define HISI0181_REG_EXT_PORTA          0x050u

// HiSilicon GPIO wrapper global IRQ enable register (bit 0 = global unmask)
#define HISI0181_REG_WRAPPER_IRQ_EN     0xFFCu
#define HISI0181_WRAPPER_IRQ_EN_BIT     0x00000001u

// Controller geometry and MMIO window bounds
#define HISI0181_PIN_COUNT              32u
#define HISI0181_BANK_COUNT             1u
#define HISI0181_MIN_MMIO_LENGTH        0x1000u

typedef enum _HISI0181_DIRECTION {
    Hisi0181DirectionInput = 0,
    Hisi0181DirectionOutput = 1
} HISI0181_DIRECTION;

typedef enum _HISI0181_TRIGGER_MODE {
    Hisi0181TriggerLevel = 0,
    Hisi0181TriggerEdge = 1
} HISI0181_TRIGGER_MODE;

typedef enum _HISI0181_POLARITY {
    Hisi0181PolarityActiveLow = 0,
    Hisi0181PolarityActiveHigh = 1,
    Hisi0181PolarityActiveBoth = 2
} HISI0181_POLARITY;

static inline bool Hisi0181HasSufficientMmioLength(uint64_t mmioLength) {
    return mmioLength >= (uint64_t)HISI0181_MIN_MMIO_LENGTH;
}

static inline bool Hisi0181IsValidBank(uint16_t bankId) {
    return bankId < HISI0181_BANK_COUNT;
}

static inline bool Hisi0181IsValidPin(uint16_t pin) {
    return pin < HISI0181_PIN_COUNT;
}

static inline uint32_t Hisi0181PinBit(uint16_t pin) {
    if (!Hisi0181IsValidPin(pin)) {
        return 0u;
    }
    return 1u << pin;
}

static inline bool Hisi0181IsValidMask64(uint64_t mask) {
    return (mask >> HISI0181_PIN_COUNT) == 0u;
}

static inline bool Hisi0181BuildPinMask(
    const uint16_t *pinTable,
    uint32_t pinCount,
    uint32_t *outMask
) {
    if (pinTable == NULL || outMask == NULL) {
        return false;
    }
    if (pinCount == 0u || pinCount > HISI0181_PIN_COUNT) {
        return false;
    }

    uint32_t mask = 0u;
    for (uint32_t idx = 0u; idx < pinCount; idx++) {
        uint16_t pin = pinTable[idx];
        if (!Hisi0181IsValidPin(pin)) {
            return false;
        }
        mask |= (1u << pin);
    }

    *outMask = mask;
    return true;
}

// Strict per-pin RMW: only modifies bits in setMask/clearMask; preserves all others.
static inline uint32_t Hisi0181ApplyBitMaskRmw(
    uint32_t currentVal,
    uint32_t setMask,
    uint32_t clearMask
) {
    return (currentVal & ~clearMask) | setMask;
}

static inline bool Hisi0181ValidateWriteMasks(
    uint64_t setMask,
    uint64_t clearMask
) {
    if (!Hisi0181IsValidMask64(setMask) || !Hisi0181IsValidMask64(clearMask)) {
        return false;
    }
    if ((setMask & clearMask) != 0u) {
        return false;
    }
    return true;
}

static inline bool Hisi0181ApplyOutputWrite(
    uint32_t currentDr,
    uint64_t setMask,
    uint64_t clearMask,
    uint32_t *outDr
) {
    if (outDr == NULL || !Hisi0181ValidateWriteMasks(setMask, clearMask)) {
        return false;
    }
    *outDr = Hisi0181ApplyBitMaskRmw(
        currentDr,
        (uint32_t)setMask,
        (uint32_t)clearMask
    );
    return true;
}

static inline uint32_t Hisi0181SelectReadRegisterOffset(bool writeConfiguredPins) {
    return writeConfiguredPins ? HISI0181_REG_SWPORTA_DR : HISI0181_REG_EXT_PORTA;
}

static inline uint32_t Hisi0181ApplyDirection(
    uint32_t currentDdr,
    uint32_t pinMask,
    HISI0181_DIRECTION direction
) {
    if (direction == Hisi0181DirectionOutput) {
        return Hisi0181ApplyBitMaskRmw(currentDdr, pinMask, 0u);
    }
    return Hisi0181ApplyBitMaskRmw(currentDdr, 0u, pinMask);
}

static inline uint32_t Hisi0181ApplyDebounce(
    uint32_t currentDebounce,
    uint32_t pinMask,
    uint16_t debounceTimeout
) {
    if (debounceTimeout > 0u) {
        return Hisi0181ApplyBitMaskRmw(currentDebounce, pinMask, 0u);
    }
    return Hisi0181ApplyBitMaskRmw(currentDebounce, 0u, pinMask);
}

// DW APB GPIO V1 does not support dual-edge (ActiveBoth) interrupts.
static inline bool Hisi0181ValidateInterruptConfig(
    HISI0181_TRIGGER_MODE triggerMode,
    HISI0181_POLARITY polarity
) {
    if (triggerMode != Hisi0181TriggerLevel &&
        triggerMode != Hisi0181TriggerEdge) {
        return false;
    }
    if (polarity != Hisi0181PolarityActiveLow &&
        polarity != Hisi0181PolarityActiveHigh) {
        return false;
    }
    return true;
}

static inline uint32_t Hisi0181ApplyIntTypeLevel(
    uint32_t currentType,
    uint16_t pin,
    HISI0181_TRIGGER_MODE triggerMode
) {
    uint32_t bit = Hisi0181PinBit(pin);
    if (triggerMode == Hisi0181TriggerEdge) {
        return Hisi0181ApplyBitMaskRmw(currentType, bit, 0u);
    }
    return Hisi0181ApplyBitMaskRmw(currentType, 0u, bit);
}

static inline uint32_t Hisi0181ApplyIntPolarity(
    uint32_t currentPolarity,
    uint16_t pin,
    HISI0181_POLARITY polarity
) {
    uint32_t bit = Hisi0181PinBit(pin);
    if (polarity == Hisi0181PolarityActiveHigh) {
        return Hisi0181ApplyBitMaskRmw(currentPolarity, bit, 0u);
    }
    return Hisi0181ApplyBitMaskRmw(currentPolarity, 0u, bit);
}

static inline uint32_t Hisi0181ApplyIntEnable(
    uint32_t currentIntEn,
    uint32_t pinMask,
    bool enable
) {
    if (enable) {
        return Hisi0181ApplyBitMaskRmw(currentIntEn, pinMask, 0u);
    }
    return Hisi0181ApplyBitMaskRmw(currentIntEn, 0u, pinMask);
}

// DW APB GPIO V1 INTMASK: 1 = masked, 0 = unmasked.
static inline uint32_t Hisi0181ApplyIntMask(
    uint32_t currentIntMask,
    uint32_t pinMask,
    bool mask
) {
    if (mask) {
        return Hisi0181ApplyBitMaskRmw(currentIntMask, pinMask, 0u);
    }
    return Hisi0181ApplyBitMaskRmw(currentIntMask, 0u, pinMask);
}

// HiSilicon wrapper +0xFFC: set bit 0 to unmask IRQ out of wrapper, preserving [31:1].
static inline uint32_t Hisi0181ApplyWrapperIrqEnable(uint32_t currentWrapperVal) {
    return currentWrapperVal | HISI0181_WRAPPER_IRQ_EN_BIT;
}

static inline uint32_t Hisi0181UpdateEdgeMask(
    uint32_t currentEdgeMask,
    uint16_t pin,
    HISI0181_TRIGGER_MODE triggerMode
) {
    uint32_t bit = Hisi0181PinBit(pin);
    if (triggerMode == Hisi0181TriggerEdge) {
        return Hisi0181ApplyBitMaskRmw(currentEdgeMask, bit, 0u);
    }
    return Hisi0181ApplyBitMaskRmw(currentEdgeMask, 0u, bit);
}

// Only report active interrupts that are also enabled by GpioClx (isolates GED1).
static inline uint64_t Hisi0181ComputeActiveInterrupts(
    uint32_t intStatus,
    uint64_t enabledMask
) {
    return (uint64_t)(intStatus & (uint32_t)(enabledMask & 0xFFFFFFFFu));
}

// Compute PORTA_EOI write value: only clear edge-configured owned pins.
static inline bool Hisi0181ComputeEoiMask(
    uint64_t clearActiveMask,
    uint32_t edgeInterruptMask,
    uint32_t *outEoiMask
) {
    if (outEoiMask == NULL || !Hisi0181IsValidMask64(clearActiveMask)) {
        return false;
    }
    *outEoiMask = (uint32_t)clearActiveMask & edgeInterruptMask;
    return true;
}

#endif // HISI0181_LOGIC_H
