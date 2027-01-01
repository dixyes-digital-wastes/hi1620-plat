// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi0173_logic.h — Pure-C hardware logic for Hi1620 Synopsys DW APB SSI (HISI0173)
//
// OS-independent register definitions, clock divider math, CTRLR0 encoding
// (v3 DFS and v4 DFS_32), ACPI SPI descriptor parsing, GPIO CS resolution
// (including S10 / old S10 / L11 num-cs quirk), and overflow-safe FIFO
// transfer planning.

#ifndef HISI0173_LOGIC_H
#define HISI0173_LOGIC_H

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

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Synopsys DW APB SSI Register Map (32-bit MMIO registers)
// ---------------------------------------------------------------------------
#define DW_SSI_REG_CTRLR0          0x00u
#define DW_SSI_REG_CTRLR1          0x04u
#define DW_SSI_REG_SSIENR          0x08u
#define DW_SSI_REG_MWCR            0x0Cu
#define DW_SSI_REG_SER             0x10u
#define DW_SSI_REG_BAUDR           0x14u
#define DW_SSI_REG_TXFTLR          0x18u
#define DW_SSI_REG_RXFTLR          0x1Cu
#define DW_SSI_REG_TXFLR           0x20u
#define DW_SSI_REG_RXFLR           0x24u
#define DW_SSI_REG_SR              0x28u
#define DW_SSI_REG_IMR             0x2Cu
#define DW_SSI_REG_ISR             0x30u
#define DW_SSI_REG_RISR            0x34u
#define DW_SSI_REG_TXOICR          0x38u
#define DW_SSI_REG_RXOICR          0x3Cu
#define DW_SSI_REG_RXUICR          0x40u
#define DW_SSI_REG_MSTICR          0x44u
#define DW_SSI_REG_ICR             0x48u
#define DW_SSI_REG_DMACR           0x4Cu
#define DW_SSI_REG_DMATDLR         0x50u
#define DW_SSI_REG_DMARDLR         0x54u
#define DW_SSI_REG_IDR             0x58u
#define DW_SSI_REG_SSI_VERSION_ID  0x5Cu
#define DW_SSI_REG_DR0             0x60u

#define HISI0173_MIN_MMIO_LENGTH   0x100u

// ---------------------------------------------------------------------------
// Controller Constants
// ---------------------------------------------------------------------------
#define HISI0173_DEFAULT_CLK_HZ         250000000u
#define HISI0173_MIN_BAUDR              2u
#define HISI0173_MAX_BAUDR              65534u
#define HISI0173_MAX_GPIO_CS            8u
#define HISI0173_MIN_FIFO_DEPTH         2u
#define HISI0173_FALLBACK_FIFO_DEPTH    16u
#define HISI0173_MAX_FIFO_DEPTH         256u
#define HISI0173_MAX_CTRLR1_NDF         0xFFFFu

// DW APB SSI v4.00a ("400*") and newer place frame size in DFS_32 [20:16].
#define DW_SSI_VER_DFS32_MIN            0x3430302Au

// ---------------------------------------------------------------------------
// CTRLR0 Bit Definitions
// ---------------------------------------------------------------------------
#define DW_SSI_CTRLR0_DFS_MASK          0x0000000Fu
#define DW_SSI_CTRLR0_FRF_SHIFT         4u
#define DW_SSI_CTRLR0_FRF_MOTOROLA      (0u << DW_SSI_CTRLR0_FRF_SHIFT)
#define DW_SSI_CTRLR0_SCPH              (1u << 6)
#define DW_SSI_CTRLR0_SCPOL             (1u << 7)
#define DW_SSI_CTRLR0_TMOD_SHIFT        8u
#define DW_SSI_CTRLR0_TMOD_MASK         (3u << DW_SSI_CTRLR0_TMOD_SHIFT)
#define DW_SSI_CTRLR0_SRL               (1u << 11)
#define DW_SSI_CTRLR0_DFS32_SHIFT       16u
#define DW_SSI_CTRLR0_DFS32_MASK        (0x1Fu << DW_SSI_CTRLR0_DFS32_SHIFT)

#define DW_SSI_TMOD_TX_AND_RX           0u
#define DW_SSI_TMOD_TX_ONLY             1u
#define DW_SSI_TMOD_RX_ONLY             2u
#define DW_SSI_TMOD_EEPROM_READ         3u

// ---------------------------------------------------------------------------
// SSIENR / SR / IMR / ISR Bit Definitions
// ---------------------------------------------------------------------------
#define DW_SSI_SSIENR_DISABLE           0u
#define DW_SSI_SSIENR_ENABLE            1u

#define DW_SSI_SR_BUSY                  (1u << 0)
#define DW_SSI_SR_TFNF                  (1u << 1)
#define DW_SSI_SR_TFE                   (1u << 2)
#define DW_SSI_SR_RFNE                  (1u << 3)
#define DW_SSI_SR_RFF                   (1u << 4)
#define DW_SSI_SR_TXE                   (1u << 5)
#define DW_SSI_SR_DCOL                  (1u << 6)

#define DW_SSI_INT_TXEI                 (1u << 0)
#define DW_SSI_INT_TXOI                 (1u << 1)
#define DW_SSI_INT_RXUI                 (1u << 2)
#define DW_SSI_INT_RXOI                 (1u << 3)
#define DW_SSI_INT_RXFI                 (1u << 4)
#define DW_SSI_INT_MSTI                 (1u << 5)
#define DW_SSI_INT_ALL_MASK             0x3Fu
#define DW_SSI_INT_ERR_MASK             (DW_SSI_INT_TXOI | DW_SSI_INT_RXUI | DW_SSI_INT_RXOI)

// ---------------------------------------------------------------------------
// ACPI SPI Serial Bus Descriptor Constants (ACPI 6.x Section 6.4.3.8.2.2)
// ---------------------------------------------------------------------------
#define HISI0173_ACPI_TAG_SERIAL_BUS    0x8Eu
#define HISI0173_ACPI_BUS_TYPE_SPI      0x02u
#define HISI0173_ACPI_TYPE_DATA_MIN     9u
#define HISI0173_ACPI_DESC_MIN_LEN      21u

#define HISI0173_ACPI_FLAG_THREE_WIRE   0x0001u
#define HISI0173_ACPI_FLAG_CS_HIGH      0x0002u

// ---------------------------------------------------------------------------
// Data Types
// ---------------------------------------------------------------------------
typedef enum _HISI0173_CS_MODE {
    HISI0173_CS_INVALID = 0,
    HISI0173_CS_GPIO    = 1,
    HISI0173_CS_NATIVE  = 2
} HISI0173_CS_MODE;

typedef struct _HISI0173_CS_RESOLUTION {
    HISI0173_CS_MODE mode;
    uint16_t gpioIndex;
    uint32_t serMask;
    bool valid;
} HISI0173_CS_RESOLUTION;

typedef struct _HISI0173_TARGET_CONFIG {
    uint32_t connectionSpeedHz;
    uint8_t dataBitLength;
    uint8_t clockPhase;
    uint8_t clockPolarity;
    uint16_t deviceSelection;
    bool csActiveHigh;
    bool threeWire;
} HISI0173_TARGET_CONFIG;

typedef struct _HISI0173_XFER_STATE {
    size_t totalFrames;
    size_t txFrames;
    size_t rxFrames;
    size_t txIssued;
    size_t rxCompleted;
    uint32_t fifoDepth;
    uint8_t bytesPerFrame;
} HISI0173_XFER_STATE;

typedef struct _HISI0173_ISR_INFO {
    bool hasInterrupt;
    bool hasError;
    bool rxReady;
    bool txEmpty;
    bool needsIcrClear;
} HISI0173_ISR_INFO;

// ---------------------------------------------------------------------------
// Version & FIFO Depth Helpers
// ---------------------------------------------------------------------------
static inline bool Hisi0173VersionUsesDfs32(uint32_t ssiVersionId) {
    if (ssiVersionId == 0u || ssiVersionId == 0xFFFFFFFFu) {
        return false;
    }
    return ssiVersionId >= DW_SSI_VER_DFS32_MIN;
}

static inline bool Hisi0173DetectDfs32(
    uint32_t ssiVersionId,
    uint32_t ctrlr0ProbeReadback
) {
    if (Hisi0173VersionUsesDfs32(ssiVersionId)) {
        return true;
    }
    return (ctrlr0ProbeReadback & DW_SSI_CTRLR0_DFS32_MASK) != 0u;
}

static inline uint32_t Hisi0173SanitizeFifoDepth(uint32_t probedDepth) {
    if (probedDepth < HISI0173_MIN_FIFO_DEPTH) {
        return HISI0173_FALLBACK_FIFO_DEPTH;
    }
    if (probedDepth > HISI0173_MAX_FIFO_DEPTH) {
        return HISI0173_MAX_FIFO_DEPTH;
    }
    return probedDepth;
}

// ---------------------------------------------------------------------------
// BAUDR Clock Divider Calculation
// ---------------------------------------------------------------------------
// Returns the smallest even divisor in [2..65534] such that:
//   srcClkHz / baudr <= targetHz
// Safely clamps targetHz == 0 to max divisor (slowest clock) and
// targetHz >= srcClkHz / 2 to min divisor 2.
static inline uint32_t Hisi0173ComputeBaudr(
    uint32_t srcClkHz,
    uint32_t targetHz
) {
    if (srcClkHz == 0u || targetHz == 0u) {
        return HISI0173_MAX_BAUDR;
    }

    uint64_t div = ((uint64_t)srcClkHz + (uint64_t)targetHz - 1u) / (uint64_t)targetHz;
    if (div < (uint64_t)HISI0173_MIN_BAUDR) {
        div = (uint64_t)HISI0173_MIN_BAUDR;
    }
    if ((div & 1u) != 0u) {
        div += 1u;
    }
    if (div > (uint64_t)HISI0173_MAX_BAUDR) {
        div = (uint64_t)HISI0173_MAX_BAUDR;
    }
    return (uint32_t)div;
}

static inline uint32_t Hisi0173EffectiveClockHz(
    uint32_t srcClkHz,
    uint32_t baudr
) {
    if (baudr < HISI0173_MIN_BAUDR || (baudr & 1u) != 0u) {
        return 0u;
    }
    return srcClkHz / baudr;
}

// ---------------------------------------------------------------------------
// CTRLR0 / CTRLR1 / SER Encoding
// ---------------------------------------------------------------------------
static inline uint8_t Hisi0173ModeFromPolPhase(
    uint8_t clockPolarity,
    uint8_t clockPhase
) {
    return (uint8_t)(((clockPolarity & 1u) << 1) | (clockPhase & 1u));
}

static inline bool Hisi0173PolPhaseFromMode(
    uint8_t spiMode,
    uint8_t *outPolarity,
    uint8_t *outPhase
) {
    if (spiMode > 3u || outPolarity == NULL || outPhase == NULL) {
        return false;
    }
    *outPolarity = (uint8_t)((spiMode >> 1) & 1u);
    *outPhase = (uint8_t)(spiMode & 1u);
    return true;
}

static inline bool Hisi0173BuildCtrlr0(
    uint8_t dataBitLength,
    uint8_t clockPolarity,
    uint8_t clockPhase,
    uint8_t tmod,
    bool useDfs32,
    uint32_t *outCtrlr0
) {
    if (outCtrlr0 == NULL) {
        return false;
    }
    if (dataBitLength != 8u && dataBitLength != 16u) {
        return false;
    }
    if (clockPolarity > 1u || clockPhase > 1u || tmod > DW_SSI_TMOD_EEPROM_READ) {
        return false;
    }

    uint32_t dfsField = (uint32_t)(dataBitLength - 1u);
    uint32_t reg = DW_SSI_CTRLR0_FRF_MOTOROLA;

    if (useDfs32) {
        reg |= (dfsField << DW_SSI_CTRLR0_DFS32_SHIFT) & DW_SSI_CTRLR0_DFS32_MASK;
    } else {
        reg |= dfsField & DW_SSI_CTRLR0_DFS_MASK;
    }

    if (clockPhase != 0u) {
        reg |= DW_SSI_CTRLR0_SCPH;
    }
    if (clockPolarity != 0u) {
        reg |= DW_SSI_CTRLR0_SCPOL;
    }
    reg |= ((uint32_t)tmod << DW_SSI_CTRLR0_TMOD_SHIFT) & DW_SSI_CTRLR0_TMOD_MASK;

    *outCtrlr0 = reg;
    return true;
}

static inline bool Hisi0173ComputeCtrlr1Ndf(
    size_t rxFrames,
    uint32_t *outCtrlr1
) {
    if (outCtrlr1 == NULL || rxFrames == 0u || rxFrames > ((size_t)HISI0173_MAX_CTRLR1_NDF + 1u)) {
        return false;
    }
    *outCtrlr1 = (uint32_t)(rxFrames - 1u);
    return true;
}

// Always enables bit 0 during an active transfer when using external GPIO CS,
// because DW APB SSI will not generate SCK unless at least one SER bit is set.
static inline uint32_t Hisi0173BuildSer(
    bool active,
    bool useGpioCs,
    uint16_t deviceSelection
) {
    if (!active) {
        return 0u;
    }
    if (useGpioCs) {
        return 1u;
    }
    if (deviceSelection >= 32u) {
        return 0u;
    }
    return 1u << deviceSelection;
}

// ---------------------------------------------------------------------------
// GPIO CS Resolution & Output Value Logic
// ---------------------------------------------------------------------------
// Resolves target DeviceSelection against the discovered GpioIo resources and
// optional ACPI _DSD num-cs property:
// - New S10: gpioCsCount=1, declaredNumCs=1 -> CS0 uses GPIO 0
// - Old S10: gpioCsCount=2, declaredNumCs=2 -> CS0 uses GPIO 0, CS1 uses GPIO 1
// - L11 quirk: gpioCsCount=1, declaredNumCs=2 -> CS0 uses GPIO 0; CS1 fails
//   cleanly unless allowNativeFallback is explicitly enabled.
static inline HISI0173_CS_RESOLUTION Hisi0173ResolveChipSelect(
    uint16_t deviceSelection,
    uint32_t gpioCsCount,
    uint32_t declaredNumCs,
    bool allowNativeFallback
) {
    HISI0173_CS_RESOLUTION res;
    res.mode = HISI0173_CS_INVALID;
    res.gpioIndex = 0u;
    res.serMask = 0u;
    res.valid = false;

    uint32_t effectiveCsCount = (declaredNumCs > gpioCsCount) ? declaredNumCs : gpioCsCount;

    if ((uint32_t)deviceSelection < gpioCsCount) {
        res.mode = HISI0173_CS_GPIO;
        res.gpioIndex = deviceSelection;
        res.serMask = Hisi0173BuildSer(true, true, deviceSelection);
        res.valid = true;
        return res;
    }

    if (allowNativeFallback &&
        (uint32_t)deviceSelection < effectiveCsCount &&
        deviceSelection < 32u) {
        res.mode = HISI0173_CS_NATIVE;
        res.gpioIndex = 0u;
        res.serMask = Hisi0173BuildSer(true, false, deviceSelection);
        res.valid = (res.serMask != 0u);
        return res;
    }

    return res;
}

// Returns the logical GPIO pin value (0 or 1) for IOCTL_GPIO_WRITE_PINS.
// Active-low:  assert -> 0, deassert -> 1
// Active-high: assert -> 1, deassert -> 0
static inline uint8_t Hisi0173GpioCsOutputValue(
    bool assertCs,
    bool csActiveHigh
) {
    return (assertCs == csActiveHigh) ? 1u : 0u;
}

// ---------------------------------------------------------------------------
// ACPI SPI Serial Bus Descriptor Parsing
// ---------------------------------------------------------------------------
static inline uint16_t Hisi0173ReadLe16(const uint8_t *buf) {
    return (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

static inline uint32_t Hisi0173ReadLe32(const uint8_t *buf) {
    return (uint32_t)buf[0] |
           ((uint32_t)buf[1] << 8) |
           ((uint32_t)buf[2] << 16) |
           ((uint32_t)buf[3] << 24);
}

static inline bool Hisi0173ParseAcpiDescriptor(
    const uint8_t *rawDesc,
    size_t rawLen,
    HISI0173_TARGET_CONFIG *outCfg
) {
    if (rawDesc == NULL || outCfg == NULL || rawLen < HISI0173_ACPI_DESC_MIN_LEN) {
        return false;
    }
    if (rawDesc[0] != HISI0173_ACPI_TAG_SERIAL_BUS) {
        return false;
    }
    if (rawDesc[5] != HISI0173_ACPI_BUS_TYPE_SPI) {
        return false;
    }

    uint16_t typeSpecificFlags = Hisi0173ReadLe16(&rawDesc[7]);
    uint16_t typeDataLen = Hisi0173ReadLe16(&rawDesc[10]);
    if (typeDataLen < HISI0173_ACPI_TYPE_DATA_MIN) {
        return false;
    }
    if ((size_t)typeDataLen + 12u > rawLen) {
        return false;
    }

    uint32_t connectionSpeedHz = Hisi0173ReadLe32(&rawDesc[12]);
    uint8_t dataBitLength = rawDesc[16];
    uint8_t clockPhase = rawDesc[17];
    uint8_t clockPolarity = rawDesc[18];
    uint16_t deviceSelection = Hisi0173ReadLe16(&rawDesc[19]);
    bool threeWire = (typeSpecificFlags & HISI0173_ACPI_FLAG_THREE_WIRE) != 0u;
    bool csActiveHigh = (typeSpecificFlags & HISI0173_ACPI_FLAG_CS_HIGH) != 0u;

    if (connectionSpeedHz == 0u) {
        return false;
    }
    if (dataBitLength != 8u && dataBitLength != 16u) {
        return false;
    }
    if (clockPhase > 1u || clockPolarity > 1u) {
        return false;
    }
    if (threeWire) {
        return false;
    }

    outCfg->connectionSpeedHz = connectionSpeedHz;
    outCfg->dataBitLength = dataBitLength;
    outCfg->clockPhase = clockPhase;
    outCfg->clockPolarity = clockPolarity;
    outCfg->deviceSelection = deviceSelection;
    outCfg->csActiveHigh = csActiveHigh;
    outCfg->threeWire = threeWire;
    return true;
}

// ---------------------------------------------------------------------------
// Overflow-Safe Full-Duplex FIFO Transfer Planner
// ---------------------------------------------------------------------------
static inline bool Hisi0173XferInit(
    HISI0173_XFER_STATE *state,
    size_t txBytes,
    size_t rxBytes,
    uint8_t dataBitLength,
    uint32_t fifoDepth
) {
    if (state == NULL) {
        return false;
    }
    if (dataBitLength != 8u && dataBitLength != 16u) {
        return false;
    }
    if (fifoDepth < HISI0173_MIN_FIFO_DEPTH || fifoDepth > HISI0173_MAX_FIFO_DEPTH) {
        return false;
    }

    uint8_t bytesPerFrame = (uint8_t)(dataBitLength / 8u);
    if ((txBytes % bytesPerFrame) != 0u || (rxBytes % bytesPerFrame) != 0u) {
        return false;
    }

    size_t txFrames = txBytes / bytesPerFrame;
    size_t rxFrames = rxBytes / bytesPerFrame;

    state->txFrames = txFrames;
    state->rxFrames = rxFrames;
    state->totalFrames = (txFrames >= rxFrames) ? txFrames : rxFrames;
    state->txIssued = 0u;
    state->rxCompleted = 0u;
    state->fifoDepth = fifoDepth;
    state->bytesPerFrame = bytesPerFrame;
    return true;
}

// Plans how many TX frames may be pushed right now while strictly guaranteeing:
//   (inFlight + burst) <= fifoDepth  (prevents RX FIFO overflow)
//   (txflr + burst)    <= fifoDepth  (prevents TX FIFO overflow)
static inline size_t Hisi0173PlanTxBurst(
    const HISI0173_XFER_STATE *state,
    uint32_t txflr
) {
    if (state == NULL || state->txIssued >= state->totalFrames) {
        return 0u;
    }

    size_t remaining = state->totalFrames - state->txIssued;
    size_t inFlight = (state->txIssued >= state->rxCompleted)
        ? (state->txIssued - state->rxCompleted)
        : state->fifoDepth;

    size_t rxHeadroom = (inFlight < (size_t)state->fifoDepth)
        ? ((size_t)state->fifoDepth - inFlight)
        : 0u;
    size_t txHeadroom = (txflr < state->fifoDepth)
        ? ((size_t)state->fifoDepth - (size_t)txflr)
        : 0u;

    size_t burst = remaining;
    if (burst > rxHeadroom) {
        burst = rxHeadroom;
    }
    if (burst > txHeadroom) {
        burst = txHeadroom;
    }
    return burst;
}

static inline size_t Hisi0173PlanRxDrain(
    const HISI0173_XFER_STATE *state,
    uint32_t rxflr
) {
    if (state == NULL || state->rxCompleted >= state->txIssued) {
        return 0u;
    }

    size_t pending = state->txIssued - state->rxCompleted;
    return ((size_t)rxflr < pending) ? (size_t)rxflr : pending;
}

static inline bool Hisi0173XferIsComplete(const HISI0173_XFER_STATE *state) {
    if (state == NULL) {
        return true;
    }
    return state->txIssued == state->totalFrames &&
           state->rxCompleted == state->totalFrames;
}

static inline uint32_t Hisi0173ComputeRxThreshold(const HISI0173_XFER_STATE *state) {
    if (state == NULL || state->txIssued <= state->rxCompleted) {
        return 0u;
    }
    size_t inFlight = state->txIssued - state->rxCompleted;
    if (inFlight > (size_t)state->fifoDepth) {
        inFlight = (size_t)state->fifoDepth;
    }
    return (uint32_t)(inFlight - 1u);
}

static inline uint32_t Hisi0173ComputeTimeoutUs(
    size_t totalFrames,
    uint8_t dataBitLength,
    uint32_t effectiveClkHz
) {
    const uint32_t minTimeoutUs = 50000u;    // 50 ms floor
    const uint32_t maxTimeoutUs = 5000000u;  // 5 s ceiling

    if (effectiveClkHz == 0u || totalFrames == 0u || dataBitLength == 0u) {
        return minTimeoutUs;
    }

    uint64_t totalBits = (uint64_t)totalFrames * (uint64_t)dataBitLength;
    uint64_t wireUs = (totalBits * 1000000ull + (uint64_t)effectiveClkHz - 1ull) /
                      (uint64_t)effectiveClkHz;
    uint64_t timeoutUs = wireUs * 4ull + (uint64_t)minTimeoutUs;

    if (timeoutUs < (uint64_t)minTimeoutUs) {
        return minTimeoutUs;
    }
    if (timeoutUs > (uint64_t)maxTimeoutUs) {
        return maxTimeoutUs;
    }
    return (uint32_t)timeoutUs;
}

// ---------------------------------------------------------------------------
// Interrupt Status Classifier (Edge-Triggered GSI 491)
// ---------------------------------------------------------------------------
static inline HISI0173_ISR_INFO Hisi0173ClassifyIsr(uint32_t isrValue) {
    HISI0173_ISR_INFO info;
    uint32_t active = isrValue & DW_SSI_INT_ALL_MASK;

    info.hasInterrupt = (active != 0u);
    info.hasError = (active & DW_SSI_INT_ERR_MASK) != 0u;
    info.rxReady = (active & DW_SSI_INT_RXFI) != 0u;
    info.txEmpty = (active & DW_SSI_INT_TXEI) != 0u;
    info.needsIcrClear = (active & (DW_SSI_INT_ERR_MASK | DW_SSI_INT_MSTI)) != 0u;
    return info;
}

// ---------------------------------------------------------------------------
// Diagnostic Bus Scan & Transfer Helpers (GUID_DEVINTERFACE_PLAT_SPI)
// ---------------------------------------------------------------------------
#define HISI0173_DIAG_MAX_SCAN_CS       8u
#define HISI0173_DIAG_MAX_XFER_BYTES    256u
#define HISI0173_DIAG_MAX_CUSTOM_PROBE  16u
#define HISI0173_DIAG_JEDEC_LEN         6u
#define HISI0173_DIAG_STATUS_LEN        4u
#define HISI0173_DIAG_DEFAULT_SPEED_HZ  1000000u

#define HISI0173_DIAG_FLAG_MISO_ACTIVE  (1u << 2)
#define HISI0173_DIAG_FLAG_JEDEC_VALID  (1u << 3)
#define HISI0173_DIAG_FLAG_MISO_ALL_FF  (1u << 4)
#define HISI0173_DIAG_FLAG_MISO_ALL_00  (1u << 5)

static inline uint32_t Hisi0173ClassifySpiProbe(
    const uint8_t jedecRx[6],
    const uint8_t statusRx[4],
    const uint8_t *customRx,
    size_t customLen
) {
    bool allFF = true;
    bool all00 = true;
    size_t totalBytes = 0u;

    bool jedecAllFF = true;
    bool jedecAll00 = true;
    if (jedecRx != NULL) {
        for (size_t i = 0u; i < HISI0173_DIAG_JEDEC_LEN; i++) {
            uint8_t b = jedecRx[i];
            if (b != 0xFFu) {
                jedecAllFF = false;
                allFF = false;
            }
            if (b != 0x00u) {
                jedecAll00 = false;
                all00 = false;
            }
            totalBytes++;
        }
    }

    if (statusRx != NULL) {
        for (size_t i = 0u; i < HISI0173_DIAG_STATUS_LEN; i++) {
            uint8_t b = statusRx[i];
            if (b != 0xFFu) {
                allFF = false;
            }
            if (b != 0x00u) {
                all00 = false;
            }
            totalBytes++;
        }
    }

    if (customRx != NULL && customLen > 0u) {
        for (size_t i = 0u; i < customLen; i++) {
            uint8_t b = customRx[i];
            if (b != 0xFFu) {
                allFF = false;
            }
            if (b != 0x00u) {
                all00 = false;
            }
            totalBytes++;
        }
    }

    uint32_t flags = 0u;
    if (jedecRx != NULL &&
        jedecRx[0] != 0x00u &&
        jedecRx[0] != 0xFFu &&
        !jedecAll00 &&
        !jedecAllFF) {
        flags |= HISI0173_DIAG_FLAG_JEDEC_VALID;
    }

    if (totalBytes > 0u) {
        if (allFF) {
            flags |= HISI0173_DIAG_FLAG_MISO_ALL_FF;
        } else if (all00) {
            flags |= HISI0173_DIAG_FLAG_MISO_ALL_00;
        } else {
            flags |= HISI0173_DIAG_FLAG_MISO_ACTIVE;
        }
    }

    return flags;
}

static inline bool Hisi0173ValidateDiagScanReq(
    uint32_t startCs,
    uint32_t endCs,
    uint32_t maxCs,
    uint8_t spiMode,
    uint8_t customTxLen,
    uint16_t flags,
    uint32_t *outStart,
    uint32_t *outEnd
) {
    if (outStart == NULL || outEnd == NULL) {
        return false;
    }
    if (flags != 0u) {
        return false;
    }
    if (spiMode > 3u || customTxLen > HISI0173_DIAG_MAX_CUSTOM_PROBE) {
        return false;
    }
    if (maxCs == 0u || startCs > endCs) {
        return false;
    }

    uint32_t csLimit = (maxCs < HISI0173_DIAG_MAX_SCAN_CS)
        ? maxCs
        : HISI0173_DIAG_MAX_SCAN_CS;
    uint32_t maxValidCs = csLimit - 1u;

    if (startCs > maxValidCs) {
        return false;
    }

    *outStart = startCs;
    *outEnd = (endCs > maxValidCs) ? maxValidCs : endCs;
    return true;
}

static inline bool Hisi0173ValidateDiagXferReq(
    uint32_t cs,
    uint32_t maxCs,
    uint8_t spiMode,
    uint8_t bitsPerWord,
    uint16_t length,
    uint32_t flags
) {
    if (flags != 0u) {
        return false;
    }
    if (maxCs == 0u || cs >= maxCs) {
        return false;
    }
    if (spiMode > 3u) {
        return false;
    }
    if (bitsPerWord != 8u && bitsPerWord != 16u) {
        return false;
    }
    if (length == 0u || length > HISI0173_DIAG_MAX_XFER_BYTES) {
        return false;
    }
    if (bitsPerWord == 16u && (length % 2u) != 0u) {
        return false;
    }
    return true;
}

#ifdef __cplusplus
}
#endif

#endif // HISI0173_LOGIC_H
