// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi02a2_logic.h — Pure-C11, OS-independent logic for Synopsys DesignWare APB I2C
// on Huawei Hi1620 (Kunpeng 920, ACPI\HISI02A2, 250 MHz input clock).

#ifndef HISI02A2_LOGIC_H
#define HISI02A2_LOGIC_H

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

#if !defined(PLAT_I2C_ABI_VERSION)
#if defined(_WIN32) && !defined(_KERNEL_MODE)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winioctl.h>
#endif
#include "plat_i2c_ioctl.h"
#endif

// ---------------------------------------------------------------------------
// Synopsys DesignWare APB I2C Register Offsets
// ---------------------------------------------------------------------------

#define DW_I2C_REG_CON              0x00u
#define DW_I2C_REG_TAR              0x04u
#define DW_I2C_REG_SAR              0x08u
#define DW_I2C_REG_DATA_CMD         0x10u
#define DW_I2C_REG_SS_SCL_HCNT      0x14u
#define DW_I2C_REG_SS_SCL_LCNT      0x18u
#define DW_I2C_REG_FS_SCL_HCNT      0x1Cu
#define DW_I2C_REG_FS_SCL_LCNT      0x20u
#define DW_I2C_REG_INTR_STAT        0x2Cu
#define DW_I2C_REG_INTR_MASK        0x30u
#define DW_I2C_REG_RAW_INTR_STAT    0x34u
#define DW_I2C_REG_RX_TL            0x38u
#define DW_I2C_REG_TX_TL            0x3Cu
#define DW_I2C_REG_CLR_INTR         0x40u
#define DW_I2C_REG_CLR_RX_UNDER     0x44u
#define DW_I2C_REG_CLR_RX_OVER      0x48u
#define DW_I2C_REG_CLR_TX_OVER      0x4Cu
#define DW_I2C_REG_CLR_RD_REQ       0x50u
#define DW_I2C_REG_CLR_TX_ABRT      0x54u
#define DW_I2C_REG_CLR_RX_DONE      0x58u
#define DW_I2C_REG_CLR_ACTIVITY     0x5Cu
#define DW_I2C_REG_CLR_STOP_DET     0x60u
#define DW_I2C_REG_CLR_START_DET    0x64u
#define DW_I2C_REG_CLR_GEN_CALL     0x68u
#define DW_I2C_REG_ENABLE           0x6Cu
#define DW_I2C_REG_STATUS           0x70u
#define DW_I2C_REG_TXFLR            0x74u
#define DW_I2C_REG_RXFLR            0x78u
#define DW_I2C_REG_SDA_HOLD         0x7Cu
#define DW_I2C_REG_TX_ABRT_SOURCE   0x80u
#define DW_I2C_REG_ENABLE_STATUS    0x9Cu
#define DW_I2C_REG_FS_SPKLEN        0xA0u
#define DW_I2C_REG_COMP_PARAM_1     0xF4u
#define DW_I2C_REG_COMP_VERSION     0xF8u
#define DW_I2C_REG_COMP_TYPE        0xFCu

#define DW_I2C_MIN_MMIO_LENGTH      0x100u

// ---------------------------------------------------------------------------
// Component Identification & Version Thresholds
// ---------------------------------------------------------------------------

#define DW_I2C_COMP_TYPE_EXPECTED   0x44570140u
#define DW_I2C_VER_SDA_HOLD_MIN     0x3131312Au  // v1.11a ("111*")
#define DW_I2C_VER_FS_SPKLEN_MIN    0x3131352Au  // v1.15a ("115*")
#define DW_I2C_VER_ABORT_MIN        0x3131352Au  // v1.15a ("115*")

// ---------------------------------------------------------------------------
// Register Bit Definitions
// ---------------------------------------------------------------------------

// IC_CON
#define DW_I2C_CON_MASTER_MODE          (1u << 0)
#define DW_I2C_CON_SPEED_MASK           (3u << 1)
#define DW_I2C_CON_SPEED_STD            (1u << 1)
#define DW_I2C_CON_SPEED_FAST           (2u << 1)
#define DW_I2C_CON_SPEED_HIGH           (3u << 1)
#define DW_I2C_CON_10BITADDR_SLAVE      (1u << 3)
#define DW_I2C_CON_10BITADDR_MASTER     (1u << 4)
#define DW_I2C_CON_RESTART_EN           (1u << 5)
#define DW_I2C_CON_SLAVE_DISABLE        (1u << 6)

// IC_TAR
#define DW_I2C_TAR_ADDR_7BIT_MASK       0x007Fu
#define DW_I2C_TAR_ADDR_10BIT_MASK      0x03FFu
#define DW_I2C_TAR_10BITADDR_MASTER     (1u << 12)

// IC_DATA_CMD
#define DW_I2C_DATA_CMD_DATA_MASK       0x00FFu
#define DW_I2C_DATA_CMD_READ            (1u << 8)
#define DW_I2C_DATA_CMD_STOP            (1u << 9)
#define DW_I2C_DATA_CMD_RESTART         (1u << 10)

// IC_INTR_STAT / IC_INTR_MASK / IC_RAW_INTR_STAT
#define DW_I2C_INTR_RX_UNDER            (1u << 0)
#define DW_I2C_INTR_RX_OVER             (1u << 1)
#define DW_I2C_INTR_RX_FULL             (1u << 2)
#define DW_I2C_INTR_TX_OVER             (1u << 3)
#define DW_I2C_INTR_TX_EMPTY            (1u << 4)
#define DW_I2C_INTR_RD_REQ              (1u << 5)
#define DW_I2C_INTR_TX_ABRT             (1u << 6)
#define DW_I2C_INTR_RX_DONE             (1u << 7)
#define DW_I2C_INTR_ACTIVITY            (1u << 8)
#define DW_I2C_INTR_STOP_DET            (1u << 9)
#define DW_I2C_INTR_START_DET           (1u << 10)
#define DW_I2C_INTR_GEN_CALL            (1u << 11)

#define DW_I2C_INTR_MASTER_MASK \
    (DW_I2C_INTR_RX_FULL | DW_I2C_INTR_TX_EMPTY | DW_I2C_INTR_TX_ABRT | DW_I2C_INTR_STOP_DET)

// IC_ENABLE / IC_ENABLE_STATUS
#define DW_I2C_ENABLE_EN                (1u << 0)
#define DW_I2C_ENABLE_ABORT             (1u << 1)
#define DW_I2C_ENABLE_STATUS_EN         (1u << 0)

// IC_STATUS
#define DW_I2C_STATUS_ACTIVITY          (1u << 0)
#define DW_I2C_STATUS_TFNF              (1u << 1)
#define DW_I2C_STATUS_TFE               (1u << 2)
#define DW_I2C_STATUS_RFNE              (1u << 3)
#define DW_I2C_STATUS_RFF               (1u << 4)
#define DW_I2C_STATUS_MST_ACTIVITY      (1u << 5)

// IC_TX_ABRT_SOURCE
#define DW_I2C_ABRT_7B_ADDR_NOACK       (1u << 0)
#define DW_I2C_ABRT_10ADDR1_NOACK       (1u << 1)
#define DW_I2C_ABRT_10ADDR2_NOACK       (1u << 2)
#define DW_I2C_ABRT_TXDATA_NOACK        (1u << 3)
#define DW_I2C_ABRT_GCALL_NOACK         (1u << 4)
#define DW_I2C_ABRT_GCALL_READ          (1u << 5)
#define DW_I2C_ABRT_SBYTE_ACKDET        (1u << 7)
#define DW_I2C_ABRT_SBYTE_NORSTRT       (1u << 9)
#define DW_I2C_ABRT_10B_RD_NORSTRT      (1u << 10)
#define DW_I2C_ABRT_MASTER_DIS          (1u << 11)
#define DW_I2C_ABRT_ARB_LOST            (1u << 12)
#define DW_I2C_ABRT_USER_ABRT           (1u << 16)
#define DW_I2C_ABRT_TX_FLUSH_CNT_SHIFT  23u
#define DW_I2C_ABRT_TX_FLUSH_CNT_MASK   0x1FFu

// Hardware limits & Hi1620 platform constants
#define HISI02A2_DEFAULT_IC_CLK_HZ      250000000u
#define HISI02A2_MIN_IC_CLK_HZ          1000000u
#define HISI02A2_SPEED_STANDARD_HZ      100000u
#define HISI02A2_SPEED_FAST_HZ          400000u
#define HISI02A2_SPEED_FAST_PLUS_HZ     1000000u

#define DW_I2C_SCL_HCNT_MIN             6u
#define DW_I2C_SCL_LCNT_MIN             8u
#define DW_I2C_SCL_CNT_MAX              0xFFFFu
#define DW_I2C_SDA_HOLD_MAX             0xFFFFu
#define DW_I2C_FALLBACK_FIFO_DEPTH      8u
#define DW_I2C_MAX_FIFO_DEPTH           256u

// I2C specification minimum tHIGH / tLOW (nanoseconds)
#define DW_I2C_SS_THIGH_NS              4000u
#define DW_I2C_SS_TLOW_NS               4700u
#define DW_I2C_FS_THIGH_NS              600u
#define DW_I2C_FS_TLOW_NS               1300u
#define DW_I2C_FMP_THIGH_NS             260u
#define DW_I2C_FMP_TLOW_NS              500u

// Verified Hi1620 S10/L11 DSDT timing presets (nanoseconds)
#define HISI02A2_SS_SDA_FALL_NS         913u
#define HISI02A2_SS_SCL_FALL_NS         303u
#define HISI02A2_SS_SDA_HOLD_NS         1000u

#define HISI02A2_FS_SDA_FALL_NS         500u
#define HISI02A2_FS_SCL_FALL_NS         100u
#define HISI02A2_FS_SDA_HOLD_NS         250u

#define HISI02A2_FMP_SDA_FALL_NS        120u
#define HISI02A2_FMP_SCL_FALL_NS        120u
#define HISI02A2_FMP_SDA_HOLD_NS        100u

// ACPI SerialBus I2C descriptor constants (ACPI 5.0+ Section 6.4.3.8.2.1)
#define HISI02A2_ACPI_SERIAL_BUS_TAG        0x8Eu
#define HISI02A2_ACPI_SERIAL_BUS_TYPE_I2C   0x01u
#define HISI02A2_ACPI_I2C_DESC_MIN_LEN      18u
#define HISI02A2_ACPI_I2C_TYPE_DATA_MIN_LEN 6u
#define HISI02A2_ACPI_I2C_FLAG_10BIT_ADDR   0x0001u

// ---------------------------------------------------------------------------
// Data Types
// ---------------------------------------------------------------------------

typedef struct _HISI02A2_TIMING {
    uint32_t speedMode;   // DW_I2C_CON_SPEED_STD or DW_I2C_CON_SPEED_FAST
    uint16_t ssHcnt;
    uint16_t ssLcnt;
    uint16_t fsHcnt;
    uint16_t fsLcnt;
    uint16_t sdaHold;
} HISI02A2_TIMING;

typedef struct _HISI02A2_FIFO_DEPTH {
    uint32_t rxDepth;
    uint32_t txDepth;
} HISI02A2_FIFO_DEPTH;

typedef enum _HISI02A2_DIRECTION {
    HISI02A2_DIR_NONE = 0,
    HISI02A2_DIR_WRITE = 1,
    HISI02A2_DIR_READ = 2
} HISI02A2_DIRECTION;

typedef enum _HISI02A2_ERROR {
    HISI02A2_ERR_NONE = 0,
    HISI02A2_ERR_ADDR_7BIT_NACK,
    HISI02A2_ERR_ADDR_10BIT_NACK,
    HISI02A2_ERR_TXDATA_NACK,
    HISI02A2_ERR_GCALL_NACK,
    HISI02A2_ERR_ARB_LOST,
    HISI02A2_ERR_MASTER_DISABLED,
    HISI02A2_ERR_NO_RESTART,
    HISI02A2_ERR_USER_ABORT,
    HISI02A2_ERR_UNKNOWN
} HISI02A2_ERROR;

typedef struct _HISI02A2_TARGET_CONFIG {
    uint32_t connectionSpeedHz;
    uint16_t slaveAddress;
    bool is10BitAddress;
} HISI02A2_TARGET_CONFIG;

// ---------------------------------------------------------------------------
// Internal Math Helpers
// ---------------------------------------------------------------------------

static inline uint64_t Hisi02a2CeilDiv64(uint64_t numerator, uint64_t denominator) {
    if (numerator == 0u) {
        return 0u;
    }
    return (numerator - 1u) / denominator + 1u;
}

static inline uint16_t Hisi02a2CalcHcnt(
    uint32_t icClkHz,
    uint32_t tHighNs,
    uint32_t sdaFallNs,
    uint32_t spklen
) {
    uint64_t totalNs = (uint64_t)tHighNs + (uint64_t)sdaFallNs;
    uint64_t rawTicks = Hisi02a2CeilDiv64((uint64_t)icClkHz * totalNs, 1000000000ULL);
    uint64_t overhead = 8ULL + (uint64_t)spklen;
    uint64_t cnt = (rawTicks > overhead) ? (rawTicks - overhead) : 0ULL;
    if (cnt < DW_I2C_SCL_HCNT_MIN) {
        cnt = DW_I2C_SCL_HCNT_MIN;
    } else if (cnt > DW_I2C_SCL_CNT_MAX) {
        cnt = DW_I2C_SCL_CNT_MAX;
    }
    return (uint16_t)cnt;
}

static inline uint16_t Hisi02a2CalcLcnt(
    uint32_t icClkHz,
    uint32_t tLowNs,
    uint32_t sclFallNs
) {
    uint64_t totalNs = (uint64_t)tLowNs + (uint64_t)sclFallNs;
    uint64_t rawTicks = Hisi02a2CeilDiv64((uint64_t)icClkHz * totalNs, 1000000000ULL);
    uint64_t cnt = (rawTicks > 1ULL) ? (rawTicks - 1ULL) : 0ULL;
    if (cnt < DW_I2C_SCL_LCNT_MIN) {
        cnt = DW_I2C_SCL_LCNT_MIN;
    } else if (cnt > DW_I2C_SCL_CNT_MAX) {
        cnt = DW_I2C_SCL_CNT_MAX;
    }
    return (uint16_t)cnt;
}

// ---------------------------------------------------------------------------
// Platform Timing Presets & Timing Calculator
// ---------------------------------------------------------------------------

static inline uint8_t Hisi02a2SpeedTier(uint32_t busSpeedHz) {
    if (busSpeedHz <= HISI02A2_SPEED_STANDARD_HZ) {
        return 0u; // Standard Mode (<= 100 kHz)
    }
    if (busSpeedHz <= HISI02A2_SPEED_FAST_HZ) {
        return 1u; // Fast Mode (100..400 kHz)
    }
    return 2u;     // Fast-Mode Plus (> 400 kHz)
}

static inline void Hisi02a2GetDefaultFallHoldNs(
    uint32_t busSpeedHz,
    uint32_t *sdaFallNs,
    uint32_t *sclFallNs,
    uint32_t *sdaHoldNs
) {
    if (busSpeedHz <= HISI02A2_SPEED_STANDARD_HZ) {
        if (sdaFallNs != NULL) { *sdaFallNs = HISI02A2_SS_SDA_FALL_NS; }
        if (sclFallNs != NULL) { *sclFallNs = HISI02A2_SS_SCL_FALL_NS; }
        if (sdaHoldNs != NULL) { *sdaHoldNs = HISI02A2_SS_SDA_HOLD_NS; }
    } else if (busSpeedHz <= HISI02A2_SPEED_FAST_HZ) {
        if (sdaFallNs != NULL) { *sdaFallNs = HISI02A2_FS_SDA_FALL_NS; }
        if (sclFallNs != NULL) { *sclFallNs = HISI02A2_FS_SCL_FALL_NS; }
        if (sdaHoldNs != NULL) { *sdaHoldNs = HISI02A2_FS_SDA_HOLD_NS; }
    } else {
        if (sdaFallNs != NULL) { *sdaFallNs = HISI02A2_FMP_SDA_FALL_NS; }
        if (sclFallNs != NULL) { *sclFallNs = HISI02A2_FMP_SCL_FALL_NS; }
        if (sdaHoldNs != NULL) { *sdaHoldNs = HISI02A2_FMP_SDA_HOLD_NS; }
    }
}

static inline bool Hisi02a2ComputeTiming(
    uint32_t icClkHz,
    uint32_t busSpeedHz,
    uint32_t sdaFallNs,
    uint32_t sclFallNs,
    uint32_t sdaHoldNs,
    uint32_t spklen,
    HISI02A2_TIMING *outTiming
) {
    if (outTiming == NULL) {
        return false;
    }
    if (icClkHz == 0u) {
        icClkHz = HISI02A2_DEFAULT_IC_CLK_HZ;
    }
    if (icClkHz < HISI02A2_MIN_IC_CLK_HZ) {
        return false;
    }
    if (busSpeedHz == 0u || busSpeedHz > HISI02A2_SPEED_FAST_PLUS_HZ) {
        return false;
    }

    uint16_t activeLcnt;
    if (busSpeedHz <= HISI02A2_SPEED_STANDARD_HZ) {
        outTiming->speedMode = DW_I2C_CON_SPEED_STD;
        outTiming->ssHcnt = Hisi02a2CalcHcnt(icClkHz, DW_I2C_SS_THIGH_NS, sdaFallNs, spklen);
        outTiming->ssLcnt = Hisi02a2CalcLcnt(icClkHz, DW_I2C_SS_TLOW_NS, sclFallNs);
        outTiming->fsHcnt = Hisi02a2CalcHcnt(icClkHz, DW_I2C_FS_THIGH_NS, HISI02A2_FS_SDA_FALL_NS, spklen);
        outTiming->fsLcnt = Hisi02a2CalcLcnt(icClkHz, DW_I2C_FS_TLOW_NS, HISI02A2_FS_SCL_FALL_NS);
        activeLcnt = outTiming->ssLcnt;
    } else if (busSpeedHz <= HISI02A2_SPEED_FAST_HZ) {
        outTiming->speedMode = DW_I2C_CON_SPEED_FAST;
        outTiming->ssHcnt = Hisi02a2CalcHcnt(icClkHz, DW_I2C_SS_THIGH_NS, HISI02A2_SS_SDA_FALL_NS, spklen);
        outTiming->ssLcnt = Hisi02a2CalcLcnt(icClkHz, DW_I2C_SS_TLOW_NS, HISI02A2_SS_SCL_FALL_NS);
        outTiming->fsHcnt = Hisi02a2CalcHcnt(icClkHz, DW_I2C_FS_THIGH_NS, sdaFallNs, spklen);
        outTiming->fsLcnt = Hisi02a2CalcLcnt(icClkHz, DW_I2C_FS_TLOW_NS, sclFallNs);
        activeLcnt = outTiming->fsLcnt;
    } else {
        // Fast-Mode Plus (up to 1 MHz) uses FS_SCL_HCNT/LCNT with SPEED_FAST in DW APB I2C.
        outTiming->speedMode = DW_I2C_CON_SPEED_FAST;
        outTiming->ssHcnt = Hisi02a2CalcHcnt(icClkHz, DW_I2C_SS_THIGH_NS, HISI02A2_SS_SDA_FALL_NS, spklen);
        outTiming->ssLcnt = Hisi02a2CalcLcnt(icClkHz, DW_I2C_SS_TLOW_NS, HISI02A2_SS_SCL_FALL_NS);
        outTiming->fsHcnt = Hisi02a2CalcHcnt(icClkHz, DW_I2C_FMP_THIGH_NS, sdaFallNs, spklen);
        outTiming->fsLcnt = Hisi02a2CalcLcnt(icClkHz, DW_I2C_FMP_TLOW_NS, sclFallNs);
        activeLcnt = outTiming->fsLcnt;
    }

    uint64_t holdTicks = Hisi02a2CeilDiv64((uint64_t)icClkHz * (uint64_t)sdaHoldNs, 1000000000ULL);
    uint64_t maxSafeHold = (activeLcnt > 2u) ? (uint64_t)(activeLcnt - 2u) : 0ULL;
    if (holdTicks > maxSafeHold) {
        holdTicks = maxSafeHold;
    }
    if (holdTicks > DW_I2C_SDA_HOLD_MAX) {
        holdTicks = DW_I2C_SDA_HOLD_MAX;
    }
    outTiming->sdaHold = (uint16_t)holdTicks;
    return true;
}

// ---------------------------------------------------------------------------
// Address Validation, IC_CON, and IC_TAR Builders
// ---------------------------------------------------------------------------

static inline bool Hisi02a2IsValidAddress(uint16_t address, bool is10Bit) {
    if (is10Bit) {
        return (address <= DW_I2C_TAR_ADDR_10BIT_MASK);
    }
    return (address >= 0x01u && address <= DW_I2C_TAR_ADDR_7BIT_MASK);
}

static inline uint32_t Hisi02a2BuildCon(uint32_t speedMode, bool is10Bit) {
    uint32_t clampedSpeed = speedMode & DW_I2C_CON_SPEED_MASK;
    if (clampedSpeed != DW_I2C_CON_SPEED_STD && clampedSpeed != DW_I2C_CON_SPEED_FAST) {
        clampedSpeed = DW_I2C_CON_SPEED_STD;
    }
    uint32_t con = DW_I2C_CON_MASTER_MODE |
                   DW_I2C_CON_SLAVE_DISABLE |
                   DW_I2C_CON_RESTART_EN |
                   clampedSpeed;
    if (is10Bit) {
        con |= DW_I2C_CON_10BITADDR_MASTER;
    }
    return con;
}

static inline uint32_t Hisi02a2BuildTar(uint16_t address, bool is10Bit) {
    if (is10Bit) {
        return ((uint32_t)(address & DW_I2C_TAR_ADDR_10BIT_MASK)) |
               DW_I2C_TAR_10BITADDR_MASTER;
    }
    return (uint32_t)(address & DW_I2C_TAR_ADDR_7BIT_MASK);
}

// ---------------------------------------------------------------------------
// IC_DATA_CMD Builder for Single & Multi-Transfer Sequences
// ---------------------------------------------------------------------------

static inline uint32_t Hisi02a2BuildDataCmd(
    uint8_t txByte,
    HISI02A2_DIRECTION direction,
    HISI02A2_DIRECTION previousDirection,
    bool isFirstByteOfTransfer,
    bool isLastByteOfTransfer,
    bool isLastTransferInRequest,
    bool holdBusLocked,
    bool forceRestart
) {
    uint32_t cmd = (direction == HISI02A2_DIR_READ)
        ? DW_I2C_DATA_CMD_READ
        : (uint32_t)txByte;

    if (isFirstByteOfTransfer && previousDirection != HISI02A2_DIR_NONE) {
        if (direction != previousDirection || forceRestart) {
            cmd |= DW_I2C_DATA_CMD_RESTART;
        }
    }

    if (isLastByteOfTransfer && isLastTransferInRequest && !holdBusLocked) {
        cmd |= DW_I2C_DATA_CMD_STOP;
    }

    return cmd;
}

// ---------------------------------------------------------------------------
// IC_TX_ABRT_SOURCE Classifier
// ---------------------------------------------------------------------------

static inline HISI02A2_ERROR Hisi02a2ClassifyAbort(uint32_t abrtSource) {
    if (abrtSource == 0u) {
        return HISI02A2_ERR_NONE;
    }
    if ((abrtSource & DW_I2C_ABRT_ARB_LOST) != 0u) {
        return HISI02A2_ERR_ARB_LOST;
    }
    if ((abrtSource & DW_I2C_ABRT_7B_ADDR_NOACK) != 0u) {
        return HISI02A2_ERR_ADDR_7BIT_NACK;
    }
    if ((abrtSource & (DW_I2C_ABRT_10ADDR1_NOACK | DW_I2C_ABRT_10ADDR2_NOACK)) != 0u) {
        return HISI02A2_ERR_ADDR_10BIT_NACK;
    }
    if ((abrtSource & DW_I2C_ABRT_TXDATA_NOACK) != 0u) {
        return HISI02A2_ERR_TXDATA_NACK;
    }
    if ((abrtSource & DW_I2C_ABRT_GCALL_NOACK) != 0u) {
        return HISI02A2_ERR_GCALL_NACK;
    }
    if ((abrtSource & DW_I2C_ABRT_MASTER_DIS) != 0u) {
        return HISI02A2_ERR_MASTER_DISABLED;
    }
    if ((abrtSource & (DW_I2C_ABRT_SBYTE_NORSTRT |
                       DW_I2C_ABRT_10B_RD_NORSTRT |
                       DW_I2C_ABRT_GCALL_READ |
                       DW_I2C_ABRT_SBYTE_ACKDET)) != 0u) {
        return HISI02A2_ERR_NO_RESTART;
    }
    if ((abrtSource & DW_I2C_ABRT_USER_ABRT) != 0u) {
        return HISI02A2_ERR_USER_ABORT;
    }
    return HISI02A2_ERR_UNKNOWN;
}

static inline uint32_t Hisi02a2ExtractTxFlushCnt(uint32_t abrtSource) {
    return (abrtSource >> DW_I2C_ABRT_TX_FLUSH_CNT_SHIFT) & DW_I2C_ABRT_TX_FLUSH_CNT_MASK;
}

// ---------------------------------------------------------------------------
// FIFO Depth Extraction & Transfer Watermark / Budget Helpers
// ---------------------------------------------------------------------------

static inline HISI02A2_FIFO_DEPTH Hisi02a2DecodeFifoDepth(uint32_t compParam1) {
    HISI02A2_FIFO_DEPTH depth;
    uint32_t rxField = (compParam1 >> 8) & 0xFFu;
    uint32_t txField = (compParam1 >> 16) & 0xFFu;

    depth.rxDepth = (rxField == 0u) ? DW_I2C_FALLBACK_FIFO_DEPTH : (rxField + 1u);
    depth.txDepth = (txField == 0u) ? DW_I2C_FALLBACK_FIFO_DEPTH : (txField + 1u);
    return depth;
}

static inline uint32_t Hisi02a2ComputeTxThreshold(uint32_t txFifoDepth) {
    if (txFifoDepth < 2u) {
        return 0u;
    }
    return txFifoDepth / 2u;
}

static inline uint32_t Hisi02a2ComputeRxThreshold(size_t rxRemaining, uint32_t rxFifoDepth) {
    if (rxRemaining <= 1u || rxFifoDepth <= 1u) {
        return 0u;
    }
    uint32_t halfFifo = rxFifoDepth / 2u;
    if (halfFifo == 0u) {
        halfFifo = 1u;
    }
    size_t target = (rxRemaining < (size_t)halfFifo) ? rxRemaining : (size_t)halfFifo;
    return (uint32_t)(target - 1u);
}

static inline uint32_t Hisi02a2ComputeTxBudget(
    uint32_t txFifoDepth,
    uint32_t rxFifoDepth,
    uint32_t txFlr,
    uint32_t rxFlr,
    uint32_t rxOutstanding,
    bool isRead
) {
    if (txFlr >= txFifoDepth) {
        return 0u;
    }
    uint32_t txSpace = txFifoDepth - txFlr;
    if (!isRead) {
        return txSpace;
    }

    // rxOutstanding already includes bytes currently sitting in RX FIFO
    // (decremented only when popped from IC_DATA_CMD); take max to avoid
    // double-counting arrived RX bytes while still respecting unread RXFLR.
    uint32_t rxUsed = (rxOutstanding > rxFlr) ? rxOutstanding : rxFlr;
    if (rxUsed >= rxFifoDepth) {
        return 0u;
    }
    uint32_t rxSpace = rxFifoDepth - rxUsed;
    return (txSpace < rxSpace) ? txSpace : rxSpace;
}

// ---------------------------------------------------------------------------
// ACPI SerialBus I2C Connection Descriptor Parser (Byte-Level, Unaligned-Safe)
// ---------------------------------------------------------------------------

static inline uint16_t Hisi02a2ReadLe16(const uint8_t *buf) {
    return (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

static inline uint32_t Hisi02a2ReadLe32(const uint8_t *buf) {
    return (uint32_t)buf[0] |
           ((uint32_t)buf[1] << 8) |
           ((uint32_t)buf[2] << 16) |
           ((uint32_t)buf[3] << 24);
}

static inline bool Hisi02a2ParseConnectionDescriptor(
    const uint8_t *descBytes,
    size_t descLen,
    HISI02A2_TARGET_CONFIG *outConfig
) {
    if (descBytes == NULL || outConfig == NULL || descLen < HISI02A2_ACPI_I2C_DESC_MIN_LEN) {
        return false;
    }

    uint8_t tag = descBytes[0];
    uint8_t serialBusType = descBytes[5];
    uint16_t typeSpecificFlags = Hisi02a2ReadLe16(&descBytes[7]);
    uint16_t typeDataLength = Hisi02a2ReadLe16(&descBytes[10]);

    if (tag != HISI02A2_ACPI_SERIAL_BUS_TAG ||
        serialBusType != HISI02A2_ACPI_SERIAL_BUS_TYPE_I2C ||
        typeDataLength < HISI02A2_ACPI_I2C_TYPE_DATA_MIN_LEN) {
        return false;
    }

    uint32_t connectionSpeed = Hisi02a2ReadLe32(&descBytes[12]);
    uint16_t slaveAddress = Hisi02a2ReadLe16(&descBytes[16]);
    bool is10Bit = (typeSpecificFlags & HISI02A2_ACPI_I2C_FLAG_10BIT_ADDR) != 0u;

    if (connectionSpeed == 0u || connectionSpeed > HISI02A2_SPEED_FAST_PLUS_HZ) {
        return false;
    }
    if (!Hisi02a2IsValidAddress(slaveAddress, is10Bit)) {
        return false;
    }

    outConfig->connectionSpeedHz = connectionSpeed;
    outConfig->slaveAddress = slaveAddress;
    outConfig->is10BitAddress = is10Bit;
    return true;
}

// ---------------------------------------------------------------------------
// Diagnostic Bus Scan & Xfer Helpers (GUID_DEVINTERFACE_PLAT_I2C)
// ---------------------------------------------------------------------------

#define HISI02A2_SCAN_DEFAULT_START_ADDR    0x03u
#define HISI02A2_SCAN_DEFAULT_END_ADDR      0x77u

static inline bool Hisi02a2NormalizeScanRange(
    const PLAT_I2C_SCAN_REQ *req,
    uint32_t defaultSpeedHz,
    uint16_t *outStart,
    uint16_t *outEnd,
    uint32_t *outSpeedHz
) {
    if (req == NULL || outStart == NULL || outEnd == NULL || outSpeedHz == NULL) {
        return false;
    }
    if (req->AbiVersion != PLAT_I2C_ABI_VERSION ||
        req->Size != (uint32_t)sizeof(PLAT_I2C_SCAN_REQ)) {
        return false;
    }
    if (req->Flags != 0u) {
        return false;
    }
    if (req->ProbeMode != PLAT_I2C_PROBE_READ_1B) {
        return false;
    }

    uint16_t startAddr = req->StartAddr;
    uint16_t endAddr = req->EndAddr;
    if (startAddr == 0u && endAddr == 0u) {
        startAddr = HISI02A2_SCAN_DEFAULT_START_ADDR;
        endAddr = HISI02A2_SCAN_DEFAULT_END_ADDR;
    }
    if (startAddr > endAddr || endAddr > DW_I2C_TAR_ADDR_7BIT_MASK) {
        return false;
    }

    uint32_t effectiveSpeed = req->SpeedHz;
    if (effectiveSpeed == 0u) {
        effectiveSpeed = (defaultSpeedHz != 0u)
            ? defaultSpeedHz
            : HISI02A2_SPEED_STANDARD_HZ;
    }
    if (effectiveSpeed == 0u || effectiveSpeed > HISI02A2_SPEED_FAST_PLUS_HZ) {
        return false;
    }

    *outStart = startAddr;
    *outEnd = endAddr;
    *outSpeedHz = effectiveSpeed;
    return true;
}

static inline uint8_t Hisi02a2ClassifyProbeOutcome(
    bool hasRxData,
    uint32_t rawIntrStat,
    uint32_t txAbrtSource,
    bool timedOut
) {
    if (timedOut) {
        return PLAT_I2C_ADDR_BUS_ERROR;
    }
    if ((rawIntrStat & DW_I2C_INTR_TX_ABRT) != 0u) {
        if ((txAbrtSource & DW_I2C_ABRT_ARB_LOST) != 0u) {
            return PLAT_I2C_ADDR_BUS_ERROR;
        }
        if ((txAbrtSource & DW_I2C_ABRT_7B_ADDR_NOACK) != 0u) {
            return PLAT_I2C_ADDR_NONE;
        }
        return PLAT_I2C_ADDR_BUS_ERROR;
    }
    if (hasRxData) {
        return PLAT_I2C_ADDR_PRESENT;
    }
    return PLAT_I2C_ADDR_BUS_ERROR;
}

static inline bool Hisi02a2ValidateDiagXfer(
    const PLAT_I2C_XFER *xfer,
    uint32_t defaultSpeedHz,
    uint32_t *outSpeedHz
) {
    if (xfer == NULL || outSpeedHz == NULL) {
        return false;
    }
    if (xfer->AbiVersion != PLAT_I2C_ABI_VERSION ||
        xfer->Size != (uint32_t)sizeof(PLAT_I2C_XFER)) {
        return false;
    }
    if (((uint32_t)xfer->Flags & ~((uint32_t)PLAT_I2C_XFER_FLAG_10BIT)) != 0u) {
        return false;
    }
    if (xfer->TxBytes == 0u && xfer->RxBytes == 0u) {
        return false;
    }
    if (xfer->TxBytes > PLAT_I2C_MAX_XFER_BYTES ||
        xfer->RxBytes > PLAT_I2C_MAX_XFER_BYTES) {
        return false;
    }

    bool is10Bit = ((xfer->Flags & PLAT_I2C_XFER_FLAG_10BIT) != 0u);
    if (is10Bit) {
        if (xfer->Address > DW_I2C_TAR_ADDR_10BIT_MASK) {
            return false;
        }
    } else {
        if (xfer->Address > DW_I2C_TAR_ADDR_7BIT_MASK) {
            return false;
        }
    }

    uint32_t effectiveSpeed = xfer->SpeedHz;
    if (effectiveSpeed == 0u) {
        effectiveSpeed = (defaultSpeedHz != 0u)
            ? defaultSpeedHz
            : HISI02A2_SPEED_STANDARD_HZ;
    }
    if (effectiveSpeed == 0u || effectiveSpeed > HISI02A2_SPEED_FAST_PLUS_HZ) {
        return false;
    }

    *outSpeedHz = effectiveSpeed;
    return true;
}

static inline void Hisi02a2SetPresentBit(
    uint8_t bitmap[16],
    uint8_t addr
) {
    if (bitmap != NULL && addr < 128u) {
        bitmap[addr >> 3] = (uint8_t)(bitmap[addr >> 3] | (uint8_t)(1u << (addr & 7u)));
    }
}

static inline bool Hisi02a2ParseDecimalUid(
    const uint8_t *buf,
    size_t len,
    uint32_t *outUid
) {
    if (buf == NULL || len == 0u || outUid == NULL) {
        return false;
    }

    uint64_t acc = 0ULL;
    size_t digits = 0u;
    for (size_t i = 0u; i < len; i++) {
        uint8_t ch = buf[i];
        if (ch == 0u) {
            break;
        }
        if (ch < (uint8_t)'0' || ch > (uint8_t)'9') {
            return false;
        }
        acc = acc * 10ULL + (uint64_t)((uint32_t)ch - (uint32_t)'0');
        if (acc > (uint64_t)UINT32_MAX) {
            return false;
        }
        digits++;
    }

    if (digits == 0u) {
        return false;
    }

    *outUid = (uint32_t)acc;
    return true;
}

#endif // HISI02A2_LOGIC_H
