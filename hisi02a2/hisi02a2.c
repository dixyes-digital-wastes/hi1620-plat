// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi02a2.c — Hi1620 (Kunpeng 920) Synopsys DesignWare APB I2C Controller Driver
//
// Binds: ACPI\HISI02A2 (250 MHz input clock, IC_COMP_TYPE = 0x44570140)
// Framework: KMDF 1.33 + SpbCx 1.1 (Windows 11 ARM64)

#include <ntifs.h>
#include <wdf.h>
#include <spbcx.h>
#include <reshub.h>
#include <acpiioct.h>
#include <wdmsec.h>
#include <initguid.h>
#include <devguid.h>

#include "plat_i2c_ioctl.h"
#include "hisi02a2_logic.h"

#define HISI02A2_POOL_TAG               '2A2H'
#define HISI02A2_TRANSFER_TIMEOUT_MS    1000u
#define HISI02A2_FAST_SPIN_ITERS        10u
#define HISI02A2_FAST_SPIN_STALL_US     5u
#define HISI02A2_PASSIVE_WAIT_MS        20u
#define HISI02A2_MAX_DISPATCH_STALL_US  50u
#define HISI02A2_MAX_DELAY_US           5000000u
#define HISI02A2_DELAY_SLICE_US         100000u
#define HISI02A2_DSD_BUF_SIZE           4096u
#define HISI02A2_UID_BUF_SIZE           256u
#define HISI02A2_DIAG_WAIT_BUSY_MS      500u
#define HISI02A2_DIAG_PROBE_TIMEOUT_MS  5u
#define HISI02A2_DIAG_XFER_TIMEOUT_MS   50u
#define HISI02A2_DIAG_FAST_STALL_US     10u
#define HISI02A2_DIAG_FAST_WINDOW_US    500u

static const CHAR gHisi02a2DriverName[] = "hisi02a2";
static const CHAR gHisi02a2ChipName[] = "Hi1620 DW APB I2C";

C_ASSERT(sizeof(PLAT_I2C_INFO) == 104u);
C_ASSERT(sizeof(PLAT_I2C_SCAN_REQ) == 24u);
C_ASSERT(sizeof(PLAT_I2C_SCAN_RESULT) == 300u);
C_ASSERT(sizeof(PLAT_I2C_XFER) == 152u);
C_ASSERT(sizeof(gHisi02a2DriverName) <= PLAT_I2C_ID_STR_MAX);
C_ASSERT(sizeof(gHisi02a2ChipName) <= PLAT_I2C_ID_STR_MAX);

#if DBG
#define Hisi02a2LogError(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, "[hisi02a2] ERR: " __VA_ARGS__)
#define Hisi02a2LogInfo(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL, "[hisi02a2] " __VA_ARGS__)
#else
#define Hisi02a2LogError(...) ((void)0)
#define Hisi02a2LogInfo(...)  ((void)0)
#endif

// Standard ACPI _DSD Device Properties UUID: daffd814-6eba-4d8c-8a91-bc9bbf4aa301
static const GUID gAcpiDevicePropertiesGuid = {
    0xdaffd814u, 0x6ebau, 0x4d8cu,
    { 0x8au, 0x91u, 0xbcu, 0x9bu, 0xbfu, 0x4au, 0xa3u, 0x01u }
};

typedef struct _HISI02A2_TARGET_CONTEXT {
    SPBTARGET Target;
    HISI02A2_TARGET_CONFIG Config;
    HISI02A2_TIMING Timing;
} HISI02A2_TARGET_CONTEXT, *PHISI02A2_TARGET_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI02A2_TARGET_CONTEXT, Hisi02a2GetTargetContext);

typedef struct _HISI02A2_TRANSFER_CURSOR {
    ULONG TransferIndex;
    size_t TransferOffset;
    size_t TransferLength;
    HISI02A2_DIRECTION Direction;
    ULONG DelayInUs;
    BOOLEAN DelayDone;
    PMDL CurrentMdl;
    size_t MdlOffset;
} HISI02A2_TRANSFER_CURSOR;

typedef struct _HISI02A2_DEVICE_CONTEXT {
    WDFDEVICE Device;
    WDFINTERRUPT Interrupt;
    WDFSPINLOCK TransferLock;
    WDFWAITLOCK DiagLock;
    WDFTIMER TimeoutTimer;
    WDFTIMER DelayTimer;

    // Hardware MMIO & capabilities
    PVOID MmioBase;
    SIZE_T MmioLength;
    BOOLEAN HardwareVerified;
    BOOLEAN DiagReady;
    volatile BOOLEAN DiagBusy;
    ULONG CompVersion;
    ULONG RxFifoDepth;
    ULONG TxFifoDepth;
    ULONG FsSpklen;
    UINT32 ControllerUid;

    // ACPI _DSD timing properties (controller defaults)
    ULONG IcClkHz;
    ULONG DefaultBusSpeedHz;
    ULONG SdaFallNs;
    ULONG SclFallNs;
    ULONG SdaHoldNs;
    BOOLEAN HasDsdFallHold;

    // Currently programmed hardware target (NULL forces full reprogram)
    PHISI02A2_TARGET_CONTEXT ConfiguredTarget;
    BOOLEAN ControllerEnabled;

    // Controller lock state (SpbCx LockController / UnlockController)
    BOOLEAN IsControllerLocked;
    SPBTARGET LockedTarget;
    BOOLEAN BusHeldWithoutStop;
    HISI02A2_DIRECTION LastLockedDir;

    // ISR -> DPC latched status (protected by Interrupt lock)
    ULONG PendingIntrStat;
    ULONG PendingAbortSource;

    // Active transfer state (protected by TransferLock)
    SPBREQUEST ActiveRequest;
    PHISI02A2_TARGET_CONTEXT ActiveTarget;
    ULONG TransferCount;
    BOOLEAN HoldBusOnComplete;
    BOOLEAN Cancelable;
    BOOLEAN DelayTimerPending;
    BOOLEAN StopDetected;
    ULONG LatchedAbortSource;
    ULONG RxOutstanding;
    size_t BytesTransferred;
    HISI02A2_DIRECTION PrevCmdDir;
    HISI02A2_TRANSFER_CURSOR TxCursor;
    HISI02A2_TRANSFER_CURSOR RxCursor;
} HISI02A2_DEVICE_CONTEXT, *PHISI02A2_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI02A2_DEVICE_CONTEXT, Hisi02a2GetDeviceContext);

typedef struct _HISI02A2_DIAG_PDO_CONTEXT {
    WDFDEVICE ParentDevice;
} HISI02A2_DIAG_PDO_CONTEXT, *PHISI02A2_DIAG_PDO_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI02A2_DIAG_PDO_CONTEXT, Hisi02a2GetDiagPdoContext);

typedef struct _HISI02A2_DIAG_FILE_CONTEXT {
    BOOLEAN IsAdmin;
} HISI02A2_DIAG_FILE_CONTEXT, *PHISI02A2_DIAG_FILE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI02A2_DIAG_FILE_CONTEXT, Hisi02a2GetDiagFileContext);

EXTERN_C __declspec(code_seg("INIT")) DRIVER_INITIALIZE DriverEntry;
static EVT_WDF_DRIVER_DEVICE_ADD EvtDriverDeviceAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE EvtDevicePrepareHardware;
static EVT_WDF_DEVICE_RELEASE_HARDWARE EvtDeviceReleaseHardware;
static EVT_WDF_DEVICE_D0_ENTRY EvtDeviceD0Entry;
static EVT_WDF_DEVICE_D0_EXIT EvtDeviceD0Exit;

static EVT_WDF_DEVICE_FILE_CREATE EvtDiagFileCreate;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL EvtDiagIoDeviceControl;

static EVT_WDF_INTERRUPT_ISR EvtInterruptIsr;
static EVT_WDF_INTERRUPT_DPC EvtInterruptDpc;
static EVT_WDF_TIMER EvtTransferTimeoutTimer;
static EVT_WDF_TIMER EvtInterTransferDelayTimer;
static EVT_WDF_REQUEST_CANCEL EvtSpbRequestCancel;

static EVT_SPB_TARGET_CONNECT EvtSpbTargetConnect;
static EVT_SPB_TARGET_DISCONNECT EvtSpbTargetDisconnect;
static EVT_SPB_CONTROLLER_LOCK EvtSpbControllerLock;
static EVT_SPB_CONTROLLER_UNLOCK EvtSpbControllerUnlock;
static EVT_SPB_CONTROLLER_READ EvtSpbIoRead;
static EVT_SPB_CONTROLLER_WRITE EvtSpbIoWrite;
static EVT_SPB_CONTROLLER_SEQUENCE EvtSpbIoSequence;

// ---------------------------------------------------------------------------
// Register Access Helpers
// ---------------------------------------------------------------------------

static __inline ULONG Hisi02a2ReadReg(
    _In_ const HISI02A2_DEVICE_CONTEXT *devCtx,
    _In_ ULONG offset
) {
    return READ_REGISTER_ULONG((PULONG)((PUCHAR)devCtx->MmioBase + offset));
}

static __inline VOID Hisi02a2WriteReg(
    _In_ const HISI02A2_DEVICE_CONTEXT *devCtx,
    _In_ ULONG offset,
    _In_ ULONG value
) {
    WRITE_REGISTER_ULONG((PULONG)((PUCHAR)devCtx->MmioBase + offset), value);
}

static NTSTATUS Hisi02a2MapErrorToNtStatus(
    _In_ HISI02A2_ERROR err
) {
    switch (err) {
    case HISI02A2_ERR_NONE:
        return STATUS_SUCCESS;
    case HISI02A2_ERR_ADDR_7BIT_NACK:
    case HISI02A2_ERR_ADDR_10BIT_NACK:
    case HISI02A2_ERR_GCALL_NACK:
        return STATUS_NO_SUCH_DEVICE;
    case HISI02A2_ERR_TXDATA_NACK:
    case HISI02A2_ERR_ARB_LOST:
    case HISI02A2_ERR_NO_RESTART:
        return STATUS_IO_DEVICE_ERROR;
    case HISI02A2_ERR_MASTER_DISABLED:
        return STATUS_INVALID_DEVICE_STATE;
    case HISI02A2_ERR_USER_ABORT:
        return STATUS_CANCELLED;
    default:
        return STATUS_IO_DEVICE_ERROR;
    }
}

static HISI02A2_DIRECTION Hisi02a2MapSpbDirection(
    _In_ SPB_TRANSFER_DIRECTION spbDir
) {
    switch (spbDir) {
    case SpbTransferDirectionToDevice:
        return HISI02A2_DIR_WRITE;
    case SpbTransferDirectionFromDevice:
        return HISI02A2_DIR_READ;
    default:
        return HISI02A2_DIR_NONE;
    }
}

// ---------------------------------------------------------------------------
// Controller Enable / Disable / Abort / Timing Configuration
// ---------------------------------------------------------------------------

// Bounded spinlock-safe disable: stalls at most 10 * 5 us = 50 us.
// Callers at PASSIVE_LEVEL can finish waiting via Hisi02a2DisableController().
static BOOLEAN Hisi02a2DisableControllerFastLocked(
    _In_ PHISI02A2_DEVICE_CONTEXT devCtx
) {
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_ENABLE, 0u);

    BOOLEAN disabled = FALSE;
    for (ULONG iter = 0u; iter < HISI02A2_FAST_SPIN_ITERS; iter++) {
        ULONG status = Hisi02a2ReadReg(devCtx, DW_I2C_REG_ENABLE_STATUS);
        if ((status & DW_I2C_ENABLE_STATUS_EN) == 0u) {
            disabled = TRUE;
            break;
        }
        KeStallExecutionProcessor(HISI02A2_FAST_SPIN_STALL_US);
    }

    (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_INTR);
    devCtx->ControllerEnabled = FALSE;
    devCtx->ConfiguredTarget = NULL;
    return disabled;
}

// PASSIVE_LEVEL disable helper: tries short fast poll, then sleeps 1 ms slices
// via KeDelayExecutionThread (no spinlock held) until IC_ENABLE_STATUS == 0.
static BOOLEAN Hisi02a2DisableController(
    _In_ PHISI02A2_DEVICE_CONTEXT devCtx
) {
    if (Hisi02a2DisableControllerFastLocked(devCtx)) {
        return TRUE;
    }

    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        LARGE_INTEGER delay1ms;
        delay1ms.QuadPart = -10000LL; // 1 ms relative
        for (ULONG ms = 0u; ms < HISI02A2_PASSIVE_WAIT_MS; ms++) {
            KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
            ULONG status = Hisi02a2ReadReg(devCtx, DW_I2C_REG_ENABLE_STATUS);
            if ((status & DW_I2C_ENABLE_STATUS_EN) == 0u) {
                (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_INTR);
                return TRUE;
            }
        }
    }

    return FALSE;
}

// Bounded spinlock-safe enable: stalls at most 10 * 5 us = 50 us.
static BOOLEAN Hisi02a2EnableControllerFastLocked(
    _In_ PHISI02A2_DEVICE_CONTEXT devCtx
) {
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_ENABLE, DW_I2C_ENABLE_EN);
    for (ULONG iter = 0u; iter < HISI02A2_FAST_SPIN_ITERS; iter++) {
        ULONG status = Hisi02a2ReadReg(devCtx, DW_I2C_REG_ENABLE_STATUS);
        if ((status & DW_I2C_ENABLE_STATUS_EN) != 0u) {
            devCtx->ControllerEnabled = TRUE;
            return TRUE;
        }
        KeStallExecutionProcessor(HISI02A2_FAST_SPIN_STALL_US);
    }
    return FALSE;
}

// Bounded spinlock-safe abort + disable for DISPATCH_LEVEL paths (TimeoutTimer,
// RequestCancel, DPC errors, Unlock/Disconnect). Combined stall is strictly
// capped at <= 10 * 5 us = 50 us; the next PASSIVE_LEVEL start or D0Exit
// verifies IC_ENABLE_STATUS == 0 if hardware is still draining a bus STOP.
static VOID Hisi02a2AbortAndDisableFastLocked(
    _In_ PHISI02A2_DEVICE_CONTEXT devCtx
) {
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);

    ULONG itersLeft = HISI02A2_FAST_SPIN_ITERS;
    if (devCtx->ControllerEnabled && devCtx->CompVersion >= DW_I2C_VER_ABORT_MIN) {
        Hisi02a2WriteReg(devCtx, DW_I2C_REG_ENABLE, DW_I2C_ENABLE_EN | DW_I2C_ENABLE_ABORT);
        ULONG abortIters = HISI02A2_FAST_SPIN_ITERS / 2u;
        for (ULONG iter = 0u; iter < abortIters; iter++) {
            ULONG en = Hisi02a2ReadReg(devCtx, DW_I2C_REG_ENABLE);
            if ((en & DW_I2C_ENABLE_ABORT) == 0u) {
                break;
            }
            KeStallExecutionProcessor(HISI02A2_FAST_SPIN_STALL_US);
            itersLeft--;
        }
        (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_TX_ABRT_SOURCE);
        (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_TX_ABRT);
    }

    Hisi02a2WriteReg(devCtx, DW_I2C_REG_ENABLE, 0u);
    for (ULONG iter = 0u; iter < itersLeft; iter++) {
        ULONG status = Hisi02a2ReadReg(devCtx, DW_I2C_REG_ENABLE_STATUS);
        if ((status & DW_I2C_ENABLE_STATUS_EN) == 0u) {
            break;
        }
        KeStallExecutionProcessor(HISI02A2_FAST_SPIN_STALL_US);
    }

    (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_INTR);
    devCtx->ControllerEnabled = FALSE;
    devCtx->ConfiguredTarget = NULL;
}

static VOID Hisi02a2ProgramTimingsWhileDisabled(
    _In_ const HISI02A2_DEVICE_CONTEXT *devCtx,
    _In_ const HISI02A2_TIMING *timing
) {
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_SS_SCL_HCNT, timing->ssHcnt);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_SS_SCL_LCNT, timing->ssLcnt);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_FS_SCL_HCNT, timing->fsHcnt);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_FS_SCL_LCNT, timing->fsLcnt);

    if (devCtx->CompVersion >= DW_I2C_VER_SDA_HOLD_MIN) {
        Hisi02a2WriteReg(devCtx, DW_I2C_REG_SDA_HOLD, timing->sdaHold);
    }
}

static NTSTATUS Hisi02a2ProgramAndEnableTargetLocked(
    _In_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_ PHISI02A2_TARGET_CONTEXT targetCtx
) {
    Hisi02a2ProgramTimingsWhileDisabled(devCtx, &targetCtx->Timing);

    ULONG icCon = Hisi02a2BuildCon(
        targetCtx->Timing.speedMode,
        targetCtx->Config.is10BitAddress);
    ULONG icTar = Hisi02a2BuildTar(
        targetCtx->Config.slaveAddress,
        targetCtx->Config.is10BitAddress);

    Hisi02a2WriteReg(devCtx, DW_I2C_REG_CON, icCon);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_TAR, icTar);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_TX_TL, Hisi02a2ComputeTxThreshold(devCtx->TxFifoDepth));
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_RX_TL, 0u);
    (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_INTR);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);

    if (!Hisi02a2EnableControllerFastLocked(devCtx)) {
        Hisi02a2LogError("Failed to enable controller for target 0x%X\n", targetCtx->Config.slaveAddress);
        return STATUS_IO_TIMEOUT;
    }

    devCtx->ConfiguredTarget = targetCtx;
    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------
// ACPI _DSD Query (Reads Hi1620 DSDT Timing Properties, Fallback to Presets)
// ---------------------------------------------------------------------------

static size_t Hisi02a2AcpiArgLength(
    _In_ const ACPI_METHOD_ARGUMENT UNALIGNED *arg
) {
    size_t dataLen = (arg->DataLength > sizeof(ULONG))
        ? (size_t)arg->DataLength
        : sizeof(ULONG);
    return (size_t)FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) + dataLen;
}

static BOOLEAN Hisi02a2MatchAcpiKey(
    _In_ const ACPI_METHOD_ARGUMENT UNALIGNED *keyArg,
    _In_z_ const CHAR *expectedName
) {
    if (keyArg->Type != ACPI_METHOD_ARGUMENT_STRING || keyArg->DataLength == 0u) {
        return FALSE;
    }
    size_t expectedLen = strlen(expectedName);
    if ((size_t)keyArg->DataLength < expectedLen + 1u) {
        return FALSE;
    }
    return (RtlCompareMemory(keyArg->Data, expectedName, expectedLen + 1u) == expectedLen + 1u);
}

static VOID Hisi02a2ParseDsdPackage(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_ const UCHAR *pkgStart,
    _In_ size_t pkgLength
) {
    const UCHAR *pkgEnd = pkgStart + pkgLength;
    const UCHAR *cursor = pkgStart;
    BOOLEAN foundSdaFall = FALSE;
    BOOLEAN foundSclFall = FALSE;
    BOOLEAN foundSdaHold = FALSE;

    while ((size_t)(pkgEnd - cursor) >= (size_t)FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data)) {
        const ACPI_METHOD_ARGUMENT UNALIGNED *entry =
            (const ACPI_METHOD_ARGUMENT UNALIGNED *)cursor;
        size_t entryLen = Hisi02a2AcpiArgLength(entry);
        if (entryLen == 0u || entryLen > (size_t)(pkgEnd - cursor)) {
            break;
        }

        if (entry->Type == ACPI_METHOD_ARGUMENT_PACKAGE &&
            (size_t)entry->DataLength >= (size_t)FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data)) {
            const UCHAR *subStart = entry->Data;
            const UCHAR *subEnd = entry->Data + entry->DataLength;
            const ACPI_METHOD_ARGUMENT UNALIGNED *keyArg =
                (const ACPI_METHOD_ARGUMENT UNALIGNED *)subStart;
            size_t keyLen = Hisi02a2AcpiArgLength(keyArg);

            if (keyLen > 0u &&
                keyLen < (size_t)(subEnd - subStart) &&
                (size_t)(subEnd - (subStart + keyLen)) >= (size_t)FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data)) {
                const ACPI_METHOD_ARGUMENT UNALIGNED *valArg =
                    (const ACPI_METHOD_ARGUMENT UNALIGNED *)(subStart + keyLen);
                size_t valLen = Hisi02a2AcpiArgLength(valArg);
                if (valLen > 0u &&
                    valLen <= (size_t)(subEnd - (const UCHAR *)valArg) &&
                    valArg->Type == ACPI_METHOD_ARGUMENT_INTEGER) {
                    if (Hisi02a2MatchAcpiKey(keyArg, "clock-frequency")) {
                        if (valArg->Argument > 0u && valArg->Argument <= HISI02A2_SPEED_FAST_PLUS_HZ) {
                            devCtx->DefaultBusSpeedHz = valArg->Argument;
                        }
                    } else if (Hisi02a2MatchAcpiKey(keyArg, "i2c-sda-falling-time-ns")) {
                        devCtx->SdaFallNs = valArg->Argument;
                        foundSdaFall = TRUE;
                    } else if (Hisi02a2MatchAcpiKey(keyArg, "i2c-scl-falling-time-ns")) {
                        devCtx->SclFallNs = valArg->Argument;
                        foundSclFall = TRUE;
                    } else if (Hisi02a2MatchAcpiKey(keyArg, "i2c-sda-hold-time-ns")) {
                        devCtx->SdaHoldNs = valArg->Argument;
                        foundSdaHold = TRUE;
                    }
                }
            }
        }

        cursor += entryLen;
    }

    if (foundSdaFall || foundSclFall || foundSdaHold) {
        devCtx->HasDsdFallHold = TRUE;
    }
}

static VOID Hisi02a2QueryAcpiDsd(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx
) {
    // Initialize safe Hi1620 defaults before querying ACPI _DSD.
    devCtx->IcClkHz = HISI02A2_DEFAULT_IC_CLK_HZ;
    devCtx->DefaultBusSpeedHz = HISI02A2_SPEED_STANDARD_HZ;
    devCtx->SdaFallNs = HISI02A2_SS_SDA_FALL_NS;
    devCtx->SclFallNs = HISI02A2_SS_SCL_FALL_NS;
    devCtx->SdaHoldNs = HISI02A2_SS_SDA_HOLD_NS;
    devCtx->HasDsdFallHold = FALSE;

    PACPI_EVAL_OUTPUT_BUFFER outBuf = (PACPI_EVAL_OUTPUT_BUFFER)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        HISI02A2_DSD_BUF_SIZE,
        HISI02A2_POOL_TAG);
    if (outBuf == NULL) {
        return;
    }

    ACPI_EVAL_INPUT_BUFFER inBuf;
    RtlZeroMemory(&inBuf, sizeof(inBuf));
    inBuf.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
    inBuf.MethodName[0] = '_';
    inBuf.MethodName[1] = 'D';
    inBuf.MethodName[2] = 'S';
    inBuf.MethodName[3] = 'D';

    WDF_MEMORY_DESCRIPTOR inDesc;
    WDF_MEMORY_DESCRIPTOR outDesc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &inBuf, sizeof(inBuf));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, outBuf, HISI02A2_DSD_BUF_SIZE);

    WDF_REQUEST_SEND_OPTIONS sendOpts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&sendOpts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&sendOpts, WDF_REL_TIMEOUT_IN_MS(500));

    ULONG_PTR bytesReturned = 0;
    NTSTATUS status = WdfIoTargetSendIoctlSynchronously(
        WdfDeviceGetIoTarget(devCtx->Device),
        NULL,
        IOCTL_ACPI_EVAL_METHOD,
        &inDesc,
        &outDesc,
        &sendOpts,
        &bytesReturned);

    if (NT_SUCCESS(status) &&
        bytesReturned >= (ULONG_PTR)FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument) &&
        outBuf->Signature == ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE &&
        outBuf->Length >= (ULONG)FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument) &&
        outBuf->Length <= bytesReturned) {
        const UCHAR *argStart = (const UCHAR *)outBuf->Argument;
        const UCHAR *argEnd = (const UCHAR *)outBuf + outBuf->Length;
        const UCHAR *cursor = argStart;

        while ((size_t)(argEnd - cursor) >= (size_t)FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data)) {
            const ACPI_METHOD_ARGUMENT UNALIGNED *uuidArg =
                (const ACPI_METHOD_ARGUMENT UNALIGNED *)cursor;
            size_t uuidArgLen = Hisi02a2AcpiArgLength(uuidArg);
            if (uuidArgLen == 0u || uuidArgLen > (size_t)(argEnd - cursor)) {
                break;
            }
            const UCHAR *nextCursor = cursor + uuidArgLen;
            if ((size_t)(argEnd - nextCursor) < (size_t)FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data)) {
                break;
            }
            const ACPI_METHOD_ARGUMENT UNALIGNED *pkgArg =
                (const ACPI_METHOD_ARGUMENT UNALIGNED *)nextCursor;
            size_t pkgArgLen = Hisi02a2AcpiArgLength(pkgArg);
            if (pkgArgLen == 0u || pkgArgLen > (size_t)(argEnd - nextCursor)) {
                break;
            }

            if (uuidArg->Type == ACPI_METHOD_ARGUMENT_BUFFER &&
                uuidArg->DataLength == sizeof(GUID) &&
                RtlCompareMemory(uuidArg->Data, &gAcpiDevicePropertiesGuid, sizeof(GUID)) == sizeof(GUID) &&
                pkgArg->Type == ACPI_METHOD_ARGUMENT_PACKAGE) {
                Hisi02a2ParseDsdPackage(devCtx, pkgArg->Data, (size_t)pkgArg->DataLength);
                break;
            }

            cursor = nextCursor + pkgArgLen;
        }
    }

    ExFreePoolWithTag(outBuf, HISI02A2_POOL_TAG);

    if (!devCtx->HasDsdFallHold) {
        uint32_t sdaFall = 0u, sclFall = 0u, sdaHold = 0u;
        Hisi02a2GetDefaultFallHoldNs(devCtx->DefaultBusSpeedHz, &sdaFall, &sclFall, &sdaHold);
        devCtx->SdaFallNs = sdaFall;
        devCtx->SclFallNs = sclFall;
        devCtx->SdaHoldNs = sdaHold;
    }

    Hisi02a2LogInfo(
        "ACPI _DSD timing: speed=%lu Hz, sda-fall=%lu ns, scl-fall=%lu ns, sda-hold=%lu ns\n",
        devCtx->DefaultBusSpeedHz,
        devCtx->SdaFallNs,
        devCtx->SclFallNs,
        devCtx->SdaHoldNs);
}

static VOID Hisi02a2QueryAcpiUid(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx
) {
    devCtx->ControllerUid = 0xFFFFFFFFu;

    PACPI_EVAL_OUTPUT_BUFFER outBuf = (PACPI_EVAL_OUTPUT_BUFFER)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        HISI02A2_UID_BUF_SIZE,
        HISI02A2_POOL_TAG);
    if (outBuf == NULL) {
        return;
    }

    ACPI_EVAL_INPUT_BUFFER inBuf;
    RtlZeroMemory(&inBuf, sizeof(inBuf));
    inBuf.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
    inBuf.MethodName[0] = '_';
    inBuf.MethodName[1] = 'U';
    inBuf.MethodName[2] = 'I';
    inBuf.MethodName[3] = 'D';

    WDF_MEMORY_DESCRIPTOR inDesc;
    WDF_MEMORY_DESCRIPTOR outDesc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &inBuf, sizeof(inBuf));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, outBuf, HISI02A2_UID_BUF_SIZE);

    WDF_REQUEST_SEND_OPTIONS sendOpts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&sendOpts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&sendOpts, WDF_REL_TIMEOUT_IN_MS(500));

    ULONG_PTR bytesReturned = 0u;
    NTSTATUS status = WdfIoTargetSendIoctlSynchronously(
        WdfDeviceGetIoTarget(devCtx->Device),
        NULL,
        IOCTL_ACPI_EVAL_METHOD,
        &inDesc,
        &outDesc,
        &sendOpts,
        &bytesReturned);

    if (NT_SUCCESS(status) &&
        bytesReturned >= (ULONG_PTR)FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument) &&
        outBuf->Signature == ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE &&
        outBuf->Count >= 1u &&
        outBuf->Length >= (ULONG)FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument) &&
        outBuf->Length <= bytesReturned) {
        size_t payloadBytes =
            (size_t)outBuf->Length - (size_t)FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument);
        if (payloadBytes >= (size_t)FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data)) {
            const ACPI_METHOD_ARGUMENT UNALIGNED *arg = &outBuf->Argument[0];
            size_t argLen = Hisi02a2AcpiArgLength(arg);
            if (argLen > 0u && argLen <= payloadBytes) {
                if (arg->Type == ACPI_METHOD_ARGUMENT_INTEGER) {
                    devCtx->ControllerUid = (UINT32)arg->Argument;
                } else if (arg->Type == ACPI_METHOD_ARGUMENT_STRING) {
                    uint32_t parsedUid = 0u;
                    if (Hisi02a2ParseDecimalUid(arg->Data, (size_t)arg->DataLength, &parsedUid)) {
                        devCtx->ControllerUid = parsedUid;
                    }
                }
            }
        }
    }

    ExFreePoolWithTag(outBuf, HISI02A2_POOL_TAG);

    Hisi02a2LogInfo("ACPI _UID: %u\n", devCtx->ControllerUid);
}

// ---------------------------------------------------------------------------
// Chained-MDL Cursor Helpers
// ---------------------------------------------------------------------------

static NTSTATUS Hisi02a2ValidateAllTransfers(
    _In_ SPBREQUEST request,
    _In_ ULONG transferCount,
    _Out_opt_ ULONG *outFirstDelayUs
) {
    if (outFirstDelayUs != NULL) {
        *outFirstDelayUs = 0u;
    }
    if (transferCount == 0u) {
        return STATUS_INVALID_PARAMETER;
    }

    for (ULONG i = 0u; i < transferCount; i++) {
        SPB_TRANSFER_DESCRIPTOR desc;
        SPB_TRANSFER_DESCRIPTOR_INIT(&desc);
        PMDL mdl = NULL;

        SpbRequestGetTransferParameters(request, i, &desc, &mdl);

        HISI02A2_DIRECTION dir = Hisi02a2MapSpbDirection(desc.Direction);
        if (dir == HISI02A2_DIR_NONE || desc.TransferLength == 0u || mdl == NULL) {
            return STATUS_INVALID_PARAMETER;
        }
        if (i == 0u && outFirstDelayUs != NULL) {
            *outFirstDelayUs = desc.DelayInUs;
        }
    }

    return STATUS_SUCCESS;
}

static NTSTATUS Hisi02a2LoadTransferCursor(
    _In_ SPBREQUEST request,
    _In_ ULONG transferIndex,
    _Out_ HISI02A2_TRANSFER_CURSOR *cursor
) {
    RtlZeroMemory(cursor, sizeof(*cursor));

    SPB_TRANSFER_DESCRIPTOR desc;
    SPB_TRANSFER_DESCRIPTOR_INIT(&desc);
    PMDL mdl = NULL;

    SpbRequestGetTransferParameters(request, transferIndex, &desc, &mdl);

    HISI02A2_DIRECTION dir = Hisi02a2MapSpbDirection(desc.Direction);
    if (dir == HISI02A2_DIR_NONE || desc.TransferLength == 0u || mdl == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    cursor->TransferIndex = transferIndex;
    cursor->TransferOffset = 0u;
    cursor->TransferLength = desc.TransferLength;
    cursor->Direction = dir;
    cursor->DelayInUs = desc.DelayInUs;
    cursor->DelayDone = (desc.DelayInUs == 0u);
    cursor->CurrentMdl = mdl;
    cursor->MdlOffset = 0u;
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi02a2AdvanceMdlCursor(
    _Inout_ HISI02A2_TRANSFER_CURSOR *cursor,
    _Outptr_ UCHAR **bytePtr
) {
    while (cursor->CurrentMdl != NULL) {
        ULONG mdlLen = MmGetMdlByteCount(cursor->CurrentMdl);
        if (cursor->MdlOffset < mdlLen) {
            UCHAR *mapped = (UCHAR *)MmGetSystemAddressForMdlSafe(
                cursor->CurrentMdl,
                NormalPagePriority | MdlMappingNoExecute);
            if (mapped == NULL) {
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            *bytePtr = mapped + cursor->MdlOffset;
            cursor->MdlOffset++;
            cursor->TransferOffset++;
            return STATUS_SUCCESS;
        }
        cursor->CurrentMdl = cursor->CurrentMdl->Next;
        cursor->MdlOffset = 0u;
    }

    return STATUS_BUFFER_TOO_SMALL;
}

// ---------------------------------------------------------------------------
// Active Transfer Completion Helper
// ---------------------------------------------------------------------------

// Caller must hold devCtx->TransferLock. Detaches ActiveRequest if caller owns
// completion; sets *outRequestToComplete to NULL if cancel routine took over.
static VOID Hisi02a2DetachRequestLocked(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _Out_ SPBREQUEST *outRequestToComplete,
    _Out_ size_t *outBytesTransferred
) {
    SPBREQUEST req = devCtx->ActiveRequest;
    *outRequestToComplete = NULL;
    *outBytesTransferred = devCtx->BytesTransferred;

    if (req == NULL) {
        return;
    }

    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);
    (void)WdfTimerStop(devCtx->TimeoutTimer, FALSE);
    (void)WdfTimerStop(devCtx->DelayTimer, FALSE);
    devCtx->DelayTimerPending = FALSE;

    if (devCtx->Cancelable) {
        devCtx->Cancelable = FALSE;
        NTSTATUS unmarkStatus = WdfRequestUnmarkCancelable((WDFREQUEST)req);
        if (unmarkStatus == STATUS_CANCELLED) {
            // EvtSpbRequestCancel is already scheduled to complete this request.
            devCtx->ActiveRequest = NULL;
            devCtx->ActiveTarget = NULL;
            return;
        }
    }

    devCtx->ActiveRequest = NULL;
    devCtx->ActiveTarget = NULL;
    *outRequestToComplete = req;
}

// ---------------------------------------------------------------------------
// Core FIFO Service State Machine (Runs under TransferLock at <= DISPATCH_LEVEL)
// ---------------------------------------------------------------------------

static VOID Hisi02a2HandleAbortLocked(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _Out_ SPBREQUEST *outRequestToComplete,
    _Out_ NTSTATUS *outStatus,
    _Out_ size_t *outBytesTransferred
) {
    ULONG abortSrc = devCtx->LatchedAbortSource;
    HISI02A2_ERROR err = Hisi02a2ClassifyAbort(abortSrc);
    NTSTATUS abrtNtStatus = Hisi02a2MapErrorToNtStatus(err);
    Hisi02a2LogInfo(
        "Transfer aborted: target=0x%X abrtSrc=0x%08lX err=%d status=0x%08lX\n",
        devCtx->ActiveTarget ? devCtx->ActiveTarget->Config.slaveAddress : 0u,
        abortSrc,
        (int)err,
        abrtNtStatus);

    if (err == HISI02A2_ERR_ADDR_7BIT_NACK ||
        err == HISI02A2_ERR_ADDR_10BIT_NACK ||
        err == HISI02A2_ERR_GCALL_NACK) {
        devCtx->BytesTransferred = 0u;
    } else if (err == HISI02A2_ERR_TXDATA_NACK) {
        size_t txFlushCnt = (size_t)Hisi02a2ExtractTxFlushCnt(abortSrc);
        if (txFlushCnt > devCtx->BytesTransferred) {
            devCtx->BytesTransferred = 0u;
        } else {
            devCtx->BytesTransferred -= txFlushCnt;
        }
    }

    devCtx->BusHeldWithoutStop = FALSE;
    devCtx->LastLockedDir = HISI02A2_DIR_NONE;
    devCtx->RxOutstanding = 0u;
    (void)Hisi02a2DisableControllerFastLocked(devCtx);

    Hisi02a2DetachRequestLocked(devCtx, outRequestToComplete, outBytesTransferred);
    *outStatus = abrtNtStatus;
}

static VOID Hisi02a2ServiceTransferLocked(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _Out_ SPBREQUEST *outRequestToComplete,
    _Out_ NTSTATUS *outStatus,
    _Out_ size_t *outBytesTransferred
) {
    *outRequestToComplete = NULL;
    *outStatus = STATUS_PENDING;
    *outBytesTransferred = 0u;

    if (devCtx->ActiveRequest == NULL) {
        return;
    }

    // 1. Drain all available RX bytes first to maximize RX FIFO headroom.
    while (devCtx->RxCursor.TransferIndex < devCtx->TransferCount) {
        if (devCtx->RxCursor.Direction == HISI02A2_DIR_WRITE) {
            ULONG nextIdx = devCtx->RxCursor.TransferIndex + 1u;
            if (nextIdx < devCtx->TransferCount) {
                NTSTATUS loadSt = Hisi02a2LoadTransferCursor(
                    devCtx->ActiveRequest, nextIdx, &devCtx->RxCursor);
                if (!NT_SUCCESS(loadSt)) {
                    Hisi02a2AbortAndDisableFastLocked(devCtx);
                    devCtx->BusHeldWithoutStop = FALSE;
                    devCtx->LastLockedDir = HISI02A2_DIR_NONE;
                    devCtx->RxOutstanding = 0u;
                    Hisi02a2DetachRequestLocked(devCtx, outRequestToComplete, outBytesTransferred);
                    *outStatus = loadSt;
                    return;
                }
            } else {
                devCtx->RxCursor.TransferIndex = nextIdx;
            }
            continue;
        }

        ULONG rxFlr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RXFLR);
        if (rxFlr == 0u) {
            break;
        }

        while (rxFlr > 0u && devCtx->RxCursor.TransferOffset < devCtx->RxCursor.TransferLength) {
            UCHAR *dstByte = NULL;
            NTSTATUS mapSt = Hisi02a2AdvanceMdlCursor(&devCtx->RxCursor, &dstByte);
            if (!NT_SUCCESS(mapSt)) {
                Hisi02a2AbortAndDisableFastLocked(devCtx);
                devCtx->BusHeldWithoutStop = FALSE;
                devCtx->LastLockedDir = HISI02A2_DIR_NONE;
                devCtx->RxOutstanding = 0u;
                Hisi02a2DetachRequestLocked(devCtx, outRequestToComplete, outBytesTransferred);
                *outStatus = mapSt;
                return;
            }

            ULONG raw = Hisi02a2ReadReg(devCtx, DW_I2C_REG_DATA_CMD);
            *dstByte = (UCHAR)(raw & DW_I2C_DATA_CMD_DATA_MASK);
            if (devCtx->RxOutstanding > 0u) {
                devCtx->RxOutstanding--;
            }
            devCtx->BytesTransferred++;
            rxFlr--;
        }

        if (devCtx->RxCursor.TransferOffset >= devCtx->RxCursor.TransferLength) {
            ULONG nextIdx = devCtx->RxCursor.TransferIndex + 1u;
            if (nextIdx < devCtx->TransferCount) {
                NTSTATUS loadSt = Hisi02a2LoadTransferCursor(
                    devCtx->ActiveRequest, nextIdx, &devCtx->RxCursor);
                if (!NT_SUCCESS(loadSt)) {
                    Hisi02a2AbortAndDisableFastLocked(devCtx);
                    devCtx->BusHeldWithoutStop = FALSE;
                    devCtx->LastLockedDir = HISI02A2_DIR_NONE;
                    devCtx->RxOutstanding = 0u;
                    Hisi02a2DetachRequestLocked(devCtx, outRequestToComplete, outBytesTransferred);
                    *outStatus = loadSt;
                    return;
                }
            } else {
                devCtx->RxCursor.TransferIndex = nextIdx;
            }
        }
    }

    // 2. Check for latched hardware TX abort (NACK, arb lost, etc.).
    if (devCtx->LatchedAbortSource != 0u) {
        Hisi02a2HandleAbortLocked(devCtx, outRequestToComplete, outStatus, outBytesTransferred);
        return;
    }

    // 3. Push TX data / READ commands into TX FIFO within TX & RX headroom.
    BOOLEAN txBlockedOnRx = FALSE;
    while (devCtx->TxCursor.TransferIndex < devCtx->TransferCount) {
        // Honor optional inter-transfer delay once prior bus activity drains.
        if (!devCtx->TxCursor.DelayDone && devCtx->TxCursor.TransferOffset == 0u) {
            ULONG txFlrNow = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TXFLR);
            if (txFlrNow > 0u || devCtx->RxOutstanding > 0u) {
                break;
            }
            ULONG delayUs = devCtx->TxCursor.DelayInUs;
            if (delayUs <= HISI02A2_MAX_DISPATCH_STALL_US) {
                KeStallExecutionProcessor(delayUs);
                devCtx->TxCursor.DelayDone = TRUE;
            } else {
                // Never stall > 50 us under spinlock; schedule bounded DelayTimer.
                if (!devCtx->DelayTimerPending) {
                    if (delayUs > HISI02A2_MAX_DELAY_US) {
                        delayUs = HISI02A2_MAX_DELAY_US;
                    }
                    devCtx->DelayTimerPending = TRUE;
                    LONGLONG dueTime100ns = -((LONGLONG)delayUs * 10LL);
                    (void)WdfTimerStart(devCtx->DelayTimer, dueTime100ns);
                }
                break;
            }
        }

        BOOLEAN isRead = (devCtx->TxCursor.Direction == HISI02A2_DIR_READ);
        ULONG txFlr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TXFLR);
        ULONG rxFlr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RXFLR);
        ULONG budget = Hisi02a2ComputeTxBudget(
            devCtx->TxFifoDepth,
            devCtx->RxFifoDepth,
            txFlr,
            rxFlr,
            devCtx->RxOutstanding,
            (isRead != FALSE));

        if (budget == 0u) {
            if (isRead && txFlr < devCtx->TxFifoDepth) {
                txBlockedOnRx = TRUE;
            }
            break;
        }

        while (budget > 0u && devCtx->TxCursor.TransferOffset < devCtx->TxCursor.TransferLength) {
            BOOLEAN isFirstByte = (devCtx->TxCursor.TransferOffset == 0u);
            BOOLEAN isLastByte = (devCtx->TxCursor.TransferOffset + 1u == devCtx->TxCursor.TransferLength);
            BOOLEAN isLastTransfer = (devCtx->TxCursor.TransferIndex + 1u == devCtx->TransferCount);

            UCHAR txByte = 0u;
            if (!isRead) {
                UCHAR *srcByte = NULL;
                NTSTATUS mapSt = Hisi02a2AdvanceMdlCursor(&devCtx->TxCursor, &srcByte);
                if (!NT_SUCCESS(mapSt)) {
                    Hisi02a2AbortAndDisableFastLocked(devCtx);
                    devCtx->BusHeldWithoutStop = FALSE;
                    devCtx->LastLockedDir = HISI02A2_DIR_NONE;
                    devCtx->RxOutstanding = 0u;
                    Hisi02a2DetachRequestLocked(devCtx, outRequestToComplete, outBytesTransferred);
                    *outStatus = mapSt;
                    return;
                }
                txByte = *srcByte;
            } else {
                devCtx->TxCursor.TransferOffset++;
            }

            ULONG cmd = Hisi02a2BuildDataCmd(
                txByte,
                devCtx->TxCursor.Direction,
                devCtx->PrevCmdDir,
                (isFirstByte != FALSE),
                (isLastByte != FALSE),
                (isLastTransfer != FALSE),
                (devCtx->HoldBusOnComplete != FALSE),
                false);

            Hisi02a2WriteReg(devCtx, DW_I2C_REG_DATA_CMD, cmd);

            if (isRead) {
                devCtx->RxOutstanding++;
            } else {
                devCtx->BytesTransferred++;
            }
            budget--;
        }

        if (devCtx->TxCursor.TransferOffset >= devCtx->TxCursor.TransferLength) {
            devCtx->PrevCmdDir = devCtx->TxCursor.Direction;
            ULONG nextIdx = devCtx->TxCursor.TransferIndex + 1u;
            if (nextIdx < devCtx->TransferCount) {
                NTSTATUS loadSt = Hisi02a2LoadTransferCursor(
                    devCtx->ActiveRequest, nextIdx, &devCtx->TxCursor);
                if (!NT_SUCCESS(loadSt)) {
                    Hisi02a2AbortAndDisableFastLocked(devCtx);
                    devCtx->BusHeldWithoutStop = FALSE;
                    devCtx->LastLockedDir = HISI02A2_DIR_NONE;
                    devCtx->RxOutstanding = 0u;
                    Hisi02a2DetachRequestLocked(devCtx, outRequestToComplete, outBytesTransferred);
                    *outStatus = loadSt;
                    return;
                }
            } else {
                devCtx->TxCursor.TransferIndex = nextIdx;
            }
        }
    }

    // 4. Evaluate completion conditions.
    BOOLEAN txAllIssued = (devCtx->TxCursor.TransferIndex >= devCtx->TransferCount);
    BOOLEAN rxAllDone = (devCtx->RxCursor.TransferIndex >= devCtx->TransferCount) &&
                        (devCtx->RxOutstanding == 0u);

    if (txAllIssued && rxAllDone) {
        if (!devCtx->HoldBusOnComplete) {
            if (devCtx->StopDetected) {
                devCtx->BusHeldWithoutStop = FALSE;
                devCtx->LastLockedDir = HISI02A2_DIR_NONE;
                Hisi02a2DetachRequestLocked(devCtx, outRequestToComplete, outBytesTransferred);
                *outStatus = STATUS_SUCCESS;
                return;
            }
        } else {
            // Locked sequence: no STOP will be emitted; complete once TX FIFO drains
            // AND verify RAW_INTR_STAT has no latched TX_ABRT.
            if (Hisi02a2ReadReg(devCtx, DW_I2C_REG_TXFLR) == 0u) {
                ULONG rawStat = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RAW_INTR_STAT);
                if ((rawStat & DW_I2C_INTR_TX_ABRT) != 0u) {
                    ULONG abrtSrc = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TX_ABRT_SOURCE);
                    (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_TX_ABRT);
                    devCtx->LatchedAbortSource |= (abrtSrc != 0u) ? abrtSrc : DW_I2C_ABRT_USER_ABRT;
                    Hisi02a2HandleAbortLocked(
                        devCtx, outRequestToComplete, outStatus, outBytesTransferred);
                    return;
                }
                devCtx->BusHeldWithoutStop = TRUE;
                devCtx->LastLockedDir = devCtx->PrevCmdDir;
                Hisi02a2DetachRequestLocked(devCtx, outRequestToComplete, outBytesTransferred);
                *outStatus = STATUS_SUCCESS;
                return;
            }
        }
    }

    // 5. Arm interrupt mask & FIFO watermarks for next hardware event.
    ULONG intrMask = DW_I2C_INTR_TX_ABRT;
    if (!devCtx->HoldBusOnComplete) {
        intrMask |= DW_I2C_INTR_STOP_DET;
    }

    if (!devCtx->DelayTimerPending) {
        if (!txAllIssued && !txBlockedOnRx) {
            ULONG txTl = (!devCtx->TxCursor.DelayDone && devCtx->TxCursor.TransferOffset == 0u)
                ? 0u
                : Hisi02a2ComputeTxThreshold(devCtx->TxFifoDepth);
            Hisi02a2WriteReg(devCtx, DW_I2C_REG_TX_TL, txTl);
            intrMask |= DW_I2C_INTR_TX_EMPTY;
        } else if (txAllIssued && devCtx->HoldBusOnComplete && rxAllDone) {
            // Wait for TX FIFO to reach 0 when holding bus without STOP.
            Hisi02a2WriteReg(devCtx, DW_I2C_REG_TX_TL, 0u);
            intrMask |= DW_I2C_INTR_TX_EMPTY;
        }
    }

    if (!rxAllDone) {
        size_t rxRemaining = (devCtx->RxCursor.TransferIndex < devCtx->TransferCount &&
                              devCtx->RxCursor.Direction == HISI02A2_DIR_READ)
            ? (devCtx->RxCursor.TransferLength - devCtx->RxCursor.TransferOffset)
            : (size_t)devCtx->RxOutstanding;
        Hisi02a2WriteReg(
            devCtx,
            DW_I2C_REG_RX_TL,
            Hisi02a2ComputeRxThreshold(rxRemaining, devCtx->RxFifoDepth));
        intrMask |= DW_I2C_INTR_RX_FULL;
    }

    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, intrMask);
}

// ---------------------------------------------------------------------------
// Interrupt ISR, DPC, Timeout Timer, and Request Cancellation
// ---------------------------------------------------------------------------

static BOOLEAN EvtInterruptIsr(
    _In_ WDFINTERRUPT Interrupt,
    _In_ ULONG MessageID
) {
    UNREFERENCED_PARAMETER(MessageID);

    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(WdfInterruptGetDevice(Interrupt));
    if (devCtx->MmioBase == NULL || !devCtx->HardwareVerified || devCtx->DiagBusy) {
        return FALSE;
    }

    ULONG stat = Hisi02a2ReadReg(devCtx, DW_I2C_REG_INTR_STAT);
    if ((stat & ~DW_I2C_INTR_ACTIVITY) == 0u) {
        return FALSE;
    }

    // Clear ONLY observed software-clearable bits individually — never blanket-read
    // DW_I2C_REG_CLR_INTR (0x40), which could swallow a concurrently arriving
    // STOP_DET or TX_ABRT bit before software sees it.
    ULONG abrtSource = 0u;
    if ((stat & DW_I2C_INTR_TX_ABRT) != 0u) {
        // Must read IC_TX_ABRT_SOURCE BEFORE clearing CLR_TX_ABRT.
        abrtSource = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TX_ABRT_SOURCE);
        (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_TX_ABRT);
    }
    if ((stat & DW_I2C_INTR_STOP_DET) != 0u) {
        (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_STOP_DET);
    }

    // Mask interrupts so level-triggered RX_FULL/TX_EMPTY stay silent until DPC runs.
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);

    devCtx->PendingIntrStat |= stat;
    devCtx->PendingAbortSource |= abrtSource;

    (void)WdfInterruptQueueDpcForIsr(Interrupt);
    return TRUE;
}

static VOID EvtInterruptDpc(
    _In_ WDFINTERRUPT Interrupt,
    _In_ WDFOBJECT AssociatedObject
) {
    UNREFERENCED_PARAMETER(AssociatedObject);

    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(WdfInterruptGetDevice(Interrupt));
    SPBREQUEST reqToComplete = NULL;
    NTSTATUS completeStatus = STATUS_PENDING;
    size_t bytesTransferred = 0u;

    WdfSpinLockAcquire(devCtx->TransferLock);

    WdfInterruptAcquireLock(Interrupt);
    ULONG stat = devCtx->PendingIntrStat;
    ULONG abrtSource = devCtx->PendingAbortSource;
    devCtx->PendingIntrStat = 0u;
    devCtx->PendingAbortSource = 0u;
    WdfInterruptReleaseLock(Interrupt);

    if (devCtx->ActiveRequest != NULL) {
        if ((stat & DW_I2C_INTR_STOP_DET) != 0u) {
            devCtx->StopDetected = TRUE;
        }
        if ((stat & DW_I2C_INTR_TX_ABRT) != 0u) {
            devCtx->LatchedAbortSource |= (abrtSource != 0u) ? abrtSource : DW_I2C_ABRT_USER_ABRT;
        }
        Hisi02a2ServiceTransferLocked(devCtx, &reqToComplete, &completeStatus, &bytesTransferred);
    }

    WdfSpinLockRelease(devCtx->TransferLock);

    if (reqToComplete != NULL) {
        WdfRequestSetInformation((WDFREQUEST)reqToComplete, bytesTransferred);
        SpbRequestComplete(reqToComplete, completeStatus);
    }
}

static VOID EvtInterTransferDelayTimer(
    _In_ WDFTIMER Timer
) {
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(device);
    SPBREQUEST reqToComplete = NULL;
    NTSTATUS completeStatus = STATUS_PENDING;
    size_t bytesTransferred = 0u;

    WdfSpinLockAcquire(devCtx->TransferLock);
    if (devCtx->DelayTimerPending && devCtx->ActiveRequest != NULL) {
        devCtx->DelayTimerPending = FALSE;
        devCtx->TxCursor.DelayDone = TRUE;
        Hisi02a2ServiceTransferLocked(devCtx, &reqToComplete, &completeStatus, &bytesTransferred);
    }
    WdfSpinLockRelease(devCtx->TransferLock);

    if (reqToComplete != NULL) {
        WdfRequestSetInformation((WDFREQUEST)reqToComplete, bytesTransferred);
        SpbRequestComplete(reqToComplete, completeStatus);
    }
}

static VOID EvtTransferTimeoutTimer(
    _In_ WDFTIMER Timer
) {
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(device);
    SPBREQUEST reqToComplete = NULL;
    size_t bytesTransferred = 0u;

    WdfSpinLockAcquire(devCtx->TransferLock);
    if (devCtx->ActiveRequest != NULL) {
        Hisi02a2LogError(
            "I2C transfer timeout (target=0x%X, txIdx=%lu/%lu, rxOut=%lu, status=0x%08lX)\n",
            devCtx->ActiveTarget ? devCtx->ActiveTarget->Config.slaveAddress : 0u,
            devCtx->TxCursor.TransferIndex,
            devCtx->TransferCount,
            devCtx->RxOutstanding,
            Hisi02a2ReadReg(devCtx, DW_I2C_REG_STATUS));

        Hisi02a2AbortAndDisableFastLocked(devCtx);
        devCtx->BusHeldWithoutStop = FALSE;
        devCtx->LastLockedDir = HISI02A2_DIR_NONE;
        devCtx->RxOutstanding = 0u;
        Hisi02a2DetachRequestLocked(devCtx, &reqToComplete, &bytesTransferred);
    }
    WdfSpinLockRelease(devCtx->TransferLock);

    if (reqToComplete != NULL) {
        WdfRequestSetInformation((WDFREQUEST)reqToComplete, bytesTransferred);
        SpbRequestComplete(reqToComplete, STATUS_IO_TIMEOUT);
    }
}

static VOID EvtSpbRequestCancel(
    _In_ WDFREQUEST Request
) {
    SPBREQUEST spbReq = (SPBREQUEST)Request;
    WDFDEVICE device = SpbRequestGetController(spbReq);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(device);
    size_t bytesTransferred = 0u;

    WdfSpinLockAcquire(devCtx->TransferLock);
    if (devCtx->ActiveRequest == spbReq) {
        bytesTransferred = devCtx->BytesTransferred;
        devCtx->Cancelable = FALSE;
        devCtx->ActiveRequest = NULL;
        devCtx->ActiveTarget = NULL;
        (void)WdfTimerStop(devCtx->TimeoutTimer, FALSE);
        (void)WdfTimerStop(devCtx->DelayTimer, FALSE);
        devCtx->DelayTimerPending = FALSE;
        Hisi02a2AbortAndDisableFastLocked(devCtx);
        devCtx->BusHeldWithoutStop = FALSE;
        devCtx->LastLockedDir = HISI02A2_DIR_NONE;
        devCtx->RxOutstanding = 0u;
    }
    WdfSpinLockRelease(devCtx->TransferLock);

    WdfRequestSetInformation(Request, bytesTransferred);
    SpbRequestComplete(spbReq, STATUS_CANCELLED);
}

// ---------------------------------------------------------------------------
// Unified SPB Transfer Entry Point
// ---------------------------------------------------------------------------

static VOID Hisi02a2StartTransferRequest(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ ULONG TransferCount
) {
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Controller);
    PHISI02A2_TARGET_CONTEXT targetCtx = Hisi02a2GetTargetContext(Target);

    // Pre-validate ALL transfer descriptors 0..TransferCount-1 before touching
    // hardware (IC_TAR) or transmitting transfer 0 on the wire.
    ULONG firstDelayUs = 0u;
    NTSTATUS validStatus = Hisi02a2ValidateAllTransfers(Request, TransferCount, &firstDelayUs);
    if (!NT_SUCCESS(validStatus)) {
        WdfRequestSetInformation((WDFREQUEST)Request, 0u);
        SpbRequestComplete(Request, validStatus);
        return;
    }

    KIRQL callerIrql = KeGetCurrentIrql();
    BOOLEAN firstDelayDone = (firstDelayUs == 0u);
    if (firstDelayUs > HISI02A2_MAX_DISPATCH_STALL_US && callerIrql == PASSIVE_LEVEL) {
        ULONG remainingUs = (firstDelayUs > HISI02A2_MAX_DELAY_US)
            ? HISI02A2_MAX_DELAY_US
            : firstDelayUs;
        while (remainingUs > 0u) {
            if (WdfRequestIsCanceled((WDFREQUEST)Request)) {
                WdfRequestSetInformation((WDFREQUEST)Request, 0u);
                SpbRequestComplete(Request, STATUS_CANCELLED);
                return;
            }
            ULONG sliceUs = (remainingUs > HISI02A2_DELAY_SLICE_US)
                ? HISI02A2_DELAY_SLICE_US
                : remainingUs;
            LARGE_INTEGER delayInterval;
            delayInterval.QuadPart = -((LONGLONG)sliceUs * 10LL);
            KeDelayExecutionThread(KernelMode, FALSE, &delayInterval);
            remainingUs -= sliceUs;
        }
        if (WdfRequestIsCanceled((WDFREQUEST)Request)) {
            WdfRequestSetInformation((WDFREQUEST)Request, 0u);
            SpbRequestComplete(Request, STATUS_CANCELLED);
            return;
        }
        firstDelayDone = TRUE;
    }

    SPB_REQUEST_PARAMETERS reqParams;
    SPB_REQUEST_PARAMETERS_INIT(&reqParams);
    SpbRequestGetParameters(Request, &reqParams);

    BOOLEAN holdBusOnComplete =
        (reqParams.Position == SpbRequestSequencePositionFirst ||
         reqParams.Position == SpbRequestSequencePositionContinue);

    HISI02A2_DIRECTION initialPrevDir = HISI02A2_DIR_NONE;
    if (reqParams.Position == SpbRequestSequencePositionContinue ||
        reqParams.Position == SpbRequestSequencePositionLast) {
        initialPrevDir = Hisi02a2MapSpbDirection(reqParams.PreviousTransferDirection);
        if (initialPrevDir == HISI02A2_DIR_NONE) {
            initialPrevDir = devCtx->LastLockedDir;
        }
    }

    SPBREQUEST reqToComplete = NULL;
    NTSTATUS completeStatus = STATUS_PENDING;
    size_t bytesTransferred = 0u;

    WdfSpinLockAcquire(devCtx->TransferLock);

    if (devCtx->ActiveRequest != NULL || devCtx->DiagBusy) {
        WdfSpinLockRelease(devCtx->TransferLock);
        WdfRequestSetInformation((WDFREQUEST)Request, 0u);
        SpbRequestComplete(Request, STATUS_DEVICE_BUSY);
        return;
    }

    // If bus is held from a prior locked request, check whether an asynchronous
    // TX_ABRT occurred before clearing interrupts and continuing.
    if (devCtx->BusHeldWithoutStop) {
        ULONG rawStat = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RAW_INTR_STAT);
        if ((rawStat & DW_I2C_INTR_TX_ABRT) != 0u) {
            ULONG abrtSrc = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TX_ABRT_SOURCE);
            (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_TX_ABRT);
            HISI02A2_ERROR err = Hisi02a2ClassifyAbort(
                (abrtSrc != 0u) ? abrtSrc : DW_I2C_ABRT_USER_ABRT);
            NTSTATUS abrtStatus = Hisi02a2MapErrorToNtStatus(err);

            Hisi02a2LogInfo(
                "Async abort on held bus: abrtSrc=0x%08lX err=%d status=0x%08lX\n",
                abrtSrc,
                (int)err,
                abrtStatus);

            devCtx->BusHeldWithoutStop = FALSE;
            devCtx->LastLockedDir = HISI02A2_DIR_NONE;
            devCtx->RxOutstanding = 0u;
            (void)Hisi02a2DisableControllerFastLocked(devCtx);

            WdfSpinLockRelease(devCtx->TransferLock);
            WdfRequestSetInformation((WDFREQUEST)Request, 0u);
            SpbRequestComplete(Request, abrtStatus);
            return;
        }
    }

    // Do not disable/reprogram mid-locked-sequence while bus is held active.
    if (!devCtx->BusHeldWithoutStop &&
        (!devCtx->ControllerEnabled || devCtx->ConfiguredTarget != targetCtx)) {
        BOOLEAN disabled = Hisi02a2DisableControllerFastLocked(devCtx);
        if (!disabled && callerIrql == PASSIVE_LEVEL) {
            // Prior timeout/cancel abort may still be draining STOP; finish waiting
            // passively without holding the spinlock.
            WdfSpinLockRelease(devCtx->TransferLock);
            disabled = Hisi02a2DisableController(devCtx);
            WdfSpinLockAcquire(devCtx->TransferLock);

            if (devCtx->ActiveRequest != NULL || devCtx->DiagBusy) {
                WdfSpinLockRelease(devCtx->TransferLock);
                WdfRequestSetInformation((WDFREQUEST)Request, 0u);
                SpbRequestComplete(Request, STATUS_DEVICE_BUSY);
                return;
            }
        }
        if (!disabled) {
            Hisi02a2LogError("Failed to disable controller before target switch\n");
            WdfSpinLockRelease(devCtx->TransferLock);
            WdfRequestSetInformation((WDFREQUEST)Request, 0u);
            SpbRequestComplete(Request, STATUS_IO_TIMEOUT);
            return;
        }

        NTSTATUS cfgStatus = Hisi02a2ProgramAndEnableTargetLocked(devCtx, targetCtx);
        if (!NT_SUCCESS(cfgStatus)) {
            WdfSpinLockRelease(devCtx->TransferLock);
            WdfRequestSetInformation((WDFREQUEST)Request, 0u);
            SpbRequestComplete(Request, cfgStatus);
            return;
        }
    }

    NTSTATUS loadStatus = Hisi02a2LoadTransferCursor(Request, 0u, &devCtx->TxCursor);
    if (!NT_SUCCESS(loadStatus)) {
        WdfSpinLockRelease(devCtx->TransferLock);
        WdfRequestSetInformation((WDFREQUEST)Request, 0u);
        SpbRequestComplete(Request, loadStatus);
        return;
    }
    if (firstDelayDone) {
        devCtx->TxCursor.DelayDone = TRUE;
    }
    devCtx->RxCursor = devCtx->TxCursor;

    // Clear stale ISR state and hardware interrupts before starting.
    WdfInterruptAcquireLock(devCtx->Interrupt);
    devCtx->PendingIntrStat = 0u;
    devCtx->PendingAbortSource = 0u;
    WdfInterruptReleaseLock(devCtx->Interrupt);

    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);
    (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_INTR);

    devCtx->ActiveRequest = Request;
    devCtx->ActiveTarget = targetCtx;
    devCtx->TransferCount = TransferCount;
    devCtx->HoldBusOnComplete = holdBusOnComplete;
    devCtx->DelayTimerPending = FALSE;
    devCtx->StopDetected = FALSE;
    devCtx->LatchedAbortSource = 0u;
    devCtx->RxOutstanding = 0u;
    devCtx->BytesTransferred = 0u;
    devCtx->PrevCmdDir = initialPrevDir;

    NTSTATUS cancelStatus = WdfRequestMarkCancelableEx((WDFREQUEST)Request, EvtSpbRequestCancel);
    if (!NT_SUCCESS(cancelStatus)) {
        devCtx->ActiveRequest = NULL;
        devCtx->ActiveTarget = NULL;
        devCtx->Cancelable = FALSE;
        WdfSpinLockRelease(devCtx->TransferLock);
        WdfRequestSetInformation((WDFREQUEST)Request, 0u);
        SpbRequestComplete(Request, STATUS_CANCELLED);
        return;
    }
    devCtx->Cancelable = TRUE;

    (void)WdfTimerStart(devCtx->TimeoutTimer, WDF_REL_TIMEOUT_IN_MS(HISI02A2_TRANSFER_TIMEOUT_MS));

    Hisi02a2ServiceTransferLocked(devCtx, &reqToComplete, &completeStatus, &bytesTransferred);

    WdfSpinLockRelease(devCtx->TransferLock);

    if (reqToComplete != NULL) {
        WdfRequestSetInformation((WDFREQUEST)reqToComplete, bytesTransferred);
        SpbRequestComplete(reqToComplete, completeStatus);
    }
}

// ---------------------------------------------------------------------------
// SpbCx 1.1 Controller Callbacks
// ---------------------------------------------------------------------------

static NTSTATUS EvtSpbTargetConnect(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target
) {
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Controller);
    PHISI02A2_TARGET_CONTEXT targetCtx = Hisi02a2GetTargetContext(Target);

    SPB_CONNECTION_PARAMETERS connParams;
    SPB_CONNECTION_PARAMETERS_INIT(&connParams);
    SpbTargetGetConnectionParameters(Target, &connParams);

    if (connParams.ConnectionParameters == NULL) {
        Hisi02a2LogError("TargetConnect: ConnectionParameters is NULL\n");
        return STATUS_INVALID_PARAMETER;
    }

    const RH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER *rhBuf =
        (const RH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER *)connParams.ConnectionParameters;

    HISI02A2_TARGET_CONFIG parsedCfg;
    if (!Hisi02a2ParseConnectionDescriptor(
            rhBuf->ConnectionProperties,
            rhBuf->PropertiesLength,
            &parsedCfg)) {
        Hisi02a2LogError(
            "TargetConnect: invalid I2C ACPI descriptor (len=%lu)\n",
            rhBuf->PropertiesLength);
        return STATUS_INVALID_PARAMETER;
    }

    // Use controller's ACPI _DSD fall/hold values when target speed matches
    // the controller's default tier; otherwise use verified Hi1620 tier presets.
    uint32_t sdaFall = devCtx->SdaFallNs;
    uint32_t sclFall = devCtx->SclFallNs;
    uint32_t sdaHold = devCtx->SdaHoldNs;
    BOOLEAN sameTier =
        (Hisi02a2SpeedTier(parsedCfg.connectionSpeedHz) ==
         Hisi02a2SpeedTier(devCtx->DefaultBusSpeedHz));
    if (!sameTier) {
        Hisi02a2GetDefaultFallHoldNs(parsedCfg.connectionSpeedHz, &sdaFall, &sclFall, &sdaHold);
    }

    HISI02A2_TIMING timing;
    if (!Hisi02a2ComputeTiming(
            devCtx->IcClkHz,
            parsedCfg.connectionSpeedHz,
            sdaFall,
            sclFall,
            sdaHold,
            devCtx->FsSpklen,
            &timing)) {
        Hisi02a2LogError("TargetConnect: failed to compute timing for %u Hz\n", parsedCfg.connectionSpeedHz);
        return STATUS_INVALID_PARAMETER;
    }

    targetCtx->Target = Target;
    targetCtx->Config = parsedCfg;
    targetCtx->Timing = timing;

    Hisi02a2LogInfo(
        "Target connected: addr=0x%X (%s), speed=%u Hz, ss=%u/%u fs=%u/%u hold=%u\n",
        parsedCfg.slaveAddress,
        parsedCfg.is10BitAddress ? "10-bit" : "7-bit",
        parsedCfg.connectionSpeedHz,
        timing.ssHcnt, timing.ssLcnt,
        timing.fsHcnt, timing.fsLcnt,
        timing.sdaHold);
    return STATUS_SUCCESS;
}

static VOID EvtSpbTargetDisconnect(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target
) {
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Controller);
    PHISI02A2_TARGET_CONTEXT targetCtx = Hisi02a2GetTargetContext(Target);

    WdfSpinLockAcquire(devCtx->TransferLock);
    if (devCtx->ConfiguredTarget == targetCtx) {
        devCtx->ConfiguredTarget = NULL;
    }
    if (devCtx->LockedTarget == Target) {
        if (devCtx->BusHeldWithoutStop) {
            Hisi02a2AbortAndDisableFastLocked(devCtx);
            devCtx->BusHeldWithoutStop = FALSE;
        }
        devCtx->IsControllerLocked = FALSE;
        devCtx->LockedTarget = NULL;
        devCtx->LastLockedDir = HISI02A2_DIR_NONE;
    }
    WdfSpinLockRelease(devCtx->TransferLock);
}

static VOID EvtSpbControllerLock(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST LockRequest
) {
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Controller);

    WdfSpinLockAcquire(devCtx->TransferLock);
    if (devCtx->DiagBusy) {
        WdfSpinLockRelease(devCtx->TransferLock);
        SpbRequestComplete(LockRequest, STATUS_DEVICE_BUSY);
        return;
    }
    devCtx->IsControllerLocked = TRUE;
    devCtx->LockedTarget = Target;
    devCtx->BusHeldWithoutStop = FALSE;
    devCtx->LastLockedDir = HISI02A2_DIR_NONE;
    WdfSpinLockRelease(devCtx->TransferLock);

    SpbRequestComplete(LockRequest, STATUS_SUCCESS);
}

static VOID EvtSpbControllerUnlock(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST UnlockRequest
) {
    UNREFERENCED_PARAMETER(Target);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Controller);

    WdfSpinLockAcquire(devCtx->TransferLock);
    if (devCtx->BusHeldWithoutStop) {
        Hisi02a2AbortAndDisableFastLocked(devCtx);
        devCtx->BusHeldWithoutStop = FALSE;
    }
    devCtx->IsControllerLocked = FALSE;
    devCtx->LockedTarget = NULL;
    devCtx->LastLockedDir = HISI02A2_DIR_NONE;
    WdfSpinLockRelease(devCtx->TransferLock);

    SpbRequestComplete(UnlockRequest, STATUS_SUCCESS);
}

static VOID EvtSpbIoRead(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ size_t Length
) {
    UNREFERENCED_PARAMETER(Length);
    Hisi02a2StartTransferRequest(Controller, Target, Request, 1u);
}

static VOID EvtSpbIoWrite(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ size_t Length
) {
    UNREFERENCED_PARAMETER(Length);
    Hisi02a2StartTransferRequest(Controller, Target, Request, 1u);
}

static VOID EvtSpbIoSequence(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ ULONG TransferCount
) {
    Hisi02a2StartTransferRequest(Controller, Target, Request, TransferCount);
}

// ---------------------------------------------------------------------------
// Diagnostic Raw Child PDO (GUID_DEVINTERFACE_PLAT_I2C)
// ---------------------------------------------------------------------------

static BOOLEAN Hisi02a2ComputeDiagTiming(
    _In_ const HISI02A2_DEVICE_CONTEXT *devCtx,
    _In_ uint32_t speedHz,
    _Out_ HISI02A2_TIMING *outTiming
) {
    uint32_t sdaFall = devCtx->SdaFallNs;
    uint32_t sclFall = devCtx->SclFallNs;
    uint32_t sdaHold = devCtx->SdaHoldNs;
    if (Hisi02a2SpeedTier(speedHz) != Hisi02a2SpeedTier(devCtx->DefaultBusSpeedHz)) {
        Hisi02a2GetDefaultFallHoldNs(speedHz, &sdaFall, &sclFall, &sdaHold);
    }
    return Hisi02a2ComputeTiming(
        devCtx->IcClkHz,
        speedHz,
        sdaFall,
        sclFall,
        sdaHold,
        devCtx->FsSpklen,
        outTiming) ? TRUE : FALSE;
}

// Caller holds devCtx->DiagLock at PASSIVE_LEVEL.
// Waits up to HISI02A2_DIAG_WAIT_BUSY_MS for any active SpbCx transfer/lock to drain,
// then marks DiagBusy = TRUE under TransferLock.
static NTSTATUS Hisi02a2AcquireDiagBusLocked(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_opt_ WDFREQUEST request
) {
    LARGE_INTEGER delay1ms;
    delay1ms.QuadPart = -10000LL; // 1 ms relative

    for (ULONG attempt = 0u; attempt < HISI02A2_DIAG_WAIT_BUSY_MS; attempt++) {
        if (request != NULL && WdfRequestIsCanceled(request)) {
            return STATUS_CANCELLED;
        }

        WdfSpinLockAcquire(devCtx->TransferLock);
        if (!devCtx->HardwareVerified || !devCtx->DiagReady || devCtx->MmioBase == NULL) {
            WdfSpinLockRelease(devCtx->TransferLock);
            return STATUS_DEVICE_NOT_READY;
        }
        if (devCtx->ActiveRequest == NULL &&
            !devCtx->IsControllerLocked &&
            !devCtx->BusHeldWithoutStop &&
            !devCtx->DiagBusy) {
            if (devCtx->Interrupt != NULL) {
                WdfInterruptAcquireLock(devCtx->Interrupt);
                devCtx->DiagBusy = TRUE;
                WdfInterruptReleaseLock(devCtx->Interrupt);
            } else {
                devCtx->DiagBusy = TRUE;
                KeMemoryBarrier();
            }
            WdfSpinLockRelease(devCtx->TransferLock);
            return STATUS_SUCCESS;
        }
        WdfSpinLockRelease(devCtx->TransferLock);

        KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
    }

    return STATUS_DEVICE_BUSY;
}

// Caller holds devCtx->DiagLock at PASSIVE_LEVEL and previously acquired DiagBusy.
static VOID Hisi02a2ReleaseDiagBusLocked(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_ BOOLEAN disableHardware
) {
    if (disableHardware && devCtx->MmioBase != NULL && devCtx->HardwareVerified) {
        (void)Hisi02a2DisableController(devCtx);
    }

    WdfSpinLockAcquire(devCtx->TransferLock);
    devCtx->ControllerEnabled = FALSE;
    devCtx->ConfiguredTarget = NULL;
    if (devCtx->Interrupt != NULL) {
        WdfInterruptAcquireLock(devCtx->Interrupt);
        devCtx->DiagBusy = FALSE;
        WdfInterruptReleaseLock(devCtx->Interrupt);
    } else {
        KeMemoryBarrier();
        devCtx->DiagBusy = FALSE;
    }
    WdfSpinLockRelease(devCtx->TransferLock);
}

// Polling 1-byte read probe (PLAT_I2C_PROBE_READ_1B) with bounded 5 ms QPC timeout.
// Caller holds devCtx->DiagLock and DiagBusy == TRUE at PASSIVE_LEVEL.
// Returns TRUE if hardware was enabled/touched and needs a single clean disable in
// Hisi02a2ReleaseDiagBusLocked; returns FALSE if entry disable already failed.
static BOOLEAN Hisi02a2ProbeAddressDiagLocked(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_ UINT16 addr,
    _In_ const HISI02A2_TIMING *timing,
    _Out_ UINT8 *outStatus,
    _Out_ UINT8 *outSampleByte
) {
    *outStatus = PLAT_I2C_ADDR_BUS_ERROR;
    *outSampleByte = 0u;

    if (!Hisi02a2DisableController(devCtx)) {
        return FALSE;
    }

    Hisi02a2ProgramTimingsWhileDisabled(devCtx, timing);

    ULONG icCon = Hisi02a2BuildCon(timing->speedMode, false);
    ULONG icTar = Hisi02a2BuildTar(addr, false);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_CON, icCon);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_TAR, icTar);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_TX_TL, 0u);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_RX_TL, 0u);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);
    (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_INTR);

    if (!Hisi02a2EnableControllerFastLocked(devCtx)) {
        return TRUE;
    }

    Hisi02a2WriteReg(devCtx, DW_I2C_REG_DATA_CMD, DW_I2C_DATA_CMD_READ | DW_I2C_DATA_CMD_STOP);

    LARGE_INTEGER freq;
    LARGE_INTEGER startQpc = KeQueryPerformanceCounter(&freq);
    LONGLONG timeoutTicks = (freq.QuadPart * (LONGLONG)HISI02A2_DIAG_PROBE_TIMEOUT_MS) / 1000LL;
    if (timeoutTicks < 1LL) {
        timeoutTicks = 1LL;
    }
    LONGLONG fastPhaseTicks = (freq.QuadPart * (LONGLONG)HISI02A2_DIAG_FAST_WINDOW_US) / 1000000LL;
    LARGE_INTEGER delay1ms;
    delay1ms.QuadPart = -10000LL;

    BOOLEAN hasRxData = FALSE;
    BOOLEAN timedOut = FALSE;
    UINT8 sampleByte = 0u;
    ULONG rawIntr = 0u;
    ULONG txAbrtSource = 0u;
    BOOLEAN done = FALSE;

    while (!done) {
        rawIntr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RAW_INTR_STAT);

        if ((rawIntr & DW_I2C_INTR_TX_ABRT) != 0u) {
            txAbrtSource = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TX_ABRT_SOURCE);
            (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_TX_ABRT);
            done = TRUE;
        } else if ((rawIntr & DW_I2C_INTR_STOP_DET) != 0u) {
            // Re-check TX_ABRT in case abort latched alongside STOP_DET.
            rawIntr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RAW_INTR_STAT);
            if ((rawIntr & DW_I2C_INTR_TX_ABRT) != 0u) {
                txAbrtSource = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TX_ABRT_SOURCE);
                (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_TX_ABRT);
            } else {
                ULONG rxFlr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RXFLR);
                if (rxFlr > 0u) {
                    sampleByte = (UINT8)(Hisi02a2ReadReg(devCtx, DW_I2C_REG_DATA_CMD) &
                                         DW_I2C_DATA_CMD_DATA_MASK);
                    hasRxData = TRUE;
                }
            }
            done = TRUE;
        } else {
            LONGLONG elapsed = KeQueryPerformanceCounter(NULL).QuadPart - startQpc.QuadPart;
            if (elapsed >= timeoutTicks) {
                timedOut = TRUE;
                done = TRUE;
            } else if (elapsed < fastPhaseTicks) {
                KeStallExecutionProcessor(HISI02A2_DIAG_FAST_STALL_US);
            } else {
                KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
            }
        }
    }

    if (timedOut) {
        Hisi02a2AbortAndDisableFastLocked(devCtx);
    }

    UINT8 outcome = Hisi02a2ClassifyProbeOutcome(
        (hasRxData != FALSE),
        rawIntr,
        txAbrtSource,
        (timedOut != FALSE));
    *outStatus = outcome;
    *outSampleByte = (outcome == PLAT_I2C_ADDR_PRESENT) ? sampleByte : 0u;
    return TRUE;
}

// Polling diagnostic transfer (write-only, read-only, or combined W+RESTART+R)
// with bounded 50 ms QPC timeout.
// Caller holds devCtx->DiagLock and DiagBusy == TRUE at PASSIVE_LEVEL.
static NTSTATUS Hisi02a2ExecDiagXferLocked(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_ const PLAT_I2C_XFER *req,
    _In_ const HISI02A2_TIMING *timing,
    _Out_writes_bytes_(PLAT_I2C_MAX_XFER_BYTES) UINT8 *rxBuf,
    _Out_ UINT16 *outRxActual,
    _Out_ BOOLEAN *outNeedsDisable
) {
    RtlZeroMemory(rxBuf, PLAT_I2C_MAX_XFER_BYTES);
    *outRxActual = 0u;
    *outNeedsDisable = FALSE;

    if (!Hisi02a2DisableController(devCtx)) {
        return STATUS_IO_TIMEOUT;
    }

    Hisi02a2ProgramTimingsWhileDisabled(devCtx, timing);

    BOOLEAN is10Bit = ((req->Flags & PLAT_I2C_XFER_FLAG_10BIT) != 0u) ? TRUE : FALSE;
    ULONG icCon = Hisi02a2BuildCon(timing->speedMode, (is10Bit != FALSE));
    ULONG icTar = Hisi02a2BuildTar(req->Address, (is10Bit != FALSE));
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_CON, icCon);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_TAR, icTar);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_TX_TL, 0u);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_RX_TL, 0u);
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);
    (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_INTR);

    *outNeedsDisable = TRUE;
    if (!Hisi02a2EnableControllerFastLocked(devCtx)) {
        return STATUS_IO_TIMEOUT;
    }

    LARGE_INTEGER freq;
    LARGE_INTEGER startQpc = KeQueryPerformanceCounter(&freq);
    LONGLONG timeoutTicks = (freq.QuadPart * (LONGLONG)HISI02A2_DIAG_XFER_TIMEOUT_MS) / 1000LL;
    if (timeoutTicks < 1LL) {
        timeoutTicks = 1LL;
    }
    LONGLONG fastPhaseTicks = (freq.QuadPart * (LONGLONG)HISI02A2_DIAG_FAST_WINDOW_US) / 1000000LL;
    LARGE_INTEGER delay1ms;
    delay1ms.QuadPart = -10000LL;

    UINT16 txBytes = req->TxBytes;
    UINT16 rxBytes = req->RxBytes;
    UINT16 txSent = 0u;
    UINT16 rxCmdSent = 0u;
    UINT16 rxDone = 0u;
    ULONG rxOutstanding = 0u;
    NTSTATUS xferStatus = STATUS_IO_TIMEOUT;
    BOOLEAN timedOut = FALSE;
    BOOLEAN done = FALSE;

    while (!done) {
        BOOLEAN progressed = FALSE;

        // 1. Drain any available RX FIFO bytes first.
        ULONG rxFlr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RXFLR);
        while (rxFlr > 0u && rxDone < rxBytes) {
            ULONG raw = Hisi02a2ReadReg(devCtx, DW_I2C_REG_DATA_CMD);
            rxBuf[rxDone++] = (UINT8)(raw & DW_I2C_DATA_CMD_DATA_MASK);
            if (rxOutstanding > 0u) {
                rxOutstanding--;
            }
            rxFlr--;
            progressed = TRUE;
        }

        // 2. Check for hardware TX_ABRT.
        ULONG rawIntr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RAW_INTR_STAT);
        if ((rawIntr & DW_I2C_INTR_TX_ABRT) != 0u) {
            ULONG abrtSrc = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TX_ABRT_SOURCE);
            (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_TX_ABRT);
            HISI02A2_ERROR err = Hisi02a2ClassifyAbort(
                (abrtSrc != 0u) ? abrtSrc : DW_I2C_ABRT_USER_ABRT);
            xferStatus = Hisi02a2MapErrorToNtStatus(err);
            done = TRUE;
            continue;
        }

        // 3. Push TX data bytes, then READ commands with RESTART on W->R transition.
        if (txSent < txBytes) {
            ULONG txFlr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TXFLR);
            ULONG budget = Hisi02a2ComputeTxBudget(
                devCtx->TxFifoDepth,
                devCtx->RxFifoDepth,
                txFlr,
                rxFlr,
                rxOutstanding,
                false);
            while (budget > 0u && txSent < txBytes) {
                BOOLEAN isFirst = (txSent == 0u);
                BOOLEAN isLast = ((UINT16)(txSent + 1u) == txBytes);
                BOOLEAN isLastTransfer = (rxBytes == 0u);
                ULONG cmd = Hisi02a2BuildDataCmd(
                    req->TxData[txSent],
                    HISI02A2_DIR_WRITE,
                    HISI02A2_DIR_NONE,
                    (isFirst != FALSE),
                    (isLast != FALSE),
                    (isLastTransfer != FALSE),
                    false,
                    false);
                Hisi02a2WriteReg(devCtx, DW_I2C_REG_DATA_CMD, cmd);
                txSent++;
                budget--;
                progressed = TRUE;
            }
        }
        if (txSent == txBytes && rxCmdSent < rxBytes) {
            ULONG txFlr = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TXFLR);
            ULONG budget = Hisi02a2ComputeTxBudget(
                devCtx->TxFifoDepth,
                devCtx->RxFifoDepth,
                txFlr,
                rxFlr,
                rxOutstanding,
                true);
            HISI02A2_DIRECTION prevDir = (txBytes > 0u)
                ? HISI02A2_DIR_WRITE
                : HISI02A2_DIR_NONE;
            while (budget > 0u && rxCmdSent < rxBytes) {
                BOOLEAN isFirst = (rxCmdSent == 0u);
                BOOLEAN isLast = ((UINT16)(rxCmdSent + 1u) == rxBytes);
                ULONG cmd = Hisi02a2BuildDataCmd(
                    0u,
                    HISI02A2_DIR_READ,
                    prevDir,
                    (isFirst != FALSE),
                    (isLast != FALSE),
                    true,
                    false,
                    false);
                Hisi02a2WriteReg(devCtx, DW_I2C_REG_DATA_CMD, cmd);
                rxCmdSent++;
                rxOutstanding++;
                budget--;
                progressed = TRUE;
            }
        }

        // 4. Check completion once all TX/RX done and STOP_DET observed.
        if (txSent == txBytes &&
            rxCmdSent == rxBytes &&
            rxDone == rxBytes &&
            (rawIntr & DW_I2C_INTR_STOP_DET) != 0u) {
            ULONG finalRaw = Hisi02a2ReadReg(devCtx, DW_I2C_REG_RAW_INTR_STAT);
            if ((finalRaw & DW_I2C_INTR_TX_ABRT) != 0u) {
                ULONG abrtSrc = Hisi02a2ReadReg(devCtx, DW_I2C_REG_TX_ABRT_SOURCE);
                (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_TX_ABRT);
                HISI02A2_ERROR err = Hisi02a2ClassifyAbort(
                    (abrtSrc != 0u) ? abrtSrc : DW_I2C_ABRT_USER_ABRT);
                xferStatus = Hisi02a2MapErrorToNtStatus(err);
            } else {
                xferStatus = STATUS_SUCCESS;
            }
            done = TRUE;
            continue;
        }

        // 5. Bounded wait when no immediate FIFO progress.
        if (!progressed) {
            LONGLONG elapsed = KeQueryPerformanceCounter(NULL).QuadPart - startQpc.QuadPart;
            if (elapsed >= timeoutTicks) {
                timedOut = TRUE;
                xferStatus = STATUS_IO_TIMEOUT;
                done = TRUE;
            } else if (elapsed < fastPhaseTicks) {
                KeStallExecutionProcessor(HISI02A2_DIAG_FAST_STALL_US);
            } else {
                KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
            }
        }
    }

    if (timedOut) {
        Hisi02a2AbortAndDisableFastLocked(devCtx);
    }

    *outRxActual = rxDone;
    return xferStatus;
}

static BOOLEAN Hisi02a2IsDiagRequestAdmin(
    _In_ WDFREQUEST Request,
    _In_opt_ const HISI02A2_DIAG_FILE_CONTEXT *fileCtx
) {
    if (WdfRequestGetRequestorMode(Request) == KernelMode) {
        return TRUE;
    }
    if (fileCtx != NULL && fileCtx->IsAdmin) {
        return TRUE;
    }
    return FALSE;
}

_Use_decl_annotations_
static VOID EvtDiagFileCreate(
    WDFDEVICE Device,
    WDFREQUEST Request,
    WDFFILEOBJECT FileObject
) {
    UNREFERENCED_PARAMETER(Device);

    PHISI02A2_DIAG_FILE_CONTEXT fileCtx = (FileObject != NULL)
        ? Hisi02a2GetDiagFileContext(FileObject)
        : NULL;
    BOOLEAN isAdmin = FALSE;

    if (WdfRequestGetRequestorMode(Request) == KernelMode) {
        isAdmin = TRUE;
    } else {
        WDF_REQUEST_PARAMETERS params;
        WDF_REQUEST_PARAMETERS_INIT(&params);
        WdfRequestGetParameters(Request, &params);

        PIO_SECURITY_CONTEXT secCtx = params.Parameters.Create.SecurityContext;
        if (secCtx != NULL && secCtx->AccessState != NULL) {
            PSECURITY_SUBJECT_CONTEXT subjCtx = &secCtx->AccessState->SubjectSecurityContext;
            SeLockSubjectContext(subjCtx);
            PACCESS_TOKEN token = SeQuerySubjectContextToken(subjCtx);
            if (token != NULL && SeTokenIsAdmin(token)) {
                isAdmin = TRUE;
            }
            SeUnlockSubjectContext(subjCtx);
        }
    }

    if (fileCtx != NULL) {
        fileCtx->IsAdmin = isAdmin;
    }

    if (!isAdmin) {
        Hisi02a2LogError("Unauthorized non-admin diagnostic open rejected\n");
        WdfRequestComplete(Request, STATUS_ACCESS_DENIED);
        return;
    }

    WdfRequestComplete(Request, STATUS_SUCCESS);
}

static NTSTATUS Hisi02a2HandleDiagGetInfo(
    _In_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _Out_ size_t *BytesReturned
) {
    *BytesReturned = 0u;
    if (OutputBufferLength < sizeof(PLAT_I2C_INFO)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    PLAT_I2C_INFO *outInfo = NULL;
    NTSTATUS status = WdfRequestRetrieveOutputBuffer(
        Request,
        sizeof(PLAT_I2C_INFO),
        (PVOID *)&outInfo,
        NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);

    RtlZeroMemory(outInfo, sizeof(*outInfo));
    outInfo->AbiVersion = PLAT_I2C_ABI_VERSION;
    outInfo->Size = (UINT32)sizeof(PLAT_I2C_INFO);
    RtlCopyMemory(outInfo->DriverName, gHisi02a2DriverName, sizeof(gHisi02a2DriverName));
    RtlCopyMemory(outInfo->ChipName, gHisi02a2ChipName, sizeof(gHisi02a2ChipName));
    outInfo->ControllerUid = devCtx->ControllerUid;
    outInfo->InputClockHz = devCtx->IcClkHz;
    outInfo->DefaultBusSpeedHz = devCtx->DefaultBusSpeedHz;

    UINT32 flags = PLAT_I2C_FLAG_HAS_10BIT | PLAT_I2C_FLAG_HAS_FAST_MODE;
    if (devCtx->HardwareVerified && devCtx->DiagReady && devCtx->MmioBase != NULL) {
        flags |= PLAT_I2C_FLAG_READY;
    }
    if (devCtx->HasDsdFallHold) {
        flags |= PLAT_I2C_FLAG_HAS_DSD_TIMING;
    }
    outInfo->Flags = flags;
    outInfo->TxFifoDepth = devCtx->TxFifoDepth;
    outInfo->RxFifoDepth = devCtx->RxFifoDepth;
    outInfo->HardwareVersion = devCtx->CompVersion;
    outInfo->Reserved = 0u;

    WdfWaitLockRelease(devCtx->DiagLock);

    *BytesReturned = sizeof(PLAT_I2C_INFO);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi02a2HandleDiagScan(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_ WDFREQUEST Request,
    _In_ size_t InputBufferLength,
    _In_ size_t OutputBufferLength,
    _Out_ size_t *BytesReturned
) {
    *BytesReturned = 0u;
    if (InputBufferLength < sizeof(PLAT_I2C_SCAN_REQ)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (OutputBufferLength < sizeof(PLAT_I2C_SCAN_RESULT)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    const PLAT_I2C_SCAN_REQ *inReq = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(
        Request,
        sizeof(PLAT_I2C_SCAN_REQ),
        (PVOID *)&inReq,
        NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // Copy METHOD_BUFFERED input before retrieving/writing aliased output buffer.
    PLAT_I2C_SCAN_REQ reqCopy = *inReq;

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);
    uint32_t defaultSpeed = (devCtx->DefaultBusSpeedHz != 0u)
        ? devCtx->DefaultBusSpeedHz
        : HISI02A2_SPEED_STANDARD_HZ;
    uint16_t startAddr = 0u;
    uint16_t endAddr = 0u;
    uint32_t effectiveSpeed = 0u;
    BOOLEAN validRange = Hisi02a2NormalizeScanRange(
        &reqCopy,
        defaultSpeed,
        &startAddr,
        &endAddr,
        &effectiveSpeed) ? TRUE : FALSE;
    HISI02A2_TIMING scanTiming;
    RtlZeroMemory(&scanTiming, sizeof(scanTiming));
    BOOLEAN validTiming = validRange
        ? Hisi02a2ComputeDiagTiming(devCtx, effectiveSpeed, &scanTiming)
        : FALSE;
    WdfWaitLockRelease(devCtx->DiagLock);

    if (!validRange || !validTiming) {
        return STATUS_INVALID_PARAMETER;
    }

    PLAT_I2C_SCAN_RESULT *outRes = NULL;
    status = WdfRequestRetrieveOutputBuffer(
        Request,
        sizeof(PLAT_I2C_SCAN_RESULT),
        (PVOID *)&outRes,
        NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    PLAT_I2C_SCAN_RESULT res;
    RtlZeroMemory(&res, sizeof(res));
    res.AbiVersion = PLAT_I2C_ABI_VERSION;
    res.Size = (UINT32)sizeof(PLAT_I2C_SCAN_RESULT);
    res.StartAddr = startAddr;
    res.EndAddr = endAddr;
    res.SpeedHz = effectiveSpeed;
    res.ProbeMode = reqCopy.ProbeMode;
    for (ULONG a = 0u; a < 128u; a++) {
        res.StatusPerAddr[a] = PLAT_I2C_ADDR_SKIPPED;
    }

    status = WdfDeviceStopIdle(devCtx->Device, TRUE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    NTSTATUS loopStatus = STATUS_SUCCESS;
    for (UINT16 addr = startAddr; addr <= endAddr; addr++) {
        if (WdfRequestIsCanceled(Request)) {
            loopStatus = STATUS_CANCELLED;
            break;
        }

        WdfWaitLockAcquire(devCtx->DiagLock, NULL);
        loopStatus = Hisi02a2AcquireDiagBusLocked(devCtx, Request);
        if (!NT_SUCCESS(loopStatus)) {
            WdfWaitLockRelease(devCtx->DiagLock);
            break;
        }

        UINT8 addrStatus = PLAT_I2C_ADDR_BUS_ERROR;
        UINT8 sampleByte = 0u;
        BOOLEAN needsDisable = Hisi02a2ProbeAddressDiagLocked(
            devCtx, addr, &scanTiming, &addrStatus, &sampleByte);
        Hisi02a2ReleaseDiagBusLocked(devCtx, needsDisable);
        WdfWaitLockRelease(devCtx->DiagLock);

        res.StatusPerAddr[addr] = addrStatus;
        if (addrStatus == PLAT_I2C_ADDR_PRESENT) {
            res.FoundCount++;
            res.SampleByte[addr] = sampleByte;
            Hisi02a2SetPresentBit(res.PresentBitmap, (uint8_t)addr);
        } else if (addrStatus == PLAT_I2C_ADDR_BUS_ERROR) {
            res.ErrorCount++;
        }
    }

    WdfDeviceResumeIdle(devCtx->Device);

    if (!NT_SUCCESS(loopStatus)) {
        return loopStatus;
    }

    *outRes = res;
    *BytesReturned = sizeof(PLAT_I2C_SCAN_RESULT);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi02a2HandleDiagXfer(
    _Inout_ PHISI02A2_DEVICE_CONTEXT devCtx,
    _In_ WDFREQUEST Request,
    _In_ size_t InputBufferLength,
    _In_ size_t OutputBufferLength,
    _Out_ size_t *BytesReturned
) {
    *BytesReturned = 0u;
    if (InputBufferLength < sizeof(PLAT_I2C_XFER)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (OutputBufferLength < sizeof(PLAT_I2C_XFER)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    const PLAT_I2C_XFER *inXfer = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(
        Request,
        sizeof(PLAT_I2C_XFER),
        (PVOID *)&inXfer,
        NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // Copy METHOD_BUFFERED input before retrieving/writing aliased output buffer.
    PLAT_I2C_XFER reqCopy = *inXfer;

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);
    uint32_t defaultSpeed = (devCtx->DefaultBusSpeedHz != 0u)
        ? devCtx->DefaultBusSpeedHz
        : HISI02A2_SPEED_STANDARD_HZ;
    uint32_t effectiveSpeed = 0u;
    BOOLEAN validXfer = Hisi02a2ValidateDiagXfer(&reqCopy, defaultSpeed, &effectiveSpeed)
        ? TRUE
        : FALSE;
    HISI02A2_TIMING xferTiming;
    RtlZeroMemory(&xferTiming, sizeof(xferTiming));
    BOOLEAN validTiming = validXfer
        ? Hisi02a2ComputeDiagTiming(devCtx, effectiveSpeed, &xferTiming)
        : FALSE;
    WdfWaitLockRelease(devCtx->DiagLock);

    if (!validXfer || !validTiming) {
        return STATUS_INVALID_PARAMETER;
    }

    PLAT_I2C_XFER *outXfer = NULL;
    status = WdfRequestRetrieveOutputBuffer(
        Request,
        sizeof(PLAT_I2C_XFER),
        (PVOID *)&outXfer,
        NULL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = WdfDeviceStopIdle(devCtx->Device, TRUE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    UINT8 rxBuf[PLAT_I2C_MAX_XFER_BYTES];
    RtlZeroMemory(rxBuf, sizeof(rxBuf));
    UINT16 rxActual = 0u;
    NTSTATUS xferStatus = STATUS_UNSUCCESSFUL;

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);
    status = Hisi02a2AcquireDiagBusLocked(devCtx, Request);
    if (NT_SUCCESS(status)) {
        BOOLEAN needsDisable = FALSE;
        xferStatus = Hisi02a2ExecDiagXferLocked(
            devCtx, &reqCopy, &xferTiming, rxBuf, &rxActual, &needsDisable);
        Hisi02a2ReleaseDiagBusLocked(devCtx, needsDisable);
    }
    WdfWaitLockRelease(devCtx->DiagLock);

    WdfDeviceResumeIdle(devCtx->Device);

    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlZeroMemory(outXfer, sizeof(*outXfer));
    outXfer->AbiVersion = PLAT_I2C_ABI_VERSION;
    outXfer->Size = (UINT32)sizeof(PLAT_I2C_XFER);
    outXfer->Address = reqCopy.Address;
    outXfer->TxBytes = reqCopy.TxBytes;
    outXfer->RxBytes = rxActual;
    outXfer->Flags = reqCopy.Flags;
    outXfer->SpeedHz = effectiveSpeed;
    outXfer->TransferStatus = (INT32)xferStatus;
    if (reqCopy.TxBytes > 0u) {
        RtlCopyMemory(outXfer->TxData, reqCopy.TxData, reqCopy.TxBytes);
    }
    if (rxActual > 0u) {
        RtlCopyMemory(outXfer->RxData, rxBuf, rxActual);
    }

    *BytesReturned = sizeof(PLAT_I2C_XFER);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID EvtDiagIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
) {
    WDFDEVICE rawPdo = WdfIoQueueGetDevice(Queue);
    PHISI02A2_DIAG_PDO_CONTEXT pdoCtx = Hisi02a2GetDiagPdoContext(rawPdo);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(pdoCtx->ParentDevice);

    WDFFILEOBJECT fileObject = WdfRequestGetFileObject(Request);
    PHISI02A2_DIAG_FILE_CONTEXT fileCtx = (fileObject != NULL)
        ? Hisi02a2GetDiagFileContext(fileObject)
        : NULL;

    if (!Hisi02a2IsDiagRequestAdmin(Request, fileCtx)) {
        Hisi02a2LogError("Diagnostic IOCTL 0x%08lX rejected for non-admin caller\n", IoControlCode);
        WdfRequestComplete(Request, STATUS_ACCESS_DENIED);
        return;
    }

    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t bytesReturned = 0u;

    switch (IoControlCode) {
    case IOCTL_PLAT_I2C_GET_INFO:
        status = Hisi02a2HandleDiagGetInfo(devCtx, Request, OutputBufferLength, &bytesReturned);
        break;

    case IOCTL_PLAT_I2C_SCAN:
        status = Hisi02a2HandleDiagScan(
            devCtx, Request, InputBufferLength, OutputBufferLength, &bytesReturned);
        break;

    case IOCTL_PLAT_I2C_XFER:
        status = Hisi02a2HandleDiagXfer(
            devCtx, Request, InputBufferLength, OutputBufferLength, &bytesReturned);
        break;

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, bytesReturned);
}

static NTSTATUS Hisi02a2CreateDiagPdo(
    _In_ WDFDEVICE ParentDevice
) {
    DECLARE_CONST_UNICODE_STRING(deviceId, L"HISI02A2\\PLAT_I2C_DIAG");
    DECLARE_CONST_UNICODE_STRING(hardwareId, L"HISI02A2\\PLAT_I2C_DIAG");
    DECLARE_CONST_UNICODE_STRING(instanceId, L"0");
    DECLARE_CONST_UNICODE_STRING(deviceDesc, L"Hi1620 I2C Diagnostic Interface (HISI02A2)");
    DECLARE_CONST_UNICODE_STRING(deviceLoc, L"HISI02A2");

    PWDFDEVICE_INIT pdoInit = WdfPdoInitAllocate(ParentDevice);
    if (pdoInit == NULL) {
        Hisi02a2LogError("WdfPdoInitAllocate failed\n");
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    NTSTATUS status = WdfPdoInitAssignRawDevice(pdoInit, &GUID_DEVCLASS_SYSTEM);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfPdoInitAssignRawDevice failed: 0x%08lX\n", status);
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    status = WdfPdoInitAssignDeviceID(pdoInit, &deviceId);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfPdoInitAssignDeviceID failed: 0x%08lX\n", status);
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    status = WdfPdoInitAddHardwareID(pdoInit, &hardwareId);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfPdoInitAddHardwareID failed: 0x%08lX\n", status);
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    status = WdfPdoInitAssignInstanceID(pdoInit, &instanceId);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfPdoInitAssignInstanceID failed: 0x%08lX\n", status);
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    status = WdfPdoInitAddDeviceText(pdoInit, &deviceDesc, &deviceLoc, 0x0409u);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfPdoInitAddDeviceText failed: 0x%08lX\n", status);
        WdfDeviceInitFree(pdoInit);
        return status;
    }
    WdfPdoInitSetDefaultLocale(pdoInit, 0x0409u);

    WdfDeviceInitSetDeviceType(pdoInit, FILE_DEVICE_PLAT_I2C);
    WdfDeviceInitSetCharacteristics(pdoInit, FILE_DEVICE_SECURE_OPEN, TRUE);

    status = WdfDeviceInitAssignSDDLString(pdoInit, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfDeviceInitAssignSDDLString failed: 0x%08lX\n", status);
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    WDF_FILEOBJECT_CONFIG fileConfig;
    WDF_FILEOBJECT_CONFIG_INIT(
        &fileConfig,
        EvtDiagFileCreate,
        WDF_NO_EVENT_CALLBACK,
        WDF_NO_EVENT_CALLBACK);
    fileConfig.FileObjectClass |= WdfFileObjectCanBeOptional;

    WDF_OBJECT_ATTRIBUTES fileAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&fileAttrs, HISI02A2_DIAG_FILE_CONTEXT);
    WdfDeviceInitSetFileObjectConfig(pdoInit, &fileConfig, &fileAttrs);

    WDF_OBJECT_ATTRIBUTES pdoAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&pdoAttrs, HISI02A2_DIAG_PDO_CONTEXT);

    WDFDEVICE rawPdo = NULL;
    status = WdfDeviceCreate(&pdoInit, &pdoAttrs, &rawPdo);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfDeviceCreate(RawPDO) failed: 0x%08lX\n", status);
        if (pdoInit != NULL) {
            WdfDeviceInitFree(pdoInit);
        }
        return status;
    }

    PHISI02A2_DIAG_PDO_CONTEXT pdoCtx = Hisi02a2GetDiagPdoContext(rawPdo);
    pdoCtx->ParentDevice = ParentDevice;

    WDF_DEVICE_PNP_CAPABILITIES pnpCaps;
    WDF_DEVICE_PNP_CAPABILITIES_INIT(&pnpCaps);
    pnpCaps.SilentInstall = WdfTrue;
    pnpCaps.NoDisplayInUI = WdfTrue;
    pnpCaps.Removable = WdfFalse;
    pnpCaps.SurpriseRemovalOK = WdfFalse;
    pnpCaps.UniqueID = WdfFalse;
    WdfDeviceSetPnpCapabilities(rawPdo, &pnpCaps);

    WDF_IO_QUEUE_CONFIG queueConfig;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchSequential);
    queueConfig.PowerManaged = WdfFalse;
    queueConfig.EvtIoDeviceControl = EvtDiagIoDeviceControl;

    WDF_OBJECT_ATTRIBUTES queueAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&queueAttrs);
    queueAttrs.ExecutionLevel = WdfExecutionLevelPassive;

    status = WdfIoQueueCreate(rawPdo, &queueConfig, &queueAttrs, NULL);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfIoQueueCreate(RawPDO) failed: 0x%08lX\n", status);
        WdfObjectDelete(rawPdo);
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(rawPdo, &GUID_DEVINTERFACE_PLAT_I2C, NULL);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfDeviceCreateDeviceInterface(PLAT_I2C) failed: 0x%08lX\n", status);
        WdfObjectDelete(rawPdo);
        return status;
    }

    status = WdfFdoAddStaticChild(ParentDevice, rawPdo);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfFdoAddStaticChild failed: 0x%08lX\n", status);
        WdfObjectDelete(rawPdo);
        return status;
    }

    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------
// PnP & Power Management
// ---------------------------------------------------------------------------

static NTSTATUS EvtDevicePrepareHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated
) {
    UNREFERENCED_PARAMETER(ResourcesRaw);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Device);

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);
    WdfSpinLockAcquire(devCtx->TransferLock);
    devCtx->HardwareVerified = FALSE;
    devCtx->DiagReady = FALSE;
    WdfSpinLockRelease(devCtx->TransferLock);
    WdfWaitLockRelease(devCtx->DiagLock);

    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    BOOLEAN foundMem = FALSE;
    BOOLEAN foundInt = FALSE;
    PVOID mappedBase = NULL;
    SIZE_T mappedLength = 0u;

    for (ULONG i = 0u; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc == NULL) {
            continue;
        }
        if (desc->Type == CmResourceTypeMemory && !foundMem) {
            if (desc->u.Memory.Length < DW_I2C_MIN_MMIO_LENGTH) {
                Hisi02a2LogError("MMIO length too small: 0x%lX\n", desc->u.Memory.Length);
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            mappedBase = MmMapIoSpaceEx(
                desc->u.Memory.Start,
                desc->u.Memory.Length,
                PAGE_READWRITE | PAGE_NOCACHE);
            if (mappedBase == NULL) {
                Hisi02a2LogError("MmMapIoSpaceEx failed\n");
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            mappedLength = desc->u.Memory.Length;
            foundMem = TRUE;
        } else if (desc->Type == CmResourceTypeInterrupt) {
            foundInt = TRUE;
        }
    }

    if (!foundMem || !foundInt) {
        Hisi02a2LogError("Missing required resources (mem=%u, int=%u)\n", foundMem, foundInt);
        if (mappedBase != NULL) {
            MmUnmapIoSpace(mappedBase, mappedLength);
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);
    devCtx->MmioBase = mappedBase;
    devCtx->MmioLength = mappedLength;

    // Verify Synopsys DesignWare APB I2C component type signature before any register writes.
    ULONG compType = Hisi02a2ReadReg(devCtx, DW_I2C_REG_COMP_TYPE);
    if (compType != DW_I2C_COMP_TYPE_EXPECTED) {
        Hisi02a2LogError(
            "Unexpected IC_COMP_TYPE=0x%08lX (expected 0x%08X)\n",
            compType,
            DW_I2C_COMP_TYPE_EXPECTED);
        MmUnmapIoSpace(devCtx->MmioBase, devCtx->MmioLength);
        devCtx->MmioBase = NULL;
        devCtx->MmioLength = 0u;
        WdfWaitLockRelease(devCtx->DiagLock);
        return STATUS_NO_SUCH_DEVICE;
    }

    devCtx->HardwareVerified = TRUE;
    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);

    devCtx->CompVersion = Hisi02a2ReadReg(devCtx, DW_I2C_REG_COMP_VERSION);
    ULONG compParam1 = Hisi02a2ReadReg(devCtx, DW_I2C_REG_COMP_PARAM_1);
    HISI02A2_FIFO_DEPTH depths = Hisi02a2DecodeFifoDepth(compParam1);
    devCtx->RxFifoDepth = depths.rxDepth;
    devCtx->TxFifoDepth = depths.txDepth;

    if (devCtx->CompVersion >= DW_I2C_VER_FS_SPKLEN_MIN) {
        devCtx->FsSpklen = Hisi02a2ReadReg(devCtx, DW_I2C_REG_FS_SPKLEN) & 0xFFu;
    } else {
        devCtx->FsSpklen = 0u;
    }

    Hisi02a2QueryAcpiDsd(devCtx);
    Hisi02a2QueryAcpiUid(devCtx);
    WdfWaitLockRelease(devCtx->DiagLock);

    Hisi02a2LogInfo(
        "Prepared DW APB I2C: uid=%u compType=0x%08lX ver=0x%08lX rxFifo=%lu txFifo=%lu spklen=%lu\n",
        devCtx->ControllerUid,
        compType,
        devCtx->CompVersion,
        devCtx->RxFifoDepth,
        devCtx->TxFifoDepth,
        devCtx->FsSpklen);

    return STATUS_SUCCESS;
}

static NTSTATUS EvtDeviceReleaseHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesTranslated
) {
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Device);

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);

    WdfSpinLockAcquire(devCtx->TransferLock);
    BOOLEAN wasVerified = devCtx->HardwareVerified;
    devCtx->DiagReady = FALSE;
    devCtx->HardwareVerified = FALSE;
    WdfSpinLockRelease(devCtx->TransferLock);

    if (devCtx->MmioBase != NULL) {
        if (wasVerified) {
            (void)Hisi02a2DisableController(devCtx);
        }
        MmUnmapIoSpace(devCtx->MmioBase, devCtx->MmioLength);
        WdfSpinLockAcquire(devCtx->TransferLock);
        devCtx->MmioBase = NULL;
        devCtx->MmioLength = 0u;
        WdfSpinLockRelease(devCtx->TransferLock);
    }

    WdfWaitLockRelease(devCtx->DiagLock);
    return STATUS_SUCCESS;
}

static NTSTATUS EvtDeviceD0Entry(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE PreviousState
) {
    UNREFERENCED_PARAMETER(PreviousState);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Device);

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);

    if (!Hisi02a2DisableController(devCtx)) {
        Hisi02a2LogError("D0Entry: controller did not disable cleanly\n");
    }

    HISI02A2_TIMING defaultTiming;
    if (Hisi02a2ComputeTiming(
            devCtx->IcClkHz,
            devCtx->DefaultBusSpeedHz,
            devCtx->SdaFallNs,
            devCtx->SclFallNs,
            devCtx->SdaHoldNs,
            devCtx->FsSpklen,
            &defaultTiming)) {
        Hisi02a2ProgramTimingsWhileDisabled(devCtx, &defaultTiming);
    }

    Hisi02a2WriteReg(devCtx, DW_I2C_REG_INTR_MASK, 0u);
    (void)Hisi02a2ReadReg(devCtx, DW_I2C_REG_CLR_INTR);

    WdfSpinLockAcquire(devCtx->TransferLock);
    devCtx->ConfiguredTarget = NULL;
    devCtx->BusHeldWithoutStop = FALSE;
    devCtx->LastLockedDir = HISI02A2_DIR_NONE;
    devCtx->DiagReady = TRUE;
    WdfSpinLockRelease(devCtx->TransferLock);

    WdfWaitLockRelease(devCtx->DiagLock);
    return STATUS_SUCCESS;
}

static NTSTATUS EvtDeviceD0Exit(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE TargetState
) {
    UNREFERENCED_PARAMETER(TargetState);
    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(Device);

    WdfWaitLockAcquire(devCtx->DiagLock, NULL);

    WdfSpinLockAcquire(devCtx->TransferLock);
    devCtx->DiagReady = FALSE;
    WdfSpinLockRelease(devCtx->TransferLock);

    if (devCtx->TimeoutTimer != NULL) {
        (void)WdfTimerStop(devCtx->TimeoutTimer, TRUE);
    }
    if (devCtx->DelayTimer != NULL) {
        (void)WdfTimerStop(devCtx->DelayTimer, TRUE);
    }

    if (devCtx->MmioBase != NULL && devCtx->HardwareVerified) {
        if (!Hisi02a2DisableController(devCtx)) {
            Hisi02a2LogError("D0Exit: controller disable timed out\n");
        }
    }

    WdfWaitLockRelease(devCtx->DiagLock);
    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------
// DriverEntry & EvtDriverDeviceAdd
// ---------------------------------------------------------------------------

static NTSTATUS EvtDriverDeviceAdd(
    _In_ WDFDRIVER Driver,
    _Inout_ PWDFDEVICE_INIT DeviceInit
) {
    UNREFERENCED_PARAMETER(Driver);

    // SpbCx owns file objects and device security; configure before WdfDeviceCreate.
    NTSTATUS status = SpbDeviceInitConfig(DeviceInit);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("SpbDeviceInitConfig failed: 0x%08lX\n", status);
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = EvtDevicePrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = EvtDeviceReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry = EvtDeviceD0Entry;
    pnpCallbacks.EvtDeviceD0Exit = EvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES devAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&devAttrs, HISI02A2_DEVICE_CONTEXT);

    WDFDEVICE device = NULL;
    status = WdfDeviceCreate(&DeviceInit, &devAttrs, &device);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfDeviceCreate failed: 0x%08lX\n", status);
        return status;
    }

    PHISI02A2_DEVICE_CONTEXT devCtx = Hisi02a2GetDeviceContext(device);
    devCtx->Device = device;
    devCtx->IcClkHz = HISI02A2_DEFAULT_IC_CLK_HZ;
    devCtx->DefaultBusSpeedHz = HISI02A2_SPEED_STANDARD_HZ;
    devCtx->ControllerUid = 0xFFFFFFFFu;

    // Initialize SpbCx 1.1 controller interface.
    SPB_CONTROLLER_CONFIG spbConfig;
    SPB_CONTROLLER_CONFIG_INIT(&spbConfig);
    spbConfig.ControllerDispatchType = WdfIoQueueDispatchSequential;
    spbConfig.PowerManaged = WdfTrue;
    spbConfig.EvtSpbTargetConnect = EvtSpbTargetConnect;
    spbConfig.EvtSpbTargetDisconnect = EvtSpbTargetDisconnect;
    spbConfig.EvtSpbControllerLock = EvtSpbControllerLock;
    spbConfig.EvtSpbControllerUnlock = EvtSpbControllerUnlock;
    spbConfig.EvtSpbIoRead = EvtSpbIoRead;
    spbConfig.EvtSpbIoWrite = EvtSpbIoWrite;
    spbConfig.EvtSpbIoSequence = EvtSpbIoSequence;

    status = SpbDeviceInitialize(device, &spbConfig);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("SpbDeviceInitialize failed: 0x%08lX\n", status);
        return status;
    }

    WDF_OBJECT_ATTRIBUTES targetAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&targetAttrs, HISI02A2_TARGET_CONTEXT);
    SpbControllerSetTargetAttributes(device, &targetAttrs);

    // Create spinlock guarding the transfer state machine.
    WDF_OBJECT_ATTRIBUTES lockAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
    lockAttrs.ParentObject = device;
    status = WdfSpinLockCreate(&lockAttrs, &devCtx->TransferLock);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfSpinLockCreate failed: 0x%08lX\n", status);
        return status;
    }

    // Create passive waitlock serializing diagnostic IOCTLs with PnP/Power callbacks.
    status = WdfWaitLockCreate(&lockAttrs, &devCtx->DiagLock);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfWaitLockCreate failed: 0x%08lX\n", status);
        return status;
    }

    // Create transfer timeout guard timer.
    WDF_TIMER_CONFIG timerConfig;
    WDF_TIMER_CONFIG_INIT(&timerConfig, EvtTransferTimeoutTimer);
    timerConfig.AutomaticSerialization = FALSE;

    WDF_OBJECT_ATTRIBUTES timerAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&timerAttrs);
    timerAttrs.ParentObject = device;
    timerAttrs.ExecutionLevel = WdfExecutionLevelDispatch;
    status = WdfTimerCreate(&timerConfig, &timerAttrs, &devCtx->TimeoutTimer);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfTimerCreate(Timeout) failed: 0x%08lX\n", status);
        return status;
    }

    // Create inter-transfer delay timer (avoids >50 us stalls under TransferLock).
    WDF_TIMER_CONFIG delayTimerConfig;
    WDF_TIMER_CONFIG_INIT(&delayTimerConfig, EvtInterTransferDelayTimer);
    delayTimerConfig.AutomaticSerialization = FALSE;
    status = WdfTimerCreate(&delayTimerConfig, &timerAttrs, &devCtx->DelayTimer);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfTimerCreate(Delay) failed: 0x%08lX\n", status);
        return status;
    }

    // Create interrupt object (automatically bound to PnP GSI resource).
    WDF_INTERRUPT_CONFIG intrConfig;
    WDF_INTERRUPT_CONFIG_INIT(&intrConfig, EvtInterruptIsr, EvtInterruptDpc);
    status = WdfInterruptCreate(device, &intrConfig, WDF_NO_OBJECT_ATTRIBUTES, &devCtx->Interrupt);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfInterruptCreate failed: 0x%08lX\n", status);
        return status;
    }

    // Expose GUID_DEVINTERFACE_PLAT_I2C on a static Raw Child PDO so platctl
    // never interferes with SpbCx file-object handling on the parent FDO.
    NTSTATUS diagStatus = Hisi02a2CreateDiagPdo(device);
    if (!NT_SUCCESS(diagStatus)) {
        Hisi02a2LogError("Hisi02a2CreateDiagPdo failed (SpbCx FDO still active): 0x%08lX\n", diagStatus);
    }

    return STATUS_SUCCESS;
}

__declspec(code_seg("INIT"))
NTSTATUS DriverEntry(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, EvtDriverDeviceAdd);
    config.DriverPoolTag = HISI02A2_POOL_TAG;

    NTSTATUS status = WdfDriverCreate(
        DriverObject,
        RegistryPath,
        WDF_NO_OBJECT_ATTRIBUTES,
        &config,
        WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        Hisi02a2LogError("WdfDriverCreate failed: 0x%08lX\n", status);
    }
    return status;
}
