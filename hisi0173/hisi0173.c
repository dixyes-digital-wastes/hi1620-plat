// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi0173.c — Hi1620 Synopsys DW APB SSI (ACPI\HISI0173) SpbCx 1.1 Controller Driver
//
// Supports 250 MHz input clock, v3 DFS and v4 DFS_32 CTRLR0 encodings,
// external GPIO chip-select lines via Resource Hub (GPO0), edge-triggered
// GSI 491 with safe polling recovery, full-duplex IOCTL_SPB_FULL_DUPLEX,
// multi-transfer sequences, and controller lock/unlock.

#include <ntifs.h>
#include <wdf.h>
#include <spbcx.h>
#define RESHUB_USE_HELPER_ROUTINES
#include <reshub.h>
#include <gpio.h>
#include <wdmsec.h>
#include <acpiioct.h>
#include <initguid.h>
#include <devguid.h>

#include "plat_spi_ioctl.h"
#include "hisi0173_logic.h"

C_ASSERT(sizeof(PLAT_SPI_INFO) == 108u);
C_ASSERT(sizeof(PLAT_SPI_SCAN_REQ) == 40u);
C_ASSERT(sizeof(PLAT_SPI_SCAN_ENTRY) == 48u);
C_ASSERT(sizeof(PLAT_SPI_SCAN_RESULT) == 400u);
C_ASSERT(sizeof(PLAT_SPI_XFER) == 540u);
C_ASSERT(HISI0173_DIAG_MAX_SCAN_CS == PLAT_SPI_MAX_SCAN_CS);
C_ASSERT(HISI0173_DIAG_MAX_XFER_BYTES == PLAT_SPI_MAX_XFER_BYTES);
C_ASSERT(HISI0173_DIAG_MAX_CUSTOM_PROBE == PLAT_SPI_MAX_CUSTOM_PROBE);
C_ASSERT(HISI0173_DIAG_JEDEC_LEN == PLAT_SPI_JEDEC_LEN);
C_ASSERT(HISI0173_DIAG_FLAG_MISO_ACTIVE == PLAT_SPI_CS_FLAG_MISO_ACTIVE);
C_ASSERT(HISI0173_DIAG_FLAG_JEDEC_VALID == PLAT_SPI_CS_FLAG_JEDEC_VALID);
C_ASSERT(HISI0173_DIAG_FLAG_MISO_ALL_FF == PLAT_SPI_CS_FLAG_MISO_ALL_FF);
C_ASSERT(HISI0173_DIAG_FLAG_MISO_ALL_00 == PLAT_SPI_CS_FLAG_MISO_ALL_00);

#if DBG
#define Hisi0173LogError(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, "[hisi0173] ERR: " __VA_ARGS__)
#define Hisi0173LogInfo(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL, "[hisi0173] " __VA_ARGS__)
#else
#define Hisi0173LogError(...) ((void)0)
#define Hisi0173LogInfo(...)  ((void)0)
#endif

#define HISI0173_POOL_TAG                  '371H'
#define HISI0173_GPIO_IOCTL_TIMEOUT_MS     1000
#define HISI0173_ACPI_IOCTL_TIMEOUT_MS     500
#define HISI0173_IRQ_SLICE_TIMEOUT_MS      2
#define HISI0173_BUSY_WAIT_TIMEOUT_US      50000u
#define HISI0173_FAST_POLL_US              2000u
#define HISI0173_MAX_DELAY_US              5000000u
#define HISI0173_DELAY_SLICE_US            100000u
#define HISI0173_UID_UNKNOWN               0xFFFFFFFFu

typedef struct _HISI0173_DEVICE_CONTEXT {
    WDFDEVICE Device;
    WDFWAITLOCK BusLock;
    PVOID MmioBase;
    SIZE_T MmioLength;
    WDFINTERRUPT Interrupt;
    BOOLEAN HasInterrupt;

    ULONG ControllerUid;
    ULONG InputClockHz;
    ULONG SsiVersionId;
    ULONG FifoDepth;
    BOOLEAN UseDfs32;
    BOOLEAN HardwareReady;

    WDFIOTARGET GpioCsTargets[HISI0173_MAX_GPIO_CS];
    LARGE_INTEGER GpioCsIds[HISI0173_MAX_GPIO_CS];
    ULONG GpioCsCount;
    ULONG DeclaredNumCs;

    SPBTARGET LockedTarget;
    SPBTARGET ActiveCsTarget;
    BOOLEAN CsAsserted;

    KEVENT IrqEvent;
    volatile LONG IrqPendingStatus;
    volatile LONG IrqErrorFlag;
} HISI0173_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI0173_DEVICE_CONTEXT, Hisi0173GetDeviceContext);

typedef struct _HISI0173_DIAG_PDO_CONTEXT {
    WDFDEVICE ParentDevice;
} HISI0173_DIAG_PDO_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI0173_DIAG_PDO_CONTEXT, Hisi0173GetDiagPdoContext);

typedef struct _HISI0173_DIAG_FILE_CONTEXT {
    BOOLEAN IsAdmin;
} HISI0173_DIAG_FILE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI0173_DIAG_FILE_CONTEXT, Hisi0173GetDiagFileContext);

typedef struct _HISI0173_TARGET_CONTEXT {
    HISI0173_TARGET_CONFIG Config;
    HISI0173_CS_RESOLUTION CsResolution;
    ULONG Baudr;
    ULONG EffectiveClockHz;
    ULONG Ctrlr0TxRx;
} HISI0173_TARGET_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI0173_TARGET_CONTEXT, Hisi0173GetTargetContext);

typedef struct _HISI0173_MDL_CURSOR {
    PMDL CurrentMdl;
    PUCHAR CurrentPtr;
    ULONG CurrentLength;
    ULONG CurrentOffset;
    size_t RemainingBytes;
} HISI0173_MDL_CURSOR;

// ---------------------------------------------------------------------------
// Forward Declarations
// ---------------------------------------------------------------------------
EXTERN_C __declspec(code_seg("INIT")) DRIVER_INITIALIZE DriverEntry;
static EVT_WDF_DRIVER_DEVICE_ADD EvtDriverDeviceAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE EvtDevicePrepareHardware;
static EVT_WDF_DEVICE_RELEASE_HARDWARE EvtDeviceReleaseHardware;
static EVT_WDF_DEVICE_D0_ENTRY EvtDeviceD0Entry;
static EVT_WDF_DEVICE_D0_EXIT EvtDeviceD0Exit;
static EVT_WDF_INTERRUPT_ISR EvtInterruptIsr;
static EVT_WDF_INTERRUPT_DPC EvtInterruptDpc;
static EVT_WDF_IO_IN_CALLER_CONTEXT EvtSpbIoInCallerContext;

static EVT_SPB_TARGET_CONNECT EvtSpbTargetConnect;
static EVT_SPB_TARGET_DISCONNECT EvtSpbTargetDisconnect;
static EVT_SPB_CONTROLLER_LOCK EvtSpbControllerLock;
static EVT_SPB_CONTROLLER_UNLOCK EvtSpbControllerUnlock;
static EVT_SPB_CONTROLLER_READ EvtSpbIoRead;
static EVT_SPB_CONTROLLER_WRITE EvtSpbIoWrite;
static EVT_SPB_CONTROLLER_SEQUENCE EvtSpbIoSequence;
static EVT_SPB_CONTROLLER_OTHER EvtSpbIoOther;

static EVT_WDF_DEVICE_FILE_CREATE EvtDiagFileCreate;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL EvtDiagIoDeviceControl;

// ---------------------------------------------------------------------------
// MMIO Register Helpers
// ---------------------------------------------------------------------------
static __forceinline ULONG Hisi0173ReadReg(
    _In_ const HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ ULONG offset
) {
    return READ_REGISTER_ULONG((PULONG)((uintptr_t)devCtx->MmioBase + offset));
}

static __forceinline VOID Hisi0173WriteReg(
    _In_ const HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ ULONG offset,
    _In_ ULONG value
) {
    WRITE_REGISTER_ULONG((PULONG)((uintptr_t)devCtx->MmioBase + offset), value);
}

static VOID Hisi0173DisableHardware(
    _In_ const HISI0173_DEVICE_CONTEXT *devCtx
) {
    if (devCtx->MmioBase == NULL) {
        return;
    }
    Hisi0173WriteReg(devCtx, DW_SSI_REG_IMR, 0u);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_SER, 0u);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_SSIENR, DW_SSI_SSIENR_DISABLE);
    (VOID)Hisi0173ReadReg(devCtx, DW_SSI_REG_ICR);
}

static VOID Hisi0173ProbeController(
    _Inout_ HISI0173_DEVICE_CONTEXT *devCtx
) {
    Hisi0173DisableHardware(devCtx);

    devCtx->SsiVersionId = Hisi0173ReadReg(devCtx, DW_SSI_REG_SSI_VERSION_ID);

    // Probe DFS_32 writability in CTRLR0 while SSIENR == 0 in case SSI_VERSION_ID is 0.
    ULONG probeReadback = 0u;
    if (!Hisi0173VersionUsesDfs32(devCtx->SsiVersionId)) {
        Hisi0173WriteReg(devCtx, DW_SSI_REG_CTRLR0, DW_SSI_CTRLR0_DFS32_MASK);
        probeReadback = Hisi0173ReadReg(devCtx, DW_SSI_REG_CTRLR0);
        Hisi0173WriteReg(devCtx, DW_SSI_REG_CTRLR0, 0u);
    }
    devCtx->UseDfs32 = Hisi0173DetectDfs32(devCtx->SsiVersionId, probeReadback) ? TRUE : FALSE;

    // Probe TX FIFO depth via TXFTLR while disabled:
    // DW APB SSI either rejects values >= depth or masks them, so the first
    // value v in [1..255] that fails to read back equals the FIFO depth.
    Hisi0173WriteReg(devCtx, DW_SSI_REG_TXFTLR, 0u);
    ULONG probedDepth = HISI0173_MAX_FIFO_DEPTH;
    for (ULONG v = 1u; v < HISI0173_MAX_FIFO_DEPTH; v++) {
        Hisi0173WriteReg(devCtx, DW_SSI_REG_TXFTLR, v);
        ULONG readback = Hisi0173ReadReg(devCtx, DW_SSI_REG_TXFTLR);
        if (readback != v) {
            probedDepth = v;
            break;
        }
    }
    Hisi0173WriteReg(devCtx, DW_SSI_REG_TXFTLR, 0u);
    devCtx->FifoDepth = Hisi0173SanitizeFifoDepth(probedDepth);

    Hisi0173LogInfo(
        "Probed DW SSI: version=0x%08x dfs32=%u fifoDepth=%u (raw=%u)\n",
        devCtx->SsiVersionId,
        devCtx->UseDfs32 ? 1u : 0u,
        devCtx->FifoDepth,
        probedDepth
    );
}

// ---------------------------------------------------------------------------
// Chained MDL Cursor Helpers
// ---------------------------------------------------------------------------
static NTSTATUS Hisi0173MdlCursorMapCurrent(
    _Inout_ HISI0173_MDL_CURSOR *cursor
) {
    while (cursor->CurrentMdl != NULL) {
        ULONG byteCount = MmGetMdlByteCount(cursor->CurrentMdl);
        if (byteCount > 0u) {
            PVOID mapped = MmGetSystemAddressForMdlSafe(
                cursor->CurrentMdl,
                NormalPagePriority | MdlMappingNoExecute
            );
            if (mapped == NULL) {
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            cursor->CurrentPtr = (PUCHAR)mapped;
            cursor->CurrentLength = byteCount;
            cursor->CurrentOffset = 0u;
            return STATUS_SUCCESS;
        }
        cursor->CurrentMdl = cursor->CurrentMdl->Next;
    }

    cursor->CurrentPtr = NULL;
    cursor->CurrentLength = 0u;
    cursor->CurrentOffset = 0u;
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0173MdlCursorInit(
    _Out_ HISI0173_MDL_CURSOR *cursor,
    _In_opt_ PMDL mdl,
    _In_ size_t totalBytes
) {
    RtlZeroMemory(cursor, sizeof(*cursor));
    cursor->CurrentMdl = mdl;
    cursor->RemainingBytes = totalBytes;

    if (totalBytes == 0u) {
        return STATUS_SUCCESS;
    }
    if (mdl == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    NTSTATUS status = Hisi0173MdlCursorMapCurrent(cursor);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (cursor->CurrentPtr == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0173MdlCursorReadByte(
    _Inout_ HISI0173_MDL_CURSOR *cursor,
    _Out_ UCHAR *outByte
) {
    if (cursor->RemainingBytes == 0u) {
        *outByte = 0u;
        return STATUS_SUCCESS;
    }

    if (cursor->CurrentOffset >= cursor->CurrentLength) {
        if (cursor->CurrentMdl == NULL || cursor->CurrentMdl->Next == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        cursor->CurrentMdl = cursor->CurrentMdl->Next;
        NTSTATUS status = Hisi0173MdlCursorMapCurrent(cursor);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        if (cursor->CurrentPtr == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }
    }

    *outByte = cursor->CurrentPtr[cursor->CurrentOffset++];
    cursor->RemainingBytes--;
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0173MdlCursorWriteByte(
    _Inout_ HISI0173_MDL_CURSOR *cursor,
    _In_ UCHAR value
) {
    if (cursor->RemainingBytes == 0u) {
        return STATUS_SUCCESS;
    }

    if (cursor->CurrentOffset >= cursor->CurrentLength) {
        if (cursor->CurrentMdl == NULL || cursor->CurrentMdl->Next == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        cursor->CurrentMdl = cursor->CurrentMdl->Next;
        NTSTATUS status = Hisi0173MdlCursorMapCurrent(cursor);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        if (cursor->CurrentPtr == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }
    }

    cursor->CurrentPtr[cursor->CurrentOffset++] = value;
    cursor->RemainingBytes--;
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0173MdlCursorReadFrame(
    _Inout_ HISI0173_MDL_CURSOR *cursor,
    _In_ UCHAR bytesPerFrame,
    _Out_ ULONG *outFrame
) {
    UCHAR lo = 0u;
    NTSTATUS status = Hisi0173MdlCursorReadByte(cursor, &lo);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (bytesPerFrame == 1u) {
        *outFrame = (ULONG)lo;
        return STATUS_SUCCESS;
    }

    UCHAR hi = 0u;
    status = Hisi0173MdlCursorReadByte(cursor, &hi);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    *outFrame = (ULONG)lo | ((ULONG)hi << 8);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0173MdlCursorWriteFrame(
    _Inout_ HISI0173_MDL_CURSOR *cursor,
    _In_ UCHAR bytesPerFrame,
    _In_ ULONG frame
) {
    NTSTATUS status = Hisi0173MdlCursorWriteByte(cursor, (UCHAR)(frame & 0xFFu));
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (bytesPerFrame == 1u) {
        return STATUS_SUCCESS;
    }
    return Hisi0173MdlCursorWriteByte(cursor, (UCHAR)((frame >> 8) & 0xFFu));
}

// ---------------------------------------------------------------------------
// GPIO Chip-Select Control
// ---------------------------------------------------------------------------
static NTSTATUS Hisi0173WriteGpioPin(
    _In_ WDFIOTARGET gpioTarget,
    _In_ UCHAR pinValue
) {
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);

    UCHAR inData = pinValue;
    UCHAR outData = 0u;
    WDF_MEMORY_DESCRIPTOR inDesc;
    WDF_MEMORY_DESCRIPTOR outDesc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &inData, sizeof(inData));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, &outData, sizeof(outData));

    WDF_REQUEST_SEND_OPTIONS sendOpts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&sendOpts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(
        &sendOpts,
        WDF_REL_TIMEOUT_IN_MS(HISI0173_GPIO_IOCTL_TIMEOUT_MS)
    );

    ULONG_PTR bytesReturned = 0u;
    return WdfIoTargetSendIoctlSynchronously(
        gpioTarget,
        NULL,
        IOCTL_GPIO_WRITE_PINS,
        &inDesc,
        &outDesc,
        &sendOpts,
        &bytesReturned
    );
}

static NTSTATUS Hisi0173SetChipSelect(
    _Inout_ HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ SPBTARGET target,
    _In_ const HISI0173_TARGET_CONTEXT *targetCtx,
    _In_ BOOLEAN assertCs
) {
    if (!targetCtx->CsResolution.valid) {
        return STATUS_INVALID_DEVICE_REQUEST;
    }

    if (targetCtx->CsResolution.mode == HISI0173_CS_GPIO) {
        ULONG idx = targetCtx->CsResolution.gpioIndex;
        if (idx >= devCtx->GpioCsCount || devCtx->GpioCsTargets[idx] == NULL) {
            return STATUS_DEVICE_NOT_READY;
        }
        UCHAR pinValue = Hisi0173GpioCsOutputValue(
            assertCs ? true : false,
            targetCtx->Config.csActiveHigh
        );
        NTSTATUS status = Hisi0173WriteGpioPin(devCtx->GpioCsTargets[idx], pinValue);
        if (!NT_SUCCESS(status)) {
            Hisi0173LogError(
                "IOCTL_GPIO_WRITE_PINS failed for CS%u (val=%u): 0x%08x\n",
                idx,
                pinValue,
                status
            );
            return status;
        }
    }

    if (assertCs) {
        devCtx->CsAsserted = TRUE;
        devCtx->ActiveCsTarget = target;
    } else if (devCtx->ActiveCsTarget == target) {
        devCtx->CsAsserted = FALSE;
        devCtx->ActiveCsTarget = NULL;
    }

    return STATUS_SUCCESS;
}

static VOID Hisi0173CloseGpioCsTargets(
    _Inout_ HISI0173_DEVICE_CONTEXT *devCtx
) {
    for (ULONG i = 0u; i < devCtx->GpioCsCount; i++) {
        if (devCtx->GpioCsTargets[i] != NULL) {
            WdfIoTargetClose(devCtx->GpioCsTargets[i]);
            WdfObjectDelete(devCtx->GpioCsTargets[i]);
            devCtx->GpioCsTargets[i] = NULL;
        }
    }
    devCtx->GpioCsCount = 0u;
    devCtx->DeclaredNumCs = 0u;
}

// ---------------------------------------------------------------------------
// Core DW APB SSI Transfer Engine
// ---------------------------------------------------------------------------
static NTSTATUS Hisi0173ValidateMdlChainLength(
    _In_opt_ PMDL mdl,
    _In_ size_t requiredBytes
) {
    if (requiredBytes == 0u) {
        return STATUS_SUCCESS;
    }
    if (mdl == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    size_t totalBytes = 0u;
    for (PMDL cur = mdl; cur != NULL; cur = cur->Next) {
        totalBytes += (size_t)MmGetMdlByteCount(cur);
        if (totalBytes >= requiredBytes) {
            return STATUS_SUCCESS;
        }
    }
    return STATUS_BUFFER_TOO_SMALL;
}

static NTSTATUS Hisi0173DelayUs(
    _In_ SPBREQUEST spbRequest,
    _In_ ULONG delayUs
) {
    if (delayUs == 0u) {
        return STATUS_SUCCESS;
    }
    if (delayUs > HISI0173_MAX_DELAY_US) {
        delayUs = HISI0173_MAX_DELAY_US;
    }
    if (delayUs <= 50u || KeGetCurrentIrql() > PASSIVE_LEVEL) {
        ULONG stallUs = (delayUs <= 50u) ? delayUs : 50u;
        KeStallExecutionProcessor(stallUs);
        return STATUS_SUCCESS;
    }

    ULONG remainingUs = delayUs;
    while (remainingUs > 0u) {
        if (WdfRequestIsCanceled((WDFREQUEST)spbRequest)) {
            return STATUS_CANCELLED;
        }
        ULONG sliceUs = (remainingUs > HISI0173_DELAY_SLICE_US)
            ? HISI0173_DELAY_SLICE_US
            : remainingUs;
        LARGE_INTEGER interval;
        interval.QuadPart = -((LONGLONG)sliceUs * 10LL);
        KeDelayExecutionThread(KernelMode, FALSE, &interval);
        remainingUs -= sliceUs;
    }
    if (WdfRequestIsCanceled((WDFREQUEST)spbRequest)) {
        return STATUS_CANCELLED;
    }
    return STATUS_SUCCESS;
}

static BOOLEAN Hisi0173ElapsedUs(
    _In_ LARGE_INTEGER startQpc,
    _In_ LARGE_INTEGER qpcFreq,
    _In_ ULONG timeoutUs
) {
    if (qpcFreq.QuadPart <= 0) {
        return FALSE;
    }
    LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
    LONGLONG delta = now.QuadPart - startQpc.QuadPart;
    if (delta < 0) {
        return FALSE;
    }
    ULONGLONG elapsedUs = ((ULONGLONG)delta * 1000000ull) / (ULONGLONG)qpcFreq.QuadPart;
    return elapsedUs >= (ULONGLONG)timeoutUs;
}

static NTSTATUS Hisi0173WaitNotBusy(
    _In_ const HISI0173_DEVICE_CONTEXT *devCtx
) {
    LARGE_INTEGER qpcFreq;
    LARGE_INTEGER startQpc = KeQueryPerformanceCounter(&qpcFreq);
    LARGE_INTEGER delay1ms;
    delay1ms.QuadPart = -10000LL; // 1 ms relative

    for (;;) {
        ULONG sr = Hisi0173ReadReg(devCtx, DW_SSI_REG_SR);
        if ((sr & DW_SSI_SR_BUSY) == 0u && (sr & DW_SSI_SR_TFE) != 0u) {
            return STATUS_SUCCESS;
        }
        if (Hisi0173ElapsedUs(startQpc, qpcFreq, HISI0173_BUSY_WAIT_TIMEOUT_US)) {
            Hisi0173LogError("Timeout waiting for SSI idle (SR=0x%08x)\n", sr);
            return STATUS_IO_TIMEOUT;
        }
        if (KeGetCurrentIrql() == PASSIVE_LEVEL &&
            Hisi0173ElapsedUs(startQpc, qpcFreq, HISI0173_FAST_POLL_US)) {
            KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
        } else {
            KeStallExecutionProcessor(1u);
        }
    }
}

static VOID Hisi0173ConfigureForTarget(
    _In_ const HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ const HISI0173_TARGET_CONTEXT *targetCtx
) {
    Hisi0173WriteReg(devCtx, DW_SSI_REG_IMR, 0u);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_SER, 0u);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_SSIENR, DW_SSI_SSIENR_DISABLE);

    Hisi0173WriteReg(devCtx, DW_SSI_REG_CTRLR0, targetCtx->Ctrlr0TxRx);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_BAUDR, targetCtx->Baudr);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_TXFTLR, 0u);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_RXFTLR, 0u);
    (VOID)Hisi0173ReadReg(devCtx, DW_SSI_REG_ICR);

    Hisi0173WriteReg(devCtx, DW_SSI_REG_SSIENR, DW_SSI_SSIENR_ENABLE);
    // Always assert SER bit 0 (or target mask) so DW APB SSI generates SCK.
    Hisi0173WriteReg(devCtx, DW_SSI_REG_SER, targetCtx->CsResolution.serMask);
}

static NTSTATUS Hisi0173ExecuteSegment(
    _Inout_ HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ const HISI0173_TARGET_CONTEXT *targetCtx,
    _In_opt_ PMDL txMdl,
    _In_ size_t txBytes,
    _In_opt_ PMDL rxMdl,
    _In_ size_t rxBytes
) {
    if (txBytes == 0u && rxBytes == 0u) {
        return STATUS_SUCCESS;
    }

    HISI0173_XFER_STATE xfer;
    if (!Hisi0173XferInit(
            &xfer,
            txBytes,
            rxBytes,
            targetCtx->Config.dataBitLength,
            devCtx->FifoDepth)) {
        return STATUS_INVALID_PARAMETER;
    }

    HISI0173_MDL_CURSOR txCursor;
    HISI0173_MDL_CURSOR rxCursor;
    NTSTATUS status = Hisi0173MdlCursorInit(&txCursor, txMdl, txBytes);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    status = Hisi0173MdlCursorInit(&rxCursor, rxMdl, rxBytes);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ULONG timeoutUs = Hisi0173ComputeTimeoutUs(
        xfer.totalFrames,
        targetCtx->Config.dataBitLength,
        targetCtx->EffectiveClockHz
    );
    LARGE_INTEGER qpcFreq;
    LARGE_INTEGER startQpc = KeQueryPerformanceCounter(&qpcFreq);
    LARGE_INTEGER stallStartQpc = startQpc;
    LARGE_INTEGER delay1ms;
    delay1ms.QuadPart = -10000LL; // 1 ms relative

    while (!Hisi0173XferIsComplete(&xfer)) {
        // 1. Drain any received frames first to free RX FIFO headroom.
        ULONG rxflr = Hisi0173ReadReg(devCtx, DW_SSI_REG_RXFLR);
        size_t drainCount = Hisi0173PlanRxDrain(&xfer, rxflr);
        for (size_t i = 0u; i < drainCount; i++) {
            ULONG frame = Hisi0173ReadReg(devCtx, DW_SSI_REG_DR0);
            if (xfer.rxCompleted < xfer.rxFrames) {
                status = Hisi0173MdlCursorWriteFrame(&rxCursor, xfer.bytesPerFrame, frame);
                if (!NT_SUCCESS(status)) {
                    return status;
                }
            }
            xfer.rxCompleted++;
        }

        // 2. Issue TX frames bounded by both TX FIFO and RX FIFO headroom.
        ULONG txflr = Hisi0173ReadReg(devCtx, DW_SSI_REG_TXFLR);
        size_t burstCount = Hisi0173PlanTxBurst(&xfer, txflr);
        for (size_t i = 0u; i < burstCount; i++) {
            ULONG frame = 0u;
            if (xfer.txIssued < xfer.txFrames) {
                status = Hisi0173MdlCursorReadFrame(&txCursor, xfer.bytesPerFrame, &frame);
                if (!NT_SUCCESS(status)) {
                    return status;
                }
            }
            Hisi0173WriteReg(devCtx, DW_SSI_REG_DR0, frame);
            xfer.txIssued++;
        }

        if (drainCount > 0u || burstCount > 0u) {
            stallStartQpc = KeQueryPerformanceCounter(NULL);
        }

        if (Hisi0173XferIsComplete(&xfer)) {
            break;
        }

        // Check for hardware FIFO overflow/underflow errors.
        ULONG risr = Hisi0173ReadReg(devCtx, DW_SSI_REG_RISR);
        if ((risr & DW_SSI_INT_ERR_MASK) != 0u) {
            (VOID)Hisi0173ReadReg(devCtx, DW_SSI_REG_ICR);
            Hisi0173LogError("Hardware FIFO error during transfer (RISR=0x%08x)\n", risr);
            return STATUS_IO_DEVICE_ERROR;
        }

        if (Hisi0173ReadReg(devCtx, DW_SSI_REG_RXFLR) > 0u) {
            continue;
        }

        // 3. Wait for RX data using edge-triggered IRQ when in-flight burst is
        //    non-trivial at slower clocks, with short bounded wait so polling
        //    seamlessly recovers if an edge is missed.
        size_t inFlight = xfer.txIssued - xfer.rxCompleted;
        if (devCtx->HasInterrupt &&
            devCtx->Interrupt != NULL &&
            KeGetCurrentIrql() == PASSIVE_LEVEL &&
            inFlight >= 4u &&
            targetCtx->EffectiveClockHz <= 2000000u) {
            ULONG rxThreshold = Hisi0173ComputeRxThreshold(&xfer);

            KeResetEvent(&devCtx->IrqEvent);
            InterlockedExchange(&devCtx->IrqErrorFlag, 0);
            InterlockedExchange(&devCtx->IrqPendingStatus, 0);

            Hisi0173WriteReg(devCtx, DW_SSI_REG_RXFTLR, rxThreshold);
            Hisi0173WriteReg(devCtx, DW_SSI_REG_IMR, DW_SSI_INT_RXFI | DW_SSI_INT_ERR_MASK);

            // Re-check after unmasking to close race with edge-triggered GSI 491.
            if (Hisi0173ReadReg(devCtx, DW_SSI_REG_RXFLR) <= rxThreshold) {
                LARGE_INTEGER waitSlice;
                waitSlice.QuadPart = -((LONGLONG)HISI0173_IRQ_SLICE_TIMEOUT_MS * 10000LL);
                (VOID)KeWaitForSingleObject(
                    &devCtx->IrqEvent,
                    Executive,
                    KernelMode,
                    FALSE,
                    &waitSlice
                );
            }

            Hisi0173WriteReg(devCtx, DW_SSI_REG_IMR, 0u);
            if (InterlockedCompareExchange(&devCtx->IrqErrorFlag, 0, 0) != 0) {
                Hisi0173LogError("ISR reported FIFO error during transfer\n");
                return STATUS_IO_DEVICE_ERROR;
            }
        } else if (KeGetCurrentIrql() == PASSIVE_LEVEL &&
                   Hisi0173ElapsedUs(stallStartQpc, qpcFreq, HISI0173_FAST_POLL_US)) {
            KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
        } else {
            KeStallExecutionProcessor(1u);
        }

        if (Hisi0173ElapsedUs(startQpc, qpcFreq, timeoutUs)) {
            Hisi0173LogError(
                "Transfer timeout (txIssued=%Iu rxCompleted=%Iu total=%Iu SR=0x%08x)\n",
                xfer.txIssued,
                xfer.rxCompleted,
                xfer.totalFrames,
                Hisi0173ReadReg(devCtx, DW_SSI_REG_SR)
            );
            return STATUS_IO_TIMEOUT;
        }
    }

    return Hisi0173WaitNotBusy(devCtx);
}

// ---------------------------------------------------------------------------
// Interrupt Callbacks (Edge-Triggered GSI 491)
// ---------------------------------------------------------------------------
static BOOLEAN EvtInterruptIsr(
    _In_ WDFINTERRUPT Interrupt,
    _In_ ULONG MessageID
) {
    UNREFERENCED_PARAMETER(MessageID);

    HISI0173_DEVICE_CONTEXT *devCtx =
        Hisi0173GetDeviceContext(WdfInterruptGetDevice(Interrupt));
    if (devCtx->MmioBase == NULL) {
        return FALSE;
    }

    ULONG isr = Hisi0173ReadReg(devCtx, DW_SSI_REG_ISR);
    HISI0173_ISR_INFO info = Hisi0173ClassifyIsr(isr);
    if (!info.hasInterrupt) {
        return FALSE;
    }

    if (info.needsIcrClear) {
        (VOID)Hisi0173ReadReg(devCtx, DW_SSI_REG_ICR);
    }

    // Mask all interrupts so the next re-arm produces a clean rising edge.
    Hisi0173WriteReg(devCtx, DW_SSI_REG_IMR, 0u);

    InterlockedOr(&devCtx->IrqPendingStatus, (LONG)isr);
    if (info.hasError) {
        InterlockedExchange(&devCtx->IrqErrorFlag, 1);
    }

    WdfInterruptQueueDpcForIsr(Interrupt);
    return TRUE;
}

static VOID EvtInterruptDpc(
    _In_ WDFINTERRUPT Interrupt,
    _In_ WDFOBJECT AssociatedObject
) {
    UNREFERENCED_PARAMETER(AssociatedObject);

    HISI0173_DEVICE_CONTEXT *devCtx =
        Hisi0173GetDeviceContext(WdfInterruptGetDevice(Interrupt));
    KeSetEvent(&devCtx->IrqEvent, IO_NO_INCREMENT, FALSE);
}

// ---------------------------------------------------------------------------
// SpbCx Target Connect / Disconnect / Lock / Unlock
// ---------------------------------------------------------------------------
static NTSTATUS EvtSpbTargetConnect(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target
) {
    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Controller);
    HISI0173_TARGET_CONTEXT *targetCtx = Hisi0173GetTargetContext(Target);
    RtlZeroMemory(targetCtx, sizeof(*targetCtx));

    SPB_CONNECTION_PARAMETERS connParams;
    SPB_CONNECTION_PARAMETERS_INIT(&connParams);
    SpbTargetGetConnectionParameters(Target, &connParams);

    if (connParams.ConnectionParameters == NULL) {
        Hisi0173LogError("Target connect missing ConnectionParameters\n");
        return STATUS_INVALID_PARAMETER;
    }

    PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER rhBuf =
        (PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER)connParams.ConnectionParameters;

    if (!Hisi0173ParseAcpiDescriptor(
            rhBuf->ConnectionProperties,
            rhBuf->PropertiesLength,
            &targetCtx->Config)) {
        Hisi0173LogError(
            "Invalid ACPI SPI descriptor (len=%u)\n",
            rhBuf->PropertiesLength
        );
        return STATUS_INVALID_PARAMETER;
    }

    WdfWaitLockAcquire(devCtx->BusLock, NULL);

    bool allowNativeFallback = (devCtx->GpioCsCount == 0u);
    targetCtx->CsResolution = Hisi0173ResolveChipSelect(
        targetCtx->Config.deviceSelection,
        devCtx->GpioCsCount,
        devCtx->DeclaredNumCs,
        allowNativeFallback
    );
    if (!targetCtx->CsResolution.valid) {
        ULONG gpioCount = devCtx->GpioCsCount;
        WdfWaitLockRelease(devCtx->BusLock);
        Hisi0173LogError(
            "Target CS%u unavailable (gpioCsCount=%u)\n",
            targetCtx->Config.deviceSelection,
            gpioCount
        );
        UNREFERENCED_PARAMETER(gpioCount);
        return STATUS_NOT_FOUND;
    }

    targetCtx->Baudr = Hisi0173ComputeBaudr(
        devCtx->InputClockHz,
        targetCtx->Config.connectionSpeedHz
    );
    targetCtx->EffectiveClockHz = Hisi0173EffectiveClockHz(
        devCtx->InputClockHz,
        targetCtx->Baudr
    );

    uint32_t ctrlr0 = 0u;
    if (!Hisi0173BuildCtrlr0(
            targetCtx->Config.dataBitLength,
            targetCtx->Config.clockPolarity,
            targetCtx->Config.clockPhase,
            DW_SSI_TMOD_TX_AND_RX,
            devCtx->UseDfs32 ? true : false,
            &ctrlr0)) {
        WdfWaitLockRelease(devCtx->BusLock);
        return STATUS_INVALID_PARAMETER;
    }
    targetCtx->Ctrlr0TxRx = ctrlr0;

    // Ensure the target's chip-select line starts deasserted.
    NTSTATUS status = Hisi0173SetChipSelect(devCtx, Target, targetCtx, FALSE);
    WdfWaitLockRelease(devCtx->BusLock);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    Hisi0173LogInfo(
        "Target connected: CS%u (%s, %s) %u Hz (actual %u Hz, BAUDR=%u) %u-bit mode %u\n",
        targetCtx->Config.deviceSelection,
        (targetCtx->CsResolution.mode == HISI0173_CS_GPIO) ? "GPIO" : "native",
        targetCtx->Config.csActiveHigh ? "ActiveHigh" : "ActiveLow",
        targetCtx->Config.connectionSpeedHz,
        targetCtx->EffectiveClockHz,
        targetCtx->Baudr,
        targetCtx->Config.dataBitLength,
        Hisi0173ModeFromPolPhase(
            targetCtx->Config.clockPolarity,
            targetCtx->Config.clockPhase
        )
    );
    return STATUS_SUCCESS;
}

static VOID EvtSpbTargetDisconnect(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target
) {
    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Controller);
    HISI0173_TARGET_CONTEXT *targetCtx = Hisi0173GetTargetContext(Target);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);
    if (devCtx->LockedTarget == Target || devCtx->ActiveCsTarget == Target) {
        BOOLEAN wasLocked = (devCtx->LockedTarget == Target) ? TRUE : FALSE;
        (VOID)Hisi0173SetChipSelect(devCtx, Target, targetCtx, FALSE);
        if (wasLocked) {
            devCtx->LockedTarget = NULL;
            Hisi0173DisableHardware(devCtx);
        }
    }
    WdfWaitLockRelease(devCtx->BusLock);
}

static VOID EvtSpbControllerLock(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST LockRequest
) {
    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Controller);
    HISI0173_TARGET_CONTEXT *targetCtx = Hisi0173GetTargetContext(Target);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);
    if (!devCtx->HardwareReady || devCtx->MmioBase == NULL) {
        WdfWaitLockRelease(devCtx->BusLock);
        SpbRequestComplete(LockRequest, STATUS_DEVICE_NOT_READY);
        return;
    }

    // Configure and enable controller BEFORE asserting GPIO CS so SCK settles
    // to target CPOL idle state before CS goes active.
    Hisi0173ConfigureForTarget(devCtx, targetCtx);

    NTSTATUS status = Hisi0173SetChipSelect(devCtx, Target, targetCtx, TRUE);
    if (NT_SUCCESS(status)) {
        devCtx->LockedTarget = Target;
    } else {
        Hisi0173DisableHardware(devCtx);
    }
    WdfWaitLockRelease(devCtx->BusLock);
    SpbRequestComplete(LockRequest, status);
}

static VOID EvtSpbControllerUnlock(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST UnlockRequest
) {
    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Controller);
    HISI0173_TARGET_CONTEXT *targetCtx = Hisi0173GetTargetContext(Target);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);
    // Deassert GPIO CS FIRST so disabling SSIENR never glitches SCK while CS is asserted.
    NTSTATUS status = Hisi0173SetChipSelect(devCtx, Target, targetCtx, FALSE);
    if (devCtx->LockedTarget == Target) {
        devCtx->LockedTarget = NULL;
    }
    Hisi0173DisableHardware(devCtx);
    WdfWaitLockRelease(devCtx->BusLock);
    SpbRequestComplete(UnlockRequest, status);
}

// ---------------------------------------------------------------------------
// SpbCx I/O Callbacks (Read / Write / Sequence / FullDuplex)
// ---------------------------------------------------------------------------
static VOID Hisi0173RunSequence(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ ULONG transferCount
) {
    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Controller);
    HISI0173_TARGET_CONTEXT *targetCtx = Hisi0173GetTargetContext(Target);

    if (transferCount == 0u) {
        WdfRequestSetInformation((WDFREQUEST)Request, 0u);
        SpbRequestComplete(Request, STATUS_INVALID_PARAMETER);
        return;
    }

    WdfWaitLockAcquire(devCtx->BusLock, NULL);

    NTSTATUS status = STATUS_SUCCESS;
    size_t totalBytesTransferred = 0u;

    if (!devCtx->HardwareReady || devCtx->MmioBase == NULL) {
        status = STATUS_DEVICE_NOT_READY;
        goto Exit;
    }

    // Pre-validate ALL sequence transfer descriptors, MDLs, and frame alignment
    // BEFORE configuring hardware or asserting chip-select.
    for (ULONG idx = 0u; idx < transferCount; idx++) {
        SPB_TRANSFER_DESCRIPTOR desc;
        PMDL mdl = NULL;
        SPB_TRANSFER_DESCRIPTOR_INIT(&desc);
        SpbRequestGetTransferParameters(Request, idx, &desc, &mdl);

        if (desc.Direction != SpbTransferDirectionToDevice &&
            desc.Direction != SpbTransferDirectionFromDevice) {
            status = STATUS_INVALID_PARAMETER;
            goto Exit;
        }

        size_t txLen = (desc.Direction == SpbTransferDirectionToDevice) ? desc.TransferLength : 0u;
        size_t rxLen = (desc.Direction == SpbTransferDirectionFromDevice) ? desc.TransferLength : 0u;
        HISI0173_XFER_STATE xferCheck;
        if (!Hisi0173XferInit(
                &xferCheck,
                txLen,
                rxLen,
                targetCtx->Config.dataBitLength,
                devCtx->FifoDepth)) {
            status = STATUS_INVALID_PARAMETER;
            goto Exit;
        }

        NTSTATUS mdlStatus = Hisi0173ValidateMdlChainLength(mdl, desc.TransferLength);
        if (!NT_SUCCESS(mdlStatus)) {
            status = mdlStatus;
            goto Exit;
        }
    }

    BOOLEAN manageCs = (devCtx->LockedTarget != Target) ? TRUE : FALSE;

    if (manageCs) {
        Hisi0173ConfigureForTarget(devCtx, targetCtx);
        status = Hisi0173SetChipSelect(devCtx, Target, targetCtx, TRUE);
        if (!NT_SUCCESS(status)) {
            Hisi0173DisableHardware(devCtx);
            goto Exit;
        }
    }

    for (ULONG idx = 0u; idx < transferCount; idx++) {
        SPB_TRANSFER_DESCRIPTOR desc;
        PMDL mdl = NULL;
        SPB_TRANSFER_DESCRIPTOR_INIT(&desc);
        SpbRequestGetTransferParameters(Request, idx, &desc, &mdl);

        if (desc.DelayInUs > 0u) {
            status = Hisi0173DelayUs(Request, desc.DelayInUs);
            if (!NT_SUCCESS(status)) {
                break;
            }
        }

        if (desc.Direction == SpbTransferDirectionToDevice) {
            status = Hisi0173ExecuteSegment(
                devCtx,
                targetCtx,
                mdl,
                desc.TransferLength,
                NULL,
                0u
            );
        } else if (desc.Direction == SpbTransferDirectionFromDevice) {
            status = Hisi0173ExecuteSegment(
                devCtx,
                targetCtx,
                NULL,
                0u,
                mdl,
                desc.TransferLength
            );
        } else {
            status = STATUS_INVALID_PARAMETER;
        }

        if (!NT_SUCCESS(status)) {
            break;
        }
        totalBytesTransferred += desc.TransferLength;
    }

    if (manageCs) {
        NTSTATUS csStatus = Hisi0173SetChipSelect(devCtx, Target, targetCtx, FALSE);
        if (NT_SUCCESS(status) && !NT_SUCCESS(csStatus)) {
            status = csStatus;
        }
        Hisi0173DisableHardware(devCtx);
    }

Exit:
    WdfWaitLockRelease(devCtx->BusLock);
    WdfRequestSetInformation((WDFREQUEST)Request, NT_SUCCESS(status) ? totalBytesTransferred : 0u);
    SpbRequestComplete(Request, status);
}

static VOID EvtSpbIoRead(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ size_t Length
) {
    UNREFERENCED_PARAMETER(Length);
    Hisi0173RunSequence(Controller, Target, Request, 1u);
}

static VOID EvtSpbIoWrite(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ size_t Length
) {
    UNREFERENCED_PARAMETER(Length);
    Hisi0173RunSequence(Controller, Target, Request, 1u);
}

static VOID EvtSpbIoSequence(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ ULONG TransferCount
) {
    Hisi0173RunSequence(Controller, Target, Request, TransferCount);
}

static VOID EvtSpbIoInCallerContext(
    _In_ WDFDEVICE Device,
    _In_ WDFREQUEST Request
) {
    WDF_REQUEST_PARAMETERS params;
    WDF_REQUEST_PARAMETERS_INIT(&params);
    WdfRequestGetParameters(Request, &params);

    if (params.Type == WdfRequestTypeDeviceControl &&
        params.Parameters.DeviceIoControl.IoControlCode == IOCTL_SPB_FULL_DUPLEX) {
        NTSTATUS status = SpbRequestCaptureIoOtherTransferList((SPBREQUEST)Request);
        if (!NT_SUCCESS(status)) {
            Hisi0173LogError(
                "SpbRequestCaptureIoOtherTransferList failed: 0x%08x\n",
                status
            );
            WdfRequestComplete(Request, status);
            return;
        }
    }

    NTSTATUS status = WdfDeviceEnqueueRequest(Device, Request);
    if (!NT_SUCCESS(status)) {
        WdfRequestComplete(Request, status);
    }
}

static VOID EvtSpbIoOther(
    _In_ WDFDEVICE Controller,
    _In_ SPBTARGET Target,
    _In_ SPBREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode
) {
    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);

    if (IoControlCode != IOCTL_SPB_FULL_DUPLEX) {
        SpbRequestComplete(Request, STATUS_NOT_SUPPORTED);
        return;
    }

    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Controller);
    HISI0173_TARGET_CONTEXT *targetCtx = Hisi0173GetTargetContext(Target);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);

    NTSTATUS status = STATUS_SUCCESS;
    size_t totalInfo = 0u;

    if (!devCtx->HardwareReady || devCtx->MmioBase == NULL) {
        status = STATUS_DEVICE_NOT_READY;
        goto Exit;
    }

    SPB_REQUEST_PARAMETERS reqParams;
    SPB_REQUEST_PARAMETERS_INIT(&reqParams);
    SpbRequestGetParameters(Request, &reqParams);
    if (reqParams.SequenceTransferCount != 2u) {
        status = STATUS_INVALID_PARAMETER;
        goto Exit;
    }

    SPB_TRANSFER_DESCRIPTOR txDesc;
    SPB_TRANSFER_DESCRIPTOR rxDesc;
    PMDL txMdl = NULL;
    PMDL rxMdl = NULL;
    SPB_TRANSFER_DESCRIPTOR_INIT(&txDesc);
    SPB_TRANSFER_DESCRIPTOR_INIT(&rxDesc);
    SpbRequestGetTransferParameters(Request, 0u, &txDesc, &txMdl);
    SpbRequestGetTransferParameters(Request, 1u, &rxDesc, &rxMdl);

    if (txDesc.Direction != SpbTransferDirectionToDevice ||
        rxDesc.Direction != SpbTransferDirectionFromDevice) {
        status = STATUS_INVALID_PARAMETER;
        goto Exit;
    }

    // Pre-validate full-duplex frame alignment and both MDL chains BEFORE asserting CS.
    HISI0173_XFER_STATE xferCheck;
    if (!Hisi0173XferInit(
            &xferCheck,
            txDesc.TransferLength,
            rxDesc.TransferLength,
            targetCtx->Config.dataBitLength,
            devCtx->FifoDepth)) {
        status = STATUS_INVALID_PARAMETER;
        goto Exit;
    }

    NTSTATUS mdlStatus = Hisi0173ValidateMdlChainLength(txMdl, txDesc.TransferLength);
    if (NT_SUCCESS(mdlStatus)) {
        mdlStatus = Hisi0173ValidateMdlChainLength(rxMdl, rxDesc.TransferLength);
    }
    if (!NT_SUCCESS(mdlStatus)) {
        status = mdlStatus;
        goto Exit;
    }

    BOOLEAN manageCs = (devCtx->LockedTarget != Target) ? TRUE : FALSE;
    if (manageCs) {
        Hisi0173ConfigureForTarget(devCtx, targetCtx);
        status = Hisi0173SetChipSelect(devCtx, Target, targetCtx, TRUE);
        if (!NT_SUCCESS(status)) {
            Hisi0173DisableHardware(devCtx);
            goto Exit;
        }
    }

    if (txDesc.DelayInUs > 0u) {
        status = Hisi0173DelayUs(Request, txDesc.DelayInUs);
    }

    if (NT_SUCCESS(status)) {
        status = Hisi0173ExecuteSegment(
            devCtx,
            targetCtx,
            txMdl,
            txDesc.TransferLength,
            rxMdl,
            rxDesc.TransferLength
        );
    }

    if (manageCs) {
        NTSTATUS csStatus = Hisi0173SetChipSelect(devCtx, Target, targetCtx, FALSE);
        if (NT_SUCCESS(status) && !NT_SUCCESS(csStatus)) {
            status = csStatus;
        }
        Hisi0173DisableHardware(devCtx);
    }

    if (NT_SUCCESS(status)) {
        totalInfo = txDesc.TransferLength + rxDesc.TransferLength;
    }

Exit:
    WdfWaitLockRelease(devCtx->BusLock);
    WdfRequestSetInformation((WDFREQUEST)Request, totalInfo);
    SpbRequestComplete(Request, status);
}

// ---------------------------------------------------------------------------
// Raw Child PDO Diagnostic Bus Scan & Xfer (GUID_DEVINTERFACE_PLAT_SPI)
// ---------------------------------------------------------------------------
static VOID Hisi0173CopyAsciiZ(
    _Out_writes_bytes_(dstSize) UINT8 *dst,
    _In_ size_t dstSize,
    _In_ PCSTR src
) {
    RtlZeroMemory(dst, dstSize);
    if (dstSize == 0u || src == NULL) {
        return;
    }
    size_t i = 0u;
    while (i + 1u < dstSize && src[i] != '\0') {
        dst[i] = (UINT8)src[i];
        i++;
    }
}

static ULONG Hisi0173GetTotalCsCount(
    _In_ const HISI0173_DEVICE_CONTEXT *devCtx
) {
    ULONG total = (devCtx->GpioCsCount > devCtx->DeclaredNumCs)
        ? devCtx->GpioCsCount
        : devCtx->DeclaredNumCs;
    return (total > 0u) ? total : 1u;
}

static ULONG Hisi0173QueryAcpiUid(
    _In_ WDFDEVICE Device
) {
    ACPI_EVAL_INPUT_BUFFER inBuf;
    RtlZeroMemory(&inBuf, sizeof(inBuf));
    inBuf.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
    inBuf.MethodName[0] = '_';
    inBuf.MethodName[1] = 'U';
    inBuf.MethodName[2] = 'I';
    inBuf.MethodName[3] = 'D';

    ULONGLONG outStorage[8];
    RtlZeroMemory(outStorage, sizeof(outStorage));
    PACPI_EVAL_OUTPUT_BUFFER outBuf = (PACPI_EVAL_OUTPUT_BUFFER)outStorage;

    WDF_MEMORY_DESCRIPTOR inDesc;
    WDF_MEMORY_DESCRIPTOR outDesc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &inBuf, sizeof(inBuf));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, outStorage, sizeof(outStorage));

    WDF_REQUEST_SEND_OPTIONS sendOpts;
    WDF_REQUEST_SEND_OPTIONS_INIT(&sendOpts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(
        &sendOpts,
        WDF_REL_TIMEOUT_IN_MS(HISI0173_ACPI_IOCTL_TIMEOUT_MS)
    );

    ULONG_PTR bytesReturned = 0u;
    NTSTATUS status = WdfIoTargetSendIoctlSynchronously(
        WdfDeviceGetIoTarget(Device),
        NULL,
        IOCTL_ACPI_EVAL_METHOD,
        &inDesc,
        &outDesc,
        &sendOpts,
        &bytesReturned
    );
    if (!NT_SUCCESS(status)) {
        return HISI0173_UID_UNKNOWN;
    }

    const ULONG minHdrLen =
        (ULONG)FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument) +
        (ULONG)FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data);
    if (bytesReturned < (ULONG_PTR)minHdrLen ||
        outBuf->Signature != ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE ||
        outBuf->Count < 1u ||
        outBuf->Length < minHdrLen ||
        (ULONG_PTR)outBuf->Length > bytesReturned) {
        return HISI0173_UID_UNKNOWN;
    }

    const ACPI_METHOD_ARGUMENT UNALIGNED *arg = &outBuf->Argument[0];
    ULONG availData = outBuf->Length - minHdrLen;
    if (arg->Type == ACPI_METHOD_ARGUMENT_INTEGER &&
        arg->DataLength >= sizeof(ULONG) &&
        availData >= sizeof(ULONG)) {
        return arg->Argument;
    }

    if (arg->Type == ACPI_METHOD_ARGUMENT_STRING &&
        arg->DataLength > 0u &&
        arg->DataLength <= availData) {
        ULONGLONG parsed = 0u;
        BOOLEAN anyDigit = FALSE;
        for (USHORT i = 0u; i < arg->DataLength; i++) {
            UCHAR ch = arg->Data[i];
            if (ch == '\0') {
                break;
            }
            if (ch < '0' || ch > '9') {
                return HISI0173_UID_UNKNOWN;
            }
            anyDigit = TRUE;
            parsed = parsed * 10u + (ULONGLONG)(ch - '0');
            if (parsed > 0xFFFFFFFFull) {
                return HISI0173_UID_UNKNOWN;
            }
        }
        return anyDigit ? (ULONG)parsed : HISI0173_UID_UNKNOWN;
    }

    return HISI0173_UID_UNKNOWN;
}

// Executes a single bounded polling full-duplex diagnostic transfer on DW APB SSI.
// Caller MUST hold devCtx->BusLock at PASSIVE_LEVEL, ensure HardwareReady &&
// MmioBase != NULL && LockedTarget == NULL, and hold a WdfDeviceStopIdle reference.
static NTSTATUS Hisi0173DiagExecuteXferLocked(
    _Inout_ HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ const HISI0173_CS_RESOLUTION *csRes,
    _In_ ULONG requestedSpeedHz,
    _In_ UCHAR spiMode,
    _In_ UCHAR bitsPerWord,
    _In_reads_bytes_(length) const UINT8 *txBuf,
    _Out_writes_bytes_(length) UINT8 *rxBuf,
    _In_ UINT16 length,
    _Out_opt_ ULONG *outEffectiveSpeedHz
) {
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);

    RtlZeroMemory(rxBuf, length);
    if (outEffectiveSpeedHz != NULL) {
        *outEffectiveSpeedHz = 0u;
    }

    if (!csRes->valid || length == 0u || length > HISI0173_DIAG_MAX_XFER_BYTES) {
        return STATUS_INVALID_PARAMETER;
    }

    uint8_t cpol = 0u;
    uint8_t cpha = 0u;
    if (!Hisi0173PolPhaseFromMode(spiMode, &cpol, &cpha)) {
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t ctrlr0 = 0u;
    if (!Hisi0173BuildCtrlr0(
            bitsPerWord,
            cpol,
            cpha,
            DW_SSI_TMOD_TX_AND_RX,
            devCtx->UseDfs32 ? true : false,
            &ctrlr0)) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONG baudr = Hisi0173ComputeBaudr(devCtx->InputClockHz, requestedSpeedHz);
    ULONG effectiveHz = Hisi0173EffectiveClockHz(devCtx->InputClockHz, baudr);
    if (outEffectiveSpeedHz != NULL) {
        *outEffectiveSpeedHz = effectiveHz;
    }

    HISI0173_XFER_STATE xfer;
    if (!Hisi0173XferInit(&xfer, (size_t)length, (size_t)length, bitsPerWord, devCtx->FifoDepth)) {
        return STATUS_INVALID_PARAMETER;
    }

    BOOLEAN useGpioCs = (csRes->mode == HISI0173_CS_GPIO) ? TRUE : FALSE;
    WDFIOTARGET gpioTarget = NULL;
    if (useGpioCs) {
        if (csRes->gpioIndex >= devCtx->GpioCsCount ||
            devCtx->GpioCsTargets[csRes->gpioIndex] == NULL) {
            return STATUS_DEVICE_NOT_READY;
        }
        gpioTarget = devCtx->GpioCsTargets[csRes->gpioIndex];
    }

    // Configure DW APB SSI BEFORE asserting GPIO CS so SCK settles to CPOL idle state.
    Hisi0173WriteReg(devCtx, DW_SSI_REG_IMR, 0u);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_SER, 0u);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_SSIENR, DW_SSI_SSIENR_DISABLE);

    Hisi0173WriteReg(devCtx, DW_SSI_REG_CTRLR0, ctrlr0);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_BAUDR, baudr);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_TXFTLR, 0u);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_RXFTLR, 0u);
    (VOID)Hisi0173ReadReg(devCtx, DW_SSI_REG_ICR);

    Hisi0173WriteReg(devCtx, DW_SSI_REG_SSIENR, DW_SSI_SSIENR_ENABLE);
    Hisi0173WriteReg(devCtx, DW_SSI_REG_SER, csRes->serMask);

    NTSTATUS status = STATUS_SUCCESS;
    BOOLEAN gpioAsserted = FALSE;

    if (useGpioCs) {
        status = Hisi0173WriteGpioPin(gpioTarget, Hisi0173GpioCsOutputValue(true, false));
        if (!NT_SUCCESS(status)) {
            Hisi0173DisableHardware(devCtx);
            return status;
        }
        gpioAsserted = TRUE;
    }

    ULONG timeoutUs = Hisi0173ComputeTimeoutUs(xfer.totalFrames, bitsPerWord, effectiveHz);
    LARGE_INTEGER qpcFreq;
    LARGE_INTEGER startQpc = KeQueryPerformanceCounter(&qpcFreq);
    LARGE_INTEGER stallStartQpc = startQpc;
    LARGE_INTEGER delay1ms;
    delay1ms.QuadPart = -10000LL; // 1 ms relative

    while (!Hisi0173XferIsComplete(&xfer)) {
        ULONG rxflr = Hisi0173ReadReg(devCtx, DW_SSI_REG_RXFLR);
        size_t drainCount = Hisi0173PlanRxDrain(&xfer, rxflr);
        for (size_t i = 0u; i < drainCount; i++) {
            ULONG frame = Hisi0173ReadReg(devCtx, DW_SSI_REG_DR0);
            size_t byteOff = xfer.rxCompleted * (size_t)xfer.bytesPerFrame;
            if (byteOff + (size_t)xfer.bytesPerFrame <= (size_t)length) {
                rxBuf[byteOff] = (UINT8)(frame & 0xFFu);
                if (xfer.bytesPerFrame == 2u) {
                    rxBuf[byteOff + 1u] = (UINT8)((frame >> 8) & 0xFFu);
                }
            }
            xfer.rxCompleted++;
        }

        ULONG txflr = Hisi0173ReadReg(devCtx, DW_SSI_REG_TXFLR);
        size_t burstCount = Hisi0173PlanTxBurst(&xfer, txflr);
        for (size_t i = 0u; i < burstCount; i++) {
            ULONG frame = 0u;
            size_t byteOff = xfer.txIssued * (size_t)xfer.bytesPerFrame;
            if (byteOff + (size_t)xfer.bytesPerFrame <= (size_t)length) {
                frame = (ULONG)txBuf[byteOff];
                if (xfer.bytesPerFrame == 2u) {
                    frame |= ((ULONG)txBuf[byteOff + 1u] << 8);
                }
            }
            Hisi0173WriteReg(devCtx, DW_SSI_REG_DR0, frame);
            xfer.txIssued++;
        }

        if (drainCount > 0u || burstCount > 0u) {
            stallStartQpc = KeQueryPerformanceCounter(NULL);
        }

        if (Hisi0173XferIsComplete(&xfer)) {
            break;
        }

        ULONG risr = Hisi0173ReadReg(devCtx, DW_SSI_REG_RISR);
        if ((risr & DW_SSI_INT_ERR_MASK) != 0u) {
            (VOID)Hisi0173ReadReg(devCtx, DW_SSI_REG_ICR);
            status = STATUS_IO_DEVICE_ERROR;
            break;
        }

        if (Hisi0173ReadReg(devCtx, DW_SSI_REG_RXFLR) > 0u) {
            continue;
        }

        if (Hisi0173ElapsedUs(startQpc, qpcFreq, timeoutUs)) {
            status = STATUS_IO_TIMEOUT;
            break;
        }

        if (Hisi0173ElapsedUs(stallStartQpc, qpcFreq, HISI0173_FAST_POLL_US)) {
            KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
        } else {
            KeStallExecutionProcessor(1u);
        }
    }

    if (NT_SUCCESS(status)) {
        status = Hisi0173WaitNotBusy(devCtx);
    }

    // ALWAYS deassert GPIO CS BEFORE disabling SSIENR/SER so SCK never glitches under CS.
    if (gpioAsserted) {
        NTSTATUS csStatus = Hisi0173WriteGpioPin(
            gpioTarget,
            Hisi0173GpioCsOutputValue(false, false)
        );
        if (NT_SUCCESS(status) && !NT_SUCCESS(csStatus)) {
            status = csStatus;
        }
    }
    Hisi0173DisableHardware(devCtx);

    return status;
}

static BOOLEAN Hisi0173IsDiagRequestAdmin(
    _In_ WDFREQUEST Request
) {
    if (WdfRequestGetRequestorMode(Request) == KernelMode) {
        return TRUE;
    }

    WDFFILEOBJECT fileObject = WdfRequestGetFileObject(Request);
    HISI0173_DIAG_FILE_CONTEXT *fileCtx = (fileObject != NULL)
        ? Hisi0173GetDiagFileContext(fileObject)
        : NULL;
    return (fileCtx != NULL && fileCtx->IsAdmin) ? TRUE : FALSE;
}

_Use_decl_annotations_
static VOID EvtDiagFileCreate(
    WDFDEVICE Device,
    WDFREQUEST Request,
    WDFFILEOBJECT FileObject
) {
    UNREFERENCED_PARAMETER(Device);

    HISI0173_DIAG_FILE_CONTEXT *fileCtx = (FileObject != NULL)
        ? Hisi0173GetDiagFileContext(FileObject)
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
        Hisi0173LogError("Unauthorized non-admin diagnostic open rejected\n");
        WdfRequestComplete(Request, STATUS_ACCESS_DENIED);
        return;
    }

    WdfRequestComplete(Request, STATUS_SUCCESS);
}

static NTSTATUS Hisi0173HandleDiagGetInfo(
    _In_ HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _Out_ size_t *BytesReturned
) {
    *BytesReturned = 0u;

    if (OutputBufferLength < sizeof(PLAT_SPI_INFO)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    PVOID outBuf = NULL;
    NTSTATUS status = WdfRequestRetrieveOutputBuffer(
        Request,
        sizeof(PLAT_SPI_INFO),
        &outBuf,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    PLAT_SPI_INFO info;
    RtlZeroMemory(&info, sizeof(info));
    info.AbiVersion = PLAT_SPI_ABI_VERSION;
    info.Size = (UINT32)sizeof(PLAT_SPI_INFO);
    Hisi0173CopyAsciiZ(info.DriverName, sizeof(info.DriverName), "hisi0173");
    Hisi0173CopyAsciiZ(info.ChipName, sizeof(info.ChipName), "Hi1620 DW APB SSI");

    WdfWaitLockAcquire(devCtx->BusLock, NULL);
    ULONG totalCs = Hisi0173GetTotalCsCount(devCtx);
    info.ControllerUid = devCtx->ControllerUid;
    info.InputClockHz = devCtx->InputClockHz;
    info.MinSpeedHz = Hisi0173EffectiveClockHz(devCtx->InputClockHz, HISI0173_MAX_BAUDR);
    info.MaxSpeedHz = Hisi0173EffectiveClockHz(devCtx->InputClockHz, HISI0173_MIN_BAUDR);
    info.FifoDepth = devCtx->FifoDepth;
    info.NumCs = totalCs;
    info.GpioCsCount = devCtx->GpioCsCount;
    info.HardwareVersion = devCtx->SsiVersionId;
    info.Flags = PLAT_SPI_FLAG_FULL_DUPLEX;
    if (devCtx->HardwareReady && devCtx->MmioBase != NULL) {
        info.Flags |= PLAT_SPI_FLAG_READY;
    }
    if (devCtx->GpioCsCount > 0u) {
        info.Flags |= PLAT_SPI_FLAG_HAS_GPIO_CS;
    } else {
        info.Flags |= PLAT_SPI_FLAG_HAS_NATIVE_CS;
    }
    WdfWaitLockRelease(devCtx->BusLock);

    RtlCopyMemory(outBuf, &info, sizeof(info));
    *BytesReturned = sizeof(info);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0173HandleDiagScan(
    _In_ WDFDEVICE ParentDevice,
    _In_ HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _Out_ size_t *BytesReturned
) {
    *BytesReturned = 0u;

    if (!Hisi0173IsDiagRequestAdmin(Request)) {
        return STATUS_ACCESS_DENIED;
    }
    if (InputBufferLength < sizeof(PLAT_SPI_SCAN_REQ) ||
        OutputBufferLength < sizeof(PLAT_SPI_SCAN_RESULT)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    PVOID inBuf = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(
        Request,
        sizeof(PLAT_SPI_SCAN_REQ),
        &inBuf,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // METHOD_BUFFERED aliases input and output buffers; copy input BEFORE touching output.
    PLAT_SPI_SCAN_REQ reqCopy;
    RtlCopyMemory(&reqCopy, inBuf, sizeof(reqCopy));

    if (reqCopy.AbiVersion != PLAT_SPI_ABI_VERSION ||
        reqCopy.Size != (UINT32)sizeof(PLAT_SPI_SCAN_REQ) ||
        reqCopy.Flags != 0u) {
        return STATUS_INVALID_PARAMETER;
    }

    PVOID outBuf = NULL;
    status = WdfRequestRetrieveOutputBuffer(
        Request,
        sizeof(PLAT_SPI_SCAN_RESULT),
        &outBuf,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // Acquire parent D0 reference BEFORE BusLock to preserve lock ordering with D0Entry.
    NTSTATUS idleStatus = WdfDeviceStopIdle(ParentDevice, TRUE);
    if (!NT_SUCCESS(idleStatus)) {
        return STATUS_DEVICE_NOT_READY;
    }

    PLAT_SPI_SCAN_RESULT scanRes;
    RtlZeroMemory(&scanRes, sizeof(scanRes));
    scanRes.AbiVersion = PLAT_SPI_ABI_VERSION;
    scanRes.Size = (UINT32)sizeof(PLAT_SPI_SCAN_RESULT);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);

    if (!devCtx->HardwareReady || devCtx->MmioBase == NULL) {
        status = STATUS_DEVICE_NOT_READY;
        goto ReleaseAndResume;
    }
    if (devCtx->LockedTarget != NULL) {
        status = STATUS_DEVICE_BUSY;
        goto ReleaseAndResume;
    }

    ULONG maxCs = Hisi0173GetTotalCsCount(devCtx);
    uint32_t startCs = 0u;
    uint32_t endCs = 0u;
    if (!Hisi0173ValidateDiagScanReq(
            reqCopy.StartCs,
            reqCopy.EndCs,
            maxCs,
            reqCopy.SpiMode,
            reqCopy.CustomTxLen,
            reqCopy.Flags,
            &startCs,
            &endCs)) {
        status = STATUS_INVALID_PARAMETER;
        goto ReleaseAndResume;
    }

    ULONG probeSpeedHz = (reqCopy.SpeedHz != 0u)
        ? reqCopy.SpeedHz
        : HISI0173_DIAG_DEFAULT_SPEED_HZ;
    bool allowNativeFallback = (devCtx->GpioCsCount == 0u);

    for (uint32_t cs = startCs;
         cs <= endCs && scanRes.EntryCount < PLAT_SPI_MAX_SCAN_CS;
         cs++) {
        if (WdfRequestIsCanceled(Request)) {
            Hisi0173DisableHardware(devCtx);
            status = STATUS_CANCELLED;
            goto ReleaseAndResume;
        }
        PLAT_SPI_SCAN_ENTRY *entry = &scanRes.Entries[scanRes.EntryCount++];
        entry->ChipSelect = cs;
        entry->SpiMode = reqCopy.SpiMode;
        entry->Flags = PLAT_SPI_CS_FLAG_VALID;

        HISI0173_CS_RESOLUTION csRes = Hisi0173ResolveChipSelect(
            (uint16_t)cs,
            devCtx->GpioCsCount,
            devCtx->DeclaredNumCs,
            allowNativeFallback
        );
        if (!csRes.valid) {
            entry->ProbeStatus = (INT32)STATUS_NOT_FOUND;
            continue;
        }
        if (csRes.mode == HISI0173_CS_GPIO) {
            entry->Flags |= PLAT_SPI_CS_FLAG_GPIO_CS;
        }

        // Probe 1: JEDEC RDID (0x9F + 6 dummy bytes -> rx[1..6])
        static const UINT8 jedecTx[7] = { 0x9Fu, 0u, 0u, 0u, 0u, 0u, 0u };
        UINT8 jedecRx[7];
        RtlZeroMemory(jedecRx, sizeof(jedecRx));
        ULONG effectiveSpeed = probeSpeedHz;

        NTSTATUS probeStatus = Hisi0173DiagExecuteXferLocked(
            devCtx,
            &csRes,
            probeSpeedHz,
            reqCopy.SpiMode,
            8u,
            jedecTx,
            jedecRx,
            (UINT16)sizeof(jedecTx),
            &effectiveSpeed
        );
        entry->SpeedHz = effectiveSpeed;
        if (!NT_SUCCESS(probeStatus)) {
            entry->ProbeStatus = (INT32)probeStatus;
            continue;
        }
        RtlCopyMemory(entry->JedecId, &jedecRx[1], PLAT_SPI_JEDEC_LEN);

        // Probe 2: Status Register (0x05 + 3 dummy bytes -> rx[0..3])
        static const UINT8 statusTx[4] = { 0x05u, 0u, 0u, 0u };
        UINT8 statusRx[4];
        RtlZeroMemory(statusRx, sizeof(statusRx));

        probeStatus = Hisi0173DiagExecuteXferLocked(
            devCtx,
            &csRes,
            probeSpeedHz,
            reqCopy.SpiMode,
            8u,
            statusTx,
            statusRx,
            (UINT16)sizeof(statusTx),
            NULL
        );
        if (!NT_SUCCESS(probeStatus)) {
            entry->ProbeStatus = (INT32)probeStatus;
            continue;
        }
        RtlCopyMemory(entry->StatusRx, statusRx, sizeof(entry->StatusRx));

        // Probe 3: Optional custom probe TX
        if (reqCopy.CustomTxLen > 0u) {
            UINT8 customRx[PLAT_SPI_MAX_CUSTOM_PROBE];
            RtlZeroMemory(customRx, sizeof(customRx));

            probeStatus = Hisi0173DiagExecuteXferLocked(
                devCtx,
                &csRes,
                probeSpeedHz,
                reqCopy.SpiMode,
                8u,
                reqCopy.CustomTx,
                customRx,
                (UINT16)reqCopy.CustomTxLen,
                NULL
            );
            if (!NT_SUCCESS(probeStatus)) {
                entry->ProbeStatus = (INT32)probeStatus;
                continue;
            }
            RtlCopyMemory(entry->CustomRx, customRx, reqCopy.CustomTxLen);
            entry->CustomRxLen = reqCopy.CustomTxLen;
        }

        uint32_t probeFlags = Hisi0173ClassifySpiProbe(
            entry->JedecId,
            entry->StatusRx,
            (entry->CustomRxLen > 0u) ? entry->CustomRx : NULL,
            (size_t)entry->CustomRxLen
        );
        entry->Flags |= probeFlags;
        entry->ProbeStatus = (INT32)STATUS_SUCCESS;

        if ((probeFlags & (PLAT_SPI_CS_FLAG_MISO_ACTIVE | PLAT_SPI_CS_FLAG_JEDEC_VALID)) != 0u) {
            scanRes.ActiveCount++;
        }
    }

    Hisi0173DisableHardware(devCtx);
    status = STATUS_SUCCESS;

ReleaseAndResume:
    WdfWaitLockRelease(devCtx->BusLock);
    WdfDeviceResumeIdle(ParentDevice);

    if (NT_SUCCESS(status)) {
        RtlCopyMemory(outBuf, &scanRes, sizeof(scanRes));
        *BytesReturned = sizeof(scanRes);
    }
    return status;
}

static NTSTATUS Hisi0173HandleDiagXfer(
    _In_ WDFDEVICE ParentDevice,
    _In_ HISI0173_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _Out_ size_t *BytesReturned
) {
    *BytesReturned = 0u;

    if (!Hisi0173IsDiagRequestAdmin(Request)) {
        return STATUS_ACCESS_DENIED;
    }
    if (InputBufferLength < sizeof(PLAT_SPI_XFER) ||
        OutputBufferLength < sizeof(PLAT_SPI_XFER)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    PVOID inBuf = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(
        Request,
        sizeof(PLAT_SPI_XFER),
        &inBuf,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // METHOD_BUFFERED aliases input and output buffers; copy input BEFORE touching output.
    PLAT_SPI_XFER xferCopy;
    RtlCopyMemory(&xferCopy, inBuf, sizeof(xferCopy));

    if (xferCopy.AbiVersion != PLAT_SPI_ABI_VERSION ||
        xferCopy.Size != (UINT32)sizeof(PLAT_SPI_XFER) ||
        xferCopy.Flags != 0u) {
        return STATUS_INVALID_PARAMETER;
    }

    PVOID outBuf = NULL;
    status = WdfRequestRetrieveOutputBuffer(
        Request,
        sizeof(PLAT_SPI_XFER),
        &outBuf,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // Acquire parent D0 reference BEFORE BusLock to preserve lock ordering with D0Entry.
    NTSTATUS idleStatus = WdfDeviceStopIdle(ParentDevice, TRUE);
    if (!NT_SUCCESS(idleStatus)) {
        return STATUS_DEVICE_NOT_READY;
    }

    WdfWaitLockAcquire(devCtx->BusLock, NULL);

    if (!devCtx->HardwareReady || devCtx->MmioBase == NULL) {
        status = STATUS_DEVICE_NOT_READY;
        goto ReleaseAndResume;
    }
    if (devCtx->LockedTarget != NULL) {
        status = STATUS_DEVICE_BUSY;
        goto ReleaseAndResume;
    }

    ULONG maxCs = Hisi0173GetTotalCsCount(devCtx);
    if (!Hisi0173ValidateDiagXferReq(
            xferCopy.ChipSelect,
            maxCs,
            xferCopy.SpiMode,
            xferCopy.BitsPerWord,
            xferCopy.Length,
            xferCopy.Flags)) {
        status = STATUS_INVALID_PARAMETER;
        goto ReleaseAndResume;
    }

    bool allowNativeFallback = (devCtx->GpioCsCount == 0u);
    HISI0173_CS_RESOLUTION csRes = Hisi0173ResolveChipSelect(
        (uint16_t)xferCopy.ChipSelect,
        devCtx->GpioCsCount,
        devCtx->DeclaredNumCs,
        allowNativeFallback
    );
    if (!csRes.valid) {
        status = STATUS_NOT_FOUND;
        goto ReleaseAndResume;
    }

    ULONG reqSpeedHz = (xferCopy.SpeedHz != 0u)
        ? xferCopy.SpeedHz
        : HISI0173_DIAG_DEFAULT_SPEED_HZ;
    ULONG effectiveSpeed = reqSpeedHz;

    RtlZeroMemory(xferCopy.RxData, sizeof(xferCopy.RxData));
    NTSTATUS xferStatus = Hisi0173DiagExecuteXferLocked(
        devCtx,
        &csRes,
        reqSpeedHz,
        xferCopy.SpiMode,
        xferCopy.BitsPerWord,
        xferCopy.TxData,
        xferCopy.RxData,
        xferCopy.Length,
        &effectiveSpeed
    );
    xferCopy.SpeedHz = effectiveSpeed;
    xferCopy.TransferStatus = (INT32)xferStatus;

    Hisi0173DisableHardware(devCtx);
    status = STATUS_SUCCESS;

ReleaseAndResume:
    WdfWaitLockRelease(devCtx->BusLock);
    WdfDeviceResumeIdle(ParentDevice);

    if (NT_SUCCESS(status)) {
        RtlCopyMemory(outBuf, &xferCopy, sizeof(xferCopy));
        *BytesReturned = sizeof(xferCopy);
    }
    return status;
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
    HISI0173_DIAG_PDO_CONTEXT *pdoCtx = Hisi0173GetDiagPdoContext(rawPdo);
    WDFDEVICE parentDevice = pdoCtx->ParentDevice;
    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(parentDevice);

    if (!Hisi0173IsDiagRequestAdmin(Request)) {
        Hisi0173LogError("Diagnostic IOCTL 0x%08x rejected for non-admin caller\n", IoControlCode);
        WdfRequestComplete(Request, STATUS_ACCESS_DENIED);
        return;
    }

    size_t bytesReturned = 0u;
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;

    switch (IoControlCode) {
    case IOCTL_PLAT_SPI_GET_INFO:
        status = Hisi0173HandleDiagGetInfo(
            devCtx,
            Request,
            OutputBufferLength,
            &bytesReturned
        );
        break;

    case IOCTL_PLAT_SPI_SCAN:
        status = Hisi0173HandleDiagScan(
            parentDevice,
            devCtx,
            Request,
            OutputBufferLength,
            InputBufferLength,
            &bytesReturned
        );
        break;

    case IOCTL_PLAT_SPI_XFER:
        status = Hisi0173HandleDiagXfer(
            parentDevice,
            devCtx,
            Request,
            OutputBufferLength,
            InputBufferLength,
            &bytesReturned
        );
        break;

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, bytesReturned);
}

static NTSTATUS Hisi0173CreateDiagChildPdo(
    _In_ WDFDEVICE ParentDevice
) {
    PWDFDEVICE_INIT pdoInit = WdfPdoInitAllocate(ParentDevice);
    if (pdoInit == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    NTSTATUS status = WdfPdoInitAssignRawDevice(pdoInit, &GUID_DEVCLASS_SYSTEM);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    DECLARE_CONST_UNICODE_STRING(deviceId, L"HISI0173\\PlatSpiDiag");
    DECLARE_CONST_UNICODE_STRING(instanceId, L"0");
    DECLARE_CONST_UNICODE_STRING(deviceDesc, L"Hi1620 SPI Diagnostic Interface");
    DECLARE_CONST_UNICODE_STRING(deviceLoc, L"HISI0173");

    status = WdfPdoInitAssignDeviceID(pdoInit, &deviceId);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    status = WdfPdoInitAddHardwareID(pdoInit, &deviceId);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    status = WdfPdoInitAssignInstanceID(pdoInit, &instanceId);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    status = WdfPdoInitAddDeviceText(pdoInit, &deviceDesc, &deviceLoc, 0x0409u);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(pdoInit);
        return status;
    }
    WdfPdoInitSetDefaultLocale(pdoInit, 0x0409u);

    WdfDeviceInitSetDeviceType(pdoInit, FILE_DEVICE_PLAT_SPI);
    WdfDeviceInitSetCharacteristics(pdoInit, FILE_DEVICE_SECURE_OPEN, TRUE);

    status = WdfDeviceInitAssignSDDLString(pdoInit, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(pdoInit);
        return status;
    }

    WDF_FILEOBJECT_CONFIG fileConfig;
    WDF_FILEOBJECT_CONFIG_INIT(
        &fileConfig,
        EvtDiagFileCreate,
        WDF_NO_EVENT_CALLBACK,
        WDF_NO_EVENT_CALLBACK
    );
    fileConfig.FileObjectClass |= WdfFileObjectCanBeOptional;
    WDF_OBJECT_ATTRIBUTES fileAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&fileAttrs, HISI0173_DIAG_FILE_CONTEXT);
    WdfDeviceInitSetFileObjectConfig(pdoInit, &fileConfig, &fileAttrs);

    WDF_OBJECT_ATTRIBUTES pdoAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&pdoAttrs, HISI0173_DIAG_PDO_CONTEXT);

    WDFDEVICE rawPdo = NULL;
    status = WdfDeviceCreate(&pdoInit, &pdoAttrs, &rawPdo);
    if (!NT_SUCCESS(status)) {
        if (pdoInit != NULL) {
            WdfDeviceInitFree(pdoInit);
        }
        return status;
    }

    HISI0173_DIAG_PDO_CONTEXT *pdoCtx = Hisi0173GetDiagPdoContext(rawPdo);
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
        WdfObjectDelete(rawPdo);
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(
        rawPdo,
        &GUID_DEVINTERFACE_PLAT_SPI,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(rawPdo);
        return status;
    }

    status = WdfFdoAddStaticChild(ParentDevice, rawPdo);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(rawPdo);
        return status;
    }

    return STATUS_SUCCESS;
}

// ---------------------------------------------------------------------------
// PnP / Power Callbacks
// ---------------------------------------------------------------------------
static NTSTATUS EvtDevicePrepareHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated
) {
    UNREFERENCED_PARAMETER(ResourcesRaw);

    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Device);

    PCM_PARTIAL_RESOURCE_DESCRIPTOR memDesc = NULL;
    BOOLEAN foundInterrupt = FALSE;

    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG gpioIdCount = 0u;

    for (ULONG i = 0u; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc =
            WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc == NULL) {
            continue;
        }

        switch (desc->Type) {
        case CmResourceTypeMemory:
            if (memDesc == NULL) {
                memDesc = desc;
            }
            break;

        case CmResourceTypeInterrupt:
            foundInterrupt = TRUE;
            break;

        case CmResourceTypeConnection:
            if (desc->u.Connection.Class == CM_RESOURCE_CONNECTION_CLASS_GPIO &&
                desc->u.Connection.Type == CM_RESOURCE_CONNECTION_TYPE_GPIO_IO) {
                if (gpioIdCount < HISI0173_MAX_GPIO_CS) {
                    devCtx->GpioCsIds[gpioIdCount].LowPart = desc->u.Connection.IdLowPart;
                    devCtx->GpioCsIds[gpioIdCount].HighPart = desc->u.Connection.IdHighPart;
                    gpioIdCount++;
                } else {
                    Hisi0173LogError("Ignoring extra GPIO CS resource beyond %u\n", HISI0173_MAX_GPIO_CS);
                }
            }
            break;

        default:
            break;
        }
    }

    if (memDesc == NULL || memDesc->u.Memory.Length < HISI0173_MIN_MMIO_LENGTH) {
        Hisi0173LogError("Missing or undersized MMIO resource\n");
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    ULONG controllerUid = Hisi0173QueryAcpiUid(Device);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);

    devCtx->MmioBase = MmMapIoSpaceEx(
        memDesc->u.Memory.Start,
        memDesc->u.Memory.Length,
        PAGE_READWRITE | PAGE_NOCACHE
    );
    if (devCtx->MmioBase == NULL) {
        WdfWaitLockRelease(devCtx->BusLock);
        Hisi0173LogError("MmMapIoSpaceEx failed\n");
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    devCtx->MmioLength = memDesc->u.Memory.Length;
    devCtx->ControllerUid = controllerUid;
    devCtx->InputClockHz = HISI0173_DEFAULT_CLK_HZ;
    devCtx->HasInterrupt = (foundInterrupt && devCtx->Interrupt != NULL) ? TRUE : FALSE;

    Hisi0173ProbeController(devCtx);

    // Open all GPIO CS targets via Resource Hub in _CRS order.
    devCtx->GpioCsCount = 0u;
    for (ULONG i = 0u; i < gpioIdCount; i++) {
        WCHAR pathBuf[RESOURCE_HUB_PATH_CHARS];
        UNICODE_STRING csPath;
        RtlInitEmptyUnicodeString(&csPath, pathBuf, sizeof(pathBuf));

        NTSTATUS status = RESOURCE_HUB_CREATE_PATH_FROM_ID(
            &csPath,
            devCtx->GpioCsIds[i].LowPart,
            devCtx->GpioCsIds[i].HighPart
        );
        if (!NT_SUCCESS(status)) {
            Hisi0173LogError("RESOURCE_HUB_CREATE_PATH_FROM_ID failed: 0x%08x\n", status);
            Hisi0173CloseGpioCsTargets(devCtx);
            MmUnmapIoSpace(devCtx->MmioBase, devCtx->MmioLength);
            devCtx->MmioBase = NULL;
            devCtx->MmioLength = 0u;
            WdfWaitLockRelease(devCtx->BusLock);
            return status;
        }

        WDF_OBJECT_ATTRIBUTES targetAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&targetAttrs);
        targetAttrs.ParentObject = Device;

        WDFIOTARGET ioTarget = NULL;
        status = WdfIoTargetCreate(Device, &targetAttrs, &ioTarget);
        if (!NT_SUCCESS(status)) {
            Hisi0173CloseGpioCsTargets(devCtx);
            MmUnmapIoSpace(devCtx->MmioBase, devCtx->MmioLength);
            devCtx->MmioBase = NULL;
            devCtx->MmioLength = 0u;
            WdfWaitLockRelease(devCtx->BusLock);
            return status;
        }

        WDF_IO_TARGET_OPEN_PARAMS openParams;
        WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, &csPath, GENERIC_WRITE);
        status = WdfIoTargetOpen(ioTarget, &openParams);
        if (!NT_SUCCESS(status)) {
            Hisi0173LogError(
                "WdfIoTargetOpen failed for GPIO CS%u (0x%08x)\n",
                i,
                status
            );
            WdfObjectDelete(ioTarget);
            Hisi0173CloseGpioCsTargets(devCtx);
            MmUnmapIoSpace(devCtx->MmioBase, devCtx->MmioLength);
            devCtx->MmioBase = NULL;
            devCtx->MmioLength = 0u;
            WdfWaitLockRelease(devCtx->BusLock);
            return status;
        }

        devCtx->GpioCsTargets[devCtx->GpioCsCount++] = ioTarget;

        // Drive CS high (standard active-low idle) immediately on open.
        (VOID)Hisi0173WriteGpioPin(ioTarget, Hisi0173GpioCsOutputValue(false, false));
    }

    devCtx->DeclaredNumCs = (devCtx->GpioCsCount > 0u) ? devCtx->GpioCsCount : 1u;

    Hisi0173LogInfo(
        "PrepareHardware complete: uid=%u MMIO=%p len=0x%Ix gpioCs=%u irq=%s\n",
        devCtx->ControllerUid,
        devCtx->MmioBase,
        devCtx->MmioLength,
        devCtx->GpioCsCount,
        devCtx->HasInterrupt ? "connected" : "polling"
    );
    WdfWaitLockRelease(devCtx->BusLock);
    return STATUS_SUCCESS;
}

static NTSTATUS EvtDeviceReleaseHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesTranslated
) {
    UNREFERENCED_PARAMETER(ResourcesTranslated);

    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Device);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);
    devCtx->HardwareReady = FALSE;
    devCtx->HasInterrupt = FALSE;
    devCtx->LockedTarget = NULL;
    devCtx->ActiveCsTarget = NULL;
    devCtx->CsAsserted = FALSE;

    Hisi0173DisableHardware(devCtx);
    Hisi0173CloseGpioCsTargets(devCtx);

    if (devCtx->MmioBase != NULL) {
        MmUnmapIoSpace(devCtx->MmioBase, devCtx->MmioLength);
        devCtx->MmioBase = NULL;
        devCtx->MmioLength = 0u;
    }
    WdfWaitLockRelease(devCtx->BusLock);

    return STATUS_SUCCESS;
}

static NTSTATUS EvtDeviceD0Entry(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE PreviousState
) {
    UNREFERENCED_PARAMETER(PreviousState);

    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Device);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);
    Hisi0173DisableHardware(devCtx);
    devCtx->HardwareReady = TRUE;
    WdfWaitLockRelease(devCtx->BusLock);
    return STATUS_SUCCESS;
}

static NTSTATUS EvtDeviceD0Exit(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE TargetState
) {
    UNREFERENCED_PARAMETER(TargetState);

    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(Device);

    WdfWaitLockAcquire(devCtx->BusLock, NULL);
    devCtx->HardwareReady = FALSE;

    if (devCtx->CsAsserted && devCtx->ActiveCsTarget != NULL) {
        HISI0173_TARGET_CONTEXT *targetCtx =
            Hisi0173GetTargetContext(devCtx->ActiveCsTarget);
        (VOID)Hisi0173SetChipSelect(devCtx, devCtx->ActiveCsTarget, targetCtx, FALSE);
    }
    devCtx->LockedTarget = NULL;

    Hisi0173DisableHardware(devCtx);
    WdfWaitLockRelease(devCtx->BusLock);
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

    // SpbDeviceInitConfig MUST be called before WdfDeviceCreate;
    // SpbCx owns the FDO file object configuration and security settings.
    NTSTATUS status = SpbDeviceInitConfig(DeviceInit);
    if (!NT_SUCCESS(status)) {
        Hisi0173LogError("SpbDeviceInitConfig failed: 0x%08x\n", status);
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
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&devAttrs, HISI0173_DEVICE_CONTEXT);
    // Passive execution guarantees EvtSpbIo* and Lock/Unlock run at PASSIVE_LEVEL
    // so synchronous Resource Hub GPIO CS IOCTLs and waits are always legal.
    devAttrs.ExecutionLevel = WdfExecutionLevelPassive;
    devAttrs.SynchronizationScope = WdfSynchronizationScopeNone;

    WDFDEVICE device = NULL;
    status = WdfDeviceCreate(&DeviceInit, &devAttrs, &device);
    if (!NT_SUCCESS(status)) {
        Hisi0173LogError("WdfDeviceCreate failed: 0x%08x\n", status);
        return status;
    }

    HISI0173_DEVICE_CONTEXT *devCtx = Hisi0173GetDeviceContext(device);
    RtlZeroMemory(devCtx, sizeof(*devCtx));
    devCtx->Device = device;
    devCtx->ControllerUid = HISI0173_UID_UNKNOWN;
    devCtx->InputClockHz = HISI0173_DEFAULT_CLK_HZ;
    devCtx->FifoDepth = HISI0173_FALLBACK_FIFO_DEPTH;
    KeInitializeEvent(&devCtx->IrqEvent, SynchronizationEvent, FALSE);

    WDF_OBJECT_ATTRIBUTES lockAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
    lockAttrs.ParentObject = device;
    status = WdfWaitLockCreate(&lockAttrs, &devCtx->BusLock);
    if (!NT_SUCCESS(status)) {
        Hisi0173LogError("WdfWaitLockCreate failed: 0x%08x\n", status);
        return status;
    }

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
        Hisi0173LogError("SpbDeviceInitialize failed: 0x%08x\n", status);
        return status;
    }

    WDF_OBJECT_ATTRIBUTES targetAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&targetAttrs, HISI0173_TARGET_CONTEXT);
    SpbControllerSetTargetAttributes(device, &targetAttrs);

    SpbControllerSetIoOtherCallback(device, EvtSpbIoOther, EvtSpbIoInCallerContext);

    // Create interrupt object in EvtDriverDeviceAdd so WDF automatically binds
    // and rebinds GSI 491 cleanly across PnP resource rebalances.
    WDF_INTERRUPT_CONFIG irqConfig;
    WDF_INTERRUPT_CONFIG_INIT(&irqConfig, EvtInterruptIsr, EvtInterruptDpc);
    irqConfig.AutomaticSerialization = FALSE;
    irqConfig.PassiveHandling = FALSE;

    NTSTATUS irqStatus = WdfInterruptCreate(
        device,
        &irqConfig,
        WDF_NO_OBJECT_ATTRIBUTES,
        &devCtx->Interrupt
    );
    if (!NT_SUCCESS(irqStatus)) {
        Hisi0173LogError(
            "WdfInterruptCreate failed (0x%08x), falling back to polling\n",
            irqStatus
        );
        devCtx->Interrupt = NULL;
    }

    // Create static Raw Child PDO exposing GUID_DEVINTERFACE_PLAT_SPI without
    // interfering with SpbCx's FDO file object or security configuration.
    NTSTATUS pdoStatus = Hisi0173CreateDiagChildPdo(device);
    if (!NT_SUCCESS(pdoStatus)) {
        Hisi0173LogError(
            "Hisi0173CreateDiagChildPdo failed (0x%08x); SpbCx SPI remains active\n",
            pdoStatus
        );
    }

    return STATUS_SUCCESS;
}

EXTERN_C __declspec(code_seg("INIT")) NTSTATUS DriverEntry(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, EvtDriverDeviceAdd);
    config.DriverPoolTag = HISI0173_POOL_TAG;

    NTSTATUS status = WdfDriverCreate(
        DriverObject,
        RegistryPath,
        WDF_NO_OBJECT_ATTRIBUTES,
        &config,
        WDF_NO_HANDLE
    );
    if (!NT_SUCCESS(status)) {
        Hisi0173LogError("WdfDriverCreate failed: 0x%08x\n", status);
    }
    return status;
}
