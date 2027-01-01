// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi0343 — HiSilicon SFC v3xx SPI NOR Flash Controller Driver (KMDF 1.33)
//
// Hardware: ACPI\HISI0343 (MMIO #0 regs 0x206200000 4 KiB, MMIO #1 window 0x204000000 32 MiB, GSI 486)
// Phase 1:  STRICTLY READ-ONLY. Exposes GUID_DEVINTERFACE_PLAT_SFC (admin-only)
//           serving IOCTL_PLAT_SFC_GET_INFO and IOCTL_PLAT_SFC_READ.

#include <ntifs.h>
#include <wdf.h>
#include <initguid.h>

#include "plat_sfc_ioctl.h"
#include "hisi0343_logic.h"

C_ASSERT(sizeof(PLAT_SFC_INFO) == 184);
C_ASSERT(sizeof(PLAT_SFC_READ_REQ) == 16);
C_ASSERT(HISI0343_MAX_READ_CHUNK_BYTES == PLAT_SFC_MAX_READ_CHUNK);
C_ASSERT(HISI0343_SFDP_MAX_BFP_DWORDS == PLAT_SFC_SFDP_MAX_DWORDS);

#if DBG
#define Hisi0343LogError(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, "[hisi0343] ERR: " __VA_ARGS__)
#define Hisi0343LogInfo(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL, "[hisi0343] " __VA_ARGS__)
#else
#define Hisi0343LogError(...) ((void)0)
#define Hisi0343LogInfo(...)  ((void)0)
#endif

#define HISI0343_POLL_FAST_STALL_US     10u
#define HISI0343_POLL_FAST_ITERS        200u // 2 ms fast-poll (covers 256 B SPI NOR read)
#define HISI0343_POLL_SLOW_ITERS        100u // 100 ms passive sleep-poll fallback

typedef struct _HISI0343_DEVICE_CONTEXT {
    WDFWAITLOCK Lock;
    WDFINTERRUPT Interrupt;
    PVOID RegBase;
    SIZE_T RegLength;
    UINT32 MaxRegXferBytes;
    UINT8 HwAddrWidthBytes;
    UINT8 ReadDummyBytes;
    volatile LONG IrqCount;
    volatile LONG LastIntStat;
    PLAT_SFC_INFO Info;
} HISI0343_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI0343_DEVICE_CONTEXT, Hisi0343GetDeviceContext);

typedef struct _HISI0343_FILE_CONTEXT {
    BOOLEAN IsAuthorized;
} HISI0343_FILE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI0343_FILE_CONTEXT, Hisi0343GetFileContext);

EXTERN_C __declspec(code_seg("INIT")) DRIVER_INITIALIZE DriverEntry;
static EVT_WDF_DRIVER_DEVICE_ADD EvtDriverDeviceAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE EvtDevicePrepareHardware;
static EVT_WDF_DEVICE_RELEASE_HARDWARE EvtDeviceReleaseHardware;
static EVT_WDF_DEVICE_D0_ENTRY EvtDeviceD0Entry;
static EVT_WDF_DEVICE_D0_EXIT EvtDeviceD0Exit;
static EVT_WDF_DEVICE_FILE_CREATE EvtFileCreate;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL EvtIoDeviceControl;
static EVT_WDF_INTERRUPT_ISR EvtInterruptIsr;
static EVT_WDF_INTERRUPT_DPC EvtInterruptDpc;
static EVT_WDF_INTERRUPT_ENABLE EvtInterruptEnable;
static EVT_WDF_INTERRUPT_DISABLE EvtInterruptDisable;

static inline ULONG Hisi0343ReadReg(
    _In_ const HISI0343_DEVICE_CONTEXT *devCtx,
    _In_ ULONG offset
) {
    return READ_REGISTER_ULONG((PULONG)((uintptr_t)devCtx->RegBase + offset));
}

static inline VOID Hisi0343WriteReg(
    _In_ const HISI0343_DEVICE_CONTEXT *devCtx,
    _In_ ULONG offset,
    _In_ ULONG value
) {
    WRITE_REGISTER_ULONG((PULONG)((uintptr_t)devCtx->RegBase + offset), value);
}

static VOID Hisi0343CopyAsciiZ(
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

// Bounded poll waiting for CMD_CFG.START (bit 0) to clear. Never hangs.
static BOOLEAN Hisi0343WaitCmdIdle(
    _In_ const HISI0343_DEVICE_CONTEXT *devCtx
) {
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);

    for (ULONG iter = 0u; iter < HISI0343_POLL_FAST_ITERS; iter++) {
        if ((Hisi0343ReadReg(devCtx, HISI0343_REG_CMD_CFG) & HISI0343_CMD_CFG_START) == 0u) {
            return TRUE;
        }
        KeStallExecutionProcessor(HISI0343_POLL_FAST_STALL_US);
    }

    LARGE_INTEGER delay1ms;
    delay1ms.QuadPart = -10000LL; // 1 ms relative
    for (ULONG iter = 0u; iter < HISI0343_POLL_SLOW_ITERS; iter++) {
        KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
        if ((Hisi0343ReadReg(devCtx, HISI0343_REG_CMD_CFG) & HISI0343_CMD_CFG_START) == 0u) {
            return TRUE;
        }
    }

    return FALSE;
}

// Executes a single strictly read-only register-mode SPI NOR command (<= MaxRegXferBytes).
// Caller must hold devCtx->Lock at PASSIVE_LEVEL.
static NTSTATUS Hisi0343ExecReadCmdLocked(
    _In_ HISI0343_DEVICE_CONTEXT *devCtx,
    _In_ const Hisi0343CmdConfig *cfg,
    _In_ UINT32 address,
    _Out_writes_bytes_opt_(outBufLen) UINT8 *outBuf,
    _In_ UINT32 outBufLen
) {
    if (devCtx->RegBase == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    uint32_t cmdCfgReg = 0u;
    if (!Hisi0343BuildCmdCfg(cfg, &cmdCfgReg)) {
        Hisi0343LogError("Rejected disallowed or invalid SFC command opcode=0x%02x\n", cfg->opcode);
        return STATUS_ACCESS_DENIED;
    }

    if (cfg->dataEnable) {
        UINT32 maxXfer = (devCtx->MaxRegXferBytes != 0u)
            ? devCtx->MaxRegXferBytes
            : HISI0343_V3XX_MAX_REG_XFER_BYTES;
        if ((UINT32)cfg->dataLen > maxXfer) {
            return STATUS_INVALID_PARAMETER;
        }
        if (outBuf == NULL || outBufLen < (UINT32)cfg->dataLen) {
            return STATUS_BUFFER_TOO_SMALL;
        }
    }

    // Ensure controller is not busy from any prior operation
    if (!Hisi0343WaitCmdIdle(devCtx)) {
        Hisi0343LogError("Controller busy before opcode=0x%02x\n", cfg->opcode);
        return STATUS_DEVICE_BUSY;
    }

    // Keep all 9 interrupts disabled (INT_MASK=0) and clear stale status (INT_CLR=0x1FF)
    Hisi0343WriteReg(devCtx, HISI0343_REG_INT_MASK, HISI0343_INT_MASK_DISABLE);
    Hisi0343WriteReg(devCtx, HISI0343_REG_INT_CLR, HISI0343_INT_MASK_ALL);

    Hisi0343WriteReg(devCtx, HISI0343_REG_CMD_ADDR, cfg->addrEnable ? address : 0u);
    Hisi0343WriteReg(devCtx, HISI0343_REG_CMD_INS, (ULONG)cfg->opcode);
    KeMemoryBarrier();
    Hisi0343WriteReg(devCtx, HISI0343_REG_CMD_CFG, cmdCfgReg);
    KeMemoryBarrier();

    if (!Hisi0343WaitCmdIdle(devCtx)) {
        Hisi0343LogError("Timeout waiting for SFC command opcode=0x%02x addr=0x%08x\n",
            cfg->opcode, address);
        return STATUS_IO_TIMEOUT;
    }

    ULONG rawIntStat = Hisi0343ReadReg(devCtx, HISI0343_REG_RAW_INT_STAT);
    Hisi0343WriteReg(devCtx, HISI0343_REG_INT_CLR, HISI0343_INT_MASK_ALL);

    if (!Hisi0343IsCompletionOk(rawIntStat)) {
        Hisi0343LogError("SFC command opcode=0x%02x addr=0x%08x failed rawIntStat=0x%08lx\n",
            cfg->opcode, address, (unsigned long)rawIntStat);
        if ((rawIntStat & HISI0343_INT_BIT_IACCES) != 0u) {
            return STATUS_ACCESS_DENIED;
        }
        return STATUS_IO_DEVICE_ERROR;
    }

    if (cfg->dataEnable) {
        uint32_t dwords[HISI0343_DATABUF_DWORDS];
        RtlZeroMemory(dwords, sizeof(dwords));
        uint32_t dwordCount = ((uint32_t)cfg->dataLen + 3u) >> 2;
        for (uint32_t i = 0u; i < dwordCount; i++) {
            dwords[i] = Hisi0343ReadReg(devCtx, HISI0343_REG_CMD_DATABUF0 + (i * 4u));
        }
        if (!Hisi0343UnpackDataBuf(dwords, cfg->dataLen, outBuf)) {
            return STATUS_INTERNAL_ERROR;
        }
    }

    return STATUS_SUCCESS;
}

// Probes SFC controller registers, JEDEC RDID (0x9F), and JESD216 SFDP (0x5A).
// Caller must hold devCtx->Lock at PASSIVE_LEVEL.
static VOID Hisi0343ProbeFlashLocked(
    _In_ HISI0343_DEVICE_CONTEXT *devCtx
) {
    PLAT_SFC_INFO info;
    RtlZeroMemory(&info, sizeof(info));

    info.AbiVersion = PLAT_SFC_ABI_VERSION;
    info.Size = (UINT32)sizeof(PLAT_SFC_INFO);
    Hisi0343CopyAsciiZ(info.DriverName, sizeof(info.DriverName), "hisi0343");
    Hisi0343CopyAsciiZ(info.ChipName, sizeof(info.ChipName), "Hi1620 SFC v3xx");
    info.Flags = PLAT_SFC_FLAG_READ_ONLY;
    info.ActiveCs = 0u;
    info.NumCs = 1u;
    info.PageSizeBytes = HISI0343_DEFAULT_PAGE_SIZE;
    info.SectorSizeBytes = HISI0343_DEFAULT_SECTOR_SIZE;

    if (devCtx->RegBase == NULL) {
        devCtx->Info = info;
        return;
    }

    // Keep all 9 interrupts disabled (INT_MASK=0) and clear any pending interrupts
    Hisi0343WriteReg(devCtx, HISI0343_REG_INT_MASK, HISI0343_INT_MASK_DISABLE);
    Hisi0343WriteReg(devCtx, HISI0343_REG_INT_CLR, HISI0343_INT_MASK_ALL);

    info.ControllerVersion = Hisi0343ReadReg(devCtx, HISI0343_REG_VERSION);
    ULONG glbCfg = Hisi0343ReadReg(devCtx, HISI0343_REG_GLB_CFG);
    info.HostCaps = glbCfg;

    devCtx->MaxRegXferBytes = Hisi0343MaxXferBytesForVersion(info.ControllerVersion);
    devCtx->HwAddrWidthBytes = Hisi0343GetAddrWidthFromGlbCfg(glbCfg);

    // 1. Probe JEDEC ID (0x9F, 6 bytes)
    UINT8 jedecBuf[PLAT_SFC_JEDEC_MAX_LEN];
    RtlZeroMemory(jedecBuf, sizeof(jedecBuf));
    Hisi0343CmdConfig rdidCfg;
    RtlZeroMemory(&rdidCfg, sizeof(rdidCfg));
    rdidCfg.opcode = HISI0343_OP_RDID;
    rdidCfg.chipSelect = 0u;
    rdidCfg.addrEnable = false;
    rdidCfg.dataEnable = true;
    rdidCfg.dataLen = PLAT_SFC_JEDEC_MAX_LEN;
    rdidCfg.dummyCnt = 0u;
    rdidCfg.memIfType = 0u;

    uint32_t jedecSize = 0u;
    const char *vendorName = "Unknown";
    NTSTATUS status = Hisi0343ExecReadCmdLocked(
        devCtx, &rdidCfg, 0u, jedecBuf, sizeof(jedecBuf)
    );
    if (NT_SUCCESS(status)) {
        RtlCopyMemory(info.JedecId, jedecBuf, sizeof(jedecBuf));
        info.JedecLen = PLAT_SFC_JEDEC_MAX_LEN;
        if (Hisi0343ParseJedecDensity(jedecBuf, sizeof(jedecBuf), &jedecSize, &vendorName)) {
            info.Flags |= PLAT_SFC_FLAG_JEDEC_VALID;
            info.FlashSizeBytes = jedecSize;
        }
    }

    // 2. Probe SFDP Header (0x5A, addr 0, 8 dummy cycles = 1 dummy byte in 1-1-1 SPI).
    // If controller is fixed in 4-byte address mode (GLB_CFG[2]=1), 4 address bytes
    // with offset<<8 and 0 dummy bytes produces the exact 3-byte addr + 8 dummy clocks
    // required by JESD216; fallback tries 1 dummy byte.
    UINT8 sfdpHdrBuf[HISI0343_SFDP_HDR_MIN_BYTES];
    Hisi0343SfdpHeader sfdpHdr;
    RtlZeroMemory(&sfdpHdr, sizeof(sfdpHdr));
    BOOLEAN sfdpFound = FALSE;
    BOOLEAN sfdpShift4bAddr = FALSE;
    uint8_t workingSfdpDummy = 1u;

    const size_t sfdpAttempts = (devCtx->HwAddrWidthBytes == 4u) ? 2u : 1u;
    for (size_t attempt = 0u; attempt < sfdpAttempts; attempt++) {
        BOOLEAN useShift = (devCtx->HwAddrWidthBytes == 4u && attempt == 0u) ? TRUE : FALSE;
        uint8_t tryDummy = useShift ? 0u : 1u;

        RtlZeroMemory(sfdpHdrBuf, sizeof(sfdpHdrBuf));
        Hisi0343CmdConfig sfdpCfg;
        RtlZeroMemory(&sfdpCfg, sizeof(sfdpCfg));
        sfdpCfg.opcode = HISI0343_OP_RDSFDP;
        sfdpCfg.chipSelect = 0u;
        sfdpCfg.addrEnable = true;
        sfdpCfg.dataEnable = true;
        sfdpCfg.dataLen = HISI0343_SFDP_HDR_MIN_BYTES;
        sfdpCfg.dummyCnt = tryDummy;
        sfdpCfg.memIfType = 0u;

        status = Hisi0343ExecReadCmdLocked(
            devCtx, &sfdpCfg, 0u, sfdpHdrBuf, sizeof(sfdpHdrBuf)
        );
        if (NT_SUCCESS(status) &&
            Hisi0343ParseSfdpHeader(sfdpHdrBuf, sizeof(sfdpHdrBuf), &sfdpHdr)) {
            sfdpFound = TRUE;
            sfdpShift4bAddr = useShift;
            workingSfdpDummy = tryDummy;
            break;
        }
    }

    if (sfdpFound) {
        uint32_t bfpDwords = sfdpHdr.bfpDwordCount;
        if (bfpDwords > PLAT_SFC_SFDP_MAX_DWORDS) {
            bfpDwords = PLAT_SFC_SFDP_MAX_DWORDS;
        }
        uint32_t bfpBytes = bfpDwords * 4u;
        if (bfpBytes > devCtx->MaxRegXferBytes) {
            bfpBytes = devCtx->MaxRegXferBytes & ~3u;
            bfpDwords = bfpBytes / 4u;
        }

        UINT8 bfpRaw[PLAT_SFC_SFDP_MAX_DWORDS * 4u];
        RtlZeroMemory(bfpRaw, sizeof(bfpRaw));

        Hisi0343CmdConfig bfpCfg;
        RtlZeroMemory(&bfpCfg, sizeof(bfpCfg));
        bfpCfg.opcode = HISI0343_OP_RDSFDP;
        bfpCfg.chipSelect = 0u;
        bfpCfg.addrEnable = true;
        bfpCfg.dataEnable = true;
        bfpCfg.dataLen = (uint16_t)bfpBytes;
        bfpCfg.dummyCnt = workingSfdpDummy;
        bfpCfg.memIfType = 0u;

        UINT32 bfpAddr = sfdpShift4bAddr
            ? (sfdpHdr.bfpTableOffset << 8)
            : sfdpHdr.bfpTableOffset;

        status = Hisi0343ExecReadCmdLocked(
            devCtx, &bfpCfg, bfpAddr, bfpRaw, bfpBytes
        );
        if (NT_SUCCESS(status)) {
            for (uint32_t i = 0u; i < bfpDwords; i++) {
                info.SfdpBfp[i] = Hisi0343ReadLe32(&bfpRaw[i * 4u]);
            }
            Hisi0343SfdpBfpInfo bfpInfo;
            RtlZeroMemory(&bfpInfo, sizeof(bfpInfo));
            if (Hisi0343ParseSfdpBfp(info.SfdpBfp, bfpDwords, &bfpInfo)) {
                info.Flags |= PLAT_SFC_FLAG_SFDP_VALID;
                info.SfdpBfpDwords = bfpDwords;
                info.FlashSizeBytes = bfpInfo.flashSizeBytes;
                info.PageSizeBytes = bfpInfo.pageSizeBytes;
                info.SectorSizeBytes = bfpInfo.sectorSizeBytes;
            }
        }
    }

    uint8_t readOpcode = HISI0343_OP_READ;
    uint8_t readDummyBytes = 0u;
    uint8_t addrWidth = devCtx->HwAddrWidthBytes;
    Hisi0343SelectReadParamsForHwWidth(
        devCtx->HwAddrWidthBytes,
        &readOpcode,
        &readDummyBytes,
        &addrWidth
    );

    devCtx->ReadDummyBytes = readDummyBytes;
    info.ReadOpcode = readOpcode;
    info.ReadDummyCycles = Hisi0343DummyBytesToCycles(devCtx->ReadDummyBytes);
    info.AddrWidthBytes = addrWidth;
    if (addrWidth == 4u) {
        info.Flags |= PLAT_SFC_FLAG_ADDR_4BYTE;
    }

    devCtx->Info = info;

    Hisi0343LogInfo(
        "Probed SFC ver=0x%08x glbCfg=0x%08lx maxXfer=%u vendor=%s JEDEC=%02x %02x %02x size=%u B flags=0x%x readOp=0x%02x addrW=%u\n",
        info.ControllerVersion,
        (unsigned long)glbCfg,
        devCtx->MaxRegXferBytes,
        vendorName,
        info.JedecId[0],
        info.JedecId[1],
        info.JedecId[2],
        info.FlashSizeBytes,
        info.Flags,
        info.ReadOpcode,
        info.AddrWidthBytes
    );
}

static BOOLEAN Hisi0343IsRequestAuthorized(
    _In_ WDFREQUEST request,
    _In_opt_ const HISI0343_FILE_CONTEXT *fileCtx
) {
    if (WdfRequestGetRequestorMode(request) == KernelMode) {
        return TRUE;
    }
    if (fileCtx != NULL && fileCtx->IsAuthorized) {
        return TRUE;
    }
    return FALSE;
}

_Use_decl_annotations_
static BOOLEAN EvtInterruptIsr(
    WDFINTERRUPT interrupt,
    ULONG messageId
) {
    UNREFERENCED_PARAMETER(messageId);

    WDFDEVICE device = WdfInterruptGetDevice(interrupt);
    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(device);

    if (devCtx->RegBase == NULL) {
        return FALSE;
    }

    ULONG intStat = Hisi0343ReadReg(devCtx, HISI0343_REG_INT_STAT);
    // CVE-2024-26776 guard: never claim or touch state when INT_STAT == 0
    if (!Hisi0343IsIrqPending(intStat)) {
        return FALSE;
    }

    Hisi0343WriteReg(devCtx, HISI0343_REG_INT_MASK, HISI0343_INT_MASK_DISABLE);
    Hisi0343WriteReg(devCtx, HISI0343_REG_INT_CLR, HISI0343_INT_MASK_ALL);
    InterlockedExchange(&devCtx->LastIntStat, (LONG)intStat);
    InterlockedIncrement(&devCtx->IrqCount);
    WdfInterruptQueueDpcForIsr(interrupt);
    return TRUE;
}

_Use_decl_annotations_
static VOID EvtInterruptDpc(
    WDFINTERRUPT interrupt,
    WDFOBJECT associatedObject
) {
    UNREFERENCED_PARAMETER(interrupt);
    UNREFERENCED_PARAMETER(associatedObject);
}

_Use_decl_annotations_
static NTSTATUS EvtInterruptEnable(
    WDFINTERRUPT interrupt,
    WDFDEVICE associatedDevice
) {
    UNREFERENCED_PARAMETER(interrupt);

    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(associatedDevice);
    if (devCtx->RegBase != NULL) {
        // Phase 1 operates in polling mode: keep all 9 interrupts disabled (INT_MASK=0)
        // and clear any pending bits (INT_CLR=0x1FF).
        Hisi0343WriteReg(devCtx, HISI0343_REG_INT_MASK, HISI0343_INT_MASK_DISABLE);
        Hisi0343WriteReg(devCtx, HISI0343_REG_INT_CLR, HISI0343_INT_MASK_ALL);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS EvtInterruptDisable(
    WDFINTERRUPT interrupt,
    WDFDEVICE associatedDevice
) {
    UNREFERENCED_PARAMETER(interrupt);

    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(associatedDevice);
    if (devCtx->RegBase != NULL) {
        Hisi0343WriteReg(devCtx, HISI0343_REG_INT_MASK, HISI0343_INT_MASK_DISABLE);
        Hisi0343WriteReg(devCtx, HISI0343_REG_INT_CLR, HISI0343_INT_MASK_ALL);
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static VOID EvtFileCreate(
    WDFDEVICE device,
    WDFREQUEST request,
    WDFFILEOBJECT fileObject
) {
    UNREFERENCED_PARAMETER(device);

    HISI0343_FILE_CONTEXT *fileCtx = Hisi0343GetFileContext(fileObject);
    fileCtx->IsAuthorized = FALSE;

    if (WdfRequestGetRequestorMode(request) == KernelMode) {
        fileCtx->IsAuthorized = TRUE;
    } else {
        WDF_REQUEST_PARAMETERS params;
        WDF_REQUEST_PARAMETERS_INIT(&params);
        WdfRequestGetParameters(request, &params);

        PIO_SECURITY_CONTEXT secCtx = params.Parameters.Create.SecurityContext;
        if (secCtx != NULL && secCtx->AccessState != NULL) {
            PSECURITY_SUBJECT_CONTEXT subjCtx = &secCtx->AccessState->SubjectSecurityContext;
            SeLockSubjectContext(subjCtx);
            PACCESS_TOKEN token = SeQuerySubjectContextToken(subjCtx);
            if (token != NULL && SeTokenIsAdmin(token)) {
                fileCtx->IsAuthorized = TRUE;
            }
            SeUnlockSubjectContext(subjCtx);
        }
    }

    if (!fileCtx->IsAuthorized) {
        Hisi0343LogError("Unauthorized non-admin open rejected\n");
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }

    WdfRequestComplete(request, STATUS_SUCCESS);
}

_Use_decl_annotations_
static VOID EvtIoDeviceControl(
    WDFQUEUE queue,
    WDFREQUEST request,
    size_t outputBufferLength,
    size_t inputBufferLength,
    ULONG ioControlCode
) {
    WDFDEVICE device = WdfIoQueueGetDevice(queue);
    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(device);
    WDFFILEOBJECT fileObject = WdfRequestGetFileObject(request);
    HISI0343_FILE_CONTEXT *fileCtx = (fileObject != NULL)
        ? Hisi0343GetFileContext(fileObject)
        : NULL;

    if (!Hisi0343IsRequestAuthorized(request, fileCtx)) {
        WdfRequestComplete(request, STATUS_ACCESS_DENIED);
        return;
    }

    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t bytesReturned = 0u;

    WdfWaitLockAcquire(devCtx->Lock, NULL);

    if (devCtx->RegBase == NULL) {
        WdfWaitLockRelease(devCtx->Lock);
        WdfRequestComplete(request, STATUS_DEVICE_NOT_READY);
        return;
    }

    switch (ioControlCode) {
    case IOCTL_PLAT_SFC_GET_INFO: {
        if (outputBufferLength < sizeof(PLAT_SFC_INFO)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        PLAT_SFC_INFO *outInfo = NULL;
        status = WdfRequestRetrieveOutputBuffer(
            request,
            sizeof(PLAT_SFC_INFO),
            (PVOID *)&outInfo,
            NULL
        );
        if (NT_SUCCESS(status)) {
            *outInfo = devCtx->Info;
            bytesReturned = sizeof(PLAT_SFC_INFO);
        }
        break;
    }

    case IOCTL_PLAT_SFC_READ: {
        if (inputBufferLength < sizeof(PLAT_SFC_READ_REQ)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        PLAT_SFC_READ_REQ *req = NULL;
        status = WdfRequestRetrieveInputBuffer(
            request,
            sizeof(PLAT_SFC_READ_REQ),
            (PVOID *)&req,
            NULL
        );
        if (!NT_SUCCESS(status)) {
            break;
        }

        // METHOD_BUFFERED aliases input and output buffers; snapshot the
        // request struct before retrieving or writing to outBuf.
        PLAT_SFC_READ_REQ reqCopy = *req;

        if (reqCopy.Flags != 0u || reqCopy.ChipSelect >= devCtx->Info.NumCs) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        if (devCtx->Info.FlashSizeBytes == 0u) {
            status = STATUS_DEVICE_NOT_READY;
            break;
        }

        UINT32 addressableSize = devCtx->Info.FlashSizeBytes;
        if (devCtx->HwAddrWidthBytes == 3u && addressableSize > HISI0343_3B_MAX_FLASH_BYTES) {
            addressableSize = HISI0343_3B_MAX_FLASH_BYTES;
        }

        if (!Hisi0343ValidateReadRange(reqCopy.Offset, reqCopy.Length, addressableSize)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        if (outputBufferLength < reqCopy.Length) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }

        UINT8 *outBuf = NULL;
        status = WdfRequestRetrieveOutputBuffer(
            request,
            reqCopy.Length,
            (PVOID *)&outBuf,
            NULL
        );
        if (!NT_SUCCESS(status)) {
            break;
        }

        UINT32 curOffset = reqCopy.Offset;
        UINT32 remaining = reqCopy.Length;
        UINT32 done = 0u;

        while (remaining > 0u) {
            UINT32 chunkLen = Hisi0343NextChunkLenWithCap(remaining, devCtx->MaxRegXferBytes);
            Hisi0343CmdConfig readCfg;
            RtlZeroMemory(&readCfg, sizeof(readCfg));
            readCfg.opcode = devCtx->Info.ReadOpcode;
            readCfg.chipSelect = (uint8_t)reqCopy.ChipSelect;
            readCfg.addrEnable = true;
            readCfg.dataEnable = true;
            readCfg.dataLen = (uint16_t)chunkLen;
            readCfg.dummyCnt = devCtx->ReadDummyBytes;
            readCfg.memIfType = 0u;

            status = Hisi0343ExecReadCmdLocked(
                devCtx,
                &readCfg,
                curOffset,
                outBuf + done,
                chunkLen
            );
            if (!NT_SUCCESS(status)) {
                break;
            }

            curOffset += chunkLen;
            done += chunkLen;
            remaining -= chunkLen;
        }

        if (NT_SUCCESS(status)) {
            bytesReturned = done;
        }
        break;
    }

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfWaitLockRelease(devCtx->Lock);
    WdfRequestCompleteWithInformation(request, status, bytesReturned);
}

_Use_decl_annotations_
static NTSTATUS EvtDevicePrepareHardware(
    WDFDEVICE device,
    WDFCMRESLIST resourcesRaw,
    WDFCMRESLIST resourcesTranslated
) {
    UNREFERENCED_PARAMETER(resourcesRaw);

    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(device);

    BOOLEAN foundReg = FALSE;
    PHYSICAL_ADDRESS regPhys;
    regPhys.QuadPart = 0;
    SIZE_T regLen = 0u;

    ULONG count = (resourcesTranslated != NULL)
        ? WdfCmResourceListGetCount(resourcesTranslated)
        : 0u;

    for (ULONG i = 0u; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc =
            WdfCmResourceListGetDescriptor(resourcesTranslated, i);
        if (desc == NULL) {
            continue;
        }
        if (desc->Type == CmResourceTypeMemory) {
            regPhys = desc->u.Memory.Start;
            regLen = desc->u.Memory.Length;
            foundReg = TRUE;
            break;
        }
    }

    if (!foundReg || regLen < HISI0343_MIN_MMIO_LEN) {
        Hisi0343LogError(
            "Missing or undersized MMIO #0 register resource (found=%u len=0x%Ix, need >= 0x%x)\n",
            foundReg ? 1u : 0u,
            regLen,
            HISI0343_MIN_MMIO_LEN
        );
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    PVOID mappedReg = MmMapIoSpaceEx(
        regPhys,
        regLen,
        PAGE_READWRITE | PAGE_NOCACHE
    );
    if (mappedReg == NULL) {
        Hisi0343LogError(
            "MmMapIoSpaceEx failed for MMIO #0 PA=0x%llx len=0x%Ix\n",
            (unsigned long long)regPhys.QuadPart,
            regLen
        );
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    // IMMEDIATELY disable all 9 interrupts (INT_MASK=0) and clear any stale firmware
    // pending interrupt (INT_CLR=0x1FF) BEFORE WdfInterrupt connects.
    WRITE_REGISTER_ULONG(
        (PULONG)((uintptr_t)mappedReg + HISI0343_REG_INT_MASK),
        HISI0343_INT_MASK_DISABLE
    );
    WRITE_REGISTER_ULONG(
        (PULONG)((uintptr_t)mappedReg + HISI0343_REG_INT_CLR),
        HISI0343_INT_MASK_ALL
    );
    KeMemoryBarrier();

    WdfWaitLockAcquire(devCtx->Lock, NULL);
    devCtx->RegBase = mappedReg;
    devCtx->RegLength = regLen;
    devCtx->MaxRegXferBytes = HISI0343_V3XX_MAX_REG_XFER_BYTES;
    devCtx->HwAddrWidthBytes = 3u;
    devCtx->ReadDummyBytes = 0u;
    WdfWaitLockRelease(devCtx->Lock);

    Hisi0343LogInfo(
        "Prepared hardware: MMIO0 PA=0x%llx len=0x%Ix (register mode, IRQs masked & cleared)\n",
        (unsigned long long)regPhys.QuadPart,
        regLen
    );

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS EvtDeviceReleaseHardware(
    WDFDEVICE device,
    WDFCMRESLIST resourcesTranslated
) {
    UNREFERENCED_PARAMETER(resourcesTranslated);

    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(device);

    WdfWaitLockAcquire(devCtx->Lock, NULL);

    if (devCtx->RegBase != NULL) {
        Hisi0343WriteReg(devCtx, HISI0343_REG_INT_MASK, HISI0343_INT_MASK_DISABLE);
        Hisi0343WriteReg(devCtx, HISI0343_REG_INT_CLR, HISI0343_INT_MASK_ALL);
        MmUnmapIoSpace(devCtx->RegBase, devCtx->RegLength);
        devCtx->RegBase = NULL;
        devCtx->RegLength = 0u;
    }

    WdfWaitLockRelease(devCtx->Lock);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS EvtDeviceD0Entry(
    WDFDEVICE device,
    WDF_POWER_DEVICE_STATE previousState
) {
    UNREFERENCED_PARAMETER(previousState);

    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(device);

    WdfWaitLockAcquire(devCtx->Lock, NULL);
    Hisi0343ProbeFlashLocked(devCtx);
    WdfWaitLockRelease(devCtx->Lock);

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS EvtDeviceD0Exit(
    WDFDEVICE device,
    WDF_POWER_DEVICE_STATE targetState
) {
    UNREFERENCED_PARAMETER(targetState);

    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(device);

    WdfWaitLockAcquire(devCtx->Lock, NULL);
    if (devCtx->RegBase != NULL) {
        Hisi0343WriteReg(devCtx, HISI0343_REG_INT_MASK, HISI0343_INT_MASK_DISABLE);
        Hisi0343WriteReg(devCtx, HISI0343_REG_INT_CLR, HISI0343_INT_MASK_ALL);
    }
    WdfWaitLockRelease(devCtx->Lock);

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS EvtDriverDeviceAdd(
    WDFDRIVER driver,
    PWDFDEVICE_INIT deviceInit
) {
    UNREFERENCED_PARAMETER(driver);

    // Enforce device-level security on relative/namespace opens. SDDL is
    // specified in hisi0343.inx [Hisi0343_HW.AddReg], backed by EvtFileCreate
    // SeTokenIsAdmin() verification.
    WdfDeviceInitSetCharacteristics(deviceInit, FILE_DEVICE_SECURE_OPEN, TRUE);

    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = EvtDevicePrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = EvtDeviceReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry = EvtDeviceD0Entry;
    pnpCallbacks.EvtDeviceD0Exit = EvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(deviceInit, &pnpCallbacks);

    WDF_FILEOBJECT_CONFIG fileConfig;
    WDF_FILEOBJECT_CONFIG_INIT(
        &fileConfig,
        EvtFileCreate,
        WDF_NO_EVENT_CALLBACK,
        WDF_NO_EVENT_CALLBACK
    );
    WDF_OBJECT_ATTRIBUTES fileAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&fileAttrs, HISI0343_FILE_CONTEXT);
    WdfDeviceInitSetFileObjectConfig(deviceInit, &fileConfig, &fileAttrs);

    WDF_OBJECT_ATTRIBUTES deviceAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&deviceAttrs, HISI0343_DEVICE_CONTEXT);

    WDFDEVICE device = NULL;
    NTSTATUS status = WdfDeviceCreate(&deviceInit, &deviceAttrs, &device);
    if (!NT_SUCCESS(status)) {
        Hisi0343LogError("WdfDeviceCreate failed: 0x%08lx\n", status);
        return status;
    }

    HISI0343_DEVICE_CONTEXT *devCtx = Hisi0343GetDeviceContext(device);

    WDF_OBJECT_ATTRIBUTES lockAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
    lockAttrs.ParentObject = device;
    status = WdfWaitLockCreate(&lockAttrs, &devCtx->Lock);
    if (!NT_SUCCESS(status)) {
        Hisi0343LogError("WdfWaitLockCreate failed: 0x%08lx\n", status);
        return status;
    }

    WDF_INTERRUPT_CONFIG irqConfig;
    WDF_INTERRUPT_CONFIG_INIT(&irqConfig, EvtInterruptIsr, EvtInterruptDpc);
    irqConfig.EvtInterruptEnable = EvtInterruptEnable;
    irqConfig.EvtInterruptDisable = EvtInterruptDisable;
    status = WdfInterruptCreate(
        device,
        &irqConfig,
        WDF_NO_OBJECT_ATTRIBUTES,
        &devCtx->Interrupt
    );
    if (!NT_SUCCESS(status)) {
        Hisi0343LogError("WdfInterruptCreate failed: 0x%08lx\n", status);
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(
        device,
        &GUID_DEVINTERFACE_PLAT_SFC,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        Hisi0343LogError("WdfDeviceCreateDeviceInterface failed: 0x%08lx\n", status);
        return status;
    }

    WDF_IO_QUEUE_CONFIG queueConfig;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchSequential);
    queueConfig.PowerManaged = WdfTrue;
    queueConfig.EvtIoDeviceControl = EvtIoDeviceControl;

    WDF_OBJECT_ATTRIBUTES queueAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&queueAttrs);
    queueAttrs.ExecutionLevel = WdfExecutionLevelPassive;

    status = WdfIoQueueCreate(device, &queueConfig, &queueAttrs, NULL);
    if (!NT_SUCCESS(status)) {
        Hisi0343LogError("WdfIoQueueCreate failed: 0x%08lx\n", status);
        return status;
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
__declspec(code_seg("INIT"))
NTSTATUS DriverEntry(
    PDRIVER_OBJECT driverObject,
    PUNICODE_STRING registryPath
) {
    WDF_DRIVER_CONFIG config;
    WDF_DRIVER_CONFIG_INIT(&config, EvtDriverDeviceAdd);
    config.DriverPoolTag = '343H';

    NTSTATUS status = WdfDriverCreate(
        driverObject,
        registryPath,
        WDF_NO_OBJECT_ATTRIBUTES,
        &config,
        WDF_NO_HANDLE
    );
    if (!NT_SUCCESS(status)) {
        Hisi0343LogError("WdfDriverCreate failed: 0x%08lx\n", status);
    }
    return status;
}
