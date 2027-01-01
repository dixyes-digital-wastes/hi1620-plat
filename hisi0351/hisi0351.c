// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi0351 — Hi1620 IMU Mailbox / Huawei Vendor SCMI + Windows Thermal Zone Driver (KMDF 1.33)
//
// Binds ACPI\HISI0351 using ONLY the ACPI _CRS MMIO BAR (0x202010000, 64 KiB)
// and on-chip mailbox SRAM at BAR + 0x200 (8 x 64 B channels; ch0 = +0x200).
// Doorbell set is at +0x08 (write 1); IMU signals completion on +0x20 bit 0
// (cleared by writing 1 to +0x2C). Pre-poisons [+0x14]=0 and [+0x1C]=0xFFFFFFFF
// (zeroing [+0x20..+0x3C]), polls +0x20 with bounded <= 50 ms timeout, and ALWAYS
// clears BOTH +0x2C=1 and [+0x18]=0 on exit so native Windows CPPC doorbells fall
// through cleanly to CppcTask-monitor.

#include <ntifs.h>
#include <wdf.h>
#include <initguid.h>
#include <poclass.h>

#include "plat_scmi_ioctl.h"
#include "hisi0351_proto.h"

C_ASSERT(HISI0351_MBOX_CHANNEL_SIZE == 64u);
C_ASSERT((HISI0351_MBOX_CHANNEL_SIZE % sizeof(ULONG)) == 0u);
C_ASSERT(HISI0351_MBOX_MAX_TX_DATA <= PLAT_SCMI_MAX_RAW_PAYLOAD);
C_ASSERT(HISI0351_MBOX_MAX_RX_DATA <= PLAT_SCMI_MAX_RAW_PAYLOAD);
C_ASSERT(PLAT_SCMI_NAME_MAX == HISI0351_NAME_MAX_LEN);

static const CHAR gHisi0351DriverName[] = "hisi0351";
static const CHAR gHisi0351ChipName[] = "Hi1620 IMU SCMI";
static const CHAR gHisi0351VendorId[] = "Huawei";
static const CHAR gHisi0351SubVendorId[] = "Hi1620-IMU";

C_ASSERT(sizeof(gHisi0351DriverName) <= PLAT_SCMI_ID_STR_MAX);
C_ASSERT(sizeof(gHisi0351ChipName) <= PLAT_SCMI_ID_STR_MAX);
C_ASSERT(sizeof(gHisi0351VendorId) <= PLAT_SCMI_NAME_MAX);
C_ASSERT(sizeof(gHisi0351SubVendorId) <= PLAT_SCMI_NAME_MAX);

#if DBG
#define Hisi0351LogError(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, "[hisi0351] ERR: " __VA_ARGS__)
#define Hisi0351LogInfo(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL, "[hisi0351] " __VA_ARGS__)
#else
#define Hisi0351LogError(...) ((void)0)
#define Hisi0351LogInfo(...)  ((void)0)
#endif

#define HISI0351_POOL_TAG                '153H'
#define HISI0351_MBOX_WORDS              (HISI0351_MBOX_CHANNEL_SIZE / sizeof(ULONG))
#define HISI0351_DB_IDLE_WAIT_US         50u
#define HISI0351_DB_IDLE_WAIT_ITERS      40u  // up to 2 ms wait for prior CPPC doorbell
#define HISI0351_POLL_FAST_STALL_US      50u
#define HISI0351_POLL_FAST_ITERS         20u  // 1 ms fast stall poll
#define HISI0351_POLL_SLOW_ITERS         49u  // 49 ms passive sleep poll (50 ms total)
#define HISI0351_THERMAL_WAIT_SLICE_MS   100u
#define HISI0351_THERMAL_WAIT_CAP_MS     1000u

typedef enum _HISI0351_SENSOR_KIND {
    HISI0351_SENSOR_KIND_CPU_TEMP = 0,
    HISI0351_SENSOR_KIND_DIMM_TEMP,
    HISI0351_SENSOR_KIND_DIMM_AVG,
    HISI0351_SENSOR_KIND_CHASSIS_LOCAL,
    HISI0351_SENSOR_KIND_CHASSIS_REMOTE,
    HISI0351_SENSOR_KIND_FAN_RPM
} HISI0351_SENSOR_KIND;

typedef struct _HISI0351_SENSOR_ENTRY {
    UINT32 SensorId;
    UINT8  SensorType;
    INT8   Exponent;
    UINT8  Name[PLAT_SCMI_NAME_MAX];
    HISI0351_SENSOR_KIND Kind;
    UINT8  SubIndex;
} HISI0351_SENSOR_ENTRY;

typedef struct _HISI0351_DEVICE_CONTEXT {
    WDFWAITLOCK Lock;

    PVOID   MmioBase;
    SIZE_T  MmioLength;
    UINT64  MmioPhysBase;
    BOOLEAN MmioMapped;
    ULONG   IrqVector;

    BOOLEAN ImpOnline;
    UINT32  CpuFreqRaw;

    BOOLEAN HasThermalSensor;
    BOOLEAN ThermalInterfaceRegistered;
    UINT32  PrimaryThermalSensorId;
    ULONG   ThermalStamp;
    ULONG   LastKnownTempK10;

    UINT32 ProtocolVersion;
    UINT32 ImplVersion;
    UINT32 NumAgents;
    UINT32 NumProtocols;
    UINT8  VendorId[PLAT_SCMI_NAME_MAX];
    UINT8  SubVendorId[PLAT_SCMI_NAME_MAX];
    UINT8  Protocols[PLAT_SCMI_MAX_PROTOCOLS];

    UINT32 SensorCount;
    HISI0351_SENSOR_ENTRY Sensors[HISI0351_MAX_SYNTHETIC_SENSORS];

    UINT32 ClockCount;
    UINT32 PerfDomainCount;
    UINT32 PowerDomainCount;
} HISI0351_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI0351_DEVICE_CONTEXT, Hisi0351GetDeviceContext);

typedef struct _HISI0351_FILE_CONTEXT {
    BOOLEAN IsAdmin;
} HISI0351_FILE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HISI0351_FILE_CONTEXT, Hisi0351GetFileContext);

EXTERN_C __declspec(code_seg("INIT")) DRIVER_INITIALIZE DriverEntry;
static EVT_WDF_DRIVER_DEVICE_ADD EvtDriverDeviceAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE EvtDevicePrepareHardware;
static EVT_WDF_DEVICE_RELEASE_HARDWARE EvtDeviceReleaseHardware;
static EVT_WDF_DEVICE_D0_ENTRY EvtDeviceD0Entry;
static EVT_WDF_DEVICE_FILE_CREATE EvtFileCreate;
static EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL EvtIoDeviceControl;

static inline ULONG Hisi0351ReadMmioReg(
    _In_ const HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ ULONG offset
) {
    return READ_REGISTER_ULONG((PULONG)((uintptr_t)devCtx->MmioBase + offset));
}

static inline VOID Hisi0351WriteMmioReg(
    _In_ const HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ ULONG offset,
    _In_ ULONG value
) {
    WRITE_REGISTER_ULONG((PULONG)((uintptr_t)devCtx->MmioBase + offset), value);
}

static inline ULONG Hisi0351ReadMboxWord(
    _In_ const HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ ULONG slotByteOffset
) {
    return Hisi0351ReadMmioReg(devCtx, HISI0351_MBOX_BASE_OFFSET + slotByteOffset);
}

static inline VOID Hisi0351WriteMboxWord(
    _In_ const HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ ULONG slotByteOffset,
    _In_ ULONG value
) {
    Hisi0351WriteMmioReg(devCtx, HISI0351_MBOX_BASE_OFFSET + slotByteOffset, value);
}

static VOID Hisi0351WaitPriorDoorbellIdleLocked(
    _In_ const HISI0351_DEVICE_CONTEXT *devCtx
) {
    for (ULONG iter = 0u; iter < HISI0351_DB_IDLE_WAIT_ITERS; iter++) {
        ULONG dbStatus = Hisi0351ReadMmioReg(devCtx, HISI0351_REG_AP_DB_STATUS);
        if ((dbStatus & HISI0351_DOORBELL_RING_CH0) == 0u) {
            return;
        }
        KeStallExecutionProcessor(HISI0351_DB_IDLE_WAIT_US);
    }
}

static BOOLEAN Hisi0351PollAckLocked(
    _In_ const HISI0351_DEVICE_CONTEXT *devCtx
) {
    NT_ASSERT(KeGetCurrentIrql() == PASSIVE_LEVEL);

    for (ULONG iter = 0u; iter < HISI0351_POLL_FAST_ITERS; iter++) {
        ULONG ackStatus = Hisi0351ReadMmioReg(devCtx, HISI0351_REG_IMU_ACK_STATUS);
        if (Hisi0351AckIsSet(ackStatus)) {
            return TRUE;
        }
        KeStallExecutionProcessor(HISI0351_POLL_FAST_STALL_US);
    }

    LARGE_INTEGER delay1ms;
    delay1ms.QuadPart = -10000LL; // 1 ms relative
    for (ULONG iter = 0u; iter < HISI0351_POLL_SLOW_ITERS; iter++) {
        KeDelayExecutionThread(KernelMode, FALSE, &delay1ms);
        ULONG ackStatus = Hisi0351ReadMmioReg(devCtx, HISI0351_REG_IMU_ACK_STATUS);
        if (Hisi0351AckIsSet(ackStatus)) {
            return TRUE;
        }
    }

    return FALSE;
}

static NTSTATUS Hisi0351ParseResultToNtStatus(
    _In_ Hisi0351ParseResult parseRes
) {
    switch (parseRes) {
    case HISI0351_PARSE_OK:
        return STATUS_SUCCESS;
    case HISI0351_PARSE_ERR_NO_RESPONSE:
        return STATUS_IO_TIMEOUT;
    case HISI0351_PARSE_ERR_BAD_LENGTH:
    case HISI0351_PARSE_ERR_HEADER_MISMATCH:
        return STATUS_DATA_ERROR;
    case HISI0351_PARSE_ERR_BUFFER_TOO_SMALL:
        return STATUS_BUFFER_TOO_SMALL;
    case HISI0351_PARSE_ERR_INVALID_ARG:
        return STATUS_INVALID_PARAMETER;
    default:
        return STATUS_UNSUCCESSFUL;
    }
}

// Executes a single polling Hi1620 IMU vendor SCMI transaction on channel 0 (+0x200).
// Caller MUST hold devCtx->Lock at PASSIVE_LEVEL.
// Pre-clears +0x2C, pre-poisons [+0x14]=0 and [+0x1C]=0xFFFFFFFF (zeroing [+0x20..+0x3C]),
// writes [+0x18] and rings +0x08=1, polls +0x20 bit 0 with bounded <= 50 ms timeout,
// and ALWAYS clears BOTH +0x2C=1 and [+0x18]=0 on exit (success or timeout) for CPPC.
static NTSTATUS Hisi0351TransactLocked(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ UINT8 protocolId,
    _In_ UINT8 msgId,
    _In_reads_bytes_opt_(txLen) const UINT8 *txPayload,
    _In_ size_t txLen,
    _In_ size_t expectedRxDataLen,
    _Out_ INT32 *outScmiStatus,
    _Out_writes_bytes_to_opt_(outRxCap, *outRxLen) UINT8 *outRxData,
    _In_ size_t outRxCap,
    _Out_ size_t *outRxLen
) {
    *outScmiStatus = HISI0351_SCMI_ERR_COMMS_ERROR;
    *outRxLen = 0u;

    if (devCtx->MmioBase == NULL || !devCtx->MmioMapped) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (txLen > HISI0351_MBOX_MAX_TX_DATA || expectedRxDataLen > HISI0351_MBOX_MAX_RX_DATA) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONG txWords[HISI0351_MBOX_WORDS];
    RtlZeroMemory(txWords, sizeof(txWords));

    UINT32 expectedHeader = 0u;
    if (!Hisi0351MboxPrepareTx(
            (uint8_t *)txWords,
            sizeof(txWords),
            protocolId,
            msgId,
            txPayload,
            txLen,
            &expectedHeader)) {
        return STATUS_INVALID_PARAMETER;
    }

    // 1. Let any in-flight CPPC doorbell settle briefly before writing channel 0
    Hisi0351WaitPriorDoorbellIdleLocked(devCtx);

    // 2. Pre-clear any stale IMU->AP ACK (+0x2C = 1)
    Hisi0351WriteMmioReg(devCtx, HISI0351_REG_IMU_ACK_CLR, HISI0351_DOORBELL_RING_CH0);
    KeMemoryBarrier();

    // 3. Pre-poison length (+0x14 = 0) and status/payload (+0x1C..+0x3C) BEFORE msgHeader
    Hisi0351WriteMboxWord(devCtx, HISI0351_MBOX_OFF_LENGTH,
                          txWords[HISI0351_MBOX_OFF_LENGTH / sizeof(ULONG)]);
    for (ULONG off = HISI0351_MBOX_OFF_TX_PAYLOAD;
         off < HISI0351_MBOX_CHANNEL_SIZE;
         off += (ULONG)sizeof(ULONG)) {
        Hisi0351WriteMboxWord(devCtx, off, txWords[off / sizeof(ULONG)]);
    }
    KeMemoryBarrier();

    // 4. Write msgHeader (+0x18) and ring AP->IMU doorbell (+0x08 = 1)
    Hisi0351WriteMboxWord(devCtx, HISI0351_MBOX_OFF_MSG_HEADER, expectedHeader);
    KeMemoryBarrier();
    Hisi0351WriteMmioReg(devCtx, HISI0351_REG_AP_DB_SET, HISI0351_DOORBELL_RING_CH0);
    KeMemoryBarrier();

    // 5. Poll IMU->AP ACK (+0x20 bit 0) with bounded <= 50 ms timeout
    BOOLEAN ackReceived = Hisi0351PollAckLocked(devCtx);

    ULONG rxWords[HISI0351_MBOX_WORDS];
    RtlZeroMemory(rxWords, sizeof(rxWords));
    if (ackReceived) {
        KeMemoryBarrier();
        // Start snapshot at +0x14 (length) so words 0..4 (including +0x04
        // channelStatus) remain zeroed and untouched even by read accesses.
        for (ULONG w = (ULONG)(HISI0351_MBOX_OFF_LENGTH / sizeof(ULONG));
             w < HISI0351_MBOX_WORDS;
             w++) {
            rxWords[w] = Hisi0351ReadMboxWord(devCtx, w * (ULONG)sizeof(ULONG));
        }
    }

    // 6. CRITICAL CPPC COEXISTENCE: ALWAYS clear BOTH +0x2C=1 and [+0x18]=0 on exit
    Hisi0351WriteMmioReg(devCtx, HISI0351_REG_IMU_ACK_CLR, HISI0351_DOORBELL_RING_CH0);
    Hisi0351WriteMboxWord(devCtx, HISI0351_MBOX_OFF_MSG_HEADER, 0u);
    KeMemoryBarrier();

    Hisi0351ParseResult parseRes = Hisi0351MboxParseResponse(
        (const uint8_t *)rxWords,
        sizeof(rxWords),
        expectedHeader,
        ackReceived ? true : false,
        (txLen > 0u) ? true : false,
        expectedRxDataLen,
        outScmiStatus,
        outRxData,
        outRxCap,
        outRxLen
    );
    return Hisi0351ParseResultToNtStatus(parseRes);
}

static VOID Hisi0351AppendProtocolLocked(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ UINT8 protocolId
) {
    if (devCtx->NumProtocols < PLAT_SCMI_MAX_PROTOCOLS) {
        devCtx->Protocols[devCtx->NumProtocols] = protocolId;
        devCtx->NumProtocols++;
    }
}

static VOID Hisi0351RegisterSensorLocked(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ PCSTR name,
    _In_ UINT8 sensorType,
    _In_ INT8 exponent,
    _In_ HISI0351_SENSOR_KIND kind,
    _In_ UINT8 subIndex
) {
    if (devCtx->SensorCount >= HISI0351_MAX_SYNTHETIC_SENSORS) {
        return;
    }

    HISI0351_SENSOR_ENTRY *dst = &devCtx->Sensors[devCtx->SensorCount];
    RtlZeroMemory(dst, sizeof(*dst));
    dst->SensorId = devCtx->SensorCount;
    dst->SensorType = sensorType;
    dst->Exponent = exponent;
    dst->Kind = kind;
    dst->SubIndex = subIndex;

    for (size_t i = 0u; i < (PLAT_SCMI_NAME_MAX - 1u) && name[i] != '\0'; i++) {
        dst->Name[i] = (UINT8)name[i];
    }
    dst->Name[PLAT_SCMI_NAME_MAX - 1u] = 0u;

    devCtx->SensorCount++;
}

static const HISI0351_SENSOR_ENTRY *Hisi0351FindSensorLocked(
    _In_ const HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ UINT32 sensorId
) {
    for (UINT32 i = 0u; i < devCtx->SensorCount && i < HISI0351_MAX_SYNTHETIC_SENSORS; i++) {
        if (devCtx->Sensors[i].SensorId == sensorId) {
            return &devCtx->Sensors[i];
        }
    }
    return NULL;
}

static VOID Hisi0351ProbePlatformLocked(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx
) {
    devCtx->ImpOnline = FALSE;
    devCtx->CpuFreqRaw = 0u;
    devCtx->ProtocolVersion = 0u;
    devCtx->ImplVersion = 0u;
    devCtx->NumAgents = 0u;
    devCtx->NumProtocols = 0u;
    devCtx->SensorCount = 0u;
    devCtx->ClockCount = 0u;
    devCtx->PerfDomainCount = 0u;
    devCtx->PowerDomainCount = 0u;
    devCtx->HasThermalSensor = FALSE;
    devCtx->PrimaryThermalSensorId = 0u;
    RtlZeroMemory(devCtx->VendorId, sizeof(devCtx->VendorId));
    RtlZeroMemory(devCtx->SubVendorId, sizeof(devCtx->SubVendorId));
    RtlZeroMemory(devCtx->Protocols, sizeof(devCtx->Protocols));
    RtlZeroMemory(devCtx->Sensors, sizeof(devCtx->Sensors));

    RtlCopyMemory(devCtx->VendorId, gHisi0351VendorId, sizeof(gHisi0351VendorId));
    RtlCopyMemory(devCtx->SubVendorId, gHisi0351SubVendorId, sizeof(gHisi0351SubVendorId));

    UINT8 rxBuf[HISI0351_MBOX_MAX_RX_DATA];
    size_t rxLen = 0u;
    INT32 scmiStatus = HISI0351_SCMI_ERR_COMMS_ERROR;

    // 1. Universal S10 & L11 safe liveness probe: 0x81 CpuFreq / msgId=3
    //    NEVER probe 0x10 BASE (falls through to CppcTask-monitor!).
    NTSTATUS status = Hisi0351TransactLocked(
        devCtx,
        HISI0351_PROTO_CPU_FREQ,
        HISI0351_CPUFREQ_MSG_GET,
        NULL,
        0u,
        4u,
        &scmiStatus,
        rxBuf,
        sizeof(rxBuf),
        &rxLen
    );
    uint32_t cpuFreq = 0u;
    if (!NT_SUCCESS(status) || scmiStatus != HISI0351_SCMI_SUCCESS ||
        !Hisi0351ParseCpuFreq(rxBuf, rxLen, &cpuFreq)) {
        Hisi0351LogInfo(
            "IMU 0x81/3 probe offline (status=0x%08lx scmi=%ld); staying loaded for raw diagnostics\n",
            status,
            (long)scmiStatus
        );
        return;
    }

    devCtx->ImpOnline = TRUE;
    devCtx->CpuFreqRaw = cpuFreq;
    devCtx->ProtocolVersion = 0x00020000u;
    devCtx->NumAgents = 1u;
    devCtx->ClockCount = 1u;
    Hisi0351AppendProtocolLocked(devCtx, HISI0351_PROTO_CPU_FREQ);

    // 2. S10 GetTemp probe: 0x82 / msgId=3 (CPU temp).
    //    On L11, IMU leaves +0x1C poisoned (SCMI_ERR_NOT_SUPPORTED) or times out cleanly.
    status = Hisi0351TransactLocked(
        devCtx,
        HISI0351_PROTO_GET_TEMP,
        HISI0351_TEMP_MSG_CPU,
        NULL,
        0u,
        4u,
        &scmiStatus,
        rxBuf,
        sizeof(rxBuf),
        &rxLen
    );
    int32_t cpuTempC = 0;
    if (NT_SUCCESS(status) && scmiStatus == HISI0351_SCMI_SUCCESS &&
        Hisi0351ParseCpuTemp(rxBuf, rxLen, &cpuTempC)) {
        Hisi0351AppendProtocolLocked(devCtx, HISI0351_PROTO_GET_TEMP);

        // Sensor 0: CPU
        devCtx->PrimaryThermalSensorId = devCtx->SensorCount;
        Hisi0351RegisterSensorLocked(
            devCtx, "CPU", HISI0351_SENSOR_TYPE_DEGREES_C, 0,
            HISI0351_SENSOR_KIND_CPU_TEMP, 0u
        );
        // Sensors 1..4: DIMM0..DIMM3
        Hisi0351RegisterSensorLocked(
            devCtx, "DIMM0", HISI0351_SENSOR_TYPE_DEGREES_C, 0,
            HISI0351_SENSOR_KIND_DIMM_TEMP, 0u
        );
        Hisi0351RegisterSensorLocked(
            devCtx, "DIMM1", HISI0351_SENSOR_TYPE_DEGREES_C, 0,
            HISI0351_SENSOR_KIND_DIMM_TEMP, 1u
        );
        Hisi0351RegisterSensorLocked(
            devCtx, "DIMM2", HISI0351_SENSOR_TYPE_DEGREES_C, 0,
            HISI0351_SENSOR_KIND_DIMM_TEMP, 2u
        );
        Hisi0351RegisterSensorLocked(
            devCtx, "DIMM3", HISI0351_SENSOR_TYPE_DEGREES_C, 0,
            HISI0351_SENSOR_KIND_DIMM_TEMP, 3u
        );
        // Sensor 5: DIMM_AVG
        Hisi0351RegisterSensorLocked(
            devCtx, "DIMM_AVG", HISI0351_SENSOR_TYPE_DEGREES_C, 0,
            HISI0351_SENSOR_KIND_DIMM_AVG, 0u
        );
        // Sensor 6: CHASSIS_LOCAL
        Hisi0351RegisterSensorLocked(
            devCtx, "CHASSIS_LOCAL", HISI0351_SENSOR_TYPE_DEGREES_C, 0,
            HISI0351_SENSOR_KIND_CHASSIS_LOCAL, 0u
        );
        // Sensor 7: CHASSIS_REMOTE
        Hisi0351RegisterSensorLocked(
            devCtx, "CHASSIS_REMOTE", HISI0351_SENSOR_TYPE_DEGREES_C, 0,
            HISI0351_SENSOR_KIND_CHASSIS_REMOTE, 0u
        );

        devCtx->HasThermalSensor = TRUE;
        devCtx->LastKnownTempK10 = (ULONG)Hisi0351MilliCelsiusToDeciKelvin(
            (int64_t)cpuTempC * 1000LL
        );
    }

    // 3. S10 FanSpeed probe: 0x80 / msgId=4 (all 3 fans).
    //    On L11, IMU leaves +0x1C poisoned (SCMI_ERR_NOT_SUPPORTED) or times out cleanly.
    status = Hisi0351TransactLocked(
        devCtx,
        HISI0351_PROTO_FAN_SPEED,
        HISI0351_FAN_MSG_GET_ALL,
        NULL,
        0u,
        12u,
        &scmiStatus,
        rxBuf,
        sizeof(rxBuf),
        &rxLen
    );
    uint16_t fanRpm[HISI0351_FAN_COUNT];
    if (NT_SUCCESS(status) && scmiStatus == HISI0351_SCMI_SUCCESS &&
        Hisi0351ParseFanAll(rxBuf, rxLen, fanRpm)) {
        Hisi0351AppendProtocolLocked(devCtx, HISI0351_PROTO_FAN_SPEED);

        // Sensors 8..10: FAN0..FAN2
        Hisi0351RegisterSensorLocked(
            devCtx, "FAN0", HISI0351_SENSOR_TYPE_RPM, 0,
            HISI0351_SENSOR_KIND_FAN_RPM, 0u
        );
        Hisi0351RegisterSensorLocked(
            devCtx, "FAN1", HISI0351_SENSOR_TYPE_RPM, 0,
            HISI0351_SENSOR_KIND_FAN_RPM, 1u
        );
        Hisi0351RegisterSensorLocked(
            devCtx, "FAN2", HISI0351_SENSOR_TYPE_RPM, 0,
            HISI0351_SENSOR_KIND_FAN_RPM, 2u
        );
    }

    Hisi0351LogInfo(
        "IMU online: cpuFreq=%lu protos=%lu sensors=%lu thermal=%u\n",
        (unsigned long)devCtx->CpuFreqRaw,
        (unsigned long)devCtx->NumProtocols,
        (unsigned long)devCtx->SensorCount,
        devCtx->HasThermalSensor ? 1u : 0u
    );
}

static NTSTATUS Hisi0351ReadSensorEntryLocked(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ const HISI0351_SENSOR_ENTRY *entry,
    _Out_ INT32 *outScmiStatus,
    _Out_ INT64 *outRawValue
) {
    *outScmiStatus = HISI0351_SCMI_ERR_COMMS_ERROR;
    *outRawValue = 0;

    UINT8 protoId = HISI0351_PROTO_GET_TEMP;
    UINT8 msgId = HISI0351_TEMP_MSG_CPU;
    size_t expectedDataLen = 4u;

    switch (entry->Kind) {
    case HISI0351_SENSOR_KIND_CPU_TEMP:
        protoId = HISI0351_PROTO_GET_TEMP;
        msgId = HISI0351_TEMP_MSG_CPU;
        expectedDataLen = 4u;
        break;
    case HISI0351_SENSOR_KIND_DIMM_TEMP:
    case HISI0351_SENSOR_KIND_DIMM_AVG:
        protoId = HISI0351_PROTO_GET_TEMP;
        msgId = HISI0351_TEMP_MSG_DIMM;
        expectedDataLen = 20u;
        break;
    case HISI0351_SENSOR_KIND_CHASSIS_LOCAL:
        protoId = HISI0351_PROTO_GET_TEMP;
        msgId = HISI0351_TEMP_MSG_CHASSIS_LOCAL;
        expectedDataLen = 4u;
        break;
    case HISI0351_SENSOR_KIND_CHASSIS_REMOTE:
        protoId = HISI0351_PROTO_GET_TEMP;
        msgId = HISI0351_TEMP_MSG_CHASSIS_REMOTE;
        expectedDataLen = 4u;
        break;
    case HISI0351_SENSOR_KIND_FAN_RPM:
        protoId = HISI0351_PROTO_FAN_SPEED;
        msgId = HISI0351_FAN_MSG_GET_ALL;
        expectedDataLen = 12u;
        break;
    default:
        return STATUS_NOT_FOUND;
    }

    UINT8 rxBuf[HISI0351_MBOX_MAX_RX_DATA];
    size_t rxLen = 0u;
    INT32 scmiStatus = HISI0351_SCMI_ERR_COMMS_ERROR;
    NTSTATUS status = Hisi0351TransactLocked(
        devCtx,
        protoId,
        msgId,
        NULL,
        0u,
        expectedDataLen,
        &scmiStatus,
        rxBuf,
        sizeof(rxBuf),
        &rxLen
    );
    *outScmiStatus = scmiStatus;
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (scmiStatus != HISI0351_SCMI_SUCCESS) {
        return (NTSTATUS)Hisi0351StatusToNtStatus(scmiStatus);
    }

    switch (entry->Kind) {
    case HISI0351_SENSOR_KIND_CPU_TEMP: {
        int32_t tempC = 0;
        if (!Hisi0351ParseCpuTemp(rxBuf, rxLen, &tempC)) {
            return STATUS_DATA_ERROR;
        }
        *outRawValue = (INT64)tempC;
        return STATUS_SUCCESS;
    }
    case HISI0351_SENSOR_KIND_DIMM_TEMP:
    case HISI0351_SENSOR_KIND_DIMM_AVG: {
        int32_t dimms[HISI0351_DIMM_COUNT];
        int32_t avgC = 0;
        if (!Hisi0351ParseDimmTemps(rxBuf, rxLen, dimms, &avgC)) {
            return STATUS_DATA_ERROR;
        }
        if (entry->Kind == HISI0351_SENSOR_KIND_DIMM_AVG) {
            *outRawValue = (INT64)avgC;
        } else if (entry->SubIndex < HISI0351_DIMM_COUNT) {
            *outRawValue = (INT64)dimms[entry->SubIndex];
        } else {
            return STATUS_INVALID_PARAMETER;
        }
        return STATUS_SUCCESS;
    }
    case HISI0351_SENSOR_KIND_CHASSIS_LOCAL:
    case HISI0351_SENSOR_KIND_CHASSIS_REMOTE: {
        int32_t tempC = 0;
        if (!Hisi0351ParseChassisTemp(rxBuf, rxLen, &tempC)) {
            return STATUS_DATA_ERROR;
        }
        *outRawValue = (INT64)tempC;
        return STATUS_SUCCESS;
    }
    case HISI0351_SENSOR_KIND_FAN_RPM: {
        uint16_t fanRpm[HISI0351_FAN_COUNT];
        if (!Hisi0351ParseFanAll(rxBuf, rxLen, fanRpm)) {
            return STATUS_DATA_ERROR;
        }
        if (entry->SubIndex >= HISI0351_FAN_COUNT) {
            return STATUS_INVALID_PARAMETER;
        }
        *outRawValue = (INT64)fanRpm[entry->SubIndex];
        return STATUS_SUCCESS;
    }
    default:
        return STATUS_NOT_FOUND;
    }
}

static NTSTATUS Hisi0351ReadPrimaryTempLocked(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _Out_ PULONG outTempK10
) {
    *outTempK10 = devCtx->LastKnownTempK10;

    if (!devCtx->ImpOnline || !devCtx->HasThermalSensor) {
        return STATUS_DEVICE_NOT_READY;
    }

    UINT8 rxBuf[HISI0351_MBOX_MAX_RX_DATA];
    size_t rxLen = 0u;
    INT32 scmiStatus = HISI0351_SCMI_ERR_COMMS_ERROR;
    NTSTATUS status = Hisi0351TransactLocked(
        devCtx,
        HISI0351_PROTO_GET_TEMP,
        HISI0351_TEMP_MSG_CPU,
        NULL,
        0u,
        4u,
        &scmiStatus,
        rxBuf,
        sizeof(rxBuf),
        &rxLen
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (scmiStatus != HISI0351_SCMI_SUCCESS) {
        return (NTSTATUS)Hisi0351StatusToNtStatus(scmiStatus);
    }

    int32_t tempC = 0;
    if (!Hisi0351ParseCpuTemp(rxBuf, rxLen, &tempC)) {
        return STATUS_DATA_ERROR;
    }

    ULONG tempK10 = (ULONG)Hisi0351MilliCelsiusToDeciKelvin((int64_t)tempC * 1000LL);
    devCtx->LastKnownTempK10 = tempK10;
    *outTempK10 = tempK10;
    return STATUS_SUCCESS;
}

static BOOLEAN Hisi0351IsRequestAdmin(
    _In_ WDFREQUEST request,
    _In_opt_ const HISI0351_FILE_CONTEXT *fileCtx
) {
    if (WdfRequestGetRequestorMode(request) == KernelMode) {
        return TRUE;
    }
    if (fileCtx != NULL && fileCtx->IsAdmin) {
        return TRUE;
    }
    return FALSE;
}

_Use_decl_annotations_
static VOID EvtFileCreate(
    WDFDEVICE device,
    WDFREQUEST request,
    WDFFILEOBJECT fileObject
) {
    UNREFERENCED_PARAMETER(device);

    HISI0351_FILE_CONTEXT *fileCtx = (fileObject != NULL)
        ? Hisi0351GetFileContext(fileObject)
        : NULL;
    BOOLEAN isAdmin = FALSE;

    if (WdfRequestGetRequestorMode(request) == KernelMode) {
        isAdmin = TRUE;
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
                isAdmin = TRUE;
            }
            SeUnlockSubjectContext(subjCtx);
        }
    }

    if (fileCtx != NULL) {
        fileCtx->IsAdmin = isAdmin;
    }

    // Split-privilege model: INF SDDL grants AU read-only (GR) and BA/SY full
    // access (GA). Allow authenticated read-only opens here and enforce IsAdmin
    // specifically on IOCTL_PLAT_SCMI_RAW_XFER.
    WdfRequestComplete(request, STATUS_SUCCESS);
}

static NTSTATUS Hisi0351HandleIoctlGetInfo(
    _In_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST request,
    _In_ size_t outputBufferLength,
    _Out_ size_t *bytesReturned
) {
    *bytesReturned = 0u;
    if (outputBufferLength < sizeof(PLAT_SCMI_INFO)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    PLAT_SCMI_INFO *outInfo = NULL;
    NTSTATUS status = WdfRequestRetrieveOutputBuffer(
        request,
        sizeof(PLAT_SCMI_INFO),
        (PVOID *)&outInfo,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WdfWaitLockAcquire(devCtx->Lock, NULL);

    RtlZeroMemory(outInfo, sizeof(*outInfo));
    outInfo->AbiVersion = PLAT_SCMI_ABI_VERSION;
    outInfo->Size = (UINT32)sizeof(PLAT_SCMI_INFO);
    RtlCopyMemory(outInfo->DriverName, gHisi0351DriverName, sizeof(gHisi0351DriverName));
    RtlCopyMemory(outInfo->ChipName, gHisi0351ChipName, sizeof(gHisi0351ChipName));
    outInfo->DoorbellPhysBase = devCtx->MmioPhysBase;
    outInfo->ShmemPhysBase = devCtx->MmioMapped
        ? (devCtx->MmioPhysBase + HISI0351_MBOX_BASE_OFFSET)
        : 0ULL;
    outInfo->ShmemSize = devCtx->MmioMapped ? HISI0351_MBOX_TOTAL_SIZE : 0u;

    UINT32 flags = PLAT_SCMI_FLAG_POLLING_MODE;
    if (devCtx->MmioMapped) {
        flags |= PLAT_SCMI_FLAG_SHMEM_MAPPED;
    }
    if (devCtx->ImpOnline) {
        flags |= PLAT_SCMI_FLAG_FW_ONLINE;
    }
    if (devCtx->HasThermalSensor) {
        flags |= PLAT_SCMI_FLAG_HAS_THERMAL;
    }
    outInfo->Flags = flags;

    outInfo->ProtocolVersion = devCtx->ProtocolVersion;
    outInfo->ImplVersion = devCtx->ImplVersion;
    outInfo->NumAgents = devCtx->NumAgents;
    outInfo->NumProtocols = devCtx->NumProtocols;
    RtlCopyMemory(outInfo->VendorId, devCtx->VendorId, sizeof(outInfo->VendorId));
    RtlCopyMemory(outInfo->SubVendorId, devCtx->SubVendorId, sizeof(outInfo->SubVendorId));
    RtlCopyMemory(outInfo->Protocols, devCtx->Protocols, sizeof(outInfo->Protocols));
    outInfo->SensorCount = devCtx->SensorCount;
    outInfo->ClockCount = devCtx->ClockCount;
    outInfo->PerfDomainCount = devCtx->PerfDomainCount;
    outInfo->PowerDomainCount = devCtx->PowerDomainCount;

    WdfWaitLockRelease(devCtx->Lock);

    *bytesReturned = sizeof(PLAT_SCMI_INFO);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0351HandleIoctlGetSensorDesc(
    _In_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST request,
    _In_ size_t inputBufferLength,
    _In_ size_t outputBufferLength,
    _Out_ size_t *bytesReturned
) {
    *bytesReturned = 0u;
    if (inputBufferLength < sizeof(PLAT_SCMI_SENSOR_REQ)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (outputBufferLength < sizeof(PLAT_SCMI_SENSOR_DESC)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    const PLAT_SCMI_SENSOR_REQ *inReq = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(
        request,
        sizeof(PLAT_SCMI_SENSOR_REQ),
        (PVOID *)&inReq,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    UINT32 sensorId = inReq->SensorId;

    PLAT_SCMI_SENSOR_DESC *outDesc = NULL;
    status = WdfRequestRetrieveOutputBuffer(
        request,
        sizeof(PLAT_SCMI_SENSOR_DESC),
        (PVOID *)&outDesc,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WdfWaitLockAcquire(devCtx->Lock, NULL);

    const HISI0351_SENSOR_ENTRY *entry = Hisi0351FindSensorLocked(devCtx, sensorId);
    if (entry == NULL) {
        WdfWaitLockRelease(devCtx->Lock);
        return STATUS_NOT_FOUND;
    }

    RtlZeroMemory(outDesc, sizeof(*outDesc));
    outDesc->SensorId = entry->SensorId;
    outDesc->AttrsLow = 0u;
    outDesc->AttrsHigh = (UINT32)entry->SensorType;
    outDesc->SensorType = entry->SensorType;
    outDesc->Exponent = entry->Exponent;
    outDesc->UpdateIntervalRaw = 0u;
    RtlCopyMemory(outDesc->Name, entry->Name, sizeof(outDesc->Name));

    WdfWaitLockRelease(devCtx->Lock);

    *bytesReturned = sizeof(PLAT_SCMI_SENSOR_DESC);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0351HandleIoctlReadSensor(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST request,
    _In_ size_t inputBufferLength,
    _In_ size_t outputBufferLength,
    _Out_ size_t *bytesReturned
) {
    *bytesReturned = 0u;
    if (inputBufferLength < sizeof(PLAT_SCMI_SENSOR_REQ)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (outputBufferLength < sizeof(PLAT_SCMI_SENSOR_READING)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    const PLAT_SCMI_SENSOR_REQ *inReq = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(
        request,
        sizeof(PLAT_SCMI_SENSOR_REQ),
        (PVOID *)&inReq,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    UINT32 sensorId = inReq->SensorId;

    PLAT_SCMI_SENSOR_READING *outReading = NULL;
    status = WdfRequestRetrieveOutputBuffer(
        request,
        sizeof(PLAT_SCMI_SENSOR_READING),
        (PVOID *)&outReading,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WdfWaitLockAcquire(devCtx->Lock, NULL);

    if (!devCtx->ImpOnline) {
        WdfWaitLockRelease(devCtx->Lock);
        return STATUS_DEVICE_NOT_READY;
    }

    const HISI0351_SENSOR_ENTRY *entry = Hisi0351FindSensorLocked(devCtx, sensorId);
    if (entry == NULL) {
        WdfWaitLockRelease(devCtx->Lock);
        return STATUS_NOT_FOUND;
    }

    INT8 exponent = entry->Exponent;
    INT32 scmiStatus = HISI0351_SCMI_ERR_COMMS_ERROR;
    INT64 rawValue = 0;
    status = Hisi0351ReadSensorEntryLocked(devCtx, entry, &scmiStatus, &rawValue);

    WdfWaitLockRelease(devCtx->Lock);

    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlZeroMemory(outReading, sizeof(*outReading));
    outReading->SensorId = sensorId;
    outReading->ScmiStatus = scmiStatus;
    outReading->RawLow = (UINT32)((UINT64)rawValue & 0xFFFFFFFFULL);
    outReading->RawHigh = (UINT32)((UINT64)rawValue >> 32);
    outReading->RawValue = rawValue;
    outReading->ScaledMilliValue = Hisi0351ScaleToMilli(rawValue, exponent);
    outReading->HasTimestamp = 0u;
    outReading->Timestamp = 0u;

    *bytesReturned = sizeof(PLAT_SCMI_SENSOR_READING);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0351HandleIoctlRawXfer(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST request,
    _In_ size_t inputBufferLength,
    _In_ size_t outputBufferLength,
    _Out_ size_t *bytesReturned
) {
    *bytesReturned = 0u;
    if (inputBufferLength < sizeof(PLAT_SCMI_RAW_XFER)) {
        return STATUS_INVALID_PARAMETER;
    }
    if (outputBufferLength < sizeof(PLAT_SCMI_RAW_XFER)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    const PLAT_SCMI_RAW_XFER *inXfer = NULL;
    NTSTATUS status = WdfRequestRetrieveInputBuffer(
        request,
        sizeof(PLAT_SCMI_RAW_XFER),
        (PVOID *)&inXfer,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // Copy input before retrieving/writing aliased METHOD_BUFFERED output buffer
    UINT8 protocolId = inXfer->ProtocolId;
    UINT8 messageId = inXfer->MessageId;
    UINT16 txBytes = inXfer->TxBytes;
    UINT16 xferFlags = inXfer->Flags;

    // CRITICAL SAFETY: Strictly reject eFuse protocols (0x84, 0xC5) and any
    // non-allowlisted protocol (including 0x10 BASE / 0x00 CPPC fallthrough).
    if (!Hisi0351IsProtocolAllowedRaw(protocolId)) {
        Hisi0351LogError(
            "RAW_XFER rejected disallowed protocol=0x%02x msg=0x%02x\n",
            protocolId,
            messageId
        );
        return STATUS_ACCESS_DENIED;
    }

    if (txBytes > HISI0351_MBOX_MAX_TX_DATA) {
        return STATUS_INVALID_PARAMETER;
    }

    UINT8 txCopy[HISI0351_MBOX_MAX_TX_DATA];
    RtlZeroMemory(txCopy, sizeof(txCopy));
    if (txBytes > 0u) {
        RtlCopyMemory(txCopy, inXfer->Payload, txBytes);
    }

    PLAT_SCMI_RAW_XFER *outXfer = NULL;
    status = WdfRequestRetrieveOutputBuffer(
        request,
        sizeof(PLAT_SCMI_RAW_XFER),
        (PVOID *)&outXfer,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    UINT8 rxBuf[HISI0351_MBOX_MAX_RX_DATA];
    size_t rxLen = 0u;
    INT32 scmiStatus = HISI0351_SCMI_ERR_COMMS_ERROR;

    WdfWaitLockAcquire(devCtx->Lock, NULL);
    status = Hisi0351TransactLocked(
        devCtx,
        protocolId,
        messageId,
        (txBytes > 0u) ? txCopy : NULL,
        txBytes,
        0u,
        &scmiStatus,
        rxBuf,
        sizeof(rxBuf),
        &rxLen
    );
    WdfWaitLockRelease(devCtx->Lock);

    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlZeroMemory(outXfer, sizeof(*outXfer));
    outXfer->ProtocolId = protocolId;
    outXfer->MessageId = messageId;
    outXfer->TxBytes = txBytes;
    outXfer->RxBytes = (UINT16)rxLen;
    outXfer->Flags = xferFlags;
    outXfer->ScmiStatus = scmiStatus;
    if (rxLen > 0u) {
        RtlCopyMemory(outXfer->Payload, rxBuf, rxLen);
    }

    *bytesReturned = sizeof(PLAT_SCMI_RAW_XFER);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0351HandleIoctlThermalReadTemperature(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST request,
    _In_ size_t inputBufferLength,
    _In_ size_t outputBufferLength,
    _Out_ size_t *bytesReturned
) {
    *bytesReturned = 0u;
    if (outputBufferLength < sizeof(ULONG)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    BOOLEAN hasWaitReq = FALSE;
    THERMAL_WAIT_READ waitReq;
    RtlZeroMemory(&waitReq, sizeof(waitReq));

    if (inputBufferLength >= sizeof(THERMAL_WAIT_READ)) {
        const THERMAL_WAIT_READ *inWait = NULL;
        NTSTATUS inStatus = WdfRequestRetrieveInputBuffer(
            request,
            sizeof(THERMAL_WAIT_READ),
            (PVOID *)&inWait,
            NULL
        );
        if (NT_SUCCESS(inStatus) && inWait != NULL) {
            waitReq = *inWait;
            hasWaitReq = TRUE;
        }
    }

    PULONG outTemp = NULL;
    NTSTATUS status = WdfRequestRetrieveOutputBuffer(
        request,
        sizeof(ULONG),
        (PVOID *)&outTemp,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ULONG tempK10 = 0u;
    WdfWaitLockAcquire(devCtx->Lock, NULL);
    status = Hisi0351ReadPrimaryTempLocked(devCtx, &tempK10);
    WdfWaitLockRelease(devCtx->Lock);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // For non-immediate wait requests where temperature is within [Low, High],
    // wait passively outside the device lock (capped cleanly) to avoid CPU spin.
    if (hasWaitReq &&
        waitReq.Timeout != THERMAL_WAIT_READ_TIMEOUT_IMMEDIATE &&
        tempK10 > waitReq.LowTemperature &&
        tempK10 < waitReq.HighTemperature) {
        ULONG remainingMs = (waitReq.Timeout > HISI0351_THERMAL_WAIT_CAP_MS)
            ? HISI0351_THERMAL_WAIT_CAP_MS
            : waitReq.Timeout;

        while (remainingMs > 0u) {
            if (WdfRequestIsCanceled(request)) {
                return STATUS_CANCELLED;
            }
            ULONG sliceMs = (remainingMs > HISI0351_THERMAL_WAIT_SLICE_MS)
                ? HISI0351_THERMAL_WAIT_SLICE_MS
                : remainingMs;
            LARGE_INTEGER delay;
            delay.QuadPart = -((LONGLONG)sliceMs * 10000LL);
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
            remainingMs -= sliceMs;
        }

        WdfWaitLockAcquire(devCtx->Lock, NULL);
        status = Hisi0351ReadPrimaryTempLocked(devCtx, &tempK10);
        WdfWaitLockRelease(devCtx->Lock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    *outTemp = tempK10;
    *bytesReturned = sizeof(ULONG);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0351HandleIoctlThermalQueryInformation(
    _Inout_ HISI0351_DEVICE_CONTEXT *devCtx,
    _In_ WDFREQUEST request,
    _In_ size_t outputBufferLength,
    _Out_ size_t *bytesReturned
) {
    *bytesReturned = 0u;
    if (outputBufferLength < sizeof(THERMAL_INFORMATION)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    PTHERMAL_INFORMATION outInfo = NULL;
    NTSTATUS status = WdfRequestRetrieveOutputBuffer(
        request,
        sizeof(THERMAL_INFORMATION),
        (PVOID *)&outInfo,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ULONG tempK10 = 0u;
    ULONG thermalStamp = 1u;

    WdfWaitLockAcquire(devCtx->Lock, NULL);
    if (!devCtx->HasThermalSensor) {
        WdfWaitLockRelease(devCtx->Lock);
        return STATUS_DEVICE_NOT_READY;
    }
    thermalStamp = devCtx->ThermalStamp;
    status = Hisi0351ReadPrimaryTempLocked(devCtx, &tempK10);
    if (!NT_SUCCESS(status)) {
        tempK10 = devCtx->LastKnownTempK10;
        status = STATUS_SUCCESS;
    }
    WdfWaitLockRelease(devCtx->Lock);

    RtlZeroMemory(outInfo, sizeof(*outInfo));
    outInfo->ThermalStamp = thermalStamp;
    outInfo->ThermalConstant1 = 1u;
    outInfo->ThermalConstant2 = 1u;
    outInfo->Processors = (KAFFINITY)0;
    outInfo->SamplingPeriod = 10u; // 1.0 s (in tenths of a second)
    outInfo->CurrentTemperature = tempK10;
    outInfo->PassiveTripPoint = 0u;
    outInfo->CriticalTripPoint = 0u; // Sensor-only monitoring; never force critical shutdown
    outInfo->ActiveTripPointCount = 0u;

    *bytesReturned = sizeof(THERMAL_INFORMATION);
    return status;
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
    HISI0351_DEVICE_CONTEXT *devCtx = Hisi0351GetDeviceContext(device);
    WDFFILEOBJECT fileObject = WdfRequestGetFileObject(request);
    HISI0351_FILE_CONTEXT *fileCtx = (fileObject != NULL)
        ? Hisi0351GetFileContext(fileObject)
        : NULL;

    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t bytesReturned = 0u;

    switch (ioControlCode) {
    case IOCTL_PLAT_SCMI_GET_INFO:
        status = Hisi0351HandleIoctlGetInfo(devCtx, request, outputBufferLength, &bytesReturned);
        break;

    case IOCTL_PLAT_SCMI_GET_SENSOR_DESC:
        status = Hisi0351HandleIoctlGetSensorDesc(
            devCtx, request, inputBufferLength, outputBufferLength, &bytesReturned
        );
        break;

    case IOCTL_PLAT_SCMI_READ_SENSOR:
        status = Hisi0351HandleIoctlReadSensor(
            devCtx, request, inputBufferLength, outputBufferLength, &bytesReturned
        );
        break;

    case IOCTL_PLAT_SCMI_RAW_XFER:
        if (!Hisi0351IsRequestAdmin(request, fileCtx)) {
            Hisi0351LogError("RAW_XFER rejected for non-admin caller\n");
            status = STATUS_ACCESS_DENIED;
            break;
        }
        status = Hisi0351HandleIoctlRawXfer(
            devCtx, request, inputBufferLength, outputBufferLength, &bytesReturned
        );
        break;

    case IOCTL_THERMAL_READ_TEMPERATURE:
        status = Hisi0351HandleIoctlThermalReadTemperature(
            devCtx, request, inputBufferLength, outputBufferLength, &bytesReturned
        );
        break;

    case IOCTL_THERMAL_QUERY_INFORMATION:
        status = Hisi0351HandleIoctlThermalQueryInformation(
            devCtx, request, outputBufferLength, &bytesReturned
        );
        break;

    case IOCTL_THERMAL_SET_COOLING_POLICY:
    case IOCTL_RUN_ACTIVE_COOLING_METHOD:
    case IOCTL_THERMAL_SET_PASSIVE_LIMIT:
        status = STATUS_NOT_SUPPORTED;
        break;

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(request, status, bytesReturned);
}

_Use_decl_annotations_
static NTSTATUS EvtDevicePrepareHardware(
    WDFDEVICE device,
    WDFCMRESLIST resourcesRaw,
    WDFCMRESLIST resourcesTranslated
) {
    UNREFERENCED_PARAMETER(resourcesRaw);

    HISI0351_DEVICE_CONTEXT *devCtx = Hisi0351GetDeviceContext(device);

    BOOLEAN foundMmio = FALSE;
    PHYSICAL_ADDRESS mmioPhys;
    mmioPhys.QuadPart = 0;
    SIZE_T mmioLen = 0u;
    ULONG irqVector = 0u;

    ULONG count = (resourcesTranslated != NULL)
        ? WdfCmResourceListGetCount(resourcesTranslated)
        : 0u;
    for (ULONG i = 0u; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc =
            WdfCmResourceListGetDescriptor(resourcesTranslated, i);
        if (desc == NULL) {
            continue;
        }
        if (!foundMmio &&
            desc->Type == CmResourceTypeMemory &&
            desc->u.Memory.Length >= HISI0351_MIN_MMIO_SIZE) {
            mmioPhys = desc->u.Memory.Start;
            mmioLen = desc->u.Memory.Length;
            foundMmio = TRUE;
        } else if (irqVector == 0u && desc->Type == CmResourceTypeInterrupt) {
            irqVector = desc->u.Interrupt.Vector;
        }
    }

    if (!foundMmio) {
        Hisi0351LogError("Missing HISI0351 MMIO BAR resource (need >= 0x%x B)\n",
                         HISI0351_MIN_MMIO_SIZE);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    PVOID mappedMmio = MmMapIoSpaceEx(
        mmioPhys,
        mmioLen,
        PAGE_READWRITE | PAGE_NOCACHE
    );
    if (mappedMmio == NULL) {
        Hisi0351LogError("MmMapIoSpaceEx failed for MMIO PA=0x%llx len=0x%Ix\n",
                         (unsigned long long)mmioPhys.QuadPart, mmioLen);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    WdfWaitLockAcquire(devCtx->Lock, NULL);
    devCtx->MmioBase = mappedMmio;
    devCtx->MmioLength = mmioLen;
    devCtx->MmioPhysBase = (UINT64)mmioPhys.QuadPart;
    devCtx->MmioMapped = TRUE;
    devCtx->IrqVector = irqVector;
    devCtx->ThermalStamp = 1u;
    devCtx->LastKnownTempK10 = 3031u; // 30.0 C initial placeholder until first read
    WdfWaitLockRelease(devCtx->Lock);

    Hisi0351LogInfo(
        "Mapped HISI0351 MMIO PA=0x%llx (0x%Ix B, on-chip mbox=+0x%x..+0x%x, irqVec=0x%lx)\n",
        (unsigned long long)mmioPhys.QuadPart,
        mmioLen,
        HISI0351_MBOX_BASE_OFFSET,
        HISI0351_MBOX_BASE_OFFSET + HISI0351_MBOX_TOTAL_SIZE,
        (unsigned long)irqVector
    );
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS EvtDeviceReleaseHardware(
    WDFDEVICE device,
    WDFCMRESLIST resourcesTranslated
) {
    UNREFERENCED_PARAMETER(resourcesTranslated);

    HISI0351_DEVICE_CONTEXT *devCtx = Hisi0351GetDeviceContext(device);

    WdfWaitLockAcquire(devCtx->Lock, NULL);

    if (devCtx->MmioBase != NULL) {
        MmUnmapIoSpace(devCtx->MmioBase, devCtx->MmioLength);
        devCtx->MmioBase = NULL;
        devCtx->MmioLength = 0u;
        devCtx->MmioMapped = FALSE;
    }

    devCtx->ImpOnline = FALSE;
    devCtx->HasThermalSensor = FALSE;

    WdfWaitLockRelease(devCtx->Lock);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS EvtDeviceD0Entry(
    WDFDEVICE device,
    WDF_POWER_DEVICE_STATE previousState
) {
    HISI0351_DEVICE_CONTEXT *devCtx = Hisi0351GetDeviceContext(device);

    WdfWaitLockAcquire(devCtx->Lock, NULL);
    Hisi0351ProbePlatformLocked(devCtx);

    BOOLEAN needCreateThermal = (devCtx->HasThermalSensor && !devCtx->ThermalInterfaceRegistered)
        ? TRUE
        : FALSE;
    BOOLEAN hasThermal = devCtx->HasThermalSensor;
    BOOLEAN thermalRegistered = devCtx->ThermalInterfaceRegistered;
    UINT32 primaryThermalId = devCtx->PrimaryThermalSensorId;
    UNREFERENCED_PARAMETER(primaryThermalId);
    WdfWaitLockRelease(devCtx->Lock);

    if (needCreateThermal) {
        NTSTATUS tzStatus = WdfDeviceCreateDeviceInterface(
            device,
            &GUID_DEVICE_THERMAL_ZONE,
            NULL
        );
        if (NT_SUCCESS(tzStatus)) {
            WdfWaitLockAcquire(devCtx->Lock, NULL);
            devCtx->ThermalInterfaceRegistered = TRUE;
            WdfWaitLockRelease(devCtx->Lock);
            if (previousState != WdfPowerDeviceD3Final) {
                WdfDeviceSetDeviceInterfaceState(
                    device,
                    &GUID_DEVICE_THERMAL_ZONE,
                    NULL,
                    TRUE
                );
            }
            Hisi0351LogInfo("Registered GUID_DEVICE_THERMAL_ZONE (sensorId=%lu)\n",
                            (unsigned long)primaryThermalId);
        } else {
            Hisi0351LogError("WdfDeviceCreateDeviceInterface(THERMAL_ZONE) failed: 0x%08lx\n",
                             tzStatus);
        }
    } else if (thermalRegistered) {
        WdfDeviceSetDeviceInterfaceState(
            device,
            &GUID_DEVICE_THERMAL_ZONE,
            NULL,
            hasThermal
        );
    }

    // Always succeed D0Entry even if IMU is offline so raw diagnostic IOCTLs stay usable
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
static NTSTATUS EvtDriverDeviceAdd(
    WDFDRIVER driver,
    PWDFDEVICE_INIT deviceInit
) {
    UNREFERENCED_PARAMETER(driver);

    WdfDeviceInitSetCharacteristics(deviceInit, FILE_DEVICE_SECURE_OPEN, TRUE);

    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = EvtDevicePrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = EvtDeviceReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry = EvtDeviceD0Entry;
    WdfDeviceInitSetPnpPowerEventCallbacks(deviceInit, &pnpCallbacks);

    WDF_FILEOBJECT_CONFIG fileConfig;
    WDF_FILEOBJECT_CONFIG_INIT(
        &fileConfig,
        EvtFileCreate,
        WDF_NO_EVENT_CALLBACK,
        WDF_NO_EVENT_CALLBACK
    );
    // Allow kernel-mode Thermal Zone IRPs that may arrive without a FileObject
    fileConfig.FileObjectClass |= WdfFileObjectCanBeOptional;

    WDF_OBJECT_ATTRIBUTES fileAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&fileAttrs, HISI0351_FILE_CONTEXT);
    WdfDeviceInitSetFileObjectConfig(deviceInit, &fileConfig, &fileAttrs);

    WDF_OBJECT_ATTRIBUTES deviceAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&deviceAttrs, HISI0351_DEVICE_CONTEXT);

    WDFDEVICE device = NULL;
    NTSTATUS status = WdfDeviceCreate(&deviceInit, &deviceAttrs, &device);
    if (!NT_SUCCESS(status)) {
        Hisi0351LogError("WdfDeviceCreate failed: 0x%08lx\n", status);
        return status;
    }

    HISI0351_DEVICE_CONTEXT *devCtx = Hisi0351GetDeviceContext(device);

    WDF_OBJECT_ATTRIBUTES lockAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
    lockAttrs.ParentObject = device;
    status = WdfWaitLockCreate(&lockAttrs, &devCtx->Lock);
    if (!NT_SUCCESS(status)) {
        Hisi0351LogError("WdfWaitLockCreate failed: 0x%08lx\n", status);
        return status;
    }

    status = WdfDeviceCreateDeviceInterface(
        device,
        &GUID_DEVINTERFACE_PLAT_SCMI,
        NULL
    );
    if (!NT_SUCCESS(status)) {
        Hisi0351LogError("WdfDeviceCreateDeviceInterface(PLAT_SCMI) failed: 0x%08lx\n", status);
        return status;
    }

    // Parallel dispatch so waiting Thermal Zone reads never block admin IOCTLs;
    // all hardware/mailbox transactions serialize cleanly under devCtx->Lock.
    WDF_IO_QUEUE_CONFIG queueConfig;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchParallel);
    queueConfig.PowerManaged = WdfTrue;
    queueConfig.EvtIoDeviceControl = EvtIoDeviceControl;

    WDF_OBJECT_ATTRIBUTES queueAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&queueAttrs);
    queueAttrs.ExecutionLevel = WdfExecutionLevelPassive;

    status = WdfIoQueueCreate(device, &queueConfig, &queueAttrs, NULL);
    if (!NT_SUCCESS(status)) {
        Hisi0351LogError("WdfIoQueueCreate failed: 0x%08lx\n", status);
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
    config.DriverPoolTag = HISI0351_POOL_TAG;

    NTSTATUS status = WdfDriverCreate(
        driverObject,
        registryPath,
        WDF_NO_OBJECT_ATTRIBUTES,
        &config,
        WDF_NO_HANDLE
    );
    if (!NT_SUCCESS(status)) {
        Hisi0351LogError("WdfDriverCreate failed: 0x%08lx\n", status);
    }
    return status;
}
