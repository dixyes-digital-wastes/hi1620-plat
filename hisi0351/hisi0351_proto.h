// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Pure-C Hi1620 IMU mailbox framing, Huawei vendor SCMI protocol parsers,
// CPPC-safe pre-poison/cleanup helpers, and Windows Thermal Zone math for
// hisi0351 (ACPI\HISI0351, MMIO BAR 0x202010000, on-chip SRAM +0x200).

#ifndef HISI0351_PROTO_H
#define HISI0351_PROTO_H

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

// Hi1620 HISI0351 MMIO register offsets (ACPI _CRS BAR base = 0x202010000, 64 KiB)
#define HISI0351_REG_AP_DB_STATUS        0x00u // AP->IMU doorbell status
#define HISI0351_REG_INT_MASK_0          0x04u // Interrupt mask (IMU writes 0xFFFFFF00)
#define HISI0351_REG_AP_DB_SET           0x08u // AP->IMU doorbell set (write 1 rings ch 0)
#define HISI0351_REG_AP_DB_CLR           0x0Cu // AP->IMU doorbell clear (IMU writes bit)
#define HISI0351_REG_INT_MASK_1          0x14u // Interrupt mask 1
#define HISI0351_REG_IMU_ACK_STATUS      0x20u // IMU->AP ACK status (bit 0 = ch0 pending)
#define HISI0351_REG_IMU_ACK             HISI0351_REG_IMU_ACK_STATUS
#define HISI0351_REG_INT_MASK_2          0x24u // Interrupt mask 2
#define HISI0351_REG_IMU_ACK_CLR         0x2Cu // IMU->AP ACK clear (write 1 clears +0x20)

#define HISI0351_DOORBELL_RING_CH0       0x01u

// On-chip mailbox shared SRAM: 8 channels x 64 B starting at BAR + 0x200
#define HISI0351_MBOX_BASE_OFFSET        0x200u
#define HISI0351_MBOX_NUM_CHANNELS       8u
#define HISI0351_MBOX_CHANNEL_SIZE       0x40u // 64 bytes per channel
#define HISI0351_MBOX_TOTAL_SIZE         (HISI0351_MBOX_NUM_CHANNELS * HISI0351_MBOX_CHANNEL_SIZE)
#define HISI0351_MIN_MMIO_SIZE           (HISI0351_MBOX_BASE_OFFSET + HISI0351_MBOX_TOTAL_SIZE)

// Per-channel 64-byte mailbox slot layout (mb = base + 0x200 + ch * 0x40)
// NOTE: Real D920S10 IMU firmware NEVER touches mb + 0x04 (channelStatus) OR
// mb + 0x14 (length); completion is signaled via +0x20 bit 0 (cleared via +0x2C = 1).
#define HISI0351_MBOX_OFF_CHANNEL_STATUS 0x04u
#define HISI0351_MBOX_OFF_LENGTH         0x14u // Untouched by D920S10 IMU; optional on other builds
#define HISI0351_MBOX_OFF_MSG_HEADER     0x18u // (protocolId << 10) | msgId; MUST clear to 0 after xfer for CPPC
#define HISI0351_MBOX_OFF_TX_PAYLOAD     0x1Cu // TX arg0 on request
#define HISI0351_MBOX_OFF_RX_STATUS      0x1Cu // RX status (0 = OK) on response
#define HISI0351_MBOX_OFF_RX_DATA        0x20u // RX data words (+0x20..+0x3C, up to 8 dwords = 32 B)

#define HISI0351_MBOX_MIN_RESP_LEN       8u    // 4 B header + 4 B status
#define HISI0351_MBOX_MAX_MSG_LEN        (HISI0351_MBOX_CHANNEL_SIZE - HISI0351_MBOX_OFF_MSG_HEADER) // 40 B
#define HISI0351_MBOX_MAX_TX_DATA        (HISI0351_MBOX_CHANNEL_SIZE - HISI0351_MBOX_OFF_TX_PAYLOAD) // 36 B
#define HISI0351_MBOX_MAX_RX_DATA        (HISI0351_MBOX_CHANNEL_SIZE - HISI0351_MBOX_OFF_RX_DATA)    // 32 B

// Pre-poison sentinels written BEFORE msgHeader & doorbell ring.
// Completion is signaled by IMU->AP ACK (+0x20 bit 0). If IMU ACKs without writing
// +0x1C (e.g., unsupported msgId 0x81/9 or unsupported protocol on L11), +0x1C stays
// 0xFFFFFFFF and parses cleanly as HISI0351_SCMI_ERR_NOT_SUPPORTED.
#define HISI0351_POISON_LENGTH           0x00000000u
#define HISI0351_POISON_STATUS           0xFFFFFFFFu

// Vendor SCMI message header bitfields: (protocolId << 10) | msgId
#define HISI0351_HDR_MSG_ID_SHIFT        0u
#define HISI0351_HDR_MSG_ID_MASK         0xFFu
#define HISI0351_HDR_PROTOCOL_ID_SHIFT   10u
#define HISI0351_HDR_PROTOCOL_ID_MASK    0xFFu
#define HISI0351_HDR_COMPARE_MASK        0x0003FFFFu

// Verified Huawei Hi1620 IMU vendor protocols (ScmiHandle.c)
#define HISI0351_PROTO_FAN_SPEED         0x80u // S10 only: FanSpeed
#define HISI0351_PROTO_CPU_FREQ          0x81u // S10 & L11: CpuFreq (universal safe liveness probe)
#define HISI0351_PROTO_GET_TEMP          0x82u // S10 only: GetTemp
#define HISI0351_PROTO_VENDOR_83         0x83u // Read-safe vendor protocol
#define HISI0351_PROTO_EFUSE             0x84u // BLOCKED: EfuseHandler (NEVER allow in RAW_XFER!)
#define HISI0351_PROTO_VENDOR_85         0x85u // Read-safe vendor protocol
#define HISI0351_PROTO_SAVE_EFUSE        0xC5u // BLOCKED: SaveEfuseHandler (NEVER allow in RAW_XFER!)

// Vendor protocol message IDs
#define HISI0351_FAN_MSG_GET_ALL         0x04u // out[+0x20..+0x28] low 16 bits = FAN0..FAN2 RPM
#define HISI0351_CPUFREQ_MSG_GET         0x03u // out[+0x20] = CPU frequency
#define HISI0351_TEMP_MSG_CPU            0x03u // out[+0x20] u16 C = CPU temperature
#define HISI0351_TEMP_MSG_DIMM           0x04u // out[+0x20..+0x2C] DIMM0..3 C, out[+0x30] DIMM_AVG C
#define HISI0351_TEMP_MSG_CHASSIS_LOCAL  0x05u // out[+0x20] I2C 0x4C reg 0 C
#define HISI0351_TEMP_MSG_CHASSIS_REMOTE 0x06u // out[+0x20] I2C 0x4C reg 1 C

// Synthetic sensor descriptor constants
#define HISI0351_NAME_MAX_LEN            16u
#define HISI0351_SENSOR_TYPE_DEGREES_C   2u    // ARM SCMI Degrees C
#define HISI0351_SENSOR_TYPE_RPM         25u   // ARM SCMI Revolutions/min
#define HISI0351_DIMM_COUNT              4u
#define HISI0351_FAN_COUNT               3u
#define HISI0351_TEMP_SENSOR_COUNT       8u
#define HISI0351_MAX_SYNTHETIC_SENSORS   (HISI0351_TEMP_SENSOR_COUNT + HISI0351_FAN_COUNT)

// ARM SCMI status codes
#define HISI0351_SCMI_SUCCESS            0
#define HISI0351_SCMI_ERR_NOT_SUPPORTED  (-1)
#define HISI0351_SCMI_ERR_INVALID_PARAMS (-2)
#define HISI0351_SCMI_ERR_DENIED         (-3)
#define HISI0351_SCMI_ERR_NOT_FOUND      (-4)
#define HISI0351_SCMI_ERR_OUT_OF_RANGE   (-5)
#define HISI0351_SCMI_ERR_BUSY           (-6)
#define HISI0351_SCMI_ERR_COMMS_ERROR    (-7)
#define HISI0351_SCMI_ERR_GENERIC_ERROR  (-8)
#define HISI0351_SCMI_ERR_HARDWARE_ERROR (-9)
#define HISI0351_SCMI_ERR_PROTOCOL_ERROR (-10)
#define HISI0351_SCMI_ERR_IN_USE         (-11)
#define HISI0351_SCMI_ERR_PARTIAL_ERROR  (-12)

// Windows Thermal Zone tenths-of-Kelvin safe clamp bounds (-73.15 C .. +176.85 C)
#define HISI0351_THERMAL_K10_MIN         2000u
#define HISI0351_THERMAL_K10_MAX         4500u
#define HISI0351_THERMAL_MILLIC_MIN      (-73150LL)
#define HISI0351_THERMAL_MILLIC_MAX      176850LL
#define HISI0351_KELVIN_OFFSET_MILLIC    273150LL

// Portable NTSTATUS mapping constants (use WDK macros directly when present)
#ifdef STATUS_SUCCESS
#define HISI0351_NTSTATUS_SUCCESS           ((int32_t)STATUS_SUCCESS)
#define HISI0351_NTSTATUS_NOT_SUPPORTED     ((int32_t)STATUS_NOT_SUPPORTED)
#define HISI0351_NTSTATUS_INVALID_PARAMETER ((int32_t)STATUS_INVALID_PARAMETER)
#define HISI0351_NTSTATUS_ACCESS_DENIED     ((int32_t)STATUS_ACCESS_DENIED)
#define HISI0351_NTSTATUS_NOT_FOUND         ((int32_t)STATUS_NOT_FOUND)
#define HISI0351_NTSTATUS_DEVICE_BUSY       ((int32_t)STATUS_DEVICE_BUSY)
#define HISI0351_NTSTATUS_IO_DEVICE_ERROR   ((int32_t)STATUS_IO_DEVICE_ERROR)
#define HISI0351_NTSTATUS_UNSUCCESSFUL      ((int32_t)STATUS_UNSUCCESSFUL)
#define HISI0351_NTSTATUS_DATA_ERROR        ((int32_t)STATUS_DATA_ERROR)
#define HISI0351_NTSTATUS_SHARING_VIOLATION ((int32_t)STATUS_SHARING_VIOLATION)
#else
#define HISI0351_NTSTATUS_SUCCESS           ((int32_t)0x00000000u)
#define HISI0351_NTSTATUS_NOT_SUPPORTED     ((int32_t)0xC00000BBu)
#define HISI0351_NTSTATUS_INVALID_PARAMETER ((int32_t)0xC000000Du)
#define HISI0351_NTSTATUS_ACCESS_DENIED     ((int32_t)0xC0000022u)
#define HISI0351_NTSTATUS_NOT_FOUND         ((int32_t)0xC0000225u)
#define HISI0351_NTSTATUS_DEVICE_BUSY       ((int32_t)0x80000011u)
#define HISI0351_NTSTATUS_IO_DEVICE_ERROR   ((int32_t)0xC0000185u)
#define HISI0351_NTSTATUS_UNSUCCESSFUL      ((int32_t)0xC0000001u)
#define HISI0351_NTSTATUS_DATA_ERROR        ((int32_t)0xC000003Eu)
#define HISI0351_NTSTATUS_SHARING_VIOLATION ((int32_t)0xC0000043u)
#endif

typedef enum _Hisi0351ParseResult {
    HISI0351_PARSE_OK = 0,
    HISI0351_PARSE_ERR_INVALID_ARG,
    HISI0351_PARSE_ERR_NO_RESPONSE,
    HISI0351_PARSE_ERR_BAD_LENGTH,
    HISI0351_PARSE_ERR_HEADER_MISMATCH,
    HISI0351_PARSE_ERR_BUFFER_TOO_SMALL
} Hisi0351ParseResult;

static inline uint32_t Hisi0351ReadLe32(const uint8_t *buf) {
    return ((uint32_t)buf[0]) |
           ((uint32_t)buf[1] << 8) |
           ((uint32_t)buf[2] << 16) |
           ((uint32_t)buf[3] << 24);
}

static inline void Hisi0351WriteLe32(uint8_t *buf, uint32_t val) {
    buf[0] = (uint8_t)(val & 0xFFu);
    buf[1] = (uint8_t)((val >> 8) & 0xFFu);
    buf[2] = (uint8_t)((val >> 16) & 0xFFu);
    buf[3] = (uint8_t)((val >> 24) & 0xFFu);
}

static inline uint32_t Hisi0351MboxChannelOffset(uint32_t channel) {
    return HISI0351_MBOX_BASE_OFFSET + channel * HISI0351_MBOX_CHANNEL_SIZE;
}

static inline uint32_t Hisi0351BuildVendorHeader(
    uint8_t protocolId,
    uint8_t msgId
) {
    return (((uint32_t)protocolId & HISI0351_HDR_PROTOCOL_ID_MASK) << HISI0351_HDR_PROTOCOL_ID_SHIFT) |
           (((uint32_t)msgId & HISI0351_HDR_MSG_ID_MASK) << HISI0351_HDR_MSG_ID_SHIFT);
}

static inline void Hisi0351UnpackVendorHeader(
    uint32_t rawHeader,
    uint8_t *outProtocolId,
    uint8_t *outMsgId
) {
    if (outProtocolId != NULL) {
        *outProtocolId = (uint8_t)((rawHeader >> HISI0351_HDR_PROTOCOL_ID_SHIFT) & HISI0351_HDR_PROTOCOL_ID_MASK);
    }
    if (outMsgId != NULL) {
        *outMsgId = (uint8_t)((rawHeader >> HISI0351_HDR_MSG_ID_SHIFT) & HISI0351_HDR_MSG_ID_MASK);
    }
}

static inline bool Hisi0351IsEfuseProtocol(uint8_t protocolId) {
    return (protocolId == HISI0351_PROTO_EFUSE) ||
           (protocolId == HISI0351_PROTO_SAVE_EFUSE);
}

// Strict safety allowlist for IOCTL_PLAT_SCMI_RAW_XFER:
// - Strictly rejects eFuse handlers 0x84 (EfuseHandler) and 0xC5 (SaveEfuseHandler).
// - Rejects 0x00, 0x10 (BASE) and unknown protocols so CPPC fallthrough is never triggered.
// - Permits only the read-safe Huawei vendor protocol set: 0x80..0x83, 0x85.
static inline bool Hisi0351IsProtocolAllowedRaw(uint8_t protocolId) {
    if (Hisi0351IsEfuseProtocol(protocolId)) {
        return false;
    }
    switch (protocolId) {
    case HISI0351_PROTO_FAN_SPEED:
    case HISI0351_PROTO_CPU_FREQ:
    case HISI0351_PROTO_GET_TEMP:
    case HISI0351_PROTO_VENDOR_83:
    case HISI0351_PROTO_VENDOR_85:
        return true;
    default:
        return false;
    }
}

static inline int32_t Hisi0351StatusToNtStatus(int32_t scmiStatus) {
    switch (scmiStatus) {
    case HISI0351_SCMI_SUCCESS:
        return HISI0351_NTSTATUS_SUCCESS;
    case HISI0351_SCMI_ERR_NOT_SUPPORTED:
        return HISI0351_NTSTATUS_NOT_SUPPORTED;
    case HISI0351_SCMI_ERR_INVALID_PARAMS:
    case HISI0351_SCMI_ERR_OUT_OF_RANGE:
        return HISI0351_NTSTATUS_INVALID_PARAMETER;
    case HISI0351_SCMI_ERR_DENIED:
        return HISI0351_NTSTATUS_ACCESS_DENIED;
    case HISI0351_SCMI_ERR_NOT_FOUND:
        return HISI0351_NTSTATUS_NOT_FOUND;
    case HISI0351_SCMI_ERR_BUSY:
        return HISI0351_NTSTATUS_DEVICE_BUSY;
    case HISI0351_SCMI_ERR_COMMS_ERROR:
    case HISI0351_SCMI_ERR_HARDWARE_ERROR:
        return HISI0351_NTSTATUS_IO_DEVICE_ERROR;
    case HISI0351_SCMI_ERR_PROTOCOL_ERROR:
    case HISI0351_SCMI_ERR_PARTIAL_ERROR:
        return HISI0351_NTSTATUS_DATA_ERROR;
    case HISI0351_SCMI_ERR_IN_USE:
        return HISI0351_NTSTATUS_SHARING_VIOLATION;
    case HISI0351_SCMI_ERR_GENERIC_ERROR:
    default:
        return HISI0351_NTSTATUS_UNSUCCESSFUL;
    }
}

// Prepares a 64-byte on-chip mailbox slot with pre-poisoned length (+0x14 = 0)
// and status (+0x1C = 0xFFFFFFFF when txPayloadLen == 0), leaving +0x00..+0x13
// (including channelStatus at +0x04) completely untouched.
static inline bool Hisi0351MboxPrepareTx(
    uint8_t *slotBuf,
    size_t   slotCap,
    uint8_t  protocolId,
    uint8_t  msgId,
    const uint8_t *txPayload,
    size_t   txPayloadLen,
    uint32_t *outHeader
) {
    if (slotBuf == NULL || slotCap < HISI0351_MBOX_CHANNEL_SIZE) {
        return false;
    }
    if (txPayloadLen > HISI0351_MBOX_MAX_TX_DATA) {
        return false;
    }
    if (txPayloadLen > 0u && txPayload == NULL) {
        return false;
    }

    uint32_t header = Hisi0351BuildVendorHeader(protocolId, msgId);

    // Pre-poison length = 0 before writing header
    Hisi0351WriteLe32(slotBuf + HISI0351_MBOX_OFF_LENGTH, HISI0351_POISON_LENGTH);
    Hisi0351WriteLe32(slotBuf + HISI0351_MBOX_OFF_MSG_HEADER, header);

    // Zero data words +0x20..+0x3F so stale bytes cannot leak into shorter replies
    for (size_t off = HISI0351_MBOX_OFF_RX_DATA; off < HISI0351_MBOX_CHANNEL_SIZE; off++) {
        slotBuf[off] = 0u;
    }

    if (txPayloadLen == 0u) {
        // Pre-poison status word +0x1C = 0xFFFFFFFF
        Hisi0351WriteLe32(slotBuf + HISI0351_MBOX_OFF_RX_STATUS, HISI0351_POISON_STATUS);
    } else {
        Hisi0351WriteLe32(slotBuf + HISI0351_MBOX_OFF_TX_PAYLOAD, 0u);
        for (size_t i = 0u; i < txPayloadLen; i++) {
            slotBuf[HISI0351_MBOX_OFF_TX_PAYLOAD + i] = txPayload[i];
        }
    }

    if (outHeader != NULL) {
        *outHeader = header;
    }
    return true;
}

static inline bool Hisi0351AckIsSet(uint32_t ackStatusReg) {
    return (ackStatusReg & HISI0351_DOORBELL_RING_CH0) != 0u;
}

// CRITICAL CPPC COEXISTENCE: Clear msgHeader (+0x18 = 0) after every transaction
// so subsequent native Windows CPPC doorbells on +0x08 fall through to CppcTask-monitor.
static inline void Hisi0351MboxClearHeader(
    uint8_t *slotBuf,
    size_t   slotCap
) {
    if (slotBuf == NULL || slotCap < (HISI0351_MBOX_OFF_MSG_HEADER + 4u)) {
        return;
    }
    Hisi0351WriteLe32(slotBuf + HISI0351_MBOX_OFF_MSG_HEADER, 0u);
}

static inline Hisi0351ParseResult Hisi0351MboxParseResponse(
    const uint8_t *slotBuf,
    size_t   slotCap,
    uint32_t expectedHeader,
    bool     ackReceived,
    bool     txHadPayload,
    size_t   expectedDataLen,
    int32_t *outScmiStatus,
    uint8_t *outRxData,
    size_t   outRxCap,
    size_t  *outRxLen
) {
    if (slotBuf == NULL || outScmiStatus == NULL || outRxLen == NULL) {
        return HISI0351_PARSE_ERR_INVALID_ARG;
    }
    if (slotCap < HISI0351_MBOX_CHANNEL_SIZE || expectedDataLen > HISI0351_MBOX_MAX_RX_DATA) {
        return HISI0351_PARSE_ERR_INVALID_ARG;
    }
    if (!ackReceived) {
        return HISI0351_PARSE_ERR_NO_RESPONSE;
    }

    uint32_t gotHeader = Hisi0351ReadLe32(slotBuf + HISI0351_MBOX_OFF_MSG_HEADER);
    if ((gotHeader & HISI0351_HDR_COMPARE_MASK) != (expectedHeader & HISI0351_HDR_COMPARE_MASK)) {
        return HISI0351_PARSE_ERR_HEADER_MISMATCH;
    }

    uint32_t statusWord = Hisi0351ReadLe32(slotBuf + HISI0351_MBOX_OFF_RX_STATUS);
    if (!txHadPayload && statusWord == HISI0351_POISON_STATUS) {
        *outScmiStatus = HISI0351_SCMI_ERR_NOT_SUPPORTED;
        *outRxLen = 0u;
        return HISI0351_PARSE_OK;
    }

    uint32_t lenWord = Hisi0351ReadLe32(slotBuf + HISI0351_MBOX_OFF_LENGTH);
    size_t dataLen = 0u;
    if (lenWord != HISI0351_POISON_LENGTH) {
        if (lenWord < HISI0351_MBOX_MIN_RESP_LEN || lenWord > HISI0351_MBOX_MAX_MSG_LEN) {
            return HISI0351_PARSE_ERR_BAD_LENGTH;
        }
        dataLen = (size_t)lenWord - HISI0351_MBOX_MIN_RESP_LEN;
    } else if (expectedDataLen > 0u) {
        dataLen = expectedDataLen;
    } else if (outRxData != NULL && outRxCap > 0u) {
        dataLen = (outRxCap < HISI0351_MBOX_MAX_RX_DATA) ? outRxCap : HISI0351_MBOX_MAX_RX_DATA;
    } else if (outRxCap > 0u) {
        return HISI0351_PARSE_ERR_INVALID_ARG;
    }

    if (dataLen > 0u) {
        if (outRxData == NULL || dataLen > outRxCap) {
            return HISI0351_PARSE_ERR_BUFFER_TOO_SMALL;
        }
        for (size_t i = 0u; i < dataLen; i++) {
            outRxData[i] = slotBuf[HISI0351_MBOX_OFF_RX_DATA + i];
        }
    }

    *outScmiStatus = (int32_t)statusWord;
    *outRxLen = dataLen;
    return HISI0351_PARSE_OK;
}

// 0x81 / msgId=3: Get CPU Frequency -> out[+0x20] u32
static inline bool Hisi0351ParseCpuFreq(
    const uint8_t *rxData,
    size_t   rxLen,
    uint32_t *outFreq
) {
    if (rxData == NULL || rxLen < 4u || outFreq == NULL) {
        return false;
    }
    *outFreq = Hisi0351ReadLe32(rxData);
    return true;
}

// 0x82 / msgId=3: Get CPU Temperature -> out[+0x20] u16 degrees C
static inline bool Hisi0351ParseCpuTemp(
    const uint8_t *rxData,
    size_t   rxLen,
    int32_t *outTempC
) {
    if (rxData == NULL || rxLen < 4u || outTempC == NULL) {
        return false;
    }
    uint32_t raw = Hisi0351ReadLe32(rxData);
    *outTempC = (int32_t)(uint16_t)(raw & 0xFFFFu);
    return true;
}

// 0x82 / msgId=4: Get DIMM Temperatures -> out[+0x20..+0x2C] DIMM0..3 C, out[+0x30] DIMM_AVG C
static inline bool Hisi0351ParseDimmTemps(
    const uint8_t *rxData,
    size_t   rxLen,
    int32_t  outDimmC[HISI0351_DIMM_COUNT],
    int32_t *outAvgC
) {
    if (rxData == NULL || rxLen < 20u || outDimmC == NULL || outAvgC == NULL) {
        return false;
    }
    for (size_t i = 0u; i < HISI0351_DIMM_COUNT; i++) {
        outDimmC[i] = (int32_t)Hisi0351ReadLe32(rxData + i * 4u);
    }
    *outAvgC = (int32_t)Hisi0351ReadLe32(rxData + 16u);
    return true;
}

// 0x82 / msgId=5 (local) & msgId=6 (remote): Chassis I2C 0x4C temp -> out[+0x20] C
static inline bool Hisi0351ParseChassisTemp(
    const uint8_t *rxData,
    size_t   rxLen,
    int32_t *outTempC
) {
    if (rxData == NULL || rxLen < 4u || outTempC == NULL) {
        return false;
    }
    *outTempC = (int32_t)Hisi0351ReadLe32(rxData);
    return true;
}

// 0x80 / msgId=4: Get all 3 fan speeds -> out[+0x20..+0x28] low 16 bits = RPM
static inline bool Hisi0351ParseFanAll(
    const uint8_t *rxData,
    size_t   rxLen,
    uint16_t outRpm[HISI0351_FAN_COUNT]
) {
    if (rxData == NULL || rxLen < 12u || outRpm == NULL) {
        return false;
    }
    for (size_t i = 0u; i < HISI0351_FAN_COUNT; i++) {
        uint32_t raw = Hisi0351ReadLe32(rxData + i * 4u);
        outRpm[i] = (uint16_t)(raw & 0xFFFFu);
    }
    return true;
}

static inline int64_t Hisi0351ScaleToMilli(int64_t rawValue, int8_t exponent) {
    if (rawValue == 0) {
        return 0;
    }

    int32_t effExp = (int32_t)exponent + 3;
    if (effExp == 0) {
        return rawValue;
    }

    if (effExp > 0) {
        int64_t acc = rawValue;
        for (int32_t i = 0; i < effExp; i++) {
            if (acc > INT64_MAX / 10) {
                return INT64_MAX;
            }
            if (acc < INT64_MIN / 10) {
                return INT64_MIN;
            }
            acc *= 10;
        }
        return acc;
    }

    int32_t shift = -effExp;
    if (shift >= 19) {
        return 0;
    }

    int64_t divisor = 1;
    for (int32_t i = 0; i < shift; i++) {
        divisor *= 10;
    }

    int64_t quot = rawValue / divisor;
    int64_t rem = rawValue % divisor;
    int64_t half = divisor / 2;

    if (rem >= half) {
        quot += 1;
    } else if (rem <= -half) {
        quot -= 1;
    }
    return quot;
}

static inline uint32_t Hisi0351MilliCelsiusToDeciKelvin(int64_t tempMilliC) {
    if (tempMilliC <= HISI0351_THERMAL_MILLIC_MIN) {
        return HISI0351_THERMAL_K10_MIN;
    }
    if (tempMilliC >= HISI0351_THERMAL_MILLIC_MAX) {
        return HISI0351_THERMAL_K10_MAX;
    }
    uint32_t tempK10 = (uint32_t)((tempMilliC + HISI0351_KELVIN_OFFSET_MILLIC) / 100LL);
    if (tempK10 < HISI0351_THERMAL_K10_MIN) {
        return HISI0351_THERMAL_K10_MIN;
    }
    if (tempK10 > HISI0351_THERMAL_K10_MAX) {
        return HISI0351_THERMAL_K10_MAX;
    }
    return tempK10;
}

#endif /* HISI0351_PROTO_H */
