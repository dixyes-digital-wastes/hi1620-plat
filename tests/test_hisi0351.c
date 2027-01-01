// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Unit tests for hisi0351/hisi0351_proto.h (Hi1620 IMU on-chip mailbox framing,
// +0x20/+0x2C ACK handshake, real D920S10 hardware captures where mb+0x14 stays 0,
// Huawei vendor protocol parsers, eFuse 0x84/0xC5 safety blocklist, unsupported
// msgId/L11 poison detection, CPPC coexistence cleanup, and Thermal Zone math).

#include "test_framework.h"
#include "../hisi0351/hisi0351_proto.h"
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winioctl.h>
#endif
#include "plat_scmi_ioctl.h"

static void WriteLe32(uint8_t *dst, uint32_t val) {
    Hisi0351WriteLe32(dst, val);
}

static void TestVendorHeaderBuildAndUnpack(void) {
    uint32_t hFreq = Hisi0351BuildVendorHeader(HISI0351_PROTO_CPU_FREQ, HISI0351_CPUFREQ_MSG_GET);
    ASSERT_EQ(hFreq, ((uint32_t)0x81u << 10) | 0x03u);

    uint32_t hTemp = Hisi0351BuildVendorHeader(HISI0351_PROTO_GET_TEMP, HISI0351_TEMP_MSG_DIMM);
    ASSERT_EQ(hTemp, ((uint32_t)0x82u << 10) | 0x04u);

    uint32_t hFan = Hisi0351BuildVendorHeader(HISI0351_PROTO_FAN_SPEED, HISI0351_FAN_MSG_GET_ALL);
    ASSERT_EQ(hFan, ((uint32_t)0x80u << 10) | 0x04u);

    uint8_t proto = 0u;
    uint8_t msg = 0u;
    Hisi0351UnpackVendorHeader(hTemp, &proto, &msg);
    ASSERT_EQ(proto, HISI0351_PROTO_GET_TEMP);
    ASSERT_EQ(msg, HISI0351_TEMP_MSG_DIMM);

    uint32_t hMax = Hisi0351BuildVendorHeader(0xFFu, 0xFFu);
    ASSERT_EQ(hMax, (0xFFu << 10) | 0xFFu);
    Hisi0351UnpackVendorHeader(hMax, &proto, NULL);
    ASSERT_EQ(proto, 0xFFu);
    Hisi0351UnpackVendorHeader(hMax, NULL, &msg);
    ASSERT_EQ(msg, 0xFFu);
}

static void TestRawProtocolAllowlistAndEfuseBlocklist(void) {
    // Strictly block eFuse handlers (0x84 EfuseHandler, 0xC5 SaveEfuseHandler)
    ASSERT_TRUE(Hisi0351IsEfuseProtocol(0x84u));
    ASSERT_TRUE(Hisi0351IsEfuseProtocol(0xC5u));
    ASSERT_FALSE(Hisi0351IsProtocolAllowedRaw(0x84u));
    ASSERT_FALSE(Hisi0351IsProtocolAllowedRaw(0xC5u));

    // Reject 0x00 and 0x10 BASE (must never trigger CPPC fallthrough!)
    ASSERT_FALSE(Hisi0351IsProtocolAllowedRaw(0x00u));
    ASSERT_FALSE(Hisi0351IsProtocolAllowedRaw(0x10u));
    ASSERT_FALSE(Hisi0351IsProtocolAllowedRaw(0x15u));

    // Allow read-safe Huawei vendor protocol set: 0x80..0x83, 0x85
    ASSERT_TRUE(Hisi0351IsProtocolAllowedRaw(0x80u));
    ASSERT_TRUE(Hisi0351IsProtocolAllowedRaw(0x81u));
    ASSERT_TRUE(Hisi0351IsProtocolAllowedRaw(0x82u));
    ASSERT_TRUE(Hisi0351IsProtocolAllowedRaw(0x83u));
    ASSERT_TRUE(Hisi0351IsProtocolAllowedRaw(0x85u));

    // Exhaustive check across all 256 protocol IDs: exactly 5 allowed
    uint32_t allowedCount = 0u;
    for (uint32_t p = 0u; p <= 0xFFu; p++) {
        uint8_t proto = (uint8_t)p;
        bool expected = (proto == 0x80u || proto == 0x81u || proto == 0x82u ||
                         proto == 0x83u || proto == 0x85u);
        ASSERT_EQ(Hisi0351IsProtocolAllowedRaw(proto), expected);
        if (expected) {
            allowedCount++;
        }
    }
    ASSERT_EQ(allowedCount, 5u);
}

static void TestMboxLayoutAckAndChannelOffsets(void) {
    ASSERT_EQ(HISI0351_REG_AP_DB_STATUS, 0x00u);
    ASSERT_EQ(HISI0351_REG_INT_MASK_0, 0x04u);
    ASSERT_EQ(HISI0351_REG_AP_DB_SET, 0x08u);
    ASSERT_EQ(HISI0351_REG_AP_DB_CLR, 0x0Cu);
    ASSERT_EQ(HISI0351_REG_INT_MASK_1, 0x14u);
    ASSERT_EQ(HISI0351_REG_IMU_ACK_STATUS, 0x20u);
    ASSERT_EQ(HISI0351_REG_IMU_ACK, 0x20u);
    ASSERT_EQ(HISI0351_REG_INT_MASK_2, 0x24u);
    ASSERT_EQ(HISI0351_REG_IMU_ACK_CLR, 0x2Cu);

    ASSERT_FALSE(Hisi0351AckIsSet(0x00000000u));
    ASSERT_FALSE(Hisi0351AckIsSet(0x000000FEu));
    ASSERT_TRUE(Hisi0351AckIsSet(0x00000001u));
    ASSERT_TRUE(Hisi0351AckIsSet(0x000000FFu));

    ASSERT_EQ(HISI0351_MBOX_BASE_OFFSET, 0x200u);
    ASSERT_EQ(HISI0351_MBOX_CHANNEL_SIZE, 0x40u);
    ASSERT_EQ(HISI0351_MBOX_NUM_CHANNELS, 8u);
    ASSERT_EQ(HISI0351_MBOX_TOTAL_SIZE, 0x200u);
    ASSERT_EQ(HISI0351_MIN_MMIO_SIZE, 0x400u);

    ASSERT_EQ(Hisi0351MboxChannelOffset(0u), 0x200u);
    ASSERT_EQ(Hisi0351MboxChannelOffset(1u), 0x240u);
    ASSERT_EQ(Hisi0351MboxChannelOffset(7u), 0x3C0u);

    ASSERT_EQ(HISI0351_MBOX_MAX_TX_DATA, 36u);
    ASSERT_EQ(HISI0351_MBOX_MAX_RX_DATA, 32u);
    ASSERT_EQ(HISI0351_MBOX_MAX_MSG_LEN, 40u);
}

static void TestMboxPrepareTxAndUnsupportedPoisonHandling(void) {
    uint8_t slot[HISI0351_MBOX_CHANNEL_SIZE];
    memset(slot, 0xAA, sizeof(slot));

    uint32_t expectedHdr = 0u;
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot),
        HISI0351_PROTO_CPU_FREQ, 0x09u, // Live capture: 0x81/9 invalid msgId
        NULL, 0u, &expectedHdr
    ));

    // +0x00..+0x13 (including +0x04 channelStatus) MUST remain untouched
    ASSERT_EQ(Hisi0351ReadLe32(slot + 0x00u), 0xAAAAAAAAu);
    ASSERT_EQ(Hisi0351ReadLe32(slot + HISI0351_MBOX_OFF_CHANNEL_STATUS), 0xAAAAAAAAu);
    ASSERT_EQ(Hisi0351ReadLe32(slot + 0x10u), 0xAAAAAAAAu);

    // Pre-poisoned length (+0x14 = 0), header (+0x18), poisoned status (+0x1C = 0xFFFFFFFF), zeroed data
    ASSERT_EQ(Hisi0351ReadLe32(slot + HISI0351_MBOX_OFF_LENGTH), HISI0351_POISON_LENGTH);
    ASSERT_EQ(Hisi0351ReadLe32(slot + HISI0351_MBOX_OFF_MSG_HEADER), expectedHdr);
    ASSERT_EQ(Hisi0351ReadLe32(slot + HISI0351_MBOX_OFF_RX_STATUS), HISI0351_POISON_STATUS);
    for (size_t off = HISI0351_MBOX_OFF_RX_DATA; off < sizeof(slot); off += 4u) {
        ASSERT_EQ(Hisi0351ReadLe32(slot + off), 0u);
    }

    int32_t scmiStatus = 0;
    uint8_t rx[HISI0351_MBOX_MAX_RX_DATA];
    size_t rxLen = 99u;

    // Timeout (ackReceived == false) -> HISI0351_PARSE_ERR_NO_RESPONSE
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, false, false, 4u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_ERR_NO_RESPONSE);

    // Live D920S10 capture (0x81/9 invalid msgId) & L11 unsupported protocol:
    // IMU ACKs (+0x20 == 1) while leaving +0x21C == 0xFFFFFFFF untouched!
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 4u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_I64_EQ(scmiStatus, HISI0351_SCMI_ERR_NOT_SUPPORTED);
    ASSERT_EQ(rxLen, 0u);

    // TX with request arg 0 at +0x1C
    uint8_t txArg[4] = { 0x02u, 0x00u, 0x00u, 0x00u };
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot),
        HISI0351_PROTO_VENDOR_83, 0x01u,
        txArg, sizeof(txArg), &expectedHdr
    ));
    ASSERT_EQ(Hisi0351ReadLe32(slot + HISI0351_MBOX_OFF_LENGTH), 0u);
    ASSERT_EQ(Hisi0351ReadLe32(slot + HISI0351_MBOX_OFF_TX_PAYLOAD), 2u);

    // Boundary checks on PrepareTx
    uint8_t maxTx[HISI0351_MBOX_MAX_TX_DATA];
    memset(maxTx, 0x5Au, sizeof(maxTx));
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_VENDOR_83, 0x01u, maxTx, sizeof(maxTx), &expectedHdr
    ));
    ASSERT_FALSE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_VENDOR_83, 0x01u, maxTx, sizeof(maxTx) + 1u, &expectedHdr
    ));
    ASSERT_FALSE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_VENDOR_83, 0x01u, NULL, 4u, &expectedHdr
    ));
    ASSERT_FALSE(Hisi0351MboxPrepareTx(
        slot, HISI0351_MBOX_CHANNEL_SIZE - 1u, HISI0351_PROTO_CPU_FREQ, 0x03u, NULL, 0u, &expectedHdr
    ));
}

static void TestRealD920S10HardwareCapturesLenZero(void) {
    uint8_t slot[HISI0351_MBOX_CHANNEL_SIZE];
    uint8_t rx[HISI0351_MBOX_MAX_RX_DATA];
    size_t rxLen = 0u;
    int32_t scmiStatus = -1;
    uint32_t hdr = 0u;

    // 1. Live 0x81/3 (CPU Freq): +0x214 stays 0, +0x21C=0, +0x220=0x00000a28 (2600 MHz), +0x20=1
    memset(slot, 0xBB, sizeof(slot));
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_CPU_FREQ, HISI0351_CPUFREQ_MSG_GET, NULL, 0u, &hdr
    ));
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, 0u);
    WriteLe32(slot + 0x20u, 0x00000A28u);
    ASSERT_EQ(Hisi0351ReadLe32(slot + HISI0351_MBOX_OFF_LENGTH), 0u);

    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), hdr, true, false, 4u, &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_I64_EQ(scmiStatus, 0);
    ASSERT_EQ(rxLen, 4u);
    uint32_t cpuFreq = 0u;
    ASSERT_TRUE(Hisi0351ParseCpuFreq(rx, rxLen, &cpuFreq));
    ASSERT_EQ(cpuFreq, 2600u);

    // 2. Live 0x82/3 (CPU Temp): +0x214 stays 0, +0x21C=0, +0x220=0x00000028 (40 C)
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_GET_TEMP, HISI0351_TEMP_MSG_CPU, NULL, 0u, &hdr
    ));
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, 0u);
    WriteLe32(slot + 0x20u, 0x00000028u);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), hdr, true, false, 4u, &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_I64_EQ(scmiStatus, 0);
    ASSERT_EQ(rxLen, 4u);
    int32_t cpuTempC = 0;
    ASSERT_TRUE(Hisi0351ParseCpuTemp(rx, rxLen, &cpuTempC));
    ASSERT_I64_EQ(cpuTempC, 40);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin((int64_t)cpuTempC * 1000LL), 3131u);

    // 3. Live 0x82/5 (Chassis Local): +0x214 stays 0, +0x21C=0, +0x220=0x00000024 (36 C)
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_GET_TEMP, HISI0351_TEMP_MSG_CHASSIS_LOCAL, NULL, 0u, &hdr
    ));
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, 0u);
    WriteLe32(slot + 0x20u, 0x00000024u);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), hdr, true, false, 4u, &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_EQ(rxLen, 4u);
    int32_t chassisTempC = 0;
    ASSERT_TRUE(Hisi0351ParseChassisTemp(rx, rxLen, &chassisTempC));
    ASSERT_I64_EQ(chassisTempC, 36);

    // 4. Live 0x82/6 (Chassis Remote): +0x214 stays 0, +0x21C=0, +0x220=0x00000027 (39 C)
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_GET_TEMP, HISI0351_TEMP_MSG_CHASSIS_REMOTE, NULL, 0u, &hdr
    ));
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, 0u);
    WriteLe32(slot + 0x20u, 0x00000027u);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), hdr, true, false, 4u, &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_EQ(rxLen, 4u);
    ASSERT_TRUE(Hisi0351ParseChassisTemp(rx, rxLen, &chassisTempC));
    ASSERT_I64_EQ(chassisTempC, 39);

    // 5. Live 0x80/4 (Fan RPM): +0x214 stays 0, +0x21C=0, +0x220=0, +0x224=0x384 (900 RPM), +0x228=0
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_FAN_SPEED, HISI0351_FAN_MSG_GET_ALL, NULL, 0u, &hdr
    ));
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, 0u);
    WriteLe32(slot + 0x20u, 0u);
    WriteLe32(slot + 0x24u, 0x00000384u);
    WriteLe32(slot + 0x28u, 0u);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), hdr, true, false, 12u, &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_EQ(rxLen, 12u);
    uint16_t rpm[HISI0351_FAN_COUNT] = { 1u, 1u, 1u };
    ASSERT_TRUE(Hisi0351ParseFanAll(rx, rxLen, rpm));
    ASSERT_EQ(rpm[0], 0u);
    ASSERT_EQ(rpm[1], 900u);
    ASSERT_EQ(rpm[2], 0u);

    // CRITICAL CPPC COEXISTENCE: clearing msgHeader sets [+0x18] = 0
    Hisi0351MboxClearHeader(slot, sizeof(slot));
    ASSERT_EQ(Hisi0351ReadLe32(slot + HISI0351_MBOX_OFF_MSG_HEADER), 0u);
}

static void TestMboxFirmwareLengthAndRawXferAutoLength(void) {
    uint8_t slot[HISI0351_MBOX_CHANNEL_SIZE];
    memset(slot, 0xCC, sizeof(slot));

    uint32_t expectedHdr = 0u;
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot),
        HISI0351_PROTO_CPU_FREQ, HISI0351_CPUFREQ_MSG_GET,
        NULL, 0u, &expectedHdr
    ));

    // Case A: RAW_XFER (expectedDataLen == 0) with real IMU lenWord == 0 -> returns full 32 B slot
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, 0u);
    WriteLe32(slot + 0x20u, 0x00000A28u);
    WriteLe32(slot + 0x3Cu, 0x12345678u);

    int32_t scmiStatus = -1;
    uint8_t rx[HISI0351_MBOX_MAX_RX_DATA];
    size_t rxLen = 0u;
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_I64_EQ(scmiStatus, 0);
    ASSERT_EQ(rxLen, 32u);
    ASSERT_EQ(Hisi0351ReadLe32(rx + 0u), 0x00000A28u);
    ASSERT_EQ(Hisi0351ReadLe32(rx + 28u), 0x12345678u);

    // RAW_XFER with smaller caller cap (16 B) clamps cleanly to 16 B
    uint8_t smallRx[16];
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, smallRx, sizeof(smallRx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_EQ(rxLen, 16u);
    ASSERT_EQ(Hisi0351ReadLe32(smallRx), 0x00000A28u);

    // RAW_XFER with NULL outRxData and outRxCap == 0 returns rxLen == 0 cleanly
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, NULL, 0u, &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_EQ(rxLen, 0u);

    // Case B: Firmware DOES write non-zero length byte (+0x14 = 0x0C -> 4 B data)
    slot[HISI0351_MBOX_OFF_LENGTH] = 0x0Cu;
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_I64_EQ(scmiStatus, 0);
    ASSERT_EQ(rxLen, 4u);
    ASSERT_EQ(Hisi0351ReadLe32(rx), 0x00000A28u);

    // Firmware length = 0x08 (status only, 0 data bytes) and non-poison SCMI error (-2)
    WriteLe32(slot + HISI0351_MBOX_OFF_LENGTH, 0x08u);
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, (uint32_t)HISI0351_SCMI_ERR_INVALID_PARAMS);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_I64_EQ(scmiStatus, HISI0351_SCMI_ERR_INVALID_PARAMS);
    ASSERT_EQ(rxLen, 0u);

    // Max length = 0x28 (40 B = 4 hdr + 4 status + 32 data bytes)
    WriteLe32(slot + HISI0351_MBOX_OFF_LENGTH, 0x28u);
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, 0u);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_EQ(rxLen, 32u);

    // Output buffer too small when length (or expectedDataLen) exceeds outRxCap
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, smallRx, sizeof(smallRx), &rxLen
    ), HISI0351_PARSE_ERR_BUFFER_TOO_SMALL);

    WriteLe32(slot + HISI0351_MBOX_OFF_LENGTH, 0u);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 20u,
        &scmiStatus, smallRx, sizeof(smallRx), &rxLen
    ), HISI0351_PARSE_ERR_BUFFER_TOO_SMALL);

    // Invalid expectedDataLen (> 32) rejected
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 33u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_ERR_INVALID_ARG);

    // Bad non-zero length (< 8 or > 40)
    WriteLe32(slot + HISI0351_MBOX_OFF_LENGTH, 4u);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_ERR_BAD_LENGTH);

    WriteLe32(slot + HISI0351_MBOX_OFF_LENGTH, 44u);
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 0u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_ERR_BAD_LENGTH);

    // Header mismatch
    WriteLe32(slot + HISI0351_MBOX_OFF_LENGTH, 0u);
    WriteLe32(slot + HISI0351_MBOX_OFF_MSG_HEADER,
              Hisi0351BuildVendorHeader(HISI0351_PROTO_GET_TEMP, 0x03u));
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), expectedHdr, true, false, 4u,
        &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_ERR_HEADER_MISMATCH);
}

static void TestParseCpuFreq(void) {
    uint8_t rx[8];
    WriteLe32(rx, 2600u);
    uint32_t freq = 0u;
    ASSERT_TRUE(Hisi0351ParseCpuFreq(rx, 4u, &freq));
    ASSERT_EQ(freq, 2600u);

    WriteLe32(rx, 0x9B03F400u);
    ASSERT_TRUE(Hisi0351ParseCpuFreq(rx, 4u, &freq));
    ASSERT_EQ(freq, 0x9B03F400u);

    ASSERT_FALSE(Hisi0351ParseCpuFreq(rx, 3u, &freq));
    ASSERT_FALSE(Hisi0351ParseCpuFreq(NULL, 4u, &freq));
    ASSERT_FALSE(Hisi0351ParseCpuFreq(rx, 4u, NULL));
}

static void TestParseCpuTemp(void) {
    uint8_t rx[4];
    WriteLe32(rx, 40u);
    int32_t tempC = 0;
    ASSERT_TRUE(Hisi0351ParseCpuTemp(rx, sizeof(rx), &tempC));
    ASSERT_I64_EQ(tempC, 40);

    // Upper 16 bits ignored (u16 C)
    WriteLe32(rx, 0xBEEF0037u); // 0x37 = 55 C
    ASSERT_TRUE(Hisi0351ParseCpuTemp(rx, sizeof(rx), &tempC));
    ASSERT_I64_EQ(tempC, 55);

    ASSERT_FALSE(Hisi0351ParseCpuTemp(rx, 3u, &tempC));
    ASSERT_FALSE(Hisi0351ParseCpuTemp(NULL, 4u, &tempC));
    ASSERT_FALSE(Hisi0351ParseCpuTemp(rx, 4u, NULL));
}

static void TestParseDimmTemps(void) {
    // 0x82 / msgId=4 with lenWord == 0 (real D920S10 IMU) and expectedDataLen == 20
    uint8_t slot[HISI0351_MBOX_CHANNEL_SIZE];
    memset(slot, 0, sizeof(slot));
    uint32_t hdr = 0u;
    ASSERT_TRUE(Hisi0351MboxPrepareTx(
        slot, sizeof(slot), HISI0351_PROTO_GET_TEMP, HISI0351_TEMP_MSG_DIMM, NULL, 0u, &hdr
    ));
    WriteLe32(slot + HISI0351_MBOX_OFF_RX_STATUS, 0u);
    WriteLe32(slot + 0x20u, 34u);
    WriteLe32(slot + 0x24u, 36u);
    WriteLe32(slot + 0x28u, 35u);
    WriteLe32(slot + 0x2Cu, 39u);
    WriteLe32(slot + 0x30u, 36u);

    int32_t scmiStatus = -1;
    uint8_t rx[HISI0351_MBOX_MAX_RX_DATA];
    size_t rxLen = 0u;
    ASSERT_EQ(Hisi0351MboxParseResponse(
        slot, sizeof(slot), hdr, true, false, 20u, &scmiStatus, rx, sizeof(rx), &rxLen
    ), HISI0351_PARSE_OK);
    ASSERT_I64_EQ(scmiStatus, 0);
    ASSERT_EQ(rxLen, 20u);

    int32_t dimms[HISI0351_DIMM_COUNT] = { 0, 0, 0, 0 };
    int32_t avg = 0;
    ASSERT_TRUE(Hisi0351ParseDimmTemps(rx, rxLen, dimms, &avg));
    ASSERT_I64_EQ(dimms[0], 34);
    ASSERT_I64_EQ(dimms[1], 36);
    ASSERT_I64_EQ(dimms[2], 35);
    ASSERT_I64_EQ(dimms[3], 39);
    ASSERT_I64_EQ(avg, 36);

    ASSERT_FALSE(Hisi0351ParseDimmTemps(rx, 19u, dimms, &avg));
    ASSERT_FALSE(Hisi0351ParseDimmTemps(NULL, 20u, dimms, &avg));
    ASSERT_FALSE(Hisi0351ParseDimmTemps(rx, 20u, NULL, &avg));
    ASSERT_FALSE(Hisi0351ParseDimmTemps(rx, 20u, dimms, NULL));
}

static void TestParseChassisTemp(void) {
    uint8_t rx[4];
    int32_t tempC = 0;

    WriteLe32(rx, 36u);
    ASSERT_TRUE(Hisi0351ParseChassisTemp(rx, sizeof(rx), &tempC));
    ASSERT_I64_EQ(tempC, 36);

    WriteLe32(rx, (uint32_t)(-5));
    ASSERT_TRUE(Hisi0351ParseChassisTemp(rx, sizeof(rx), &tempC));
    ASSERT_I64_EQ(tempC, -5);

    ASSERT_FALSE(Hisi0351ParseChassisTemp(rx, 3u, &tempC));
    ASSERT_FALSE(Hisi0351ParseChassisTemp(NULL, 4u, &tempC));
    ASSERT_FALSE(Hisi0351ParseChassisTemp(rx, 4u, NULL));
}

static void TestParseFanAll(void) {
    uint8_t rx[12];
    WriteLe32(rx + 0u, (0x0050u << 16) | 2300u);
    WriteLe32(rx + 4u, (0x0064u << 16) | 900u);
    WriteLe32(rx + 8u, 0x12340000u | 0u);

    uint16_t rpm[HISI0351_FAN_COUNT] = { 0u, 0u, 0u };
    ASSERT_TRUE(Hisi0351ParseFanAll(rx, sizeof(rx), rpm));
    ASSERT_EQ(rpm[0], 2300u);
    ASSERT_EQ(rpm[1], 900u);
    ASSERT_EQ(rpm[2], 0u);

    ASSERT_FALSE(Hisi0351ParseFanAll(rx, 11u, rpm));
    ASSERT_FALSE(Hisi0351ParseFanAll(NULL, 12u, rpm));
    ASSERT_FALSE(Hisi0351ParseFanAll(rx, 12u, NULL));
}

static void TestStatusToNtStatusMapping(void) {
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_SUCCESS), 0x00000000u);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_NOT_SUPPORTED), 0xC00000BBu);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_INVALID_PARAMS), 0xC000000Du);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_DENIED), 0xC0000022u);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_NOT_FOUND), 0xC0000225u);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_OUT_OF_RANGE), 0xC000000Du);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_BUSY), 0x80000011u);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_COMMS_ERROR), 0xC0000185u);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_GENERIC_ERROR), 0xC0000001u);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_HARDWARE_ERROR), 0xC0000185u);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_PROTOCOL_ERROR), 0xC000003Eu);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_IN_USE), 0xC0000043u);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(HISI0351_SCMI_ERR_PARTIAL_ERROR), 0xC000003Eu);
    ASSERT_EQ((uint32_t)Hisi0351StatusToNtStatus(-999), 0xC0000001u);
}

static void TestScaleToMilliAndThermalZoneConversion(void) {
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(40, 0), 40000);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(900, 0), 900000);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(-10, 0), -10000);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(42500, -3), 42500);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(45678900, -6), 45679);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(-25600, -6), -26);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(1000000, -16), 0);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(INT64_MAX, 0), INT64_MAX);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(INT64_MIN, 0), INT64_MIN);
    ASSERT_I64_EQ(Hisi0351ScaleToMilli(0, 15), 0);

    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(0), 2731u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(25000), 2981u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(40000), 3131u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(45500), 3186u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(85000), 3581u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(-40000), 2331u);

    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(-73150), 2000u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(176850), 4500u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(-100000), 2000u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(250000), 4500u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(INT64_MIN), 2000u);
    ASSERT_EQ(Hisi0351MilliCelsiusToDeciKelvin(INT64_MAX), 4500u);
}

static void TestIoctlAbiLayoutSanity(void) {
    ASSERT_TRUE(HISI0351_MBOX_MAX_TX_DATA <= PLAT_SCMI_MAX_RAW_PAYLOAD);
    ASSERT_TRUE(HISI0351_MBOX_MAX_RX_DATA <= PLAT_SCMI_MAX_RAW_PAYLOAD);
    ASSERT_EQ(PLAT_SCMI_NAME_MAX, HISI0351_NAME_MAX_LEN);
    ASSERT_EQ(PLAT_SCMI_ID_STR_MAX, 32u);
    ASSERT_EQ(PLAT_SCMI_FLAG_FW_ONLINE, (1u << 1));
    ASSERT_TRUE(sizeof(PLAT_SCMI_INFO) >= 192u);
    ASSERT_TRUE(sizeof(PLAT_SCMI_SENSOR_DESC) >= 36u);
    ASSERT_TRUE(sizeof(PLAT_SCMI_SENSOR_READING) >= 48u);
    ASSERT_TRUE(sizeof(PLAT_SCMI_RAW_XFER) >= 108u);
}

int main(void) {
    RUN_TEST(TestVendorHeaderBuildAndUnpack);
    RUN_TEST(TestRawProtocolAllowlistAndEfuseBlocklist);
    RUN_TEST(TestMboxLayoutAckAndChannelOffsets);
    RUN_TEST(TestMboxPrepareTxAndUnsupportedPoisonHandling);
    RUN_TEST(TestRealD920S10HardwareCapturesLenZero);
    RUN_TEST(TestMboxFirmwareLengthAndRawXferAutoLength);
    RUN_TEST(TestParseCpuFreq);
    RUN_TEST(TestParseCpuTemp);
    RUN_TEST(TestParseDimmTemps);
    RUN_TEST(TestParseChassisTemp);
    RUN_TEST(TestParseFanAll);
    RUN_TEST(TestStatusToNtStatusMapping);
    RUN_TEST(TestScaleToMilliAndThermalZoneConversion);
    RUN_TEST(TestIoctlAbiLayoutSanity);

    TEST_SUMMARY();
    return (gTestsFailed == 0) ? 0 : 1;
}
