// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi0343_logic.h — Pure-C hardware logic for HiSilicon SFC v3xx (ACPI\HISI0343)
//
// Phase 1: STRICTLY READ-ONLY SPI NOR flash controller logic.
// Compiles cleanly under Linux GCC (x86_64/ARM64), MSVC user-mode, and WDK KMDF.

#pragma once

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

// SFC v3xx MMIO Register Offsets (MMIO #0: 0x206200000, 4 KiB)
// Verified against live D920S10 hardware and SFC v3xx register map.
#define HISI0343_REG_GLB_CFG            0x0100u // Read-only for OS; bit 2 = CS0_ADDR_MODE_4B
#define HISI0343_REG_RAW_INT_STAT       0x0120u
#define HISI0343_REG_INT_STAT           0x0124u
#define HISI0343_REG_INT_MASK           0x0128u // 1 = enabled, 0 = disabled (masked)
#define HISI0343_REG_INT_CLR            0x012Cu // Write 1 to clear
#define HISI0343_REG_VERSION            0x01F8u

#define HISI0343_REG_CMD_CFG            0x0300u
#define HISI0343_REG_CMD_INS            0x0308u
#define HISI0343_REG_CMD_ADDR           0x030Cu
#define HISI0343_REG_CMD_DATABUF0       0x0400u
#define HISI0343_REG_CMD_DATABUF63      0x04FCu

#define HISI0343_MIN_MMIO_LEN           0x0500u
#define HISI0343_VERSION_V351           0x351u
#define HISI0343_V3XX_DATABUF_DWORDS    16u
#define HISI0343_V351_DATABUF_DWORDS    64u
#define HISI0343_DATABUF_DWORDS         HISI0343_V351_DATABUF_DWORDS
#define HISI0343_V3XX_MAX_REG_XFER_BYTES (HISI0343_V3XX_DATABUF_DWORDS * 4u)
#define HISI0343_MAX_REG_XFER_BYTES     (HISI0343_V351_DATABUF_DWORDS * 4u)
#define HISI0343_MAX_READ_CHUNK_BYTES   65536u
#define HISI0343_MAX_CHIP_SELECTS       2u

// GLB_CFG (0x0100) bits
#define HISI0343_GLB_CFG_CS0_ADDR_MODE_4B (1u << 2)

// Interrupt status / mask / clear bits (0x0120..0x012C)
// INT_MASK polarity: 1 = enabled, 0 = disabled (masked).
#define HISI0343_INT_MASK_DISABLE       0x000u
#define HISI0343_INT_MASK_ALL           0x1FFu
#define HISI0343_INT_BIT_CPLT           (1u << 0) // Command execution complete
#define HISI0343_INT_BIT_PP_ERR         (1u << 2) // Page program error
#define HISI0343_INT_BIT_IACCES         (1u << 5) // Protected/inaccessible address error

// CMD_CFG (0x0300) bitfields
#define HISI0343_CMD_CFG_START          (1u << 0)
#define HISI0343_CMD_CFG_CS_SEL_SHIFT   1u
#define HISI0343_CMD_CFG_CS_SEL_MASK    (0x03u << 1)  // bits [2:1]
#define HISI0343_CMD_CFG_ADDR_EN        (1u << 3)
#define HISI0343_CMD_CFG_DUMMY_SHIFT    4u
#define HISI0343_CMD_CFG_DUMMY_MASK     (0x07u << 4)  // bits [6:4], dummy bytes (0..7)
#define HISI0343_CMD_CFG_DATA_EN        (1u << 7)
#define HISI0343_CMD_CFG_RW_READ        (1u << 8)     // 1 = read, 0 = write
#define HISI0343_CMD_CFG_DATA_CNT_SHIFT 9u
#define HISI0343_CMD_CFG_DATA_CNT_MASK  (0xFFu << 9)  // bits [16:9], (len - 1) -> 1..256 B
#define HISI0343_CMD_CFG_IF_TYPE_SHIFT  17u
#define HISI0343_CMD_CFG_IF_TYPE_MASK   (0x07u << 17) // bits [19:17]

#define HISI0343_CMD_CFG_MAX_DUMMY      7u // 3-bit dummy byte count (0..7)
#define HISI0343_CMD_CFG_MAX_IF_TYPE    7u

// Phase 1 Allowed Read-Only SPI NOR Opcodes
#define HISI0343_OP_RDID                0x9Fu
#define HISI0343_OP_RDSFDP              0x5Au
#define HISI0343_OP_READ                0x03u
#define HISI0343_OP_FAST_READ           0x0Bu
#define HISI0343_OP_READ_4B             0x13u
#define HISI0343_OP_FAST_READ_4B        0x0Cu
#define HISI0343_OP_RDSR                0x05u

// Common JEDEC Manufacturer IDs
#define HISI0343_JEDEC_MFG_INFINEON     0x01u
#define HISI0343_JEDEC_MFG_EON          0x1Cu
#define HISI0343_JEDEC_MFG_MICRON       0x20u
#define HISI0343_JEDEC_MFG_MACRONIX     0xC2u
#define HISI0343_JEDEC_MFG_GIGADEVICE   0xC8u
#define HISI0343_JEDEC_MFG_WINBOND      0xEFu

// SFDP (JESD216) Constants
#define HISI0343_SFDP_SIGNATURE         0x50444653u // "SFDP" little-endian
#define HISI0343_SFDP_HDR_MIN_BYTES     16u
#define HISI0343_SFDP_BFP_ID_LSB        0x00u
#define HISI0343_SFDP_BFP_ID_MSB        0xFFu
#define HISI0343_SFDP_MAX_BFP_DWORDS    16u

#define HISI0343_ADDR_MODE_3B_ONLY      0u
#define HISI0343_ADDR_MODE_3B_OR_4B     1u
#define HISI0343_ADDR_MODE_4B_ONLY      2u

#define HISI0343_DEFAULT_PAGE_SIZE      256u
#define HISI0343_DEFAULT_SECTOR_SIZE    4096u
#define HISI0343_3B_MAX_FLASH_BYTES     (16u * 1024u * 1024u)

typedef struct _Hisi0343CmdConfig {
    uint8_t  opcode;
    uint8_t  chipSelect;    // 0 or 1
    bool     addrEnable;
    bool     dataEnable;
    uint16_t dataLen;       // 1..256 when dataEnable == true; 0 when false
    uint8_t  dummyCnt;      // 0..7 dummy bytes (e.g. 8 dummy cycles in 1-1-1 SPI = 1 byte)
    uint8_t  memIfType;     // 0..7 (0 = standard 1-1-1 SPI)
} Hisi0343CmdConfig;

typedef struct _Hisi0343SfdpHeader {
    uint8_t  sfdpMajorRev;
    uint8_t  sfdpMinorRev;
    uint8_t  paramHeaderCount;
    uint8_t  bfpMajorRev;
    uint8_t  bfpMinorRev;
    uint8_t  bfpDwordCount;
    uint32_t bfpTableOffset;
} Hisi0343SfdpHeader;

typedef struct _Hisi0343SfdpBfpInfo {
    uint32_t flashSizeBytes;
    uint32_t pageSizeBytes;
    uint32_t sectorSizeBytes;
    uint8_t  addrMode;          // HISI0343_ADDR_MODE_*
    bool     supports4ByteAddr;
    bool     requires4ByteAddr;
} Hisi0343SfdpBfpInfo;

static inline uint32_t Hisi0343ReadLe32(const uint8_t *bytes) {
    return ((uint32_t)bytes[0]) |
           ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) |
           ((uint32_t)bytes[3] << 24);
}

// Strict Phase 1 read-only SPI NOR opcode allowlist.
// Every program, erase, write-enable, status-write, or stateful 4B-mode switch
// opcode is explicitly rejected.
static inline bool Hisi0343IsReadOnlyOpcodeAllowed(uint8_t opcode) {
    switch (opcode) {
    case HISI0343_OP_RDID:
    case HISI0343_OP_RDSFDP:
    case HISI0343_OP_READ:
    case HISI0343_OP_FAST_READ:
    case HISI0343_OP_READ_4B:
    case HISI0343_OP_FAST_READ_4B:
    case HISI0343_OP_RDSR:
        return true;
    default:
        return false;
    }
}

// Builds the CMD_CFG register word for a Phase 1 read-only register-mode command.
// Always sets START=1 and RW=1 (read). Rejects any disallowed opcode or out-of-range field.
static inline bool Hisi0343BuildCmdCfg(
    const Hisi0343CmdConfig *cfg,
    uint32_t *outCmdCfg
) {
    if (cfg == NULL || outCmdCfg == NULL) {
        return false;
    }
    if (!Hisi0343IsReadOnlyOpcodeAllowed(cfg->opcode)) {
        return false;
    }
    if (cfg->chipSelect >= HISI0343_MAX_CHIP_SELECTS) {
        return false;
    }
    if (cfg->dummyCnt > HISI0343_CMD_CFG_MAX_DUMMY) {
        return false;
    }
    if (cfg->memIfType > HISI0343_CMD_CFG_MAX_IF_TYPE) {
        return false;
    }

    uint32_t word = HISI0343_CMD_CFG_START | HISI0343_CMD_CFG_RW_READ;
    word |= ((uint32_t)cfg->chipSelect << HISI0343_CMD_CFG_CS_SEL_SHIFT) & HISI0343_CMD_CFG_CS_SEL_MASK;

    if (cfg->addrEnable) {
        word |= HISI0343_CMD_CFG_ADDR_EN;
    }

    word |= ((uint32_t)cfg->dummyCnt << HISI0343_CMD_CFG_DUMMY_SHIFT) & HISI0343_CMD_CFG_DUMMY_MASK;

    if (cfg->dataEnable) {
        if (cfg->dataLen == 0u || cfg->dataLen > HISI0343_MAX_REG_XFER_BYTES) {
            return false;
        }
        word |= HISI0343_CMD_CFG_DATA_EN;
        word |= ((uint32_t)(cfg->dataLen - 1u) << HISI0343_CMD_CFG_DATA_CNT_SHIFT) &
                HISI0343_CMD_CFG_DATA_CNT_MASK;
    } else {
        if (cfg->dataLen != 0u) {
            return false;
        }
    }

    word |= ((uint32_t)cfg->memIfType << HISI0343_CMD_CFG_IF_TYPE_SHIFT) & HISI0343_CMD_CFG_IF_TYPE_MASK;

    *outCmdCfg = word;
    return true;
}

static inline const char *Hisi0343GetJedecVendorName(uint8_t mfgId) {
    switch (mfgId) {
    case HISI0343_JEDEC_MFG_WINBOND:    return "Winbond";
    case HISI0343_JEDEC_MFG_MACRONIX:   return "Macronix";
    case HISI0343_JEDEC_MFG_GIGADEVICE: return "GigaDevice";
    case HISI0343_JEDEC_MFG_MICRON:     return "Micron";
    case HISI0343_JEDEC_MFG_INFINEON:   return "Infineon/Spansion";
    case HISI0343_JEDEC_MFG_EON:        return "EON";
    default:                            return "Unknown";
    }
}

static inline bool Hisi0343IsMacronixPlus20MemType(uint8_t memType) {
    switch (memType) {
    case 0x25u: // MX25U / MX66U 1.8V SPI NOR
    case 0x80u: // MX25UM / MX66UM 1.8V Octal
    case 0x81u: // MX25UW / MX66UW 1.8V Octal
    case 0x85u: // MX25LM / MX66LM 3V Octal
    case 0x95u: // MX25U / MX66U low-voltage / RWW variants
        return true;
    default:
        return false;
    }
}

// Decodes flash density from a JEDEC RDID (0x9F) response (at least 3 bytes).
// Rejects 0x00/0xFF floating bus patterns.
// Handles standard binary log2 capacity codes 0x14..0x1C (1 MiB..256 MiB),
// common 512 Mbit code 0x20 (64 MiB), Micron MT25Q 1/2 Gbit codes 0x21/0x22,
// and Macronix 1.8V/Octal +0x20 density codes 0x34..0x3C (1 MiB..256 MiB).
static inline bool Hisi0343ParseJedecDensity(
    const uint8_t *jedecId,
    size_t jedecLen,
    uint32_t *outSizeBytes,
    const char **outVendorName
) {
    if (jedecId == NULL || jedecLen < 3u || outSizeBytes == NULL) {
        return false;
    }

    uint8_t mfg = jedecId[0];
    uint8_t memType = jedecId[1];
    uint8_t capCode = jedecId[2];

    if (mfg == 0x00u || mfg == 0xFFu) {
        return false;
    }
    if ((memType == 0x00u && capCode == 0x00u) || (memType == 0xFFu && capCode == 0xFFu)) {
        return false;
    }

    uint32_t sizeBytes = 0u;
    if (capCode >= 0x14u && capCode <= 0x1Cu) {
        sizeBytes = 1u << capCode;
    } else if (capCode == 0x20u) {
        // Common 512 Mbit (64 MiB) JEDEC density code used by Winbond W25Q512,
        // Micron MT25QL512/MT25QU512, GigaDevice GD25Q512, and Infineon S25FL512.
        sizeBytes = 64u * 1024u * 1024u;
    } else if (mfg == HISI0343_JEDEC_MFG_MICRON &&
               (memType == 0xBAu || memType == 0xBBu) &&
               (capCode == 0x21u || capCode == 0x22u)) {
        // Micron MT25QL/MT25QU 1 Gbit (0x21 -> 128 MiB) and 2 Gbit (0x22 -> 256 MiB).
        sizeBytes = (capCode == 0x21u)
            ? (128u * 1024u * 1024u)
            : (256u * 1024u * 1024u);
    } else if (mfg == HISI0343_JEDEC_MFG_MACRONIX &&
               Hisi0343IsMacronixPlus20MemType(memType) &&
               capCode >= 0x34u && capCode <= 0x3Cu) {
        // Macronix 1.8V / Octal families encode density with a +0x20 offset:
        // 0x34..0x3C -> 1 << (capCode - 0x20) = 1 MiB..256 MiB (e.g. C2 25 38 = 16 MiB).
        sizeBytes = 1u << (capCode - 0x20u);
    } else {
        return false;
    }

    *outSizeBytes = sizeBytes;
    if (outVendorName != NULL) {
        *outVendorName = Hisi0343GetJedecVendorName(mfg);
    }
    return true;
}

// Parses the 16-byte SFDP header + first parameter header (JESD216 Basic Flash Parameter Table).
static inline bool Hisi0343ParseSfdpHeader(
    const uint8_t *hdrBytes,
    size_t hdrLen,
    Hisi0343SfdpHeader *outHdr
) {
    if (hdrBytes == NULL || hdrLen < HISI0343_SFDP_HDR_MIN_BYTES || outHdr == NULL) {
        return false;
    }

    uint32_t sig = Hisi0343ReadLe32(hdrBytes);
    if (sig != HISI0343_SFDP_SIGNATURE) {
        return false;
    }

    uint8_t sfdpMinor = hdrBytes[4];
    uint8_t sfdpMajor = hdrBytes[5];
    uint8_t nph = hdrBytes[6];
    if (sfdpMajor == 0u || sfdpMajor == 0xFFu || nph == 0xFFu) {
        return false;
    }

    uint8_t bfpIdLsb = hdrBytes[8];
    uint8_t bfpMinor = hdrBytes[9];
    uint8_t bfpMajor = hdrBytes[10];
    uint8_t bfpLenDwords = hdrBytes[11];
    uint32_t bfpOffset = ((uint32_t)hdrBytes[12]) |
                         ((uint32_t)hdrBytes[13] << 8) |
                         ((uint32_t)hdrBytes[14] << 16);
    uint8_t bfpIdMsb = hdrBytes[15];

    if (bfpIdLsb != HISI0343_SFDP_BFP_ID_LSB || bfpIdMsb != HISI0343_SFDP_BFP_ID_MSB) {
        return false;
    }
    if (bfpMajor == 0u || bfpLenDwords < 2u) {
        return false;
    }

    outHdr->sfdpMajorRev = sfdpMajor;
    outHdr->sfdpMinorRev = sfdpMinor;
    outHdr->paramHeaderCount = (uint8_t)(nph + 1u);
    outHdr->bfpMajorRev = bfpMajor;
    outHdr->bfpMinorRev = bfpMinor;
    outHdr->bfpDwordCount = bfpLenDwords;
    outHdr->bfpTableOffset = bfpOffset;
    return true;
}

// Parses JESD216 Basic Flash Parameter (BFP) dwords.
// Extracts density (dword 1), 3B/4B addressing support (dword 0 bits [18:17]),
// 4 KiB erase support (dword 0 bits [1:0]), and page size (dword 10 bits [7:4] if present).
static inline bool Hisi0343ParseSfdpBfp(
    const uint32_t *bfpDwords,
    uint32_t dwordCount,
    Hisi0343SfdpBfpInfo *outInfo
) {
    if (bfpDwords == NULL || dwordCount < 2u || outInfo == NULL) {
        return false;
    }

    uint32_t dw0 = bfpDwords[0];
    uint32_t dw1 = bfpDwords[1];

    uint8_t addrBits = (uint8_t)((dw0 >> 17) & 0x03u);
    if (addrBits == 3u) {
        return false; // Reserved per JESD216
    }

    uint64_t sizeBytes = 0u;
    if ((dw1 & 0x80000000u) == 0u) {
        if (dw1 == 0u) {
            return false;
        }
        uint64_t totalBits = (uint64_t)dw1 + 1u;
        if ((totalBits & 0x07u) != 0u) {
            return false;
        }
        sizeBytes = totalBits >> 3;
    } else {
        uint32_t bitPower = dw1 & 0x7FFFFFFFu;
        // Require 2^N bits to be at least 1 MiB (N>=23) and fit in uint32_t (<= 2 GiB, N<=34).
        if (bitPower < 23u || bitPower > 34u) {
            return false;
        }
        sizeBytes = 1ULL << (bitPower - 3u);
    }

    if (sizeBytes < (64u * 1024u) || sizeBytes > 0x80000000ULL) {
        return false;
    }

    uint32_t sectorSize = ((dw0 & 0x03u) == 0x01u) ? 4096u : 65536u;
    uint32_t pageSize = HISI0343_DEFAULT_PAGE_SIZE;
    if (dwordCount >= 11u) {
        uint32_t pageExp = (bfpDwords[10] >> 4) & 0x0Fu;
        if (pageExp >= 4u && pageExp <= 12u) {
            pageSize = 1u << pageExp;
        }
    }

    outInfo->flashSizeBytes = (uint32_t)sizeBytes;
    outInfo->pageSizeBytes = pageSize;
    outInfo->sectorSizeBytes = sectorSize;
    outInfo->addrMode = addrBits;
    outInfo->supports4ByteAddr = (addrBits == HISI0343_ADDR_MODE_3B_OR_4B) ||
                                 (addrBits == HISI0343_ADDR_MODE_4B_ONLY);
    outInfo->requires4ByteAddr = (addrBits == HISI0343_ADDR_MODE_4B_ONLY) ||
                                 (outInfo->flashSizeBytes > HISI0343_3B_MAX_FLASH_BYTES);
    return true;
}

// Selects safe default read opcode, dummy byte count, and address width.
// Uses standard 0x03 READ (3B) or 0x13 READ_4B (4B) with 0 dummy bytes for maximum compatibility.
static inline void Hisi0343SelectReadParams(
    uint32_t flashSizeBytes,
    bool supports4Byte,
    bool requires4Byte,
    uint8_t *outOpcode,
    uint8_t *outDummyBytes,
    uint8_t *outAddrWidthBytes
) {
    bool use4Byte = requires4Byte ||
                    ((flashSizeBytes > HISI0343_3B_MAX_FLASH_BYTES) && supports4Byte);

    if (outOpcode != NULL) {
        *outOpcode = use4Byte ? HISI0343_OP_READ_4B : HISI0343_OP_READ;
    }
    if (outDummyBytes != NULL) {
        *outDummyBytes = 0u;
    }
    if (outAddrWidthBytes != NULL) {
        *outAddrWidthBytes = use4Byte ? 4u : 3u;
    }
}

// Decodes controller hardware address width (3 or 4 bytes) from read-only GLB_CFG (0x0100).
static inline uint8_t Hisi0343GetAddrWidthFromGlbCfg(uint32_t glbCfg) {
    return ((glbCfg & HISI0343_GLB_CFG_CS0_ADDR_MODE_4B) != 0u) ? 4u : 3u;
}

// Converts 1-1-1 SPI dummy byte count (CMD_CFG.DUMMY_CNT) to dummy clock cycles
// for PLAT_SFC_INFO.ReadDummyCycles (8 cycles per byte, clamped to 255).
static inline uint8_t Hisi0343DummyBytesToCycles(uint8_t dummyBytes) {
    uint32_t cycles = (uint32_t)dummyBytes * 8u;
    return (cycles > 255u) ? 255u : (uint8_t)cycles;
}

// Selects read opcode/params strictly matching the controller's active address width.
static inline void Hisi0343SelectReadParamsForHwWidth(
    uint8_t hwAddrWidthBytes,
    uint8_t *outOpcode,
    uint8_t *outDummyBytes,
    uint8_t *outAddrWidthBytes
) {
    bool use4Byte = (hwAddrWidthBytes == 4u);
    if (outOpcode != NULL) {
        *outOpcode = use4Byte ? HISI0343_OP_READ_4B : HISI0343_OP_READ;
    }
    if (outDummyBytes != NULL) {
        *outDummyBytes = 0u;
    }
    if (outAddrWidthBytes != NULL) {
        *outAddrWidthBytes = use4Byte ? 4u : 3u;
    }
}

// Returns maximum register-mode transfer size in bytes for the SFC VERSION register.
// SFC v351+ supports 64 CMD_DATABUF dwords (256 B); older v3xx supports 16 dwords (64 B).
static inline uint32_t Hisi0343MaxXferBytesForVersion(uint32_t version) {
    return (version >= HISI0343_VERSION_V351)
        ? HISI0343_MAX_REG_XFER_BYTES
        : HISI0343_V3XX_MAX_REG_XFER_BYTES;
}

// Overflow-safe read range validation against flash size and max IOCTL chunk size.
static inline bool Hisi0343ValidateReadRange(
    uint32_t offset,
    uint32_t length,
    uint32_t flashSizeBytes
) {
    if (flashSizeBytes == 0u) {
        return false;
    }
    if (length == 0u || length > HISI0343_MAX_READ_CHUNK_BYTES) {
        return false;
    }
    if (offset > flashSizeBytes) {
        return false;
    }
    if (length > (flashSizeBytes - offset)) {
        return false;
    }
    return true;
}

// Returns the next register-mode chunk size capped at maxXferBytes (clamped to <= 256 B).
static inline uint32_t Hisi0343NextChunkLenWithCap(uint32_t remainingBytes, uint32_t maxXferBytes) {
    uint32_t cap = maxXferBytes;
    if (cap == 0u || cap > HISI0343_MAX_REG_XFER_BYTES) {
        cap = HISI0343_MAX_REG_XFER_BYTES;
    }
    if (remainingBytes > cap) {
        return cap;
    }
    return remainingBytes;
}

// Returns the next register-mode chunk size (capped at 256 bytes = 64 CMD_DATABUF dwords).
static inline uint32_t Hisi0343NextChunkLen(uint32_t remainingBytes) {
    return Hisi0343NextChunkLenWithCap(remainingBytes, HISI0343_MAX_REG_XFER_BYTES);
}

// Evaluates RAW_INT_STAT (0x0120) after a command finishes.
// Requires CPLT (bit 0) and rejects IACCES (bit 5) or PP_ERR (bit 2).
static inline bool Hisi0343IsCompletionOk(uint32_t rawIntStat) {
    if ((rawIntStat & (HISI0343_INT_BIT_IACCES | HISI0343_INT_BIT_PP_ERR)) != 0u) {
        return false;
    }
    return (rawIntStat & HISI0343_INT_BIT_CPLT) != 0u;
}

// Unpacks little-endian 32-bit CMD_DATABUF registers into exact byteLen bytes (0..256).
static inline bool Hisi0343UnpackDataBuf(
    const uint32_t *dwords,
    uint32_t byteLen,
    uint8_t *outBytes
) {
    if (byteLen > HISI0343_MAX_REG_XFER_BYTES) {
        return false;
    }
    if (byteLen == 0u) {
        return true;
    }
    if (dwords == NULL || outBytes == NULL) {
        return false;
    }
    for (uint32_t i = 0u; i < byteLen; i++) {
        uint32_t word = dwords[i >> 2];
        outBytes[i] = (uint8_t)((word >> ((i & 3u) * 8u)) & 0xFFu);
    }
    return true;
}

// CVE-2024-26776 guard: ISR must only claim the interrupt when INT_STAT != 0.
static inline bool Hisi0343IsIrqPending(uint32_t intStat) {
    return intStat != 0u;
}
