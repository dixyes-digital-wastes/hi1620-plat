// SPDX-License-Identifier: AGPL-3.0-or-later
//
// hisi0181 — Hi1620 DW APB GPIO V1 Controller Driver (GpioClx / KMDF 1.33)
//
// Binds ACPI\HISI0181 (Synopsys DesignWare APB GPIO V1, single 32-pin Port A,
// plus HiSilicon wrapper global IRQ enable register at MMIO +0xFFC bit 0).
//
// Coexistence invariant (L11 GPOA / GED1):
//   ACPI GED1 accesses GPOA pin 9 directly via an OperationRegion. This driver
//   NEVER bulk-resets DR/DDR/INTEN/INTMASK/INTTYPE_LEVEL/INT_POLARITY/DEBOUNCE
//   on PrepareController/ReleaseController/Start/Stop, and performs strict
//   per-pin read-modify-write only on pins connected or enabled through GpioClx.

#include <ntddk.h>
#include <wdf.h>
#include <gpioclx.h>

#include "hisi0181_logic.h"

#if DBG
#define Hisi0181LogError(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, "[hisi0181] ERR: " __VA_ARGS__)
#define Hisi0181LogInfo(...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL, "[hisi0181] " __VA_ARGS__)
#else
#define Hisi0181LogError(...) ((void)0)
#define Hisi0181LogInfo(...)  ((void)0)
#endif

typedef struct _HISI0181_CONTEXT {
    PVOID MmioBase;
    SIZE_T MmioLength;
    BOOLEAN HasInterruptResource;
    uint32_t OwnedIoMask;
    uint32_t OwnedInterruptMask;
    uint32_t EdgeInterruptMask;
} HISI0181_CONTEXT, *PHISI0181_CONTEXT;

EXTERN_C __declspec(code_seg("INIT")) DRIVER_INITIALIZE DriverEntry;
static EVT_WDF_DRIVER_DEVICE_ADD Hisi0181EvtDriverDeviceAdd;
static EVT_WDF_DRIVER_UNLOAD Hisi0181EvtDriverUnload;

static GPIO_CLIENT_PREPARE_CONTROLLER Hisi0181PrepareController;
static GPIO_CLIENT_RELEASE_CONTROLLER Hisi0181ReleaseController;
static GPIO_CLIENT_START_CONTROLLER Hisi0181StartController;
static GPIO_CLIENT_STOP_CONTROLLER Hisi0181StopController;
static GPIO_CLIENT_QUERY_CONTROLLER_BASIC_INFORMATION Hisi0181QueryControllerBasicInformation;
static GPIO_CLIENT_CONNECT_IO_PINS Hisi0181ConnectIoPins;
static GPIO_CLIENT_DISCONNECT_IO_PINS Hisi0181DisconnectIoPins;
static GPIO_CLIENT_READ_PINS_MASK Hisi0181ReadGpioPinsUsingMask;
static GPIO_CLIENT_WRITE_PINS_MASK Hisi0181WriteGpioPinsUsingMask;
static GPIO_CLIENT_ENABLE_INTERRUPT Hisi0181EnableInterrupt;
static GPIO_CLIENT_DISABLE_INTERRUPT Hisi0181DisableInterrupt;
static GPIO_CLIENT_MASK_INTERRUPTS Hisi0181MaskInterrupts;
static GPIO_CLIENT_UNMASK_INTERRUPT Hisi0181UnmaskInterrupt;
static GPIO_CLIENT_QUERY_ACTIVE_INTERRUPTS Hisi0181QueryActiveInterrupts;
static GPIO_CLIENT_CLEAR_ACTIVE_INTERRUPTS Hisi0181ClearActiveInterrupts;
static GPIO_CLIENT_QUERY_ENABLED_INTERRUPTS Hisi0181QueryEnabledInterrupts;

static inline uint32_t Hisi0181ReadReg(
    _In_ const HISI0181_CONTEXT *ctx,
    _In_ uint32_t offset
) {
    return (uint32_t)READ_REGISTER_ULONG(
        (PULONG)((uintptr_t)ctx->MmioBase + (uintptr_t)offset)
    );
}

static inline VOID Hisi0181WriteReg(
    _In_ const HISI0181_CONTEXT *ctx,
    _In_ uint32_t offset,
    _In_ uint32_t value
) {
    WRITE_REGISTER_ULONG(
        (PULONG)((uintptr_t)ctx->MmioBase + (uintptr_t)offset),
        (ULONG)value
    );
}

static inline VOID Hisi0181LockIrqIfPresent(
    _In_ HISI0181_CONTEXT *ctx,
    _In_ BANK_ID bankId
) {
    if (ctx->HasInterruptResource) {
        GPIO_CLX_AcquireInterruptLock(ctx, bankId);
    }
}

static inline VOID Hisi0181UnlockIrqIfPresent(
    _In_ HISI0181_CONTEXT *ctx,
    _In_ BANK_ID bankId
) {
    if (ctx->HasInterruptResource) {
        GPIO_CLX_ReleaseInterruptLock(ctx, bankId);
    }
}

static NTSTATUS GPIO_EXPORT Hisi0181PrepareController(
    _In_ WDFDEVICE Device,
    _In_ PVOID Context,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated
) {
    UNREFERENCED_PARAMETER(Device);
    UNREFERENCED_PARAMETER(ResourcesRaw);

    PHISI0181_CONTEXT ctx = (PHISI0181_CONTEXT)Context;
    if (ctx == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(ctx, sizeof(*ctx));

    BOOLEAN foundMemory = FALSE;
    PHYSICAL_ADDRESS mmioPhys = { 0 };
    SIZE_T mmioLength = 0;

    ULONG resourceCount = WdfCmResourceListGetCount(ResourcesTranslated);
    for (ULONG idx = 0u; idx < resourceCount; idx++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc =
            WdfCmResourceListGetDescriptor(ResourcesTranslated, idx);
        if (desc == NULL) {
            continue;
        }

        if (desc->Type == CmResourceTypeMemory && !foundMemory) {
            if (!Hisi0181HasSufficientMmioLength((uint64_t)desc->u.Memory.Length)) {
                Hisi0181LogError(
                    "MMIO resource too small: 0x%lx (need >= 0x%x)\n",
                    desc->u.Memory.Length,
                    HISI0181_MIN_MMIO_LENGTH
                );
                return STATUS_DEVICE_CONFIGURATION_ERROR;
            }
            mmioPhys = desc->u.Memory.Start;
            mmioLength = (SIZE_T)desc->u.Memory.Length;
            foundMemory = TRUE;
        } else if (desc->Type == CmResourceTypeInterrupt) {
            ctx->HasInterruptResource = TRUE;
        }
    }

    if (!foundMemory) {
        Hisi0181LogError("No MMIO resource found in _CRS\n");
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    PVOID mapped = MmMapIoSpaceEx(
        mmioPhys,
        mmioLength,
        PAGE_READWRITE | PAGE_NOCACHE
    );
    if (mapped == NULL) {
        Hisi0181LogError(
            "MmMapIoSpaceEx failed for PA 0x%llx len 0x%Ix\n",
            (unsigned long long)mmioPhys.QuadPart,
            mmioLength
        );
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ctx->MmioBase = mapped;
    ctx->MmioLength = mmioLength;

    // Intentionally do NOT reset DR/DDR/INTEN/INTMASK/+0xFFC here so unowned
    // pins (such as ACPI GED1 pin 9 on GPOA) remain completely undisturbed.
    Hisi0181LogInfo(
        "Prepared controller PA=0x%llx len=0x%Ix hasIrq=%u\n",
        (unsigned long long)mmioPhys.QuadPart,
        mmioLength,
        ctx->HasInterruptResource ? 1u : 0u
    );
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181ReleaseController(
    _In_ WDFDEVICE Device,
    _In_ PVOID Context
) {
    UNREFERENCED_PARAMETER(Device);

    PHISI0181_CONTEXT ctx = (PHISI0181_CONTEXT)Context;
    if (ctx == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (ctx->MmioBase != NULL) {
        // Only disable/mask pins explicitly owned by this driver; never touch
        // unowned pins or clear HiSilicon wrapper +0xFFC bit 0 (GED1 safety).
        if (ctx->OwnedInterruptMask != 0u) {
            uint32_t owned = ctx->OwnedInterruptMask;
            uint32_t curIntEn = Hisi0181ReadReg(ctx, HISI0181_REG_INTEN);
            Hisi0181WriteReg(
                ctx,
                HISI0181_REG_INTEN,
                Hisi0181ApplyIntEnable(curIntEn, owned, false)
            );
            uint32_t curIntMask = Hisi0181ReadReg(ctx, HISI0181_REG_INTMASK);
            Hisi0181WriteReg(
                ctx,
                HISI0181_REG_INTMASK,
                Hisi0181ApplyIntMask(curIntMask, owned, true)
            );
            uint32_t edgeOwned = owned & ctx->EdgeInterruptMask;
            if (edgeOwned != 0u) {
                Hisi0181WriteReg(ctx, HISI0181_REG_PORTA_EOI, edgeOwned);
            }
        }

        MmUnmapIoSpace(ctx->MmioBase, ctx->MmioLength);
        ctx->MmioBase = NULL;
        ctx->MmioLength = 0;
    }

    ctx->HasInterruptResource = FALSE;
    ctx->OwnedIoMask = 0u;
    ctx->OwnedInterruptMask = 0u;
    ctx->EdgeInterruptMask = 0u;

    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181StartController(
    _In_ PVOID Context,
    _In_ BOOLEAN RestoreContext,
    _In_ WDF_POWER_DEVICE_STATE PreviousPowerState
) {
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(RestoreContext);
    UNREFERENCED_PARAMETER(PreviousPowerState);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181StopController(
    _In_ PVOID Context,
    _In_ BOOLEAN SaveContext,
    _In_ WDF_POWER_DEVICE_STATE TargetState
) {
    UNREFERENCED_PARAMETER(Context);
    UNREFERENCED_PARAMETER(SaveContext);
    UNREFERENCED_PARAMETER(TargetState);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181QueryControllerBasicInformation(
    _In_ PVOID Context,
    _Out_ PCLIENT_CONTROLLER_BASIC_INFORMATION Information
) {
    UNREFERENCED_PARAMETER(Context);

    if (Information == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(Information, sizeof(*Information));
    Information->Version = GPIO_CONTROLLER_BASIC_INFORMATION_VERSION;
    Information->Size = sizeof(CLIENT_CONTROLLER_BASIC_INFORMATION);
    Information->TotalPins = (USHORT)HISI0181_PIN_COUNT;
    Information->NumberOfPinsPerBank = (UCHAR)HISI0181_PIN_COUNT;
    Information->DeviceIdleTimeout = 0u;

    Information->Flags.AsULONG = 0u;
    Information->Flags.MemoryMappedController = 1u;
    Information->Flags.FormatIoRequestsAsMasks = 1u;
    Information->Flags.ActiveInterruptsAutoClearOnRead = 0u;
    Information->Flags.DeviceIdlePowerMgmtSupported = 0u;
    Information->Flags.BankIdlePowerMgmtSupported = 0u;
    Information->Flags.EmulateDebouncing = 0u;
    Information->Flags.EmulateActiveBoth = 0u;
    Information->Flags.IndependentIoHwSupported = 0u;

    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181ConnectIoPins(
    _In_ PVOID Context,
    _In_ PGPIO_CONNECT_IO_PINS_PARAMETERS ConnectParameters
) {
    PHISI0181_CONTEXT ctx = (PHISI0181_CONTEXT)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || ConnectParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(ConnectParameters->BankId)) {
        return STATUS_INVALID_PARAMETER;
    }

    HISI0181_DIRECTION direction;
    if (ConnectParameters->ConnectMode == ConnectModeInput) {
        direction = Hisi0181DirectionInput;
    } else if (ConnectParameters->ConnectMode == ConnectModeOutput) {
        direction = Hisi0181DirectionOutput;
    } else {
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t pinMask = 0u;
    if (!Hisi0181BuildPinMask(
            ConnectParameters->PinNumberTable,
            (uint32_t)ConnectParameters->PinCount,
            &pinMask)) {
        return STATUS_INVALID_PARAMETER;
    }

    Hisi0181LockIrqIfPresent(ctx, ConnectParameters->BankId);

    uint32_t curDdr = Hisi0181ReadReg(ctx, HISI0181_REG_SWPORTA_DDR);
    uint32_t newDdr = Hisi0181ApplyDirection(curDdr, pinMask, direction);
    Hisi0181WriteReg(ctx, HISI0181_REG_SWPORTA_DDR, newDdr);

    if (direction == Hisi0181DirectionInput) {
        uint32_t curDeb = Hisi0181ReadReg(ctx, HISI0181_REG_PORTA_DEBOUNCE);
        uint32_t newDeb = Hisi0181ApplyDebounce(
            curDeb,
            pinMask,
            ConnectParameters->DebounceTimeout
        );
        Hisi0181WriteReg(ctx, HISI0181_REG_PORTA_DEBOUNCE, newDeb);
    }

    ctx->OwnedIoMask |= pinMask;

    Hisi0181UnlockIrqIfPresent(ctx, ConnectParameters->BankId);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181DisconnectIoPins(
    _In_ PVOID Context,
    _In_ PGPIO_DISCONNECT_IO_PINS_PARAMETERS DisconnectParameters
) {
    PHISI0181_CONTEXT ctx = (PHISI0181_CONTEXT)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || DisconnectParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(DisconnectParameters->BankId)) {
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t pinMask = 0u;
    if (!Hisi0181BuildPinMask(
            DisconnectParameters->PinNumberTable,
            DisconnectParameters->PinCount,
            &pinMask)) {
        return STATUS_INVALID_PARAMETER;
    }

    Hisi0181LockIrqIfPresent(ctx, DisconnectParameters->BankId);

    if (DisconnectParameters->DisconnectFlags.PreserveConfiguration == 0u) {
        uint32_t curDdr = Hisi0181ReadReg(ctx, HISI0181_REG_SWPORTA_DDR);
        uint32_t newDdr = Hisi0181ApplyDirection(
            curDdr,
            pinMask,
            Hisi0181DirectionInput
        );
        Hisi0181WriteReg(ctx, HISI0181_REG_SWPORTA_DDR, newDdr);

        uint32_t curDeb = Hisi0181ReadReg(ctx, HISI0181_REG_PORTA_DEBOUNCE);
        uint32_t newDeb = Hisi0181ApplyDebounce(curDeb, pinMask, 0u);
        Hisi0181WriteReg(ctx, HISI0181_REG_PORTA_DEBOUNCE, newDeb);
    }

    ctx->OwnedIoMask &= ~pinMask;

    Hisi0181UnlockIrqIfPresent(ctx, DisconnectParameters->BankId);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181ReadGpioPinsUsingMask(
    _In_ PVOID Context,
    _In_ PGPIO_READ_PINS_MASK_PARAMETERS ReadParameters
) {
    const HISI0181_CONTEXT *ctx = (const HISI0181_CONTEXT *)Context;
    if (ctx == NULL || ctx->MmioBase == NULL ||
        ReadParameters == NULL || ReadParameters->PinValues == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(ReadParameters->BankId)) {
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t regOffset = Hisi0181SelectReadRegisterOffset(
        ReadParameters->Flags.WriteConfiguredPins != 0u
    );
    uint32_t regVal = Hisi0181ReadReg(ctx, regOffset);
    *ReadParameters->PinValues = (ULONG64)regVal;
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181WriteGpioPinsUsingMask(
    _In_ PVOID Context,
    _In_ PGPIO_WRITE_PINS_MASK_PARAMETERS WriteParameters
) {
    const HISI0181_CONTEXT *ctx = (const HISI0181_CONTEXT *)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || WriteParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(WriteParameters->BankId)) {
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t curDr = Hisi0181ReadReg(ctx, HISI0181_REG_SWPORTA_DR);
    uint32_t newDr = 0u;
    if (!Hisi0181ApplyOutputWrite(
            curDr,
            WriteParameters->SetMask,
            WriteParameters->ClearMask,
            &newDr)) {
        return STATUS_INVALID_PARAMETER;
    }

    Hisi0181WriteReg(ctx, HISI0181_REG_SWPORTA_DR, newDr);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181EnableInterrupt(
    _In_ PVOID Context,
    _In_ PGPIO_ENABLE_INTERRUPT_PARAMETERS EnableParameters
) {
    PHISI0181_CONTEXT ctx = (PHISI0181_CONTEXT)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || EnableParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(EnableParameters->BankId) ||
        !Hisi0181IsValidPin(EnableParameters->PinNumber)) {
        return STATUS_INVALID_PARAMETER;
    }

    HISI0181_TRIGGER_MODE triggerMode;
    if (EnableParameters->InterruptMode == LevelSensitive) {
        triggerMode = Hisi0181TriggerLevel;
    } else if (EnableParameters->InterruptMode == Latched) {
        triggerMode = Hisi0181TriggerEdge;
    } else {
        return STATUS_INVALID_PARAMETER;
    }

    HISI0181_POLARITY polarity;
    if (EnableParameters->Polarity == InterruptActiveLow) {
        polarity = Hisi0181PolarityActiveLow;
    } else if (EnableParameters->Polarity == InterruptActiveHigh) {
        polarity = Hisi0181PolarityActiveHigh;
    } else if (EnableParameters->Polarity == InterruptActiveBoth) {
        polarity = Hisi0181PolarityActiveBoth;
    } else {
        return STATUS_INVALID_PARAMETER;
    }

    if (!Hisi0181ValidateInterruptConfig(triggerMode, polarity)) {
        return STATUS_NOT_SUPPORTED;
    }

    uint16_t pin = EnableParameters->PinNumber;
    uint32_t bit = Hisi0181PinBit(pin);

    Hisi0181LockIrqIfPresent(ctx, EnableParameters->BankId);

    // 1. Mask and disable this pin before reconfiguring mode/polarity.
    uint32_t regVal = Hisi0181ReadReg(ctx, HISI0181_REG_INTMASK);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_INTMASK,
        Hisi0181ApplyIntMask(regVal, bit, true)
    );

    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_INTEN);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_INTEN,
        Hisi0181ApplyIntEnable(regVal, bit, false)
    );

    // 2. Ensure pin is configured as input.
    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_SWPORTA_DDR);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_SWPORTA_DDR,
        Hisi0181ApplyDirection(regVal, bit, Hisi0181DirectionInput)
    );

    // 3. Program trigger type, polarity, and debounce strictly for this pin.
    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_INTTYPE_LEVEL);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_INTTYPE_LEVEL,
        Hisi0181ApplyIntTypeLevel(regVal, pin, triggerMode)
    );

    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_INT_POLARITY);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_INT_POLARITY,
        Hisi0181ApplyIntPolarity(regVal, pin, polarity)
    );

    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_PORTA_DEBOUNCE);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_PORTA_DEBOUNCE,
        Hisi0181ApplyDebounce(regVal, bit, EnableParameters->DebounceTimeout)
    );

    // 4. Clear any stale latched edge before unmasking.
    if (triggerMode == Hisi0181TriggerEdge) {
        Hisi0181WriteReg(ctx, HISI0181_REG_PORTA_EOI, bit);
    }

    ctx->EdgeInterruptMask = Hisi0181UpdateEdgeMask(
        ctx->EdgeInterruptMask,
        pin,
        triggerMode
    );
    ctx->OwnedInterruptMask |= bit;

    // 5. Ensure HiSilicon wrapper global IRQ bit 0 is enabled (preserve [31:1]).
    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_WRAPPER_IRQ_EN);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_WRAPPER_IRQ_EN,
        Hisi0181ApplyWrapperIrqEnable(regVal)
    );

    // 6. Unmask and enable this pin.
    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_INTMASK);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_INTMASK,
        Hisi0181ApplyIntMask(regVal, bit, false)
    );

    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_INTEN);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_INTEN,
        Hisi0181ApplyIntEnable(regVal, bit, true)
    );

    Hisi0181UnlockIrqIfPresent(ctx, EnableParameters->BankId);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181DisableInterrupt(
    _In_ PVOID Context,
    _In_ PGPIO_DISABLE_INTERRUPT_PARAMETERS DisableParameters
) {
    PHISI0181_CONTEXT ctx = (PHISI0181_CONTEXT)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || DisableParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(DisableParameters->BankId) ||
        !Hisi0181IsValidPin(DisableParameters->PinNumber)) {
        return STATUS_INVALID_PARAMETER;
    }

    uint16_t pin = DisableParameters->PinNumber;
    uint32_t bit = Hisi0181PinBit(pin);

    Hisi0181LockIrqIfPresent(ctx, DisableParameters->BankId);

    uint32_t regVal = Hisi0181ReadReg(ctx, HISI0181_REG_INTEN);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_INTEN,
        Hisi0181ApplyIntEnable(regVal, bit, false)
    );

    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_INTMASK);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_INTMASK,
        Hisi0181ApplyIntMask(regVal, bit, true)
    );

    if ((ctx->EdgeInterruptMask & bit) != 0u) {
        Hisi0181WriteReg(ctx, HISI0181_REG_PORTA_EOI, bit);
    }

    regVal = Hisi0181ReadReg(ctx, HISI0181_REG_PORTA_DEBOUNCE);
    Hisi0181WriteReg(
        ctx,
        HISI0181_REG_PORTA_DEBOUNCE,
        Hisi0181ApplyDebounce(regVal, bit, 0u)
    );

    ctx->EdgeInterruptMask &= ~bit;
    ctx->OwnedInterruptMask &= ~bit;

    Hisi0181UnlockIrqIfPresent(ctx, DisableParameters->BankId);
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181MaskInterrupts(
    _In_ PVOID Context,
    _In_ PGPIO_MASK_INTERRUPT_PARAMETERS MaskParameters
) {
    const HISI0181_CONTEXT *ctx = (const HISI0181_CONTEXT *)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || MaskParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(MaskParameters->BankId) ||
        !Hisi0181IsValidMask64(MaskParameters->PinMask)) {
        MaskParameters->FailedMask = MaskParameters->PinMask;
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t curMask = Hisi0181ReadReg(ctx, HISI0181_REG_INTMASK);
    uint32_t newMask = Hisi0181ApplyIntMask(
        curMask,
        (uint32_t)MaskParameters->PinMask,
        true
    );
    Hisi0181WriteReg(ctx, HISI0181_REG_INTMASK, newMask);

    MaskParameters->FailedMask = 0u;
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181UnmaskInterrupt(
    _In_ PVOID Context,
    _In_ PGPIO_ENABLE_INTERRUPT_PARAMETERS InterruptParameters
) {
    const HISI0181_CONTEXT *ctx = (const HISI0181_CONTEXT *)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || InterruptParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(InterruptParameters->BankId) ||
        !Hisi0181IsValidPin(InterruptParameters->PinNumber)) {
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t bit = Hisi0181PinBit(InterruptParameters->PinNumber);
    uint32_t curMask = Hisi0181ReadReg(ctx, HISI0181_REG_INTMASK);
    uint32_t newMask = Hisi0181ApplyIntMask(curMask, bit, false);
    Hisi0181WriteReg(ctx, HISI0181_REG_INTMASK, newMask);

    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181QueryActiveInterrupts(
    _In_ PVOID Context,
    _In_ PGPIO_QUERY_ACTIVE_INTERRUPTS_PARAMETERS QueryActiveParameters
) {
    const HISI0181_CONTEXT *ctx = (const HISI0181_CONTEXT *)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || QueryActiveParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(QueryActiveParameters->BankId)) {
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t intStatus = Hisi0181ReadReg(ctx, HISI0181_REG_INTSTATUS);
    QueryActiveParameters->ActiveMask = Hisi0181ComputeActiveInterrupts(
        intStatus,
        QueryActiveParameters->EnabledMask
    );
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181ClearActiveInterrupts(
    _In_ PVOID Context,
    _In_ PGPIO_CLEAR_ACTIVE_INTERRUPTS_PARAMETERS ClearParameters
) {
    const HISI0181_CONTEXT *ctx = (const HISI0181_CONTEXT *)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || ClearParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(ClearParameters->BankId)) {
        ClearParameters->FailedClearMask = ClearParameters->ClearActiveMask;
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t eoiMask = 0u;
    if (!Hisi0181ComputeEoiMask(
            ClearParameters->ClearActiveMask,
            ctx->EdgeInterruptMask,
            &eoiMask)) {
        ClearParameters->FailedClearMask = ClearParameters->ClearActiveMask;
        return STATUS_INVALID_PARAMETER;
    }

    if (eoiMask != 0u) {
        Hisi0181WriteReg(ctx, HISI0181_REG_PORTA_EOI, eoiMask);
    }

    ClearParameters->FailedClearMask = 0u;
    return STATUS_SUCCESS;
}

static NTSTATUS GPIO_EXPORT Hisi0181QueryEnabledInterrupts(
    _In_ PVOID Context,
    _In_ PGPIO_QUERY_ENABLED_INTERRUPTS_PARAMETERS QueryEnabledParameters
) {
    const HISI0181_CONTEXT *ctx = (const HISI0181_CONTEXT *)Context;
    if (ctx == NULL || ctx->MmioBase == NULL || QueryEnabledParameters == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!Hisi0181IsValidBank(QueryEnabledParameters->BankId)) {
        return STATUS_INVALID_PARAMETER;
    }

    // Mask by OwnedInterruptMask so GpioClx never sees or clears GED1's pin 9.
    uint32_t intEn = Hisi0181ReadReg(ctx, HISI0181_REG_INTEN);
    QueryEnabledParameters->EnabledMask = (ULONG64)(intEn & ctx->OwnedInterruptMask);
    return STATUS_SUCCESS;
}

static NTSTATUS Hisi0181EvtDriverDeviceAdd(
    _In_ WDFDRIVER Driver,
    _Inout_ PWDFDEVICE_INIT DeviceInit
) {
    WDF_OBJECT_ATTRIBUTES fdoAttributes;
    WDF_OBJECT_ATTRIBUTES_INIT(&fdoAttributes);

    NTSTATUS status = GPIO_CLX_ProcessAddDevicePreDeviceCreate(
        Driver,
        DeviceInit,
        &fdoAttributes
    );
    if (!NT_SUCCESS(status)) {
        Hisi0181LogError("PreDeviceCreate failed: 0x%08lx\n", status);
        return status;
    }

    WDFDEVICE device = NULL;
    status = WdfDeviceCreate(&DeviceInit, &fdoAttributes, &device);
    if (!NT_SUCCESS(status)) {
        Hisi0181LogError("WdfDeviceCreate failed: 0x%08lx\n", status);
        return status;
    }

    status = GPIO_CLX_ProcessAddDevicePostDeviceCreate(Driver, device);
    if (!NT_SUCCESS(status)) {
        Hisi0181LogError("PostDeviceCreate failed: 0x%08lx\n", status);
        return status;
    }

    return STATUS_SUCCESS;
}

static VOID Hisi0181EvtDriverUnload(
    _In_ WDFDRIVER Driver
) {
    NTSTATUS status = GPIO_CLX_UnregisterClient(Driver);
    if (!NT_SUCCESS(status)) {
        Hisi0181LogError("GPIO_CLX_UnregisterClient failed: 0x%08lx\n", status);
    }
}

__declspec(code_seg("INIT"))
NTSTATUS DriverEntry(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
) {
    WDF_DRIVER_CONFIG driverConfig;
    WDF_DRIVER_CONFIG_INIT(&driverConfig, Hisi0181EvtDriverDeviceAdd);
    driverConfig.EvtDriverUnload = Hisi0181EvtDriverUnload;

    WDFDRIVER driver = NULL;
    NTSTATUS status = WdfDriverCreate(
        DriverObject,
        RegistryPath,
        WDF_NO_OBJECT_ATTRIBUTES,
        &driverConfig,
        &driver
    );
    if (!NT_SUCCESS(status)) {
        Hisi0181LogError("WdfDriverCreate failed: 0x%08lx\n", status);
        return status;
    }

    GPIO_CLIENT_REGISTRATION_PACKET registrationPacket;
    RtlZeroMemory(&registrationPacket, sizeof(registrationPacket));
    registrationPacket.Version = GPIO_CLIENT_VERSION;
    registrationPacket.Size = sizeof(GPIO_CLIENT_REGISTRATION_PACKET);
    registrationPacket.Flags = GPIO_CLIENT_REGISTRATION_FLAGS_NONE;
    registrationPacket.ControllerContextSize = sizeof(HISI0181_CONTEXT);

    registrationPacket.CLIENT_PrepareController = Hisi0181PrepareController;
    registrationPacket.CLIENT_ReleaseController = Hisi0181ReleaseController;
    registrationPacket.CLIENT_StartController = Hisi0181StartController;
    registrationPacket.CLIENT_StopController = Hisi0181StopController;
    registrationPacket.CLIENT_QueryControllerBasicInformation =
        Hisi0181QueryControllerBasicInformation;

    registrationPacket.CLIENT_ConnectIoPins = Hisi0181ConnectIoPins;
    registrationPacket.CLIENT_DisconnectIoPins = Hisi0181DisconnectIoPins;
    registrationPacket.CLIENT_ReadGpioPinsUsingMask = Hisi0181ReadGpioPinsUsingMask;
    registrationPacket.CLIENT_WriteGpioPinsUsingMask = Hisi0181WriteGpioPinsUsingMask;

    registrationPacket.CLIENT_EnableInterrupt = Hisi0181EnableInterrupt;
    registrationPacket.CLIENT_DisableInterrupt = Hisi0181DisableInterrupt;
    registrationPacket.CLIENT_MaskInterrupts = Hisi0181MaskInterrupts;
    registrationPacket.CLIENT_UnmaskInterrupt = Hisi0181UnmaskInterrupt;
    registrationPacket.CLIENT_QueryActiveInterrupts = Hisi0181QueryActiveInterrupts;
    registrationPacket.CLIENT_ClearActiveInterrupts = Hisi0181ClearActiveInterrupts;
    registrationPacket.CLIENT_QueryEnabledInterrupts = Hisi0181QueryEnabledInterrupts;

    status = GPIO_CLX_RegisterClient(driver, &registrationPacket, RegistryPath);
    if (!NT_SUCCESS(status)) {
        Hisi0181LogError("GPIO_CLX_RegisterClient failed: 0x%08lx\n", status);
        return status;
    }

    return STATUS_SUCCESS;
}
