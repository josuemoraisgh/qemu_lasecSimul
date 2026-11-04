#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"

#define TYPE_ESP32_PCNT "misc.esp32.pcnt"
#define ESP32_PCNT(obj) OBJECT_CHECK(Esp32PcntState, (obj), TYPE_ESP32_PCNT)

#define ESP32_PCNT_UNITS 8

/* Pulse counter (ESP32 TRM, PCNT). The Core counts the edges (Esp32Adapter PCNT engine, which sees every
 * pad edge at its instant); this model keeps the registers, reads the counters from the vNext-B
 * snapshot and raises the interrupt when the Core reports an event (esp32_pcnt_vnext_event). */
typedef struct Esp32PcntState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t conf0[ESP32_PCNT_UNITS];
    uint32_t conf1[ESP32_PCNT_UNITS];
    uint32_t conf2[ESP32_PCNT_UNITS];
    uint32_t status[ESP32_PCNT_UNITS];
    uint32_t ctrl;
    uint32_t int_raw;
    uint32_t int_ena;
} Esp32PcntState;

REG32(PCNT_U0_CONF0, 0x00)
REG32(PCNT_U0_CNT, 0x60)
REG32(PCNT_INT_RAW, 0x80)
REG32(PCNT_INT_ST, 0x84)
REG32(PCNT_INT_ENA, 0x88)
REG32(PCNT_INT_CLR, 0x8c)
REG32(PCNT_U0_STATUS, 0x90)
REG32(PCNT_CTRL, 0xb0)
REG32(PCNT_DATE, 0xfc)

/* vNext-B: an event the Core latched for unit `unit` (STATUS_Un value), pushed through C2A. */
void esp32_pcnt_vnext_event(uint64_t address, uint64_t value);
