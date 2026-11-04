/*
 * ESP32 pulse counter (PCNT)
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/misc/esp32_pcnt.h"
#include "../softmmu/simuliface.h"
#include "../softmmu/vnext_b.h"

/* Counters, events and the glitch filter live in the Core, which sees every pad edge at its instant
 * (Esp32Adapter PCNT engine). This model keeps the registers the firmware reads back, mirrors every
 * configuration write to the Core, reads the counters from the vNext-B snapshot after syncing (as a
 * GPIO_IN read) and latches the events the Core reports into STATUS_Un / INT_RAW. Without vNext-B there
 * is no Core to count: the counters read 0, as a unit whose inputs never toggle. */

static Esp32PcntState *esp32_pcnt_device;

static void esp32_pcnt_update_irq(Esp32PcntState *s)
{
    qemu_set_irq(s->irq, (s->int_raw & s->int_ena) != 0);
}

void esp32_pcnt_vnext_event(uint64_t address, uint64_t value)
{
    Esp32PcntState *s = esp32_pcnt_device;
    if (!s) return;
    const hwaddr offset = address - s->iomem.addr;
    if (offset < A_PCNT_U0_STATUS || offset >= A_PCNT_U0_STATUS + 4 * ESP32_PCNT_UNITS) return;
    const int unit = (offset - A_PCNT_U0_STATUS) / 4;
    s->status[unit] = (uint32_t)value;
    s->int_raw |= 1u << unit;
    esp32_pcnt_update_irq(s);
}

static uint64_t esp32_pcnt_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32PcntState *s = ESP32_PCNT(opaque);
    if (addr < A_PCNT_U0_CNT) {
        const int unit = addr / 12;
        switch (addr % 12) {
        case 0: return s->conf0[unit];
        case 4: return s->conf1[unit];
        default: return s->conf2[unit];
        }
    }
    switch (addr) {
    case A_PCNT_U0_CNT ... A_PCNT_U0_CNT + 4 * ESP32_PCNT_UNITS - 4:
        /* The count at this very instant: the barrier syncs the Core first. */
        vnext_b_lockstep_input_barrier();
        return vnext_b_pcnt_count((addr - A_PCNT_U0_CNT) / 4);
    case A_PCNT_INT_RAW:
        vnext_b_lockstep_input_barrier();
        return s->int_raw;
    case A_PCNT_INT_ST:
        vnext_b_lockstep_input_barrier();
        return s->int_raw & s->int_ena;
    case A_PCNT_INT_ENA:
        return s->int_ena;
    case A_PCNT_U0_STATUS ... A_PCNT_U0_STATUS + 4 * ESP32_PCNT_UNITS - 4:
        vnext_b_lockstep_input_barrier();
        return s->status[(addr - A_PCNT_U0_STATUS) / 4];
    case A_PCNT_CTRL:
        return s->ctrl;
    case A_PCNT_DATE:
        return 0x14122600;
    }
    return 0;
}

static void esp32_pcnt_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    Esp32PcntState *s = ESP32_PCNT(opaque);
    if (addr < A_PCNT_U0_CNT) {
        const int unit = addr / 12;
        switch (addr % 12) {
        case 0: s->conf0[unit] = value; break;
        case 4: s->conf1[unit] = value; break;
        default: s->conf2[unit] = value; break;
        }
        writeReg(s->iomem.addr + addr, value);
        return;
    }
    switch (addr) {
    case A_PCNT_INT_ENA:
        s->int_ena = value & 0xFFu;
        writeReg(s->iomem.addr + addr, s->int_ena); /* the Core syncs every event while one is armed */
        esp32_pcnt_update_irq(s);
        break;
    case A_PCNT_INT_CLR:
        /* STATUS_Un keeps the events latched with the last interrupt (TRM, "_LAT"): ESP-IDF's service
         * clears the interrupt before its handler reads them. */
        s->int_raw &= ~value;
        esp32_pcnt_update_irq(s);
        break;
    case A_PCNT_CTRL:
        s->ctrl = value;
        writeReg(s->iomem.addr + addr, value);
        break;
    }
}

static const MemoryRegionOps esp32_pcnt_ops = {
    .read = esp32_pcnt_read,
    .write = esp32_pcnt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* Reset values from ESP-IDF pcnt_reg.h: filter on (16 APB cycles), zero / high / low limit events on,
 * every unit held in reset (PCNT_CTRL 0x5555). */
static void esp32_pcnt_reset(DeviceState *dev)
{
    Esp32PcntState *s = ESP32_PCNT(dev);
    for (int unit = 0; unit < ESP32_PCNT_UNITS; unit++) {
        s->conf0[unit] = 0x00003c10;
        s->conf1[unit] = 0;
        s->conf2[unit] = 0;
        s->status[unit] = 0;
    }
    s->ctrl = 0x5555;
    s->int_raw = 0;
    s->int_ena = 0;
    qemu_irq_lower(s->irq);
}

static void esp32_pcnt_init(Object *obj)
{
    Esp32PcntState *s = ESP32_PCNT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    memory_region_init_io(&s->iomem, obj, &esp32_pcnt_ops, s, TYPE_ESP32_PCNT, 0x100);
    /* writeReg() may replay the guest store (vNext-B backpressure), see hw/i2c/esp32_i2c.c. */
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    esp32_pcnt_device = s;
}

static void esp32_pcnt_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->reset = esp32_pcnt_reset;
}

static const TypeInfo esp32_pcnt_info = {
    .name = TYPE_ESP32_PCNT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32PcntState),
    .instance_init = esp32_pcnt_init,
    .class_init = esp32_pcnt_class_init,
};

static void esp32_pcnt_register_types(void)
{
    type_register_static(&esp32_pcnt_info);
}

type_init(esp32_pcnt_register_types)
