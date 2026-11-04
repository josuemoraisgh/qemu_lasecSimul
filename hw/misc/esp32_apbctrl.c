/*
 * ESP32 APB_CTRL (SYSCON)
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/misc/esp32_apbctrl.h"
#include "hw/misc/esp32_rtc_cntl.h"

static Esp32ApbCtrlState *esp32_apbctrl_device;

void esp32_apbctrl_saradc(Esp32SaradcDig *out)
{
    memset(out, 0, sizeof(*out));
    Esp32ApbCtrlState *s = esp32_apbctrl_device;
    if (!s) return;
    const uint32_t ctrl = s->regs[R_APBCTRL_SARADC_CTRL];
    out->to_i2s = FIELD_EX32(ctrl, APBCTRL_SARADC_CTRL, DATA_TO_I2S);
    out->unit = FIELD_EX32(ctrl, APBCTRL_SARADC_CTRL, SAR_SEL);
    out->len = 1 + (out->unit ? FIELD_EX32(ctrl, APBCTRL_SARADC_CTRL, SAR2_PATT_LEN)
                              : FIELD_EX32(ctrl, APBCTRL_SARADC_CTRL, SAR1_PATT_LEN));
    out->format2 = FIELD_EX32(ctrl, APBCTRL_SARADC_CTRL, DATA_SAR_SEL);
    out->inv = out->unit ? FIELD_EX32(s->regs[R_APBCTRL_SARADC_CTRL2], APBCTRL_SARADC_CTRL2, SAR2_INV)
                         : FIELD_EX32(s->regs[R_APBCTRL_SARADC_CTRL2], APBCTRL_SARADC_CTRL2, SAR1_INV);
    /* PATT_TAB1..4: the first entry in the top byte of TAB1 (ESP-IDF adc_ll_digi_set_pattern_table) */
    const unsigned tab = out->unit ? R_APBCTRL_SARADC_SAR2_PATT_TAB1 : R_APBCTRL_SARADC_SAR1_PATT_TAB1;
    for (unsigned i = 0; i < 16; ++i) out->pattern[i] = (s->regs[tab + i / 4] >> (24 - 8 * (i % 4))) & 0xFF;
}

uint32_t esp32_apbctrl_pre_div(void)
{
    return esp32_apbctrl_device ? FIELD_EX32(esp32_apbctrl_device->regs[R_APBCTRL_SYSCLK_CONF], APBCTRL_SYSCLK_CONF, PRE_DIV_CNT) : 0;
}

static uint64_t esp32_apbctrl_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32ApbCtrlState *s = ESP32_APBCTRL(opaque);
    return addr / 4 < ESP32_APBCTRL_REGS ? s->regs[addr / 4] : 0;
}

static void esp32_apbctrl_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    Esp32ApbCtrlState *s = ESP32_APBCTRL(opaque);
    if (addr / 4 >= ESP32_APBCTRL_REGS || addr == A_APBCTRL_DATE) return;
    const uint32_t old = s->regs[addr / 4];
    s->regs[addr / 4] = value;
    if (addr == A_APBCTRL_SYSCLK_CONF && FIELD_EX32(old ^ (uint32_t)value, APBCTRL_SYSCLK_CONF, PRE_DIV_CNT)) {
        qemu_irq_pulse(s->clk_update); /* rtc_clk_cpu_freq_to_xtal(): the divider of XTAL/RC_FAST */
    }
}

static const MemoryRegionOps esp32_apbctrl_ops = {
    .read = esp32_apbctrl_read,
    .write = esp32_apbctrl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_apbctrl_reset(DeviceState *dev)
{
    Esp32ApbCtrlState *s = ESP32_APBCTRL(dev);
    memset(s->regs, 0, sizeof(s->regs));
    /* ESP32 TRM reset values */
    s->regs[R_APBCTRL_XTAL_TICK_CONF] = 39;
    s->regs[R_APBCTRL_PLL_TICK_CONF] = 79;
    s->regs[R_APBCTRL_CK8M_TICK_CONF] = 11;
    s->regs[R_APBCTRL_SARADC_CTRL] = 0x007F8240;
    s->regs[R_APBCTRL_SARADC_CTRL2] = 0x000001FE;
    s->regs[R_APBCTRL_SARADC_FSM] = 0x0208FF08;
    for (unsigned i = 0; i < 4; ++i) {
        s->regs[R_APBCTRL_SARADC_SAR1_PATT_TAB1 + i] = 0x0F0F0F0F;
        s->regs[R_APBCTRL_SARADC_SAR2_PATT_TAB1 + i] = 0x0F0F0F0F;
    }
    s->regs[R_APBCTRL_APLL_TICK_CONF] = 99;
    s->regs[R_APBCTRL_DATE] = 0x16042000 | 0x80000000; /* the MSB marks ECO3 silicon (esp_efuse_get_chip_ver) */
}

static void esp32_apbctrl_init(Object *obj)
{
    Esp32ApbCtrlState *s = ESP32_APBCTRL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    memory_region_init_io(&s->iomem, obj, &esp32_apbctrl_ops, s, TYPE_ESP32_APBCTRL, 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->clk_update, ESP32_RTC_CLK_UPDATE_GPIO, 1);
    esp32_apbctrl_device = s;
}

static void esp32_apbctrl_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->reset = esp32_apbctrl_reset;
}

static const TypeInfo esp32_apbctrl_info = {
    .name = TYPE_ESP32_APBCTRL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32ApbCtrlState),
    .instance_init = esp32_apbctrl_init,
    .class_init = esp32_apbctrl_class_init,
};

static void esp32_apbctrl_register_types(void)
{
    type_register_static(&esp32_apbctrl_info);
}

type_init(esp32_apbctrl_register_types)
