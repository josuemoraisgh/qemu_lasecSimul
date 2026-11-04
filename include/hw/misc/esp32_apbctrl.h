#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"

#define TYPE_ESP32_APBCTRL "misc.esp32.apbctrl"
#define ESP32_APBCTRL(obj) OBJECT_CHECK(Esp32ApbCtrlState, (obj), TYPE_ESP32_APBCTRL)

#define ESP32_APBCTRL_REGS (0x80 / 4)

REG32(APBCTRL_SYSCLK_CONF, 0x00)
    FIELD(APBCTRL_SYSCLK_CONF, PRE_DIV_CNT, 0, 10)
REG32(APBCTRL_XTAL_TICK_CONF, 0x04)
REG32(APBCTRL_PLL_TICK_CONF, 0x08)
REG32(APBCTRL_CK8M_TICK_CONF, 0x0c)
REG32(APBCTRL_SARADC_CTRL, 0x10)
    FIELD(APBCTRL_SARADC_CTRL, SAR_SEL, 5, 1)
    FIELD(APBCTRL_SARADC_CTRL, SAR1_PATT_LEN, 15, 4)
    FIELD(APBCTRL_SARADC_CTRL, SAR2_PATT_LEN, 19, 4)
    FIELD(APBCTRL_SARADC_CTRL, DATA_SAR_SEL, 25, 1)
    FIELD(APBCTRL_SARADC_CTRL, DATA_TO_I2S, 26, 1)
REG32(APBCTRL_SARADC_CTRL2, 0x14)
    FIELD(APBCTRL_SARADC_CTRL2, SAR1_INV, 9, 1)
    FIELD(APBCTRL_SARADC_CTRL2, SAR2_INV, 10, 1)
REG32(APBCTRL_SARADC_FSM, 0x18)
REG32(APBCTRL_SARADC_SAR1_PATT_TAB1, 0x1c)
REG32(APBCTRL_SARADC_SAR2_PATT_TAB1, 0x2c)
REG32(APBCTRL_APLL_TICK_CONF, 0x3c)
REG32(APBCTRL_DATE, 0x7c)

/* APB_CTRL / SYSCON (ESP32 TRM, Reset and Clock; On-Chip Sensors, DIG ADC controller): the registers with
 * their reset values. It was an unimplemented stub: the SAR ADC digital controller (the I2S0 ADC mode)
 * and the SYSCLK divider were lost. */
typedef struct Esp32ApbCtrlState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq clk_update;    /* "clk-update": SYSCLK_CONF changed the CPU/APB divider (esp32_clk_update) */
    uint32_t regs[ESP32_APBCTRL_REGS];
} Esp32ApbCtrlState;

/* SYSCLK_CONF.PRE_DIV_CNT: CPU_CLK = XTAL (or RC_FAST) / (PRE_DIV_CNT + 1), and APB_CLK with it. */
uint32_t esp32_apbctrl_pre_div(void);

/* The SAR ADC digital controller as I2S0's ADC mode reads it: DATA_TO_I2S, the unit (SAR_SEL), the
 * pattern table of that unit (each entry: channel [7:4], bit width [3:2], attenuation [1:0]) and its
 * length, the output format (DATA_SAR_SEL) and the inversion. */
typedef struct Esp32SaradcDig {
    bool to_i2s;
    unsigned unit;
    unsigned len;
    uint8_t pattern[16];
    bool format2;
    bool inv;
} Esp32SaradcDig;
void esp32_apbctrl_saradc(Esp32SaradcDig *out);
