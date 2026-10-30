#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/misc/esp32_reg.h"
#include "hw/misc/led.h"
#include "qemu/timer.h"

#define TYPE_ESP32_LEDC "misc.esp32.ledc"
#define ESP32_LEDC(obj) OBJECT_CHECK(Esp32LEDCState, (obj), TYPE_ESP32_LEDC)
#define ESP32_LEDC_TIMER_CNT 8
#define ESP32_LEDC_CHANNEL_CNT 16
#define ESP32_LEDC_REG_COUNT ((0x190 + 4) / 4)

typedef struct Esp32LEDCState {
    SysBusDevice parent_object;
    MemoryRegion iomem;
    /* Every register as the guest last wrote it, with the self-clearing bits (LSCHn PARA_UP,
     * CHn DUTY_START, LSTIMERn PARA_UP) already cleared -- what the real peripheral reads back.
     * The raw written value is still mirrored to the Core, which drives the pin waveform. */
    uint32_t regs[ESP32_LEDC_REG_COUNT];
    uint32_t duty_r[ESP32_LEDC_CHANNEL_CNT];        /* duty in effect once the last update is over */
    int64_t timer_epoch_ns[ESP32_LEDC_TIMER_CNT];   /* virtual time the counter last restarted */
    uint32_t timer_frozen[ESP32_LEDC_TIMER_CNT];    /* counter value while the timer is paused */
    /* Duty update started by CONF1.DUTY_START (a plain update is a 1-step fade of scale 0): the
     * start duty takes effect at the first counter overflow, then DUTY_SCALE every DUTY_CYCLE
     * periods, DUTY_NUM times; DUTY_CHNG_END is raised at the last step. */
    bool fade_active[ESP32_LEDC_CHANNEL_CNT];
    uint32_t fade_prev_duty[ESP32_LEDC_CHANNEL_CNT];  /* in effect until the first overflow */
    uint32_t fade_start_duty[ESP32_LEDC_CHANNEL_CNT];
    uint32_t fade_conf1[ESP32_LEDC_CHANNEL_CNT];
    long double fade_first_ns[ESP32_LEDC_CHANNEL_CNT];  /* first overflow after DUTY_START */
    long double fade_step_ns[ESP32_LEDC_CHANNEL_CNT];   /* DUTY_CYCLE counter periods */
    int64_t fade_end_ns[ESP32_LEDC_CHANNEL_CNT];        /* last step: DUTY_CHNG_END */
    QEMUTimer fade_end_timer[ESP32_LEDC_CHANNEL_CNT];
    LEDState led[ESP32_LEDC_CHANNEL_CNT];
    qemu_irq ledc_sync[1];
    qemu_irq irq;
} Esp32LEDCState;

REG32(LEDC_CONF_REG, 0x190)

#define ESP32_LEDC_SYNC "esp32_ledc_sync"

#define LEDC_REG_GROUP(name, base) \
    REG32(name ## _CONF0_REG, (base)) \
    REG32(name ## _CONF1_REG, ((base) + 0x00C)) \
    REG32(name ## _DUTY_REG, ((base) + 0x008)) \
    REG32(name ## _DUTY_R_REG, ((base) + 0x010))

#define LEDC_TIMER_REG_GROUP(name, base) \
    REG32(name ## _CONF_REG, (base)) \
    REG32(name ## _VALUE_REG, ((base) + 0x004))

LEDC_REG_GROUP(LEDC_HSCH0, 0x000)
LEDC_REG_GROUP(LEDC_HSCH1, 0x014)
LEDC_REG_GROUP(LEDC_HSCH2, 0x028)
LEDC_REG_GROUP(LEDC_HSCH3, 0x03C)
LEDC_REG_GROUP(LEDC_HSCH4, 0x050)
LEDC_REG_GROUP(LEDC_HSCH5, 0x064)
LEDC_REG_GROUP(LEDC_HSCH6, 0x078)
LEDC_REG_GROUP(LEDC_HSCH7, 0x08C)

LEDC_REG_GROUP(LEDC_LSCH0, 0x0A0)
LEDC_REG_GROUP(LEDC_LSCH1, 0x0B4)
LEDC_REG_GROUP(LEDC_LSCH2, 0x0C8)
LEDC_REG_GROUP(LEDC_LSCH3, 0x0DC)
LEDC_REG_GROUP(LEDC_LSCH4, 0x0F0)
LEDC_REG_GROUP(LEDC_LSCH5, 0x104)
LEDC_REG_GROUP(LEDC_LSCH6, 0x118)
LEDC_REG_GROUP(LEDC_LSCH7, 0x12C)

LEDC_TIMER_REG_GROUP(LEDC_HSTIMER0, 0x140)
LEDC_TIMER_REG_GROUP(LEDC_HSTIMER1, 0x148)
LEDC_TIMER_REG_GROUP(LEDC_HSTIMER2, 0x150)
LEDC_TIMER_REG_GROUP(LEDC_HSTIMER3, 0x158)

LEDC_TIMER_REG_GROUP(LEDC_LSTIMER0, 0x160)
LEDC_TIMER_REG_GROUP(LEDC_LSTIMER1, 0x168)
LEDC_TIMER_REG_GROUP(LEDC_LSTIMER2, 0x170)
LEDC_TIMER_REG_GROUP(LEDC_LSTIMER3, 0x178)

REG32(LEDC_INT_RAW_REG, 0x180)
REG32(LEDC_INT_ST_REG, 0x184)
REG32(LEDC_INT_ENA_REG, 0x188)
REG32(LEDC_INT_CLR_REG, 0x18C)
