/*
 * ESP32 RTC_CNTL (RTC block controller) device
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/crc32c.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/misc/esp32_reg.h"
#include "hw/misc/esp32_rtc_cntl.h"
#include "hw/nvram/esp32_efuse.h"
#include "hw/misc/esp32_rtcio.h"
#include "hw/gpio/esp32_gpio.h"
#include "hw/misc/esp32_sens.h"
#include "../softmmu/simuliface.h"


static void esp32_rtc_update_cpu_stall(Esp32RtcCntlState* s);
static void esp32_rtc_update_clk(Esp32RtcCntlState* s);

/* Wakeup sources (ESP-IDF soc/rtc.h, RTC_*_TRIG_EN): the same bits in WAKEUP_ENA and WAKEUP_CAUSE. */
#define ESP32_RTC_EXT0_TRIG   BIT(0)
#define ESP32_RTC_EXT1_TRIG   BIT(1)
#define ESP32_RTC_GPIO_TRIG   BIT(2)
#define ESP32_RTC_TIMER_TRIG  BIT(3)
#define ESP32_RTC_TOUCH_TRIG  BIT(8)
/* RTC_CNTL_INT_RAW */
#define ESP32_RTC_SLP_WAKEUP_INT BIT(0)
#define ESP32_RTC_TOUCH_INT      BIT(6)
#define ESP32_RTC_MAIN_TIMER_INT BIT(8)

static Esp32RtcCntlState *esp32_rtc_cntl_device;

static uint32_t *esp32_rtc_reg(Esp32RtcCntlState *s, hwaddr addr)
{
    return &s->regs[addr / 4];
}

static uint64_t esp32_rtc_now_ticks(Esp32RtcCntlState *s)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->time_base_ns, s->rtc_slowclk_freq, NANOSECONDS_PER_SECOND);
}

static void esp32_rtc_update_irq(Esp32RtcCntlState *s)
{
    qemu_set_irq(s->irq, (s->int_raw & *esp32_rtc_reg(s, A_RTC_CNTL_INT_ENA)) != 0);
}

/* LASECSIMUL_RTC_TRACE=1: sleep entries and wakeups (stderr). */
static bool esp32_rtc_trace(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *v = getenv("LASECSIMUL_RTC_TRACE");
        enabled = v && *v && v[0] != '0';
    }
    return enabled;
}

static void esp32_rtc_wake_finish(Esp32RtcCntlState *s, uint32_t cause)
{
    s->sleeping = false;
    s->sleep_wake_pending = false;
    timer_del(&s->sleep_timer);
    uint32_t *wakeup = esp32_rtc_reg(s, A_RTC_CNTL_WAKEUP_STATE);
    *wakeup = FIELD_DP32(*wakeup, RTC_CNTL_WAKEUP_STATE, WAKEUP_CAUSE, cause);
    uint32_t *state0 = esp32_rtc_reg(s, A_RTC_CNTL_STATE0);
    *state0 = FIELD_DP32(*state0, RTC_CNTL_STATE0, SLEEP_EN, 0);
    if (cause & ESP32_RTC_TIMER_TRIG) s->int_raw |= ESP32_RTC_MAIN_TIMER_INT;
    if (s->sleep_deep) {
        /* Deep sleep ends in a digital reset (the boot ROM prints rst:0x5 (DEEPSLEEP_RESET)); the RTC
         * domain, RTC memory and these registers stay. */
        s->reset_cause[0] = ESP32_DEEPSLEEP_RESET;
        s->reset_cause[1] = ESP32_DEEPSLEEP_RESET;
        qemu_set_irq(s->dig_power_down, 0);
        esp32_rtc_update_cpu_stall(s);
        qemu_irq_pulse(s->dig_reset_req);
        return;
    }
    s->int_raw |= ESP32_RTC_SLP_WAKEUP_INT;
    qemu_set_irq(s->dig_clock_gate, 0); /* the clocks first, then the cores run */
    esp32_rtc_update_irq(s);
    esp32_rtc_update_cpu_stall(s);
}

/* Wake callbacks run outside the vCPU. Publish the Core clock restore first; retry while its lane is full so
 * the peripherals resume before the RTC releases the guest cores. */
static void esp32_rtc_wake_retry(void *opaque)
{
    Esp32RtcCntlState *s = opaque;
    if (!s->sleeping || !s->sleep_wake_pending) return;
    if (writeReg(0x3FF48FF4, 0) != VNEXT_PUBLISHED) {
        timer_mod_ns(&s->sleep_wake_retry_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000);
        return;
    }
    const uint32_t cause = s->sleep_wake_cause;
    s->sleep_wake_pending = false;
    esp32_rtc_wake_finish(s, cause);
}

static void esp32_rtc_wake(Esp32RtcCntlState *s, uint32_t cause)
{
    if (esp32_rtc_trace())
        fprintf(stderr, "[RTC] wake cause=0x%x sleeping=%d deep=%d now=%" PRId64 "\n", cause, s->sleeping,
                s->sleep_deep, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    if (!s->sleeping || s->sleep_wake_pending) return;
    if (!s->sleep_deep && writeReg(0x3FF48FF4, 0) != VNEXT_PUBLISHED) {
        s->sleep_wake_pending = true;
        s->sleep_wake_cause = cause;
        timer_mod_ns(&s->sleep_wake_retry_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000);
        return;
    }
    esp32_rtc_wake_finish(s, cause);
}

/* ext0: one RTC GPIO (RTC_IO_EXT_WAKEUP0.SEL) at EXT_WAKEUP0_LV; ext1: the RTC GPIOs of EXT_WAKEUP1.SEL,
 * any high (EXT_WAKEUP1_LV 1) or all low (0); GPIO (light sleep only, the digital GPIO stays powered): a pin
 * with GPIO_PINn.WAKEUP_ENABLE at its INT_TYPE level. All are level wakeups. */
static void esp32_rtc_check_pads(Esp32RtcCntlState *s)
{
    if (!s->sleeping) return;
    const uint32_t ena = FIELD_EX32(*esp32_rtc_reg(s, A_RTC_CNTL_WAKEUP_STATE), RTC_CNTL_WAKEUP_STATE, WAKEUP_ENA);
    const uint32_t conf = *esp32_rtc_reg(s, A_RTC_CNTL_EXT_WAKEUP_CONF);
    uint32_t cause = 0;
    if (ena & ESP32_RTC_EXT0_TRIG) {
        const bool level = esp32_rtcio_pad_level(esp32_rtcio_gpio_of(esp32_rtcio_ext0_sel()));
        if (level == FIELD_EX32(conf, RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP0_LV)) cause |= ESP32_RTC_EXT0_TRIG;
    }
    if (ena & ESP32_RTC_EXT1_TRIG) {
        const uint32_t sel = FIELD_EX32(*esp32_rtc_reg(s, A_RTC_CNTL_EXT_WAKEUP1), RTC_CNTL_EXT_WAKEUP1, SEL);
        uint32_t high = 0;
        for (unsigned rtc = 0; rtc < 18; rtc++)
            if (((sel >> rtc) & 1) && esp32_rtcio_pad_level(esp32_rtcio_gpio_of(rtc))) high |= 1u << rtc;
        const bool any_high = FIELD_EX32(conf, RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP1_LV);
        if (sel && (any_high ? high != 0 : high == 0)) {
            cause |= ESP32_RTC_EXT1_TRIG;
            *esp32_rtc_reg(s, A_RTC_CNTL_EXT_WAKEUP1_STATUS) |= any_high ? high : sel;
        }
    }
    if ((ena & ESP32_RTC_GPIO_TRIG) && !s->sleep_deep && esp32_gpio_wakeup_pending()) cause |= ESP32_RTC_GPIO_TRIG;
    if (cause) esp32_rtc_wake(s, cause);
}

void esp32_rtc_cntl_pads_changed(void)
{
    if (esp32_rtc_cntl_device) esp32_rtc_check_pads(esp32_rtc_cntl_device);
}

bool esp32_rtc_cntl_touch_timer_enabled(void)
{
    Esp32RtcCntlState *s = esp32_rtc_cntl_device;
    return s && (*esp32_rtc_reg(s, A_RTC_CNTL_STATE0) & BIT(23));
}

uint32_t esp32_rtc_cntl_slow_clk_hz(void)
{
    Esp32RtcCntlState *s = esp32_rtc_cntl_device;
    return s && s->rtc_slowclk_freq ? s->rtc_slowclk_freq : 150000;
}

void esp32_rtc_cntl_touch_interrupt(void)
{
    Esp32RtcCntlState *s = esp32_rtc_cntl_device;
    if (!s) return;
    s->int_raw |= ESP32_RTC_TOUCH_INT;
    esp32_rtc_update_irq(s);
    const uint32_t ena = FIELD_EX32(*esp32_rtc_reg(s, A_RTC_CNTL_WAKEUP_STATE), RTC_CNTL_WAKEUP_STATE, WAKEUP_ENA);
    if (s->sleeping && (ena & ESP32_RTC_TOUCH_TRIG)) esp32_rtc_wake(s, ESP32_RTC_TOUCH_TRIG);
}

static void esp32_rtc_sleep_timer_cb(void *opaque)
{
    esp32_rtc_wake((Esp32RtcCntlState *)opaque, ESP32_RTC_TIMER_TRIG);
}

/* SLEEP_EN: both cores stall until an enabled wakeup source fires. The RTC timer wakeup at SLP_VAL (48
 * bits of RTC slow clock ticks); ext0/ext1 at a pad level, checked now and at every
 * pad change. Deep sleep turns the digital domain off: the peripherals the Core models at the pads stop
 * driving them (the same signal as their reset, see esp32_soc_reset) and nothing digital counts -- the
 * timer-group watchdogs would otherwise end the sleep in a TGnWDT_SYS_RESET (dig-power-down). */
static void esp32_rtc_sleep_start(Esp32RtcCntlState *s)
{
    if (s->sleeping) return;
    s->sleep_deep = FIELD_EX32(*esp32_rtc_reg(s, A_RTC_CNTL_DIG_PWC), RTC_CNTL_DIG_PWC, DG_WRAP_PD_EN);
    if (s->sleep_deep) writeReg(0x3FF48FFC, 1); /* first: may replay this store (vNext-B) */
    else {
        /* bit 0 gates APB/REF_TICK peripherals; bit 1 says IDF kept RTC8M powered for LEDC low-speed timers. */
        const uint32_t clk_conf = *esp32_rtc_reg(s, A_RTC_CNTL_CLK_CONF);
        const uint32_t keep_8m = (clk_conf & BIT(26)) != 0 ? 2u : 0u;
        if (writeReg(0x3FF48FF4, 1u | keep_8m) != VNEXT_PUBLISHED) return;
    }
    if (s->sleep_deep) qemu_set_irq(s->dig_power_down, 1);
    s->sleeping = true;
    for (int i = 0; i < ESP32_CPU_COUNT; ++i) qemu_set_irq(s->cpu_stall_req[i], 1);
    /* Light sleep gates the CPU and APB clocks: CCOUNT and the digital timers stop (dig-clock-gate). */
    if (!s->sleep_deep) qemu_set_irq(s->dig_clock_gate, 1);
    const uint32_t ena = FIELD_EX32(*esp32_rtc_reg(s, A_RTC_CNTL_WAKEUP_STATE), RTC_CNTL_WAKEUP_STATE, WAKEUP_ENA);
    const uint32_t timer1 = *esp32_rtc_reg(s, A_RTC_CNTL_SLP_TIMER1);
    /* The timer wakes the chip by WAKEUP_ENA alone: ESP-IDF's rtc_sleep_set_wakeup_time() only writes SLP_VAL
     * (MAIN_TIMER_ALARM_EN is the main timer's interrupt while awake). */
    if (ena & ESP32_RTC_TIMER_TRIG) {
        const uint64_t target = ((uint64_t)FIELD_EX32(timer1, RTC_CNTL_SLP_TIMER1, SLP_VAL_HI) << 32) |
                                *esp32_rtc_reg(s, A_RTC_CNTL_SLP_TIMER0);
        const uint64_t now_ticks = esp32_rtc_now_ticks(s);
        const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        const int64_t at = target > now_ticks
                               ? now + (int64_t)muldiv64(target - now_ticks, NANOSECONDS_PER_SECOND, s->rtc_slowclk_freq)
                               : now;
        if (esp32_rtc_trace())
            fprintf(stderr, "[RTC] sleep timer target=%" PRIu64 " now_ticks=%" PRIu64 " slow_hz=%u at=%" PRId64
                    " now=%" PRId64 "\n", target, now_ticks, s->rtc_slowclk_freq, at, now);
        timer_mod_ns(&s->sleep_timer, at);
    }
    if (esp32_rtc_trace())
        fprintf(stderr, "[RTC] sleep deep=%d ena=0x%x timer1=0x%x ext_conf=0x%x\n", s->sleep_deep, ena, timer1,
                *esp32_rtc_reg(s, A_RTC_CNTL_EXT_WAKEUP_CONF));
    esp32_rtc_check_pads(s);
}

static uint64_t esp32_rtc_cntl_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    uint64_t r = 0;
    switch (addr) {
    case A_RTC_CNTL_OPTIONS0:
        r = s->options0_reg;
        break;
    case A_RTC_CNTL_TIME_UPDATE:
        r = R_RTC_CNTL_TIME_UPDATE_VALID_MASK;
        break;
    case A_RTC_CNTL_TIME0:
        r = s->time_reg & UINT32_MAX;
        break;
    case A_RTC_CNTL_TIME1:
        r = s->time_reg >> 32;
        break;

    case A_RTC_CNTL_RESET_STATE:
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, RESET_CAUSE_PROCPU, s->reset_cause[0]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, RESET_CAUSE_APPCPU, s->reset_cause[1]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, PROCPU_STAT_VECTOR_SEL, s->stat_vector_sel[0]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, APPCPU_STAT_VECTOR_SEL, s->stat_vector_sel[1]);
        break;

    case A_RTC_CNTL_STORE0:
    case A_RTC_CNTL_STORE1:
    case A_RTC_CNTL_STORE2:
    case A_RTC_CNTL_STORE3:
        r = s->scratch_reg[(addr - A_RTC_CNTL_STORE0) / 4];
        break;

    case A_RTC_CNTL_CLK_CONF:
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, SOC_CLK_SEL, s->soc_clk);
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, FAST_CLK_RTC_SEL, s->rtc_fastclk);
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, ANA_CLK_RTC_SEL, s->rtc_slowclk);
        break;

    case A_RTC_CNTL_SW_CPU_STALL:
        r = s->sw_cpu_stall_reg;
        break;

    case A_RTC_CNTL_STORE4:
    case A_RTC_CNTL_STORE5:
    case A_RTC_CNTL_STORE6:
    case A_RTC_CNTL_STORE7:
        r = s->scratch_reg[(addr - A_RTC_CNTL_STORE4) / 4 + 4];
        break;

    case A_RTC_CNTL_INT_RAW:
        r = s->int_raw;
        break;
    case A_RTC_CNTL_INT_ST:
        r = s->int_raw & *esp32_rtc_reg(s, A_RTC_CNTL_INT_ENA);
        break;
    case A_RTC_CNTL_INT_CLR:
        r = 0;
        break;

    default:
        if (addr < sizeof(s->regs)) r = s->regs[addr / 4];
        break;
    }
    return r;
}

static void esp32_rtc_cntl_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    switch (addr) {
    case A_RTC_CNTL_OPTIONS0:
        if (value & R_RTC_CNTL_OPTIONS0_SW_SYS_RESET_MASK) {
            s->reset_cause[0] = ESP32_SW_SYS_RESET;
            s->reset_cause[1] = ESP32_SW_SYS_RESET;
            qemu_irq_pulse(s->dig_reset_req);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_SYS_RESET_MASK);
        }
        if (value & R_RTC_CNTL_OPTIONS0_SW_APPCPU_RESET_MASK) {
            s->reset_cause[1] = ESP32_SW_CPU_RESET;
            qemu_irq_pulse(s->cpu_reset_req[1]);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_APPCPU_RESET_MASK);
        }
        if (value & R_RTC_CNTL_OPTIONS0_SW_PROCPU_RESET_MASK) {
            s->reset_cause[0] = ESP32_SW_CPU_RESET;
            qemu_irq_pulse(s->cpu_reset_req[0]);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_PROCPU_RESET_MASK);
        }
        s->options0_reg = value;
        esp32_rtc_update_cpu_stall(s);
        break;

    case A_RTC_CNTL_TIME_UPDATE:
        if (value & R_RTC_CNTL_TIME_UPDATE_UPDATE_MASK) {
            s->time_reg = muldiv64(
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->time_base_ns,
                s->rtc_slowclk_freq, NANOSECONDS_PER_SECOND);
        }
        break;

    case A_RTC_CNTL_RESET_STATE:
        s->stat_vector_sel[0] = FIELD_EX32(value, RTC_CNTL_RESET_STATE,
                                           PROCPU_STAT_VECTOR_SEL);
        s->stat_vector_sel[1] = FIELD_EX32(value, RTC_CNTL_RESET_STATE,
                                           APPCPU_STAT_VECTOR_SEL);
        break;

    case A_RTC_CNTL_STORE0:
    case A_RTC_CNTL_STORE1:
    case A_RTC_CNTL_STORE2:
    case A_RTC_CNTL_STORE3:
        s->scratch_reg[(addr - A_RTC_CNTL_STORE0) / 4] = value;
        break;

    case A_RTC_CNTL_CLK_CONF:
        s->soc_clk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, SOC_CLK_SEL);
        s->rtc_fastclk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, FAST_CLK_RTC_SEL);
        s->rtc_slowclk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, ANA_CLK_RTC_SEL);
        esp32_rtc_update_clk(s);
        break;

    case A_RTC_CNTL_SW_CPU_STALL:
        s->sw_cpu_stall_reg = value;
        esp32_rtc_update_cpu_stall(s);
        break;

    case A_RTC_CNTL_STORE4:
    case A_RTC_CNTL_STORE5:
    case A_RTC_CNTL_STORE6:
    case A_RTC_CNTL_STORE7:
        s->scratch_reg[(addr - A_RTC_CNTL_STORE4) / 4 + 4] = value;
        break;

    case A_RTC_CNTL_STATE0:
        *esp32_rtc_reg(s, addr) = value;
        esp32_sens_touch_fsm_update(); /* TOUCH_SLP_TIMER_EN */
        if (FIELD_EX32(value, RTC_CNTL_STATE0, SLEEP_EN)) esp32_rtc_sleep_start(s);
        break;
    case A_RTC_CNTL_WAKEUP_STATE: { /* WAKEUP_CAUSE is read-only */
        uint32_t *reg = esp32_rtc_reg(s, addr);
        *reg = (*reg & R_RTC_CNTL_WAKEUP_STATE_WAKEUP_CAUSE_MASK) | (value & ~R_RTC_CNTL_WAKEUP_STATE_WAKEUP_CAUSE_MASK);
        break;
    }
    case A_RTC_CNTL_INT_ENA:
        *esp32_rtc_reg(s, addr) = value;
        esp32_rtc_update_irq(s);
        break;
    case A_RTC_CNTL_INT_CLR:
        s->int_raw &= ~value;
        esp32_rtc_update_irq(s);
        break;
    case A_RTC_CNTL_EXT_WAKEUP1:
        if (FIELD_EX32(value, RTC_CNTL_EXT_WAKEUP1, STATUS_CLR)) *esp32_rtc_reg(s, A_RTC_CNTL_EXT_WAKEUP1_STATUS) = 0;
        *esp32_rtc_reg(s, addr) = value & R_RTC_CNTL_EXT_WAKEUP1_SEL_MASK;
        break;
    case A_RTC_CNTL_EXT_WAKEUP1_STATUS:
        break;
    case A_RTC_CNTL_MEM_CRC: {
        /* START runs the CRC of words [ADDR, ADDR + LEN] of RTC FAST memory; FINISH follows START. The
         * engine's polynomial is not documented: the ROM only compares its own results (before the deep
         * sleep and at the wakeup), so a fixed CRC of the same words behaves the same. Without it the ROM
         * waited for FINISH forever and esp_deep_sleep_start() never slept. */
        uint32_t v = value & ~R_RTC_CNTL_MEM_CRC_FINISH_MASK;
        if (FIELD_EX32(v, RTC_CNTL_MEM_CRC, START)) {
            const uint32_t first = FIELD_EX32(v, RTC_CNTL_MEM_CRC, ADDR);
            const uint32_t words = MIN(FIELD_EX32(v, RTC_CNTL_MEM_CRC, LEN) + 1, 2048 - first);
            *esp32_rtc_reg(s, A_RTC_CNTL_MEM_CRC_RES) =
                s->rtc_fast_ram ? crc32c(0xffffffff, s->rtc_fast_ram + first * 4, words * 4) : 0;
            v |= R_RTC_CNTL_MEM_CRC_FINISH_MASK;
        }
        *esp32_rtc_reg(s, addr) = v;
        break;
    }
    case A_RTC_CNTL_MEM_CRC_RES:
        break;

    default:
        if (addr < sizeof(s->regs)) s->regs[addr / 4] = value;
        break;
    }
}

static void esp32_rtc_update_cpu_stall(Esp32RtcCntlState* s)
{
    uint32_t procpu_stall = (FIELD_EX32(s->sw_cpu_stall_reg, RTC_CNTL_SW_CPU_STALL, PROCPU_C1) << 2) |
                            (FIELD_EX32(s->options0_reg, RTC_CNTL_OPTIONS0, SW_STALL_PROCPU_C0));

    uint32_t appcpu_stall = (FIELD_EX32(s->sw_cpu_stall_reg, RTC_CNTL_SW_CPU_STALL, APPCPU_C1) << 2) |
                            (FIELD_EX32(s->options0_reg, RTC_CNTL_OPTIONS0, SW_STALL_APPCPU_C0));

    const uint32_t stall_magic_val = 0x86;

    s->cpu_stall_state[0] = procpu_stall == stall_magic_val || s->sleeping;
    s->cpu_stall_state[1] = appcpu_stall == stall_magic_val || s->sleeping;

    qemu_set_irq(s->cpu_stall_req[0], s->cpu_stall_state[0]);
    qemu_set_irq(s->cpu_stall_req[1], s->cpu_stall_state[1]);
}

static void esp32_rtc_update_clk(Esp32RtcCntlState* s)
{
    const uint32_t slowclk_freq[] = {150000, 32768, 8000000/256};
    const uint32_t fastclk_freq[] = {s->xtal_apb_freq / 4, 8000000};
    s->rtc_slowclk_freq = slowclk_freq[s->rtc_slowclk];
    s->rtc_fastclk_freq = fastclk_freq[s->rtc_fastclk];
    qemu_irq_pulse(s->clk_update);
}

static const MemoryRegionOps esp32_rtc_cntl_ops = {
    .read =  esp32_rtc_cntl_read,
    .write = esp32_rtc_cntl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_rtc_cntl_reset(DeviceState *dev)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(dev);

    s->time_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    /* ESP-IDF rtc_cntl_reg.h reset values of the registers without a field of their own here */
    static const struct { uint16_t offset; uint32_t value; } defaults[] = {
        {0x018, 0x00300000}, {0x01c, 0x28140403}, {0x020, 0x01080000}, {0x024, 0x14160a08},
        {0x028, 0x10200a08}, {0x02c, 0x12148001}, {0x030, 0x00800000}, {0x038, 0x00006000},
        {0x074, 0x02a00000}, {0x07c, 0xa9002400}, {0x080, 0x00012925}, {0x084, 0x00155550},
        {0x088, 0xaaaa5000}, {0x08c, 0x00004c80}, {0x090, 0x0001f400}, {0x094, 0x00013880},
        {0x098, 0x00000fff}, {0x09c, 0x00000fff}, {0x0a4, 0x50d83aa1}, {0x0d4, 0x13ff0000},
        {0x13c, 0x01604280},
    };
    memset(s->regs, 0, sizeof(s->regs));
    for (size_t i = 0; i < ARRAY_SIZE(defaults); ++i) s->regs[defaults[i].offset / 4] = defaults[i].value;
    s->int_raw = 0;
    s->sleeping = false;
    timer_del(&s->sleep_timer);
    timer_del(&s->sleep_wake_retry_timer);
    s->sleep_wake_pending = false;
    /* RTC_CNTL_CLK_CONF reset values: SoC clock on XTAL, slow clock on the 150 kHz RC, fast clock
     * on the 8 MHz RC. Propagated to the SoC (esp32_clk_update) so APB_CLK and the CPU clock are
     * the reset ones, not 0 or whatever the firmware had switched to before this reset. */
    s->rtc_slowclk = ESP32_SLOW_CLK_RC;
    s->rtc_fastclk = ESP32_FAST_CLK_8M;
    s->soc_clk = ESP32_SOC_CLK_XTAL;
    esp32_rtc_update_clk(s);
}

static void esp32_rtc_cntl_realize(DeviceState *dev, Error **errp)
{
}

static void esp32_rtc_cntl_init(Object *obj)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_rtc_cntl_ops, s,
                          TYPE_ESP32_RTC_CNTL, ESP32_RTC_CNTL_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->dig_reset_req, ESP32_RTC_DIG_RESET_GPIO, 1);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->cpu_reset_req[0], ESP32_RTC_CPU_RESET_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->cpu_stall_req[0], ESP32_RTC_CPU_STALL_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->clk_update, ESP32_RTC_CLK_UPDATE_GPIO, 1);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->dig_power_down, ESP32_RTC_DIG_PD_GPIO, 1);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->dig_clock_gate, ESP32_RTC_DIG_CLK_GATE_GPIO, 1);
    timer_init_ns(&s->sleep_timer, QEMU_CLOCK_VIRTUAL, esp32_rtc_sleep_timer_cb, s);
    timer_init_ns(&s->sleep_wake_retry_timer, QEMU_CLOCK_VIRTUAL, esp32_rtc_wake_retry, s);
    esp32_rtc_cntl_device = s;

    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        s->reset_cause[i] = ESP32_POWERON_RESET;
        s->stat_vector_sel[i] = true;
    }

    s->rtc_slowclk = ESP32_SLOW_CLK_RC;
    s->rtc_fastclk = ESP32_FAST_CLK_8M;
    s->soc_clk = ESP32_SOC_CLK_XTAL;
    s->xtal_apb_freq = 40000000;
    s->pll_apb_freq = 80000000;
    esp32_rtc_update_clk(s);
}

static Property esp32_rtc_cntl_properties[] = {
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_rtc_cntl_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->reset = esp32_rtc_cntl_reset;
    dc->realize = esp32_rtc_cntl_realize;
    device_class_set_props(dc, esp32_rtc_cntl_properties);
}

static const TypeInfo esp32_rtc_cntl_info = {
    .name = TYPE_ESP32_RTC_CNTL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32RtcCntlState),
    .instance_init = esp32_rtc_cntl_init,
    .class_init = esp32_rtc_cntl_class_init
};

static void esp32_rtc_cntl_register_types(void)
{
    type_register_static(&esp32_rtc_cntl_info);
}

type_init(esp32_rtc_cntl_register_types)


