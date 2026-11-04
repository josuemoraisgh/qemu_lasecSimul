/*
 * ESP32 "Timer Group" peripheral
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/registerfields.h"
#include "hw/boards.h"
#include "hw/timer/esp32_timg.h"
#include "hw/timer/esp32_timg_pause_math.h"
#include "hw/timer/esp32_timg_wdt_scale_math.h"
#include "hw/misc/esp32_dport.h"

/* O bloco do TIMG ocupa 0x1000 no mapa do ESP32 (TIMG1 começa 0x1000 depois do TIMG0); só os
 * primeiros 0x100 têm registradores, o resto é reservado e lê 0. Mapear a página inteira deixa o
 * TCG despachar direto nesta região: com 0x100, a página virava um subpage e todo acesso passava
 * por subpage_read()/prepare_mmio_access(), que tomam o BQL mesmo com lockless_io. */
#define TIMG_REGFILE_SIZE 0x1000
#define TIMG_INTERRUPT_WDT_SCALE_MAX 100

static Esp32TimgState *esp32_timg_tg0;

static uint64_t esp32_timg_timer_get_count(Esp32TimgTimerState *s, uint64_t ns_now);
static void esp32_timg_timer_latch(Esp32TimgTimerState *ts);
static uint64_t esp32_timg_timer_count_to_ns(Esp32TimgTimerState *s, uint64_t count);
static void esp32_timg_timer_update_config(Esp32TimgTimerState *ts);
static void esp32_timg_timer_update_alarm(Esp32TimgTimerState *ts, uint64_t ns_now);
static void esp32_timg_timer_reload(Esp32TimgTimerState *ts, uint64_t ns_now);
static void esp32_timg_do_calibration(Esp32TimgState* s);
static void esp32_timg_int_update(Esp32TimgState *s);
static bool esp32_timg_wdt_protected(Esp32TimgWdtState *ws);
static uint64_t esp32_timg_wdt_get_count(Esp32TimgWdtState *ws, uint64_t ns_now);
static void esp32_timg_wdt_update_config(Esp32TimgWdtState *ws);
static void esp32_timg_wdt_feed(Esp32TimgWdtState *ws);
static void esp32_timg_wdt_arm(Esp32TimgWdtState *ws, uint64_t ns_now);
static void esp32_timg_transport_pause_bh(void *opaque);
static void esp32_timg_transport_pause_apply(Esp32TimgState *s,
                                               uint64_t now_virtual_ns);


#define TIMG_DEBUG_LOG(...) // qemu_log(__VA_ARGS__)

static inline void set_low_word(uint64_t *dst, uint32_t word)
{
    *dst = (*dst & ~UINT32_MAX) | word;
}

static inline void set_high_word(uint64_t *dst, uint32_t word)
{
    *dst = (*dst & UINT32_MAX) | (((uint64_t)word) << 32);
}

static inline qemu_irq get_level_irq(Esp32TimgState* s, Esp32TimgInterruptType it)
{
    return s->irqs[it];
}

static inline qemu_irq get_edge_irq(Esp32TimgState* s, Esp32TimgInterruptType it)
{
    return s->irqs[TIMG_INT_MAX + it];
}


/* Roda sem o BQL (região lockless_io): só lê estado, sem efeito colateral. */
static uint64_t esp32_timg_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32TimgState *s = ESP32_TIMG(opaque);
    Esp32TimgTimerState *ts = NULL;
    if (addr <= A_TIMG_T0LOAD) {
        ts = &s->t0;
    } else if (addr <= A_TIMG_T1LOAD) {
        ts = &s->t1;
    } else if (addr >= A_TIMG_LACTCONFIG && addr < A_TIMG_LACTLOAD) {
        ts = &s->lact;
    }
    uint64_t r = 0;
    switch (addr) {
    case A_TIMG_T0CONFIG:
    case A_TIMG_T1CONFIG:
    case A_TIMG_LACTCONFIG:
        r = ts->config_reg;
        break;
    case A_TIMG_T0LO:
    case A_TIMG_T1LO:
    case A_TIMG_LACTLO:
        r = qatomic_read(&ts->last_val) & UINT32_MAX;
        break;
    case A_TIMG_T0HI:
    case A_TIMG_T1HI:
    case A_TIMG_LACTHI:
        r = qatomic_read(&ts->last_val) >> 32;
        break;
    case A_TIMG_T0LOADLO:
    case A_TIMG_T1LOADLO:
    case A_TIMG_LACTLOADLO:
        r = ts->load_val & UINT32_MAX;
        break;
    case A_TIMG_T0LOADHI:
    case A_TIMG_T1LOADHI:
    case A_TIMG_LACTLOADHI:
        r = ts->load_val >> 32;
        break;
    case A_TIMG_T0ALARMLO:
    case A_TIMG_T1ALARMLO:
    case A_TIMG_LACTALARMLO:
        r = ts->alarm_val & UINT32_MAX;
        break;
    case A_TIMG_T0ALARMHI:
    case A_TIMG_T1ALARMHI:
    case A_TIMG_LACTALARMHI:
        r = ts->alarm_val >> 32;
        break;

    case A_TIMG_WDTCONFIG0:
        r = s->wdt.config0_reg;
        break;
    case A_TIMG_WDTCONFIG1:
        r = FIELD_DP32(r, TIMG_WDTCONFIG1, PRESCALE, s->wdt.prescale);
        break;
    case A_TIMG_WDTCONFIG2:
    case A_TIMG_WDTCONFIG3:
    case A_TIMG_WDTCONFIG4:
    case A_TIMG_WDTCONFIG5: {
        int stage = (addr - A_TIMG_WDTCONFIG2) / 4;
        r = s->wdt.timeout[stage];
        break;
    }
    case A_TIMG_WDTPROTECT:
        r = s->wdt.protect_reg;
        break;

    case A_TIMG_RTCCALICFG:
        r = FIELD_DP32(r, TIMG_RTCCALICFG, START, s->rtc_cal_start);
        r = FIELD_DP32(r, TIMG_RTCCALICFG, MAX, s->rtc_cal_max);
        r = FIELD_DP32(r, TIMG_RTCCALICFG, RDY, s->rtc_cal_ready);
        r = FIELD_DP32(r, TIMG_RTCCALICFG, CLK_SEL, s->rtc_cal_clk_sel);
        break;
    case A_TIMG_RTCCALICFG1:
        r = FIELD_DP32(0, TIMG_RTCCALICFG1, VALUE, s->rtc_cal_value);
        break;

    case A_TIMG_INT_ENA:
        r = s->int_ena;
        break;
    case A_TIMG_INT_RAW:
        r = s->int_raw;
        break;
    case A_TIMG_INT_ST:
        r = s->int_ena & s->int_raw;
        break;
    }
    return r;
}

static void esp32_timg_write(void *opaque, hwaddr addr,
                       uint64_t value, unsigned int size)
{
    Esp32TimgState *s = ESP32_TIMG(opaque);
    Esp32TimgTimerState *ts = NULL;
    if (addr <= A_TIMG_T0LOAD) {
        ts = &s->t0;
    } else if (addr <= A_TIMG_T1LOAD) {
        ts = &s->t1;
    } else if (addr >= A_TIMG_LACTCONFIG && addr <= A_TIMG_LACTLOAD) {
        ts = &s->lact;
    }

    if (addr == A_TIMG_T0UPDATE || addr == A_TIMG_T1UPDATE || addr == A_TIMG_LACTUPDATE) {
        /* Único registrador escrito sem o BQL (a região é lockless_io): millis(), micros() e
         * esp_timer_get_time() fazem este latch em laço. Com o BQL, um laço assim numa CPU
         * atrasava por centenas de us a ms a outra CPU atendendo interrupções e o laço principal
         * (timers do QEMU, heartbeat do Core), medido em 2026-09-29. */
        esp32_timg_timer_latch(ts);
        return;
    }
    /* Os demais registradores mexem em linhas de IRQ, timers e estado compartilhado. */
    QEMU_IOTHREAD_LOCK_GUARD();

    switch (addr) {
    case A_TIMG_T0CONFIG:
    case A_TIMG_T1CONFIG:
    case A_TIMG_LACTCONFIG:
        ts->config_reg = value;
        esp32_timg_timer_update_config(ts);
        break;
    case A_TIMG_T0LOADLO:
    case A_TIMG_T1LOADLO:
    case A_TIMG_LACTLOADLO:
        set_low_word(&ts->load_val, value);
        break;
    case A_TIMG_T0LOADHI:
    case A_TIMG_T1LOADHI:
    case A_TIMG_LACTLOADHI:
        set_high_word(&ts->load_val, value);
        break;
    case A_TIMG_T0LOAD:
    case A_TIMG_T1LOAD:
    case A_TIMG_LACTLOAD: {
        uint64_t ns_now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        esp32_timg_timer_reload(ts, ns_now);
        break;
    }
    case A_TIMG_T0ALARMLO:
    case A_TIMG_T1ALARMLO:
    case A_TIMG_LACTALARMLO:
        set_low_word(&ts->alarm_val, value);
        break;
    case A_TIMG_T0ALARMHI:
    case A_TIMG_T1ALARMHI:
    case A_TIMG_LACTALARMHI:
        set_high_word(&ts->alarm_val, value);
        break;

    case A_TIMG_WDTCONFIG0:
        if (!esp32_timg_wdt_protected(&s->wdt)) {
            s->wdt.config0_reg = value;
            esp32_timg_wdt_update_config(&s->wdt);
        } else {
            TIMG_DEBUG_LOG("failed to write TIMG_WDTCONFIG0, write protected (0x%08x)\n", s->wdt.protect_reg);
        }
        break;
    case A_TIMG_WDTCONFIG1:
        if (!esp32_timg_wdt_protected(&s->wdt)) {
            s->wdt.config1_reg = value;
            esp32_timg_wdt_update_config(&s->wdt);
        }
        break;
    case A_TIMG_WDTCONFIG2:
    case A_TIMG_WDTCONFIG3:
    case A_TIMG_WDTCONFIG4:
    case A_TIMG_WDTCONFIG5: {
        if (!esp32_timg_wdt_protected(&s->wdt)) {
            int stage = (addr - A_TIMG_WDTCONFIG2) / 4;
            s->wdt.timeout[stage] = value;
        }
        break;
    }
    case A_TIMG_WDTFEED:
        if (!esp32_timg_wdt_protected(&s->wdt)) {
            esp32_timg_wdt_feed(&s->wdt);
        }
        break;
    case A_TIMG_WDTPROTECT:
        s->wdt.protect_reg = value;
        break;


    case A_TIMG_RTCCALICFG:
        s->rtc_cal_start = FIELD_EX32(value, TIMG_RTCCALICFG, START);
        s->rtc_cal_ready = FIELD_EX32(value, TIMG_RTCCALICFG, RDY);
        s->rtc_cal_clk_sel = FIELD_EX32(value, TIMG_RTCCALICFG, CLK_SEL);
        s->rtc_cal_max = FIELD_EX32(value, TIMG_RTCCALICFG, MAX);
        esp32_timg_do_calibration(s);
        break;

    case A_TIMG_INT_ENA:
        s->int_ena = value;
        esp32_timg_int_update(s);
        break;
    case A_TIMG_INT_CLR:
        s->int_raw &= ~value;
        esp32_timg_int_update(s);
        break;
    }
}

static const MemoryRegionOps esp32_timg_ops = {
    .read =  esp32_timg_read,
    .write = esp32_timg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_timg_timer_reset(Esp32TimgTimerState* ts)
{
    timer_del(&ts->alarm_timer);
    ts->config_reg = R_TIMG_T0CONFIG_INCREASE_MASK
        | R_TIMG_T0CONFIG_AUTORELOAD_MASK
        | (1 << R_TIMG_T0CONFIG_DIVIDER_SHIFT);
    ts->alarm_val = 0;
    ts->load_val = 0;
    qemu_mutex_lock(&ts->latch_lock);
    ts->count_base = 0;
    ts->ns_base = 0;
    qemu_mutex_unlock(&ts->latch_lock);
    esp32_timg_timer_update_config(ts);
}

static void esp32_timg_wdt_reset(Esp32TimgWdtState* ws)
{
    timer_del(&ws->stage_timer);

    ws->config0_reg = 0x0004c000;
    ws->config1_reg = 0x00010000;
    ws->timeout[0] = 0x018cba80;
    ws->timeout[1] = 0x07ffffff;
    ws->timeout[2] = 0x000fffff;
    ws->timeout[3] = 0x000fffff;
    ws->protect_reg = ESP32_TIMG_WDT_PROTECT_WORD;

    if (ws->parent->wdt_en_at_reset) {
        /* On reset, stage0 is configured as system reset, however this is done by
         * hardware state, not in config0 register. Emulate this by temporarily setting STG0 field here.
         */
        ws->config0_reg |= (WDT_MODE_SYSRESET << R_TIMG_WDTCONFIG0_STG0_SHIFT);
    }
    esp32_timg_wdt_update_config(ws);
    if (ws->parent->wdt_en_at_reset) {
        ws->config0_reg &= (~R_TIMG_WDTCONFIG0_STG0_MASK);
    }
}

static void esp32_timg_reset(DeviceState *dev)
{
    Esp32TimgState *s = ESP32_TIMG(dev);
    s->dig_powered_down = false;
    s->clock_gated = false;
    qatomic_set(&s->transport_pause_active, false);
    qatomic_set(&s->transport_pause_pending, false);
    qatomic_set(&s->transport_pause_start_host_ns, 0);
    qatomic_set(&s->transport_pause_start_virtual_ns, 0);
    for (int i = 0; i < ESP32_TIMG_TRANSPORT_PAUSE_MAX_CPUS; i++) {
        qatomic_set(&s->transport_pause_active_by_cpu[i], false);
    }
    qatomic_set(&s->transport_pause_active_count, 0);
    s->rtc_cal_max = 1;
    s->rtc_cal_clk_sel = ESP32_TIMG_CAL_8MD256;
    s->rtc_cal_ready = 0;
    s->rtc_cal_start = 1;
    esp32_timg_do_calibration(s);

    esp32_timg_timer_reset(&s->t0);
    esp32_timg_timer_reset(&s->t1);
    esp32_timg_timer_reset(&s->lact);
    esp32_timg_wdt_reset(&s->wdt);
}

static void esp32_timg_set_apb_freq(Object *obj, Visitor *v,
                                  const char *name, void *opaque,
                                  Error **errp)
{
    Esp32TimgState *s = ESP32_TIMG(opaque);
    uint32_t freq;
    if (!visit_type_uint32(v, name, &freq, errp) || freq == s->apb_freq_hz) {
        return;
    }
    /* A new APB clock (the CPU going to XTAL and back, around a light sleep or a frequency change) changes
     * the rate from now on: the counts up to here stay at the old one. Without this every counter jumped,
     * as the whole time since its base was recounted at the new rate. */
    const uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    Esp32TimgTimerState *timers[] = { &s->t0, &s->t1, &s->lact };
    for (int i = 0; i < ARRAY_SIZE(timers); i++) {
        qemu_mutex_lock(&timers[i]->latch_lock);
        timers[i]->count_base = esp32_timg_timer_get_count(timers[i], now);
        timers[i]->ns_base = now;
        qemu_mutex_unlock(&timers[i]->latch_lock);
    }
    s->wdt.count_base = esp32_timg_wdt_get_count(&s->wdt, now);
    s->wdt.ns_base = now;
    s->apb_freq_hz = freq;
    for (int i = 0; i < ARRAY_SIZE(timers); i++) esp32_timg_timer_update_alarm(timers[i], now);
    esp32_timg_wdt_arm(&s->wdt, now);
    TIMG_DEBUG_LOG("%s: TG%d apb_freq_hz=%d\n", __func__, s->id, s->apb_freq_hz);
}

static void esp32_timg_do_calibration(Esp32TimgState* s)
{
    uint32_t cal_clk_freq;
    if (s->rtc_cal_clk_sel == ESP32_TIMG_CAL_RTC_MUX) {
        cal_clk_freq = s->rtc_slow_freq_hz;
    } else if (s->rtc_cal_clk_sel == ESP32_TIMG_CAL_32K_XTAL) {
        cal_clk_freq = 32768;
    } else {
        cal_clk_freq = 8000000 / 256;
    }

    s->rtc_cal_value = muldiv64(s->xtal_freq_hz, s->rtc_cal_max, cal_clk_freq);
    s->rtc_cal_ready = true;
}

static void esp32_timg_timer_cb(void *opaque)
{
    Esp32TimgTimerState *ts = (Esp32TimgTimerState*) opaque;
    Esp32TimgState *s = ts->parent;
    uint64_t ns_now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    TIMG_DEBUG_LOG("%s: TG%d ns=0x%llx\n", __func__, s->id, ns_now);
    uint32_t int_mask = 1 << (ts->int_type);

    if (ts->level_int_en) {
        s->int_raw |= int_mask;
        if (s->int_ena & int_mask) {
            qemu_irq_raise(get_level_irq(s, ts->int_type));
        }
    }

    if (ts->edge_int_en) {
        if (s->int_ena & int_mask) {
            qemu_irq_pulse(get_edge_irq(s, ts->int_type));
        }
    }

    ts->alarm = false;

    if (ts->autoreload) {
        esp32_timg_timer_reload(ts, ns_now);
    } else {
        /* ignore overflow modulo 64 bits */
        timer_del(&ts->alarm_timer);
    }
}

static void esp32_timg_int_update_inttype(Esp32TimgState *s, uint32_t int_st, Esp32TimgInterruptType it)
{
    if (int_st & (1 << it)) {
        qemu_irq_raise(get_level_irq(s, it));
    } else {
        qemu_irq_lower(get_level_irq(s, it));
    }
}

static void esp32_timg_int_update(Esp32TimgState *s)
{
    uint32_t int_st = s->int_ena & s->int_raw;
    esp32_timg_int_update_inttype(s, int_st, TIMG_T0_INT);
    esp32_timg_int_update_inttype(s, int_st, TIMG_T1_INT);
    esp32_timg_int_update_inttype(s, int_st, TIMG_WDT_INT);
    esp32_timg_int_update_inttype(s, int_st, TIMG_LACT_INT);
}

static int esp32_timg_timer_direction(Esp32TimgTimerState *s)
{
    if (!s->en) {
        return 0;
    }
    if (s->inc) {
        return 1;
    } else {
        return -1;
    }
}

static uint64_t esp32_timg_timer_get_count(Esp32TimgTimerState *s, uint64_t ns_now)
{
    if (!s->en || s->parent->clock_gated) {
        return s->count_base;
    }
    uint64_t ns_from_base = ns_now - s->ns_base;
    uint64_t ticks_from_base = muldiv64(ns_from_base, s->parent->apb_freq_hz / 1000000, 1000 * s->divider);
    uint64_t count = esp32_timg_timer_direction(s) * ticks_from_base + s->count_base;
    return count;
}

static void esp32_timg_timer_latch(Esp32TimgTimerState *ts)
{
    qemu_mutex_lock(&ts->latch_lock);
    const uint64_t ns_now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qatomic_set(&ts->last_val, esp32_timg_timer_get_count(ts, ns_now));
    qemu_mutex_unlock(&ts->latch_lock);
}

static uint64_t esp32_timg_timer_count_to_ns(Esp32TimgTimerState *s, uint64_t count)
{
    return muldiv64(count, 1000 * s->divider, s->parent->apb_freq_hz / 1000000);
}

static uint32_t esp32_timg_timer_div_from_reg(uint32_t reg_val)
{
    if (reg_val == 0) {
        return 65536;
    }
    if (reg_val == 1 || reg_val == 2) {
        return 2;
    }
    return reg_val;
}

static void esp32_timg_timer_update_config(Esp32TimgTimerState *ts)
{
    uint64_t ns_now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_mutex_lock(&ts->latch_lock);
    ts->count_base = esp32_timg_timer_get_count(ts, ns_now);
    ts->ns_base = ns_now;

    ts->en = FIELD_EX32(ts->config_reg, TIMG_T0CONFIG, EN);
    ts->inc = FIELD_EX32(ts->config_reg, TIMG_T0CONFIG, INCREASE);
    ts->autoreload = FIELD_EX32(ts->config_reg, TIMG_T0CONFIG, AUTORELOAD);
    ts->divider = esp32_timg_timer_div_from_reg(FIELD_EX32(ts->config_reg, TIMG_T0CONFIG, DIVIDER));
    qemu_mutex_unlock(&ts->latch_lock);
    ts->edge_int_en = FIELD_EX32(ts->config_reg, TIMG_T0CONFIG, EDGE_INT);
    ts->level_int_en = FIELD_EX32(ts->config_reg, TIMG_T0CONFIG, LEVEL_INT);
    ts->alarm = FIELD_EX32(ts->config_reg, TIMG_T0CONFIG, ALARM);

    TIMG_DEBUG_LOG("%s: TG%d base=0x%llx ns=0x%llx en=%d inc=%d autoreload=%d div=%d li=%d ei=%d alarm=%d\n", __func__, ts->parent->id,
             ts->count_base, ts->ns_base, ts->en, ts->inc, ts->autoreload, ts->divider,
             ts->level_int_en, ts->edge_int_en, ts->alarm);

    esp32_timg_timer_update_alarm(ts, ns_now);
}

static void esp32_timg_timer_reload(Esp32TimgTimerState *ts, uint64_t ns_now)
{
    timer_del(&ts->alarm_timer);

    qemu_mutex_lock(&ts->latch_lock);
    ts->ns_base = ns_now;
    ts->count_base = ts->load_val;
    qemu_mutex_unlock(&ts->latch_lock);

    TIMG_DEBUG_LOG("%s: TG%d base=0x%llx ns=0x%llx\n", __func__, ts->parent->id,
             ts->count_base, ts->ns_base);

    esp32_timg_timer_update_alarm(ts, ns_now);
}

static void esp32_timg_timer_update_alarm(Esp32TimgTimerState *ts, uint64_t ns_now)
{
    if (!ts->en || !ts->alarm || ts->parent->clock_gated) {
        timer_del(&ts->alarm_timer);
        return;
    }

    int64_t count_to_alarm = ((int64_t) ts->alarm_val - (int64_t) ts->count_base)
                                * esp32_timg_timer_direction(ts);
    if (count_to_alarm <= 0) {
        /* ignore overflow modulo 64 bits */
        timer_del(&ts->alarm_timer);
        return;
    }

    uint64_t ns_to_alarm = esp32_timg_timer_count_to_ns(ts, count_to_alarm);

    TIMG_DEBUG_LOG("%s: TG%d count_to_alarm=0x%llx ns_to_alarm=0x%llx\n", __func__, ts->parent->id,
                 count_to_alarm, ns_to_alarm);

    timer_mod_anticipate_ns(&ts->alarm_timer, ns_now + ns_to_alarm);
}

static bool esp32_timg_wdt_protected(Esp32TimgWdtState *ws)
{
    return ws->protect_reg != ESP32_TIMG_WDT_PROTECT_WORD;
}

static uint64_t esp32_timg_wdt_get_count(Esp32TimgWdtState *ws, uint64_t ns_now)
{
    if (!ws->en || ws->parent->clock_gated) {
        return ws->count_base;
    }
    /* E114 (EVIDENCE.md, 2026-09-04): defensive backstop, NOT the fix -- see
     * esp32_timg_transport_pause_apply() for the actual source-of-truth correction. If ns_base
     * is ever ahead of ns_now (should no longer happen after that fix, but this guards against
     * any other future path that could reintroduce it), `ns_now - ws->ns_base` would underflow
     * (unsigned) into a value near UINT64_MAX, making esp32_timg_wdt_arm() compute
     * count_to_timeout=0 and re-arm with an effectively-zero timeout -- this is the exact
     * E114 reproduction confirmed for the SW_CPU_RESET_REGISTER storm. Returning count_base
     * (no time elapsed since the anchor, from
     * this ill-defined anchor's perspective) is the only sane answer when the anchor is in the
     * future. */
    if (ns_now <= ws->ns_base) {
        return ws->count_base;
    }
    uint64_t ns_from_base = ns_now - ws->ns_base;
    uint64_t ticks_from_base = muldiv64(ns_from_base, ws->parent->apb_freq_hz / 1000000, 1000 * MAX(ws->prescale, 1));
    uint64_t count = ticks_from_base + ws->count_base;
    return count;
}

static void esp32_timg_wdt_update_config(Esp32TimgWdtState *ws)
{
    Esp32TimgState *s = ws->parent;

    uint64_t ns_now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    ws->count_base = esp32_timg_wdt_get_count(ws, ns_now);
    ws->ns_base = ns_now;
    bool old_en = ws->en;
    ws->en = FIELD_EX32(ws->config0_reg, TIMG_WDTCONFIG0, EN);
    ws->mode[0] = FIELD_EX32(ws->config0_reg, TIMG_WDTCONFIG0, STG0);
    ws->mode[1] = FIELD_EX32(ws->config0_reg, TIMG_WDTCONFIG0, STG1);
    ws->mode[2] = FIELD_EX32(ws->config0_reg, TIMG_WDTCONFIG0, STG2);
    ws->mode[3] = FIELD_EX32(ws->config0_reg, TIMG_WDTCONFIG0, STG3);
    ws->edge_int_en = FIELD_EX32(ws->config0_reg, TIMG_WDTCONFIG0, EDGE_INT);
    ws->level_int_en = FIELD_EX32(ws->config0_reg, TIMG_WDTCONFIG0, LEVEL_INT);
    ws->flashboot_en = FIELD_EX32(ws->config0_reg, TIMG_WDTCONFIG0, FLASHBOOT_MODE_EN);

    ws->prescale = FIELD_EX32(ws->config1_reg, TIMG_WDTCONFIG1, PRESCALE);

    if (ws->en && !old_en) {
        ws->cur_stage = 0;
        ws->count_base = 0;
    } else if (!ws->en && old_en) {
        qemu_irq_lower(get_level_irq(s, TIMG_WDT_INT));
    }
    TIMG_DEBUG_LOG("%s: TG%d config 0x%08x prescale=0x%08x en=%d fb_en=%d level_int_en=%d\n", __func__, ws->parent->id,
                   ws->config0_reg, ws->prescale, ws->en, ws->flashboot_en, ws->level_int_en);
    esp32_timg_wdt_arm(ws, ns_now);
}

static void esp32_timg_wdt_feed(Esp32TimgWdtState *ws)
{
    TIMG_DEBUG_LOG("%s TG%d\n", __func__, ws->parent->id);
    uint64_t ns_now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    ws->cur_stage = 0;
    ws->ns_base = ns_now;
    ws->count_base = 0;
    esp32_timg_wdt_arm(ws, ns_now);
}

static void esp32_timg_wdt_arm(Esp32TimgWdtState *ws, uint64_t ns_now)
{
    timer_del(&ws->stage_timer);

    if (ws->parent->wdt_disable || ws->parent->dig_powered_down || ws->parent->clock_gated ||
        !(ws->en || (ws->flashboot_en && ws->parent->flash_boot_mode))) {
        return;
    }

    uint64_t stage_timeout = (uint32_t)ws->timeout[ws->cur_stage];
    uint64_t cur_count = esp32_timg_wdt_get_count(ws, ns_now);
    Esp32TimgWdtDeadlineCalc deadline =
        esp32_timg_wdt_compute_stage_deadline(ns_now, cur_count,
                                              (uint32_t)stage_timeout,
                                              (uint32_t)ws->prescale,
                                              ws->parent->apb_freq_hz,
                                              ws->parent->wdt_time_scale);
    /*
     * Em mttcg-realtime, QEMU_CLOCK_VIRTUAL acompanha o relógio de parede, mas uma vCPU Xtensa
     * emulada não executa as instruções de uma seção crítica na velocidade do ESP32 real. O
     * watchdogs dos TIMER_GROUP0/1 acabavam medindo lentidão/agendamento do host: operações
     * legítimas de flash/cache que levam poucos ms no chip ocupavam 300-700ms aqui e disparavam
     * "Interrupt wdt timeout" em ~4,5% dos boots (.spec 32.5.22). Dilatar ambos esses watchdogs
     * preserva millis()/timers/periféricos em tempo real e mantém detecção de deadlock, apenas com
     * o orçamento compatível com a execução emulada. Modo determinístico mantém escala 1 por
     * padrão; LASECSIMUL_ESP32_WDT_SCALE=1 restaura a temporização literal para diagnóstico.
     */
    TIMG_DEBUG_LOG("%s: TG%d ns=0x%08llx stage %d count=0x%08llx count_to_timeout=0x%08llx ns_to_timeout=0x%08llx\n",
                   __func__, ws->parent->id, ns_now, ws->cur_stage, cur_count,
                   deadline.remaining_ticks, deadline.remaining_ns);
    timer_mod_anticipate_ns(&ws->stage_timer, (int64_t)deadline.deadline_ns);
}

static void esp32_timg_transport_pause_apply(Esp32TimgState *s,
                                               uint64_t now_virtual_ns)
{
    uint64_t start = qatomic_read(&s->transport_pause_start_virtual_ns);
    if (now_virtual_ns <= start) {
        return;
    }
    /* This function is called only from the timer callback/BH context.
     *
     * E114 fix (EVIDENCE.md, 2026-09-04): a FEED landing between PAUSE_OPEN and this apply call
     * resets ws->ns_base to the feed's own timestamp (esp32_timg_wdt_feed(), unconditionally,
     * with no knowledge of an open pause) -- ws->ns_base can end up AHEAD of `start` when that
     * happens. Naively adding the full (now_virtual_ns - start) on top of that already-advanced
     * anchor double-compensates the pre-feed portion of the pause (the feed already "forgave"
     * everything up to its own timestamp) and pushes ns_base past now_virtual_ns itself --
     * confirmed during E114: this was the actual mechanism computing a ~0ns watchdog timeout
     * and causing the SW_CPU_RESET_REGISTER
     * storm, independent of which peripheral's lane-0 traffic opened the pause. Compensating only
     * the portion of [start, now_virtual_ns) still unaccounted for -- starting from whichever is
     * later, the pause's own start or the current anchor -- never advances ns_base past
     * now_virtual_ns. esp32_timg_wdt_get_count() also carries a defensive backstop for any other
     * path that could still produce ns_base > now, but this is the actual source fix.
     *
     * The formula itself lives in esp32_timg_transport_pause_compute_delta()
     * (include/hw/timer/esp32_timg_pause_math.h) -- a pure, dependency-free function, unit-tested
     * directly in tests/unit/test-esp32-timg-pause.c, so this fix has coverage that does not
     * depend solely on real-QEMU regressions. */
    uint64_t delta = esp32_timg_transport_pause_compute_delta(start, s->wdt.ns_base, now_virtual_ns);
    s->wdt.ns_base += delta;
    qatomic_set(&s->transport_pause_start_virtual_ns, now_virtual_ns);
    qatomic_set(&s->transport_pause_start_host_ns,
                qemu_clock_get_ns(QEMU_CLOCK_HOST));
}

static void esp32_timg_transport_pause_bh(void *opaque)
{
    Esp32TimgState *s = opaque;
    if (!qatomic_read(&s->transport_pause_pending)) {
        return;
    }
    qatomic_set(&s->transport_pause_pending, false);
    if (qatomic_read(&s->transport_pause_active)) {
        return;
    }
    esp32_timg_transport_pause_apply(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    /* A new pause may have been armed while the BH was applying the final
     * interval.  In that case leave timer ownership to the active-pause path. */
    if (qatomic_read(&s->transport_pause_active)) {
        return;
    }
    esp32_timg_wdt_arm(&s->wdt, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
}

void esp32_timg_transport_pause(unsigned cpu_index, bool active)
{
    Esp32TimgState *s = esp32_timg_tg0;
    uint64_t now_host;
    uint64_t now_virtual;

    if (!s || cpu_index >= ESP32_TIMG_TRANSPORT_PAUSE_MAX_CPUS) {
        return;
    }
    if (active) {
        if (qatomic_read(&s->transport_pause_active_by_cpu[cpu_index])) {
            return;
        }
        qatomic_set(&s->transport_pause_active_by_cpu[cpu_index], true);
        now_host = qemu_clock_get_ns(QEMU_CLOCK_HOST);
        now_virtual = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if (qatomic_inc_fetch(&s->transport_pause_active_count) == 1) {
            qatomic_set(&s->transport_pause_start_host_ns, now_host);
            qatomic_set(&s->transport_pause_start_virtual_ns, now_virtual);
            qatomic_set(&s->transport_pause_active, true);
        }
    } else {
        if (!qatomic_read(&s->transport_pause_active_by_cpu[cpu_index])) {
            return;
        }
        qatomic_set(&s->transport_pause_active_by_cpu[cpu_index], false);
        if (qatomic_dec_fetch(&s->transport_pause_active_count) == 0) {
            qatomic_set(&s->transport_pause_active, false);
        }
    }
    qatomic_set(&s->transport_pause_pending, true);
    qemu_bh_schedule(s->transport_pause_bh);
}

void esp32_timg_dig_power_down(Esp32TimgState *s)
{
    s->dig_powered_down = true;
    timer_del(&s->wdt.stage_timer);
}

/* Each counter is count_base + the time since ns_base: latching the count at the gate and restarting the
 * time base at the ungate leaves out exactly the gated interval; the alarms and the watchdog stage are
 * re-armed from the held counts. */
void esp32_timg_clock_gate(Esp32TimgState *s, bool gated)
{
    if (s->clock_gated == gated) return;
    const uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    Esp32TimgTimerState *timers[] = { &s->t0, &s->t1, &s->lact };
    for (int i = 0; i < ARRAY_SIZE(timers); i++) {
        Esp32TimgTimerState *ts = timers[i];
        qemu_mutex_lock(&ts->latch_lock);
        ts->count_base = esp32_timg_timer_get_count(ts, now);
        ts->ns_base = now;
        qemu_mutex_unlock(&ts->latch_lock);
    }
    s->wdt.count_base = esp32_timg_wdt_get_count(&s->wdt, now);
    s->wdt.ns_base = now;
    s->clock_gated = gated;
    for (int i = 0; i < ARRAY_SIZE(timers); i++) esp32_timg_timer_update_alarm(timers[i], now);
    esp32_timg_wdt_arm(&s->wdt, now); /* gated: only stops the stage timer */
}

static void esp32_timg_wdt_cb(void *opaque)
{
    Esp32TimgWdtState *ws = (Esp32TimgWdtState*) opaque;
    Esp32TimgState *s = ws->parent;
    if (qatomic_read(&s->transport_pause_active)) {
        uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        esp32_timg_transport_pause_apply(s, now);
        esp32_timg_wdt_arm(ws, now);
        return;
    }
    Esp32TimgWdtStageMode mode = ws->mode[ws->cur_stage];
    TIMG_DEBUG_LOG("%s: TG%d stage %d timeout mode %d\n", __func__, s->id, ws->cur_stage, mode);
    if (mode == WDT_MODE_INT) {
        uint32_t mask = 1 << TIMG_WDT_INT;
        if (ws->level_int_en) {
            s->int_raw |= mask;
            if (true) { /* should be checking s->int_ena & mask, but ESP32 seems to raise interrupt regardless? */
                qemu_irq_raise(get_level_irq(s, TIMG_WDT_INT));
            }
        }
        if (ws->edge_int_en) {
            if (s->int_ena & mask) {
                qemu_irq_pulse(get_edge_irq(s, TIMG_WDT_INT));
            }
        }
    } else if (mode == WDT_MODE_CPURESET) {
        qemu_irq_pulse(s->wdt_cpu_reset_req);
    } else if (mode == WDT_MODE_SYSRESET) {
        qemu_irq_pulse(s->wdt_sys_reset_req);
    }
    int next_stage = (ws->cur_stage + 1) % ESP32_TIMG_WDT_STAGE_COUNT;
    uint64_t ns_now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    ws->count_base = 0;
    ws->cur_stage = next_stage;
    ws->ns_base = ns_now;
    esp32_timg_wdt_arm(ws, ns_now);
}

static void esp32_timg_realize(DeviceState *dev, Error **errp)
{
    Esp32TimgState *s = ESP32_TIMG(dev);
    /* Both MWDTs time out on the chip's own clock. The ESP32 always runs in lockstep with -icount,
     * where QEMU_CLOCK_VIRTUAL is the guest's time; the x100 budget only made sense under MTTCG,
     * whose virtual clock followed the host. That mode is gone, and since the adapter stopped
     * setting LASECSIMUL_ESP32_EXECUTION_MODE the x100 applied to every session: an interrupt WDT
     * of 300 ms fired after 30 s and a task WDT of 5 s after 500 s. LASECSIMUL_ESP32_WDT_SCALE is
     * kept as an explicit diagnostic override only. */
    const char *scale_env = getenv("LASECSIMUL_ESP32_WDT_SCALE");
    const bool explicit_scale = scale_env && *scale_env;
    unsigned scale = 1;

    if (explicit_scale) {
        unsigned parsed = 0;
        if (qemu_strtoui(scale_env, NULL, 10, &parsed) < 0 ||
            parsed < 1 || parsed > TIMG_INTERRUPT_WDT_SCALE_MAX) {
            warn_report("LASECSIMUL_ESP32_WDT_SCALE='%s' invalido; usando %u (faixa 1..%u)",
                        scale_env, scale, TIMG_INTERRUPT_WDT_SCALE_MAX);
        } else {
            scale = parsed;
        }
    }
    s->wdt_time_scale = scale;
    if (s->id == 0) {
        esp32_timg_tg0 = s;
    }
    if (s->id == 1) {
        if (s->wdt_disable) {
            fprintf(stderr, "[LasecSimul] interrupt-wdt disabled (wdt_disable property)\n");
        } else {
            fprintf(stderr, "[LasecSimul] interrupt-wdt scale=%u (%s)\n", s->wdt_time_scale,
                    explicit_scale ? "LASECSIMUL_ESP32_WDT_SCALE" : "chip timing");
        }
        fflush(stderr);
    }
}

static void esp32_timg_timer_init(Esp32TimgState *s, Esp32TimgTimerState *ts, Esp32TimgInterruptType int_type) {
    ts->parent = s;
    qemu_mutex_init(&ts->latch_lock);
    timer_init_ns(&ts->alarm_timer, QEMU_CLOCK_VIRTUAL, esp32_timg_timer_cb, ts);
    ts->int_type = int_type;
}

static void esp32_timg_init(Object *obj)
{
    Esp32TimgState *s = ESP32_TIMG(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_timg_ops, s,
                          TYPE_ESP32_TIMG, TIMG_REGFILE_SIZE);
    /* Leituras e o latch UPDATE rodam sem o BQL; esp32_timg_write() toma o BQL para o resto.
     * Acessos simultâneos das duas CPUs são esperados, então o guarda de reentrância (pensado
     * para acessos serializados pelo BQL) não se aplica. */
    s->iomem.lockless_io = true;
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio(sbd, &s->iomem);
    qdev_init_gpio_out_named(DEVICE(sbd), s->irqs, SYSBUS_DEVICE_GPIO_IRQ, 2*TIMG_INT_MAX);

    object_property_add(obj, "apb_freq", "uint32",
                        NULL,
                        esp32_timg_set_apb_freq,
                        NULL,
                        obj);

    s->rtc_slow_freq_hz = 150000;
    s->xtal_freq_hz = 40000000;
    s->apb_freq_hz = 40000000;
    s->wdt_time_scale = 1;

    esp32_timg_timer_init(s, &s->t0, TIMG_T0_INT);
    esp32_timg_timer_init(s, &s->t1, TIMG_T1_INT);
    esp32_timg_timer_init(s, &s->lact, TIMG_LACT_INT);

    s->wdt.parent = s;
    timer_init_ns(&s->wdt.stage_timer, QEMU_CLOCK_VIRTUAL, esp32_timg_wdt_cb, &s->wdt);
    s->transport_pause_bh = qemu_bh_new(esp32_timg_transport_pause_bh, s);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->wdt_cpu_reset_req, ESP32_TIMG_WDT_CPU_RESET_GPIO, 1);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->wdt_sys_reset_req, ESP32_TIMG_WDT_SYS_RESET_GPIO, 1);
}

static Property esp32_timg_properties[] = {
    DEFINE_PROP_BOOL("wdt_disable", Esp32TimgState, wdt_disable, false),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_timg_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->reset = esp32_timg_reset;
    dc->realize = esp32_timg_realize;
    device_class_set_props(dc, esp32_timg_properties);
}

static const TypeInfo esp32_timg_info = {
    .name = TYPE_ESP32_TIMG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32TimgState),
    .instance_init = esp32_timg_init,
    .class_init = esp32_timg_class_init
};

static void esp32_timg_register_types(void)
{
    type_register_static(&esp32_timg_info);
}

type_init(esp32_timg_register_types)
