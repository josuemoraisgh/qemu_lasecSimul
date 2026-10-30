#include "qemu/osdep.h"
#include <math.h>
#include "hw/sysbus.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/misc/esp32_ledc.h"

#include "../softmmu/simuliface.h"

#define ESP32_LEDC_REGS_SIZE (A_LEDC_CONF_REG + 4)

/* Register layout (ESP32 TRM, LED PWM chapter). Channels: HSCH0-7 at 0x000, LSCH0-7 at 0x0A0, 0x14
 * apart -- CONF0 +0x0, HPOINT +0x4, DUTY +0x8, CONF1 +0xC, DUTY_R +0x10. Timers: HSTIMER0-3 at
 * 0x140, LSTIMER0-3 at 0x160, 8 apart -- CONF +0x0, VALUE +0x4. */
#define LEDC_CHANNEL_BYTES       0x14
#define LEDC_TIMER_BASE          A_LEDC_HSTIMER0_CONF_REG
#define LEDC_CONF0_SIG_OUT_EN    (1u << 2)
#define LEDC_CONF0_LS_PARA_UP    (1u << 4)   /* LSCHn only, self-clearing */
#define LEDC_CONF1_DUTY_START    (1u << 31)  /* self-clearing */
#define LEDC_CONF1_DUTY_INC      (1u << 30)
#define LEDC_CONF1_DUTY_NUM(v)   (((v) >> 20) & 0x3FFu)
#define LEDC_CONF1_DUTY_CYCLE(v) (((v) >> 10) & 0x3FFu)
#define LEDC_CONF1_DUTY_SCALE(v) ((v) & 0x3FFu)
#define LEDC_INT_DUTY_CHNG_END(channel) (1u << (8 + (channel)))  /* HSCH0-7 bits 8-15, LSCH0-7 16-23 */
#define LEDC_DUTY_MASK           0x1FFFFFFu  /* 21-bit integer part + 4 fractional bits */
#define LEDC_TIMER_RES_MASK      0x1Fu
#define LEDC_TIMER_DIV_SHIFT     5
#define LEDC_TIMER_DIV_MASK      0x3FFFFu    /* 10.8 fixed point */
#define LEDC_TIMER_PAUSE         (1u << 23)
#define LEDC_TIMER_RST           (1u << 24)
#define LEDC_TIMER_TICK_SEL      (1u << 25)
#define LEDC_LSTIMER_PARA_UP     (1u << 26)  /* LSTIMERn only, self-clearing */
#define LEDC_CONF_APB_CLK_SEL    (1u << 0)

static bool ledc_is_channel_reg(hwaddr addr, int *channel, hwaddr *offset)
{
    if (addr >= LEDC_TIMER_BASE) return false;
    *channel = addr / LEDC_CHANNEL_BYTES;
    *offset = addr % LEDC_CHANNEL_BYTES;
    return true;
}

static bool ledc_is_timer_reg(hwaddr addr, int *timer, hwaddr *offset)
{
    if (addr < LEDC_TIMER_BASE || addr >= A_LEDC_INT_RAW_REG) return false;
    *timer = (addr - LEDC_TIMER_BASE) / 8;
    *offset = (addr - LEDC_TIMER_BASE) % 8;
    return true;
}

static uint32_t ledc_timer_conf(Esp32LEDCState *s, int timer)
{
    return s->regs[(LEDC_TIMER_BASE >> 2) + timer * 2];
}

/* Counter clock: REF_TICK (1 MHz) unless TICK_SEL; with TICK_SEL a high-speed timer counts APB_CLK
 * (80 MHz) and a low-speed timer counts SLOW_CLK, which is APB_CLK only when LEDC_CONF.APB_CLK_SEL
 * is set and the 8 MHz RC_FAST clock otherwise. */
static uint64_t ledc_timer_src_hz(Esp32LEDCState *s, int timer)
{
    const uint32_t conf = ledc_timer_conf(s, timer);
    if (!(conf & LEDC_TIMER_TICK_SEL)) return 1000000;
    if (timer < 4) return 80000000;
    return (s->regs[A_LEDC_CONF_REG >> 2] & LEDC_CONF_APB_CLK_SEL) ? 80000000 : 8000000;
}

static uint32_t ledc_timer_running_value(Esp32LEDCState *s, int timer)
{
    const uint32_t conf = ledc_timer_conf(s, timer);
    const uint32_t res = conf & LEDC_TIMER_RES_MASK;
    const uint32_t div = (conf >> LEDC_TIMER_DIV_SHIFT) & LEDC_TIMER_DIV_MASK;
    if (!res || !div || (conf & LEDC_TIMER_RST)) return 0;
    const int64_t elapsed = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->timer_epoch_ns[timer];
    if (elapsed <= 0) return 0;
    /* ticks = elapsed * f_src / (div / 256) -- 128-bit to stay exact for long uptimes */
    const __uint128_t ticks = (__uint128_t)elapsed * ledc_timer_src_hz(s, timer) * 256u /
                              ((__uint128_t)div * 1000000000u);
    return (uint32_t)(ticks & ((1u << res) - 1u));
}

static uint32_t ledc_timer_value(Esp32LEDCState *s, int timer)
{
    if (ledc_timer_conf(s, timer) & LEDC_TIMER_PAUSE) return s->timer_frozen[timer];
    return ledc_timer_running_value(s, timer);
}

static int ledc_channel_timer(Esp32LEDCState *s, int channel)
{
    const uint32_t conf0 = s->regs[(channel * LEDC_CHANNEL_BYTES) >> 2];
    return (int)(conf0 & 0x3u) + (channel >= 8 ? 4 : 0);
}

/* Counter period of `timer` in ns: 2^res ticks of div/256 source clocks; 0 when it is not counting. */
static long double ledc_timer_period_ns(Esp32LEDCState *s, int timer)
{
    const uint32_t conf = ledc_timer_conf(s, timer);
    const uint32_t res = conf & LEDC_TIMER_RES_MASK;
    const uint32_t div = (conf >> LEDC_TIMER_DIV_SHIFT) & LEDC_TIMER_DIV_MASK;
    if (!res || !div || (conf & (LEDC_TIMER_PAUSE | LEDC_TIMER_RST))) return 0;
    return (long double)div / 256.0L * 1.0e9L / (long double)ledc_timer_src_hz(s, timer) *
           (long double)(1u << res);
}

static void ledc_update_irq(Esp32LEDCState *s)
{
    qemu_set_irq(s->irq, (s->regs[A_LEDC_INT_RAW_REG >> 2] & s->regs[A_LEDC_INT_ENA_REG >> 2]) != 0);
}

static uint32_t ledc_fade_duty(Esp32LEDCState *s, int channel, uint32_t steps)
{
    const uint32_t conf1 = s->fade_conf1[channel];
    /* DUTY_SCALE moves the integer part of the duty (above its 4 fractional bits). */
    const int64_t delta = (int64_t)steps * ((int64_t)LEDC_CONF1_DUTY_SCALE(conf1) << 4);
    int64_t duty = (conf1 & LEDC_CONF1_DUTY_INC) ? (int64_t)s->fade_start_duty[channel] + delta
                                                  : (int64_t)s->fade_start_duty[channel] - delta;
    if (duty < 0) duty = 0;
    if (duty > LEDC_DUTY_MASK) duty = LEDC_DUTY_MASK;
    return (uint32_t)duty;
}

/* Duty in effect now (CHn_DUTY_R): the previous one until the first overflow after DUTY_START, then
 * the start duty moved DUTY_SCALE per DUTY_CYCLE periods, at most DUTY_NUM times. */
static uint32_t ledc_duty_now(Esp32LEDCState *s, int channel)
{
    if (!s->fade_active[channel]) return s->duty_r[channel];
    const long double now = (long double)qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (now < s->fade_first_ns[channel]) return s->fade_prev_duty[channel];
    const uint32_t num = LEDC_CONF1_DUTY_NUM(s->fade_conf1[channel]);
    uint64_t steps = num;
    if (s->fade_step_ns[channel] > 0) {
        const long double elapsed = (now - s->fade_first_ns[channel]) / s->fade_step_ns[channel];
        if (elapsed < (long double)num) steps = (uint64_t)elapsed;
    }
    return ledc_fade_duty(s, channel, (uint32_t)steps);
}

static void ledc_start_update(Esp32LEDCState *s, int channel, uint32_t conf1)
{
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->fade_prev_duty[channel] = ledc_duty_now(s, channel);
    s->fade_start_duty[channel] = s->regs[(channel * LEDC_CHANNEL_BYTES + 0x8) >> 2] & LEDC_DUTY_MASK;
    s->fade_conf1[channel] = conf1 & ~LEDC_CONF1_DUTY_START;
    const uint32_t num = LEDC_CONF1_DUTY_NUM(conf1);
    s->duty_r[channel] = ledc_fade_duty(s, channel, num);
    const int timer = ledc_channel_timer(s, channel);
    const long double period = ledc_timer_period_ns(s, timer);
    if (period <= 0) {
        /* Counter not running: no overflow to wait for -- the duty takes effect as written. */
        s->fade_active[channel] = false;
        timer_del(&s->fade_end_timer[channel]);
        return;
    }
    const long double elapsed = (long double)(now - s->timer_epoch_ns[timer]);
    const long double overflows = elapsed < 0 ? 1.0L : floorl(elapsed / period) + 1.0L;
    s->fade_first_ns[channel] = (long double)s->timer_epoch_ns[timer] + overflows * period;
    s->fade_step_ns[channel] = period * (long double)LEDC_CONF1_DUTY_CYCLE(conf1);
    s->fade_end_ns[channel] = (int64_t)ceill(s->fade_first_ns[channel] + (long double)num * s->fade_step_ns[channel]);
    s->fade_active[channel] = true;
    timer_mod(&s->fade_end_timer[channel], s->fade_end_ns[channel]);
}

static void ledc_fade_end_cb(void *opaque)
{
    Esp32LEDCState *s = ESP32_LEDC(opaque);
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    for (int channel = 0; channel < ESP32_LEDC_CHANNEL_CNT; ++channel) {
        if (!s->fade_active[channel] || now < s->fade_end_ns[channel]) continue;
        s->fade_active[channel] = false;
        s->regs[A_LEDC_INT_RAW_REG >> 2] |= LEDC_INT_DUTY_CHNG_END(channel);
    }
    ledc_update_irq(s);
}

static uint64_t esp32_ledc_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32LEDCState *s = ESP32_LEDC(opaque);
    int index;
    hwaddr offset;
    if (addr >= ESP32_LEDC_REGS_SIZE) return 0;
    if (ledc_is_channel_reg(addr, &index, &offset) && offset == 0x10) {
        return ledc_duty_now(s, index);                       /* CHn_DUTY_R */
    }
    if (ledc_is_timer_reg(addr, &index, &offset) && offset == 0x4) {
        return ledc_timer_value(s, index);                    /* TIMERn_VALUE */
    }
    if (addr == A_LEDC_INT_ST_REG) {
        return s->regs[A_LEDC_INT_RAW_REG >> 2] & s->regs[A_LEDC_INT_ENA_REG >> 2];
    }
    if (addr == A_LEDC_INT_CLR_REG) return 0;                 /* write-only */
    return s->regs[addr >> 2];
}

static void esp32_ledc_write(void *opaque, hwaddr addr,
                            uint64_t value, unsigned int size)
{
    Esp32LEDCState *s = ESP32_LEDC(opaque);
    const char *trace = getenv("LASECSIMUL_TRACE_ANALOG");
    if (trace && trace[0] && strcmp(trace, "0") != 0) {
        printf("[LasecSimul][LEDC] write addr=0x%03llx value=0x%08llx\n",
               (unsigned long long)addr, (unsigned long long)value);
        fflush(stdout);
    }
    if (addr >= ESP32_LEDC_REGS_SIZE) return;

    uint32_t stored = (uint32_t)value;
    int index;
    hwaddr offset;
    if (ledc_is_channel_reg(addr, &index, &offset)) {
        switch (offset) {
        case 0x0:                                             /* CHn_CONF0 */
            if (index >= 8) stored &= ~LEDC_CONF0_LS_PARA_UP;
            break;
        case 0x8:                                             /* CHn_DUTY */
            stored &= LEDC_DUTY_MASK;
            break;
        case 0xC:                                             /* CHn_CONF1 */
            if (stored & LEDC_CONF1_DUTY_START) ledc_start_update(s, index, stored);
            stored &= ~LEDC_CONF1_DUTY_START;
            break;
        case 0x10:                                            /* CHn_DUTY_R is read-only */
            return;
        }
        s->regs[addr >> 2] = stored;
    } else if (ledc_is_timer_reg(addr, &index, &offset)) {
        if (offset == 0x4) return;                            /* TIMERn_VALUE is read-only */
        const uint32_t old = ledc_timer_conf(s, index);
        if (index >= 4) stored &= ~LEDC_LSTIMER_PARA_UP;
        const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if ((stored & LEDC_TIMER_PAUSE) && !(old & LEDC_TIMER_PAUSE)) {
            s->timer_frozen[index] = ledc_timer_running_value(s, index);
        }
        if ((old & LEDC_TIMER_RST) && !(stored & LEDC_TIMER_RST)) {
            s->timer_epoch_ns[index] = now;                   /* counter restarts from 0 */
        }
        s->regs[addr >> 2] = stored;
        if (!(stored & LEDC_TIMER_PAUSE) && (old & LEDC_TIMER_PAUSE)) {
            /* resume from the frozen count: move the epoch so the running value continues */
            const uint32_t div = (stored >> LEDC_TIMER_DIV_SHIFT) & LEDC_TIMER_DIV_MASK;
            const uint64_t hz = ledc_timer_src_hz(s, index);
            if (div && hz) {
                s->timer_epoch_ns[index] = now - (int64_t)((__uint128_t)s->timer_frozen[index] * div *
                                                           1000000000u / ((__uint128_t)hz * 256u));
            }
        }
    } else if (addr == A_LEDC_INT_CLR_REG) {
        s->regs[A_LEDC_INT_RAW_REG >> 2] &= ~stored;
        ledc_update_irq(s);
    } else if (addr == A_LEDC_INT_RAW_REG || addr == A_LEDC_INT_ST_REG) {
        /* read-only status */
    } else {
        s->regs[addr >> 2] = stored;                          /* INT_ENA, LEDC_CONF */
        if (addr == A_LEDC_INT_ENA_REG) ledc_update_irq(s);
    }
    /* The Core-side adapter rebuilds the pin waveform from the raw write, self-clearing update
     * bits included (they tell it when a new duty/configuration takes effect). */
    writeReg( s->iomem.addr+addr, value );
}

static const MemoryRegionOps esp32_ledc_ops = {
        .read =  esp32_ledc_read,
        .write = esp32_ledc_write,
        .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_ledc_realize(DeviceState *dev, Error **errp)
{
    Esp32LEDCState *s = ESP32_LEDC(dev);
    for (int i = 0; i < ESP32_LEDC_CHANNEL_CNT; i++) {
        qdev_realize(DEVICE(&s->led[i]), NULL, &error_fatal);
    }
}

static void esp32_ledc_init(Object *obj)
{
    Esp32LEDCState *s = ESP32_LEDC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    qdev_init_gpio_out_named(DEVICE(s), s->ledc_sync, ESP32_LEDC_SYNC, 1);
    memory_region_init_io(&s->iomem, obj, &esp32_ledc_ops, s,
                          TYPE_ESP32_LEDC, ESP32_LEDC_REGS_SIZE);
    /* E118-AUDIT-2 (EVIDENCE.md, 2026-09-05): see the matching comment in hw/i2c/esp32_i2c.c. */
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);   /* ETS_LEDC_INTR_SOURCE (DUTY_CHNG_END) */
    for (int i = 0; i < ESP32_LEDC_CHANNEL_CNT; i++) {
        object_initialize_child(obj, g_strdup_printf("led%d", i + 1), &s->led[i], TYPE_LED);
        s->led[i].color = (char *)"blue";
        timer_init_ns(&s->fade_end_timer[i], QEMU_CLOCK_VIRTUAL, ledc_fade_end_cb, s);
    }
}

static void esp32_ledc_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = esp32_ledc_realize;
}

static const TypeInfo esp32_ledc_info = {
        .name = TYPE_ESP32_LEDC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Esp32LEDCState),
        .instance_init = esp32_ledc_init,
        .class_init = esp32_ledc_class_init
};

static void esp32_ledc_register_types(void)
{
    type_register_static(&esp32_ledc_info);
}

type_init(esp32_ledc_register_types)
