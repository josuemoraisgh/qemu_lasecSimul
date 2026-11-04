/*
 * ESP32 Analog Sensors peripheral
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/guest-random.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/misc/esp32_sens.h"
#include "hw/misc/esp32_rtcio.h"
#include "hw/misc/esp32_rtc_cntl.h"
#include "../softmmu/simuliface.h"
#include "../softmmu/vnext_b.h"

/* SENS register offsets and fields (ESP-IDF soc/esp32/register/soc/sens_reg.h). */
#define SENS_SAR_READ_CTRL      0x00  /* SAR1_DATA_INV bit 28 */
#define SENS_SAR_START_FORCE    0x2c  /* SAR1_BIT_WIDTH [1:0], SAR2_BIT_WIDTH [3:2] */
#define SENS_SAR_ATTEN1         0x34  /* 2 bits per ADC1 channel */
#define SENS_SAR_ATTEN2         0x38  /* 2 bits per ADC2 channel */
#define SENS_SAR_MEAS_START1    0x54  /* DATA [15:0], DONE 16, START 17, START_FORCE 18, EN_PAD [30:19] */
#define SENS_SAR_READ_CTRL2     0x90  /* SAR2_DATA_INV bit 29 */
#define SENS_SAR_MEAS_START2    0x94
/* Touch: MEAS_DELAY [15:0] and XPD_WAIT [23:16] in RTC_FAST (8 MHz) cycles, OUT_SEL 24, OUT_1EN 25. */
#define SENS_SAR_TOUCH_CTRL1    0x58
#define SENS_SAR_TOUCH_THRES1   0x5c  /* THRES1..5: channel 2k in [31:16], 2k+1 in [15:0] */
#define SENS_SAR_TOUCH_OUT1     0x70  /* OUT1..5, the same layout */
/* MEAS_EN [9:0] (the touched pads), MEAS_DONE 10, START_FSM_EN 11, START_EN 12, START_FORCE 13,
 * SLEEP_CYCLES [29:14] (RTC slow clock), MEAS_EN_CLR 30. */
#define SENS_SAR_TOUCH_CTRL2    0x84
#define SENS_SAR_TOUCH_ENABLE   0x8c  /* WORKEN [9:0], OUTEN2 [19:10], OUTEN1 [29:20] */
#define SENS_TOUCH_PROBE        0x380 /* the Core's touch probe (adapter TouchState), not a chip register */
#define ESP32_RTC_FAST_HZ       8000000

static bool esp32_analog_trace_enabled(void)
{
    const char *value = getenv("LASECSIMUL_TRACE_ANALOG");
    return value && value[0] && strcmp(value, "0") != 0;
}

/* The SAR ADC transfer function is the inverse of ESP-IDF's line-fitting characterization of a chip
 * with the default 1100 mV reference (components/esp_adc/esp32/adc_cali_line_fitting.c, the curve
 * analogReadMilliVolts() uses for a chip without eFuse calibration, like this one): per unit and
 * attenuation a line raw -> mV, and at 11 dB a lookup table from raw 2880 on, where the real ADC
 * bends and saturates near 3.1 V. A typical chip reads, for each pad voltage, the raw code whose
 * characterized voltage is nearest. */
#define ADC_VREF_MV          1100
#define ADC_LUT_VREF_LOW     1000
#define ADC_LUT_VREF_HIGH    1200
#define ADC_LUT_STEP         64
#define ADC_LUT_POINTS       20
#define ADC_LUT_LOW_THRESH   2880
#define ADC_LUT_HIGH_THRESH  (ADC_LUT_LOW_THRESH + ADC_LUT_STEP)

static const uint32_t adc_vref_atten_scale[2][4] = {
    {57431, 76236, 105481, 196602}, {57236, 76175, 105678, 197170} };
static const uint32_t adc_vref_atten_offset[2][4] = { {75, 78, 107, 142}, {63, 66, 89, 128} };
static const uint32_t adc_lut_low[2][ADC_LUT_POINTS] = {
    {2240, 2297, 2352, 2405, 2457, 2512, 2564, 2616, 2664, 2709, 2754, 2795, 2832, 2868, 2903, 2937, 2969, 3000, 3030, 3060},
    {2238, 2293, 2347, 2399, 2451, 2507, 2561, 2613, 2662, 2710, 2754, 2792, 2831, 2869, 2904, 2937, 2968, 2999, 3029, 3059} };
static const uint32_t adc_lut_high[2][ADC_LUT_POINTS] = {
    {2667, 2706, 2745, 2780, 2813, 2844, 2873, 2901, 2928, 2956, 2982, 3006, 3032, 3059, 3084, 3110, 3135, 3160, 3184, 3209},
    {2657, 2698, 2738, 2774, 2807, 2838, 2867, 2894, 2921, 2946, 2971, 2996, 3020, 3043, 3067, 3092, 3116, 3139, 3162, 3185} };

/* Characterized voltage (mV) at a real-valued 12-bit code `x` on ADC `unit` (0/1) at `atten`: IDF's
 * cali_raw_to_voltage() without its integer rounding -- the line, and at 11 dB the blend into the
 * lookup table over its first step and the table (bilinear in code and Vref) above it. */
static double esp32_adc_curve_mv(int unit, int atten, double x)
{
    const double coeff_a = (double)((ADC_VREF_MV * adc_vref_atten_scale[unit][atten]) / 4096) / 65536.0;
    const double linear = coeff_a * x + adc_vref_atten_offset[unit][atten];
    if (atten != 3 || x < ADC_LUT_LOW_THRESH) return linear;
    const double pos = (x - ADC_LUT_LOW_THRESH) / ADC_LUT_STEP;
    const int i = MIN((int)pos, ADC_LUT_POINTS - 2);
    const double f = pos - i;
    const double t = (double)(ADC_VREF_MV - ADC_LUT_VREF_LOW) / (ADC_LUT_VREF_HIGH - ADC_LUT_VREF_LOW);
    const double low = adc_lut_low[unit][i] + ((double)adc_lut_low[unit][i + 1] - adc_lut_low[unit][i]) * f;
    const double high = adc_lut_high[unit][i] + ((double)adc_lut_high[unit][i + 1] - adc_lut_high[unit][i]) * f;
    const double lut = low + (high - low) * t;
    if (x > ADC_LUT_HIGH_THRESH) return lut;
    return linear + (lut - linear) * (x - ADC_LUT_LOW_THRESH) / ADC_LUT_STEP;
}

/* Ideal 12-bit code (real-valued, 0..4096) a typical ESP32 has for `mv` on its pad: the curve's inverse,
 * pinned at both ends -- below the offset the ADC reads 0, above full scale it saturates. */
static double esp32_adc_ideal_code(int unit, int atten, double mv)
{
    double lo = 0.0, hi = 4096.0;
    if (mv <= esp32_adc_curve_mv(unit, atten, lo)) return 0.0;
    if (mv >= esp32_adc_curve_mv(unit, atten, hi)) return hi;
    for (int k = 0; k < 48; k++) {
        const double mid = 0.5 * (lo + hi);
        if (esp32_adc_curve_mv(unit, atten, mid) < mv) lo = mid; else hi = mid;
    }
    return lo;
}

/* A conversion of `mv` on ADC `unit` at `atten` and `width` bits (9..12): the floor of the ideal code at
 * that width; `inv` as SARx_DATA_INV / APB_SARADC_SARx_INV (the SAR's native output is inverted). */
uint32_t esp32_sens_adc_code(int unit, int atten, int width, double mv, bool inv)
{
    const uint32_t max = (1u << width) - 1u;
    uint32_t raw = (uint32_t)(esp32_adc_ideal_code(unit, atten, mv) / (double)(1u << (12 - width)));
    if (raw > max) raw = max;
    if (!inv) raw = ~raw & max;
    return raw;
}

/* MEAS_START1/2 read through vNext-B: the conversion result of the channel selected by EN_PAD, at this
 * very instant (the barrier syncs the Core first). A successive-approximation conversion of `width`
 * bits (SARx_BIT_WIDTH, 9..12) keeps the code's top bits -- the floor of the ideal value at that width,
 * up to the largest code -- and the SAR's native output is inverted unless SARx_DATA_INV is set, as
 * ESP-IDF sets it. */
static uint32_t esp32_sens_vnext_meas(Esp32SensState *s, int unit)
{
    vnext_b_lockstep_input_barrier();
    const int channel = unit ? s->channel2 : s->channel1;
    const uint32_t atten = (s->regs[(unit ? SENS_SAR_ATTEN2 : SENS_SAR_ATTEN1) / 4] >> (2 * channel)) & 3u;
    const uint32_t width = 9 + ((s->regs[SENS_SAR_START_FORCE / 4] >> (unit ? 2 : 0)) & 3u);
    const bool data_inv = unit ? (s->regs[SENS_SAR_READ_CTRL2 / 4] >> 29) & 1u
                               : (s->regs[SENS_SAR_READ_CTRL / 4] >> 28) & 1u;
    const double mv = vnext_b_adc_pad_tenths_mv((unit ? 8 : 0) + channel) / 10.0;
    const uint32_t max = (1u << width) - 1u;
    uint32_t raw = (uint32_t)(esp32_adc_ideal_code(unit, atten, mv) / (double)(1u << (12 - width)));
    if (raw > max) raw = max;
    if (!data_inv) raw = ~raw & max;
    return raw;
}

/* Touch sensor (ESP32 TRM, Touch Sensor). Each pad's oscillator charges and discharges the pad between
 * DREFL and DREFH with a current set by its slope (RTC_IO_TOUCH_PADn_DAC); the count of a measurement is
 * the cycles in MEAS_DELAY: T * I / (2 C dV). C is the pad's own (20 pF, a DevKitC pad with its trace)
 * plus what the circuit puts on it, which the Core measures at the start of each measurement (a finger
 * as a capacitor through a button, a capacitor). I is 1.72 uA per slope step: with Arduino's settings
 * (0x1000 cycles, 2.7 V/0.5 V/no attenuation, slope 7) touchRead() reads 70 on an untouched pad, a DevKitC's
 * value, and ~14 with ~80 pF of finger. The SENS registers have channels 8 and 9 swapped against the pads
 * (ESP-IDF touch_ll_num_wrap): SENS channel 8 is RTC_IO_TOUCH_PAD9 (GPIO32), 9 is PAD8 (GPIO33). A pad is
 * measured with its WORKEN bit and on the RTC domain (its RTC pad's MUX_SEL, esp32_rtcio_pad_is_rtc): a GPIO
 * in digital use is never touched. */
enum { TOUCH_IDLE, TOUCH_SLEEP, TOUCH_XPD, TOUCH_MEASURE };

static Esp32SensState *esp32_sens_device;

static unsigned touch_rtcio_pad(unsigned ch)
{
    return ch == 8 ? 9 : ch == 9 ? 8 : ch;
}

static uint32_t touch_channels(Esp32SensState *s)
{
    static const int8_t gpio[10] = {4, 0, 2, 15, 13, 12, 14, 27, 32, 33};
    const uint32_t worken = s->regs[SENS_SAR_TOUCH_ENABLE / 4] & 0x3ffu;
    uint32_t mask = 0;
    for (unsigned ch = 0; ch < 10; ch++)
        if (((worken >> ch) & 1) && esp32_rtcio_pad_is_rtc(gpio[ch])) mask |= 1u << ch;
    return mask;
}

static uint16_t touch_count(unsigned ch, int64_t meas_ns)
{
    static const double atten[4] = {1.5, 1.0, 0.5, 0.0}; /* DRANGE */
    const uint32_t cfg = esp32_rtcio_read_reg(0x90);       /* RTC_IO_TOUCH_CFG */
    const double high = 2.4 + 0.1 * ((cfg >> 29) & 3) - atten[(cfg >> 25) & 3];
    const double low = 0.5 + 0.1 * ((cfg >> 27) & 3);
    const double dv = MAX(high - low, 0.05);
    const unsigned slope = (esp32_rtcio_read_reg(0x94 + 4 * touch_rtcio_pad(ch)) >> 23) & 7;
    const double farads = 20e-12 + vnext_b_touch_cap_tenths_pf(ch) * 1e-13;
    const double count = meas_ns * 1e-9 * slope * 1.72e-6 / (2.0 * farads * dv);
    static int trace = -1;
    if (trace < 0) {
        const char *v = getenv("LASECSIMUL_TOUCH_TRACE");
        trace = v && *v && v[0] != '0';
    }
    if (trace)
        fprintf(stderr, "[TOUCH-QEMU] ch=%u cfg=%08x pad=%08x slope=%u dv=%.2f cap=%.1fpF meas=%" PRId64 "ns count=%.1f\n", ch,
                cfg, esp32_rtcio_read_reg(0x94 + 4 * touch_rtcio_pad(ch)), slope, dv, vnext_b_touch_cap_tenths_pf(ch) / 10.0,
                meas_ns, count);
    return count >= 65535.0 ? 65535 : (uint16_t)count;
}

static bool touch_timer_mode(Esp32SensState *s)
{
    const uint32_t ctrl2 = s->regs[SENS_SAR_TOUCH_CTRL2 / 4];
    return esp32_rtc_cntl_touch_timer_enabled() && (ctrl2 & BIT(11)) && !(ctrl2 & BIT(13));
}

/* A measurement: XPD_WAIT, then MEAS_DELAY. MEAS_DONE drops at its start. */
static void touch_begin(Esp32SensState *s, int64_t now)
{
    const uint32_t ctrl1 = s->regs[SENS_SAR_TOUCH_CTRL1 / 4];
    s->touch_meas_ns = (int64_t)(ctrl1 & 0xffff) * NANOSECONDS_PER_SECOND / ESP32_RTC_FAST_HZ;
    s->touch_done = false;
    s->touch_phase = TOUCH_XPD;
    timer_mod_ns(&s->touch_timer, now + (int64_t)((ctrl1 >> 16) & 0xff) * NANOSECONDS_PER_SECOND / ESP32_RTC_FAST_HZ);
}

static void touch_sleep(Esp32SensState *s, int64_t now)
{
    const uint32_t cycles = (s->regs[SENS_SAR_TOUCH_CTRL2 / 4] >> 14) & 0xffff;
    s->touch_phase = TOUCH_SLEEP;
    timer_mod_ns(&s->touch_timer, now + (int64_t)cycles * NANOSECONDS_PER_SECOND / esp32_rtc_cntl_slow_clk_hz());
}

/* The end of a measurement: the counts, the touched pads (below the threshold, or above with OUT_SEL),
 * MEAS_DONE, and the interrupt when SET1 is touched (OUT_1EN) or SET1 and SET2 both are. */
static void touch_finish(Esp32SensState *s, int64_t now)
{
    const uint32_t ctrl1 = s->regs[SENS_SAR_TOUCH_CTRL1 / 4];
    const bool above = (ctrl1 >> 24) & 1;
    uint32_t touched = 0;
    for (unsigned ch = 0; ch < 10; ch++) {
        if (!((s->touch_mask >> ch) & 1)) continue;
        s->touch_out[ch] = touch_count(ch, s->touch_meas_ns);
        const uint32_t thres = s->regs[(SENS_SAR_TOUCH_THRES1 + 4 * (ch / 2)) / 4];
        const uint16_t th = ch % 2 ? thres & 0xffff : thres >> 16;
        if (above ? s->touch_out[ch] > th : s->touch_out[ch] < th) touched |= 1u << ch;
    }
    s->touch_status |= touched;
    s->touch_done = true;
    const uint32_t enable = s->regs[SENS_SAR_TOUCH_ENABLE / 4];
    const uint32_t set1 = touched & (enable >> 20) & 0x3ff, set2 = touched & (enable >> 10) & 0x3ff;
    if ((ctrl1 >> 25) & 1 ? set1 != 0 : set1 != 0 && set2 != 0) esp32_rtc_cntl_touch_interrupt();
    if (touch_timer_mode(s)) touch_sleep(s, now);
    else s->touch_phase = TOUCH_IDLE;
}

static void touch_timer_cb(void *opaque)
{
    Esp32SensState *s = opaque;
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    switch (s->touch_phase) {
    case TOUCH_SLEEP:
        touch_begin(s, now);
        break;
    case TOUCH_XPD:
        /* The window opens: the Core measures the capacitance on the pads. A full lane: try again. */
        s->touch_mask = touch_channels(s);
        if (vnext_b_active()) {
            const uint16_t seq = s->touch_seq + 1;
            if (writeReg(s->iomem.addr + SENS_TOUCH_PROBE, ((uint64_t)seq << 16) | s->touch_mask) != VNEXT_PUBLISHED) {
                timer_mod_ns(&s->touch_timer, now + 1000);
                return;
            }
            s->touch_seq = seq;
        }
        s->touch_phase = TOUCH_MEASURE;
        timer_mod_ns(&s->touch_timer, now + s->touch_meas_ns);
        break;
    case TOUCH_MEASURE:
        /* The Core has not published this measurement's capacitance yet: hold the guest until it does. */
        if (vnext_b_active() && vnext_b_touch_done_seq() != s->touch_seq) {
            vnext_b_lockstep_hold_now();
            timer_mod_ns(&s->touch_timer, now + 1000);
            return;
        }
        touch_finish(s, now);
        break;
    default:
        break;
    }
}

bool esp32_sens_dac_digital(void)
{
    return esp32_sens_device && (esp32_sens_device->regs[0x98 / 4] & BIT(22));
}

void esp32_sens_touch_fsm_update(void)
{
    Esp32SensState *s = esp32_sens_device;
    if (!s) return;
    const bool timer = touch_timer_mode(s);
    if (timer && s->touch_phase == TOUCH_IDLE) {
        touch_sleep(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    } else if (!timer && s->touch_phase == TOUCH_SLEEP) {
        timer_del(&s->touch_timer);
        s->touch_phase = TOUCH_IDLE;
    }
}

static uint64_t esp32_sens_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32SensState *s = ESP32_SENS(opaque);
    uint32_t r = 0;
    //printf("esp32_sens_read 0x%lx\n",addr);
    switch(addr) {
    case SENS_SAR_MEAS_START1:
    case SENS_SAR_MEAS_START2: {
        const int unit = addr == SENS_SAR_MEAS_START2;
        r = vnext_b_active() ? esp32_sens_vnext_meas(s, unit) : (uint32_t)readReg(s->iomem.addr + addr);
        if (esp32_analog_trace_enabled()) {
            printf("[LasecSimul][ADC] read unit=%d channel=%d raw=%u\n", unit + 1, unit ? s->channel2 : s->channel1, r);
            fflush(stdout);
        }
        /* The conversion is complete when read (MEAS_DONE): its duration is not modeled. */
        return (s->regs[addr / 4] & ~0x1FFFFu) | 0x10000u | (r & 0xFFFFu);
    }
    case SENS_SAR_TOUCH_CTRL2:
        return (s->regs[addr / 4] & ~0x7ffu) | (s->touch_status & 0x3ffu) | (s->touch_done ? BIT(10) : 0);
    }
    if (addr >= SENS_SAR_TOUCH_OUT1 && addr < SENS_SAR_TOUCH_CTRL2) {
        const unsigned ch = (addr - SENS_SAR_TOUCH_OUT1) / 2;
        return ((uint32_t)s->touch_out[ch] << 16) | s->touch_out[ch + 1];
    }
    return addr < sizeof(s->regs) ? s->regs[addr / 4] : 0;
}

static int bitpos( int value )
{
    switch( value )
    {
        case 1: return 0; 
        case 2: return 1;
        case 4: return 2;
        case 8: return 3;
        case 16: return 4;
        case 32: return 5;
        case 64: return 6;
        case 128: return 7;
        case 256: return 8;
        case 512: return 9;
        case 1024: return 10;
        case 2048: return 11;
        case 4096: return 12;
        case 8192: return 13;
        case 16384: return 14;
        case 32768: return 15;
        case 65536: return 16;
       default      : return 0;
    }
}

static void esp32_sens_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned int size) {
    int cval;
    Esp32SensState *s = ESP32_SENS(opaque);
   // printf("esp32_sens_write 0x%lx 0x%lx\n",addr, value);
    if (addr == SENS_SAR_TOUCH_CTRL2) {
        /* MEAS_EN_CLR clears the touched pads; START_EN rising with START_FORCE starts one measurement. */
        const uint32_t old = s->regs[addr / 4];
        if (value & BIT(30)) s->touch_status = 0;
        s->regs[addr / 4] = (uint32_t)value & ~BIT(30);
        if ((value & BIT(13)) && (value & BIT(12)) && !(old & BIT(12)) &&
            (s->touch_phase == TOUCH_IDLE || s->touch_phase == TOUCH_SLEEP))
            touch_begin(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        esp32_sens_touch_fsm_update();
        return;
    }
    /* DAC sources/config reach the Core before this guest store is accepted: a full VNEXT_B lane replays it.
     * The Core drives analog pins; F4 selects I2S DMA and FC carries the SENS cosine-generator registers. */
    if (addr == 0x98) {
        if (((s->regs[0x98 / 4] ^ (uint32_t)value) & BIT(22)) &&
            writeReg(0x3FF484F4, (value >> 22) & 1) != VNEXT_PUBLISHED) return;
        if (writeReg(0x3FF484FC, (uint32_t)value & 0x1FFFFu) != VNEXT_PUBLISHED) return;
    } else if (addr == 0x9c) {
        if (writeReg(0x3FF484FC, BIT(31) | ((uint32_t)value & 0x07FFFFFFu)) != VNEXT_PUBLISHED) return;
    }
    if (addr < sizeof(s->regs)) s->regs[addr / 4] = (uint32_t)value;
    switch(addr) {
    case 0x54://SENS_MEAS1_START_SAR
     cval = (value & 0x7FF80000) >> 19;
     if(cval){
       s->channel1 = bitpos(cval);
     }
     /* vNext-B converts here (esp32_sens_vnext_meas); only the legacy arena asks the Core. */
     if (!vnext_b_active()) writeReg(s->iomem.addr + addr, value);
    break;
    case 0x94://SENS_MEAS2_START_SAR
     cval = (value & 0x7FF80000) >> 19;
     if(cval){
       s->channel2 = bitpos(cval);
     }
     if (!vnext_b_active()) writeReg(s->iomem.addr + addr, value);
    break;
    }
}

static const MemoryRegionOps esp32_sens_ops = {
    .read =  esp32_sens_read,
    .write = esp32_sens_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_sens_init(Object *obj)
{
    Esp32SensState *s = ESP32_SENS(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_sens_ops, s,
                          TYPE_ESP32_SENS, 0x400);
    /* E118-AUDIT-2 (EVIDENCE.md, 2026-09-05): see the matching comment in hw/i2c/esp32_i2c.c. */
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio(sbd, &s->iomem);

    memset(s->ADC_values, 0, sizeof(s->ADC_values));
    s->channel1 = 0;
    s->channel2 = 0;
    timer_init_ns(&s->touch_timer, QEMU_CLOCK_VIRTUAL, touch_timer_cb, s);
    esp32_sens_device = s;
}

/* Reset values of the SENS registers (every field's default in ESP-IDF sens_reg.h): among them 12-bit
 * width, 11 dB on every pad and the SAR's native (inverted) output. */
static void esp32_sens_reset(DeviceState *dev)
{
    static const struct { uint16_t offset; uint32_t value; } resets[] = {
        {0x000, 0x00070902}, {0x008, 0x000a000a}, {0x00c, 0x0020000a}, {0x010, 0x0707338f},
        {0x018, 0x000000c8}, {0x01c, 0x00000064}, {0x020, 0x00000032}, {0x024, 0x00000028},
        {0x028, 0x00000014}, {0x02c, 0x0000000f}, {0x030, 0x00100200}, {0x034, 0xffffffff},
        {0x038, 0xffffffff}, {0x04c, 0x00066002}, {0x058, 0x02041000}, {0x084, 0x00400800},
        {0x08c, 0x3fffffff}, {0x090, 0x00070902}, {0x09c, 0x03000000}, {0x0a0, 0x00000003},
        {0x0fc, 0x01605180},
    };
    Esp32SensState *s = ESP32_SENS(dev);
    memset(s->regs, 0, sizeof(s->regs));
    for (size_t i = 0; i < ARRAY_SIZE(resets); i++) s->regs[resets[i].offset / 4] = resets[i].value;
    s->channel1 = 0;
    s->channel2 = 0;
    timer_del(&s->touch_timer);
    s->touch_phase = TOUCH_IDLE;
    s->touch_mask = 0;
    memset(s->touch_out, 0, sizeof(s->touch_out));
    s->touch_status = 0;
    s->touch_done = false;
}

static void esp32_sens_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->reset = esp32_sens_reset;
}

static const TypeInfo esp32_sens_info = {
    .name = TYPE_ESP32_SENS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32SensState),
    .instance_init = esp32_sens_init,
    .class_init = esp32_sens_class_init,
};

static void esp32_sens_register_types(void)
{
    type_register_static(&esp32_sens_info);
}

type_init(esp32_sens_register_types)
