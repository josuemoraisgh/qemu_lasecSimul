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
    case 0x84://SENS_SAR_TOUCH_CTRL2_REG
	return (1<<10);
    }
// 2=gpio2, 3=gpio15, 4=gpio14(13?), 5=gpio12, 7=gpio27, 8=gpio33, 9=gpio32
// land +/- 300: 2=12166,31743 15=13618,31585 13=15277,31743 12=16798,31743 27=18388,3071 33=13791,2993 32=12166,2914
// port	       : 2=1417,12132  15=1339,13791  13=1496,15312  12=1417,16694  27=30010,18388 33=30088,13860 32=30010,12201
    if(addr>=0x70 && addr<0x84) {
	int n1=((addr-0x70)/4)*2;
        return ((1500-s->touch_sensor[n1]+rand()%20)<<16) | (1500-s->touch_sensor[n1+1]+rand()%20);
    }

//    qemu_guest_getrandom_nofail(&r, sizeof(r));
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

    memset(s->touch_sensor, 0, sizeof(s->touch_sensor));
    memset(s->ADC_values, 0, sizeof(s->ADC_values));
    s->channel1 = 0;
    s->channel2 = 0;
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
