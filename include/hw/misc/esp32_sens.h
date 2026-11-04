#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/misc/esp32_reg.h"


#define TYPE_ESP32_SENS "misc.esp32.sens"
#define ESP32_SENS(obj) OBJECT_CHECK(Esp32SensState, (obj), TYPE_ESP32_SENS)

#define ESP32_SENS_REG_COUNT (0x400 / 4)

typedef struct Esp32SensState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    int touch_sensor[10];
    short ADC_values[32];
    int channel1;
    int channel2;
    /* Every SENS register as last written: the firmware reads them back (ESP-IDF sets the attenuation
     * of one channel with a read-modify-write of SENS_SAR_ATTENx). */
    uint32_t regs[ESP32_SENS_REG_COUNT];
} Esp32SensState;

//#define ESP32_RNG_BASE (DR_REG_WDEV_BASE + 0x144)

