#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"


#define TYPE_ESP32_ANA "misc.esp32.ana"
#define ESP32_ANA(obj) OBJECT_CHECK(Esp32AnaState, (obj), TYPE_ESP32_ANA)

typedef struct Esp32AnaState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t mem[1024];
} Esp32AnaState;



/* The APLL coefficients the ROM's analog I2C writes left (hw/misc/esp32_ana.c): `sdm` = (4 + SDM2) << 16 |
 * SDM1 << 8 | SDM0 and the output divider; APLL = XTAL * sdm / 65536 / (2 * (o_div + 2)). */
bool esp32_ana_apll(uint32_t *sdm, uint32_t *o_div);
