#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "qemu/timer.h"
#include "hw/misc/esp32_reg.h"


#define TYPE_ESP32_SENS "misc.esp32.sens"
#define ESP32_SENS(obj) OBJECT_CHECK(Esp32SensState, (obj), TYPE_ESP32_SENS)

#define ESP32_SENS_REG_COUNT (0x400 / 4)

typedef struct Esp32SensState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    short ADC_values[32];
    int channel1;
    int channel2;
    /* Every SENS register as last written: the firmware reads them back (ESP-IDF sets the attenuation
     * of one channel with a read-modify-write of SENS_SAR_ATTENx). */
    uint32_t regs[ESP32_SENS_REG_COUNT];
    /* Touch sensor (ESP32 TRM, Touch Sensor): the measurement FSM (timer or software start), the last
     * count of each SENS channel, the touched pads (SENS_TOUCH_MEAS_EN, until MEAS_EN_CLR) and MEAS_DONE.
     * The Core measures the capacitance the circuit puts on each pad at the start of a measurement. */
    QEMUTimer touch_timer;
    int touch_phase;
    int64_t touch_meas_ns;
    uint32_t touch_mask;
    uint16_t touch_seq;
    uint16_t touch_out[10];
    uint32_t touch_status;
    bool touch_done;
} Esp32SensState;

/* TOUCH_SLP_TIMER_EN, START_FSM_EN or START_FORCE changed: start or stop the timer FSM. */
void esp32_sens_touch_fsm_update(void);
/* SAR_DAC_CTRL1.DAC_DIG_FORCE: the DACs are fed by I2S0 (built-in DAC mode). */
bool esp32_sens_dac_digital(void);
/* One SAR ADC conversion (esp32_sens.c): `mv` on ADC `unit` (0/1) at `atten` (0..3) and `width` bits. */
uint32_t esp32_sens_adc_code(int unit, int atten, int width, double mv, bool inv);

//#define ESP32_RNG_BASE (DR_REG_WDEV_BASE + 0x144)
