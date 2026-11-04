#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"

#define TYPE_ESP32_RTCIO "misc.esp32.rtcio"
#define ESP32_RTCIO(obj) OBJECT_CHECK(Esp32RtcIoState, (obj), TYPE_ESP32_RTCIO)

#define ESP32_RTCIO_REGS (0xCC / 4)

/* RTC IO MUX (ESP32 TRM, RTC_IO): the RTC domain's view of the 18 RTC GPIOs -- pads, the ext0 wakeup
 * selection, the DAC and touch pads. It was an unimplemented stub (writes lost, reads 0). */
typedef struct Esp32RtcIoState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[ESP32_RTCIO_REGS];
} Esp32RtcIoState;

REG32(RTC_IO_EXT_WAKEUP0, 0xBC)
    FIELD(RTC_IO_EXT_WAKEUP0, SEL, 27, 5)

/* GPIO number of RTC GPIO `rtc` (0..17), -1 out of range. */
int esp32_rtcio_gpio_of(unsigned rtc);
/* Level of GPIO `gpio` at the pad (vNext-B snapshot). The caller syncs first in vCPU context. */
bool esp32_rtcio_pad_level(int gpio);
/* RTC GPIO selected for the ext0 wakeup (RTC_IO_EXT_WAKEUP0_REG.SEL). */
unsigned esp32_rtcio_ext0_sel(void);
/* An RTC_IO register as the firmware left it (the touch configuration, TOUCH_CFG and TOUCH_PADn). */
uint32_t esp32_rtcio_read_reg(unsigned offset);
/* GPIO `gpio` is on the RTC domain (its RTC pad's MUX_SEL). */
bool esp32_rtcio_pad_is_rtc(int gpio);
