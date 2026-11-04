// Modified by Santiago Gonzalez, April 2025

#pragma once

#include "hw/sysbus.h"
#include "hw/hw.h"
#include "hw/registerfields.h"

#define TYPE_ESP32_GPIO "esp32.gpio"
#define ESP32_GPIO(obj)           OBJECT_CHECK( Esp32GpioState      , (obj), TYPE_ESP32_GPIO )
#define ESP32_GPIO_GET_CLASS(obj) OBJECT_GET_CLASS( Esp32GpioClass  , obj  , TYPE_ESP32_GPIO )
#define ESP32_GPIO_CLASS(klass)   OBJECT_CLASS_CHECK(E sp32GpioClass, klass, TYPE_ESP32_GPIO )

REG32( GPIO_STRAP, 0x0038 )

#define ESP32_STRAP_MODE_FLASH_BOOT 0x12
#define ESP32_STRAP_MODE_UART_BOOT  0x0f

typedef struct Esp32GpioState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t gpio_out;
    uint32_t gpio_out1;      /* GPIO_OUT1_REG: GPIO32..39 (only 32/33 can drive) */
    uint32_t strap_mode;
    uint32_t gpio_in[2];
    uint32_t gpio_status[2];
    /* Derived from gpio_status and each GPIO_PINn_REG enable bits (TRM 4.12): never written by
     * the guest, recomputed by esp32_gpio_update_irq(). */
    uint32_t gpio_pcpu_int[2];
    uint32_t gpio_acpu_int[2];
    uint32_t gpio_pcpu_nmi_int[2];
    uint32_t gpio_acpu_nmi_int[2];
    uint32_t gpio_enable;
    uint32_t gpio_enable1;   /* GPIO_ENABLE1_REG: GPIO32..39 */
    uint32_t gpio_pin[40];
    uint32_t gpio_in_sel[256];
    uint32_t gpio_out_sel[256];
} Esp32GpioState;

typedef struct Esp32GpioClass {
    SysBusDeviceClass parent_class;
} Esp32GpioClass;

/* vNext-B: the Core pushes each pad level change (GPIO_IN / GPIO_IN1 word) as it happens, so edge
 * interrupts fire on the edge like the real chip instead of only when the guest polls GPIO_IN. */
void esp32_gpio_vnext_bind(Esp32GpioState *s);
void esp32_gpio_vnext_input(uint64_t address, uint64_t value);
/* True when some pin has a GPIO interrupt armed (INT_TYPE set and an INT_ENA bit), i.e. the guest
 * can see a pad edge without reading GPIO_IN. Used by the VNEXT_B exact lockstep. */
bool esp32_gpio_vnext_irq_armed(void);
/* Light sleep: some pin with WAKEUP_ENABLE is at its INT_TYPE level (RTC_CNTL GPIO wakeup). */
bool esp32_gpio_wakeup_pending(void);
/* The level peripheral input signal `signal` (gpio_sig_map.h) gets through the GPIO matrix. */
bool esp32_gpio_in_signal_level(unsigned signal);
