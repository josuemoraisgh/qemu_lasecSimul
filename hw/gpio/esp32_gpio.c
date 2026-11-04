/*
 * ESP32 GPIO emulation
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
// Modified by Santiago Gonzalez, April 2025

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/gpio/esp32_gpio.h"
#include "hw/misc/esp32_rtc_cntl.h"

#include "../softmmu/simuliface.h"
#include "../softmmu/vnext_b.h"


#define GPIO_OFFSET 0x3FF44000

static bool esp32_gpio_trace_enabled(void)
{
    static int enabled = -1;

    if (enabled < 0) {
        const char *value = getenv("LASECSIMUL_TRACE_GPIO");
        enabled = value && value[0] && strcmp(value, "0") != 0;
    }
    return enabled;
}

/* GPIO_PINn_REG fields (ESP32 TRM, "GPIO_PINn_REG"): INT_TYPE in bits 9:7, INT_ENA in bits 17:13
 * -- bit 13 APP CPU interrupt, 14 APP CPU NMI, 15 PRO CPU interrupt, 16 PRO CPU NMI. */
#define GPIO_PIN_INT_TYPE(v)   (((v) >> 7) & 7)
#define GPIO_PIN_INT_APP       (1u << 13)
#define GPIO_PIN_INT_APP_NMI   (1u << 14)
#define GPIO_PIN_INT_PRO       (1u << 15)
#define GPIO_PIN_INT_PRO_NMI   (1u << 16)
enum { GPIO_INT_DISABLED, GPIO_INT_POSEDGE, GPIO_INT_NEGEDGE, GPIO_INT_ANYEDGE,
       GPIO_INT_LOW_LEVEL, GPIO_INT_HIGH_LEVEL };

static Esp32GpioState *vnext_gpio_instance;

static bool gpio_pin_level( Esp32GpioState *gpioS, int pin )
{
    return (gpioS->gpio_in[pin >= 32] >> (pin & 31)) & 1u;
}

/* Recomputes the per-CPU interrupt status words and the interrupt line from GPIO_STATUS, the same
 * way the hardware does: a level-triggered pin keeps (re-asserts) its STATUS bit for as long as the
 * level is present -- clearing it while the level holds sets it again -- and *_INT is STATUS masked
 * by each pin's enable bits. The line is the OR of everything pending, so clearing one pin never
 * drops another pin's pending interrupt. */
static void esp32_gpio_update_irq( Esp32GpioState *gpioS )
{
    bool pending = false;
    for( int n = 0; n < 2; ++n ){
        const int start = n ? 32 : 0;
        const int end   = n ? 40 : 32;
        uint32_t pro = 0, app = 0, proNmi = 0, appNmi = 0;
        for( int pin = start; pin < end; ++pin ){
            const uint32_t bit  = 1u << (pin - start);
            const uint32_t conf = gpioS->gpio_pin[pin];
            const int type = GPIO_PIN_INT_TYPE( conf );
            const bool level = gpio_pin_level( gpioS, pin );
            if( (type == GPIO_INT_LOW_LEVEL && !level) || (type == GPIO_INT_HIGH_LEVEL && level) )
                gpioS->gpio_status[n] |= bit;
            if( !(gpioS->gpio_status[n] & bit) ) continue;
            if( conf & GPIO_PIN_INT_PRO     ) pro    |= bit;
            if( conf & GPIO_PIN_INT_APP     ) app    |= bit;
            if( conf & GPIO_PIN_INT_PRO_NMI ) proNmi |= bit;
            if( conf & GPIO_PIN_INT_APP_NMI ) appNmi |= bit;
        }
        gpioS->gpio_pcpu_int[n]     = pro;
        gpioS->gpio_acpu_int[n]     = app;
        gpioS->gpio_pcpu_nmi_int[n] = proNmi;
        gpioS->gpio_acpu_nmi_int[n] = appNmi;
        pending |= (pro | app) != 0;
    }
    qemu_set_irq( gpioS->irq, pending );
}

/* New pad levels for GPIO_IN (n=0) or GPIO_IN1 (n=1): latches edge-triggered STATUS bits on the
 * matching edge, then lets esp32_gpio_update_irq() handle level triggers and the line. */
static void esp32_gpio_set_input( Esp32GpioState *gpioS, int n, uint32_t newVal )
{
    if( n ) newVal &= 0xFFu;                     // GPIO32..39 only
    const uint32_t changed = newVal ^ gpioS->gpio_in[n];
    gpioS->gpio_in[n] = newVal;
    if( !changed ) return;

    const int start = n ? 32 : 0;
    const int end   = n ? 40 : 32;
    for( int pin = start; pin < end; ++pin ){
        const uint32_t bit = 1u << (pin - start);
        if( !(changed & bit) ) continue;
        const bool rising = (newVal & bit) != 0;
        const int type = GPIO_PIN_INT_TYPE( gpioS->gpio_pin[pin] );
        if( (type == GPIO_INT_POSEDGE && rising) || (type == GPIO_INT_NEGEDGE && !rising)
            || type == GPIO_INT_ANYEDGE )
            gpioS->gpio_status[n] |= bit;
    }
    esp32_gpio_update_irq( gpioS );
}

static void readInput( Esp32GpioState *gpioS, int n )
{
    esp32_gpio_set_input( gpioS, n, (uint32_t)readReg( GPIO_OFFSET + (n ? 0x40 : 0x3C) ) );
}

void esp32_gpio_vnext_bind( Esp32GpioState *s )
{
    vnext_gpio_instance = s;
}

/* The level a peripheral input signal sees through the GPIO matrix (GPIO_FUNCy_IN_SEL_CFG: IN_SEL [5:0],
 * 0x30 constant 1 and 0x38 constant 0, IN_INV_SEL bit 6, SIG_IN_SEL bit 7 -- through the matrix). */
bool esp32_gpio_in_signal_level( unsigned signal )
{
    Esp32GpioState *s = vnext_gpio_instance;
    if( !s || signal >= 256 ) return false;
    const uint32_t cfg = s->gpio_in_sel[signal];
    const unsigned sel = cfg & 0x3Fu;
    bool level = false;
    if( !(cfg & (1u << 7)) ) level = false;       /* the IO_MUX path: no pad has this function */
    else if( sel == 0x30 ) level = true;
    else if( sel == 0x38 || sel >= 40 ) level = false;
    else level = gpio_pin_level( s, (int)sel );
    return level != ((cfg >> 6) & 1u);
}

/* Light-sleep GPIO wakeup (esp_sleep_enable_gpio_wakeup + gpio_wakeup_enable): a pin with
 * GPIO_PINn_REG.WAKEUP_ENABLE (bit 10) whose pad is at its INT_TYPE level (low or high). */
#define GPIO_PIN_WAKEUP_ENABLE (1u << 10)
bool esp32_gpio_wakeup_pending( void )
{
    if( !vnext_gpio_instance ) return false;
    for( int pin = 0; pin < 40; ++pin ){
        const uint32_t conf = vnext_gpio_instance->gpio_pin[pin];
        if( !(conf & GPIO_PIN_WAKEUP_ENABLE) ) continue;
        const int type = GPIO_PIN_INT_TYPE( conf );
        const bool level = gpio_pin_level( vnext_gpio_instance, pin );
        if( (type == GPIO_INT_LOW_LEVEL && !level) || (type == GPIO_INT_HIGH_LEVEL && level) ) return true;
    }
    return false;
}

bool esp32_gpio_vnext_irq_armed( void )
{
    if( !vnext_gpio_instance ) return false;
    for( int pin = 0; pin < 40; ++pin ){
        const uint32_t conf = vnext_gpio_instance->gpio_pin[pin];
        if( GPIO_PIN_INT_TYPE( conf ) && (conf & 0x3E000u) ) return true;
    }
    return false;
}

/* Called from vnext_b.c's C2A consumer (main loop, BQL held) for each GPIO_IN / GPIO_IN1 word the
 * Core publishes when a pad changes level. */
void esp32_gpio_vnext_input( uint64_t address, uint64_t value )
{
    if( !vnext_gpio_instance ) return;
    if( address == GPIO_OFFSET + 0x3C )      esp32_gpio_set_input( vnext_gpio_instance, 0, (uint32_t)value );
    else if( address == GPIO_OFFSET + 0x40 ) esp32_gpio_set_input( vnext_gpio_instance, 1, (uint32_t)value );
    /* A sleeping chip may wake on this pad (ext0/ext1, RTC_CNTL). */
    esp32_rtc_cntl_pads_changed();
}

static uint64_t esp32_gpio_read( void *opaque, hwaddr addr, unsigned int size )
{
    //printf("Qemu: esp32_gpio_read\n"); fflush( stdout );

    Esp32GpioState *gpioS = ESP32_GPIO(opaque);
    uint64_t r = 0;

    if( addr < 0x88 ){
        switch( addr ){
        case 0x04: r = gpioS->gpio_out;         break; //GPIO_OUT_REG
        case 0x10: r = gpioS->gpio_out1;        break; //GPIO_OUT1_REG
        case 0x20: r = gpioS->gpio_enable;      break; //GPIO_ENABLE_REG
        case 0x2C: r = gpioS->gpio_enable1;     break; //GPIO_ENABLE1_REG
        case 0x38: r = gpioS->strap_mode;       break; //A_GPIO_STRAP:
        case 0x3C:                                     //GPIO_IN_REG
            vnext_b_lockstep_input_barrier();
            readInput( gpioS, 0 );   // Read pins
            r = gpioS->gpio_in[0];
            break;
        case 0x40:                                     //GPIO_IN1_REG
            vnext_b_lockstep_input_barrier();
            readInput( gpioS, 1 );   // Read pins
            r = gpioS->gpio_in[1];
            break;
        case 0x44: r = gpioS->gpio_status[0];   break; //GPIO_STATUS_REG
        case 0x50: r = gpioS->gpio_status[1];   break; //gpio_status[1]_REG
        case 0x60: r = gpioS->gpio_acpu_int[0];     break; //GPIO_ACPU_INT_REG
        case 0x64: r = gpioS->gpio_acpu_nmi_int[0]; break; //GPIO_ACPU_NMI_INT_REG
        case 0x68: r = gpioS->gpio_pcpu_int[0];     break; //GPIO_PCPU_INT_REG
        case 0x6C: r = gpioS->gpio_pcpu_nmi_int[0]; break; //GPIO_PCPU_NMI_INT_REG
        case 0x74: r = gpioS->gpio_acpu_int[1];     break; //GPIO_ACPU_INT1_REG
        case 0x78: r = gpioS->gpio_acpu_nmi_int[1]; break; //GPIO_ACPU_NMI_INT1_REG
        case 0x7C: r = gpioS->gpio_pcpu_int[1];     break; //GPIO_PCPU_INT1_REG
        case 0x80: r = gpioS->gpio_pcpu_nmi_int[1]; break; //GPIO_PCPU_NMI_INT1_REG
        }
    }
    else if( addr < 0x130 ) r = gpioS->gpio_pin[(addr-0x88)/4];     //GPIO_PINXX_REG
    else if( addr < 0x530 ) r = gpioS->gpio_in_sel[(addr-0x130)/4]; //GPIO_FUNCY_IN_SEL_CFG_REG
    else if( addr < 0x5d0 ) r = gpioS->gpio_out_sel[(addr-0x530)/4];//GPIO_FUNCX_OUT_SEL_CFG_REG

    return r;
}

/* GPIO_STATUSx_REG / _W1TS / _W1TC writes. A level-triggered pin whose level is still active
 * re-asserts right away in esp32_gpio_update_irq(), exactly like the real STATUS bit. */
static void writeStatus( Esp32GpioState *gpioS, int n, uint32_t value, int op )
{
    const uint32_t mask = n ? 0xFFu : 0xFFFFFFFFu;
    if( op == 0 )      gpioS->gpio_status[n]  =  value & mask;
    else if( op > 0 )  gpioS->gpio_status[n] |=  value & mask;
    else               gpioS->gpio_status[n] &= ~value;
    esp32_gpio_update_irq( gpioS );
}

static void esp32_gpio_write( void *opaque, hwaddr addr, uint64_t value, unsigned int size )
{
    Esp32GpioState *gpioS = ESP32_GPIO( opaque );

    if( addr < 0x10 )
    {
        uint32_t oldOut    = gpioS->gpio_out;
        switch( addr ){
        case 0x04: gpioS->gpio_out  =  value; break; // GPIO_OUT_REG
        case 0x08: gpioS->gpio_out |=  value; break; // GPIO_OUT_W1TS_REG
        case 0x0C: gpioS->gpio_out &= ~value; break; // GPIO_OUT_W1TC_REG
        }
        if( gpioS->gpio_out != oldOut) {
            if (esp32_gpio_trace_enabled()) {
                printf("[LasecSimul][GPIO] OUT addr=0x%08x old=0x%08x new=0x%08x\n",
                       GPIO_OFFSET + 0x04, oldOut, gpioS->gpio_out);
                fflush(stdout);
            }
            writeReg( GPIO_OFFSET+0x04, gpioS->gpio_out );
        }
    }
    else if( addr < 0x20 )                                 // GPIO32..39 output data
    {
        uint32_t oldOut1 = gpioS->gpio_out1;
        switch( addr ){
        case 0x10: gpioS->gpio_out1  =  value & 0xFFu; break; // GPIO_OUT1_REG
        case 0x14: gpioS->gpio_out1 |=  value & 0xFFu; break; // GPIO_OUT1_W1TS_REG
        case 0x18: gpioS->gpio_out1 &= ~value;         break; // GPIO_OUT1_W1TC_REG
        }
        if( gpioS->gpio_out1 != oldOut1 ) writeReg( GPIO_OFFSET+0x10, gpioS->gpio_out1 );
    }
    else if( addr < 0x2C )
    {
        uint32_t oldEnable = gpioS->gpio_enable;
        switch( addr ){
        case 0x20: gpioS->gpio_enable  =  value; break; // GPIO_ENABLE_REG
        case 0x24: gpioS->gpio_enable |=  value; break; // GPIO_ENABLE_W1TS_REG
        case 0x28: gpioS->gpio_enable &= ~value; break; // GPIO_ENABLE_W1TC_REG
        }
        if( gpioS->gpio_enable != oldEnable ) {
            if (esp32_gpio_trace_enabled()) {
                printf("[LasecSimul][GPIO] ENABLE addr=0x%08x old=0x%08x new=0x%08x\n",
                       GPIO_OFFSET + 0x20, oldEnable, gpioS->gpio_enable);
                fflush(stdout);
            }
            writeReg( GPIO_OFFSET+0x20, gpioS->gpio_enable );
        }
    }
    else if( addr < 0x38 )                                 // GPIO32..39 output enable
    {
        uint32_t oldEnable1 = gpioS->gpio_enable1;
        switch( addr ){
        case 0x2C: gpioS->gpio_enable1  =  value & 0xFFu; break; // GPIO_ENABLE1_REG
        case 0x30: gpioS->gpio_enable1 |=  value & 0xFFu; break; // GPIO_ENABLE1_W1TS_REG
        case 0x34: gpioS->gpio_enable1 &= ~value;         break; // GPIO_ENABLE1_W1TC_REG
        }
        if( gpioS->gpio_enable1 != oldEnable1 ) writeReg( GPIO_OFFSET+0x2C, gpioS->gpio_enable1 );
    }
    else if( addr < 0x88 )
    {
        switch( addr ){
        case 0x38: gpioS->strap_mode = value;         break; // A_GPIO_STRAP
        case 0x44: writeStatus( gpioS, 0, value,  0 ); break; // GPIO_STATUS_REG
        case 0x48: writeStatus( gpioS, 0, value,  1 ); break; // GPIO_STATUS_W1TS_REG
        case 0x4C: writeStatus( gpioS, 0, value, -1 ); break; // GPIO_STATUS_W1TC_REG
        case 0x50: writeStatus( gpioS, 1, value,  0 ); break; // GPIO_STATUS1_REG
        case 0x54: writeStatus( gpioS, 1, value,  1 ); break; // GPIO_STATUS1_W1TS_REG
        case 0x58: writeStatus( gpioS, 1, value, -1 ); break; // GPIO_STATUS1_W1TC_REG
        }
    }
    else if( addr < 0x130 )                                //GPIO_PINXX_REG
    {
        int func = (addr-0x88)/4;
        uint32_t oldFunc = gpioS->gpio_pin[func];
        if( oldFunc != value ){
            gpioS->gpio_pin[func] = value;
            writeReg( GPIO_OFFSET+addr, value );
            // INT_TYPE / INT_ENA may have changed: an already-active level fires right away.
            esp32_gpio_update_irq( gpioS );
        }
    }
    else if( addr < 0x530 )                                //GPIO_FUNCY_IN_SEL_CFG_REG
    {
        int func = (addr-0x130)/4;
        uint32_t oldFunc = gpioS->gpio_in_sel[func];
        if( oldFunc != value ){
            gpioS->gpio_in_sel[func] = value;
            writeReg( GPIO_OFFSET+addr, value );
        }
    }
    else if( addr < 0x5d0 )                                //GPIO_FUNCX_OUT_SEL_CFG_REG
    {
        int func = (addr-0x530)/4;
        uint32_t oldFunc = gpioS->gpio_out_sel[func];
        if( oldFunc != value ){
            gpioS->gpio_out_sel[func] = value;
            writeReg( GPIO_OFFSET+addr, value );
        }
    }
}

static const MemoryRegionOps uart_ops = {
    .read  = esp32_gpio_read,
    .write = esp32_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_gpio_reset( DeviceState *dev )
{
    /// TODO
}

static void esp32_gpio_realize( DeviceState *dev, Error **errp )
{}

static void esp32_gpio_init( Object *obj )
{
    Esp32GpioState *gpioS = ESP32_GPIO(obj);
    SysBusDevice   *sbd   = SYS_BUS_DEVICE(obj);

    /* Set the default value for the strap_mode property */
    object_property_set_int( obj, "strap_mode", ESP32_STRAP_MODE_FLASH_BOOT, &error_fatal );

    memory_region_init_io( &gpioS->iomem, obj, &uart_ops, gpioS, TYPE_ESP32_GPIO, 0x1000 );
    /* E118-AUDIT-2 (EVIDENCE.md, 2026-09-05): see the matching comment in hw/i2c/esp32_i2c.c --
     * writeReg() can call vnext_b_gpio_write(), which on VNEXT_WOULD_BLOCK uses
     * cpu_loop_exit_restore() to abandon/replay this device's own dispatch. That siglongjmp skips
     * softmmu/memory.c's normal-return clear of mem_reentrancy_guard.engaged_in_io, permanently
     * wedging every later access to this device with "Blocked re-entrant IO" otherwise. Safe to
     * disable: this retry path never drops the BQL, so the cross-vCPU race this guard exists for
     * cannot occur here. */
    gpioS->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio( sbd, &gpioS->iomem );
    sysbus_init_irq( sbd, &gpioS->irq );

    qdev_init_gpio_out_named( DEVICE(gpioS), &gpioS->irq     , SYSBUS_DEVICE_GPIO_IRQ, 1 );

    gpioS->gpio_in[0] = 0x1;
    gpioS->gpio_in[1] = 0x8;
}

static Property esp32_gpio_properties[] = {
    /* The strap_mode needs to be explicitly set in the instance init, thus, set the default value to 0. */
    DEFINE_PROP_UINT32("strap_mode", Esp32GpioState, strap_mode, 0),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_gpio_class_init( ObjectClass *klass, void *data )
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->reset   = esp32_gpio_reset;
    dc->realize = esp32_gpio_realize;
    device_class_set_props( dc, esp32_gpio_properties );
}

static const TypeInfo esp32_gpio_info = {
    .name          = TYPE_ESP32_GPIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32GpioState),
    .instance_init = esp32_gpio_init,
    .class_init    = esp32_gpio_class_init,
    .class_size    = sizeof(Esp32GpioClass),
};

static void esp32_gpio_register_types(void)
{
    type_register_static( &esp32_gpio_info );
}

type_init( esp32_gpio_register_types )
