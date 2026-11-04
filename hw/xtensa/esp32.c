/*
 * ESP32 SoC and machine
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
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/boards.h"
#include "hw/loader.h"
#include "hw/sysbus.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/esp32_i2c.h"
#include "hw/xtensa/xtensa_memory.h"
#include "hw/misc/unimp.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/xtensa/esp32.h"
#include "hw/misc/esp32_ana.h"
#include "hw/xtensa/esp32_clk.h"
#include "hw/misc/ssi_psram.h"
#include "hw/misc/esp32_wifi.h"
#include "hw/misc/esp32_wifi_link.h"
#include "hw/sd/dwc_sdmmc.h"
#include "core-esp32/core-isa.h"
#include "qemu/datadir.h"
#include "sysemu/sysemu.h"
#include "sysemu/reset.h"
#include "sysemu/cpus.h"
#include "sysemu/qtest.h"
#include "sysemu/runstate.h"
#include "sysemu/blockdev.h"
#include "sysemu/block-backend.h"
#include "exec/exec-all.h"
#include "net/net.h"
#include "elf.h"

#include "../softmmu/simuliface.h"

#define TYPE_ESP32_SOC "xtensa.esp32"
#define ESP32_SOC(obj) OBJECT_CHECK(Esp32SocState, (obj), TYPE_ESP32_SOC)

#define TYPE_ESP32_CPU XTENSA_CPU_TYPE_NAME("esp32")


static Esp32SocState *esp32_soc;
static uint64_t esp32_reset_count;

enum {
    ESP32_MEMREGION_IROM,
    ESP32_MEMREGION_DROM,
    ESP32_MEMREGION_DRAM,
    ESP32_MEMREGION_IRAM,
    ESP32_MEMREGION_ICACHE0,
    ESP32_MEMREGION_ICACHE1,
    ESP32_MEMREGION_RTCSLOW,
    ESP32_MEMREGION_RTCFAST_D,
    ESP32_MEMREGION_RTCFAST_I,
    ESP32_MEMREGION_FRAMEBUF,
};

static const struct MemmapEntry {
    hwaddr base;
    hwaddr size;
} esp32_memmap[] = {
    [ESP32_MEMREGION_DROM]      = { 0x3ff90000, 0x10000 },
    [ESP32_MEMREGION_IROM]      = { 0x40000000, 0x70000 },
    [ESP32_MEMREGION_DRAM]      = { 0x3ffae000, 0x52000 },
    [ESP32_MEMREGION_IRAM]      = { 0x40080000, 0x40000 },
    [ESP32_MEMREGION_ICACHE0]   = { 0x40070000, 0x8000 },
    [ESP32_MEMREGION_ICACHE1]   = { 0x40078000, 0x8000 },
    [ESP32_MEMREGION_RTCSLOW]   = { 0x50000000, 0x2000 },
    [ESP32_MEMREGION_RTCFAST_I] = { 0x400C0000, 0x2000 },
    [ESP32_MEMREGION_RTCFAST_D] = { 0x3ff80000, 0x2000 },
    [ESP32_MEMREGION_FRAMEBUF]  = { 0x20000000, ESP_RGB_MAX_VRAM_SIZE } /* Virtual Framebuffer, used for the graphical interface */
};


#define ESP32_SOC_RESET_PROCPU    0x1
#define ESP32_SOC_RESET_APPCPU    0x2
#define ESP32_SOC_RESET_PERIPH    0x4
#define ESP32_SOC_RESET_DIG       (ESP32_SOC_RESET_PROCPU | ESP32_SOC_RESET_APPCPU | ESP32_SOC_RESET_PERIPH)
#define ESP32_SOC_RESET_RTC       0x8
#define ESP32_SOC_RESET_ALL       (ESP32_SOC_RESET_RTC | ESP32_SOC_RESET_DIG)


void setInterrupt(void)
{
    if (!m_arena || !esp32_soc) {
        return;
    }

    /*
     * irqNumber is the publication field: the Core writes irqLevel first and
     * irqNumber last.  Consuming it with an atomic exchange prevents the same
     * request from being injected twice when the run loop observes the arena
     * again before the Core publishes another interrupt.
     */
    uint64_t irq_number = qatomic_xchg(&m_arena->irqNumber, 0);
    uint64_t irq_level = qatomic_read(&m_arena->irqLevel);

    if (irq_number == 0 || irq_number >= ESP32_INT_MATRIX_INPUTS) {
        return;
    }

    qemu_set_irq(qdev_get_gpio_in(DEVICE(&esp32_soc->intmatrix), irq_number),
                 irq_level != 0);
}

static void remove_cpu_watchpoints(XtensaCPU* xcs)
{
    for( int i=0; i<MAX_NDBREAK; ++i){
        if( xcs->env.cpu_watchpoint[i]){
            cpu_watchpoint_remove_by_ref(CPU(xcs), xcs->env.cpu_watchpoint[i]);
            xcs->env.cpu_watchpoint[i] = NULL;
        }
    }
}


static void esp32_cpu_stall(void *opaque, int n, int level);

static void esp32_log_reset(Esp32SocState *s, uint32_t reset_mask, const char *source)
{
    ++esp32_reset_count;
    const bool expected_app_cpu_boot_reset =
        esp32_reset_count == 2 && reset_mask == ESP32_SOC_RESET_APPCPU &&
        s->rtc_cntl.reset_cause[1] == ESP32_SW_CPU_RESET;
    fprintf(stderr,
            "[LasecSimul][ESP32 reset] count=%" PRIu64
            " mask=0x%02x cause0=%u cause1=%u pc0=0x%08x pc1=0x%08x"
            " wdt0_enabled=%u wdt1_enabled=%u network=%s expected=%s source=%s boot_epoch=%" PRIu64 " pid=%" PRId64 "\n",
            esp32_reset_count, reset_mask, s->rtc_cntl.reset_cause[0],
            s->rtc_cntl.reset_cause[1], (uint32_t)s->cpu[0].env.pc,
            (uint32_t)s->cpu[1].env.pc, s->timg[0].wdt.en, s->timg[1].wdt.en,
            (s->eth || s->wifi_dev) ? "enabled" : "disabled",
            expected_app_cpu_boot_reset ? "app-cpu-startup" : "no",
            source ? source : "OTHER",
            s->rtc_cntl.cpu0_boot_epoch,
            (int64_t)getpid());
    fflush(stderr);
}

static void esp32_app_cpu_reset_async(CPUState *cs, run_on_cpu_data data)
{
    Esp32SocState *s = data.host_ptr;
    g_assert(cs == CPU(&s->cpu[1]));
    esp32_log_reset(s, ESP32_SOC_RESET_APPCPU,
                    s->requested_reset_source ? s->requested_reset_source : "APP_CPU_CONTROL");
    xtensa_select_static_vectors(&s->cpu[1].env,
                                 s->rtc_cntl.stat_vector_sel[1]);
    remove_cpu_watchpoints(&s->cpu[1]);
    cpu_reset(cs);
    esp32_dport_clear_appcpu_cache_wait_on_reset(&s->dport);
    s->dport.appcpu_reset_pending = false;
    /* E130 (EVIDENCE.md, 2026-09-05): this per-CPU reset path (SW_CPU_RESET_REGISTER,
     * MWDT_CPU_STAGE) deliberately does NOT go through qemu_system_reset_request(), so it never
     * gets resume_all_vcpus()'s unconditional cpu_resume() for free the way esp32_dig_reset()/
     * esp32_timg_sys_reset()'s full-system-reset path does. cpu_reset()/cpu_common_reset_hold()
     * (hw/core/cpu-common.c) resets registers/PC/halted but never touches cpu->stop/cpu->stopped
     * -- those are QEMU's own runtime-pause bits, orthogonal to CPU/device reset state. Without
     * this call, a CPU1 that happened to be parked via cpu_stop_current() when this reset landed
     * (VNEXT_B backpressure, or the E129 cache-wait interlock in esp32_dport.c's
     * esp32_cache_ill_read()) would have its registers reset to the boot vector but remain
     * permanently asleep in qemu_wait_io_event()'s cond_wait -- a zombie CPU, reset but never
     * actually resuming. Whatever it was waiting for is moot now (the CPU is restarting from
     * scratch), so waking it unconditionally here exactly mirrors resume_all_vcpus()'s own
     * per-cpu unconditional cpu_resume() call, and is safe for the same reason: cpu_resume() on an
     * already-running CPU is a no-op, and RUNSTALL (esp32_cpu_stall() below, the actual mechanism
     * that holds APP CPU from making progress during controlled startup) is completely orthogonal
     * to cpu->stop/stopped -- unstalling here does not bypass it. */
    cpu_resume(cs);
    esp32_cpu_stall(s, 1, 0);
}

static void esp32_dig_reset(void *opaque, int n, int level)
{
    if( !level ) return;
    Esp32SocState *s = ESP32_SOC(opaque);
    esp32_dport_clear_ill_trap_state(&s->dport);
    s->requested_reset = ESP32_SOC_RESET_DIG;
    s->requested_reset_source = "RTC_RESET";
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void esp32_cpu_reset(void* opaque, int n, int level)
{
    if( !level ) return;
    Esp32SocState *s = ESP32_SOC(opaque);
    s->rtc_cntl.reset_cause[n] = ESP32_SW_CPU_RESET;
    s->requested_reset_source = "SW_CPU_RESET_REGISTER";
    if (n == 1) {
        /*
         * A per-CPU reset is not a machine reset.  Routing APP CPU startup
         * through qemu_system_reset_request() happened to work with RR TCG,
         * but under MTTCG the requesting PRO CPU could race the delayed global
         * reset handler.  Reset the target in its own vCPU context, as other
         * MTTCG-capable QEMU SMP machines do.
         */
        async_run_on_cpu(CPU(&s->cpu[1]), esp32_app_cpu_reset_async,
                         RUN_ON_CPU_HOST_PTR(s));
        return;
    }

    s->requested_reset = (n == 0) ? ESP32_SOC_RESET_PROCPU : ESP32_SOC_RESET_APPCPU;
    /* Use different cause for APP CPU so that its reset doesn't cause QEMU to exit,
     * when -no-reboot option is given.
     */
    ShutdownCause cause = (n == 0) ? SHUTDOWN_CAUSE_GUEST_RESET : SHUTDOWN_CAUSE_SUBSYSTEM_RESET;
    qemu_system_reset_request(cause);
}

static void esp32_timg_cpu_reset(void* opaque, int n, int level)
{
    if( !level ) return;
    Esp32SocState *s = ESP32_SOC(opaque);
    s->rtc_cntl.reset_cause[n] = ESP32_TGWDT_CPU_RESET;
    s->requested_reset_source = "MWDT_CPU_STAGE";
    if (n == 1) {
        async_run_on_cpu(CPU(&s->cpu[1]), esp32_app_cpu_reset_async,
                         RUN_ON_CPU_HOST_PTR(s));
        return;
    }

    s->requested_reset = (n == 0) ? ESP32_SOC_RESET_PROCPU : ESP32_SOC_RESET_APPCPU;
    /* Use different cause for APP CPU so that its reset doesn't cause QEMU to exit,
     * when -no-reboot option is given.
     */
    ShutdownCause cause = (n == 0) ? SHUTDOWN_CAUSE_GUEST_RESET : SHUTDOWN_CAUSE_SUBSYSTEM_RESET;
    qemu_system_reset_request(cause);
}

static void esp32_timg_sys_reset(void* opaque, int n, int level)
{
    if( !level ) return;
    Esp32SocState *s = ESP32_SOC(opaque);
    esp32_dport_clear_ill_trap_state(&s->dport);
    s->requested_reset = ESP32_SOC_RESET_DIG;
    s->requested_reset_source = "MWDT_SYS_STAGE";
    for( int i=0; i<ESP32_CPU_COUNT; ++i) {
        s->rtc_cntl.reset_cause[i] = ESP32_TG0WDT_SYS_RESET + n;
    }
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

/* LASECSIMUL_PC_SAMPLE=1: both CPUs' PC every 2 ms of virtual time for 400 ms after each reset (stderr); a
 * number above 1 is the count of samples. */
static QEMUTimer *esp32_pc_sample_timer;
static int esp32_pc_sample_left;
static void esp32_pc_sample_cb(void *opaque)
{
    Esp32SocState *s = opaque;
    fprintf(stderr, "[PC] t=%" PRId64 " pc0=0x%08x pc1=0x%08x\n", qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
            (uint32_t)s->cpu[0].env.pc, (uint32_t)s->cpu[1].env.pc);
    if (--esp32_pc_sample_left > 0)
        timer_mod_ns(esp32_pc_sample_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 2000000);
}
static void esp32_pc_sample_start(Esp32SocState *s)
{
    const char *v = getenv("LASECSIMUL_PC_SAMPLE");
    if (!v || !*v || v[0] == '0') return;
    if (!esp32_pc_sample_timer) esp32_pc_sample_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, esp32_pc_sample_cb, s);
    esp32_pc_sample_left = atoi(v) > 1 ? atoi(v) : 200;
    timer_mod_ns(esp32_pc_sample_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 2000000);
}

static void esp32_soc_reset(DeviceState *dev)
{
    Esp32SocState *s = ESP32_SOC(dev);
    esp32_pc_sample_start(s);

    //printf("\nesp32_soc_reset %i \n\n", s->requested_reset );

    uint32_t strap_mode = s->gpio.strap_mode;

    bool flash_boot_mode = ((strap_mode & 0x10) || (strap_mode & 0x1f) == 0x0c);
    qemu_set_irq( qdev_get_gpio_in_named( DEVICE(&s->flash_enc), ESP32_FLASH_ENCRYPTION_DL_MODE_GPIO, 0), !flash_boot_mode);

    if( s->requested_reset == 0 ) s->requested_reset = ESP32_SOC_RESET_ALL;

    if (s->requested_reset & ESP32_SOC_RESET_PROCPU) {
        ++s->rtc_cntl.cpu0_boot_epoch;
    }

    esp32_log_reset(s, s->requested_reset,
                    s->requested_reset_source ? s->requested_reset_source : "OTHER");

    /* The RTC reset also puts the SoC clock back on XTAL and propagates it (esp32_clk_update): until
     * then APB_CLK read 0 and the boot ROM's SPI_CLOCK_REG write divided by it. */
    if( s->requested_reset & ESP32_SOC_RESET_RTC ) {
        device_cold_reset( DEVICE(&s->rtc_cntl) );
        device_cold_reset( DEVICE(&s->sens) ); /* SENS (SAR ADC, touch) is in the RTC domain */
    }

    if( s->requested_reset & ESP32_SOC_RESET_PERIPH )
    {
        s->dig_clock_gated = false; /* the timer resets below drop their own gates */
        device_cold_reset( DEVICE(&s->dport) );
        device_cold_reset( DEVICE(&s->intmatrix) );
        device_cold_reset( DEVICE(&s->aes) );
        device_cold_reset( DEVICE(&s->sha) );
        device_cold_reset( DEVICE(&s->rsa) );
        device_cold_reset( DEVICE(&s->gpio) );

        for (int i = 0; i < ESP32_UART_COUNT; ++i ) device_cold_reset( DEVICE(&s->uart[i]) );
        for (int i = 0; i < ESP32_FRC_COUNT;  ++i ) device_cold_reset( DEVICE(&s->frc_timer[i]) );
        for (int i = 0; i < ESP32_TIMG_COUNT; ++i ) device_cold_reset( DEVICE(&s->timg[i]) );

        s->timg[0].flash_boot_mode = flash_boot_mode;

        for (int i = 0; i < ESP32_SPI_COUNT; ++i ) device_cold_reset( DEVICE(&s->spi[i]));
        for (int i = 0; i < ESP32_I2C_COUNT; i++ ) device_cold_reset( DEVICE(&s->i2c[i]));

        device_cold_reset(DEVICE(&s->efuse));

        if ( s->eth     ) device_cold_reset( s->eth);
        if ( s->wifi_dev) device_cold_reset( s->wifi_dev);

        device_cold_reset( DEVICE(&s->rmt) );
        device_cold_reset( DEVICE(&s->rgb) );
        device_cold_reset( DEVICE(&s->ledc) );
        device_cold_reset( DEVICE(&s->pcnt) );
        device_cold_reset( DEVICE(&s->mcpwm[0]) );
        device_cold_reset( DEVICE(&s->mcpwm[1]) );
        device_cold_reset( DEVICE(&s->twai) );
        device_cold_reset( DEVICE(&s->i2s[0]) );
        device_cold_reset( DEVICE(&s->i2s[1]) );
        device_cold_reset( DEVICE(&s->apbctrl) );
        /* The digital peripherals the Core models at the pads (GPIO/IO_MUX, UART, I2C, SPI, LEDC, RMT,
         * PCNT, MCPWM, TWAI engines) are reset with these: a software or watchdog reset left a PWM, a
         * counter or a CAN transmission running in the Core while the CPU booted again. A private address
         * no adapter module owns; without vNext-B (the first boot) writeReg() does nothing. */
        writeReg( 0x3FF48FFC, 1 ); /* the Core's adapter resets its digital engines, not the RTC domain */
    }
    if (s->requested_reset & ESP32_SOC_RESET_PROCPU)
    {
        xtensa_select_static_vectors(&s->cpu[0].env, s->rtc_cntl.stat_vector_sel[0]);
        remove_cpu_watchpoints(&s->cpu[0]);
        cpu_reset(CPU(&s->cpu[0]));
        if (s->elf_boot) {
            cpu_set_pc(CPU(&s->cpu[0]), s->elf_entry);
        }
    }
    if (s->requested_reset & ESP32_SOC_RESET_APPCPU)
    {
        xtensa_select_static_vectors(&s->cpu[1].env, s->rtc_cntl.stat_vector_sel[1]);
        remove_cpu_watchpoints(&s->cpu[1]);
        cpu_reset(CPU(&s->cpu[1]));
    }
    s->requested_reset = 0;
    s->requested_reset_source = NULL;
}

/* DPORT_PERIP_RST_EN bit n (hw/misc/esp32_dport.c): the peripheral resets on both edges. Held at 1 it is
 * in reset on the chip, so the state after the release is the reset one whatever was written meanwhile.
 * The Core's engines for the pads have already been reset by the adapter module at the register. */
static void esp32_perip_reset(void *opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);
    switch (n) {
    case 0: /* TIMERS_RST: the legacy FRC timers */
        for (int i = 0; i < ESP32_FRC_COUNT; ++i) device_cold_reset(DEVICE(&s->frc_timer[i]));
        break;
    case 1: device_cold_reset(DEVICE(&s->spi[0])); device_cold_reset(DEVICE(&s->spi[1])); break;
    case 2: device_cold_reset(DEVICE(&s->uart[0])); break;
    case 4: device_cold_reset(DEVICE(&s->i2s[0])); break;
    case 21: device_cold_reset(DEVICE(&s->i2s[1])); break;
    case 5: device_cold_reset(DEVICE(&s->uart[1])); break;
    case 23: device_cold_reset(DEVICE(&s->uart[2])); break;
    case 6: device_cold_reset(DEVICE(&s->spi[2])); break;
    case 16: device_cold_reset(DEVICE(&s->spi[3])); break;
    case 7: device_cold_reset(DEVICE(&s->i2c[0])); break;
    case 18: device_cold_reset(DEVICE(&s->i2c[1])); break;
    case 9: device_cold_reset(DEVICE(&s->rmt)); break;
    case 10: device_cold_reset(DEVICE(&s->pcnt)); break;
    case 11: device_cold_reset(DEVICE(&s->ledc)); break;
    case 13: device_cold_reset(DEVICE(&s->timg[0])); break; /* keeps flash_boot_mode (the strap) */
    case 15: device_cold_reset(DEVICE(&s->timg[1])); break;
    case 17: device_cold_reset(DEVICE(&s->mcpwm[0])); break;
    case 19: device_cold_reset(DEVICE(&s->twai)); break;
    case 20: device_cold_reset(DEVICE(&s->mcpwm[1])); break;
    default: break;
    }
}

/* RTC_CNTL dig-power-down: deep sleep has the digital domain off, so the timer groups stop counting (their
 * watchdogs included) until the wake's digital reset. */
static void esp32_dig_power_down(void *opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);
    if (!level) return;
    for (int i = 0; i < ESP32_TIMG_COUNT; ++i) esp32_timg_dig_power_down(&s->timg[i]);
}

/* RTC_CNTL dig-clock-gate: light sleep stops the CPU and APB clocks, so CCOUNT (and the CCOMPARE timers),
 * the timer groups and the FRC timers hold from the sleep to the wakeup; the RTC timer, in the RTC domain,
 * keeps counting. CCOUNT is ccount_base + the time since time_base: moving time_base by the sleep leaves it
 * out. The CPUs are stalled across both edges. */
static void esp32_dig_clock_gate(void *opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);
    const bool gated = level != 0;
    if (gated == s->dig_clock_gated) return;
    const uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        XtensaCPU *cpu = &s->cpu[i];
        CPUXtensaState *env = &cpu->env;
        if (gated) {
            for (int c = 0; c < env->config->nccompare; ++c) timer_del(env->ccompare[c].timer);
            continue;
        }
        env->time_base += now - s->dig_clock_gate_ns;
        env->ccount_time = now;
        env->sregs[CCOUNT] = env->ccount_base + (uint32_t)clock_ns_to_ticks(cpu->clock, now - env->time_base);
        for (int c = 0; c < env->config->nccompare; ++c) {
            const uint64_t dcc = (uint64_t)(env->sregs[CCOMPARE + c] - env->sregs[CCOUNT] - 1) + 1;
            timer_mod(env->ccompare[c].timer, now + clock_ticks_to_ns(cpu->clock, dcc));
        }
    }
    for (int i = 0; i < ESP32_TIMG_COUNT; ++i) esp32_timg_clock_gate(&s->timg[i], gated);
    for (int i = 0; i < ESP32_FRC_COUNT; ++i) esp32_frc_timer_clock_gate(&s->frc_timer[i], gated);
    s->dig_clock_gated = gated;
    s->dig_clock_gate_ns = now;
}

static void esp32_cpu_stall(void* opaque, int n, int level)
{
    Esp32SocState *s = ESP32_SOC(opaque);

    bool stall;
    if( n == 0) {
        stall = s->rtc_cntl.cpu_stall_state[0];
    } else {
        stall =   s->rtc_cntl.cpu_stall_state[1]
              ||  s->dport.appcpu_stall_state
              || !s->dport.appcpu_clkgate_state
              ||  s->dport.appcpu_reset_state
              ||  s->dport.appcpu_reset_pending;
              /* E124/E129 (EVIDENCE.md, 2026-09-05): a fifth OR-term used to live here
               * (appcpu_cache_race_stall) -- proven (E128) to deadlock APP CPU when this blanket
               * xtensa_runstall() happened to engage while APP CPU was mid-interrupt-return inside
               * unrelated IRAM-resident code. Removed: that reason now suspends only the specific
               * access that actually lands on a disabled region (hw/misc/esp32_dport.c's
               * esp32_cache_ill_read(), via cpu_stop_current()/cpu_resume(), never xtensa_runstall())
               * and deliberately never reaches this function at all any more. */
    }
    if( stall != s->cpu[n].env.runstall)
        xtensa_runstall(&s->cpu[n].env, stall);
}

uint32_t esp32_soc_get_apb_freq(void)
{
    return esp32_soc ? esp32_soc->apb_clk_freq : 0;
}

uint32_t esp32_soc_get_cpu_freq(void)
{
    return esp32_soc ? esp32_soc->cpu_clk_freq : 0;
}

/* The cache gate (hw/misc/esp32_dport.c, esp32_cache_set_gate()): a core's cache window stays mapped,
 * and while that core's gate for it is closed its TLB fills for the window go to the region's trap at
 * gated_base -- only where the window shows through the system map (the IROM0 window starts past the
 * ROM, IRAM and RTC memory that share its 4 MB). */
static hwaddr esp32_cache_gate_paddr(CPUState *cs, hwaddr paddr)
{
    Esp32SocState *s = esp32_soc;
    if (!s || cs->cpu_index < 0 || cs->cpu_index >= ESP32_CPU_COUNT) {
        return paddr;
    }
    Esp32CacheState *cache = &s->dport.cache_state[cs->cpu_index];
    Esp32CacheRegionState *regions[] = { &cache->drom0, &cache->iram0, s->dport.has_psram ? &cache->dram1 : NULL };
    for (size_t i = 0; i < ARRAY_SIZE(regions); i++) {
        Esp32CacheRegionState *crs = regions[i];
        if (!crs || crs->gate_open || paddr < crs->base || paddr >= crs->base + ESP32_CACHE_REGION_SIZE) {
            continue;
        }
        MemoryRegionSection section = memory_region_find(&s->cpu_specific_mem[cs->cpu_index], paddr, 1);
        const bool window = section.mr == &crs->mem;
        if (section.mr) {
            memory_region_unref(section.mr);
        }
        return window ? crs->gated_base + (paddr - crs->base) : paddr;
    }
    return paddr;
}

void esp32_cache_gate_changed(int core_id)
{
    CPUState *cpu = qemu_get_cpu(core_id);
    if (cpu) {
        tlb_flush(cpu);
    }
}

/* The APB frequency the Core's adapter uses; retried while the lane is full (only outside a vCPU). */
static void esp32_apb_report_timer_cb( void *opaque )
{
    Esp32SocState *s = ESP32_SOC(opaque);
    if( s->apb_report_pending && writeReg( 0x3FF48FF8, s->apb_report_hz ) == VNEXT_PUBLISHED ) s->apb_report_pending = false;
    if( s->apb_report_pending ) timer_mod_ns( &s->apb_report_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000 );
}

static void esp32_apb_report( Esp32SocState *s, uint32_t hz )
{
    s->apb_report_hz = hz;
    s->apb_report_pending = writeReg( 0x3FF48FF8, hz ) != VNEXT_PUBLISHED;
    if( s->apb_report_pending ) timer_mod_ns( &s->apb_report_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000 );
}

static void esp32_clk_update( void* opaque, int n, int level )
{
    //printf("Qemu: esp32_clk_update\n"); fflush( stdout );
    if( !level) return;

    Esp32SocState *s = ESP32_SOC(opaque);
    uint32_t new_apb_clk_freq;
    uint32_t new_cpu_clk_freq;

    /* APB clock */
    if( s->rtc_cntl.soc_clk == ESP32_SOC_CLK_PLL)
    {
        const uint32_t cpu_clk_mul[] = {1, 2, 3};
        if (s->dport.cpuperiod_sel >= ARRAY_SIZE(cpu_clk_mul)) {
            fprintf(stderr,
                    "[LasecSimul][ESP32 clock] invalid cpuperiod_sel=%u;"
                    " retaining cpu_hz=%u apb_hz=%u\n",
                    s->dport.cpuperiod_sel, s->cpu_clk_freq,
                    s->apb_clk_freq);
            fflush(stderr);
            return;
        }
        new_apb_clk_freq = s->rtc_cntl.pll_apb_freq;
        new_cpu_clk_freq =
            cpu_clk_mul[s->dport.cpuperiod_sel] * new_apb_clk_freq;
    } else if( s->rtc_cntl.soc_clk == ESP32_SOC_CLK_APLL ) {
        /* APLL: CPUPERIOD_SEL 0 = APLL / 4, 1 = APLL / 2; APB = CPU / 2 (ESP32 TRM, CPU clock) */
        uint32_t sdm = 0, o_div = 0;
        esp32_ana_apll(&sdm, &o_div);
        const uint64_t apll = (uint64_t)s->rtc_cntl.xtal_apb_freq * sdm / 65536 / (2 * (o_div + 2));
        if (!apll || s->dport.cpuperiod_sel > 1) return;
        new_cpu_clk_freq = (uint32_t)(apll / (s->dport.cpuperiod_sel ? 2 : 4));
        new_apb_clk_freq = new_cpu_clk_freq / 2;
    } else {
        /* XTAL or RC_FAST (8 MHz, as esp32_timg models it), divided by SYSCLK_CONF.PRE_DIV_CNT + 1: the
         * 40/20/10 MHz of setCpuFrequencyMhz() below 80. The divider was ignored. */
        const uint32_t src = s->rtc_cntl.soc_clk == ESP32_SOC_CLK_8M ? 8000000u : s->rtc_cntl.xtal_apb_freq;
        new_apb_clk_freq = src / (esp32_apbctrl_pre_div() + 1);
        new_cpu_clk_freq = new_apb_clk_freq;
    }
    /* Only a real change reaches the clock consumers. The SoC starts on the reset clock (XTAL, see
     * esp32_soc_init), so the RTC reset during machine creation -- inside qemu_init, before the
     * timer and vCPU machinery may be touched -- changes nothing here; a later RTC reset after the
     * PLL was on does move CPU and APB back to XTAL. */
    if( new_apb_clk_freq == s->apb_clk_freq && new_cpu_clk_freq == s->cpu_clk_freq ) return;
    /* The Core's peripherals on APB_CLK (LEDC, the PCNT filter, MCPWM capture, TWAI, the UART and I2C bit
     * times) take the new frequency from here (adapter Soc module, 0x3FF48FF8). First: from a guest store it
     * may replay it; outside a vCPU (a reset) a full lane is retried by the timer. */
    if( new_apb_clk_freq != s->apb_clk_freq ) esp32_apb_report( s, new_apb_clk_freq );
    s->apb_clk_freq = new_apb_clk_freq;
    s->cpu_clk_freq = new_cpu_clk_freq;
    esp32_uart_apb_changed();
    esp32_i2c_apb_changed();
    for (int i = 0; i < ESP32_FRC_COUNT; ++i) {
        qdev_prop_set_int32( DEVICE(&s->frc_timer[i]), "apb_freq", s->apb_clk_freq );
    }
    qdev_prop_set_int32( DEVICE(&s->timg[0])  , "apb_freq", s->apb_clk_freq );
    qdev_prop_set_int32( DEVICE(&s->timg[1])  , "apb_freq", s->apb_clk_freq );

    xtensa_cpu_set_frequency(&s->cpu[0], s->cpu_clk_freq);
    xtensa_cpu_set_frequency(&s->cpu[1], s->cpu_clk_freq);

    updtCpuFreqHz( s->cpu_clk_freq );

    if (!m_arena) {
        return;
    }
    writeSimEvent(s->apb_clk_freq, s->cpu_clk_freq, SIM_FREQ);

    //double ps_instr = (double)cpu_clk_freq/1000000;
    //ps_instr = 1000000/ps_instr;
    //if( m_arena->ps_per_inst != ps_instr )
    //{
    //    uint64_t qemuTime = getQemu_ps()/1000; // Update last cpu time and icount before ps_per_inst
    //    m_arena->ps_per_inst = ps_instr;
    //    printf("Qemu: esp32_clk_update CPU Freq Hz: %i %i %f at %lu\n", apb_clk_freq, cpu_clk_freq, ps_instr, qemuTime ); fflush( stdout );
    //}
}

static void esp32_soc_add_periph_device(MemoryRegion *dest, void* dev, hwaddr dport_base_addr)
{
    MemoryRegion *mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0);
    memory_region_add_subregion_overlap(dest, dport_base_addr, mr, 0);

    MemoryRegion *mr_apb = g_new(MemoryRegion, 1);
    char *name = g_strdup_printf("mr-apb-0x%08x", (uint32_t) dport_base_addr);

    memory_region_init_alias(mr_apb, OBJECT(dev), name, mr, 0, memory_region_size(mr));
    memory_region_add_subregion_overlap(dest, dport_base_addr - DR_REG_DPORT_APB_BASE + APB_REG_BASE, mr_apb, 0);

    g_free( name );
}

static void esp32_soc_add_unimp_device(MemoryRegion *dest, const char* name, hwaddr dport_base_addr, size_t size, uint32_t default_value)
{
    create_unimplemented_device_default_value(name, dport_base_addr, size, default_value);
    char * name_apb = g_strdup_printf("%s-apb", name);
    create_unimplemented_device_default_value(name_apb, dport_base_addr - DR_REG_DPORT_APB_BASE + APB_REG_BASE, size, default_value);
    g_free(name_apb);
}

static void esp32_soc_realize( DeviceState *dev, Error **errp )
{
    Esp32SocState *s = ESP32_SOC(dev);
    MachineState *ms = MACHINE(qdev_get_machine());

    esp32_soc = s;

    const struct MemmapEntry *memmap = esp32_memmap;
    MemoryRegion *sys_mem = get_system_memory();

    MemoryRegion *dram      = g_new( MemoryRegion, 1 );
    MemoryRegion *iram      = g_new( MemoryRegion, 1 );
    MemoryRegion *icache0   = g_new( MemoryRegion, 1 );
    MemoryRegion *icache1   = g_new( MemoryRegion, 1 );
    MemoryRegion *rtcslow   = g_new( MemoryRegion, 1 );
    MemoryRegion *rtcfast_i = g_new( MemoryRegion, 1 );
    MemoryRegion *rtcfast_d = g_new( MemoryRegion, 1 );

    for (int i = 0; i < ms->smp.cpus; ++i)
    {
        assert(i >= 0 && i <= 9);
        MemoryRegion *drom = g_new(MemoryRegion, 1);
        MemoryRegion *irom = g_new(MemoryRegion, 1);

        char name[16];
        snprintf(name, sizeof(name), "esp32.irom.cpu%d", i);
        memory_region_init_rom(irom, NULL, name,
                               memmap[ESP32_MEMREGION_IROM].size, &error_fatal);
        memory_region_add_subregion(&s->cpu_specific_mem[i], memmap[ESP32_MEMREGION_IROM].base, irom);


        snprintf(name, sizeof(name), "esp32.drom.cpu%d", i);
        memory_region_init_alias(drom, NULL, name, irom, 0x60000, memmap[ESP32_MEMREGION_DROM].size);
        memory_region_add_subregion(&s->cpu_specific_mem[i], memmap[ESP32_MEMREGION_DROM].base, drom);
    }

    memory_region_init_ram(dram, NULL, "esp32.dram", memmap[ESP32_MEMREGION_DRAM].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_DRAM].base, dram);

    memory_region_init_ram(iram, NULL, "esp32.iram", memmap[ESP32_MEMREGION_IRAM].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_IRAM].base, iram);

    memory_region_init_ram(icache0, NULL, "esp32.icache0", memmap[ESP32_MEMREGION_ICACHE0].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_ICACHE0].base, icache0);

    memory_region_init_ram(icache1, NULL, "esp32.icache1", memmap[ESP32_MEMREGION_ICACHE1].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_ICACHE1].base, icache1);

    memory_region_init_ram(rtcslow, NULL, "esp32.rtcslow", memmap[ESP32_MEMREGION_RTCSLOW].size, &error_fatal);
    memory_region_add_subregion(sys_mem, memmap[ESP32_MEMREGION_RTCSLOW].base, rtcslow);

    /* RTC Fast memory is only accessible by the PRO CPU */

    memory_region_init_ram(rtcfast_i, NULL, "esp32.rtcfast_i", memmap[ESP32_MEMREGION_RTCSLOW].size, &error_fatal);
    memory_region_add_subregion(&s->cpu_specific_mem[0], memmap[ESP32_MEMREGION_RTCFAST_I].base, rtcfast_i);
    s->rtc_cntl.rtc_fast_ram = memory_region_get_ram_ptr(rtcfast_i); /* its memory CRC engine */

    memory_region_init_alias(rtcfast_d, NULL, "esp32.rtcfast_d", rtcfast_i, 0, memmap[ESP32_MEMREGION_RTCFAST_D].size);
    memory_region_add_subregion(&s->cpu_specific_mem[0], memmap[ESP32_MEMREGION_RTCFAST_D].base, rtcfast_d);
    /* The data view reaches the APP CPU too: ESP-IDF keeps RTC_FAST_ATTR data that esp_sleep_start() reads
     * on whichever core enters sleep (s_adc_tsen_enabled), and Arduino sleeps from setup() on core 1 -- on
     * the chip that works; here it was a LoadStorePIFAddrError. */
    MemoryRegion *rtcfast_d_app = g_new(MemoryRegion, 1);
    memory_region_init_alias(rtcfast_d_app, NULL, "esp32.rtcfast_d_app", rtcfast_i, 0, memmap[ESP32_MEMREGION_RTCFAST_D].size);
    memory_region_add_subregion(&s->cpu_specific_mem[1], memmap[ESP32_MEMREGION_RTCFAST_D].base, rtcfast_d_app);

    for (int i = 0; i < ms->smp.cpus; ++i)
        qdev_realize( DEVICE(&s->cpu[i]), NULL, &error_fatal);

    qdev_realize( DEVICE(&s->dport), &s->periph_bus, &error_fatal);
    MemoryRegion* dport_mem = sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->dport), 0);

    memory_region_add_subregion( sys_mem, DR_REG_DPORT_BASE, dport_mem);
    qdev_connect_gpio_out_named( DEVICE(&s->dport)   , ESP32_DPORT_APPCPU_RESET_GPIO, 0, qdev_get_gpio_in_named( dev, ESP32_RTC_CPU_RESET_GPIO, 1));
    qdev_connect_gpio_out_named( DEVICE(&s->dport)   , ESP32_DPORT_APPCPU_STALL_GPIO, 0, qdev_get_gpio_in_named( dev, ESP32_RTC_CPU_STALL_GPIO, 1));
    qdev_connect_gpio_out_named( DEVICE(&s->rtc_cntl), ESP32_DPORT_CLK_UPDATE_GPIO  , 0, qdev_get_gpio_in_named( dev, ESP32_RTC_CLK_UPDATE_GPIO, 0));
    for (int i = 0; i < 32; ++i)
        qdev_connect_gpio_out_named( DEVICE(&s->dport), ESP32_DPORT_PERIP_RST_GPIO, i, qemu_allocate_irq(esp32_perip_reset, s, i));
    qdev_connect_gpio_out_named( DEVICE(&s->rtc_cntl), ESP32_RTC_DIG_PD_GPIO, 0, qemu_allocate_irq(esp32_dig_power_down, s, 0));
    qdev_connect_gpio_out_named( DEVICE(&s->rtc_cntl), ESP32_RTC_DIG_CLK_GATE_GPIO, 0, qemu_allocate_irq(esp32_dig_clock_gate, s, 0));

    for (int i = 0; i < ESP32_CPU_COUNT; ++i)
    {
        char name[16];
        snprintf(name, sizeof(name), "cpu%d", i);
        object_property_set_link(OBJECT(&s->intmatrix), name, OBJECT(qemu_get_cpu(i)), &error_abort);
    }
    qdev_realize( DEVICE(&s->intmatrix), &s->periph_bus, &error_fatal);
    DeviceState* intmatrix_dev = DEVICE(&s->intmatrix);
    memory_region_add_subregion_overlap(dport_mem, ESP32_DPORT_PRO_INTMATRIX_BASE, sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->intmatrix), 0), -1);
    /* Ver .spec 32.5.16 -- liga o dport ao intmatrix irmao (ambos filhos do mesmo Esp32SocState) pra
     * DPORT_PRO/APP_INTR_STATUS_0_REG poder expor o estado bruto real das fontes de interrupcao
     * (esp32_intmatrix_get_raw_status_bits()), em vez de sempre ler zero. */
    s->dport.intmatrix_opaque = &s->intmatrix;

    /* Each cache window stays mapped; with its gate closed the core's accesses reach the trap at
     * gated_base (esp32_cache_gate_paddr()). */
    bool init_cache_err = false;
    if (s->dport.flash_blk)
    {
        for (int i = 0; i < ESP32_CPU_COUNT; ++i)
        {
            Esp32CacheRegionState *drom0 = &s->dport.cache_state[i].drom0;
            memory_region_add_subregion_overlap( &s->cpu_specific_mem[i], drom0->gated_base, &drom0->illegal_access_trap_mem, -2);
            memory_region_add_subregion_overlap( &s->cpu_specific_mem[i], drom0->base, &drom0->mem, -1);

            Esp32CacheRegionState *iram0 = &s->dport.cache_state[i].iram0;
            memory_region_add_subregion_overlap( &s->cpu_specific_mem[i], iram0->gated_base, &iram0->illegal_access_trap_mem, -2);
            memory_region_add_subregion_overlap( &s->cpu_specific_mem[i], iram0->base, &iram0->mem, -1);
        }
        init_cache_err = true;
    }
    if (s->dport.has_psram)
    {
        for (int i = 0; i < ESP32_CPU_COUNT; ++i)
        {
            Esp32CacheRegionState *dram1 = &s->dport.cache_state[i].dram1;
            memory_region_add_subregion_overlap( &s->cpu_specific_mem[i], dram1->gated_base, &dram1->illegal_access_trap_mem, -2);
            memory_region_add_subregion_overlap( &s->cpu_specific_mem[i], dram1->base, &dram1->mem, -1);
        }
        init_cache_err = true;
    }
    xtensa_tlb_fill_paddr = esp32_cache_gate_paddr;
    if (init_cache_err) {
        qdev_connect_gpio_out_named( DEVICE(&s->dport), ESP32_DPORT_CACHE_ILL_IRQ_GPIO, 0,
                                    qdev_get_gpio_in(DEVICE(&s->intmatrix), ETS_CACHE_IA_INTR_SOURCE));
    }

    int n_crosscore_irqs = ESP32_DPORT_CROSSCORE_INT_COUNT;
    object_property_set_int( OBJECT(&s->crosscore_int), "n_irqs", n_crosscore_irqs, &error_abort);
    qdev_realize( DEVICE(&s->crosscore_int), &s->periph_bus, &error_fatal);
    memory_region_add_subregion_overlap( dport_mem, ESP32_DPORT_CROSSCORE_INT_BASE, &s->crosscore_int.iomem, -1);

    for (int index = 0; index < ESP32_DPORT_CROSSCORE_INT_COUNT; ++index)
    {
        qemu_irq target = qdev_get_gpio_in(DEVICE(&s->intmatrix), ETS_FROM_CPU_INTR0_SOURCE + index);
        assert(target);
        sysbus_connect_irq( SYS_BUS_DEVICE(&s->crosscore_int), index, target);
    }

    qdev_realize( DEVICE(&s->rsa), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->rsa, DR_REG_RSA_BASE);

    qdev_realize( DEVICE(&s->sha), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->sha, DR_REG_SHA_BASE);

    qdev_realize( DEVICE(&s->aes), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->aes, DR_REG_AES_BASE);

    qdev_realize( DEVICE(&s->ledc), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->ledc, DR_REG_LEDC_BASE);

    /* PCNT was unmapped: the first access raised LoadStorePIFAddrError (Guru Meditation). */
    qdev_realize( DEVICE(&s->pcnt), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->pcnt, DR_REG_PCNT_BASE);

    /* MCPWM0/1 were unmapped too (Guru Meditation on the first access). */
    for (int i = 0; i < 2; ++i) {
        const hwaddr mcpwm_base[] = { DR_REG_PWM_BASE, DR_REG_PWM1_BASE };
        qdev_prop_set_uint32( DEVICE(&s->mcpwm[i]), "unit", i );
        qdev_realize( DEVICE(&s->mcpwm[i]), &s->periph_bus, &error_fatal);
        esp32_soc_add_periph_device( sys_mem, &s->mcpwm[i], mcpwm_base[i]);
    }

    /* TWAI (CAN) was unmapped as well. */
    qdev_realize( DEVICE(&s->twai), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->twai, DR_REG_CAN_BASE);

    /* I2S0/I2S1 were unimplemented stubs (i2s_write()/i2s_read() waited forever for the DMA). */
    for (int i = 0; i < 2; ++i) {
        const hwaddr i2s_base[] = { DR_REG_I2S_BASE, DR_REG_I2S1_BASE };
        qdev_prop_set_uint32( DEVICE(&s->i2s[i]), "unit", i );
        qdev_realize( DEVICE(&s->i2s[i]), &s->periph_bus, &error_fatal);
        esp32_soc_add_periph_device( sys_mem, &s->i2s[i], i2s_base[i]);
    }

    qdev_realize( DEVICE(&s->rtc_cntl), &s->rtc_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->rtc_cntl, DR_REG_RTCCNTL_BASE);
    /* RTC_CNTL interrupt (RTC_CNTL_INT_*: sleep, timer, touch, brownout) was not wired. */
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->rtc_cntl), 0, qdev_get_gpio_in(intmatrix_dev, ETS_RTC_CORE_INTR_SOURCE));
    qdev_connect_gpio_out_named( DEVICE(&s->apbctrl), ESP32_RTC_CLK_UPDATE_GPIO, 0, qdev_get_gpio_in_named( dev, ESP32_RTC_CLK_UPDATE_GPIO, 0));
    timer_init_ns( &s->apb_report_timer, QEMU_CLOCK_VIRTUAL, esp32_apb_report_timer_cb, s );
    /* RTC IO MUX was an unimplemented stub: the ext0 wakeup pin, RTC_GPIO_IN, the DAC and touch pads. */
    qdev_realize( DEVICE(&s->rtcio), &s->rtc_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->rtcio, DR_REG_RTCIO_BASE);

    qdev_connect_gpio_out_named( DEVICE(&s->rtc_cntl), ESP32_RTC_DIG_RESET_GPIO , 0, qdev_get_gpio_in_named( dev, ESP32_RTC_DIG_RESET_GPIO, 0));
    qdev_connect_gpio_out_named( DEVICE(&s->rtc_cntl), ESP32_RTC_CLK_UPDATE_GPIO, 0, qdev_get_gpio_in_named( dev, ESP32_RTC_CLK_UPDATE_GPIO, 0));

    for (int i = 0; i < ms->smp.cpus; ++i)
    {
        qdev_connect_gpio_out_named( DEVICE(&s->rtc_cntl), ESP32_RTC_CPU_RESET_GPIO, i, qdev_get_gpio_in_named( dev, ESP32_RTC_CPU_RESET_GPIO, i));
        qdev_connect_gpio_out_named( DEVICE(&s->rtc_cntl), ESP32_RTC_CPU_STALL_GPIO, i, qdev_get_gpio_in_named( dev, ESP32_RTC_CPU_STALL_GPIO, i));
    }

    qdev_realize( DEVICE(&s->gpio), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->gpio, DR_REG_GPIO_BASE);
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->gpio),0,qdev_get_gpio_in(intmatrix_dev, ETS_GPIO_INTR_SOURCE));
    esp32_gpio_vnext_bind( &s->gpio );
    /* LEDC: DUTY_CHNG_END of a fade (ledc_fade_start waits for it). */
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->ledc), 0, qdev_get_gpio_in(intmatrix_dev, ETS_LEDC_INTR_SOURCE));
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->pcnt), 0, qdev_get_gpio_in(intmatrix_dev, ETS_PCNT_INTR_SOURCE));
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->mcpwm[0]), 0, qdev_get_gpio_in(intmatrix_dev, ETS_PWM0_INTR_SOURCE));
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->mcpwm[1]), 0, qdev_get_gpio_in(intmatrix_dev, ETS_PWM1_INTR_SOURCE));
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->twai), 0, qdev_get_gpio_in(intmatrix_dev, ETS_CAN_INTR_SOURCE));
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->i2s[0]), 0, qdev_get_gpio_in(intmatrix_dev, ETS_I2S0_INTR_SOURCE));
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->i2s[1]), 0, qdev_get_gpio_in(intmatrix_dev, ETS_I2S1_INTR_SOURCE));

    for (int i = 0; i < ESP32_UART_COUNT; ++i)
    {
        const hwaddr uart_base[] = {DR_REG_UART_BASE, DR_REG_UART1_BASE, DR_REG_UART2_BASE};
        qdev_realize( DEVICE(&s->uart[i]), &s->periph_bus, &error_fatal);
        esp32_soc_add_periph_device( sys_mem, &s->uart[i], uart_base[i]);
        sysbus_connect_irq( SYS_BUS_DEVICE( &s->uart[i]), 0, qdev_get_gpio_in(intmatrix_dev, ETS_UART0_INTR_SOURCE + i) );
    }

    for (int i = 0; i < ESP32_FRC_COUNT; ++i)
    {
        qdev_realize( DEVICE(&s->frc_timer[i]), &s->periph_bus, &error_fatal);
        esp32_soc_add_periph_device( sys_mem, &s->frc_timer[i], DR_REG_FRC_TIMER_BASE + i * ESP32_FRC_TIMER_STRIDE);
        sysbus_connect_irq( SYS_BUS_DEVICE(&s->frc_timer[i]), 0, qdev_get_gpio_in(intmatrix_dev, ETS_TIMER1_INTR_SOURCE + i));
    }

    for (int i = 0; i < ESP32_TIMG_COUNT; ++i)
    {
        s->timg[i].id = i;

        const hwaddr timg_base[] = {DR_REG_TIMERGROUP0_BASE, DR_REG_TIMERGROUP1_BASE};
        qdev_realize( DEVICE(&s->timg[i]), &s->periph_bus, &error_fatal);

        esp32_soc_add_periph_device( sys_mem, &s->timg[i], timg_base[i] );

        int timg_level_int[] = { ETS_TG0_T0_LEVEL_INTR_SOURCE, ETS_TG1_T0_LEVEL_INTR_SOURCE };
        int timg_edge_int[]  = { ETS_TG0_T0_EDGE_INTR_SOURCE , ETS_TG1_T0_EDGE_INTR_SOURCE };

        for (Esp32TimgInterruptType it = TIMG_T0_INT; it < TIMG_INT_MAX; ++it) {
            sysbus_connect_irq( SYS_BUS_DEVICE(&s->timg[i]), it, qdev_get_gpio_in(intmatrix_dev, timg_level_int[i] + it));
            sysbus_connect_irq( SYS_BUS_DEVICE(&s->timg[i]), TIMG_INT_MAX + it, qdev_get_gpio_in(intmatrix_dev, timg_edge_int[i] + it));
        }

        qdev_connect_gpio_out_named( DEVICE(&s->timg[i]), ESP32_TIMG_WDT_CPU_RESET_GPIO, 0, qdev_get_gpio_in_named(dev, ESP32_TIMG_WDT_CPU_RESET_GPIO, i));
        qdev_connect_gpio_out_named( DEVICE(&s->timg[i]), ESP32_TIMG_WDT_SYS_RESET_GPIO, 0, qdev_get_gpio_in_named(dev, ESP32_TIMG_WDT_SYS_RESET_GPIO, i));
    }
    s->timg[0].wdt_en_at_reset = true;
    const hwaddr spi_base[] = { DR_REG_SPI0_BASE, DR_REG_SPI1_BASE, DR_REG_SPI2_BASE, DR_REG_SPI3_BASE };

    // speed up vspi and hspi by allowng the controller to send 32 bits at a time.
    // this is only suppoerted by the st7789v
    //object_property_set_bool( OBJECT(&s->spi[2]),"xfer_32_bits",true, &error_abort);
    //object_property_set_bool( OBJECT(&s->spi[3]),"xfer_32_bits",true, &error_abort);
    //object_property_set_bool( OBJECT(&s->spi[2]),"use_cs", true, &error_abort);
    //object_property_set_bool( OBJECT(&s->spi[3]),"use_cs", true, &error_abort);

    for (int i = 0; i < ESP32_SPI_COUNT; ++i)
    {
        qdev_realize( DEVICE(&s->spi[i]), &s->periph_bus, &error_fatal);
        esp32_soc_add_periph_device( sys_mem, &s->spi[i], spi_base[i]);
        sysbus_connect_irq( SYS_BUS_DEVICE(&s->spi[i]), 0, qdev_get_gpio_in(intmatrix_dev, ETS_SPI0_INTR_SOURCE + i));
        if( i >= 1 ) /* SPI1..3 have a DMA interrupt (52-54); SPI0 has none */
            sysbus_connect_irq( SYS_BUS_DEVICE(&s->spi[i]), 1, qdev_get_gpio_in(intmatrix_dev, ETS_SPI1_DMA_INTR_SOURCE + i - 1));
        s->spi[i].number = i;
    }

    qdev_realize( DEVICE(&s->rmt), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->rmt, DR_REG_RMT_BASE);
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->rmt), 0, qdev_get_gpio_in(intmatrix_dev, ETS_RMT_INTR_SOURCE));

    const hwaddr i2c_base[] = { DR_REG_I2C_EXT_BASE, DR_REG_I2C1_EXT_BASE };
    for (int i = 0; i < ESP32_I2C_COUNT; i++)
    {
        qdev_realize( DEVICE(&s->i2c[i]), &s->periph_bus, &error_fatal);
        esp32_soc_add_periph_device( sys_mem, &s->i2c[i], i2c_base[i]);
        sysbus_connect_irq( SYS_BUS_DEVICE(&s->i2c[i]), 0, qdev_get_gpio_in(intmatrix_dev, ETS_I2C_EXT0_INTR_SOURCE + i));
        s->i2c[i].busIndex = (uint8_t)i;
        esp32_i2c_vnext_bind(&s->i2c[i]);
    }

    qdev_realize( DEVICE(&s->rng), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->rng, ESP32_RNG_BASE);

    qdev_realize( DEVICE(&s->efuse), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->efuse, DR_REG_EFUSE_BASE);
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->efuse), 0, qdev_get_gpio_in(intmatrix_dev, ETS_EFUSE_INTR_SOURCE));

    qdev_realize( DEVICE(&s->sens), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->sens, DR_REG_SENS_BASE);

    qdev_realize( DEVICE(&s->ana), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->ana, DR_REG_ANA_BASE);

    qdev_realize( DEVICE(&s->fe), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->fe, DR_REG_FE_BASE);

    qdev_realize( DEVICE(&s->phya), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->phya, DR_REG_PHYA_BASE);

    qdev_realize( DEVICE(&s->flash_enc), &s->periph_bus, &error_abort);
    esp32_soc_add_periph_device( sys_mem, &s->flash_enc, DR_REG_SPI_ENCRYPT_BASE);

    qdev_connect_gpio_out_named( DEVICE(&s->efuse), ESP32_EFUSE_UPDATE_GPIO, 0, qdev_get_gpio_in_named( DEVICE(&s->flash_enc), ESP32_FLASH_ENCRYPTION_EFUSE_UPDATE_GPIO, 0));
    qdev_connect_gpio_out_named( DEVICE(&s->dport), ESP32_DPORT_FLASH_ENC_EN_GPIO, 0, qdev_get_gpio_in_named( DEVICE(&s->flash_enc), ESP32_FLASH_ENCRYPTION_ENC_EN_GPIO, 0));
    qdev_connect_gpio_out_named( DEVICE(&s->dport), ESP32_DPORT_FLASH_DEC_EN_GPIO, 0, qdev_get_gpio_in_named( DEVICE(&s->flash_enc), ESP32_FLASH_ENCRYPTION_DEC_EN_GPIO, 0));

    qdev_realize( DEVICE(&s->sdmmc), &s->periph_bus, &error_abort);
    esp32_soc_add_periph_device( sys_mem, &s->sdmmc, DR_REG_SDMMC_BASE);
    sysbus_connect_irq( SYS_BUS_DEVICE(&s->sdmmc), 0, qdev_get_gpio_in(intmatrix_dev, ETS_SDIO_HOST_INTR_SOURCE));

    qdev_realize( DEVICE(&s->iomux), &s->periph_bus, &error_abort);
    esp32_soc_add_periph_device( sys_mem, &s->iomux, DR_REG_IO_MUX_BASE);

    /* Provide internal RAM MemoryRegion to the RGB display */
    s->rgb.intram = dram;
    qdev_realize( DEVICE(&s->rgb), &s->periph_bus, &error_abort);
    esp32_soc_add_periph_device( sys_mem, &s->rgb, DR_REG_FRAMEBUF_BASE);
    memory_region_add_subregion_overlap(sys_mem, esp32_memmap[ESP32_MEMREGION_FRAMEBUF].base, &s->rgb.vram, 0);

    esp32_soc_add_unimp_device( sys_mem, "esp32.hinf"         , DR_REG_HINF_BASE    , 0x1000, 0);
    esp32_soc_add_unimp_device( sys_mem, "esp32.slc"          , DR_REG_SLC_BASE     , 0x1000, 0);
    esp32_soc_add_unimp_device( sys_mem, "esp32.slchost"      , DR_REG_SLCHOST_BASE , 0x1000, 0);
    esp32_soc_add_unimp_device( sys_mem, "esp32.fe2"          , DR_REG_FE2_BASE     , 0x1000,-1);
    esp32_soc_add_unimp_device( sys_mem, "esp32.chipv7_phy"   , DR_REG_PHY_BASE     , 0x1000,-1);
    esp32_soc_add_unimp_device( sys_mem, "esp32.chipv7_phyb"  , DR_REG_WDEV_BASE    , 0x1000,0);
    esp32_soc_add_unimp_device( sys_mem, "esp32.unknown_wifi" , DR_REG_NRX_BASE-0x0C00, 0x1000,-1);
    esp32_soc_add_unimp_device( sys_mem, "esp32.unknown_wifi1", DR_REG_BB_BASE      , 0x1000,-1);
    esp32_soc_add_unimp_device( sys_mem, "esp32.bluetooth"    , DR_REG_BT_BASE      , 0x1000,-1);

    /* APB_CTRL (SYSCON) was an unimplemented stub with only DATE (the ECO3 marker, still there). */
    qdev_realize( DEVICE(&s->apbctrl), &s->periph_bus, &error_fatal);
    esp32_soc_add_periph_device( sys_mem, &s->apbctrl, DR_REG_APB_CTRL_BASE);

    qemu_register_reset( (QEMUResetHandler*) esp32_soc_reset, dev );
}

static void esp32_soc_init(Object *obj)
{
    Esp32SocState *s = ESP32_SOC(obj);
    MachineState *ms = MACHINE(qdev_get_machine());
    char name[16];

    MemoryRegion *system_memory = get_system_memory();

    qbus_init( &s->periph_bus, sizeof(s->periph_bus), TYPE_SYSTEM_BUS, DEVICE(s), "esp32-periph-bus");
    qbus_init( &s->rtc_bus   , sizeof(s->rtc_bus)   , TYPE_SYSTEM_BUS, DEVICE(s), "esp32-rtc-bus");

    for( int i=0; i<ms->smp.cpus; ++i) {
        snprintf( name, sizeof(name), "cpu%d", i );
        object_initialize_child( obj, name, &s->cpu[i], TYPE_ESP32_CPU );

        const uint32_t cpuid[ESP32_CPU_COUNT] = { 0xcdcd, 0xabab };
        s->cpu[i].env.sregs[PRID] = cpuid[i];

        snprintf( name, sizeof(name), "cpu%d-mem", i );
        memory_region_init( &s->cpu_specific_mem[i], NULL, name, UINT32_MAX );

        CPUState* cs = CPU(&s->cpu[i]);
        cs->num_ases = 1;
        cpu_address_space_init( cs, 0, "cpu-memory", &s->cpu_specific_mem[i] );

        MemoryRegion *cpu_view_sysmem = g_new(MemoryRegion, 1);
        snprintf(name, sizeof(name), "cpu%d-sysmem", i);
        memory_region_init_alias( cpu_view_sysmem, NULL, name, system_memory, 0, UINT32_MAX );
        memory_region_add_subregion_overlap( &s->cpu_specific_mem[i], 0, cpu_view_sysmem, 0 );
        cs->memory = &s->cpu_specific_mem[i];
    }

    for( int i=0; i<ESP32_UART_COUNT; ++i) {
        snprintf( name, sizeof(name), "uart%d", i );
        object_initialize_child( obj, name, &s->uart[i], TYPE_ESP32_UART );
    }

    object_initialize_child( obj, "gpio"         , &s->gpio         , TYPE_ESP32_GPIO );
    object_initialize_child( obj, "dport"        , &s->dport        , TYPE_ESP32_DPORT );
    object_initialize_child( obj, "intmatrix"    , &s->intmatrix    , TYPE_ESP32_INTMATRIX );
    object_initialize_child( obj, "crosscore_int", &s->crosscore_int, TYPE_ESP32_CROSSCORE_INT );
    object_initialize_child( obj, "rtc_cntl"     , &s->rtc_cntl     , TYPE_ESP32_RTC_CNTL );
    /* Reset clock: XTAL, CPU = APB = 40 MHz -- the frequency the CPU cores (clock_freq_khz) and the
     * timers (their apb_freq default) already start on. */
    s->apb_clk_freq = s->rtc_cntl.xtal_apb_freq;
    s->cpu_clk_freq = s->rtc_cntl.xtal_apb_freq;

    for( int i=0; i<ESP32_FRC_COUNT; ++i) {
        snprintf(name, sizeof(name), "frc%d", i);
        object_initialize_child(obj, name, &s->frc_timer[i], TYPE_ESP32_FRC_TIMER);
    }

    for( int i=0; i<ESP32_TIMG_COUNT; ++i) {
        snprintf(name, sizeof(name), "timg%d", i);
        object_initialize_child(obj, name, &s->timg[i], TYPE_ESP32_TIMG);
    }

    for( int i=0; i<ESP32_SPI_COUNT; ++i) {
        snprintf(name, sizeof(name), "spi%d", i);
        object_initialize_child(obj, name, &s->spi[i], TYPE_ESP32_SPI);
    }

    for( int i=0; i<ESP32_I2C_COUNT; ++i) {
        snprintf(name, sizeof(name), "i2c%d", i);
        object_initialize_child(obj, name, &s->i2c[i], TYPE_ESP32_I2C);
    }

    object_initialize_child( obj, "rng" , &s->rng , TYPE_ESP32_RNG);
    object_initialize_child( obj, "sha" , &s->sha , TYPE_ESP32_SHA);
    object_initialize_child( obj, "aes" , &s->aes , TYPE_ESP32_AES);
    object_initialize_child( obj, "ledc", &s->ledc, TYPE_ESP32_LEDC);
    object_initialize_child( obj, "pcnt", &s->pcnt, TYPE_ESP32_PCNT);
    object_initialize_child( obj, "mcpwm0", &s->mcpwm[0], TYPE_ESP32_MCPWM);
    object_initialize_child( obj, "mcpwm1", &s->mcpwm[1], TYPE_ESP32_MCPWM);
    object_initialize_child( obj, "twai", &s->twai, TYPE_ESP32_TWAI);
    object_initialize_child( obj, "apbctrl", &s->apbctrl, TYPE_ESP32_APBCTRL);
    object_initialize_child( obj, "i2s0", &s->i2s[0], TYPE_ESP32_I2S);
    object_initialize_child( obj, "i2s1", &s->i2s[1], TYPE_ESP32_I2S);
    object_initialize_child( obj, "rtcio", &s->rtcio, TYPE_ESP32_RTCIO);
    object_initialize_child( obj, "rsa" , &s->rsa , TYPE_ESP32_RSA);
    object_initialize_child( obj, "sens", &s->sens, TYPE_ESP32_SENS);
    object_initialize_child( obj, "ana" , &s->ana , TYPE_ESP32_ANA);
    object_initialize_child( obj, "rmt" , &s->rmt , TYPE_ESP32_RMT);

    for(int i=0;i<nb_nics;i++){
        if (nd_table[i].used && nd_table[i].model && strcmp(nd_table[i].model, TYPE_ESP32_WIFI) == 0)
        {
            object_initialize_child( obj, "wifi", &s->wifi, TYPE_ESP32_WIFI);
            s->wifi_dev = DEVICE(&s->wifi);
        }
    }
    object_initialize_child( obj, "fe"       , &s->fe       , TYPE_ESP32_FE);
    object_initialize_child( obj, "phya"     , &s->phya     , TYPE_ESP32_PHYA);
    object_initialize_child( obj, "efuse"    , &s->efuse    , TYPE_ESP32_EFUSE);
    object_initialize_child( obj, "flash_enc", &s->flash_enc, TYPE_ESP32_FLASH_ENCRYPTION);
    object_initialize_child( obj, "sdmmc"    , &s->sdmmc    , TYPE_DWC_SDMMC);
    object_initialize_child( obj, "iomux"    , &s->iomux    , TYPE_ESP32_IOMUX);
    object_initialize_child( obj, "rgb"      , &s->rgb      , TYPE_ESP_RGB);

    qdev_init_gpio_in_named( DEVICE(s), esp32_dig_reset     , ESP32_RTC_DIG_RESET_GPIO, 1);
    qdev_init_gpio_in_named( DEVICE(s), esp32_cpu_reset     , ESP32_RTC_CPU_RESET_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_in_named( DEVICE(s), esp32_cpu_stall     , ESP32_RTC_CPU_STALL_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_in_named( DEVICE(s), esp32_clk_update    , ESP32_RTC_CLK_UPDATE_GPIO, 1);
    qdev_init_gpio_in_named( DEVICE(s), esp32_timg_cpu_reset, ESP32_TIMG_WDT_CPU_RESET_GPIO, 2);
    qdev_init_gpio_in_named( DEVICE(s), esp32_timg_sys_reset, ESP32_TIMG_WDT_SYS_RESET_GPIO, 2);
}

static Property esp32_soc_properties[] = {
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_soc_class_init( ObjectClass *klass, void *data )
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = esp32_soc_realize;
    device_class_set_props(dc, esp32_soc_properties);
}

static const TypeInfo esp32_soc_info = {
    .name = TYPE_ESP32_SOC,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(Esp32SocState),
    .instance_init = esp32_soc_init,
    .class_init = esp32_soc_class_init
};

static void esp32_soc_register_types(void)
{
    type_register_static( &esp32_soc_info );
}

type_init(esp32_soc_register_types)


static uint64_t translate_phys_addr( void *opaque, uint64_t addr )
{
    XtensaCPU *cpu = opaque;
    uint64_t page = cpu_get_phys_page_debug(CPU(cpu), addr);

    /* ELF loading occurs before firmware has enabled the ESP32 MMU/cache.
     * The ELF produced for this machine uses the architectural physical
     * aliases for IRAM/DRAM/IROM.  The debug MMU lookup therefore returns no
     * translation at this point; preserve the ELF physical address instead
     * of silently loading the segment at an invalid address. */
    if (page == (uint64_t)-1) {
        return addr;
    }
    return page + (addr & ~TARGET_PAGE_MASK);
}

struct Esp32MachineState {
    MachineState parent;

    Esp32SocState esp32;
    DeviceState *flash_dev;
};
#define TYPE_ESP32_MACHINE MACHINE_TYPE_NAME("esp32")
#define TYPE_ESP32_SIMUL_MACHINE MACHINE_TYPE_NAME("esp32-simul")

OBJECT_DECLARE_SIMPLE_TYPE(Esp32MachineState, ESP32_MACHINE)


/* E120 (EVIDENCE.md, 2026-09-05): now returns the realized flash DeviceState* (NULL if the image
 * size was unsupported and no chip was created) so the caller can hand it to
 * esp32_dport_set_flash_device() -- see that function's own comment for why DPORT needs this
 * handle and the lifetime argument for holding onto it. */
static DeviceState *esp32_machine_init_spi_flash( Esp32SocState *ss, BlockBackend* blk )
{
    /* "main" flash chip is attached to SPI1, CS0 */
    DeviceState *spi_master = DEVICE( &ss->spi[1] );
    BusState* spi_bus = qdev_get_child_bus( spi_master, "spi");

    /* select the flash chip based on the image size */
    int64_t image_size = blk_getlength( blk );
    const char* flash_chip_model = NULL;
    switch (image_size) {
        case  2 * 1024 * 1024: flash_chip_model = "w25x16"; break;
        case  4 * 1024 * 1024: flash_chip_model = "gd25q32"; break;
        case  8 * 1024 * 1024: flash_chip_model = "gd25q64"; break;
        case 16 * 1024 * 1024: flash_chip_model = "is25lp128"; break;
        default: error_report("Error: only 2, 4, 8, 16 MB flash images are supported"); return NULL;
    }
    printf("Qemu: initializing SPI Flash '%s' %" PRId64 " MB\n",
           flash_chip_model, image_size / (1024 * 1024));
    DeviceState *flash_dev = qdev_new(flash_chip_model);
    qdev_prop_set_drive(flash_dev, "drive", blk);
    qdev_realize_and_unref(flash_dev, spi_bus, &error_fatal);
    qdev_connect_gpio_out_named(spi_master, SSI_GPIO_CS, 0,
                                qdev_get_gpio_in_named(flash_dev, SSI_GPIO_CS, 0));
    return flash_dev;
}

static void esp32_machine_init_psram( Esp32SocState *ss, uint32_t size_mbytes )
{
    /* PSRAM attached to SPI1, CS1 */
    DeviceState *spi_master = DEVICE( &ss->spi[1] );
    BusState* spi_bus = qdev_get_child_bus( spi_master, "spi");
    DeviceState *psram = qdev_new(TYPE_SSI_PSRAM);
    qdev_prop_set_uint32( psram, "size_mbytes", size_mbytes );
    qdev_prop_set_uint8( psram, "cs", 1 );
    qdev_realize_and_unref( psram, spi_bus, &error_fatal );

    qemu_irq ssi_cs_irq = qdev_get_gpio_in_named( psram, SSI_GPIO_CS, 0 );
    qdev_connect_gpio_out_named( spi_master, SSI_GPIO_CS, 1, ssi_cs_irq );
}

static void esp32_machine_init_i2c(Esp32SocState *s)
{
    /*
     * Keep the historical stand-alone ESP32 machine's TMP105 fixture.  The
     * esp32-simul alias intentionally skips it because its external I2C bus is
     * driven by the LasecSimul electrical Core.
     */
    DeviceState *i2c_master = DEVICE(&s->i2c[0]);
    I2CBus *i2c_bus = I2C_BUS(qdev_get_child_bus(i2c_master, "i2c"));
    I2CSlave *tmp105 = i2c_slave_create_simple(i2c_bus, "tmp105", 0x48);

    object_property_set_int(OBJECT(tmp105), "temperature", 25 * 1000,
                            &error_fatal);
}

static void esp32_machine_init_openeth(Esp32SocState *ss)
{
    SysBusDevice *sbd;
    MemoryRegion* sys_mem = get_system_memory();
    hwaddr reg_base = DR_REG_EMAC_BASE;
    hwaddr desc_base = reg_base + 0x400;

    for( int i=0; i<nb_nics; i++ )
    {
        const char* type_openeth = "open_eth";
        NICInfo *nd = &nd_table[i];

        if( nd->used && nd->model && strcmp(nd->model, type_openeth) == 0 )
        {
            DeviceState* open_eth_dev = qdev_new(type_openeth);
            ss->eth = open_eth_dev;
            qdev_set_nic_properties(open_eth_dev, nd);
            sbd = SYS_BUS_DEVICE(open_eth_dev);
            sysbus_realize_and_unref(sbd, &error_fatal);
            sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(DEVICE(&ss->intmatrix), ETS_ETH_MAC_INTR_SOURCE));
            memory_region_add_subregion(sys_mem, reg_base, sysbus_mmio_get_region(sbd, 0));
            memory_region_add_subregion(sys_mem, desc_base, sysbus_mmio_get_region(sbd, 1));
        }

        if( nd->used && nd->model && strcmp(nd->model, TYPE_ESP32_WIFI) == 0 )
        {
            device_cold_reset( DEVICE(&ss->efuse) );
            char * mptr = (char *)&ss->efuse.efuse_rd.blk0[1];
            /* The guest Wi-Fi driver reads its base MAC from the eFuse block-0
             * registers, not from the NIC's `mac=` property, so two instances
             * sharing esp32.efuse would otherwise present the SAME MAC and
             * collide on a shared lab gateway. When the launcher assigned a MAC
             * (Core does, one per instance), program it into the eFuse shadow
             * (bytes stored MSB-first at blk0[1], followed by the block's CRC-8)
             * so the guest, its frames, ARP and DHCP all use that distinct MAC. */
            static const uint8_t zero_mac[6] = {0};
            if (memcmp(nd->macaddr.a, zero_mac, 6) != 0) {
                for (int j = 0; j < 6; j++) {
                    mptr[5 - j] = nd->macaddr.a[j];
                }
                uint8_t crc = 0;
                for (int j = 0; j < 6; j++) {
                    crc ^= nd->macaddr.a[j];
                    for (int b = 0; b < 8; b++) {
                        crc = (crc & 1) ? (uint8_t)((crc >> 1) ^ 0x8c) : (uint8_t)(crc >> 1);
                    }
                }
                mptr[6] = crc;                    /* eFuse MAC CRC-8 (Dallas/Maxim) */
            }
            for( int j=0; j<6 ; j++ ){
                ss->wifi.macaddr[j]=mptr[5-j];
            }
            qdev_set_nic_properties(DEVICE(&ss->wifi), nd);
            sbd = SYS_BUS_DEVICE(DEVICE(&ss->wifi));
            sysbus_realize_and_unref(sbd, &error_fatal);
            esp32_soc_add_periph_device( sys_mem, &ss->wifi, DR_REG_WIFI_BASE);
            sysbus_connect_irq( SYS_BUS_DEVICE(&ss->wifi), 0,
                               qdev_get_gpio_in(DEVICE(&ss->intmatrix), ETS_WIFI_MAC_INTR_SOURCE));
        }
    }
}

static void esp32_machine_init_sd( Esp32SocState *ss )
{
    DriveInfo *dinfo = drive_get( IF_SD, 0, 0 );
    if( dinfo ) {
        DeviceState *card;

        card = qdev_new( TYPE_SD_CARD );
        qdev_prop_set_drive_err( card, "drive", blk_by_legacy_dinfo(dinfo), &error_fatal );

        /* See the comment on not using sysbus-default in esp32_machine_init_i2c */
        DeviceState *sdmmc = DEVICE( &ss->sdmmc );
        SDBus* sd_bus = SD_BUS( qdev_get_child_bus( sdmmc, "sd-bus") );
        qdev_realize_and_unref( card, BUS(sd_bus), &error_fatal );
    }
}

/*
 * Explicit "ignore station password" support (docs/47), approved for LasecSimul.
 *
 * A plain WiFi.begin(ssid, password) makes the closed esp_wifi driver require a
 * WPA2 network (threshold.authmode = WPA2_PSK), which the transparent open link
 * cannot satisfy and does not want to (the simulator models no Wi-Fi security).
 * When the esp32_wifi device has ignore-sta-password set, we locate the driver's
 * esp_wifi_set_config() by its build fingerprint in the flash image and place a
 * software instruction breakpoint just after its `entry`. Each time it is
 * reached we clear the security fields (authmode -> WIFI_AUTH_OPEN, password,
 * bssid_set, pmf.required) of the wifi_config the driver just built, then let it
 * run on. The password bytes are overwritten, never read or logged.
 */
typedef struct Esp32StaConfigHook {
    uint32_t bp_vaddr;                       /* PC of the breakpoint (after entry) */
    const Esp32WifiDriverProfile *profile;
    bool logged;
} Esp32StaConfigHook;

static Esp32StaConfigHook esp32_sta_hooks[8];
static int esp32_sta_hook_count;

static bool esp32_sta_config_bp_check(CPUState *cs)
{
    XtensaCPU *cpu = XTENSA_CPU(cs);
    const uint32_t conf = cpu->env.regs[3];   /* 2nd arg of esp_wifi_set_config */

    for (int i = 0; i < esp32_sta_hook_count; i++) {
        Esp32StaConfigHook *hook = &esp32_sta_hooks[i];
        Esp32WifiConfigRange ranges[ESP32_WIFI_CONFIG_RANGES];
        const uint8_t zeros[64] = { 0 };
        const int n = esp32_wifi_sta_config_ranges(hook->profile, ranges);

        for (int k = 0; k < n; k++) {
            g_assert(ranges[k].len <= sizeof(zeros));
            cpu_memory_rw_debug(cs, conf + ranges[k].offset, (void *)zeros,
                                ranges[k].len, true);
        }
        if (!hook->logged) {
            qemu_log("esp32_wifi: ignore-sta-password active; station config forced to "
                     "WIFI_AUTH_OPEN (%s)\n", hook->profile->name);
            hook->logged = true;
        }
        /* All matches are the same function body, so any hit is a genuine
         * esp_wifi_set_config with the config pointer in a3. */
        break;
    }
    return false;                             /* never raise a debug exception */
}

static void esp32_install_sta_password_hook(Esp32SocState *ss, BlockBackend *blk)
{
    if (!blk || !ss->wifi_dev || !ss->wifi.ignore_sta_password ||
        !ss->wifi.direct_uplink) {
        return;
    }
    int64_t len = blk_getlength(blk);
    if (len <= 0 || len > 16 * MiB) {
        return;
    }
    uint8_t *image = g_malloc(len);
    if (blk_pread(blk, 0, len, image, 0) < 0) {
        g_free(image);
        return;
    }

    Esp32WifiHookSite sites[8];
    int apps = 0;
    const int found = esp32_wifi_scan_flash_image(image, len, sites,
                                                  ARRAY_SIZE(sites), &apps);
    g_free(image);

    if (found == 0) {
        if (apps > 0) {
            qemu_log("esp32_wifi: ignore-sta-password set but the firmware Wi-Fi driver "
                     "was not recognized; a password-protected WiFi.begin() may not "
                     "associate. Connect to an open network or update the driver "
                     "fingerprint.\n");
        }
        return;
    }

    esp32_sta_hook_count = 0;
    for (int i = 0; i < found && esp32_sta_hook_count < (int)ARRAY_SIZE(esp32_sta_hooks);
         i++) {
        /* Break just past the 3-byte `entry` so the windowed argument registers
         * (a2/a3) are already rotated in when the breakpoint fires. */
        const uint32_t bp = sites[i].vaddr + 3;
        esp32_sta_hooks[esp32_sta_hook_count].bp_vaddr = bp;
        esp32_sta_hooks[esp32_sta_hook_count].profile = sites[i].profile;
        esp32_sta_hooks[esp32_sta_hook_count].logged = false;
        esp32_sta_hook_count++;
        /* esp_wifi_set_config can run on either core; cover both. */
        cpu_breakpoint_insert(CPU(&ss->cpu[0]), bp, BP_CPU, NULL);
        cpu_breakpoint_insert(CPU(&ss->cpu[1]), bp, BP_CPU, NULL);
    }
    xtensa_cpu_bp_cpu_check = esp32_sta_config_bp_check;
    qemu_log("esp32_wifi: ignore-sta-password armed at %d site(s)\n",
             esp32_sta_hook_count);
}

static void esp32_machine_init(MachineState *machine)
{
    const bool simul_mode =
        object_dynamic_cast(OBJECT(machine), TYPE_ESP32_SIMUL_MACHINE) != NULL;
    BlockBackend* blk = NULL;
    DriveInfo *dinfo = drive_get( IF_MTD, 0, 0 );
    if( dinfo) {
        qemu_log("Adding SPI flash device\n");
        blk = blk_by_legacy_dinfo( dinfo );
    } else {
        qemu_log("Not initializing SPI Flash\n");
    }

    Esp32MachineState *ms = ESP32_MACHINE(machine);
    object_initialize_child( OBJECT(ms), "soc", &ms->esp32, TYPE_ESP32_SOC );
    Esp32SocState *ss = ESP32_SOC( &ms->esp32 );

    if( blk ) ss->dport.flash_blk = blk;

    if (!simul_mode) {
        qdev_prop_set_chr(DEVICE(ss), "serial0", serial_hd(0));
        qdev_prop_set_chr(DEVICE(ss), "serial1", serial_hd(1));
        qdev_prop_set_chr(DEVICE(ss), "serial2", serial_hd(2));
    }

    if( machine->ram_size > 0 )
        qdev_prop_set_bit( DEVICE(&ss->dport), "has_psram", true );

    qdev_realize( DEVICE(ss), NULL, &error_fatal );

    /* E120 (EVIDENCE.md, 2026-09-05): DPORT is realized above (as part of the whole SoC), before
     * the flash chip exists -- esp32_dport_set_flash_device() below is the earliest point this
     * link can be made, but it still completes well before qemu_init()'s caller ever resumes any
     * vCPU (machine init runs entirely before the first cpu_exec()), matching the same "no vCPU
     * running yet" requirement DPORT's own flash_blk assignment above already relies on. */
    if( blk ) {
        ms->flash_dev = esp32_machine_init_spi_flash( ss, blk );
        if( ms->flash_dev ) esp32_dport_set_flash_device( &ss->dport, ms->flash_dev );
    }

    if( machine->ram_size > 0 )
        esp32_machine_init_psram( ss, (uint32_t) (machine->ram_size / MiB) );

    if (!simul_mode) {
        esp32_machine_init_i2c(ss);
    }
    esp32_machine_init_openeth( ss );
    /* A Wi-Fi firmware (esp_wifi / WiFi.begin) touches the Wi-Fi MAC registers
     * through the 0x60000000 AHB peripheral mirror -- e.g. 0x60033xxx, the mirror
     * of DR_REG_WIFI_BASE (0x3ff73000). esp32_machine_init_openeth() maps the
     * esp32_wifi device (and, via esp32_soc_add_periph_device, that mirror) ONLY
     * when a Wi-Fi NIC is configured. With the network disabled the block is
     * unmapped, so those accesses raise LoadStorePIFAddrError and the guest
     * panics and reboots forever ("Rodando 0%"). Map an inert stub over the
     * Wi-Fi register block and its APB mirror when no real device is present, so
     * a Wi-Fi sketch simply fails to associate instead of crashing the machine. */
    if (!ss->wifi_dev) {
        esp32_soc_add_unimp_device(get_system_memory(), "esp32.wifi_stub",
                                   DR_REG_WIFI_BASE, 0x1000, 0);
    }
    esp32_machine_init_sd( ss );

    /* Need MMU initialized prior to ELF loading, so that ELF gets loaded into virtual addresses */
    cpu_reset( CPU(&ss->cpu[0]) );

    const char *load_elf_filename = NULL;
    if( machine->firmware ) load_elf_filename = machine->firmware;

    if( machine->kernel_filename ) {
        qemu_log("Warning: both -bios and -kernel arguments specified. Only loading the the -kernel file.\n");
        load_elf_filename = machine->kernel_filename;
    }

    if( load_elf_filename )
    {
        uint64_t elf_entry;
        uint64_t elf_lowaddr;
        int size = load_elf( load_elf_filename, NULL,
                               translate_phys_addr, &ss->cpu[0],
                               &elf_entry, &elf_lowaddr,
                               NULL, NULL, 0, EM_XTENSA, 0, 0 );
        if( size < 0 ) {
            error_report("Error: could not load ELF file '%s'", load_elf_filename);
            exit(1);
        }
        printf("Qemu: loading ELF file '%s'\n", load_elf_filename );

        if( elf_entry != XCHAL_RESET_VECTOR_PADDR ) {
            /* -kernel is an ELF loader path, not a flash/ROM boot path.  Set
             * the architectural entry point directly after loading all
             * segments.  The former hand-written reset-vector stub occupied
             * the ROM alias and did not reliably transfer control on this
             * Xtensa configuration. */
            ss->elf_boot = true;
            ss->elf_entry = (uint32_t)elf_entry;
            cpu_set_pc(CPU(&ss->cpu[0]), elf_entry);
        }
        /* The generic ELF loader registers segments as ROM blobs.  This
         * machine loads them after its initial CPU reset, so perform the
         * normal QEMU reset pass once more to materialize the blobs and flush
         * the instruction cache before the vCPUs are released. */
        qemu_system_reset(SHUTDOWN_CAUSE_NONE);
    } else if (!qtest_enabled()) {
        char *rom_binary = qemu_find_file(QEMU_FILE_TYPE_BIOS, "esp32-v3-rom.bin");
        if( rom_binary == NULL) {
            error_report("Error: -bios argument not set, and ROM code binary not found (1)");
            exit(1);
        }
        printf("Qemu: loading ROM binary '%s'\n", rom_binary );

        int size = load_image_targphys_as(rom_binary, esp32_memmap[ESP32_MEMREGION_IROM].base, esp32_memmap[ESP32_MEMREGION_IROM].size, CPU(&ss->cpu[0])->as);
        if( size < 0) {
            error_report("Error: could not load ROM binary '%s'\n", rom_binary);
            exit(1);
        }
        g_free(rom_binary);

        rom_binary = qemu_find_file(QEMU_FILE_TYPE_BIOS, "esp32-v3-rom-app.bin");
        if( rom_binary == NULL) {
            error_report("Error: -bios argument not set, and ROM code binary not found (2)");
            exit(1);
        }
        printf("Qemu: loading APP binary '%s'\n", rom_binary );

        size = load_image_targphys_as(rom_binary, esp32_memmap[ESP32_MEMREGION_IROM].base, esp32_memmap[ESP32_MEMREGION_IROM].size, CPU(&ss->cpu[1])->as);
        if( size < 0 ) {
            error_report("Error: could not load ROM binary '%s'", rom_binary);
            exit(1);
        }
        g_free( rom_binary );
    }

    /* Flash now holds the firmware image; arm the optional password-ignore hook. */
    esp32_install_sta_password_hook( ss, blk );
}

static ram_addr_t esp32_fixup_ram_size(ram_addr_t requested_size)
{
    ram_addr_t size;
    if     ( requested_size == 0       ) size = 0;
    else if( requested_size <= 2 * MiB ) size = 2 * MiB;
    else if( requested_size <= 4 * MiB ) size = 4 * MiB;
    else {                               size = 4 * MiB;
        qemu_log("RAM size larger than 4 MB not supported\n");
    }
    return size;
}

/* Initialize machine type */
static void esp32_machine_class_init(ObjectClass *oc, void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    mc->desc = "Espressif ESP32 machine";
    mc->init = esp32_machine_init;
    mc->max_cpus = 2;
    mc->is_default = true;
    mc->default_cpus = 2;
    mc->default_ram_size = 0;
    mc->fixup_ram_size = esp32_fixup_ram_size;
}

static void esp32_simul_machine_class_init(ObjectClass *oc, void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->desc = "Espressif ESP32 machine with LasecSimul bridge";
    mc->is_default = false;
}

static const TypeInfo esp32_info = {
    .name = TYPE_ESP32_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(Esp32MachineState),
    .class_init = esp32_machine_class_init,
};

static const TypeInfo esp32_simul_info = {
    .name = TYPE_ESP32_SIMUL_MACHINE,
    .parent = TYPE_ESP32_MACHINE,
    .class_init = esp32_simul_machine_class_init,
};

static void esp32_machine_type_init(void)
{
    type_register_static(&esp32_info);
    type_register_static(&esp32_simul_info);
}

type_init(esp32_machine_type_init);


