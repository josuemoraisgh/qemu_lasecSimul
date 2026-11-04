#pragma once

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/hw.h"
#include "target/xtensa/cpu.h"
#include "hw/misc/esp32_reg.h"
#include "hw/char/esp32_uart.h"
#include "hw/gpio/esp32_gpio.h"
#include "hw/misc/esp32_dport.h"
#include "hw/misc/esp32_rtc_cntl.h"
#include "hw/misc/esp32_rng.h"
#include "hw/misc/esp32_sha.h"
#include "hw/misc/esp32_aes.h"
#include "hw/misc/esp32_ledc.h"
#include "hw/misc/esp32_pcnt.h"
#include "hw/misc/esp32_mcpwm.h"
#include "hw/misc/esp32_twai.h"
#include "hw/misc/esp32_i2s.h"
#include "hw/misc/esp32_apbctrl.h"
#include "hw/misc/esp32_rtcio.h"
#include "hw/misc/esp32_rsa.h"
#include "hw/timer/esp32_frc_timer.h"
#include "hw/timer/esp32_timg.h"
#include "hw/misc/esp32_crosscore_int.h"
#include "hw/ssi/esp32_spi.h"
#include "hw/misc/esp32_sens.h"
#include "hw/misc/esp32_ana.h"
#include "hw/ssi/esp32_rmt.h"
#include "hw/misc/esp32_wifi.h"
#include "hw/misc/esp32_fe.h"
#include "hw/misc/esp32_phya.h"
#include "hw/i2c/esp32_i2c.h"
#include "hw/nvram/esp32_efuse.h"
#include "hw/xtensa/esp32_intc.h"
#include "hw/misc/esp32_flash_enc.h"
#include "hw/sd/dwc_sdmmc.h"
#include "hw/misc/esp32_iomux.h"
#include "hw/display/esp_rgb.h"

typedef struct Esp32SocState {
    /*< private >*/
    DeviceState parent_obj;

    /*< public >*/
    XtensaCPU cpu[ESP32_CPU_COUNT];
    Esp32DportState dport;
    Esp32IntMatrixState intmatrix;
    Esp32CrosscoreInt crosscore_int;
    ESP32UARTState uart[ESP32_UART_COUNT];
    Esp32GpioState gpio;
    Esp32RngState rng;
    Esp32RtcCntlState rtc_cntl;
    Esp32FrcTimerState frc_timer[ESP32_FRC_COUNT];
    Esp32TimgState timg[ESP32_TIMG_COUNT];
    Esp32SpiState spi[ESP32_SPI_COUNT];
    Esp32I2CState i2c[ESP32_I2C_COUNT];
    Esp32ShaState sha;
    Esp32AesState aes;
    Esp32RsaState rsa;
    Esp32LEDCState ledc;
    Esp32PcntState pcnt;
    Esp32McpwmState mcpwm[2];
    Esp32TwaiState twai;
    Esp32I2sState i2s[2];
    Esp32ApbCtrlState apbctrl;
    QEMUTimer apb_report_timer;
    uint32_t apb_report_hz;
    bool apb_report_pending;
    Esp32RtcIoState rtcio;
    Esp32EfuseState efuse;
    ESPRgbState rgb;
    Esp32AnaState ana;
    Esp32WifiState wifi;
    Esp32PhyaState phya;
    Esp32IomuxState iomux;

    Esp32FeState fe;
    Esp32SensState sens;
    Esp32RmtState rmt;

    Esp32FlashEncryptionState flash_enc;

    DWCSDMMCState sdmmc;
    DeviceState *eth;
    DeviceState *wifi_dev;

    BusState rtc_bus;
    BusState periph_bus;

    MemoryRegion cpu_specific_mem[ESP32_CPU_COUNT];

    uint32_t requested_reset;
    const char *requested_reset_source;
    bool elf_boot;
    uint32_t elf_entry;

    uint32_t apb_clk_freq;
    uint32_t cpu_clk_freq;
    /* Light sleep has the CPU and APB clocks gated since dig_clock_gate_ns (esp32_dig_clock_gate). */
    bool dig_clock_gated;
    uint64_t dig_clock_gate_ns;

    /* [XTENSA-PC-SAMPLER] ver .spec 32.5.17 -- timer periodico (nao ligado a nenhum evento do guest)
     * que amostra o PC dos dois nucleos continuamente, pra determinar se um nucleo fica genuinamente
     * parado (spin-wait) numa janela silenciosa qualquer, em vez de depender de um unico instantaneo
     * no momento de um evento (achado de 32.5.16: um instantaneo unico nao distingue "parado" de
     * "so passando por ali"). */
} Esp32SocState;
