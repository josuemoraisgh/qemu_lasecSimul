#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "qemu/timer.h"

#define TYPE_ESP32_I2S "misc.esp32.i2s"
#define ESP32_I2S(obj) OBJECT_CHECK(Esp32I2sState, (obj), TYPE_ESP32_I2S)

#define ESP32_I2S_REGS (0x100 / 4)
#define ESP32_I2S_FIFO_DEPTH 64
#define ESP32_I2S_INFLIGHT 128
#define ESP32_I2S_DAC_PENDING 256
#define ESP32_I2S_ADC_RING 1024

REG32(I2S_FIFO_WR, 0x00)
REG32(I2S_FIFO_RD, 0x04)
REG32(I2S_CONF, 0x08)
    FIELD(I2S_CONF, TX_RESET, 0, 1)
    FIELD(I2S_CONF, RX_RESET, 1, 1)
    FIELD(I2S_CONF, TX_FIFO_RESET, 2, 1)
    FIELD(I2S_CONF, RX_FIFO_RESET, 3, 1)
    FIELD(I2S_CONF, TX_START, 4, 1)
    FIELD(I2S_CONF, RX_START, 5, 1)
    FIELD(I2S_CONF, TX_SLAVE_MOD, 6, 1)
    FIELD(I2S_CONF, RX_SLAVE_MOD, 7, 1)
    FIELD(I2S_CONF, TX_RIGHT_FIRST, 8, 1)
    FIELD(I2S_CONF, TX_MSB_RIGHT, 16, 1)
    FIELD(I2S_CONF, SIG_LOOPBACK, 18, 1)
REG32(I2S_INT_RAW, 0x0c)
REG32(I2S_INT_ST, 0x10)
REG32(I2S_INT_ENA, 0x14)
REG32(I2S_INT_CLR, 0x18)
REG32(I2S_FIFO_CONF, 0x20)
    FIELD(I2S_FIFO_CONF, RX_DATA_NUM, 0, 6)
    FIELD(I2S_FIFO_CONF, TX_DATA_NUM, 6, 6)
    FIELD(I2S_FIFO_CONF, DSCR_EN, 12, 1)
    FIELD(I2S_FIFO_CONF, TX_FIFO_MOD, 13, 3)
    FIELD(I2S_FIFO_CONF, RX_FIFO_MOD, 16, 3)
REG32(I2S_RXEOF_NUM, 0x24)
REG32(I2S_CONF_SINGLE_DATA, 0x28)
REG32(I2S_CONF_CHAN, 0x2c)
    FIELD(I2S_CONF_CHAN, TX_CHAN_MOD, 0, 3)
    FIELD(I2S_CONF_CHAN, RX_CHAN_MOD, 3, 2)
REG32(I2S_OUT_LINK, 0x30)
    FIELD(I2S_OUT_LINK, ADDR, 0, 20)
    FIELD(I2S_OUT_LINK, STOP, 28, 1)
    FIELD(I2S_OUT_LINK, START, 29, 1)
    FIELD(I2S_OUT_LINK, RESTART, 30, 1)
REG32(I2S_IN_LINK, 0x34)
REG32(I2S_OUT_EOF_DES_ADDR, 0x38)
REG32(I2S_IN_EOF_DES_ADDR, 0x3c)
REG32(I2S_OUT_EOF_BFR_DES_ADDR, 0x40)
REG32(I2S_INLINK_DSCR, 0x48)
REG32(I2S_INLINK_DSCR_BF0, 0x4c)
REG32(I2S_INLINK_DSCR_BF1, 0x50)
REG32(I2S_OUTLINK_DSCR, 0x54)
REG32(I2S_OUTLINK_DSCR_BF0, 0x58)
REG32(I2S_OUTLINK_DSCR_BF1, 0x5c)
REG32(I2S_LC_CONF, 0x60)
    FIELD(I2S_LC_CONF, IN_RST, 0, 1)
    FIELD(I2S_LC_CONF, OUT_RST, 1, 1)
    FIELD(I2S_LC_CONF, OUT_AUTO_WRBACK, 6, 1)
    FIELD(I2S_LC_CONF, OUT_EOF_MODE, 8, 1)
    FIELD(I2S_LC_CONF, CHECK_OWNER, 12, 1)
REG32(I2S_LC_HUNG_CONF, 0x74)
REG32(I2S_CONF1, 0xa0)
REG32(I2S_PD_CONF, 0xa4)
REG32(I2S_CONF2, 0xa8)
    FIELD(I2S_CONF2, LCD_EN, 5, 1)
REG32(I2S_CLKM_CONF, 0xac)
    FIELD(I2S_CLKM_CONF, DIV_NUM, 0, 8)
    FIELD(I2S_CLKM_CONF, DIV_B, 8, 6)
    FIELD(I2S_CLKM_CONF, DIV_A, 14, 6)
    FIELD(I2S_CLKM_CONF, CLKA_ENA, 21, 1)
REG32(I2S_SAMPLE_RATE_CONF, 0xb0)
    FIELD(I2S_SAMPLE_RATE_CONF, TX_BCK_DIV_NUM, 0, 6)
    FIELD(I2S_SAMPLE_RATE_CONF, RX_BCK_DIV_NUM, 6, 6)
    FIELD(I2S_SAMPLE_RATE_CONF, TX_BITS_MOD, 12, 6)
    FIELD(I2S_SAMPLE_RATE_CONF, RX_BITS_MOD, 18, 6)
REG32(I2S_PDM_CONF, 0xb4)
REG32(I2S_PDM_FREQ_CONF, 0xb8)
REG32(I2S_STATE, 0xbc)
REG32(I2S_DATE, 0xfc)

/* INT_RAW bits (ESP32 TRM, I2S interrupts) */
#define ESP32_I2S_INT_RX_TAKE_DATA  BIT(0)
#define ESP32_I2S_INT_TX_PUT_DATA   BIT(1)
#define ESP32_I2S_INT_RX_WFULL      BIT(2)
#define ESP32_I2S_INT_RX_REMPTY     BIT(3)
#define ESP32_I2S_INT_TX_WFULL      BIT(4)
#define ESP32_I2S_INT_TX_REMPTY     BIT(5)
#define ESP32_I2S_INT_IN_DONE       BIT(8)
#define ESP32_I2S_INT_IN_SUC_EOF    BIT(9)
#define ESP32_I2S_INT_OUT_DONE      BIT(11)
#define ESP32_I2S_INT_OUT_EOF       BIT(12)
#define ESP32_I2S_INT_IN_DSCR_ERR   BIT(13)
#define ESP32_I2S_INT_OUT_DSCR_ERR  BIT(14)
#define ESP32_I2S_INT_IN_DSCR_EMPTY BIT(15)
#define ESP32_I2S_INT_OUT_TOTAL_EOF BIT(16)

/* A descriptor the TX DMA has read into the FIFO and the shifter has not finished: its last entry pops at
 * index `last` (OUT_EOF in OUT_EOF_MODE 1). */
typedef struct Esp32I2sInflight {
    uint64_t last;
    uint32_t desc, buf, next;
    bool eof;
} Esp32I2sInflight;

/* One direction (TX or RX). The shifter moves one FIFO entry every `per_num / per_den` ns from `t0` (entry
 * `base` at t0); the entry period follows CLKM_CONF and SAMPLE_RATE_CONF (esp32_i2s_entry_period). */
typedef struct Esp32I2sChan {
    QEMUTimer timer;
    bool clocked;          /* TX_START / RX_START: the shifter runs */
    bool link;             /* the DMA link runs (OUTLINK/INLINK START) */
    uint64_t t0;
    uint64_t base;
    uint64_t per_num, per_den;
    /* DMA: the descriptor being read (TX) or filled (RX) */
    uint32_t desc, buf, len, next;
    bool desc_eof, have_desc;
    uint32_t off;           /* RX: bytes of it filled */
    uint64_t desc_done;     /* TX: entries of it pushed into the FIFO */
    uint64_t pushed;        /* TX: FIFO entries the DMA has pushed (index of the next one) */
    uint64_t done;          /* RX: entries written to memory */
    uint32_t eof_bytes;     /* RX: bytes since the last IN_SUC_EOF (RXEOF_NUM counts words) */
    /* TX: descriptors in the FIFO */
    Esp32I2sInflight inflight[ESP32_I2S_INFLIGHT];
    unsigned inflight_rd, inflight_cnt;
    bool chain_end;         /* the DMA reached the end of the list */
    /* CPU FIFO mode (DSCR_EN 0) */
    uint32_t fifo[ESP32_I2S_FIFO_DEPTH];
    unsigned fifo_rd, fifo_cnt;
    uint64_t fifo_popped;   /* TX: entries popped from the CPU FIFO */
} Esp32I2sChan;

/* Built-in DAC mode: a sample for the Core (DAC1 [7:0], DAC2 [15:8], channels [17:16]) at instant `t`, or
 * (cut) the end of the stream at `t`. */
typedef struct Esp32I2sDacSample {
    uint64_t t;
    uint32_t codes;
    bool cut;
} Esp32I2sDacSample;

typedef struct Esp32I2sState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t unit;
    uint32_t regs[ESP32_I2S_REGS];
    Esp32I2sChan tx, rx;
    Esp32I2sDacSample dac[ESP32_I2S_DAC_PENDING];
    unsigned dac_rd, dac_cnt;
    bool dac_blocked;       /* the last send found the lane full: retry in 2 us */
    /* Built-in ADC mode (I2S0 RX in LCD mode with APB_SARADC DATA_TO_I2S): the Core samples the pattern's
     * pads at the sample instants (adapter ADC module 0x3FF48BC0) and returns the voltages (0.1 mV). */
    bool adc_on;            /* the Core is sampling (what adc_send last told it) */
    bool adc_want;          /* what it should be doing */
    bool adc_pending;       /* the configuration still has to reach the Core */
    unsigned adc_sent;      /* writes of it already accepted */
    uint64_t adc_base;      /* RX entry of sample 0 */
    uint64_t adc_recv;      /* samples received */
    uint16_t adc_ring[ESP32_I2S_ADC_RING];
    bool adc_format2, adc_inv;
    unsigned adc_unit, adc_len;
    uint8_t adc_pattern[16];
} Esp32I2sState;

/* vNext-B C2A (0x3FF4F0F0): up to three voltages [15:0], [31:16], [47:32], their count [50:48]. */
void esp32_i2s_vnext_adc(uint64_t value);
