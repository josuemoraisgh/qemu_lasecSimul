#pragma once

#include "hw/hw.h"
#include "hw/registerfields.h"
#include "hw/ssi/ssi.h"

#define TYPE_ESP32_RMT "ssi.esp32.rmt"
#define ESP32_RMT(obj) OBJECT_CHECK(Esp32RmtState, (obj), TYPE_ESP32_RMT)

#define ESP32_RMT_CHANNELS      8
#define ESP32_RMT_BUF_WORDS     512
#define ESP32_RMT_BLOCK_WORDS   64

struct Esp32RmtState;

/* Transmitter of one channel (see esp32_rmt.c). */
typedef struct Esp32RmtTx {
    struct Esp32RmtState *owner;
    int channel;
    QEMUTimer timer;
    bool active;
    uint32_t rd;          /* next item, in words from the channel's first memory block */
    uint32_t sent;        /* items sent since the last TX_THR event */
    uint64_t elapsed_ps;  /* start of the next item, from the start of the transmission */
    int64_t start_ns;     /* virtual time the transmission started */
    bool ending;          /* the timer is the end of the last item, not the start of a new one */
} Esp32RmtTx;

typedef struct Esp32RmtState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    int num_cs;
    SSIBus *rmt;
    uint32_t conf0[ESP32_RMT_CHANNELS];
    uint32_t conf1[ESP32_RMT_CHANNELS];
    uint32_t carrier_duty[ESP32_RMT_CHANNELS];
    uint32_t int_raw;
    uint32_t int_en;
    uint32_t txlim[ESP32_RMT_CHANNELS];
    uint32_t apb_conf;
    uint32_t apb_wr[ESP32_RMT_CHANNELS]; /* FIFO-mode write pointer (APB_FIFO_MASK = 0) */
    uint32_t rx_wr[ESP32_RMT_CHANNELS];  /* the receiver's write pointer (MEM_WR_RST) */
    bool rx_used[ESP32_RMT_CHANNELS];    /* STATUS.MEM_WADDR_EX shows the receiver's pointer */
    uint64_t rx_cfg[ESP32_RMT_CHANNELS]; /* what the Core's receiver was last told (esp32_rmt_rx_config) */
    uint32_t data[ESP32_RMT_BUF_WORDS];
    Esp32RmtTx tx[ESP32_RMT_CHANNELS];
} Esp32RmtState;

REG32(RMT_CH0DATA, 0x00)
REG32(RMT_CH0CONF0, 0x20)
    FIELD(RMT_CHnCONF0, CLK_EN, 31, 1)
    FIELD(RMT_CHnCONF0, CARRIER_OUT_LV, 29, 1)
    FIELD(RMT_CHnCONF0, CARRIER_EN, 28, 1)
    FIELD(RMT_CHnCONF0, MEM_SIZE, 24, 4)
    FIELD(RMT_CHnCONF0, IDLE_THRES, 8, 16)
    FIELD(RMT_CHnCONF0, DIV_CNT, 0, 8)
REG32(RMT_CH0CONF1, 0x24)
    FIELD(RMT_CHnCONF1, IDLE_OUT_EN, 19, 1)
    FIELD(RMT_CHnCONF1, IDLE_OUT_LV, 18, 1)
    FIELD(RMT_CHnCONF1, REF_ALWAYS_ON, 17, 1)
    FIELD(RMT_CHnCONF1, RX_FILTER_THRES, 8, 8)
    FIELD(RMT_CHnCONF1, RX_FILTER_EN, 7, 1)
    FIELD(RMT_CHnCONF1, MEM_OWNER, 5, 1)
    FIELD(RMT_CHnCONF1, RX_EN, 1, 1)
    FIELD(RMT_CHnCONF1, MEM_WR_RST, 2, 1)
    FIELD(RMT_CHnCONF1, TX_CONTI_MODE, 6, 1)
    FIELD(RMT_CHnCONF1, APB_MEM_RST, 4, 1)
    FIELD(RMT_CHnCONF1, MEM_RD_RST, 3, 1)
    FIELD(RMT_CHnCONF1, TX_START, 0, 1)
REG32(RMT_CH0STATUS, 0x60)
REG32(RMT_CH0ADDR, 0x80)
REG32(RMT_INT_RAW, 0xa0)
REG32(RMT_INT_ST, 0xa4)
REG32(RMT_INT_ENA, 0xa8)
REG32(RMT_INT_CLR, 0xac)
REG32(RMT_CH0CARRIER_DUTY, 0xb0)
REG32(RMT_TX_LIM, 0xd0)
REG32(RMT_APB_CONF, 0xf0)
    FIELD(RMT_APB_CONF, MEM_TX_WRAP_EN, 1, 1)
    FIELD(RMT_APB_CONF, MEM_ACCESS_EN, 0, 1)
REG32(RMT_DATE, 0xfc)
REG32(RMT_DATA, 0x800)

/* Private offsets the model mirrors to the Core (vNext-B lane writes), one per channel. */
#define ESP32_RMT_CORE_ITEM     0x400  /* + 4n: an item starts now, see esp32_rmt_emit_item() */
#define ESP32_RMT_CORE_CARRIER  0x440  /* + 8n: carrier high (flags), + 8n + 4: carrier low */
#define ESP32_RMT_ITEM_LEVEL0   (1u << 0)
#define ESP32_RMT_ITEM_LEVEL1   (1u << 1)
#define ESP32_RMT_ITEM_SECOND   (1u << 2)  /* LEVEL1 starts FIRST_PS after LEVEL0 */
#define ESP32_RMT_ITEM_IDLE     (1u << 3)  /* not an item: the idle level, no carrier */
#define ESP32_RMT_ITEM_PS_SHIFT 8          /* [63:8] the first half's duration, in ps */
#define ESP32_RMT_CORE_RX       0x480  /* + 8n: the receiver (esp32_rmt_rx_config) */

/* vNext-B C2A (0x3FF56480): a word the Core's receiver recorded ([31:0], channel [34:32]) or, bit 36, the
 * end of a reception (RX_END). */
void esp32_rmt_vnext_rx(uint64_t value);
