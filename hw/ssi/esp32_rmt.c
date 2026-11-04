/*
 * ESP32 RMT controller
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "sysemu/sysemu.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/esp32_rmt.h"
#include "hw/xtensa/esp32_clk.h"
#include "../softmmu/simuliface.h"

/* Transmitter (ESP32 TRM, Remote Control Peripheral). Each channel reads its items from its RAM blocks
 * (MEM_SIZE blocks of 64 words from block n): a word is two halves {duration[14:0], level[15]}, the
 * low half first, durations in channel ticks -- DIV_CNT (0 = 256) periods of APB_CLK (REF_ALWAYS_ON)
 * or of the 1 MHz REF_TICK. A zero duration ends the transmission. The item is read when it starts:
 * firmware refilling RAM behind the transmitter (wrap mode, MEM_TX_WRAP_EN, paced by the TX_THR event
 * every TX_LIM items) races the real reader the same way. At the end comes TX_END and the idle level
 * (IDLE_OUT_LV when IDLE_OUT_EN, else low); TX_CONTI_MODE starts over from the first item instead.
 *
 * The pin is driven by the Core (Esp32Adapter RMT engine): each item is mirrored when it starts, with
 * both levels and the first half's duration in ps, and the carrier (CARRIER_EN, counted in base-clock
 * cycles, applied to the CARRIER_OUT_LV level) when the transmission starts. */

static uint64_t esp32_rmt_base_ps(Esp32RmtState *s, int n)
{
    if (FIELD_EX32(s->conf1[n], RMT_CHnCONF1, REF_ALWAYS_ON)) {
        const uint64_t apb = esp32_soc_get_apb_freq();
        return apb ? (UINT64_C(1000000000000) + apb / 2) / apb : 12500;
    }
    return 1000000; /* REF_TICK, 1 MHz */
}

static uint64_t esp32_rmt_tick_ps(Esp32RmtState *s, int n)
{
    const uint32_t div = FIELD_EX32(s->conf0[n], RMT_CHnCONF0, DIV_CNT);
    return (div ? div : 256) * esp32_rmt_base_ps(s, n);
}

static uint32_t esp32_rmt_mem_words(Esp32RmtState *s, int n)
{
    return MAX(1u, FIELD_EX32(s->conf0[n], RMT_CHnCONF0, MEM_SIZE)) * ESP32_RMT_BLOCK_WORDS;
}

static void esp32_rmt_update_irq(Esp32RmtState *s)
{
    qemu_set_irq(s->irq, (s->int_raw & s->int_en) != 0);
}

static void esp32_rmt_emit_item(Esp32RmtState *s, int n, uint64_t value)
{
    writeReg(s->iomem.addr + ESP32_RMT_CORE_ITEM + 4 * n, value);
}

static void esp32_rmt_emit_idle(Esp32RmtState *s, int n)
{
    const bool high = FIELD_EX32(s->conf1[n], RMT_CHnCONF1, IDLE_OUT_EN) &&
                      FIELD_EX32(s->conf1[n], RMT_CHnCONF1, IDLE_OUT_LV);
    esp32_rmt_emit_item(s, n, ESP32_RMT_ITEM_IDLE | (high ? ESP32_RMT_ITEM_LEVEL0 : 0));
}

static void esp32_rmt_tx_item(Esp32RmtState *s, int n);

/* End of the last item: TX_END, then the idle level -- or, in continuous mode, the first item again. */
static void esp32_rmt_tx_end(Esp32RmtState *s, int n)
{
    Esp32RmtTx *tx = &s->tx[n];
    s->int_raw |= 1u << (3 * n);
    esp32_rmt_update_irq(s);
    const uint32_t first = s->data[(n * ESP32_RMT_BLOCK_WORDS) % ESP32_RMT_BUF_WORDS];
    if (FIELD_EX32(s->conf1[n], RMT_CHnCONF1, TX_CONTI_MODE) && (first & 0x7FFFu) != 0) {
        tx->rd = 0;
        tx->ending = false;
        esp32_rmt_tx_item(s, n);
        return;
    }
    /* TX_START is a trigger the hardware clears when the transmission ends: a later read-modify-write
     * of CONF1 must not start it again. */
    s->conf1[n] &= ~R_RMT_CHnCONF1_TX_START_MASK;
    tx->active = false;
    tx->ending = false;
    timer_del(&tx->timer);
    esp32_rmt_emit_idle(s, n);
}

/* The transmitter reaches item `rd`, at tx->start_ns + elapsed_ps. */
static void esp32_rmt_tx_item(Esp32RmtState *s, int n)
{
    Esp32RmtTx *tx = &s->tx[n];
    const uint32_t word = s->data[(n * ESP32_RMT_BLOCK_WORDS + tx->rd) % ESP32_RMT_BUF_WORDS];
    const uint32_t dur0 = word & 0x7FFFu, dur1 = (word >> 16) & 0x7FFFu;
    if (dur0 == 0) {
        esp32_rmt_tx_end(s, n);
        return;
    }
    const uint64_t tick = esp32_rmt_tick_ps(s, n);
    uint64_t value = ((uint64_t)dur0 * tick) << ESP32_RMT_ITEM_PS_SHIFT;
    if ((word >> 15) & 1u) value |= ESP32_RMT_ITEM_LEVEL0;
    if (dur1) value |= ESP32_RMT_ITEM_SECOND | ((word >> 31) ? ESP32_RMT_ITEM_LEVEL1 : 0);
    esp32_rmt_emit_item(s, n, value);

    bool last = dur1 == 0;
    if (++tx->rd >= esp32_rmt_mem_words(s, n)) {
        if (FIELD_EX32(s->apb_conf, RMT_APB_CONF, MEM_TX_WRAP_EN)) tx->rd = 0;
        else last = true;
    }
    if (s->txlim[n] && ++tx->sent >= s->txlim[n]) {
        tx->sent = 0;
        s->int_raw |= 1u << (24 + n);
        esp32_rmt_update_irq(s);
    }
    tx->elapsed_ps += (uint64_t)(dur0 + dur1) * tick;
    tx->ending = last;
    timer_mod_ns(&tx->timer, tx->start_ns + (int64_t)((tx->elapsed_ps + 500) / 1000));
}

static void esp32_rmt_tx_timer_cb(void *opaque)
{
    Esp32RmtTx *tx = opaque;
    if (!tx->active) return;
    if (tx->ending) esp32_rmt_tx_end(tx->owner, tx->channel);
    else esp32_rmt_tx_item(tx->owner, tx->channel);
}

static void esp32_rmt_tx_start(Esp32RmtState *s, int n)
{
    Esp32RmtTx *tx = &s->tx[n];
    tx->active = true;
    tx->ending = false;
    tx->sent = 0;
    tx->elapsed_ps = 0;
    tx->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    const uint64_t base = esp32_rmt_base_ps(s, n);
    const uint32_t high = s->carrier_duty[n] >> 16, low = s->carrier_duty[n] & 0xFFFFu;
    const bool carrier = FIELD_EX32(s->conf0[n], RMT_CHnCONF0, CARRIER_EN) && high && low;
    writeReg(s->iomem.addr + ESP32_RMT_CORE_CARRIER + 8 * n,
             (carrier ? 1u : 0u) | (FIELD_EX32(s->conf0[n], RMT_CHnCONF0, CARRIER_OUT_LV) << 1) |
             (((uint64_t)high * base) << ESP32_RMT_ITEM_PS_SHIFT));
    writeReg(s->iomem.addr + ESP32_RMT_CORE_CARRIER + 8 * n + 4, (uint64_t)low * base);
    esp32_rmt_tx_item(s, n);
}

/* Receiver (ESP32 TRM, RMT RX). The Core measures the input (RMT_SIG_INn): from the first edge, each level in
 * channel ticks, pulses shorter than RX_FILTER_THRES APB cycles ignored, and the end after IDLE_THRES ticks
 * without an edge. This side writes the words it records into the channel's RAM at the receiver's pointer
 * (STATUS.MEM_WADDR_EX, what ESP-IDF reads at RX_END) and raises RX_END; past MEM_SIZE blocks, or with the RAM
 * owned by the CPU (MEM_OWNER 0), the word is lost and ERR is raised. The RX settings go to the Core from the
 * guest store that changes them (first: it may replay it). */
static Esp32RmtState *esp32_rmt_device;

static uint64_t esp32_rmt_rx_word(Esp32RmtState *s, int n)
{
    return (FIELD_EX32(s->conf1[n], RMT_CHnCONF1, RX_EN) ? 1u : 0u) |
           (FIELD_EX32(s->conf1[n], RMT_CHnCONF1, RX_FILTER_EN) ? 2u : 0u) |
           ((uint64_t)FIELD_EX32(s->conf1[n], RMT_CHnCONF1, RX_FILTER_THRES) << 2) |
           ((uint64_t)FIELD_EX32(s->conf0[n], RMT_CHnCONF0, IDLE_THRES) << 10) |
           (esp32_rmt_tick_ps(s, n) << 26);
}

void esp32_rmt_vnext_rx(uint64_t value)
{
    Esp32RmtState *s = esp32_rmt_device;
    if (!s) return;
    const int n = (value >> 32) & 7;
    if ((value >> 36) & 1) {
        s->int_raw |= 1u << (3 * n + 1); /* RX_END */
    } else if (!FIELD_EX32(s->conf1[n], RMT_CHnCONF1, MEM_OWNER) || s->rx_wr[n] >= esp32_rmt_mem_words(s, n)) {
        s->int_raw |= 1u << (3 * n + 2); /* ERR */
    } else {
        s->data[(n * ESP32_RMT_BLOCK_WORDS + s->rx_wr[n]) % ESP32_RMT_BUF_WORDS] = (uint32_t)value;
        s->rx_wr[n]++;
    }
    esp32_rmt_update_irq(s);
}

static uint64_t esp32_rmt_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32RmtState *s = ESP32_RMT(opaque);
    uint32_t r = 0;
    switch (addr) {
    case A_RMT_CH0CONF0 ... A_RMT_CH0CONF0 + 8 * ESP32_RMT_CHANNELS - 4: {
        const int n = (addr - A_RMT_CH0CONF0) / 8;
        r = (addr & 0x4) ? s->conf1[n] : s->conf0[n];
        break;
    }
    case A_RMT_CH0STATUS ... A_RMT_CH0STATUS + 4 * ESP32_RMT_CHANNELS - 4: {
        /* MEM_WADDR_EX [9:0], MEM_RADDR_EX [19:10], STATE [22:20] (1 = sending) */
        const int n = (addr - A_RMT_CH0STATUS) / 4;
        const uint32_t base = n * ESP32_RMT_BLOCK_WORDS;
        r = ((base + (s->rx_used[n] ? s->rx_wr[n] : s->apb_wr[n])) & 0x3FFu) | (((base + s->tx[n].rd) & 0x3FFu) << 10) |
            ((s->tx[n].active ? 1u : 0u) << 20);
        break;
    }
    case A_RMT_CH0ADDR ... A_RMT_CH0ADDR + 4 * ESP32_RMT_CHANNELS - 4:
        r = s->apb_wr[(addr - A_RMT_CH0ADDR) / 4];
        break;
    case A_RMT_INT_RAW: r = s->int_raw; break;
    case A_RMT_INT_ST:  r = s->int_raw & s->int_en; break;
    case A_RMT_INT_ENA: r = s->int_en; break;
    case A_RMT_CH0CARRIER_DUTY ... A_RMT_CH0CARRIER_DUTY + 4 * ESP32_RMT_CHANNELS - 4:
        r = s->carrier_duty[(addr - A_RMT_CH0CARRIER_DUTY) / 4];
        break;
    case A_RMT_TX_LIM ... A_RMT_TX_LIM + 4 * ESP32_RMT_CHANNELS - 4:
        r = s->txlim[(addr - A_RMT_TX_LIM) / 4];
        break;
    case A_RMT_APB_CONF: r = s->apb_conf; break;
    case A_RMT_DATE: r = 0x16022600; break;
    case A_RMT_DATA ... A_RMT_DATA + (ESP32_RMT_BUF_WORDS - 1) * 4:
        r = s->data[(addr - A_RMT_DATA) / 4];
        break;
    }
    return r;
}

static void esp32_rmt_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    Esp32RmtState *s = ESP32_RMT(opaque);
    switch (addr) {
    case A_RMT_CH0DATA ... A_RMT_CH0DATA + 4 * ESP32_RMT_CHANNELS - 4: {
        /* FIFO access (APB_FIFO_MASK = 0): append to the channel's RAM. */
        const int n = (addr - A_RMT_CH0DATA) / 4;
        s->data[(n * ESP32_RMT_BLOCK_WORDS + s->apb_wr[n]) % ESP32_RMT_BUF_WORDS] = value;
        s->apb_wr[n] = (s->apb_wr[n] + 1) % esp32_rmt_mem_words(s, n);
        break;
    }
    case A_RMT_CH0CONF0 ... A_RMT_CH0CONF0 + 8 * ESP32_RMT_CHANNELS - 4: {
        const int n = (addr - A_RMT_CH0CONF0) / 8;
        if ((addr & 0x4) == 0) {
            const uint32_t old0 = s->conf0[n];
            s->conf0[n] = value;
            if (s->rx_cfg[n] & 1u) {
                /* DIV_CNT or IDLE_THRES of a running receiver: the Core first (a replay redoes this store) */
                const uint64_t cfg = esp32_rmt_rx_word(s, n);
                s->conf0[n] = old0;
                if (cfg != s->rx_cfg[n]) writeReg(s->iomem.addr + ESP32_RMT_CORE_RX + 8 * n, cfg);
                s->conf0[n] = value;
                s->rx_cfg[n] = cfg;
            }
            break;
        }
        {
            /* RX_EN, the filter: the Core first (a replay redoes this store) */
            const uint32_t old1 = s->conf1[n];
            s->conf1[n] = value;
            const uint64_t cfg = esp32_rmt_rx_word(s, n);
            s->conf1[n] = old1;
            if (cfg != s->rx_cfg[n] && ((cfg | s->rx_cfg[n]) & 1u)) writeReg(s->iomem.addr + ESP32_RMT_CORE_RX + 8 * n, cfg);
            s->rx_cfg[n] = cfg;
            if (cfg & 1u) s->rx_used[n] = true;
        }
        s->conf1[n] = value;
        if (FIELD_EX32(value, RMT_CHnCONF1, MEM_WR_RST)) s->rx_wr[n] = 0;
        /* MEM_RD_RST moves the reader back to the first item, also mid-transmission: ESP-IDF stops a
         * channel by writing an end marker there and resetting the pointer. */
        if (FIELD_EX32(value, RMT_CHnCONF1, MEM_RD_RST)) s->tx[n].rd = 0;
        if (FIELD_EX32(value, RMT_CHnCONF1, APB_MEM_RST)) s->apb_wr[n] = 0;
        if (FIELD_EX32(value, RMT_CHnCONF1, TX_START) && !s->tx[n].active) esp32_rmt_tx_start(s, n);
        break;
    }
    case A_RMT_INT_ENA:
        s->int_en = value;
        esp32_rmt_update_irq(s);
        break;
    case A_RMT_INT_CLR:
        s->int_raw &= ~value;
        esp32_rmt_update_irq(s);
        break;
    case A_RMT_CH0CARRIER_DUTY ... A_RMT_CH0CARRIER_DUTY + 4 * ESP32_RMT_CHANNELS - 4:
        s->carrier_duty[(addr - A_RMT_CH0CARRIER_DUTY) / 4] = value;
        break;
    case A_RMT_TX_LIM ... A_RMT_TX_LIM + 4 * ESP32_RMT_CHANNELS - 4:
        s->txlim[(addr - A_RMT_TX_LIM) / 4] = value & 0x1FFu;
        break;
    case A_RMT_APB_CONF: s->apb_conf = value; break;
    case A_RMT_DATA ... A_RMT_DATA + (ESP32_RMT_BUF_WORDS - 1) * 4:
        s->data[(addr - A_RMT_DATA) / 4] = value;
        break;
    }
}

static const MemoryRegionOps esp32_rmt_ops = {
    .read =  esp32_rmt_read,
    .write = esp32_rmt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* Reset values from ESP-IDF rmt_reg.h (every field's default). */
static void esp32_rmt_reset(DeviceState *dev)
{
    Esp32RmtState *s = ESP32_RMT(dev);
    for (int n = 0; n < ESP32_RMT_CHANNELS; n++) {
        timer_del(&s->tx[n].timer);
        s->tx[n].active = false;
        s->tx[n].ending = false;
        s->tx[n].rd = 0;
        s->conf0[n] = 0x31100002;
        s->conf1[n] = 0x00000f20;
        s->carrier_duty[n] = 0x00400040;
        s->txlim[n] = 0x80;
        s->apb_wr[n] = 0;
        s->rx_wr[n] = 0;
        s->rx_used[n] = false;
        s->rx_cfg[n] = 0;
    }
    s->int_raw = 0;
    s->int_en = 0;
    s->apb_conf = 0;
    qemu_irq_lower(s->irq);
}

static void esp32_rmt_realize(DeviceState *dev, Error **errp)
{
    esp32_rmt_device = ESP32_RMT(dev);
}

static void esp32_rmt_init(Object *obj)
{
    Esp32RmtState *s = ESP32_RMT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_rmt_ops, s,
                          TYPE_ESP32_RMT, 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    for (int n = 0; n < ESP32_RMT_CHANNELS; n++) {
        s->tx[n].owner = s;
        s->tx[n].channel = n;
        timer_init_ns(&s->tx[n].timer, QEMU_CLOCK_VIRTUAL, esp32_rmt_tx_timer_cb, &s->tx[n]);
    }
    s->rmt = ssi_create_bus(DEVICE(s), "rmt");
}

static Property esp32_rmt_properties[] = {
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_rmt_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->reset = esp32_rmt_reset;
    dc->realize = esp32_rmt_realize;
    device_class_set_props(dc, esp32_rmt_properties);
}

static const TypeInfo esp32_rmt_info = {
    .name = TYPE_ESP32_RMT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32RmtState),
    .instance_init = esp32_rmt_init,
    .class_init = esp32_rmt_class_init
};

static void esp32_rmt_register_types(void)
{
    type_register_static(&esp32_rmt_info);
}

type_init(esp32_rmt_register_types)
