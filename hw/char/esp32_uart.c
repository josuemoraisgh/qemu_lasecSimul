/*
 * ESP32 UART emulation
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * The QEMU model of nRF51 UART by Julia Suvorova was used as a template.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "sysemu/sysemu.h"
#include "sysemu/cpus.h"
#include "hw/core/cpu.h"
#include "chardev/char-fe.h"
#include "hw/registerfields.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/char/esp32_uart.h"

static ESP32UARTState *vnext_uart_instances[3];
static unsigned vnext_uart_instance_count;
#include "hw/xtensa/esp32_clk.h"
#include "qemu/main-loop.h"
#include "trace.h"

#include "../softmmu/simuliface.h"
#include "../softmmu/vnext_b.h"


//static gboolean uart_transmit(void *do_not_use, GIOCondition cond, void *opaque);
void uart_receive(void *opaque, const uint8_t *buf, int size);
int uart_can_receive(void *opaque);


void esp32_uart_update_irq(ESP32UARTState *s)
{
    bool irq = false;

    uint32_t tx_empty_raw = (fifo8_num_used(&s->tx_fifo) <= s->tx_empty_threshold);
    uint32_t rx_full_raw = (fifo8_num_used(&s->rx_fifo) >= s->rx_full_threshold);
    uint32_t tx_done_raw = s->tx_done; /* latched when the last stop bit went out, cleared by INT_CLR */
    uint32_t rxfifo_tout_raw = (s->rxfifo_tout) ? 1 : 0;

    uint32_t int_raw = s->reg[R_UART_INT_RAW];
    int_raw = FIELD_DP32(int_raw, UART_INT_RAW, RXFIFO_FULL, rx_full_raw);
    int_raw = FIELD_DP32(int_raw, UART_INT_RAW, TXFIFO_EMPTY, tx_empty_raw);
    int_raw = FIELD_DP32(int_raw, UART_INT_RAW, TX_DONE, tx_done_raw);
    int_raw = FIELD_DP32(int_raw, UART_INT_RAW, RXFIFO_TOUT, rxfifo_tout_raw);
    s->reg[R_UART_INT_RAW] = int_raw;

    uint32_t int_st = s->reg[R_UART_INT_RAW] & s->reg[R_UART_INT_ENA];
    irq = int_st != 0;
    s->reg[R_UART_INT_ST] = int_st;

    qemu_set_irq(s->irq, irq);
}


void esp32_uart_set_rx_timeout(ESP32UARTState *s)
{
    if (s->rx_tout_ena) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        int64_t rx_timeout_ns = now + s->rx_tout_thres * NANOSECONDS_PER_SECOND / s->baud_rate;
        /* If throttling is done, make sure timeout doesn't happen before more data
         * is allowed to come. Offset it by 1ms.
         */
        if (rx_timeout_ns <= s->throttle_timer.expire_time) {
            rx_timeout_ns = s->throttle_timer.expire_time + 10000000;
        }
        timer_mod_ns(&s->rx_timeout_timer, rx_timeout_ns);
    } else {
        timer_del(&s->rx_timeout_timer);
        s->rxfifo_tout = false;
    }
}


/* The transmitter as the Core's USART drives the TX pin (mcu-adapters/espressif-esp32, usartStartTx): every
 * byte, CLKDIV (as the bit time in ns) and CONF0 goes to the Core from the guest store itself, so the Core has
 * them at the store's instant, in guest order; it sends each byte back to back from there. This side keeps the
 * same frames, so what the guest reads (TXFIFO_CNT, ST_UTX_OUT, TXFIFO_EMPTY, TX_DONE) is the wire: a flush
 * returns when the last stop bit is out, and a reset or a sleep right after cuts nothing. Before, a bottom half
 * published the bytes later than the guest wrote them while this side paced from the write, and the guest saw
 * the UART idle with the Core still sending -- esp_restart() and deep sleep cut the end of the output.
 *
 * The frame: start bit, BIT_NUM + 5 data bits, the parity bit (PARITY_EN), then the stop: 1, 1.5 or 2 bits
 * (STOP_BIT_NUM 1/2/3) and one more for each of RS485_CONF DL0_EN/DL1_EN (ESP-IDF sends 2 stop bits as
 * STOP_BIT_NUM 1 with DL1_EN, the chip's errata). Each bit is bit_ns long and the stop one interval of
 * bit_ns * DL bits + bit_ns * half bits / 2: the Core's own integer count (usartStopNs). */
static unsigned uart_data_bits(const ESP32UARTState *s)
{
    return 5 + ((s->reg[R_UART_CONF0] >> 2) & 3);
}

static unsigned uart_parity_bits(const ESP32UARTState *s)
{
    return (s->reg[R_UART_CONF0] >> 1) & 1;
}

static unsigned uart_stop_half_bits(const ESP32UARTState *s)
{
    const unsigned field = (s->reg[R_UART_CONF0] >> 4) & 3;
    return field == 3 ? 4 : field == 2 ? 3 : 2;
}

static unsigned uart_dl_bits(const ESP32UARTState *s)
{
    return ((s->reg[R_UART_RS485_CONF] >> 1) & 1) + ((s->reg[R_UART_RS485_CONF] >> 2) & 1);
}

static uint64_t uart_stop_ns(const ESP32UARTState *s)
{
    return (uint64_t)s->bit_ns * s->tx_frame_dl + (uint64_t)s->bit_ns * s->tx_frame_stop_half / 2;
}

/* LASECSIMUL_UART_TRACE=1: every bit-time change and every frame of UART0 (on stderr). */
static bool uart_trace(const ESP32UARTState *s)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *v = getenv("LASECSIMUL_UART_TRACE");
        enabled = v && *v && v[0] != '0';
    }
    return enabled && s->iomem.addr == 0x3ff40000;
}

/* The next byte leaves the FIFO for the shifter at `at`, as on the chip. */
static void uart_start_frame(ESP32UARTState *s, uint64_t at)
{
    if (uart_trace(s))
        fprintf(stderr, "[UART] frame at=%" PRIu64 " now=%" PRIu64 " bit_ns=%u data=%u parity=%u stop_half=%u dl=%u "
                "queued=%u\n", at, getQemu_ns(), s->bit_ns, uart_data_bits(s), uart_parity_bits(s),
                uart_stop_half_bits(s), uart_dl_bits(s), fifo8_num_used(&s->tx_fifo));
    fifo8_pop(&s->tx_fifo);
    s->tx_in_flight = true;
    s->tx_frame_data = uart_data_bits(s);
    s->tx_frame_parity = uart_parity_bits(s);
    s->tx_frame_stop_half = uart_stop_half_bits(s);
    s->tx_frame_dl = uart_dl_bits(s);
    s->tx_frame_start_ns = at;
    s->tx_frame_end_ns = at + (uint64_t)s->bit_ns * (1 + s->tx_frame_data + s->tx_frame_parity) + uart_stop_ns(s);
    timer_mod_ns(&s->tx_timer, s->tx_frame_end_ns);
}

/* The break: with CONF0 TXD_BRK on, once the FIFO is empty the transmitter holds the line at 0 for TX_BRK_NUM
 * bits, then raises TX_BRK_DONE (ESP-IDF uart_write_bytes_with_break() waits for it, and its ISR turns TXD_BRK
 * off). The Core does the same at the same instant (usartStartBreak). */
static void uart_start_break(ESP32UARTState *s, uint64_t at)
{
    s->tx_in_flight = true;
    s->tx_break = true;
    s->tx_frame_start_ns = at;
    s->tx_frame_end_ns = at + (uint64_t)s->bit_ns * FIELD_EX32(s->reg[R_UART_IDLE_CONF], UART_IDLE_CONF, TX_BRK_NUM);
    timer_mod_ns(&s->tx_timer, s->tx_frame_end_ns);
}

/* UART_STATUS.ST_UTX_OUT: 0 idle, 1 start bit, 2..9 data bits, 10 parity, 11/12 the stop bits, 13/14 DL. The
 * TRM lists no state for the break; it is not idle (uart_ll_is_tx_idle), so 15. */
static uint32_t uart_tx_state(const ESP32UARTState *s)
{
    if (!s->tx_in_flight || !s->bit_ns) return 0;
    if (s->tx_break) return 15;
    const uint64_t now = getQemu_ns();
    const uint64_t t = now > s->tx_frame_start_ns ? now - s->tx_frame_start_ns : 0;
    const uint64_t bit = t / s->bit_ns;
    const unsigned data = s->tx_frame_data;
    if (bit == 0) return 1;
    if (bit <= data) return 1 + bit;
    if (s->tx_frame_parity && bit == data + 1) return 10;
    const uint64_t stop = t - (uint64_t)s->bit_ns * (1 + data + s->tx_frame_parity);
    if (stop < s->bit_ns) return 11;
    const uint64_t stop_ns = (uint64_t)s->bit_ns * s->tx_frame_stop_half / 2;
    if (stop < stop_ns) return 12;
    return stop - stop_ns < s->bit_ns ? 13 : 14;
}

static uint64_t uart_read(void *opaque, hwaddr addr, unsigned int size)
{
    ESP32UARTState *s = ESP32_UART(opaque);
    uint64_t r = 0;

    switch (addr) {
    case A_UART_FIFO:
        if (fifo8_num_used(&s->rx_fifo) == 0) {
            r = 0xEE;
            error_report("esp_uart: read UART FIFO while it is empty");
        } else {
            r = fifo8_pop(&s->rx_fifo);
            esp32_uart_update_irq(s);
            qemu_chr_fe_accept_input(&s->chr);
        }
        break;

    case A_UART_STATUS:
        r = FIELD_DP32(r, UART_STATUS, RXFIFO_CNT, fifo8_num_used(&s->rx_fifo));
        r = FIELD_DP32(r, UART_STATUS, TXFIFO_CNT, fifo8_num_used(&s->tx_fifo));
        r = FIELD_DP32(r, UART_STATUS, ST_UTX_OUT, uart_tx_state(s));
        break;

    case A_UART_LOWPULSE:
    case A_UART_HIGHPULSE:
        r = 337;  /* FIXME: this should depend on the APB frequency */
        break;
    case A_UART_MEM_CONF:
        r = FIELD_DP32(r, UART_MEM_CONF, RX_SIZE, (unsigned char)(UART_FIFO_LENGTH/128));
        r = FIELD_DP32(r, UART_MEM_CONF, TX_SIZE,  (unsigned char)(UART_FIFO_LENGTH/128));
        break;
    case A_UART_MEM_RX_STATUS: {
        uint32_t fifo_size = fifo8_num_used(&s->rx_fifo);
        /* The software only cares about the differene between WR_ADDR and RD_ADDR;
         * to keep things simpler, set RD_ADDR to 0 and WR_ADDR to the number of bytes
         * in the FIFO. 128 is a special case — write and read pointers should be
         * the same in this case.
         */
        r = FIELD_DP32(0, UART_MEM_RX_STATUS, WR_ADDR, (fifo_size == 128) ? 0 : fifo_size);
        }
        break;
    case A_UART_DATE:
        r = 0x15122500;
        break;
    default:
        r = s->reg[addr / 4];
        break;
    }

    return r;
}

//static unsigned int uart_calc_baud(ESP32UARTState *s)
//{
//    unsigned clkdiv = (FIELD_EX32(s->reg[R_UART_CLKDIV], UART_CLKDIV, CLKDIV) << 4) +
//                          FIELD_EX32(s->reg[R_UART_CLKDIV], UART_CLKDIV, CLKDIV_FRAG);
//    unsigned baud_rate = 115200;
//    if (clkdiv != 0) {
//        /* FIXME: this should depend on the APB frequency */
//        if(FIELD_EX32(s->reg[R_UART_CONF0], UART_CONF0, TICK_REF_ALWAYS_ON)){
//            baud_rate = (unsigned) ((80000000ULL << 4) / clkdiv);
//        }
//        else{
//            baud_rate = (unsigned) ((1000000ULL << 4) / clkdiv); //REF_TICK
//        }
//    }
//    return baud_rate;
//}

/* The baud rate for CLKDIV and the clock CONF0.TICK_REF_ALWAYS_ON selects (APB or REF_TICK). */
static uint32_t uart_baud(uint32_t clkdiv, bool use_apb)
{
    uint32_t baud_rate = 115273;
    uint32_t freq = use_apb ? esp32_soc_get_apb_freq() : 1000000;
    if( freq == 0 ) freq = 40000001;
    if( clkdiv ) baud_rate = (freq << 4) / clkdiv;
    return baud_rate;
}


/* Diagnostic-only UART0 TX mirror. In esp32-simul the UART is owned by the Core arena, so a
 * standalone QEMU run (no Core attached) has no visible console. Setting
 * LASECSIMUL_UART0_MIRROR=<file> appends every byte accepted into UART0's TX FIFO to that file.
 * Unset (the default) this is a single cached pointer test per byte and changes nothing. */
static void uart_mirror_tx(ESP32UARTState *s, uint8_t byte)
{
    static FILE *mirror;
    static bool resolved;
    if (s->iomem.addr != 0x3ff40000) return;   /* ESP32 UART0 */
    if (!resolved) {
        const char *path = getenv("LASECSIMUL_UART0_MIRROR");
        resolved = true;
        mirror = (path && *path) ? fopen(path, "ab") : NULL;
    }
    if (mirror) {
        fputc(byte, mirror);
        if (byte == 0x0a) fflush(mirror);
    }
}

static void uart_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size )
{
    ESP32UARTState *s = ESP32_UART(opaque);

    switch (addr) {
    case A_UART_FIFO:
        if (fifo8_num_free(&s->tx_fifo) == 0) {
            error_report("esp_uart: write to UART FIFO while it is full");
        } else {
            /* The Core first, at this store's instant: from a guest store it may replay (vNext-B
             * backpressure), so nothing changes here before it. */
            const uint64_t now = getQemu_ns();
            writeReg( s->iomem.addr, (uint8_t) value );
            fifo8_push( &s->tx_fifo, value );
            uart_mirror_tx( s, (uint8_t) value );
            if( !s->tx_in_flight ) uart_start_frame( s, now );
        }
        break;

    case A_UART_INT_CLR:
        s->reg[R_UART_INT_ST] &= ~((uint32_t) value);
        /* The latched receive errors (esp32_uart_vnext_rx_byte) and TX_BRK_DONE */
        s->reg[R_UART_INT_RAW] &= ~((uint32_t) value & (R_UART_INT_RAW_PARITY_ERR_MASK | R_UART_INT_RAW_FRM_ERR_MASK |
                                                        R_UART_INT_RAW_RXFIFO_OVF_MASK | R_UART_INT_RAW_BRK_DET_MASK |
                                                        R_UART_INT_RAW_TX_BRK_DONE_MASK));
        s->reg[addr / 4] = value;
        if (value & R_UART_INT_CLR_RXFIFO_TOUT_MASK) {
            s->rxfifo_tout = false;
        }
        if (value & R_UART_INT_CLR_TX_DONE_MASK) {
            s->tx_done = false;
        }
        break;

    case A_UART_INT_ENA: s->reg[addr / 4] = value; break;
    case A_UART_CLKDIV: {
        const uint32_t clkdiv = ((value & 0x000FFFFF) << 4) | ((value & 0x00F00000) >> 20);
        const uint32_t baud_rate = uart_baud( clkdiv, s->use_apb );
        const uint32_t bit_ns = 1e9 / baud_rate;
        if (uart_trace(s))
            fprintf(stderr, "[UART] clkdiv=%u apb=%u use_apb=%u bit_ns=%u now=%" PRIu64 "\n", clkdiv,
                    esp32_soc_get_apb_freq(), s->use_apb, bit_ns, getQemu_ns());
        /* The Core takes the bit time in ns, and the divider itself (0xF10) to follow an APB change the
         * way esp32_uart_apb_changed does here. First: it may replay this store. */
        if( bit_ns != s->bit_ns ) writeReg( s->iomem.addr + A_UART_CLKDIV, bit_ns );
        if( clkdiv != s->clkdiv ) writeReg( s->iomem.addr + 0xF10, clkdiv );
        s->reg[addr / 4] = value;
        s->clkdiv = clkdiv;
        s->baud_rate = baud_rate;
        s->bit_ns = bit_ns;
        break;
    }
    case A_UART_AUTOBAUD:
        /* If autobaud is enabled, pretend that sufficient number of edges on the RXD line
         * have been received instantly. Autobaud is only used in the ROM bootloader,
         * and it doesn't care if the result is ready immediately.
         */
        if( FIELD_EX32(value, UART_AUTOBAUD, EN) ) s->reg[R_UART_RXD_CNT] = 0x3FF;
        else                                       s->reg[R_UART_RXD_CNT] = 0;
        s->reg[addr / 4] = value;
        break;

    case A_UART_INT_RAW:
    case A_UART_INT_ST:
    case A_UART_STATUS: /* no-op */ break;
    case A_UART_CONF0: {
        const uint8_t use_apb = (value & 1<<27)? 1 : 0;
        const uint32_t baud_rate = uart_baud( s->clkdiv, use_apb );
        const uint32_t bit_ns = 1e9 / baud_rate;
        /* The Core first (data and stop bits from the next frame on, the TXFIFO_RST/RXFIFO_RST pulses, the
         * bit time if TICK_REF_ALWAYS_ON changed the clock): it may replay this store. */
        writeReg( s->iomem.addr + A_UART_CONF0, value );
        if( bit_ns != s->bit_ns ) writeReg( s->iomem.addr + A_UART_CLKDIV, bit_ns );
        const bool brk_on = (value & (1u << 8)) && !(s->reg[addr / 4] & (1u << 8));
        s->reg[addr / 4] = value;
        s->use_apb = use_apb;
        s->baud_rate = baud_rate;
        s->bit_ns = bit_ns;
        /* TXFIFO_RST empties the FIFO; the byte already in the shifter goes on, as in the Core. */
        if( value & (1u << 18) ) fifo8_reset( &s->tx_fifo );
        /* TXD_BRK turned on with nothing left to send: the break starts now (in the Core too). */
        if( brk_on && !s->tx_in_flight && !fifo8_num_used( &s->tx_fifo ) ) uart_start_break( s, getQemu_ns() );
        break;
    }
    case A_UART_IDLE_CONF:
        /* TX_BRK_NUM: the next break's length, in the Core too. First: it may replay this store. */
        if( (uint32_t) value != s->reg[addr / 4] ) writeReg( s->iomem.addr + A_UART_IDLE_CONF, value );
        s->reg[addr / 4] = value;
        break;
    case A_UART_RS485_CONF:
        /* DL0_EN/DL1_EN lengthen the stop from the next frame on, in the Core too. First: it may replay this store. */
        if( (uint32_t) value != s->reg[addr / 4] ) writeReg( s->iomem.addr + A_UART_RS485_CONF, value );
        s->reg[addr / 4] = value;
        break;
    case A_UART_CONF1:
        s->reg[addr / 4] = value;
        s->tx_empty_threshold = FIELD_EX32(s->reg[R_UART_CONF1], UART_CONF1, TXFIFO_EMPTY_THRD);
        s->rx_full_threshold = FIELD_EX32(s->reg[R_UART_CONF1], UART_CONF1, RXFIFO_FULL_THRD);
        /* On the ESP32, rx_tout_thres is in units of (bit_time * 8).
         * Note this is different on later chips.
         */
        s->rx_tout_thres = 8 * FIELD_EX32(s->reg[R_UART_CONF1], UART_CONF1, TOUT_THRD);
        s->rx_tout_ena = FIELD_EX32(s->reg[R_UART_CONF1], UART_CONF1, TOUT_EN) != 0;
        esp32_uart_set_rx_timeout(s);
        esp32_uart_update_irq(s);
        break;

    default:
        if (addr > sizeof(s->reg)) {
            error_report("esp_uart: write to addr=0x%x out of bounds\n", (uint32_t) addr);
        } else {
            s->reg[addr / 4] = value;
        }
        break;
    }
    esp32_uart_update_irq(s);
}

void uart_receive(void *opaque, const uint8_t *buf, int size)
{
    ESP32UARTState *s = ESP32_UART(opaque);

    if (size == 0) {
        return;
    }

    /* If we can receive anything: cancel any pending RX timeout timer,
     * and clear the receive timeout flag.
     */
    if (fifo8_num_free(&s->rx_fifo) > 0) {
        timer_del(&s->rx_timeout_timer);
        s->rxfifo_tout = false;
    }

    /* Move the data into the FIFO */
    for (int i = 0; i < size && fifo8_num_free(&s->rx_fifo) > 0; i++) {
        fifo8_push(&s->rx_fifo, buf[i]);
    }

    /* Receive throttling: some applications (in particular the ESP32 ROM bootloader)
     * may work incorrectly if the data comes in much faster than what UART baud rate
     * would allow. This code adds a delay every UART_FIFO_LENGTH bytes, to make the
     * average data rate match the configured baud rate.
     * This doesn't need to be very precise, so only add the delay if the FIFO is full
     * (which most likely means that more data will come).
     */
    if (fifo8_is_full(&s->rx_fifo)) {
        s->throttle_rx = true;
        const int bits_per_symbol = 10;
        int64_t throttle_time_ns = (int64_t) UART_FIFO_LENGTH * bits_per_symbol * NANOSECONDS_PER_SECOND / s->baud_rate;
        timer_mod_ns(&s->throttle_timer,
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                     throttle_time_ns);
    }
    printf("uart_receive");
    esp32_uart_set_rx_timeout(s);
    esp32_uart_update_irq(s);
}

/* APB_CLK changed (esp32_clk_update): a UART on APB (TICK_REF_ALWAYS_ON) runs at the new rate from the next
 * frame, as on the chip -- ESP-IDF and Arduino set the divider again themselves when they mean to keep the
 * baud rate. The Core's adapter computes the same bit time from the divider (0xF10) and the APB it is told. */
void esp32_uart_apb_changed(void)
{
    for (unsigned i = 0; i < 3; ++i) {
        ESP32UARTState *s = vnext_uart_instances[i];
        if (!s || !s->use_apb) continue;
        s->baud_rate = uart_baud(s->clkdiv, true);
        s->bit_ns = 1e9 / s->baud_rate;
    }
}

/* The byte goes to the FIFO even with a parity or frame error, as on the ESP32 (it has no ERR_WR_MASK); the
 * errors latch PARITY_ERR, FRM_ERR and BRK_DET until INT_CLR. A full FIFO drops it with RXFIFO_OVF. */
void esp32_uart_vnext_rx_byte(uint32_t uart_index, uint8_t byte, uint8_t errors)
{
    if (uart_index >= 3 || !vnext_uart_instances[uart_index]) return;
    ESP32UARTState *s = vnext_uart_instances[uart_index];
    uint32_t raw = s->reg[R_UART_INT_RAW];
    if (errors & ESP32_UART_RX_PARITY_ERR) raw = FIELD_DP32(raw, UART_INT_RAW, PARITY_ERR, 1);
    if (errors & ESP32_UART_RX_FRAME_ERR) raw = FIELD_DP32(raw, UART_INT_RAW, FRM_ERR, 1);
    if (errors & ESP32_UART_RX_BREAK) raw = FIELD_DP32(raw, UART_INT_RAW, BRK_DET, 1);
    if (fifo8_num_free(&s->rx_fifo) == 0) raw = FIELD_DP32(raw, UART_INT_RAW, RXFIFO_OVF, 1);
    s->reg[R_UART_INT_RAW] = raw;
    if (fifo8_num_free(&s->rx_fifo) == 0) {
        esp32_uart_update_irq(s);
        return;
    }
    fifo8_push(&s->rx_fifo, byte);
    esp32_uart_set_rx_timeout(s);
    esp32_uart_update_irq(s);
}

int uart_can_receive(void *opaque)
{
    ESP32UARTState *s = ESP32_UART(opaque);
    if (s->throttle_rx) {
        return 0;
    }
    return fifo8_num_free(&s->rx_fifo);
}

static void uart_tx_timer_cb(void* opaque)
{
    ESP32UARTState *s = ESP32_UART(opaque);

    /* The frame in the shifter ended: the next byte starts at that very instant, back to back as the
     * Core sends it; with none, the transmitter is done (TX_DONE), and with TXD_BRK the break follows. */
    if (uart_trace(s))
        fprintf(stderr, "[UART] end in_flight=%d break=%d end=%" PRIu64 " now=%" PRIu64 " queued=%u\n", s->tx_in_flight,
                s->tx_break, s->tx_frame_end_ns, getQemu_ns(), fifo8_num_used(&s->tx_fifo));
    if( !s->tx_in_flight ) return;
    s->tx_in_flight = false;
    if( s->tx_break ) {
        s->tx_break = false;
        s->reg[R_UART_INT_RAW] = FIELD_DP32(s->reg[R_UART_INT_RAW], UART_INT_RAW, TX_BRK_DONE, 1);
        if( fifo8_num_used( &s->tx_fifo ) ) uart_start_frame( s, s->tx_frame_end_ns );
    } else if( fifo8_num_used( &s->tx_fifo ) ) {
        uart_start_frame( s, s->tx_frame_end_ns );
    } else {
        s->tx_done = true;
        if( s->reg[R_UART_CONF0] & (1u << 8) ) uart_start_break( s, s->tx_frame_end_ns );
    }
    esp32_uart_update_irq(s);
}

static void uart_throttle_timer_cb(void* opaque)
{
    ESP32UARTState *s = ESP32_UART(opaque);
    s->throttle_rx = false;
    qemu_chr_fe_accept_input(&s->chr);
}

static void uart_rx_timeout_timer_cb(void* opaque)
{
    ESP32UARTState *s = ESP32_UART(opaque);
    s->rxfifo_tout = true;
    esp32_uart_update_irq(s);
}

static void esp32_uart_reset(DeviceState *dev)
{
    ESP32UARTState *s = ESP32_UART(dev);

    memset(s->reg, 0, sizeof(s->reg));
    s->reg[R_UART_RXD_CNT] = 0;
    s->reg[R_UART_INT_ST] = 0;
    s->reg[R_UART_INT_RAW] = 0;
    s->reg[R_UART_INT_ENA] = 0;
    s->reg[R_UART_AUTOBAUD] = 0;
    /* Default baud rate divider after reset */
    s->reg[R_UART_CLKDIV] = FIELD_DP32(0, UART_CLKDIV, CLKDIV, 0x2B6);
    /* The chip's CONF0 reset: TICK_REF_ALWAYS_ON, one stop bit, 8 data bits (the frames sent before the
     * first CONF0 write, as in the Core). */
    s->reg[R_UART_CONF0] = 0x0800001C;
    /* IDLE_CONF reset: RX_IDLE_THRHD 0x100, TX_IDLE_NUM 0x100, TX_BRK_NUM 10 (the Core's usart too) */
    s->reg[R_UART_IDLE_CONF] = 0x00A40100;

    s->use_apb = 1;
    s->clkdiv = 11104;
    s->baud_rate = 115273;
    s->bit_ns = 8680; /* the Core's USART after its reset (115200 baud), until a CLKDIV changes it */
    fifo8_reset(&s->tx_fifo);
    fifo8_reset(&s->rx_fifo);
    if (s->tx_watch_handle) {
        g_source_remove(s->tx_watch_handle);
        s->tx_watch_handle = 0;
    }
    /* [FIX] achado 2026-07-27 -- causa raiz do crash pre-existente e nao relacionado
     * "ERROR:../util/fifo8.c:62:fifo8_pop: assertion failed: (fifo->num > 0)" ja documentado desde
     * .spec 32.5.8/32.5.12/32.5.16 como "bug generico do QEMU, nao deste fork" -- na verdade E deste
     * fork: se um byte esta em transito (tx_timer armado) no momento de um reset, o timer
     * permanecia agendado (nunca cancelado aqui, ao contrario de throttle_timer alguns bytes
     * abaixo) e disparava DEPOIS do reset, chamando uart_tx_timer_cb() -> fifo8_pop(&s->tx_fifo) na
     * fifo que fifo8_reset() acabou de esvaziar -- violando a invariante que fifo8_pop() assume.
     * Corrigido cancelando tx_timer aqui tambem, mesmo padrao ja usado pra throttle_timer. */
    timer_del(&s->tx_timer);
    s->tx_in_flight = false;
    s->tx_break = false;
    s->tx_done = false;
    timer_del(&s->throttle_timer);
    s->throttle_rx = false;
    s->rx_tout_ena = false;
    s->tx_empty_threshold = 0;
    s->rx_full_threshold = 0;
    s->rx_tout_thres = 0;
    qemu_irq_lower(s->irq);
}

extern GMainContext *g_main_context_default_l;

//static int uart_num = 0;
static void esp32_uart_realize(DeviceState *dev, Error **errp)
{
    //ESP32UARTState *s = ESP32_UART(dev);
    //s->id = uart_num++;
    //qemu_chr_fe_set_handlers(&s->chr, uart_can_receive, uart_receive,
    //                         NULL, NULL, s, g_main_context_default_l, true);
}


static void esp32_uart_init(Object *obj)
{
    ESP32UARTState *s = ESP32_UART(obj);
    if (vnext_uart_instance_count < 3)
        vnext_uart_instances[vnext_uart_instance_count++] = s;
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    ESP32UARTClass *class = ESP32_UART_GET_CLASS(obj);

    s->uart_ops = (MemoryRegionOps) {
        .read =  class->uart_read,
        .write = class->uart_write,
        .endianness = DEVICE_LITTLE_ENDIAN,
    };

    memory_region_init_io(&s->iomem, obj, &s->uart_ops, s,
                          TYPE_ESP32_UART, UART_REG_CNT * sizeof(uint32_t));
    /* E118-AUDIT-2 (EVIDENCE.md, 2026-09-05): the writeReg() of a FIFO, CLKDIV or CONF0 store may replay
     * it under vNext-B backpressure (cpu_stop_current() + cpu_loop_exit_restore() from within this
     * device's own .write callback). That siglongjmp skips softmmu/memory.c's normal-return clear of
     * mem_reentrancy_guard.engaged_in_io, permanently wedging every later access to this UART with
     * "Blocked re-entrant IO". Same reasoning as hw/i2c/esp32_i2c.c's matching comment: safe to disable
     * because this retry path never drops the BQL. */
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    fifo8_create(&s->tx_fifo, UART_FIFO_LENGTH);
    fifo8_create(&s->rx_fifo, UART_FIFO_LENGTH);
    timer_init_ns(&s->throttle_timer, QEMU_CLOCK_VIRTUAL, uart_throttle_timer_cb, s);
    timer_init_ns(&s->rx_timeout_timer, QEMU_CLOCK_VIRTUAL, uart_rx_timeout_timer_cb, s);
    timer_init_ns( &s->tx_timer, QEMU_CLOCK_VIRTUAL, uart_tx_timer_cb, s);
}


static Property esp32_uart_properties[] = {
    DEFINE_PROP_CHR("chardev", ESP32UARTState, chr),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_uart_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ESP32UARTClass *class = ESP32_UART_CLASS(klass);

    /* Populate the virtual attributes and methods here (if any) */
    class->uart_write = uart_write;
    class->uart_read = uart_read;

    dc->reset = esp32_uart_reset;
    dc->realize = esp32_uart_realize;
    device_class_set_props(dc, esp32_uart_properties);
}

static const TypeInfo esp32_uart_info = {
    .name = TYPE_ESP32_UART,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32UARTState),
    .instance_init = esp32_uart_init,
    .class_init = esp32_uart_class_init,
    .class_size = sizeof(ESP32UARTClass)
};

static void esp32_uart_register_types(void)
{
    type_register_static(&esp32_uart_info);
}

type_init(esp32_uart_register_types)
