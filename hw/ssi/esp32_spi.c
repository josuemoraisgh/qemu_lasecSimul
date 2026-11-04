/*
 * ESP32 SPI controller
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
#include "sysemu/sysemu.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/esp32_spi.h"
#include "hw/misc/esp32_flash_enc.h"
#include "hw/xtensa/esp32_clk.h"
#include "exec/address-spaces.h"
#include "qemu/bswap.h"

#include "../softmmu/simuliface.h"
#include "../softmmu/vnext_b.h"

enum {
    CMD_RES = 0xab,
    CMD_DP = 0xb9,
    CMD_CE = 0x60,
    CMD_BE = 0xD8,
    CMD_SE = 0x20,
    CMD_PP = 0x02,
    CMD_WRSR = 0x1,
    CMD_RDSR = 0x5,
    CMD_RDID = 0x9f,
    CMD_WRDI = 0x4,
    CMD_WREN = 0x6,
    CMD_READ = 0x03,
};


#define ESP32_SPI_REG_SIZE    0x1000

static void esp32_spi_do_command(Esp32SpiState* state, uint32_t cmd_reg);

/* Byte `index` of the MOSI data held in W0..W15, as the controller shifts it out (ESP32 TRM, SPI):
 * the buffer is byte-addressed, low byte of each word first (SPI_USER.WR_BYTE_ORDER = 0) or high
 * byte first (= 1), each byte MSB first (SPI_CTRL.WR_BIT_ORDER = 0) or LSB first (= 1). The Core's
 * SPI engine always shifts MSB first, so an LSB-first byte is mirrored here. Sending
 * data_reg[index] -- a whole word per byte, past W15 from the 17th byte on -- put the low byte of
 * the wrong word on the wire: a PCD8544 driven by hardware SPI showed garbage. */
static uint8_t esp32_spi_mirror_byte( uint8_t byte )
{
    uint8_t mirrored = 0;
    for( int bit = 0; bit < 8; ++bit ) if( byte & (1u << bit) ) mirrored |= 0x80u >> bit;
    return mirrored;
}

static uint8_t esp32_spi_tx_byte( Esp32SpiState* s, uint32_t index )
{
    const uint32_t word = s->data_reg[(index / 4) % ESP32_SPI_BUF_WORDS];
    const unsigned lane = index % 4;
    const bool big_endian = FIELD_EX32(s->user_reg, SPI_USER, WR_BYTE_ORDER);
    uint8_t byte = (uint8_t)(word >> (8 * (big_endian ? 3 - lane : lane)));
    if( FIELD_EX32(s->ctrl_reg, SPI_CTRL, WR_BIT_ORDER) ) byte = esp32_spi_mirror_byte(byte);
    return byte;
}

/* Phases of a USR transaction on HSPI/VSPI (ESP32 TRM, SPI): command, address, dummy, then the data --
 * MOSI and MISO together (full duplex, SPI_USER.DOUTDIN) or MOSI then MISO (half duplex). */
enum { ESP32_SPI_PH_CMD, ESP32_SPI_PH_ADDR, ESP32_SPI_PH_DUMMY, ESP32_SPI_PH_DATA, ESP32_SPI_PH_DIN,
       ESP32_SPI_PH_DONE };

/* lldesc_t addresses are 20-bit offsets on the data bus (ESP-IDF spi_dma_ll_*_start: addr & 0xFFFFF). */
#define ESP32_SPI_DMA_BUS 0x3FF00000u

static Esp32SpiState *esp32_spi_by_number[4];

static void esp32_spi_update_irq( Esp32SpiState* s )
{
    /* SPI_SLAVE: the done bits [4:0] (TRANS_DONE 4) with their enables [9:5] (TRANS_INTEN 9). */
    qemu_set_irq( s->irq, (s->slave_reg & (s->slave_reg >> 5) & 0x1Fu) != 0 );
    qemu_set_irq( s->dma_irq, (s->dma_int_raw_reg & s->dma_int_ena_reg) != 0 );
}

static int64_t esp32_spi_bits_ns( Esp32SpiState* s, uint64_t bits )
{
    return (int64_t)((bits * s->period_ps + 500) / 1000);
}

/* lldesc_t (ESP-IDF rom/lldesc.h): word 0 = size [11:0], length [23:12], eof 30, owner 31 (1 = the DMA);
 * word 1 = buffer; word 2 = next descriptor. */
static bool esp32_spi_desc_read( uint32_t addr, uint32_t w[3] )
{
    if( address_space_read( &address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, w, 12 ) != MEMTX_OK ) return false;
    for( int i = 0; i < 3; ++i ) w[i] = le32_to_cpu( w[i] );
    return true;
}

/* The next MOSI data byte from the outlink chain: each descriptor gives `length` bytes, up to the one
 * with eof. A descriptor the DMA does not own stops the chain (OUTLINK_DSCR_ERROR). */
static uint8_t esp32_spi_dma_out_byte( Esp32SpiState* s )
{
    while( !s->outDone && s->outOff >= s->outLen ) {
        uint32_t w[3];
        if( s->outEof || !s->outNext ) { s->outDone = true; break; }
        if( !esp32_spi_desc_read( s->outNext, w ) || !(w[0] >> 31) ) {
            s->dma_int_raw_reg |= BIT(1);
            s->outDone = true;
            break;
        }
        s->outDesc = s->outNext;
        s->outBuf = w[1];
        s->outLen = (w[0] >> 12) & 0xFFFu;
        s->outOff = 0;
        s->outEof = (w[0] >> 30) & 1u;
        s->outNext = w[2];
    }
    uint8_t byte = 0;
    if( s->outDone ) return byte;
    address_space_read( &address_space_memory, s->outBuf + s->outOff, MEMTXATTRS_UNSPECIFIED, &byte, 1 );
    s->outOff++;
    return byte;
}

/* Hand a filled inlink descriptor back to the CPU: length, eof, owner 0. */
static void esp32_spi_desc_close( uint32_t addr, uint32_t length, bool eof )
{
    uint32_t w[3];
    if( !esp32_spi_desc_read( addr, w ) ) return;
    const uint32_t word = cpu_to_le32( (w[0] & 0xFFFu) | ((length & 0xFFFu) << 12) | (eof ? BIT(30) : 0) );
    address_space_write( &address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, &word, 4 );
}

/* Received byte `index` of the transaction into the inlink chain (each descriptor holds `size` bytes). */
static void esp32_spi_dma_in_byte( Esp32SpiState* s, uint32_t index, uint8_t byte )
{
    while( !s->inDone && index >= s->inBase + s->inSize ) {
        uint32_t w[3];
        const uint32_t end = s->inBase + s->inSize;
        if( s->inDesc ) esp32_spi_desc_close( s->inDesc, s->inSize, false );
        if( !s->inNext || !esp32_spi_desc_read( s->inNext, w ) || !(w[0] >> 31) ) {
            s->dma_int_raw_reg |= BIT(2); /* INLINK_DSCR_ERROR */
            s->inDone = true;
            break;
        }
        s->inDesc = s->inNext;
        s->inBuf = w[1];
        s->inSize = w[0] & 0xFFFu;
        s->inNext = w[2];
        s->inBase = end;
        s->inFill = 0;
    }
    if( s->inDone ) return;
    address_space_write( &address_space_memory, s->inBuf + (index - s->inBase), MEMTXATTRS_UNSPECIFIED, &byte, 1 );
    s->inFill = MAX( s->inFill, index - s->inBase + 1 );
}

/* MOSI data byte `index`: from W0-W15 (W8 on with MOSI_HIGHPART) or from the outlink DMA. */
static uint8_t esp32_spi_data_byte( Esp32SpiState* s, uint32_t index )
{
    if( !s->dmaOut ) return esp32_spi_tx_byte( s, index + (FIELD_EX32(s->user_reg, SPI_USER, MOSI_HIGHPART) ? 32 : 0) );
    uint8_t byte = esp32_spi_dma_out_byte( s );
    if( FIELD_EX32(s->ctrl_reg, SPI_CTRL, WR_BIT_ORDER) ) byte = esp32_spi_mirror_byte(byte);
    return byte;
}

static void esp32_spi_set_phase( Esp32SpiState* s, int ph )
{
    s->ph = ph;
    s->phPos = 0;
    switch( ph ) {
    case ESP32_SPI_PH_CMD:
        s->phBits = FIELD_EX32(s->user_reg, SPI_USER, COMMAND) ? FIELD_EX32(s->user2_reg, SPI_USER2, COMMAND_BITLEN) + 1 : 0;
        break;
    case ESP32_SPI_PH_ADDR:
        s->phBits = FIELD_EX32(s->user_reg, SPI_USER, ADDR) ? FIELD_EX32(s->user1_reg, SPI_USER1, ADDR_BITLEN) + 1 : 0;
        break;
    case ESP32_SPI_PH_DUMMY:
        s->phBits = FIELD_EX32(s->user_reg, SPI_USER, DUMMY) ? FIELD_EX32(s->user1_reg, SPI_USER1, DUMMY_CYCLELEN) + 1 : 0;
        break;
    case ESP32_SPI_PH_DATA:
        s->phBits = s->fullDuplex ? MAX( s->doutBits, s->dinBits ) : s->doutBits;
        break;
    case ESP32_SPI_PH_DIN:
        s->phBits = s->fullDuplex ? 0 : s->dinBits;
        break;
    default:
        s->phBits = 0;
        break;
    }
}

/* The next piece of the transaction, up to 8 bits of one phase, as mirrored to the Core (adapter SPI
 * engine): [7:0] the MOSI bits, the first one in bit 7; bit 8 sample MISO; [11:9] 8 - bits; bit 13 no
 * clock (dummy with USR_DUMMY_IDLE); bit 14 CPHA = CK_OUT_EDGE xor CK_IDLE_EDGE; [31:16] where the
 * received byte goes. Command and address go out byte by byte in SPI_CTRL.WR_BIT_ORDER: the command from
 * bit 7 of COMMAND_VALUE (or bit 0), the address from bit 31 of SPI_ADDR on into SLV_WR_STATUS. MOSI keeps
 * the level of the last bit it shifted out. Returns 0 at the end of the transaction. */
static int esp32_spi_next_chunk( Esp32SpiState* s, uint32_t* value )
{
    while( s->ph < ESP32_SPI_PH_DONE && s->phPos >= s->phBits ) esp32_spi_set_phase( s, s->ph + 1 );
    if( s->ph >= ESP32_SPI_PH_DONE ) return 0;
    const bool lsb = FIELD_EX32(s->ctrl_reg, SPI_CTRL, WR_BIT_ORDER);
    uint32_t n = MIN( 8u, s->phBits - s->phPos );
    bool capture = s->ph == ESP32_SPI_PH_DIN;
    int dataByte = -1;
    if( s->ph == ESP32_SPI_PH_DATA ) {
        if( s->phPos < s->doutBits ) {
            n = MIN( n, s->doutBits - s->phPos );
            dataByte = esp32_spi_data_byte( s, s->phPos / 8 );
        }
        if( s->fullDuplex && s->phPos < s->dinBits ) {
            n = MIN( n, s->dinBits - s->phPos );
            capture = true;
        }
    }
    uint32_t bits = 0;
    for( uint32_t i = 0; i < n; ++i ) {
        const uint32_t k = s->phPos + i;
        const uint32_t bit = lsb ? k % 8 : 7 - k % 8;
        int level = -1;
        if( s->ph == ESP32_SPI_PH_CMD ) {
            level = (FIELD_EX32(s->user2_reg, SPI_USER2, COMMAND_VALUE) >> (8 * (k / 8) + bit)) & 1;
        } else if( s->ph == ESP32_SPI_PH_ADDR ) {
            const uint64_t addr = ((uint64_t)s->addr_reg << 32) | s->slv_wr_status_reg;
            level = (addr >> (56 - 8 * (k / 8) + bit)) & 1;
        } else if( dataByte >= 0 ) {
            level = (dataByte >> (7 - k % 8)) & 1; /* esp32_spi_data_byte already put it in wire order */
        }
        if( level < 0 ) level = s->mosiHold & 1;
        else s->mosiHold = level ? 0xFFu : 0x00u;
        bits |= (uint32_t)level << (7 - i);
    }
    const bool noClock = s->ph == ESP32_SPI_PH_DUMMY && FIELD_EX32(s->user_reg, SPI_USER, DUMMY_IDLE);
    const bool cpha = FIELD_EX32(s->user_reg, SPI_USER, CK_OUT_EDGE) != FIELD_EX32(s->pin_reg, SPI_PIN, CK_IDLE_EDGE);
    *value = bits | (capture ? 0x100u : 0) | ((8u - n) << 9) | (noClock ? BIT(13) : 0) | (cpha ? BIT(14) : 0) |
             (capture ? (s->phPos / 8) << 16 : 0);
    s->phPos += n;
    s->wireBits += n;
    return n;
}

/* The transaction is over (CS already inactive): TRANS_DONE, the DMA descriptors and interrupts. */
static void esp32_spi_complete( Esp32SpiState* s )
{
    s->donePending = false;
    s->do_command = 0;
    if( s->dmaIn ) {
        if( s->inDesc ) esp32_spi_desc_close( s->inDesc, s->inFill, true );
        s->dma_in_suc_eof_des_addr = s->inDesc;
        s->dma_int_raw_reg |= BIT(3) | BIT(5); /* IN_DONE, IN_SUC_EOF */
    }
    if( s->dmaOut ) {
        s->dma_out_eof_des_addr = s->outDesc;
        s->dma_out_eof_bfr_des_addr = s->outBuf;
        s->dma_int_raw_reg |= BIT(6) | BIT(7) | BIT(8); /* OUT_DONE, OUT_EOF, OUT_TOTAL_EOF */
    }
    s->dmaIn = s->dmaOut = false;
    s->slave_reg |= R_SPI_SLAVE_TRANS_DONE_MASK;
    esp32_spi_update_irq( s );
}

/* End of the wire. The MISO bytes the Core sampled may still be on their way (C2A): hold the vCPUs at this
 * instant until they arrive -- the CPU sees the transaction done (CMD.USR, TRANS_DONE, the DMA buffer)
 * only with every byte in place, as on the chip. A hold that brought nothing more gives up on them. */
static void esp32_spi_finish( Esp32SpiState* s )
{
    if( s->dmaIn && s->rxDelivered < s->rxExpected ) {
        const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if( now != s->rxSyncNs || s->rxDelivered != s->rxSyncDelivered ) {
            s->donePending = true;
            s->rxSyncNs = now;
            s->rxSyncDelivered = s->rxDelivered;
            vnext_b_lockstep_hold_now();
            timer_mod_ns( &s->event_timer, now );
            return;
        }
    }
    esp32_spi_complete( s );
}

/* The wire goes out from the timer only: there a full lane is VNEXT_WOULD_BLOCK (the piece waits and goes
 * again), never a replayed guest store. */
static void esp32_spi_step( Esp32SpiState* s )
{
    const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if( !s->chunkReady && !s->wireDone ) {
        s->chunkReady = esp32_spi_next_chunk( s, &s->chunkValue ) != 0;
        s->wireDone = !s->chunkReady;
    }
    if( s->chunkReady ) {
        if( writeReg( s->iomem.addr+0x80, s->chunkValue ) == VNEXT_WOULD_BLOCK ) {
            timer_mod_ns( &s->event_timer, now + 1000 );
            return;
        }
        s->chunkReady = false;
        timer_mod_ns( &s->event_timer, MAX( now, s->wireStartNs + s->setupNs + esp32_spi_bits_ns( s, s->wireBits ) ) );
        return;
    }
    if( !s->holdDone ) {
        s->holdDone = true;
        if( FIELD_EX32(s->user_reg, SPI_USER, CS_HOLD) ) {
            /* CS_HOLD: CS stays active HOLD_TIME + 1 SCK cycles after the last bit (SPI_CTRL2 [7:4]). */
            timer_mod_ns( &s->event_timer, s->wireStartNs + s->setupNs +
                          esp32_spi_bits_ns( s, s->wireBits + ((s->ctrl2_reg >> 4) & 0xFu) + 1 ) );
            return;
        }
    }
    /* Real end of the transaction (HSPI/VSPI): CS0 goes inactive, the same automatic bracket the chip puts
     * around any USR command (see the start in esp32_spi_usr_start). */
    if( writeReg( s->iomem.addr+A_SPI_CMD, 0 ) == VNEXT_WOULD_BLOCK ) {
        timer_mod_ns( &s->event_timer, now + 1000 );
        return;
    }
    esp32_spi_finish( s );
}

/* vNext-B: a byte the Core sampled on MISO (adapter SPI engine), pushed through C2A at the buffer's
 * address -- [7:0] the bits (the first one in bit 7), bit 8 valid, [31:16] its place among the received
 * bytes. In W0-W15 (W8 on with SPI_USER.USR_MISO_HIGHPART, in RD_BYTE_ORDER) or through the inlink DMA,
 * in SPI_CTRL.RD_BIT_ORDER. */
void esp32_spi_vnext_rx( uint64_t address, uint64_t value )
{
    for( int n = 2; n < ARRAY_SIZE(esp32_spi_by_number); ++n ) {
        Esp32SpiState *s = esp32_spi_by_number[n];
        if( !s || address != s->iomem.addr + A_SPI_W0 ) continue;
        if( !(value & 0x100u) || s->rxDelivered >= s->rxExpected ) return;
        uint8_t byte = (uint8_t)value;
        if( FIELD_EX32(s->ctrl_reg, SPI_CTRL, RD_BIT_ORDER) ) byte = esp32_spi_mirror_byte(byte);
        const uint32_t index = (value >> 16) & 0xFFFFu;
        if( s->dmaIn ) {
            esp32_spi_dma_in_byte( s, index, byte );
        } else {
            const uint32_t pos = index + (FIELD_EX32(s->user_reg, SPI_USER, MISO_HIGHPART) ? 32 : 0);
            const unsigned lane = pos % 4;
            const unsigned shift = 8 * (FIELD_EX32(s->user_reg, SPI_USER, RD_BYTE_ORDER) ? 3 - lane : lane);
            uint32_t *word = &s->data_reg[(pos / 4) % ESP32_SPI_BUF_WORDS];
            *word = (*word & ~(0xFFu << shift)) | ((uint32_t)byte << shift);
        }
        s->rxDelivered++;
        if( s->donePending && s->rxDelivered >= s->rxExpected ) esp32_spi_complete( s );
        return;
    }
}

/* MISO bytes the Core has sampled by `now_ns`: received byte r ends 8 (r + 1) wire bits after the MISO
 * data starts, the last one with the data. */
static int esp32_spi_rx_due( Esp32SpiState* s, int64_t now_ns )
{
    const int64_t t = now_ns - s->wireStartNs - s->setupNs;
    if( s->rxExpected == 0 || s->period_ps == 0 || t <= 0 ) return 0;
    const uint64_t bits = (uint64_t)t * 1000u / s->period_ps;
    if( bits < s->rxStartBit ) return 0;
    const uint64_t in = bits - s->rxStartBit;
    const uint64_t done = in >= s->dinBits ? (s->dinBits + 7) / 8 : in / 8;
    return (int)MIN( done, (uint64_t)s->rxExpected );
}

static void esp32_spi_event( void* opaque ) // Timer event
{
    Esp32SpiState *s = ESP32_SPI(opaque);
    if( !s->do_command ) return;
    if( s->donePending ) esp32_spi_finish( s );
    else esp32_spi_step( s );
}

/* SPI_CLOCK_REG (TRM): with SPI_CLK_EQU_SYSCLK (bit 31, set at reset) the SCK is APB_CLK itself, else
 * APB_CLK / ((CLKDIV_PRE + 1) (CLKCNT_N + 1)) -- from the APB of this moment, as the divider on the chip. The
 * period in ps straight from the divider: in whole ns, 12.5 ns (80 MHz) became 12 and 37.5 ns (26.67 MHz) 37. */
static void esp32_spi_update_period( Esp32SpiState* s )
{
    const uint32_t value = s->clock_reg;
    const uint64_t divider = (value & 0x80000000u) ? 1 : (uint64_t)(((value >> 18) & 0x1FFFu) + 1) * (((value >> 12) & 0x3Fu) + 1);
    const uint64_t apb_freq = esp32_soc_get_apb_freq();
    if( apb_freq == 0 ) return; /* no SoC clock (never after the RTC reset, see esp32_rtc_cntl_reset) */
    s->period_ps = (divider * 1000000000000ull + apb_freq / 2) / apb_freq;
}

/* A USR command on HSPI/VSPI (number >= 2): CS active, the CS_SETUP time (SETUP_TIME + 1 SCK cycles,
 * SPI_CTRL2 [3:0]), then the phases piece by piece on the Core's pins at the SCK period. MOSI data comes
 * from the outlink DMA when SPI_DMA_OUT_LINK.START was set, MISO data goes to the inlink one with
 * SPI_DMA_IN_LINK.START; each START is used by one transaction. */
static void esp32_spi_usr_start( Esp32SpiState* s )
{
    /* The transaction is rebuilt from the registers on every attempt: the writeReg()s below may replay this
     * store (vNext-B backpressure), and only after them is anything changed that a replay would not rebuild
     * (do_command, the DMA START bits). */
    esp32_spi_update_period( s );
    s->fullDuplex = FIELD_EX32(s->user_reg, SPI_USER, DOUTDIN);
    s->doutBits = FIELD_EX32(s->user_reg, SPI_USER, MOSI) ? (s->mosi_dlen_reg & 0xFFFFFFu) + 1 : 0;
    s->dinBits = FIELD_EX32(s->user_reg, SPI_USER, MISO) ? (s->miso_dlen_reg & 0xFFFFFFu) + 1 : 0;
    uint32_t before = 0;
    for( int ph = ESP32_SPI_PH_CMD; ph <= ESP32_SPI_PH_DUMMY; ++ph ) {
        esp32_spi_set_phase( s, ph );
        before += s->phBits;
    }
    s->rxStartBit = before + (s->fullDuplex ? 0 : s->doutBits);
    /* Only the Core can sample MISO (vNext-B); without it the buffer keeps what was written. */
    s->rxExpected = vnext_b_active() ? (int)((s->dinBits + 7) / 8) : 0;
    s->rxDelivered = 0;
    s->rxSyncNs = -1;
    s->rxSyncDelivered = 0;
    s->donePending = false;
    s->holdDone = false;
    s->wireBits = 0;
    s->dmaOut = s->doutBits && (s->dma_out_link_reg & BIT(29));
    s->dmaIn = s->dinBits && (s->dma_in_link_reg & BIT(29));
    if( s->dmaOut ) {
        s->outNext = ESP32_SPI_DMA_BUS | (s->dma_out_link_reg & 0xFFFFFu);
        s->outDesc = s->outBuf = s->outLen = s->outOff = 0;
        s->outEof = s->outDone = false;
    }
    if( s->dmaIn ) {
        s->inNext = ESP32_SPI_DMA_BUS | (s->dma_in_link_reg & 0xFFFFFu);
        s->inDesc = s->inBuf = s->inSize = s->inBase = s->inFill = 0;
        s->inDone = false;
    }
    s->setupNs = FIELD_EX32(s->user_reg, SPI_USER, CS_SETUP) ? esp32_spi_bits_ns( s, (s->ctrl2_reg & 0xFu) + 1 ) : 0;
    s->wireStartNs = getQemu_ns();
    s->chunkReady = s->wireDone = false;
    esp32_spi_set_phase( s, ESP32_SPI_PH_CMD );
    /* On this vCPU's lane, in this order: the SCK period (the APB may have changed since SPI_CLOCK was
     * written, or it never was: the reset value runs at APB), CS0 going active -- the real start of the
     * transaction, the same automatic bracket the chip puts around any USR command (the end is in
     * esp32_spi_step()) -- and the first piece of the wire. The rest goes out from the timer. */
    if( s->period_ps != s->mirrored_period_ps ) {
        writeReg( s->iomem.addr+0x18, s->period_ps );
        s->mirrored_period_ps = s->period_ps;
    }
    writeReg( s->iomem.addr+A_SPI_CMD, 1 );
    if( !s->setupNs ) {
        s->wireDone = esp32_spi_next_chunk( s, &s->chunkValue ) == 0;
        if( !s->wireDone ) writeReg( s->iomem.addr+0x80, s->chunkValue );
    }
    s->do_command = R_SPI_CMD_USR_MASK;
    if( s->dmaOut ) s->dma_out_link_reg &= ~BIT(29); /* each START is used by one transaction */
    if( s->dmaIn ) s->dma_in_link_reg &= ~BIT(29);
    timer_mod_ns( &s->event_timer, s->wireStartNs + s->setupNs + esp32_spi_bits_ns( s, s->wireBits ) );
}

static void write_clk_reg( Esp32SpiState* s, uint64_t value )
{
    s->clock_reg = (uint32_t)value;
    esp32_spi_update_period( s );
    if( s->number < 2 || s->period_ps == s->mirrored_period_ps ) return;
    writeReg( s->iomem.addr+0x18, s->period_ps ); /* first: may replay this store (vNext-B) */
    s->mirrored_period_ps = s->period_ps;
}

static uint64_t esp32_spi_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32SpiState *s = ESP32_SPI(opaque);
    uint64_t r = 0;

    switch (addr) {
    case A_SPI_CMD:
        //if( s->number > 1 )
        r = s->do_command;
        break;
    case A_SPI_ADDR:      r = s->addr_reg; break;
    case A_SPI_CTRL:      r = s->ctrl_reg; break;
    case A_SPI_STATUS:    r = s->status_reg; break;
    case A_SPI_CTRL1:     r = s->ctrl1_reg; break;
    case A_SPI_CTRL2:     r = s->ctrl2_reg; break;
    case 0x18:            r = s->clock_reg; break; //SPI_CLOCK_REG
    case A_SPI_USER:      r = s->user_reg; break;
    case A_SPI_USER1:     r = s->user1_reg; break;
    case A_SPI_USER2:     r = s->user2_reg; break;
    case A_SPI_MOSI_DLEN: r = s->mosi_dlen_reg; break;
    case A_SPI_MISO_DLEN: r = s->miso_dlen_reg; break;
    case A_SPI_PIN:       r = s->pin_reg; break;
    case A_SPI_SLV_WR_STATUS: r = s->slv_wr_status_reg; break;
    case A_SPI_SLAVE:
        /* SPI0/SPI1 (flash) keep the constant their code has always seen; HSPI/VSPI the real register. */
        r = s->number >= 2 ? s->slave_reg : BIT(R_SPI_SLAVE_TRANS_DONE_SHIFT) | BIT(R_SPI_SLAVE_TRANS_INTEN_SHIFT);
        break;
    case A_SPI_DMA_CONF:     r = s->dma_conf_reg; break;
    case A_SPI_DMA_OUT_LINK: r = s->dma_out_link_reg; break;
    case A_SPI_DMA_IN_LINK:  r = s->dma_in_link_reg; break;
    case A_SPI_DMA_STATUS:   r = (s->do_command && s->dmaIn ? 1 : 0) | (s->do_command && s->dmaOut ? 2 : 0); break;
    case A_SPI_DMA_INT_ENA:  r = s->dma_int_ena_reg; break;
    case A_SPI_DMA_INT_RAW:  r = s->dma_int_raw_reg; break;
    case A_SPI_DMA_INT_ST:   r = s->dma_int_raw_reg & s->dma_int_ena_reg; break;
    case A_SPI_IN_SUC_EOF_DES_ADDR: r = s->dma_in_suc_eof_des_addr; break;
    case A_SPI_OUT_EOF_BFR_DES_ADDR: r = s->dma_out_eof_bfr_des_addr; break;
    case A_SPI_OUT_EOF_DES_ADDR: r = s->dma_out_eof_des_addr; break;
    case A_SPI_W0 ... A_SPI_W0 + (ESP32_SPI_BUF_WORDS - 1) * sizeof(uint32_t):
        /* A MISO byte reaches the buffer through C2A once the Core passes the instant it was sampled.
         * A read after that instant waits for it: sync (and replay this load) while fewer bytes have
         * arrived than the wire has finished -- the C2A ring may not have held them all at once. */
        if( s->rxDelivered < s->rxExpected ) {
            const int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            /* A sync at this same instant that brought nothing new means the byte never reached the
             * Core: do not spin on it. */
            const bool stalled = now == s->rxSyncNs && s->rxDelivered == s->rxSyncDelivered;
            if( !stalled && s->rxDelivered < esp32_spi_rx_due( s, now ) ) {
                s->rxSyncNs = now;
                s->rxSyncDelivered = s->rxDelivered;
                vnext_b_lockstep_sync_barrier();
            }
        }
        r = s->data_reg[(addr - A_SPI_W0) / sizeof(uint32_t)];
        break;
        //case A_SPI_EXT2: r = 0; break;
    }
    //printf("esp32_spi_read %i %lu %li\n", s->number, addr, r ); fflush( stdout );
    return r;
}

static void esp32_spi_write(void *opaque, hwaddr addr, uint64_t value, unsigned int size)
{
    Esp32SpiState *s = ESP32_SPI(opaque);
    switch (addr) {
    case A_SPI_CMD: esp32_spi_do_command(s, value); break;
    case A_SPI_ADDR:      s->addr_reg      = value; break;
    case A_SPI_CTRL:      s->ctrl_reg      = value; break;
    case A_SPI_CTRL1:     s->ctrl1_reg     = value; break;
    case A_SPI_STATUS:    s->status_reg    = value; break;
    case A_SPI_CTRL2:     s->ctrl2_reg     = value; break;
    case 0x18:            write_clk_reg( s, value );break; //SPI_CLOCK_REG (0x18)
    case A_SPI_USER:      s->user_reg      = value; break;
    case A_SPI_USER1:     s->user1_reg     = value; break;
    case A_SPI_USER2:     s->user2_reg     = value; break;
    case A_SPI_MOSI_DLEN: s->mosi_dlen_reg = value; break;
    case A_SPI_MISO_DLEN: s->miso_dlen_reg = value; break;
    case A_SPI_PIN:
        // Espelha CS0_DIS/CS0_POL (e os demais CS, ainda que so' CS0 seja roteado pro Core hoje --
        // ver Esp32Adapter.cpp) e CK_IDLE_EDGE (o nivel ocioso do SCK) pro lado que de fato pilota os
        // pinos eletricos em HSPI/VSPI. Primeiro: writeReg() pode repetir o store (vNext-B).
        writeReg( s->iomem.addr+A_SPI_PIN, value );
        s->pin_reg = value;
        break;
    case A_SPI_SLV_WR_STATUS: s->slv_wr_status_reg = value; break;
    case A_SPI_SLAVE:
        writeReg( s->iomem.addr+A_SPI_SLAVE, value );
        s->slave_reg = value;
        esp32_spi_update_irq( s );
        break;
    case A_SPI_DMA_CONF:     s->dma_conf_reg = value; break;
    case A_SPI_DMA_OUT_LINK: s->dma_out_link_reg = value; break;
    case A_SPI_DMA_IN_LINK:  s->dma_in_link_reg = value; break;
    case A_SPI_DMA_INT_ENA:
        s->dma_int_ena_reg = value & 0x1FFu;
        esp32_spi_update_irq( s );
        break;
    case A_SPI_DMA_INT_CLR:
        s->dma_int_raw_reg &= ~value;
        esp32_spi_update_irq( s );
        break;
    case A_SPI_W0 ... A_SPI_W0 + (ESP32_SPI_BUF_WORDS - 1) * sizeof(uint32_t):
        s->data_reg[(addr - A_SPI_W0) / sizeof(uint32_t)] = value;
        break;
    }
}

typedef struct Esp32SpiTransaction {
    int cmd_bytes;
    uint32_t cmd;
    int addr_bytes;
    uint32_t addr;
    int data_tx_bytes;
    int data_rx_bytes;
    uint32_t* data;
} Esp32SpiTransaction;

static void esp32_spi_txrx_buffer(Esp32SpiState *s, void *buf, int tx_bytes, int rx_bytes)
{
    int bytes = MAX( tx_bytes, rx_bytes );
    uint8_t* c_buf = (uint8_t*)buf;

    for( int i=0; i<bytes; ++i ) {
        uint8_t byte = 0;
        if( i < tx_bytes ) memcpy( &byte, c_buf + i, 1 );

        uint32_t res = ssi_transfer( s->spi, byte );
        if( i < rx_bytes ) memcpy( c_buf + i, &res, 1 );
    }
}

static void esp32_spi_cs_set(Esp32SpiState *s, int value)
{
    for( int i=0; i<ESP32_SPI_CS_COUNT; ++i) {
        qemu_set_irq( s->cs_gpio[i], ((s->pin_reg & (1 << i)) == 0) ? value : 1);
    }
}

static void esp32_spi_transaction( Esp32SpiState *s, Esp32SpiTransaction *t )
{
    esp32_spi_cs_set( s, 0 );
    esp32_spi_txrx_buffer( s, &t->cmd , t->cmd_bytes, 0 );
    esp32_spi_txrx_buffer( s, &t->addr, t->addr_bytes, 0 );
    esp32_spi_txrx_buffer( s, t->data , t->data_tx_bytes, t->data_rx_bytes );
    esp32_spi_cs_set( s, 1 );
    s->do_command = 0;
}

/* Convert one of the hardware "bitlen" registers to a byte count */
static inline int bitlen_to_bytes(uint32_t val)
{
    return (val + 1 + 7) / 8; /* bitlen registers hold number of bits, minus one */
}

static void maybe_encrypt_data(Esp32SpiState *s)
{
    Esp32FlashEncryptionState* flash_enc = esp32_flash_encryption_find();
    if( esp32_flash_encryption_enabled(flash_enc)) {
        esp32_flash_encryption_get_result(flash_enc, &s->data_reg[0], 8);
    }
}

static void esp32_spi_do_command( Esp32SpiState* s, uint32_t cmd_reg )
{
    /* HSPI/VSPI (number >= 2) are driven by the Core and only implement user (USR)
     * transactions. SPI0/SPI1 talk to the emulated flash chip and must also honour the
     * native one-shot command bits (WREN, RDSR, PP, SE, ...): ESP-IDF 5.x enables writes
     * with SPI_FLASH_WREN (bit 30), and dropping it left WEL clear, so every flash
     * erase/write (NVS, PHY calibration, Wi-Fi init) failed with ESP_ERR_NOT_FOUND. */
    if( s->number >= 2 ) {
        /* A new USR while one is on the wire is not taken, as on the chip (CMD.USR still reads 1). */
        if( (cmd_reg & R_SPI_CMD_USR_MASK) == 0 || s->do_command ) return;
        esp32_spi_usr_start( s );
        return;
    } else if( cmd_reg == 0 ) {
        return;
    }
    s->do_command = 1<<18;

    Esp32SpiTransaction t = {
        .cmd_bytes = 1
    };
    switch (cmd_reg) {
    case R_SPI_CMD_READ_MASK:
        t.cmd = CMD_READ;
        t.addr_bytes = bitlen_to_bytes(FIELD_EX32(s->user1_reg, SPI_USER1, ADDR_BITLEN));
        t.addr = bswap32(s->addr_reg) >> (32 - t.addr_bytes * 8);
        t.data = &s->data_reg[0];
        t.data_rx_bytes = bitlen_to_bytes(s->miso_dlen_reg);
        break;

    case R_SPI_CMD_WREN_MASK:
        t.cmd = CMD_WREN;
        break;

    case R_SPI_CMD_WRDI_MASK:
        t.cmd = CMD_WRDI;
        break;

    case R_SPI_CMD_RDID_MASK:
        t.cmd = CMD_RDID;
        t.data = &s->data_reg[0];
        t.data_rx_bytes = 3;
        break;

    case R_SPI_CMD_RDSR_MASK:
        t.cmd = CMD_RDSR;
        t.data = &s->status_reg;
        t.data_rx_bytes = 1;
        break;

    case R_SPI_CMD_WRSR_MASK:
        t.cmd = CMD_WRSR;
        t.data = &s->status_reg;
        t.data_tx_bytes = 1;
        break;

    case R_SPI_CMD_PP_MASK:
        maybe_encrypt_data(s);
        t.cmd = CMD_PP;
        t.data = &s->data_reg[0];
        t.addr_bytes = bitlen_to_bytes(FIELD_EX32(s->user1_reg, SPI_USER1, ADDR_BITLEN));
        t.addr = bswap32(s->addr_reg) >> 8;
        t.data = &s->data_reg[0];
        t.data_tx_bytes = s->addr_reg >> 24;
        break;

    case R_SPI_CMD_SE_MASK:
        t.cmd = CMD_SE;
        t.addr_bytes = bitlen_to_bytes(FIELD_EX32(s->user1_reg, SPI_USER1, ADDR_BITLEN));
        t.addr = bswap32(s->addr_reg) >> (32 - t.addr_bytes * 8);
        break;

    case R_SPI_CMD_BE_MASK:
        t.cmd = CMD_BE;
        t.addr_bytes = bitlen_to_bytes(FIELD_EX32(s->user1_reg, SPI_USER1, ADDR_BITLEN));
        t.addr = bswap32(s->addr_reg) >> (32 - t.addr_bytes * 8);
        break;

    case R_SPI_CMD_CE_MASK:
        t.cmd = CMD_CE;
        break;

    case R_SPI_CMD_DP_MASK:
        t.cmd = CMD_DP;
        break;

    case R_SPI_CMD_RES_MASK:
        t.cmd = CMD_RES;
        t.data = &s->data_reg[0];
        t.data_rx_bytes = 3;
        break;

    case R_SPI_CMD_USR_MASK:
        /* Só o controlador da flash (SPI0/SPI1) passa pelo bloco de criptografia da flash; um
         * comando USR do HSPI/VSPI leva os dados como estão. Antes todo SPI.transfer() fazia aqui
         * uma busca na árvore de objetos do QEMU (esp32_flash_encryption_find): metade do tempo da
         * vCPU num laço de SPI byte a byte. */
        if( s->number < 2 ) maybe_encrypt_data(s);
        if( FIELD_EX32(s->user_reg, SPI_USER, COMMAND) || FIELD_EX32(s->user2_reg, SPI_USER2, COMMAND_BITLEN)) {
            t.cmd = FIELD_EX32(s->user2_reg, SPI_USER2, COMMAND_VALUE);
            t.cmd_bytes = bitlen_to_bytes(FIELD_EX32(s->user2_reg, SPI_USER2, COMMAND_BITLEN));
        } else {
            t.cmd_bytes = 0;
        }
        if( FIELD_EX32(s->user_reg, SPI_USER, ADDR)) {
            t.addr_bytes = bitlen_to_bytes(FIELD_EX32(s->user1_reg, SPI_USER1, ADDR_BITLEN));
            t.addr = bswap32(s->addr_reg);
        }
        if( FIELD_EX32(s->user_reg, SPI_USER, MOSI)) {
            t.data = &s->data_reg[0];
            t.data_tx_bytes = bitlen_to_bytes(s->mosi_dlen_reg);
        }
        if( FIELD_EX32(s->user_reg, SPI_USER, MISO)) {
            t.data = &s->data_reg[0];
            t.data_rx_bytes = bitlen_to_bytes(s->miso_dlen_reg);
        }
        break;
    default:
        return;
    }
    esp32_spi_transaction( s, &t );
}

static const MemoryRegionOps esp32_spi_ops = {
    .read =  esp32_spi_read,
    .write = esp32_spi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_spi_reset(DeviceState *dev)
{
    Esp32SpiState *s = ESP32_SPI(dev);
    s->pin_reg = 0x6;
    s->user1_reg = FIELD_DP32(0, SPI_USER1, ADDR_BITLEN, 23);
    s->user1_reg = FIELD_DP32(s->user1_reg, SPI_USER1, DUMMY_CYCLELEN, 7);
    s->user2_reg = FIELD_DP32(0, SPI_USER2, COMMAND_BITLEN, 4);
    s->user2_reg = FIELD_DP32(s->user2_reg, SPI_USER2, COMMAND_VALUE, 0);
    s->status_reg = 0;
    s->do_command = 0;
    s->rxExpected = 0;
    s->rxDelivered = 0;
    s->donePending = false;
    s->ph = ESP32_SPI_PH_DONE;
    s->mosiHold = 0;
    s->slv_wr_status_reg = 0;
    s->dma_conf_reg = 0x200; /* OUT_EOF_MODE */
    s->dma_out_link_reg = s->dma_in_link_reg = 0;
    s->dma_int_ena_reg = s->dma_int_raw_reg = 0;
    s->dma_in_suc_eof_des_addr = s->dma_out_eof_des_addr = s->dma_out_eof_bfr_des_addr = 0;
    s->dmaIn = s->dmaOut = false;
    s->slave_reg = 0x200; /* TRANS_INTEN */
    s->clock_reg = 0x80003043; /* SPI_CLK_EQU_SYSCLK: SCK = APB until the firmware divides it */
    s->period_ps = 0;
    s->mirrored_period_ps = 0;
    s->chunkReady = s->wireDone = false;
    if( s->number >= 2 ) {
        /* HSPI/VSPI reset values (ESP-IDF spi_reg.h): an 8-bit command phase (USR_COMMAND, COMMAND_BITLEN 7)
         * and CK_I_EDGE; SETUP_TIME/HOLD_TIME 1. A driver that writes the registers it uses never sees
         * them; one that does not gets the chip's command byte. SPI0/SPI1 keep the flash model's values. */
        s->user_reg = 0x80000040;
        s->user2_reg = 0x70000000;
        s->ctrl2_reg = 0x11;
    }
    timer_del( &s->event_timer );
    if( s->number >= 0 && s->number < ARRAY_SIZE(esp32_spi_by_number) ) esp32_spi_by_number[s->number] = s;
    esp32_spi_update_irq( s );
}

static void esp32_spi_realize(DeviceState *dev, Error **errp)
{
}

static void esp32_spi_init(Object *obj)
{
    Esp32SpiState *s = ESP32_SPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_spi_ops, s,
                          TYPE_ESP32_SPI, ESP32_SPI_REG_SIZE);
    /* E118-AUDIT-2 (EVIDENCE.md, 2026-09-05): see the matching comment in hw/i2c/esp32_i2c.c --
     * writeReg()'s VNEXT_WOULD_BLOCK path can cpu_loop_exit_restore() out of this device's own
     * dispatch, permanently wedging softmmu/memory.c's per-device reentrancy guard otherwise.
     * Safe here for the same reason: this retry path never drops the BQL. */
    s->iomem.disable_reentrancy_guard = true;
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    sysbus_init_irq(sbd, &s->dma_irq); /* SPI DMA interrupt (ETS_SPIn_DMA_INTR_SOURCE) */

    s->spi = ssi_create_bus(DEVICE(s), "spi");
    qdev_init_gpio_out_named(DEVICE(s), &s->cs_gpio[0], SSI_GPIO_CS, ESP32_SPI_CS_COUNT);

    timer_init_ns( &s->event_timer, QEMU_CLOCK_VIRTUAL, esp32_spi_event, s );

    s->do_command = 0;
}

static Property esp32_spi_properties[] = {
    //DEFINE_PROP_BOOL("xfer_32_bits",Esp32SpiState,xfer_32_bits,false),
    //DEFINE_PROP_BOOL("use_cs", Esp32SpiState, use_cs, false),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_spi_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->reset = esp32_spi_reset;
    dc->realize = esp32_spi_realize;
    device_class_set_props(dc, esp32_spi_properties);
}

static const TypeInfo esp32_spi_info = {
    .name = TYPE_ESP32_SPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32SpiState),
    .instance_init = esp32_spi_init,
    .class_init = esp32_spi_class_init
};

static void esp32_spi_register_types(void)
{
    type_register_static(&esp32_spi_info);
}

type_init(esp32_spi_register_types)
