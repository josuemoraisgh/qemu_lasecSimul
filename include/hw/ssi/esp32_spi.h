#pragma once

#include "hw/hw.h"
#include "hw/registerfields.h"
#include "hw/ssi/ssi.h"
#include "qemu/timer.h"

#define TYPE_ESP32_SPI "ssi.esp32.spi"
#define ESP32_SPI(obj) OBJECT_CHECK(Esp32SpiState, (obj), TYPE_ESP32_SPI)

#define ESP32_SPI_CS_COUNT      3
#define ESP32_SPI_BUF_WORDS     16

typedef struct Esp32SpiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq cs_gpio[ESP32_SPI_CS_COUNT];
    //int num_cs;
    SSIBus *spi;

    QEMUTimer event_timer;

    qemu_irq dma_irq;

    uint64_t period_ps; /* um periodo de SCK, em ps (ver write_clk_reg) */
    uint32_t clock_reg;           /* SPI_CLOCK_REG; the SCK follows the APB it divides */
    uint64_t mirrored_period_ps;  /* the period the Core's engine has */
    uint32_t chunkValue;          /* the piece waiting for room in the lane (chunkReady) */
    bool chunkReady;
    bool wireDone;
    int number;
    /* USR transaction on the wire (HSPI/VSPI), put out piece by piece (esp32_spi_next_chunk): the
     * command, address and dummy phases, then the data -- MOSI and MISO together (full duplex) or MOSI
     * then MISO (half duplex). */
    int ph;              /* current phase (ESP32_SPI_PH_*) */
    uint32_t phBits;     /* bits (dummy: SCK cycles) of the phase */
    uint32_t phPos;      /* ... already on the wire */
    uint32_t doutBits, dinBits;
    uint32_t rxStartBit; /* wire bit where the MISO data starts */
    uint64_t wireBits;   /* bits on the wire so far */
    bool fullDuplex;
    uint8_t mosiHold;    /* MOSI keeps the level of the last bit it shifted out */
    bool holdDone;       /* CS_HOLD time already waited */
    bool donePending;    /* the wire is over, waiting for the last MISO bytes from the Core */
    int64_t setupNs;     /* CS_SETUP time before the first bit */
    int rxExpected;    /* MISO bytes of the transaction the Core samples (vNext-B), see esp32_spi_vnext_rx */
    int rxDelivered;   /* ... and how many of them arrived */
    int64_t wireStartNs; /* virtual time CS went active for the transaction */
    int64_t rxSyncNs;    /* last sync a read forced for MISO bytes, and what had arrived then */
    int rxSyncDelivered;
    /* SPI DMA (ESP32 TRM, SPI DMA): this transaction's MOSI data from the outlink descriptors, its MISO
     * data into the inlink ones. */
    bool dmaOut, dmaIn;
    uint32_t outNext, outDesc, outBuf, outLen, outOff;
    bool outEof, outDone;
    uint32_t inNext, inDesc, inBuf, inSize, inBase, inFill;
    bool inDone;

    //bool use_cs;

    uint32_t do_command;
    uint32_t addr_reg;
    uint32_t ctrl_reg;
    uint32_t status_reg;
    uint32_t ctrl1_reg;
    uint32_t ctrl2_reg;
    uint32_t user_reg;
    uint32_t user1_reg;
    uint32_t user2_reg;
    uint32_t mosi_dlen_reg;
    uint32_t miso_dlen_reg;
    uint32_t pin_reg;
    uint32_t slave_reg;
    uint32_t slv_wr_status_reg;
    uint32_t dma_conf_reg, dma_out_link_reg, dma_in_link_reg, dma_int_ena_reg, dma_int_raw_reg;
    uint32_t dma_in_suc_eof_des_addr, dma_out_eof_des_addr, dma_out_eof_bfr_des_addr;
    uint32_t data_reg[ESP32_SPI_BUF_WORDS];
} Esp32SpiState;


REG32(SPI_CMD, 0x00)
FIELD(SPI_CMD, READ, 31, 1)
FIELD(SPI_CMD, WREN, 30, 1)
FIELD(SPI_CMD, WRDI, 29, 1)
FIELD(SPI_CMD, RDID, 28, 1)
FIELD(SPI_CMD, RDSR, 27, 1)
FIELD(SPI_CMD, WRSR, 26, 1)
FIELD(SPI_CMD, PP, 25, 1)
FIELD(SPI_CMD, SE, 24, 1)
FIELD(SPI_CMD, BE, 23, 1)
FIELD(SPI_CMD, CE, 22, 1)
FIELD(SPI_CMD, DP, 21, 1)
FIELD(SPI_CMD, RES, 20, 1)
FIELD(SPI_CMD, HPM, 19, 1)
FIELD(SPI_CMD, USR, 18, 1)
FIELD(SPI_CMD, PES, 17, 1)
FIELD(SPI_CMD, PER, 16, 1)

REG32(SPI_ADDR, 0x04)
REG32(SPI_CTRL, 0x08)
FIELD(SPI_CTRL, WR_BIT_ORDER, 26, 1)
FIELD(SPI_CTRL, RD_BIT_ORDER, 25, 1)
REG32(SPI_STATUS, 0x10)
FIELD(SPI_STATUS, STATUS, 0, 16)

REG32(SPI_CTRL1, 0x0c)
REG32(SPI_CTRL2, 0x14)
REG32(SPI_USER, 0x1C)
FIELD(SPI_USER, COMMAND, 31, 1)
FIELD(SPI_USER, ADDR, 30, 1)
FIELD(SPI_USER, DUMMY, 29, 1)
FIELD(SPI_USER, MISO, 28, 1)
FIELD(SPI_USER, MOSI, 27, 1)
FIELD(SPI_USER, DUMMY_IDLE, 26, 1)
FIELD(SPI_USER, MOSI_HIGHPART, 25, 1)
FIELD(SPI_USER, MISO_HIGHPART, 24, 1)
FIELD(SPI_USER, SIO, 16, 1)
FIELD(SPI_USER, WR_BYTE_ORDER, 11, 1)
FIELD(SPI_USER, RD_BYTE_ORDER, 10, 1)
FIELD(SPI_USER, CK_OUT_EDGE, 7, 1)
FIELD(SPI_USER, CS_SETUP, 5, 1)
FIELD(SPI_USER, CS_HOLD, 4, 1)
FIELD(SPI_USER, DOUTDIN, 0, 1)

REG32(SPI_USER1, 0x20)
FIELD(SPI_USER1, ADDR_BITLEN, 26, 6)
FIELD(SPI_USER1, DUMMY_CYCLELEN, 0, 8)

REG32(SPI_USER2, 0x24)
FIELD(SPI_USER2, COMMAND_BITLEN, 28, 4)
FIELD(SPI_USER2, COMMAND_VALUE, 0, 16)

REG32(SPI_MOSI_DLEN, 0x28)
REG32(SPI_MISO_DLEN, 0x2c)
REG32(SPI_SLV_WR_STATUS, 0x30)
REG32(SPI_PIN, 0x34)
FIELD(SPI_PIN, CK_IDLE_EDGE, 29, 1)
REG32(SPI_SLAVE, 0x38)
FIELD(SPI_SLAVE, TRANS_DONE, 4, 1)
FIELD(SPI_SLAVE, TRANS_INTEN, 9, 1)
FIELD(SPI_SLAVE, TRANS_CNT, 22, 4)
FIELD(SPI_SLAVE, SLAVE_MODE, 30, 1)

REG32(SPI_W0, 0x80)
REG32(SPI_EXT0, 0xF0)
REG32(SPI_EXT1, 0xF4)
REG32(SPI_EXT2, 0xF8)
REG32(SPI_EXT3, 0xFC)
REG32(SPI_DMA_CONF, 0x100)
REG32(SPI_DMA_OUT_LINK, 0x104)
REG32(SPI_DMA_IN_LINK, 0x108)
REG32(SPI_DMA_STATUS, 0x10C)
REG32(SPI_DMA_INT_ENA, 0x110)
REG32(SPI_DMA_INT_RAW, 0x114)
REG32(SPI_DMA_INT_ST, 0x118)
REG32(SPI_DMA_INT_CLR, 0x11C)
REG32(SPI_IN_SUC_EOF_DES_ADDR, 0x124)
REG32(SPI_OUT_EOF_BFR_DES_ADDR, 0x134)
REG32(SPI_OUT_EOF_DES_ADDR, 0x138)

/* vNext-B: a byte the Core sampled on MISO, pushed through C2A at the buffer's address (A_SPI_W0). It goes to
 * W0-W15, or through the inlink DMA to RAM. */
void esp32_spi_vnext_rx(uint64_t address, uint64_t value);


