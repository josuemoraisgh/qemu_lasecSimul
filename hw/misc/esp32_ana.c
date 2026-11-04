#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/guest-random.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/misc/esp32_ana.h"

#define DEBUG 0

int esp32_wifi_channel=0;

/* The analog I2C master's host 3 register (+0x0C, ESP-IDF regi2c: I2C_APLL_HOSTID 3), through which the
 * ROM's rom_i2c_writeReg/readReg reach the APLL (block 0x6D): [7:0] block, [15:8] register, [23:16] data,
 * bit 24 write, bit 25 busy. A read gets the register's value back in [23:16]. The APLL's coefficients set
 * its frequency (esp32_ana_apll) and its calibration reads as done (OR_CAL_END, register 3 bit 7) -- before,
 * the readback was the command itself and rtc_clk_apll_coeff_set() waited forever (I2S use_apll). */
#define ESP32_ANA_APLL_HOST 0x0C
#define ESP32_ANA_APLL_BLOCK 0x6D
static uint8_t esp32_ana_apll_regs[256];

bool esp32_ana_apll(uint32_t *sdm, uint32_t *o_div)
{
    const uint8_t *r = esp32_ana_apll_regs;
    *sdm = ((4u + (r[7] & 0x3Fu)) << 16) | ((uint32_t)r[8] << 8) | r[9];
    *o_div = r[4] & 0x1Fu;
    return true;
}

static uint64_t esp32_ana_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32AnaState *s = ESP32_ANA(opaque);
    uint32_t r = s->mem[addr/4];
    switch(addr) {    
        case 0x04: 
          r= 0xFDFFFFFF;
          break;
        case 0x44:
        case 0x4C:
        case 0xC4: 
          r=0xFFFFFFFF;
          break;
    }
    if(DEBUG) printf("esp32_ana_read  0x%04lx= 0x%08x\n",(unsigned long) addr,r);

    return r;
}

static void esp32_ana_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned int size) {
    Esp32AnaState *s = ESP32_ANA(opaque);

    if(DEBUG) printf("esp32_ana_write 0x%04lx= 0x%08lx\n",(unsigned long) addr, (unsigned long) value);
    {
        static int trace = -1;
        if (trace < 0) { const char *v = getenv("LASECSIMUL_ANA_TRACE"); trace = v && *v && v[0] != '0'; }
        if (trace) fprintf(stderr, "[ANA] w 0x%03lx = 0x%08lx\n", (unsigned long) addr, (unsigned long) value);
    }

    if (addr == ESP32_ANA_APLL_HOST && (value & 0xFF) == ESP32_ANA_APLL_BLOCK) {
        const unsigned reg = (value >> 8) & 0xFF;
        if (value & BIT(24)) esp32_ana_apll_regs[reg] = (value >> 16) & 0xFF;
        uint8_t data = esp32_ana_apll_regs[reg];
        if (reg == 3) data = (data & ~0x40u) | 0x80u; /* calibration done, no overflow */
        s->mem[addr / 4] = ((uint32_t)value & 0x0100FFFFu) | ((uint32_t)data << 16);
        return;
    }
    if(addr == 0xC4) {
        //printf("wifi channel:%x %x\n",(int)value, (int)~value);
        int v=value & 0xFF;
        if((v % 10) ==4 ){ 
            esp32_wifi_channel=(v/10)-1;
            //printf("===========> esp32_wifi_channel %i \n", esp32_wifi_channel);
        }
    }
    s->mem[addr/4]=value;

}

static const MemoryRegionOps esp32_ana_ops = {
    .read =  esp32_ana_read,
    .write = esp32_ana_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_ana_init(Object *obj)
{
    Esp32AnaState *s = ESP32_ANA(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_ana_ops, s,
                          TYPE_ESP32_ANA, 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    memset(s->mem,0,sizeof(s->mem));
}


static const TypeInfo esp32_ana_info = {
    .name = TYPE_ESP32_ANA,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32AnaState),
    .instance_init = esp32_ana_init,
};

static void esp32_ana_register_types(void)
{
    type_register_static(&esp32_ana_info);
}

type_init(esp32_ana_register_types)
