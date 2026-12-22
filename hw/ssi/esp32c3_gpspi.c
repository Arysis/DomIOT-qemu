/*
 * ESP32-C3 general purpose SPI (GPSPI2), as a master that sends (domIOT, M9).
 *
 * A transaction starts when the firmware sets SPI_USR. The model takes its
 * phases (command, address, data out), the data from W0-W15 or from the GDMA
 * channel tied to SPI2, sends the bytes to the domIOT bridge ("spi") and ends at
 * once: SPI_USR clears and TRANS_DONE rises. Data in comes from a device that
 * answers (domiot_spi_dev.c: an RC522 whose chip select is low), to W0-W15 or
 * to the GDMA; else it reads 0xFF, which screens and other listeners ignore.
 *
 * The ESP32-S3's GPSPI2 has the same registers (soc/spi_reg.h of ESP-IDF 5.5),
 * but for the LSB-first bit of CTRL: bit 25 there (wr-bit-order property), 26 on
 * the C3.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/ssi/esp32c3_gpspi.h"
#include "hw/misc/domiot_bridge.h"
#include "hw/misc/domiot_spi_dev.h"

#define R_CMD        (0x00 / 4)
#define R_ADDR       (0x04 / 4)
#define R_CTRL       (0x08 / 4)
#define R_USER       (0x10 / 4)
#define R_USER1      (0x14 / 4)
#define R_USER2      (0x18 / 4)
#define R_MS_DLEN    (0x1C / 4)
#define R_DMA_CONF   (0x30 / 4)
#define R_INT_ENA    (0x34 / 4)
#define R_INT_CLR    (0x38 / 4)
#define R_INT_RAW    (0x3C / 4)
#define R_INT_ST     (0x40 / 4)
#define R_W0         (0x98 / 4)
#define R_DATE       (0xF0 / 4)

#define CMD_USR          (1u << 24)
#define CMD_UPDATE       (1u << 23)
#define USER_COMMAND     (1u << 31)
#define USER_ADDR        (1u << 30)
#define USER_MISO        (1u << 28)
#define USER_MOSI        (1u << 27)
#define DMA_TX_ENA       (1u << 28)
#define DMA_RX_ENA       (1u << 27)
#define INT_TRANS_DONE   (1u << 12)

#define MAX_BYTES 32768

static void gpspi_irq(Esp32C3GpspiState *s)
{
    s->regs[R_INT_ST] = s->regs[R_INT_RAW] & s->regs[R_INT_ENA];
    qemu_set_irq(s->irq, s->regs[R_INT_ST] != 0);
}

static uint8_t reverse8(uint8_t b)
{
    b = (b & 0xF0) >> 4 | (b & 0x0F) << 4;
    b = (b & 0xCC) >> 2 | (b & 0x33) << 2;
    return (b & 0xAA) >> 1 | (b & 0x55) << 1;
}

static void gpspi_transaction(Esp32C3GpspiState *s)
{
    uint32_t user = s->regs[R_USER];
    g_autofree uint8_t *out = g_malloc(MAX_BYTES + 8);
    size_t n = 0, data_at;

    if (user & USER_COMMAND) {
        int bits = ((s->regs[R_USER2] >> 28) & 0xF) + 1;
        uint16_t value = s->regs[R_USER2] & 0xFFFF;
        /* The command goes out from its low byte, each byte's top bit first */
        for (int i = 0; i < (bits + 7) / 8; i++) {
            out[n++] = (value >> (8 * i)) & 0xFF;
        }
    }
    if (user & USER_ADDR) {
        int bits = ((s->regs[R_USER1] >> 27) & 0x1F) + 1;
        uint32_t value = s->regs[R_ADDR];
        /* The address goes out from its top bit */
        for (int i = (bits + 7) / 8 - 1; i >= 0; i--) {
            out[n++] = (value >> (8 * i)) & 0xFF;
        }
    }
    data_at = n;
    if (user & USER_MOSI) {
        size_t bytes = ((s->regs[R_MS_DLEN] & 0x3FFFF) + 1 + 7) / 8;
        size_t first = n;

        bytes = MIN(bytes, MAX_BYTES);
        if (s->regs[R_DMA_CONF] & DMA_TX_ENA) {
            uint32_t chan;
            if (!s->gdma || !esp_gdma_get_channel_periph(s->gdma, GDMA_SPI2, ESP_GDMA_OUT_IDX, &chan)
                || !esp_gdma_read_channel(s->gdma, chan, out + n, bytes)) {
                qemu_log_mask(LOG_GUEST_ERROR, "esp32c3.gpspi: no DMA data to send\n");
                memset(out + n, 0, bytes);
            }
        } else {
            bytes = MIN(bytes, 64);
            memcpy(out + n, &s->regs[R_W0], bytes); /* little-endian words */
        }
        n += bytes;
        if (s->regs[R_CTRL] & (1u << s->wr_bit_order)) { /* LSB first on the wire */
            for (size_t i = first; i < n; i++) {
                out[i] = reverse8(out[i]);
            }
        }
    }
    /*
     * A device that answers (an RC522) hears every byte on the wire: the
     * command and address phases, then the data, which it answers at the same
     * time in full duplex (USER bit 0) or after it in half duplex.
     */
    {
        bool full = user & 1;
        size_t sent = n - data_at;
        size_t in = (user & USER_MISO) ? ((s->regs[R_MS_DLEN] & 0x3FFFF) + 1 + 7) / 8 : 0;
        bool dma = s->regs[R_DMA_CONF] & DMA_RX_ENA;
        g_autofree uint8_t *mosi = g_malloc0(MAX_BYTES + 8);
        g_autofree uint8_t *miso = g_malloc(MAX_BYTES + 8);
        bool answered;

        in = MIN(in, dma ? MAX_BYTES : 64);
        if (full) {
            answered = domiot_spi_dev_xfer(out, miso, data_at);
            memcpy(mosi, out + data_at, sent);
            answered = domiot_spi_dev_xfer(mosi, miso, MAX(sent, in)) && answered;
        } else {
            answered = domiot_spi_dev_xfer(out, miso, n);
            answered = domiot_spi_dev_xfer(mosi, miso, in) && answered;
        }
        if (user & USER_MISO) {
            uint32_t chan;

            if (!answered) {
                memset(miso, 0xFF, in);     /* no device: the line idles high */
            }
            if (dma) {
                if (!s->gdma
                    || !esp_gdma_get_channel_periph(s->gdma, GDMA_SPI2, ESP_GDMA_IN_IDX, &chan)
                    || !esp_gdma_write_channel(s->gdma, chan, miso, in)) {
                    qemu_log_mask(LOG_GUEST_ERROR, "esp32c3.gpspi: no DMA buffer to receive\n");
                }
            } else {
                memcpy(&s->regs[R_W0], miso, in);
            }
        }
    }
    if (n) {
        domiot_bridge_spi(s->bus, out, n);
    }
    s->regs[R_CMD] &= ~CMD_USR;
    s->regs[R_INT_RAW] |= INT_TRANS_DONE;
    gpspi_irq(s);
}

static uint64_t gpspi_read(void *opaque, hwaddr addr, unsigned size)
{
    Esp32C3GpspiState *s = ESP32C3_GPSPI(opaque);

    if (addr >= ESP32C3_GPSPI_REGS) {
        return 0;
    }
    if (addr / 4 == R_INT_ST) {
        return s->regs[R_INT_RAW] & s->regs[R_INT_ENA];
    }
    return s->regs[addr / 4];
}

static void gpspi_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Esp32C3GpspiState *s = ESP32C3_GPSPI(opaque);

    if (addr >= ESP32C3_GPSPI_REGS) {
        return;
    }
    switch (addr / 4) {
    case R_CMD:
        s->regs[R_CMD] = value & ~CMD_UPDATE; /* the update is done at once */
        if (value & CMD_USR) {
            gpspi_transaction(s);
        }
        return;
    case R_INT_CLR:
        s->regs[R_INT_RAW] &= ~value;
        gpspi_irq(s);
        return;
    case R_INT_RAW:
    case R_INT_ST:
    case R_DATE:
        return;
    case R_INT_ENA:
        s->regs[R_INT_ENA] = value;
        gpspi_irq(s);
        return;
    default:
        s->regs[addr / 4] = value;
    }
}

static const MemoryRegionOps gpspi_ops = {
    .read = gpspi_read,
    .write = gpspi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void gpspi_reset(DeviceState *dev)
{
    Esp32C3GpspiState *s = ESP32C3_GPSPI(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[R_USER] = (1u << 7) | (1u << 6); /* cs_hold, cs_setup */
    s->regs[R_DATE] = 0x2007220;
    qemu_set_irq(s->irq, 0);
}

static void gpspi_init(Object *obj)
{
    Esp32C3GpspiState *s = ESP32C3_GPSPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    s->bus = 2;
    memory_region_init_io(&s->iomem, obj, &gpspi_ops, s, TYPE_ESP32C3_GPSPI, 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
}

static Property gpspi_properties[] = {
    DEFINE_PROP_UINT32("wr-bit-order", Esp32C3GpspiState, wr_bit_order, 26),
    DEFINE_PROP_END_OF_LIST(),
};

static void gpspi_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, gpspi_reset);
    device_class_set_props(dc, gpspi_properties);
}

static const TypeInfo gpspi_info = {
    .name = TYPE_ESP32C3_GPSPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32C3GpspiState),
    .instance_init = gpspi_init,
    .class_init = gpspi_class_init,
};

static void gpspi_register_types(void)
{
    type_register_static(&gpspi_info);
}

type_init(gpspi_register_types)
