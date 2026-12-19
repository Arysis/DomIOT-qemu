/*
 * ESP32-C3 general purpose SPI (GPSPI2), master transmissions for domIOT.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_SSI_ESP32C3_GPSPI_H
#define HW_SSI_ESP32C3_GPSPI_H

#include "hw/sysbus.h"
#include "hw/dma/esp_gdma.h"

#define TYPE_ESP32C3_GPSPI "esp32c3.gpspi"
OBJECT_DECLARE_SIMPLE_TYPE(Esp32C3GpspiState, ESP32C3_GPSPI)

#define ESP32C3_GPSPI_REGS 0x100

struct Esp32C3GpspiState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    uint32_t regs[ESP32C3_GPSPI_REGS / 4];
    ESPGdmaState *gdma;
    int bus;                    /* 2 for SPI2 */
    uint32_t wr_bit_order;      /* CTRL's LSB-first bit: 26 (C3), 25 (S3) */
};

#endif
