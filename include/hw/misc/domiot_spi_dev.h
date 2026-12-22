/*
 * domIOT: devices that answer a SPI master (an RC522 RFID reader), M17.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_DOMIOT_SPI_DEV_H
#define HW_MISC_DOMIOT_SPI_DEV_H

#include "qapi/qmp/qdict.h"

/*
 * A full-duplex transfer of @n bytes: @miso gets what the selected device
 * answers to @mosi. False, and @miso untouched, when no device is selected.
 */
bool domiot_spi_dev_xfer(const uint8_t *mosi, uint8_t *miso, size_t n);

/* An output pin changed: a device's chip select */
void domiot_spi_dev_pin(int gpio, int level);

/* domIOT's "spi_dev" message: {"type":"rc522","cs":gpio,"uid":"hex"} */
void domiot_spi_dev_msg(QDict *in, Error **errp);

#endif
