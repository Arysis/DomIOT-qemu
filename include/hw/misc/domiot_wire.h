/*
 * domIOT timed single-wire parts: 1-Wire (DS18B20) and DHT11/DHT22, played on a
 * GPIO from the virtual clock (ADR 0017 of domIOT).
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_DOMIOT_WIRE_H
#define HW_MISC_DOMIOT_WIRE_H

#include "qapi/qmp/qdict.h"

/* The GPIOs with a part on them */
uint64_t domiot_wire_pins(void);

/* The firmware pulls the line low (true) or lets it go (false), now */
void domiot_wire_master(int gpio, bool low);

/* The line's level now, as the firmware reads it (pulled up when free) */
bool domiot_wire_level(int gpio);

/*
 * For the GPIO models: the outputs changed (a line with a part is pulled low while
 * the firmware drives it and writes 0), and the input levels with those lines' own.
 * One bit per GPIO.
 */
void domiot_wire_drive(uint64_t enable, uint64_t out);
uint64_t domiot_wire_read(uint64_t in);

/* A "wire_dev" message of the bridge: add or update a part */
void domiot_wire_dev(QDict *msg, Error **errp);

#endif
