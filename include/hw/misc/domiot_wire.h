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
uint32_t domiot_wire_pins(void);

/* The firmware pulls the line low (true) or lets it go (false), now */
void domiot_wire_master(int gpio, bool low);

/* The line's level now, as the firmware reads it (pulled up when free) */
bool domiot_wire_level(int gpio);

/* A "wire_dev" message of the bridge: add or update a part */
void domiot_wire_dev(QDict *msg, Error **errp);

#endif
