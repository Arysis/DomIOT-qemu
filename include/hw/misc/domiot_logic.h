/*
 * domIOT: the parts that answer the firmware's pins at once (HC-SR04, HX711, keypad,
 * TM1637, pulses, a wave on the ADC: domiot_logic.c) and the microSD card
 * (domiot_sdcard.c). Both files are the same in domIOT's emulators/common.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_DOMIOT_LOGIC_H
#define HW_MISC_DOMIOT_LOGIC_H

#include "qapi/qmp/qdict.h"

/* domIOT's "logic_dev" message; an error, or NULL */
const char *logic_dev(const QDict *in);

/* Does such a part listen to this GPIO? */
bool logic_on(int gpio);

/* The firmware drives the GPIO: 0 or 1; -1: it does not */
void logic_master(int gpio, int level);

/* The raw reading (0 to 4095) of a conversion now: @raw, unless a wave is there */
double logic_adc(int channel, double raw);

/* For the GPIO models: the outputs, one bit per GPIO */
void domiot_logic_drive(uint64_t enable, uint64_t out);

/* domIOT's "spi_dev" message of type "sd"; an error, or NULL */
const char *sdcard_dev(const QDict *in);
void sdcard_pin(int gpio, bool level);
bool sdcard_selected(void);
uint8_t sdcard_byte(uint8_t mosi);

#endif
