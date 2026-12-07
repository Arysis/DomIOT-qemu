/*
 * domIOT time gate: stop the machine at an exact virtual time.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_DOMIOT_TIMEGATE_H
#define HW_MISC_DOMIOT_TIMEGATE_H

#define TYPE_DOMIOT_TIMEGATE "domiot-timegate"

/*
 * The ESP32-C3 machine creates one gate at /machine/timegate.
 *
 * Earliest armed gate deadline on QEMU_CLOCK_VIRTUAL, in ns, or -1 when no
 * gate is armed. A device that skips time (a deep sleep) must not go past it.
 */
int64_t domiot_timegate_next_deadline(void);

#endif
