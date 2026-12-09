/*
 * domIOT: the guest's serial lines as QMP events (DOMIOT_SERIAL).
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_DOMIOT_SERIAL_H
#define HW_MISC_DOMIOT_SERIAL_H

/* A byte the guest writes on UART @uart. Caller holds the BQL. */
void domiot_serial_tx(int uart, uint8_t byte);

/*
 * Send the lines still unfinished now, with eol=false (the machine stops).
 * The bridge calls it before its stop message.
 */
void domiot_serial_flush(void);

/* On or off: the time gate's "serial-events" property */
void domiot_serial_set_events(bool on);
bool domiot_serial_events(void);

#endif
