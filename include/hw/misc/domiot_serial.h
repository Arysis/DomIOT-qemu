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

/*
 * Raw UARTs (a terminal such as a Minitel): their bytes go to the bridge as
 * they are, in "uart" messages, not cut into lines.
 */
void domiot_serial_set_raw(uint32_t uarts);

/* A UART registers how to feed it bytes from outside */
void domiot_serial_register(int uart, void (*receive)(void *opaque, const uint8_t *buf,
                                                      int size), void *opaque);

/* Bytes for UART @uart's receiver; false if this machine has no such UART */
bool domiot_serial_rx(int uart, const uint8_t *buf, int size);

#endif
