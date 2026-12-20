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

/*
 * A UART registers how to feed it bytes from outside; can_receive (may be
 * NULL) says how many bytes its receiver takes now.
 */
void domiot_serial_register(int uart, void (*receive)(void *opaque, const uint8_t *buf,
                                                      int size),
                            int (*can_receive)(void *opaque), void *opaque);

/*
 * A device on UART @uart (domIOT's "uart_dev"): @replies maps the hex of
 * what the firmware sends to the bytes (GBytes) the device answers, @delay_ns
 * after the request's last byte; the longest key the bytes sent so far end
 * with wins, and the bytes sent are then forgotten. @stream is sent every
 * @period_ns (a GPS's sentences). NULL tables and a 0 period: no device.
 * Takes the table and the stream. False if this machine has no such UART.
 */
bool domiot_serial_set_dev(int uart, GHashTable *replies, int64_t delay_ns,
                           GBytes *stream, int64_t period_ns);

/* Bytes for UART @uart's receiver; false if this machine has no such UART */
bool domiot_serial_rx(int uart, const uint8_t *buf, int size);

#endif
