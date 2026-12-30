/*
 * domIOT bridge: the orchestrator's link to the machine (ADR 0011 of domIOT).
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_DOMIOT_BRIDGE_H
#define HW_MISC_DOMIOT_BRIDGE_H

#define TYPE_DOMIOT_BRIDGE "domiot-bridge"
#define DOMIOT_BRIDGE_VERSION 1

/* Is a bridge object connected? Callers hold the BQL. */
bool domiot_bridge_active(void);

/* A serial line (DOMIOT_SERIAL's fields); false when no bridge took it */
bool domiot_bridge_serial(int uart, int64_t t_ns, const char *line, bool eol);

/* The RTC woke the chip (DOMIOT_WAKE's fields) */
/* Bytes a raw UART sent (domiot_serial_set_raw) */
void domiot_bridge_uart(int uart, int64_t t_ns, const uint8_t *data, size_t len);

void domiot_bridge_wake(const char *cause, uint64_t pins, bool deep, int64_t t_ns);

/* A part puts a level on an input pin, as "pin_in" does */
void domiot_bridge_drive(int gpio, bool level);

/* A message for domIOT: a printf format of the whole JSON object */
void G_GNUC_PRINTF(1, 2) domiot_bridge_say(const char *format, ...);

/* An output pin the firmware drives; sent when its level changes */
void domiot_bridge_pin(int gpio, int level);

/* An LEDC channel's duty (%) and frequency (Hz), and the pins it drives */
void domiot_bridge_pwm(int channel, uint64_t gpios, double duty, double freq);

/* An RMT transmission that ended: its symbols as in the RMT RAM */
void domiot_bridge_rmt(int channel, uint64_t gpios, double tick_ns,
                       const uint32_t *symbols, size_t count);

/* A transaction a SPI master sent: its bytes, command and address included */
void domiot_bridge_spi(int bus, const uint8_t *data, size_t len);

/* Power states: the CPU runs or sleeps, the radio is on or off */
void domiot_bridge_cpu(bool running);
void domiot_bridge_radio(bool on);

/* The machine's way to set an ADC channel (raw counts), for "adc_in" */
/* Pulses for the receiver on a GPIO (ns; positive high, negative low) */
void domiot_bridge_set_rmt_in_handler(bool (*in)(int gpio, const int64_t *pulses, size_t n));
void domiot_bridge_set_adc_handler(void (*set)(int channel, int raw), int channels);

/*
 * The machine's I2C slave hands every bus event here (PICSimLab's callback
 * shape); the bridge answers from the devices domIOT described ("i2c_dev")
 */
int domiot_bridge_i2c_event(uint8_t bus, uint8_t addr, uint16_t event);

/*
 * I2S audio (ADR 0019 of domIOT). The machine sends "i2s" {"t","port","rate",
 * "bits","channels","data"}: what the firmware played, as the DMA held it (hex,
 * little-endian samples, the channels interleaved), and leaves out the chunks
 * that are silent. "i2s_in" {"port","rate","data"} queues 16-bit mono samples
 * (hex) for a microphone; the machine converts them to the firmware's format.
 */
void domiot_bridge_i2s(int port, int64_t t_ns, int rate, int bits, int channels,
                       const uint8_t *data, size_t len);
void domiot_bridge_set_i2s_handler(void (*in)(int port, int rate, const int16_t *samples,
                                              size_t n, Error **errp));

#endif
