/*
 * domIOT: which pins a peripheral's signal drives, or listens to, through the
 * GPIO matrix.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_DOMIOT_MATRIX_H
#define HW_MISC_DOMIOT_MATRIX_H

#include "hw/gpio/esp32_gpio.h"

/* The GPIOs (0 to @pins - 1) whose output is @signal, one bit per GPIO */
static inline uint64_t domiot_matrix_out(const Esp32GpioState *gpio, int pins,
                                         uint32_t signal_mask, uint32_t signal)
{
    uint64_t gpios = 0;

    for (int i = 0; i < pins; i++) {
        if ((gpio->gpio_out_sel[i] & signal_mask) == signal) {
            gpios |= 1ULL << i;
        }
    }
    return gpios;
}

/* The GPIO that feeds input @signal, -1 when it does not come from the matrix.
 * @gpio_bits: the width of the GPIO's number, 5 on the ESP32-C3, else 6 */
static inline int domiot_matrix_in(const Esp32GpioState *gpio, int gpio_bits,
                                   int signal, bool *inverted)
{
    uint32_t sel = gpio->gpio_in_sel[signal];

    if (!(sel & (1u << (gpio_bits + 1)))) {
        return -1;
    }
    *inverted = sel & (1u << gpio_bits);
    return sel & ((1u << gpio_bits) - 1);
}

#endif
