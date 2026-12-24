/*
 * ESP32-S3 SENS (domIOT): the two ADCs' one-shot conversions, as the RTC
 * controller runs them for ESP-IDF's adc_oneshot driver.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#pragma once

#include "hw/sysbus.h"

#define TYPE_ESP32S3_SENS "esp32s3.sens"
OBJECT_DECLARE_SIMPLE_TYPE(Esp32s3SensState, ESP32S3_SENS)

#define ESP32S3_SENS_UNIT_CHANNELS 10   /* ADC1: GPIO1 to 10; ADC2: GPIO11 to 20 */
#define ESP32S3_SENS_ADC_CHANNELS (2 * ESP32S3_SENS_UNIT_CHANNELS)
#define ESP32S3_SENS_REGS 0x40

struct Esp32s3SensState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    uint32_t regs[ESP32S3_SENS_REGS / 4];
    uint16_t adc[ESP32S3_SENS_ADC_CHANNELS];    /* 12-bit samples, ADC1 then ADC2 */
};
