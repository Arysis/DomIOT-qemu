/*
 * ESP32-S3 SENS (domIOT): the two ADCs' one-shot conversions.
 *
 * The firmware selects a pad and starts a conversion in SAR_MEASn_CTRL2, then
 * waits for its "done" bit and reads the sample beside it. Here a conversion is
 * done at once, with the sample domIOT set for that channel ("adc_in").
 *
 * The registers that configure the conversions read back what was written; the
 * others (ULP, touch, temperature sensor) read 0.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/host-utils.h"
#include "hw/misc/esp32s3_sens.h"
#include "hw/misc/domiot_logic.h"

#define SAR_MEAS1_CTRL2     0x0c
#define SAR_MEAS2_CTRL2     0x30

#define MEAS_DATA_DONE_MASK 0x1ffffu    /* the sample, and bit 16: done */
#define MEAS_DONE           (1u << 16)
#define MEAS_PAD_SHIFT      19
#define MEAS_PAD_MASK       0xfffu

static uint32_t esp32s3_sens_sample(Esp32s3SensState *s, uint32_t ctrl, int unit)
{
    uint32_t pads = (ctrl >> MEAS_PAD_SHIFT) & MEAS_PAD_MASK;
    int channel = pads ? ctz32(pads) : 0;

    if (!pads || channel >= ESP32S3_SENS_UNIT_CHANNELS) {
        return 0;
    }
    channel += unit * ESP32S3_SENS_UNIT_CHANNELS;
    return logic_adc(channel, s->adc[channel]);
}

static uint64_t esp32s3_sens_read(void *opaque, hwaddr addr, unsigned size)
{
    Esp32s3SensState *s = ESP32S3_SENS(opaque);

    if (addr >= ESP32S3_SENS_REGS) {
        return 0;
    }
    if (addr == SAR_MEAS1_CTRL2 || addr == SAR_MEAS2_CTRL2) {
        uint32_t ctrl = s->regs[addr / 4];

        return ctrl | MEAS_DONE | esp32s3_sens_sample(s, ctrl, addr == SAR_MEAS2_CTRL2);
    }
    return s->regs[addr / 4];
}

static void esp32s3_sens_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    Esp32s3SensState *s = ESP32S3_SENS(opaque);

    switch (addr) {
    case SAR_MEAS1_CTRL2:
    case SAR_MEAS2_CTRL2:
        s->regs[addr / 4] = value & ~MEAS_DATA_DONE_MASK;
        break;
    case 0x00:      /* SAR_READER1_CTRL */
    case 0x08:      /* SAR_MEAS1_CTRL1 */
    case 0x10:      /* SAR_MEAS1_MUX */
    case 0x14:      /* SAR_ATTEN1 */
    case 0x24:      /* SAR_READER2_CTRL */
    case 0x2c:      /* SAR_MEAS2_CTRL1 */
    case 0x34:      /* SAR_MEAS2_MUX */
    case 0x38:      /* SAR_ATTEN2 */
    case 0x3c:      /* SAR_POWER_XPD_SAR */
        s->regs[addr / 4] = value;
        break;
    default:
        break;
    }
}

static const MemoryRegionOps esp32s3_sens_ops = {
    .read = esp32s3_sens_read,
    .write = esp32s3_sens_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void esp32s3_sens_reset(DeviceState *dev)
{
    Esp32s3SensState *s = ESP32S3_SENS(dev);

    memset(s->regs, 0, sizeof(s->regs));    /* the voltages on the pins stay */
}

static void esp32s3_sens_init(Object *obj)
{
    Esp32s3SensState *s = ESP32S3_SENS(obj);

    memory_region_init_io(&s->iomem, obj, &esp32s3_sens_ops, s, TYPE_ESP32S3_SENS, 0x400);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static void esp32s3_sens_class_init(ObjectClass *klass, void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), esp32s3_sens_reset);
}

static const TypeInfo esp32s3_sens_info = {
    .name = TYPE_ESP32S3_SENS,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32s3SensState),
    .instance_init = esp32s3_sens_init,
    .class_init = esp32s3_sens_class_init,
};

static void esp32s3_sens_register_types(void)
{
    type_register_static(&esp32s3_sens_info);
}

type_init(esp32s3_sens_register_types)
