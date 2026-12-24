/*
 * ESP32-S3 GPIO emulation
 *
 * Copyright (c) 2023 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/gpio/esp32s3_gpio.h"
#include "hw/misc/domiot_bridge.h"
#include "hw/misc/domiot_wire.h"

/* domIOT: the ESP32-S3's own register map (soc/gpio_reg.h of ESP-IDF 5.5). The
 * parent model is the classic ESP32's, whose pin, matrix and interrupt
 * registers sit elsewhere: there, a pin's interrupt never reached the S3's
 * firmware. Here GPIO_PINn is at 0x74 (49 pins), the CPU interrupt enable is
 * bit 13 of a pin (GPIO_LL_INTR_ENA) and its status is GPIO_PCPU_INT(1). */
static uint64_t esp32s3_gpio_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32GpioState *s = ESP32_GPIO(opaque);
    uint64_t r = 0;

    switch (addr) {
    case 0x04: /* GPIO_OUT_REG */
        r = s->gpio_out;
        break;
    case 0x10: /* GPIO_OUT1_REG */
        r = s->gpio_out1;
        break;
    case 0x20: /* GPIO_ENABLE_REG */
        r = s->gpio_enable;
        break;
    case 0x2C: /* GPIO_ENABLE1_REG */
        r = s->gpio_enable1;
        break;
    case 0x38: /* GPIO_STRAP_REG */
        r = s->strap_mode;
        break;
    case 0x3C: /* GPIO_IN_REG */
        qemu_set_irq(s->gpios_sync[0], -1);
        r = (uint32_t)domiot_wire_read(s->gpio_in);
        break;
    case 0x40: /* GPIO_IN1_REG */
        qemu_set_irq(s->gpios_sync[0], -1);
        r = domiot_wire_read((uint64_t)s->gpio_in1 << 32) >> 32;
        break;
    case 0x44: /* GPIO_STATUS_REG */
        r = s->gpio_status | s->gpio_acpu_int;
        break;
    case 0x50: /* GPIO_STATUS1_REG */
        r = s->gpio_status1 | s->gpio_acpu_int1;
        break;
    case 0x5C: /* GPIO_PCPU_INT_REG: GPIO0-31 for both cores */
        r = s->gpio_acpu_int;
        break;
    case 0x68: /* GPIO_PCPU_INT1_REG: GPIO32-48 */
        r = s->gpio_acpu_int1;
        break;
    case 0x6FC: /* GPIO_DATE_REG */
        r = 0x1907040;
        break;
    default:
        break;
    }
    if (addr >= 0x74 && addr <= 0x134) {            /* GPIO_PINn_REG */
        r = s->gpio_pin[(addr - 0x74) / 4];
    } else if (addr >= 0x154 && addr < 0x554) {     /* GPIO_FUNCn_IN_SEL_CFG_REG */
        r = s->gpio_in_sel[(addr - 0x154) / 4];
    } else if (addr >= 0x554 && addr <= 0x614) {    /* GPIO_FUNCn_OUT_SEL_CFG_REG */
        r = s->gpio_out_sel[(addr - 0x554) / 4];
    }
    return r;
}

/* A level interrupt stays while its pin keeps the level */
static bool esp32s3_gpio_level_held(Esp32GpioState *s, int n)
{
    int type = (s->gpio_pin[n] >> 7) & 7;
    int level = n < 32 ? (s->gpio_in >> n) & 1 : (s->gpio_in1 >> (n - 32)) & 1;

    return (type == 4 && !level) || (type == 5 && level);
}

static void esp32s3_gpio_clear(Esp32GpioState *s, uint32_t mask, bool high)
{
    for (int i = 0; i < 32; i++) {
        int n = high ? i + 32 : i;
        if ((mask & (1u << i)) && n < 49 && esp32s3_gpio_level_held(s, n)) {
            mask &= ~(1u << i);
        }
    }
    if (high) {
        s->gpio_status1 &= ~mask;
        s->gpio_acpu_int1 &= ~mask;
        s->gpio_pcpu_int1 &= ~mask;
    } else {
        s->gpio_status &= ~mask;
        s->gpio_acpu_int &= ~mask;
        s->gpio_pcpu_int &= ~mask;
    }
    qemu_set_irq(s->irq, (s->gpio_acpu_int | s->gpio_acpu_int1) != 0);
}

static void esp32s3_gpio_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned int size)
{
    Esp32GpioState *s = ESP32_GPIO(opaque);
    uint32_t oldvalue = s->gpio_out, oldvalue1 = s->gpio_out1;
    uint32_t oldenable = s->gpio_enable, oldenable1 = s->gpio_enable1;

    switch (addr) {
    case 0x04: s->gpio_out = value; break;
    case 0x08: s->gpio_out |= value; break;
    case 0x0C: s->gpio_out &= ~value; break;
    case 0x10: s->gpio_out1 = value & 0x3FFFF; break;
    case 0x14: s->gpio_out1 |= value & 0x3FFFF; break;
    case 0x18: s->gpio_out1 &= ~value; break;
    case 0x20: s->gpio_enable = value; break;
    case 0x24: s->gpio_enable |= value; break;
    case 0x28: s->gpio_enable &= ~value; break;
    case 0x2C: s->gpio_enable1 = value & 0x3FFFF; break;
    case 0x30: s->gpio_enable1 |= value & 0x3FFFF; break;
    case 0x34: s->gpio_enable1 &= ~value; break;
    case 0x38: s->strap_mode = value; break;
    case 0x44: s->gpio_status = value; break;
    case 0x48: s->gpio_status |= value; break;
    case 0x4C: esp32s3_gpio_clear(s, value, false); break;
    case 0x50: s->gpio_status1 = value; break;
    case 0x54: s->gpio_status1 |= value; break;
    case 0x58: esp32s3_gpio_clear(s, value, true); break;
    default:
        break;
    }
    if (addr >= 0x74 && addr <= 0x134) {
        s->gpio_pin[(addr - 0x74) / 4] = value;
    } else if (addr >= 0x154 && addr < 0x554) {
        int n = (addr - 0x154) / 4;
        s->gpio_in_sel[n] = value;
        qemu_set_irq(s->gpios_sync[0], 0x1000 | n);
    } else if (addr >= 0x554 && addr <= 0x614) {
        int n = (addr - 0x554) / 4;
        s->gpio_out_sel[n] = value;
        qemu_set_irq(s->gpios_sync[0], 0x2000 | n);
    }

    /* Outputs and directions: the parent's 34 lines, GPIO0-33 */
    uint64_t out = s->gpio_out | ((uint64_t)s->gpio_out1 << 32);
    uint64_t en = s->gpio_enable | ((uint64_t)s->gpio_enable1 << 32);
    uint64_t oldout = oldvalue | ((uint64_t)oldvalue1 << 32);
    uint64_t olden = oldenable | ((uint64_t)oldenable1 << 32);
    uint64_t diff = (out ^ oldout) | (en ^ olden);
    if (diff) {
        domiot_wire_drive(en, out);
    }
    /* domIOT: every output pin that changes goes to the bridge (CS and D/C of a
     * screen, LEDs...), GPIO34-48 included */
    for (int i = 0; diff && i < 49; i++) {
        uint64_t bit = 1ull << i;
        if ((diff & bit) && (en & bit)) {
            domiot_bridge_pin(i, (out & bit) ? 1 : 0);
        }
    }
    for (int i = 0; diff && i < 34; i++) {
        uint64_t bit = 1ull << i;
        if ((diff & bit) && (en & bit)) {
            qemu_set_irq(s->gpios[i], (out & bit) ? 1 : 0);
            if (i < 32) {
                s->gpio_in = (out & bit) ? s->gpio_in | (1u << i) : s->gpio_in & ~(1u << i);
            } else {
                uint32_t b = 1u << (i - 32);
                s->gpio_in1 = (out & bit) ? s->gpio_in1 | b : s->gpio_in1 & ~b;
            }
        }
        if ((en ^ olden) & bit) {
            qemu_set_irq(s->gpios_dir[i], (en & bit) ? 1 : 0);
        }
    }
}

static const MemoryRegionOps esp32s3_gpio_ops = {
    .read = esp32s3_gpio_read,
    .write = esp32s3_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32s3_gpio_init(Object *obj)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(obj);

    /* Set the default value for the property */
    object_property_set_int(obj, "strap_mode", ESP32S3_STRAP_MODE_FLASH_BOOT, &error_fatal);
    memory_region_init_io(&s->parent.iomem, obj, &esp32s3_gpio_ops, s, TYPE_ESP32S3_GPIO,
                          0x1000);
}

/* If we need to override any function from the parent (reset, realize, ...), it shall be done
 * in this class_init function */
static void esp32s3_gpio_class_init(ObjectClass *klass, void *data)
{
}

static const TypeInfo esp32s3_gpio_info = {
    .name = TYPE_ESP32S3_GPIO,
    .parent = TYPE_ESP32_GPIO,
    .instance_size = sizeof(ESP32S3GPIOState),
    .instance_init = esp32s3_gpio_init,
    .class_init = esp32s3_gpio_class_init,
    .class_size = sizeof(ESP32S3GPIOClass),
};

static void esp32s3_gpio_register_types(void)
{
    type_register_static(&esp32s3_gpio_info);
}

type_init(esp32s3_gpio_register_types)
