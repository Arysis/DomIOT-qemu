/*
 * domIOT: the MCPWM of the ESP32 and the ESP32-S3, for the bridge.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_DOMIOT_MCPWM_H
#define HW_MISC_DOMIOT_MCPWM_H

#include "hw/sysbus.h"

#define TYPE_DOMIOT_MCPWM "misc.domiot.mcpwm"
OBJECT_DECLARE_SIMPLE_TYPE(DomiotMcpwmState, DOMIOT_MCPWM)

#define DOMIOT_MCPWM_REGS (0x128 / 4)
#define DOMIOT_MCPWM_GENERATORS 6           /* 0A, 0B, 1A, 1B, 2A, 2B */

struct DomiotMcpwmState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[DOMIOT_MCPWM_REGS];
    int unit;                               /* 0 or 1; set by the machine */
    /* The GPIOs a unit's generator drives, one bit per GPIO; set by the machine */
    uint64_t (*gpios)(int unit, int generator);
};

#endif
