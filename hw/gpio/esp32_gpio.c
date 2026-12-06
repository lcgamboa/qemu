/*
 * ESP32 GPIO emulation
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "ui/console.h"
#include "hw/hw.h"
#include "ui/input.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/gpio/esp32_gpio.h"
#include "sysemu/runstate.h"


static uint64_t esp32_gpio_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32GpioState *s = ESP32_GPIO(opaque);
    uint64_t r = 0;
    switch (addr) {
        case 0x04: //GPIO_OUT_REG
            r = s->gpio_out;
            break;
        case 0x10: //GPIO_OUT1_REG
            r = s->gpio_out1;
            break;
        case 0x20: //GPIO_ENABLE_REG
            r = s->gpio_enable;
            break;
        case 0x2C: //GPIO_ENABLE1_REG
            r = s->gpio_enable1;
            break;
        case 0x38: //A_GPIO_STRAP:
            r = s->strap_mode;
            break;
        case 0x3C: //GPIO_IN_REG
            qemu_set_irq(s->gpios_sync[0], -1); //request sync
            r = s->gpio_in;
            break;
        case 0x40: //GPIO_IN1_REG 
            qemu_set_irq(s->gpios_sync[0], -1); //request sync
            r = s->gpio_in1;
            break;
        case 0x44: //GPIO_STATUS_REG
            r = s->gpio_status;
            break;
        case 0x50: //GPIO_STATUS1_REG
            r = s->gpio_status1;
            break;
        case 0x60: //GPIO_ACPU_INT_REG
            r = s->gpio_acpu_int;
            break;
        case 0x68: //GPIO_PCPU_INT_REG
            r = s->gpio_pcpu_int;
            break;
        case 0x74: //GPIO_ACPU_INT1_REG
            r = s->gpio_acpu_int1;
            break;
        case 0x7c: //GPIO_PCPU_INT1_REG
            r = s->gpio_pcpu_int1;
            break;
        default:
            break;
    }
    if (addr >= 0x88 && addr < 0x130) { //GPIO_PINXX_REG
        int n = (addr - 0x88) / 4;
        r = s->gpio_pin[n];
    }
    else if (addr >= 0x130 && addr < 0x530) { //GPIO_FUNCY_IN_SEL_CFG_REG 
        int n = (addr - 0x130) / 4;
        r = s->gpio_in_sel[n];
    }
    else if (addr >= 0x530 && addr < 0x5d0) { //GPIO_FUNCX_OUT_SEL_CFG_REG 
        int n = (addr - 0x530) / 4;
        r = s->gpio_out_sel[n];
    }
    return r;
}

//Interrupt type selection
static int get_triggering(int int_type, int oldval, int val) {
    switch (int_type) {
        case 1: //rising edge trigger
            return (val > oldval);
        case 2: //falling edge trigger
            return (val < oldval);
        case 3: //any edge trigger
            return (val != oldval);
        case 4: //low level trigger
            return (val == 0);
        case 5: //high level trigger
            return (val == 1);
    }
    return 0; //GPIO interrupt disable
}

static void set_gpio(void *opaque, int n, int val) {
    Esp32GpioState *s = ESP32_GPIO(opaque);
    if (n < 32) {
        int oldval = (s->gpio_in >> n) & 1;
        int int_type = (s->gpio_pin[n] >> 7) & 7;
        s->gpio_in &= ~(1 << n);
        s->gpio_in |= (val << n);
        int irq = get_triggering(int_type, oldval, val);
        // says bit 16 in the ref manual, is that wrong?
        if (irq && (s->gpio_pin[n] & (1 << 15))) {  // pro cpu int enable
            qemu_set_irq(s->irq, 1);
            s->gpio_pcpu_int |= (1 << n);
        }
        if (irq && (s->gpio_pin[n] & (1 << 13))) {  // app cpu int enable
            qemu_set_irq(s->irq, 1);
            s->gpio_acpu_int |= (1 << n);
        }
    } else {
        int n1 = n - 32;
        int oldval = (s->gpio_in1 >> n1) & 1;
        int int_type = (s->gpio_pin[n] >> 7) & 7;
        s->gpio_in1 &= ~(1 << n1);
        s->gpio_in1 |= (val << n1);
        int irq = get_triggering(int_type, oldval, val);
        // says bit 16 in the ref manual, is that wrong?
        if (irq && (s->gpio_pin[n] & (1 << 15))) {  // pro cpu int enable
            qemu_set_irq(s->irq, 1);
            s->gpio_pcpu_int1 |= (1 << n1);
        }
        if (irq && (s->gpio_pin[n] & (1 << 13))) {  // app cpu int enable
            qemu_set_irq(s->irq, 1);
            s->gpio_acpu_int1 |= (1 << n1);
        }
    }
}


/* Each pin's input level as a property of its own, gpio0 to gpio39, which the
 * monitor can set while the firmware runs, as a button or a switch on the
 * board drives the pin: qom-set /machine/gpio gpio9 false. Set as PICSimLab
 * sets a pin, so the pin's interrupt is raised as its type says. */
static void esp32_gpio_get_pin(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    Esp32GpioState *s = ESP32_GPIO(obj);
    int n = (intptr_t)opaque;
    bool level = n < 32 ? (s->gpio_in >> n) & 1 : (s->gpio_in1 >> (n - 32)) & 1;

    visit_type_bool(v, name, &level, errp);
}

static void esp32_gpio_set_pin(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    bool level;

    if (visit_type_bool(v, name, &level, errp)) {
        set_gpio(obj, (intptr_t)opaque, level);
    }
}

static void esp32_gpio_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned int size) {
    Esp32GpioState *s = ESP32_GPIO(opaque);
    int clearirq;
    uint32_t oldvalue;
    uint32_t oldvalue1;
    uint32_t oldenable;
    uint32_t oldenable1;
    oldvalue = s->gpio_out;
    oldvalue1 = s->gpio_out1;
    oldenable = s->gpio_enable;
    oldenable1 = s->gpio_enable1;
    switch (addr) {
        case 0x04: //GPIO_OUT_REG
            s->gpio_out = value;
            break;
        case 0x08: //GPIO_OUT_W1TS_REG
            s->gpio_out |= value;
            break;
        case 0x0C: //GPIO_OUT_W1TC_REG 
            s->gpio_out &= ~value;
            break;
        case 0x10: //GPIO_OUT1_REG
            s->gpio_out1 = value;
            break;
        case 0x14: //GPIO_OUT1_W1TS_REG
            s->gpio_out1 |= value;
            break;
        case 0x18: //GPIO_OUT1_W1TC_REG
            s->gpio_out1 &= ~value;
            break;
        case 0x20: //GPIO_ENABLE_REG
            s->gpio_enable = value;
            break;
        case 0x24: //GPIO_ENABLE_W1TS_REG
            s->gpio_enable |= value;
            break;
        case 0x28: //GPIO_ENABLE_W1TC_REG
            s->gpio_enable &= ~value;
            break;
        case 0x2C: //GPIO_ENABLE1_REG
            s->gpio_enable1 = value;
            break;
        case 0x30: //GPIO_ENABLE1_W1TS_REG
            s->gpio_enable1 |= value;
            break;
        case 0x34: //GPIO_ENABLE1_W1TC_REG
            s->gpio_enable1 &= ~value;
            break;
        case 0x38: //A_GPIO_STRAP
            s->strap_mode = value;
            break;
        case 0x44: //GPIO_STATUS_REG
            s->gpio_status = value;
            break;
        case 0x48: //GPIO_STATUS_W1TS_REG 
            s->gpio_status |= value;
            break;
        case 0x4c: //GPIO_STATUS_W1TC_REG 
            clearirq = 1;
            for (int i = 0; i < 32; i++) {
                if ((1 << i) & value) {
                    int int_type = (s->gpio_pin[i] >> 7) & 7;
                    if ((int_type == 4 && !(s->gpio_in & (1 << i))) ||
                        (int_type == 5 && (s->gpio_in & (1 << i))))
                        clearirq = 0;
                }
            }
            if (clearirq) {
                s->gpio_status &= ~value;
                s->gpio_pcpu_int &= ~value;
                s->gpio_acpu_int &= ~value;
                qemu_set_irq(s->irq, 0);
            }
            break;
        case 0x50: //GPIO_STATUS1_REG 
            s->gpio_status1 = value;
            break;
        case 0x54: //GPIO_STATUS1_W1TS_REG 
            s->gpio_status1 |= value;
            break;
        case 0x58: //GPIO_STATUS1_W1TC_REG 
            clearirq = 1;
            for (int i = 0; i < 8; i++) {
                if ((1 << i) & value) {
                    int int_type = (s->gpio_pin[i + 32] >> 7) & 7;
                    if ((int_type == 4 && !(s->gpio_in1 & (1 << i))) ||
                        (int_type == 5 && (s->gpio_in1 & (1 << i))))
                        clearirq = 0;
                }
            }
            if (clearirq) {
                s->gpio_status1 &= ~value;
                s->gpio_pcpu_int1 &= ~value;
                s->gpio_acpu_int1 &= ~value;
                qemu_set_irq(s->irq, 0);
            }
            break;
    }
    if (addr >= 0x88 && addr < 0x130) { //GPIO_PINXX_REG
        int n = (addr - 0x88) / 4;
        s->gpio_pin[n] = value;
    }
    else if (addr >= 0x130 && addr < 0x530) { //GPIO_FUNCY_IN_SEL_CFG_REG
        int n = (addr - 0x130) / 4;
        s->gpio_in_sel[n] = value;
        qemu_set_irq(s->gpios_sync[0], (0x1000 | n)); //report in sel cfg change
    }
    else if (addr >= 0x530 && addr < 0x5d0) { //GPIO_FUNCX_OUT_SEL_CFG_REG 
        int n = (addr - 0x530) / 4;
        s->gpio_out_sel[n] = value;
        qemu_set_irq(s->gpios_sync[0], (0x2000 | n)); ////report out sel cfg change
    }

    //printf("out 0x%04X in 0x%04X enable 0x%04X \n"  ,s->gpio_out, s->gpio_in, s->gpio_enable);

    if ((s->gpio_out != oldvalue)||(s->gpio_enable != oldenable)) {
        uint32_t diff = (s->gpio_out ^ oldvalue) | (s->gpio_enable ^ oldenable);
        for (int i = 0; i < 32; i++) {
            if (((1 << i) & diff)&&((1 << i) & s->gpio_enable)){
                qemu_set_irq(s->gpios[i], (s->gpio_out & (1 << i)) ? 1 : 0);
                if(s->gpio_out & (1 << i)){
                   s->gpio_in |= (1 << i);
                }else{
                   s->gpio_in &= ~(1 << i); 
                } 
            }
        }
    }
    if (s->gpio_enable != oldenable) {
        uint32_t diff =(s->gpio_enable ^ oldenable);
        for (int i = 0; i < 32; i++) {
            if ((1 << i) & diff){
                qemu_set_irq(s->gpios_dir[i], (s->gpio_enable & (1 << i)) ? 1 : 0); 
            }
        }
    }

    if ((s->gpio_out1 != oldvalue1)||(s->gpio_enable1 != oldenable1)) {
        uint32_t diff = (s->gpio_out1 ^ oldvalue1) | (s->gpio_enable1 ^ oldenable1);
        for (int i = 0; i < 2; i++) {
            if (((1 << i) & diff)&&((1 << i) & s->gpio_enable1)){
                qemu_set_irq(s->gpios[i + 32], (s->gpio_out1 & (1 << i)) ? 1 : 0);
                if(s->gpio_out1 & (1 << i)){
                   s->gpio_in1 |= (1 << i);
                }else{
                   s->gpio_in1 &= ~(1 << i);
                }
            }
        }
    }
    if (s->gpio_enable1 != oldenable1) {
        uint32_t diff = (s->gpio_enable1 ^ oldenable1);
        for (int i = 0; i < 2; i++) {
            if ((1 << i) & diff){
                qemu_set_irq(s->gpios_dir[i + 32], (s->gpio_enable1 & (1 << i)) ? 1 : 0);
            }
        }
    }
}

static const MemoryRegionOps gpio_ops = {
    .read = esp32_gpio_read,
    .write = esp32_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_gpio_reset_hold(Object *obj, ResetType type)
{
}

static void esp32_gpio_realize(DeviceState *dev, Error **errp)
{
}

static void esp32_gpio_init(Object *obj)
{
    Esp32GpioState *s = ESP32_GPIO(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    /* Set the default value for the strap_mode property */
    object_property_set_int(obj, "strap_mode", ESP32_STRAP_MODE_FLASH_BOOT, &error_fatal);

    memory_region_init_io(&s->iomem, obj, &gpio_ops, s,
                          TYPE_ESP32_GPIO, 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    qdev_init_gpio_out_named(DEVICE(s), &s->irq, SYSBUS_DEVICE_GPIO_IRQ, 1);
    qdev_init_gpio_out_named(DEVICE(s), s->gpios, ESP32_GPIOS, 34);
    qdev_init_gpio_out_named(DEVICE(s), s->gpios_dir, ESP32_GPIOS_DIR, 34);
    qdev_init_gpio_out_named(DEVICE(s), s->gpios_sync, ESP32_GPIOS_SYNC, 1);
    qdev_init_gpio_in_named(DEVICE(s), set_gpio, ESP32_GPIOS_IN, 40);
    s->gpio_in = 0x1;
    s->gpio_in1 = 0x8;
    for (intptr_t n = 0; n < 40; n++) {
        g_autofree char *name = g_strdup_printf("gpio%d", (int)n);
        object_property_add(obj, name, "bool", esp32_gpio_get_pin,
                            esp32_gpio_set_pin, NULL, (void *)n);
    }
}

static Property esp32_gpio_properties[] = {
    /* The strap_mode needs to be explicitly set in the instance init, thus, set
     * the default value to 0. */
    DEFINE_PROP_UINT32("strap_mode", Esp32GpioState, strap_mode, 0),
    /* Input levels the pins start with, one bit per pin (GPIO0-31, then
     * GPIO32-39), for running without PICSimLab driving them: e.g.
     * -global driver=esp32c3.gpio,property=gpio_in,value=0x3fffff lets every
     * input idle high, as with pull-ups, so an active-low button does not
     * read as held. Set in the instance init when not given. */
    DEFINE_PROP_UINT32("gpio_in", Esp32GpioState, gpio_in, 0),
    DEFINE_PROP_UINT32("gpio_in1", Esp32GpioState, gpio_in1, 0),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_gpio_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = esp32_gpio_reset_hold;
    dc->realize = esp32_gpio_realize;
    device_class_set_props(dc, esp32_gpio_properties);
}

static const TypeInfo esp32_gpio_info = {
    .name = TYPE_ESP32_GPIO,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32GpioState),
    .instance_init = esp32_gpio_init,
    .class_init = esp32_gpio_class_init,
    .class_size = sizeof(Esp32GpioClass),
};

static void esp32_gpio_register_types(void)
{
    type_register_static(&esp32_gpio_info);
}

type_init(esp32_gpio_register_types)
