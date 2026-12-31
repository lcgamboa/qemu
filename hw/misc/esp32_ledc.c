#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/irq.h"
#include "hw/misc/esp32_ledc.h"

#define ESP32_LEDC_REGS_SIZE (A_LEDC_CONF_REG + 4)

static uint64_t esp32_ledc_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32LEDCState *s = ESP32_LEDC(opaque);
    uint64_t r = 0;

    if (addr < ESP32_LEDC_CHANNELS_END) {
        Esp32LEDCFade *fade = &s->fade[addr / ESP32_LEDC_CHANNEL_REGS];

        switch (addr % ESP32_LEDC_CHANNEL_REGS) {
        case A_LEDC_HSCH0_DUTY_REG:
            return fade->duty;
        case A_LEDC_HSCH0_CONF1_REG:
            return fade->conf1;
        case A_LEDC_HSCH0_DUTY_R_REG:
            return fade->duty_r;
        }
    }

    switch (addr) {
    case A_LEDC_CONF_REG:
        r = s->conf_reg;
        break;

    case A_LEDC_INT_RAW_REG:
        r = s->int_raw;
        break;

    case A_LEDC_INT_ST_REG:
        r = s->int_raw & s->int_ena;
        break;

    case A_LEDC_INT_ENA_REG:
        r = s->int_ena;
        break;

    case A_LEDC_HSTIMER0_CONF_REG ... A_LEDC_LSTIMER3_CONF_REG:
        r = s->timer_conf_reg[(addr - A_LEDC_HSTIMER0_CONF_REG) / 0x8];
        break;

    case A_LEDC_HSCH0_CONF0_REG:
    case A_LEDC_HSCH1_CONF0_REG:
    case A_LEDC_HSCH2_CONF0_REG:
    case A_LEDC_HSCH3_CONF0_REG:
    case A_LEDC_HSCH4_CONF0_REG:
    case A_LEDC_HSCH5_CONF0_REG:
    case A_LEDC_HSCH6_CONF0_REG:
    case A_LEDC_HSCH7_CONF0_REG:
    case A_LEDC_LSCH0_CONF0_REG:
    case A_LEDC_LSCH1_CONF0_REG:
    case A_LEDC_LSCH2_CONF0_REG:
    case A_LEDC_LSCH3_CONF0_REG:
    case A_LEDC_LSCH4_CONF0_REG:
    case A_LEDC_LSCH5_CONF0_REG:
    case A_LEDC_LSCH6_CONF0_REG:
    case A_LEDC_LSCH7_CONF0_REG:
        r = s->channel_conf0_reg[(addr - A_LEDC_HSCH0_CONF0_REG) / 0x14];
        break;
    }
    return r;
}

static uint32_t esp32_ledc_get_percent(Esp32LEDCState *s, uint32_t value, int  channel)
{
    uint32_t duty_val =  (value >> 4) & ((1 << 20) - 1);
    uint32_t duty_res = 0;
    if (channel < 8) {
        /* get duty res for the high speed channel from high speed timer */
        duty_res = s->duty_res[(s->channel_conf0_reg[channel] & ((1 << 2) - 1))];
    } else {
        /* get duty res for the low speed channel from low speed timer */
        duty_res = s->duty_res[((s->channel_conf0_reg[channel]) & ((1 << 2) - 1)) + 4];
    }
    if(duty_res){
        s->duty[channel] = (100.0 * (value & ((1 << 24) - 1))) / (16.0 * ((2 << (duty_res - 1)) - 1));
    }
    else{
        s->duty[channel] = 0;
    }
    return duty_res ? (100 * duty_val / ((2 << (duty_res - 1)) - 1)) : 0;
}

/* The clock a timer divides, in Hz: timers 0 to 3 are the high-speed ones */
static uint32_t esp32_ledc_timer_clk(Esp32LEDCState *s, int timer)
{
    if (!(s->timer_conf_reg[timer] & LEDC_TIMER_TICK_SEL)) {
        return 1000000;     /* REF_TICK */
    }
    if (timer < 4 || (s->conf_reg & LEDC_APB_CLK_SEL)) {
        return 80000000;    /* APB_CLK */
    }
    return 8000000;         /* RC_FAST_CLK */
}

/* The divider, 8 of its 18 bits a fraction, times the counter's range */
static uint64_t esp32_ledc_timer_ticks(Esp32LEDCState *s, int timer)
{
    uint32_t conf = s->timer_conf_reg[timer];
    uint32_t duty_res = extract32(conf, 0, 5);

    return duty_res ? (uint64_t)extract32(conf, 5, 18) << duty_res : 0;
}

static void esp32_ledc_update_freq(Esp32LEDCState *s, int timer)
{
    uint64_t ticks = esp32_ledc_timer_ticks(s, timer);

    if (ticks) {
        s->duty_res[timer] = extract32(s->timer_conf_reg[timer], 0, 5);
        s->freq[timer] = esp32_ledc_timer_clk(s, timer) * 256ull / ticks;
    }
}

static void esp32_ledc_show(Esp32LEDCState *s, int channel, uint32_t value)
{
    LEDState *led = &s->led[channel];

    led_set_intensity(led, esp32_ledc_get_percent(s, value, channel));
    qemu_set_irq(s->ledc_sync[0],
                 0x5000 | (channel << 8) | led_get_intensity(led));
}

static void esp32_ledc_update_irq(Esp32LEDCState *s)
{
    qemu_set_irq(s->irq, (s->int_raw & s->int_ena) != 0);
}

static void esp32_ledc_fade_end(void *opaque)
{
    Esp32LEDCFade *fade = opaque;
    Esp32LEDCState *s = fade->ledc;
    int channel = fade - s->fade;

    fade->duty_r = fade->duty_end;
    esp32_ledc_show(s, channel, fade->duty_r);
    s->int_raw |= 1u << (LEDC_DUTY_CHNG_END_SHIFT + channel);
    esp32_ledc_update_irq(s);
}

/*
 * DUTY_START: from DUTY, DUTY_NUM steps of DUTY_SCALE, one each DUTY_CYCLE
 * periods of the channel's timer. The settings are those CONF1 has now: the
 * hardware does not support changing them until the fade has ended. Only the
 * end is worked out, not the steps on the way. A timer never set up does not
 * count, so its fade does not end.
 */
static void esp32_ledc_fade_start(Esp32LEDCState *s, int channel)
{
    Esp32LEDCFade *fade = &s->fade[channel];
    uint32_t num = extract32(fade->conf1, 20, 10);
    uint32_t cycle = extract32(fade->conf1, 10, 10);
    uint32_t change = (num * extract32(fade->conf1, 0, 10)) << 4;
    int timer = extract32(s->channel_conf0_reg[channel], 0, 2)
                + (channel < 8 ? 0 : 4);
    uint64_t period_ns = esp32_ledc_timer_ticks(s, timer)
                         * (NANOSECONDS_PER_SECOND / 256)
                         / esp32_ledc_timer_clk(s, timer);

    fade->duty_r = fade->duty;
    fade->duty_end = (fade->conf1 & LEDC_DUTY_INC ? fade->duty + change
                                                  : fade->duty - change)
                     & LEDC_DUTY_MASK;
    if (period_ns) {
        timer_mod(&fade->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                                + MAX(num * cycle, 1) * period_ns);
    } else {
        timer_del(&fade->timer);
    }
}

static void esp32_ledc_write(void *opaque, hwaddr addr,
                            uint64_t value, unsigned int size)
{
    Esp32LEDCState *s = ESP32_LEDC(opaque);
    int channel = addr / ESP32_LEDC_CHANNEL_REGS;

    if (addr < ESP32_LEDC_CHANNELS_END
        && addr % ESP32_LEDC_CHANNEL_REGS == A_LEDC_HSCH0_CONF1_REG) {
        s->fade[channel].conf1 = value & ~LEDC_DUTY_START;
        if (value & LEDC_DUTY_START) {
            esp32_ledc_fade_start(s, channel);
        }
        return;
    }

    switch (addr) {
    case A_LEDC_CONF_REG:
        s->conf_reg = value;
        for (int i = 4; i < ESP32_LEDC_TIMER_CNT; i++) {
            esp32_ledc_update_freq(s, i);
        }
        break;

    case A_LEDC_INT_ENA_REG:
        s->int_ena = value;
        esp32_ledc_update_irq(s);
        break;

    case A_LEDC_INT_CLR_REG:
        s->int_raw &= ~value;
        esp32_ledc_update_irq(s);
        break;

    case A_LEDC_HSTIMER0_CONF_REG ... A_LEDC_LSTIMER3_CONF_REG: {
        int timer = (addr - A_LEDC_HSTIMER0_CONF_REG) / 0x8;

        s->timer_conf_reg[timer] = value;
        esp32_ledc_update_freq(s, timer);
        break;
    }

    case A_LEDC_HSCH0_CONF0_REG:
    case A_LEDC_HSCH1_CONF0_REG:
    case A_LEDC_HSCH2_CONF0_REG:
    case A_LEDC_HSCH3_CONF0_REG:
    case A_LEDC_HSCH4_CONF0_REG:
    case A_LEDC_HSCH5_CONF0_REG:
    case A_LEDC_HSCH6_CONF0_REG:
    case A_LEDC_HSCH7_CONF0_REG:
    case A_LEDC_LSCH0_CONF0_REG:
    case A_LEDC_LSCH1_CONF0_REG:
    case A_LEDC_LSCH2_CONF0_REG:
    case A_LEDC_LSCH3_CONF0_REG:
    case A_LEDC_LSCH4_CONF0_REG:
    case A_LEDC_LSCH5_CONF0_REG:
    case A_LEDC_LSCH6_CONF0_REG:
    case A_LEDC_LSCH7_CONF0_REG:
        s->channel_conf0_reg[(addr - A_LEDC_HSCH0_CONF0_REG) / 0x14] = value;
        break;

    case A_LEDC_HSCH0_DUTY_REG:
    case A_LEDC_HSCH1_DUTY_REG:
    case A_LEDC_HSCH2_DUTY_REG:
    case A_LEDC_HSCH3_DUTY_REG:
    case A_LEDC_HSCH4_DUTY_REG:
    case A_LEDC_HSCH5_DUTY_REG:
    case A_LEDC_HSCH6_DUTY_REG:
    case A_LEDC_HSCH7_DUTY_REG:
    case A_LEDC_LSCH0_DUTY_REG:
    case A_LEDC_LSCH1_DUTY_REG:
    case A_LEDC_LSCH2_DUTY_REG:
    case A_LEDC_LSCH3_DUTY_REG:
    case A_LEDC_LSCH4_DUTY_REG:
    case A_LEDC_LSCH5_DUTY_REG:
    case A_LEDC_LSCH6_DUTY_REG:
    case A_LEDC_LSCH7_DUTY_REG:
        s->fade[channel].duty = value & LEDC_DUTY_MASK;
        esp32_ledc_show(s, channel, value);
        break;
    }

}

static const MemoryRegionOps esp32_ledc_ops = {
        .read =  esp32_ledc_read,
        .write = esp32_ledc_write,
        .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_ledc_realize(DeviceState *dev, Error **errp)
{
    Esp32LEDCState *s = ESP32_LEDC(dev);
    for (int i = 0; i < ESP32_LEDC_CHANNEL_CNT; i++) {
        qdev_realize(DEVICE(&s->led[i]), NULL, &error_fatal);
    }
}

static void esp32_ledc_init(Object *obj)
{
    Esp32LEDCState *s = ESP32_LEDC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    qdev_init_gpio_out_named(DEVICE(s), s->ledc_sync, ESP32_LEDC_SYNC, 1);
    memory_region_init_io(&s->iomem, obj, &esp32_ledc_ops, s,
                          TYPE_ESP32_LEDC, ESP32_LEDC_REGS_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    for (int i = 0; i < ESP32_LEDC_CHANNEL_CNT; i++) {
        object_initialize_child(obj, g_strdup_printf("led%d", i + 1), &s->led[i], TYPE_LED);
        s->led[i].color = (char *)"blue";
        s->fade[i].ledc = s;
        timer_init_ns(&s->fade[i].timer, QEMU_CLOCK_VIRTUAL,
                      esp32_ledc_fade_end, &s->fade[i]);
    }
}

static void esp32_ledc_reset_hold(Object *obj, ResetType type)
{
    Esp32LEDCState *s = ESP32_LEDC(obj);

    s->conf_reg = 0;
    s->int_raw = 0;
    s->int_ena = 0;
    for (int i = 0; i < ESP32_LEDC_TIMER_CNT; i++) {
        s->timer_conf_reg[i] = LEDC_TIMER_RST;
        s->duty_res[i] = 0;
        s->freq[i] = 0;
    }
    for (int i = 0; i < ESP32_LEDC_CHANNEL_CNT; i++) {
        Esp32LEDCFade *fade = &s->fade[i];

        timer_del(&fade->timer);
        fade->conf1 = LEDC_DUTY_INC;
        fade->duty = 0;
        fade->duty_r = 0;
        fade->duty_end = 0;
        s->channel_conf0_reg[i] = 0;
        s->duty[i] = 0;
        led_set_intensity(&s->led[i], 0);
    }
    esp32_ledc_update_irq(s);
}

static void esp32_ledc_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = esp32_ledc_realize;
    rc->phases.hold = esp32_ledc_reset_hold;
}

static const TypeInfo esp32_ledc_info = {
        .name = TYPE_ESP32_LEDC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(Esp32LEDCState),
        .instance_init = esp32_ledc_init,
        .class_init = esp32_ledc_class_init
};

static void esp32_ledc_register_types(void)
{
    type_register_static(&esp32_ledc_info);
}

type_init(esp32_ledc_register_types)
