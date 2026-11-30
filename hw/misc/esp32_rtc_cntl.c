/*
 * ESP32 RTC_CNTL (RTC block controller) device
 *
 * Copyright (c) 2019 Espressif Systems (Shanghai) Co. Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/crc32c.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/misc/esp32_reg.h"
#include "hw/misc/esp32_rtc_cntl.h"
#include "hw/gpio/esp32_gpio.h"

#define ESP32_RTC_PAD_POLL_NS (1 * SCALE_MS)

static const uint8_t esp32_rtc_io_gpio[ESP32_RTC_IO_COUNT] = {
    36, 37, 38, 39, 34, 35, 25, 26, 33, 32, 4, 0, 2, 15, 13, 12, 14, 27,
};

static void esp32_rtc_update_cpu_stall(Esp32RtcCntlState* s);
static void esp32_rtc_update_clk(Esp32RtcCntlState* s);
static void esp32_rtc_sleep(Esp32RtcCntlState* s);
static uint32_t esp32_rtc_mem_crc(Esp32RtcCntlState* s);

static uint64_t esp32_rtc_cntl_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    uint64_t r = 0;
    switch (addr) {
    case A_RTC_CNTL_OPTIONS0:
        r = s->options0_reg;
        break;
    case A_RTC_CNTL_SLP_TIMER0:
        r = s->slp_timer0_reg;
        break;
    case A_RTC_CNTL_SLP_TIMER1:
        r = s->slp_timer1_reg;
        break;
    case A_RTC_CNTL_TIME_UPDATE:
        r = R_RTC_CNTL_TIME_UPDATE_VALID_MASK;
        break;
    case A_RTC_CNTL_TIME0:
        r = s->time_reg & UINT32_MAX;
        break;
    case A_RTC_CNTL_TIME1:
        r = s->time_reg >> 32;
        break;
    case A_RTC_CNTL_STATE0:
        r = s->state0_reg;
        break;

    case A_RTC_CNTL_RESET_STATE:
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, RESET_CAUSE_PROCPU, s->reset_cause[0]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, RESET_CAUSE_APPCPU, s->reset_cause[1]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, PROCPU_STAT_VECTOR_SEL, s->stat_vector_sel[0]);
        r = FIELD_DP32(r, RTC_CNTL_RESET_STATE, APPCPU_STAT_VECTOR_SEL, s->stat_vector_sel[1]);
        break;
    case A_RTC_CNTL_WAKEUP_STATE:
        r = FIELD_DP32(r, RTC_CNTL_WAKEUP_STATE, WAKEUP_ENA, s->wakeup_ena);
        r = FIELD_DP32(r, RTC_CNTL_WAKEUP_STATE, WAKEUP_CAUSE, s->wakeup_cause);
        break;

    case A_RTC_CNTL_STORE0:
    case A_RTC_CNTL_STORE1:
    case A_RTC_CNTL_STORE2:
    case A_RTC_CNTL_STORE3:
        r = s->scratch_reg[(addr - A_RTC_CNTL_STORE0) / 4];
        break;

    case A_RTC_CNTL_EXT_WAKEUP_CONF:
        r = s->ext_wakeup_conf_reg;
        break;

    case A_RTC_CNTL_CLK_CONF:
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, SOC_CLK_SEL, s->soc_clk);
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, FAST_CLK_RTC_SEL, s->rtc_fastclk);
        r = FIELD_DP32(r, RTC_CNTL_CLK_CONF, ANA_CLK_RTC_SEL, s->rtc_slowclk);
        break;

    case A_RTC_CNTL_DIG_PWC:
        r = s->dig_pwc_reg;
        break;

    case A_RTC_CNTL_SW_CPU_STALL:
        r = s->sw_cpu_stall_reg;
        break;

    case A_RTC_CNTL_STORE4:
    case A_RTC_CNTL_STORE5:
    case A_RTC_CNTL_STORE6:
    case A_RTC_CNTL_STORE7:
        r = s->scratch_reg[(addr - A_RTC_CNTL_STORE4) / 4 + 4];
        break;

    case A_RTC_CNTL_EXT_WAKEUP1:
        r = FIELD_DP32(r, RTC_CNTL_EXT_WAKEUP1, SEL, s->ext_wakeup1_sel);
        break;
    case A_RTC_CNTL_EXT_WAKEUP1_STATUS:
        r = s->ext_wakeup1_status;
        break;

    case A_RTC_CNTL_MEM_CONF:
        r = FIELD_DP32(s->mem_conf_reg, RTC_CNTL_MEM_CONF, CRC_FINISH, s->mem_crc_finish);
        break;
    case A_RTC_CNTL_MEM_CRC_RES:
        r = s->mem_crc;
        break;
    }
    return r;
}

static void esp32_rtc_cntl_write(void *opaque, hwaddr addr, uint64_t value,
                                 unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    switch (addr) {
    case A_RTC_CNTL_OPTIONS0:
        if (value & R_RTC_CNTL_OPTIONS0_SW_SYS_RESET_MASK) {
            s->reset_cause[0] = ESP32_SW_SYS_RESET;
            s->reset_cause[1] = ESP32_SW_SYS_RESET;
            qemu_irq_pulse(s->dig_reset_req);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_SYS_RESET_MASK);
        }
        if (value & R_RTC_CNTL_OPTIONS0_SW_APPCPU_RESET_MASK) {
            s->reset_cause[1] = ESP32_SW_CPU_RESET;
            qemu_irq_pulse(s->cpu_reset_req[1]);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_APPCPU_RESET_MASK);
        }
        if (value & R_RTC_CNTL_OPTIONS0_SW_PROCPU_RESET_MASK) {
            s->reset_cause[0] = ESP32_SW_CPU_RESET;
            qemu_irq_pulse(s->cpu_reset_req[0]);
            value &= ~(R_RTC_CNTL_OPTIONS0_SW_PROCPU_RESET_MASK);
        }
        s->options0_reg = value;
        esp32_rtc_update_cpu_stall(s);
        break;

    case A_RTC_CNTL_SLP_TIMER0:
        s->slp_timer0_reg = value;
        break;
    case A_RTC_CNTL_SLP_TIMER1:
        s->slp_timer1_reg = value;
        break;

    case A_RTC_CNTL_TIME_UPDATE:
        if (value & R_RTC_CNTL_TIME_UPDATE_UPDATE_MASK) {
            s->time_reg = muldiv64(
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->time_base_ns,
                s->rtc_slowclk_freq, NANOSECONDS_PER_SECOND);
        }
        break;

    case A_RTC_CNTL_STATE0:
        s->state0_reg = value;
        if (FIELD_EX32(value, RTC_CNTL_STATE0, SLEEP_EN) && !s->sleeping) {
            esp32_rtc_sleep(s);
        }
        break;

    case A_RTC_CNTL_RESET_STATE:
        s->stat_vector_sel[0] = FIELD_EX32(value, RTC_CNTL_RESET_STATE,
                                           PROCPU_STAT_VECTOR_SEL);
        s->stat_vector_sel[1] = FIELD_EX32(value, RTC_CNTL_RESET_STATE,
                                           APPCPU_STAT_VECTOR_SEL);
        break;
    case A_RTC_CNTL_WAKEUP_STATE:
        s->wakeup_ena = FIELD_EX32(value, RTC_CNTL_WAKEUP_STATE, WAKEUP_ENA);
        break;

    case A_RTC_CNTL_STORE0:
    case A_RTC_CNTL_STORE1:
    case A_RTC_CNTL_STORE2:
    case A_RTC_CNTL_STORE3:
        s->scratch_reg[(addr - A_RTC_CNTL_STORE0) / 4] = value;
        break;

    case A_RTC_CNTL_EXT_WAKEUP_CONF:
        s->ext_wakeup_conf_reg = value;
        break;

    case A_RTC_CNTL_CLK_CONF:
        s->soc_clk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, SOC_CLK_SEL);
        s->rtc_fastclk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, FAST_CLK_RTC_SEL);
        s->rtc_slowclk = FIELD_EX32(value, RTC_CNTL_CLK_CONF, ANA_CLK_RTC_SEL);
        esp32_rtc_update_clk(s);
        break;

    case A_RTC_CNTL_DIG_PWC:
        s->dig_pwc_reg = value;
        break;

    case A_RTC_CNTL_SW_CPU_STALL:
        s->sw_cpu_stall_reg = value;
        esp32_rtc_update_cpu_stall(s);
        break;

    case A_RTC_CNTL_STORE4:
    case A_RTC_CNTL_STORE5:
    case A_RTC_CNTL_STORE6:
    case A_RTC_CNTL_STORE7:
        s->scratch_reg[(addr - A_RTC_CNTL_STORE4) / 4 + 4] = value;
        break;

    case A_RTC_CNTL_EXT_WAKEUP1:
        s->ext_wakeup1_sel = FIELD_EX32(value, RTC_CNTL_EXT_WAKEUP1, SEL);
        if (FIELD_EX32(value, RTC_CNTL_EXT_WAKEUP1, STATUS_CLR)) {
            s->ext_wakeup1_status = 0;
        }
        break;

    case A_RTC_CNTL_MEM_CONF:
        s->mem_conf_reg = FIELD_DP32(value, RTC_CNTL_MEM_CONF, CRC_FINISH, 0);
        s->mem_crc_finish = FIELD_EX32(value, RTC_CNTL_MEM_CONF, CRC_START);
        if (s->mem_crc_finish) {
            s->mem_crc = esp32_rtc_mem_crc(s);
        }
        break;
    }
}

static uint64_t esp32_rtc_io_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    return s->rtc_io_ext_wakeup0_reg;
}

static void esp32_rtc_io_write(void *opaque, hwaddr addr, uint64_t value,
                               unsigned int size)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    s->rtc_io_ext_wakeup0_reg = value & R_RTC_IO_EXT_WAKEUP0_SEL_MASK;
}

static void esp32_rtc_update_cpu_stall(Esp32RtcCntlState* s)
{
    uint32_t procpu_stall = (FIELD_EX32(s->sw_cpu_stall_reg, RTC_CNTL_SW_CPU_STALL, PROCPU_C1) << 2) |
                            (FIELD_EX32(s->options0_reg, RTC_CNTL_OPTIONS0, SW_STALL_PROCPU_C0));

    uint32_t appcpu_stall = (FIELD_EX32(s->sw_cpu_stall_reg, RTC_CNTL_SW_CPU_STALL, APPCPU_C1) << 2) |
                            (FIELD_EX32(s->options0_reg, RTC_CNTL_OPTIONS0, SW_STALL_APPCPU_C0));

    const uint32_t stall_magic_val = 0x86;

    s->cpu_stall_state[0] = procpu_stall == stall_magic_val || s->sleeping;
    s->cpu_stall_state[1] = appcpu_stall == stall_magic_val || s->sleeping;

    qemu_set_irq(s->cpu_stall_req[0], s->cpu_stall_state[0]);
    qemu_set_irq(s->cpu_stall_req[1], s->cpu_stall_state[1]);
}

static uint32_t esp32_rtc_mem_crc(Esp32RtcCntlState* s)
{
    uint64_t size = s->fast_mem ? memory_region_size(s->fast_mem) : 0;
    uint64_t start = FIELD_EX32(s->mem_conf_reg, RTC_CNTL_MEM_CONF, CRC_ADDR) * 4;
    uint64_t length = FIELD_EX32(s->mem_conf_reg, RTC_CNTL_MEM_CONF, CRC_LEN) * 4;

    if (start >= size) {
        return 0;
    }
    length = MIN(length, size - start);
    return crc32c(0xffffffff, (uint8_t *)memory_region_get_ram_ptr(s->fast_mem) + start, length);
}

static bool esp32_rtc_pad_level(Esp32RtcCntlState* s, int channel)
{
    int n = esp32_rtc_io_gpio[channel];
    return n < 32 ? (s->gpio->gpio_in >> n) & 1 : (s->gpio->gpio_in1 >> (n - 32)) & 1;
}

static uint32_t esp32_rtc_pad_wakeups(Esp32RtcCntlState* s, uint32_t *ext1_pads)
{
    uint32_t cause = 0;

    if (s->wakeup_ena & ESP32_RTC_EXT0_TRIG_EN) {
        int channel = FIELD_EX32(s->rtc_io_ext_wakeup0_reg, RTC_IO_EXT_WAKEUP0, SEL);
        bool level = FIELD_EX32(s->ext_wakeup_conf_reg, RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP0_LV);
        if (channel < ESP32_RTC_IO_COUNT && esp32_rtc_pad_level(s, channel) == level) {
            cause |= ESP32_RTC_EXT0_TRIG_EN;
        }
    }
    if ((s->wakeup_ena & ESP32_RTC_EXT1_TRIG_EN) && s->ext_wakeup1_sel) {
        bool any_high = FIELD_EX32(s->ext_wakeup_conf_reg, RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP1_LV);
        uint32_t high = 0;
        for (int channel = 0; channel < ESP32_RTC_IO_COUNT; channel++) {
            if ((s->ext_wakeup1_sel & BIT(channel)) && esp32_rtc_pad_level(s, channel)) {
                high |= BIT(channel);
            }
        }
        if (any_high ? high != 0 : high == 0) {
            cause |= ESP32_RTC_EXT1_TRIG_EN;
            *ext1_pads = any_high ? high : s->ext_wakeup1_sel;
        }
    }
    return cause;
}

static void esp32_rtc_wakeup(Esp32RtcCntlState* s, uint32_t cause)
{
    timer_del(&s->wakeup_timer);
    timer_del(&s->pad_timer);
    s->sleeping = false;
    s->state0_reg = FIELD_DP32(s->state0_reg, RTC_CNTL_STATE0, SLEEP_EN, 0);
    s->wakeup_cause = cause;
    esp32_rtc_update_cpu_stall(s);
    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        s->reset_cause[i] = ESP32_DEEPSLEEP_RESET;
    }
    qemu_irq_pulse(s->dig_reset_req);
}

static void esp32_rtc_wakeup_timer_cb(void *opaque)
{
    esp32_rtc_wakeup(ESP32_RTC_CNTL(opaque), ESP32_RTC_TIMER_TRIG_EN);
}

static void esp32_rtc_pad_timer_cb(void *opaque)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(opaque);
    uint32_t ext1_pads = 0;
    uint32_t cause = esp32_rtc_pad_wakeups(s, &ext1_pads);

    if (cause) {
        s->ext_wakeup1_status = ext1_pads;
        esp32_rtc_wakeup(s, cause);
    } else {
        timer_mod(&s->pad_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ESP32_RTC_PAD_POLL_NS);
    }
}

static void esp32_rtc_sleep(Esp32RtcCntlState* s)
{
    if (!FIELD_EX32(s->dig_pwc_reg, RTC_CNTL_DIG_PWC, DG_WRAP_PD_EN)) {
        qemu_log_mask(LOG_UNIMP, "%s: light sleep is not modelled\n", __func__);
        return;
    }
    s->sleeping = true;
    esp32_rtc_update_cpu_stall(s);
    if (s->wakeup_ena & ESP32_RTC_TIMER_TRIG_EN) {
        uint64_t ticks = ((uint64_t)FIELD_EX32(s->slp_timer1_reg, RTC_CNTL_SLP_TIMER1, SLP_VAL_HI) << 32) |
                         s->slp_timer0_reg;
        timer_mod(&s->wakeup_timer, s->time_base_ns +
                  muldiv64(ticks, NANOSECONDS_PER_SECOND, s->rtc_slowclk_freq));
    }
    if (s->gpio && (s->wakeup_ena & (ESP32_RTC_EXT0_TRIG_EN | ESP32_RTC_EXT1_TRIG_EN))) {
        timer_mod(&s->pad_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
}

static void esp32_rtc_update_clk(Esp32RtcCntlState* s)
{
    const uint32_t slowclk_freq[] = {150000, 32768, 8000000/256};
    const uint32_t fastclk_freq[] = {s->xtal_apb_freq / 4, 8000000};
    s->rtc_slowclk_freq = slowclk_freq[s->rtc_slowclk];
    s->rtc_fastclk_freq = fastclk_freq[s->rtc_fastclk];
    qemu_irq_pulse(s->clk_update);
}

static const MemoryRegionOps esp32_rtc_cntl_ops = {
    .read =  esp32_rtc_cntl_read,
    .write = esp32_rtc_cntl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static const MemoryRegionOps esp32_rtc_io_ops = {
    .read =  esp32_rtc_io_read,
    .write = esp32_rtc_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32_rtc_cntl_reset_hold(Object *obj, ResetType type)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);

    s->time_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    timer_del(&s->wakeup_timer);
    timer_del(&s->pad_timer);
    s->sleeping = false;
    s->slp_timer0_reg = 0;
    s->slp_timer1_reg = 0;
    s->state0_reg = 0;
    s->wakeup_ena = 0;
    s->wakeup_cause = 0;
    s->ext_wakeup_conf_reg = 0;
    s->dig_pwc_reg = 0;
    s->ext_wakeup1_sel = 0;
    s->ext_wakeup1_status = 0;
    s->rtc_io_ext_wakeup0_reg = 0;
    s->mem_conf_reg = 0;
    s->mem_crc = 0;
    s->mem_crc_finish = false;
    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        s->reset_cause[i] = ESP32_POWERON_RESET;
    }
}

static void esp32_rtc_cntl_reset_exit(Object *obj, ResetType type)
{
    esp32_rtc_update_cpu_stall(ESP32_RTC_CNTL(obj));
}

static void esp32_rtc_cntl_realize(DeviceState *dev, Error **errp)
{
}

static void esp32_rtc_cntl_init(Object *obj)
{
    Esp32RtcCntlState *s = ESP32_RTC_CNTL(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32_rtc_cntl_ops, s,
                          TYPE_ESP32_RTC_CNTL, ESP32_RTC_CNTL_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    memory_region_init_io(&s->rtc_io_iomem, obj, &esp32_rtc_io_ops, s,
                          TYPE_ESP32_RTC_CNTL ".rtc_io", 4);
    sysbus_init_mmio(sbd, &s->rtc_io_iomem);
    sysbus_init_irq(sbd, &s->irq);
    timer_init_ns(&s->wakeup_timer, QEMU_CLOCK_VIRTUAL, esp32_rtc_wakeup_timer_cb, s);
    timer_init_ns(&s->pad_timer, QEMU_CLOCK_VIRTUAL, esp32_rtc_pad_timer_cb, s);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->dig_reset_req, ESP32_RTC_DIG_RESET_GPIO, 1);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->cpu_reset_req[0], ESP32_RTC_CPU_RESET_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->cpu_stall_req[0], ESP32_RTC_CPU_STALL_GPIO, ESP32_CPU_COUNT);
    qdev_init_gpio_out_named(DEVICE(sbd), &s->clk_update, ESP32_RTC_CLK_UPDATE_GPIO, 1);

    for (int i = 0; i < ESP32_CPU_COUNT; ++i) {
        s->reset_cause[i] = ESP32_POWERON_RESET;
        s->stat_vector_sel[i] = true;
    }

    s->rtc_slowclk = ESP32_SLOW_CLK_RC;
    s->rtc_fastclk = ESP32_FAST_CLK_8M;
    s->soc_clk = ESP32_SOC_CLK_XTAL;
    s->xtal_apb_freq = 40000000;
    s->pll_apb_freq = 80000000;
    esp32_rtc_update_clk(s);
}

static Property esp32_rtc_cntl_properties[] = {
    DEFINE_PROP_LINK("gpio", Esp32RtcCntlState, gpio, TYPE_ESP32_GPIO, Esp32GpioState *),
    DEFINE_PROP_LINK("fast-mem", Esp32RtcCntlState, fast_mem, TYPE_MEMORY_REGION, MemoryRegion *),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_rtc_cntl_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = esp32_rtc_cntl_reset_hold;
    rc->phases.exit = esp32_rtc_cntl_reset_exit;
    dc->realize = esp32_rtc_cntl_realize;
    device_class_set_props(dc, esp32_rtc_cntl_properties);
}

static const TypeInfo esp32_rtc_cntl_info = {
    .name = TYPE_ESP32_RTC_CNTL,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32RtcCntlState),
    .instance_init = esp32_rtc_cntl_init,
    .class_init = esp32_rtc_cntl_class_init
};

static void esp32_rtc_cntl_register_types(void)
{
    type_register_static(&esp32_rtc_cntl_info);
}

type_init(esp32_rtc_cntl_register_types)
