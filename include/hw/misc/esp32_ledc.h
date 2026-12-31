#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/misc/esp32_reg.h"
#include "hw/misc/led.h"
#include "qemu/timer.h"

#define TYPE_ESP32_LEDC "misc.esp32.ledc"
#define ESP32_LEDC(obj) OBJECT_CHECK(Esp32LEDCState, (obj), TYPE_ESP32_LEDC)
#define ESP32_LEDC_TIMER_CNT 8
#define ESP32_LEDC_CHANNEL_CNT 16

typedef struct Esp32LEDCState Esp32LEDCState;

/* A channel's duty and the fade it is in */
typedef struct Esp32LEDCFade {
    Esp32LEDCState *ledc;
    QEMUTimer timer;    /* runs out as the fade ends */
    uint32_t conf1;     /* CONF1_REG, DUTY_START reading 0 */
    uint32_t duty;      /* DUTY_REG: where the next fade starts from */
    uint32_t duty_r;    /* DUTY_R_REG: the duty now */
    uint32_t duty_end;  /* where the fade that runs ends */
} Esp32LEDCFade;

struct Esp32LEDCState {
    SysBusDevice parent_object;
    MemoryRegion iomem;
    uint32_t conf_reg;
    uint32_t duty_res[ESP32_LEDC_TIMER_CNT];
    uint32_t freq[ESP32_LEDC_TIMER_CNT];
    uint32_t timer_conf_reg[ESP32_LEDC_TIMER_CNT];
    uint32_t channel_conf0_reg[ESP32_LEDC_CHANNEL_CNT];
    float duty[ESP32_LEDC_CHANNEL_CNT];
    LEDState led[ESP32_LEDC_CHANNEL_CNT];
    qemu_irq ledc_sync[1];
    qemu_irq irq;
    Esp32LEDCFade fade[ESP32_LEDC_CHANNEL_CNT];
    uint32_t int_raw;
    uint32_t int_ena;
};

REG32(LEDC_CONF_REG, 0x190)

#define ESP32_LEDC_SYNC "esp32_ledc_sync"

#define LEDC_REG_GROUP(name, base) \
    REG32(name ## _CONF0_REG, (base)) \
    REG32(name ## _CONF1_REG, ((base) + 0x00C)) \
    REG32(name ## _DUTY_REG, ((base) + 0x008)) \
    REG32(name ## _DUTY_R_REG, ((base) + 0x010))

#define LEDC_TIMER_REG_GROUP(name, base) \
    REG32(name ## _CONF_REG, (base)) \
    REG32(name ## _VALUE_REG, ((base) + 0x004))

LEDC_REG_GROUP(LEDC_HSCH0, 0x000)
LEDC_REG_GROUP(LEDC_HSCH1, 0x014)
LEDC_REG_GROUP(LEDC_HSCH2, 0x028)
LEDC_REG_GROUP(LEDC_HSCH3, 0x03C)
LEDC_REG_GROUP(LEDC_HSCH4, 0x050)
LEDC_REG_GROUP(LEDC_HSCH5, 0x064)
LEDC_REG_GROUP(LEDC_HSCH6, 0x078)
LEDC_REG_GROUP(LEDC_HSCH7, 0x08C)

LEDC_REG_GROUP(LEDC_LSCH0, 0x0A0)
LEDC_REG_GROUP(LEDC_LSCH1, 0x0B4)
LEDC_REG_GROUP(LEDC_LSCH2, 0x0C8)
LEDC_REG_GROUP(LEDC_LSCH3, 0x0DC)
LEDC_REG_GROUP(LEDC_LSCH4, 0x0F0)
LEDC_REG_GROUP(LEDC_LSCH5, 0x104)
LEDC_REG_GROUP(LEDC_LSCH6, 0x118)
LEDC_REG_GROUP(LEDC_LSCH7, 0x12C)

LEDC_TIMER_REG_GROUP(LEDC_HSTIMER0, 0x140)
LEDC_TIMER_REG_GROUP(LEDC_HSTIMER1, 0x148)
LEDC_TIMER_REG_GROUP(LEDC_HSTIMER2, 0x150)
LEDC_TIMER_REG_GROUP(LEDC_HSTIMER3, 0x158)

LEDC_TIMER_REG_GROUP(LEDC_LSTIMER0, 0x160)
LEDC_TIMER_REG_GROUP(LEDC_LSTIMER1, 0x168)
LEDC_TIMER_REG_GROUP(LEDC_LSTIMER2, 0x170)
LEDC_TIMER_REG_GROUP(LEDC_LSTIMER3, 0x178)

/* Each channel's registers are this far apart, the high-speed channels first */
#define ESP32_LEDC_CHANNEL_REGS 0x14
#define ESP32_LEDC_CHANNELS_END \
    (ESP32_LEDC_CHANNEL_CNT * ESP32_LEDC_CHANNEL_REGS)

/* Fields of CONF1, the same for each channel */
#define LEDC_DUTY_START             (1u << 31)
#define LEDC_DUTY_INC               (1u << 30)
/* DUTY and DUTY_R: 21 bits of duty and 4 of dithering */
#define LEDC_DUTY_MASK              0x1ffffff
/* Fields of a timer's CONF; TICK_SEL is 1 for APB_CLK or SLOW_CLOCK */
#define LEDC_TIMER_TICK_SEL         (1u << 25)
#define LEDC_TIMER_RST              (1u << 24)
/* CONF: SLOW_CLOCK is APB_CLK, else RC_FAST_CLK */
#define LEDC_APB_CLK_SEL            (1u << 0)
/* INT_*: DUTY_CHNG_END of the high-speed channels, then of the low-speed */
#define LEDC_DUTY_CHNG_END_SHIFT    8

REG32(LEDC_INT_RAW_REG, 0x180)
REG32(LEDC_INT_ST_REG, 0x184)
REG32(LEDC_INT_ENA_REG, 0x188)
REG32(LEDC_INT_CLR_REG, 0x18C)
