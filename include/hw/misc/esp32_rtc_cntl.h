#pragma once

#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "qemu/timer.h"

#define TYPE_ESP32_RTC_CNTL "misc.esp32.rtc_cntl"
#define ESP32_RTC_CNTL(obj) OBJECT_CHECK(Esp32RtcCntlState, (obj), TYPE_ESP32_RTC_CNTL)

#define ESP32_RTC_DIG_RESET_GPIO    "dig-reset"
#define ESP32_RTC_CPU_RESET_GPIO    "cpu-reset"
#define ESP32_RTC_CPU_STALL_GPIO    "cpu-stall"
#define ESP32_RTC_CLK_UPDATE_GPIO   "clk-update"

#define ESP32_RTC_IO_COUNT          18

#define ESP32_RTC_EXT0_TRIG_EN      BIT(0)
#define ESP32_RTC_EXT1_TRIG_EN      BIT(1)
#define ESP32_RTC_TIMER_TRIG_EN     BIT(3)

typedef enum Esp32ResetCause {
    ESP32_POWERON_RESET = 1,
    ESP32_SW_SYS_RESET = 3,
    ESP32_OWDT_RESET = 4,
    ESP32_DEEPSLEEP_RESET = 5,
    ESP32_SDIO_RESET = 6,
    ESP32_TG0WDT_SYS_RESET = 7,
    ESP32_TG1WDT_SYS_RESET = 8,
    ESP32_RTCWDT_SYS_RESET = 9,
    ESP32_TGWDT_CPU_RESET = 11,
    ESP32_SW_CPU_RESET = 12,
    ESP32_RTCWDT_CPU_RESET = 13,
    ESP32_EXT_CPU_RESET = 14,
    ESP32_RTCWDT_BROWN_OUT_RESET = 15,
    ESP32_RTCWDT_RTC_RESET = 16
} Esp32ResetCause;

typedef enum Esp32SocClkSel {
    ESP32_SOC_CLK_XTAL = 0,
    ESP32_SOC_CLK_PLL = 1,
    ESP32_SOC_CLK_8M = 2,
    ESP32_SOC_CLK_APLL = 3
} Esp32SocClkSel;

typedef enum Esp32FastClkSel {
    ESP32_FAST_CLK_XTALD4 = 0,
    ESP32_FAST_CLK_8M = 1
} Esp32FastClkSel;

typedef enum Esp32SlowClkSel {
    ESP32_SLOW_CLK_RC = 0,
    ESP32_SLOW_CLK_32KXTAL = 1,
    ESP32_SLOW_CLK_8MD256 = 2
} Esp32SlowClkSel;

typedef struct Esp32RtcCntlState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq dig_reset_req;
    qemu_irq cpu_reset_req[ESP32_CPU_COUNT];
    qemu_irq cpu_stall_req[ESP32_CPU_COUNT];
    qemu_irq clk_update;
    bool cpu_stall_state[ESP32_CPU_COUNT];

    uint32_t xtal_apb_freq;
    uint32_t pll_apb_freq;
    Esp32SocClkSel soc_clk;
    Esp32FastClkSel rtc_fastclk;
    uint32_t rtc_fastclk_freq;
    Esp32SlowClkSel rtc_slowclk;
    uint32_t rtc_slowclk_freq;
    int64_t time_base_ns;

    uint32_t options0_reg;
    uint64_t time_reg;
    uint32_t sw_cpu_stall_reg;
    uint32_t scratch_reg[ESP32_RTC_CNTL_SCRATCH_REG_COUNT];
    Esp32ResetCause reset_cause[ESP32_CPU_COUNT];
    bool stat_vector_sel[ESP32_CPU_COUNT];

    MemoryRegion rtc_io_iomem;
    struct Esp32GpioState *gpio;
    MemoryRegion *fast_mem;
    QEMUTimer wakeup_timer;
    QEMUTimer pad_timer;
    bool sleeping;
    uint32_t slp_timer0_reg;
    uint32_t slp_timer1_reg;
    uint32_t state0_reg;
    uint32_t wakeup_ena;
    uint32_t wakeup_cause;
    uint32_t ext_wakeup_conf_reg;
    uint32_t dig_pwc_reg;
    uint32_t ext_wakeup1_sel;
    uint32_t ext_wakeup1_status;
    uint32_t rtc_io_ext_wakeup0_reg;
    uint32_t mem_conf_reg;
    uint32_t mem_crc;
    bool mem_crc_finish;
} Esp32RtcCntlState;

REG32(RTC_CNTL_OPTIONS0, 0x00)
    FIELD(RTC_CNTL_OPTIONS0, SW_SYS_RESET, 31, 1)
    FIELD(RTC_CNTL_OPTIONS0, SW_PROCPU_RESET, 5, 1)
    FIELD(RTC_CNTL_OPTIONS0, SW_APPCPU_RESET, 4, 1)
    FIELD(RTC_CNTL_OPTIONS0, SW_STALL_PROCPU_C0, 2, 2)
    FIELD(RTC_CNTL_OPTIONS0, SW_STALL_APPCPU_C0, 0, 2)

REG32(RTC_CNTL_SLP_TIMER0, 0x4)
REG32(RTC_CNTL_SLP_TIMER1, 0x8)
    FIELD(RTC_CNTL_SLP_TIMER1, MAIN_TIMER_ALARM_EN, 16, 1)
    FIELD(RTC_CNTL_SLP_TIMER1, SLP_VAL_HI, 0, 16)

REG32(RTC_CNTL_TIME_UPDATE, 0xc)
    FIELD(RTC_CNTL_TIME_UPDATE, UPDATE, 31, 1)
    FIELD(RTC_CNTL_TIME_UPDATE, VALID, 30, 1)
REG32(RTC_CNTL_TIME0, 0x10)
REG32(RTC_CNTL_TIME1, 0x14)

REG32(RTC_CNTL_STATE0, 0x18)
    FIELD(RTC_CNTL_STATE0, SLEEP_EN, 31, 1)

REG32(RTC_CNTL_RESET_STATE, 0x34)
    FIELD(RTC_CNTL_RESET_STATE, PROCPU_STAT_VECTOR_SEL, 13, 1)
    FIELD(RTC_CNTL_RESET_STATE, APPCPU_STAT_VECTOR_SEL, 12, 1)
    FIELD(RTC_CNTL_RESET_STATE, RESET_CAUSE_APPCPU, 6, 6)
    FIELD(RTC_CNTL_RESET_STATE, RESET_CAUSE_PROCPU, 0, 6)

REG32(RTC_CNTL_WAKEUP_STATE, 0x38)
    FIELD(RTC_CNTL_WAKEUP_STATE, WAKEUP_ENA, 11, 11)
    FIELD(RTC_CNTL_WAKEUP_STATE, WAKEUP_CAUSE, 0, 11)

REG32(RTC_CNTL_STORE0, 0x4c)
REG32(RTC_CNTL_STORE1, 0x50)
REG32(RTC_CNTL_STORE2, 0x54)
REG32(RTC_CNTL_STORE3, 0x58)

REG32(RTC_CNTL_EXT_WAKEUP_CONF, 0x60)
    FIELD(RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP1_LV, 31, 1)
    FIELD(RTC_CNTL_EXT_WAKEUP_CONF, EXT_WAKEUP0_LV, 30, 1)

REG32(RTC_CNTL_CLK_CONF, 0x70)
    FIELD(RTC_CNTL_CLK_CONF, ANA_CLK_RTC_SEL, 30, 2)
    FIELD(RTC_CNTL_CLK_CONF, FAST_CLK_RTC_SEL, 29, 1)
    FIELD(RTC_CNTL_CLK_CONF, SOC_CLK_SEL, 27, 2)

REG32(RTC_CNTL_DIG_PWC, 0x84)
    FIELD(RTC_CNTL_DIG_PWC, DG_WRAP_PD_EN, 31, 1)

REG32(RTC_CNTL_SW_CPU_STALL, 0xac)
    FIELD(RTC_CNTL_SW_CPU_STALL, PROCPU_C1, 26, 6)
    FIELD(RTC_CNTL_SW_CPU_STALL, APPCPU_C1, 20, 6)

REG32(RTC_CNTL_STORE4, 0xb0)
REG32(RTC_CNTL_STORE5, 0xb4)
REG32(RTC_CNTL_STORE6, 0xb8)
REG32(RTC_CNTL_STORE7, 0xbc)

REG32(RTC_CNTL_EXT_WAKEUP1, 0xcc)
    FIELD(RTC_CNTL_EXT_WAKEUP1, STATUS_CLR, 18, 1)
    FIELD(RTC_CNTL_EXT_WAKEUP1, SEL, 0, 18)
REG32(RTC_CNTL_EXT_WAKEUP1_STATUS, 0xd0)

REG32(RTC_CNTL_MEM_CONF, 0x100)
    FIELD(RTC_CNTL_MEM_CONF, CRC_FINISH, 31, 1)
    FIELD(RTC_CNTL_MEM_CONF, CRC_LEN, 20, 11)
    FIELD(RTC_CNTL_MEM_CONF, CRC_ADDR, 9, 11)
    FIELD(RTC_CNTL_MEM_CONF, CRC_START, 8, 1)
REG32(RTC_CNTL_MEM_CRC_RES, 0x104)

REG32(RTC_CNTL_DATE,   0x13c)

#define ESP32_RTC_CNTL_SIZE (A_RTC_CNTL_DATE + 4)

REG32(RTC_IO_EXT_WAKEUP0, 0xbc)
    FIELD(RTC_IO_EXT_WAKEUP0, SEL, 27, 5)
