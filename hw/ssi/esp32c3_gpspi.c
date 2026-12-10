/*
 * ESP32-C3 GP-SPI2 (general purpose SPI) controller
 *
 * Copyright (c) 2026 PICSimLab
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/ssi/ssi.h"
#include "hw/ssi/esp32c3_gpspi.h"

static uint64_t esp32c3_gpspi_read(void *opaque, hwaddr addr, unsigned int size)
{
    Esp32C3GpspiState *s = ESP32C3_GPSPI(opaque);

    switch (addr) {
    case A_GPSPI_CMD:
        /* USR and UPDATE are self-clearing */
        return 0;
    case A_GPSPI_ADDR:
        return s->addr_reg;
    case A_GPSPI_CTRL:
        return s->ctrl_reg;
    case A_GPSPI_CLOCK:
        return s->clock_reg;
    case A_GPSPI_USER:
        return s->user_reg;
    case A_GPSPI_USER1:
        return s->user1_reg;
    case A_GPSPI_USER2:
        return s->user2_reg;
    case A_GPSPI_MS_DLEN:
        return s->ms_dlen_reg;
    case A_GPSPI_MISC:
        return s->misc_reg;
    case A_GPSPI_DIN_MODE:
        return s->din_mode_reg;
    case A_GPSPI_DIN_NUM:
        return s->din_num_reg;
    case A_GPSPI_DOUT_MODE:
        return s->dout_mode_reg;
    case A_GPSPI_DMA_CONF:
        return s->dma_conf_reg;
    case A_GPSPI_W0 ... A_GPSPI_W0 + (ESP32C3_GPSPI_BUF_WORDS - 1) * sizeof(uint32_t):
        return s->data_reg[(addr - A_GPSPI_W0) / sizeof(uint32_t)];
    case A_GPSPI_SLAVE:
        return s->slave_reg;
    default:
        return 0;
    }
}

static void esp32c3_gpspi_cs_set(Esp32C3GpspiState *s, int value)
{
    for (int i = 0; i < ESP32C3_GPSPI_CS_COUNT; ++i) {
        if ((s->misc_reg & (1 << i)) == 0) {
            qemu_set_irq(s->cs_gpio[i], value);
        }
    }
}

static void esp32c3_gpspi_txrx(Esp32C3GpspiState *s, const void *tx, int tx_bytes,
                               void *rx, int rx_bytes)
{
    const uint8_t *tx_buf = tx;
    uint8_t *rx_buf = rx;
    int bytes = MAX(tx_bytes, rx_bytes);

    for (int i = 0; i < bytes; ++i) {
        uint8_t byte = 0;

        if (i < tx_bytes) {
            byte = tx_buf[i];
        }

        uint32_t res = ssi_transfer(s->spi, byte);

        if (i < rx_bytes) {
            rx_buf[i] = res;
        }
    }
}

static void esp32c3_gpspi_transaction(Esp32C3GpspiState *s)
{
    uint32_t bits = FIELD_EX32(s->ms_dlen_reg, GPSPI_MS_DLEN, MS_DATA_BITLEN);
    int bytes = (bits + 1 + 7) / 8;
    int tx_bytes = 0;
    int rx_bytes = 0;

    if (s->user_reg & R_GPSPI_USER_MOSI_MASK) {
        tx_bytes = bytes;
    }
    if (s->user_reg & R_GPSPI_USER_MISO_MASK) {
        rx_bytes = bytes;
    }

    if ((tx_bytes == 0) && (rx_bytes == 0)) {
        return;
    }

    /* The GP-SPI2 driver used by the Arduino HAL sends the data phase only,
     * with the CS line controlled by the controller or by a regular GPIO.
     * Command/address/dummy phases are not used by that driver. */
    esp32c3_gpspi_cs_set(s, 0);
    esp32c3_gpspi_txrx(s, s->data_reg, tx_bytes, s->data_reg, rx_bytes);
    esp32c3_gpspi_cs_set(s, 1);
}

static void esp32c3_gpspi_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned int size)
{
    Esp32C3GpspiState *s = ESP32C3_GPSPI(opaque);
    uint32_t wvalue = (uint32_t)value;

    switch (addr) {
    case A_GPSPI_CMD:
        if (wvalue & R_GPSPI_CMD_USR_MASK) {
            esp32c3_gpspi_transaction(s);
        }
        s->cmd_reg = 0;
        break;
    case A_GPSPI_ADDR:
        s->addr_reg = wvalue;
        break;
    case A_GPSPI_CTRL:
        s->ctrl_reg = wvalue;
        break;
    case A_GPSPI_CLOCK:
        s->clock_reg = wvalue;
        break;
    case A_GPSPI_USER:
        s->user_reg = wvalue;
        break;
    case A_GPSPI_USER1:
        s->user1_reg = wvalue;
        break;
    case A_GPSPI_USER2:
        s->user2_reg = wvalue;
        break;
    case A_GPSPI_MS_DLEN:
        s->ms_dlen_reg = wvalue;
        break;
    case A_GPSPI_MISC:
        s->misc_reg = wvalue;
        break;
    case A_GPSPI_DIN_MODE:
        s->din_mode_reg = wvalue;
        break;
    case A_GPSPI_DIN_NUM:
        s->din_num_reg = wvalue;
        break;
    case A_GPSPI_DOUT_MODE:
        s->dout_mode_reg = wvalue;
        break;
    case A_GPSPI_DMA_CONF:
        s->dma_conf_reg = wvalue;
        break;
    case A_GPSPI_W0 ... A_GPSPI_W0 + (ESP32C3_GPSPI_BUF_WORDS - 1) * sizeof(uint32_t):
        s->data_reg[(addr - A_GPSPI_W0) / sizeof(uint32_t)] = wvalue;
        break;
    case A_GPSPI_SLAVE:
        s->slave_reg = wvalue;
        break;
    default:
        break;
    }
}

static const MemoryRegionOps esp32c3_gpspi_ops = {
    .read = esp32c3_gpspi_read,
    .write = esp32c3_gpspi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void esp32c3_gpspi_reset_hold(Object *obj, ResetType type)
{
    Esp32C3GpspiState *s = ESP32C3_GPSPI(obj);

    memset(s->data_reg, 0, sizeof(s->data_reg));
    s->cmd_reg = 0;
    s->addr_reg = 0;
    s->ctrl_reg = 0;
    s->clock_reg = 0;
    s->user_reg = R_GPSPI_USER_COMMAND_MASK;
    s->user1_reg = FIELD_DP32(0, GPSPI_USER1, ADDR_BITLEN, 23) |
                   FIELD_DP32(0, GPSPI_USER1, DUMMY_CYCLELEN, 0);
    s->user2_reg = FIELD_DP32(0, GPSPI_USER2, COMMAND_BITLEN, 7);
    s->ms_dlen_reg = 0;
    s->misc_reg = R_GPSPI_MISC_CS1_DIS_MASK | R_GPSPI_MISC_CS2_DIS_MASK;
    s->din_mode_reg = 0;
    s->din_num_reg = 0;
    s->dout_mode_reg = 0;
    s->dma_conf_reg = 0;
    s->slave_reg = 0;
}

static void esp32c3_gpspi_init(Object *obj)
{
    Esp32C3GpspiState *s = ESP32C3_GPSPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32c3_gpspi_ops, s,
                          TYPE_ESP32C3_GPSPI, ESP32C3_GPSPI_IO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);

    s->spi = ssi_create_bus(DEVICE(s), "spi");
    qdev_init_gpio_out_named(DEVICE(s), &s->cs_gpio[0], SSI_GPIO_CS,
                             ESP32C3_GPSPI_CS_COUNT);

    esp32c3_gpspi_reset_hold(obj, RESET_TYPE_COLD);
}

static void esp32c3_gpspi_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = esp32c3_gpspi_reset_hold;
    dc->realize = NULL;
    dc->desc = "ESP32-C3 GP-SPI2 controller";
}

static const TypeInfo esp32c3_gpspi_info = {
    .name = TYPE_ESP32C3_GPSPI,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp32C3GpspiState),
    .instance_init = esp32c3_gpspi_init,
    .class_init = esp32c3_gpspi_class_init,
};

static void esp32c3_gpspi_register_types(void)
{
    type_register_static(&esp32c3_gpspi_info);
}

type_init(esp32c3_gpspi_register_types)
