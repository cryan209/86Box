/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          The AVM B1 ISDN card. See isdn_b1.cpp.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/isdn.h>
#include <86box/pic.h>
#include <86box/plat_unused.h>
#include <86box/timer.h>
#include <86box/thread.h>
#include <86box/network.h>

#define B1_PORTS   0x1f
#define B1_POLL_US 1000.0

typedef struct {
    isdn_b1_t *b1;
    uint16_t   base;
    int        irq; /* that is up now */
    pc_timer_t timer;
} avm_b1_t;

static void
avm_b1_update(avm_b1_t *dev)
{
    int       edge = 0;
    const int irq  = isdn_b1_irq(dev->b1, &edge);

    if (dev->irq && (edge || (irq != dev->irq))) {
        picintc(1 << dev->irq);
        dev->irq = 0;
    }
    if (irq && !dev->irq) {
        picint(1 << irq);
        dev->irq = irq;
    }
}

static uint8_t
avm_b1_in(uint16_t addr, void *priv)
{
    avm_b1_t     *dev = (avm_b1_t *) priv;
    const uint8_t ret = isdn_b1_read(dev->b1, addr - dev->base);

    avm_b1_update(dev);
    return ret;
}

static void
avm_b1_out(uint16_t addr, uint8_t val, void *priv)
{
    avm_b1_t *dev = (avm_b1_t *) priv;

    isdn_b1_write(dev->b1, addr - dev->base, val);
    avm_b1_update(dev);
}

static void
avm_b1_poll(void *priv)
{
    avm_b1_t *dev = (avm_b1_t *) priv;

    timer_on_auto(&dev->timer, B1_POLL_US);
    avm_b1_update(dev);
}

static void
avm_b1_reset(void *priv)
{
    avm_b1_t *dev = (avm_b1_t *) priv;

    isdn_b1_write(dev->b1, 0x10, 1);
    isdn_b1_write(dev->b1, 0x10, 0);
    avm_b1_update(dev);
}

static void
avm_b1_close(void *priv)
{
    avm_b1_t *dev = (avm_b1_t *) priv;

    timer_stop(&dev->timer);
    isdn_b1_close(dev->b1);
    free(dev);
}

static void *
avm_b1_init(UNUSED(const device_t *info))
{
    avm_b1_t            *dev     = (avm_b1_t *) calloc(1, sizeof(avm_b1_t));
    const isdn_account_t account = {
        .server   = device_get_config_string("sip_server"),
        .user     = device_get_config_string("sip_user"),
        .password = device_get_config_string("sip_password"),
        .port     = device_get_config_int("sip_port"),
        .alaw     = device_get_config_int("law")
    };

    dev->base = device_get_config_hex16("base");
    dev->b1   = isdn_b1_open(&account);
    io_sethandler(dev->base, B1_PORTS, avm_b1_in, NULL, NULL, avm_b1_out, NULL, NULL, dev);
    timer_add(&dev->timer, avm_b1_poll, dev, 0);
    timer_on_auto(&dev->timer, B1_POLL_US);

    return dev;
}

// clang-format off
static const device_config_t avm_b1_config[] = {
    {
        .name        = "base",
        .description = "Address",
        .type        = CONFIG_HEX16,
        .default_int = 0x150,
        .selection   = {
            { .description = "150H", .value = 0x150 },
            { .description = "250H", .value = 0x250 },
            { .description = "300H", .value = 0x300 },
            { .description = "340H", .value = 0x340 },
            { .description = ""                     }
        }
    },
    {
        .name        = "law",
        .description = "Speech coding",
        .type        = CONFIG_SELECTION,
        .default_int = 1,
        .selection   = {
            { .description = "\xC2\xB5-law (America, Japan)", .value = 0 },
            { .description = "A-law (elsewhere)",             .value = 1 },
            { .description = ""                                          }
        }
    },
    ISDN_SIP_CONFIG,
    { .name = "", .description = "", .type = CONFIG_END }
};
// clang-format on

const device_t avm_b1_device = {
    .name          = "AVM ISDN-Controller B1",
    .internal_name = "avm_b1",
    .flags         = DEVICE_ISA,
    .local         = 0,
    .init          = avm_b1_init,
    .close         = avm_b1_close,
    .reset         = avm_b1_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = avm_b1_config
};
