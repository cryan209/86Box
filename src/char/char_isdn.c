/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          An ISDN terminal adapter on a COM port. See char_isdn_ta.cpp.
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
#include <86box/char.h>
#include <86box/isdn.h>
#include <86box/plat_unused.h>

#include <v90m_clear.h>

static size_t
char_isdn_read(uint8_t *buf, size_t len, void *priv)
{
    return isdn_ta_read((isdn_ta_t *) priv, buf, len);
}

static size_t
char_isdn_write(uint8_t *buf, size_t len, void *priv)
{
    return isdn_ta_write((isdn_ta_t *) priv, buf, len);
}

static uint32_t
char_isdn_status(void *priv)
{
    return isdn_ta_status((isdn_ta_t *) priv);
}

static void
char_isdn_control(uint32_t flags, void *priv)
{
    isdn_ta_control((isdn_ta_t *) priv, flags & (CHAR_COM_DTR | CHAR_COM_RTS));
}

static void
char_isdn_close(void *priv)
{
    isdn_ta_close((isdn_ta_t *) priv);
}

static void *
char_isdn_init(UNUSED(const device_t *info))
{
    const isdn_account_t account = {
        .server   = device_get_config_string("sip_server"),
        .user     = device_get_config_string("sip_user"),
        .password = device_get_config_string("sip_password"),
        .port     = device_get_config_int("sip_port"),
        .alaw     = device_get_config_int("bearer") == 2
    };
    isdn_ta_t *ta = isdn_ta_open(&account, device_get_config_int("protocol"), device_get_config_int("rate"),
                                 device_get_config_int("bearer") != 0);

    char_attach(0, char_isdn_read, char_isdn_write, char_isdn_status, char_isdn_control, NULL, ta);
    return ta;
}

// clang-format off
static const device_config_t char_isdn_config[] = {
    {
        .name        = "protocol",
        .description = "B channel protocol",
        .type        = CONFIG_SELECTION,
        .default_int = V90M_CLEAR_PPP,
        .selection   = {
            { .description = "PPP (HDLC)",                 .value = V90M_CLEAR_PPP      },
            { .description = "V.120",                      .value = V90M_CLEAR_V120     },
            { .description = "V.120 with acknowledgment",  .value = V90M_CLEAR_V120_ACK },
            { .description = "V.110",                      .value = V90M_CLEAR_V110     },
            { .description = "Transparent",                .value = V90M_CLEAR_RAW      },
            { .description = ""                                                         }
        }
    },
    {
        .name        = "rate",
        .description = "V.110 speed",
        .type        = CONFIG_SELECTION,
        .default_int = 38400,
        .selection   = {
            { .description = "2400 bps",  .value = 2400  },
            { .description = "9600 bps",  .value = 9600  },
            { .description = "19200 bps", .value = 19200 },
            { .description = "38400 bps", .value = 38400 },
            { .description = ""                          }
        }
    },
    {
        .name        = "bearer",
        .description = "B channel in SIP",
        .type        = CONFIG_SELECTION,
        .default_int = 0,
        .selection   = {
            { .description = "CLEARMODE (RFC 4040)",                    .value = 0 },
            { .description = "\xC2\xB5-law that nothing converts",      .value = 1 },
            { .description = "A-law that nothing converts",             .value = 2 },
            { .description = ""                                                    }
        }
    },
    ISDN_SIP_CONFIG,
    { .name = "", .description = "", .type = CONFIG_END }
};
// clang-format on

const device_t char_isdn_com_device = {
    .name          = "ISDN Terminal Adapter",
    .internal_name = "isdn_ta",
    .flags         = DEVICE_COM | DEVICE_HOTPLUG,
    .local         = 0,
    .init          = char_isdn_init,
    .close         = char_isdn_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = char_isdn_config
};
