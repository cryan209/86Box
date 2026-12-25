/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          v90modem's rate adaption for an ISDN B channel.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#include <stdlib.h>

#include "clear_channel.h"
#include "v90m_clear.h"

struct v90m_clear_t {
    clear_channel_t  cc;
    v90m_clear_dte_t dte;
};

static int
clear_pull(void *ctx)
{
    v90m_clear_t *c = (v90m_clear_t *) ctx;

    return c->dte.pull(c->dte.priv);
}

static void
clear_push(void *ctx, uint8_t byte)
{
    v90m_clear_t *c = (v90m_clear_t *) ctx;

    c->dte.push(c->dte.priv, byte);
}

static void
clear_room(void *ctx, int *free_bytes, int *size)
{
    v90m_clear_t *c = (v90m_clear_t *) ctx;

    c->dte.room(c->dte.priv, free_bytes, size);
}

v90m_clear_t *
v90m_clear_open(int mode, int rate, bool caller, const v90m_clear_dte_t *dte)
{
    v90m_clear_t *c   = (v90m_clear_t *) calloc(1, sizeof(v90m_clear_t));
    int           ret = -1;

    if (c == NULL)
        return NULL;
    c->dte = *dte;

    switch (mode) {
        case V90M_CLEAR_PPP:
            ret = cc_init_ppp(&c->cc, false, clear_pull, clear_push, c);
            break;
        case V90M_CLEAR_V120:
        case V90M_CLEAR_V120_ACK:
            ret = cc_init_v120(&c->cc, false, caller, clear_pull, clear_push, c);
            if ((ret >= 0) && (mode == V90M_CLEAR_V120_ACK)) {
                cc_v120_set_ack(&c->cc, true);
                cc_v120_set_rx_room(&c->cc, clear_room);
            }
            break;
        case V90M_CLEAR_V110:
            ret = cc_init_v110(&c->cc, rate, clear_pull, clear_push, c);
            if (ret >= 0)
                cc_v110_set_rx_room(&c->cc, clear_room);
            break;
        case V90M_CLEAR_RAW:
            ret = cc_init_transparent(&c->cc, false, clear_pull, clear_push, c);
            break;
        default:
            break;
    }
    if (ret < 0) {
        free(c);
        return NULL;
    }
    return c;
}

void
v90m_clear_close(v90m_clear_t *c)
{
    if (c == NULL)
        return;
    cc_release(&c->cc);
    free(c);
}

void
v90m_clear_tx(v90m_clear_t *c, uint8_t *octets, int len)
{
    cc_tx(&c->cc, octets, len);
}

void
v90m_clear_rx(v90m_clear_t *c, const uint8_t *octets, int len)
{
    cc_rx(&c->cc, octets, len);
}

bool
v90m_clear_ready(const v90m_clear_t *c)
{
    return (c->cc.mode != CC_V110) || (c->cc.v110_state == CC_V110_CONNECTED);
}

bool
v90m_clear_down(const v90m_clear_t *c)
{
    if (c->cc.mode == CC_V110)
        return c->cc.v110_state == CC_V110_DOWN;
    return (c->cc.mode == CC_V120) && (cc_v120_finished(&c->cc) != CC_V120_RELEASE_NONE);
}

int
v90m_clear_rate(const v90m_clear_t *c)
{
    return cc_line_rate(&c->cc);
}

unsigned
v90m_clear_errors(const v90m_clear_t *c)
{
    return (unsigned) (c->cc.rx_bad_frames + c->cc.v110_frame_errors);
}
