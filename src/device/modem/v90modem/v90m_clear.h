/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          v90modem's rate adaption for an ISDN B channel: V.120, V.110,
 *          and PPP in HDLC framing, each with an asynchronous DTE. Unlike
 *          the modem engine there can be any number of these.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#ifndef V90M_CLEAR_H
#define V90M_CLEAR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    V90M_CLEAR_PPP = 0, /* HDLC here, RFC 1662's asynchronous framing to the DTE */
    V90M_CLEAR_V120,
    V90M_CLEAR_V120_ACK, /* with Q.922 acknowledgment */
    V90M_CLEAR_V110,
    V90M_CLEAR_RAW /* the DTE's octets as they are */
};

typedef struct v90m_clear_t v90m_clear_t;

typedef struct v90m_clear_dte_t {
    int (*pull)(void *priv); /* the next byte from the DTE, or -1 */
    void (*push)(void *priv, uint8_t byte);
    void (*room)(void *priv, int *free_bytes, int *size);
    void *priv;
} v90m_clear_dte_t;

/* rate is the DTE's, of use to V.110 only. NULL if there is no such mode or rate. */
v90m_clear_t *v90m_clear_open(int mode, int rate, bool caller, const v90m_clear_dte_t *dte);
void          v90m_clear_close(v90m_clear_t *c);

/* Octets of the B channel. */
void v90m_clear_tx(v90m_clear_t *c, uint8_t *octets, int len);
void v90m_clear_rx(v90m_clear_t *c, const uint8_t *octets, int len);

/* Data can be sent; and it is over, seen from the protocol. */
bool v90m_clear_ready(const v90m_clear_t *c);
bool v90m_clear_down(const v90m_clear_t *c);
int  v90m_clear_rate(const v90m_clear_t *c);

/* Frames, or of V.110 none, with errors. */
unsigned v90m_clear_errors(const v90m_clear_t *c);

#ifdef __cplusplus
}
#endif

#endif
