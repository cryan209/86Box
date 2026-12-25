/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Definitions for ISDN equipment on a SIP line.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#ifndef EMU_ISDN_H
#define EMU_ISDN_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct isdn_account_t {
    const char *server;
    const char *user;
    const char *password;
    int         port; /* its own UDP port, 0 for any */
    int         alaw; /* the law asked for first where a call is G.711 */
} isdn_account_t;

typedef struct isdn_ta_t isdn_ta_t;

/* protocol is V90M_CLEAR_*. The lines are CHAR_COM_*. */
extern isdn_ta_t *isdn_ta_open(const isdn_account_t *account, int protocol, int rate, int g711);
extern void       isdn_ta_close(isdn_ta_t *ta);
extern size_t     isdn_ta_read(isdn_ta_t *ta, uint8_t *buf, size_t len);
extern size_t     isdn_ta_write(isdn_ta_t *ta, const uint8_t *buf, size_t len);
extern uint8_t    isdn_ta_status(isdn_ta_t *ta);
extern void       isdn_ta_control(isdn_ta_t *ta, uint8_t lines);

/* The AVM B1's registers, by their offset. */
typedef struct isdn_b1_t isdn_b1_t;

extern isdn_b1_t *isdn_b1_open(const isdn_account_t *account);
extern void       isdn_b1_close(isdn_b1_t *b1);
extern uint8_t    isdn_b1_read(isdn_b1_t *b1, uint8_t reg);
extern void       isdn_b1_write(isdn_b1_t *b1, uint8_t reg, uint8_t val);
/* To be called now and then, and after the others. The IRQ line that is up, 0 if none;
   edge is set if it was down in between. */
extern int isdn_b1_irq(isdn_b1_t *b1, int *edge);

#ifdef __cplusplus
}
#endif

#define ISDN_SIP_CONFIG                                                                        \
    { .name = "", .description = "SIP", .type = CONFIG_GROUP },                                \
    { .name = "sip_server", .description = "Server", .type = CONFIG_STRING, .default_string = "" }, \
    { .name = "sip_user", .description = "User name", .type = CONFIG_STRING, .default_string = "" }, \
    { .name = "sip_password", .description = "Password", .type = CONFIG_STRING, .default_string = "" }, \
    { .name = "sip_port", .description = "Own UDP port (0: any)", .type = CONFIG_SPINNER,      \
      .default_int = 0, .spinner = { .min = 0, .max = 65535, .step = 1 } }

#endif /*EMU_ISDN_H*/
