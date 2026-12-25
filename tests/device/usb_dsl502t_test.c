/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          The DSL-502T on USB: the device core and the device, between a
 *          small USB host and a stand-in for the modem's program.
 *
 *          With a port as its argument it talks to the real program
 *          instead: it opens the RNDIS adapter and asks for an address.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <wchar.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/mem.h>
#include <86box/timer.h>
#include <86box/network.h>
#include <86box/plat_netsocket.h>
#include <86box/usb.h>
#include <86box/usb_dev.h>

static int        port;
static pc_timer_t *poll_timer;
static usb_dev_t *usb;
static int        plugs;

/* What the device needs of the emulator. */
int
device_get_config_int(const char *name)
{
    return strcmp(name, "port") ? 0 : port;
}

void
timer_add(pc_timer_t *timer, void (*callback)(void *priv), void *priv, int start_timer)
{
    (void) start_timer;
    timer->callback = callback;
    timer->priv     = priv;
    poll_timer      = timer;
}

void
timer_on_auto(pc_timer_t *timer, double period)
{
    (void) timer;
    (void) period;
}

void
timer_disable(pc_timer_t *timer)
{
    (void) timer;
}

void
usb_dev_add(usb_dev_t *dev, const device_t *info)
{
    (void) info;
    usb = dev;
    plugs++;
    usb_dev_bus_reset(dev);
}

void
usb_dev_remove(usb_dev_t *dev)
{
    (void) dev;
    usb = NULL;
}

int
usb_dev_suspended(const usb_dev_t *dev)
{
    (void) dev;
    return 0;
}

void
usb_resume_upstream(usb_dev_t *dev)
{
    (void) dev;
}

#define CHECK(x)                                                       \
    do {                                                               \
        if (!(x)) {                                                    \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x);    \
            exit(1);                                                   \
        }                                                              \
    } while (0)

static void
step(void)
{
    poll_timer->callback(poll_timer->priv);
    usleep(200);
}

/* The USB host. */
static uint8_t toggles[2][16];
static int     naks;

static int
transact(uint8_t pid, int ep, int toggle, uint8_t *data, int len, int *actual)
{
    usb_packet_t p;
    int          ret;

    memset(&p, 0x00, sizeof(p));
    p.pid    = pid;
    p.ep     = ep;
    p.toggle = toggle;
    p.data   = data;
    p.len    = len;
    ret      = usb_dev_packet(usb, &p);
    if (actual != NULL)
        *actual = p.actual;
    return ret;
}

/* Repeats a transaction while it is NAKed, for up to about 10 s. */
static int
persist(uint8_t pid, int ep, int toggle, uint8_t *data, int len, int *actual)
{
    int ret = USB_RET_NAK;

    for (int i = 0; (i < 50000) && (ret == USB_RET_NAK); i++) {
        ret = transact(pid, ep, toggle, data, len, actual);
        if (ret == USB_RET_NAK) {
            naks++;
            step();
        }
    }
    return ret;
}

/* Returns the bytes read, or -1 for a stall. */
static int
control_at(uint8_t type, uint8_t request, uint16_t value, uint16_t index, uint8_t *data, int len)
{
    const int mps    = usb->dev_desc[7];
    uint8_t   s[8]   = { type, request, value & 0xff, value >> 8, index & 0xff, index >> 8, len & 0xff, len >> 8 };
    uint8_t   none   = 0;
    int       toggle = 1;
    int       pos    = 0;
    int       n      = 0;
    int       ret;

    CHECK(transact(USB_PID_SETUP, 0, 0, s, 8, NULL) == USB_RET_ACK);
    if ((type & 0x80) && (len > 0)) {
        do {
            ret = persist(USB_PID_IN, 0, toggle, data + pos, ((len - pos) < mps) ? (len - pos) : mps, &n);
            if (ret == USB_RET_STALL)
                return -1;
            CHECK(ret == USB_RET_ACK);
            pos += n;
            toggle ^= 1;
        } while ((n == mps) && (pos < len));
        CHECK(persist(USB_PID_OUT, 0, 1, &none, 0, NULL) == USB_RET_ACK);
        return pos;
    }
    for (; pos < len; pos += mps, toggle ^= 1)
        CHECK(persist(USB_PID_OUT, 0, toggle, data + pos, ((len - pos) < mps) ? (len - pos) : mps, NULL) == USB_RET_ACK);
    ret = persist(USB_PID_IN, 0, 1, &none, 0, &n);
    if (ret == USB_RET_STALL)
        return -1;
    CHECK((ret == USB_RET_ACK) && (n == 0));
    return 0;
}

static int
control(uint8_t type, uint8_t request, uint16_t value, uint8_t *data, int len)
{
    return control_at(type, request, value, 0, data, len);
}

static void
bulk_out(uint8_t *data, int len)
{
    for (int pos = 0; pos < len; pos += 64) {
        CHECK(persist(USB_PID_OUT, 1, toggles[0][1], data + pos, ((len - pos) < 64) ? (len - pos) : 64, NULL) == USB_RET_ACK);
        toggles[0][1] ^= 1;
    }
}

static int
in_packet(int ep, uint8_t *data)
{
    int n = 0;

    CHECK(persist(USB_PID_IN, ep, toggles[1][ep], data, 64, &n) == USB_RET_ACK);
    toggles[1][ep] ^= 1;
    return n;
}

static void
enumerate(void)
{
    usb_dev_bus_reset(usb);
    CHECK(control(0x00, 5, 7, NULL, 0) == 0);
    CHECK(usb->addr == 7);
    CHECK(control(0x00, 9, usb->cfg_desc[5], NULL, 0) == 0);
    memset(toggles, 0x00, sizeof(toggles));
}

/* The stand-in for the modem's program. */
static SOCKET  modem = -1;
static uint8_t got[70000];

static void
modem_send(char type, uint8_t arg, const void *data, int len)
{
    uint8_t m[1100] = { (uint8_t) type, arg, len & 0xff, len >> 8 };

    if (len > 0)
        memcpy(m + 4, data, len);
    CHECK(plat_netsocket_send(modem, m, 4 + len, NULL) == (4 + len));
}

static int
modem_read(uint8_t *p, int len)
{
    int n = 0;

    for (int i = 0; (i < 5000) && (n < len); i++) {
        int block = 0;
        int r     = plat_netsocket_receive(modem, p + n, len - n, &block);

        CHECK((r > 0) || block);
        if (r > 0)
            n += r;
        else
            step();
    }
    return n == len;
}

/* The next message, which must be of this type. Returns its length. */
static int
modem_expect(char type, int arg)
{
    int len;

    CHECK(modem_read(got, 4));
    CHECK(got[0] == (uint8_t) type);
    CHECK((arg < 0) || (got[1] == arg));
    len = got[2] | (got[3] << 8);
    if (len > 0)
        CHECK(modem_read(got + 4, len));
    return len;
}

static const uint8_t device[18] = { 18, 1, 0x10, 1, 2, 0, 0, 8, 0x51, 0x04, 0x60, 0x60, 0, 1, 1, 2, 0, 2 };
static const uint8_t configuration[39] = {
    9, 2, 39, 0, 1, 1, 0, 0x40, 0,
    9, 4, 0, 0, 3, 2, 2, 0xff, 0,
    7, 5, 0x82, 3, 8, 0, 1,
    7, 5, 0x81, 2, 64, 0, 0,
    7, 5, 0x01, 2, 64, 0, 0
};

static void
modem_plug(void)
{
    modem_send('V', 1, NULL, 0);
    modem_send('D', 0, device, sizeof(device));
    modem_send('C', 0, configuration, sizeof(configuration));
    modem_send('S', 1, "Texas Instruments", 17);
    modem_send('S', 2, "Modem", 5);
    modem_send('P', 0, NULL, 0);
    for (int i = 0; (i < 5000) && (usb == NULL); i++)
        step();
    CHECK(usb != NULL);
}

static void
settle(void)
{
    for (int i = 0; i < 50; i++)
        step();
}

static void
self_test(void)
{
    const uint8_t setup[8] = { 0xa1, 1, 0, 0, 0, 0, 0, 2 };
    uint8_t       data[1024];
    uint8_t       number;
    int           n;
    SOCKET        server;

    srand((unsigned) getpid());
    do {
        port   = 20000 + (rand() % 20000);
        server = plat_netsocket_create_local_server(NET_SOCKET_TCP, port);
    } while (server == (SOCKET) -1);

    void *dev = usb_dsl502t_device.init(&usb_dsl502t_device);
    for (int i = 0; (i < 5000) && (modem == (SOCKET) -1); i++) {
        step();
        modem = plat_netsocket_accept(server);
    }
    CHECK(modem != (SOCKET) -1);
    settle();
    CHECK(usb == NULL); /* No device before the modem has said what it is. */

    modem_plug();
    modem_expect('R', -1);
    enumerate();
    modem_expect('R', -1);
    number = got[1];
    modem_expect('F', 1);
    CHECK(control_at(0x80, 6, 0x0302, 0x0409, data, 255) == 12);
    CHECK(!memcmp(data + 2, "M\0o\0d\0e\0m\0", 10));
    CHECK(control(0x80, 6, 0x0100, data, 18) == 18);
    CHECK(data[17] == 1);

    /* Data from before the reset is dropped, and nothing is taken until it
       is done. */
    modem_send('I', 1, "old", 3);
    settle();
    CHECK(transact(USB_PID_IN, 1, 0, data, 64, NULL) == USB_RET_NAK);
    CHECK(transact(USB_PID_OUT, 1, 0, data, 64, NULL) == USB_RET_NAK);
    modem_send('R', (uint8_t) (number - 1), NULL, 0);
    settle();
    CHECK(transact(USB_PID_OUT, 1, 0, data, 64, NULL) == USB_RET_NAK);
    modem_send('R', number, NULL, 0);
    settle();

    /* A control read waits for its answer, and a late answer to one that
       was given up does not reach the next. */
    CHECK(transact(USB_PID_SETUP, 0, 0, (uint8_t *) setup, 8, NULL) == USB_RET_ACK);
    CHECK(modem_expect('C', -1) == 8);
    number = got[1];
    CHECK(transact(USB_PID_IN, 0, 1, data, 8, &n) == USB_RET_NAK);
    CHECK(transact(USB_PID_SETUP, 0, 0, (uint8_t *) setup, 8, NULL) == USB_RET_ACK);
    CHECK(modem_expect('C', (uint8_t) (number + 1)) == 8);
    modem_send('A', number, "wrong", 5);
    settle();
    CHECK(transact(USB_PID_IN, 0, 1, data, 8, &n) == USB_RET_NAK);
    modem_send('A', (uint8_t) (number + 1), "12345678", 8);
    settle();
    CHECK((transact(USB_PID_IN, 0, 1, data, 8, &n) == USB_RET_ACK) && (n == 8) && !memcmp(data, "12345678", 8));
    /* Shorter than asked for and a whole packet: a zero-length packet ends it. */
    CHECK((transact(USB_PID_IN, 0, 0, data, 8, &n) == USB_RET_ACK) && (n == 0));
    CHECK(transact(USB_PID_OUT, 0, 1, data, 0, NULL) == USB_RET_ACK);

    /* A control write goes out whole, and its status waits. */
    {
        uint8_t s[8] = { 0x21, 0, 0, 0, 0, 0, 10, 0 };

        CHECK(transact(USB_PID_SETUP, 0, 0, s, 8, NULL) == USB_RET_ACK);
        CHECK(transact(USB_PID_OUT, 0, 1, (uint8_t *) "abcdefgh", 8, NULL) == USB_RET_ACK);
        CHECK(transact(USB_PID_OUT, 0, 0, (uint8_t *) "ij", 2, NULL) == USB_RET_ACK);
        for (int i = 0; i < 3; i++)
            CHECK(transact(USB_PID_IN, 0, 1, data, 8, &n) == USB_RET_NAK);
        CHECK(modem_expect('C', -1) == 18);
        CHECK(!memcmp(got + 4, s, 8) && !memcmp(got + 12, "abcdefghij", 10));
        number = got[1];
        modem_send('A', number, NULL, 0);
        settle();
        CHECK((transact(USB_PID_IN, 0, 1, data, 8, &n) == USB_RET_ACK) && (n == 0));
    }

    /* A stall. */
    CHECK(transact(USB_PID_SETUP, 0, 0, (uint8_t *) setup, 8, NULL) == USB_RET_ACK);
    modem_expect('C', -1);
    modem_send('N', got[1], NULL, 0);
    settle();
    CHECK(transact(USB_PID_IN, 0, 1, data, 8, &n) == USB_RET_STALL);

    /* The windows. */
    for (int i = 0; i < 64; i++) {
        data[0] = i;
        CHECK(transact(USB_PID_OUT, 1, i & 1, data, 1, NULL) == USB_RET_ACK);
    }
    CHECK(transact(USB_PID_OUT, 1, 0, data, 1, NULL) == USB_RET_NAK);
    for (int i = 0; i < 64; i++)
        CHECK((modem_expect('O', 1) == 1) && (got[4] == i));
    modem_send('O', 1, NULL, 0);
    settle();
    CHECK(transact(USB_PID_OUT, 1, 0, data, 1, NULL) == USB_RET_ACK);
    CHECK(transact(USB_PID_OUT, 1, 1, data, 1, NULL) == USB_RET_NAK);
    modem_expect('O', 1);
    for (int i = 0; i < 64; i++) {
        data[0] = i;
        modem_send('I', 1, data, 1 + (i % 64));
    }
    settle();
    for (int i = 0; i < 64; i++) {
        CHECK((transact(USB_PID_IN, 1, i & 1, data, 64, &n) == USB_RET_ACK) && (n == (1 + i)) && (data[0] == i));
        modem_expect('I', 1);
    }
    CHECK(transact(USB_PID_IN, 1, 0, data, 64, &n) == USB_RET_NAK);

    /* The modem restarts, then its program goes and comes back. */
    modem_send('U', 0, NULL, 0);
    settle();
    CHECK(usb == NULL);
    modem_plug();
    CHECK(plugs == 2);
    plat_netsocket_close(modem);
    modem = -1;
    settle();
    CHECK(usb == NULL);
    for (int i = 0; (i < 5000) && (modem == (SOCKET) -1); i++) {
        step();
        modem = plat_netsocket_accept(server);
    }
    CHECK(modem != (SOCKET) -1);
    modem_plug();

    /* Nonsense closes the connection. */
    {
        const uint8_t bad[4] = { 'I', 1, 0xff, 0xff };

        CHECK(plat_netsocket_send(modem, bad, 4, NULL) == 4);
    }
    settle();
    CHECK(usb == NULL);

    usb_dsl502t_device.close(dev);
    plat_netsocket_close(modem);
    plat_netsocket_close(server);
}

/* Against the modem's program. */
static void
put32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++)
        p[i] = (v >> (8 * i)) & 0xff;
}

static uint32_t
get32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t) p[3] << 24);
}

static int
rndis(uint32_t type, const uint32_t *body, int words, uint8_t *answer)
{
    uint8_t m[64];
    uint8_t notice[64];
    int     len = 12 + (words * 4);
    int     n;

    put32(m, type);
    put32(m + 4, len);
    put32(m + 8, 1);
    for (int i = 0; i < words; i++)
        put32(m + 12 + (i * 4), body[i]);
    CHECK(control(0x21, 0, 0, m, len) == 0);
    in_packet(2, notice);
    n = control(0xa1, 1, 0, answer, 1024);
    CHECK((n >= 16) && (get32(answer) == (type | 0x80000000)) && (get32(answer + 12) == 0));
    return n;
}

static void
live(void)
{
    static uint8_t in[4096];
    uint8_t        frame[44 + 342];
    uint8_t        answer[1024];
    uint8_t       *ip   = frame + 44 + 14;
    uint8_t       *dhcp = ip + 28;
    uint32_t       sum  = 0;
    int            len;
    int            n;
    void          *dev = usb_dsl502t_device.init(&usb_dsl502t_device);

    for (int i = 0; (i < 150000) && (usb == NULL); i++)
        step();
    CHECK(usb != NULL);
    enumerate();
    printf("plugged in: %04x:%04x %s, %s\n", usb->dev_desc[8] | (usb->dev_desc[9] << 8),
           usb->dev_desc[10] | (usb->dev_desc[11] << 8), usb->strings[0], usb->strings[1]);

    rndis(2, (const uint32_t[]) { 1, 0, 0x4000 }, 3, answer);
    rndis(4, (const uint32_t[]) { 0x01010101, 0, 20, 0 }, 4, answer);
    memset(frame, 0x00, sizeof(frame));
    memset(frame + 44, 0xff, 6);
    memcpy(frame + 50, answer + 8 + get32(answer + 20), 6);
    printf("address %02x:%02x:%02x:%02x:%02x:%02x\n", frame[50], frame[51], frame[52], frame[53], frame[54], frame[55]);
    rndis(5, (const uint32_t[]) { 0x0001010e, 4, 20, 0, 0x0d }, 5, answer);

    /* DHCPDISCOVER. */
    put32(frame, 1);
    put32(frame + 4, sizeof(frame));
    put32(frame + 8, 36);
    put32(frame + 12, sizeof(frame) - 44);
    frame[56] = 0x08;
    memcpy(ip, (const uint8_t[]) { 0x45, 0, 1, 72, 0, 0, 0, 0, 64, 17 }, 10);
    memset(ip + 16, 0xff, 4);
    for (int i = 0; i < 20; i += 2)
        sum += (ip[i] << 8) | ip[i + 1];
    sum    = ~((sum & 0xffff) + (sum >> 16)) & 0xffff;
    ip[10] = sum >> 8;
    ip[11] = sum & 0xff;
    memcpy(ip + 20, (const uint8_t[]) { 0, 68, 0, 67, 1, 52, 0, 0 }, 8);
    memcpy(dhcp, (const uint8_t[]) { 1, 1, 6, 0, 1, 2, 3, 4, 0, 0, 0x80, 0 }, 12);
    memcpy(dhcp + 28, frame + 50, 6);
    memcpy(dhcp + 236, (const uint8_t[]) { 0x63, 0x82, 0x53, 0x63, 53, 1, 1, 55, 2, 1, 3, 0xff }, 12);
    bulk_out(frame, sizeof(frame));

    for (int tries = 0; tries < 50; tries++) {
        const uint8_t *f = in + 44;

        len = 0;
        do {
            n = in_packet(1, in + len);
            len += n;
        } while ((n == 64) && (len < (int) (sizeof(in) - 64)));
        if ((len > 330) && (f[12] == 0x08) && (f[13] == 0) && (f[23] == 17) && (f[37] == 68)) {
            printf("offered %d.%d.%d.%d after %d NAKs\n", f[58], f[59], f[60], f[61], naks);
            usb_dsl502t_device.close(dev);
            return;
        }
        if (!(tries % 10))
            bulk_out(frame, sizeof(frame));
    }
    CHECK(!"no DHCP offer");
}

int
main(int argc, char **argv)
{
    if (argc > 1) {
        port = atoi(argv[1]);
        live();
    } else
        self_test();

    return 0;
}
