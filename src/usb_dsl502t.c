/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          D-Link DSL-502T ADSL modem on its USB port. The modem itself
 *          runs in another program on this computer: Open ADSL's
 *          tools.ar7.usbport, which runs the modem's own firmware and is
 *          the USB host of its port. This file is the same port as the
 *          guest sees it. The descriptors come from the firmware, and
 *          whole packets and control requests cross a TCP connection.
 *
 *          Each message is a type, an argument, a 16-bit little-endian
 *          length and that many bytes.
 *
 *          From the modem:
 *            V  protocol version in the argument
 *            D  device descriptor
 *            C  configuration descriptor
 *            S  string descriptor of index <argument>, as ASCII
 *            P  the modem is plugged in
 *            U  the modem is unplugged: it is restarting
 *            R  the bus reset with that number is done
 *            A  answer to the control request with that number
 *            N  that control request was stalled
 *            I  IN packet of endpoint <argument>
 *            O  endpoint <argument> took an OUT packet
 *          To the modem:
 *            R  bus reset, with a number
 *            F  SET_CONFIGURATION to the argument
 *            C  control request with a number: Setup packet, then data
 *            O  OUT packet for endpoint <argument>
 *            I  the guest took an IN packet of endpoint <argument>
 *
 *          At most DSL_WINDOW packets wait on an endpoint each way.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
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
#include <86box/plat_unused.h>

#define DSL_VERSION    1
#define DSL_PORT       15502
#define DSL_WINDOW     64
#define DSL_EPS        4
#define DSL_STRINGS    8
#define DSL_HEAD       4
#define DSL_BUFFER     65536

/* Guest time between looks at the connection, and between attempts to make
   one while the modem's program is not running. */
#define DSL_POLL_US    1000.0
#define DSL_RETRY_US   1000000.0

typedef struct dsl_queue_t {
    uint8_t data[DSL_WINDOW][64];
    uint8_t len[DSL_WINDOW];
    int     head;
    int     count;
} dsl_queue_t;

typedef struct dsl502t_t {
    usb_dev_t       usb;
    const device_t *info;
    pc_timer_t      timer;
    uint16_t        port;
    SOCKET          sock;
    int             open;      /* sock is a socket */
    int             connected;
    int             plugged;

    uint8_t         dev_desc[18];
    uint8_t         cfg_desc[USB_CTRL_BUF];
    int             cfg_len;
    char            text[DSL_STRINGS][127];
    const char     *strings[DSL_STRINGS];
    int             n_strings;

    /* A bus reset under way in the modem: everything is NAKed, and what
       still arrives from before it is dropped. */
    uint8_t         reset_no;
    int             resetting;

    uint8_t         ctl_no;
    int             ctl_done;
    int             ctl_ret;
    uint8_t         ctl_data[USB_CTRL_BUF];

    dsl_queue_t     in[DSL_EPS];
    int             room[DSL_EPS]; /* OUT packets the modem still has room for */

    uint8_t         rx[DSL_BUFFER];
    int             rx_len;
    uint8_t         tx[DSL_BUFFER];
    int             tx_len;
    int             broken;    /* close the connection at the next poll */
} dsl502t_t;

static void
dsl502t_flush(dsl502t_t *dev)
{
    while (dev->connected && !dev->broken && (dev->tx_len > 0)) {
        int wouldblock = 0;
        int n          = plat_netsocket_send(dev->sock, dev->tx, dev->tx_len, &wouldblock);

        if (n <= 0) {
            if (!wouldblock)
                dev->broken = 1;
            return;
        }
        dev->tx_len -= n;
        memmove(dev->tx, dev->tx + n, dev->tx_len);
    }
}

static void
dsl502t_send(dsl502t_t *dev, char type, uint8_t arg, const uint8_t *a, int a_len, const uint8_t *b, int b_len)
{
    uint8_t *p   = dev->tx + dev->tx_len;
    int      len = a_len + b_len;

    if (!dev->connected || dev->broken)
        return;

    /* The windows keep the queue far below this, unless the modem's program
       has stopped reading. */
    if ((dev->tx_len + DSL_HEAD + len) > DSL_BUFFER) {
        dev->broken = 1;
        return;
    }

    p[0] = (uint8_t) type;
    p[1] = arg;
    p[2] = len & 0xff;
    p[3] = len >> 8;
    if (a_len > 0)
        memcpy(p + DSL_HEAD, a, a_len);
    if (b_len > 0)
        memcpy(p + DSL_HEAD + a_len, b, b_len);
    dev->tx_len += DSL_HEAD + len;

    dsl502t_flush(dev);
}

static void
dsl502t_clear(dsl502t_t *dev)
{
    memset(dev->in, 0x00, sizeof(dev->in));
    for (int i = 0; i < DSL_EPS; i++)
        dev->room[i] = DSL_WINDOW;
}

/* The firmware answers a request in its own time, so the request is NAKed
   until the answer is in. */
static int
dsl502t_control(usb_dev_t *usb, const uint8_t *setup, uint8_t *data)
{
    dsl502t_t *dev     = (dsl502t_t *) usb->priv;
    int        wlength = setup[6] | (setup[7] << 8);

    if (!usb->ctl_retry) {
        dev->ctl_no++;
        dev->ctl_done = 0;
        dsl502t_send(dev, 'C', dev->ctl_no, setup, 8, data, (setup[0] & 0x80) ? 0 : wlength);
        return USB_DATA_NAK;
    }

    if (!dev->ctl_done)
        return USB_DATA_NAK;

    if (dev->ctl_ret > 0)
        memcpy(data, dev->ctl_data, dev->ctl_ret);
    return dev->ctl_ret;
}

static int
dsl502t_data_in(usb_dev_t *usb, int ep, uint8_t *buf, int maxlen)
{
    dsl502t_t   *dev = (dsl502t_t *) usb->priv;
    dsl_queue_t *q;
    int          len;

    if ((ep >= DSL_EPS) || dev->resetting)
        return USB_DATA_NAK;

    q = &dev->in[ep];
    if (q->count == 0)
        return USB_DATA_NAK;

    len = q->len[q->head];
    if (len > maxlen)
        len = maxlen;
    memcpy(buf, q->data[q->head], len);
    q->head = (q->head + 1) % DSL_WINDOW;
    q->count--;
    dsl502t_send(dev, 'I', ep, NULL, 0, NULL, 0);

    return len;
}

static int
dsl502t_data_out(usb_dev_t *usb, int ep, const uint8_t *buf, int len)
{
    dsl502t_t *dev = (dsl502t_t *) usb->priv;

    if ((ep >= DSL_EPS) || dev->resetting || (dev->room[ep] == 0))
        return USB_DATA_NAK;

    dev->room[ep]--;
    dsl502t_send(dev, 'O', ep, buf, len, NULL, 0);

    return 0;
}

static void
dsl502t_bus_reset(usb_dev_t *usb)
{
    dsl502t_t *dev = (dsl502t_t *) usb->priv;

    /* usb_dev_remove() and unplugging reset it too, without a modem. */
    if (!dev->plugged)
        return;

    dsl502t_clear(dev);
    dev->reset_no++;
    dev->resetting = 1;
    dsl502t_send(dev, 'R', dev->reset_no, NULL, 0, NULL, 0);
}

static void
dsl502t_configured(usb_dev_t *usb, int config)
{
    dsl502t_send((dsl502t_t *) usb->priv, 'F', config, NULL, 0, NULL, 0);
}

static const usb_dev_ops_t dsl502t_ops = {
    .control    = dsl502t_control,
    .data_in    = dsl502t_data_in,
    .data_out   = dsl502t_data_out,
    .reset      = dsl502t_bus_reset,
    .configured = dsl502t_configured
};

static void
dsl502t_unplug(dsl502t_t *dev)
{
    if (!dev->plugged)
        return;

    dev->plugged   = 0;
    dev->resetting = 0;
    usb_dev_remove(&dev->usb);
}

static void
dsl502t_plug(dsl502t_t *dev)
{
    const uint8_t mps = dev->dev_desc[7];

    if (dev->plugged)
        return;

    if ((dev->dev_desc[0] != 18) || (dev->cfg_len < 9) || (mps < 8) || (mps > 64) || (mps & (mps - 1))) {
        dev->broken = 1;
        return;
    }

    /* The device core has one configuration, and the first was sent. */
    dev->dev_desc[17] = 1;

    for (int i = 0; i < DSL_STRINGS; i++)
        dev->strings[i] = dev->text[i];

    dev->usb.name      = "D-Link DSL-502T";
    dev->usb.low_speed = 0;
    dev->usb.dev_desc  = dev->dev_desc;
    dev->usb.cfg_desc  = dev->cfg_desc;
    dev->usb.cfg_len   = dev->cfg_len;
    dev->usb.strings   = dev->strings;
    dev->usb.n_strings = dev->n_strings;
    dev->usb.ops       = &dsl502t_ops;
    dev->usb.priv      = dev;
    usb_dev_init(&dev->usb);
    dsl502t_clear(dev);

    dev->plugged = 1;
    usb_dev_add(&dev->usb, dev->info);
}

static void
dsl502t_message(dsl502t_t *dev, char type, uint8_t arg, const uint8_t *data, int len)
{
    dsl_queue_t *q;

    switch (type) {
        case 'V':
            if (arg != DSL_VERSION)
                dev->broken = 1;
            break;

        case 'D':
            if (!dev->plugged && (len == sizeof(dev->dev_desc))) {
                memcpy(dev->dev_desc, data, len);
                dev->cfg_len   = 0;
                dev->n_strings = 0;
                memset(dev->text, 0x00, sizeof(dev->text));
            }
            break;

        case 'C':
            if (!dev->plugged && (len <= (int) sizeof(dev->cfg_desc))) {
                memcpy(dev->cfg_desc, data, len);
                dev->cfg_len = len;
            }
            break;

        case 'S':
            if (!dev->plugged && (arg >= 1) && (arg <= DSL_STRINGS)) {
                snprintf(dev->text[arg - 1], sizeof(dev->text[0]), "%.*s", len, (const char *) data);
                if (arg > dev->n_strings)
                    dev->n_strings = arg;
            }
            break;

        case 'P':
            dsl502t_plug(dev);
            break;

        case 'U':
            dsl502t_unplug(dev);
            break;

        case 'R':
            if (arg == dev->reset_no)
                dev->resetting = 0;
            break;

        case 'A':
        case 'N':
            if (!dev->resetting && (arg == dev->ctl_no) && (len <= USB_CTRL_BUF)) {
                memcpy(dev->ctl_data, data, len);
                dev->ctl_ret  = (type == 'A') ? len : USB_DATA_STALL;
                dev->ctl_done = 1;
            }
            break;

        case 'I':
            if (dev->resetting || (arg >= DSL_EPS) || (len > 64))
                break;
            q = &dev->in[arg];
            if (q->count < DSL_WINDOW) {
                const int tail = (q->head + q->count) % DSL_WINDOW;

                memcpy(q->data[tail], data, len);
                q->len[tail] = len;
                q->count++;
            }
            break;

        case 'O':
            if (!dev->resetting && (arg < DSL_EPS) && (dev->room[arg] < DSL_WINDOW))
                dev->room[arg]++;
            break;

        default:
            break;
    }
}

static void
dsl502t_receive(dsl502t_t *dev)
{
    int wouldblock;
    int n;
    int pos;

    do {
        wouldblock = 0;
        n          = plat_netsocket_receive(dev->sock, dev->rx + dev->rx_len, DSL_BUFFER - dev->rx_len, &wouldblock);
        if (n > 0)
            dev->rx_len += n;
        else if ((n == 0) || !wouldblock)
            dev->broken = 1;

        pos = 0;
        while (!dev->broken && ((dev->rx_len - pos) >= DSL_HEAD)) {
            const uint8_t *p   = dev->rx + pos;
            const int      len = p[2] | (p[3] << 8);

            /* No message is longer than the largest control answer. */
            if (len > USB_CTRL_BUF) {
                dev->broken = 1;
                break;
            }
            if ((dev->rx_len - pos) < (DSL_HEAD + len))
                break;
            dsl502t_message(dev, (char) p[0], p[1], p + DSL_HEAD, len);
            pos += DSL_HEAD + len;
        }
        dev->rx_len -= pos;
        memmove(dev->rx, dev->rx + pos, dev->rx_len);
    } while ((n > 0) && !dev->broken);
}

static void
dsl502t_disconnect(dsl502t_t *dev)
{
    dsl502t_unplug(dev);
    if (dev->open)
        plat_netsocket_close(dev->sock);
    dev->open      = 0;
    dev->connected = 0;
    dev->broken    = 0;
    dev->rx_len    = 0;
    dev->tx_len    = 0;
}

static void
dsl502t_poll(void *priv)
{
    dsl502t_t *dev = (dsl502t_t *) priv;

    if (!dev->open) {
        dev->sock = plat_netsocket_create(NET_SOCKET_TCP);
        dev->open = (dev->sock != (SOCKET) -1);
        if (dev->open && (plat_netsocket_connect(dev->sock, "127.0.0.1", dev->port) < 0))
            dev->broken = 1;
    } else if (!dev->connected) {
        const int state = plat_netsocket_connected(dev->sock);

        if (state > 0)
            dev->connected = 1;
        else if (state < 0)
            dev->broken = 1;
    }

    if (dev->connected) {
        dsl502t_flush(dev);
        dsl502t_receive(dev);
    }

    if (dev->broken)
        dsl502t_disconnect(dev);

    timer_on_auto(&dev->timer, dev->open ? DSL_POLL_US : DSL_RETRY_US);
}

static void *
dsl502t_init(const device_t *info)
{
    dsl502t_t *dev = (dsl502t_t *) calloc(1, sizeof(dsl502t_t));

    dev->info = info;
    dev->port = device_get_config_int("port");

    timer_add(&dev->timer, dsl502t_poll, dev, 0);
    timer_on_auto(&dev->timer, DSL_POLL_US);

    return dev;
}

static void
dsl502t_close(void *priv)
{
    dsl502t_t *dev = (dsl502t_t *) priv;

    timer_disable(&dev->timer);
    dsl502t_disconnect(dev);
    free(dev);
}

static const device_config_t dsl502t_config[] = {
    // clang-format off
    {
        .name           = "port",
        .description    = "TCP port of the modem (Open ADSL, on this computer)",
        .type           = CONFIG_SPINNER,
        .default_string = NULL,
        .default_int    = DSL_PORT,
        .file_filter    = NULL,
        .spinner        = {
            .min  = 1,
            .max  = 65535,
            .step = 1
        },
        .selection      = { { 0 } },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t usb_dsl502t_device = {
    .name          = "D-Link DSL-502T ADSL Modem (USB)",
    .internal_name = "usb_dsl502t",
    .flags         = DEVICE_USB,
    .local         = 0,
    .init          = dsl502t_init,
    .close         = dsl502t_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = dsl502t_config
};
