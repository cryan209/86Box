/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          USRobotics Courier modem.
 *
 *          The modem's own firmware runs on emulated copies of its
 *          processors (see char_courier_board.cpp). This is the cable to
 *          it: unlike a plain byte pipe it carries the modem control lines
 *          and the line format, which the firmware's serial Plug and Play,
 *          DTR handling and flow control depend on.
 *
 *          It is a stream made of pairs of bytes, a tag and a value:
 *            0    a data byte
 *            1    to the modem, CHAR_COM_DTR/RTS/BREAK;
 *                 from the modem, CHAR_COM_CTS/DSR/RI/DCD
 *            2-4  to the modem: data bits, parity and stop bits
 *            5-8  to the modem: baud rate, low byte first
 *            9    to the modem, what it should send besides: 1 for its
 *                 lamps, 2 for its speaker; from the modem, the lamps it
 *                 drives itself: AA CD OH MR CS SYN ARQ NS from bit 0
 *            10   from the modem, a sample of what is on its speaker,
 *                 mu-law at 8000 Hz; none while the speaker is off
 *            11   from the modem, more of its lamps: B1 B2 HS and messages
 *                 from bit 0
 *            12   to the modem, a sample from its microphone, as those of 10
 *            13   to the modem, whether its handset is up
 *            14   to the modem, which of its buttons are down
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <86box/86box.h>
#include <86box/device.h>
#include <86box/char.h>
#include <86box/char_courier.h>
#include <86box/char_courier_board.h>
#include <86box/modem/modem_common.h>
#include <86box/modem/modem_sound.h>
#include <86box/mem.h>
#include <86box/rom.h>
#include <86box/sound.h>
#include <86box/timer.h>

/* device_t's local */
#define COURIER_IS_HST       1
#define COURIER_IS_SPORTSTER 2 /* an external one */

#define TAG_DATA        0
#define TAG_LINES       1
#define TAG_DATA_BITS   2
#define TAG_PARITY      3
#define TAG_STOP_BITS   4
#define TAG_BAUD        5
#define TAG_LAMPS       9
#define TAG_SPEAKER     10
#define TAG_MORE_LAMPS  11
#define TAG_MICROPHONE  12
#define TAG_HANDSET     13
#define TAG_BUTTONS     14

#define WANT_LAMPS      1
#define WANT_SPEAKER    2

#define TX_SIZE         65536
#define RX_SIZE         16384
#define STATUS_EVENTS   64

/* The UART asks for a byte once per bit time. With nothing buffered, going
   to the modem once per character is enough. */
#define IDLE_READS      8

/* The speaker is asked for sound every 20 ms, and starts a few times that
   behind the modem, whose own pace is not that even. */
#define SPEAKER_RATE    8000
#define SPEAKER_LAG     8
#define SPEAKER_SIZE    4096 /* a power of 2 */

typedef struct {
    char_port_t *port;
    int          instance;

    courier_board_t *board;    /* NULL if its ROMs are not there */
    const char      *firmware; /* its file */
    pc_timer_t       timer;
    int              account; /* as the lamps show it */

    uint8_t control; /* the lines as the guest last set them */

    uint8_t tx[TX_SIZE];
    size_t  tx_len;

    uint8_t rx[RX_SIZE]; /* data bytes */
    size_t  rx_pos;
    size_t  rx_len;
    int     idle_reads;

    /* Each change is shown to the guest for one poll, so that a short pulse
       is not lost. */
    uint8_t status;
    uint8_t status_events[STATUS_EVENTS];
    size_t  status_len;

    void    *speaker;
    int16_t  speaker_buf[SPEAKER_SIZE];
    uint32_t speaker_in;
    uint32_t speaker_out;
    int      speaker_wait;
    double   speaker_pos;     /* between speaker_near[1] and [2] */
    double   speaker_near[4]; /* the samples around the one to play */

    int handset;          /* it has one */
    int handset_up;       /* as the modem was told */
    int has_buttons;
    int buttons;          /* that are down, as the modem was told */
    int microphone;       /* it has one */
    int microphone_sum;   /* of the samples that make up the next one */
    int microphone_count;
    int microphone_pos;
} char_courier_t;

/* Read by the user interface. */
static atomic_int lamps_fitted[SERIAL_MAX];
static atomic_int lamps_lit[SERIAL_MAX];

static void
lamps_set(const char_courier_t *dev, int mask, int on)
{
    if (dev->instance < 0)
        return;
    if (on)
        atomic_fetch_or(&lamps_lit[dev->instance], mask);
    else
        atomic_fetch_and(&lamps_lit[dev->instance], ~mask);
}

int
courier_lamps_take(int port)
{
    const int data = (1 << COURIER_LAMP_RD) | (1 << COURIER_LAMP_SD);

    if ((port < 0) || (port >= SERIAL_MAX) || !atomic_load(&lamps_fitted[port]))
        return -1;

    return atomic_fetch_and(&lamps_lit[port], ~data);
}

void
courier_handset_press(int port)
{
    if ((courier_lamps_take(port) >= 0) && (atomic_load(&lamps_lit[port]) & COURIER_LAMPS_HANDSET))
        atomic_fetch_xor(&lamps_lit[port], COURIER_HANDSET_UP);
}

void
courier_buttons_press(int port, int which)
{
    if ((port < 0) || (port >= SERIAL_MAX) || !atomic_load(&lamps_fitted[port]) || !(atomic_load(&lamps_lit[port]) & COURIER_LAMPS_VOLUME))
        return;
    atomic_fetch_and(&lamps_lit[port], ~(COURIER_PRESS_BOTH << COURIER_LAMPS_BUTTONS));
    atomic_fetch_or(&lamps_lit[port], which << COURIER_LAMPS_BUTTONS);
}

/* The lamps the firmware drives, in the order the cable carries them. */
static void
lamps_from_modem(const char_courier_t *dev, uint8_t val)
{
    static const uint8_t order[] = { COURIER_LAMP_AA, COURIER_LAMP_CD, COURIER_LAMP_OH, COURIER_LAMP_MR,
                                     COURIER_LAMP_CS, COURIER_LAMP_SYN, COURIER_LAMP_ARQ, COURIER_LAMP_NS };

    for (size_t i = 0; i < sizeof(order); i++)
        lamps_set(dev, 1 << order[i], val & (1 << i));
}

/* The lamps wired to the cable. */
static void
lamps_from_cable(const char_courier_t *dev)
{
    lamps_set(dev, 1 << COURIER_LAMP_TR, dev->control & CHAR_COM_DTR);
    lamps_set(dev, 1 << COURIER_LAMP_RS, dev->control & CHAR_COM_RTS);
}

static void
courier_flush(char_courier_t *dev)
{
    if (dev->board != NULL)
        courier_board_send(dev->board, dev->tx, dev->tx_len);
    dev->tx_len = 0;
}

static int
courier_queue(char_courier_t *dev, uint8_t tag, uint8_t val)
{
    if ((dev->board == NULL) || ((dev->tx_len + 2) > TX_SIZE))
        return 0;

    dev->tx[dev->tx_len++] = tag;
    dev->tx[dev->tx_len++] = val;
    return 1;
}

static void
courier_send_format(char_courier_t *dev)
{
    courier_queue(dev, TAG_DATA_BITS, dev->port->com.data_bits);
    courier_queue(dev, TAG_PARITY, dev->port->com.parity);
    courier_queue(dev, TAG_STOP_BITS, dev->port->com.stop_bits);
    for (int i = 0; i < 4; i++)
        courier_queue(dev, TAG_BAUD + i, (uint8_t) (dev->port->com.baud >> (8 * i)));
}

static void
courier_connected(char_courier_t *dev)
{
    lamps_set(dev, COURIER_LAMPS_ONLINE, 1);
    lamps_from_cable(dev);

    courier_queue(dev, TAG_LAMPS, WANT_LAMPS | WANT_SPEAKER);
    courier_send_format(dev);
    courier_queue(dev, TAG_LINES, dev->control);
    courier_flush(dev);
    char_update_status(dev->port);
}

static int16_t
ulaw_decode(uint8_t val)
{
    const uint8_t inv    = ~val;
    const int     linear = ((((inv & 0x0f) << 3) + 0x84) << ((inv >> 4) & 0x07)) - 0x84;

    return (int16_t) ((inv & 0x80) ? -linear : linear);
}

static void
courier_record(char_courier_t *dev, uint8_t tag, uint8_t val)
{
    switch (tag) {
        case TAG_DATA:
            dev->rx[dev->rx_len++] = val;
            break;
        case TAG_LINES:
            if (dev->status_len == STATUS_EVENTS)
                dev->status_len--;
            dev->status_events[dev->status_len++] = val & (CHAR_COM_CTS | CHAR_COM_DSR | CHAR_COM_RI | CHAR_COM_DCD);
            break;
        case TAG_LAMPS:
            lamps_from_modem(dev, val);
            break;
        case TAG_MORE_LAMPS:
            lamps_set(dev, 1 << COURIER_LAMP_B1, val & 1);
            lamps_set(dev, 1 << COURIER_LAMP_B2, val & 2);
            lamps_set(dev, 1 << COURIER_LAMP_HS, val & 4);
            lamps_set(dev, COURIER_MESSAGE_LIT, val & 8);
            break;
        case TAG_SPEAKER:
            /* Too far behind the modem, half of what is waiting goes. */
            if ((dev->speaker_in - dev->speaker_out) == SPEAKER_SIZE)
                dev->speaker_out += SPEAKER_SIZE / 2;
            dev->speaker_buf[dev->speaker_in++ & (SPEAKER_SIZE - 1)] = ulaw_decode(val);
            break;
        default: /* from a later revision */
            break;
    }
}

static void
courier_poll(char_courier_t *dev)
{
    uint8_t buf[8192];

    if (dev->board == NULL)
        return;

    const int account = courier_board_account(dev->board);
    if (account != dev->account) {
        lamps_set(dev, 7 << COURIER_LAMPS_ACCOUNT, 0);
        lamps_set(dev, account << COURIER_LAMPS_ACCOUNT, 1);
        dev->account = account;
    }

    dev->rx_len -= dev->rx_pos;
    memmove(dev->rx, &dev->rx[dev->rx_pos], dev->rx_len);
    dev->rx_pos = 0;

    /* Data not read by the guest yet holds the modem back. */
    const size_t room = ((RX_SIZE - dev->rx_len) < sizeof(buf)) ? 0 : sizeof(buf);
    const size_t len  = courier_board_receive(dev->board, buf, room, dev->rx_len);

    for (size_t i = 0; i < len; i += 2)
        courier_record(dev, buf[i], buf[i + 1]);
}

static size_t
char_courier_read(uint8_t *buf, size_t len, void *priv)
{
    char_courier_t *dev = (char_courier_t *) priv;

    if (dev->rx_pos == dev->rx_len) {
        if (++dev->idle_reads < IDLE_READS)
            return 0;
        dev->idle_reads = 0;
        courier_poll(dev);
    }

    if (len > (dev->rx_len - dev->rx_pos))
        len = dev->rx_len - dev->rx_pos;
    if (len > 0) {
        memcpy(buf, &dev->rx[dev->rx_pos], len);
        dev->rx_pos += len;
        /* More may be waiting behind it. */
        dev->idle_reads = IDLE_READS;
        lamps_set(dev, 1 << COURIER_LAMP_RD, 1);
    }

    return len;
}

static size_t
char_courier_write(uint8_t *buf, size_t len, void *priv)
{
    char_courier_t *dev = (char_courier_t *) priv;
    size_t          n   = 0;

    while ((n < len) && courier_queue(dev, TAG_DATA, buf[n]))
        n++;
    courier_flush(dev);
    if (n > 0)
        lamps_set(dev, 1 << COURIER_LAMP_SD, 1);

    return n;
}

static uint32_t
char_courier_status(void *priv)
{
    char_courier_t *dev = (char_courier_t *) priv;

    if (dev->board == NULL)
        return CHAR_DISCONNECTED;
    courier_poll(dev);

    if (dev->status_len > 0) {
        dev->status = dev->status_events[0];
        dev->status_len--;
        memmove(dev->status_events, &dev->status_events[1], dev->status_len);
    }

    return dev->status;
}

static void
char_courier_control(uint32_t flags, void *priv)
{
    char_courier_t *dev = (char_courier_t *) priv;

    dev->control = flags & (CHAR_COM_DTR | CHAR_COM_RTS | CHAR_COM_BREAK);
    if (dev->board == NULL)
        return;

    lamps_from_cable(dev);
    courier_queue(dev, TAG_LINES, dev->control);
    courier_flush(dev);
}

static void
char_courier_port_config(void *priv)
{
    char_courier_t *dev = (char_courier_t *) priv;

    courier_send_format(dev);
    courier_flush(dev);
}

static void
courier_speaker(int32_t *buffer, uint16_t len, void *priv)
{
    char_courier_t *dev = (char_courier_t *) priv;

    /* A guest that has no use for the port does not poll it. */
    courier_poll(dev);

    double *s = dev->speaker_near;

    if ((dev->speaker_in != dev->speaker_out) && (dev->speaker_wait < SPEAKER_LAG))
        dev->speaker_wait++;

    for (uint16_t i = 0; i < len; i++) {
        dev->speaker_pos += (double) SPEAKER_RATE / sound_sample_rate;
        while (dev->speaker_pos >= 1.0) {
            dev->speaker_pos -= 1.0;
            memmove(s, &s[1], 3 * sizeof(double));
            s[3] = 0.0;
            if (dev->speaker_out == dev->speaker_in)
                dev->speaker_wait = 0; /* one gap, not a row of them */
            else if (dev->speaker_wait == SPEAKER_LAG)
                s[3] = dev->speaker_buf[dev->speaker_out++ & (SPEAKER_SIZE - 1)];
        }

        /* Catmull-Rom */
        const double  x   = dev->speaker_pos;
        const int32_t out = (int32_t) (s[1] + 0.5 * x * (s[2] - s[0] + x * (2.0 * s[0] - 5.0 * s[1] + 4.0 * s[2] - s[3] + x * (3.0 * (s[1] - s[2]) + s[3] - s[0]))));

        buffer[i << 1] += out;
        buffer[(i << 1) + 1] += out;
    }
}

static uint8_t
ulaw_encode(int val)
{
    const int sign = (val < 0) ? 0x80 : 0;
    int       top  = 7;

    val = MIN(abs(val), 32635) + 0x84;
    while ((top > 0) && !(val & (0x80 << top)))
        top--;
    return (uint8_t) ~(sign | (top << 4) | ((val >> (top + 3)) & 0x0f));
}

/* What the sound input has for the microphone, both channels as one. */
static void
courier_microphone(int16_t *buffer, int len, void *priv)
{
    char_courier_t *dev  = (char_courier_t *) priv;
    int             rate = sound_backend_input_get_rate();

    if (rate <= 0)
        rate = SOUND_FREQ;
    if (dev->handset && !dev->handset_up)
        return;

    for (int i = 0; i < len; i++) {
        dev->microphone_sum += (buffer[i << 1] + buffer[(i << 1) + 1]) / 2;
        dev->microphone_count++;
        dev->microphone_pos += SPEAKER_RATE;
        if (dev->microphone_pos >= rate) {
            dev->microphone_pos -= rate;
            courier_queue(dev, TAG_MICROPHONE, ulaw_encode(dev->microphone_sum / dev->microphone_count));
            dev->microphone_sum   = 0;
            dev->microphone_count = 0;
        }
    }
    courier_flush(dev);
}

static void
courier_board_timer(void *priv)
{
    char_courier_t *dev = (char_courier_t *) priv;

    timer_on_auto(&dev->timer, 1000.0);
    if (dev->handset) {
        const int up = !!(atomic_load(&lamps_lit[dev->instance]) & COURIER_HANDSET_UP);
        if (up != dev->handset_up) {
            dev->handset_up = up;
            courier_queue(dev, TAG_HANDSET, (uint8_t) up);
            courier_flush(dev);
        }
    }
    if (dev->has_buttons) {
        const int down = (atomic_load(&lamps_lit[dev->instance]) >> COURIER_LAMPS_BUTTONS) & COURIER_PRESS_BOTH;
        if (down != dev->buttons) {
            dev->buttons = down;
            courier_queue(dev, TAG_BUTTONS, (uint8_t) down);
            courier_flush(dev);
        }
    }
    courier_board_tick(dev->board);
}

/* What the user has set, as the mask courier_board_open() takes. */
static unsigned
courier_switches(void)
{
    static const struct {
        const char *name;
        unsigned    mask;
    } switches[] = {
        { "sw_dtr",         0x100 },
        { "sw_noanswer",    0x004 },
        { "sw_noecho",      0x008 },
        { "sw_numeric",     0x002 },
        { "sw_quietanswer", 0x010 },
        { "sw_escape",      0x020 },
        { "sw_factory",     0x080 },
        { "sw_carrier",     0x200 }
    };
    unsigned mask = device_get_config_int("sw_quiet") ? 0x000 : 0x001;

    if (!device_get_config_int("sw_dumb"))
        mask |= 0x040;

    for (size_t i = 0; i < (sizeof(switches) / sizeof(switches[0])); i++)
        if (device_get_config_int(switches[i].name))
            mask |= switches[i].mask;

    return mask;
}

static int
is_imodem(const char *firmware)
{
    return !strncmp(firmware, COURIER_IMODEM, strlen(COURIER_IMODEM));
}

static int
is_sportster(const char *firmware)
{
    return !strncmp(firmware, COURIER_SPORTSTER, strlen(COURIER_SPORTSTER));
}

/* instance is where its lamps are, -1 for a modem without. */
static char_courier_t *
courier_create(const device_t *info, int instance, const char *nvr_name, int internal)
{
    char_courier_t *dev = (char_courier_t *) calloc(1, sizeof(char_courier_t));

    dev->instance = instance;

    const int   line    = device_get_config_int("line");
    const char *version = device_get_config_bios("firmware");
    const int   external = info->local == COURIER_IS_SPORTSTER;
    const int   courier  = !external && !is_sportster(version); /* which has options that a Sportster does not */
    const courier_line_t settings = {
        .number   = device_get_config_string("number"),
        .internet = (line == COURIER_LINE_OUTSIDE) ? device_get_config_string("internet_number") : NULL,
        .direct   = courier && device_get_config_int("direct"),
        .others   = device_get_config_int("others"),
        .russian  = courier && device_get_config_int("caller_id"),
        .hosts    = device_get_config_string("other_hosts"),
        .sip_server   = (line == COURIER_LINE_SIP) ? device_get_config_string("sip_server") : NULL,
        .sip_user     = device_get_config_string("sip_user"),
        .sip_password = device_get_config_string("sip_password"),
        .sip_port     = device_get_config_int("sip_port"),
        .sip_alaw     = device_get_config_int("sip_law")
    };
    dev->firmware = device_get_bios_file(info, version, 0);
    dev->board    = courier_board_open(dev->firmware, nvr_name, internal, (courier || external) ? courier_switches() : 0, device_get_config_int("cable"),
                                       (line != COURIER_LINE_NONE) ? &settings : NULL);

    const int message = external && !strncmp(version, SPORTSTER_MESSAGE, strlen(SPORTSTER_MESSAGE));
    const int voice   = message || (external && !strncmp(version, SPORTSTER_VOICE, strlen(SPORTSTER_VOICE)));
    dev->has_buttons  = voice && (instance >= 0);
    if (instance >= 0) {
        atomic_store(&lamps_lit[instance], is_imodem(version) ? COURIER_LAMPS_ISDN :
                     (external ? (COURIER_LAMPS_SPORTSTER | (voice ? COURIER_LAMPS_VOLUME : 0) | (message ? COURIER_LAMPS_MESSAGE : 0)) : (courier ? 0 : COURIER_LAMPS_HANDSET)));
        atomic_store(&lamps_fitted[instance], 1);
    }

    dev->speaker = sound_source_add_stream(I_NORMAL, courier_speaker, dev);

    dev->handset    = (instance >= 0) && !external && !courier;
    dev->microphone = (dev->board != NULL) && (dev->handset || message || (external && !strncmp(version, SPORTSTER_VOICE, strlen(SPORTSTER_VOICE))))
        && device_get_config_int("microphone");
    if (dev->microphone) {
        sound_in_add_handler(courier_microphone, dev);
        sound_in_start_input();
    }

    return dev;
}

/* The modem is on its port. */
static void
courier_start(char_courier_t *dev)
{
    if (dev->board != NULL) {
        courier_connected(dev);
        timer_add(&dev->timer, courier_board_timer, dev, 0);
        timer_on_auto(&dev->timer, 1000.0);
    } else
        pclog("Courier: %s or its signal processor's ROM is missing, or not what it should be\n", dev->firmware);
}

void
courier_close(void *priv)
{
    char_courier_t *dev = (char_courier_t *) priv;

    if (dev->instance >= 0)
        atomic_store(&lamps_fitted[dev->instance], 0);
    sound_source_remove(dev->speaker);
    if (dev->microphone) {
        sound_in_stop_input();
        sound_in_remove_handler(courier_microphone, dev);
    }
    if (dev->board != NULL) {
        timer_stop(&dev->timer);
        courier_board_close(dev->board);
    }
    free(dev);
}

/* The NVR file for the firmware that the current device is set to have. */
static void
courier_nvr_name(char *name, size_t size, int com_port)
{
    char nvr_name[40];

    COURIER_NVR_NAME(nvr_name, com_port, is_imodem(device_get_config_bios("firmware")));
    snprintf(name, size, "%s", is_sportster(device_get_config_bios("firmware")) ? "sportster_isa.nvr" : nvr_name);
}

/* Onto a port that is not one of the user's. */
static void
courier_plug(char_courier_t *dev, char_port_t *port)
{
    port->type                = CHAR_PORT_COM;
    port->attached            = 1;
    port->chardev.read        = char_courier_read;
    port->chardev.write       = char_courier_write;
    port->chardev.status      = char_courier_status;
    port->chardev.control     = char_courier_control;
    port->chardev.port_config = char_courier_port_config;
    port->chardev.priv        = dev;

    dev->port = port;
    courier_start(dev);
}

void *
courier_internal_open(const device_t *info, char_port_t *port, int instance)
{
    char nvr_name[40];

    courier_nvr_name(nvr_name, sizeof(nvr_name), 0);
    /* The Sportster has no front panel, only a handset, if it has the ROM for that. */
    if (is_sportster(device_get_config_bios("firmware")) && !rom_present(SPORTSTER_VI_ROM_VOICE))
        instance = -1;
    char_courier_t *dev = courier_create(info, instance, nvr_name, 1);
    courier_plug(dev, port);

    return dev;
}

void *
courier_card_open(const device_t *info, char_port_t *port, const char *nvr_name)
{
    char_courier_t *dev = courier_create(info, -1, nvr_name, 1);

    if (dev->board == NULL) {
        pclog("%s: %s or its signal processor's ROM is missing, or not what it should be\n", info->name, dev->firmware);
        courier_close(dev);
        return NULL;
    }
    courier_plug(dev, port);

    return dev;
}

static void *
char_courier_init(const device_t *info)
{
    char nvr_name[64];

    if (info->local == COURIER_IS_HST)
        snprintf(nvr_name, sizeof(nvr_name), "courier_com%i_hst.nvr", device_get_instance());
    else if (info->local == COURIER_IS_SPORTSTER) /* each lays them out in its own way */
        snprintf(nvr_name, sizeof(nvr_name), "sportster_com%i_%s.nvr", device_get_instance(), device_get_config_bios("firmware"));
    else
        courier_nvr_name(nvr_name, sizeof(nvr_name), device_get_instance());
    char_courier_t *dev = courier_create(info, device_get_instance() - 1, nvr_name, 0);

    dev->port = char_attach(0, char_courier_read, char_courier_write, char_courier_status,
                            char_courier_control, char_courier_port_config, dev);
    courier_start(dev);

    return dev;
}

// clang-format off
static const device_config_t char_courier_config[] = {
    COURIER_FIRMWARE_CONFIG,
    COURIER_CONFIG("5550101")
};

static const device_config_t char_courier_hst_config[] = {
    { .name = "firmware", .description = "Firmware", .type = CONFIG_BIOS, .default_string = "sup0305",
      .bios = { { .name = "Supervisor 3.0, March 1991, DSP 10, May 1991", .internal_name = "sup0305", .bios_type = BIOS_NORMAL,
                  .files_no = 3, .size = 65536,
                  .files = { "roms/modem/courier/sup0305.bin", COURIER_HST_ROM_DSP_LOW, COURIER_HST_ROM_DSP_HIGH, "" } },
                { .files_no = 0 } } },
    COURIER_CONFIG_LINE,
    COURIER_CONFIG_NUMBER("5550104"),
    COURIER_CONFIG_SWITCHES,
    COURIER_CONFIG_CALLS
};

static const device_config_t char_sportster_config[] = {
    SPORTSTER_FIRMWARE_CONFIG,
    COURIER_CONFIG_LINE,
    COURIER_CONFIG_NUMBER("5550105"),
    SPORTSTER_CONFIG_MICROPHONE,
    SPORTSTER_CONFIG_SWITCHES,
    COURIER_CONFIG_CALLS
};
// clang-format on

const device_t char_courier_com_device = {
    .name          = "USRobotics Courier V.Everything",
    .internal_name = "courier",
    .flags         = DEVICE_COM | DEVICE_HOTPLUG,
    .local         = 0,
    .init          = char_courier_init,
    .close         = courier_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = char_courier_config
};

/* The external modem of 1991, with HST and V.32bis. */
const device_t char_courier_hst_com_device = {
    .name          = "USRobotics Courier HST Dual Standard (1991)",
    .internal_name = "courier_hst",
    .flags         = DEVICE_COM | DEVICE_HOTPLUG,
    .local         = COURIER_IS_HST,
    .init          = char_courier_init,
    .close         = courier_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = char_courier_hst_config
};

/* The external Sportsters, fax and voice, from 33600 to V.90. */
const device_t char_sportster_com_device = {
    .name          = "US Robotics Sportster",
    .internal_name = "sportster",
    .flags         = DEVICE_COM | DEVICE_HOTPLUG,
    .local         = COURIER_IS_SPORTSTER,
    .init          = char_courier_init,
    .close         = courier_close,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = char_sportster_config
};
