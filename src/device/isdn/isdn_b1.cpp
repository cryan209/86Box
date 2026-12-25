/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          The AVM B1, an active ISDN card, as its driver sees it.
 *
 *          The card is a transputer behind a link adapter, and a driver
 *          gives it firmware and then speaks to that in CAPI messages. This
 *          takes the place of the firmware: what is loaded is ignored. The
 *          interface is as AVM's B1 Device Driver Kit describes it (the Low
 *          Level Interface) and as the Linux driver uses it (drivers/isdn/
 *          hardware/avm, by Carsten Paeth); no card has been looked at.
 *
 *          A transputer that has been reset takes from its link a 0 for a
 *          poke, a 1 for a peek, or the length of a boot program. How long
 *          the firmware is after that only the firmware knows. The driver
 *          turns interrupts off when it has sent it; and it waits for an
 *          answer after SEND_POLL, which nothing does during the load.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#include <cstring>
#include <deque>
#include <map>

#include <86box/isdn.h>

#include "isdn_capi.hpp"

namespace {

enum { READ = 0x00, WRITE = 0x01, INSTAT = 0x02, OUTSTAT = 0x03, RESET = 0x10 };

enum : uint8_t {
    SEND_INIT = 0x11, SEND_REGISTER = 0x12, SEND_DATA_B3_REQ = 0x13, SEND_RELEASE = 0x14, SEND_MESSAGE = 0x15,
    SEND_CONFIG = 0x21, SEND_POLL = 0x72, SEND_POLLACK = 0x73,
    RECEIVE_MESSAGE = 0x21, RECEIVE_DATA_B3_IND = 0x22, RECEIVE_START = 0x23, RECEIVE_NEW_NCCI = 0x25, RECEIVE_FREE_NCCI = 0x26,
    RECEIVE_INIT = 0x27, RECEIVE_POLL = 0x32
};

/* The latch, whose low bits a driver writes and reads back, and the status
   register, whose low bits tell a B1. The serial EEPROM is on both. */
constexpr uint32_t STAT0 = 0x80a00000;
constexpr uint32_t STAT1 = 0x80e00000;

const char *const SERIAL = "1000001";

constexpr unsigned WAITING = 16; /* reads of INSTAT that make a wait for an answer */
constexpr uint32_t LONGEST = 4096;

void
put(Bytes &m, uint32_t value)
{
    for (int i = 0; i < 4; i++)
        m.push_back(uint8_t(value >> (8 * i)));
}

void
put(Bytes &m, const Bytes &slice)
{
    put(m, uint32_t(slice.size()));
    m.insert(m.end(), slice.begin(), slice.end());
}

/* The serial EEPROM (a 93C46, of which a driver reads 16 words): on STAT0 bit 0
   is its data input, bit 3 its clock and bit 6 its select; its output is bit 7
   of STAT1. AVM's Windows setup takes a card without one for a broken one. It
   looks at the sum of the bytes in the first, for 2 in the low bits of the
   second, and for the serial number in the eight from the fourth. */
class Eeprom {
public:
    Eeprom()
    {
        bytes[1] = 2;
        std::memcpy(&bytes[3], SERIAL, std::strlen(SERIAL));
        for (int i = 1; i < 32; i++)
            bytes[0] = uint8_t(bytes[0] + bytes[i]);
    }

    void write(uint32_t latch)
    {
        const bool rise = (latch & 0x08) && !(last & 0x08);

        last = latch;
        if (!(latch & 0x40)) {
            taken = 0;
            out   = false;
        } else if (rise) {
            if (taken < 9) { /* a start bit, two of what to do and six of where */
                if (taken || (latch & 1)) {
                    command = uint16_t((command << 1) | (latch & 1));
                    taken++;
                }
                at = 0;
            } else if ((command & 0xc0) == 0x80) { /* read */
                const int bit = ((command & 0x0f) * 16 + at++) & 0xff;
                out           = (bytes[bit >> 3] >> (7 - (bit & 7))) & 1;
            }
        }
    }

    bool out = false;

private:
    uint8_t  bytes[32] = {};
    uint32_t last      = 0;
    uint16_t command   = 0;
    int      taken     = 0;
    int      at        = 0;
};

/* What the firmware says it is: strings and the CAPI 2.0 profile. */
Bytes
version()
{
    Bytes      all;
    const auto add = [&](const void *data, size_t len) {
        const uint8_t *from = static_cast<const uint8_t *>(data);
        all.push_back(uint8_t(len));
        all.insert(all.end(), from, from + len);
    };
    uint8_t profile[64] = {};

    profile[0]  = 1;    /* controllers */
    profile[2]  = 2;    /* B channels */
    profile[4]  = 0x01; /* an internal controller */
    profile[8]  = 0x03; /* B1: HDLC, transparent */
    profile[12] = 0x03; /* B2: X.75, transparent */
    profile[16] = 0x01; /* B3: transparent */
    profile[44 + 3] = 0x01; /* DSS1 */
    profile[44 + 5] = 0x02; /* point to multipoint */

    add("3.11-03", 8);
    add("B1", 3);
    add("", 1);
    add(SERIAL, std::strlen(SERIAL) + 1);
    add("", 1);
    add("DSS1", 5);
    add(profile, sizeof(profile));
    add("\x02", 1); /* CAPI 2.0, a number: AVM's DOS driver takes all else for 1.1 */
    return all;
}

} // namespace

struct isdn_b1_t {
    enum State { BOOT, LOADING, RUNNING } state = BOOT;

    CapiController               capi;
    Bytes                        in;
    std::deque<Bytes>            out; /* the first may be read in part */
    size_t                       at      = 0;
    bool                         enabled = false;
    bool                         edge    = false;
    bool                         held    = false; /* in reset */
    uint8_t                      outstat = 0;
    uint8_t                      last    = 0;
    unsigned                     reads   = 0;
    int                          irq     = 0;
    std::map<uint32_t, uint32_t> memory;
    Eeprom                       eeprom;

    explicit isdn_b1_t(const SipLine::Account &account)
        : capi(account)
    {
    }

    void answer(Bytes m)
    {
        if (out.empty())
            edge = true;
        out.push_back(std::move(m));
    }

    void reset()
    {
        state = BOOT;
        in.clear();
        out.clear();
        at      = 0;
        enabled = false;
        capi.clear();
    }

    uint32_t word(size_t from) const
    {
        return uint32_t(in[from]) | (uint32_t(in[from + 1]) << 8) | (uint32_t(in[from + 2]) << 16) | (uint32_t(in[from + 3]) << 24);
    }

    /* The slice at a place, whose end it becomes; false if it is not all there. */
    bool slice(size_t &from, Bytes &to)
    {
        if (in.size() < from + 4)
            return false;
        const uint32_t len = word(from);
        if (len > LONGEST) { /* not a slice, so nothing after it can be trusted */
            in.clear();
            return false;
        }
        if (in.size() < from + 4 + len)
            return false;
        to.assign(in.begin() + long(from) + 4, in.begin() + long(from + 4 + len));
        from += 4 + len;
        return true;
    }

    void boot()
    {
        if (in[0] > 1) {
            state = LOADING;
            in.clear();
        } else if ((in[0] == 0) && (in.size() == 9)) {
            if (memory.size() < 1024)
                memory[word(1)] = word(5);
            if (word(1) == STAT0)
                eeprom.write(word(5));
            in.clear();
        } else if ((in[0] == 1) && (in.size() == 5)) {
            const uint32_t address = word(1);
            const auto     found   = memory.find(address);
            Bytes          value;
            put(value, (address == STAT1) ? (eeprom.out ? 0x81 : 1) : (found == memory.end()) ? 0 : found->second);
            answer(value);
            in.clear();
        }
    }

    void command()
    {
        Bytes  message;
        Bytes  data;
        size_t from = 1;

        switch (in[0]) {
            case SEND_POLL:
                answer({ RECEIVE_POLL });
                break;
            case SEND_CONFIG:
                if (in.size() < 5)
                    return;
                break;
            case SEND_INIT: {
                if (in.size() < 13)
                    return;
                Bytes m { RECEIVE_INIT };
                put(m, version());
                capi.setup(int(word(9) & 0x7f) + 1); /* boards count from 0 */
                answer(m);
                answer({ RECEIVE_START }); /* until which a driver sends no CAPI message */
                break;
            }
            case SEND_REGISTER:
                if (in.size() < 21)
                    return;
                capi.add(uint16_t(word(1)), word(13), word(17));
                break;
            case SEND_RELEASE: {
                if (in.size() < 5)
                    return;
                Bytes m { RECEIVE_FREE_NCCI };
                capi.remove(uint16_t(word(1)));
                put(m, word(1));
                put(m, 0xffffffff);
                answer(m);
                break;
            }
            case SEND_MESSAGE:
                if (!slice(from, message))
                    return;
                capi.message(message, data);
                break;
            case SEND_DATA_B3_REQ:
                if (!slice(from, message) || !slice(from, data))
                    return;
                capi.message(message, data);
                break;
            case SEND_POLLACK:
            default:
                break;
        }
        in.clear();
    }

    void poll()
    {
        CapiController::Out from;

        while ((state == RUNNING) && (out.size() < 32) && capi.take(from)) {
            Bytes m;
            switch (from.kind) {
                case CapiController::Out::MESSAGE:
                case CapiController::Out::DATA:
                    m.push_back((from.kind == CapiController::Out::DATA) ? RECEIVE_DATA_B3_IND : RECEIVE_MESSAGE);
                    put(m, from.application);
                    put(m, from.message);
                    if (from.kind == CapiController::Out::DATA)
                        put(m, from.data);
                    break;
                case CapiController::Out::NEW_NCCI:
                    m.push_back(RECEIVE_NEW_NCCI);
                    put(m, from.application);
                    put(m, from.ncci);
                    put(m, from.window);
                    break;
                case CapiController::Out::FREE_NCCI:
                    m.push_back(RECEIVE_FREE_NCCI);
                    put(m, from.application);
                    put(m, from.ncci);
                    break;
            }
            answer(m);
        }
    }
};

isdn_b1_t *
isdn_b1_open(const isdn_account_t *account)
{
    SipLine::Account own;

    own.server   = account->server ? account->server : "";
    own.user     = account->user ? account->user : "";
    own.password = account->password ? account->password : "";
    own.port     = account->port;
    own.alaw     = account->alaw != 0;
    own.name     = "AVM B1";
    return new isdn_b1_t(own);
}

void
isdn_b1_close(isdn_b1_t *b1)
{
    delete b1;
}

uint8_t
isdn_b1_read(isdn_b1_t *b1, uint8_t reg)
{
    switch (reg) {
        case READ: {
            if (b1->out.empty())
                return 0;
            const Bytes  &m     = b1->out.front();
            const uint8_t value = m[b1->at++];
            if (b1->at == m.size()) {
                b1->out.pop_front();
                b1->at   = 0;
                b1->edge = true;
            }
            return value;
        }
        case INSTAT:
            if ((b1->state == isdn_b1_t::LOADING) && (b1->last == SEND_POLL) && (++b1->reads == WAITING)) {
                b1->state = isdn_b1_t::RUNNING;
                b1->answer({ RECEIVE_POLL });
            }
            b1->poll();
            return uint8_t((b1->enabled ? 2 : 0) | (b1->out.empty() ? 0 : 1));
        case OUTSTAT:
            return b1->outstat | (b1->held ? 0 : 1);
        default: /* with the class and the revision, which a B1 before version 3 has not */
            return 0;
    }
}

void
isdn_b1_write(isdn_b1_t *b1, uint8_t reg, uint8_t val)
{
    static const uint8_t irqs[16] = { 0, 0, 4, 12, 9, 10, 6, 15, 0, 0, 5, 0, 3, 11, 7, 0 };

    switch (reg) {
        case WRITE:
            if (b1->held)
                break;
            b1->last  = val;
            b1->reads = 0;
            if (b1->state == isdn_b1_t::LOADING)
                break;
            b1->in.push_back(val);
            if (b1->state == isdn_b1_t::BOOT)
                b1->boot();
            else
                b1->command();
            break;
        case INSTAT:
            if (b1->state == isdn_b1_t::LOADING)
                b1->state = isdn_b1_t::RUNNING;
            if ((val & 2) && !b1->enabled)
                b1->edge = true;
            b1->enabled = val & 2;
            break;
        case OUTSTAT:
            b1->outstat = val & 2;
            break;
        case RESET:
            b1->held = val & 1;
            if (b1->held)
                b1->reset();
            else
                b1->irq = irqs[val >> 4];
            break;
        default:
            break;
    }
}

int
isdn_b1_irq(isdn_b1_t *b1, int *edge)
{
    b1->poll();
    *edge    = b1->edge;
    b1->edge = false;
    return (b1->enabled && !b1->out.empty()) ? b1->irq : 0;
}
