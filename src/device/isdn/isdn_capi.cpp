/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          A CAPI 2.0 controller with the two B channels of a basic rate
 *          interface, on SIP.
 *
 *          What it does is COMMON-ISDN-API 2.0, part I, with HDLC or
 *          bit-transparent for B1, X.75 or transparent for B2 and transparent
 *          for B3. A call of an unrestricted service
 *          is CLEARMODE (RFC 4040) in SIP, one of speech is G.711. CAPI has
 *          the first bit of a B channel octet in a byte's lowest, so
 *          transparent data is turned around.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#include <algorithm>
#include <utility>

#include "isdn_capi.hpp"

namespace {

using Ms = std::chrono::milliseconds;

enum : uint8_t {
    ALERT = 0x01, CONNECT = 0x02, CONNECT_ACTIVE = 0x03, DISCONNECT = 0x04, LISTEN = 0x05, INFO = 0x08,
    SELECT_B = 0x41, FACILITY = 0x80, CONNECT_B3 = 0x82, CONNECT_B3_ACTIVE = 0x83, DISCONNECT_B3 = 0x84,
    DATA_B3 = 0x86, RESET_B3 = 0x87,
    REQ = 0x80, CONF = 0x81, IND = 0x82, RESP = 0x83
};

enum : uint16_t {
    WRONG_STATE = 0x2001, WRONG_ID = 0x2002, NO_PLCI = 0x2003, BAD_CODING = 0x2007,
    NO_B1 = 0x3001, NO_B2 = 0x3002, NO_B3 = 0x3003, NO_B2_PARAMETER = 0x3005, NO_COMBINATION = 0x3007,
    NO_FACILITY = 0x300b, NO_RESET = 0x300d, LINE_LOST = 0x3301, LINK_LOST = 0x3302, TAKEN = 0x3304, CAUSE = 0x3480
};

constexpr size_t   HEADER = 12; /* with the controller, PLCI or NCCI */
constexpr uint32_t WINDOW = 8;  /* DATA_B3_REQs not confirmed */

uint32_t
get(const Bytes &m, size_t at, int size)
{
    uint32_t value = 0;

    for (int i = 0; i < size; i++)
        if (at + size_t(i) < m.size())
            value |= uint32_t(m[at + size_t(i)]) << (8 * i);
    return value;
}

void
put(Bytes &m, uint32_t value, int size)
{
    for (int i = 0; i < size; i++)
        m.push_back(uint8_t(value >> (8 * i)));
}

Bytes
word(uint16_t value)
{
    return { uint8_t(value), uint8_t(value >> 8) };
}

/* A CAPI struct, whose length comes first. */
Bytes
structure(const Bytes &m, size_t &at)
{
    size_t len = get(m, at, 1);

    at++;
    if (len == 255) {
        len = get(m, at, 2);
        at += 2;
    }
    const size_t from = std::min(at, m.size());
    const size_t to   = std::min(at + len, m.size());
    at                = to;
    return Bytes(m.begin() + long(from), m.begin() + long(to));
}

void
put(Bytes &m, const Bytes &structure)
{
    m.push_back(uint8_t(structure.size()));
    m.insert(m.end(), structure.begin(), structure.end());
}

uint8_t
turned(uint8_t v)
{
    v = uint8_t((v >> 4) | (v << 4));
    v = uint8_t(((v & 0xcc) >> 2) | ((v & 0x33) << 2));
    return uint8_t(((v & 0xaa) >> 1) | ((v & 0x55) << 1));
}

uint16_t
fcs(const Bytes &data)
{
    uint16_t value = 0xffff;

    for (const uint8_t byte : data) {
        value ^= byte;
        for (int i = 0; i < 8; i++)
            value = uint16_t((value & 1) ? (value >> 1) ^ 0x8408 : value >> 1);
    }
    return value;
}

bool
is_speech(uint16_t cip)
{
    return (cip == 1) || (cip == 4) || (cip == 5) || (cip == 16) || (cip == 17) || (cip == 26);
}

/* Q.850's for a refusal in SIP (RFC 3398, 7.2.4.1). */
uint16_t
cause(int status)
{
    switch (status) {
        case 0: case 408: case 480: return CAUSE | 18;
        case 401: case 402: case 403: case 407: case 603: return CAUSE | 21;
        case 404: case 604: return CAUSE | 1;
        case 415: case 488: case 606: return CAUSE | 65;
        case 484: return CAUSE | 28;
        case 486: case 600: return CAUSE | 17;
        default: return CAUSE | ((status >= 500) ? 41 : 31);
    }
}

} // namespace

/* HDLC. */

void
Hdlc::send(const Bytes &data)
{
    const uint16_t check = uint16_t(~fcs(data));
    unsigned       run   = 0;
    const auto     octet = [&](uint8_t value) {
        for (int i = 0; i < 8; i++) {
            const bool one = (value >> i) & 1;
            bits.push_back(one);
            run = one ? run + 1 : 0;
            if (run == 5) {
                bits.push_back(false);
                run = 0;
            }
        }
    };

    if (bits.empty()) { /* else the last frame's flag is this one's too */
        for (; flags; flags = (flags + 1) & 7) /* the idle one, to its end */
            bits.push_back((0x7e >> flags) & 1);
        for (int i = 0; i < 8; i++)
            bits.push_back((0x7e >> i) & 1);
    }
    for (const uint8_t value : data)
        octet(value);
    octet(uint8_t(check));
    octet(uint8_t(check >> 8));
    for (int i = 0; i < 8; i++)
        bits.push_back((0x7e >> i) & 1);
}

uint8_t
Hdlc::next()
{
    uint8_t value = 0;

    for (int i = 0; i < 8; i++) {
        bool one;
        if (!bits.empty()) {
            one = bits.front();
            bits.pop_front();
        } else {
            one   = (0x7e >> flags) & 1;
            flags = (flags + 1) & 7;
        }
        value = uint8_t((value << 1) | one);
    }
    return value;
}

bool
Hdlc::bit(bool one, size_t most)
{
    if (one) {
        if (++ones > 6)
            open = false; /* an abort, or idle */
        byte = uint8_t((byte >> 1) | 0x80);
        have++;
    } else {
        const unsigned run = ones;
        ones               = 0;
        if (run == 6) { /* a flag, of which 7 bits are in byte */
            const bool good = open && (have == 7) && (in.size() >= 3) && (fcs(in) == 0xf0b8);
            if (good)
                frame.assign(in.begin(), in.end() - 2);
            in.clear();
            have = 0;
            open = true;
            return good;
        }
        if (run == 5)
            return false;
        byte >>= 1;
        have++;
    }
    /* Seven bits may be the flag's, so only the eighth makes an octet. */
    if (have == 8) {
        have = 0;
        if (open) {
            in.push_back(byte);
            if (in.size() > most + 2)
                open = false;
        }
    }
    return false;
}

/* The controller. */

CapiController::CapiController(const SipLine::Account &account)
    : direct(account.user.empty())
{
    for (size_t i = 0; i < channels.size(); i++) {
        SipLine::Account own = account;
        own.octets           = true;
        /* A second registration would replace the first one with many servers. The
           other channel is for calls from here. */
        if (i > 0) {
            own.registers = false;
            own.port      = 0;
        }
        channels[i].sip         = std::make_unique<SipLine>(own, channels[i].bell);
        channels[i].x75.deliver = [this, i](const Bytes &data) { return data.empty() || received(int(i), data); };
        channels[i].x75.sent    = [this, i](size_t count) {
            while (count-- && !channels[i].blocks.empty())
                confirm(int(i));
        };
    }
    thread = std::thread([this] { run(); });
}

CapiController::~CapiController()
{
    stop = true;
    thread.join();
}

void
CapiController::setup(int which)
{
    std::lock_guard<std::mutex> lock(mutex);
    number = which;
}

void
CapiController::add(uint16_t application, uint32_t blocks, uint32_t size)
{
    std::lock_guard<std::mutex> lock(mutex);
    applications[application] = { std::clamp(blocks, 1u, 32u), std::clamp(size, 128u, 2048u) };
}

void
CapiController::remove(uint16_t application)
{
    std::lock_guard<std::mutex> lock(mutex);

    applications.erase(application);
    for (Channel &c : channels) {
        c.asked.erase(std::remove(c.asked.begin(), c.asked.end(), application), c.asked.end());
        c.parting.erase(std::remove(c.parting.begin(), c.parting.end(), application), c.parting.end());
        const int index = int(&c - channels.data());
        if ((c.phase != IDLE) && (c.phase != OFFERED) && (c.application == application)) {
            c.sip->hang_up();
            c.phase = CLEARED;
            c.link  = DOWN;
        } else if ((c.phase == OFFERED) && c.asked.empty()) {
            c.sip->hang_up();
            c.phase = CLEARED;
        }
        settle(index);
    }
}

/* As after the card's reset. */
void
CapiController::clear()
{
    std::lock_guard<std::mutex> lock(mutex);

    applications.clear();
    out.clear();
    for (Channel &c : channels) {
        if (c.phase != IDLE)
            c.sip->hang_up();
        c.phase = CLEARED;
        c.link  = DOWN;
        c.asked.clear();
        c.parting.clear();
        settle(int(&c - channels.data()));
    }
}

bool
CapiController::take(Out &to)
{
    std::lock_guard<std::mutex> lock(mutex);

    if (out.empty())
        return false;
    to = std::move(out.front());
    out.pop_front();
    return true;
}

void
CapiController::message(const Bytes &m, const Bytes &data)
{
    std::lock_guard<std::mutex> lock(mutex);

    if ((m.size() >= HEADER) && applications.count(uint16_t(get(m, 2, 2))))
        handle(m, data);
}

/* Messages from here. */

static Bytes
compose(uint16_t application, uint8_t command, uint8_t sub, uint16_t number, uint32_t id, const Bytes &body)
{
    Bytes m;

    put(m, uint32_t(HEADER + body.size()), 2);
    put(m, application, 2);
    m.push_back(command);
    m.push_back(sub);
    put(m, number, 2);
    put(m, id, 4);
    m.insert(m.end(), body.begin(), body.end());
    return m;
}

void
CapiController::reply(const Bytes &m, uint32_t id, uint16_t info, const Bytes &more)
{
    const uint16_t application = uint16_t(get(m, 2, 2));
    Bytes          body        = word(info);

    body.insert(body.end(), more.begin(), more.end());
    out.push_back({ Out::MESSAGE, application, compose(application, m[4], CONF, uint16_t(get(m, 6, 2)), id, body), {}, 0, 0 });
}

void
CapiController::indicate(uint16_t application, uint8_t command, uint32_t id, const Bytes &body)
{
    out.push_back({ Out::MESSAGE, application, compose(application, command, IND, serial++, id, body), {}, 0, 0 });
}

/* Messages from an application. */

uint16_t
CapiController::protocol(Channel &c, const Bytes &b)
{
    /* No choice is one too: HDLC, X.75 and transparent. */
    const uint32_t b1 = get(b, 0, 2);
    const uint32_t b2 = get(b, 2, 2);
    size_t         at = 6;

    if (b1 > 1)
        return NO_B1;
    if (b2 > 1)
        return NO_B2;
    if (get(b, 4, 2) != 0)
        return NO_B3;
    if (b1 && !b2)
        return NO_COMBINATION;
    if (!b2) {
        structure(b, at);
        const Bytes with = structure(b, at);
        X75::Setup  setup;
        uint8_t     a = 0x03;
        uint8_t     z = 0x01;
        if (with.size() >= 2) {
            a = with[0];
            z = with[1];
        }
        if (with.size() >= 3)
            setup.extended = with[2] == 128;
        if (with.size() >= 4)
            setup.window = with[3];
        if ((a == z) || ((with.size() >= 3) && (with[2] != 8) && (with[2] != 128)) || !setup.window || (setup.window > (setup.extended ? 127u : 7u)))
            return NO_B2_PARAMETER;
        /* CAPI does not say who has which. In Linux (HiSax) commands of the caller go to B. */
        setup.remote = c.incoming ? a : z;
        setup.local  = c.incoming ? z : a;
        setup.adapt  = c.incoming;
        c.setup      = setup;
    }
    c.hdlc     = !b1;
    c.balanced = !b2;
    return 0;
}

void
CapiController::connect(const Bytes &m)
{
    const auto     usable  = [](const Channel &c) { return (c.phase == IDLE) && !c.sip->offered(); };
    Channel       *idle    = nullptr;
    const uint32_t control = get(m, 8, 4);
    size_t         at      = HEADER + 2;
    const Bytes    called  = structure(m, at);
    std::string    digits;

    for (int i = 0; i < 3; i++) /* calling number, both subaddresses */
        structure(m, at);
    const Bytes b = structure(m, at);
    for (size_t i = 1; i < called.size(); i++)
        digits += char(called[i] & 0x7f);
    /* The channel that can be called is the last to be used. But without a server the
       far end knows only that one's port. */
    for (Channel &c : channels)
        if (usable(c) && (!idle || !direct))
            idle = &c;
    if (!idle) {
        reply(m, control, NO_PLCI);
        return;
    }
    Channel &c = *idle;
    c.incoming = false;
    if (const uint16_t error = digits.empty() ? uint16_t(BAD_CODING) : protocol(c, b)) {
        reply(m, control, error);
        return;
    }
    const int index = int(&c - channels.data());
    c.application   = uint16_t(get(m, 2, 2));
    c.phase         = CALLING;
    c.sip->call(digits, !is_speech(uint16_t(get(m, HEADER, 2))));
    reply(m, plci(index), 0);
}

void
CapiController::respond(int index, const Bytes &m)
{
    Channel       &c           = channels[size_t(index)];
    const uint16_t application = uint16_t(get(m, 2, 2));
    const uint16_t reject      = uint16_t(get(m, HEADER, 2));
    const auto     mine        = std::find(c.asked.begin(), c.asked.end(), application);
    size_t         at          = HEADER + 2;

    if ((c.phase != OFFERED) || (mine == c.asked.end()))
        return;
    c.asked.erase(mine);
    const uint16_t error = reject ? 0 : protocol(c, structure(m, at));
    if (reject || error) {
        part(index, application, error);
        if (reject > 1) /* for the others too */
            for (const uint16_t other : std::exchange(c.asked, {}))
                part(index, other, CAUSE | 16);
        if (c.asked.empty()) {
            c.sip->hang_up();
            c.phase = CLEARED;
        }
        return;
    }
    for (const uint16_t other : std::exchange(c.asked, {}))
        part(index, other, TAKEN);
    c.application = application;
    c.phase       = ANSWERING;
    c.sip->answer();
}

void
CapiController::handle(const Bytes &m, const Bytes &data)
{
    const uint8_t  command     = m[4];
    const uint8_t  sub         = m[5];
    const uint16_t application = uint16_t(get(m, 2, 2));
    const uint32_t id          = get(m, 8, 4);
    const int      index       = int((id >> 8) & 0xff) - 1;

    if ((command == LISTEN) && (sub == REQ)) {
        applications[application].listening = get(m, HEADER + 4, 4);
        reply(m, id, 0);
        return;
    }
    if ((command == CONNECT) && (sub == REQ)) {
        connect(m);
        return;
    }
    if ((command == FACILITY) && (sub == REQ)) {
        Bytes more = word(uint16_t(get(m, HEADER, 2)));
        put(more, Bytes());
        reply(m, id, NO_FACILITY, more);
        return;
    }
    if (((id & 0x7f) != uint32_t(number)) || (index < 0) || (index >= int(channels.size()))) {
        if (sub == REQ) {
            if (command == DATA_B3) {
                Bytes body = word(uint16_t(get(m, 18, 2)));
                put(body, WRONG_ID, 2);
                out.push_back({ Out::MESSAGE, application, compose(application, command, CONF, uint16_t(get(m, 6, 2)), id, body), {}, 0, 0 });
            } else
                reply(m, id, ((command == INFO) && (index < 0)) ? 0 : WRONG_ID);
        }
        return;
    }

    Channel   &c    = channels[size_t(index)];
    const bool mine = (c.application == application) && (c.phase != IDLE) && (c.phase != OFFERED);

    if (sub == RESP) {
        switch (command) {
            case CONNECT:
                respond(index, m);
                break;
            case CONNECT_ACTIVE:
                /* Nobody asks for a transparent B3 from there, so it is offered. */
                if (mine && c.incoming && !c.balanced && (c.phase == ACTIVE) && (c.link == DOWN) && !c.leaving) {
                    out.push_back({ Out::NEW_NCCI, application, {}, {}, ncci(index), WINDOW });
                    c.link = INDICATED;
                    indicate(application, CONNECT_B3, ncci(index), Bytes(1));
                }
                break;
            case CONNECT_B3:
                if (mine && (c.link == INDICATED)) {
                    if (get(m, HEADER, 2)) {
                        if (c.balanced) {
                            c.link = RELEASING;
                            c.x75.release();
                        } else
                            link_down(index, 0);
                    } else
                        link_up(index);
                }
                break;
            case DATA_B3:
                if (mine && (get(m, HEADER, 2) < 32))
                    c.taken &= ~(1u << get(m, HEADER, 2));
                if (mine && c.balanced && (c.link == UP))
                    c.x75.ready();
                break;
            case DISCONNECT_B3:
                if (mine && (c.link == ENDING)) {
                    c.link = DOWN;
                    out.push_back({ Out::FREE_NCCI, application, {}, {}, ncci(index), 0 });
                    if (c.leaving)
                        hang_up(index, c.why);
                }
                break;
            case DISCONNECT: {
                const auto who = std::find(c.parting.begin(), c.parting.end(), application);
                if (who != c.parting.end())
                    c.parting.erase(who);
                settle(index);
                break;
            }
            default:
                break;
        }
        return;
    }
    if (sub != REQ)
        return;

    switch (command) {
        case ALERT: /* SIP has said so */
        case INFO:
            reply(m, id, 0);
            break;
        case SELECT_B: {
            size_t at = HEADER;
            const uint16_t error = (!mine || (c.link != DOWN)) ? uint16_t(WRONG_STATE) : protocol(c, structure(m, at));
            reply(m, id, error);
            if (!error && (c.phase == ACTIVE))
                start(index);
            break;
        }
        case DISCONNECT:
            if (c.phase == OFFERED) {
                Bytes no(HEADER + 2);
                std::copy(m.begin(), m.begin() + HEADER, no.begin());
                no[HEADER] = 2;
                reply(m, id, 0);
                respond(index, no);
            } else if (!mine || (c.phase == CLEARED))
                reply(m, id, WRONG_STATE);
            else {
                reply(m, id, 0);
                hang_up(index, 0);
            }
            break;
        case CONNECT_B3:
            if (!mine || (c.phase != ACTIVE) || (c.link != DOWN)) {
                reply(m, id, WRONG_STATE);
                break;
            }
            out.push_back({ Out::NEW_NCCI, application, {}, {}, ncci(index), WINDOW });
            reply(m, ncci(index), 0);
            if (c.balanced) {
                c.link = SETTING;
                c.x75.connect();
            } else
                link_up(index);
            break;
        case DISCONNECT_B3:
            if (!mine || ((c.link != UP) && (c.link != INDICATED) && (c.link != SETTING))) {
                reply(m, id, WRONG_STATE);
                break;
            }
            reply(m, id, 0);
            if (c.balanced) {
                c.link = RELEASING;
                c.x75.release();
            } else
                link_down(index, 0);
            break;
        case DATA_B3: {
            const uint16_t handle = uint16_t(get(m, 18, 2));
            if (mine && (c.link == UP) && !data.empty()) {
                /* Confirmed when it has been sent. AVM's demo program sends
                   until nothing is outstanding, so any sooner ends its file. */
                c.blocks.push_back({ data, uint16_t(get(m, 6, 2)), handle });
                if (c.balanced)
                    c.x75.send(data);
                break;
            }
            Bytes body = word(handle);
            put(body, WRONG_STATE, 2);
            out.push_back({ Out::MESSAGE, application, compose(application, command, CONF, uint16_t(get(m, 6, 2)), id, body), {}, 0, 0 });
            break;
        }
        case RESET_B3: /* of layer 2, when 3 is transparent */
            if (!mine || (c.link != UP)) {
                reply(m, id, WRONG_STATE);
                break;
            }
            reply(m, id, c.balanced ? 0 : NO_RESET);
            if (c.balanced)
                c.x75.reset();
            break;
        default:
            reply(m, id, WRONG_STATE);
            break;
    }
}

/* Connections. */

void
CapiController::link_up(int index)
{
    Channel &c = channels[size_t(index)];

    c.link  = UP;
    c.at    = 0;
    c.taken = 0;
    c.blocks.clear();
    c.in.clear();
    if (c.balanced)
        c.x75.ready();
    else
        c.coder = Hdlc();
    indicate(c.application, CONNECT_B3_ACTIVE, ncci(index), Bytes(1));
}

void
CapiController::link_down(int index, uint16_t reason)
{
    Channel &c    = channels[size_t(index)];
    Bytes    body = word(reason);

    c.link = ENDING;
    c.blocks.clear();
    put(body, Bytes());
    indicate(c.application, DISCONNECT_B3, ncci(index), body);
}

/* The application must see the end of B3 before that of the call. */
void
CapiController::hang_up(int index, uint16_t reason)
{
    Channel &c = channels[size_t(index)];

    c.sip->hang_up();
    c.leaving = true;
    c.why     = reason;
    if ((c.link != DOWN) && (c.link != ENDING))
        link_down(index, LINE_LOST);
    if (c.link != DOWN)
        return;
    c.phase = CLEARED;
    part(index, c.application, reason);
}

void
CapiController::part(int index, uint16_t application, uint16_t reason)
{
    channels[size_t(index)].parting.push_back(application);
    indicate(application, DISCONNECT, plci(index), word(reason));
}

/* The PLCI is free once everyone knows. */
void
CapiController::settle(int index)
{
    Channel &c = channels[size_t(index)];

    if ((c.phase != CLEARED) || !c.parting.empty())
        return;
    c.phase       = IDLE;
    c.link        = DOWN;
    c.application = 0;
    c.leaving     = false;
    c.taken       = 0;
    c.blocks.clear();
}

bool
CapiController::received(int index, const Bytes &data)
{
    Channel   &c  = channels[size_t(index)];
    const auto to = applications.find(c.application);

    if ((to == applications.end()) || (c.link != UP))
        return false;
    /* The handle is the number of a free one of the application's buffers:
       AVM's drivers put the data at that place in its memory (LLI, 5.10). */
    uint32_t handle = 0;
    while ((handle < to->second.blocks) && ((c.taken >> handle) & 1))
        handle++;
    if (handle == to->second.blocks)
        return false;
    Bytes body;
    put(body, 0, 4); /* where the data is, which the driver fills in */
    put(body, uint32_t(data.size()), 2);
    put(body, handle, 2);
    put(body, 0, 2);
    c.taken |= 1u << handle;
    out.push_back({ Out::DATA, c.application, compose(c.application, DATA_B3, IND, serial++, ncci(index), body), data, 0, 0 });
    return true;
}

void
CapiController::confirm(int index)
{
    Channel     &c    = channels[size_t(index)];
    const Block &b    = c.blocks.front();
    Bytes        body = word(b.handle);

    put(body, 0, 2);
    out.push_back({ Out::MESSAGE, c.application, compose(c.application, DATA_B3, CONF, b.number, ncci(index), body), {}, 0, 0 });
    c.blocks.pop_front();
    c.at = 0;
}

/* Layers 1 and 2 of a call that is through. */
void
CapiController::start(int index)
{
    Channel   &c  = channels[size_t(index)];
    const auto to = applications.find(c.application);

    c.coder = Hdlc();
    if (!c.balanced)
        return;
    if (to != applications.end())
        c.setup.longest = to->second.size;
    c.x75.start(c.setup);
    c.x75.willing(true);
}

/* What has become of X.75's link. */
void
CapiController::link(int index)
{
    Channel &c = channels[size_t(index)];

    for (X75::Event e = c.x75.event(); e != X75::NONE; e = c.x75.event())
        switch (e) {
            case X75::INDICATED:
                out.push_back({ Out::NEW_NCCI, c.application, {}, {}, ncci(index), WINDOW });
                c.link = INDICATED;
                indicate(c.application, CONNECT_B3, ncci(index), Bytes(1));
                break;
            case X75::CONNECTED:
                link_up(index);
                break;
            case X75::RESET:
                if (c.link == UP)
                    indicate(c.application, RESET_B3, ncci(index), Bytes(1));
                break;
            default:
                if ((c.link != DOWN) && (c.link != ENDING))
                    link_down(index, (e == X75::FAILED) ? LINK_LOST : 0);
                break;
        }
    c.x75.willing(c.link == DOWN);
}

void
CapiController::bearer(int index)
{
    Channel     &c    = channels[size_t(index)];
    const auto   to   = applications.find(c.application);
    const size_t most = (to == applications.end()) ? 2048 : to->second.size;
    const auto   now  = std::chrono::duration_cast<Ms>(Clock::now() - began).count();
    uint8_t      octets[640];

    if (c.balanced)
        link(index);
    while (const size_t len = c.sip->take(octets, sizeof(octets)))
        for (size_t i = 0; (i < len) && (c.balanced || (c.link == UP)); i++) {
            if (c.balanced) {
                /* One that is too long gets as far as X.75, to be refused there. */
                for (int b = 7; b >= 0; b--)
                    if (c.coder.bit((octets[i] >> b) & 1, 2048 + 3)) {
                        c.x75.receive(c.coder.frame, now);
                        link(index);
                    }
            } else if (c.hdlc) {
                for (int b = 7; b >= 0; b--)
                    if (c.coder.bit((octets[i] >> b) & 1, most))
                        received(index, c.coder.frame);
            } else {
                c.in.push_back(turned(octets[i]));
                if (c.in.size() >= most) {
                    received(index, c.in);
                    c.in.clear();
                }
            }
        }

    const size_t len = std::min(c.sip->wanted(), sizeof(octets));
    for (size_t i = 0; i < len; i++) {
        if (c.balanced) {
            Bytes frame;
            if (c.coder.empty() && c.x75.next(frame, now))
                c.coder.send(frame);
            octets[i] = c.coder.next();
        } else if (c.link != UP)
            octets[i] = 0xff;
        else if (c.hdlc) {
            if (c.coder.empty() && !c.blocks.empty()) {
                c.coder.send(c.blocks.front().data);
                c.at = 1;
            }
            octets[i] = c.coder.next();
            if (c.at && c.coder.empty())
                confirm(index);
        } else if (c.blocks.empty())
            octets[i] = c.sip->alaw() ? 0xd5 : 0xff;
        else {
            octets[i] = turned(c.blocks.front().data[c.at++]);
            if (c.at == c.blocks.front().data.size())
                confirm(index);
        }
    }
    if (len)
        c.sip->give(octets, len);
}

void
CapiController::step(int index)
{
    Channel             &c     = channels[size_t(index)];
    const SipLine::State state = c.sip->state();

    switch (c.phase) {
        case IDLE: {
            if (!c.sip->offered())
                break;
            const bool     clear = c.sip->clear();
            const uint32_t mask  = clear ? 0x5 : 0x10013; /* any, and unrestricted or speech, audio, telephony */
            Bytes          body  = word(clear ? 2 : 1);
            Bytes          to { 0x80 };
            Bytes          from { 0x00, 0x80 };
            for (const char digit : c.sip->called())
                to.push_back(uint8_t(digit));
            for (const char digit : c.sip->caller())
                from.push_back(uint8_t(digit));
            put(body, to);
            put(body, from);
            put(body, Bytes());
            put(body, Bytes());
            put(body, clear ? Bytes { 0x88, 0x90 } : Bytes { 0x80, 0x90, uint8_t(c.sip->alaw() ? 0xa3 : 0xa2) });
            for (int i = 0; i < 3; i++)
                put(body, Bytes());
            for (const auto &a : applications)
                if (a.second.listening & mask) {
                    c.asked.push_back(a.first);
                    indicate(a.first, CONNECT, plci(index), body);
                }
            /* It may be for someone who starts to listen before the caller is gone. */
            if (!c.asked.empty()) {
                c.phase    = OFFERED;
                c.incoming = true;
            }
            break;
        }
        case OFFERED:
            if (c.sip->offered())
                break;
            for (const uint16_t application : std::exchange(c.asked, {}))
                part(index, application, CAUSE | 16);
            c.phase = CLEARED;
            break;
        case CALLING:
        case ANSWERING:
            if ((state == SipLine::FAILED) || (state == SipLine::ENDED))
                hang_up(index, (c.phase == CALLING) ? cause(c.sip->refusal()) : uint16_t(CAUSE | 16));
            else if (state == SipLine::TALKING) {
                c.phase = ACTIVE;
                start(index);
                indicate(c.application, CONNECT_ACTIVE, plci(index), Bytes(3));
            }
            break;
        case ACTIVE:
            if (c.leaving)
                break;
            if ((state == SipLine::FAILED) || (state == SipLine::ENDED))
                hang_up(index, CAUSE | 16);
            else
                bearer(index);
            break;
        case CLEARED:
            settle(index);
            break;
    }
}

void
CapiController::run()
{
    while (!stop) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            for (int i = 0; i < int(channels.size()); i++)
                step(i);
        }
        std::this_thread::sleep_for(Ms(5));
    }
}
