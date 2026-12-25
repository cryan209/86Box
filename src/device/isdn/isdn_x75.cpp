/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          The single link procedure of X.75 (ISO 7776, a balanced LAPB).
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#include <algorithm>
#include <utility>

#include "isdn_x75.hpp"

namespace {

/* Tables 7 and 8; the first bit sent is the lowest. */
enum : uint8_t {
    RR = 0x01, RNR = 0x05, REJ = 0x09, INFORMATION = 0x00,
    SABM = 0x2f, SABME = 0x6f, DISC = 0x43, UA = 0x63, DM = 0x0f, FRMR = 0x87,
    PF = 0x10
};

/* Of FRMR's last octet (Table 12). */
enum : uint8_t { W = 0x01, X = 0x02, Y = 0x04, Z = 0x08 };

} // namespace

void
X75::start(const Setup &setup)
{
    with  = setup;
    state = DOWN;
    urgent.clear();
    events.clear();
    queue.clear();
    due   = 0;
    arm   = false;
    tries = 0;
    clear();
}

void
X75::clear()
{
    vs = va = vr = far = 0;
    used = deaf = polling = poll = busy = dropped = gap = final = answer = again = false;
}

X75::Event
X75::event()
{
    if (events.empty())
        return NONE;
    const Event first = events.front();
    events.pop_front();
    return first;
}

void
X75::unnumbered(uint8_t address, uint8_t control)
{
    urgent.push_back({ address, control });
}

/* One that T1 repeats: SABM, SABME or DISC. */
void
X75::command(uint8_t control)
{
    unnumbered(with.remote, uint8_t(control | PF));
    arm = true;
}

void
X75::connect()
{
    if (state != DOWN)
        return;
    state = SETTING;
    tries = 1;
    command(with.extended ? SABME : SABM);
}

void
X75::release()
{
    if ((state == DOWN) || (state == RELEASING))
        return;
    urgent.clear();
    queue.clear();
    clear();
    state = RELEASING;
    tries = 1;
    command(DISC);
}

/* 2.4.8.2. */
void
X75::reset()
{
    if ((state != UP) && (state != REJECTING))
        return;
    state = RESETTING;
    tries = 1;
    due   = 0;
    command(with.extended ? SABME : SABM);
}

void
X75::fall(Event why)
{
    state = DOWN;
    due   = 0;
    arm   = false;
    queue.clear();
    clear();
    events.push_back(why);
}

void
X75::begin(Event why)
{
    state = UP;
    due   = 0;
    arm   = false;
    tries = 0;
    clear();
    if (why != NONE)
        events.push_back(why);
}

/* Whether the far end had what it has not acknowledged cannot be known after a
   reset. It is not sent again, as it could be there twice. */
void
X75::lose()
{
    if (!far)
        return;
    queue.erase(queue.begin(), queue.begin() + long(far));
    if (sent)
        sent(far);
}

void
X75::ready()
{
    if (!busy)
        return;
    busy   = false;
    answer = true;
    again  = std::exchange(dropped, false);
    gap    = again;
}

/* 2.4.8.3. It ends with the far end's reset, or after N2 with one from here. */
void
X75::reject(const Bytes &frame, bool response, bool poll, uint8_t why)
{
    refusal = { with.local, uint8_t(FRMR | ((poll && !response) ? PF : 0)), frame[1] };
    if (with.extended) {
        refusal.push_back(((frame[1] & 3) == 3) || (frame.size() < 3) ? uint8_t(0) : frame[2]);
        refusal.push_back(uint8_t(vs << 1));
        refusal.push_back(uint8_t((vr << 1) | (response ? 1 : 0)));
    } else
        refusal.push_back(uint8_t((vs << 1) | (response ? 0x10 : 0) | (vr << 5)));
    refusal.push_back(why);
    state = REJECTING;
    tries = 1;
    urgent.push_back(refusal);
    arm = true;
}

/* 2.4.5.5. False if that was never sent. */
bool
X75::acknowledge(unsigned nr)
{
    const unsigned count = less(nr, va);

    if (count > far)
        return false;
    if (!count)
        return true;
    /* V(S) may have gone back to before what is now known to be there. */
    if (less(vs, va) < count)
        vs = nr;
    va = nr;
    far -= count;
    queue.erase(queue.begin(), queue.begin() + long(count));
    tries = 0;
    if (!polling) {
        due = 0;
        arm = far > 0;
    }
    if (sent)
        sent(count);
    return true;
}

void
X75::receive(const Bytes &frame, int64_t now)
{
    if ((frame.size() < 2) || ((frame[0] != with.local) && (frame[0] != with.remote)))
        return;

    const uint8_t address  = frame[0];
    const uint8_t control  = frame[1];
    bool          response = address == with.remote;

    if ((control & 3) == 3) {
        const uint8_t kind = control & uint8_t(~PF);
        const uint8_t pf   = control & PF;
        const bool    set  = kind == (with.extended ? SABME : SABM);

        if ((frame.size() > 2) && (kind != FRMR)) {
            if (state == UP)
                reject(frame, response, pf, W | X);
            return;
        }
        switch (kind) {
            case SABM:
            case SABME:
                if (!set) { /* the other modulus */
                    unnumbered(address, uint8_t(DM | pf));
                    if ((state == UP) || (state == RESETTING) || (state == REJECTING))
                        fall(FAILED);
                    break;
                }
                switch (state) {
                    case DOWN:
                        if (!accepts)
                            break; /* it will ask again */
                        if (with.adapt && response)
                            std::swap(with.local, with.remote);
                        unnumbered(address, uint8_t(UA | pf));
                        begin(INDICATED);
                        break;
                    case UP:
                    case REJECTING:
                        unnumbered(address, uint8_t(UA | pf));
                        if (used) {
                            lose();
                            begin(RESET);
                        } else /* it did not see the UA */
                            begin(NONE);
                        break;
                    case SETTING:
                    case RESETTING: /* 2.4.4.5.1 */
                        unnumbered(address, uint8_t(UA | pf));
                        break;
                    case RELEASING: /* 2.4.4.5.2 */
                        unnumbered(address, uint8_t(DM | pf));
                        fall(RELEASED);
                        break;
                }
                break;
            case DISC:
                if (state == DOWN)
                    unnumbered(address, uint8_t(DM | pf));
                else if (state == SETTING) {
                    unnumbered(address, uint8_t(DM | pf));
                    fall(FAILED);
                } else {
                    unnumbered(address, uint8_t(UA | pf));
                    fall(RELEASED);
                }
                break;
            case UA:
                if (state == SETTING)
                    begin(CONNECTED);
                else if (state == RESETTING) {
                    lose();
                    begin(RESET);
                } else if (state == RELEASING)
                    fall(RELEASED);
                /* Else a second answer to a SABM sent twice. X.75 would reset the link for it. */
                break;
            case DM:
                if (state == RELEASING)
                    fall(RELEASED);
                else if (state == SETTING) {
                    if (pf) /* else it asks for a SABM, and that is on its way */
                        fall(FAILED);
                } else if (state != DOWN)
                    fall(FAILED);
                break;
            case FRMR:
                if ((state == UP) || (state == REJECTING))
                    reset();
                break;
            default:
                if (state == UP)
                    reject(frame, response, pf, W);
                else if ((state == DOWN) && !response && pf)
                    unnumbered(address, DM | PF);
                break;
        }
        return;
    }

    if (with.extended && (frame.size() < 3))
        return;
    const size_t   header      = with.extended ? 3 : 2;
    const bool     information = !(control & 1);
    const bool     pf          = with.extended ? (frame[2] & 1) : (control & PF);
    const unsigned nr          = with.extended ? (frame[2] >> 1) : (control >> 5);

    if (state == DOWN) {
        if (!response && pf)
            unnumbered(address, DM | PF);
        return;
    }
    if (state == REJECTING) {
        if (!response && pf)
            urgent.push_back(refusal);
        return;
    }
    if (state != UP)
        return;
    used = true;

    if (information) {
        const unsigned ns = with.extended ? (control >> 1) : ((control >> 1) & 7);

        if (response) {
            reject(frame, response, pf, W);
            return;
        }
        if (frame.size() - header > with.longest) {
            reject(frame, response, pf, Y);
            return;
        }
        if (!acknowledge(nr)) {
            reject(frame, response, pf, Z);
            return;
        }
        if (pf)
            final = true;
        answer = true;
        if (busy)
            dropped = true;
        else if (ns != vr) { /* 2.4.5.4, once for each gap (2.3.5.2.1) */
            if (!gap)
                again = gap = true;
        } else if (deliver && deliver(Bytes(frame.begin() + long(header), frame.end()))) {
            vr  = (vr + 1) & (modulus() - 1);
            gap = again = false;
        } else
            busy = dropped = true;
        return;
    }

    const uint8_t kind = with.extended ? control : uint8_t(control & 0x0f);
    if ((kind != RR) && (kind != RNR) && (kind != REJ)) {
        reject(frame, response, pf, W);
        return;
    }
    if (frame.size() > header) {
        reject(frame, response, pf, W | X);
        return;
    }
    if (!acknowledge(nr)) {
        reject(frame, response, pf, Z);
        return;
    }
    if (!response && pf)
        final = answer = true;
    deaf = kind == RNR;
    if (response && pf && polling) { /* 2.4.5.9 */
        polling = poll = false;
        tries          = 0;
        vs             = va;
        due            = 0;
        arm            = false;
    } else if ((kind == REJ) && !polling) {
        vs  = va;
        due = 0;
        arm = false;
    }
    /* Only an answer can tell that it is no longer busy, if its word of that is lost. */
    if (deaf && !due && !polling)
        due = now + T1;
    else if (!deaf && !far && !polling)
        due = 0;
}

void
X75::timeout()
{
    due = 0;
    switch (state) {
        case SETTING:
            if (tries++ >= N2)
                fall(FAILED);
            else
                command(with.extended ? SABME : SABM);
            break;
        case RESETTING:
            if (tries++ >= N2)
                fall(FAILED);
            else
                command(with.extended ? SABME : SABM);
            break;
        case RELEASING:
            if (tries++ >= 3) /* nobody waits for the rest */
                fall(RELEASED);
            else
                command(DISC);
            break;
        case REJECTING:
            if (tries++ >= N2)
                reset();
            else {
                urgent.push_back(refusal);
                arm = true;
            }
            break;
        case UP:
            if (tries++ >= N2)
                reset();
            else
                polling = poll = true;
            break;
        default:
            break;
    }
}

X75::Bytes
X75::numbered(uint8_t address, unsigned control, unsigned ns, bool pf)
{
    if (with.extended)
        return { address, uint8_t(control | (ns << 1)), uint8_t((vr << 1) | (pf ? 1 : 0)) };
    return { address, uint8_t(control | (ns << 1) | (pf ? PF : 0) | (vr << 5)) };
}

bool
X75::next(Bytes &frame, int64_t now)
{
    if (due && (now >= due))
        timeout();

    /* 64 kbit/s, and at worst one bit stuffed in five. */
    const auto time = [&] { due = now + T1 + int64_t(frame.size() + 4) * 8 * 6 / 5 / 64; };

    if (!urgent.empty()) {
        frame = std::move(urgent.front());
        urgent.pop_front();
        if (arm && urgent.empty() && (state != UP)) {
            arm = false;
            time();
        }
        return true;
    }
    if (state != UP)
        return false;

    const uint8_t status = busy ? RNR : again ? REJ : RR;
    if (final || (answer && (busy || again))) {
        frame = numbered(with.local, status, 0, final);
        final = answer = again = false;
        return true;
    }
    if (poll) {
        frame  = numbered(with.remote, busy ? RNR : RR, 0, true);
        poll   = false;
        answer = false;
        time();
        return true;
    }
    const unsigned index = less(vs, va);
    if (!deaf && !polling && (index < std::min(with.window, modulus() - 1)) && (index < queue.size())) {
        frame = numbered(with.remote, INFORMATION, vs, false);
        frame.insert(frame.end(), queue[index].begin(), queue[index].end());
        vs     = (vs + 1) & (modulus() - 1);
        far    = std::max(far, index + 1);
        answer = false;
        if (!due || arm) {
            arm = false;
            time();
        }
        return true;
    }
    if (arm) { /* there are more to be acknowledged, and nothing to be sent */
        arm = false;
        due = now + T1;
    }
    if (answer) {
        answer = false;
        frame  = numbered(with.local, status, 0, false);
        return true;
    }
    return false;
}
