/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          An ISDN terminal adapter: AT commands on one side, a B channel
 *          on the other, which a SIP call carries as RFC 4040 has it.
 *
 *          There is no modulation: a call is up as soon as it is answered.
 *          Both ends must use the same protocol on the B channel, which is
 *          AT$IBP=HDLCP, V120, V120A, V110 or RAW, or AT+MS=, with CLEAR
 *          for the first of these.
 *
 *          The far end's octets are used when they come, and its clock is not
 *          this machine's, so the two directions do not wait for each other.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cstring>

#include <86box/isdn.h>

#include "char_isdn_ta.hpp"

namespace {

using Ms = std::chrono::milliseconds;

constexpr size_t UP_HIGH   = 6144; /* CTS goes off */
constexpr size_t UP_LOW    = 2048;
constexpr size_t UP_MOST   = 16384;
constexpr int    DOWN_SIZE = 8192; /* what a protocol with flow control may fill */
constexpr size_t DOWN_MOST = 65536;

const struct {
    const char *name;
    const char *ms;
    int         mode;
} protocols[] = {
    { "HDLCP", "CLEAR", V90M_CLEAR_PPP      },
    { "V120",  "V120",  V90M_CLEAR_V120     },
    { "V120A", "V120A", V90M_CLEAR_V120_ACK },
    { "V110",  "V110",  V90M_CLEAR_V110     },
    { "RAW",   "RAW",   V90M_CLEAR_RAW      }
};

const char *
protocol_name(int mode)
{
    for (const auto &p : protocols)
        if (p.mode == mode)
            return p.name;
    return "";
}

} // namespace

IsdnTa::IsdnTa(const Settings &settings)
    : settings(settings), sip(settings.account, bell)
{
    profile();
    thread = std::thread([this] { run(); });
}

IsdnTa::~IsdnTa()
{
    stop = true;
    thread.join();
    release();
}

void
IsdnTa::profile()
{
    echo = verbose = flow = true;
    quiet                 = false;
    dtr                   = 2;
    dcd                   = 1;
    protocol              = settings.protocol;
    rate                  = settings.rate;
    std::fill(std::begin(s), std::end(s), 0);
    s[2]  = '+';
    s[3]  = '\r';
    s[4]  = '\n';
    s[5]  = '\b';
    s[7]  = 60;
    s[12] = 50;
}

/* The guest's side. */

size_t
IsdnTa::read(uint8_t *to, size_t len)
{
    std::lock_guard<std::mutex> lock(mutex);

    if (flow && (phase == ONLINE) && !escaped && !(lines & RTS))
        return 0;
    len = std::min(len, down.size());
    std::copy_n(down.begin(), len, to);
    down.erase(down.begin(), down.begin() + len);
    return len;
}

size_t
IsdnTa::write(const uint8_t *from, size_t len)
{
    std::lock_guard<std::mutex> lock(mutex);

    for (size_t i = 0; i < len; i++) {
        const uint8_t byte = from[i];

        if ((phase != ONLINE) || escaped) {
            command(byte);
            continue;
        }
        const auto now   = Clock::now();
        const bool guard = now - sent >= Ms(20 * s[12]);
        if ((byte == s[2]) && (s[2] < 128) && ((pluses > 0) ? !guard && (pluses < 3) : guard))
            pluses++;
        else
            pluses = 0;
        sent = now;
        if (up.size() < UP_MOST)
            up.push_back(byte);
    }
    if (up.size() > UP_HIGH)
        stopped = true;
    return len;
}

uint8_t
IsdnTa::status()
{
    std::lock_guard<std::mutex> lock(mutex);

    return DSR | ((stopped && flow) ? 0 : CTS) | (((phase == ONLINE) || !dcd) ? DCD : 0) |
        ((ringing && bell) ? RI : 0);
}

void
IsdnTa::control(uint8_t now)
{
    std::lock_guard<std::mutex> lock(mutex);
    const bool                  dropped = (lines & DTR) && !(now & DTR);

    lines = now;
    if (!dropped || !dtr)
        return;
    if (dtr == 1) {
        if ((phase == ONLINE) && !escaped) {
            escaped = true;
            result(OK);
        }
        return;
    }
    if (phase != IDLE)
        lost(NO_CARRIER);
    typed.clear();
    if (dtr == 3)
        profile();
}

/* Commands. */

void
IsdnTa::say(const std::string &text)
{
    down.insert(down.end(), text.begin(), text.end());
}

void
IsdnTa::line(const std::string &text)
{
    const std::string end { char(s[3]), char(s[4]) };
    say(end + text + end);
}

void
IsdnTa::result(Result code)
{
    static const char *const words[] = { "OK", "CONNECT", "RING", "NO CARRIER", "ERROR", "", "", "BUSY", "NO ANSWER" };

    if (quiet)
        return;
    if (!verbose)
        say(std::to_string(int(code)) + char(s[3]));
    else if (code == CONNECT)
        line("CONNECT " + std::to_string(v90m_clear_rate(channel)));
    else
        line(words[code]);
}

void
IsdnTa::command(uint8_t byte)
{
    byte &= 0x7f;
    if ((phase != IDLE) && !escaped) { /* a key ends the attempt */
        if ((byte != s[4]) && (byte != s[3]) && (Clock::now() - began > Ms(250)))
            lost(NO_CARRIER);
        return;
    }
    if (echo)
        down.push_back(byte);
    if (byte == s[5]) {
        if (!typed.empty())
            typed.pop_back();
        return;
    }
    if (byte == s[3]) {
        const std::string now = typed;
        typed.clear();
        if ((now.size() >= 2) && (toupper(now[0]) == 'A') && (toupper(now[1]) == 'T')) {
            last = now.substr(2);
            execute(last);
        }
        return;
    }
    if (byte < ' ')
        return;
    if (typed.size() < 255)
        typed += char(byte);
    /* What came before is noise, as from a mouse driver looking for a mouse. */
    if ((typed.size() > 1) && (toupper(typed[0]) != 'A'))
        typed.erase(0, 1);
    if ((typed.size() == 2) && (toupper(typed[0]) == 'A')) {
        if (typed[1] == '/') {
            typed.clear();
            execute(last);
        } else if (toupper(typed[1]) != 'T')
            typed.erase(0, (toupper(typed[1]) == 'A') ? 1 : 2);
    }
}

std::string
IsdnTa::report() const
{
    return std::string("Protocol ") + protocol_name(protocol) +
        ((protocol == V90M_CLEAR_V110) ? " " + std::to_string(rate) : "") +
        ", receive errors " + std::to_string(errors);
}

/* AT$IBP=name, AT+MS=name[,automode[,rate]] and their queries. */
bool
IsdnTa::setting(const std::string &text, size_t &at, bool &ok)
{
    const bool   ibp  = !text.compare(at, 4, "$IBP");
    const bool   ms   = !text.compare(at, 3, "+MS");
    const size_t end  = std::min(text.find(';', at), text.size());

    if (!ibp && !ms)
        return false;
    const std::string rest = text.substr(at + (ibp ? 4 : 3), end - at - (ibp ? 4 : 3));
    at                     = std::min(end + 1, text.size());
    if (rest == "?") {
        for (const auto &p : protocols)
            if (p.mode == protocol)
                line(ibp ? std::string(p.name) : std::string("+MS: ") + p.ms + ",0," + std::to_string((p.mode == V90M_CLEAR_V110) ? rate : 64000));
        return true;
    }
    if (rest == "=?") {
        std::string all;
        for (const auto &p : protocols)
            all += (all.empty() ? "" : ",") + std::string(ibp ? p.name : p.ms);
        line(ibp ? all : "+MS: (" + all + ")");
        return true;
    }
    ok = false;
    if (rest.empty() || (rest[0] != '='))
        return true;
    const size_t      comma = rest.find(',');
    const std::string name  = rest.substr(1, (comma == std::string::npos) ? comma : comma - 1);
    int               speed = 0;
    if (const size_t second = (comma == std::string::npos) ? comma : rest.find(',', comma + 1); second != std::string::npos)
        speed = atoi(rest.c_str() + second + 1);
    for (const auto &p : protocols) {
        if (name != (ibp ? p.name : p.ms))
            continue;
        if ((p.mode == V90M_CLEAR_V110) && speed) {
            /* Has v90modem this rate? */
            const v90m_clear_dte_t none { pull, push, room, this };
            v90m_clear_t          *test = v90m_clear_open(p.mode, speed, true, &none);
            if (!test)
                return true;
            v90m_clear_close(test);
            rate = speed;
        }
        protocol = p.mode;
        ok       = true;
    }
    return true;
}

void
IsdnTa::execute(const std::string &raw)
{
    std::string text;
    size_t      at = 0;
    bool        ok = true;

    for (const char c : raw)
        if (c != ' ')
            text += char(toupper(c));

    const auto number = [&](int none) {
        if ((at >= text.size()) || !isdigit(uint8_t(text[at])))
            return none;
        int value = 0;
        while ((at < text.size()) && isdigit(uint8_t(text[at])))
            value = std::min(value * 10 + (text[at++] - '0'), 99999);
        return value;
    };
    const auto choice = [&](int most) {
        const int value = number(0);
        ok              = ok && (value <= most);
        return value;
    };

    while (ok && (at < text.size())) {
        if (setting(text, at, ok))
            continue;
        const char c = text[at++];
        switch (c) {
            case 'D':
                dial(text.substr(at));
                return;
            case 'A':
                answer();
                return;
            case 'H':
                choice(1);
                if (phase != IDLE)
                    release();
                break;
            case 'O':
                choice(3);
                if ((phase != ONLINE) || !escaped) {
                    result(NO_CARRIER);
                    return;
                }
                escaped = false;
                result(CONNECT);
                return;
            case 'E':
                if (const int v = choice(1); ok)
                    echo = v;
                break;
            case 'Q':
                if (const int v = choice(1); ok)
                    quiet = v;
                break;
            case 'V':
                if (const int v = choice(1); ok)
                    verbose = v;
                break;
            case 'Z':
                number(0);
                if (phase != IDLE)
                    release();
                profile();
                break;
            case 'I':
                if (const int v = number(0); v == 6)
                    line(report());
                else
                    line((v == 0) ? "64000" : "86Box ISDN Terminal Adapter");
                break;
            /* Of modems, and harmless here. */
            case 'B': case 'L': case 'M': case 'N': case 'W': case 'X': case 'Y':
                number(0);
                break;
            case '&':
            case '\\':
            case '%':
                if (at >= text.size()) {
                    ok = false;
                    break;
                }
                switch ((c == '&') ? text[at++] : (at++, ' ')) {
                    case 'F':
                        number(0);
                        profile();
                        break;
                    case 'C':
                        if (const int v = choice(1); ok)
                            dcd = v;
                        break;
                    case 'D':
                        if (const int v = choice(3); ok)
                            dtr = v;
                        break;
                    case 'K':
                        flow = number(3) != 0;
                        break;
                    case 'V':
                        number(0);
                        line(report());
                        break;
                    default:
                        number(0);
                        break;
                }
                break;
            case 'S': {
                const int reg = number(0);
                if ((reg >= int(std::size(s))) || (at >= text.size()))
                    ok = false;
                else if (text[at] == '?') {
                    char value[8];
                    at++;
                    snprintf(value, sizeof(value), "%03d", s[reg]);
                    line(value);
                } else if (text[at] == '=') {
                    at++;
                    const int value = number(0);
                    ok              = value <= 255;
                    if (ok)
                        s[reg] = value;
                } else
                    ok = false;
                break;
            }
            default:
                ok = false;
                break;
        }
    }
    result(ok ? OK : ERROR);
}

/* Calls. */

void
IsdnTa::dial(const std::string &text)
{
    std::string number;

    for (const char c : text)
        if (isdigit(uint8_t(c)) || strchr("*#+", c))
            number += c;
    if (number.empty() || (phase != IDLE)) {
        result(ERROR);
        return;
    }
    if (ringing) { /* it would be refused for the new one */
        result(BUSY);
        return;
    }
    phase = DIALING;
    began = Clock::now();
    sip.call(number, !settings.g711);
}

void
IsdnTa::answer()
{
    if (!ringing || (phase != IDLE)) {
        result(NO_CARRIER);
        return;
    }
    ringing = false;
    phase   = ANSWERING;
    began   = Clock::now();
    sip.answer();
}

/* The B channel is through. */
void
IsdnTa::connected()
{
    const v90m_clear_dte_t dte { pull, push, room, this };

    channel = v90m_clear_open(protocol, rate, phase == DIALING, &dte);
    if (!channel) {
        lost(NO_CARRIER);
        return;
    }
    up.clear();
    errors  = 0;
    stopped = false;
    escaped = false;
    pluses  = 0;
    phase   = SETTLING;
}

void
IsdnTa::release()
{
    sip.hang_up();
    v90m_clear_close(channel);
    channel = nullptr;
    phase   = IDLE;
    escaped = stopped = false;
    pluses            = 0;
    up.clear();
}

void
IsdnTa::lost(Result code)
{
    release();
    result(code);
}

int
IsdnTa::pull(void *priv)
{
    IsdnTa *ta = static_cast<IsdnTa *>(priv);

    if (ta->up.empty() || (ta->phase != ONLINE))
        return -1;
    const int byte = ta->up.front();
    ta->up.pop_front();
    if (ta->stopped && (ta->up.size() < UP_LOW))
        ta->stopped = false;
    return byte;
}

void
IsdnTa::push(void *priv, uint8_t byte)
{
    IsdnTa *ta = static_cast<IsdnTa *>(priv);

    if ((ta->phase == ONLINE) && !ta->escaped && (ta->down.size() < DOWN_MOST))
        ta->down.push_back(byte);
}

void
IsdnTa::room(void *priv, int *free_bytes, int *size)
{
    const IsdnTa *ta = static_cast<const IsdnTa *>(priv);

    *size       = DOWN_SIZE;
    *free_bytes = std::max(0, DOWN_SIZE - int(ta->down.size()));
}

void
IsdnTa::bearer()
{
    uint8_t octets[640];

    /* Before what comes in is used: a CONNECT is ahead of the data. */
    if ((phase == SETTLING) && v90m_clear_ready(channel)) {
        phase = ONLINE;
        sent  = Clock::now();
        result(CONNECT);
    }
    while (const size_t len = sip.take(octets, sizeof(octets)))
        v90m_clear_rx(channel, octets, int(len));
    if (const size_t len = std::min(sip.wanted(), sizeof(octets))) {
        v90m_clear_tx(channel, octets, int(len));
        sip.give(octets, len);
    }
    errors = v90m_clear_errors(channel);
    if (v90m_clear_down(channel))
        lost(NO_CARRIER);
}

void
IsdnTa::step()
{
    const auto           now   = Clock::now();
    const SipLine::State state = sip.state();

    if (phase == IDLE) {
        const bool rises = bell && !was_bell;
        was_bell         = bell;
        if (rises && (sip.clear() == !settings.g711)) {
            if (!ringing)
                rings = 0;
            ringing = true;
            result(RING);
            if (s[0] && (++rings >= s[0]))
                answer();
        } else if (rises)
            sip.hang_up(); /* not for a terminal adapter */
        else if (ringing && !sip.offered())
            ringing = false;
        return;
    }
    if ((state == SipLine::FAILED) || (state == SipLine::ENDED)) {
        const int why = sip.refusal();
        lost(((why == 486) || (why == 600)) ? BUSY : NO_CARRIER);
        return;
    }
    if (((phase == DIALING) || (phase == ANSWERING)) && (state == SipLine::TALKING))
        connected();
    else if ((phase == DIALING) && s[7] && (now - began > std::chrono::seconds(s[7]))) {
        lost(NO_ANSWER);
        return;
    }
    if (channel)
        bearer();
    if ((phase == ONLINE) && !escaped && (pluses == 3) && (now - sent >= Ms(20 * s[12]))) {
        pluses  = 0;
        escaped = true;
        result(OK);
    }
}

void
IsdnTa::run()
{
    while (!stop) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            step();
        }
        std::this_thread::sleep_for(Ms(5));
    }
}

/* For the device. */

struct isdn_ta_t {
    IsdnTa ta;
};

isdn_ta_t *
isdn_ta_open(const isdn_account_t *account, int protocol, int rate, int g711)
{
    IsdnTa::Settings settings;

    settings.account.server   = account->server ? account->server : "";
    settings.account.user     = account->user ? account->user : "";
    settings.account.password = account->password ? account->password : "";
    settings.account.port     = account->port;
    settings.account.alaw     = account->alaw != 0;
    settings.account.octets   = true;
    settings.account.name     = "ISDN TA";
    settings.protocol         = protocol;
    settings.rate             = rate;
    settings.g711             = g711 != 0;
    return new isdn_ta_t { IsdnTa(settings) };
}

void
isdn_ta_close(isdn_ta_t *ta)
{
    delete ta;
}

size_t
isdn_ta_read(isdn_ta_t *ta, uint8_t *buf, size_t len)
{
    return ta->ta.read(buf, len);
}

size_t
isdn_ta_write(isdn_ta_t *ta, const uint8_t *buf, size_t len)
{
    return ta->ta.write(buf, len);
}

uint8_t
isdn_ta_status(isdn_ta_t *ta)
{
    return ta->ta.status();
}

void
isdn_ta_control(isdn_ta_t *ta, uint8_t lines)
{
    ta->ta.control(lines);
}
