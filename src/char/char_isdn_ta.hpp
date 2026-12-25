/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          An ISDN terminal adapter: AT commands on one side, a B channel
 *          on the other.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#ifndef CHAR_ISDN_TA_HPP
#define CHAR_ISDN_TA_HPP

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include <v90m_clear.h>

#include "char_courier_sip.hpp"

class IsdnTa {
public:
    struct Settings {
        SipLine::Account account;
        int              protocol = V90M_CLEAR_PPP; /* after a reset, V90M_CLEAR_* */
        int              rate     = 38400;          /* of V.110 */
        /* The line is G.711 that nothing on the way changes, instead of CLEARMODE. */
        bool g711 = false;
    };
    /* The lines, as CHAR_COM_*. */
    enum { DTR = 0x1, RTS = 0x2, CTS = 0x10, DSR = 0x20, RI = 0x40, DCD = 0x80 };

    explicit IsdnTa(const Settings &settings);
    ~IsdnTa();

    size_t  read(uint8_t *to, size_t len);
    size_t  write(const uint8_t *from, size_t len);
    uint8_t status();
    void    control(uint8_t lines);

private:
    using Clock = std::chrono::steady_clock;
    enum Phase { IDLE, DIALING, ANSWERING, SETTLING, ONLINE };
    enum Result { OK = 0, CONNECT = 1, RING = 2, NO_CARRIER = 3, ERROR = 4, BUSY = 7, NO_ANSWER = 8 };

    void run();
    void step();
    void bearer();
    void command(uint8_t byte);
    void execute(const std::string &line);
    bool setting(const std::string &line, size_t &at, bool &ok);
    void profile();
    void dial(const std::string &number);
    void answer();
    void connected();
    void release();
    void lost(Result result);
    void say(const std::string &text);
    void line(const std::string &text);
    void result(Result code);
    std::string report() const;

    static int  pull(void *priv);
    static void push(void *priv, uint8_t byte);
    static void room(void *priv, int *free_bytes, int *size);

    const Settings settings;
    std::mutex     mutex;
    Phase          phase   = IDLE;
    bool           escaped = false; /* commands during a call */
    bool           ringing = false;
    int            rings   = 0;
    v90m_clear_t  *channel = nullptr;

    std::deque<uint8_t> up; /* to the far end */
    std::deque<uint8_t> down;
    bool                stopped = false; /* CTS */
    uint8_t             lines   = 0;

    std::string typed;
    std::string last;
    bool        echo = true, verbose = true, quiet = false, flow = true;
    int         dtr = 2, dcd = 1;
    int         protocol = 0, rate = 0;
    int         s[64] {};
    int         pluses = 0;
    unsigned    errors = 0;
    Clock::time_point sent;    /* the guest's last byte in a call */
    Clock::time_point began;   /* the call */

    std::atomic<bool> bell { false };
    std::atomic<bool> stop { false };
    bool              was_bell = false;
    SipLine           sip;
    std::thread       thread;
};

#endif
