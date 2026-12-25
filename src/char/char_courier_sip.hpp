/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          A telephone line from a SIP server, for the built-in Courier.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#ifndef CHAR_COURIER_SIP_HPP
#define CHAR_COURIER_SIP_HPP

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

class SipLine {
public:
    struct Account {
        std::string server; /* host or host:port, also of a telephone without a server */
        std::string user;   /* none: it does not register */
        std::string password;
        int         port = 0; /* its own, 0 for any */
        bool        alaw = false; /* the law it asks for first */
        /* An ISDN terminal's: octets as they are on the B channel, through take() and
           give() and not exchange(). Its calls may be CLEARMODE (RFC 4040). */
        bool        octets = false;
        const char *name   = "Courier"; /* in the log */
    };
    enum State {
        IDLE,
        CALLING, /* silence, or what the far end sends */
        RINGING, /* it rings there, and sends no sound for that */
        TALKING,
        FAILED,
        ENDED /* by the far end */
    };

    /* bell is set while the line rings. A second line of the same account is behind
       the first, which must outlive it: they have one port and one registration, and
       it gets the calls that come while the first one is busy. */
    SipLine(const Account &account, std::atomic<bool> &bell, SipLine *first = nullptr);
    ~SipLine();

    /* clear is for a call with octets that are not speech. */
    void call(const std::string &number, bool clear = false);
    /* Takes the call that rings. If it is gone the state is ENDED. */
    void  answer();
    void  hang_up();
    State state();
    /* As many samples each way, with G.711's full scale. Waits for the far end's,
       which keeps to its own clock, but not long if there are none. */
    void exchange(const int16_t *from, int16_t *to, size_t len);
    /* Octets from the far end, all that are there in order, and never waits. */
    size_t take(uint8_t *to, size_t most);
    /* How many it needs now to keep sending in time, and these. */
    size_t wanted();
    void   give(const uint8_t *from, size_t len);
    /* Whether a call waits to be answered. */
    bool offered();
    /* About the call that rings or is up. */
    bool        clear();
    bool        alaw();
    std::string caller();
    std::string called();
    /* The SIP status that refused the last call, 0 if it had no answer. */
    int refusal();
    /* No more of that. */
    void quit();

private:
    struct Work;
    std::unique_ptr<Work> work;
};

#endif
