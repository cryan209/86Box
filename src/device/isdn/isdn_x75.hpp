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
 *          Clauses are those of ITU-T X.75 (10/96). Frames are without
 *          their flags and check. Time is in ms, from any start.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#ifndef ISDN_X75_HPP
#define ISDN_X75_HPP

#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

class X75 {
public:
    using Bytes = std::vector<uint8_t>;

    struct Setup {
        uint8_t  remote   = 0x01; /* address of commands from here (2.4.2) */
        uint8_t  local    = 0x03;
        bool     extended = false; /* modulo 128 */
        unsigned window   = 7;
        size_t   longest  = 2048;
        bool     adapt    = false; /* take the addresses as the far end's SABM has them */
    };
    enum Event {
        NONE,
        INDICATED, /* set up by the far end */
        CONNECTED, /* set up from here */
        RESET,     /* what was sent and not acknowledged may be lost */
        RELEASED,
        FAILED
    };

    static constexpr int64_t T1 = 1500; /* after the end of the frame; the answer waits for one of 2048 octets */
    static constexpr int     N2 = 10;

    /* True if it was taken. If not, ready() is to be called when one can be. */
    std::function<bool(const Bytes &)> deliver;
    /* The oldest n of send()'s are done with. */
    std::function<void(size_t)> sent;

    void start(const Setup &setup);
    void willing(bool yes) { accepts = yes; } /* to be set up by the far end */
    void connect();
    void release();
    void reset();
    void ready();
    void send(const Bytes &data) { queue.push_back(data); }

    void  receive(const Bytes &frame, int64_t now);
    bool  next(Bytes &frame, int64_t now); /* to be asked when the last one has gone */
    Event event();

    bool up() const { return state == UP; }

private:
    enum State { DOWN, SETTING, UP, RESETTING, REJECTING, RELEASING };

    unsigned modulus() const { return with.extended ? 128 : 8; }
    unsigned less(unsigned a, unsigned b) const { return (a - b) & (modulus() - 1); }
    void     clear();
    void     unnumbered(uint8_t address, uint8_t control);
    void     command(uint8_t control);
    void     fall(Event why);
    void     begin(Event why);
    void     lose();
    void     reject(const Bytes &frame, bool response, bool poll, uint8_t why);
    bool     acknowledge(unsigned nr);
    Bytes    numbered(uint8_t address, unsigned control, unsigned ns, bool poll);
    void     timeout();

    Setup             with;
    State             state   = DOWN;
    bool              accepts = false;
    std::deque<Bytes> queue;     /* from V(A), the oldest without an acknowledgement */
    std::deque<Bytes> urgent;    /* unnumbered frames to be sent */
    std::deque<Event> events;
    Bytes             refusal;   /* the FRMR */
    unsigned          vs = 0, va = 0, vr = 0;
    unsigned          far     = 0;     /* frames sent from V(A) on, V(S) may be back among them */
    int               tries   = 0;
    int64_t           due     = 0;     /* T1's end, 0 if it does not run */
    bool              arm     = false; /* T1 is to start with the next frame */
    bool              used    = false; /* the far end is known to be up */
    bool              deaf    = false; /* the far end is busy */
    bool              polling = false; /* timer recovery (2.4.5.9) */
    bool              poll    = false; /* a poll is to be sent */
    bool              busy    = false; /* here */
    bool              dropped = false; /* and it has cost a frame */
    bool              gap     = false; /* REJ sent and not yet satisfied */
    bool              final   = false; /* an answer to a poll is to be sent */
    bool              answer  = false; /* V(R) or the state is to be told */
    bool              again   = false; /* with REJ */
};

#endif
