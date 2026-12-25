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
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#ifndef ISDN_CAPI_HPP
#define ISDN_CAPI_HPP

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../../char/char_courier_sip.hpp"
#include "isdn_x75.hpp"

using Bytes = std::vector<uint8_t>;

/* Frames in a bit stream whose first bit is an octet's most significant. */
class Hdlc {
public:
    void send(const Bytes &frame);
    /* Octets of the B channel, with flags where there is no frame. */
    uint8_t next();
    bool    empty() const { return bits.empty(); }
    /* True if that ended a good frame, which is then in frame. */
    bool  bit(bool one, size_t most);
    Bytes frame;

private:
    std::deque<bool> bits;
    Bytes            in;
    unsigned         flags = 0; /* bits of the idle flag already sent */
    unsigned         ones  = 0;
    unsigned         have  = 0;
    uint8_t          byte  = 0;
    bool             open  = false;
};

class CapiController {
public:
    using Clock = std::chrono::steady_clock;

    struct Out {
        enum Kind { MESSAGE, DATA, NEW_NCCI, FREE_NCCI } kind;
        uint16_t application;
        Bytes    message;
        Bytes    data;
        uint32_t ncci;
        uint32_t window;
    };

    explicit CapiController(const SipLine::Account &account);
    ~CapiController();

    void setup(int number); /* the controller's, from 1 */
    void add(uint16_t application, uint32_t blocks, uint32_t size);
    void remove(uint16_t application);
    void message(const Bytes &message, const Bytes &data);
    bool take(Out &out);
    void clear();

private:
    struct Application {
        uint32_t blocks;
        uint32_t size;
        uint32_t listening = 0;
    };
    struct Block {
        Bytes    data;
        uint16_t number;
        uint16_t handle;
    };
    enum Phase { IDLE, CALLING, OFFERED, ANSWERING, ACTIVE, CLEARED };
    enum Link { DOWN, SETTING, INDICATED, UP, RELEASING, ENDING };
    struct Channel {
        std::atomic<bool>        bell { false };
        std::unique_ptr<SipLine> sip;
        Phase                    phase       = IDLE;
        Link                     link        = DOWN;
        uint16_t                 application = 0;
        std::vector<uint16_t>    asked;    /* that have the call's CONNECT_IND */
        std::vector<uint16_t>    parting;  /* with a DISCONNECT_IND to respond to */
        bool                     incoming = false;
        bool                     hdlc     = true;
        bool                     balanced = false; /* X.75 */
        X75::Setup               setup;
        X75                      x75;
        uint16_t                 why      = 0; /* for DISCONNECT_IND */
        bool                     leaving  = false; /* it follows DISCONNECT_B3_RESP */
        Hdlc                     coder;
        std::deque<Block>        blocks;
        size_t                   at = 0;
        Bytes                    in;
        uint32_t                 taken = 0; /* the application's buffers, a bit each */
    };

    void     run();
    void     step(int index);
    void     bearer(int index);
    void     handle(const Bytes &m, const Bytes &data);
    void     reply(const Bytes &m, uint32_t id, uint16_t info, const Bytes &more = {});
    void     indicate(uint16_t application, uint8_t command, uint32_t id, const Bytes &body = {});
    void     connect(const Bytes &m);
    void     respond(int index, const Bytes &m);
    void     link_up(int index);
    void     link_down(int index, uint16_t reason);
    void     hang_up(int index, uint16_t reason);
    void     part(int index, uint16_t application, uint16_t reason);
    void     settle(int index);
    bool     received(int index, const Bytes &data);
    void     confirm(int index);
    void     link(int index);
    void     start(int index);
    uint16_t protocol(Channel &c, const Bytes &b);
    uint32_t plci(int index) const { return uint32_t((index + 1) << 8) | uint32_t(number); }
    uint32_t ncci(int index) const { return plci(index) | 0x10000; }

    const bool                      direct; /* the far end is a telephone, not a server */
    std::mutex                      mutex;
    int                             number = 1;
    uint16_t                        serial = 0; /* of messages from here */
    std::map<uint16_t, Application> applications;
    std::array<Channel, 2>          channels;
    std::deque<Out>                 out;
    const Clock::time_point         began = Clock::now();
    std::atomic<bool>               stop { false };
    std::thread                     thread;
};

#endif
