// Courier DCD reporting at the boundary between firmware and the local peer.
#pragma once

namespace courier_board {

class CarrierDetect {
    bool armed = false;
    bool dropped = false;

public:
    bool report(bool dcd, bool off_hook, bool dtr, bool peer_down)
    {
        // With &C0, DCD is high even while idle. Only shorten carrier loss
        // if the firmware actually waited for carrier during this call.
        if (!off_hook)
            armed = false;
        if (!dcd) {
            armed = off_hook;
            dropped = false;
        } else if (armed && peer_down && !dtr) {
            // Windows may raise DTR again before the DSP detects silence.
            dropped = true;
        }
        return dcd && !dropped;
    }
};

} // namespace courier_board
