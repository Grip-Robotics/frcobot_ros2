#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include "libfairino/include/robot_types.h"

namespace fairino_hardware {

inline bool valid_state_snapshot(const ROBOT_STATE_PKG & state)
{
    if (state.frame_head != 0x5a5a || state.data_len + 7 != sizeof(state)) {
        return false;
    }
    const auto * bytes = reinterpret_cast<const uint8_t *>(&state);
    uint16_t checksum = 0;
    for (size_t i = 0; i < sizeof(state) - sizeof(state.check_sum); ++i) {
        checksum = static_cast<uint16_t>(checksum + bytes[i]);
    }
    return checksum == state.check_sum;
}

// SDK 2.3.4 StartJOG uses a local XMLRPC client; StopMotion uses the separate
// immediate-command channel. Serialize the stop flag with late acknowledgement.
class InterruptibleJogRpc {
public:
    template<typename Start, typename Stop>
    int run(Start start, Stop stop)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            active_ = true;
            stopped_ = false;
        }
        int result;
        try {
            result = start();
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            stop();
            active_ = false;
            throw;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        // A stop can precede the controller accepting the delayed jog.
        if (stopped_) {stop(); result = -1;}
        active_ = false;
        return result;
    }

    template<typename Stop>
    std::optional<int> stop_if_active(Stop stop)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!active_) {return std::nullopt;}
        stopped_ = true;
        return stop();
    }

private:
    std::mutex mutex_;
    bool active_ = false;
    bool stopped_ = false;
};

}  // namespace fairino_hardware
