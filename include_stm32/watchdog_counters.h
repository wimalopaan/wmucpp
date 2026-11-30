#pragma once

#include <cstdint>
#include <limits>

namespace WatchdogCounters {
    struct Counts {
        uint8_t pin;
        uint8_t watchdog;
    };

    constexpr uint8_t increment(const uint8_t value) {
        return value == std::numeric_limits<uint8_t>::max() ? value : value + 1;
    }

    constexpr Counts update(const Counts counts, const bool powerReset,
                            const bool pinReset, const bool watchdogReset) {
        if (powerReset) {
            return {0, 0};
        }
        return {pinReset ? increment(counts.pin) : counts.pin,
                watchdogReset ? increment(counts.watchdog) : counts.watchdog};
    }
}
