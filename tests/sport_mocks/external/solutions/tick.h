#pragma once

#include <chrono>
#include <cstdint>
#include <limits>

namespace std::literals {
    namespace chrono = ::std::chrono;
}

namespace External {
    namespace Units::literals {
        constexpr auto operator""_ms(unsigned long long value) {
            return std::chrono::milliseconds{value};
        }
    }

    template<typename Timer>
    struct Tick {
        constexpr Tick() = default;
        constexpr explicit Tick(std::chrono::milliseconds value)
            : ticks(value / Timer::intervall) {}

        void operator++() {
            if (ticks < std::numeric_limits<uint16_t>::max()) ++ticks;
        }
        void reset() { ticks = 0; }
        template<typename F>
        void on(const Tick& target, F f) {
            if (ticks >= target.ticks) {
                f();
                reset();
            }
        }
        uint16_t ticks = 0;
    };
}
