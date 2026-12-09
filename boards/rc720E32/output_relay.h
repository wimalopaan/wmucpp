/*
 * WMuCpp - Bare Metal C++
 * Copyright (C) 2019 - 2026 Wilhelm Meier <wilhelm.wm.meier@googlemail.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.

 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "output.h"
#include "output_dispatch.h"

template<typename Devs>
struct Relays {
    using devs = Devs;
    using debug = devs::debug;
    using relay = devs::relay1;
    using sbus = devs::sbus1;

    using pulse_in = devs::pulse_in;
    using ibus_in = devs::ibus_in;
    using sbus_in = devs::sbus_in;
    using sumdv3_in = devs::sumdv3_in;
    using sumdv3_out = devs::sumdv3_out;

    static inline void set(const uint8_t r) {
        IO::outl<debug>("# relay ", r);
        visit([]<typename R> { R::reset(); });
        active = none;
        Output::dispatch<RelayTypes>(r, [r]<typename R> {
            R::init();
            if constexpr(requires { R::activateSBus2(true); }) {
                if ((r == 0) || (r == 2)) {
                    R::activateSBus2(r == 2);
                }
            }
            if constexpr(requires { R::positive(true, true); }) {
                if ((r >= 3) && (r <= 5)) {
                    R::positive(r != 3, r != 5);
                }
            }
        });
        active = r < none ? r : none;
    }
    static inline void setChannel(const uint8_t ch, const uint16_t v) {
        visit([ch, v]<typename R> {
            if constexpr(requires { R::set(ch, v); }) {
                R::set(ch, v);
            }
        });
    }
    static inline uint16_t value(const uint8_t ch) {
        uint16_t result = 992;
        visit([&]<typename R> {
            if constexpr(requires { R::value(ch); }) {
                result = R::value(ch);
            }
        });
        return result;
    }
#ifdef USE_EXTRA_FORWARDS
    static inline constexpr void forwardPacket(const std::byte type, const std::array<uint8_t, 64>& data, const uint16_t length) {
        visit([&]<typename R> {
            if constexpr(requires { R::ping(); }) {
                R::forwardPacket(type, data, length);
            }
        });
    }
    static inline void command(const std::array<uint8_t, 64>& data, const uint16_t length){
        visit([&]<typename R> {
            if constexpr(requires { R::ping(); }) {
                R::command(data, length);
            }
        });
    }
    static inline void ping() {
        visit([]<typename R> {
            if constexpr(requires { R::ping(); }) {
                R::ping();
            }
        });
    }
#else
    static inline constexpr void forwardPacket(const auto data, const uint16_t length) {
        visit([data, length]<typename R> {
            if constexpr(requires { R::forwardPacket(nullptr, 0); }) {
                R::forwardPacket(data, length);
            }
        });
    }
#endif
    static inline void update() {
        visit([]<typename R> { R::update(); });
    }
    static inline void periodic() {
        visit([]<typename R> { R::periodic(); });
    }
    static inline void ratePeriodic() {
        visit([]<typename R> { R::ratePeriodic(); });
    }
    private:
    using RelayTypes = Meta::List<sbus, relay, sbus, pulse_in, pulse_in, pulse_in,
                                  ibus_in, sbus_in, sumdv3_in, sumdv3_out>;

    static inline void visit(const auto& f) {
        Output::dispatch<RelayTypes>(active, f);
    }

    static constexpr uint8_t none = 10;
    static inline uint8_t active = none;
};
