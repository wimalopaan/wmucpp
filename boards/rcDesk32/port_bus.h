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

#include <cstdint>

#include "output.h"
#include "output_dispatch.h"

template<typename Devs>
struct Busses {
    using debug = Devs::debug;
    using relay_bus = Devs::relay_bus;

    static inline void set(const uint8_t a) {
        IO::outl<debug>("# Bus ", a);
        visit([]<typename B> { B::reset(); });
        active = none;
        Output::dispatch<BusTypes>(a, [a]<typename B> {
            B::init();
            relay_bus::baud(400'000);
            if (a == 1) {
                relay_bus::setHalfDuplex(true);
            }
        });
        active = a < none ? a : none;
    }
    static inline void periodic() {
        visit([]<typename B> {
            if constexpr(requires { B::periodic(); }) {
                B::periodic();
            }
        });
    }
    static inline void ratePeriodic() {
        visit([]<typename B> {
            if constexpr(requires { B::ratePeriodic(); }) {
                B::ratePeriodic();
            }
        });
    }
    static inline constexpr void forwardPacket(volatile uint8_t* const data, const uint16_t length) {
        visit([data, length]<typename B> {
            if constexpr(requires { B::forwardPacket(data, length); }) {
                B::forwardPacket(data, length);
            }
        });
    }
    private:
    using BusTypes = Meta::List<relay_bus, relay_bus>;

    static inline void visit(const auto& f) {
        Output::dispatch<BusTypes>(active, f);
    }

    static constexpr uint8_t none = 2;
    static inline uint8_t active = none;
};
