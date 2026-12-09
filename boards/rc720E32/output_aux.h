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
struct Auxes {
    using devs = Devs;
    using debug = devs::debug;
    using relay = devs::relay_aux;
    using sport = devs::sport_aux;
    using sbus_in = devs::sbus_aux;
    using gps = devs::gps_aux;
    using bt = devs::bt;

    static inline void set(const uint8_t r) {
        IO::outl<debug>("# aux ", r);
        if (r > none) {
            return;
        }
        visit([]<typename R> { R::reset(); });
        if (active == 2) {
            sport::reset();
        }
        active = none;
        Output::dispatch<AuxTypes>(r, []<typename R> { R::init(); });
        if (r == 2) {
            sport::init();
        }
        active = r;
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
        if (active == 2) {
            sport::periodic();
        }
    }
    static inline void ratePeriodic() {
        visit([]<typename R> { R::ratePeriodic(); });
        if (active == 2) {
            sport::ratePeriodic();
        }
    }
    private:
    using AuxTypes = Meta::List<relay, gps, sbus_in, bt>;

    static inline void visit(const auto& f) {
        Output::dispatch<AuxTypes>(active, f);
    }

    static constexpr uint8_t none = 4;
    static inline uint8_t active = none;
};
