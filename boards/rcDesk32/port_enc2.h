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

template<typename Devs>
struct Enc2s {
    using debug = Devs::debug;
    using enc2 = Devs::enc2;

    static inline void set(const uint8_t a) {
        IO::outl<debug>("# Enc2 ", a);
        if (active) {
            enc2::reset();
        }
        active = false;
        if (a == 0) {
            enc2::init();
            active = true;
        }
    }
    static inline void periodic() {
        if constexpr(requires { enc2::periodic(); }) {
            if (active) {
                enc2::periodic();
            }
        }
    }
    static inline void ratePeriodic() {
        if constexpr(requires { enc2::ratePeriodic(); }) {
            if (active) {
                enc2::ratePeriodic();
            }
        }
    }
    private:
    static inline bool active = false;

};
