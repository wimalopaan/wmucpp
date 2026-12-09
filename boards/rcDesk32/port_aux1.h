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
struct Auxes1 {
    using debug = Devs::debug;

#ifndef USE_SWD
    using hwext1 = Devs::hwext1;
    using pulse_in = Devs::pulse_in;
    using sbus1 = Devs::sbus1;
#endif

    static inline void set(const uint8_t a) {
        IO::outl<debug>("# Auxes1 ", a);
        visit([]<typename A> { A::reset(); });
        active = none;
        Output::dispatch<AuxTypes>(a, []<typename A> { A::init(); });
#ifndef USE_SWD
        if (a == 1) {
            sbus1::invert(false);
        }
#endif
        active = a < none ? a : none;
    }
    static inline void periodic() {
        visit([]<typename A> {
            if constexpr(requires { A::periodic(); }) {
                A::periodic();
            }
        });
    }
    static inline void ratePeriodic() {
        visit([]<typename A> {
            if constexpr(requires { A::ratePeriodic(); }) {
                A::ratePeriodic();
            }
        });
    }
    private:
#ifndef USE_SWD
    using AuxTypes = Meta::List<sbus1, sbus1, hwext1, pulse_in>;
#else
    using AuxTypes = Meta::List<>;
#endif

    static inline void visit(const auto& f) {
        Output::dispatch<AuxTypes>(active, f);
    }

    static constexpr uint8_t none = 4;
    static inline uint8_t active = none;
};
