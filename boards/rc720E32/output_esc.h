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
#include <cstdint>
#include <type_traits>
#include <utility>

#include "output.h"
#include "output_dispatch.h"

template<typename Devs>
struct EscOutputs {
    using devs = Devs;
    using debug = devs::debug;
    using storage = devs::storage;
    using esc1_pwm = devs::esc1_pwm;
    using esc2_pwm = devs::esc2_pwm;
    using esc32_1 = devs::esc32_1;
    using esc32_2 = devs::esc32_2;
    using esc32ascii_1 = devs::esc32ascii_1;
    using esc32ascii_2 = devs::esc32ascii_2;
    using vesc_1 = devs::vesc_1;
    using vesc_2 = devs::vesc_2;

    using esc1_sbus = devs::esc1_sbus;
    using esc2_sbus = devs::esc2_sbus;

    using bt2 = devs::bt2;

    template<uint8_t N>
    static inline void esc(const uint8_t e) {
        IO::outl<debug>("# esc", N, ": ", e);
        static_assert(N <= 1);
        if (e > 6) {
            return;
        }
        Output::dispatch<EscTypes<N>>(active[N], []<typename E> { E::reset(); });
        active[N] = none;
        Output::dispatch<EscTypes<N>>(e, []<typename E> { E::init(); });
        active[N] = e;
    }
    static inline std::pair<uint8_t, uint8_t> fwVersion(const uint8_t n) {
        return visit<std::pair<uint8_t, uint8_t>>(n, []<typename E> {
            if constexpr(requires { E::fwVersion(); }) {
                return E::fwVersion();
            }
            else {
                return std::pair<uint8_t, uint8_t>{};
            }
        });
    }
    static inline std::pair<uint8_t, uint8_t> hwVersion(const uint8_t n) {
        return visit<std::pair<uint8_t, uint8_t>>(n, []<typename E> {
            if constexpr(requires { E::hwVersion(); }) {
                return E::hwVersion();
            }
            else {
                return std::pair<uint8_t, uint8_t>{};
            }
        });
    }
    static inline uint16_t current(const uint8_t n) {
        return visit<uint16_t>(n, []<typename E> {
            if constexpr(requires { E::current(); }) {
                return E::current();
            }
            else {
                return uint16_t{0};
            }
        });
    }
    static inline uint16_t rpm(const uint8_t n) {
        return visit<uint16_t>(n, []<typename E> {
            if constexpr(requires { E::rpm(); }) {
                return E::rpm();
            }
            else {
                return uint16_t{0};
            }
        });
    }
    static inline uint16_t voltage(const uint8_t n) {
        return visit<uint16_t>(n, []<typename E> {
            if constexpr(requires { E::voltage(); }) {
                return E::voltage();
            }
            else {
                return uint16_t{0};
            }
        });
    }
    static inline uint16_t temp(const uint8_t n) {
        return visit<uint16_t>(n, []<typename E> {
            if constexpr(requires { E::temp(); }) {
                return E::temp();
            }
            else {
                return uint16_t{0};
            }
        });
    }
    static inline void set(const uint8_t n, const uint16_t v) {
        visit(n, [v]<typename E> {
            if constexpr(requires { E::set(v); }) {
                E::set(v);
            }
        });
    }
    static inline void setChannel(const uint8_t n, const uint8_t ch, const uint16_t v) {
        visit(n, [ch, v]<typename E> {
            if constexpr(requires { E::set(ch, v); }) {
                E::set(ch, v);
            }
        });
    }
    static inline void stop() {
        for(uint8_t n = 0; n < escCount; ++n) {
            // ESCape32 uses the computed SBUS midpoint (991); PWM and VESC use 992.
            const uint16_t neutral = (storage::eeprom.out_mode_esc[n] == 1) ? RC::Protokoll::SBus::V2::mid : 992;
            set(n, neutral);
            for(uint8_t ch = 0; ch < 16; ++ch) {
                setChannel(n, ch, 992);
            }
        }
    }
    static inline void periodic() {
        for(uint8_t n = 0; n < escCount; ++n) {
            visit(n, []<typename E> { E::periodic(); });
        }
    }
    static inline void ratePeriodic() {
        for(uint8_t n = 0; n < escCount; ++n) {
            visit(n, []<typename E> { E::ratePeriodic(); });
        }
    }
    private:
    template<uint8_t N>
    using EscTypes = std::conditional_t<N == 0,
        Meta::List<esc1_pwm, esc32_1, esc32ascii_1, vesc_1, esc1_sbus, void, void>,
        Meta::List<esc2_pwm, esc32_2, esc32ascii_2, vesc_2, esc2_sbus, void, bt2>>;

    using PortTypes = Meta::List<EscTypes<0>, EscTypes<1>>;

    template<typename R = void>
    static inline R visit(const uint8_t n, const auto& f) {
        return Output::visit<PortTypes, R>(n, active, f);
    }

    static constexpr uint8_t escCount = 2;
    static constexpr uint8_t none = 5;
    static inline std::array<uint8_t, escCount> active{none, none};
};
