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
#include "schottel_mapping.h"

template<typename Devs>
struct ServoOutputs {
    using devs = Devs;
    using debug = devs::debug;
    using servo1_ws = devs::srv1_waveshare;
    using servo2_ws = devs::srv2_waveshare;
    using servo1_ft = devs::srv1_feetech;
    using servo2_ft = devs::srv2_feetech;
    using servo1_sport = devs::srv1_sport;
    using servo2_sport = devs::srv2_sport;
    using srv1_pwm = devs::srv1_pwm;
    using srv2_pwm = devs::srv2_pwm;
    using srv1_para = devs::srv1_parallax;
    using srv2_para = devs::srv2_parallax;
    using servo1_mpx = devs::ppm_mpx1;
    using servo2_mpx = devs::ppm_mpx2;
    using ws2812b_1 = devs::ws2812b_1;
    using ws2812b_2 = devs::ws2812b_2;

    template<uint8_t N>
    static inline void offset(const uint16_t o) {
        static_assert(N <= 1);
        visit(N, [o]<typename S> {
            if constexpr(requires { S::offset(o); }) {
                S::offset(o);
            }
        });
    }
    template<uint8_t N>
    static inline void speed(const uint16_t s) {
        static_assert(N <= 1);
        visit(N, [s]<typename S> {
            if constexpr(requires { S::speed(s); }) {
                S::speed(s);
            }
        });
    }
    template<uint8_t N>
    static inline void torque(const uint16_t t) {
        static_assert(N <= 1);
        visit(N, [t]<typename S> {
            if constexpr(requires { S::torque(t); }) {
                S::torque(t);
            }
        });
    }
    template<uint8_t N>
    static inline void gear(const uint16_t s) {
        static_assert(N <= 1);
        visit(N, [s]<typename S> {
            if constexpr(requires { S::gear(s); }) {
                S::gear(s);
            }
        });
    }
    static inline void update() {
        for(uint8_t n = 0; n < servoCount; ++n) {
            visit(n, []<typename S> {
                if constexpr(requires { S::update(); }) {
                    S::update();
                }
            });
        }
    }
#ifdef WAVESHARE_V4
    static inline void updateSchottel(const auto& mapping, const auto& modes, const std::array<uint16_t, 2>& angles) {
        for (uint8_t port = 0; port < servoCount; ++port) {
            visit(port, [&]<typename S> {
                if (modes[port] == 2) {
                    const auto targets = SchottelMapping::targets(mapping, port, angles);
                    if (port == 0) {
                        servo1_ws::setCircularTargets(targets);
                    }
                    else {
                        servo2_ws::setCircularTargets(targets);
                    }
                }
                else if constexpr(requires { S::update(); }) {
                    S::update();
                }
            });
        }
    }
    static inline int8_t schottelTurns(const uint8_t schottel, const auto& mapping, const auto& modes) {
        if (!SchottelMapping::valid(mapping) || (schottel >= mapping.size())) {
            return 0;
        }
        const auto port = mapping[schottel].first;
        const auto index = mapping[schottel].second;
        if (modes[port] != 2) {
            return modes[schottel] != 2 ? turns(schottel) : 0;
        }
        if (port == 0) {
            return index < servo1_ws::servoIds().size() ? servo1_ws::turns(index) : 0;
        }
        return index < servo2_ws::servoIds().size() ? servo2_ws::turns(index) : 0;
    }
    static inline uint16_t schottelActualPos(const uint8_t schottel, const auto& mapping, const auto& modes) {
        if (!SchottelMapping::valid(mapping) || (schottel >= mapping.size())) {
            return 0;
        }
        const auto port = mapping[schottel].first;
        const auto index = mapping[schottel].second;
        if (modes[port] != 2) {
            return modes[schottel] != 2 ? actualPos(schottel) : 0;
        }
        if (port == 0) {
            return index < servo1_ws::servoIds().size() ? servo1_ws::actualPos(index) : 0;
        }
        return index < servo2_ws::servoIds().size() ? servo2_ws::actualPos(index) : 0;
    }
#endif
    static inline int8_t turns(const uint8_t n) {
        return visit<int8_t>(n, []<typename S> {
            if constexpr(requires { S::turns(); }) {
                return S::turns();
            }
            else {
                return int8_t{0};
            }
        });
    }
    static inline uint16_t actualPos(const uint8_t n) {
        return visit<uint16_t>(n, []<typename S> {
            if constexpr(requires { S::actualPos(); }) {
                return S::actualPos();
            }
            else {
                return uint16_t{0};
            }
        });
    }
    static inline std::pair<uint8_t, uint8_t> fwVersion(const uint8_t n) {
        return visit<std::pair<uint8_t, uint8_t>>(n, []<typename S> {
            if constexpr(requires { S::fwVersion(); }) {
                return S::fwVersion();
            }
            else {
                return std::pair<uint8_t, uint8_t>{};
            }
        });
    }
    static inline std::pair<uint8_t, uint8_t> hwVersion(const uint8_t n) {
        return visit<std::pair<uint8_t, uint8_t>>(n, []<typename S> {
            if constexpr(requires { S::hwVersion(); }) {
                return S::hwVersion();
            }
            else {
                return std::pair<uint8_t, uint8_t>{};
            }
        });
    }
    static inline void set(const uint8_t n, const uint16_t v) {
        visit(n, [v]<typename S> {
            if constexpr(requires { S::set(v); }) {
                S::set(v);
            }
        });
    }
    static inline void setChannel(const uint8_t n, const uint8_t ch, const uint16_t v) {
        visit(n, [ch, v]<typename S> {
            if constexpr(requires { S::set(ch, v); }) {
                S::set(ch, v);
            }
        });
    }
    template<uint8_t N>
    static inline void servo(const uint8_t s) {
        IO::outl<debug>("# servo", N, ": ", s);
        static_assert(N <= 1);
        if (s > none) {
            return;
        }
        Output::dispatch<ServoTypes<N>>(active[N], []<typename S> { S::reset(); });
        active[N] = none;
        Output::dispatch<ServoTypes<N>>(s, []<typename S> { S::init(); });
        active[N] = s;
    }
    static inline void zero() {
        for(uint8_t n = 0; n < servoCount; ++n) {
            visit(n, []<typename S> {
                if constexpr(requires { S::zero(); }) {
                    S::zero();
                }
            });
        }
    }
    static inline void periodic() {
        for(uint8_t n = 0; n < servoCount; ++n) {
            visit(n, []<typename S> {
                if constexpr(requires { S::periodic(); }) {
                    S::periodic();
                }
            });
        }
    }
    static inline void ratePeriodic() {
        for(uint8_t n = 0; n < servoCount; ++n) {
            visit(n, []<typename S> {
                if constexpr(requires { S::ratePeriodic(); }) {
                    S::ratePeriodic();
                }
            });
        }
    }
    private:
    template<uint8_t N>
    using ServoTypes = std::conditional_t<N == 0,
        Meta::List<servo1_ft, srv1_para, servo1_ws, srv1_pwm,
                   servo1_sport, servo1_mpx, ws2812b_1>,
        Meta::List<servo2_ft, srv2_para, servo2_ws, srv2_pwm,
                   servo2_sport, servo2_mpx, ws2812b_2>>;

    using PortTypes = Meta::List<ServoTypes<0>, ServoTypes<1>>;

    template<typename R = void>
    static inline R visit(const uint8_t n, const auto& f) {
        return Output::visit<PortTypes, R>(n, active, f);
    }

    static constexpr uint8_t servoCount = 2;
    static constexpr uint8_t none = 7;
    static inline std::array<uint8_t, servoCount> active{none, none};
};
