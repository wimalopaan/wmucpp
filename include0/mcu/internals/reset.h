/*
 * WMuCpp - Bare Metal C++ 
 * Copyright (C) 2016, 2017, 2018 Wilhelm Meier <wilhelm.wm.meier@googlemail.com>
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

#include "../common/concepts.h"

namespace AVR {
    namespace detail {
        struct WatchDogResetCounter {
            uint32_t count;
            uint32_t inverse;

            void update(const bool powerReset, const bool watchdogReset) volatile {
                // Reject uninitialized RAM and interrupted counter writes.
                uint32_t value = count;
                if (powerReset || inverse != ~value) {
                    value = 0;
                }
                if (!powerReset && watchdogReset && value != UINT32_MAX) {
                    ++value;
                }
                count = value;
                inverse = ~value;
            }
        };

        template<typename MCU>
        inline volatile WatchDogResetCounter watchdogResetCounter __attribute__((section(".noinit")));
    }

    template<typename MCU = DefaultMcuType>
    struct Reset;
    template<AVR::Concepts::At01DxSeries MCU>
    struct Reset<MCU> {
        using flags_t = MCU::Reset::Flags_t;
        inline static constexpr auto mcu_reset = AVR::getBaseAddr<typename MCU::Reset>;

        inline static void init() {
            auto& flags = mcu_reset()->flags;
            const bool powerReset = flags.template isSet<flags_t::po>() || flags.template isSet<flags_t::bo>();
            const bool watchdogReset = flags.template isSet<flags_t::wd>();
            detail::watchdogResetCounter<MCU>.update(powerReset, watchdogReset);
            flags.template reset<flags_t::po>();
            flags.template reset<flags_t::bo>();
            flags.template reset<flags_t::wd>();
        }

        inline static uint32_t watchDogResets() {
            return detail::watchdogResetCounter<MCU>.count;
        }
        
        inline static void onWatchDog(const auto f) {
            mcu_reset()->flags.template testAndReset<flags_t::wd>(f);
        }
        inline static void noWatchDog(const auto f) {
            if (!mcu_reset()->flags.template isSet<flags_t::wd>()) {
                f();
            }
        }
    };
}
