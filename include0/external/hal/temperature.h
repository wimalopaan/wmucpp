/*
 * WMuCpp - Bare Metal C++
 * Copyright (C) 2026 Wilhelm Meier <wilhelm.wm.meier@googlemail.com>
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
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <cstdint>
#include <mcu/internals/adc.h>
#include <mcu/internals/sigrow.h>
#include <external/solutions/tick.h>

namespace External::Hal {
    constexpr uint32_t temperatureSensorValue(const uint32_t resets, const int16_t celsius, const bool valid) {
        const uint32_t temperature = valid && celsius >= 0 && celsius <= 98 ? uint32_t(celsius) : 99;
        // Keep the packed value positive when displayed as a signed S.Port sensor.
        constexpr uint32_t maxResets = (uint32_t{INT32_MAX} - 99) / 100;
        const uint32_t count = resets <= maxResets ? resets : maxResets;
        return count * 100 + temperature;
    }

    template<typename AdcController, typename SystemTimer, uint8_t Index, typename MCU = DefaultMcuType>
    struct Temperature {
        using adc = typename AdcController::mcu_adc_type;
        using index_type = typename AdcController::index_type;
        using sigrow = AVR::SigRow<MCU>;
        static_assert(Index < AdcController::NumberOfChannels);
        static_assert(adc::reso_type::bits == (AVR::Concepts::AtDxSeries<MCU> ? 12 : 10),
                      "temperature requires the calibrated ADC resolution");

        static inline void init() {
            AdcController::init();
            adc::nsamples(3);
            mTicks.reset();
            mSampleReady = false;
            mValid = false;
        }

        static inline void periodic() {
            AdcController::periodic([](const index_type index){
                if (index == index_type{Index}) {
                    mSampleReady = true;
                }
            });
        }

        static inline void ratePeriodic() {
            (++mTicks).on(updateTicks, []{
                mValid = false;
                if (mSampleReady) {
                    const int32_t celsius = sigrow::temperatureCelsius(AdcController::value(index_type{Index}));
                    mValid = celsius >= INT16_MIN && celsius <= INT16_MAX;
                    if (mValid) {
                        mCelsius = static_cast<int16_t>(celsius);
                    }
                    mSampleReady = false;
                }
            });
        }

        static inline bool valid() {
            return mValid;
        }

        static inline int16_t value() {
            return mCelsius;
        }

        static inline uint32_t sportValue(const uint32_t resets) {
            return temperatureSensorValue(resets, mCelsius, mValid);
        }

    private:
        static constexpr External::Tick<SystemTimer> updateTicks{std::chrono::milliseconds{1000}};
        static inline External::Tick<SystemTimer> mTicks;
        static inline int16_t mCelsius{};
        static inline bool mSampleReady{};
        static inline bool mValid{};
    };
}
