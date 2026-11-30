#pragma once

#include <array>
#include <utility>
#include <etl/output.h>
#include <etl/meta.h>

template<typename Config>
struct SPortCommandCallback {
    using debug = Config::debug;
    using ledGroups = Config::ledGroups;

    static inline void decode(const std::array<std::byte, 7>& data) {
        const uint8_t address = (uint8_t)data[1];
        const uint8_t app = (uint8_t)data[2];
        if (data[0] != std::byte{0x31} || app != SPORT_APP || address < mAddress) {
            return;
        }
        const uint8_t group = address - mAddress;
        if (group >= Meta::size_v<ledGroups>) {
            return;
        }
        const uint16_t state4 = (((uint16_t)data[4]) << 8) + (uint8_t)data[3];
        etl::outl<debug>("decode"_pgm, ", "_pgm, data[0], ", "_pgm, address, ", "_pgm, app, ", "_pgm, state4);

        Meta::visitAt<ledGroups>(group, [&]<typename Leds>(Meta::Wrapper<Leds>) {
            uint16_t mask = 0b11;
            for(uint8_t i = 0; i < 8; ++i) {
                Leds::set(i, (state4 & mask) != 0);
                mask <<= 2;
            }
        });
    }
    static inline void address(const uint8_t adr) {
        mAddress = adr;
    }
    static inline uint8_t address() {
        return mAddress;
    }
    private:
    static inline uint8_t mAddress = DEFAULT_ADDRESS;
};

