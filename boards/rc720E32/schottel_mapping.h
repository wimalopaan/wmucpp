#pragma once

#include <array>
#include <cstdint>

namespace SchottelMapping {
    struct Target {
        uint8_t index = 0xff;
        uint16_t angle = 0;
    };

    template<typename Mapping>
    constexpr bool valid(const Mapping& mapping) {
        for (const auto& target : mapping) {
            if ((target.first >= 2) || (target.second >= 8)) {
                return false;
            }
        }
        return (mapping[0].first != mapping[1].first) ||
               (mapping[0].second != mapping[1].second);
    }

    template<typename Mapping>
    constexpr std::array<Target, 2> targets(const Mapping& mapping, const uint8_t port,
                                            const std::array<uint16_t, 2>& angles) {
        std::array<Target, 2> result{};
        if (valid(mapping)) {
            for (uint8_t i = 0; i < result.size(); ++i) {
                if (mapping[i].first == port) {
                    result[i] = {static_cast<uint8_t>(mapping[i].second), angles[i]};
                }
            }
        }
        return result;
    }
}
