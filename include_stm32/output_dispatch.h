#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "meta.h"

namespace Output {
    template<typename Types, typename R = void>
    inline R dispatch(const uint8_t mode, const auto& f) {
        if constexpr(std::is_void_v<R>) {
            Meta::visitAt<Types>(mode, [&f]<typename S>(Meta::Wrapper<S>) {
                f.template operator()<S>();
            });
        }
        else {
            R result{};
            Meta::visitAt<Types>(mode, [&]<typename S>(Meta::Wrapper<S>) {
                result = f.template operator()<S>();
            });
            return result;
        }
    }

    template<typename PortTypes, typename R = void, std::size_t N>
    inline R visit(const uint8_t port, const std::array<uint8_t, N>& active, const auto& f) {
        static_assert(Meta::size_v<PortTypes> == N);
        return dispatch<PortTypes, R>(port, [&]<typename Types>() -> R {
            return dispatch<Types, R>(active[port], f);
        });
    }
}
