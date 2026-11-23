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

#include <array>
#include <charconv>
#include <concepts>
#include <cstddef>
#include <expected>
#include <limits>
#include <span>
#include <string_view>
#include <system_error>
#include <type_traits>

namespace etl {
    class BufferWriter final {
    public:
        constexpr explicit BufferWriter(const std::span<volatile char> buffer) : mBuffer{buffer} {
            if (mBuffer.empty()) {
                mError = std::errc::value_too_large;
            }
            else {
                mBuffer[0] = '\0';
            }
        }

        constexpr void append(const std::string_view text) {
            if (mError != std::errc{}) {
                return;
            }
            if (text.size() > mBuffer.size() - 1 - mSize) {
                mError = std::errc::value_too_large;
                return;
            }
            for (const char c : text) {
                mBuffer[mSize++] = c;
            }
            mBuffer[mSize] = '\0';
        }

        constexpr void append(const char* const text) {
            if (mError != std::errc{}) {
                return;
            }
            if (!text) {
                mError = std::errc::invalid_argument;
                return;
            }
            append(std::string_view{text});
        }

        template<typename T>
            requires (std::integral<T> && !std::same_as<T, bool>)
        constexpr void append(const T value) {
            if (mError != std::errc{}) {
                return;
            }
            if constexpr (std::same_as<T, char>) {
                if (mSize == mBuffer.size() - 1) {
                    mError = std::errc::value_too_large;
                    return;
                }
                mBuffer[mSize++] = value;
                mBuffer[mSize] = '\0';
            }
            else if constexpr (sizeof(T) < sizeof(int)) {
                using integer_t = std::conditional_t<std::is_signed_v<T>, int, unsigned>;
                append(static_cast<integer_t>(value));
            }
            else {
                // to_chars cannot write to volatile DMA storage.
                std::array<char, std::numeric_limits<T>::digits10 + 3> digits;
                const auto result = std::to_chars(digits.data(), digits.data() + digits.size(), value);
                if (result.ec != std::errc{}) {
                    mError = result.ec;
                }
                else {
                    append(std::string_view{digits.data(), static_cast<std::size_t>(result.ptr - digits.data())});
                }
            }
        }

        [[nodiscard]]
        constexpr std::expected<std::size_t, std::errc> finish() const {
            if (mError != std::errc{}) {
                return std::unexpected{mError};
            }
            return mSize;
        }

    private:
        std::span<volatile char> mBuffer;
        std::size_t mSize{};
        std::errc mError{};
    };
}
