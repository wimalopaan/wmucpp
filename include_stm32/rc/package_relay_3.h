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
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <type_traits>

#include "usart_2.h"
#include "rc/rc_2.h"
#include "rc/crsf_2.h"

using namespace std::literals::chrono_literals;

namespace RC::Protokoll::Crsf {
    namespace V5 {
        template<uint8_t N, typename Config, typename MCU = DefaultMcu>
        struct PacketRelay {
            using src = Config::src;
            using dest = Config::dest;
            using clock = Config::clock;
            using systemTimer = Config::systemTimer;
            using debug = Config::debug;
            using rxpin = Config::rxpin;
            using txpin = Config::txpin;
            using dmaChRead = Config::dmaChRead;
            using dmaChWrite = Config::dmaChWrite;
            using tp = Config::tp;

            static inline constexpr bool halfDuplex = std::is_same_v<rxpin, txpin>;
            static_assert(!std::is_void_v<dmaChRead>);
            static_assert(halfDuplex || (!std::is_void_v<dmaChWrite> && !std::is_same_v<dmaChRead, dmaChWrite>));

            struct UartConfig {
                using Clock = clock;
                using ValueType = uint8_t;
                static inline constexpr auto mode = halfDuplex ? Mcu::Stm::Uarts::Mode::HalfDuplex : Mcu::Stm::Uarts::Mode::FullDuplex;
                static inline constexpr uint32_t baudrate = RC::Protokoll::Crsf::V4::baudrate;
                using DmaChComponent = dmaChRead;
                struct Rx {
                    using DmaChComponent = dmaChRead;
                    static inline constexpr bool enable = true;
                    static inline constexpr size_t size = 64;
                    static inline constexpr size_t idleMinSize = 4;
                };
                struct Tx {
                    using DmaChComponent = dmaChWrite;
                    static inline constexpr bool singleBuffer = true;
                    static inline constexpr bool enable = true;
                    static inline constexpr size_t size = 64;
                };
                struct Isr {
                    static inline constexpr bool idle = true;
                    static inline constexpr bool txComplete = true;
                };
                using tp = Config::tp;
            };

            using uart = Mcu::Stm::V4::Uart<N, UartConfig, MCU>;

            static inline void init() {
                static constexpr uint8_t txaf = Mcu::Stm::AlternateFunctions::mapper_v<txpin, uart, Mcu::Stm::AlternateFunctions::TX>;
                IO::outl<debug>("# Relay ", N, " init");
                Mcu::Arm::Atomic::access([]{
                    uart::init();
                    mActive = true;
                    mState = State::Init;
                    mEvent = Event::None;
                });
                txpin::afunction(txaf);
                txpin::template pullup<true>();
                if constexpr (!halfDuplex) {
                    static constexpr uint8_t rxaf = Mcu::Stm::AlternateFunctions::mapper_v<rxpin, uart, Mcu::Stm::AlternateFunctions::RX>;
                    rxpin::afunction(rxaf);
                    rxpin::template pullup<true>();
                }
            }
            static inline void reset() {
                IO::outl<debug>("# Relay ", N, " reset");
                Mcu::Arm::Atomic::access([]{
                    mActive = false;
                    uart::reset();
                });
                txpin::analog();
                if constexpr (!halfDuplex) {
                    rxpin::analog();
                }
            }

            enum class Event : uint8_t {None, ReceiveComplete};
            enum class State : uint8_t {Init, Run};

            static inline constexpr External::Tick<systemTimer> initTicks{100ms};

            static inline void event(const Event e) {
                mEvent = e;
            }
            static inline void periodic() {
                switch(mState) {
                case State::Init:
                    break;
                case State::Run:
                    if (mEvent.is(Event::ReceiveComplete)) {
                        [[maybe_unused]] Debug::Scoped<tp> _tp;
                        uart::readBuffer([](const auto& data){
                            dest::enqueue(data);
                        });
                    }
                    break;
                }
            }
            static inline void ratePeriodic() {
                const auto oldState = mState;
                ++mStateTick;
                switch(mState) {
                case State::Init:
                    mStateTick.on(initTicks, []{
                        mState = State::Run;
                    });
                    break;
                case State::Run:
                    break;
                }
                if (oldState != mState) {
                    mStateTick.reset();
                    switch(mState) {
                    case State::Init:
                        break;
                    case State::Run:
                        break;
                    }
                }
            }
            struct Isr {
                static inline void onTransferComplete(const auto f) {
                    if (mActive) {
                        const auto fEnable = [&]{
                            f();
                            if constexpr (halfDuplex) {
                                uart::template rxEnable<true>();
                            }
                        };
                        uart::Isr::onTransferComplete(fEnable);
                    }
                }
                static inline void onIdle(const auto f) {
                    if (mActive) {
                        const auto f2 = [&](const volatile uint8_t* const data, const uint16_t size){
                            f();
                            if (validityCheck(data, size)) {
                                event(Event::ReceiveComplete);
                                return true;
                            }
                            return false;
                        };
                        uart::Isr::onIdle(f2);
                    }
                }
            };
            static inline bool validityCheck(const volatile uint8_t* const data, const uint16_t) {
                return data[0] == 0xc8;
            }
            template<typename P>
            static inline void inject(const uint8_t type, const P& payload) {
                uart::fillSendBuffer([&](auto& data){
                    RC::Protokoll::Crsf::V4::pack((std::byte)type, payload, data);
                    return std::size(payload) + 4;
                });
            }
            static inline void update() {
                uart::fillSendBuffer([](auto& data){
                    RC::Protokoll::Crsf::V4::pack(src::values(), data);
                    return 26;
                });
            }
#ifdef USE_EXTRA_FORWARDS
            template<typename C>
            static inline void command(const C& data, const uint16_t length) {
                uart::outputBuffer()[0] = 0xc8;
                uart::outputBuffer()[1] = length + 2;
                uart::outputBuffer()[2] = 0x32;
                std::copy(std::begin(data), std::begin(data) + length + 1, &uart::outputBuffer()[3]);
                uart::startSend(length + 4);
            }
            static inline void ping() {
                uart::outputBuffer()[0] = 0xc8;
                uart::outputBuffer()[1] = 0x04;
                uart::outputBuffer()[2] = 0x28;
                uart::outputBuffer()[3] = 0x00;
                uart::outputBuffer()[4] = 0xea;
                uart::outputBuffer()[5] = 0x54;
                uart::startSend(6);
            }
            template<typename C>
            static inline void forwardPacket(const std::byte type, const C& data, const uint16_t payLength) {
                const uint8_t crsfLength = payLength + 2;
                const uint8_t totalLength = crsfLength + 2;
                uart::outputBuffer()[0] = 0xc8;
                uart::outputBuffer()[1] = crsfLength;
                uart::outputBuffer()[2] = (uint8_t)type;
                std::copy(std::begin(data), std::begin(data) + payLength + 1, &uart::outputBuffer()[3]);
                uart::startSend(totalLength);
            }
#else
            static inline void forwardPacket(const volatile uint8_t* data, const uint16_t length) {
                uart::fillSendBuffer([&](auto& b){
                    const uint8_t l = std::min((uint16_t)b.size(), length);
                    std::copy(data, data + l, &b[0]);
                    return length;
                });
            }
#endif
            private:
            static inline volatile bool mActive = false;
            static inline volatile etl::Event<Event> mEvent;
            static inline volatile State mState = State::Init;
            static inline External::Tick<systemTimer> mStateTick;
        };
    }
}
