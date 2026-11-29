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
#include <cstddef>
#include <limits>
#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <numbers>
#include <chrono>
#include <cstring>
#include <type_traits>
#include <utility>

#include "etl/fixedvector.h"
#include "etl/event.h"
#include "debug_pin.h"

#include "mcu/alternate.h"
#include "crc.h"
#include "tick.h"
#include "rc_2.h"
#include "crsf_2_input.h"
#include "crsf_2_output.h"
#include "usart_2.h"
#include "messagebuffer_2.h"

namespace RC {
    namespace Protokoll {
        namespace Crsf {
            namespace V4 {
                using namespace std::literals::chrono_literals;
                using namespace etl::literals;
                namespace Util {
                    template<typename Config>
                    struct SwitchDecoder {
                        using debug = Config::debug;
                        using callback = Config::callback;
                        using storage = Config::storage;
                        static inline void process(const auto payload, [[maybe_unused]] const uint8_t paylength) {
                            const uint8_t destAddress = payload[3];
                            const uint8_t srcAddress = payload[4];
                            const uint8_t realm = payload[5];
                            const uint8_t cmd = payload[6];
							if (destAddress == (uint8_t)RC::Protokoll::Crsf::V4::Address::Broadcast) {
								if (realm == (uint8_t)RC::Protokoll::Crsf::V4::CommandType::Switch) {
                                    if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::InterModulePatternStart) {
										const uint8_t address = (uint8_t)payload[7];
										const uint8_t pattern = (uint8_t)payload[8];
										const auto result = std::find(std::begin(storage::eeprom.addresses),
                                                                      std::end(storage::eeprom.addresses),
                                                                      address);
                                        if (result != std::end(storage::eeprom.addresses)) {
                                            const uint8_t adrIndex = std::distance(std::begin(storage::eeprom.addresses), result);
											if constexpr(requires(){callback::patternStart(adrIndex, pattern);}) {
												callback::patternStart(adrIndex, pattern);
											}
										}
									}
									else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::InterModulePatternStopAll) {
										const uint8_t group = (uint8_t)payload[7];
										if constexpr(requires(){callback::patternStopAll(group);}) {
											callback::patternStopAll(group);
										}
									}
                                    else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::InterModuleSlaveSet) {
                                        const uint8_t master = (uint8_t)payload[7];
                                        const uint8_t state = (uint8_t)payload[8];
                                        if constexpr(requires(){callback::slaveSet(state, master);}) {
                                            callback::slaveSet(state, master);
                                        }
                                    }
                                }
							}
                            if (srcAddress == (uint8_t)RC::Protokoll::Crsf::V4::Address::RX) {
                                if (realm == (uint8_t)RC::Protokoll::Crsf::V4::CommandType::general) {
                                    if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::GeneralCommand::speed) {
                                        uint8_t port = (uint8_t)payload[7];
                                        uint32_t baud = (uint8_t)payload[8];
                                        baud = baud * 256 + (uint8_t)payload[9];
                                        baud = baud * 256 + (uint8_t)payload[10];
                                        baud = baud * 256 + (uint8_t)payload[11];
                                        if constexpr(requires(){callback::baud(port, baud);}) {
                                            callback::baud(port, baud);
                                        }
                                    }
                                }
                            }
                            else if (srcAddress == (uint8_t)RC::Protokoll::Crsf::V4::Address::Handset) {
                                if (realm == (uint8_t)RC::Protokoll::Crsf::V4::CommandType::Switch) {
                                    if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set4M) {
                                        if (paylength < 7) {
                                            return;
                                        }
                                        const uint8_t count = payload[7];
                                        const uint16_t requiredLength = 7u + 3u * uint16_t(count);
                                        if (paylength < requiredLength) {
                                            return;
                                        }
                                        for(uint8_t i = 0; i < count; ++i) {
                                            const uint8_t address = payload[8 + 3 * i];
                                            const uint16_t sw = (payload[9 + 3 * i] << 8) + payload[10 + 3 * i];
                                            IO::outl<debug>("# Switch set4M: ", i, " adr: ", address);
                                            const auto result = std::find(std::begin(storage::eeprom.addresses),
                                                                          std::end(storage::eeprom.addresses),
                                                                          address);
                                            if (result != std::end(storage::eeprom.addresses)) {
                                                const uint8_t adrIndex = std::distance(std::begin(storage::eeprom.addresses), result);
                                                IO::outl<debug>("# Switch set4M adr: ", address, " i: ", adrIndex);
                                                for(uint8_t k = 0; k < 8; ++k) {
                                                    const uint8_t s = (sw >> (2 * k)) & 0b11;
                                                    callback::setIndex(adrIndex, k, s > 0);
                                                }
                                            }
                                        }
                                    }
                                    else {
                                        const uint8_t address = (uint8_t)payload[7];
                                        const auto result = std::find(std::begin(storage::eeprom.addresses),
                                                                      std::end(storage::eeprom.addresses),
                                                                      address);
                                        if (result != std::end(storage::eeprom.addresses)) {
                                            const uint8_t adrIndex = std::distance(std::begin(storage::eeprom.addresses), result);
                                            if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set) {
                                                const uint8_t sw = (uint8_t)payload[8];
                                                IO::outl<debug>("# Cmd Set: ", address, " sw: ", sw);
                                                callback::set(adrIndex, sw);
                                            }
                                            else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set4) {
                                                const uint16_t sw = (((uint16_t)payload[8]) << 8) + payload[9];
                                                IO::outl<debug>("# Cmd Set4: ", address, " sw: ", sw);
                                                for(uint8_t i = 0; i < 8; ++i) {
                                                    const uint8_t s = (sw >> (2 * i)) & 0b11;
                                                    callback::setIndex(adrIndex, i, s > 0);
                                                }
                                            }
                                            else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Prop) {
                                                const uint8_t ch = (uint8_t)payload[8];
                                                const uint8_t duty = (uint8_t)payload[9];
                                                IO::outl<debug>("# Cmd Prop: ", address, " ch: ", ch, " d: ", duty);
                                                callback::prop(adrIndex, ch, duty);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    };
                    template<typename Config>
                    static inline void command(const auto payload, [[maybe_unused]] const uint8_t paylength) {
                        using debug = Config::debug;
                        using switchCb8 = Config::switchCallback;
                        using propCb = Config::propCallback;
                        static constexpr uint8_t ownAddress = Config::address;

                        const uint8_t destAddress = payload[3];
                        const uint8_t srcAddress = payload[4];
                        const uint8_t realm = payload[5];
                        const uint8_t cmd = payload[6];
                        if ((srcAddress == (uint8_t)RC::Protokoll::Crsf::V4::Address::Handset) && (destAddress >= 0xc0) && (destAddress <= 0xcf)) {
                            if (realm == (uint8_t)RC::Protokoll::Crsf::V4::CommandType::Switch) {
                                if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set4M) {
                                    if (paylength < 7) {
                                        return;
                                    }
                                    const uint8_t count = payload[7];
                                    const uint16_t requiredLength = 7u + 3u * uint16_t(count);
                                    if (paylength < requiredLength) {
                                        return;
                                    }
                                    for(uint8_t i = 0; i < count; ++i) {
                                        const uint8_t swAddress = payload[8 + 3 * i];
                                        const uint16_t sw = (payload[9 + 3 * i] << 8) + payload[10 + 3 * i];
                                        IO::outl<debug>("# Switch set4M: ", i, " adr: ", swAddress);
                                        if (ownAddress == swAddress) {
                                            IO::outl<debug>("# Switch set4M adr: ", swAddress, " v: ", sw);
                                            uint8_t sw8 = 0;
                                            for(uint8_t k = 0; k < 8; ++k) {
                                                const uint8_t s = (sw >> (2 * k)) & 0b11;
                                                if (s > 0) {
                                                    sw8 |= (1 << k);
                                                }
                                            }
                                            switchCb8::set(sw8);
                                        }
                                    }
                                }
                                else {
                                    const uint8_t address = (uint8_t)payload[7];
                                    if (ownAddress == address) {
                                        if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set) {
                                            const uint8_t sw = (uint8_t)payload[8];
                                            IO::outl<debug>("# Cmd Set: ", address, " sw: ", sw);
                                            switchCb8::set(sw);
                                        }
                                        else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set4) {
                                            const uint16_t sw = (((uint16_t)payload[8]) << 8) + payload[9];
                                            IO::outl<debug>("# Cmd Set4: ", address, " sw: ", sw);
                                            uint8_t sw8 = 0;
                                            for(uint8_t i = 0; i < 8; ++i) {
                                                const uint8_t s = (sw >> (2 * i)) & 0b11;
                                                if (s > 0) {
                                                    sw8 |= (1 << i);
                                                }
                                            }
                                            switchCb8::set(sw8);
                                        }
                                        else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Prop) {
                                            const uint8_t ch = (uint8_t)payload[8];
                                            const uint8_t duty = (uint8_t)payload[9];
                                            IO::outl<debug>("# Cmd Prop: ", address, " ch: ", ch, " d: ", duty);
                                            propCb::prop(ch, duty);
                                        }
                // #ifdef USE_AUTO_CONF
                //                         else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::RequestConfigItem) {
                //                             const uint8_t item = (uint8_t)payload[8];
                //                             IO::outl<trace>("# Cmd Req CI: ", item);
                //                             messageBuffer::create_back((uint8_t)RC::Protokoll::Crsf::V4::Type::ArduPilot, [&](auto& d){
                //                                 d.push_back(RC::Protokoll::Crsf::V4::Address::Handset);
                //                                 d.push_back((uint8_t)eeprom.crsf_address);
                //                                 d.push_back(RC::Protokoll::Crsf::V4::ArduPilotTunnel::Switch::AppId);
                //                                 d.push_back((uint8_t)eeprom.address);
                //                                 d.push_back(RC::Protokoll::Crsf::V4::ArduPilotTunnel::Switch::Type::ConfigItem);
                //                                 d.push_back(item);
                //                                 etl::push_back_ntbs(&eeprom.outputs[item].name[0], d);
                //                                 d.push_back(eeprom.outputs[item].ls);
                //                                 d.push_back(eeprom.outputs[item].type);
                //                             });
                //                         }
                //                         else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::RequestDeviceInfo) {
                //                             IO::outl<trace>("# Cmd Req DI");
                //                             messageBuffer::create_back((uint8_t)RC::Protokoll::Crsf::V4::Type::ArduPilot, [&](auto& d){
                //                                 d.push_back(RC::Protokoll::Crsf::V4::Address::Handset);
                //                                 d.push_back((uint8_t)eeprom.crsf_address);
                //                                 d.push_back(RC::Protokoll::Crsf::V4::ArduPilotTunnel::Switch::AppId);
                //                                 d.push_back((uint8_t)eeprom.address);
                //                                 d.push_back(RC::Protokoll::Crsf::V4::ArduPilotTunnel::Switch::Type::DeviceInfo);
                //                                 d.push_back(RC::Protokoll::Crsf::V4::SwitchCommand::Set); // use this protocol as set protocol
                //                                 d.push_back(uint8_t{HW_VERSION});
                //                                 d.push_back(uint8_t{SW_VERSION});
                //                             });
                //                         }
                // #endif
                                    }
                                }
                            }
                        }
                    }
                    template<typename PContainer, uint8_t MaxStringParamLength = 16>
                    static inline bool setParameter(PContainer& params, const uint8_t index, const auto data, const uint8_t paylength) {
                        using Param_t = typename PContainer::value_type;
                        if (index == 0) return false;
                        if (index < params.size()) {
                            bool mustSave = true;
                            if (params[index].type == Param_t::Str) {
                                auto& p = params[index];
                                if (!p.stringValue || (p.units == 0)) {
                                    return false;
                                }
                                uint8_t length = 0;
                                while ((length < paylength) && (length < MaxStringParamLength) &&
                                       (length < p.units - 1) && (data[length] != '\0')) {
                                    p.stringValue[length] = data[length];
                                    ++length;
                                }
                                p.stringValue[length] = '\0';
                                if (params[index].cb) {
                                    mustSave = params[index].cb(typename Param_t::value_type{});
                                }
                            }
                            else {
                                int64_t decoded{};
                                if (params[index].type <= Param_t::I8) {
                                    if (paylength < 1) {
                                        return false;
                                    }
                                    decoded = params[index].type == Param_t::I8 ?
                                        static_cast<int8_t>(data[0]) : data[0];
                                }
                                else if (params[index].type <= Param_t::I16) {
                                    if (paylength < 2) {
                                        return false;
                                    }
                                    const uint16_t raw = (uint16_t{data[0]} << 8) | data[1];
                                    decoded = params[index].type == Param_t::I16 ?
                                        static_cast<int16_t>(raw) : raw;
                                }
                                else if (params[index].type <= Param_t::F32) {
                                    if (paylength < 4) {
                                        return false;
                                    }
                                    const uint32_t raw = (uint32_t{data[3]} << 24) | (uint32_t{data[2]} << 16) |
                                                         (uint32_t{data[1]} << 8) | data[0];
                                    if constexpr(std::is_signed_v<typename Param_t::value_type>) {
                                        decoded = static_cast<int32_t>(raw);
                                    }
                                    else {
                                        decoded = raw;
                                    }
                                }
                                else if (params[index].type == Param_t::Sel) {
                                    if (paylength < 1) {
                                        return false;
                                    }
                                    decoded = data[0];
                                }
                                else {
                                    return false;
                                }
                                if (std::cmp_less(decoded, params[index].min) ||
                                    std::cmp_greater(decoded, params[index].max)) {
                                    return false;
                                }
                                const auto value = static_cast<typename Param_t::value_type>(decoded);
                                params[index].value(value);
                                if (params[index].cb) {
                                    mustSave = params[index].cb(value);
                                }
                            }
                            return mustSave;
                        }
                        return false;
                    }
                }

                template<uint8_t N, typename Config, typename MCU = DefaultMcu>
                struct Generator {

                };

                template<uint8_t N, typename Config, typename MCU = DefaultMcu>
                struct Master {
                    static inline constexpr uint8_t number = N;
                    using clock = Config::clock;
                    using systemTimer = Config::systemTimer;
                    using debug = Config::debug;
                    using rxpin = Config::rxpin;
                    using txpin = Config::txpin;
                    using tp = Config::tp;
                    using callback = Config::callback;
                    using value_t = uint8_t;

                    static inline constexpr uint8_t fifoSize = Config::fifoSize;
                    static inline constexpr bool halfDuplex = std::is_same_v<rxpin, txpin>;

                    template<bool fullDuplex, typename M>
                    struct UartConfig {
						static inline constexpr bool RxTxLinesDifferent = !std::is_same_v<rxpin, txpin>;
                        using Clock = clock;
                        using ValueType = Master::value_t;
                        static inline constexpr auto mode = Mcu::Stm::Uarts::Mode::FullDuplex;
                        static inline constexpr uint32_t baudrate = RC::Protokoll::Crsf::V4::baudrate;
                        struct Rx {
                            using DmaChComponent = Config::dmaChRead;
                            static inline constexpr bool enable = true;
                            static inline constexpr size_t size = RC::Protokoll::Crsf::V4::maxMessageSize;
                            static inline constexpr size_t idleMinSize = 4;
                        };
                        struct Tx {
                            using DmaChComponent = Config::dmaChWrite;
                            static inline constexpr bool singleBuffer = true;
                            static inline constexpr bool enable = true;
                            static inline constexpr size_t size = RC::Protokoll::Crsf::V4::maxMessageSize;
                        };
                        struct Isr {
                            static inline constexpr bool idle = true;
                            static inline constexpr bool txComplete = true;
                        };
                        using tp = Config::tp;
                    };
                    template<typename M>
                    struct UartConfig<false, M> {
						static inline constexpr bool RxTxLinesDifferent = !std::is_same_v<rxpin, txpin>;
                        using Clock = clock;
                        using ValueType = Master::value_t;
                        static inline constexpr auto mode = Mcu::Stm::Uarts::Mode::HalfDuplex;
                        static inline constexpr uint32_t baudrate = RC::Protokoll::Crsf::V4::baudrate;
                        using DmaChComponent = Config::dmaChRW;
                        struct Rx {
                            static inline constexpr bool enable = true;
                            static inline constexpr size_t size = RC::Protokoll::Crsf::V4::maxMessageSize;
                            static inline constexpr size_t idleMinSize = 4;
                        };
                        struct Tx {
                            static inline constexpr bool singleBuffer = true;
                            static inline constexpr bool enable = true;
                            static inline constexpr size_t size = RC::Protokoll::Crsf::V4::maxMessageSize;
                        };
                        struct Isr {
                            static inline constexpr bool idle = true;
                            static inline constexpr bool txComplete = true;
                        };
                        using tp = Config::tp;
                    };
                    private:
                    using uartConfig = UartConfig<!halfDuplex, MCU>;
                    using uart = Mcu::Stm::V4::Uart<N, uartConfig, MCU>;

                    public:
                    using messageBuffer = ::Util::MessageBuffer<uart, value_t, systemTimer, tp, 
                                            RC::Protokoll::Crsf::V4::maxMessageSize, fifoSize>;
                    using input  = RC::Protokoll::Crsf::V4::Input<Master>;

                    static inline constexpr uint16_t chunkBufferSize = 256;
                    using output = RC::Protokoll::Crsf::V4::Output<Master>;
                    friend output;

                    static inline void init() {
                        IO::outl<debug>("# CRSF Master init");
                        Mcu::Arm::Atomic::access([]{
                            uart::init();
                            input::init();
                            mActive = true;
                            mState = State::Init;
                            mRxEvent = Event::None;
                            mTxEvent = Event::None;
                        });
                        if constexpr(halfDuplex) {
                            static constexpr uint8_t txaf = Mcu::Stm::AlternateFunctions::mapper_v<txpin, uart, Mcu::Stm::AlternateFunctions::TX>;
                            txpin::afunction(txaf);
                            txpin::template pullup<true>();
                        }
                        else {
                            static constexpr uint8_t rxaf = Mcu::Stm::AlternateFunctions::mapper_v<rxpin, uart, Mcu::Stm::AlternateFunctions::RX>;
                            rxpin::afunction(rxaf);
                            rxpin::template pullup<true>();
                            static constexpr uint8_t txaf = Mcu::Stm::AlternateFunctions::mapper_v<txpin, uart, Mcu::Stm::AlternateFunctions::TX>;
                            txpin::afunction(txaf);
                        }
                    }
                    static inline void reset() {
                        IO::outl<debug>("# CRSF Master reset");
                        Mcu::Arm::Atomic::access([]{
                            mActive = false;
                            uart::reset();
                        });
                        rxpin::analog();
                        txpin::analog();
                    }
                    static inline void clearAll() {
                        uart::clearAll();
                    }
                    static inline bool isHalfDuplex()
                        requires(!halfDuplex)
                    {
                        return uart::halfDuplex();
                    }
                    static inline void setHalfDuplex(const bool on)
                        requires(!halfDuplex)
                    {
                        uart::halfDuplex(on);
                    }
                    static inline void baud(const uint32_t br) {
                        if (!mActive) {
                            return;
                        }
                        IO::outl<debug>("# baud: ", br);
                        uart::baud(br);
                    }
                    static inline void setIrDA(const bool on, const bool txinvert = false, const bool rxinvert = false) {
                        if (!mActive) {
                            return;
                        }
                        if (on) {
                            IO::outl<debug>("# IrDA on");
                            if (txinvert) {
                                txpin::template pulldown<false>();
                                txpin::template pullup<true>();
                            }
                            else {
                                txpin::template pullup<false>();
                                txpin::template pulldown<true>();
                            }
                            if (rxinvert) {
                                rxpin::template pullup<false>();
                                rxpin::template pulldown<true>();
                            }
                            else {
                                rxpin::template pullup<true>();
                                rxpin::template pulldown<false>();
                            }
                        }
                        else {
                            IO::outl<debug>("# IrDA off");
                            txpin::template pulldown<false>();
                            txpin::template pullup<true>();
                            rxpin::template pulldown<false>();
                            rxpin::template pullup<true>();
                        }
                        uart::template irda<true>(on, txinvert, rxinvert);
                    }
                    static inline bool nextBaudrate() {
                        if (!mActive) {
                            return false;
                        }
                        static uint8_t index = 0;
                        if (++index >= RC::Protokoll::Crsf::V4::baudrates.size()) {
                            index = 0;
                        }
                        const uint32_t br = RC::Protokoll::Crsf::V4::baudrates[index];
                        IO::outl<debug>("# nextbaud: ", br);
                        uart::baud(br);

                        return (index == 0);
                    }
                    struct Isr {
                        static inline void onTransferComplete(const auto f) {
                            if (mActive) {
                                const auto fEnable = [&]{
                                    f();
                                    mTxEvent = Event::TransmitComplete;
                                };
                                uart::Isr::onTransferComplete(fEnable);
                            }
                        }
                        static inline void onIdle(const auto f) {
                            if (mActive) {
                                const auto f2 = [&](const volatile uint8_t* const data, const uint16_t size){
                                    f();
                                    if (validityCheck(data, size)) {
                                        mRxEvent = Event::ReceiveComplete;
                                        return true;
                                    }
                                    IO::outl<debug>("# invalid CRSF header");
                                    return false;
                                };
                                uart::Isr::onIdle(f2);
                            }
                        }
                    };

                    enum class State : uint8_t {Init};
                    enum class Event : uint8_t {None, ReceiveComplete, TransmitComplete};

                    static inline void address(const std::byte adr) {
                        mAddress = (uint8_t)adr;
                    }
                    static inline void periodic() {
                        if (mRxEvent.is(Event::ReceiveComplete)) {
                            readReply();
                        }
                        else if (mTxEvent.is(Event::TransmitComplete)) {
                            messageBuffer::event(messageBuffer::Event::TransmitComplete);
                        }
                        messageBuffer::periodic();
                        output::periodic();
                    }
                    static inline void ratePeriodic() {
                        messageBuffer::ratePeriodic();
                        output::ratePeriodic();
                    }
                    template<bool Reset = false>
                    static inline uint16_t commandPackages() {
                        if constexpr(Reset) {
                            const auto v = mCommandPackagesCounter;
                            mCommandPackagesCounter = 0;
                            return v;
                        }
                        else {
                            return mCommandPackagesCounter;
                        }
                    }
                    private:
                    static inline bool validityCheck(const volatile uint8_t* const data, const uint16_t size) {
                        return Packet::hasValidHeader(std::span{data, size});
                    }
                    static inline void analyze(volatile uint8_t* const data, const uint8_t paylength) {
                        const std::byte type = (std::byte)data[2];
                        switch(type){
                        case RC::Protokoll::Crsf::V4::Type::Link:
                            input::decodeLink(data + 3);
                            if constexpr(requires(){callback::gotLinkStats();}) {
                                callback::gotLinkStats();
                            }
							if constexpr(requires(){callback::forwardPacket(data, 0);}) {
                                callback::forwardPacket(data, paylength + 2);
                            }
                            break;
                        case RC::Protokoll::Crsf::V4::Type::Channels:
                            input::decodeChannels(data + 3);
                            output::nextSlot();
                            if constexpr(requires(){callback::gotChannels();}){
                                callback::gotChannels();
                            }
                            if constexpr(requires(){callback::forwardPacket(data, 0);}) {
                                callback::forwardPacket(data, paylength + 2);
                            }
                            break;
                        case RC::Protokoll::Crsf::V4::Type::Ping:
                            if constexpr(requires(){callback::disableTelemetry();}) {
                                callback::disableTelemetry();
                            }
                            input::decodePing(data + 3);
                            if (const uint8_t dest = data[3]; ((dest == (uint8_t)Address::Broadcast) || (dest == mAddress))) {
                                const uint8_t src = data[4];
                                output::resetSlot();
                                output::setDestination((std::byte)src);
                                output::event(output::Event::SendDeviceInfo);
                                if constexpr(requires(){callback::forwardPacket(data, 0);}) {
                                    callback::forwardPacket(data, paylength + 2);
                                }
                            }
                            break;
                        case RC::Protokoll::Crsf::V4::Type::Info:
                            break;
                        case RC::Protokoll::Crsf::V4::Type::ParamEntry:
                            break;
                        case RC::Protokoll::Crsf::V4::Type::ParamRead:
                            if constexpr(requires(){callback::disableTelemetry();}) {
                                callback::disableTelemetry();
                            }
                            if (const uint8_t dest = data[3]; (dest == mAddress)) {
                                const uint8_t src = data[4];
                                const uint8_t pIndex = data[5];
                                const uint8_t pChunk = data[6];
//                                output::resetSlot();
                                output::setDestination((std::byte)src);
                                output::sendParameterInfo(pIndex, pChunk);
                            }
                            else {
                                if constexpr(requires(){callback::forwardPacket(data, 0);}) {
                                    callback::forwardPacket(data, paylength + 2);
                                }
                            }
                            break;
                        case RC::Protokoll::Crsf::V4::Type::ParamWrite:
                            if (paylength < 6) {
                                IO::outl<debug>("# ParamWrite too short: ", paylength);
                                break;
                            }
                            if constexpr(requires(){callback::disableTelemetry();}) {
                                callback::disableTelemetry();
                            }
                            if (const uint8_t dest = data[3]; (dest == mAddress)) {
                                const uint8_t src = data[4];
                                const uint8_t pIndex = data[5];
                                const uint8_t pValue = data[6];
                                if (callback::isCommand(pIndex)) {
                                    output::setDestination((std::byte)src);
                                    output::sendCommandResponse(pIndex, pValue);
                                }
                                else {
                                    callback::setParameterValue(pIndex, data + 6, paylength - 5);
                                }
                            }
                            else {
                                if constexpr(requires(){callback::forwardPacket(data, 0);}) {
                                    callback::forwardPacket(data, paylength + 2);
                                }
                            }
                            break;
                        case RC::Protokoll::Crsf::V4::Type::Command:
                            ++mCommandPackagesCounter;
                            if constexpr(requires(){callback::forwardPacket(data, 0);}) {
                                callback::forwardPacket(data, paylength + 2);
                            }
                            if (const uint8_t dest = data[3]; mCommandNoAddressCheck || (dest == mAddress) || (dest == 0x00)) {
								if constexpr(requires(){callback::command(data, paylength);}) {
									callback::command(data, paylength);
								}
                            }
                            break;
                        }
                    }
                    static inline void readReply() {
                        uart::readBuffer([&](const auto& data){
                            if (!Packet::forEach(data, [](const auto& packet) {
                                analyze(packet.data(), packet[PacketIndex::length]);
                            })) {
                                IO::outl<debug>("# invalid CRSF packet");
                            }
                        });
                    }
                    static inline uint16_t mCommandPackagesCounter = 0;
                    inline static bool mCommandNoAddressCheck{true};
                    static inline uint8_t mAddress = 0xc8;
                    static inline volatile bool mActive = false;
                    static inline volatile etl::Event<Event> mRxEvent;
                    static inline volatile etl::Event<Event> mTxEvent;
                    static inline volatile State mState = State::Init;
                    static inline External::Tick<systemTimer> mStateTick;
                };
            }
        }
    }
}
