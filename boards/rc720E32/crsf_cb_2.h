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

#include <cstring>
#include <type_traits>

#include "mcu/eeprom.h"
#include "mcu/uuid.h"
#include "meta.h"
#include "etl/bufferwriter.h"
#include "eeprom.h"
#include "schottel_mapping.h"
#include "rc/rc_2.h"
#include "rc/crsf_2.h"

template<typename Config, typename Debug = void>
struct CrsfCallback {
    using debug = Debug;
    using timer = Config::timer;
    using watchdog = Config::watchdog;
    using tp = Config::tp;
    using storage = Config::storage;
    using servos = Config::servos;
    using escs = Config::escs;
    using relays = Config::relays;
    using auxes = Config::auxes;
    using mapper = Config::mapper;
    using polars = Config::polars;
    using fbservos = Config::fbservos;

    using esc1_slave = Config::esc1_slave;
    using esc2_slave = Config::esc2_slave;

    using mpx1 = Config::mpx1;
	using mpx2 = Config::mpx2;
    using sumdv3 = Config::sumdv3;

    using sport_aux = Config::sport_aux;

    using bluetooth = Config::bluetooth;
    using compass = Config::compass;
    using telemetry = Config::telemetry;

    using ws2812b_1 = Config::ws2812b_1;
	using ws2812b_2 = Config::ws2812b_2;

    using waveshare_1 = Config::srv1_waveshare;
	using waveshare_2 = Config::srv2_waveshare;

    using ws_stated_1 = Config::srv1_waveshare_stated;
	using ws_stated_2 = Config::srv2_waveshare_stated;
    
    using messageBuffer = Config::messageBuffer;

    using src = Config::src;
    using input  = src::input;

    using p1 = Meta::nth_element<0, polars>;
    using p2 = Meta::nth_element<1, polars>;

    using store_t = EEProm::eeprom_value_t;
    using Param_t = RC::Protokoll::Crsf::V4::Parameter<store_t>;
    using PType = Param_t::Type;

    using esc32ascii_1 = Config::esc32ascii_1;
    using esc32ascii_2 = Config::esc32ascii_2;

    static inline constexpr auto& eeprom = storage::eeprom;
    static inline constexpr const char* const title = "RC-720-E-32@";

    using name_t = std::array<char, 32>;

    enum class State : uint8_t {Undefined, GotStats, GotChannels};

    static inline State mStreamState{State::Undefined};

    static inline constexpr void disableTelemetry() {
        IO::outl<debug>("# disable telemetry");
        telemetry::disableWithAutoOn();
    }
    static inline constexpr void gotLinkStats() {
    }
    static inline constexpr void gotChannels() {
    }
    static inline constexpr void forwardPacket(const auto data, const uint16_t length) {
        relays::forwardPacket(data, length);
        auxes::forwardPacket(data, length);
    }
    static inline constexpr void ratePeriodic() {
    }
    static inline constexpr void updateName(name_t& n) {
        strncpy(&n[0], title, n.size());
        auto r = std::to_chars(std::begin(n) + strlen(title), std::end(n), eeprom.address);
        *r.ptr++ = '\0';
    }
    static inline void update() {
        updateName(mName);
        updateCalib(mCalTexts);
    }
    static inline void save() {
        if (auto [ok, err] = storage::save(); ok) {
            IO::outl<debug>("# EEPROM OK");
        }
        else {
            IO::outl<debug>("# EEPROM NOK: ", err);
        }
    }
    static inline void setParameterValue(const uint8_t index, const auto data, const uint8_t paylength) {
        IO::outl<debug>("# SetPV i: ", index, " size: ", params.size());
        if (RC::Protokoll::Crsf::V4::Util::setParameter(params, index, data, paylength)) {
            save();
        }
        update();
    }
    static inline Param_t parameter(const uint8_t index) {
        if constexpr(!std::is_void_v<watchdog>) {
            makeWdgString();
        }
        if (index < params.size()) {
            return params[index];
        }
        return {};
    }
    static inline bool isCommand(const uint8_t index) {
        if (index < params.size()) {
            return params[index].type == PType::Command;
        }
        return false;
    }
    static inline std::array<char, 16> mWdgString = {};
    static inline std::array<char, 48> mResetFlagsString = {};

    static inline void makeWdgString()
        requires(!std::is_void_v<watchdog>)
    {
        etl::BufferWriter writer{mWdgString};
#ifdef USE_WATCHDOG_TEST
        writer.append(watchdog::testCount());
#else
        writer.append(watchdog::pinResets());
#endif
        writer.append(':');
        writer.append(watchdog::wdgResets());
        if (!writer.finish()) {
            IO::outl<debug>("# Reset count formatting failed");
        }

        const uint32_t flags = watchdog::resetFlags();
        etl::BufferWriter flagWriter{mResetFlagsString};
        bool any = false;
        const auto appendFlag = [&](const uint32_t mask, const char* text) {
            if (flags & mask) {
                if (any) {
                    flagWriter.append('+');
                }
                flagWriter.append(text);
                any = true;
            }
        };
        appendFlag(RCC_CSR_PWRRSTF, "PWR");
        appendFlag(RCC_CSR_PINRSTF, "PIN");
        appendFlag(RCC_CSR_IWDGRSTF, "IWDG");
        appendFlag(RCC_CSR_WWDGRSTF, "WWDG");
        appendFlag(RCC_CSR_SFTRSTF, "SW");
        appendFlag(RCC_CSR_OBLRSTF, "OBL");
        appendFlag(RCC_CSR_LPWRRSTF, "LPWR");
        if (!any) {
            flagWriter.append("Unknown");
        }
        if (!flagWriter.finish()) {
            IO::outl<debug>("# Reset flags formatting failed");
        }
    }

    static inline const char* name() {
        return &mName[0];
    }
    static inline uint32_t serialNumber() {
        return mSerialNumber;
    }
    static inline uint32_t hwVersion() {
        return mHWVersion;
    }
    static inline uint32_t swVersion() {
        return mSWVersion;
    }
    static inline uint8_t numberOfParameters() {
        return params.size() - 1;
    }
    // refactor to own class
    static inline void command(const auto& data, const uint8_t paylength) {
        // const uint8_t destAddress = data[3];
        const uint8_t srcAddress = data[4];
        const uint8_t realm = data[5];
        const uint8_t cmd = data[6];
        if (srcAddress == (uint8_t)RC::Protokoll::Crsf::V4::Address::Handset) {
            if (realm == (uint8_t)RC::Protokoll::Crsf::V4::CommandType::Schottel) {
                // if (eeprom.address == destAddress) {
                    if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SchottelCommand::Reset) {
                        // IO::outl<debug>("# Cmd Reset: ", destAddress);
                        servos::zero();
                    // }
                }
            }
            else if (realm == (uint8_t)RC::Protokoll::Crsf::V4::CommandType::Switch) {
                if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set) {
                    const uint8_t swAddress = data[7];
                    const uint16_t sw = data[8];
                    if (eeprom.switchAddress == swAddress) {
                        IO::outl<debug>("# Switch set address: ", swAddress, " v: ", sw);
                        for(uint8_t i = 0; i < 8; ++i) {
                            const uint8_t s = (sw >> i) & 0b01;
                            mpx1::set(i, s);
							mpx2::set(i, s);
                            sumdv3::setSwitch(i, s);
                        }
                    }
                }
                else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set4M) {
                    if (paylength < 7) {
                        return;
                    }
                    const uint8_t count = data[7];
                    const uint16_t requiredLength = 7u + 3u * uint16_t(count);
                    if (paylength < requiredLength) {
                        return;
                    }
                    for(uint8_t i = 0; i < count; ++i) {
                        const uint8_t swAddress = data[8 + 3 * i];
                        const uint16_t sw = (data[9 + 3 * i] << 8) + data[10 + 3 * i];
                        IO::outl<debug>("# Switch set4M: ", i, " adr: ", swAddress);
                        if (eeprom.switchAddressContiguous == 0) {
                            if (eeprom.switchAddress == swAddress) {
                                IO::outl<debug>("# Switch set4M adr: ", swAddress, " v: ", sw);
                                for(uint8_t k = 0; k < 8; ++k) {
                                    const uint8_t s = (sw >> (2 * k)) & 0b11;
                                    mpx1::set(k, s);
									mpx2::set(k, s);
                                    sumdv3::setSwitch(k, s);
                                }
                            }
                        }
                        else {
                            const uint8_t minAdr = eeprom.switchAddress;
                            const uint8_t maxAdr = eeprom.switchAddress + 7;
                            const uint8_t minLedAddress = eeprom.switchAddress + 8;
                            const uint8_t maxLedAddress = eeprom.switchAddress + 8 + 7;
                            if ((swAddress >= minAdr) && (swAddress <= maxAdr)) {
                                IO::outl<debug>("# Switch set4M adr: ", swAddress, " v: ", sw);
                                const uint8_t swGroup = swAddress - minAdr;
                                for(uint8_t k = 0; k < 8; ++k) {
                                    const uint8_t n = swGroup * 8 + k;
                                    const uint8_t s = (sw >> (2 * k)) & 0b11;
                                    mpx1::set(n, s);
									mpx2::set(n, s);
                                    sumdv3::setSwitch(n, s);
                                }
                            }
                            else if ((swAddress >= minLedAddress) && (swAddress <= maxLedAddress)) {
                                IO::outl<debug>("# Switch set4M adr: ", swAddress, " v: ", sw);
                                const uint8_t swGroup = swAddress - minLedAddress;
                                for(uint8_t k = 0; k < 8; ++k) {
                                    const uint8_t n = swGroup * 8 + k;
                                    const uint8_t s = (sw >> (2 * k)) & 0b11;
                                    ws2812b_1::on(n, s);
									ws2812b_2::on(n, s);
                                }
                            }
                        }
                    }
                }
                else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set4) {
                    const uint8_t minLedAddress = eeprom.switchAddress + 8;
                    const uint8_t swAddress = data[7];
                    const uint16_t sw = (data[8] << 8) + data[9];
                    if (eeprom.switchAddress == swAddress) {
                        IO::outl<debug>("# Switch set4 address: ", swAddress, " v: ", sw);
                        for(uint8_t i = 0; i < 8; ++i) {
                            const uint8_t s = (sw >> (2 * i)) & 0b11;
                            mpx1::set(i, s);
							mpx2::set(i, s);
                            sumdv3::setSwitch(i, s);
                        }
                    }
                    else if (minLedAddress == swAddress) {
                        IO::outl<debug>("# Switch set4 address: ", swAddress, " v: ", sw);
                        for(uint8_t i = 0; i < 8; ++i) {
                            const uint8_t s = (sw >> (2 * i)) & 0b11;
                            ws2812b_1::on(i, s);
							ws2812b_2::on(i, s);
                        }
                    }
                }
                else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set64) {
                    const uint8_t swAddress = data[7];
                    const uint8_t swGroup = (data[8] & 0x07);
                    // const uint16_t sw = (data[8] << 8) + data[9];
                    // todo: 2bit state
                    const uint8_t swSwitches = data[9];
                    if (eeprom.switchAddress == swAddress) {
                        IO::outl<debug>("# Switch set64 address: ", swAddress, " v: ", swSwitches, " g: ", swGroup);
                        for(uint8_t i = 0; i < 8; ++i) {
                            const uint8_t n = swGroup * 8 + i;
                            const uint8_t s = (swSwitches >> i) & 0b01;
                            mpx1::set(n, s);
							mpx2::set(n, s);
                            sumdv3::setSwitch(n, s);
                        }
                    }
                }
                else if (cmd == 0x0a) { // setRGB
                    if (paylength < 8) {
                        return;
                    }
                    const uint8_t count = data[8];
                    const uint16_t requiredLength = 8u + 2u * uint16_t(count);
                    if ((count > 8) || (paylength < requiredLength)) {
                        return;
                    }
                    const uint8_t minLedAddress = eeprom.switchAddress + 8;
                    const uint8_t maxLedAddress = eeprom.switchAddress + 8 + 7;
                    const uint8_t swAddress = data[7];
                    if ((swAddress >= minLedAddress) && (swAddress <= maxLedAddress)) {
                        IO::outl<debug>("# Switch setRGB address: ", swAddress);
                        const uint8_t swGroup = (swAddress - minLedAddress) & 0x07;;
                        for(uint8_t i = 0; i < count; ++i) {
                            const uint8_t out = (data[9 + 2 * i] >> 4) & 0x07;
                            const uint8_t r = ((data[9 + 2 * i]) & 0x0f) << 4;
                            const uint8_t g = ((data[10 + 2 * i] >> 4) & 0x0f) << 4;
                            const uint8_t b = ((data[10 + 2 * i]) & 0x0f) << 4;
                            ws2812b_1::setColor(swGroup * 8 + out, typename ws2812b_1::ColorRGB{r, g, b});
							ws2812b_2::setColor(swGroup * 8 + out, typename ws2812b_2::ColorRGB{r, g, b});
                        }
                    }
                }
                else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::RequestDeviceInfo) {
                    const uint8_t swAddress = data[7];
                    if (eeprom.switchAddress == swAddress) {
                        IO::outl<debug>("# Cmd ReqDevInfo adr: ", swAddress);
                        messageBuffer::create_back((uint8_t)RC::Protokoll::Crsf::V4::Type::ArduPilot, [&](auto& d){
                            d.push_back(RC::Protokoll::Crsf::V4::Address::Handset);
                            d.push_back((uint8_t)eeprom.address);
                            d.push_back(RC::Protokoll::Crsf::V4::ArduPilotTunnel::Switch::AppId);
                            d.push_back((uint8_t)eeprom.switchAddress);
                            d.push_back(RC::Protokoll::Crsf::V4::ArduPilotTunnel::Switch::Type::DeviceInfo);

                            d.push_back(uuid);
                            d.push_back(eeprom.config_counter);

                            d.push_back(RC::Protokoll::Crsf::V4::SwitchCommand::Set4); // use this protocol as set protocol
                            d.push_back(uint8_t{HW_VERSION});
                            d.push_back(uint8_t{SW_VERSION});
                        });
                    }
                }
                else if (cmd == (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::RequestConfigItem) {
                    if (paylength < 8) {
                        return;
                    }
                    const uint8_t swAddress = data[7];
                    const uint8_t item = data[8];
                    if ((eeprom.switchAddress != swAddress) || (item >= eeprom.switches.size())) {
                        return;
                    }
                    IO::outl<debug>("# Cmd Req: ", item, " adr: ", swAddress, " name: ", eeprom.switches[item].name);
                    messageBuffer::create_back((uint8_t)RC::Protokoll::Crsf::V4::Type::ArduPilot, [&](auto& d){
                        d.push_back(RC::Protokoll::Crsf::V4::Address::Handset);
                        d.push_back((uint8_t)eeprom.address);
                        d.push_back(RC::Protokoll::Crsf::V4::ArduPilotTunnel::Switch::AppId);
                        d.push_back((uint8_t)eeprom.switchAddress);
                        d.push_back(RC::Protokoll::Crsf::V4::ArduPilotTunnel::Switch::Type::ConfigItem);
                        d.push_back(item);
                        etl::push_back_ntbs(&eeprom.switches[item].name[0], d);
                        d.push_back(eeprom.switches[item].ls);
                        d.push_back(eeprom.switches[item].type);
                    });
                }
            }
        }
    }
    static inline void callbacks(const bool eepromMode = false) {
        const bool prevMode = mEepromMode;
        mEepromMode = eepromMode;
#ifdef WAVESHARE_V4
        mSchottelMappingEdit = eeprom.schottelServoMapping;
#endif
        for(const auto& p: params) {
            if (p.type != PType::Command) {
                if (p.cb) {
                    p.cb(p.value());
                }
            }
        }
        mEepromMode = prevMode;
#ifdef WAVESHARE_V4
        applyAllWaveShareSettings();
#endif
    }
    static inline void serialize(const uint8_t index, auto& buffer, const RC::Protokoll::Crsf::V4::Lua::CmdStep step = RC::Protokoll::Crsf::V4::Lua::CmdStep::Idle) {
        if constexpr(!std::is_void_v<watchdog>) {
            makeWdgString();
        }
        params[index].serialize(buffer, params, step, index);
    }
    static inline void setI2CDev(const uint8_t dev, const uint8_t adr) {
        if (dev < mI2CDevs.size()) {
            auto r = std::to_chars(std::begin(mI2CDevs[dev]), std::end(mI2CDevs[dev]), adr);
            *r.ptr = '\0';
        }
    }
#ifdef WAVESHARE_V4
    template<typename S, auto L>
    static inline void formatServoString(const uint8_t i, std::array<char, L>& dst){
        using srv = S;
        const auto hw = srv::hwVersion(i);
        const auto fw = srv::fwVersion(i);
        etl::BufferWriter writer{dst};
        writer.append("Id: ");
        writer.append(srv::servoIds()[i]);
        writer.append(": Hw: ");
        writer.append(hw.first);
        writer.append('.');
        writer.append(hw.second);
        writer.append(": Fw: ");
        writer.append(fw.first);
        writer.append('.');
        writer.append(fw.second);
        if (!writer.finish()) {
            IO::outl<debug>("# Servo info formatting failed: ", i);
        }
    }
    template<auto S>
    static inline void makeServoStrings() {
        static_assert(S < mServos.size());
        using srv = std::conditional_t<(S == 0), waveshare_1, waveshare_2>;
        IO::outl<debug>("# makeServoStrings: ", srv::servoIds().size());
        for(auto& s: mServos[S]) {
            std::strcpy(&s[0], "---");
        }
        if (srv::servoIds().size() > mServos[S].size()) {
            IO::outl<debug>("# Servo display limited to ", mServos[S].size(), " of ", srv::servoIds().size());
        }
        for(uint8_t i = 0; (i < srv::servoIds().size()) && (i < mServos[S].size()); ++i) {
            IO::outl<debug>("# id: ", srv::servoIds()[i], " HW: ", srv::hwVersion(i).first, ":", srv::hwVersion(i).second);
            formatServoString<srv>(i, mServos[S][i]);
        }
    }    
#endif
private:
#ifdef WAVESHARE_V4
    static inline std::array<EEProm::Pair, 2> mSchottelMappingEdit{{{0, 0}, {1, 0}}};
    static inline std::array<char, 32> mSchottelMappingStatus{"OK"};
    static inline bool setSchottelMapping() {
        if (!SchottelMapping::valid(mSchottelMappingEdit)) {
            mSchottelMappingEdit = eeprom.schottelServoMapping;
            strcpy(mSchottelMappingStatus.data(), "Servo already assigned");
            IO::outl<debug>("# Schottel mapping rejected: duplicate or invalid target");
            return false;
        }
        eeprom.schottelServoMapping = mSchottelMappingEdit;
        strcpy(mSchottelMappingStatus.data(), "OK");
        return true;
    }
    static inline store_t mWaveSharePort = 0;
    static inline store_t mWaveShareServo = 0;
    static inline uint8_t mWaveShareTorqueParameter = 0;
    static inline uint8_t mWaveShareSpeedParameter = 0;
    static inline uint8_t mWaveShareGearParameter = 0;
    static inline uint8_t mWaveShareModeParameter = 0;

    static inline void bindWaveShareSettings(auto& parameterList) {
        auto& setting = eeprom.servoSettings[mWaveSharePort][mWaveShareServo];
        parameterList[mWaveShareTorqueParameter].value_ptr = &setting.torqueLimit;
        parameterList[mWaveShareSpeedParameter].value_ptr = &setting.speed;
        parameterList[mWaveShareGearParameter].value_ptr = &setting.gear;
        parameterList[mWaveShareModeParameter].value_ptr = &setting.mode;
    }
    static inline bool selectWaveSharePort(const store_t value) {
        mWaveSharePort = value;
        bindWaveShareSettings(params);
        return false;
    }
    static inline bool selectWaveShareServo(const store_t value) {
        mWaveShareServo = value;
        bindWaveShareSettings(params);
        return false;
    }
    static inline bool setWaveShareTorque(const store_t value) {
        const uint8_t servo = mWaveShareServo;
        if (mWaveSharePort == 0) {
            waveshare_1::torque(servo, 10 * value);
        }
        else {
            waveshare_2::torque(servo, 10 * value);
        }
        return true;
    }
    static inline bool setWaveShareSpeed(const store_t value) {
        const uint8_t servo = mWaveShareServo;
        if (mWaveSharePort == 0) {
            waveshare_1::speed(servo, 34 * value);
        }
        else {
            waveshare_2::speed(servo, 34 * value);
        }
        return true;
    }
    static inline bool setWaveShareGear(const store_t value) {
        const uint8_t servo = mWaveShareServo;
        if (mWaveSharePort == 0) {
            waveshare_1::gear(servo, value);
        }
        else {
            waveshare_2::gear(servo, value);
        }
        return true;
    }
    static inline bool setWaveShareMode(const store_t value) {
        const uint8_t servo = mWaveShareServo;
        if (mWaveSharePort == 0) {
            waveshare_1::enable(servo, value == 0);
        }
        else {
            waveshare_2::enable(servo, value == 0);
        }
        return true;
    }
    static inline void applyWaveShareSettings(const uint8_t port, const uint8_t servo, const auto& setting) {
        const uint16_t torque = 10 * setting.torqueLimit;
        const uint16_t speed = 34 * setting.speed;
        if (port == 0) {
            waveshare_1::torque(servo, torque);
            waveshare_1::speed(servo, speed);
            waveshare_1::gear(servo, setting.gear);
            waveshare_1::enable(servo, setting.mode == 0);
        }
        else {
            waveshare_2::torque(servo, torque);
            waveshare_2::speed(servo, speed);
            waveshare_2::gear(servo, setting.gear);
            waveshare_2::enable(servo, setting.mode == 0);
        }
    }
    static inline void applyAllWaveShareSettings() {
        for(uint8_t port = 0; port < eeprom.servoSettings.size(); ++port) {
            for(uint8_t servo = 0; servo < eeprom.servoSettings[port].size(); ++servo) {
                applyWaveShareSettings(port, servo, eeprom.servoSettings[port][servo]);
            }
        }
    }
#endif
    static inline constexpr std::array<const char*, 5> mWinchStepTexts {
        "Idle",
        "Set control to neutral",
        "Move low (or high)",
        "Move high (or low to finish)",
        "To finish move control to low again (or cancel)"
    };
    static inline constexpr std::array<const char*, 4> mWinchTexts {
        "Set Servo Id",
        "Be sure winch is free to run ...",
        mWinchStepTexts[0],
        "Finished"
    };
    static inline uint8_t mWinchCommand = 0;
    static inline uint16_t mWinchId = 0;
    template<auto S>
    static inline bool winchCb(const uint8_t v) {
        using srv = std::conditional_t<(S == 0), ws_stated_1, ws_stated_2>;
        const RC::Protokoll::Crsf::V4::Lua::CmdStep step{v};
        bool res = false;
        switch(step) {
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Click:
            params[mWinchCommand].options = mWinchTexts[1];
            res = true;
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Confirmed:
            params[mWinchCommand].options = mWinchTexts[2];
            srv::reset(mWinchId);
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Cancel:
            params[mWinchCommand].options = mWinchTexts[3];
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Query:
            params[mWinchCommand].options = mWinchStepTexts[srv::state()];
            res = !srv::isFinished();
            break;
        default:
            break;
        }
        IO::outl<debug>("# winch v: ", v, " r: ", (uint8_t)res);
        return res;
    }

    static inline constexpr std::array<const char*, 4> mSetIdTexts {
        "Set Servo Id",
        "Be sure to connect only one servo ...",
        "Set ...",
        "Finished"
    };
    static inline uint8_t mSetIdCommand = 0;
    static inline uint16_t mIdToBeSet = 1;
    template<auto S>
    static inline bool setIdCb(const uint8_t v) {
        using srv = std::conditional_t<(S == 0), waveshare_1, waveshare_2>;
        const RC::Protokoll::Crsf::V4::Lua::CmdStep step{v};
        bool res = false;
        switch(step) {
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Click:
            params[mSetIdCommand].options = mSetIdTexts[1];
            res = true;
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Confirmed:
            params[mSetIdCommand].options = mSetIdTexts[2];
            srv::setId(mIdToBeSet);
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Cancel:
            params[mSetIdCommand].options = mSetIdTexts[3];
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Query:
            params[mSetIdCommand].options = mSetIdTexts[2];
            res = false;
            break;
        default:
            break;
        }
        IO::outl<debug>("# setId v: ", v, " r: ", (uint8_t)res);
        return res;
    }
    static inline constexpr std::array<const char*, 4> mPingTexts {
        "Ping Servo Bus",
        "Start now?",
        "Pinging ...",
        "Finished pinging"
    };
    static inline std::array<uint8_t, 2> mPingCommand{};
    template<auto S>    
    static inline bool pingCb(const uint8_t v) {
        using srv = std::conditional_t<(S == 0), waveshare_1, waveshare_2>;
        const RC::Protokoll::Crsf::V4::Lua::CmdStep step{v};
        bool res = false;
        switch(step) {
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Idle:
            params[mPingCommand[S]].options = mPingTexts[0];
            res = true;
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Click:
            params[mPingCommand[S]].options = mPingTexts[1];
            res = true;
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Confirmed:
            params[mPingCommand[S]].options = mPingTexts[2];
            srv::startPing();
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Cancel:
            params[mPingCommand[S]].options = mPingTexts[3];
            srv::stopPing();
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Query:
            res = srv::isPinging();
            if (res) {
                params[mPingCommand[S]].options = mPingTexts[2];
            }
            else {
                params[mPingCommand[S]].options = mPingTexts[3];
            }
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Is_Immediate:
            res = false;
            break;
        default:
            break;
        }
        IO::outl<debug>("# ping v: ", v, " r: ", (uint8_t)res);
        return res;
    }
    using srv_strings_t = std::array<std::array<std::array<char, 34>, 8>, 2>;
    static inline auto mServos = []{
        srv_strings_t ss;
        for(auto& s : ss) {
            for(auto& d : s) {
                strcpy(&d[0], "---");
            }
        }
        return ss;
    }();
    static inline name_t mName = []{
        name_t name{};
        updateName(name);
        return name;
    }();

    static inline bool mEepromMode = false;
    static inline constexpr uint32_t mSerialNumber{1234};
    static inline constexpr uint32_t mHWVersion{HW_VERSION};
    static inline constexpr uint32_t mSWVersion{SW_VERSION};
    static inline constexpr auto mVersionString = [](){
        std::array<char, 16> s{};
        auto [ptr, e] = std::to_chars(std::begin(s), std::end(s), mHWVersion);
        *ptr++ = ':';
        auto r = std::to_chars(ptr, std::end(s), mSWVersion);
        *r.ptr = '\0';
        return s;
    }();
    template<typename T>
    static inline constexpr uint8_t addParent(auto& c, const RC::Protokoll::Crsf::V4::Parameter<T>& p) {
        c.push_back(p);
        return c.size() - 1;
    }
    template<typename T>
    static inline constexpr void addNode(auto& c, const RC::Protokoll::Crsf::V4::Parameter<T>& p) {
        c.push_back(p);
    }
    static inline constexpr const char* const setServoZeroPosText = "Zeroing";
    static inline bool setZeroPosition(const uint16_t) {
        return true;
    }
    static inline constexpr std::array<const char*, 6> mCompassCalibTexts {
        "Calibrate",
        "Start ...",
        "Calib: move all axes ...",
        "Finished calibrating"
    };

    // Step         Result(bool)    Next-Step       Action
    // Click        false           Executing       start task
    //              true            AskConfirm
    // Confirmed    false           Executing       start task
    // Cancel       false                           cancel task
    // Update       false           Idle
    //              true            Executing

    static inline bool compassCalibCb(const uint8_t v) {
        IO::outl<debug>("# compassCalibCb v: ", v);
        const RC::Protokoll::Crsf::V4::Lua::CmdStep step{v};
        bool res = false;
        switch(step) {
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Click:
            params[mCompassCalibCommand].options = mCompassCalibTexts[1];
            res = true;
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Confirmed:
            params[mCompassCalibCommand].options = mCompassCalibTexts[2];
            compass::startCalibrate();
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Cancel:
            params[mCompassCalibCommand].options = mCompassCalibTexts[3];
            compass::stopCalibrate();
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Query:
            params[mCompassCalibCommand].options = mCompassCalibTexts[2];
            res = compass::isCalibrating();
            break;
        default:
            break;
        }
        return res;
    }
    static inline std::array<uint8_t, 2> mServoCalibCommand = {};
    static inline uint8_t mServoAddressCommand = 0;
    static inline uint8_t mCompassCalibCommand = 0;
    static inline uint8_t mESCape321Folder{};
    static inline uint8_t mESCape321End{};
    static inline uint8_t mESCape322Folder{};
    static inline uint8_t mESCape322End{};

    static inline constexpr std::array<const char*, 6> mServoAddressTexts {
        "Set Address",
        "Start ...",
        "... End"
    };
    static inline bool setServoAdrCb(const uint8_t) {
        return false;
    }

    static inline constexpr std::array<const char*, 6> mServoCalibTexts {
        "Servo Calibrartion",
        "Start ...",
        "Calibrating ...",
        "... End",
        "Calibration failed"
    };
    template<auto N>
    static inline bool servoCalibCb(const uint8_t v) {
        IO::outl<debug>("# servoCalib v: ", v);
        using fbs = Meta::nth_element<N, fbservos>;
        const RC::Protokoll::Crsf::V4::Lua::CmdStep step{v};
        bool res = false;
        switch(step) {
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Click:
            params[mServoCalibCommand[N]].options = mServoCalibTexts[1];
            res = true;
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Confirmed:
            params[mServoCalibCommand[N]].options = mServoCalibTexts[2];
            fbs::startCalibrate();
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Cancel:
            params[mServoCalibCommand[N]].options = mServoCalibTexts[3];
            fbs::stopCalibrate();
            break;
        case RC::Protokoll::Crsf::V4::Lua::CmdStep::Query:
            res = fbs::isCalibrating();
            params[mServoCalibCommand[N]].options = mServoCalibTexts[fbs::calibrationFailed() ? 4 : (res ? 2 : 3)];
            break;
        default:
            break;
        }
        return res;
    }

    using i2c_strings_t = std::array<std::array<char, 16>, 8>;
    static inline auto mI2CDevs = []{
        i2c_strings_t s;
        for(auto& d : s) {
            strcpy(&d[0], "---");
        }
        return s;
    }();

    using cal_strings_t = std::array<std::array<char, 64>, 3>;
    static inline constexpr void updateCalib(cal_strings_t& t) {
        for(uint8_t i = 0; ((i < t.size()) && (i < eeprom.compass_calib.size())); ++i) {
            etl::BufferWriter writer{t[i]};
            writer.append("[m: ");
            writer.append(eeprom.compass_calib[i].mean);
            writer.append(", s: ");
            writer.append(eeprom.compass_calib[i].d);
            writer.append(']');
            if (!writer.finish()) {
                IO::outl<debug>("# Compass info formatting failed: ", i);
            }
        }
    }
    static inline auto mCalTexts = []{
        cal_strings_t s;
        updateCalib(s);
        return s;
    }();

    static inline void btBaudrate(const store_t v) {
        switch(v) {
        case 0:
            bluetooth::baud(9600);
            break;
        case 1:
            bluetooth::baud(57600);
            break;
        case 2:
            bluetooth::baud(115200);
            break;
        default:
            bluetooth::baud(9600);
            break;
        }
    }

    static inline std::array<char, 16> mDeadLowString{'a'};

    static inline void hide(const uint8_t n, const bool b) {
        params[n].hide(b);
    }
    static inline void hide(const uint8_t start, const uint8_t end, const bool b) {
        for(uint8_t i = start; i <= end; ++i) {
            hide(i, b);
        }
    }
    struct ParameterCounter {
        constexpr void push_back(const Param_t&) {
            ++mSize;
        }
        constexpr uint16_t size() const {
            return mSize;
        }
    private:
        uint16_t mSize{};
    };
    
    template<uint8_t index>
    static inline constexpr void addFbServo(auto& p, const uint8_t parent, const char* const name) {
        constexpr bool countOnly = std::is_same_v<std::remove_cvref_t<decltype(p)>, ParameterCounter>;
        using fbs = Meta::nth_element<index, fbservos>;
        const uint8_t parent2 = addParent(p, Param_t{parent, PType::Folder, name});
        addNode(p, Param_t{parent2, PType::Sel,  "CalibOnStart", "Off;On",  &eeprom.fbservos[index].calibOnStart, 0, 1, [](const store_t v){fbs::calibOnStart(v == 1); return true;}});
        addNode(p, Param_t{parent2, PType::Sel,  "Comp. DeadBand", "Off;On",  &eeprom.fbservos[index].compensateDeadband, 0, 1, [](const store_t v){fbs::useDead(v == 1); return true;}});
        addNode(p, Param_t{parent2, PType::Sel,  "Dynamic", "Off;On",  &eeprom.fbservos[index].dynamic, 0, 1, [](const store_t v){fbs::useDynamicRange(v == 1); return true;}});
        addNode(p, Param_t{parent2, PType::U16,  "DeadMin", nullptr,  &eeprom.fbservos[index].deadMin, 700, 992, [](const store_t v){fbs::deadMin(v); return true;}});
        addNode(p, Param_t{parent2, PType::U16,  "DeadMax", nullptr,  &eeprom.fbservos[index].deadMax, 992, 1100, [](const store_t v){fbs::deadMax(v); return true;}});
        addNode(p, Param_t{parent2, PType::U16,  "FbMin", nullptr,  &eeprom.fbservos[index].fbMin, 0, 500, [](const store_t v){fbs::fbMin(v); return true;}});
        addNode(p, Param_t{parent2, PType::U16,  "FbMax", nullptr,  &eeprom.fbservos[index].fbMax, 3500, 4095, [](const store_t v){fbs::fbMax(v); return true;}});
        addNode(p, Param_t{parent2, PType::U16,  "PID Gain", nullptr,  &eeprom.fbservos[index].gain, 1, 100, [](const store_t v){fbs::PID_gain(v); return true;}});
        addNode(p, Param_t{parent2, PType::U16,  "PID Kp", nullptr,  &eeprom.fbservos[index].kp, 0, 1000, [](const store_t v){fbs::PID_kp(v); return true;}});
        addNode(p, Param_t{parent2, PType::U16,  "PID Ki", nullptr,  &eeprom.fbservos[index].ki, 0, 1000, [](const store_t v){fbs::PID_ki(v); return true;}});
        addNode(p, Param_t{parent2, PType::U16,  "PID Kd", nullptr,  &eeprom.fbservos[index].kd, 0, 1000, [](const store_t v){fbs::PID_kd(v); return true;}});

        addNode(p, Param_t{parent2, PType::Command, "Calibrate", mServoCalibTexts[0], nullptr, 
                           // 10, // timeout = 10 * 100ms 
                           250, // timeout = 250ms
                           0, [](const store_t v){
                               return servoCalibCb<index>(v);
                           }
                });
        if constexpr (!countOnly) {
            mServoCalibCommand[index] = p.size() - 1;
        }
    }    
    
    template<typename Esc>
    static inline constexpr void addEscParameters(auto& p, const uint8_t parent) {
        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(p)>, ParameterCounter>) {
            for (std::size_t i = 0; i < Esc::params().size(); ++i) {
                addNode(p, Param_t{});
            }
        }
        else {
            static constexpr auto callbacks = []<std::size_t... II>(std::index_sequence<II...>) {
                return std::array{+[](const store_t v) {
                    Esc::setParam(II, v);
                    return false;
                }...};
            }(std::make_index_sequence<Esc::params().size()>{});
            for (std::size_t i = 0; i < Esc::params().size(); ++i) {
                auto& param = Esc::params()[i];
                addNode(p, Param_t{parent, PType::U16, param.name, nullptr, &param.value,
                                  param.min, param.max, callbacks[i]});
            }
        }
    }

    static inline constexpr void fillParameters(auto& p) {
        constexpr bool countOnly = std::is_same_v<std::remove_cvref_t<decltype(p)>, ParameterCounter>;
        addNode(p, Param_t{0, PType::Folder, ""});
        addNode(p, Param_t{0, PType::Info, "Version(HW/SW)", &mVersionString[0]});
#ifdef USE_WATCHDOG_TEST
        addNode(p, Param_t{0, PType::Info, "Test/IWDG", &mWdgString[0]});
#else
        addNode(p, Param_t{0, PType::Info, "Reset PIN/IWDG", &mWdgString[0]});
#endif
        addNode(p, Param_t{0, PType::Info, "Last reset flags", &mResetFlagsString[0]});
        addNode(p, Param_t{0, PType::Sel,  "Mode", "Dual-Schottel-Controller;Cruise-Controller;EByte-Relay-Mode", &eeprom.mode, 0, 2, [](const store_t v){
                               if (v == 2) {
                                   // set all to none
                                   eeprom.out_mode_srv[0] = 5;
                                   eeprom.out_mode_srv[1] = 4;
                                   eeprom.out_mode_esc[0] = 4;
                                   eeprom.out_mode_esc[1] = 4;
                                   eeprom.tlm_mode_esc[0] = 4;
                                   eeprom.tlm_mode_esc[1] = 2;
                               }
                               return true;
                           }});
        uint8_t parent = addParent(p, Param_t{0, PType::Folder, "Channels"});
        addNode(p, Param_t{.parent = parent, .type = PType::Sel, .name = "Stream", .options = "Main/CRSF;Alternative/Relay;SBus/Aux;Bluetooth", .value_ptr = &eeprom.input_stream, .max = 3, .cb = [](const store_t s){mapper::stream(s); return true;}});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "Schottel 1: f/b", .value_ptr = &eeprom.channels[0].first, .max = 15, .cb = [](const store_t){return true;}});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "Schottel 1: l/r", .value_ptr = &eeprom.channels[0].second, .max = 15, .cb = [](const store_t){return true;}});
        addNode(p, Param_t{parent, PType::U8, "Schottel 2: f/b", nullptr, &eeprom.channels[1].first, 0, 15, [](const store_t){return true;}});
        addNode(p, Param_t{parent, PType::U8, "Schottel 2: l/r", nullptr, &eeprom.channels[1].second, 0, 15, [](const store_t){return true;}});

        parent = addParent(p, Param_t{0, PType::Folder, "Outputs"});
        addNode(p, Param_t{parent, PType::Sel, "Srv1 Out", "PWM/Analog;PWM/PWM;Serial/WaveShare;PWM/None;S.Port-Master/None;MultiSwitch-Graupner-A;WS2812B;None", &eeprom.out_mode_srv[0], 0, 7, [](const store_t s){servos::template servo<0>(s); return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Srv1 Fb", "Analog;PWM;WaveShare;None;None;None;None;None", &eeprom.out_mode_srv[0], 0, 7});
#ifdef ESCAPE32_ASCII
        addNode(p, Param_t{parent, PType::Sel, "Esc1 Out", "PWM/-;ESCape32/Serial;ESCape32/Ascii;VEsc/Serial;SBus;None", &eeprom.out_mode_esc[0], 0, 5, [](const store_t s){escs::template esc<0>(s); if (s == 2) {hide(mESCape321Folder, mESCape321End, false);} else {hide(mESCape321Folder, mESCape321End, true);} return true;}});
#else
        addNode(p, Param_t{parent, PType::Sel, "Esc1 Out", "PWM/-;ESCape32/Serial;ESCape32/Ascii;VEsc/Serial;SBus;None", &eeprom.out_mode_esc[0], 0, 5, [](const store_t s){escs::template esc<0>(s); return true;}});
#endif
#ifdef SERIAL_DEBUG
        addNode(p, Param_t{parent, PType::Sel, "Esc1 Tlm", "Debug;S.Port;VEsc/Bidirectional;None", &eeprom.tlm_mode_esc[0], 0, 3, [](const store_t){return true;}});
#else
        addNode(p, Param_t{parent, PType::Sel, "Esc1 Tlm", "S.Port;VEsc/Bidirectional;None", &eeprom.tlm_mode_esc[0], 0, 2, [](const store_t){return true;}});
#endif

        addNode(p, Param_t{parent, PType::Sel, "Esc1 Slaves (Tlm1,Fb1)", "Off;On", &eeprom.esc_slave[0], 0, 1, [](const store_t v){if (v == 0) {esc1_slave::reset();} else {esc1_slave::init();} return true;}});

        addNode(p, Param_t{parent, PType::Sel, "Srv2 Out", "PWM/Analog;PWM/PWM;Serial/WaveShare;PWM/None;S.Port-Master/None;MultiSwitch-Graupner-A;WS2812B;None", &eeprom.out_mode_srv[1], 0, 7, [](const store_t s){servos::template servo<1>(s); return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Srv2 Fb", "Analog;PWM;WaveShare;None;None;None;None;None", &eeprom.out_mode_srv[1], 0, 7});
#ifdef ESCAPE32_ASCII
        addNode(p, Param_t{parent, PType::Sel, "Esc2 Out", "PWM/-;ESCape32/Serial;ESCape32/Ascii;VEsc/Serial;SBus;None;Bluetooth", &eeprom.out_mode_esc[1], 0, 6, [](const store_t s){escs::template esc<1>(s); if (s == 2) {hide(mESCape322Folder, false);} return true;}});
#else
        addNode(p, Param_t{parent, PType::Sel, "Esc2 Out", "PWM/-;ESCape32/Serial;ESCape32/Ascii;VEsc/Serial;SBus;None;Bluetooth", &eeprom.out_mode_esc[1], 0, 6, [](const store_t s){escs::template esc<1>(s); return true;}});
#endif
        addNode(p, Param_t{parent, PType::Sel, "Esc2 Tlm", "S.Port;VEsc/Bidirectional", &eeprom.tlm_mode_esc[1], 0, 2, [](const store_t){return true;}});

        addNode(p, Param_t{parent, PType::Sel, "Esc2 Slaves (Tlm2,Fb2)", "Off;On", &eeprom.esc_slave[1], 0, 1, [](const store_t v){if (v == 0) {esc2_slave::reset();} else {esc2_slave::init();} return true;}});

        parent = addParent(p, Param_t{0, PType::Folder, "Settings"});
#ifdef WAVESHARE_V4
        const uint8_t mappingParent = addParent(p, Param_t{parent, PType::Folder, "Schottel Servo Mapping"});
        addNode(p, Param_t{mappingParent, PType::Sel, "Sch1 Output", "Srv1;Srv2", &mSchottelMappingEdit[0].first, 0, 1, [](const store_t){return setSchottelMapping();}});
        addNode(p, Param_t{mappingParent, PType::U8, "Sch1 Servo index", nullptr, &mSchottelMappingEdit[0].second, 0, 7, [](const store_t){return setSchottelMapping();}});
        addNode(p, Param_t{mappingParent, PType::Sel, "Sch2 Output", "Srv1;Srv2", &mSchottelMappingEdit[1].first, 0, 1, [](const store_t){return setSchottelMapping();}});
        addNode(p, Param_t{mappingParent, PType::U8, "Sch2 Servo index", nullptr, &mSchottelMappingEdit[1].second, 0, 7, [](const store_t){return setSchottelMapping();}});
        addNode(p, Param_t{mappingParent, PType::Info, "Mapping status", mSchottelMappingStatus.data()});
        uint8_t parent2 = addParent(p, Param_t{parent, PType::Folder, "WaveShare Servo"});
        addNode(p, Param_t{parent2, PType::Sel, "Output", "Srv1;Srv2", &mWaveSharePort, 0, 1, [](const store_t v){return selectWaveSharePort(v);}});
        addNode(p, Param_t{parent2, PType::U8, "Servo index", nullptr, &mWaveShareServo, 0, 7, [](const store_t v){return selectWaveShareServo(v);}});
        if constexpr (!countOnly) {
            mWaveShareTorqueParameter = p.size();
        }
        addNode(p, Param_t{.parent = parent2, .type = PType::U8, .name = "Torque Limit", .value_ptr = &eeprom.servoSettings[0][0].torqueLimit, .min = 1, .max = 100, .cb = [](const store_t v){return setWaveShareTorque(v);}});
        if constexpr (!countOnly) {
            mWaveShareSpeedParameter = p.size();
        }
        addNode(p, Param_t{.parent = parent2, .type = PType::U8, .name = "Servo Speed", .value_ptr = &eeprom.servoSettings[0][0].speed, .min = 1, .max = 100, .cb = [](const store_t v){return setWaveShareSpeed(v);}});
        if constexpr (!countOnly) {
            mWaveShareGearParameter = p.size();
        }
        addNode(p, Param_t{.parent = parent2, .type = PType::U16, .name = "Servo Gear", .value_ptr = &eeprom.servoSettings[0][0].gear, .min = 10, .max = 500, .cb = [](const store_t v){return setWaveShareGear(v);}});
        if constexpr (!countOnly) {
            mWaveShareModeParameter = p.size();
        }
        addNode(p, Param_t{.parent = parent2, .type = PType::Sel, .name= "Servo Mode", .options = "Normal;Calib/Start", .value_ptr = &eeprom.servoSettings[0][0].mode, .min = 0, .max = 1, .cb = [](const store_t v){return setWaveShareMode(v);}});

        const uint8_t winchParent = addParent(p, Param_t{parent, PType::Folder, "Winch calibration"});
        addNode(p, Param_t{winchParent, PType::U8, "Srv1 servo index", nullptr, &mWinchId, 0, 8, [](const store_t){return false;}});
        addNode(p, Param_t{winchParent, PType::Command, "Calibrate travel", mWinchTexts[0], nullptr,
                           10, // timeout
                           0, [](const store_t v){
                               return winchCb<0>(v);
                           }
                });
        if constexpr (!countOnly) {
            mWinchCommand = p.size() - 1;
        }
#else
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "Sch1 ESC Deadband", .value_ptr = &eeprom.deadbands[0], .min = 1, .max = 20, .cb = [](const store_t){return true;}, .unitString = "%"});
        addNode(p, Param_t{.parent = parent, .type = PType::I8, .name = "Sch1 ESC PWM Mid", .value_ptr = &eeprom.esc_mid[0], .min = (store_t)-100, .max = 100, .cb = [](const store_t){return true;}, .unitString ="us"});
        addNode(p, Param_t{.parent = parent, .type = PType::I8, .name = "Sch1 Servo zPosition", .value_ptr = &eeprom.offset1, .min = (store_t)-90, .max = 90, .cb = [](const store_t v){servos::template offset<0>((uint32_t{v} * 4096) / 360); return true;}, .unitString ="°"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "Sch1 Torque Limit", .value_ptr = &eeprom.torqueLimit1, .min = 1, .max = 100, .cb = [](const store_t v){servos::template torque<0>(10 * v); return true;}});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "Sch1 Servo Speed", .value_ptr = &eeprom.speed1, .min = 1, .max = 100, .cb = [](const store_t v){servos::template speed<0>(34 * v); return true;}});
        addNode(p, Param_t{.parent = parent, .type = PType::U16, .name = "Sch1 Servo Gear", .value_ptr = &eeprom.gear1, .min = 10, .max = 500, .cb = [](const store_t v){servos::template gear<0>(v); return true;}});

        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "Sch2 ESC Deadband", .value_ptr = &eeprom.deadbands[1], .min = 1, .max = 20, .cb = [](const store_t){return true;}, .unitString = "%"});
        addNode(p, Param_t{.parent = parent, .type = PType::I8, .name = "Sch2 ESC PWM Mid", .value_ptr = &eeprom.esc_mid[1], .min = (store_t)-100, .max = 100, .cb = [](const store_t){return true;}, .unitString ="us"});
        addNode(p, Param_t{.parent = parent, .type = PType::I8, .name = "Sch2 Servo zPosition", .value_ptr = &eeprom.offset2, .min = (store_t)-90, .max = 90, .cb = [](const store_t v){servos::template offset<1>((uint32_t{v} * 4096) / 360); return true;}, .unitString ="°"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "Sch2 Torque Limit", .value_ptr = &eeprom.torqueLimit2, .min = 1, .max = 100, .cb = [](const store_t v){servos::template torque<1>(10 * v); return true;}});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "Sch2 Servo Speed", .value_ptr = &eeprom.speed2, .min = 1, .max = 100, .cb = [](const store_t v){servos::template speed<1>(34 * v); return true;}});
        addNode(p, Param_t{.parent = parent, .type = PType::U16, .name = "Sch2 Servo Gear", .value_ptr = &eeprom.gear2, .min = 10, .max = 500, .cb = [](const store_t v){servos::template gear<1>(v); return true;}});

        addNode(p, Param_t{parent, PType::Command, "Act. Pos. as zPos 1", setServoZeroPosText, nullptr, 200 /*timeout*/, 0, [](const store_t v){return setZeroPosition(v);}});
        addNode(p, Param_t{parent, PType::Command, "Act. Pos. as zPos 2", setServoZeroPosText, nullptr, 200 /*timeout*/, 0, [](const store_t v){return setZeroPosition(v);}});
#endif
        
#ifdef ESCAPE32_ASCII
        parent = addParent(p, Param_t{0, PType(PType::Folder | PType::Hidden), "ESCape32 1"});
        if constexpr (!countOnly) {
            mESCape321Folder = parent;
        }
        addNode(p, Param_t{parent, PType::Command, "Beep", nullptr, nullptr, 200 /*timeout*/, 0, [](const store_t){esc32ascii_1::beep(); return false;}});
        addNode(p, Param_t{parent, PType::Command, "Save", nullptr, nullptr, 200 /*timeout*/, 0, [](const store_t){esc32ascii_1::save(); return false;}});
        addEscParameters<esc32ascii_1>(p, parent);
        if constexpr (!countOnly) {
            mESCape321End = p.size() - 1;
        }

        parent = addParent(p, Param_t{0, PType(PType::Folder | PType::Hidden), "ESCape32 2"});
        if constexpr (!countOnly) {
            mESCape322Folder = parent;
        }
        addNode(p, Param_t{parent, PType::Command, "Beep", nullptr, nullptr, 200 /*timeout*/, 0, [](const store_t){esc32ascii_1::beep(); return false;}});
        addNode(p, Param_t{parent, PType::Command, "Save", nullptr, nullptr, 200 /*timeout*/, 0, [](const store_t){esc32ascii_1::save(); return false;}});

        addEscParameters<esc32ascii_2>(p, parent);

        if constexpr (!countOnly) {
            mESCape322End = p.size() - 1;
        }
#endif

#ifdef SERVO_CALIBRATION
        parent = addParent(p, Param_t{0, PType::Folder, "Calibration"});
        addFbServo<0>(p, parent, "FBServo 1");
        addFbServo<1>(p, parent, "FBServo 2");
#endif

        parent = addParent(p, Param_t{0, PType::Folder, "CRSF"});
        addNode(p, Param_t{parent, PType::U8,  "CRSF Address", nullptr, &eeprom.address, 192, 207, [](const store_t a){updateName(mName); src::address(std::byte(a)); return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Mode (not persistant)", "Full;Fwd Only", nullptr, 0, 1, [](const store_t){return false;}});
        parent = addParent(p, Param_t{0, PType::Folder, "Advanced"});
        addNode(p, Param_t{parent, PType::Sel, "Crsf-HD/SBus", "SBus/Out;Crsf;SBus2/Master;CPPM/N;CPPM/P;CombinedPWMChannels/P;IBus/In;SBus/In;SumDV3/In;SumDV3/Out;None", &eeprom.crsf_hd_mode, 0, 10, [](const store_t r){relays::set(r); return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Crsf-FD/Aux", "Crsf;GPS;SBus/S.Port;Bluetooth;None", &eeprom.crsf_fd_aux_mode, 0, 4, [](const store_t a){
                               auxes::set(a);
                               return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Inject (SBus)", "Yes;No", &eeprom.inject, 0, 1, [](const store_t){return true;}});
#ifdef SERVO_ADDRESS_SET
        addNode(p, Param_t{parent, PType::Command, "Set Servo ID", mServoAddressTexts[0], nullptr, 200 /*timeout*/, 0, [](const store_t v){return setServoAdrCb(v);}});
        if constexpr (!countOnly) {
            mServoAddressCommand = p.size() - 1;
        }
        addNode(p, Param_t{parent, PType::U8,  "Servo ID to set", nullptr, nullptr, 1, 16, [](const store_t){return false;}});
#endif
        addNode(p, Param_t{parent, PType::U8,  "Switch Address", nullptr, &eeprom.switchAddress, 0, 255, [](const store_t){return true;}});
        addNode(p, Param_t{parent, PType::U8,  "Contiguous Switch Addresses", nullptr, &eeprom.switchAddressContiguous, 0, 1, [](const store_t){return true;}});
		addNode(p, Param_t{parent, PType::Sel, "MPX-Switch Mode", "8(tri);16(bi)", &eeprom.mpx_mode, 0, 1, [](const store_t v){mpx1::modeTriState(v == 0); mpx2::modeTriState(v == 0); return true;}});

        addNode(p, Param_t{parent, PType::U8,  "Servo ID to be set", nullptr, &mIdToBeSet, 1, 250, [](const store_t){return false;}});
        addNode(p, Param_t{parent, PType::Command, "Set Servo ID", mSetIdTexts[0], nullptr, 
                           // 10, // timeout = 10 * 100ms 
                           250, // timeout = 250ms
                           0, [](const store_t v){
                               return setIdCb<0>(v);
                           }
                });
        if constexpr (!countOnly) {
            mSetIdCommand = p.size() - 1;
        }
        
        parent = addParent(p, Param_t{0, PType::Folder, "S.Port"});
        addNode(p, Param_t{parent, PType::U8,  "Physical-ID", nullptr, &eeprom.sport_physicalId_switch, 0, 0x1b, [](const store_t a){sport_aux::setPhysID0(a); return true;}});
        addNode(p, Param_t{parent, PType::U8,  "App-ID Switch", nullptr, &eeprom.sport_appId_switch, 0x00, 0xff, [](const store_t a){sport_aux::setAppID0(a); return true;}});
        addNode(p, Param_t{parent, PType::U8,  "Physical-ID", nullptr, &eeprom.sport_physicalId_telemetry, 0, 0x1b, [](const store_t a){sport_aux::setPhysID1(a); return true;}});
        addNode(p, Param_t{parent, PType::U8,  "App-ID Telemetry", nullptr, &eeprom.sport_appId_telemetry, 0x00, 0xff, [](const store_t a){sport_aux::setAppID1(a); return true;}});

        parent = addParent(p, Param_t{0, PType::Folder, "I2C"});
        addNode(p, Param_t{parent, PType::Info, "Address 0:", &mI2CDevs[0][0]});
        addNode(p, Param_t{parent, PType::Info, "Address 1:", &mI2CDevs[1][0]});
        addNode(p, Param_t{parent, PType::Info, "Address 2:", &mI2CDevs[2][0]});
        addNode(p, Param_t{parent, PType::Info, "Address 3:", &mI2CDevs[3][0]});

        parent = addParent(p, Param_t{0, PType::Folder, "Compass"});
        addNode(p, Param_t{parent, PType::Command, "Calibrate", mCompassCalibTexts[0], nullptr, 200 /*timeout*/, 0, [](const store_t v){return compassCalibCb(v);}, 200});
        if constexpr (!countOnly) {
            mCompassCalibCommand = p.size() - 1;
        }
        addNode(p, Param_t{parent, PType::Info, "Cal. x-axis", &mCalTexts[0][0]});
        addNode(p, Param_t{parent, PType::Info, "Cal. y-axis", &mCalTexts[1][0]});
        addNode(p, Param_t{parent, PType::Info, "Cal. z-axis", &mCalTexts[2][0]});

        parent = addParent(p, Param_t{0, PType::Folder, "BlueTooth"});
        addNode(p, Param_t{parent, PType::Sel, "Baudrate", "9600;57600;115200", &eeprom.bt_baudrate, 0, 2, [](const store_t v){ btBaudrate(v); return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Telm. Voltage 0", "off;on", &eeprom.bt_telem_voltage0, 0, 1, [](const store_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Telm. Voltage 1", "off;on", &eeprom.bt_telem_voltage1, 0, 1, [](const store_t){return true;}});
        addNode(p, Param_t{.parent = parent, .type = PType::U16, .name = "Voltage Alarm", .value_ptr = &eeprom.bt_telem_voltage_thresh, .min = 0, .max = 300, .cb = [](const store_t){return true;}, .unitString = " *0.1V"});

		addNode(p, Param_t{parent, PType::Sel, "Switch inject", "off;on", &eeprom.inject_bt_switches, 0, 1, [](const store_t){return true;}});
		addNode(p, Param_t{parent, PType::U8,  "Switch CRSF Adr", nullptr, &eeprom.inject_bt_crsf, 0xc0, 0xcf, [](const store_t){return true;}});
		addNode(p, Param_t{parent, PType::U8,  "Switch Adr", nullptr, &eeprom.inject_bt_address, 0, 255, [](const store_t){return true;}});

        parent = addParent(p, Param_t{0, PType::Folder, "Telemetry"});
        addNode(p, Param_t{parent, PType::Sel, "Mode", "Simple;Full", &eeprom.telemetry_mode, 0, 1, [](const store_t v){ telemetry::mode(v); return true;}});
        
#ifdef WAVESHARE_V4
        parent = addParent(p, Param_t{0, PType::Folder, "Serial Servos 1"});
        addNode(p, Param_t{parent, PType::Command, "Ping", mPingTexts[0], nullptr,
                           250, 0, [](const store_t v){return pingCb<0>(v);}});
        if constexpr (!countOnly) {
            mPingCommand[0] = p.size() - 1;
        }
        addNode(p, Param_t{parent, PType::Info, "Servo 0:", &mServos[0][0][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 1:", &mServos[0][1][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 2:", &mServos[0][2][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 3:", &mServos[0][3][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 4:", &mServos[0][4][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 5:", &mServos[0][5][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 6:", &mServos[0][6][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 7:", &mServos[0][7][0]});
        parent = addParent(p, Param_t{0, PType::Folder, "Serial Servos 2"});
        addNode(p, Param_t{parent, PType::Command, "Ping", mPingTexts[0], nullptr,
                           250, 0, [](const store_t v){return pingCb<1>(v);}});
        if constexpr (!countOnly) {
            mPingCommand[1] = p.size() - 1;
        }
        addNode(p, Param_t{parent, PType::Info, "Servo 0:", &mServos[1][0][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 1:", &mServos[1][1][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 2:", &mServos[1][2][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 3:", &mServos[1][3][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 4:", &mServos[1][4][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 5:", &mServos[1][5][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 6:", &mServos[1][6][0]});
        addNode(p, Param_t{parent, PType::Info, "Servo 7:", &mServos[1][7][0]});
#endif
        
    }
    static inline constexpr auto parameterCount = []{
        ParameterCounter p;
        fillParameters(p);
        return p.size();
    }();
    static_assert(parameterCount <= 255, "CRSF parameter table exceeds capacity");

    using params_t = etl::FixedVector<Param_t, parameterCount>;
    static inline params_t params = []{
        params_t p;
        fillParameters(p);
#ifdef WAVESHARE_V4
        bindWaveShareSettings(p);
#endif
        return p;
    }();
    static inline const uint32_t uuid = Mcu::Stm::Uuid::get();
};

