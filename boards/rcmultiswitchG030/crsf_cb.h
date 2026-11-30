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

#include "etl/bufferwriter.h"
#include "rc/crsf_2.h"
#include "eeprom.h"

template<typename Config>
struct CrsfCallback {
    using watchdog = Config::watchdog;
    using storage = Config::storage;
    using debug = Config::debug;

    using Param_t = RC::Protokoll::Crsf::V4::Parameter<uint8_t>;
    using PType = Param_t::Type;

    using switchCallback = Config::switchCallback;
    struct DecoderConfig {
        using debug = CrsfCallback::debug;
        using storage = CrsfCallback::storage;
        using callback = switchCallback;
    };
    using swDecoder = RC::Protokoll::Crsf::V4::Util::SwitchDecoder<DecoderConfig>;

#ifdef USE_MORSE
    static inline constexpr auto& morse_text = Config::morse_text;
#endif

    using bsws = Config::bswList;
    using pwms = Config::pwmList;
    using timer = Config::timer;
    using crsf = Config::crsf;
    using messageBuffer = crsf::messageBuffer;
    using telemetry = Config::telemetry;
	using patgen0 = Config::patgen0;
	using patgen1 = Config::patgen1;
	using patgen2 = Config::patgen2;
	using patgen3 = Config::patgen3;
	using plist = Meta::List<patgen0, patgen1, patgen2, patgen3>;

    using slave = Config::slave;

    static inline constexpr const char* const title = "MultiSwitch-E@";
    using name_t = std::array<char, 32>;

    static inline constexpr void disableTelemetry()
    requires(!std::is_same_v<telemetry, void>) {
        IO::outl<debug>("# disable telemetry");
        telemetry::disableWithAutoOn();
    }
#ifdef USE_IRDA
    static inline void gotChannels() {
        // IO::outl<debug>("# got channels");
        messageBuffer::sendNext();
    }
#endif

#ifdef USE_FAILSAFE
    static inline void activateFailsafePattern() {
        if (storage::eeprom.failsafe_mode == 1) {
            switchCallback::set(0, 0);
        }
        else if (storage::eeprom.failsafe_mode == 2) {
            for(uint8_t i = 0; i < storage::eeprom.failsafe_pattern.size(); ++i) {
                switchCallback::setIndex(0, i, (storage::eeprom.failsafe_pattern[i] > 0));
            }
        }
    }
#endif

    static inline constexpr void updateName(name_t& n) {
        strncpy(&n[0], title, n.size());
        auto r = std::to_chars(std::begin(n) + strlen(title), std::end(n), storage::eeprom.addresses[EEProm::AdrIndex::Switch]);
        *r.ptr++ = ':';
        r = std::to_chars(r.ptr, std::end(n), storage::eeprom.crsf_address);
        *r.ptr++ = '\0';
    }
    static inline void update() {
        updateName(mName);
    }
    static inline void setParameterValue(const uint8_t index, const auto data, const uint8_t paylength) {
#ifdef USE_MORSE
        if (RC::Protokoll::Crsf::V4::Util::setParameter<decltype(params), storage::eeprom.morse_texts[0].size()>(params, index, data, paylength)) {
            storage::save();
        }
#else
        if (RC::Protokoll::Crsf::V4::Util::setParameter(params, index, data, paylength)) {
            storage::save();
        }
#endif
        update();
    }
    static inline Param_t parameter(const uint8_t index) {
        if constexpr(!std::is_void_v<watchdog>) {
            makeWdgString();
        }
        IO::outl<debug>("# cb param i: ", index);
        if (index < params.size()) {
            return params[index];
        }
        return {};
    }
    static inline bool isCommand(const uint8_t index) {
        IO::outl<debug>("# cb isCom i: ", index);
        if (index < params.size()) {
            return params[index].type == PType::Command;
        }
        return false;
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
    static inline uint8_t protocolVersion() {
        return 0;
    }
    static inline void command(const auto payload, [[maybe_unused]] const uint8_t paylength) {
        swDecoder::process(payload, paylength);
    }
    static inline void serialize(const uint8_t index, auto& buffer, const RC::Protokoll::Crsf::V4::Lua::CmdStep step = RC::Protokoll::Crsf::V4::Lua::CmdStep::Idle) {
        params[index].serialize(buffer, params, step, index);
    }
    static inline void callbacks(const bool eepromMode = false) {
        const bool prevMode = mEepromMode;
        mEepromMode = eepromMode;
        for(const auto p: params) {
            if (p.cb) {
                p.cb(p.value());
            }
        }
        mEepromMode = prevMode;
    }
private:
#ifdef USE_MORSE
    template<typename C>
    static inline bool empty_string(const C& s) {
        for(const auto c : s) {
            if (c == '\0') return true;
            if (c != ' ') return false;
        }
        return true;
    }
    template<bool Separate = false>
    static inline void appendIfNotEmpty(uint8_t& i, auto& dst, auto& t) {
        if (!empty_string(t)) {
            if constexpr(Separate) {
                dst[i++] = ' ';
            }
            for(const char c : t) {
                if (c == '\0') break;
                dst[i++] = c;
            }
        }
    }
    static inline bool mergeMorseStrings(const uint8_t) {
        uint8_t i = 0;

        appendIfNotEmpty<false>(i, morse_text, storage::eeprom.morse_texts[0]);
        if constexpr(storage::eeprom.morse_texts.size() >= 4) {
            appendIfNotEmpty<true>(i, morse_text, storage::eeprom.morse_texts[1]);
            appendIfNotEmpty<true>(i, morse_text, storage::eeprom.morse_texts[2]);
            appendIfNotEmpty<true>(i, morse_text, storage::eeprom.morse_texts[3]);
        }
        morse_text[std::min(i, uint8_t(morse_text.size() - 1))] = '\0';
        IO::outl<debug>("# morse text: ", morse_text);
        return true;
    }
#endif
    static inline bool resetAllParameter() {
		IO::outl<debug>("# reset all");
		storage::reset();
		return false;
	}
    static inline bool mEepromMode = false;
    static inline constexpr uint32_t mSerialNumber{1234};
    static inline constexpr uint32_t mHWVersion{HW_VERSION};
    static inline constexpr uint32_t mSWVersion{SW_VERSION};

    static inline std::array<char, 16> mWdgString = {};
    static inline std::array<char, 48> mResetFlagsString = {};

    static inline void makeWdgString()
        requires(!std::is_same_v<watchdog, void>)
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

    static inline constexpr auto mVersionString = [](){
        std::array<char, 16> s{};
        auto [ptr, e] = std::to_chars(std::begin(s), std::end(s), mHWVersion);
        *ptr++ = ':';
        auto r = std::to_chars(ptr, std::end(s), mSWVersion);
        *r.ptr = '\0';
        return s;
    }();
    static inline name_t mName = []{
        name_t name{};
        updateName(name);
        return name;
    }();
	template<uint8_t index>
	static inline void setPattern() {
		using patgen = Meta::nth_element<index, plist>;
		uint8_t l = 0;
		for(const auto& m : storage::eeprom.pattern[0].member) {
			if (m > 0) {
				patgen::outputPosition(m - 1, l++);
			}
		}
		patgen::length(l);
	}
    static inline constexpr uint8_t addParent(auto& c, const Param_t& p) {
        c.push_back(p);
        return c.size() - 1;
    }
    static inline constexpr void addNode(auto& c, const Param_t& p) {
        c.push_back(p);
    }
#ifdef USE_PATTERNS
	template<uint8_t index>
    static inline constexpr void addPattern(auto& p, const uint8_t parent, const char* const name) {
		using patgen = Meta::nth_element<index, plist>;
		const uint8_t parent2 = addParent(p, Param_t{parent, PType::Folder, name});
		addNode(p, Param_t{parent2, PType::Sel, "Pattern", "Off;Cont-LR;Cont-RL;Cont-LRL;Single-LR;Single-RL;Single-LRL", &storage::eeprom.pattern[index].type, 0, 6, [](const uint8_t v){patgen::setMode(v); return true;}});
		addNode(p, Param_t{parent2, PType::U8,  "On", nullptr, &storage::eeprom.pattern[index].onTime, 1, 255, [](const uint8_t v){patgen::ontime(10*v); return true;}, 100, 0, 1, nullptr, "[*10ms]"});
		addNode(p, Param_t{parent2, PType::U8,  "Off", nullptr, &storage::eeprom.pattern[index].offTime, 1, 255, [](const uint8_t v){patgen::offtime(10*v); return true;}, 10, 0, 1, nullptr, "[*10ms]"});
	
		addNode(p, Param_t{parent2, PType::Sel, "Member 0", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.pattern[index].member[0], 0, 8, [](const uint8_t){setPattern<index>(); return true;}});
		addNode(p, Param_t{parent2, PType::Sel, "Member 1", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.pattern[index].member[1], 0, 8, [](const uint8_t){setPattern<index>(); return true;}});
		addNode(p, Param_t{parent2, PType::Sel, "Member 2", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.pattern[index].member[2], 0, 8, [](const uint8_t){setPattern<index>(); return true;}});
		addNode(p, Param_t{parent2, PType::Sel, "Member 3", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.pattern[index].member[3], 0, 8, [](const uint8_t){setPattern<index>(); return true;}});
		addNode(p, Param_t{parent2, PType::Sel, "Member 4", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.pattern[index].member[4], 0, 8, [](const uint8_t){setPattern<index>(); return true;}});
		addNode(p, Param_t{parent2, PType::Sel, "Member 5", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.pattern[index].member[5], 0, 8, [](const uint8_t){setPattern<index>(); return true;}});
		addNode(p, Param_t{parent2, PType::Sel, "Member 6", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.pattern[index].member[6], 0, 8, [](const uint8_t){setPattern<index>(); return true;}});
		addNode(p, Param_t{parent2, PType::Sel, "Member 7", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.pattern[index].member[7], 0, 8, [](const uint8_t){setPattern<index>(); return true;}});
	
		addNode(p, Param_t{parent2, PType::U8,  "Next Address", nullptr, &storage::eeprom.pattern[index].next_address, 0, 255, [](const uint8_t){return true;}});
		addNode(p, Param_t{parent2, PType::U8,  "Group", nullptr, &storage::eeprom.pattern[index].group, 0, 255, [](const uint8_t){return true;}});
	
        addNode(p, Param_t{parent2, PType::Sel, "Test", "Off;On", nullptr, 0, 1, [](const uint8_t v){
                               if (!mEepromMode) {
                                   patgen::event((v == 0) ? patgen::Event::Stop : patgen::Event::Start);
                               }
                               return false;
                           }});
	}
#endif
#ifdef USE_VIRTUALS
    template<uint8_t index>
    static inline constexpr void addVirtual(auto& p, const uint8_t parent, const char* const name) {
        const uint8_t parent2 = addParent(p, Param_t{parent, PType::Folder, name});
        addNode(p, Param_t{parent2, PType::Sel, "Member 0", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.virtuals[index].member[0], 0, 8, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent2, PType::Sel, "Member 1", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.virtuals[index].member[1], 0, 8, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent2, PType::Sel, "Member 2", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.virtuals[index].member[2], 0, 8, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent2, PType::Sel, "Member 3", "None;Out0;Out1;Out2;Out3;Out4;Out5;Out6;Out7", &storage::eeprom.virtuals[index].member[3], 0, 8, [](const uint8_t){return true;}});
    }
#endif
    template<uint8_t index>
    static inline constexpr void addOutput(auto& p, const uint8_t parent, const char* const name) {
        const uint8_t parent2 = addParent(p, Param_t{parent, PType::Folder, name});
        addNode(p, Param_t{parent2, PType::Info, name, &mName[0]});
        addNode(p, Param_t{parent2, PType::Sel, "PWM Mode", "Off;On;Remote;Global/Indiv", &storage::eeprom.outputs[index].pwm, 0, 3, [](const uint8_t v){Meta::nth_element<index, bsws>::pwm(v); return true;}});
        addNode(p, Param_t{.parent = parent2, .type = PType::U8, .name = "PWM Duty", .value_ptr = &storage::eeprom.outputs[index].pwmDuty, .min = 1, .max = 99, .cb = [](const uint8_t v){Meta::nth_element<index, bsws>::duty((storage::eeprom.outputs[index].pwm == 2)?0:v); return true;}, .unitString = "%"});
        addNode(p, Param_t{parent2, PType::U8, "PWM Expo", nullptr, &storage::eeprom.outputs[index].pwmScale, 0, 100, [](const uint8_t v){Meta::nth_element<index, bsws>::expo(v); return true;}});
        addNode(p, Param_t{parent2, PType::Sel, "Intervall Mode", "Off;On;Morse;Pattern", &storage::eeprom.outputs[index].blink, 0, 2, [](const uint8_t v){Meta::nth_element<index, bsws>::blink(v); return true;}});
        addNode(p, Param_t{.parent = parent2, .type = PType::U8, .name = "Intervall(on)", .value_ptr = &storage::eeprom.outputs[index].blinkOnTime, .min = 1, .max = 255, .cb = [](const uint8_t v){Meta::nth_element<index, bsws>::on_dezi(v); return true;}, .unitString = "*50ms"});
        addNode(p, Param_t{.parent = parent2, .type = PType::U8, .name = "Intervall(off)", .value_ptr = &storage::eeprom.outputs[index].blinkOffTime, .min = 1, .max = 255, .cb = [](const uint8_t v){Meta::nth_element<index, bsws>::off_dezi(v); return true;}, .unitString = "*50ms"});
        addNode(p, Param_t{.parent = parent2, .type = PType::U8, .name = "Intervall(count)", .value_ptr = &storage::eeprom.outputs[index].flashCount, .min = 1, .max = 4, .cb = [](const uint8_t v){Meta::nth_element<index, bsws>::flash_count(v); return true;}});
#ifdef USE_SLAVE_COMMAND
        addNode(p, Param_t{parent2, PType::Sel, "Slave", "Off;On", &storage::eeprom.outputs[index].slaveEnable, 0, 1, [](const uint8_t){return true;}});
#endif
        addNode(p, Param_t{parent2, PType::Sel, "Test", "Off;On", nullptr, 0, 1, [](const uint8_t v){Meta::nth_element<index, bsws>::on(v); return false;}});
    }
    static inline constexpr void fillParameters(auto& p) {
        addNode(p, Param_t{0, PType::Folder, ""}); // unvisible top folder
        addNode(p, Param_t{0, PType::Info, "Version(HW/SW)", &mVersionString[0]});
        if constexpr(!std::is_void_v<watchdog>) {
#ifdef USE_WATCHDOG_TEST
            addNode(p, Param_t{0, PType::Info, "Test/IWDG", &mWdgString[0]});
#else
            addNode(p, Param_t{0, PType::Info, "Reset PIN/IWDG", &mWdgString[0]});
#endif
            addNode(p, Param_t{0, PType::Info, "Last reset flags", &mResetFlagsString[0]});
        }
        auto parent = addParent(p, Param_t{0, PType::Folder, "Global"});
        addNode(p, Param_t{parent, PType::U8, "Switch Addr", nullptr, &storage::eeprom.addresses[EEProm::AdrIndex::Switch], 0, 255, [](const uint8_t){update(); return true;}});
#ifdef USE_VIRTUALS
        addNode(p, Param_t{parent, PType::U8, "Virtual Addr", nullptr, &storage::eeprom.addresses[EEProm::AdrIndex::Virtual], 0, 255, [](const uint8_t){update(); return true;}});
#endif
#ifdef HW_MSW10
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G1 (O3,2)", .value_ptr= &storage::eeprom.pwm1, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<0, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G2 (O1,4,5,6)", .value_ptr = &storage::eeprom.pwm2, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<1, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G3 (O7)", .value_ptr = &storage::eeprom.pwm3, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<2, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G4 (O0)", .value_ptr = &storage::eeprom.pwm4, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<3, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
#endif
#ifdef HW_NUCLEO
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G1 (O2,3,7)", .value_ptr= &storage::eeprom.pwm1, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<0, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G2 (O0,1)", .value_ptr = &storage::eeprom.pwm2, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<1, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G3 (O5)", .value_ptr = &storage::eeprom.pwm3, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<2, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G4 (O4,6)", .value_ptr = &storage::eeprom.pwm4, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<3, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
#endif
#ifdef HW_WEACT
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G1 (O4,7)", .value_ptr= &storage::eeprom.pwm1, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<0, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G2 (O5,6)", .value_ptr = &storage::eeprom.pwm2, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<1, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G3 (O0,1,2,3)", .value_ptr = &storage::eeprom.pwm3, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<2, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
#endif
#if defined(HW_MSW11) || defined(HW_MSW12)
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G1 (O0,1,2,3)", .value_ptr = &storage::eeprom.pwm3, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<0, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
        addNode(p, Param_t{.parent = parent, .type = PType::U8, .name = "PWM f G2 (O4,5,6,7)", .value_ptr= &storage::eeprom.pwm1, .min = 1, .max = 200, .cb = [](const uint8_t v){Meta::nth_element<1, pwms>::freqCenties(v); return true;}, .def = 10, .unitString = " *100Hz"});
#endif

        addNode(p, Param_t{parent, PType::U8, "CRSF Addr", nullptr, &storage::eeprom.crsf_address, 0xc0, 0xcf, [](const uint8_t v){
                       #ifdef USE_RESPONSE_SLOT
                               if (!mEepromMode) {
                                   const uint8_t slot = 2 * (v - 0xc0);
                                   storage::eeprom.response_slot = slot;
                                   crsf::output::telemetrySlot(slot);
                               }
                       #endif
                               crsf::address(std::byte{v});
                               return true;
                           }});
#if defined(HW_MSW11) || defined(HW_MSW12)
        addNode(p, Param_t{parent, PType::U8, "Cells Id", nullptr, &storage::eeprom.cells_id, 0, 255, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::U8, "Temp Id", nullptr, &storage::eeprom.temp_id, 0, 255, [](const uint8_t){return true;}});
#endif
#ifdef USE_RESPONSE_SLOT
        addNode(p, Param_t{parent, PType::U8, "Response Slot", nullptr, &storage::eeprom.response_slot, 0, 15, [](const uint8_t v){crsf::output::telemetrySlot(v); return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Config resp.", "Button;Allways on", &storage::eeprom.telemetry, 0, 1});
#endif

#ifdef USE_SLAVE_COMMAND
        addNode(p, Param_t{parent, PType::Sel, "Slave Cmd", "Off;On", &storage::eeprom.slaveSend, 0, 1, [](const uint8_t v){slave::active(v == 1); return true;}});
        addNode(p, Param_t{parent, PType::U8, "Master", nullptr, &storage::eeprom.master, 0, 255, [](const uint8_t){return true;}});
#endif

        addOutput<0>(p, 0, "Output 0");
        addOutput<1>(p, 0, "Output 1");
        addOutput<2>(p, 0, "Output 2");
        addOutput<3>(p, 0, "Output 3");
        addOutput<4>(p, 0, "Output 4");
        addOutput<5>(p, 0, "Output 5");
        addOutput<6>(p, 0, "Output 6");
        addOutput<7>(p, 0, "Output 7");

#ifdef USE_FAILSAFE
        parent = addParent(p, Param_t{0, PType::Folder, "Failsafe"});
        addNode(p, Param_t{parent, PType::Sel, "Mode", "Hold;All-Off;Set", &storage::eeprom.failsafe_mode, 0, 2, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Set Output 0", "Off;On", &storage::eeprom.failsafe_pattern[0], 0, 1, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Set Output 1", "Off;On", &storage::eeprom.failsafe_pattern[1], 0, 1, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Set Output 2", "Off;On", &storage::eeprom.failsafe_pattern[2], 0, 1, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Set Output 3", "Off;On", &storage::eeprom.failsafe_pattern[3], 0, 1, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Set Output 4", "Off;On", &storage::eeprom.failsafe_pattern[4], 0, 1, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Set Output 5", "Off;On", &storage::eeprom.failsafe_pattern[5], 0, 1, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Set Output 6", "Off;On", &storage::eeprom.failsafe_pattern[6], 0, 1, [](const uint8_t){return true;}});
        addNode(p, Param_t{parent, PType::Sel, "Set Output 7", "Off;On", &storage::eeprom.failsafe_pattern[7], 0, 1, [](const uint8_t){return true;}});
#endif

#ifdef USE_MORSE
        parent = addParent(p, Param_t{0, PType::Folder, "Morse"});
        // addNode(p, Param_t{parent, PType::Str, "Text1", nullptr, nullptr, 0, 0, mergeMorseStrings, 0, 4, 0, &storage::eeprom.morse_texts[0][0]});
        addNode(p, Param_t{parent, PType::Str, "Text1", nullptr, nullptr, 0, 0, mergeMorseStrings, 0, storage::eeprom.morse_texts[0].size(), 0, &storage::eeprom.morse_texts[0][0]}); 
        if constexpr(storage::eeprom.morse_texts.size() >= 4) {
            addNode(p, Param_t{parent, PType::Str, "Text2", nullptr, nullptr, 0, 0, mergeMorseStrings, 0, storage::eeprom.morse_texts[1].size(), 0, &storage::eeprom.morse_texts[1][0]}); 
            addNode(p, Param_t{parent, PType::Str, "Text3", nullptr, nullptr, 0, 0, mergeMorseStrings, 0, storage::eeprom.morse_texts[2].size(), 0, &storage::eeprom.morse_texts[2][0]}); 
            addNode(p, Param_t{parent, PType::Str, "Text4", nullptr, nullptr, 0, 0, mergeMorseStrings, 0, storage::eeprom.morse_texts[3].size(), 0, &storage::eeprom.morse_texts[3][0]}); 
            addNode(p, Param_t{parent, PType::Info, "Full Text", &morse_text[0]});
        }
        addNode(p, Param_t{parent, PType::U8,  "Dit duration", nullptr, &storage::eeprom.morse_dit, 1, 10, [](const uint8_t v){
                               Meta::visit<bsws>([&]<typename T>(Meta::Wrapper<T>){
                                   T::morse_dit_dezi(v);
                               }); return true;}, 1, 0, 1, nullptr, " [100ms]"});
        addNode(p, Param_t{parent, PType::U8,  "Dah duration", nullptr, &storage::eeprom.morse_dah, 1, 10, [](const uint8_t v){
                               Meta::visit<bsws>([&]<typename T>(Meta::Wrapper<T>){
                                   T::morse_dah_dezi(v);
                               });
                               return true;}, 1, 0, 1, nullptr, " [100ms]"});
        addNode(p, Param_t{parent, PType::U8,  "Intra S. Gap dur.", nullptr, &storage::eeprom.morse_gap, 1, 10, [](const uint8_t v){
                               Meta::visit<bsws>([&]<typename T>(Meta::Wrapper<T>){
                                   T::morse_gap_dezi(v);
                               });
                               return true;}, 1, 0, 1, nullptr, " [100ms]"});
        addNode(p, Param_t{parent, PType::U8,  "Inter S. Gap dur.", nullptr, &storage::eeprom.morse_igap, 1, 10, [](const uint8_t v){
                               Meta::visit<bsws>([&]<typename T>(Meta::Wrapper<T>){
                                   T::morse_igap_dezi(v);
                               });
                               return true;}, 1, 0, 1, nullptr, " [100ms]"});
        addNode(p, Param_t{parent, PType::U8,  "Inter W. Gap dur.", nullptr, &storage::eeprom.morse_wgap, 1, 10, [](const uint8_t v){
                               Meta::visit<bsws>([&]<typename T>(Meta::Wrapper<T>){
                                   T::morse_wgap_dezi(v);
                               });
                               return true;}, 1, 0, 1, nullptr, " [100ms]"});
#endif
#ifdef USE_VIRTUALS
        parent = addParent(p, Param_t{0, PType::Folder, "Virtuals"});
        addNode(p, Param_t{parent, PType::Sel, "Enable Virtuals", "Off;On", &storage::eeprom.use_virtuals, 0, 1,
                           [](const uint8_t) {
                                // in either case enable full pwm range
                                // global dimming via a virtual setting
                                Meta::visit<bsws>([]<typename T>(Meta::Wrapper<T>){
                                    T::dutyGlobal(100);
                                });
                                return true;
                           }});
        addVirtual<0>(p, parent, "Virtual 0");
        addVirtual<1>(p, parent, "Virtual 1");
        addVirtual<2>(p, parent, "Virtual 2");
        addVirtual<3>(p, parent, "Virtual 3");
# ifdef USE_PWM_GLOBAL_MODULATION
        addNode(p, Param_t{parent, PType::Sel, "Virtual 4", "Off;Global Dimming", &storage::eeprom.enableGlobalDimming_virtual4, 0, 1, [](const uint8_t){return true;}});
# endif
#endif
#ifdef USE_PATTERNS
# ifdef HW_MSW12
		parent = addParent(p, Param_t{0, PType::Folder, "Pattern"});
# endif
		addPattern<0>(p, parent, "Pattern Virt. 5");
# ifdef HW_MSW12
		addPattern<1>(p, parent, "Pattern Virt. 6");
		addPattern<2>(p, parent, "Pattern Virt. 7");
		addPattern<3>(p, parent, "Pattern Virt. 8");
# endif
#endif
#ifdef USE_OPERATE_MENU
        parent = addParent(p, Param_t{0, PType::Folder, "Operate"});
        addNode(p, Param_t{parent, PType::Sel, "Output 0", "Off;On", 0, 0, 1, [](const uint8_t v){Meta::nth_element<0, bsws>::on(v); return false;}});
        addNode(p, Param_t{parent, PType::Sel, "Output 1", "Off;On", 0, 0, 1, [](const uint8_t v){Meta::nth_element<1, bsws>::on(v); return false;}});
        addNode(p, Param_t{parent, PType::Sel, "Output 2", "Off;On", 0, 0, 1, [](const uint8_t v){Meta::nth_element<2, bsws>::on(v); return false;}});
        addNode(p, Param_t{parent, PType::Sel, "Output 3", "Off;On", 0, 0, 1, [](const uint8_t v){Meta::nth_element<3, bsws>::on(v); return false;}});
        addNode(p, Param_t{parent, PType::Sel, "Output 4", "Off;On", 0, 0, 1, [](const uint8_t v){Meta::nth_element<4, bsws>::on(v); return false;}});
        addNode(p, Param_t{parent, PType::Sel, "Output 5", "Off;On", 0, 0, 1, [](const uint8_t v){Meta::nth_element<5, bsws>::on(v); return false;}});
        addNode(p, Param_t{parent, PType::Sel, "Output 6", "Off;On", 0, 0, 1, [](const uint8_t v){Meta::nth_element<6, bsws>::on(v); return false;}});
        addNode(p, Param_t{parent, PType::Sel, "Output 7", "Off;On", 0, 0, 1, [](const uint8_t v){Meta::nth_element<7, bsws>::on(v); return false;}});
#endif
#ifdef USE_RESET_COMMAND
		parent = addParent(p, Param_t{0, PType::Folder, "Reset"});
        addNode(p, Param_t{parent, PType::Command, "Reset all", "Reset", nullptr, 0, 0, [](const uint8_t){
                               if (!mEepromMode) {
                                   return resetAllParameter();
                               }
                               return false;
                           }});
#ifdef USE_WATCHDOG_TEST
        if constexpr(!std::is_same_v<watchdog, void>) {
            addNode(p, Param_t{parent, PType::Command, "Watchdog Test", "Watchdog Test", nullptr, 0, 0, [](const uint8_t){
                               if (!mEepromMode) {
                                       watchdog::testLoop();
                               }
                                return false;
                               }});
        }
#endif
#endif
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
    static inline constexpr auto parameterCount = []{
        ParameterCounter p;
        fillParameters(p);
        return p.size();
    }();
    static_assert(parameterCount < 255, "CRSF parameter table exceeds capacity including reserve entry");

    static inline auto params = []() consteval {
        etl::FixedVector<Param_t, parameterCount + 1> p;
        fillParameters(p);
        if (p.size() >= p.capacity()) {
            void fp();
            fp(); // compile-time check (call to undefined function)
        }
        return p;
    }();
};
