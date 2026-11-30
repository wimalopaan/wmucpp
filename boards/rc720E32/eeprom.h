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

#include "etl/algorithm.h"

#include <cstdint>
#include <array>
#include <chrono>

#include "etl/ranged.h"
#include "rc/rc_2.h"

struct EEProm {
    using eeprom_value_t = uint16_t;

    consteval EEProm() = default;

    struct Pair {
        eeprom_value_t first;
        eeprom_value_t second;
    };
    struct Switch {
        std::array<char, 16> name;
        uint8_t ls = 0;
        uint8_t type = 0;
        uint8_t flags = 0;
    };

    uint8_t config_counter = 0;

    std::array<Switch, 8> switches = []{
        std::array<Switch, 8> sw{};
        etl::copy("Output 0", sw[0].name);
        etl::copy("Output 1", sw[1].name);
        etl::copy("Output 2", sw[2].name);
        etl::copy("Output 3", sw[3].name);
        etl::copy("Output 4", sw[4].name);
        etl::copy("Output 5", sw[5].name);
        etl::copy("Output 6", sw[6].name);
        etl::copy("Output 7", sw[7].name);
        return sw;
    }();

    // Generell
#ifdef TEST_EEPROM
    eeprom_value_t mode = 1;
#else
    eeprom_value_t mode = 0;
#endif

    // CRSF
#ifdef CRSF_ADDRESS
    eeprom_value_t address = CRSF_ADDRESS;
#else
    eeprom_value_t address = 0xc8;
#endif

    eeprom_value_t switchAddress = 0;
#ifdef TEST_EEPROM
    eeprom_value_t switchAddressContiguous = 1;
#else
    eeprom_value_t switchAddressContiguous = 0;
#endif

#ifdef TEST_EEPROM
    eeprom_value_t input_stream = 0;
#else
    eeprom_value_t input_stream = 0; // CRSF, Pulse
#endif

    // Input channels
    std::array<Pair, 2> channels{{{0, 1}, {2, 3}}};

    // escs
    std::array<eeprom_value_t, 2> deadbands{10, 10};

    // servos

#ifdef WAVESHARE_V4    
    struct ServoSetting {
        eeprom_value_t offset = 0;
        eeprom_value_t torqueLimit = 100;
        eeprom_value_t speed       = 100;
        eeprom_value_t gear        = 10;
        eeprom_value_t mode        = 0;
    };
    std::array<std::array<ServoSetting, 8>, 2> servoSettings{};
#else
    eeprom_value_t offset1  = 0; // 0...360
    eeprom_value_t torqueLimit1 = 100;
    eeprom_value_t speed1 = 100;
    eeprom_value_t gear1 = 12;
    eeprom_value_t offset2  = 0;
    eeprom_value_t torqueLimit2 = 100;
    eeprom_value_t speed2 = 100;
    eeprom_value_t gear2 = 12;
#endif
    
    // (s)bus out
    // phi1/2, amp1/2 are injected in these channels
    eeprom_value_t inject  = 1;
    eeprom_value_t amp1_ch = 0;
    eeprom_value_t phi1_ch = 1;
    eeprom_value_t amp2_ch = 2;
    eeprom_value_t phi2_ch = 3;

#ifdef TEST_EEPROM
    eeprom_value_t crsf_hd_mode = 1;
#else
    eeprom_value_t crsf_hd_mode = 0;
#endif
    eeprom_value_t crsf_fd_aux_mode = 1;

    eeprom_value_t sport_physicalId_switch = 0;
    eeprom_value_t sport_physicalId_telemetry = 1;

    eeprom_value_t sport_appId_switch = ((uint16_t)RC::Protokoll::SPort::V2::ValueId::DIY) >> 8;
    eeprom_value_t sport_appId_telemetry = ((uint16_t)RC::Protokoll::SPort::V2::ValueId::DIY2) >> 8;

    std::array<eeprom_value_t, 2> out_mode_srv{0, 0};

    std::array<eeprom_value_t, 2> esc_slave{0, 0};

#ifdef TEST_EEPROM
    std::array<eeprom_value_t, 2> out_mode_esc{3, 3}; // VEsc
#else
    std::array<eeprom_value_t, 2> out_mode_esc{0, 0};
#endif
    std::array<eeprom_value_t, 2> tlm_mode_esc{0, 0};

    std::array<eeprom_value_t, 2> esc_mid{50, 50}; // [0...200]

	eeprom_value_t mpx_mode = 1;

	eeprom_value_t telemetry_id = 7;
	
    struct CompassCalibData {
        int16_t mean = 0;
        int16_t d = 0;
    };
    std::array<CompassCalibData, 3> compass_calib{{
        {.mean = -850, .d = 5860},
        {.mean = -705, .d = 6230},
        {.mean =  -10, .d = 6177}
    }};

    eeprom_value_t bt_baudrate = 0; // 9600
    eeprom_value_t bt_telem_voltage0 = 1;
    eeprom_value_t bt_telem_voltage1 = 1;
    eeprom_value_t bt_telem_voltage_thresh = 100; // 10.0V

	eeprom_value_t inject_bt_switches = 1; // forward BT switches to relays 
	eeprom_value_t inject_bt_crsf = 0xc8; // crsf dest address for fowarding 
	eeprom_value_t inject_bt_address  = 0; // use this switch address to forward
	
    eeprom_value_t prerun_check = 1;
    
    struct FBServo {
        eeprom_value_t calibOnStart = 0;
        eeprom_value_t compensateDeadband = 0;
        eeprom_value_t dynamic = 1;
        eeprom_value_t deadMin = 825;
        eeprom_value_t deadMax = 1004;
        eeprom_value_t fbMax = 4093;
        eeprom_value_t fbMin = 5;
        eeprom_value_t gain = 25;
        eeprom_value_t kp = 1000;
        eeprom_value_t ki = 0;
        eeprom_value_t kd = 500;
    };    
    std::array<FBServo, 2> fbservos{};
    
    eeprom_value_t telemetry_mode = 0; // large/small ArduPilot passthru packets

#ifdef WAVESHARE_V4
    // Each Schottel selects a port (0..1) and detected servo index (0..7).
    std::array<Pair, 2> schottelServoMapping{{{0, 0}, {1, 0}}};
#endif

    template<typename Visitor>
    constexpr void visitPersistentFieldsV1(Visitor&& visit) const {
        visit(config_counter);
        for (const auto& sw : switches) {
            for (const char c : sw.name) {
                visit(c);
            }
            visit(sw.ls);
            visit(sw.type);
            visit(sw.flags);
        }
        visit(mode);
        visit(address);
        visit(switchAddress);
        visit(switchAddressContiguous);
        visit(input_stream);
        for (const auto& pair : channels) {
            visit(pair.first);
            visit(pair.second);
        }
        for (const auto value : deadbands) {
            visit(value);
        }
#ifdef WAVESHARE_V4
        for (const auto& port : servoSettings) {
            for (const auto& setting : port) {
                visit(setting.offset);
                visit(setting.torqueLimit);
                visit(setting.speed);
                visit(setting.gear);
                visit(setting.mode);
            }
        }
#else
        visit(offset1);
        visit(torqueLimit1);
        visit(speed1);
        visit(gear1);
        visit(offset2);
        visit(torqueLimit2);
        visit(speed2);
        visit(gear2);
#endif
        visit(inject);
        visit(amp1_ch);
        visit(phi1_ch);
        visit(amp2_ch);
        visit(phi2_ch);
        visit(crsf_hd_mode);
        visit(crsf_fd_aux_mode);
        visit(sport_physicalId_switch);
        visit(sport_physicalId_telemetry);
        visit(sport_appId_switch);
        visit(sport_appId_telemetry);
        for (const auto value : out_mode_srv) {
            visit(value);
        }
        for (const auto value : esc_slave) {
            visit(value);
        }
        for (const auto value : out_mode_esc) {
            visit(value);
        }
        for (const auto value : tlm_mode_esc) {
            visit(value);
        }
        for (const auto value : esc_mid) {
            visit(value);
        }
        visit(mpx_mode);
        visit(telemetry_id);
        for (const auto& calib : compass_calib) {
            visit(calib.mean);
            visit(calib.d);
        }
        visit(bt_baudrate);
        visit(bt_telem_voltage0);
        visit(bt_telem_voltage1);
        visit(bt_telem_voltage_thresh);
        visit(inject_bt_switches);
        visit(inject_bt_crsf);
        visit(inject_bt_address);
        visit(prerun_check);
        for (const auto& servo : fbservos) {
            visit(servo.calibOnStart);
            visit(servo.compensateDeadband);
            visit(servo.dynamic);
            visit(servo.deadMin);
            visit(servo.deadMax);
            visit(servo.fbMax);
            visit(servo.fbMin);
            visit(servo.gain);
            visit(servo.kp);
            visit(servo.ki);
            visit(servo.kd);
        }
        visit(telemetry_mode);
    }

    template<typename Visitor>
    constexpr void visitPersistentFields(Visitor&& visit) const {
        visitPersistentFieldsV1(visit);
#ifdef WAVESHARE_V4
        for (const auto& pair : schottelServoMapping) {
            visit(pair.first);
            visit(pair.second);
        }
#endif
    }
};
