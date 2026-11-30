#include <cassert>
#include <memory>

#include "eeprom.h"
#include "output_servo.h"
#include "schottel_mapping.h"

struct OtherServo {
    static inline int updates = 0;
    static void init() {}
    static void reset() {}
    static void update() { ++updates; }
    static int8_t turns() { return 4; }
    static uint16_t actualPos() { return 432; }
};

template<int Port>
struct WaveShareServo : OtherServo {
    static inline std::array<SchottelMapping::Target, 2> targets{};
    static inline std::array<uint8_t, 4> ids{};
    static void setCircularTargets(const auto& values) { targets = values; }
    static const auto& servoIds() { return ids; }
    static int8_t turns(uint8_t index) { return Port * 10 + index; }
    static int16_t actualPos(uint8_t index) { return 100 * Port + index; }
};

struct Devices {
    using debug = void;
    using srv1_waveshare = WaveShareServo<0>;
    using srv2_waveshare = WaveShareServo<1>;
    using srv1_feetech = OtherServo;
    using srv2_feetech = OtherServo;
    using srv1_sport = OtherServo;
    using srv2_sport = OtherServo;
    using srv1_pwm = OtherServo;
    using srv2_pwm = OtherServo;
    using srv1_parallax = OtherServo;
    using srv2_parallax = OtherServo;
    using ppm_mpx1 = OtherServo;
    using ppm_mpx2 = OtherServo;
    using ws2812b_1 = OtherServo;
    using ws2812b_2 = OtherServo;
};

int main() {
    EEProm config{};
    const std::array<uint16_t, 2> angles{123, 3456};
    auto& mapping = config.schottelServoMapping;
    assert(SchottelMapping::valid(mapping));
    auto port1 = SchottelMapping::targets(mapping, 0, angles);
    auto port2 = SchottelMapping::targets(mapping, 1, angles);
    assert(port1[0].index == 0 && port1[0].angle == 123 && port1[1].index == 0xff);
    assert(port2[0].index == 0xff && port2[1].index == 0 && port2[1].angle == 3456);

    mapping = {{{1, 7}, {1, 3}}};
    port1 = SchottelMapping::targets(mapping, 0, angles);
    port2 = SchottelMapping::targets(mapping, 1, angles);
    assert(port1[0].index == 0xff && port1[1].index == 0xff);
    assert(port2[0].index == 7 && port2[0].angle == 123);
    assert(port2[1].index == 3 && port2[1].angle == 3456);

    mapping[1].second = 7;
    assert(!SchottelMapping::valid(mapping));
    port2 = SchottelMapping::targets(mapping, 1, angles);
    assert(port2[0].index == 0xff && port2[1].index == 0xff);
    mapping[1].second = 8;
    assert(!SchottelMapping::valid(mapping));
    mapping[1] = {2, 0};
    assert(!SchottelMapping::valid(mapping));

    using Outputs = ServoOutputs<Devices>;
    Outputs::servo<0>(2);
    Outputs::servo<1>(2);
    std::array<uint16_t, 2> modes{2, 2};
    mapping = {{{1, 3}, {1, 1}}};
    Outputs::updateSchottel(mapping, modes, angles);
    assert(WaveShareServo<0>::targets[0].index == 0xff);
    assert(WaveShareServo<1>::targets[0].index == 3 && WaveShareServo<1>::targets[0].angle == 123);
    assert(WaveShareServo<1>::targets[1].index == 1 && WaveShareServo<1>::targets[1].angle == 3456);
    assert(Outputs::schottelTurns(0, mapping, modes) == 13);
    assert(Outputs::schottelActualPos(1, mapping, modes) == 101);
    mapping[0].second = 7;
    assert(Outputs::schottelActualPos(0, mapping, modes) == 0);

    Outputs::servo<0>(0);
    modes[0] = 0;
    mapping = {{{0, 0}, {1, 1}}};
    Outputs::updateSchottel(mapping, modes, angles);
    assert(OtherServo::updates == 1);
    assert(Outputs::schottelActualPos(0, mapping, modes) == 432);
    assert(WaveShareServo<1>::targets[1].index == 1);
}
