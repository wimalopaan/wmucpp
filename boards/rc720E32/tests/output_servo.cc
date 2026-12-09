#include <array>
#include <cassert>
#include <cstdint>
#include <utility>

#include "output_servo.h"

struct State {
    int active = -1;
    uint16_t value = 0;
    uint8_t channel = 0;
    std::array<uint16_t, 4> settings{};
    std::array<unsigned, 4> calls{};
};

static std::array<State, 2> states{};
static std::array<int, 4> events{};
static unsigned eventCount = 0;

template<int Port, int Mode>
struct Lifecycle {
    Lifecycle() = delete;
    ~Lifecycle() = delete;
    static void init() {
        assert(states[Port].active == -1);
        states[Port].active = Mode;
        events.at(eventCount++) = Mode + 1;
    }
    static void reset() {
        assert(states[Port].active == Mode);
        states[Port].active = -1;
        events.at(eventCount++) = -(Mode + 1);
    }
};

template<int Port, int Mode>
struct Driver : Lifecycle<Port, Mode> {
    static void set(uint16_t v) { states[Port].value = v; }
    static void set(uint8_t ch, uint16_t v) {
        states[Port].channel = ch;
        states[Port].value = v;
    }
    static uint16_t actualPos() { return states[Port].value; }
    static int8_t turns() { return Port + 2; }
    static std::pair<uint8_t, uint8_t> fwVersion() { return {Port, Mode}; }
    static std::pair<uint8_t, uint8_t> hwVersion() { return {Port, Mode + 10}; }
    static void offset(uint16_t v) { states[Port].settings[0] = v; }
    static void speed(uint16_t v) { states[Port].settings[1] = v; }
    static void torque(uint16_t v) { states[Port].settings[2] = v; }
    static void gear(uint16_t v) { states[Port].settings[3] = v; }
    static void zero() { ++states[Port].calls[0]; }
    static void update() { ++states[Port].calls[1]; }
    static void periodic() { ++states[Port].calls[2]; }
    static void ratePeriodic() { ++states[Port].calls[3]; }
};

struct Devices {
    using debug = void;
    using srv1_feetech = Driver<0, 0>;
    using srv2_feetech = Driver<1, 0>;
    using srv1_parallax = Driver<0, 1>;
    using srv2_parallax = Driver<1, 1>;
    using srv1_waveshare = Driver<0, 2>;
    using srv2_waveshare = Driver<1, 2>;
    using srv1_pwm = Driver<0, 3>;
    using srv2_pwm = Driver<1, 3>;
    using srv1_sport = Driver<0, 4>;
    using srv2_sport = Driver<1, 4>;
    using ppm_mpx1 = Driver<0, 5>;
    using ppm_mpx2 = Driver<1, 5>;
    using ws2812b_1 = Lifecycle<0, 6>;
    using ws2812b_2 = Lifecycle<1, 6>;
};

using Outputs = ServoOutputs<Devices>;

template<uint8_t Port>
void switching() {
    for (uint8_t from = 0; from < 8; ++from) {
        for (uint8_t to = 0; to < 8; ++to) {
            eventCount = 0;
            Outputs::servo<Port>(from);
            eventCount = 0;
            Outputs::servo<Port>(to);
            unsigned expected = 0;
            if (from != 7) {
                assert(events[expected++] == -(from + 1));
            }
            if (to != 7) {
                assert(events[expected++] == to + 1);
            }
            assert(eventCount == expected);
            assert(states[Port].active == (to == 7 ? -1 : to));
            assert(states[1 - Port].active == -1);
            if (to < 6) {
                assert((Outputs::fwVersion(Port) == std::pair<uint8_t, uint8_t>{Port, to}));
            }
            else {
                assert((Outputs::fwVersion(Port) == std::pair<uint8_t, uint8_t>{}));
            }
        }
    }
}

int main() {
    switching<0>();
    switching<1>();

    Outputs::servo<0>(0);
    Outputs::servo<1>(3);
    Outputs::set(0, 123);
    Outputs::setChannel(1, 9, 456);
    assert(Outputs::actualPos(0) == 123);
    assert(Outputs::actualPos(1) == 456);
    assert(states[1].channel == 9);
    assert(Outputs::turns(0) == 2 && Outputs::turns(1) == 3);
    assert((Outputs::hwVersion(0) == std::pair<uint8_t, uint8_t>{0, 10}));
    assert((Outputs::hwVersion(1) == std::pair<uint8_t, uint8_t>{1, 13}));
    Outputs::offset<0>(10);
    Outputs::speed<0>(20);
    Outputs::torque<0>(30);
    Outputs::gear<0>(40);
    Outputs::offset<1>(50);
    Outputs::speed<1>(60);
    Outputs::torque<1>(70);
    Outputs::gear<1>(80);
    assert((states[0].settings == std::array<uint16_t, 4>{10, 20, 30, 40}));
    assert((states[1].settings == std::array<uint16_t, 4>{50, 60, 70, 80}));
    Outputs::zero();
    Outputs::update();
    Outputs::periodic();
    Outputs::ratePeriodic();
    assert((states[0].calls == std::array<unsigned, 4>{1, 1, 1, 1}));
    assert(states[0].calls == states[1].calls);

    eventCount = 0;
    Outputs::servo<0>(255);
    assert(eventCount == 0 && states[0].active == 0);
    Outputs::set(2, 999);
    Outputs::setChannel(255, 0, 999);
    assert(Outputs::actualPos(2) == 0);
    assert(Outputs::actualPos(0) == 123 && Outputs::actualPos(1) == 456);

    Outputs::servo<0>(6);
    eventCount = 0;
    Outputs::servo<1>(7);
    assert(states[0].active == 6 && states[1].active == -1);
    Outputs::offset<0>(1);
    Outputs::speed<0>(2);
    Outputs::torque<0>(3);
    Outputs::gear<0>(4);
    Outputs::set(0, 789);
    Outputs::setChannel(0, 0, 789);
    Outputs::zero();
    Outputs::update();
    Outputs::periodic();
    Outputs::ratePeriodic();
    assert(Outputs::actualPos(0) == 0);
    assert(Outputs::turns(0) == 0);
    assert((Outputs::hwVersion(0) == std::pair<uint8_t, uint8_t>{}));
    assert((states[0].settings == std::array<uint16_t, 4>{10, 20, 30, 40}));
    assert(states[0].value == 123 && states[1].value == 456);
    assert((states[0].calls == std::array<unsigned, 4>{1, 1, 1, 1}));
    assert(states[0].calls == states[1].calls);
    eventCount = 0;
    Outputs::servo<0>(7);
    assert(eventCount == 1 && events[0] == -7);
    assert(Outputs::actualPos(1) == 0);
}
