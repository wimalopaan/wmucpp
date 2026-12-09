#include <array>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <utility>

#include "etl/ranged.h"
#include "rc/rc_2.h"
#include "output_aux.h"
#include "output_esc.h"
#include "output_relay.h"

struct Event {
    int group;
    int driver;
    bool init;
    bool operator==(const Event&) const = default;
};

struct State {
    int active = -1;
    uint16_t value = 0;
    std::array<uint16_t, 16> channels{};
    unsigned updates = 0;
    unsigned periods = 0;
    unsigned ratePeriods = 0;
    unsigned forwards = 0;
    unsigned commands = 0;
    unsigned pings = 0;
    bool sbus2 = false;
    bool positive = false;
    bool periodicPulse = false;
};

static std::array<State, 5> states{};
static std::array<Event, 8> events{};
static unsigned eventCount = 0;

template<int Group, int Id>
struct BasicDriver {
    BasicDriver() = delete;
    ~BasicDriver() = delete;
    static void init() {
        assert(states[Group].active == -1);
        states[Group].active = Id;
        events.at(eventCount++) = {Group, Id, true};
    }
    static void reset() {
        assert(states[Group].active == Id);
        states[Group].active = -1;
        events.at(eventCount++) = {Group, Id, false};
    }
    static void update() { ++states[Group].updates; }
    static void periodic() { ++states[Group].periods; }
    static void ratePeriodic() { ++states[Group].ratePeriods; }
};

template<int Group, int Id>
struct Driver : BasicDriver<Group, Id> {
    static void set(uint16_t v) { states[Group].value = v; }
    static void set(uint8_t ch, uint16_t v) { states[Group].channels[ch] = v; }
    static uint16_t value(uint8_t ch) { return states[Group].channels[ch]; }
    static uint16_t current() { return Group + 10; }
    static uint16_t rpm() { return Group + 20; }
    static uint16_t voltage() { return Group + 30; }
    static uint16_t temp() { return Group + 40; }
    static std::pair<uint8_t, uint8_t> fwVersion() { return {Group, Id}; }
    static std::pair<uint8_t, uint8_t> hwVersion() { return {Group, Id + 10}; }
    static void forwardPacket(const volatile uint8_t*, uint16_t) { ++states[Group].forwards; }
#ifdef USE_EXTRA_FORWARDS
    static void forwardPacket(std::byte, const std::array<uint8_t, 64>&, uint16_t) {
        ++states[Group].forwards;
    }
    static void command(const std::array<uint8_t, 64>&, uint16_t) { ++states[Group].commands; }
    static void ping() { ++states[Group].pings; }
#endif
};

struct SBus : Driver<2, 0> {
    static void activateSBus2(bool on) {
        assert(states[2].active == 0);
        states[2].sbus2 = on;
    }
};

struct Pulse : Driver<2, 2> {
    static void positive(bool pos, bool per = true) {
        assert(states[2].active == 2);
        states[2].positive = pos;
        states[2].periodicPulse = per;
    }
};

struct Storage {
    struct Config {
        std::array<uint8_t, 2> out_mode_esc;
    };
    static inline Config eeprom{{1, 3}};
};

struct Devices {
    using debug = void;
    using storage = Storage;
    using esc1_pwm = Driver<0, 0>;
    using esc2_pwm = Driver<1, 0>;
    using esc32_1 = Driver<0, 1>;
    using esc32_2 = Driver<1, 1>;
    using esc32ascii_1 = Driver<0, 2>;
    using esc32ascii_2 = Driver<1, 2>;
    using vesc_1 = Driver<0, 3>;
    using vesc_2 = Driver<1, 3>;
    using esc1_sbus = Driver<0, 4>;
    using esc2_sbus = Driver<1, 4>;
    using bt2 = BasicDriver<1, 6>;
    using sbus1 = SBus;
    using relay1 = Driver<2, 1>;
    using pulse_in = Pulse;
    using ibus_in = Driver<2, 3>;
    using sbus_in = Driver<2, 4>;
    using sumdv3_in = Driver<2, 5>;
    using sumdv3_out = BasicDriver<2, 6>;
    using relay_aux = Driver<3, 0>;
    using gps_aux = BasicDriver<3, 1>;
    using sbus_aux = Driver<3, 2>;
    using bt = Driver<3, 3>;
    using sport_aux = BasicDriver<4, 0>;
};

using Escs = EscOutputs<Devices>;
using Relay = Relays<Devices>;
using Aux = Auxes<Devices>;

static void expectEvent(unsigned index, int group, int driver, bool init) {
    assert((events.at(index) == Event{group, driver, init}));
}

template<uint8_t Port>
void escSwitching() {
    for (uint8_t from = 0; from < 7; ++from) {
        for (uint8_t to = 0; to < 7; ++to) {
            eventCount = 0;
            Escs::esc<Port>(from);
            eventCount = 0;
            Escs::esc<Port>(to);
            unsigned expected = 0;
            if ((from < 5) || ((Port == 1) && (from == 6))) {
                expectEvent(expected++, Port, from, false);
            }
            const bool enabled = (to < 5) || ((Port == 1) && (to == 6));
            if (enabled) {
                expectEvent(expected++, Port, to, true);
            }
            assert(eventCount == expected);
            assert(states[Port].active == (enabled ? to : -1));
            assert(states[1 - Port].active == -1);
        }
    }
    eventCount = 0;
    Escs::esc<Port>(5);
}

void relaySwitching() {
    constexpr std::array<int, 11> drivers{0, 1, 0, 2, 2, 2, 3, 4, 5, 6, -1};
    for (uint8_t from = 0; from < drivers.size(); ++from) {
        for (uint8_t to = 0; to < drivers.size(); ++to) {
            eventCount = 0;
            Relay::set(from);
            eventCount = 0;
            Relay::set(to);
            unsigned expected = 0;
            if (drivers[from] >= 0) {
                expectEvent(expected++, 2, drivers[from], false);
            }
            if (drivers[to] >= 0) {
                expectEvent(expected++, 2, drivers[to], true);
            }
            assert(eventCount == expected && states[2].active == drivers[to]);
            if ((to == 0) || (to == 2)) {
                assert(states[2].sbus2 == (to == 2));
            }
            if ((to >= 3) && (to <= 5)) {
                assert(states[2].positive == (to != 3));
                assert(states[2].periodicPulse == (to != 5));
            }
        }
    }
}

void auxSwitching() {
    for (uint8_t from = 0; from < 5; ++from) {
        for (uint8_t to = 0; to < 5; ++to) {
            eventCount = 0;
            Aux::set(from);
            eventCount = 0;
            Aux::set(to);
            unsigned expected = 0;
            if (from != 4) {
                expectEvent(expected++, 3, from, false);
            }
            if (from == 2) {
                expectEvent(expected++, 4, 0, false);
            }
            if (to != 4) {
                expectEvent(expected++, 3, to, true);
            }
            if (to == 2) {
                expectEvent(expected++, 4, 0, true);
            }
            assert(eventCount == expected);
            assert(states[3].active == (to == 4 ? -1 : to));
            assert(states[4].active == (to == 2 ? 0 : -1));
        }
    }
}

template<typename Output>
void forward() {
#ifdef USE_EXTRA_FORWARDS
    const std::array<uint8_t, 64> data{};
    Output::forwardPacket(std::byte{1}, data, 3);
    Output::command(data, 3);
    Output::ping();
#else
    const volatile uint8_t data[3]{};
    Output::forwardPacket(data, 3);
#endif
}

int main() {
    escSwitching<0>();
    escSwitching<1>();
    relaySwitching();
    auxSwitching();

    eventCount = 0;
    Escs::esc<0>(1);
    Escs::esc<1>(3);
    Escs::stop();
    assert(states[0].value == 991 && states[1].value == 992);
    for (unsigned ch = 0; ch < 16; ++ch) {
        assert(states[0].channels[ch] == 992 && states[1].channels[ch] == 992);
    }
    assert((Escs::fwVersion(0) == std::pair<uint8_t, uint8_t>{0, 1}));
    assert((Escs::hwVersion(1) == std::pair<uint8_t, uint8_t>{1, 13}));
    assert(Escs::current(0) == 10 && Escs::rpm(1) == 21);
    assert(Escs::voltage(0) == 30 && Escs::temp(1) == 41);
    Escs::set(2, 0);
    Escs::setChannel(255, 0, 0);
    assert(Escs::current(255) == 0);
    eventCount = 0;
    Escs::esc<0>(255);
    assert(eventCount == 0 && states[0].active == 1);
    Escs::esc<0>(6);
    Escs::esc<1>(6);
    assert(states[0].active == -1 && states[1].active == 6);
    assert(Escs::current(1) == 0 && Escs::rpm(1) == 0);
    assert(Escs::voltage(1) == 0 && Escs::temp(1) == 0);
    assert((Escs::fwVersion(1) == std::pair<uint8_t, uint8_t>{}));
    assert((Escs::hwVersion(0) == std::pair<uint8_t, uint8_t>{}));
    Escs::set(1, 0);
    Escs::setChannel(1, 0, 0);
    Escs::periodic();
    Escs::ratePeriodic();
    assert(states[0].periods == 0 && states[1].periods == 1);
    assert(states[1].ratePeriods == 1 && states[1].value == 992);

    eventCount = 0;
    Relay::set(1);
    Relay::setChannel(7, 123);
    assert(Relay::value(7) == 123);
    forward<Relay>();
    Relay::update();
    Relay::periodic();
    Relay::ratePeriodic();
    assert(states[2].forwards == 1 && states[2].updates == 1);
    assert(states[2].periods == 1 && states[2].ratePeriods == 1);
    Relay::set(9);
    Relay::setChannel(7, 456);
    forward<Relay>();
    assert(Relay::value(7) == 992 && states[2].channels[7] == 123);
    assert(states[2].forwards == 1);
    eventCount = 0;
    Relay::set(255);
    assert(eventCount == 1 && states[2].active == -1 && Relay::value(0) == 992);

    eventCount = 0;
    Aux::set(2);
    forward<Aux>();
    Aux::update();
    Aux::periodic();
    Aux::ratePeriodic();
    assert(states[3].forwards == 1 && states[4].forwards == 0);
    assert(states[3].updates == 1 && states[4].updates == 0);
    assert(states[3].periods == 1 && states[4].periods == 1);
    assert(states[3].ratePeriods == 1 && states[4].ratePeriods == 1);
    eventCount = 0;
    Aux::set(255);
    assert(eventCount == 0 && states[3].active == 2 && states[4].active == 0);
    Aux::set(1);
    forward<Aux>();
    Aux::periodic();
    assert(states[3].forwards == 1 && states[4].periods == 1);
#ifdef USE_EXTRA_FORWARDS
    assert(states[2].pings == 1 && states[2].commands == 1);
    assert(states[3].pings == 1 && states[3].commands == 1);
#endif
    eventCount = 0;
    Aux::set(4);
    Escs::esc<1>(5);
}
