#include <array>
#include <cassert>
#include <cstdint>

#include "port_aux1.h"
#include "port_aux2.h"
#include "port_bus.h"
#include "port_enc1.h"
#include "port_enc2.h"
#include "port_sm1.h"
#include "port_sm2.h"

struct Event {
    int group;
    int driver;
    bool init;
    bool operator==(const Event&) const = default;
};

struct State {
    int active = -1;
    unsigned periods = 0;
    unsigned ratePeriods = 0;
    unsigned forwards = 0;
    uint32_t baud = 0;
    bool inverted = true;
    bool halfDuplex = false;
};

static std::array<State, 7> states{};
static std::array<Event, 4> events{};
static unsigned eventCount = 0;

template<int Group, int Id>
struct BareDriver {
    BareDriver() = delete;
    ~BareDriver() = delete;
    static void init() {
        auto& state = states[Group];
        assert(state.active == -1);
        state.active = Id;
        state.inverted = true;
        state.halfDuplex = false;
        state.baud = 0;
        events.at(eventCount++) = {Group, Id, true};
    }
    static void reset() {
        assert(states[Group].active == Id);
        states[Group].active = -1;
        events.at(eventCount++) = {Group, Id, false};
    }
};

template<int Group, int Id>
struct Driver : BareDriver<Group, Id> {
    static void periodic() { ++states[Group].periods; }
    static void ratePeriodic() { ++states[Group].ratePeriods; }
};

template<int Group>
struct SBus : Driver<Group, 0> {
    static void invert(bool on) {
        assert(states[Group].active == 0);
        states[Group].inverted = on;
    }
};

struct Bus : Driver<2, 0> {
    static void baud(uint32_t value) {
        assert(states[2].active == 0);
        states[2].baud = value;
    }
    static void setHalfDuplex(bool on) {
        assert(states[2].active == 0 && states[2].baud == 400'000);
        states[2].halfDuplex = on;
    }
    static void forwardPacket(volatile uint8_t*, uint16_t) { ++states[2].forwards; }
};

struct Devices {
    using debug = void;
#ifndef USE_SWD
    using sbus1 = SBus<0>;
    using hwext1 = Driver<0, 1>;
    using pulse_in = Driver<0, 2>;
#endif
    using sbus2 = SBus<1>;
    using hwext2 = Driver<1, 1>;
    using relay_bus = Bus;
    using enc1 = Driver<3, 0>;
    using enc2 = Driver<4, 0>;
    using sm1 = Driver<5, 0>;
    using sm2 = BareDriver<6, 0>;
};

template<typename Port, int Group, std::size_t N>
void switching(const std::array<int, N>& drivers) {
    for (uint8_t from = 0; from < N; ++from) {
        for (uint8_t to = 0; to < N; ++to) {
            eventCount = 0;
            Port::set(from);
            eventCount = 0;
            Port::set(to);
            unsigned expected = 0;
            if (drivers[from] >= 0) {
                assert((events.at(expected++) == Event{Group, drivers[from], false}));
            }
            if (drivers[to] >= 0) {
                assert((events.at(expected++) == Event{Group, drivers[to], true}));
            }
            assert(eventCount == expected && states[Group].active == drivers[to]);
            if ((Group < 2) && (drivers[to] >= 0) && (to < 2)) {
                assert(states[Group].inverted == (to == 0));
            }
            if ((Group == 2) && (drivers[to] >= 0)) {
                assert(states[Group].baud == 400'000);
                assert(states[Group].halfDuplex == (to == 1));
            }
        }
    }
    eventCount = 0;
    Port::set(0);
    Port::periodic();
    Port::ratePeriodic();
    constexpr bool hasCallbacks = Group != 6;
    const unsigned calls = (drivers[0] >= 0 && hasCallbacks) ? 1 : 0;
    assert(states[Group].periods == calls && states[Group].ratePeriods == calls);
    eventCount = 0;
    Port::set(255);
    assert(eventCount == (drivers[0] >= 0 ? 1u : 0u));
    assert(states[Group].active == -1);
    Port::periodic();
    Port::ratePeriodic();
    assert(states[Group].periods == calls && states[Group].ratePeriods == calls);
}

int main() {
#ifdef USE_SWD
    switching<Auxes1<Devices>, 0>(std::array{-1, -1, -1, -1, -1});
#else
    switching<Auxes1<Devices>, 0>(std::array{0, 0, 1, 2, -1});
#endif
    switching<Auxes2<Devices>, 1>(std::array{0, 0, 1, -1});
    switching<Busses<Devices>, 2>(std::array{0, 0, -1});
    switching<Enc1s<Devices>, 3>(std::array{0, -1});
    switching<Enc2s<Devices>, 4>(std::array{0, -1});
    switching<Smes1<Devices>, 5>(std::array{0, -1});
    switching<Smes2<Devices>, 6>(std::array{0, -1});

    using Ports = Busses<Devices>;
    volatile uint8_t packet[3]{};
    Ports::forwardPacket(packet, 3);
    assert(states[2].forwards == 0);
    eventCount = 0;
    Ports::set(0);
    Ports::forwardPacket(packet, 3);
    assert(states[2].forwards == 1);
    Ports::set(2);
    Ports::forwardPacket(packet, 3);
    assert(states[2].forwards == 1);
}
