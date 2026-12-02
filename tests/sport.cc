#include <array>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <type_traits>
#include <vector>

#include <etl/meta.h>

constexpr std::byte operator""_B(unsigned long long value) {
    return std::byte(value);
}
constexpr const char* operator""_pgm(const char* text, size_t) {
    return text;
}

namespace AVR {
    struct HalfDuplex {};
    struct FullDuplex {};
    struct NoPin {
        static void toggle() {}
    };
    template<unsigned Value> struct BaudRate {};
}
namespace etl {
    template<typename T, T Low, T High>
    struct uint_ranged_circular {
        operator T() const { return value; }
        void operator++() { value = value == High ? Low : value + 1; }
        T value = Low;
    };
    template<typename T, size_t N>
    constexpr bool isSet(const std::array<T, N>& values) {
        for (size_t i = 0; i < N; ++i)
            for (size_t j = i + 1; j < N; ++j)
                if (values[i] == values[j]) return false;
        return true;
    }
    template<unsigned N, typename T>
    constexpr std::byte nth_byte(T value) {
        return std::byte((value >> (N * 8)) & 0xff);
    }
}

#include <external/sbus/sport.h>

#define DEFAULT_ADDRESS 0
#define SPORT_APP 0x51
#define SPortCommandCallback RcmultiswitchCallback
#include "../boards/rcmultiswitch/sport_cb.h"
#undef SPortCommandCallback
#define SPortCommandCallback SuperSimpleCallback
#include "../boards/rcsupersimplemultiswitch/sport_cb.h"
#undef SPortCommandCallback

using Data = std::array<std::byte, 7>;

template<int N>
struct Leds {
    static inline uint8_t state = 0;
    static void set(uint8_t index, bool on) {
        const uint8_t mask = 1 << index;
        if (on) state |= mask;
        else state &= ~mask;
    }
};
struct RcConfig {
    using debug = void;
    using leds = Leds<0>;
};
struct SuperConfig {
    using debug = void;
    using ledGroups = Meta::List<Leds<1>, Leds<2>>;
};
struct LegacySuperConfig {
    using debug = void;
    using ledGroups = Meta::List<Leds<3>>;
};
using RcCallback = RcmultiswitchCallback<RcConfig>;
using SuperCallback = SuperSimpleCallback<SuperConfig>;
using LegacyCallback = SuperSimpleCallback<LegacySuperConfig>;

template<typename PA>
struct Uart {
    static constexpr unsigned sendQLength = 16;
    static inline std::vector<std::byte> sent;
    static inline bool transmitting = false;
    template<typename Baud> static void initHDInv() {}
    static void periodic() {}
    static void enableTransmit() { transmitting = true; }
    static void enableReceive() { transmitting = false; }
    static bool isIdle() { return true; }
    static bool put(std::byte value) {
        assert(transmitting);
        sent.push_back(value);
        return true;
    }
};
struct Timer {
    static constexpr auto intervall = std::chrono::microseconds{500};
};
template<unsigned Value>
struct Provider {
    static constexpr auto valueId = External::SPort::ValueId::DIY;
    static uint32_t value() { return Value; }
};
template<int N>
struct Recorder {
    static inline std::vector<Data> received;
    static void decode(const Data& data) { received.push_back(data); }
};
template<typename Callback, unsigned Value = 1234>
using Sensor = External::SPort2::Sensor<External::SPort2::SensorId::ID1,
                                      Uart, Timer, Meta::List<Provider<Value>>, Callback>;

Data command(uint8_t address, uint16_t state, uint8_t app = SPORT_APP, uint8_t type = 0x31) {
    return {std::byte{type}, std::byte{address}, std::byte{app},
            std::byte(state & 0xff), std::byte(state >> 8), 0x00_B, 0x00_B};
}

std::vector<std::byte> encode(const Data& data) {
    std::vector<std::byte> result;
    auto append = [&](std::byte value) {
        if (value == 0x7d_B || value == 0x7e_B) {
            result.push_back(0x7d_B);
            result.push_back(value ^ 0x20_B);
        }
        else result.push_back(value);
    };
    unsigned sum = 0;
    for (auto value : data) {
        sum += unsigned(value);
        sum = (sum & 0xff) + (sum >> 8);
        append(value);
    }
    append(std::byte(0xff - sum));
    return result;
}

template<typename S>
void feed(const std::vector<std::byte>& bytes) {
    for (auto value : bytes) S::ProtocollAdapter::process(value);
}
template<typename S>
void send(const Data& data, std::byte physicalId = 0x00_B) {
    feed<S>({0x7e_B, physicalId});
    feed<S>(encode(data));
}
template<typename S>
void ticks(unsigned count) {
    for (unsigned i = 0; i < count; ++i) S::ratePeriodic();
}

void checkOutputs() {
    using Rc = Sensor<RcCallback>;
    send<Rc>(command(0, 0x4444));
    assert(Leds<0>::state == 0xaa);
    for (const auto& data : {command(0, 0x1111, SPORT_APP, 0x10),
                             command(0, 0x1111, SPORT_APP + 1),
                             command(1, 0x1111)}) {
        send<Rc>(data);
        assert(Leds<0>::state == 0xaa);
        RcCallback::decode(data);
        assert(Leds<0>::state == 0xaa);
    }
    send<Rc>(command(0, 0x1111), 0xa1_B);
    assert(Leds<0>::state == 0xaa);
    send<Rc>(command(0, 0));
    assert(Leds<0>::state == 0);

    using Super = Sensor<SuperCallback>;
    SuperCallback::address(42);
    send<Super>(command(42, 0x4444));
    send<Super>(command(43, 0x3333));
    assert(Leds<1>::state == 0xaa);
    assert(Leds<2>::state == 0x55);
    for (const auto& data : {command(41, 0xffff), command(44, 0xffff),
                             command(42, 0xffff, SPORT_APP + 1),
                             command(43, 0xffff, SPORT_APP, 0x10)}) {
        send<Super>(data);
        SuperCallback::decode(data);
        assert(Leds<1>::state == 0xaa);
        assert(Leds<2>::state == 0x55);
    }
    send<Super>(command(43, 0));
    assert(Leds<1>::state == 0xaa && Leds<2>::state == 0);
    SuperCallback::address(255);
    send<Super>(command(0, 0xffff));
    assert(Leds<1>::state == 0xaa && Leds<2>::state == 0);
    send<Super>(command(255, 0));
    assert(Leds<1>::state == 0);

    LegacyCallback::address(4);
    LegacyCallback::decode(command(4, 0xffff));
    LegacyCallback::decode(command(5, 0));
    assert(Leds<3>::state == 0xff);
}

void checkParser() {
    using S = Sensor<Recorder<0>>;
    auto& received = Recorder<0>::received;
    for (const auto& data : {command(0x7d, 0x7e7d), command(0x7e, 0x7d7e),
                             command(0, 0), command(0, 0xfe)}) {
        send<S>(data);
        assert(received.back() == data);
    }
    const auto count = received.size();
    send<S>(command(0, 0x4444, SPORT_APP, 0x10));
    assert(received.size() == count);
    assert(S::ProtocollAdapter::commands() == count);

    auto bad = encode(command(0, 1));
    bad.back() = 0x00_B;
    const auto errors = S::ProtocollAdapter::errors();
    feed<S>({0x7e_B, 0x00_B});
    feed<S>(bad);
    assert(received.size() == count);
    assert(S::ProtocollAdapter::errors() == errors + 1);
    send<S>(command(0, 1));
    assert(received.size() == count + 1);

    feed<S>({0x7e_B, 0x00_B, 0x31_B, 0x7d_B});
    send<S>(command(0, 0x55));
    assert(received.size() == count + 2 && received.back() == command(0, 0x55));

    const auto beforeTimeout = S::ProtocollAdapter::errors();
    feed<S>({0x7e_B, 0x00_B, 0x31_B, 0x7d_B});
    ticks<S>(23);
    assert(S::ProtocollAdapter::errors() == beforeTimeout);
    ticks<S>(1);
    feed<S>(encode(command(0, 0x1111)));
    assert(received.size() == count + 2);
    assert(S::ProtocollAdapter::errors() == beforeTimeout + 1);
    send<S>(command(0, 0x1111));
    assert(received.size() == count + 3);

    const auto beforeRequestTimeout = S::ProtocollAdapter::errors();
    feed<S>({0x7e_B});
    ticks<S>(23);
    assert(S::ProtocollAdapter::errors() == beforeRequestTimeout);
    ticks<S>(1);
    assert(S::ProtocollAdapter::errors() == beforeRequestTimeout + 1);
    feed<S>({0x00_B});
    feed<S>(encode(command(0, 0xffff)));
    assert(received.size() == count + 3);
    send<S>(command(0, 0x2222));
    assert(received.size() == count + 4);

    const auto beforeEscape = S::ProtocollAdapter::errors();
    feed<S>({0x7e_B, 0x00_B, 0x31_B, 0x7d_B, 0x00_B});
    assert(S::ProtocollAdapter::errors() == beforeEscape + 1);
    send<S>(command(0, 0xffff));
    assert(received.size() == count + 5);
}

template<unsigned Value>
void checkReply() {
    using S = Sensor<Recorder<Value>, Value>;
    using U = S::uart;
    feed<S>({0x7e_B, 0x00_B});
    ticks<S>(1);
    S::periodic();
    assert(!U::transmitting && U::sent.empty());
    ticks<S>(1);
    for (unsigned i = 0; i < 4; ++i) S::periodic();
#ifdef SPORT_NORESPONSE
    assert(U::sent.empty());
#else
    auto expected = command(0, Value, SPORT_APP, 0x10);
    assert(U::sent == encode(expected));
#endif
    assert(!U::transmitting);
    send<S>(command(0, 0x1234));
    assert(Recorder<Value>::received.size() == 1);
}

void checkPackages() {
    using S = Sensor<Recorder<1>>;
    for (unsigned i = 0; i < 256; ++i) feed<S>({0x7e_B, 0x00_B});
    assert(S::ProtocollAdapter::packages<false>() == 256);
    assert(S::ProtocollAdapter::packages() == 256);
    assert(S::ProtocollAdapter::packages() == 0);
    feed<S>({0x7e_B, 0xa1_B});
    assert(S::ProtocollAdapter::packages() == 0);
}

int main() {
    checkOutputs();
    checkParser();
    checkPackages();
    checkReply<0x20>();
    checkReply<0x21>();
    checkReply<0x7e7d>();
    std::cout << "S.Port parser and MultiSwitch decoder tests passed\n";
}
