#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <type_traits>

struct DefaultMcu {};

namespace IO {
    template<typename T, typename... Args>
    void outl(Args...) {}
}
namespace Debug {
    template<typename T> struct Scoped {};
}
namespace etl {
    template<typename T>
    struct Event {
        volatile T value{};
        void operator=(T v) volatile { value = v; }
        bool is(T v) volatile {
            if (value != v) return false;
            value = T{};
            return true;
        }
    };
}
namespace External {
    template<typename Timer>
    struct Tick {
        constexpr Tick() = default;
        constexpr Tick(std::chrono::milliseconds) {}
        void operator++() {}
        template<typename F> void on(Tick, F f) { f(); }
        void reset() {}
    };
}
namespace Mcu::Arm::Atomic {
    template<typename F> void access(F f) { f(); }
}
namespace Mcu::Stm {
    namespace Uarts {
        enum class Mode { HalfDuplex, FullDuplex };
    }
    namespace AlternateFunctions {
        struct TX {};
        struct RX {};
        template<typename Pin, typename Uart, typename Direction>
        inline constexpr uint8_t mapper_v = 4;
    }
    namespace V4 {
        template<uint8_t N, typename Config, typename MCU>
        struct Uart {
            static inline int receiveRestarts = 0;
            static inline int initCount = 0;
            static inline int resetCount = 0;
            static inline std::array<uint8_t, 64> buffer{};
            static inline uint16_t sent = 0;
            static void init() { ++initCount; }
            static void reset() { ++resetCount; }
            template<bool Enable> static void rxEnable() { if constexpr (Enable) ++receiveRestarts; }
            template<typename F> static void fillSendBuffer(F f) { sent = f(buffer); }
            template<typename F> static void readBuffer(F f) { f(buffer); }
            struct Isr {
                template<typename F> static void onTransferComplete(F f) {
                    f();
                    if constexpr (Config::mode == Uarts::Mode::HalfDuplex) rxEnable<true>();
                }
                template<typename F> static void onIdle(F f) { f(buffer.data(), 4); }
            };
        };
    }
}
namespace RC::Protokoll::Crsf::V4 {
    inline constexpr uint32_t baudrate = 420000;
    template<typename... Args> void pack(Args&&...) {}
}

#include "../../../include_stm32/rc/package_relay_3.h"

template<int N>
struct Pin {
    static inline int af = 0;
    static inline int pullups = 0;
    static inline int analogs = 0;
    static void afunction(uint8_t value) { af = value; }
    template<bool Enable> static void pullup() { if constexpr (Enable) ++pullups; }
    static void analog() { ++analogs; }
};
struct RxDma {};
struct TxDma {};
struct Source {
    static std::array<uint16_t, 16> values() { return {}; }
};
struct Destination {
    static inline int received = 0;
    static void enqueue(const auto&) { ++received; }
};
struct Config {
    using src = Source;
    using dest = Destination;
    using clock = void;
    using systemTimer = void;
    using debug = void;
    using tp = void;
    using rxpin = Pin<1>;
    using txpin = Pin<0>;
    using dmaChRead = RxDma;
    using dmaChWrite = TxDma;
};
struct HalfConfig : Config {
    using rxpin = Pin<2>;
    using txpin = Pin<2>;
    using dmaChWrite = void;
};
using FullRelay = RC::Protokoll::Crsf::V5::PacketRelay<4, Config>;
using HalfRelay = RC::Protokoll::Crsf::V5::PacketRelay<102, HalfConfig>;

int main() {
    FullRelay::init();
    assert(Pin<0>::af == 4 && Pin<1>::af == 4);
    assert(Pin<0>::pullups == 1 && Pin<1>::pullups == 1);
    FullRelay::Isr::onTransferComplete([]{});
    assert(FullRelay::uart::receiveRestarts == 0);
    FullRelay::ratePeriodic();
    FullRelay::uart::buffer[0] = 0xc8;
    FullRelay::Isr::onIdle([]{});
    FullRelay::periodic();
    assert(Destination::received == 1);
    const uint8_t packet[] = {0xc8, 2, 1, 0};
    FullRelay::forwardPacket(packet, sizeof(packet));
    assert(FullRelay::uart::sent == sizeof(packet));
    assert(std::equal(std::begin(packet), std::end(packet), FullRelay::uart::buffer.begin()));
    FullRelay::reset();
    assert(Pin<0>::analogs == 1 && Pin<1>::analogs == 1);
    FullRelay::Isr::onTransferComplete([]{ assert(false); });
    assert(FullRelay::uart::resetCount == 1);

    HalfRelay::init();
    assert(Pin<2>::af == 4 && Pin<2>::pullups == 1);
    HalfRelay::Isr::onTransferComplete([]{});
    assert(HalfRelay::uart::receiveRestarts > 0);
    HalfRelay::reset();
    assert(Pin<2>::analogs == 1);
}
