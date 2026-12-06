#include <mcu/avr.h>
#include <etl/algorithm.h>
#include <etl/output.h>
#include <etl/meta.h>
#include <external/sbus/sport.h>
#include <mcu/internals/reset.h>
#include <external/hal/temperature.h>
#include <etl/event.h>

namespace AVR {
    template<>
    struct SigRow<DefaultMcuType> {
        static int32_t temperatureCelsius(const uint16_t raw) {
            return detail::temperatureCelsiusTiny(raw, 0, 128);
        }
    };
}

#define DEFAULT_ADDRESS 0
#define SPORT_APP 0x51
#include "../../rcsupersimplemultiswitch/sport_cb.h"
using namespace std::literals::chrono;
#include "../../rcsupersimplemultiswitch/gfsm.h"

namespace {
    using namespace std::literals::chrono;
    using External::SPort2::SensorId;

    void print(const char* text) {
        for (; *text; ++text) {
            while (!(UCSR0A & (1 << UDRE0))) {}
            UDR0 = *text;
        }
    }

    void expect(bool condition, const char* message) {
        if (!condition) {
            print("SPORT split: FAIL: ");
            print(message);
            print("\n");
            for (;;) {}
        }
    }

    struct Timer {
        static inline constexpr auto intervall = 1_ms;
    };

    template<typename PA>
    struct Uart {
        static inline constexpr uint8_t sendQLength = 16;
        static inline std::array<std::byte, 16> sent{};
        static inline uint8_t count{};
        static inline uint8_t transmitCalls{};
        template<typename Baud>
        static void initHDInv() {}
        static void periodic() {}
        static void enableTransmit() { ++transmitCalls; }
        static void enableReceive() {}
        static bool isIdle() { return true; }
        static void put(std::byte byte) {
            expect(count < sent.size(), "reply buffer overflow");
            sent[count++] = byte;
        }
    };

    template<uint8_t N>
    struct Outputs {
        static inline std::array<bool, 8> state{};
        static void set(uint8_t index, bool on) { state[index] = on; }
    };

    template<uint8_t N>
    struct Config {
        using debug = etl::basic_ostream<void>;
        using ledGroups = Meta::List<Outputs<N>>;
    };

    template<uint8_t N>
    struct Callback : SPortCommandCallback<Config<N>> {
        static inline uint8_t calls{};
        static void decode(const std::array<std::byte, 7>& data) {
            ++calls;
            SPortCommandCallback<Config<N>>::decode(data);
        }
    };

    template<uint8_t N>
    struct Provider {
        static inline volatile AVR::detail::WatchDogResetCounter resets{};
        static inline int16_t celsius{23};
        static inline bool valid{};
        static auto valueId() {
            return External::SPort2::ValueId(0x5200 + Callback<N>::address());
        }
        static uint32_t value() {
            return External::Hal::temperatureSensorValue(resets.count, celsius, valid);
        }
    };

    template<typename PA>
    void poll(SensorId id) {
        PA::process(0x7e_B);
        PA::process(std::byte(id));
    }

    template<typename PA>
    void command(uint8_t address, bool valid = true) {
        const std::array<std::byte, 7> data{0x31_B, std::byte(address), 0x51_B, 1_B, 0_B, 0_B, 0_B};
        uint16_t checksum = 0;
        auto send = [](std::byte byte) {
            if (byte == 0x7d_B || byte == 0x7e_B) {
                PA::process(0x7d_B);
                PA::process(byte ^ 0x20_B);
            }
            else {
                PA::process(byte);
            }
        };
        for (auto byte : data) {
            checksum += uint8_t(byte);
            checksum += checksum >> 8;
            checksum &= 0xff;
            send(byte);
        }
        send(std::byte((0xff - checksum) ^ (valid ? 0 : 1)));
    }

    template<typename Sensor>
    void finishPoll() {
        Sensor::ratePeriodic();
        for (uint8_t i = 0; i < 3; ++i) {
            Sensor::periodic();
        }
    }

    template<typename UART>
    void checkReply(uint8_t address, uint32_t expectedValue) {
#ifdef SPORT_NORESPONSE
        (void)address;
        (void)expectedValue;
        expect(UART::count == 0 && UART::transmitCalls == 0, "NORESPONSE enabled transmitter");
#else
        std::array<std::byte, 8> data{};
        uint8_t count = 0;
        bool escaped = false;
        for (uint8_t i = 0; i < UART::count; ++i) {
            auto byte = UART::sent[i];
            if (escaped) {
                byte ^= 0x20_B;
                escaped = false;
            }
            else if (byte == 0x7d_B) {
                escaped = true;
                continue;
            }
            expect(count < data.size(), "reply too long");
            data[count++] = byte;
        }
        expect(count == 8 && !escaped, "reply length or escaping");
        expect(data[0] == 0x10_B && data[1] == std::byte(address) && data[2] == 0x52_B,
               "recognition App-ID does not match address");
        for (uint8_t i = 0; i < 4; ++i) {
            expect(data[3 + i] == std::byte(expectedValue >> (8 * i)),
                   "recognition value is not the reset count");
        }
        uint16_t checksum = 0;
        for (auto byte : data) {
            checksum += uint8_t(byte);
            checksum += checksum >> 8;
            checksum &= 0xff;
        }
        expect(checksum == 0xff, "reply checksum");
#endif
        UART::count = 0;
        UART::transmitCalls = 0;
    }

    template<uint8_t N, SensorId CommandID, SensorId ReplyID>
    void checkSplit() {
        using Sensor = External::SPort2::Sensor<ReplyID, Uart, Timer, Meta::List<Provider<N>>,
                                               Callback<N>, AVR::NoPin, CommandID>;
        using PA = Sensor::ProtocollAdapter;
        using UART = Sensor::uart;
        Provider<N>::resets.update(true, false);
        Provider<N>::valid = false;
        Sensor::init();
        poll<PA>(CommandID);
        finishPoll<Sensor>();
        expect(UART::count == 0 && UART::transmitCalls == 0, "command poll enabled transmitter");

        for (auto address : std::array<uint8_t, 4>{0x7d, 0x7e, 200, 255}) {
            Callback<N>::address(address);
            poll<PA>(CommandID);
            command<PA>(address);
            expect(Outputs<N>::state[0], "write command did not switch output");
            Outputs<N>::state[0] = false;
            finishPoll<Sensor>();
            expect(UART::count == 0 && UART::transmitCalls == 0, "write command produced reply");

            const auto calls = Callback<N>::calls;
            poll<PA>(ReplyID);
            command<PA>(address);
            expect(Callback<N>::calls == calls && !Outputs<N>::state[0], "sensor ID accepted write");
            poll<PA>(SensorId::ID28);
            command<PA>(address);
            expect(Callback<N>::calls == calls, "foreign ID accepted write");
            poll<PA>(CommandID);
            command<PA>(address, false);
            expect(Callback<N>::calls == calls && !Outputs<N>::state[0], "bad CRC accepted");

            poll<PA>(ReplyID);
            finishPoll<Sensor>();
            checkReply<UART>(address, 99);

            Provider<N>::valid = true;
            Provider<N>::celsius = 23;
            poll<PA>(ReplyID);
            finishPoll<Sensor>();
            checkReply<UART>(address, 23);

            Provider<N>::resets.update(false, true);
            Provider<N>::celsius = 25;
            poll<PA>(ReplyID);
            finishPoll<Sensor>();
            checkReply<UART>(address, 125);
            Provider<N>::resets.update(true, false);
            Provider<N>::valid = false;
        }
        PA::id(CommandID);
        poll<PA>(CommandID);
        finishPoll<Sensor>();
        expect(UART::count == 0 && UART::transmitCalls == 0, "runtime ID change enabled command reply");
        PA::id(ReplyID);
    }

    void checkResetCounter() {
        volatile AVR::detail::WatchDogResetCounter counter{123, 456};
        counter.update(false, false);
        expect(counter.count == 0, "uninitialized reset count");
        counter.update(false, true);
        counter.update(false, true);
        expect(counter.count == 2, "watchdog resets not counted");
        counter.update(false, false);
        expect(counter.count == 2, "non-watchdog reset changed count");
        counter.update(true, true);
        expect(counter.count == 0, "power reset did not override watchdog flag");
        counter.count = UINT32_MAX;
        counter.inverse = 0;
        counter.update(false, true);
        expect(counter.count == UINT32_MAX, "reset counter overflow");
        counter.inverse = 1;
        counter.update(false, true);
        expect(counter.count == 1, "invalid retained count accepted");
    }

    struct TemperatureAdc {
        struct reso_type { static constexpr uint8_t bits = 10; };
        static void nsamples(uint8_t) {}
    };

    struct TemperatureAdcController {
        using mcu_adc_type = TemperatureAdc;
        using index_type = etl::uint_ranged_circular<uint8_t, 0, 1>;
        static constexpr uint8_t NumberOfChannels = 2;
        static inline index_type channel{0};
        static inline uint16_t raw{592};
        static void init() {}
        template<typename F>
        static void periodic(F f) { f(channel); }
        static uint16_t value(index_type) { return raw; }
    };

    void checkTemperature() {
        using External::Hal::temperatureSensorValue;
        using AVR::detail::temperatureCelsiusTiny;
        using AVR::detail::temperatureCelsiusDx;
        expect(temperatureCelsiusTiny(592, 0, 128) == 23, "tiny temperature calibration");
        expect(temperatureCelsiusTiny(591, -1, 128) == 23, "tiny signed calibration offset");
        expect(temperatureCelsiusTiny(593, 0, 128) == 24, "tiny temperature rounding");
        expect(temperatureCelsiusTiny(500, 0, 128) == -23, "tiny negative temperature");
        expect(temperatureCelsiusDx(316, 1500, 1024) == 23, "DA temperature calibration");
        expect(temperatureCelsiusDx(314, 1500, 1024) == 24, "DA temperature rounding");
        expect(temperatureCelsiusDx(500, 1500, 1024) == -23, "DA negative temperature");
        expect(temperatureCelsiusDx(0, 65535, 65535) == 1048271, "DA calibration multiplication overflow");

        expect(temperatureSensorValue(0, 23, true) == 23, "temperature without resets");
        expect(temperatureSensorValue(12, 23, true) == 1223, "decimal reset and temperature packing");
        expect(temperatureSensorValue(1, 0, true) == 100, "zero temperature packing");
        expect(temperatureSensorValue(1, 98, true) == 198, "upper valid temperature");
        expect(temperatureSensorValue(1, 99, true) == 199, "out of range temperature marker");
        expect(temperatureSensorValue(1, -1, true) == 199, "negative temperature marker");
        expect(temperatureSensorValue(1, 23, false) == 199, "invalid temperature marker");
        expect(temperatureSensorValue(UINT32_MAX, 23, true) == 2147483523,
               "packed reset count overflow");

        using Temperature = External::Hal::Temperature<TemperatureAdcController, Timer, 1>;
        auto second = []{
            for (uint16_t i = 0; i < 1000; ++i) {
                Temperature::ratePeriodic();
            }
        };
        Temperature::init();
        expect(Temperature::sportValue(0) == 99, "unmeasured temperature not marked invalid");
        Temperature::periodic();
        second();
        expect(!Temperature::valid(), "battery sample used as temperature");
        TemperatureAdcController::channel = TemperatureAdcController::index_type{1};
        Temperature::periodic();
        expect(!Temperature::valid(), "temperature published before update interval");
        second();
        expect(Temperature::valid() && Temperature::value() == 23,
               "calibrated temperature not published");
        second();
        expect(!Temperature::valid() && Temperature::sportValue(1) == 199,
               "missing ADC sample not marked invalid");
        TemperatureAdcController::raw = 500;
        Temperature::periodic();
        second();
        expect(Temperature::valid() && Temperature::value() == -23 && Temperature::sportValue(0) == 99,
               "negative Celsius value not preserved");
    }

    template<bool Watchdog>
    struct StatusDevices {
        struct reset {
            static uint32_t watchDogResets() { return Watchdog ? 1 : 0; }
        };
        struct blinker {
            using count_type = etl::uint_ranged<uint8_t, 1, 15>;
            static inline uint8_t pattern{};
            static inline uint8_t calls{};
            static void steady() { pattern = 0; }
            static void blink(count_type count) {
                pattern = count.toInt();
                ++calls;
            }
        };
    };

    void checkStatusLed() {
        using Normal = Gfsm::StatusLed<StatusDevices<false>>;
        using NormalBlinker = StatusDevices<false>::blinker;
        Normal::init();
        expect(NormalBlinker::pattern == 0, "startup LED not steady");
        Normal::waiting();
        expect(NormalBlinker::pattern == 1, "waiting LED pattern");
        Normal::disconnected();
        expect(NormalBlinker::pattern == 1, "first reception absence indicated as loss");
        Normal::connected();
        expect(NormalBlinker::pattern == 2, "connected LED pattern");
        Normal::disconnected();
        expect(NormalBlinker::pattern == 3, "reception loss LED pattern");
        Normal::connected();
        expect(NormalBlinker::pattern == 2, "reconnected LED pattern");

        using Watchdog = Gfsm::StatusLed<StatusDevices<true>>;
        using WatchdogBlinker = StatusDevices<true>::blinker;
        Watchdog::init();
        Watchdog::waiting();
        Watchdog::connected();
        Watchdog::disconnected();
        expect(WatchdogBlinker::pattern == 5 && WatchdogBlinker::calls == 1,
               "watchdog LED pattern overwritten or restarted");
    }

    struct LegacyProvider {
        static inline constexpr auto valueId = External::SPort::ValueId::DIY;
        static uint32_t value() { return 1234; }
    };

    void checkLegacy() {
        using Sensor = External::SPort2::Sensor<SensorId::ID4, Uart, Timer,
                                               Meta::List<LegacyProvider>, Callback<3>>;
        using PA = Sensor::ProtocollAdapter;
        poll<PA>(SensorId::ID4);
        command<PA>(0);
        expect(Callback<3>::calls == 1 && Outputs<3>::state[0], "legacy command lost");
        poll<PA>(SensorId::ID4);
        finishPoll<Sensor>();
#ifdef SPORT_NORESPONSE
        expect(Sensor::uart::count == 0, "legacy NORESPONSE ignored");
#else
        expect(Sensor::uart::count == 8 && Sensor::uart::sent[1] == 0_B &&
               Sensor::uart::sent[2] == 0x51_B, "legacy provider App-ID changed");
#endif
    }
}

int main() {
    UBRR0 = 103;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
    checkResetCounter();
    checkTemperature();
    checkStatusLed();
    checkSplit<1, SensorId::ID1, SensorId::ID2>();
    checkSplit<2, SensorId::ID2, SensorId::ID3>();
    checkLegacy();
    print("SPORT split: PASS\n");
    for (;;) {}
}
