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

#define NDEBUG // don't change (enables assertions)

// to modify the output-to-pin mapping, see below

// use one(!) of the following options exclusively
// ATTENTION: in case of CRSF / SBUS / IBUS input is via PA1 (RX UART0)
// #define INPUT_CRSF // input via CRSF (ELRS only) (no rc-channel needed)
// #define INPUT_IBUS // input via IBUS (use subprotocol IBUS16 in 4in1-MPM) on channel 16
// #define INPUT_SBUS // input via SBUS (optional for ELRS, mandatory for other rc-link) on channel 16
// S.Port uses USART TX (half-duplex); ATtiny1614 with ALT_PINOUT: PA1.
// #define INPUT_SPORT // input via SPort (Phy-ID / App-ID see below)
#define INPUT_SUMDV3 // input via SumDV3

#ifndef SUMDV3_FAILSAFE_MODE
#define SUMDV3_FAILSAFE_MODE SumDV3FailsafeMode::Reset // Hold or Reset, for receiver failsafe and receive timeout
#endif

#define DEFAULT_ADDRESS 0 // values: 0 ... 3 (must match value in widget)

// #define SBUS_INVERT // to receive SBus as "normal" uninverted serial data (invert SBUS means: invert an already inverted signal -> normal signal)

// use one(!) of the following options exclusively if input is via SBUS
#define USE_ELRS // SBus input only (see above)
// #define USE_AFHDS2A // SBus input only (see above) (using 4in1 MPM RF-module)
// #define USE_ACCST // SBus input only (see above) (using 4in1 MPM RF-module)

#define DEBUG_OUTPUT // on attiny1614: CRSF/SBUS only: debug output via same uart as receiving data (same baudrate), S.Port is half-duplex -> no debug possible
                     // on avr128da28: uses USART1

// #define ATTINY_10MHz // useful for 3.3V (only baudrates < 100k)

#define ALT_PINOUT // pinout as in board.h (serial input via PA2) (makes it possible to use DEBUG_OUTPUT on PA1)

#if !defined(F_CPU) || ((F_CPU + 1) == 1)
# if defined(__AVR_ATtiny1614__)
#  ifdef ATTINY_10MHz
#   undef F_CPU
#   define F_CPU 10000000
#  else 
#   undef F_CPU
#   define F_CPU 20000000
#  endif
# endif
# if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#  undef F_CPU
#  define F_CPU 32000000
# endif
#endif
#if !defined(F_CPU) || ((F_CPU + 1) == 1)
# error "Wrong configuration"
#endif

#define CRSF_BAUDRATE 420'000
#define IBUS_BAUDRATE 115'200
#define SUMD_BAUDRATE 115'200
#define SBUS_BAUDRATE 100'000
#define SPORT_BAUDRATE 57'600

#define DEBUG_BAUDRATE 115'200 // only availabe on MCU with more than one UART since S.Port is half-duplex

// Defined: no replies on SPORT_SENSOR_PHY, so no recognition value is sent to EdgeTX.
// Commented out: polls on SPORT_SENSOR_PHY receive 100 * watchdog resets + temperature
// (whole degrees C, 99 = invalid or outside 0...98 C) with App-ID
// 0x5200 + switch address, allowing EdgeTX to discover the MultiSwitch as a sensor.
// In both cases, SPORT_PHY never replies and still accepts 0x31 write commands
// with App-ID 0x5100 + switch address.
#define SPORT_NORESPONSE

// All MultiSwitches on the same bus MUST share SPORT_PHY for switching.
// Reserve it exclusively for MultiSwitch commands; no other device may use it.
#ifndef SPORT_PHY
#define SPORT_PHY External::SPort2::SensorId::ID1 // be aware, that ID1 equals 0 in the widget setup, ID2 equals 1, and so forth ...
#endif
#define SPORT_APP 0x51 // dec: 81

// Each MultiSwitch MUST have its own recognition ID, distinct from SPORT_PHY
// and every other device on the bus (including other MultiSwitches).
// The default only avoids the command ID; explicitly assign IDs on a shared bus.
// Physical IDs are independent of the switch address (App-ID: 0x5200 + address).
#ifndef SPORT_SENSOR_PHY
#define SPORT_SENSOR_PHY (SPORT_PHY == External::SPort2::SensorId::ID2 ? External::SPort2::SensorId::ID3 : External::SPort2::SensorId::ID2)
#endif

// There are a few funny limits with ISRM/ACCESS modules:
// An XJT polls the 28 physical IDs in turn, so a given ID only comes up every 336 ms. While an ID keeps answering, though, the XJT polls it every 24 ms. With a push every 200 ms, the script falls back into the slow round, and many pushes return false because the previous packet is still waiting.

// It works much better to push the next value as soon as the buffer is free. sportTelemetryPush() without arguments tells you: true free, false busy, nil no module that can send S.Port data:
// if sportTelemetryPush() then
//   sportTelemetryPush(0, 0x31, 0x5100, value)
// end
// With the XJT, that gave about 20–24 packets/s here, instead of about 3 with the 200 ms timer. With an XJT or a MULTI module, the module sets the pace: the buffer only becomes free when the module can take the next packet.
// With ISRM, the buffer is free again almost at once, whatever the air link can carry, so the script has to limit its own rate. As far as I can tell, the ISRM:
// queues the packets in a small buffer (about 28 packets), shared with its own telemetry;
// sends about one packet every 8 ms over the air with 8 or 16 channels, but only about one every 32 ms with 24 channels;

#include <mcu/avr.h>
#include <mcu/internals/ccp.h>
#include <mcu/internals/clock.h>
#include <mcu/internals/systemclock.h>
#include <mcu/internals/watchdog.h>
#include <mcu/internals/reset.h>
#include <mcu/internals/usart.h>
#include <mcu/internals/portmux.h>
#include <mcu/internals/adc.h>
#include <mcu/internals/ccl.h>
#include <mcu/internals/sigrow.h>

#include <external/solutions/tick.h>
#include <external/hal/adccontroller.h>
#include <external/hal/temperature.h>
#include <external/sbus/sbus.h>
#include <external/sbus/sport.h>
#include <external/ibus/ibus2.h>
#include <external/hott/sumdprotocolladapter.h>

#include <etl/output.h>
#include <etl/meta.h>

#include "crsf.h"
#include "crsf_cb.h"
#include "sbus_cb.h"
#include "sport_cb.h"
#include "ibus_cb.h"
#include "sumdv3_cb.h"
#include "leds.h"

using namespace AVR;
using namespace std::literals::chrono;
using namespace External::Units::literals;

namespace  {
    constexpr auto fRtc = 2000_Hz; // 500µs resolution
    constexpr auto watchdogInterval = 100_ms;
}

using ccp = Cpu::Ccp<>;
using wdt = WatchDog<watchdogInterval>;
using reset = Reset<>;
using clock = Clock<>;
using sigrow = SigRow<>;
using systemTimer = SystemTimer<Component::Rtc<0>, fRtc>;
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
using adc = Adc<Component::Adc<0>, Resolution<12>, Vref::V2_048>;
using adcController = External::Hal::AdcController<adc, Meta::NList<0x42>>;
#else
using adc = Adc<Component::Adc<0>, Resolution<10>, Vref::V1_1>;
using adcController = External::Hal::AdcController<adc, Meta::NList<0x1e>>;
#endif
using temperature = External::Hal::Temperature<adcController, systemTimer, 0>;
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
using usart0Position = Portmux::Position<Component::Usart<0>, Portmux::Default>;
using usart1Position = Portmux::Position<Component::Usart<1>, Portmux::Default>;
using portmux = Portmux::StaticMapper<Meta::List<usart0Position, usart1Position>>;
#else
# ifdef ALT_PINOUT
using usart0Position = Portmux::Position<Component::Usart<0>, Portmux::Alt1>;
# else
using usart0Position = Portmux::Position<Component::Usart<0>, Portmux::Default>;
# endif
using portmux = Portmux::StaticMapper<Meta::List<usart0Position>>;
#endif

#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
// output-to-pin
using led7 = Pin<Port<D>, 7>;
using led6 = Pin<Port<D>, 6>;
using led5 = Pin<Port<D>, 5>;
using led4 = Pin<Port<D>, 4>;
using led3 = Pin<Port<D>, 3>;
using led2 = Pin<Port<D>, 2>;
using led1 = Pin<Port<D>, 1>;
using led0 = Pin<Port<D>, 0>;

// using tp = NoPin;
using tp   = Pin<Port<A>, 7>; // enables toggling this pin on every loop run

#elif defined(__AVR_ATtiny1614__)
# ifdef ALT_PINOUT
using led7 = Pin<Port<B>, 3>; 
using led6 = Pin<Port<A>, 7>; 
using led5 = Pin<Port<A>, 5>; 
using led4 = Pin<Port<A>, 4>; 
using led3 = Pin<Port<A>, 3>; 
using led2 = Pin<Port<B>, 2>; 
using led1 = Pin<Port<B>, 1>; 
using led0 = Pin<Port<B>, 0>; 
# else
// output-to-pin
using led7 = Pin<Port<A>, 4>;
using led6 = Pin<Port<A>, 5>;
using led5 = Pin<Port<A>, 6>;
using led4 = Pin<Port<A>, 7>;
using led3 = Pin<Port<A>, 1>;
using led2 = Pin<Port<A>, 2>;
using led1 = Pin<Port<B>, 1>;
using led0 = Pin<Port<B>, 0>;
# endif

#ifdef ALT_PINOUT
using tp = NoPin;
#else
using tp   = Pin<Port<A>, 3>; // enables toggling this pin on every loop run
#endif
#endif

using ledList = Meta::List<led0, led1, led2, led3, led4, led5, led6, led7>;

namespace Crsf {
    template<typename Config>
    struct Devices {
        using leds = Leds<ledList>;

        struct CrsfAdapterConfig;
        using crsf_pa = Crsf::Adapter<CrsfAdapterConfig>;
        using crsf = AVR::Usart<usart0Position, crsf_pa, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<0>, AVR::SendQueueLength<0>>;

#ifdef DEBUG_OUTPUT
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
        using terminalDevice = AVR::Usart<usart1Position, External::Hal::NullProtocollAdapter<>, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<1>, AVR::SendQueueLength<256>>;
#else
        using terminalDevice = crsf;
#endif
#else
        using terminalDevice = void;
#endif
        using terminal = etl::basic_ostream<terminalDevice>;

        struct CrsfAdapterConfig {
            using debug = terminal;
            using cb = CrsfCommandCallback<leds>;
        };

        static inline void init() {
            portmux::init();
            leds::init();
            tp::dir<Output>();
            crsf_pa::address(std::byte{DEFAULT_ADDRESS});
            crsf::template init<BaudRate<CRSF_BAUDRATE>>();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#ifdef DEBUG_OUTPUT
            terminalDevice::template init<BaudRate<DEBUG_BAUDRATE>>();
#endif
#endif
        }
        static inline void periodic() {
            tp::toggle();
            crsf::periodic();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#ifdef DEBUG_OUTPUT
            terminalDevice::periodic();
#endif
#endif
        }
        static inline void ratePeriodic() {
            crsf_pa::ratePeriodic();
            (++mStateTicks).on(debugTicks, [] static {
                etl::outl<terminal>("cp: "_pgm, crsf_pa::commandPackages());
            });
        }
        private:
        static constexpr External::Tick<systemTimer> debugTicks{500_ms};
        inline static External::Tick<systemTimer> mStateTicks;
    };
}
namespace Ibus {
    template<typename Config>
    struct Devices {
        using leds = Leds<ledList>;

        struct CallbackConfig;
        using cb = IBusCommandCallback<CallbackConfig>;
        using ibus_pa = IBus2::Servo::ProtocollAdapter<0, void, cb>;
        using ibus = AVR::Usart<usart0Position, ibus_pa, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<0>, AVR::SendQueueLength<0>>;

#ifdef DEBUG_OUTPUT
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
        using terminalDevice = AVR::Usart<usart1Position, External::Hal::NullProtocollAdapter<>, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<1>, AVR::SendQueueLength<256>>;
#else
        using terminalDevice = ibus;
#endif
#else
        using terminalDevice = void;
#endif
        using terminal = etl::basic_ostream<terminalDevice>;

        struct CallbackConfig {
            using debug = terminal;
            using leds = Devices::leds;
        };

        static inline void init() {
            portmux::init();
            leds::init();
            tp::dir<Output>();
            ibus::template init<BaudRate<IBUS_BAUDRATE>>();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#ifdef DEBUG_OUTPUT
            terminalDevice::template init<BaudRate<DEBUG_BAUDRATE>>();
#endif
#endif
        }
        static inline void periodic() {
            // tp::toggle();
            ibus::periodic();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#ifdef DEBUG_OUTPUT
            terminalDevice::periodic();
#endif
#endif
        }
        static inline void ratePeriodic() {
            ibus_pa::ratePeriodic();
            (++mStateTicks).on(debugTicks, [] static {
                etl::outl<terminal>("ibus p: "_pgm, ibus_pa::packages());
            });
        }
        private:
        static constexpr External::Tick<systemTimer> debugTicks{500_ms};
        inline static External::Tick<systemTimer> mStateTicks;
    };
}
namespace Sbus {
    template<typename Config>
    struct Devices {
        using leds = Leds<ledList>;

        struct CallbackConfig;
        using cb = SBusCommandCallback<CallbackConfig>;
        using servo_pa = External::SBus::Servo::ProtocollAdapter<0, systemTimer, void, cb>;
        using servo = AVR::Usart<usart0Position, servo_pa, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<0>, AVR::SendQueueLength<256>>;

#ifdef DEBUG_OUTPUT
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
        using terminalDevice = AVR::Usart<usart1Position, External::Hal::NullProtocollAdapter<>, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<1>, AVR::SendQueueLength<256>>;
#else
        using terminalDevice = servo;
#endif
#else
        using terminalDevice = void;
#endif
        using terminal = etl::basic_ostream<terminalDevice>;

        struct CallbackConfig {
            using debug = terminal;
            using leds = Devices::leds;
        };
        static inline void init() {
            leds::init();
            tp::template dir<Output>();
            servo::template init<AVR::BaudRate<SBUS_BAUDRATE>, FullDuplex, true, 1>(); // 8E2
#ifndef SBUS_INVERT
            servo::rxInvert(true);
#endif
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#ifdef DEBUG_OUTPUT
            terminalDevice::template init<BaudRate<DEBUG_BAUDRATE>>();
#endif
#endif
        }
        static inline void periodic() {
            tp::toggle();
            servo::periodic();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#ifdef DEBUG_OUTPUT
            terminalDevice::periodic();
#endif
#endif
        }
        static inline void ratePeriodic() {
            servo_pa::ratePeriodic();
            ++mStateTicks;
            mStateTicks.on(debugTicks, []{
#if defined(USE_ELRS)
            etl::outl<terminal>("elrs"_pgm);
#elif defined(USE_AFHDS2A)
            etl::outl<terminal>("afhds2a"_pgm);
#elif defined(USE_ACCST)
            etl::outl<terminal>("accst"_pgm);
#else
#error "wrong protocol"
#endif
            });
        }
        private:
        static constexpr External::Tick<systemTimer> debugTicks{500_ms};
        inline static External::Tick<systemTimer> mStateTicks;
    };
}
namespace SPort {
    template<typename Config>
    struct Devices {
        using leds = Leds<ledList>;

        struct CallbackConfig;
        using cb = SPortCommandCallback<CallbackConfig>;

        template<typename PA>
        using sensorUsart = AVR::Usart<usart0Position, PA, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<0>, AVR::SendQueueLength<16>>;
        struct Provider {
            inline static auto valueId() {
                return External::SPort2::ValueId(uint16_t(External::SPort2::ValueId::DIY2) + cb::address());
            }
            inline static uint32_t value() {
                return temperature::sportValue(reset::watchDogResets());
            }
        };
        using sensor = External::SPort2::Sensor<SPORT_SENSOR_PHY, sensorUsart, systemTimer, Meta::List<Provider>, cb, AVR::NoPin, SPORT_PHY>;

#ifdef DEBUG_OUTPUT
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
        using terminalDevice = AVR::Usart<usart1Position, External::Hal::NullProtocollAdapter<>, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<1>, AVR::SendQueueLength<256>>;
#else
        using terminalDevice = void;
#endif
#else
        using terminalDevice = void;
#endif
        using terminal = etl::basic_ostream<terminalDevice>;

        struct CallbackConfig {
            using debug = terminal;
            using leds = Devices::leds;
        };

        static inline void init() {
            leds::init();
            tp::template dir<Output>();
            sensor::init();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#ifdef DEBUG_OUTPUT
            terminalDevice::template init<BaudRate<DEBUG_BAUDRATE>>();
#endif
#endif
        }
        static inline void periodic() {
            tp::toggle();
            sensor::periodic();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
#ifdef DEBUG_OUTPUT
            terminalDevice::periodic();
#endif
#endif
        }
        static inline void ratePeriodic() {
            sensor::ratePeriodic();
            ++mStateTicks;
            mStateTicks.on(debugTicks, []{
                etl::outl<terminal>("sport "_pgm, sensor::ProtocollAdapter::requests(), " "_pgm, sensor::ProtocollAdapter::commands(), " "_pgm, sensor::ProtocollAdapter::errors());
            });
        }
        private:
        static constexpr External::Tick<systemTimer> debugTicks{500_ms};
        inline static External::Tick<systemTimer> mStateTicks;
    };
}

namespace SumDV3 {
    template<typename Config>
    struct Devices {
        using leds = Leds<ledList>;

        struct CallbackConfig;
        using commandDecoder = SumDV3CommandCallback<CallbackConfig, 1000, SUMDV3_FAILSAFE_MODE>; // 500 ms at 2 kHz
        using sumd_pa = Hott::V4::ProtocollAdapter<0, tp, commandDecoder, 10>; // 5 ms at 2 kHz
#if defined(__AVR_ATtiny1614__) && defined(ALT_PINOUT) && defined(DEBUG_OUTPUT)
        using sumdSendQueue = AVR::SendQueueLength<256>;
#else
        using sumdSendQueue = AVR::SendQueueLength<0>;
#endif
        using sumd = AVR::Usart<usart0Position, sumd_pa, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<0>, sumdSendQueue>;

#ifdef DEBUG_OUTPUT
# if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
        using terminalDevice = AVR::Usart<usart1Position, External::Hal::NullProtocollAdapter<>, AVR::UseInterrupts<false>, AVR::ReceiveQueueLength<1>, AVR::SendQueueLength<256>>;
# else
#  ifdef ALT_PINOUT
        using terminalDevice = sumd; // attiny1614
#  else
        using terminalDevice = void;
#  endif
# endif
#else
        using terminalDevice = void;
#endif
        using terminal = etl::basic_ostream<terminalDevice>;

        struct CallbackConfig {
            using debug = terminal;
            using allLeds = Devices::leds;
            using tp = ::tp;
        };

        static inline void init() {
            portmux::init();
            leds::init();
            tp::dir<Output>();
            sumd::template init<BaudRate<SUMD_BAUDRATE>>();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
# ifdef DEBUG_OUTPUT
            terminalDevice::template init<BaudRate<DEBUG_BAUDRATE>>();
# endif
#endif
        }
        static inline void periodic() {
            // tp::toggle();
            sumd::periodic();
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
# ifdef DEBUG_OUTPUT
            terminalDevice::periodic();
# endif
#endif
        }
        static inline void ratePeriodic() {
            sumd_pa::ratePeriodic();
            commandDecoder::ratePeriodic();
            (++mStateTicks).on(debugTicks, [] static {
                etl::outl<terminal>("sumd p: "_pgm, sumd_pa::packages(), " t: "_pgm, sumd_pa::timeouts());
            });
        }
        private:
        static constexpr External::Tick<systemTimer> debugTicks{500_ms};
        inline static External::Tick<systemTimer> mStateTicks;
    };
}

struct DevsConfig {};
#ifdef INPUT_CRSF
using devices = Crsf::Devices<DevsConfig>;
#endif
#ifdef INPUT_IBUS
using devices = Ibus::Devices<DevsConfig>;
#endif
#ifdef INPUT_SBUS
using devices = Sbus::Devices<DevsConfig>;
#endif
#ifdef INPUT_SPORT
using devices = SPort::Devices<DevsConfig>;
#endif
#ifdef INPUT_SUMDV3
using devices = SumDV3::Devices<DevsConfig>;
#endif

int main() {
    reset::init();
    portmux::init();
    ccp::unlock([]{
#if defined(__AVR_AVR128DA32__) or defined(__AVR_AVR128DA28__)
        clock::template init<Project::Config::fMcuMhz>();
#elif defined(__AVR_ATtiny1614__)
# ifdef ATTINY_10MHz
        clock::prescale<2>();
# else
        clock::prescale<1>();
# endif
#else
# error "wrong MCU"
#endif
        // std::integral_constant<uint32_t, F_CPU>::_;
    });
    systemTimer::init();
    temperature::init();

    devices::init();
    wdt::init<ccp>();
    while(true) {
        devices::periodic();
        temperature::periodic();
        systemTimer::periodic([] static {
            devices::ratePeriodic();
            temperature::ratePeriodic();
            wdt::reset();
        });
    }
}
