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

#include <cstring>

#include "etl/fixedvector.h"
#include "etl/stackstring.h"

#include "meta.h"
#include "mcu/mcu.h"
#include "mcu/mcu_traits.h"
#include "mcu/arm.h"
#include "debug_2.h"
#include "components.h"
#include "dma_2.h"
#include "usart_2.h"
#include "i2c.h"
#include "units.h"
#include "output.h"
#include "concepts.h"
#include "clock.h"
#include "gpio.h"
#include "tick.h"
#include "meta.h"
#include "rc/rc_2.h"
#include "rc/crsf_2.h"
#include "rc/escape_2.h"
#include "rc/sbus_2.h"
#include "rc/sbus2_2.h"
#include "rc/vesc_2.h"
#include "rc/waveshare_2.h"
#include "rc/ibus_2.h"
#include "rc/sumdv3_2.h"
#include "rc/sport_2.h"
#include "rc/gps_2.h"
#include "rc/package_relay_3.h"
#include "rc/package_relay_rewrite.h"
#include "rc/multiplex_pulses.h"
#include "rc/pulse_input.h"
#include "exti_slave.h"
#include "pwm.h"
#include "pwm_2.h"
#include "adc.h"
#include "blinker.h"
#include "adapter.h"
#include "crsf_cb_2.h"
#include "sport_cb.h"
#include "eeprom.h"
#include "fbservo.h"
#include "parallax.h"
#include "polar.h"
#include "channels.h"
#include "telemetry_2.h"
#include "telemetry_bt.h"
#include "iservo.h"
#include "inputmapper.h"
#include "crsfchannelcollector.h"
#include "qmc5883l.h"
#include "peripheral/mpu6050.h"
#include "peripheral/ws2812b.h"
#include "bluetooth/jdy10.h"
#include "watchdog.h"
#include "output_aux.h"
#include "output_esc.h"
#include "output_relay.h"
#include "output_servo.h"
#include "compass.h"
#include "servo_cb.h"
#include "servo_stated.h"

#include "stdapp/stdcomp.h"

template<typename Config>
struct SPortTelemetryCallback {
    static inline void command(const volatile uint8_t* const /*data*/) {
    }
};

struct SW01;

template<typename HW, typename Config, typename MCU = DefaultMcu>
struct Devices;

template<typename Config, typename MCU>
struct Devices<SW01, Config, MCU> {
    using storage = Config::storage;

    using global = Config::global;
    
    // periodic clock: 4KHz: needed for the sw-uart
    using clock = Mcu::Stm::Clock<Mcu::Stm::ClockConfig<64_MHz, 4'000_Hz, Mcu::Stm::HSI>>;
    using systemTimer = Mcu::Stm::SystemTimer<clock, Mcu::UseInterrupts<false>, MCU>;

    struct WdgConfig {
        static inline constexpr uint32_t reload = 500; // 500ms
    };
    using watchDog = WatchDog<WdgConfig>;
    
    using gpioa = Mcu::Stm::GPIO<Mcu::Stm::A, MCU>;
    using gpiob = Mcu::Stm::GPIO<Mcu::Stm::B, MCU>;
    using gpioc = Mcu::Stm::GPIO<Mcu::Stm::C, MCU>;

    using dma1 = Mcu::Stm::Dma::Controller<1, MCU>;
    using dma2 = Mcu::Stm::Dma::Controller<2, MCU>;

    // Ubersicht: Pins

    // Uebersicht: DMA

    // full-duplex: uart1
    using csrfInDmaChannelComponent1 = Mcu::Components::DmaChannel<typename dma1::component_t, 1>;
    using csrfInDmaChannelComponent2 = Mcu::Components::DmaChannel<typename dma1::component_t, 2>;
    // adc
    using adcDmaChannelComponent = Mcu::Components::DmaChannel<typename dma1::component_t, 3>;
    // half-duplex
    using srv1DmaChannelComponent = Mcu::Components::DmaChannel<typename dma1::component_t, 4>;

    // full-duplex: AUX transmit
    using relayAuxDmaWriteChannelComponent = Mcu::Components::DmaChannel<typename dma1::component_t, 5>;

    // half-duplex
    using sbus1DmaChannelComponent = Mcu::Components::DmaChannel<typename dma1::component_t, 6>;
    // input capture
    using pulseInDmaChannel = Mcu::Stm::Dma::Channel<dma1, 7, MCU>;
    // half-duplex
    using relay1DmaReadChannelComponent = Mcu::Components::DmaChannel<typename dma2::component_t, 1>;
    // AUX: full-duplex receive or shared half-duplex channel
    using relayAuxDmaReadChannelComponent = Mcu::Components::DmaChannel<typename dma2::component_t, 2>;
    // half-duplex
    using srv2DmaChannelComponent = Mcu::Components::DmaChannel<typename dma2::component_t, 3>;
    // half-duplex
    using esc2DmaChannelComponent = Mcu::Components::DmaChannel<typename dma2::component_t, 4>;
    // half-duplex
    using esc1DmaChannelComponent = Mcu::Components::DmaChannel<typename dma2::component_t, 5>;

    using srv2RegGen = Mcu::Components::DmaRequestGenerator<0>;

    // Uebersicht: UART
    // Uart 1: CRSF-IN
    // Uart 2: ESC1
    // Uart 3: ESC2
    // Uart 4: CRSF-FD, GPS, AUX, S.Port
    // Uart 5: Srv1
    // Uart 6: Srv2
    // LPUart 1: Debug
    // LPUart 2: CRSF-HD, SBus(2), SBus-In, IBus-In, Cppm-In, SumDV3-Out

    // Usart 1: CRSF
    using crsftx = Mcu::Stm::Pin<gpioa, 9, MCU>; // AF1
    using crsfrx = Mcu::Stm::Pin<gpioa, 10, MCU>; // AF1

    struct CrsfConfig;
    using crsf_in = RC::Protokoll::Crsf::V4::Master<1, CrsfConfig, MCU>;
    using crsfBuffer = crsf_in::messageBuffer;

    // debug auf LPUART1 (PA3 AF(6), RX<->TX tauschen) : Telemetry-1
#ifdef SERIAL_DEBUG
    using debugrx = Mcu::Stm::Pin<gpioa, 3, MCU>;
    struct DebugConfig;
    using debug = SerialBuffered<101, DebugConfig, MCU>;
    struct DebugConfig {
        static inline constexpr uint16_t bufferSize = 1024;
        static inline constexpr bool rxtxswap = true;
        using pin = debugrx;
        using clock = Devices::clock;
    };
#else
    using debug = void;
#endif

    struct InputConfig;
    using inputs = InputMapper<InputConfig>;

    using polar1 = Polar<0, inputs, typename Config::storage>;
    using polar2 = Polar<1, inputs, typename Config::storage>;

    // Led
    using led1 = Mcu::Stm::Pin<gpiob, 7, MCU>;
    using led2 = Mcu::Stm::Pin<gpiob, 8, MCU>;

    using ledBlinker1 = External::Blinker<led1, systemTimer>;
    using ledBlinker2 = External::Blinker<led2, systemTimer>;

    // Übersicht: Timer <-> Pins
    // Channel
    //          Channel1    Channel2    Channel3    Channel4
    // -------------------------------------------------------
    // TIM1
    // TIM2                             Esc1-Out    Esc1-Tlm
    // TIM3     Srv1-Fb     Srv2-Fb     Srv1-Out
    //          (cppm-in)
    // TIM4     cppm-in                             Esc2-Tlm
    // TIM14    Srv2-Out
    // TIM15    Esc1-Out    Esc1-Tlm
    // TIM16    Srv1-Fb
    // TIM17    Esc2-Out

    // ESC1: PA2 : Uart2-TX (AF1), TIM2-CH3 (AF2), TIM15-CH1 (AF5)
    using esc1_pin = Mcu::Stm::Pin<gpioa, 2, MCU>;
    using pwm2 = Mcu::Stm::V2::Pwm::Servo<2, clock>;
    using esc1_pwm = PwmAdapter<pwm2, esc1_pin, 3, storage, std::integral_constant<uint8_t, 0>, debug>;

    struct SerialConfig1;
    using esc32_1 = RC::Protokoll::ESCape::V2::Serial<2, SerialConfig1, MCU>;
    using esc32ascii_1 = RC::Protokoll::ESCape::V2::ConfigAscii<2, SerialConfig1, MCU>;

    struct VEscConfig1;
    using vesc_1 = RC::VESC::Master::V5::Serial<2, VEscConfig1, MCU>;

    struct Esc1SbusConfig;
    using esc1_sbus = RC::Protokoll::SBus2::V4::Master<2, Esc1SbusConfig, MCU>;

    struct Exti1Config;
    using esc1_slave = ExtiSlave<Exti1Config, MCU>;

    // Tlm1: PA3 : Uart2-RX (AF1), TIM2-CH4 (AF2), TIM15-CH2 (AF5)
    using tlm1 = Mcu::Stm::Pin<gpioa, 3, MCU>;

    // Srv1: PB0 : TIM3-CH3 (AF1), TIM1-CH2N(AF2), Uart3-RX (AF4), Uart5-TX (AF8)
    using srv1_pin = Mcu::Stm::Pin<gpiob, 0, MCU>;
    using pwm3 = Mcu::Stm::V2::Pwm::Servo<3, clock>;
    using srv1_pwm = PwmAdapter<pwm3, srv1_pin, 3, storage, void>;

    struct WS2812B_Config_1;
    using ws2812b_1 = External::WS2812B<3, WS2812B_Config_1, MCU>;
    
#ifdef WAVESHARE_V4
    struct WS1Config;
    using srv1_waveshare = External::WaveShare::V4::Servo<5, WS1Config, MCU>;
    
    using srv1_waveshare_stated = ServoStated<srv1_waveshare, crsf_in, systemTimer, debug>;
#else
    struct WS1Config;
    using srv1_waveshare = External::WaveShare::V2::Servo<5, WS1Config, MCU>;
#endif

    struct Srv1SPortConfig;
    using srv1_sport = RC::Protokoll::SPort::V2::Master::Serial<5, Srv1SPortConfig, MCU>;

    // Fb1:  PA6 : TIM3-CH1 (AF1), TIM16-CH1(AF5), ADC-IN6
    using fb1_pin = Mcu::Stm::Pin<gpioa, 6, MCU>;
 
    struct AdcConfig {
        using debug = void;
        using channels = std::integer_sequence<uint8_t, 5, 6>;
        using dmaChannel = adcDmaChannelComponent;
        using trigger = Mcu::Stm::ContinousSampling<256>;
        using isrConfig = Meta::List<>;
    };
    using adc = Mcu::Stm::V4::Adc<1, AdcConfig>;
    
    template<auto N>
    struct FbCalibCallback {
        static inline void onCalibStart() {
            global::event = global::Event::FeedbackServoCalibrationStart;
        }
        static inline void onCalibStop() {
            global::event = global::Event::FeedbackServoCalibrationStop;
        }
        static inline void onCalibError() {
            IO::outl<debug>("# Servo ", N, " calibration failed");
            global::event = global::Event::FeedbackServoCalibrationStop;
        }
        static inline void deadMin(const uint16_t v) {
            storage::eeprom.fbservos[N].deadMin = v;
        }
        static inline void deadMax(const uint16_t v) {
            storage::eeprom.fbservos[N].deadMax = v;
        }
        static inline void fbMin(const uint16_t v) {
            storage::eeprom.fbservos[N].fbMin = v;
        }
        static inline void fbMax(const uint16_t v) {
            storage::eeprom.fbservos[N].fbMax = v;
        }
    };
    using fbcb0 = FbCalibCallback<0>;
    
    using srv1_fb = FeedbackAdapter<1, adc, fb1_pin, debug>; // IN6: index=1
    using srv1_feetech = Feetech<0, polar1, srv1_fb, srv1_pwm, fbcb0, systemTimer, void>;
    
    struct PwmInOutConfig1;
    using pwm_inout3 = Mcu::Stm::V3::Pwm::InOut<3, PwmInOutConfig1>;
    using srv1_pwm_out = PwmAdapter<pwm_inout3, srv1_pin, 3, storage, void>; // channel 3
    using srv1_pwm_in  = PwmAdapterIn<pwm_inout3, fb1_pin, 1, storage, void>; // channel 1

    struct ParaConfig1;
    using srv1_parallax = Parallax<ParaConfig1>;

    // time-multiplex for old analog switch-modules
    struct MpxConfig1;
    using mpx1 = Mcu::Stm::Cppm::MultiplexGenerator<3, MpxConfig1, clock>;
    using ppm_mpx1 = MpxAdapter<mpx1, srv1_pin, debug>;

    struct Exti1Config {
        using pin = esc1_pin;
        using debug = Devices::debug;
        using slaves = Meta::List<fb1_pin, tlm1>;
        using init = void;
    };

    // Fehler auf Platine
    // ESC2: PB2 : Uart3-TX (AF4)
    // verbinden mit PA8 : TIM1-CH1 (AF2): Uart1-TX PA9 erscheint als OpenDrain hier???
    // verbinden mit PA7 : TIM17-CH1 (AF5)
    using esc2_pin_1 = Mcu::Stm::Pin<gpiob, 2, MCU>;
    using esc2_pin = Mcu::Stm::Pin<gpioa, 7, MCU>;
    using pwm17 = Mcu::Stm::V2::Pwm::Servo<17, clock>;
    using esc2_pwm = PwmAdapter<pwm17, esc2_pin, 1, storage, std::integral_constant<uint8_t, 1>, debug>;

    struct SerialConfig2;
    using esc32_2 = RC::Protokoll::ESCape::V2::Serial<3, SerialConfig2, MCU>;
    using esc32ascii_2 = RC::Protokoll::ESCape::V2::ConfigAscii<3, SerialConfig2, MCU>;

    struct VEscConfig2;
    using vesc_2 = RC::VESC::Master::V5::Serial<3, VEscConfig2, MCU>;

    struct Esc2SbusConfig;
    using esc2_sbus = RC::Protokoll::SBus2::V4::Master<3, Esc2SbusConfig, MCU>;

    struct Exti2Config;
    using esc2_slave = ExtiSlave<Exti2Config, MCU>;

    struct BtConfig2;
    using bt2 = External::Bluetooth::Simple<3, BtConfig2, MCU>;

    // Tlm2: PB9 : TIM17-CH1, TIM4-CH4
    using tlm2 = Mcu::Stm::Pin<gpiob, 9, MCU>;
    // using tp1 = tlm2;
    using tp1 = void;

    // Srv2: PA4 : TIM14-CH1 (AF4), Uart6-TX (AF3)
    using srv2_pin = Mcu::Stm::Pin<gpioa, 4, MCU>;
    using pwm14 = Mcu::Stm::V2::Pwm::Servo<14, clock, debug>;
    using srv2_pwm = PwmAdapter<pwm14, srv2_pin, 1, storage, void, debug>;

#ifdef WAVESHARE_V4
    struct WS2Config;
    using srv2_waveshare = External::WaveShare::V4::Servo<6, WS2Config, MCU>;
    
    using srv2_waveshare_stated = ServoStated<srv2_waveshare, crsf_in, systemTimer, debug>;
#else
    struct WS2Config;
    using srv2_waveshare = External::WaveShare::V2::Servo<6, WS2Config, MCU>;
#endif
    struct WS2812B_Config_2;
    using ws2812b_2 = External::WS2812B<14, WS2812B_Config_2, MCU>;

    struct Srv2SPortConfig;
    using srv2_sport = RC::Protokoll::SPort::V2::Master::Serial<6, Srv2SPortConfig, MCU>;

    // Fehler auf Platine (PWM Messung): mit PB5 (TIM3-CH2) verbinden
    // Fb2:  PA5 : ADC-IN5
    // using tp3 = Mcu::Stm::Pin<gpioa, 5, MCU>;
    using fb2_pin = Mcu::Stm::Pin<gpioa, 5, MCU>;
    using srv2_fb = FeedbackAdapter<0, adc, fb2_pin>; // IN5 : Index = 0
    using fbcb1 = FbCalibCallback<1>;
    using srv2_feetech = Feetech<1, polar2, srv2_fb, srv2_pwm, fbcb1, systemTimer, void>;

    using fbservos = Meta::List<srv1_feetech, srv2_feetech>;

    using srv2_pwm_out = PwmAdapter<pwm14, srv2_pin, 1, storage, void>; // channel 3
    using srv2_pwm_in  = PwmAdapterIn<pwm_inout3, fb2_pin, 2, storage, void>; // channel 2

    struct ParaConfig2;
    using srv2_parallax = Parallax<ParaConfig2>;

    
    // time-multiplex for old analog switch-modules
    // TIM14: need dma request generator
    struct MpxConfig2;
    using ppm_mpx2 = Mcu::Stm::Cppm::MultiplexGenerator<14, MpxConfig2>;

    struct Exti2Config {
        using pin = esc2_pin;
        using debug = Devices::debug;
        using slaves = Meta::List<fb2_pin, tlm2>;
        using init = struct {
            static inline void start() {
                pin::template dir<Mcu::Input>();
            }
        };
    };

    // Uart4: CRSF-FD / AUX
    using auxrx = Mcu::Stm::Pin<gpioa, 1, MCU>; // AF4
    using auxtx = Mcu::Stm::Pin<gpioa, 0, MCU>; // AF4

    struct RelayAuxConfig;
    using relay_aux = RC::Protokoll::Crsf::V5::PacketRelay<4, RelayAuxConfig, MCU>;

    struct SPortAuxConfig;
    using sport_aux = RC::Protokoll::SPort::V2::Client::Serial<4, SPortAuxConfig, MCU>;

    struct SBusSoftUartConfig;
    // UART# 0: software uart
    using sbus_aux = RC::Protokoll::SBus::V2::Input<0, SBusSoftUartConfig, MCU>;

    struct GPSAuxConfig;
    using gps_aux = External::GPS::V2::Input<4, GPSAuxConfig, MCU>;

    struct BtConfig;
    using bt = External::Bluetooth::Simple<4, BtConfig, MCU>;

    // LPUart2: Sbus, CRSF-HD
    using sbus_crsf_pin = Mcu::Stm::Pin<gpioc, 6, MCU>;
    struct SBus1Config;
    using sbus1 = RC::Protokoll::SBus2::V4::Master<102, SBus1Config, MCU>;

    struct RelayConfig;
    using relay1 = RC::Protokoll::Crsf::V5::PacketRelay<102, RelayConfig, MCU>;

    struct IBusConfig;
    using ibus_in = RC::Protokoll::IBus::V2::Input<102, IBusConfig, MCU>;

    struct SBusConfig;
    using sbus_in = RC::Protokoll::SBus::V2::Input<102, SBusConfig, MCU>;

    struct Sumdv3InConfig;
    using sumdv3_in = RC::Protokoll::SumDV3::V2::Input<102, Sumdv3InConfig, MCU>;

    struct Sumdv3OutConfig;
    using sumdv3_out = RC::Protokoll::SumDV3::V2::Output<102, Sumdv3OutConfig, MCU>;

    using pulse_pin = Mcu::Stm::Pin<gpiob, 6, MCU>;
    struct PulseConfig;
    using pulse_in = Pulse::CppmIn<4, PulseConfig, MCU>; // TIM4-CH1

    // I2C-3

    using sda3 = Mcu::Stm::Pin<gpiob, 4, MCU>;
    using scl3 = Mcu::Stm::Pin<gpiob, 3, MCU>;

    struct I2C3Config {
        using sda_pin = sda3;
        using scl_pin = scl3;
        static inline constexpr size_t size = 16;
        using debug = void;
    };
    using i2c = Mcu::Stm::I2C::V2::Master<3, I2C3Config>;

    static inline constexpr Mcu::Stm::I2C::Address qmcAdr{0x0d};
    using qmc5883l = External::QMC5883L<i2c, qmcAdr, systemTimer, void>;

    static inline constexpr Mcu::Stm::I2C::Address mpu6050Adr{0x68};
    using mpu6050 = External::MPU6050<i2c, mpu6050Adr, systemTimer, void>;

    using servooutputs = ServoOutputs<Devices>;
    using escoutputs = EscOutputs<Devices>;
    using relayoutputs = Relays<Devices>;
    using auxoutputs = Auxes<Devices>;

    struct CompassConfig;
    using compass = Compass<CompassConfig>;
    
    struct RelayConfig {
        using rxpin = sbus_crsf_pin;
        using txpin = sbus_crsf_pin;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChRead = relay1DmaReadChannelComponent;
        using dmaChWrite = void;
        using debug = void;
        using tp = void;
        using src = crsf_in::input;
        using dest = crsfBuffer;
    };
    struct RelayAuxConfig {
        using txpin = auxtx;
        using rxpin = auxrx;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChRead = relayAuxDmaReadChannelComponent;
        using dmaChWrite = relayAuxDmaWriteChannelComponent;
        using debug = void;
        using tp = void;
        using src = crsf_in::input;
        using dest = crsfBuffer;
    };
    struct GPSAuxConfig {
        using pin_rx = auxrx;
        using pin_tx = auxtx;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = relayAuxDmaReadChannelComponent;
        using debug = void;
        using tp = void;
    };
    struct BtConfig {
        using clock = Devices::clock;
        using debug = Devices::debug;
        using dmaChComponent = relayAuxDmaReadChannelComponent;
        using systemTimer = Devices::systemTimer;
        using pin_rx = auxrx;
        using pin_tx = auxtx;
        using tp = void;
        using swcallback = struct {
            static inline void set(const uint8_t index, const bool state) {
                IO::outl<debug>("# BT set:", index, " s:", (uint8_t)state);
                bt::setLed(index, state);
                sumdv3_out::setSwitch(index, state);
            }
        };
    };
    struct BtConfig2 {
        using clock = Devices::clock;
        using debug = Devices::debug;
        using dmaChComponent = esc2DmaChannelComponent;
        using systemTimer = Devices::systemTimer;
        using pin_tx = esc2_pin_1;
        using pin_rx = tlm2;
        using tp = void;
        using swcallback = struct {
			static inline void state(const uint64_t s) {
				if (storage::eeprom.inject_bt_switches > 0) {
					std::array<uint8_t, 6> set{};
					set[0] = storage::eeprom.inject_bt_crsf;
					set[1] = (uint8_t)RC::Protokoll::Crsf::V4::Address::Handset;
					set[2] = (uint8_t)RC::Protokoll::Crsf::V4::CommandType::Switch;
					set[3] = (uint8_t)RC::Protokoll::Crsf::V4::SwitchCommand::Set;
					set[4] = storage::eeprom.inject_bt_address;
					set[5] = (s & 0xff);
					relay1::inject((uint8_t)RC::Protokoll::Crsf::V4::Type::Command, set);
				}
			}	
            static inline void set(const uint8_t index, const bool state) {
                IO::outl<debug>("# BT2 set:", index, " s:", (uint8_t)state);
                bt2::setLed(index, state);
                sumdv3_out::setSwitch(index, state);
            }
        };
    };
    struct SBusSoftUartConfig {
        static inline constexpr bool additionalChecks = true;
        using pin = auxrx;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        static inline constexpr uint8_t timerN = 1;
        using dmaChComponent = void;
        using debug = void;
        using tp = void;
    };
    struct SPortAuxCallbackConfig;
    struct SPortAuxConfig {
        using pin = auxtx;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = relayAuxDmaReadChannelComponent;
        using debug = void;
        using tp = void;
        using callback = SPortSwitchCallback<SPortAuxCallbackConfig>;
    };
    struct SPortAuxCallbackConfig {
        using debug = Devices::debug;
        using storage = Config::storage;
        using timer = systemTimer;
        using mpx1 = Devices::mpx1;
        using sumdv3 = Devices::sumdv3_out;
        using tp = void;
    };
    struct IBusConfig {
        using pin = sbus_crsf_pin;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = relay1DmaReadChannelComponent;
        using debug = void;
        using tp = void;
    };
    struct SBusConfig {
        using pin = sbus_crsf_pin;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = relay1DmaReadChannelComponent;
        using debug = void;
        using tp = void;
    };
    struct Sumdv3InConfig {
        using pin = sbus_crsf_pin;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = relay1DmaReadChannelComponent;
        using debug = Devices::debug;
        using callback = void;
        using tp = void;
    };
    struct Sumdv3OutConfig {
        using pin = sbus_crsf_pin;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = relay1DmaReadChannelComponent;
        using debug = Devices::debug;
        using tp = void;
    };
    struct InputConfig {
        using debug = Devices::debug;
        using stream1 = crsf_in::input;
        using stream2 = relayoutputs; // relay connector
        using stream3 = sbus_aux; // aux
        using stream4 = bt; // aux
        using stream5 = bt2; // esc2 pins
    };
    struct PulseConfig {
        using pin = pulse_pin;
        using clock = Devices::clock;
        using timer = systemTimer;
        using dmaCh = pulseInDmaChannel;
        using debug = Devices::debug;
        using tp = void;
    };

    using polars = Meta::List<polar1, polar2>;

    using telem = Telemetry<crsfBuffer, storage, servooutputs, escoutputs, systemTimer, debug>;

    struct BtTelemConfig {
        using debug = Devices::debug;
        using timer = systemTimer;
        using dev1 = bt;
        using dev2 = bt2;
        using storage = Devices::storage;
        using sources = escoutputs;
    };
    using telem_bt = External::Bluetooth::Telemetry<BtTelemConfig>;

    using channelCallback = ChannelCallback<polars, servooutputs, escoutputs, relayoutputs, auxoutputs, telem, storage>;

    struct CrsfCallbackConfig {
        using storage = Config::storage;
        using timer = systemTimer;
        using watchdog = Devices::watchDog;
        using src = crsf_in;
        using servos = servooutputs;
        using escs = escoutputs;
        using relays = relayoutputs;
        using auxes = auxoutputs;
        using mapper = inputs;
        using telemetry = telem;
        using polars = Devices::polars;
        using fbservos = Devices::fbservos;
        using esc32ascii_1 = Devices::esc32ascii_1;
        using esc32ascii_2 = Devices::esc32ascii_2;
        using mpx1 = Devices::mpx1;
		using mpx2 = Devices::ppm_mpx2;
        using sumdv3 = Devices::sumdv3_out;
        using sport_aux = Devices::sport_aux;
        using messageBuffer = crsfBuffer;
        using compass = Devices::compass;
        using bluetooth = Devices::bt;
        using esc1_slave = Devices::esc1_slave;
        using esc2_slave = Devices::esc2_slave;
        using ws2812b_1 = Devices::ws2812b_1;
		using ws2812b_2 = Devices::ws2812b_2;
        using srv1_waveshare = Devices::srv1_waveshare;
        using srv2_waveshare = Devices::srv2_waveshare;
        using srv1_waveshare_stated = Devices::srv1_waveshare_stated;
        using srv2_waveshare_stated = Devices::srv2_waveshare_stated;
        using tp = void;
    };
    using crsf_cb = CrsfCallback<CrsfCallbackConfig, Devices::debug>;
    struct CrsfConfig {
        using rxpin = crsfrx;
        using txpin = crsftx;
        using systemTimer = Devices::systemTimer;
        using clock = Devices::clock;
        using dmaChRead  = csrfInDmaChannelComponent1;
        using dmaChWrite = csrfInDmaChannelComponent2;
        using debug = void;
        using tp = void;
        using callback = crsf_cb;
        static inline constexpr uint8_t fifoSize = 4;
    };
    struct SBus1Config {
        using clock = Devices::clock;
        using debug = void;
        using dmaChComponent = sbus1DmaChannelComponent;
        using systemTimer = Devices::systemTimer;
        using adapter = crsf_in::input;
        using pin = sbus_crsf_pin;
        using tp = void;
    };
    struct ServoCallbackConfig1;
    using servo1_cb = ServoCallback<0, ServoCallbackConfig1>;    
    struct ServoCallbackConfig1 {
        using systemTimer = Devices::systemTimer;
        using srv = Devices::srv1_waveshare;
        using crsf_cb = Devices::crsf_cb;
        // using debug = Devices::debug;
        using debug = void;
    };
    struct WS1Config {
        using pin = srv1_pin;
        using polar = polar1;
        using dmaChComponent = srv1DmaChannelComponent;
        using timer = systemTimer;
        using clk = clock;
        using callback = servo1_cb;
        using tp = void;
        using dbg = Devices::debug;
        using storage = Devices::storage;
    };
    struct WS2812B_Config_1 {
        using pin = srv1_pin;
        static inline constexpr uint8_t channel = 3;
        static inline constexpr uint8_t numLeds = 64;
        using dmaChWComponent = srv1DmaChannelComponent;
        using dmaReqGenComponent = void;
        using timer = systemTimer;
        using clock = Devices::clock;
        using tp = void;
        using debug = void;
        using storage = Devices::storage;
    };
    struct MpxConfig1 {
        using pin = srv1_pin;
        using debug = Devices::debug;
        using clock = Devices::clock;
        using dmaCh = srv1DmaChannelComponent;
        using dmaReqGenComponent = void;
        static inline constexpr uint8_t channel = 3;
    };
    struct Srv1SPortCallbackConfig;
    struct Srv1SPortConfig {
        using pin = srv1_pin;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = srv1DmaChannelComponent;
        using debug = Devices::debug;
        using tp = void;
        using callback = SPortTelemetryCallback<Srv1SPortCallbackConfig>;
    };
    struct ServoCallbackConfig2;
    using servo2_cb = ServoCallback<1, ServoCallbackConfig2>;    
    struct ServoCallbackConfig2 {
        using systemTimer = Devices::systemTimer;
        using srv = Devices::srv2_waveshare;
        using crsf_cb = Devices::crsf_cb;
        // using debug = Devices::debug;
        using debug = void;
    };
    struct WS2Config {
        using pin = srv2_pin;
        using polar = polar2;
        using dmaChComponent = srv2DmaChannelComponent;
        using timer = systemTimer;
        using clk = clock;
        using callback = servo2_cb;
        using tp = void;
        using dbg = void;
        using storage = Devices::storage;
    };
    struct WS2812B_Config_2 {
        using pin = srv2_pin;
        static inline constexpr uint8_t channel = 1;
        static inline constexpr uint8_t numLeds = 64;
        using dmaChWComponent = srv2DmaChannelComponent;
        using dmaReqGenComponent = srv2RegGen;
        using timer = systemTimer;
        using clock = Devices::clock;
        using tp = void;
        using debug = void;
        using storage = Devices::storage;
    };
    struct MpxConfig2 {
        using pin = srv2_pin;
        using debug = Devices::debug;
        using clock = Devices::clock;
        using dmaCh = srv2DmaChannelComponent;
        using dmaReqGenComponent = srv2RegGen;
        static inline constexpr uint8_t channel = 1;
    };
    struct Srv2SPortCallbackConfig;
    struct Srv2SPortConfig {
        using pin = srv2_pin;
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = srv2DmaChannelComponent;
        using debug = void;
        using tp = void;
        using callback = SPortTelemetryCallback<Srv2SPortCallbackConfig>;
    };
    struct SerialConfig1 {
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = esc1DmaChannelComponent;
        using pin = esc1_pin;
        using debug = void;
        using tp = void;
    };
    struct SerialConfig2 {
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = esc2DmaChannelComponent;
        using pin = esc2_pin_1;
        using debug = void;
        using tp = void;
    };
    struct VEscConfig1 {
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = esc1DmaChannelComponent;
        using pin = esc1_pin;
        using debug = void;
        using tp = void;
    };
    struct Esc1SbusConfig {
        using clock = Devices::clock;
        using debug = void;
        using dmaChComponent = esc1DmaChannelComponent;
        using systemTimer = Devices::systemTimer;
        using adapter = void;
        using pin = esc1_pin;
        using tp = void;
    };
    struct VEscConfig2 {
        using clock = Devices::clock;
        using systemTimer = Devices::systemTimer;
        using dmaChComponent = esc2DmaChannelComponent;
        using pin = esc2_pin_1;
        using debug = void;
        using tp = void;
    };
    struct Esc2SbusConfig {
        using clock = Devices::clock;
        using debug = void;
        using dmaChComponent = esc2DmaChannelComponent;
        using systemTimer = Devices::systemTimer;
        using adapter = void;
        using pin = esc2_pin_1;
        using tp = void;
    };
    struct RelayDebug {
        using debug = void;
        using tp = void;
    };
    struct PwmInOutConfig1 {
        using storage = Devices::storage;
        using clock = Devices::clock;
        using timer = systemTimer;
        using dmaChComponent1 = srv1DmaChannelComponent;
        using dmaChComponent2 = srv2DmaChannelComponent;
        using pin_in_1 = fb1_pin;
        using pin_in_2 = fb2_pin;
        using pin_out_1 = srv1_pin;
        using pin_out_2 = srv2_pin;
        using debug = Devices::debug;
    };
    struct ParaConfig1 {
        using storage = Devices::storage;
        using clock = Devices::clock;
        using timer = systemTimer;
        using out = srv1_pwm_out;
        using in = srv1_pwm_in;
        using polar = polar1;
        using debug = Devices::debug;
    };
    struct ParaConfig2 {
        using storage = Devices::storage;
        using clock = Devices::clock;
        using timer = systemTimer;
        using out = srv2_pwm_out;
        using in = srv2_pwm_in;
        using polar = polar2;
        using debug = Devices::debug;
    };

    
    struct CalibClient {
        static inline void update() {
            global::event = global::Event::CompassCalibUpdate;
        }
        static inline void start() {
            global::event = global::Event::CompassCalibStart;
        }
        static inline void end() {
            CrsfConfig::callback::update();
            CrsfConfig::callback::save();
            global::event = global::Event::CompassCalibEnd;
        }
    };
    using compassCalibClient = CalibClient;
    
    struct CompassConfig {
        using magnetometer = qmc5883l;
        using timer = systemTimer;
        using client = compassCalibClient;
        using accelerometer = mpu6050;
        using storage = Devices::storage;
        using tp = void;
        using debug = Devices::debug;
    };

#ifdef WAVESHARE_V4
    using stdComponents = StandardComponents<watchDog, debug, crsf_in, 
                                                    servo1_cb, servo2_cb, srv1_waveshare_stated, srv2_waveshare_stated, 
                                                    ledBlinker1, ledBlinker2, i2c, compass, servooutputs, escoutputs, relayoutputs, auxoutputs>;
#else    
    using stdComponents = StandardComponents<watchDog, debug, crsf_in, ledBlinker1, ledBlinker2, i2c, compass, servooutputs, escoutputs, relayoutputs, auxoutputs>;
#endif
    static inline void periodic() {
        stdComponents::periodic();
    }
    static inline void ratePeriodic() {
        stdComponents::ratePeriodic();
    }
    
    static inline void init() {
        clock::init();
        systemTimer::init();

        dma1::init();
        dma2::init();

        gpioa::init();
        gpiob::init();
        gpioc::init();

        sport_aux::setValue1(1000 * HW_VERSION + SW_VERSION);

        stdComponents::init();
        
        crsfBuffer::freeRun(true);
    }
};


