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

// use one(!) of the following options exclusively
// ATTENTION: in case of CRSF / SBUS / IBUS input is via PA1 (RX UART0) (PC1 (RX UART1) on hardware SSMSW01)
#define INPUT_CRSF // input via CRSF (ELRS only) (no rc-channel needed)
// #define INPUT_IBUS // input via IBUS (use subprotocol IBUS16 in 4in1-MPM) on channel 16
// #define INPUT_SBUS // input via SBUS (optional for ELRS, mandatory for other rc-link) on channel 16
// S.Port uses USART TX (half-duplex); SSMSW01: PC0.
// #define INPUT_SPORT // input via SPort (Phy-ID / App-ID see below)
// #define INPUT_SUMDV3 // input via SumDV3

#define DEFAULT_ADDRESS 0 // values: 0 ... 3 (must match value in widget)

// #define SBUS_INVERT // to receive SBus as "normal" uninverted serial data (invert SBUS means: invert an already inverted signal -> normal signal)

// use one(!) of the following options exclusively if input is via SBUS
#define USE_ELRS // SBus input only (see above)
// #define USE_AFHDS2A // SBus input only (see above) (using 4in1 MPM RF-module)
// #define USE_ACCST // SBus input only (see above) (using 4in1 MPM RF-module)

// #define DEBUG_OUTPUT // use TX of same input uart (if possible)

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

// #define USE_ACTIVE_LOW_OUPUTS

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


