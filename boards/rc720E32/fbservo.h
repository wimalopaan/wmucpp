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

#include <numbers>
#include <chrono>

#include "etl/event.h"

#include "ressources.h"
#include "pid.h"

using namespace std::literals::chrono_literals;

namespace detail {
    // Keep arithmetic out of the per-channel template instances.
    [[gnu::noinline]]
    inline uint16_t feetechNormalize(const uint16_t a, const bool dynamic,
                                    uint16_t& fbMin, uint16_t& fbMax, uint16_t& fbRange) {
        if (dynamic) {
            if (a < fbMin) {
                fbMin = a;
                fbRange = fbMax - fbMin;
            }
            else if (a > fbMax) {
                fbMax = a;
                fbRange = fbMax - fbMin;
            }
        }
        if (fbRange < 10) {
            return 0;
        }
        const int32_t v = std::clamp(a, fbMin, fbMax);
        return ((v - int32_t{fbMin}) * 4095) / fbRange;
    }

    [[gnu::noinline]]
    inline int16_t feetechError(const uint16_t phi, const uint16_t fb,
                               uint16_t& lastPhi, int16_t& turns) {
        const int16_t d = fb - lastPhi;
        if (d >= 2048) {
            turns -= 1;
        }
        else if (d <= -2048) {
            turns += 1;
        }
        lastPhi = fb;
        const int16_t e = phi - fb;
        if (e > 2048) {
            return e - 4096;
        }
        else if (e < -2048) {
            return e + 4096;
        }
        return e;
    }

    [[gnu::noinline]]
    inline uint16_t feetechPwm(PID<int32_t, 1000>& pid, const int16_t error,
                              const uint16_t gain, const bool useDead,
                              const uint16_t deadP, const uint16_t deadN, const uint16_t deadMid) {
        const int32_t o = (pid.process(error) * gain) / 10;
        int32_t oo = 0;
        if (useDead) {
            if (o > 0) {
                oo = o + deadP;
            }
            else if (o < 0) {
                oo = o + deadN;
            }
            else {
                oo = o + deadMid;
            }
        }
        else {
            oo = o + deadMid;
        }
        return std::clamp(oo, int32_t(172), int32_t(1811));
    }
}

template<uint8_t N, typename In, typename Fb, typename Out, typename CalibCB, typename systemTimer, typename Debug>
struct Feetech {
    using debug = Debug;

    enum class Event : uint8_t {None, Calibrate, StopCalib};
    enum class State : uint8_t {Start, WaitNoise, Noise,
                                StartPosition, StartPositionRotate, StartPositionStop, StartPositionStopDecrease,
                                DeadStartP, DeadSetP, DeadTestP,
                                DeadTestWait,
                                DeadStartN, DeadSetN, DeadTestN,
                                DeadEnd,
                                RangeStart, RangeRun, RangeEnd,
                                Run,
                                Error};

    static inline constexpr External::Tick<systemTimer> noiseMeasureTicks{1000ms};
    static inline constexpr External::Tick<systemTimer> noiseWaitTicks{100ms};
    static inline constexpr External::Tick<systemTimer> deadSettleTicks{200ms};
    static inline constexpr External::Tick<systemTimer> rangeTicks{50ms};
    static inline constexpr External::Tick<systemTimer> initTicks{500ms};
    static inline constexpr External::Tick<systemTimer> debugTicks{250ms};

    static inline void init() {
        IO::outl<debug>("# FT init");
        mState = State::Start;
        mEvent = Event::None;
        mStateTick.reset();
        RessourceCount<Fb>::acquire([]{
            Fb::init();
        });
        RessourceCount<Out>::acquire([]{
            Out::init();
        });
        mTurns = 0;
        mActive = true;
    }
    static inline void reset() {
        IO::outl<debug>("# FT reset");
        mActive = false;
        RessourceCount<Fb>::release([]{
            Fb::reset(); // only if last
        });
        RessourceCount<Out>::release([]{
            Out::reset(); // only if last
        });
    }
    static inline std::pair<uint8_t, uint8_t> hwVersion() {
        return {255, 255};
    }
    static inline std::pair<uint8_t, uint8_t> fwVersion() {
        return {255, 255};
    }
    static inline int8_t turns() {
        return mTurns;
    }
    static inline int16_t absPos() {
        return (mTurns * 4096) + mLastPhi;
    }
    static inline uint16_t actualPos() {
        return mLastPhi;
    }
    static inline void calibOnStart(const bool on) {
        mCalibOnStart = on;
    }
    static inline void useDead(const bool on) {
        mUseDead = on;
    }
    static inline void useDynamicRange(const bool on) {
        mDynamic = on;
    }
    static inline void deadMin(const uint16_t v) {
        mDeadN = v;
        mDeadMid = (mDeadP + mDeadN) / 2;
    }
    static inline void deadMax(const uint16_t v) {
        mDeadP = v;
        mDeadMid = (mDeadP + mDeadN) / 2;
    }
    static inline void fbMin(const uint16_t v) {
        mFbMin = v;
        mFbRange= std::max((mFbMax - mFbMin), 3500);
    }
    static inline void fbMax(const uint16_t v) {
        mFbMax = v;
        mFbRange= std::max((mFbMax - mFbMin), 3500);
    }
    static inline void PID_gain(const uint16_t v) {
        mGain = v;
    }
    static inline void PID_kp(const uint16_t v) {
        mPid.kp(v);
    }
    static inline void PID_ki(const uint16_t v) {
        mPid.ki(v);
    }
    static inline void PID_kd(const uint16_t v) {
        mPid.kd(v);
    }
    static inline void event(const Event e) {
        mEvent = e;
    }
    static inline void startCalibrate() {
        event(Event::Calibrate);
    }
    static inline void stopCalibrate() {
        event(Event::StopCalib);
    }
    static inline bool isCalibrating() {
        return mActive && !((mState == State::Run) || (mState == State::Start) || (mState == State::Error));
    }
    static inline bool calibrationFailed() {
        return mActive && (mState == State::Error);
    }
    static inline void ratePeriodic() {
        if (!mActive) {
            return;
        }
        ++mDebugTick;
        const auto oldState = mState;
        ++mStateTick;
        const bool calibrationStopped = mEvent.is(Event::StopCalib) && isCalibrating();
        if (calibrationStopped) {
            restoreCalibration();
            mState = State::Run;
        }
        switch(mState) {
        case State::Start:
            if (!mCalibOnStart) {
                mState = State::Run;
            }
            else {
                mStateTick.on(initTicks, []{
                    mState = State::WaitNoise;
                });
            }
            break;
        case State::WaitNoise:
            mStateTick.on(noiseWaitTicks, []{
                mState = State::Noise;
            });
            break;
        case State::Noise:
        {
            const uint16_t v = Fb::read();
            mNoiseMax = std::max(mNoiseMax, v);
            mNoiseMin = std::min(mNoiseMin, v);
            mStateTick.on(noiseMeasureTicks, []{
                mNoiseAmplitude = mNoiseMax - mNoiseMin;
                mState = State::StartPositionRotate;
            });
        }
            break;
        case State::StartPosition:
            if (const uint16_t v = Fb::read(); (v > 1500) && (v < 2500)) {
                mState = State::StartPositionStop;
            }
            mStateTick.on(deadSettleTicks, []{
                if (const uint16_t d = std::abs(mLastFb - Fb::read()); d < 2 * mNoiseAmplitude) {
                    mLastPwm += 100;
                    if (mLastPwm < 1700) {
                        Out::set(mLastPwm);
                    }
                    else {
                        mState = State::Error;
                    }
                }
            });
            break;
        case State::StartPositionRotate:
            mState = State::StartPosition;
            break;
        case State::StartPositionStop:
            mStateTick.on(deadSettleTicks, []{
                if (const uint16_t d = std::abs(mLastFb - Fb::read()); d < 2 * mNoiseAmplitude) {
                    mState = State::DeadStartP;                                        
                }
                else {
                    mState = State::StartPositionStopDecrease;
                }
            });
            break;
        case State::StartPositionStopDecrease:
            mStateTick.on(deadSettleTicks, []{
                if (mLastPwm < 900) {
                    mState = State::Error;
                }
                else {
                    mState = State::StartPositionStop;                
                }
            });
            break;
        case State::DeadStartP:
            mStateTick.on(deadSettleTicks, []{
                mState = State::DeadSetP;
            });
            break;
        case State::DeadSetP:
            if (mDeadP >= (Out::pwm::sbusMid + 200)) {
                mState = State::Error;
            }
            else {
                mStateTick.on(deadSettleTicks, []{
                    mState = State::DeadTestP;
                });
            }
            break;
        case State::DeadTestP:
        {
            const uint16_t fb = Fb::read();
            const uint16_t d = std::abs(fb - mLastFb);
            if (d > (2 * mNoiseAmplitude)) {
                mState = State::DeadTestWait;
                mFbInc = (fb > mLastFb);
            }
            else {
                mState = State::DeadSetP;
            }
        }
            break;
        case State::DeadTestWait:
            mStateTick.on(deadSettleTicks, []{
                mState = State::DeadStartN;
            });
            break;
        case State::DeadStartN:
            mStateTick.on(deadSettleTicks, []{
                mState = State::DeadSetN;
            });
            break;
        case State::DeadSetN:
            if (mDeadN <= (Out::pwm::sbusMid - 200)) {
                mState = State::Error;
            }
            else {
                mStateTick.on(deadSettleTicks, []{
                    mState = State::DeadTestN;
                });
            }
            break;
        case State::DeadTestN:
        {
            const uint16_t fb = Fb::read();
            const uint16_t d = std::abs(fb - mLastFb);
            if (d > (2 * mNoiseAmplitude)) {
                mState = State::DeadEnd;
            }
            else {
                mState = State::DeadSetN;
            }
        }
            break;
        case State::DeadEnd:
            mStateTick.on(deadSettleTicks, []{
                mState = State::RangeStart;
            });
            break;
        case State::RangeStart:
            mStateTick.on(deadSettleTicks, []{
                mState = State::RangeRun;
            });
            break;
        case State::RangeRun:
        {
            const uint16_t v = Fb::read();
            if (v > mFbMax) {
                mFbMax = v;
            }
            else if (v < mFbMin) {
                mFbMin = v;
            }
            mFbRange = mFbMax - mFbMin;
            mStateTick.on(rangeTicks, [&]{
                const bool increasing = (v > mFbLast);
                mFbLast = v;
                if ((mFbRange > 3000) && (mFbInc != increasing)) {
                    mState = State::RangeEnd;
                }
            });
            mDebugTick.on(debugTicks, [&]{
                IO::outl<Debug>("# RangeRun: fbMin: ", mFbMin, " fbMax: ", mFbMax, " v: ", v);
            });
        }
            break;
        case State::RangeEnd:
            mState = State::Run;
            break;
        case State::Run:
        {
            if (calibrationStopped) {
                break;
            }
            if (mEvent.is(Event::Calibrate)) {
                mState = State::WaitNoise;
                break;
            }
            const uint16_t oc = detail::feetechPwm(mPid, error(), mGain, mUseDead, mDeadP, mDeadN, mDeadMid);
            Out::set(oc);
            mStateTick.on(debugTicks, [&]{
                IO::outl<Debug>("# RangeRun: fbMin: ", mFbMin, " fbMax: ", mFbMax);
            });
        }
            break;
        case State::Error:
            mEvent.on(Event::Calibrate, []{
                mState = State::WaitNoise;
            });
            break;
        }
        if (oldState != mState) {
            mStateTick.reset();
            switch(mState) {
            case State::Start:
                break;
            case State::WaitNoise:
                mSavedCalibration = {mDeadN, mDeadP, mDeadMid, mFbMin, mFbMax, mFbRange};
                mNoiseMax = 0;
                mNoiseMin = std::numeric_limits<uint16_t>::max();
                Out::set(mDeadMid);
                IO::outl<Debug>("# Srv:WaitNoise");
                CalibCB::onCalibStart();
                break;
            case State::Noise:
                IO::outl<Debug>("# Srv:Noise");
                break;
            case State::StartPosition:
                IO::outl<Debug>("# Srv:StartPosition: Noise: ", mNoiseAmplitude);
                break;
            case State::StartPositionRotate:
                IO::outl<Debug>("# Srv:StartPositionRotate");
                mLastFb = Fb::read();
                mLastPwm = 992 + 200;
                Out::set(mLastPwm); // rotate
                break;
            case State::StartPositionStop:
                IO::outl<Debug>("# Srv:StartPositionStop");
                mLastPwm = 992;
                Out::set(mLastPwm); 
                mLastFb = Fb::read();
                break;
            case State::StartPositionStopDecrease:
                IO::outl<Debug>("# Srv:StartPositionStopDecrease");
                mLastPwm -= 10;
                Out::set(mLastPwm); 
                mLastFb = Fb::read();
                break;
            case State::DeadStartP:
                mNoiseAmplitude = std::clamp(mNoiseAmplitude, uint16_t{2}, uint16_t{10});
                mLastFb = Fb::read();
                mDeadMid = Out::pwm::sbusMid;
                Out::set(mDeadMid);
                mDeadP = mDeadMid;
                IO::outl<Debug>("# Srv:DeadStartP NoiseA: ", mNoiseAmplitude);
                break;
            case State::DeadSetP:
                mDeadP += mDeadInc;
                IO::outl<Debug>("# Srv:DeadSetP fb: ", mLastFb, " pwm: ", mDeadP);
                if (mDeadP < (Out::pwm::sbusMid + 200)) {
                    Out::set(mDeadP);
                }
                break;
            case State::DeadTestP:
                IO::outl<Debug>("# Srv:DeadTestP");
                break;
            case State::DeadTestWait:
                IO::outl<Debug>("# Srv:DeadTestWait");
                mDeadMid = Out::pwm::sbusMid;
                Out::set(mDeadMid);
                break;
            case State::DeadStartN:
                IO::outl<Debug>("# Srv:DeadStartN NoiseA: ", mNoiseAmplitude);
                mLastFb = Fb::read();
                mDeadN = Out::pwm::sbusMid - (mDeadP - Out::pwm::sbusMid);
                Out::set(mDeadN);
                break;
            case State::DeadSetN:
                mDeadN -= mDeadInc;
                IO::outl<Debug>("# Srv:DeadSetN fb: ", mLastFb, " pwm: ", mDeadN);
                if (mDeadN > (Out::pwm::sbusMid - 200)) {
                    Out::set(mDeadN);
                }
                break;
            case State::DeadTestN:
                IO::outl<Debug>("# Srv:DeadTestN");
                break;
            case State::DeadEnd:
                mDeadMid = (mDeadP + mDeadN) / 2;
                Out::set(mDeadMid);
                IO::outl<Debug>("# Srv:DeadEnd: ", mDeadP, " N: ", mDeadN, " M: ", mDeadMid);
                break;
            case State::RangeStart:
                IO::outl<Debug>("# Srv:RangeStart");
                mFbMax = mFbMin = mFbLast = Fb::read();
                mFbRange = 0;
                Out::set(mDeadP + 100);
                break;
            case State::RangeRun:
                IO::outl<Debug>("# Srv:RangeRun");
                break;
            case State::RangeEnd:
                mFbRange = mFbMax - mFbMin;
                IO::outl<Debug>("# Srv:RangeEnd fbmax: ", mFbMax, " fbmin: ", mFbMin, " fbrange: ", mFbRange);
                break;
            case State::Run:
                if ((oldState == State::RangeEnd) && !calibrationStopped) {
                    CalibCB::deadMin(mDeadN);
                    CalibCB::deadMax(mDeadP);
                    CalibCB::fbMin(mFbMin);
                    CalibCB::fbMax(mFbMax);
                }
                Out::set(mDeadMid);
                IO::outl<Debug>("# Srv:Run");
                CalibCB::onCalibStop();
                break;
            case State::Error:
                restoreCalibration();
                Out::set(mDeadMid);
                IO::outl<Debug>("# Srv:Error");
                CalibCB::onCalibError();
                break;
            }
        }
    }
    private:
    static inline void restoreCalibration() {
        mDeadN = mSavedCalibration.deadN;
        mDeadP = mSavedCalibration.deadP;
        mDeadMid = mSavedCalibration.deadMid;
        mFbMin = mSavedCalibration.fbMin;
        mFbMax = mSavedCalibration.fbMax;
        mFbRange = mSavedCalibration.fbRange;
    }
    static inline uint16_t normalized() {
        return detail::feetechNormalize(Fb::read(), mDynamic, mFbMin, mFbMax, mFbRange);
    }

    static inline int16_t error() {
        const uint16_t phi = In::phi();
        const uint16_t fb = normalized();
        return detail::feetechError(phi, fb, mLastPhi, mTurns);
    }
    static inline bool mActive = false;
    static inline bool mDynamic = true;
    static inline int16_t mTurns = 0;
    static inline bool mCalibOnStart = true;
    static inline bool mUseDead = false;
    static inline uint16_t mGain = 20;
    static inline PID<int32_t, 1000> mPid{1000, -1000, 1000, 0, 210};
    static inline uint16_t mNoiseAmplitude{2};
    static inline uint16_t mNoiseMax{0};
    static inline uint16_t mNoiseMin{std::numeric_limits<uint16_t>::max()};
    static inline uint16_t mLastPwm{992};
    static inline uint16_t mLastFb{0};
    static inline uint16_t mLastPhi{0};
    static inline uint16_t mDeadMid{913};
    static inline uint16_t mDeadInc{1};
    static inline uint16_t mDeadP{1004};
    static inline uint16_t mDeadN{822};
    static inline uint16_t mFbRange{0};
    static inline uint16_t mFbLast{0};
    static inline uint16_t mFbMax{std::numeric_limits<uint16_t>::max()};
    static inline uint16_t mFbMin{0};
    static inline bool mFbInc = false;
    struct CalibrationValues {
        uint16_t deadN, deadP, deadMid, fbMin, fbMax, fbRange;
    };
    static inline CalibrationValues mSavedCalibration{};
    static inline etl::Event<Event> mEvent;
    static inline State mState{State::Start};
    static inline External::Tick<systemTimer> mStateTick;
    static inline External::Tick<systemTimer> mDebugTick;
};
