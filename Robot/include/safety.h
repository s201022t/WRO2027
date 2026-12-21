#pragma once
#include "control.h"
#include "estimation.h"

namespace ml {
enum class Stage : uint8_t { Boot, SelfTest, Calibrating, Ready, Running, Stopping, Fault };
struct Lifecycle {
    Stage state=Stage::Boot;
    Fault cause=Good;
    bool enter(Stage next) {
        bool ok=(state==Stage::Boot && next==Stage::SelfTest) ||
            ((state==Stage::SelfTest || state==Stage::Ready) && next==Stage::Calibrating) ||
            ((state==Stage::Calibrating || state==Stage::Stopping) && next==Stage::Ready) ||
            (state==Stage::Ready && next==Stage::Running) ||
            (state==Stage::Running && next==Stage::Stopping);
        if (ok) state=next;
        return ok;
    }
    void latch(Fault why) {
        if (state!=Stage::Fault) cause=why;
        state=Stage::Fault;
    }
};

struct CalibrationGuard {
    static constexpr uint32_t timeoutMs=2500, maxGapMs=10;
    const uint32_t start;
    uint32_t lastFresh;
    explicit CalibrationGuard(uint32_t now):start(now),lastFresh(now) {}
    Fault check(uint32_t now, bool emergency) const {
        if (emergency) return EmergencyStop;
        if (now-start>=timeoutMs) return CalibrationError;
        return now-lastFresh>maxGapMs ? Stale : Good;
    }
    Fault received(uint32_t now, bool emergency) {
        Fault status=check(now,emergency);
        if (status==Good) lastFresh=now;
        return status;
    }
};

// Calibration units are deg/s. Only feed fresh IMU samples, never repeated registers.
struct QuietWindow {
    static constexpr unsigned samples=400;
    unsigned n=0, retries=0;
    float mean=0, m2=0, lo=0, hi=0, firstHalf=0, drift=0;
    void restart() {
        unsigned count=retries+1;
        *this=QuietWindow{};
        retries=count;
    }
    float variance() const { return n>1 ? m2/(n-1) : 0; }
    bool add(float z,bool moved) {
        if (moved || !finite(z) || std::fabs(z)>=12) {restart();return false;}
        if (!n) hi=lo=z;
        if (z<lo) lo=z;
        if (z>hi) hi=z;
        if (hi-lo>=5) {restart();return false;}
        float delta=z-mean;
        mean+=delta/++n;
        m2+=delta*(z-mean);
        if (n==samples/2) firstHalf=mean;
        if (n<samples) return false;
        drift=2*std::fabs(mean-firstHalf);
        if (std::fabs(mean)<10 && variance()<=.25f && drift<=.25f) return true;
        restart();
        return false;
    }
};

// A second press requests a monotone reduction of the last duty. Never
// reverse a wheel or keep a servo energised during an operator stop.
struct SoftStop {
    static constexpr uint32_t durationUs=50000;
    uint32_t start=0;
    int left=0,right=0;
    bool step(uint32_t now, Output& output) const {
        uint32_t elapsed=now-start;
        output=Output{};
        if (elapsed>=durationUs) return true;
        float factor=1-float(elapsed)/durationUs;
        output.l=(left/1000.f)*factor;
        output.r=(right/1000.f)*factor;
        return false;
    }
    uint32_t stillUs=0;
    Fault stopped(uint32_t now,uint32_t dt,bool quiet) {
        stillUs=quiet?stillUs+dt:0;
        if (stillUs>=30000) return Aborted;
        return now-start>=1000000 ? UnsafeStop : Good;
    }
};

// Shared debounce logic. Running stop requests must not be discarded on a gap.
struct PressLatch {
    bool armed=false, pressing=false;
    uint32_t since=0;
    void reset(uint32_t now) { armed=pressing=false; since=now; }
    bool read(uint32_t now, bool enabled, bool pressed) {
        if (!enabled) { reset(now); return false; }
        if (!pressed) {
            if (pressing) reset(now);
            if (now-since>=50) armed=true;
        } else if (!armed) {
            reset(now);
        } else if (!pressing) {
            pressing=true; since=now;
        } else if (now-since>=35) {
            reset(now);
            return true;
        }
        return false;
    }
};
// Only the READY start path can wait for a new release after missed polls.
struct StartLatch {
    static constexpr uint32_t maxPollGapMs=10;
    PressLatch press{};
    uint32_t lastPoll=0;
    bool needRelease=true;
    void reset(uint32_t now) {
        press.reset(now);
        lastPoll=now;
        needRelease=true;
    }
    bool read(uint32_t now, bool enabled, bool pressed) {
        if (!enabled || now-lastPoll>maxPollGapMs) reset(now);
        lastPoll=now;
        if (!enabled) return false;
        if (needRelease) {
            if (pressed) return false;
            press.reset(now);
            needRelease=false;
        }
        bool fired=press.read(now,true,pressed);
        if (pressed && !press.armed) needRelease=true;
        return fired;
    }
};
struct DriveGuard {
    int32_t prior=0;
    uint32_t idle=0, wrong=0;
    int dir=0;
    Fault check(int32_t count, int duty, float mmPerCount, uint32_t elapsedUs) {
        int32_t delta=countDelta(uint32_t(count),uint32_t(prior));
        prior=count;
        int sign=(duty>0)-(duty<0);
        if (!sign || sign!=dir) { wrong=idle=0; dir=sign; }
        if (sign) {
            if (!delta) idle+=elapsedUs;
            else idle=0;
            if (sign*mmPerCount*delta<0) wrong++;
            else if (delta) wrong=0;
        }
        if (idle>=150000) return Stalled;
        if (wrong>=40) return WrongDirection;
        return Good;
    }
};
inline Fault checkOutput(const Output& o, float cap) {
    if (o.fault!=Good) return o.fault;
    if (!finite(o.l) || !finite(o.r) || !finite(o.vl) || !finite(o.vr) ||
        !finite(cap) || cap<0 || cap>.30f || std::fabs(o.l)>cap || std::fabs(o.r)>cap)
        return Invalid;
    return Good;
}
} // namespace ml
