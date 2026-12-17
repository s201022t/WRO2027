#pragma once
#include "control.h"
#include "estimation.h"

namespace ml {
// Require an uninterrupted release and a fresh press after every inhibition.
struct StartLatch {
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
