#pragma once
// MotionPIO control interface. Units are mm, s, clockwise degrees and duty fraction.
#include <cmath>
#include <cstdint>

namespace ml {
inline bool finite(float x) { return std::isfinite(x); }
inline float clip(float x, float bound) { return x>bound?bound:x<-bound?-bound:x; }
inline bool positive(float x, float high) { return x>0 && x<=high; }
inline float halfTrack(float track) { return track*0.00872664626f; }  // mm/degree

struct Model { float ks, kv, ka, kp, ki; };
struct Settings {
    float mmL, mmR, track;
    Model left, right;
    float posGain, yawGain, rateGain, cap;
    float mmTol, degTol, speedTol, rateTol;
};
static_assert(sizeof(Settings)==21*sizeof(float));
inline bool validModel(Model m) {
    return m.ks>=0 && m.ks<=.30f && positive(m.kv,.02f) &&
           m.ka>=0 && m.ka<=.002f && m.kp>=0 && m.kp<=.01f && m.ki>=0 && m.ki<=.1f;
}
inline bool validSettings(const Settings& c) {
    return std::fabs(c.mmL)>=.0001f && std::fabs(c.mmL)<=10 &&
           std::fabs(c.mmR)>=.0001f && std::fabs(c.mmR)<=10 &&
           c.track>=50 && c.track<=400 && validModel(c.left) && validModel(c.right) &&
           positive(c.posGain,30) && positive(c.yawGain,30) && c.rateGain>=0 && c.rateGain<=3 &&
           positive(c.cap,.30f) && positive(c.mmTol,5) && positive(c.degTol,5) &&
           positive(c.speedTol,50) && positive(c.rateTol,20);
}
constexpr float maxSpeed=1200, maxAccel=2500, maxJerk=30000;
inline bool validTrack(const Settings& c, float mm, float deg, float seconds) {
    const float d=std::fabs(mm)+halfTrack(c.track)*std::fabs(deg);
    return validSettings(c) && std::fabs(mm)<=2500 && std::fabs(deg)<=360 && d>0 &&
           seconds>=.2f && seconds<=5.2f && 1.875f*d<=maxSpeed*seconds &&
           5.774f*d<=maxAccel*seconds*seconds && 60*d<=maxJerk*seconds*seconds*seconds;
}
enum Fault : uint8_t {
    Good, Aborted, CounterError, IMUError, Deadline, Timeout, Invalid, Stale, Stalled,
    LineLost, LineError, CrossingMissing, UnsafeStop, WrongDirection, MovingAtStart, Overspeed
};

struct Wheel {
    float sum=0;
    static float base(Model m, float v, float a, float measured) {
        return m.ks*((v>0)-(v<0))+m.kv*v+m.ka*a+m.kp*(v-measured);
    }
    void transfer(Model m, float v, float a, float measured, float previousDuty, float cap) {
        sum=clip(previousDuty-base(m,v,a,measured),cap);
    }
    float step(Model m, float v, float a, float measured, float dt, float cap) {
        const float e=v-measured;
        const float ffAndP=base(m,v,a,measured);
        if (!finite(ffAndP) || !positive(dt,.003f) || !positive(cap,.30f) || !finite(m.ki))
            return NAN;
        float next=clip(sum+m.ki*e*dt,cap);
        if (std::fabs(ffAndP+next)<=cap || (ffAndP+next)*e<0) sum=next;
        return clip(ffAndP+sum,cap);
    }
};
struct State { float x, yaw, rate, vl, vr; };
struct Reference { float x, yaw, v, rate, a, angAccel; };
struct Output {
    float l=0, r=0, vl=0, vr=0;
    bool done=false;
    Fault fault=Good;
    uint16_t servoChannel=0, pulseUs=0;
    static Output failed(Fault error) { Output o; o.fault=error; return o; }
};
struct Control {
    Wheel l, r;
    float hold=0;
    Output track(const Settings& c, State s, Reference ref, bool atEnd, float dt,
                 float wheelLimit=maxSpeed) {
        float ex=ref.x-s.x, ey=ref.yaw-s.yaw;
        if (!validSettings(c) || !positive(dt,.003f) || !positive(wheelLimit,maxSpeed) ||
            !finite(ex) || !finite(ey) || !finite(s.rate) || !finite(s.vl) || !finite(s.vr) ||
            !finite(ref.v) || !finite(ref.rate) || !finite(ref.a) || !finite(ref.angAccel))
            return Output::failed(Invalid);
        Output o;
        if (atEnd && std::fabs(ex)<=c.mmTol && std::fabs(ey)<=c.degTol) {
            if (std::fabs(s.vl)<=c.speedTol && std::fabs(s.vr)<=c.speedTol &&
                std::fabs(s.rate)<=c.rateTol) hold+=dt;
            else hold=0;
            l.sum=r.sum=0;
            o.done=hold>=.08f;
            return o;
        }
        hold=0;
        // Common mode controls displacement. Differential mode synchronises via heading and rate.
        float v=ref.v+c.posGain*ex;
        float w=halfTrack(c.track)*(ref.rate+c.yawGain*ey+c.rateGain*(ref.rate-s.rate));
        float peak=std::fabs(v)+std::fabs(w);
        if (!finite(peak)) return Output::failed(Invalid);
        float scale=peak>wheelLimit ? wheelLimit/peak : 1;
        o.vl=(v+w)*scale;
        o.vr=(v-w)*scale;
        float dw=halfTrack(c.track)*ref.angAccel;
        o.l=l.step(c.left,o.vl,(ref.a+dw)*scale,s.vl,dt,c.cap);
        o.r=r.step(c.right,o.vr,(ref.a-dw)*scale,s.vr,dt,c.cap);
        if (!finite(o.l) || !finite(o.r)) return Output::failed(Invalid);
        return o;
    }
};
} // namespace ml
