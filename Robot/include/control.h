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
constexpr float maxRate=900; // leave headroom below the nominal +/-1000 deg/s gyro range
inline bool validTrack(const Settings& c, float mm, float deg, float seconds) {
    const float d=std::fabs(mm)+halfTrack(c.track)*std::fabs(deg);
    return validSettings(c) && std::fabs(mm)<=2500 && std::fabs(deg)<=360 && d>0 &&
           seconds>=.2f && seconds<=5.2f && 1.875f*d<=maxSpeed*seconds &&
           1.875f*std::fabs(deg)<=maxRate*seconds &&
           5.774f*d<=maxAccel*seconds*seconds && 60*d<=maxJerk*seconds*seconds*seconds;
}
enum Fault : uint8_t {
    Good, Aborted, CounterError, IMUError, Deadline, Timeout, Invalid, Stale, Stalled,
    LineLost, LineError, CrossingMissing, UnsafeStop, WrongDirection, MovingAtStart, Overspeed,
    CoreTimeout, LogOverflow, EmergencyStop, CalibrationError, ConfigError, SensorError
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
struct State {
    float x, yaw, rate, vl, vr;
    int32_t countL=0, countR=0; // raw run-relative counts, independent of the speed filter
};
struct Reference { float x, yaw, v, rate, a, angAccel; };
enum class MotionPhase : uint8_t { Idle, Tracking, Braking, Settling, Holding, Arm };
enum class Transition : uint8_t { None, Pass, Settled, Fault };
struct Output {
    float l=0, r=0, vl=0, vr=0;
    bool done=false;
    Fault fault=Good;
    uint16_t servoChannel=0, pulseUs=0;
    uint8_t segment=0, motion=0, phase=0, transition=0;
    bool saturated=false;
    static Output failed(Fault error) {
        Output o;
        o.fault=error;
        o.transition=uint8_t(Transition::Fault);
        return o;
    }
};

// Local commissioning parameters, never part of the remotely tunable Settings.
// Initial planning estimates only. Measure braking under load before enabling.
struct BrakeModel {
    float decel=maxAccel, delay=.008f;
    bool valid() const { return positive(decel,maxAccel) && delay>=0 && delay<=.2f; }
    float distance(float speed) const {
        return speed*speed/(2*decel)+std::fabs(speed)*delay;
    }
    float speedAt(float remaining) const {
        float lag=delay*decel;
        return std::sqrt(lag*lag+2*decel*remaining)-lag;
    }
};
struct StopTarget {
    float x, yaw;
    bool linear, angular;
    float settle=.080f;
    BrakeModel model{};
};

// Explicit, short wheel-position hold only after a successful precision stop.
// A zero-initialized policy cannot drive either wheel.
struct HoldPolicy {
    float seconds=0, kp=0, kd=0, cap=0;
    bool valid() const {
        return seconds>=.04f && seconds<=1 && positive(kp,.1f) &&
               positive(kd,.01f) && positive(cap,.05f);
    }
};
struct WheelHold {
    int32_t left=0,right=0;
    float elapsed=0,l=0,r=0;
    void begin(State s) { left=s.countL; right=s.countR; elapsed=l=r=0; }
    Output tick(const Settings& c, const HoldPolicy& h, State s, float dt) {
        if (!h.valid() || !validSettings(c) || !positive(dt,.003f)) return Output::failed(Invalid);
        // A wrap or excessive motion while holding is a fault, not a new target.
        float ex=float(int64_t(left)-s.countL)*c.mmL, ey=float(int64_t(right)-s.countR)*c.mmR;
        if (!(std::fabs(ex)<=5 && std::fabs(ey)<=5 && std::fabs(s.vl)<=100 &&
              std::fabs(s.vr)<=100 && std::fabs(s.rate)<=30)) return Output::failed(UnsafeStop);
        elapsed+=dt;
        Output o;
        o.phase=uint8_t(MotionPhase::Holding);
        if (elapsed>=h.seconds) {
            if (std::fabs(ex)>c.mmTol || std::fabs(ey)>c.mmTol || std::fabs(s.vl)>c.speedTol ||
                std::fabs(s.vr)>c.speedTol || std::fabs(s.rate)>c.rateTol)
                return Output::failed(UnsafeStop);
            o.done=true;
            return o;
        }
        // 0.5 duty/s slew in both directions. Reserve enough time to release.
        float cap=std::fmin(.5f*(h.seconds-elapsed),std::fmin(h.cap,c.cap));
        auto drive=[&](float e,float v,float prior) {
            float demand=std::fabs(e)<=.15f && std::fabs(v)<=c.speedTol ? 0 : h.kp*e-h.kd*v;
            if (std::fabs(demand)>cap) o.saturated=true;
            return prior+clip(clip(demand,cap)-prior,.5f*dt);
        };
        o.l=l=drive(ex,s.vl,l);
        o.r=r=drive(ey,s.vr,r);
        return o;
    }
};
struct Control {
    Wheel l, r;
    float hold=0;
    float lastDutyL=0,lastDutyR=0;
    int32_t lastL=0,lastR=0;
    Output track(const Settings& c, State s, Reference ref, bool atEnd, float dt,
                 float wheelLimit=maxSpeed, const StopTarget* stop=nullptr) {
        float ex=ref.x-s.x, ey=ref.yaw-s.yaw;
        if (!validSettings(c) || !positive(dt,.003f) || !positive(wheelLimit,maxSpeed) ||
            !finite(ex) || !finite(ey) || !finite(s.rate) || !finite(s.vl) || !finite(s.vr) ||
            !finite(ref.v) || !finite(ref.rate) || !finite(ref.a) || !finite(ref.angAccel) ||
            (stop && (!stop->model.valid() || !finite(stop->x) || !finite(stop->yaw) ||
                      !(stop->settle>=.030f && stop->settle<=.080f))))
            return Output::failed(Invalid);
        Output o;
        bool unchanged=s.countL==lastL && s.countR==lastR;
        lastL=s.countL;
        lastR=s.countR;
        if (atEnd && std::fabs(ex)<=c.mmTol && std::fabs(ey)<=c.degTol) {
            if (unchanged && std::fabs(s.vl)<=c.speedTol && std::fabs(s.vr)<=c.speedTol &&
                std::fabs(s.rate)<=c.rateTol) hold+=dt;
            else hold=0;
            lastDutyL=lastDutyR=l.sum=r.sum=0;
            o.phase=uint8_t(MotionPhase::Settling);
            o.done=hold>=(stop?stop->settle:.080f);
            return o;
        }
        hold=0;
        // Common mode controls displacement. Differential mode synchronises via heading and rate.
        float v=ref.v+c.posGain*ex;
        const float radius=halfTrack(c.track);
        float angular=ref.rate+c.yawGain*ey+c.rateGain*(ref.rate-s.rate);
        if (!finite(angular)) return Output::failed(Invalid);
        float w=radius*clip(angular,maxRate);
        bool braking=ref.v*ref.a<0 || ref.rate*ref.angAccel<0;
        if (stop) {
            // Convert yaw to differential wheel travel. For a pure spin this
            // is exactly theta = omega^2/(2 alpha) + |omega| * delay.
            float dx=stop->linear?stop->x-s.x:0;
            float dy=stop->angular?radius*(stop->yaw-s.yaw):0;
            float remaining=std::fabs(dx)+std::fabs(dy);
            float actual=(stop->linear?.5f*std::fabs(s.vl+s.vr):0)+
                         (stop->angular?radius*std::fabs(s.rate):0);
            float requested=(stop->linear?std::fabs(v):0)+(stop->angular?std::fabs(w):0);
            if (requested>0 && stop->model.distance(std::fmax(actual,requested))>=remaining) {
                braking=true;
                float k=std::fmin(1.f,stop->model.speedAt(remaining)/requested);
                if (stop->linear) {
                    v*=k;
                    if (v*ref.a>=0 || v*dx<0) ref.a=0;
                    if (v*dx<0) v=0;
                }
                if (stop->angular) {
                    w*=k;
                    if (w*ref.angAccel>=0 || w*dy<0) ref.angAccel=0;
                    if (w*dy<0) w=0;
                }
            }
        }
        o.phase=uint8_t(atEnd?MotionPhase::Settling:braking?MotionPhase::Braking:MotionPhase::Tracking);
        float peak=std::fabs(v)+std::fabs(w);
        if (!finite(peak)) return Output::failed(Invalid);
        float scale=peak>wheelLimit ? wheelLimit/peak : 1;
        o.vl=(v+w)*scale;
        o.vr=(v-w)*scale;
        float dw=halfTrack(c.track)*ref.angAccel;
        o.l=l.step(c.left,o.vl,(ref.a+dw)*scale,s.vl,dt,c.cap);
        o.r=r.step(c.right,o.vr,(ref.a-dw)*scale,s.vr,dt,c.cap);
        if (!finite(o.l) || !finite(o.r)) return Output::failed(Invalid);
        o.saturated=std::fabs(angular)>maxRate || scale<1 ||
                    std::fabs(o.l)>=c.cap || std::fabs(o.r)>=c.cap;
        // Never switch directly between drive polarities. While the wheel is
        // visibly moving, inhibit reverse drive until current limits and active
        // braking have been characterised. Clear the blocked integral demand.
        auto guard=[&](float& duty, float& previous, float measured, Wheel& wheel) {
            if (duty*previous<0 || (duty*measured<0 && std::fabs(measured)>c.speedTol)) {
                duty=wheel.sum=0;
                o.saturated=true;
            }
            previous=duty;
        };
        guard(o.l,lastDutyL,s.vl,l);
        guard(o.r,lastDutyR,s.vr,r);
        return o;
    }
};
} // namespace ml
