#pragma once
#include "control.h"

namespace ml {
inline int32_t countDelta(uint32_t now, uint32_t start) {
    uint32_t d=now-start;
    return d<=0x7fffffffU ? int32_t(d) : -1-int32_t(~d);
}
enum class Estimate { Window, PLL, AlphaBeta, Kalman, Edge, Substep, Adaptive };
struct Window {
    static constexpr unsigned capacity=25;
    float t[capacity]{};
    int32_t n[capacity]{};
    unsigned count=0;
    float read(float now, int32_t ticks, float scale, bool adaptive) {
        unsigned i=count%capacity;
        t[i]=now; n[i]=ticks;
        if (++count<2) return 0;
        unsigned span=adaptive?4:8;
        // Increase the observation interval when a short window would be
        // dominated by a single pulse. Only three candidates, no linear scan.
        for (;;) {
            unsigned first=count<=span?0:(i+capacity-span)%capacity;
            int32_t d=countDelta(uint32_t(ticks),uint32_t(n[first]));
            if (!adaptive || count<=span || span==24 || d>=4 || d<=-4)
                return now>t[first]?d*scale/(now-t[first]):NAN;
            span=span==4?8:24;
        }
    }
};
// Independent speed estimators. The PIO age path is optional. It needs an
// actual transition timestamp, not a time reconstructed from a 1 kHz log.
struct Speed {
    Window window;
    bool init=false, haveEdge=false, validEdge=false;
    int32_t oldCount=0;
    float pos=0, velocity=0, lastEdge=0, edgeDt=0;
    float p00=1,p01=0,p11=10000; // Kalman covariance in mm and s
    float read(Estimate kind, float t, float dt, int32_t count, float scale, float age=-1) {
        float x=count*scale;
        if (!positive(dt,.003f) || !finite(t) || !finite(x) || scale==0) return NAN;
        float smooth=window.read(t,count,scale,kind==Estimate::Adaptive);
        if (!init) { init=true; pos=x; oldCount=count; return 0; }
        if (kind==Estimate::Window || kind==Estimate::Adaptive) return smooth;
        if (kind==Estimate::Edge || kind==Estimate::Substep) {
            int32_t n=countDelta(uint32_t(count),uint32_t(oldCount));
            oldCount=count;
            if (!(age>=0 && age<=t)) {
                if (n) haveEdge=validEdge=false;
                return smooth;
            }
            if (n) {
                float stamp=t-age;
                edgeDt=stamp-lastEdge;
                bool sameSign=velocity*(n*scale)>=0;
                validEdge=haveEdge && edgeDt>1e-6f && sameSign;
                velocity=validEdge ? n*scale/edgeDt : 0;
                lastEdge=stamp; haveEdge=true;
                if (kind==Estimate::Substep && validEdge) {
                    // Latest transition displacement observed between two
                    // timestamped samples, extrapolated by at most one step.
                    pos=x+clip(velocity*age,std::fabs(scale));
                }
            }
            if (!validEdge) return smooth;
            if (age>std::fmin(.08f,2*edgeDt)) { haveEdge=validEdge=false; return 0; }
            if (kind==Estimate::Edge) return velocity;
            float estimate=x+clip(velocity*age,std::fabs(scale));
            if (!n) {
                float substep=(estimate-pos)/dt;
                pos=estimate;
                return substep;
            }
            return velocity;
        }
        pos+=velocity*dt;
        float residual=x-pos;
        if (kind==Estimate::PLL) {
            constexpr float omega=150;
            float phaseErr=scale*std::round(residual/scale);
            velocity+=dt*omega*omega*phaseErr;
            pos+=dt*2*omega*phaseErr;
            if (std::fabs(velocity)<.5f*dt*omega*omega*std::fabs(scale)) velocity=0;
        } else if (kind==Estimate::AlphaBeta) {
            float alpha=1-std::exp(-340*dt);
            pos+=alpha*residual;
            velocity+=.5f*alpha*alpha*residual/dt;
        } else {
            // Constant velocity process with white acceleration noise.
            constexpr float q=2500.f*2500;
            float f=.5f*dt*dt;
            float a=p00+2*dt*p01+dt*dt*p11+q*f*f;
            float b=p01+dt*p11+q*f*dt;
            float c=p11+q*dt*dt;
            float innovation=a+scale*scale/12.f;
            float kx=a/innovation, kv=b/innovation;
            pos+=kx*residual;
            velocity+=kv*residual;
            p00=a*(1-kx); p01=b*(1-kx); p11=c-kv*b;
        }
        return velocity;
    }
};

struct Timing {
    uint32_t total=0, samples=0, worst=0, jitter=0;
    uint32_t bins[1002]{}; // Last bin means > 1000 us.
    void add(uint32_t us, uint32_t period) {
        ++samples; total+=us;
        ++bins[us<=1000?us:1001];
        if (us>worst) worst=us;
        uint32_t error=period>1000?period-1000:1000-period;
        if (error>jitter) jitter=error;
    }
    float mean() const { return samples ? float(total)/samples : 0; }
    uint32_t permille(uint32_t q) const {
        uint32_t rank=(uint64_t(samples)*q+999)/1000, seen=0;
        for (uint32_t i=0;i<1002;++i) if ((seen+=bins[i])>=rank) return i;
        return worst;
    }
    uint32_t percentile(uint32_t pct) const { return permille(pct*10); }
};
} // namespace ml
