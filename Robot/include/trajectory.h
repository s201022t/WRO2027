#pragma once
#include "control.h"

namespace ml {
enum class Profile { Quintic, SCurve, Trapezoid, SmoothTurn };
struct Phase { float h, dh, ddh; };
inline Phase phase(Profile profile, float u) {
    if (u<=0) return {};
    if (u>=1) return {1,0,0};
    if (profile==Profile::Quintic) {
        float t=u*(1-u);
        return {u*u*u*(10+u*(-15+6*u)), 30*t*t, 60*t*(1-2*u)};
    }
    if (profile==Profile::SmoothTurn) {
        float t=u*(1-u);
        return {u*u*u*u*(35+u*(-84+u*(70-20*u))), 140*t*t*t, 420*t*t*(1-2*u)};
    }
    // Equal 25% acceleration and braking ramps. The trapezoid has acceleration steps.
    constexpr float peak=4.f/3.f;
    if (u>=.25f && u<=.75f) return {(u-.125f)*peak,peak,0};
    bool braking=u>.75f;
    float z=4*(braking?1-u:u);
    float h=peak*.125f*z*z, dh=peak*z, ddh=peak*4;
    if (profile==Profile::SCurve) {
        h=peak*.25f*z*z*z*(1-.5f*z);
        dh=peak*z*z*(3-2*z);
        ddh=peak*24*z*(1-z);
    }
    return {braking?1-h:h,dh,braking?-ddh:ddh};
}
struct Trajectory {
    float distance, degrees, seconds;
    Profile profile=Profile::Quintic;
    Reference sample(float elapsed) const {
        float u=elapsed/seconds;
        Phase lin=phase(profile==Profile::SmoothTurn?Profile::Quintic:profile,u);
        Phase rot=profile==Profile::SmoothTurn?phase(profile,u):lin;
        return {distance*lin.h, degrees*rot.h, distance*lin.dh/seconds, degrees*rot.dh/seconds,
                distance*lin.ddh/(seconds*seconds), degrees*rot.ddh/(seconds*seconds)};
    }
    float durationFor(float track, float speed) const {
        float length=std::fabs(distance)+halfTrack(track)*std::fabs(degrees);
        float v=1.875f, a=5.774f, j=60;
        if (profile==Profile::SmoothTurn) { v=2.188f; a=8; }
        if (profile==Profile::SCurve) { v=4.f/3; a=8; j=128; }
        if (profile==Profile::Trapezoid) { v=4.f/3; a=16.f/3; j=0; }
        return std::fmax(.2f,std::fmax(v*length/speed,
                         std::fmax(std::sqrt(a*length/maxAccel),std::cbrt(j*length/maxJerk))));
    }
};
// Integrate v(t)=v0*(1-3u²+2u³). With D=v0*T/2, the bounds below
// guarantee both |a|<=maxAccel and |jerk|<=maxJerk for the reference.
struct CrossingStop {
    float start=0, distance=0, speed=0, time=0, duration=0;
    static float limit(float d) {
        return std::fmin(std::sqrt(4*d*maxAccel/3),std::cbrt(2*d*d*maxJerk/3));
    }
    bool begin(float x, float offset, float v, float t) {
        if (!finite(x) || !positive(offset,300) || !positive(v,limit(offset)) || !finite(t)) return false;
        start=x; distance=offset; speed=v; time=t; duration=2*offset/v;
        return positive(duration,4);
    }
    Reference sample(float t) const {
        float u=(t-time)/duration;
        if (u>=1) return {start+distance,0,0,0,0,0};
        if (u<0) u=0;
        return {start+speed*duration*(u-u*u*u*(1-.5f*u)),0,
                speed*(1-u*u*(3-2*u)),0,-6*speed*u*(1-u)/duration,0};
    }
};
} // namespace ml
