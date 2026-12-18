#pragma once
#include "trajectory.h"

namespace ml {
// Nonzero entry/exit speed with zero acceleration and zero turn rate at
// both ends. All trigonometry and bound checks run before driving.
struct Blend {
    float entry=0, exit=0, skew=0;

    // For a degree-5 Bernstein wheel velocity polynomial, the control points
    // bound its values on [0,1]. Subdivide to tighten those bounds. First and
    // second differences bound acceleration and jerk on every subinterval.
    struct Bounds {
        float v=0,a=0,j=0;
        void include(const float* p, float seconds, unsigned depth) {
            if (depth) {
                float row[6],left[6],right[6];
                for (unsigned i=0;i<6;++i) row[i]=p[i];
                for (unsigned i=0;i<6;++i) {
                    left[i]=row[0];
                    right[5-i]=row[5-i];
                    for (unsigned k=0;k<5-i;++k) row[k]=.5f*(row[k]+row[k+1]);
                }
                include(left,.5f*seconds,depth-1);
                include(right,.5f*seconds,depth-1);
                return;
            }
            for (int i=0;i<6;++i) {
                v=std::fmax(v,std::fabs(p[i]));
                if (i<5) a=std::fmax(a,5*std::fabs(p[i+1]-p[i])/seconds);
                if (i<4) j=std::fmax(j,20*std::fabs(p[i+2]-2*p[i+1]+p[i])/(seconds*seconds));
            }
        }
    };

    // Preserve the chord of a constant-radius arc despite the eased curvature.
    // In coordinates aligned with the chord, cos(yaw) is even about u=1/2
    // and sin(yaw) is odd. Solve the two displacement constraints separately
    // by integrating the symmetric and antisymmetric velocity basis functions.
    // The symmetric part corrects path length, the odd part cancels lateral
    // error when the entry and exit velocities differ.
    static void chord(float degrees, float& even, float& odd) {
        even=2;
        odd=-.4f; // for a straight use the minimum-degree interpolation
        if (!degrees) return;
        float a=0,b=0,c=0,d=0;
        constexpr int n=32; // Simpson quadrature over the first half
        for (int i=0;i<=n;++i) {
            float u=float(i)/(2*n), z=1-u;
            float theta=degrees*.01745329252f*(phase(Profile::Quintic,u).h-.5f);
            float weight=(i==0 || i==n)?1.f:(i&1)?4.f:2.f;
            float co=weight*std::cos(theta), si=weight*std::sin(theta);
            float start=z*z*z*z*(1+4*u), end=u*u*u*u*(1+4*z);
            float center=10*u*u*z*z;
            a+=co*(start+end); b+=co*center;
            c+=si*(start-end); d+=si*center*(1-2*u);
        }
        even=a/b;
        odd=c/d;
    }

    // Returns a time stretch factor, shared by the entire connected group.
    // Reject curvature that would require reversing the inner wheel in a pass.
    float prepare(Trajectory& path, float track, float speed) {
        float even,odd;
        chord(std::fabs(path.degrees),even,odd);
        float sum=entry+exit, diff=entry-exit;
        float head=3*path.distance/path.seconds-.5f*even*sum;
        float tail=.5f*odd*diff;
        float turn=3*halfTrack(track)*std::fabs(path.degrees)/path.seconds;
        if (!(head-std::fabs(tail)>=turn)) return NAN;
        Bounds limits;
        float outside[]={entry,entry,head-tail+turn,head+tail+turn,exit,exit};
        float inside[]={entry,entry,head-tail-turn,head+tail-turn,exit,exit};
        limits.include(outside,path.seconds,3);
        limits.include(inside,path.seconds,3);
        path.distance+=path.seconds*(2-even)*sum/6;
        skew=-(odd+.4f)*diff/.6f;
        float factor=std::fmax(limits.v/speed,std::sqrt(limits.a/maxAccel));
        factor=std::fmax(factor,std::cbrt(limits.j/maxJerk));
        return std::fmax(factor,1.875f*std::fabs(path.degrees)/(maxRate*path.seconds));
    }
    void stretch(Trajectory& path, float factor) {
        path.seconds*=factor;
        entry/=factor;
        exit/=factor;
        skew/=factor;
    }
    Reference sample(const Trajectory& path, float t) const {
        const float T=path.seconds;
        if (t<=0) return {0,0,entry,0,0,0};
        if (t>=T) return {path.distance,path.degrees,exit,0,0,0};
        float u=t/T, z=u*(1-u), dz=1-2*u;
        Phase h=phase(Profile::Quintic,u);
        float m=path.distance/T-.5f*(entry+exit);
        float dv=exit-entry;
        // Integrals of a cubic speed ramp and its zero-net-displacement skew.
        float x=m*h.h+entry*u+dv*u*u*u*(1-.5f*u)+skew*z*z*z;
        float v=m*h.dh+entry+dv*u*u*(3-2*u)+3*skew*z*z*dz;
        float a=m*h.ddh+6*z*(dv+skew*(dz*dz-z));
        return {x*T,path.degrees*h.h,v,path.degrees*h.dh/T,a/T,path.degrees*h.ddh/(T*T)};
    }
};
} // namespace ml
