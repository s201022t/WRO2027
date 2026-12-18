#pragma once
#include "control.h"

namespace ml {
enum class LineMode { MiddlePD, Centroid, HistoryPCA };
// Cross means a transverse black band. T vs four-way needs downstream evidence.
enum class Mark : uint8_t { Clear, Left, Right, Cross, White, Unknown };
enum class LineState : uint8_t { Follow, Candidate, Confirmed, Crossing, Reacquire, Lost, Fault };
struct LineSetup {
    uint16_t white[4]{}, black[4]{};
    float y[4]{-37.5f,-12.5f,12.5f,37.5f}; // proposed geometry in mm, positive right
    float ahead=70, kp=0, kd=0;
    LineMode mode=LineMode::MiddlePD;
    float confirmMm=2.5f, rearmMm=12, detectDelay=0, stopOffset=0;
    float stopDistance(float speed) const { return ahead+stopOffset-speed*detectDelay; }
    bool valid() const {
        for (int i=0;i<4;++i) {
            if (black[i]>4095 || white[i]>4095 ||
                std::fabs(float(black[i])-white[i])<100 || !finite(y[i]) ||
                std::fabs(y[i])>200 || (i && y[i]<=y[i-1])) return false;
        }
        return y[1]<0 && y[2]>0 && positive(ahead,300) && positive(kp,100) && kd>=0 && kd<=10 &&
               positive(confirmMm,20) && rearmMm>=confirmMm && rearmMm<=100 &&
               detectDelay>=0 && detectDelay<=.05f && positive(stopDistance(0),300) &&
               (mode==LineMode::MiddlePD || mode==LineMode::Centroid || mode==LineMode::HistoryPCA);
    }
};

// Capture only over a known uniform surface while stopped. A stationary
// startup sample cannot establish either reference or its polarity.
struct LineWindow {
    static constexpr unsigned samples=64;
    unsigned n=0;
    float mean[4]{}, m2[4]{};
    bool add(const uint16_t* raw) {
        if (!raw || n>=samples) return false;
        for (int i=0;i<4;++i) if (raw[i]>4095) return false;
        ++n;
        for (int i=0;i<4;++i) {
            float delta=raw[i]-mean[i];
            mean[i]+=delta/n;
            m2[i]+=delta*(raw[i]-mean[i]);
        }
        return true;
    }
    float sigma(unsigned i) const { return n>1 && i<4 ? std::sqrt(m2[i]/(n-1)) : NAN; }
};
inline bool calibrateLine(LineSetup& out, const LineWindow& white, const LineWindow& black) {
    if (white.n!=LineWindow::samples || black.n!=LineWindow::samples) return false;
    LineSetup candidate=out;
    for (int i=0;i<4;++i) {
        float contrast=std::fabs(black.mean[i]-white.mean[i]);
        // Provisional acceptance limits, check again on the competition mat.
        if (!(contrast>=100 && contrast>=8*white.sigma(i) && contrast>=8*black.sigma(i)))
            return false;
        candidate.white[i]=uint16_t(std::lround(white.mean[i]));
        candidate.black[i]=uint16_t(std::lround(black.mean[i]));
    }
    // Publish all four channels together. Geometry and gains are independent.
    out=candidate;
    return true;
}

// Reconstruct sensor hits in the plane from odometry and gyro yaw. Principal
// axes only have a direction up to sign, so orient the axis along the robot.
struct LineHistory {
    static constexpr int capacity=16;
    float px[capacity]{}, py[capacity]{}, x=0, y=0, lastX=0, lastHit=0;
    float relativeAngle=0, curvature=0, previousHeading=0;
    int n=0;
    void advance(State s) {
        float a=s.yaw*.01745329252f;
        x+=(s.x-lastX)*std::cos(a);
        y+=(s.x-lastX)*std::sin(a);
        lastX=s.x;
    }
    void hit(State s, float ahead, float offset) {
        if (n && s.x-lastHit<2) return;
        float a=s.yaw*.01745329252f;
        float dx=std::cos(a), dy=std::sin(a);
        px[n%capacity]=x+ahead*dx-offset*dy;
        py[n%capacity]=y+ahead*dy+offset*dx;
        ++n;
        int size=n<capacity?n:capacity;
        if (size>=5) {
            float xx=0, yy=0, xy=0, mx=0, my=0;
            for (int i=0;i<size;++i) { mx+=px[i]; my+=py[i]; }
            mx/=size; my/=size;
            for (int i=0;i<size;++i) {
                float hx=px[i]-mx, hy=py[i]-my;
                xx+=hx*hx; yy+=hy*hy; xy+=hx*hy;
            }
            if ((xx-yy)*(xx-yy)+4*xy*xy>.25f*(xx+yy)*(xx+yy)) {
                float angle=.5f*std::atan2(2*xy,xx-yy);
                relativeAngle=std::remainder(angle-a,3.14159265f);
                if (n>5) curvature=.8f*curvature+.2f*
                    std::remainder(angle-previousHeading,3.14159265f)/(s.x-lastHit);
                previousHeading=angle;
            }
        }
        lastHit=s.x;
    }
};
struct LineTracker {
    LineHistory history;
    Mark mark=Mark::Clear, event=Mark::Clear, pending=Mark::Clear;
    LineState state=LineState::Reacquire;
    bool ready=false, hadError=false, trackStarted=false, confident=false;
    bool dark[4]{};
    float normalized[4]{}, railTime[4]{};
    unsigned clearSamples=0, samples=0;
    float clearStart=0, dwell=0, entered=0, lastCross=-1000, gap=0, gapStart=0;
    float prev=0, derivative=0, heading=0, rate=0;
    Fault fail(Fault why) {
        state=why==LineLost?LineState::Lost:LineState::Fault;
        return why;
    }
    Fault update(const LineSetup& c, State s, const uint16_t* raw, float dt, float speed) {
        event=Mark::Clear;
        rate=0;
        confident=false;
        if (!c.valid() || !raw || !positive(dt,.003f) ||
            !finite(s.x) || !finite(s.yaw) || !finite(speed) || speed<0) return fail(LineError);
        if (!trackStarted) { heading=s.yaw; trackStarted=true; }
        if (c.mode==LineMode::HistoryPCA) history.advance(s);
        float sum=0, weighted=0;
        bool badSample=false;
        for (int i=0;i<4;++i) {
            if (raw[i]>4095) return fail(LineError);
            // A calibrated endpoint can legitimately saturate. An unexpected
            // rail invalidates the sample and a persistent rail inhibits drive.
            bool unexpected=(raw[i]==0 || raw[i]==4095) &&
                            raw[i]!=c.white[i] && raw[i]!=c.black[i];
            railTime[i]=unexpected?railTime[i]+dt:0;
            if (railTime[i]>=.020f) return fail(LineError);
            badSample|=unexpected;
            float v=(int(raw[i])-int(c.white[i]))/float(c.black[i]-c.white[i]);
            normalized[i]=v<0?0:v>1?1:v;
            if (c.mode!=LineMode::MiddlePD) {
                sum+=normalized[i];
                weighted+=normalized[i]*c.y[i];
            }
        }
        if (!badSample)
            for (int i=0;i<4;++i) dark[i]=normalized[i]>(dark[i]?.50f:.65f);
        bool left=dark[0], right=dark[3], both=dark[1] && dark[2];
        float middle=normalized[1]+normalized[2];
        if (badSample) mark=Mark::Unknown;
        else if (middle<.28f) mark=Mark::White; // outer hits alone cannot confirm a crossing
        else if (left && right) mark=both?Mark::Cross:Mark::Unknown;
        else if (left || right) mark=middle>=.8f?(left?Mark::Left:Mark::Right):Mark::Unknown;
        else mark=both?Mark::Unknown:Mark::Clear;
        if (mark==Mark::Clear) {
            gap=dwell=0; samples=0; pending=Mark::Clear;
            if (!clearSamples++) clearStart=s.x;
            if (clearSamples>=4 && s.x-clearStart>=4 && s.x-lastCross>=c.rearmMm) ready=true;
            state=ready?LineState::Follow:LineState::Reacquire;
            confident=true;
            float error=c.mode==LineMode::MiddlePD ?
                (normalized[2]-normalized[1])*.5f*(c.y[2]-c.y[1]) : weighted/sum;
            if (c.mode==LineMode::HistoryPCA) {
                history.hit(s,c.ahead,error);
                float preview=clip(.03f*speed,25);
                error+=preview*clip(history.relativeAngle+.5f*preview*history.curvature,.6f);
            }
            derivative=hadError ? derivative+(dt/(.012f+dt))*((error-prev)/dt-derivative) : 0;
            hadError=true; prev=error;
            // Ramp PD back in after a mark. Do not differentiate across the gap.
            rate=std::fmin(1.f,clearSamples*.125f)*clip((c.kp*error+c.kd*derivative)/(1+speed/600),180);
            // Keep accumulated demand close to measured heading through saturation.
            heading=s.yaw+clip(heading+dt*rate-s.yaw,10);
        } else {
            clearSamples=0;
            hadError=false;
            if (!gap) { gapStart=s.x; heading=s.yaw; }
            gap+=dt;
            if (gap>1 || std::fabs(s.x-gapStart)>80) return fail(LineError);
            if (mark==Mark::White || mark==Mark::Unknown || !ready) {
                samples=0; dwell=0; pending=Mark::Clear;
                state=ready?LineState::Reacquire:LineState::Crossing;
            }
            if (mark==Mark::White) {
                ready=false;
                if (gap>.045f || std::fabs(s.x-gapStart)>20) return fail(LineLost);
            } else if (mark!=Mark::Unknown && ready) {
                // Each candidate needs its own simultaneous, sustained evidence.
                // Left -> Right without a stable both-outer hit is never Cross.
                if (pending!=mark) { entered=s.x; pending=mark; samples=0; dwell=0; }
                state=LineState::Candidate;
                ++samples;
                dwell+=dt;
                if (dwell>.25f) return fail(LineError);
                if (samples>=3 && s.x-entered>=c.confirmMm) {
                    ready=false; lastCross=s.x; event=pending;
                    state=LineState::Confirmed;
                }
            }
        }
        return Good;
    }
};
} // namespace ml
