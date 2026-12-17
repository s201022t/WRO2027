#pragma once
#include "control.h"

namespace ml {
enum class LineMode { MiddlePD, Centroid, HistoryPCA };
enum class Mark { Clear, Left, Right, Cross, White };
struct LineSetup {
    uint16_t white[4]{}, black[4]{};
    float y[4]{};  // physical mm, positive right
    float ahead=0, kp=0, kd=0;
    LineMode mode=LineMode::Centroid;
    bool valid() const {
        for (int i=0;i<4;++i) {
            if (black[i]>4095 || black[i]<white[i]+100 || !finite(y[i]) ||
                std::fabs(y[i])>200 || (i && y[i]<=y[i-1])) return false;
        }
        return y[1]<0 && y[2]>0 && positive(ahead,300) && positive(kp,100) && kd>=0 && kd<=10;
    }
};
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
    bool ready=false, hadError=false, trackStarted=false;
    float clear=0, dwell=0, entered=0, lastCross=-1000, gap=0, gapStart=0;
    float prev=0, derivative=0, heading=0, rate=0;
    Fault update(const LineSetup& c, State s, const uint16_t* raw, float dt, float speed) {
        if (!c.valid() || !raw || !positive(dt,.003f) ||
            !finite(s.x) || !finite(s.yaw) || !finite(speed)) return LineError;
        float b[4], sum=0, weighted=0;
        for (int i=0;i<4;++i) {
            if (raw[i]==0 || raw[i]>=4095) return LineError;
            float v=(int(raw[i])-int(c.white[i]))/float(c.black[i]-c.white[i]);
            b[i]=v<0?0:v>1?1:v;
            sum+=b[i]; weighted+=b[i]*c.y[i];
        }
        bool left=b[0]>.65f, right=b[3]>.65f, middle=b[1]>.50f || b[2]>.50f;
        mark=sum<.28f?Mark::White : left&&right?Mark::Cross :
             left&&middle?Mark::Left : right&&middle?Mark::Right : Mark::Clear;
        if (!trackStarted) { heading=s.yaw; trackStarted=true; }
        if (c.mode==LineMode::HistoryPCA) history.advance(s);
        event=Mark::Clear;
        rate=0;
        if (mark==Mark::Clear) {
            gap=dwell=0; pending=Mark::Clear;
            clear+=dt;
            if (clear>=.020f && s.x-lastCross>=12) ready=true;
            float error=c.mode==LineMode::MiddlePD ?
                (b[2]-b[1])*.5f*(c.y[2]-c.y[1]) : weighted/sum;
            if (c.mode==LineMode::HistoryPCA) {
                history.hit(s,c.ahead,error);
                float preview=clip(.03f*speed,25);
                error+=preview*clip(history.relativeAngle+.5f*preview*history.curvature,.6f);
            }
            derivative=hadError ? derivative+(dt/(.012f+dt))*((error-prev)/dt-derivative) : 0;
            hadError=true; prev=error;
            rate=clip((c.kp*error+c.kd*derivative)/(1+std::fabs(speed)/600),180);
            // Keep accumulated demand close to measured heading through saturation.
            heading=s.yaw+clip(heading+dt*rate-s.yaw,10);
        } else {
            clear=0;
            hadError=false;
            if (!gap) gapStart=s.x;
            gap+=dt;
            if (mark==Mark::White) {
                dwell=0; pending=Mark::Clear;
                if (gap>.045f || std::fabs(s.x-gapStart)>20) return LineLost;
            } else {
                if (gap>1 || std::fabs(s.x-gapStart)>80) return LineError;
                if (pending==Mark::Clear) { entered=s.x; pending=mark; }
                if (pending!=mark) pending=Mark::Cross;
                dwell+=dt;
                if (ready && dwell>=.006f && s.x-entered>=1) {
                    ready=false; lastCross=s.x; event=pending;
                }
            }
        }
        return Good;
    }
};
} // namespace ml
