#pragma once
#include "trajectory.h"
#include "line.h"

namespace ml {
enum PivotSide { L, R };
enum class Kind { Move, Straight, Follow, Junction, Servo };
enum class Result { Pending, Running, Passed, Settled, Failed, Cancelled };
struct Action {
    Kind kind;
    Trajectory path;
    float speed;
    Mark side=Mark::Cross;
    unsigned count=0;
    uint16_t channel=0, pulse=0;
    Result result=Result::Pending;
    Fault fault=Good;
    unsigned groupEnd=0;
    float partEnd=0;
};
struct Program {
    static constexpr unsigned capacity=32;
    Action ops[capacity]{};
    unsigned size=0;
    Fault fault=Good;
    bool prepared=false;
    bool reject() { fault=Invalid; return false; }
    bool append(Action a) {
        if (prepared || size==capacity || fault!=Good || !positive(a.speed,maxSpeed) ||
            std::fabs(a.path.distance)>5000 || std::fabs(a.path.degrees)>720 ||
            !finite(a.path.distance) || !finite(a.path.degrees)) return reject();
        ops[size++]=a;
        return true;
    }
    bool tank(float mm, float percent, Profile shape=Profile::Quintic) {
        if (!mm || shape==Profile::SmoothTurn) return reject();
        return append({Kind::Straight,{mm,0,0,shape},percent*12});
    }
    bool spin(float deg, float percent) {
        if (!deg) return reject();
        return append({Kind::Move,{0,deg,0},percent*12});
    }
    bool pivot(float deg, float percent, PivotSide fixed) {
        if (!deg || (fixed!=L && fixed!=R)) return reject();
        // Resolve signed distance from actual track during prepare().
        Action a{Kind::Move,{0,deg,0},percent*12};
        a.side=fixed==L?Mark::Left:Mark::Right;
        return append(a);
    }
    bool curve(float radius, float deg, float percent, bool smooth=false) {
        if (!positive(radius,5000) || !deg) return reject();
        return append({Kind::Move,{radius*std::fabs(deg)*.01745329252f,deg,0,
                       smooth?Profile::SmoothTurn:Profile::Quintic},percent*12});
    }
    bool smoothTurn(float radius, float deg, float percent) {
        return curve(radius,deg,percent,true);
    }
    bool shift(float forward, float right, float percent) {
        if (!positive(forward,5000) || !right || !finite(right)) return reject();
        float radius=(forward*forward+right*right)/(4*std::fabs(right));
        float angle=114.591559f*std::atan2(right,forward);
        return curve(radius,angle,percent) && curve(radius,-angle,percent);
    }
    bool line(float mm, float percent) {
        if (!positive(mm,5000)) return reject();
        return append({Kind::Follow,{mm,0,0},percent*12});
    }
    bool tline(unsigned count, float percent, float searchMm=1500, Mark side=Mark::Cross) {
        if (!count || count>32 || !positive(searchMm,5000)) return reject();
        return append({Kind::Junction,{searchMm,0,0},percent*12,side,count});
    }
    bool tlineL(unsigned count, float percent, float searchMm=1500) {
        return tline(count,percent,searchMm,Mark::Left);
    }
    bool tlineR(unsigned count, float percent, float searchMm=1500) {
        return tline(count,percent,searchMm,Mark::Right);
    }
    bool arm(unsigned channel, unsigned pulseUs, unsigned durationMs) {
        if (!channel || channel>4 || pulseUs<1000 || pulseUs>2000 ||
            durationMs<40 || durationMs>5000) return reject();
        return append({Kind::Servo,{0,0,durationMs*.001f},1,Mark::Clear,0,
                       uint16_t(channel),uint16_t(pulseUs)});
    }
    bool track(float mm, float deg, float seconds) {
        if (!positive(seconds,5.2f)) return reject();
        return append({Kind::Move,{mm,deg,seconds},maxSpeed});
    }
    void emergencyStop() { fault=Aborted; }
    bool prepare(const Settings& c, const LineSetup& sensors, bool servosAllowed) {
        if (prepared || !size || fault!=Good || !validSettings(c)) return reject();
        for (unsigned i=0;i<size;++i) {
            Action& a=ops[i];
            a.groupEnd=i;
            if (a.kind==Kind::Servo) {
                if (!servosAllowed) return reject();
                continue;
            }
            if (a.kind==Kind::Follow || a.kind==Kind::Junction) {
                if (!sensors.valid()) return reject();
                if (a.kind==Kind::Junction)
                    a.speed=std::fmin(a.speed,.75f*CrossingStop::limit(sensors.ahead));
            }
            if (a.kind==Kind::Move && a.side!=Mark::Cross)
                a.path.distance=halfTrack(c.track)*a.path.degrees*(a.side==Mark::Left?-1:1);
            // Equal-speed collinear segments share one profile. Interior
            // waypoints retain non-zero velocity; incompatible changes settle.
            if (a.kind==Kind::Straight) {
                a.partEnd=a.path.distance;
                while (i+1<size) {
                    Action& b=ops[i+1];
                    if (b.kind!=Kind::Straight || a.path.distance*b.path.distance<=0 ||
                        a.path.profile!=b.path.profile || a.speed!=b.speed) break;
                    a.path.distance+=b.path.distance;
                    b.partEnd=a.path.distance;
                    a.groupEnd=++i;
                }
            }
            if (a.path.seconds>0) {
                if (!validTrack(c,a.path.distance,a.path.degrees,a.path.seconds)) return reject();
            } else a.path.seconds=a.path.durationFor(c.track,a.speed);
            if (!positive(a.path.seconds,30)) return reject();
        }
        prepared=true;
        return true;
    }
};

struct Executor {
    unsigned first=0, current=0, marks=0;
    float start=0, x0=0, yaw0=0;
    bool entering=true, stopping=false;
    Control ctrl;
    LineTracker line;
    CrossingStop brake;
    Output fail(Program& p, Fault why) {
        p.fault=why;
        if (current<p.size) {
            p.ops[current].result=Result::Failed;
            p.ops[current].fault=why;
            for (unsigned i=current+1;i<p.size;++i) p.ops[i].result=Result::Cancelled;
        }
        return Output::failed(why);
    }
    Output tick(Program& p, const Settings& c, const LineSetup& sensors, State s,
                const uint16_t* raw, float now, float dt) {
        if (p.fault!=Good) return fail(p,p.fault);
        if (!p.prepared || !finite(now) || !positive(dt,.003f) ||
            !finite(s.x) || !finite(s.yaw) || !finite(s.rate) || !finite(s.vl) || !finite(s.vr))
            return fail(p,Invalid);
        if (first>=p.size) { Output done; done.done=true; return done; }
        Action& a=p.ops[first];
        if (entering) {
            current=first;
            a.result=Result::Running;
            start=now; x0=s.x; yaw0=s.yaw;
            ctrl=Control{};
            line=LineTracker{};
            marks=0; stopping=false; entering=false;
        }
        s.x-=x0; s.yaw-=yaw0;
        float t=now-start;
        if (t<0 || t>a.path.seconds+(a.kind==Kind::Junction?6.f:2.f)) return fail(p,Timeout);
        Output out;
        if (a.kind==Kind::Servo) {
            if (t<a.path.seconds) {
                out.servoChannel=a.channel; out.pulseUs=a.pulse;
                return out;
            }
            if (t>a.path.seconds+.010f) return fail(p,Timeout);
            out.done=true;
        } else {
            Reference ref=a.path.sample(t);
            bool atEnd=t>=a.path.seconds;
            while (current<a.groupEnd && std::fabs(ref.x)>=std::fabs(p.ops[current].partEnd)) {
                p.ops[current].result=Result::Passed;
                p.ops[++current].result=Result::Running;
            }
            if (a.kind==Kind::Follow || a.kind==Kind::Junction) {
                if (!atEnd && !stopping) {
                    Fault err=line.update(sensors,s,raw,dt,ref.v);
                    if (err!=Good) return fail(p,err);
                    if (a.kind==Kind::Junction && line.event!=Mark::Clear &&
                        (line.event==Mark::Cross || line.event==a.side) && ++marks>=a.count) {
                        // Compensate for the debounce distance before planning.
                        float remaining=sensors.ahead-(s.x-line.entered);
                        if (!brake.begin(s.x,remaining,ref.v,t)) return fail(p,UnsafeStop);
                        stopping=true;
                    }
                }
                if (stopping) {
                    ref=brake.sample(t);
                    atEnd=t>=brake.time+brake.duration;
                } else if (a.kind==Kind::Junction && (atEnd || s.x>=a.path.distance)) {
                    return fail(p,CrossingMissing);
                }
                ref.yaw=line.heading;
                ref.rate=atEnd || stopping?0:line.rate;
            }
            out=ctrl.track(c,s,ref,atEnd,dt,a.speed);
            if (out.fault!=Good) return fail(p,out.fault);
        }
        if (out.done) {
            p.ops[current].result=Result::Settled;
            first=current=a.groupEnd+1;
            entering=true;
            out.done=first>=p.size;
        }
        return out;
    }
};
} // namespace ml
