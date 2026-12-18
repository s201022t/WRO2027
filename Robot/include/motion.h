#pragma once
#include "trajectory.h"
#include "blend.h"
#include "line.h"

namespace ml {
enum PivotSide { L, R };
enum class Kind { Move, Straight, Follow, Junction, Servo };
enum class MotionType : uint8_t { Track, Straight, Follow, Junction, Servo, Spin, Pivot, Curve, SmoothTurn, Shift };
enum class End : uint8_t { Auto, Precision, Quick, Pass, Hold };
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
    End end=End::Auto;
    MotionType type=MotionType::Track;
    HoldPolicy hold{};
    Blend blend{};
    bool connected() const { return blend.entry>0 || blend.exit>0; }
    bool lineAction() const { return kind==Kind::Follow || kind==Kind::Junction; }
    bool joinable() const {
        return kind==Kind::Straight || lineAction() || type==MotionType::Curve ||
               type==MotionType::SmoothTurn || type==MotionType::Shift;
    }
    float boundarySpeed(float track, bool otherEndStops) const {
        // Keep enough travel on the inner wheel for the curvature ramps.
        float inner=path.distance-halfTrack(track)*std::fabs(path.degrees);
        float limit=(path.degrees?.55f:.90f)*inner/path.seconds;
        if (path.degrees && otherEndStops) {
            // The asymmetric chord correction adds jerk at the stopped end.
            // Reduce the join speed if there is little jerk reserve so that
            // stretching both arcs does not cost more than the avoided stop.
            float outer=path.distance+halfTrack(track)*std::fabs(path.degrees);
            float reserve=maxJerk*path.seconds*path.seconds/20-3*outer/path.seconds;
            limit=std::fmin(limit,std::fmax(.18f*inner/path.seconds,reserve/3));
        }
        return std::fmin(speed,limit);
    }
};
struct Program {
    static constexpr unsigned capacity=32;
    Action ops[capacity]{};
    unsigned size=0;
    Fault fault=Good;
    bool prepared=false;
    BrakeModel brakeModel{};
    bool reject() { fault=Invalid; return false; }
    bool append(Action a) {
        if (prepared || size==capacity || fault!=Good || !positive(a.speed,maxSpeed) ||
            std::fabs(a.path.distance)>5000 || std::fabs(a.path.degrees)>720 ||
            !finite(a.path.distance) || !finite(a.path.degrees)) return reject();
        if (a.kind!=Kind::Move) a.type=MotionType(a.kind);
        ops[size++]=a;
        return true;
    }
    // Apply to the immediately preceding operation. An explicit pass must
    // have a compatible successor, otherwise preparation fails before start.
    bool endWith(End policy) {
        if (prepared || !size || fault!=Good || ops[size-1].kind==Kind::Servo ||
            ops[size-1].end!=End::Auto) return reject();
        ops[size-1].end=policy;
        return true;
    }
    bool pass() { return endWith(End::Pass); }
    bool stop() { return endWith(End::Precision); }
    bool quick() { return endWith(End::Quick); }
    bool hold(HoldPolicy policy) {
        if (!policy.valid() || !endWith(End::Hold)) return reject();
        ops[size-1].hold=policy;
        return true;
    }
    bool tank(float mm, float percent, Profile shape=Profile::Quintic) {
        if (!mm || shape==Profile::SmoothTurn) return reject();
        return append({Kind::Straight,{mm,0,0,shape},percent*12});
    }
    bool spin(float deg, float percent) {
        if (!deg) return reject();
        Action a{Kind::Move,{0,deg,0},percent*12};
        a.type=MotionType::Spin;
        return append(a);
    }
    bool pivot(float deg, float percent, PivotSide fixed) {
        if (!deg || (fixed!=L && fixed!=R)) return reject();
        // Resolve signed distance from actual track during prepare().
        Action a{Kind::Move,{0,deg,0},percent*12};
        a.type=MotionType::Pivot;
        a.side=fixed==L?Mark::Left:Mark::Right;
        return append(a);
    }
    bool curve(float radius, float deg, float percent, bool smooth=false) {
        if (!positive(radius,5000) || !deg) return reject();
        Action a{Kind::Move,{radius*std::fabs(deg)*.01745329252f,deg,0,
                 smooth?Profile::SmoothTurn:Profile::Quintic},percent*12};
        a.type=smooth?MotionType::SmoothTurn:MotionType::Curve;
        return append(a);
    }
    bool smoothTurn(float radius, float deg, float percent) {
        return curve(radius,deg,percent,true);
    }
    bool shift(float forward, float right, float percent) {
        if (!positive(forward,5000) || !right || !finite(right)) return reject();
        float radius=(forward*forward+right*right)/(4*std::fabs(right));
        float angle=114.591559f*std::atan2(right,forward);
        if (!curve(radius,angle,percent) || !curve(radius,-angle,percent)) return false;
        ops[size-2].type=ops[size-1].type=MotionType::Shift;
        ops[size-2].end=End::Pass;
        return true;
    }
    bool line(float mm, float percent) {
        if (!positive(mm,5000)) return reject();
        return append({Kind::Follow,{mm,0,0},percent*12});
    }
    bool tline(unsigned count, float percent, float searchMm=1500, Mark side=Mark::Cross) {
        if (!count || count>32 || !positive(searchMm,5000) ||
            (side!=Mark::Left && side!=Mark::Right && side!=Mark::Cross)) return reject();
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
    bool connect(unsigned first, unsigned last, float track) {
        float entry=0;
        // Forward reachability, then backward reachability from the final stop.
        for (unsigned i=first;i<=last;++i) {
            Action& a=ops[i];
            if (!a.joinable() || a.path.distance<=0 || std::fabs(a.path.degrees)>180 ||
                (a.kind==Kind::Junction && i!=last) ||
                (a.kind==Kind::Follow && i!=last && !ops[i+1].lineAction())) return reject();
            a.groupEnd=last;
            a.blend.entry=entry;
            if (i==last) break;
            float reachable=std::sqrt(entry*entry+2*maxAccel*a.path.distance);
            entry=std::fmin(reachable,std::fmin(a.boundarySpeed(track,i==first),
                                                ops[i+1].boundarySpeed(track,i+1==last)));
            if (!positive(entry,maxSpeed)) return reject();
        }
        for (unsigned i=last;i>first;--i) {
            Action& a=ops[i];
            float reachable=std::sqrt(a.blend.exit*a.blend.exit+2*maxAccel*a.path.distance);
            ops[i-1].blend.exit=a.blend.entry=std::fmin(a.blend.entry,reachable);
        }
        float stretch=0;
        for (unsigned i=first;i<=last;++i) {
            Action& a=ops[i];
            float k=a.blend.prepare(a.path,track,a.speed);
            if (!finite(k)) return reject();
            stretch=std::fmax(stretch,std::fmax(k,.2f/a.path.seconds));
        }
        for (unsigned i=first;i<=last;++i) {
            Action& a=ops[i];
            a.blend.stretch(a.path,stretch);
            if (!positive(a.path.seconds,30)) return reject();
        }
        return true;
    }
    bool prepare(const Settings& c, const LineSetup& sensors, bool servosAllowed) {
        if (prepared || !size || fault!=Good || !validSettings(c) || !brakeModel.valid()) return reject();
        for (unsigned i=0;i<size;++i) {
            Action& a=ops[i];
            a.groupEnd=i;
            if (a.kind==Kind::Servo) {
                if (!servosAllowed) return reject();
                continue;
            }
            if (a.end==End::Hold && !a.hold.valid()) return reject();
            if (a.lineAction()) {
                if (!sensors.valid()) return reject();
                if (a.kind==Kind::Junction) {
                    float budget=sensors.stopDistance(a.speed)-sensors.confirmMm-3;
                    if (budget<=0) return reject();
                    a.speed=std::fmin(a.speed,.75f*std::fmin(CrossingStop::limit(budget),
                                                           brakeModel.speedAt(budget)));
                }
            }
            if (a.kind==Kind::Move && a.side!=Mark::Cross)
                a.path.distance=halfTrack(c.track)*a.path.degrees*(a.side==Mark::Left?-1:1);
            // Equal-speed collinear segments share one profile. Interior
            // waypoints retain non-zero velocity; incompatible changes settle.
            if (a.kind==Kind::Straight && a.end==End::Auto && (!i || ops[i-1].end!=End::Pass)) {
                a.partEnd=a.path.distance;
                while (i+1<size) {
                    Action& b=ops[i+1];
                    if (b.kind!=Kind::Straight || a.path.distance*b.path.distance<=0 ||
                        b.end!=End::Auto || a.path.profile!=b.path.profile || a.speed!=b.speed) break;
                    a.path.distance+=b.path.distance;
                    b.partEnd=a.path.distance;
                    a.groupEnd=++i;
                }
            }
            if (a.path.seconds>0) {
                if (!validTrack(c,a.path.distance,a.path.degrees,a.path.seconds)) return reject();
            } else {
                float rateScale=a.path.profile==Profile::SmoothTurn?2.188f:1.875f;
                a.path.seconds=std::fmax(a.path.durationFor(c.track,a.speed),
                                         rateScale*std::fabs(a.path.degrees)/maxRate);
            }
            if (!positive(a.path.seconds,30)) return reject();
        }
        for (unsigned i=0;i<size;++i) {
            if (ops[i].end!=End::Pass) continue;
            unsigned first=i;
            while (i<size && ops[i].end==End::Pass) ++i;
            if (i==size || !connect(first,i,c.track)) return reject();
        }
        prepared=true;
        return true;
    }
};

struct Executor {
    unsigned first=0, current=0, marks=0;
    float start=0, x0=0, yaw0=0, plannedX=0, plannedYaw=0;
    bool entering=true, stopping=false, holding=false;
    Control ctrl;
    LineTracker line;
    CrossingStop brake;
    WheelHold hold;
    Output fail(Program& p, Fault why) {
        p.fault=why;
        if (current<p.size) {
            p.ops[current].result=Result::Failed;
            p.ops[current].fault=why;
            for (unsigned i=current+1;i<p.size;++i) p.ops[i].result=Result::Cancelled;
        }
        Output o=Output::failed(why);
        if (current<p.size) {
            o.segment=uint8_t(current+1);
            o.motion=uint8_t(p.ops[current].type);
        }
        return o;
    }
    Output tick(Program& p, const Settings& c, const LineSetup& sensors, State s,
                const uint16_t* raw, float now, float dt) {
        if (p.fault!=Good) return fail(p,p.fault);
        if (!p.prepared || !finite(now) || !positive(dt,.003f) ||
            !finite(s.x) || !finite(s.yaw) || !finite(s.rate) || !finite(s.vl) || !finite(s.vr))
            return fail(p,Invalid);
        if (first>=p.size) { Output done; done.done=true; return done; }
        if (entering) {
            current=first;
            p.ops[first].result=Result::Running;
            start=now; x0=s.x; yaw0=s.yaw;
            plannedX=plannedYaw=0;
            ctrl=Control{};
            line=LineTracker{};
            marks=0; stopping=holding=entering=false;
        }
        line.event=Mark::Clear; // one control sample, including the start of braking
        s.x-=x0; s.yaw-=yaw0;
        float t=now-start;
        bool passed=false;
        if (p.ops[current].blend.exit>0 && t>=p.ops[current].path.seconds) {
            // Carry the *planned* pose and control state across a boundary.
            // Rebasing on odometry would make tracking errors disappear.
            Action& prior=p.ops[current];
            prior.result=Result::Passed;
            start+=prior.path.seconds;
            plannedX+=prior.path.distance;
            plannedYaw+=prior.path.degrees;
            t=now-start;
            p.ops[++current].result=Result::Running;
            passed=true;
        }
        Action& a=p.ops[p.ops[first].connected()?current:first];
        if (t<-.00001f || t>a.path.seconds+(a.kind==Kind::Junction?6.f:2.f)+a.hold.seconds)
            return fail(p,Timeout);
        Output out;
        if (holding) {
            out=hold.tick(c,a.hold,s,dt);
        } else if (a.kind==Kind::Servo) {
            out.phase=uint8_t(MotionPhase::Arm);
            if (t<a.path.seconds) {
                out.servoChannel=a.channel; out.pulseUs=a.pulse;
            } else {
                if (t>a.path.seconds+.010f) return fail(p,Timeout);
                out.done=true;
            }
        } else {
            Reference ref=a.connected()?a.blend.sample(a.path,t):a.path.sample(t);
            ref.x+=plannedX;
            ref.yaw+=plannedYaw;
            bool atEnd=t>=a.path.seconds;
            while (!a.connected() && current<a.groupEnd && std::fabs(ref.x)>=std::fabs(p.ops[current].partEnd)) {
                p.ops[current].result=Result::Passed;
                p.ops[++current].result=Result::Running;
                passed=true;
            }
            StopTarget goal{plannedX+a.path.distance,plannedYaw+a.path.degrees,
                            a.path.distance!=0,a.path.degrees!=0,
                            a.end==End::Quick?.030f:.080f,p.brakeModel};
            if (a.lineAction()) {
                if (!atEnd && !stopping) {
                    Fault err=line.update(sensors,s,raw,dt,ref.v);
                    if (err!=Good) return fail(p,err);
                    if (a.kind==Kind::Junction && line.event!=Mark::Clear &&
                        (line.event==Mark::Cross || line.event==a.side) && ++marks>=a.count) {
                        // Axle target relative to the first stable hit. Detection
                        // delay, debounce travel and braking are separate terms.
                        float speed=.5f*(s.vl+s.vr);
                        float remaining=sensors.stopDistance(speed)-(s.x-line.entered);
                        if (speed<0 || p.brakeModel.distance(speed)>remaining ||
                            !brake.begin(s.x,remaining,ref.v,t)) return fail(p,UnsafeStop);
                        stopping=true;
                    }
                }
                if (stopping) {
                    ref=brake.sample(t);
                    goal.x=brake.start+brake.distance;
                    atEnd=t>=brake.time+brake.duration;
                } else if (a.kind==Kind::Junction && (atEnd || s.x>=goal.x)) {
                    return fail(p,CrossingMissing);
                }
                ref.yaw=line.heading;
                ref.rate=atEnd || stopping?0:line.rate;
            }
            out=ctrl.track(c,s,ref,atEnd,dt,a.speed,a.blend.exit>0?nullptr:&goal);
            if (out.done && a.end==End::Hold) {
                hold.begin(s);
                holding=true;
                out.done=false;
            }
        }
        if (out.fault!=Good) return fail(p,out.fault);
        out.segment=uint8_t(current+1);
        out.motion=uint8_t(p.ops[current].type);
        if (passed) out.transition=uint8_t(Transition::Pass);
        if (out.done) {
            out.transition=uint8_t(Transition::Settled);
            p.ops[current].result=Result::Settled;
            first=current=a.groupEnd+1;
            entering=true;
            out.done=first>=p.size;
        }
        return out;
    }
};
} // namespace ml
