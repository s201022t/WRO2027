// Deterministic reference, controller and sensor tests only. No drivetrain model.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include "program.h"
#include "safety.h"

namespace {
using namespace ml;
constexpr Settings c{.46f,-.46f,170,
    {.01f,.0002f,.00001f,.0001f,.00001f},{.01f,.0002f,.00001f,.0001f,.00001f},
    10,6,.25f,.30f,1,.5f,10,2};
constexpr float dt=.001f;
constexpr LineSetup sensors{{500,500,500,500},{3500,3500,3500,3500},
    {-37.5f,-12.5f,12.5f,37.5f},70,2,.02f};
constexpr uint16_t clear[]={500,2000,2000,500}, white[]={500,500,500,500},
    cross[]={3500,3500,3500,3500}, left[]={3500,2500,2500,500},
    right[]={500,2500,2500,3500}, middle[]={500,3500,3300,500},
    outer[]={3500,500,500,3500};

void estimators() {
    assert(countDelta(0,UINT32_MAX)==1 && countDelta(UINT32_MAX,0)==-1);
    Window window;
    assert(window.read(0,INT32_MAX,-.46f,true)==0);
    assert(std::fabs(window.read(.001f,INT32_MIN,-.46f,true)+460)<.01f);
    Speed adaptive,fast,edge;
    float v=0;
    for (int i=0;i<=24;++i) {
        v=adaptive.read(Estimate::Adaptive,i*dt,dt,i/12,.46f);
        float h=fast.read(Estimate::Adaptive,i*dt,dt,2*i,-.46f);
        if (i) assert(std::fabs(h+920)<.02f);
    }
    assert(std::fabs(v-2*.46f/.024f)<.001f);
    assert(edge.read(Estimate::Edge,0,dt,0,.5f,0)==0);
    edge.read(Estimate::Edge,.010f,dt,1,.5f,0);
    assert(std::fabs(edge.read(Estimate::Edge,.020f,dt,2,.5f,0)-50)<.001f);
    assert(edge.read(Estimate::Edge,.045f,dt,2,.5f,.025f)==0);
    Timing t;
    for (int i=1;i<=1000;++i) t.add(i,1000);
    assert(t.permille(999)==999 && t.percentile(95)==950);
}

void stopping() {
    BrakeModel m{2000,.01f};
    assert(m.distance(-200)==12 && m.speedAt(12)==200);
    Control main;
    StopTarget target{100,0,true,false,.030f,m};
    State s{88,0,0,450,450};
    auto out=main.track(c,s,{88,0,450,0,0,0},false,dt,maxSpeed,&target);
    assert(out.vl==200 && out.vr==200 && out.phase==uint8_t(MotionPhase::Braking));
    target={0,-90,false,true,.08f,m};
    float factor=halfTrack(c.track);
    s={0,-90+12/factor,-400,0,0};
    out=main.track(c,s,{0,s.yaw,0,-400,0,0},false,dt,maxSpeed,&target);
    assert(std::fabs(out.vl+200)<.001f && std::fabs(out.vr-200)<.001f);
    for (float settle:{.03f,.08f}) {
        Control loop;
        target={0,0,true,false,settle,m};
        s={};
        for (int i=0;i<100;++i) {
            s.countL=i/10; // filtered zero with encoder movement
            assert(!loop.track(c,s,{},true,dt,maxSpeed,&target).done);
        }
        s.rate=3;
        assert(!loop.track(c,s,{},true,dt,maxSpeed,&target).done);
        s.rate=0;
        int n=0;
        while (!loop.track(c,s,{},true,dt,maxSpeed,&target).done) assert(++n<85);
        assert(std::fabs(n*dt-settle)<.0011f);
    }
    WheelHold hold;
    HoldPolicy h{.2f,.05f,.001f,.02f};
    hold.begin(s);
    ++s.countL;
    ++s.countR;
    float last=0;
    for (int i=0;i<205;++i) {
        out=hold.tick(c,h,s,dt);
        assert(out.fault==Good && std::fabs(out.l)<=h.cap && out.l<=0 && out.r>=0);
        assert(std::fabs(out.l-last)<=.000501f);
        last=out.l;
    }
    assert(out.done && out.l==0 && out.r==0);
    s.countL+=20;
    assert(hold.tick(c,h,s,dt).fault==UnsafeStop);
    assert(hold.tick(c,{},s,dt).fault==Invalid);
}

void lineEvents() {
    assert(LineSetup{}.mode==LineMode::MiddlePD && !LineSetup{}.valid());
    LineSetup setup=sensors;
    LineWindow light,dark,noisy;
    assert(!calibrateLine(setup,light,dark));
    for (unsigned i=0;i<LineWindow::samples;++i) {
        assert(light.add(cross) && dark.add(white) && noisy.add(i%2?cross:white));
    }
    assert(!dark.add(white) && !calibrateLine(setup,light,noisy));
    assert(setup.white[0]==500 && !calibrateLine(setup,light,light));
    assert(calibrateLine(setup,light,dark) && setup.valid());
    assert(setup.white[0]==3500 && setup.black[0]==500 && setup.kp==sensors.kp);
    for (float speed:{50.f,400.f,1200.f}) {
        LineTracker tr;
        State s{};
        auto feed=[&](const uint16_t* sample) {
            s.x+=speed*dt;
            return tr.update(sensors,s,sample,dt,speed);
        };
        for (int i=0;i<200;++i) assert(feed(clear)==Good);
        assert(tr.ready && tr.confident && tr.rate==0);
        assert(feed(left)==Good && feed(right)==Good && feed(left)==Good);
        assert(tr.event==Mark::Clear && tr.pending==Mark::Left);
        int events=0;
        for (int i=0;i<25/(speed*dt);++i) {
            assert(feed(cross)==Good);
            if (tr.event==Mark::Cross) ++events;
            assert(!tr.confident && tr.rate==0);
        }
        assert(events==1);
        for (int i=0;i<400;++i) assert(feed(clear)==Good);
        assert(tr.ready && feed(middle)==Good && !tr.confident && tr.rate==0);
        assert(feed(outer)==Good && tr.mark==Mark::White && tr.event==Mark::Clear);
        Fault fault=Good;
        for (int i=0;i<60 && fault==Good;++i) fault=feed(white);
        assert(fault==LineLost);
    }
    LineSetup inverted=sensors;
    for (unsigned i=0;i<4;++i) { inverted.white[i]=4095; inverted.black[i]=0; }
    LineTracker tr;
    uint16_t raw[]{4095,3000,1200,4095};
    State s{};
    for (int i=0;i<40;++i) {
        assert(tr.update(inverted,s,raw,dt,200)==Good);
        s.x+=.2f;
    }
    assert(tr.rate>0);
    assert(tr.update(sensors,s,raw,dt,200)==Good && !tr.confident);
    assert(tr.update(sensors,s,clear,dt,200)==Good);
    Fault fault=Good;
    for (int i=0;i<21 && fault==Good;++i) fault=tr.update(sensors,s,raw,dt,200);
    assert(fault==LineError);
    assert(tr.update(sensors,s,clear,dt,-1)==LineError);
    auto bad=sensors;
    bad.white[0]=bad.black[0];
    assert(!bad.valid());
    auto lead=sensors;
    lead.detectDelay=.004f;
    lead.stopOffset=5;
    assert(lead.stopDistance(250)==74);
}

// Integrate only the analytic reference for a geometric endpoint check.
struct Endpoint { double x=0, y=0, angle=0; };
void checkGroup(const Program& p, Endpoint& end) {
    constexpr double rad=.017453292519943295;
    float lastSpeed=0;
    for (unsigned i=0;i<p.size;++i) {
        const auto& a=p.ops[i];
        assert(a.connected());
        float time=a.path.seconds;
        auto begin=a.blend.sample(a.path,0), finish=a.blend.sample(a.path,time);
        assert(begin.v==lastSpeed && begin.x==0 && begin.yaw==0 && begin.a==0 && begin.rate==0);
        assert(finish.x==a.path.distance && finish.yaw==a.path.degrees &&
               finish.a==0 && finish.rate==0 && finish.angAccel==0);
        assert((i+1==p.size)==(finish.v==0));
        lastSpeed=finish.v;
        double x0=end.x, y0=end.y;
        constexpr int n=2000;
        float step=time/n, lastL=0,lastR=0;
        for (int j=0;j<=n;++j) {
            auto r=a.blend.sample(a.path,step*j);
            float turn=halfTrack(c.track)*r.rate;
            assert(r.v-std::fabs(turn)>=-.001f && r.v+std::fabs(turn)<=a.speed+.001f);
            float al=r.a+halfTrack(c.track)*r.angAccel, ar=r.a-halfTrack(c.track)*r.angAccel;
            assert(std::fabs(al)<=maxAccel+.01f && std::fabs(ar)<=maxAccel+.01f);
            if (j) {
                assert(std::fabs(al-lastL)<=maxJerk*step+.01f);
                assert(std::fabs(ar-lastR)<=maxJerk*step+.01f);
            }
            lastL=al;
            lastR=ar;
            if (j==n) break;
            auto mid=a.blend.sample(a.path,(j+.5f)*step);
            end.x+=std::cos(end.angle+mid.yaw*rad)*mid.v*step;
            end.y+=std::sin(end.angle+mid.yaw*rad)*mid.v*step;
        }
        if (!a.path.degrees) assert(std::fabs(std::hypot(end.x-x0,end.y-y0)-a.path.distance)<.002);
        end.angle+=a.path.degrees*rad;
    }
}

void joins() {
    constexpr double rad=.017453292519943295;
    for (int sign:{-1,1}) {
        for (int angle:{30,45,90,180}) for (int speed:{25,80}) {
            Program p;
            assert(p.tank(500,speed) && p.pass() && p.curve(180,sign*angle,70) &&
                   p.pass() && p.tank(350,60) && p.prepare(c,sensors,false));
            Endpoint end;
            checkGroup(p,end);
            double theta=angle*rad;
            assert(std::fabs(end.x-(500+180*std::sin(theta)+350*std::cos(theta)))<.01);
            assert(std::fabs(end.y-sign*(180*(1-std::cos(theta))+350*std::sin(theta)))<.01);
            Executor exec;
            assert(exec.tick(p,c,sensors,{},nullptr,0,dt).fault==Good);
            State boundary{500,0,0,p.ops[0].blend.exit,p.ops[0].blend.exit};
            auto o=exec.tick(p,c,sensors,boundary,nullptr,p.ops[0].path.seconds,dt);
            assert(o.segment==2 && o.transition==uint8_t(Transition::Pass) && o.vl>0 && o.vr>0);
            assert(p.ops[0].result==Result::Passed && p.ops[1].result==Result::Running);
        }
        Program shift;
        assert(shift.shift(400,sign*120,80) && shift.prepare(c,sensors,false));
        Endpoint end;
        checkGroup(shift,end);
        // Opposite commands are exact. Radian accumulation can round once
        // instead of twice on targets that fuse the multiply and add.
        assert(shift.ops[0].path.degrees==-shift.ops[1].path.degrees);
        assert(std::fabs(end.x-400)<.01 && std::fabs(end.y-sign*120)<.01 &&
               std::fabs(end.angle)<1e-14);
        // Reference time only. Do not infer physical completion time.
        Trajectory baseline{};
        baseline.degrees=shift.ops[0].path.degrees;
        baseline.distance=(400.f*400+120.f*120)/(4*120)*std::fabs(baseline.degrees)*float(rad);
        assert(shift.ops[0].path.seconds+shift.ops[1].path.seconds<
               2*baseline.durationFor(c.track,960)+.08f);
    }
    Program spin,reverse,servo,tight,pass,line,straight,stop;
    assert(spin.tank(500,60) && spin.pass() && spin.spin(90,60) && !spin.prepare(c,sensors,false));
    assert(reverse.tank(-300,50) && reverse.prepare(c,sensors,false));
    assert(servo.arm(1,1500,100) && !servo.prepare(c,sensors,false));
    assert(tight.curve(50,90,40) && tight.pass() && tight.tank(100,30) && !tight.prepare(c,sensors,false));
    assert(pass.tank(300,40) && pass.pass() && !pass.prepare(c,sensors,false));
    assert(line.tank(100,20) && line.pass() && line.line(100,20) && line.pass() &&
           line.tlineL(1,20) && line.prepare(c,sensors,false));
    assert(straight.tank(200,50) && straight.tank(180,50) && straight.prepare(c,sensors,false));
    assert(straight.ops[0].groupEnd==1 && straight.ops[0].path.distance==380);
    assert(stop.tank(200,50) && stop.stop() && stop.tank(180,50) && stop.prepare(c,sensors,false));
    assert(stop.ops[0].groupEnd==0);
    Executor exec;
    assert(exec.tick(stop,c,sensors,{},nullptr,0,dt).fault==Good);
    assert(exec.tick(stop,c,sensors,{},nullptr,4,dt).fault==Timeout);
    assert(stop.ops[1].result==Result::Cancelled);
}
} // namespace

int main() {
    estimators();
    stopping();
    lineEvents();
    joins();
    std::puts("motion tests passed");
}
