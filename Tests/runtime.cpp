#include "safety.h"
#include "pipeline.h"
#include "protocol.h"
#include "log_format.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include <thread>

static void safety() {
    ml::Lifecycle m;
    using S=ml::Stage;
    assert(!m.enter(S::Running));
    assert(m.enter(S::SelfTest) && m.enter(S::Calibrating) && m.enter(S::Ready));
    assert(m.enter(S::Calibrating) && m.enter(S::Ready));
    assert(m.enter(S::Running) && !m.enter(S::Calibrating) && !m.enter(S::Ready));
    assert(m.enter(S::Stopping) && m.enter(S::Ready));
    m.latch(ml::EmergencyStop);
    m.latch(ml::Deadline);
    assert(m.cause==ml::EmergencyStop && !m.enter(S::Ready) && !m.enter(S::Calibrating));

    ml::PressLatch input;
    input.reset(0);
    for (uint32_t t=0;t<1000;++t) assert(!input.read(t,true,true));
    for (uint32_t t=1000;t<1050;++t) assert(!input.read(t,true,false));
    assert(!input.read(1050,true,true));
    assert(!input.read(1052,true,false)); // chatter invalidates the press
    assert(!input.read(1053,true,true));
    assert(!input.read(1153,false,true));
    assert(!input.read(1300,true,true));
    assert(!input.read(1350,true,false));
    assert(!input.read(1351,true,true) && input.read(1386,true,true));
    assert(!input.read(1500,true,true));
    input.reset(0xfffffff0u);
    assert(!input.read(40,true,false) && !input.read(41,true,true) && input.read(76,true,true));

    ml::SoftStop ramp{0xfffffff0u,300,-150};
    ml::Output o;
    float prior=1;
    for (unsigned i=0;i<50000;i+=1000) {
        assert(!ramp.step(ramp.start+i,o));
        assert(o.l>=0 && o.l<prior && o.r<=0 && !o.pulseUs);
        assert(ml::checkOutput(o,.3f)==ml::Good);
        prior=o.l;
    }
    assert(ramp.step(ramp.start+50000,o) && o.l==0 && o.r==0);
    for (unsigned i=0;i<29;++i) assert(ramp.stopped(90000+i*1000,1000,true)==ml::Good);
    assert(ramp.stopped(119000,1000,false)==ml::Good);
    assert(ramp.stopped(120000,1000,true)==ml::Good);
    assert(ramp.stopped(149000,29000,true)==ml::Aborted);
    assert(ramp.stopped(1000000,1000,false)==ml::UnsafeStop);
    ml::DriveGuard guard;
    assert(guard.check(0,100,1,149999)==ml::Good && guard.check(0,100,1,1)==ml::Stalled);
    assert(ml::countDelta(1,0xffffffff)==2 && ml::countDelta(0xffffffff,1)==-2);
}

static void startButton() {
    ml::StartLatch button;
    auto release=[&](uint32_t start) {
        for (unsigned t=0;t<=50;t+=10) assert(!button.read(start+t,true,false));
    };
    auto press=[&](uint32_t start) {
        for (unsigned t=0;t<35;++t) assert(!button.read(start+t,true,true));
        assert(button.read(start+35,true,true));
        for (unsigned t=36;t<100;++t) assert(!button.read(start+t,true,true));
    };
    button.reset(0);
    // Time spent calibrating or held down cannot count as observed release.
    for (unsigned t=500;t<600;++t) assert(!button.read(t,true,true));
    for (unsigned t=600;t<650;++t) assert(!button.read(t,true,false));
    for (unsigned t=650;t<710;++t) assert(!button.read(t,true,true));
    release(710);
    press(761);

    // Gaps during release, while armed, or during debounce invalidate the start.
    for (unsigned gapAt : {20u,50u,60u,84u}) {
        button.reset(0);
        for (unsigned t=0;t<=gapAt;++t) assert(!button.read(t,true,t>50));
        for (unsigned t=gapAt+11;t<160;++t) assert(!button.read(t,true,t>50));
        release(160);
        press(211);
    }
    release(320);
    assert(!button.read(371,true,true));
    assert(!button.read(372,true,false)); // bounce
    for (unsigned t=373;t<450;++t) assert(!button.read(t,true,true));
    release(450);
    assert(!button.read(501,true,true));
    assert(!button.read(502,false,true));
    for (unsigned t=503;t<600;++t) assert(!button.read(t,true,true));
    release(0xffffffd0u);
    press(3);
}

static void calibration() {
    for (uint32_t start : {0u,0xfffffffau}) {
        ml::CalibrationGuard clock(start);
        assert(clock.check(start+10,false)==ml::Good);
        // Polling the status register must not renew freshness.
        assert(clock.received(start+11,false)==ml::Stale);
        assert(clock.lastFresh==start);
        ml::CalibrationGuard active(start);
        assert(active.received(start+10,false)==ml::Good);
        assert(active.check(start+20,false)==ml::Good);
        assert(active.check(start+21,false)==ml::Stale);
        assert(active.received(start+20,true)==ml::EmergencyStop);
        assert(active.lastFresh==start+10);

        // Last valid gyro sample arrives before the deadline; ADC may finish later.
        ml::CalibrationGuard deadline(start);
        ml::QuietWindow quiet;
        for (unsigned t=1;t<=2499;++t) {
            assert(deadline.received(start+t,false)==ml::Good);
            assert(quiet.add(1,t<2100)==(t==2499));
        }
        assert(deadline.check(start+2499,false)==ml::Good);
        assert(deadline.check(start+2499,true)==ml::EmergencyStop);
        assert(deadline.check(start+2500,false)==ml::CalibrationError);
        assert(deadline.received(start+2500,false)==ml::CalibrationError);
        assert(deadline.check(start+2510,true)==ml::EmergencyStop);
    }
    ml::QuietWindow w;
    for (unsigned i=0;i<399;++i) assert(!w.add(1,false));
    assert(!w.add(1,true) && !w.n);
    assert(!w.add(NAN,false) && !w.n);
    for (unsigned i=0;i<400;++i) assert(!w.add(i<200?0:1,false));
    assert(w.retries==3);
    for (unsigned i=0;i<400;++i) assert(!w.add((i%2)?1:-1,false));
    assert(w.retries==4);
    for (unsigned i=0;i<400;++i) assert(w.add((i%2)?1.1f:.9f,false)==(i==399));
    assert(std::fabs(w.mean-1)<1e-5f && w.variance()<.011f && w.drift<.01f);
    ml::Timing timing;
    for (unsigned i=0;i<999;++i) timing.add(400,1000);
    timing.add(900,1100);
    assert(timing.permille(999)==400 && timing.worst==900 && timing.jitter==100);
}

static void queue() {
    ml::StoppedSettings<ml::Settings> settings(ml::Settings{});
    const auto& first=settings.read();
    auto next=first;
    next.left.kp=.002f;
    next.right.kp=.001f;
    settings.publish(next);
    assert(settings.generation()==1 && first.left.kp==0 && first.right.kp==0);
    assert(settings.read().left.kp==.002f && settings.read().right.kp==.001f);
    settings.publish(ml::Settings{});
    assert(settings.generation()==2 && settings.read().left.kp==0);
    ml::Spsc<unsigned,4> ring;
    unsigned item;
    for (unsigned i=0;i<4;++i) assert(ring.push(i));
    assert(!ring.push(4) && ring.dropped==1);
    for (unsigned i=0;i<4;++i) assert(ring.pop(item) && item==i);
    assert(!ring.pop(item));
    ml::Spsc<ml::Sample,32> stream;
    std::thread producer([&] {
        for (unsigned i=0;i<120000;++i) {
            ml::Sample row{};
            row.us=i; row.r=-int(i);
            while (!stream.push(row)) std::this_thread::yield();
        }
    });
    for (unsigned i=0;i<120000;++i) {
        ml::Sample row{};
        while (!stream.pop(row)) std::this_thread::yield();
        assert(row.us==i && row.r==-int(i));
    }
    producer.join();
}

static void protocol() {
    const uint8_t expected[]={0xac,0x5a,1,1,0x44,0x33,0x22,0x11,0x88,0x77,0x66,0x55,
        3,0,'a','b','c',0x64,0xd3,0x21,0x9a};
    wire::Packet frame,parser;
    frame.build(wire::Info,0x11223344,0x55667788,"abc",3);
    assert(frame.count==sizeof expected && !std::memcmp(frame.data,expected,sizeof expected));
    for (unsigned i=0;i<sizeof expected;++i) assert(!parser.feed(expected[i]^(i==14)));
    for (int i=0;i<2;++i)
        for (unsigned j=0;j<sizeof expected;++j) assert(parser.feed(expected[j])==(j+1==sizeof expected));
    assert(parser.seq()==0x11223344 && parser.arg()==0x55667788 && parser.op()==wire::Info);
    frame.build(wire::Block,2,0,"abc",513);
    assert(!frame.count);
}

int main(int argc,char** argv) {
    safety(); startButton(); calibration(); queue(); protocol();
    if (argc==2) {
        // Test the actual compiled C++ layout against the PC decoder.
        ml::Log<ml::ProgramSample,2> log{777,2,0,0,110,1,5,20,{}};
        log.rows[1].us=20000;
        auto& row=log.rows[1];
        row.l=-42; row.vl=3.25f; row.left=-93; row.reflect[2]=1234;
        row.measuredR=-207; row.segment=3; row.motion=9;
        row.phaseFlags=0x12; row.transitionFlags=0x31;
        row.normalized[3]=223; row.error100=-310; row.derivative=524; row.confident=1;
        auto file=std::fopen(argv[1],"wb");
        assert(file && std::fwrite(&log,1,log.bytes(),file)==log.bytes());
        assert(std::fclose(file)==0);
    }
}
