#include <Arduino.h>
#include <pico/rand.h>
#include "settings.h"
#include "board.h"
#include "program.h"
#include "safety.h"
#include "transport.h"
#include "pipeline.h"
#include <hardware/sync.h>
#include <new>

#ifndef MOTION_SINGLE_CORE
// Arduino-Pico otherwise halves the main 8 KiB stack between both cores.
bool core1_separate_stack=true;
bool core1_disable_systick=true;
#endif

bool calibrate();

namespace {
ml::Lifecycle machine;
ml::PressLatch stopPress;
ml::Spsc<Row,32> logQueue;
std::atomic<uint32_t> controlBeat{0},workerBeat{0};
std::atomic<uint32_t> emergency{0};
void stopInterrupt(uint pin,uint32_t events) {
    if (pin==cfg::stopPin && (events&GPIO_IRQ_EDGE_FALL)) {
        emergency.store(1,std::memory_order_relaxed);
        board::stop();
    }
}
bool emergencyActive() {
    return emergency.load(std::memory_order_relaxed) || !gpio_get(cfg::stopPin);
}
enum class Job : uint32_t { Idle, Init, Service, Prepare, Collect, Drain };
std::atomic<Job> job{Job::Idle};
bool planReady=false;
bool bench=false;
uint32_t lastSnapshotMs=0;
uint32_t planGeneration=0;
float bias=0;
unsigned trial=0;
uint32_t sessionTag=0;
MyProgram plan;
ml::Timing timing;
ml::StartLatch button;

bool validPlan(cfg::Mode mode) {
    if (mode!=cfg::mode && !(mode==cfg::Passive && cfg::mode==cfg::Track)) return false;
    if (mode==cfg::Passive) return true;
    if (!cfg::enable) return false;
    const auto& c=settingsBank.read();
    if (mode==cfg::Track || mode==cfg::Program) {
        if (!ml::validSettings(c) || c.cap>cfg::c.cap) return false;
        // Reinitialise in place. A complete Program may exceed a core stack.
        plan.~MyProgram();
        new (&plan) MyProgram{};
        if (mode==cfg::Track) plan.track(selectedDistance,selectedTurn,selectedDuration);
        else plan.runMyProgram();
        return plan.prepare(c,cfg::line,cfg::servoPowerVerified);
    }
    return (mode==cfg::AutoFF || mode==cfg::Ramp || mode==cfg::Step) &&
           std::fabs(c.mmL)>=.0001f && std::fabs(c.mmL)<=10 &&
           std::fabs(c.mmR)>=.0001f && std::fabs(c.mmR)<=10;
}

// During Collect, Core0 owns the header and produces rows. Core1 alone
// writes the row array. A release/acquire hand-off precedes all other access.
void storeRow(const Row& row) {
    if (dataLog.count<rowCapacity) dataLog.rows[dataLog.count++]=row;
}
void worker(Job task) {
    if (task==Job::Init && cfg::wireless) beginTransport();
    if (task==Job::Service && cfg::wireless) serve();
    if (task==Job::Prepare) {
        planReady=validPlan(selectedMode);
        planGeneration=settingsBank.generation();
    }
#ifndef MOTION_SINGLE_CORE
    if (task==Job::Collect) {
        Row row;
        uint32_t observed=0;
        do {
            // Echo only a fresh control tick. Core0 feeds the watchdog if
            // its own deadline and the worker's progress are both healthy.
            uint32_t tick=controlBeat.load(std::memory_order_acquire);
            if (tick!=observed) {
                workerBeat.store(tick,std::memory_order_release);
                observed=tick;
            }
            if (logQueue.pop(row)) storeRow(row);
        } while (job.load(std::memory_order_acquire)==Job::Collect);
        while (logQueue.pop(row)) storeRow(row);
        task=Job::Drain;
    }
#endif
    if (task==Job::Drain && cfg::wireless) {
        linkio::cached=false;
        linkio::logCrc=wire::crc(reinterpret_cast<const uint8_t*>(&dataLog),dataLog.bytes());
    }
    job.store(Job::Idle,std::memory_order_release);
}

// The only blocking hand-offs occur while PWM is zero, outside the control loop.
bool stoppedJob(Job task,uint32_t timeoutMs=5000) {
#ifdef MOTION_SINGLE_CORE
    worker(task);
#else
    uint32_t start=millis();
    job.store(task,std::memory_order_release);
    while (job.load(std::memory_order_acquire)!=Job::Idle) {
        if (millis()-start>=timeoutMs) return false;
        tight_loop_contents();
    }
#endif
    return true;
}

void lineDetails(ml::Sample&,const ml::LineTracker&,uint8_t) {}
void lineDetails(ml::ProgramSample& row,const ml::LineTracker& line,uint8_t lag) {
    for (unsigned i=0;i<4;++i) row.normalized[i]=std::lround(line.normalized[i]*255);
    row.error100=std::lround(ml::clip(line.prev*100,32767));
    row.derivative=std::lround(ml::clip(line.derivative,32767));
    row.mark=uint8_t(line.mark); row.pending=uint8_t(line.pending);
    row.confident=line.confident;
    row.reserved=lag;
}

void acquire() {
    auto& d=dataLog;
    const auto mode=selectedMode;
    const auto& c=settingsBank.read();
    const bool passive=mode==cfg::Passive;
    const bool program=mode==cfg::Track || mode==cfg::Program;
    const cfg::Mode shape=mode==cfg::AutoFF ? ((trial&2)?cfg::Step:cfg::Ramp) : mode;
    const float amplitude=mode==cfg::AutoFF ?
        cfg::signedDuty*((trial&1)?-1.f:1.f)*(trial<4?1.f:.9f) : cfg::signedDuty;
    const float limit=passive?0:program?c.cap:std::fabs(amplitude);
    d.miss=d.fault=d.maxExec=d.maxLate=0;
    acknowledged=0;
    d.id=get_rand_32()|1u;
    d.mode=mode==cfg::AutoFF ? (0x80000000u | sessionTag | (trial<<4) | unsigned(shape)) : unsigned(mode);
    const unsigned ticks=bench?120000:cfg::ticks;
    d.stride=bench?20:cfg::stride;
    timing.~Timing();
    new (&timing) ml::Timing{};
    runStartUs=0;
    if (!planReady || planGeneration!=settingsBank.generation()) { d.fault=ml::Invalid; return; }
    uint32_t a=0,b=0,x=0,y=0;
    if (!board::counts(a,b)) { d.fault=ml::CounterError; return; }

    ml::Speed sl,sr;
    ml::Executor runner;
    ml::DriveGuard leftGuard,rightGuard;
    float yaw=0, last=0;
    unsigned stale=0;
    bool done=false;
    ml::SoftStop ramp;
    stopPress.reset(millis());
    uint8_t event=0,transition=0,eventLag=0;
    int previousL=0,previousR=0;
    watchdog_enable(50,false);
    uint64_t prev=time_us_64(),start=prev+1000,due=start;
    runStartUs=start;
    for (unsigned i=0;i<ticks;++i,due+=1000) {
        busy_wait_until(from_us_since_boot(due));
        uint64_t now=time_us_64();
        uint32_t late=now-due, period=now-prev;
        prev=now;
        Row row{};
        row.us=now-start;
        float dt=period*1e-6f, t=row.us*1e-6f;
        if (emergencyActive()) { d.fault=ml::EmergencyStop; break; }
        controlBeat.store(uint32_t(now),std::memory_order_release);
#ifndef MOTION_SINGLE_CORE
        if (uint32_t(now)-workerBeat.load(std::memory_order_acquire)>10000u) {
            d.fault=ml::CoreTimeout; break;
        }
#endif
        if (machine.state==ml::Stage::Running &&
            stopPress.read(millis(),true,!gpio_get(cfg::startPin))) {
            machine.enter(ml::Stage::Stopping);
            ramp={row.us,previousL,previousR};
        }
        if (!passive && (late>=1000 || !ml::positive(dt,.003f))) {
            ++d.miss; d.fault=ml::Deadline; break;
        }
        const uint32_t oldX=x,oldY=y;
        float ageL,ageR;
        if (!board::sample(0,x,ageL) || !board::sample(1,y,ageR)) { d.fault=ml::CounterError; break; }
        row.l=ml::countDelta(x,a); row.r=ml::countDelta(y,b);
        uint64_t imuStart=time_us_64();
        uint8_t status;
        if (!board::readReg(0x3a,&status,1)) { d.fault=ml::IMUError; break; }
        if (status&1) {
            float z;
            if (!board::readZ(z)) { d.fault=ml::IMUError; break; }
            stale=0;
            row.rate=(z-bias)*cfg::gyroSign;
        } else {
            if (!i || ++stale>2) { d.fault=ml::Stale; break; }
            row.rate=last;
        }
        row.stale=stale; row.imuRead=time_us_64()-imuStart;
        if (i) yaw+=.5f*(last+row.rate)*dt;
        row.yaw=yaw; last=row.rate;
        if (!board::reflect(row.reflect)) { d.fault=ml::SensorError; break; }
        ml::State s{0,yaw,row.rate,0,0};
        if (!passive) {
            s.countL=row.l; s.countR=row.r;
            s.x=(row.l*c.mmL+row.r*c.mmR)*.5f;
            s.vl=sl.read(cfg::estimator,t,dt,row.l,c.mmL,ageL);
            s.vr=sr.read(cfg::estimator,t,dt,row.r,c.mmR,ageR);
            if (!ml::finite(s.x) || !ml::finite(s.yaw) || !ml::finite(s.vl) || !ml::finite(s.vr)) {
                d.fault=ml::Invalid; break;
            }
            if (std::fabs(s.vl)>2500 || std::fabs(s.vr)>2500) { d.fault=ml::Overspeed; break; }
            if (row.us<250000 && (row.l || row.r || std::fabs(s.rate)>5)) {
                d.fault=ml::MovingAtStart; break;
            }
        }
        ml::Output o;
        float elapsed=t-.25f;
        if (machine.state==ml::Stage::Stopping) {
            if (ramp.step(row.us,o)) {
                bool quiet=x==oldX && y==oldY && !stale && std::fabs(s.rate)<=3 &&
                           std::fabs(s.vl)<=10 && std::fabs(s.vr)<=10;
                d.fault=ramp.stopped(row.us,period,quiet);
                if (d.fault) break;
            }
            o.phase=6; o.transition=4;
        } else if (elapsed>=0 && !passive && !done) {
            if (program) {
                o=runner.tick(plan,c,cfg::line,s,row.reflect,elapsed,dt);
                done=o.done;
            } else if (elapsed<cfg::duration) {
                float u=amplitude*(shape==cfg::Ramp?elapsed/cfg::duration:1);
                if (cfg::wheel!=1) o.l=u;
                if (cfg::wheel!=0) o.r=u;
            }
        }
        d.fault=ml::checkOutput(o,limit);
        if (d.fault) break;
        row.vl=o.vl; row.vr=o.vr;
        const int capMilli=int(limit*1000);
        row.left=ml::clip(std::lround(o.l*1000),capMilli);
        row.right=ml::clip(std::lround(o.r*1000),capMilli);
        if (!passive) {
            d.fault=leftGuard.check(row.l,row.left,c.mmL,period);
            if (!d.fault) d.fault=rightGuard.check(row.r,row.right,c.mmR,period);
            if (d.fault) break;
            if (time_us_64()>=due+1000) { ++d.miss; d.fault=ml::Deadline; break; }
            // A falling edge cannot be overwritten by a later nonzero PWM
            // write. Interrupts are masked only for the register update.
            uint32_t irq=save_and_disable_interrupts();
            if (emergencyActive()) d.fault=ml::EmergencyStop;
            else board::write(row.left,row.right,o);
            restore_interrupts(irq);
            if (d.fault) break;
        }
        previousL=row.left; previousR=row.right;
        row.measuredL=std::lround(s.vl); row.measuredR=std::lround(s.vr);
        row.segment=o.segment; row.motion=o.motion;
        row.phaseFlags=o.phase | (o.saturated?16:0) | (o.servoChannel<<5);
        if (o.transition) transition=o.transition;
        if (runner.line.event!=ml::Mark::Clear && !event) {
            event=uint8_t(runner.line.event);
            eventLag=0;
        }
        const bool record=i%d.stride==0;
        if (record) {
            row.transitionFlags=transition | (event<<4);
            lineDetails(row,runner.line,eventLag);
            event=transition=eventLag=0;
        } else if (event) ++eventLag;
        uint32_t cost=time_us_64()-now;
        row.exec=cost>65535?65535:cost; row.late=late>65535?65535:late;
        if (record) {
#ifdef MOTION_SINGLE_CORE
            storeRow(row);
#else
            if (!logQueue.push(row)) {d.fault=ml::LogOverflow;break;}
#endif
        }
        // The per-row field ends before enqueue. Aggregate timing includes it.
        const uint64_t end=time_us_64();
        cost=end-now;
        if (cost>d.maxExec) d.maxExec=cost;
        if (late>d.maxLate) d.maxLate=late;
        timing.add(cost,period);
        if (end>=due+1000) {
            ++d.miss;
            if (!passive) { d.fault=ml::Deadline; break; }
            due=time_us_64();
        }
        watchdog_update();
        if (mode==cfg::Program && done && record) break;
    }
    board::stop();
    watchdog_disable();
    if (machine.state==ml::Stage::Stopping && !d.fault) d.fault=ml::UnsafeStop;
    if (program && !done && !d.fault) d.fault=ml::Timeout;
    if (program && d.fault) runner.fail(plan,ml::Fault(d.fault));
}

// All stage changes and physical inputs are owned by Core0.
void report(ml::Fault code) {
    board::stop();
    machine.latch(code);
    board::show(0x001000);
    runReady=false;
    diagnostics.stage=uint32_t(machine.state);
    diagnostics.fault=machine.cause;
    if (Serial) Serial.printf("FAULT=%u (inspect before local reset)\n",unsigned(machine.cause));
}

void snapshot() {
    uint32_t now=millis();
    if (machine.state!=ml::Stage::Ready || now-lastSnapshotMs<40) return;
    lastSnapshotMs=now;
    uint32_t l,r;
    uint16_t reflect[4];
    float z;
    if (!board::counts(l,r)) return report(ml::CounterError);
    if (!board::readZ(z)) return report(ml::IMUError);
    if (!board::reflect(reflect)) return report(ml::SensorError);
    setSnapshot(l,r,(z-bias)*cfg::gyroSign,reflect);
}

ml::Fault calibrateGyro(ml::CalibrationGuard& guard,ml::QuietWindow& window) {
    uint32_t l,r,x,y;
    if (!board::counts(l,r)) return ml::CounterError;
    for (;;) {
        if (auto fault=guard.check(millis(),emergencyActive())) return fault;
        uint8_t status;
        if (!board::readReg(0x3a,&status,1)) return ml::IMUError;
        if (!(status&1)) { delayMicroseconds(150); continue; }
        float z;
        if (!board::readZ(z)) return ml::IMUError;
        if (auto fault=guard.received(millis(),emergencyActive())) return fault;
        if (!board::counts(x,y)) return ml::CounterError;
        uint16_t adc[4];
        if (!board::reflect(adc)) return ml::SensorError;
        if (auto fault=guard.check(millis(),emergencyActive())) return fault;
        if (window.add(z,l!=x || r!=y)) return ml::Good;
        l=x; r=y;
    }
}

// A separate passive fixture is required for each colour. Report only,
// never change live line gains, polarity or reference values automatically.
void measureLine(bool black) {
    static ml::LineWindow white;
    static bool haveWhite=false;
    if (cfg::mode!=cfg::Passive || !runReady || inhibitStart() || !Serial) return;
    board::stop();
    button.reset(millis());
    ml::LineWindow window;
    uint32_t a,b,l,r;
    if (!board::counts(a,b)) return report(ml::CounterError);
    if (!black) haveWhite=false;
    for (unsigned i=0;i<ml::LineWindow::samples;++i) {
        delay(1);
        uint16_t raw[4];
        if (emergencyActive()) return report(ml::EmergencyStop);
        if (!board::counts(l,r)) return report(ml::CounterError);
        if (l!=a || r!=b) {Serial.println("Keep wheels still; retry.");return;}
        if (!board::reflect(raw) || !window.add(raw)) return report(ml::SensorError);
    }
    lastSnapshotMs=millis();
    for (unsigned i=0;i<4;++i)
        Serial.printf("S%u mean=%.1f sigma=%.2f\n",i,window.mean[i],window.sigma(i));
    if (!black) {white=window;haveWhite=true;return;}
    ml::LineSetup out=cfg::line;
    if (!haveWhite || !ml::calibrateLine(out,white,window)) {
        Serial.println("Check white/black contrast, noise and ADC rails. Repeat w then b.");
        return;
    }
    haveWhite=false;
    Serial.printf("white={%u,%u,%u,%u} black={%u,%u,%u,%u}\n",
        out.white[0],out.white[1],out.white[2],out.white[3],
        out.black[0],out.black[1],out.black[2],out.black[3]);
}

bool prepare() {
    planReady=false;
    if (!stoppedJob(Job::Prepare)) { report(ml::CoreTimeout); return false; }
    if (!planReady) { report(ml::ConfigError); return false; }
    return true;
}
} // namespace

#ifndef MOTION_SINGLE_CORE
void setup1() {}
void loop1() {
    Job task=job.load(std::memory_order_acquire);
    if (task!=Job::Idle) worker(task);
}
#endif

// Call on Core0 only. Recalibration never changes geometry, white/black
// references or an in-progress coordinate frame. 'c' over USB invokes this.
bool calibrate() {
    if (get_core_num()!=0 || job.load(std::memory_order_acquire)!=Job::Idle ||
        (cfg::wireless && inhibitStart()) || !machine.enter(ml::Stage::Calibrating)) return false;
    runReady=false;
    board::stop();
    board::show(0x000010);
    ml::CalibrationGuard guard(millis());
    ml::QuietWindow window;
    auto result=calibrateGyro(guard,window);
    const uint32_t end=millis();
    diagnostics.calibrationMs=end-guard.start;
    diagnostics.retries=window.retries;
    if (emergencyActive()) result=ml::EmergencyStop;
    else if (result==ml::Good) result=guard.check(end,false);
    if (result!=ml::Good) {report(result);return false;}
    diagnostics.bias=bias=window.mean;
    diagnostics.variance=window.variance();
    diagnostics.drift=window.drift;
    ++diagnostics.version;
    if (cfg::wireless) {
        linkio::proved=linkio::cached=false;
        linkio::randomize();
    }
    machine.enter(ml::Stage::Ready);
    runReady=true;
    diagnostics.stage=uint32_t(machine.state);
    lastSnapshotMs=millis();
    if (!diagnostics.readyMs) diagnostics.readyMs=to_ms_since_boot(get_absolute_time());
    button.reset(millis());
    if (Serial) Serial.printf("READY setup_ms=%lu cal_ms=%lu bias=%.4f variance=%.4f drift=%.4f\n",
        (unsigned long)diagnostics.readyMs,(unsigned long)diagnostics.calibrationMs,
        bias,diagnostics.variance,diagnostics.drift);
    return true;
}

void setup() {
    board::outputs();
    gpio_set_irq_enabled_with_callback(cfg::stopPin,GPIO_IRQ_EDGE_FALL,true,stopInterrupt);
    board::initPixels();
    Serial.begin(115200);
    machine.enter(ml::Stage::SelfTest);
    sessionTag=get_rand_32()&0x7fffff00u;
    if (!stoppedJob(Job::Init,15000)) return report(ml::CoreTimeout);
    if (watchdog_enable_caused_reboot()) return report(ml::Deadline);
    if (linkio::failed) return report(ml::ConfigError);
    if (emergencyActive()) return report(ml::EmergencyStop);
    if (!board::initSensors()) return report(ml::SensorError);
    if (prepare()) calibrate();
}

void loop() {
    if (machine.cause==ml::CoreTimeout && job.load(std::memory_order_acquire)!=Job::Idle) return;
    if (machine.state==ml::Stage::Ready && emergencyActive()) report(ml::EmergencyStop);
    static uint32_t indicated=0;
    if (millis()-indicated>=50) {
        indicated=millis();
        const auto code=uint32_t(machine.cause);
        bool flash=indicated%(1000+300*code)<300*code && indicated%(1000+300*code)%300<150;
        board::show(code?(flash?0x001000:0):(cfg::wireless && inhibitStart()?0x061000:0x100000));
    }
    if (cfg::wireless) {
        snapshot();
        configChanged=false;
        if (!stoppedJob(Job::Service,15000)) return report(ml::CoreTimeout);
        if (configChanged) {
            button.reset(millis());
            if (runReady && !inhibitStart()) prepare();
            return;
        }
    }
    if (Serial.available()) {
        int command=Serial.read();
        if (command=='c') {calibrate();return;}
        if (command=='w' || command=='b') {measureLine(command=='b');return;}
        if (command=='t' && cfg::mode==cfg::Passive && runReady && !inhibitStart()) {
            bench=true;
            button.reset(millis());
            Serial.println("Passive 120 s capture armed. Release and press GP20.");
            return;
        }
        if (command=='?') Serial.printf("stage=%u fault=%u ready_ms=%lu cal_ms=%lu bias=%.4f\n",
            unsigned(machine.state),unsigned(machine.cause),(unsigned long)diagnostics.readyMs,
            (unsigned long)diagnostics.calibrationMs,bias);
    }
    const bool enabled=runReady && planReady && !emergencyActive() &&
        (!cfg::wireless || !inhibitStart()) && (cfg::mode!=cfg::AutoFF || trial<8);
    if (!button.read(millis(),enabled,!gpio_get(cfg::startPin))) return;
    if (!machine.enter(ml::Stage::Running)) return;
    runReady=false;
    board::show(0x080008);
    dataLog.count=0;
    logQueue.dropped=0;
    linkio::proved=false;
#ifndef MOTION_SINGLE_CORE
    uint32_t stamp=time_us_32();
    controlBeat.store(stamp,std::memory_order_release);
    workerBeat.store(stamp,std::memory_order_release);
    job.store(Job::Collect,std::memory_order_release);
#endif
    acquire();
    board::stop();
    bench=false;
    lastSnapshotMs=millis();
    if (machine.state==ml::Stage::Running) machine.enter(ml::Stage::Stopping);
    if (!stoppedJob(Job::Drain)) return report(ml::CoreTimeout);
    diagnostics.drops=logQueue.dropped;
    diagnostics.p999=timing.permille(999);
    if (dataLog.fault && (dataLog.fault!=ml::Aborted || cfg::mode==cfg::AutoFF))
        report(ml::Fault(dataLog.fault));
    else {
        if (cfg::mode==cfg::AutoFF) ++trial;
        if (prepare()) {
            machine.enter(ml::Stage::Ready);
            diagnostics.stage=uint32_t(machine.state);
            runReady=true;
        }
    }
    button.reset(millis());
    if (Serial) {
        Serial.printf("fault=%lu miss=%lu drops=%lu exec_us mean=%.2f p95=%lu p99=%lu p999=%lu max=%lu jitter_max=%lu\n",
            (unsigned long)dataLog.fault,(unsigned long)dataLog.miss,(unsigned long)diagnostics.drops,
            timing.mean(),(unsigned long)timing.percentile(95),(unsigned long)timing.percentile(99),
            (unsigned long)diagnostics.p999,(unsigned long)timing.worst,(unsigned long)timing.jitter);
    }
}
