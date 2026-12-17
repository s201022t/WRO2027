#include <Arduino.h>
#include <pico/rand.h>
#include "settings.h"
#include "board.h"
#include "program.h"
#include "safety.h"
#include "transport.h"

namespace {
bool ready=false;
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
    const auto& c=activeSettings;
    if (mode==cfg::Track || mode==cfg::Program) {
        if (!ml::validSettings(c) || c.cap>cfg::c.cap) return false;
        plan=MyProgram{};
        if (mode==cfg::Track) plan.track(selectedDistance,selectedTurn,selectedDuration);
        else plan.runMyProgram();
        return plan.prepare(c,cfg::line,cfg::servoPowerVerified);
    }
    return (mode==cfg::AutoFF || mode==cfg::Ramp || mode==cfg::Step) &&
           std::fabs(c.mmL)>=.0001f && std::fabs(c.mmL)<=10 &&
           std::fabs(c.mmR)>=.0001f && std::fabs(c.mmR)<=10;
}

void acquire() {
    auto& d=dataLog;
    const auto mode=selectedMode;
    const auto& c=activeSettings;
    const bool passive=mode==cfg::Passive;
    const bool program=mode==cfg::Track || mode==cfg::Program;
    const cfg::Mode shape=mode==cfg::AutoFF ? ((trial&2)?cfg::Step:cfg::Ramp) : mode;
    const float amplitude=mode==cfg::AutoFF ?
        cfg::signedDuty*((trial&1)?-1.f:1.f)*(trial<4?1.f:.9f) : cfg::signedDuty;
    const float limit=passive?0:program?c.cap:std::fabs(amplitude);
    d.count=d.miss=d.fault=d.maxExec=d.maxLate=0;
    acknowledged=0;
    d.id=get_rand_32()|1u;
    d.mode=mode==cfg::AutoFF ? (0x80000000u | sessionTag | (trial<<4) | unsigned(shape)) : unsigned(mode);
    d.stride=cfg::stride;
    timing=ml::Timing{};
    runStartUs=0;
    if (!validPlan(mode)) { d.fault=ml::Invalid; return; }
    uint32_t a=0,b=0,x=0,y=0;
    if (!board::counts(a,b)) { d.fault=ml::CounterError; return; }

    ml::Speed sl,sr;
    ml::Executor runner;
    ml::DriveGuard leftGuard,rightGuard;
    float yaw=0, last=0;
    unsigned stale=0;
    bool done=false;
    uint32_t doneAt=0;
    watchdog_enable(50,false);
    uint64_t prev=time_us_64(),start=prev+1000,due=start;
    runStartUs=start;
    for (unsigned i=0;i<cfg::ticks;++i,due+=1000) {
        busy_wait_until(from_us_since_boot(due));
        uint64_t now=time_us_64();
        uint32_t late=now-due, period=now-prev;
        prev=now;
        Row row{};
        row.us=now-start;
        float dt=period*1e-6f, t=row.us*1e-6f;
        if (!digitalRead(21)) { d.fault=ml::Aborted; break; }
        if (!passive && (late>=1000 || !ml::positive(dt,.003f))) {
            ++d.miss; d.fault=ml::Deadline; break;
        }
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
        board::reflect(row.reflect);
        ml::State s{0,yaw,row.rate,0,0};
        if (!passive) {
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
        if (elapsed>=0 && !passive && !done) {
            if (program) {
                o=runner.tick(plan,c,cfg::line,s,row.reflect,elapsed,dt);
                if (o.done) { done=true; doneAt=row.us; }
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
            if (!digitalRead(21)) { d.fault=ml::Aborted; break; }
            if (time_us_64()>=due+1000) { ++d.miss; d.fault=ml::Deadline; break; }
            board::write(row.left,row.right,o);
        }
        uint32_t cost=time_us_64()-now;
        if (cost>d.maxExec) d.maxExec=cost;
        if (late>d.maxLate) d.maxLate=late;
        timing.add(cost,period);
        row.exec=cost>65535?65535:cost; row.late=late>65535?65535:late;
        if (i%cfg::stride==0) d.rows[d.count++]=row;
        if (time_us_64()>=due+1000) {
            ++d.miss;
            if (!passive) { d.fault=ml::Deadline; break; }
            due=time_us_64();
        }
        watchdog_update();
        if (mode==cfg::Program && done && row.us-doneAt>=500000) break;
    }
    board::stop();
    watchdog_disable();
    if (program && !done && !d.fault) d.fault=ml::Timeout;
    if (program && d.fault) runner.fail(plan,ml::Fault(d.fault));
}

void snapshot() {
    static uint32_t before=0;
    uint32_t now=millis();
    if (!ready || now-before<40) return;
    before=now;
    uint32_t l,r;
    uint16_t reflect[4];
    float z;
    if (!board::counts(l,r) || !board::readZ(z)) { ready=false; return; }
    board::reflect(reflect);
    setSnapshot(l,r,(z-bias)*cfg::gyroSign,reflect);
}
} // namespace

void setup() {
    board::outputs();
    Serial.begin(115200);
    sessionTag=get_rand_32()&0x7fffff00u;
    if (cfg::wireless) beginTransport();
    ready=board::initSensors(bias);
    runReady=ready;
    button.reset(millis());
    if (!ready && Serial) Serial.println("Calibration failed. Reset while stationary.");
}

void loop() {
    if (cfg::wireless) {
        snapshot();
        runReady=ready;
        serve();
    }
    const bool enabled=ready && digitalRead(21) && !configChanged &&
        (!cfg::wireless || (!inhibitStart() && dataLog.id==acknowledged)) &&
        (cfg::mode!=cfg::AutoFF || trial<8);
    configChanged=false;
    if (!button.read(millis(),enabled,!digitalRead(20))) return;
    acquire();
    board::stop();
    if (dataLog.fault) ready=false;
    else if (cfg::mode==cfg::AutoFF) ++trial;
    button.reset(millis());
    if (Serial) {
        Serial.printf("fault=%lu miss=%lu exec_us mean=%.2f p95=%lu p99=%lu max=%lu jitter_max=%lu\n",
            (unsigned long)dataLog.fault,(unsigned long)dataLog.miss,timing.mean(),
            (unsigned long)timing.percentile(95),(unsigned long)timing.percentile(99),
            (unsigned long)timing.worst,(unsigned long)timing.jitter);
    }
}
