#pragma once
#include "control.h"
#include "line.h"
#include "estimation.h"

namespace cfg {
enum Mode { Passive, Ramp, Step, Track, AutoFF, Program };
constexpr Mode mode=Passive;
constexpr bool enable=false;               // Explicit local commissioning switch
constexpr bool wireless=true;              // false in competition
constexpr bool powerVerified=false;        // manual, ADC3 is already occupied by S0
constexpr bool adcDma=true;                // compare with sequential reads on the bench
constexpr unsigned startPin=20, stopPin=21;
constexpr bool servoPowerVerified=false;    // Only after external power and pulse tests
constexpr int wheel=0;                     // 0 left, 1 right, 2 both
constexpr float signedDuty=0;              // Identification only
constexpr int motorL=1, motorR=1, gyroSign=-1;
constexpr float distance=0, turn=0, duration=1;
constexpr ml::Estimate estimator=ml::Estimate::Window;
constexpr ml::Settings c{
    0,0,170,                               // Measure signed mm/count and track
    {0,0,0,0,0},{0,0,0,0,0},               // kS, kV, kA, kP, kI
    0,0,0,0,                               // position, yaw, rate, cap
    1,.3f,10,3                             // Provisional settling thresholds
};
constexpr ml::LineSetup line{};            // White, black, y, ahead, kp, kd, mode

constexpr unsigned ticks=mode==Program ? 120000 : mode==Track ? 8000 :
                         mode==AutoFF ? 2000 : 6000;
constexpr unsigned stride=mode==Program?20:1;
static_assert(stride>0 && ticks>0 && ticks<=120000 && (ticks+stride-1)/stride<=8000);
static_assert(mode==Passive || enable, "Commission hardware before enabling output");
static_assert(mode==Passive || powerVerified, "Verify power, motor rating and stop switches first");
static_assert(wireless || mode==Program || mode==Passive, "Training needs acknowledged logs");
static_assert(mode==Passive || mode==Program || (stride==1 && duration>=.2f &&
              duration<=5.2f && ticks>=duration*1000+800));
static_assert(mode!=AutoFF || (wheel==2 && signedDuty>0 && duration<=1.2f));
static_assert(mode==Passive || mode==Track || mode==Program ||
              (wheel>=0 && wheel<=2 && signedDuty!=0 && signedDuty>=-.20f && signedDuty<=.20f));
static_assert((mode!=Track && mode!=Program) || (c.cap>0 && c.cap<=.30f &&
              c.mmL!=0 && c.mmR!=0 && c.track>0));
static_assert(motorL*motorL==1 && motorR*motorR==1 && gyroSign*gyroSign==1);
} // namespace cfg
