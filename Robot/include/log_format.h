#pragma once
#include <cstdint>
#include <cstddef>
#include <type_traits>

namespace ml {
// Protocol 2 appends to the 48-byte v1 sample. The outer frame stays v1.
struct Sample {
    uint32_t us;
    int32_t l,r;
    float yaw,rate,vl,vr;
    int16_t left,right;
    uint16_t reflect[4],exec,late,stale,imuRead;
    int16_t measuredL,measuredR;
    uint8_t segment,motion,phaseFlags,transitionFlags;
};
struct ProgramSample : Sample {
    uint8_t normalized[4];
    int16_t error100,derivative;
    uint8_t mark,pending,confident,reserved;
};
struct Diagnostics {
    uint32_t stage,fault,readyMs,calibrationMs,retries,version;
    float bias,variance,drift;
    uint32_t drops,p999;
};
template<class Row, unsigned Capacity>
struct Log {
    uint32_t id,count,fault,miss,maxExec,maxLate,mode,stride;
    Row rows[Capacity];
    uint32_t bytes() const {return 32+sizeof(Row)*count;}
};
static_assert(sizeof(Sample)==56 && offsetof(Sample,measuredL)==48);
static_assert(sizeof(ProgramSample)==68 && sizeof(Diagnostics)==44);
static_assert(std::is_trivially_copyable<ProgramSample>::value);
static_assert(sizeof(Log<Sample,8000>)==448032 && sizeof(Log<ProgramSample,6000>)==408032);
}
