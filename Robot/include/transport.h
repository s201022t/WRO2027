#pragma once
#include <Arduino.h>
#include <LittleFS.h>
#include <PicoOTA.h>
#include <Ed25519.h>
#include <SHA256.h>
#include <pico/rand.h>
#include <pico/unique_id.h>
#include "settings.h"
#include "protocol.h"
#include "log_format.h"
#include "pipeline.h"

#if __has_include("device_key.h")
#include "device_key.h"
constexpr bool keyed=true;
#else
constexpr uint8_t deviceKey[32]={};
constexpr bool keyed=false;
#endif

using Row=std::conditional_t<cfg::mode==cfg::Program,ml::ProgramSample,ml::Sample>;
constexpr unsigned rowCapacity=(cfg::ticks+cfg::stride-1)/cfg::stride;
using Run=ml::Log<Row,rowCapacity>;
static ml::Diagnostics diagnostics{};
static Run dataLog;
static uint32_t acknowledged=0;
static ml::StoppedSettings<ml::Settings> settingsBank(cfg::c);
static cfg::Mode selectedMode=cfg::mode;
static float selectedDistance=cfg::distance,selectedTurn=cfg::turn,selectedDuration=cfg::duration;
static uint64_t runStartUs=0;
static bool runReady=false,configChanged=false;
#define BUILD_STR2(v) #v
#define BUILD_STR(v) BUILD_STR2(v)

namespace linkio {
using namespace wire;
// Preserve the NUL-terminated uploader ID. Include comparison metadata in the
// same object consumed by origin() so it survives linker garbage collection.
constexpr char identity[]="WRO2350:" BUILD_STR(MOTION_BUILD) "\0"
#ifdef MOTION_SINGLE_CORE
    "single:"
#else
    "dual:"
#endif
    BUILD_STR(MOTION_SOURCE);
static_assert(sizeof(BUILD_STR(MOTION_BUILD))==17 && sizeof(BUILD_STR(MOTION_SOURCE))==17);
static bool mounted=false, updating=false, rebootPending=false, failed=false;
static uint32_t lastActivity=0, imageSize=0, offset=0;
static uint8_t digest[32], nonce[16], board[8], sample[24]{}, boot[8];
static uint32_t logCrc=0;
static File image;
static Packet request,response,previous;
static bool cached=false;
inline void randomize() {
    for (int i=0;i<16;i+=4) put32(nonce+i,get_rand_32());
}
inline bool pending() {return dataLog.id!=acknowledged;}
inline bool allowed(const ml::Settings& s) {
    return cfg::mode==cfg::Track && ml::validSettings(s) && s.cap==cfg::c.cap &&
           s.mmTol==cfg::c.mmTol && s.degTol==cfg::c.degTol &&
           s.speedTol==cfg::c.speedTol && s.rateTol==cfg::c.rateTol &&
           s.mmL==cfg::c.mmL && s.mmR==cfg::c.mmR && s.track==cfg::c.track &&
           (selectedMode!=cfg::Track || ml::validTrack(s,selectedDistance,selectedTurn,selectedDuration));
}
// Only persist a setting after a successful, full trial with these exact coefficients.
struct Slot { uint32_t generation, origin; ml::Settings c; uint32_t checksum; };
static Slot latest{}, prior{};
static bool proved=false;
inline uint32_t origin() {
    return crc(reinterpret_cast<const uint8_t*>(identity),sizeof(identity));
}
inline bool readSlot(const char* name, Slot& x, bool* foreign=nullptr) {
    File f=LittleFS.open(name,"r");
    if (!f || f.size()!=sizeof x || f.read(reinterpret_cast<uint8_t*>(&x),sizeof x)!=sizeof x ||
        !x.generation || crc(reinterpret_cast<uint8_t*>(&x),offsetof(Slot,checksum))!=x.checksum)
        return false;
    if (x.origin!=origin()) {
        if (foreign) *foreign=true;
        return false;
    }
    return allowed(x.c);
}
inline bool persist() {
    Slot x{latest.generation+1,origin(),settingsBank.read(),0},check{};
    if (!x.generation) return false;
    x.checksum=crc(reinterpret_cast<uint8_t*>(&x),offsetof(Slot,checksum));
    const char* name=x.generation%2?"/cfg1":"/cfg0";
    File f=LittleFS.open(name,"w");
    if (!f || f.write(reinterpret_cast<uint8_t*>(&x),sizeof x)!=sizeof x) return false;
    f.close();
    if (!readSlot(name,check) || memcmp(&check,&x,sizeof x)!=0) return false;
    prior=latest;
    latest=x;
    return true;
}
inline void stopUpdate() {
    image.close();
    updating=false;
    offset=imageSize=0;
    configChanged=true;
}
inline Error startUpdate(const uint8_t* hash, uint32_t n) {
    if (!mounted || n<4096 || n>900*1024) return Storage;
    if (updating && imageSize==n && !memcmp(hash,digest,32)) return Ok;
    stopUpdate();
    image=LittleFS.open("firmware.bin","w");
    if (!image) return Storage;
    updating=true;
    imageSize=n;
    memcpy(digest,hash,32);
    return Ok;
}
inline Error finishUpdate() {
    if (!updating || offset!=imageSize) return Stale;
    image.close();
    File f=LittleFS.open("firmware.bin","r");
    if (!f || f.size()!=imageSize) {stopUpdate();return Storage;}
    SHA256 sha;
    uint8_t buf[512], sum[32];
    uint32_t remain=imageSize;
    while (remain) {
        size_t n=remain>sizeof buf?sizeof buf:remain;
        if (f.read(buf,n)!=n) {stopUpdate();return Storage;}
        sha.update(buf,n);
        remain-=n;
    }
    f.close();
    sha.finalize(sum,32);
    if (memcmp(digest,sum,32)!=0) {stopUpdate();return Corrupt;}
    picoOTA.begin();
    if (!picoOTA.addFile("firmware.bin") || !picoOTA.commit()) {
        failed=true; // Never arm after a potentially partial commit.
        return Storage;
    }
    rebootPending=true;
    return Ok;
}
// Sign the target board, a single-use challenge, command, argument and body.
// OtaStart authenticates the SHA-256 of the *entire* image before staging.
inline bool authorize(Packet& q, size_t& n) {
    if (!keyed || n<64) return false;
    n-=64;
    uint8_t msg[limit+32];
    memcpy(msg,board,8);
    memcpy(msg+8,nonce,16);
    msg[24]=q.op();
    put32(msg+25,q.arg());
    memcpy(msg+29,q.body(),n);
    bool ok=Ed25519::verify(q.body()+n,deviceKey,msg,29+n);
    if (ok) randomize();
    return ok;
}

inline Error dispatch(Packet& q, uint8_t* out, size_t& len) {
    const auto& activeSettings=settingsBank.read();
    const auto op=q.op();
    const auto arg=q.arg();
    size_t n=q.size();
    auto p=q.body();
    if (op==Info) {
        uint32_t flags=(runReady?1:0)|(mounted?2:0)|(keyed?4:0)|(updating?8:0)|
                       (proved?16:0)|(failed?32:0)|(cfg::enable?64:0);
        uint32_t header[]={2,cfg::mode,flags,pending()?dataLog.id:0u,
            pending()?dataLog.bytes():0u,MOTION_BAUD,selectedMode,offset};
        float plan[]={selectedDistance,selectedTurn,selectedDuration};
        uint64_t age=pending() && runStartUs?time_us_64()-runStartUs:0;
        memcpy(out,header,32);memcpy(out+32,plan,12);memcpy(out+44,&age,8);
        memcpy(out+52,identity+8,16);memcpy(out+68,nonce,16);memcpy(out+84,board,8);
        memcpy(out+92,boot,8);
        put32(out+100,latest.generation);
        const auto& stored=latest.generation?latest.c:cfg::c;
        put32(out+104,crc(reinterpret_cast<const uint8_t*>(&stored),sizeof stored));
        put32(out+108,pending()?logCrc:0);
        put32(out+112,acknowledged);
        len=116;
        return Ok;
    }
    if (op==Diagnostics) {memcpy(out,&diagnostics,sizeof diagnostics);len=sizeof diagnostics;return Ok;}
    if (op==Snapshot) {memcpy(out,sample,sizeof sample);len=sizeof sample;return Ok;}
    if (op==Read) {memcpy(out,&activeSettings,sizeof activeSettings);len=sizeof activeSettings;return Ok;}
    if (op==Block) {
        uint32_t total=dataLog.bytes();
        if (!pending() || n!=4 || get32(p)!=dataLog.id || arg>=total || arg%512) return Stale;
        len=total-arg>limit?limit:total-arg;
        memcpy(out,reinterpret_cast<uint8_t*>(&dataLog)+arg,len);
        return Ok;
    }
    if (op==Ack) {
        if (keyed && !authorize(q,n)) return Denied;
        if (n || dataLog.id!=arg || !arg) return Stale;
        if (!pending()) return Ok;
        acknowledged=arg;
        proved=dataLog.mode==cfg::Track && !dataLog.fault && !dataLog.miss && dataLog.count>0;
        return Ok;
    }
    if (pending() || failed || !runReady) return Locked;
    if (!authorize(q,n)) return Denied;
    if (op==OtaData) {
        if (!updating || !n || arg!=offset || n>imageSize-offset) return Stale;
        if (image.write(p,n)!=n) {stopUpdate();return Storage;}
        offset+=n;lastActivity=millis();
        put32(out,offset);len=4;
        return Ok;
    }
    configChanged=true;
    lastActivity=millis();
    if (op==OtaStart && n==32) {
        auto err=startUpdate(p,arg);
        put32(out,offset);len=4;
        return err;
    }
    if (op==OtaAbort && !n) {stopUpdate();return Ok;}
    if (op==OtaEnd && !n) return finishUpdate();
    if (updating || cfg::mode!=cfg::Track) return Locked;
    if (op==Plan && n==12 && (arg==cfg::Track || arg==cfg::Passive)) {
        float v[3];memcpy(v,p,sizeof v);
        if (arg==cfg::Track && !ml::validTrack(activeSettings,v[0],v[1],v[2])) return Invalid;
        selectedMode=cfg::Mode(arg);
        selectedDistance=arg?v[0]:0;selectedTurn=arg?v[1]:0;selectedDuration=arg?v[2]:1;
        proved=false;
        return Ok;
    }
    if (op==Save && !n) {
        if (!proved || !mounted || !allowed(activeSettings)) return Locked;
        if (!persist()) return Storage;
        proved=false;
        return Ok;
    }
    ml::Settings s=cfg::c;
    if (op==Set && n==sizeof s) memcpy(&s,p,sizeof s);
    else if (op==Undo && !n) {
        if (latest.generation && memcmp(&latest.c,&activeSettings,sizeof s)) s=latest.c;
        else if (prior.generation) s=prior.c;
    } else if (op!=Defaults || n) return Invalid;
    if (!allowed(s)) return Invalid;
    settingsBank.publish(s);
    proved=false;
    return Ok;
}
} // namespace linkio

inline void setSnapshot(uint32_t l,uint32_t r,float rate,const uint16_t* reflect) {
    auto p=linkio::sample;
    wire::put32(p,micros());
    wire::put32(p+4,l);wire::put32(p+8,r);
    memcpy(p+12,&rate,4);memcpy(p+16,reflect,8);
}
inline bool inhibitStart() {
    return linkio::updating || linkio::failed || linkio::rebootPending || linkio::pending();
}
inline void beginTransport() {
    using namespace linkio;
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    memcpy(linkio::board,id.id,8);randomize();
    put32(boot,get_rand_32());put32(boot+4,get_rand_32());
    uint8_t any=0,all=255;
    for (auto b:linkio::board) {any|=b;all&=b;}
    if (!any || all==255) failed=true;
    Serial2.setTX(4);Serial2.setRX(5);Serial2.setFIFOSize(1024);Serial2.begin(MOTION_BAUD);
    // Do not format existing filesystems on mount failures.
    LittleFS.setConfig(LittleFSConfig(false));
    mounted=LittleFS.begin();
    if (!mounted && keyed) {
        extern uint8_t _FS_start, _FS_end;
        auto first=reinterpret_cast<uintptr_t>(&_FS_start);
        auto end=reinterpret_cast<uintptr_t>(&_FS_end);
        bool blank=end>first;
        for (auto a=first;blank && a<end;++a) blank=(*reinterpret_cast<const uint8_t*>(a)==255);
        if (blank) mounted=LittleFS.format() && LittleFS.begin();
    }
    if (cfg::mode!=cfg::Passive && !keyed) failed=true;
    if (cfg::mode==cfg::Track && !mounted) failed=true;
    if (mounted && keyed && cfg::mode==cfg::Track) {
        bool corrupt=false;
        for (auto name:{"/cfg0","/cfg1"}) {
            if (!LittleFS.exists(name)) continue;
            Slot s{};
            bool foreign=false;
            // A verified slot for a different firmware is never imported.
            // After OTA the new build's locally approved baseline applies.
            if (!readSlot(name,s,&foreign)) {corrupt|=!foreign;continue;}
            if (s.generation>latest.generation) {prior=latest;latest=s;} else prior=s;
        }
        if (latest.generation) settingsBank.publish(latest.c);
        else if (corrupt) failed=true;
    }
}
inline void serve() {
    using namespace linkio;
    static uint32_t lastByte=0;
    if (updating && millis()-lastActivity>30000 && !failed) stopUpdate();
    for (unsigned i=0;i<128 && Serial2.available();i++) {
        if (millis()-lastByte>500) request.count=0;
        lastByte=millis();
        if (!request.feed(Serial2.read())) continue;
        const size_t bytes=request.size()+wire::overhead;
        if (!cached || previous.count!=bytes || memcmp(request.data,previous.data,bytes)) {
            uint8_t out[wire::limit];size_t n=0;
            auto code=dispatch(request,out,n);
            response.build(request.op()|128,request.seq(),code,out,n);
            memcpy(previous.data,request.data,bytes);
            previous.count=bytes;
            cached=request.op()!=wire::Info && request.op()!=wire::Snapshot &&
                   request.op()!=wire::Diagnostics;
        }
        Serial2.write(response.data,response.count);
        if (rebootPending) {Serial2.flush();delay(300);rp2040.reboot();}
        break;
    }
}
