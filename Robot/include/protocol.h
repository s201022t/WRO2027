#pragma once
#include <cstdint>
#include <cstring>
#include <cstddef>

namespace wire {
enum Op : uint8_t { Info=1, Block, Ack, Read, Set, Save, Undo, Defaults, Plan,
                    OtaStart, OtaData, OtaEnd, OtaAbort, Snapshot, Diagnostics };
enum Error : uint32_t { Ok, Invalid, Locked, Stale, Storage, Denied, Corrupt };
constexpr size_t limit = 512;
constexpr size_t prefix = 14;
constexpr size_t overhead = prefix + 4;

inline uint32_t crc(const uint8_t *p, size_t n) {
    uint32_t c = ~0u;
    while (n--) {
        c ^= *p++;
        for (unsigned j=0; j<8; ++j) c = (c>>1) ^ ((0u-(c&1)) & 0xedb88320u);
    }
    return ~c;
}
inline uint32_t get32(const uint8_t *p) {uint32_t x; std::memcpy(&x,p,4); return x;}
inline void put32(uint8_t *p,uint32_t x) {std::memcpy(p,&x,4);}

struct Packet {
    uint8_t data[limit + overhead]{};
    size_t count = 0;
    uint8_t op() const { return data[3]; }
    uint32_t seq() const { return get32(data+4); }
    uint32_t arg() const { return get32(data+8); }
    size_t size() const { return data[12] + 256u*data[13]; }
    uint8_t* body() { return data + prefix; }
    void build(uint8_t op, uint32_t seq, uint32_t arg, const void* payload=nullptr, size_t len=0) {
        count = 0;
        if (len>limit || (len && !payload)) return;
        data[0]=0xac; data[1]=0x5a; data[2]=1; data[3]=op;
        put32(data+4,seq); put32(data+8,arg);
        data[12]=uint8_t(len); data[13]=uint8_t(len>>8);
        if (len) std::memcpy(body(),payload,len);
        put32(body()+len,crc(data,prefix+len));
        count=overhead+len;
    }
    // A partial frame is discarded after an idle gap by the UART caller.
    bool feed(uint8_t b) {
        if (count>=sizeof data || (count==1 && b!=0x5a) || (count==2 && b!=1)) count=0;
        if (!count && b!=0xac) return false;
        data[count++]=b;
        if (count<prefix) return false;
        if (size()>limit) { count=0; return false; }
        if (count!=overhead+size()) return false;
        bool ok=get32(body()+size())==crc(data,prefix+size());
        count=0;
        return ok;
    }
};
}
