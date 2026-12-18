#pragma once
#include <atomic>
#include <cstdint>

namespace ml {
// One writer per index. The consumer must finish copying before it releases a
// slot. Unsigned distance remains correct through wrap for power-of-two N.
template<class T, uint32_t N>
class Spsc {
    static_assert(N>1 && !(N&(N-1)));
    std::atomic<uint32_t> head{0},tail{0};
    T entries[N]{};
public:
    uint32_t dropped=0; // producer only until hand-off
    bool push(const T& value) {
        auto h=head.load(std::memory_order_relaxed);
        if (h-tail.load(std::memory_order_acquire)>=N) { ++dropped; return false; }
        entries[h&(N-1)]=value;
        head.store(h+1,std::memory_order_release);
        return true;
    }
    bool pop(T& value) {
        auto t=tail.load(std::memory_order_relaxed);
        if (t==head.load(std::memory_order_acquire)) return false;
        value=entries[t&(N-1)];
        tail.store(t+1,std::memory_order_release);
        return true;
    }
};
}
