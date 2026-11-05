#pragma once
#include <array>
#include <atomic>

namespace d2 {
// SPSC triple buffer. The reader and writer always own different slots.
// Publishing never drops a new value when the consumer is delayed.
template<class T> class Latest {
    std::array<T,3> slots_{};
    std::atomic<unsigned> middle_{1};
    unsigned back_=2,front_=0;
public:
    void put(const T& value) noexcept {
        slots_[back_]=value;
        back_=middle_.exchange(back_|4u,std::memory_order_acq_rel)&3u;
    }
    bool get(T& value) noexcept {
        if(!(middle_.load(std::memory_order_acquire)&4u))return false;
        front_=middle_.exchange(front_,std::memory_order_acq_rel)&3u;
        value=slots_[front_];return true;
    }
};
} // namespace d2
