#pragma once

#include "d2/core.hpp"
#include "d2/policy_types.hpp"

#include <array>
#include <atomic>
#include <cstddef>

namespace d2 {

template<class T,std::size_t Capacity=4>
class SpscQueue {
public:
    bool push(const T& value) {
        const auto write=write_.load(std::memory_order_relaxed);
        const auto read=read_.load(std::memory_order_acquire);
        if(write-read>=Capacity) return false;
        slots_[write%Capacity]=value;
        write_.store(write+1,std::memory_order_release);
        return true;
    }

    bool pop_latest(T& value) {
        const auto write=write_.load(std::memory_order_acquire);
        const auto read=read_.load(std::memory_order_relaxed);
        if(write==read) return false;
        value=slots_[(write-1)%Capacity];
        read_.store(write,std::memory_order_release);
        return true;
    }

    bool pop(T& value) {
        const auto read=read_.load(std::memory_order_relaxed);
        if(read==write_.load(std::memory_order_acquire))return false;
        value=slots_[read%Capacity];
        read_.store(read+1,std::memory_order_release);return true;
    }

    void clear() { read_.store(write_.load(std::memory_order_acquire),std::memory_order_release); }

private:
    std::array<T,Capacity> slots_{};
    std::atomic<std::size_t> write_{0},read_{0};
};

struct PolicyInputPacket {
    PolicyInput input{};
    uint64_t epoch=0,sequence=0;
    int64_t observed_ns=0;
};

struct PolicyActionPacket {
    std::array<float,N> action{};
    uint64_t epoch=0,sequence=0;
    int64_t observed_ns=0,produced_ns=0,inference_ns=0;
};

} // namespace d2
