// Byte FIFO that hands out contiguous chunks, for DMA transmission.
// One producer (write) and one consumer (chunk, consume), possibly in
// different contexts. N must be a power of two.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace mc {

template <std::size_t N>
class ByteQueue {
    static_assert(N > 0 && (N & (N - 1)) == 0, "N must be a power of two");

public:
    std::size_t size() const {
        return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire);
    }
    std::size_t space() const { return N - size(); }

    // Producer: appends up to len bytes; returns how many were taken.
    std::size_t write(const void* data, std::size_t len) {
        const auto* p = static_cast<const std::uint8_t*>(data);
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t room = N - (head - tail_.load(std::memory_order_acquire));
        const std::size_t n = len < room ? len : room;
        for (std::size_t i = 0; i < n; ++i) buf_[(head + i) % N] = p[i];
        head_.store(head + n, std::memory_order_release);
        return n;
    }

    // Consumer: longest run of queued bytes that is contiguous in memory.
    const std::uint8_t* chunk(std::size_t& len) const {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        const std::size_t queued = head_.load(std::memory_order_acquire) - tail;
        const std::size_t start = tail % N;
        const std::size_t to_end = N - start;
        len = queued < to_end ? queued : to_end;
        return &buf_[start];
    }

    // Consumer: releases n bytes returned by chunk().
    void consume(std::size_t n) { tail_.store(tail_.load(std::memory_order_relaxed) + n, std::memory_order_release); }

private:
    std::array<std::uint8_t, N> buf_{};
    std::atomic<std::size_t> head_{0};
    std::atomic<std::size_t> tail_{0};
};

}  // namespace mc
