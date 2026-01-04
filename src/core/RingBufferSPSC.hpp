#pragma once
#include <stdint.h>
#include <stddef.h>

// Single-Producer / Single-Consumer Ringbuffer.
// - push() only used by Producer (LidarRX Task)
// - pop() only used by Consumer (Parser/Compute Task)
//
// Hint: this implementation is "lock-free" for SPSC,
// as long Head is changed only by Producer and Tail only by Consumer.
template <typename T, size_t Capacity>
class RingBufferSPSC {
  static_assert(Capacity >= 2, "Capacity must be >= 2");

public:
  RingBufferSPSC() = default;

  // returns true on success, false if full
  bool push(const T& item) {
    const uint32_t next = inc(head_);
    if (next == tail_) { // full
      overflow_count_++;
      return false;
    }
    data_[head_] = item;
    head_ = next;
    return true;
  }

  // returns true on success, false if empty
  bool pop(T& out) {
    if (tail_ == head_) return false; // empty
    out = data_[tail_];
    tail_ = inc(tail_);
    return true;
  }

  // approximate count (safe enough for telemetry / thresholds)
  size_t size() const {
    const uint32_t h = head_;
    const uint32_t t = tail_;
    if (h >= t) return (h - t);
    return (Capacity - (t - h));
  }

  size_t capacity() const { return Capacity - 1; } // effective capacity
  uint32_t overflowCount() const { return overflow_count_; }

  void clear() {
    head_ = 0;
    tail_ = 0;
    overflow_count_ = 0;
  }

private:
  static constexpr uint32_t inc(uint32_t v) { return (v + 1) % Capacity; }
  volatile uint32_t head_ = 0; // producer writes
  volatile uint32_t tail_ = 0; // consumer writes
  volatile uint32_t overflow_count_ = 0;

  T data_[Capacity];
};
