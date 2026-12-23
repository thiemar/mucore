// 64-bit extension of a free-running 32-bit hardware counter.
//
// The state is one word: the number of half-wraps (2^31 counts) seen so far,
// whose lowest bit must equal the counter's top bit. A reader that finds them
// different has seen a half-wrap that is not counted yet, and adds it. There is
// no moment at which the state is inconsistent, so any context may read it,
// including one that preempts track().
#pragma once

#include <atomic>
#include <cstdint>

namespace mucore::stm32_common {

class WideClock {
 public:
  // Count half-wraps. Call at least once per 2^31 counts (35 minutes at 1 MHz),
  // from one context.
  void track(uint32_t count) {
    const uint32_t halves = halves_.load(std::memory_order_relaxed);
    if ((halves & 1U) != (count >> 31)) {
      halves_.store(halves + 1U, std::memory_order_release);
    }
  }

  // `read_count` must sample the hardware counter when it is called: the state
  // has to be loaded first.
  template <typename ReadCount>
  uint64_t now(ReadCount&& read_count) const {
    uint32_t halves = halves_.load(std::memory_order_acquire);
    const uint32_t count = read_count();
    if ((halves & 1U) != (count >> 31)) halves++;
    return (static_cast<uint64_t>(halves >> 1) << 32) | count;
  }

 private:
  std::atomic<uint32_t> halves_{0};
};

}  // namespace mucore::stm32_common
