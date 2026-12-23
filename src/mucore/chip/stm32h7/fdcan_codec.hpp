// FDCAN message RAM formats and receive-time bookkeeping (RM0433 and RM0468,
// FDCAN message RAM), kept free of register access so that they can be tested
// on the host.
#pragma once

#include <cstddef>
#include <cstdint>

#include "mucore/hal/interfaces.hpp"

namespace mucore::stm32h7::fdcan {

// An 11-bit filter element that accepts every standard frame into RX FIFO 0
// (SFT = classic mask, SFEC = FIFO 0, ID and mask zero), or a disabled one.
constexpr uint32_t standard_filter(bool accept_all) {
  return accept_all ? (2U << 30) | (1U << 27) : 0U;
}

struct ExtendedFilter {
  uint32_t f0;  // EFEC, EFID1
  uint32_t f1;  // EFT, EFID2
};

// Match frames with (id & mask) == (filter.id & mask) into RX FIFO 0. Both of
// hal::CanFilter's FIFOs go there: it is deeper than bxCAN's two together.
constexpr ExtendedFilter extended_filter(const hal::CanFilter& filter) {
  constexpr uint32_t store_in_fifo0 = 1U << 29;
  constexpr uint32_t classic_mask = 2U << 30;
  return {store_in_fifo0 | (filter.id & 0x1FFFFFFFU),
          classic_mask | (filter.mask & 0x1FFFFFFFU)};
}

inline constexpr ExtendedFilter disabled_filter{0U, 0U};

// Arrival times for the frames in a hardware FIFO of N elements. The hardware
// fills it in order and the reader empties it in order, so it is enough to
// remember how many of the waiting frames already have a time.
template <uint32_t N>
class FifoStamps {
 public:
  void reset() { stamped_ = 0U; }

  // Give `now` to every waiting frame that has no time yet. `get` is the index
  // of the oldest frame and `fill` the number waiting.
  void stamp(uint32_t get, uint32_t fill, uint32_t now) {
    for (; stamped_ < fill; stamped_++) times_[(get + stamped_) % N] = now;
  }

  // The time of the oldest frame, which the reader is about to release. Call
  // stamp() first.
  uint32_t take(uint32_t get) {
    stamped_--;
    return times_[get % N];
  }

 private:
  uint32_t times_[N]{};
  uint32_t stamped_ = 0;
};

// Extend the low 32 bits of an earlier time to 64 bits.
constexpr uint64_t extend_time(uint64_t now, uint32_t earlier) {
  return now - static_cast<uint32_t>(static_cast<uint32_t>(now) - earlier);
}

}  // namespace mucore::stm32h7::fdcan
