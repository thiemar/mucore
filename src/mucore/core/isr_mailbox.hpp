// Single-slot mailbox from an interrupt to code that it can preempt, for values
// too wide to load or store in one access (e.g. 64-bit timestamps). A newer
// value replaces one that has not been taken.
#pragma once

#include <atomic>

namespace mucore {

template <typename T>
class IsrMailbox {
 public:
  // Interrupt side. Only one context may post, and take() must not preempt it.
  void post(const T& value) {
    value_ = value;
    std::atomic_thread_fence(std::memory_order_release);
    full_.store(true, std::memory_order_relaxed);
  }

  // Take the newest value. If the interrupt posts halfway through the copy, the
  // flag is set again and the copy is repeated, so `out` is never a mixture.
  bool take(T& out) {
    if (!full_.load(std::memory_order_relaxed)) return false;
    do {
      full_.store(false, std::memory_order_relaxed);
      std::atomic_thread_fence(std::memory_order_seq_cst);
      out = value_;
      std::atomic_thread_fence(std::memory_order_seq_cst);
    } while (full_.load(std::memory_order_relaxed));
    return true;
  }

  void clear() { full_.store(false, std::memory_order_relaxed); }

 private:
  T value_{};
  std::atomic<bool> full_{false};
};

}  // namespace mucore
