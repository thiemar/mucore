// Lock-free single-producer, single-consumer ring buffers.
// Safe across NVIC preemption on Cortex-M and across threads on host:
// the producer owns head_, the consumer owns tail_.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace mucore {

template <typename T, size_t Capacity>
class SpscRing {
  static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
                "Capacity must be a power of two >= 2");

 public:
  bool push(const T& item) {
    const size_t h = head_.load(std::memory_order_relaxed);
    const size_t next = (h + 1U) & mask;
    if (next == tail_.load(std::memory_order_acquire)) {
      dropped_.fetch_add(1U, std::memory_order_relaxed);
      return false;
    }
    buf_[h] = item;
    head_.store(next, std::memory_order_release);
    return true;
  }

  bool pop(T& out) {
    const size_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire)) return false;
    out = buf_[t];
    tail_.store((t + 1U) & mask, std::memory_order_release);
    return true;
  }

  // In-place alternatives to push() and pop() for items too big to copy.
  //
  // Producer: reserve() returns the slot that the next item goes into, or
  // nullptr (counted as a drop) if the ring is full. The slot still holds an
  // old item, so set every field, then commit() to queue it. Without a
  // commit() nothing is queued, and the next reserve() returns the same slot.
  T* reserve() {
    const size_t h = head_.load(std::memory_order_relaxed);
    if (((h + 1U) & mask) == tail_.load(std::memory_order_acquire)) {
      dropped_.fetch_add(1U, std::memory_order_relaxed);
      return nullptr;
    }
    return &buf_[h];
  }

  void commit() {
    const size_t h = head_.load(std::memory_order_relaxed);
    head_.store((h + 1U) & mask, std::memory_order_release);
  }

  // Consumer: peek() returns the oldest item, or nullptr if the ring is empty.
  // The item is the consumer's to use and change until it calls consume(),
  // which may only follow a peek() that returned an item.
  T* peek() {
    const size_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire)) return nullptr;
    return &buf_[t];
  }

  void consume() {
    const size_t t = tail_.load(std::memory_order_relaxed);
    tail_.store((t + 1U) & mask, std::memory_order_release);
  }

  size_t size() const {
    return (head_.load(std::memory_order_acquire) -
            tail_.load(std::memory_order_acquire)) &
           mask;
  }

  size_t free() const { return capacity() - size(); }

  bool empty() const {
    return head_.load(std::memory_order_acquire) ==
           tail_.load(std::memory_order_acquire);
  }

  uint32_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

  void clear() {
    tail_.store(head_.load(std::memory_order_acquire),
                std::memory_order_release);
  }

  static constexpr size_t capacity() { return Capacity - 1U; }

 private:
  static constexpr size_t mask = Capacity - 1U;
  T buf_[Capacity]{};
  std::atomic<size_t> head_{0};
  std::atomic<size_t> tail_{0};
  std::atomic<uint32_t> dropped_{0};
};

template <size_t Capacity>
class ByteRing {
  static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
                "Capacity must be a power of two >= 2");

 public:
  bool push(uint8_t b) {
    const size_t h = head_.load(std::memory_order_relaxed);
    const size_t next = (h + 1U) & mask;
    if (next == tail_.load(std::memory_order_acquire)) {
      dropped_bytes_.fetch_add(1U, std::memory_order_relaxed);
      return false;
    }
    buf_[h] = b;
    head_.store(next, std::memory_order_release);
    return true;
  }

  bool pop(uint8_t& out) {
    const size_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire)) return false;
    out = buf_[t];
    tail_.store((t + 1U) & mask, std::memory_order_release);
    return true;
  }

  // Write as many bytes as fit; returns the number of bytes written. A short
  // write counts as one dropped byte, since the caller knows the rest.
  size_t write(const uint8_t* data, size_t n) {
    const size_t h = head_.load(std::memory_order_relaxed);
    const size_t t = tail_.load(std::memory_order_acquire);
    const size_t room = capacity() - ((h - t) & mask);
    if (n > room) {
      dropped_bytes_.fetch_add(1U, std::memory_order_relaxed);
      n = room;
    }
    put(h, data, n);
    return n;
  }

  // Atomic all-or-nothing block write (for framed logs); drops and counts all n
  // bytes if insufficient space remains.
  bool write_all(const uint8_t* data, size_t n) {
    if (n == 0U) return true;
    const size_t h = head_.load(std::memory_order_relaxed);
    const size_t t = tail_.load(std::memory_order_acquire);
    const size_t used_bytes = (h - t) & mask;
    if (n > capacity() - used_bytes) {
      dropped_bytes_.fetch_add(static_cast<uint32_t>(n),
                               std::memory_order_relaxed);
      return false;
    }
    put(h, data, n);
    return true;
  }

  size_t read(uint8_t* out, size_t max) {
    const size_t t = tail_.load(std::memory_order_relaxed);
    const size_t h = head_.load(std::memory_order_acquire);
    const size_t used_bytes = (h - t) & mask;
    const size_t n = max < used_bytes ? max : used_bytes;
    const size_t first = (Capacity - t < n) ? (Capacity - t) : n;
    if (first != 0U) std::memcpy(out, &buf_[t], first);
    if (first < n) std::memcpy(out + first, &buf_[0], n - first);
    tail_.store((t + n) & mask, std::memory_order_release);
    return n;
  }

  // Zero-copy contiguous slice view at the consumer tail; pair with consume().
  size_t peek(const uint8_t** data) const {
    const size_t t = tail_.load(std::memory_order_relaxed);
    const size_t h = head_.load(std::memory_order_acquire);
    if (data != nullptr) *data = &buf_[t];
    return (h >= t) ? (h - t) : (Capacity - t);
  }

  void consume(size_t n) {
    const size_t t = tail_.load(std::memory_order_relaxed);
    tail_.store((t + n) & mask, std::memory_order_release);
  }

  size_t size() const {
    return (head_.load(std::memory_order_acquire) -
            tail_.load(std::memory_order_acquire)) &
           mask;
  }

  size_t used() const { return size(); }

  size_t free() const { return capacity() - size(); }

  bool empty() const {
    return head_.load(std::memory_order_acquire) ==
           tail_.load(std::memory_order_acquire);
  }

  uint32_t dropped_bytes() const {
    return dropped_bytes_.load(std::memory_order_relaxed);
  }

  void clear() {
    tail_.store(head_.load(std::memory_order_acquire),
                std::memory_order_release);
  }

  static constexpr size_t capacity() { return Capacity - 1U; }

 private:
  static constexpr size_t mask = Capacity - 1U;

  // Copy n bytes, which must fit, to the head at h and publish them.
  void put(size_t h, const uint8_t* data, size_t n) {
    const size_t first = (Capacity - h < n) ? (Capacity - h) : n;
    if (first != 0U) std::memcpy(&buf_[h], data, first);
    if (first < n) std::memcpy(&buf_[0], data + first, n - first);
    head_.store((h + n) & mask, std::memory_order_release);
  }

  uint8_t buf_[Capacity]{};
  std::atomic<size_t> head_{0};
  std::atomic<size_t> tail_{0};
  std::atomic<uint32_t> dropped_bytes_{0};
};

}  // namespace mucore
