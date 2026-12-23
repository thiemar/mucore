// Deterministic host test platform controls and in-memory HAL fakes.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "mucore/hal/interfaces.hpp"

namespace mucore::host {

void set_time_us(uint64_t t);
void advance_us(uint64_t dt);
void set_abnormal_reset(bool abnormal);
// Simulate a run of g, released by the tick, that has not finished: periodic
// releases overrun and wake() waits. Clearing it ends the run.
void set_group_busy(unsigned g, bool busy);
void set_auto_run_groups(bool enable);
// Run pending groups with priority < below, most urgent (smallest number)
// first.
void drain_pending_groups(uint8_t below = 255);

// In-memory NOR-flash emulator (0xFF erased, 1->0 programming, optional fault
// injection).
class MemoryFlash : public hal::FlashStorage {
 public:
  MemoryFlash(size_t page_sz, size_t pages)
      : page_size_(page_sz), page_count_(pages), mem_(page_sz * pages, 0xFFU) {}

  size_t page_size() const override { return page_size_; }
  size_t page_count() const override { return page_count_; }

  bool read(size_t page, size_t offset, uint8_t* out, size_t n) const override {
    if (page >= page_count_ || offset > page_size_ || n > page_size_ - offset)
      return false;
    std::memcpy(out, mem_.data() + page * page_size_ + offset, n);
    return true;
  }

  bool erase_page(size_t page) override {
    if (fail_erase || page >= page_count_) return false;
    std::memset(mem_.data() + page * page_size_, 0xFFU, page_size_);
    erase_count++;
    return true;
  }

  bool program(size_t page, size_t offset, const uint8_t* data,
               size_t n) override {
    if (fail_program || page >= page_count_ || offset > page_size_ ||
        n > page_size_ - offset)
      return false;
    uint8_t* dst = mem_.data() + page * page_size_ + offset;
    for (size_t i = 0; i < n; i++) {
      dst[i] = static_cast<uint8_t>(dst[i] & data[i]);
    }
    program_count++;
    return true;
  }

  uint8_t* raw_page(size_t page) { return mem_.data() + page * page_size_; }

  bool fail_erase = false;
  bool fail_program = false;
  uint32_t erase_count = 0;
  uint32_t program_count = 0;

 private:
  size_t page_size_;
  size_t page_count_;
  std::vector<uint8_t> mem_;
};

}  // namespace mucore::host
