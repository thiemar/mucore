// Generic power-fail-safe ping-pong flash store for versioned, CRC-32-protected
// records.
//
// Record type T must be trivially copyable and provide:
//   uint32_t seq;
//   static T defaults();
//   bool valid() const;
//   void clamp();
//   void update_crc();
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "mucore/hal/interfaces.hpp"

namespace mucore::flash_store {

template <typename T>
bool load(const hal::FlashStorage& flash, T& out) {
  static_assert(std::is_trivially_copyable_v<T>,
                "flash_store record must be trivially copyable");

  T best{};
  bool found = false;
  const size_t pages = flash.page_count();
  for (size_t p = 0; p < pages; p++) {
    T candidate{};
    if (!flash.read(p, 0, reinterpret_cast<uint8_t*>(&candidate),
                    sizeof(candidate)))
      continue;
    if (!candidate.valid()) continue;
    if (!found || static_cast<int32_t>(candidate.seq - best.seq) > 0) {
      best = candidate;
      found = true;
    }
  }
  if (!found) {
    out = T::defaults();
    return false;
  }
  best.clamp();
  best.update_crc();
  out = best;
  return true;
}

template <typename T>
bool save(hal::FlashStorage& flash, T& record) {
  static_assert(std::is_trivially_copyable_v<T>,
                "flash_store record must be trivially copyable");

  const size_t pages = flash.page_count();
  if (pages == 0 || flash.page_size() < sizeof(T)) return false;

  size_t target_page = 0;
  uint32_t best_seq = 0;
  bool found = false;
  for (size_t p = 0; p < pages; p++) {
    T candidate{};
    // This could be the newest record, which must not be erased first.
    if (!flash.read(p, 0, reinterpret_cast<uint8_t*>(&candidate),
                    sizeof(candidate)))
      return false;
    if (!candidate.valid()) continue;
    if (!found || static_cast<int32_t>(candidate.seq - best_seq) > 0) {
      best_seq = candidate.seq;
      target_page = (p + 1U) % pages;
      found = true;
    }
  }

  record.clamp();
  record.seq = found ? (best_seq + 1U) : 1U;
  record.update_crc();

  if (!flash.erase_page(target_page)) return false;
  if (!flash.program(target_page, 0, reinterpret_cast<const uint8_t*>(&record),
                     sizeof(record))) {
    return false;
  }

  T verify{};
  if (!flash.read(target_page, 0, reinterpret_cast<uint8_t*>(&verify),
                  sizeof(verify)))
    return false;
  return std::memcmp(&verify, &record, sizeof(record)) == 0;
}

// Erase every page and reset `record` to its defaults. Pages go oldest first
// and the newest record last, so that a power loss or an erase failure part way
// through leaves the current settings in force instead of bringing back older
// ones. On failure `record` is unchanged, matching the flash.
template <typename T>
bool erase(hal::FlashStorage& flash, T& record) {
  static_assert(std::is_trivially_copyable_v<T>,
                "flash_store record must be trivially copyable");

  const size_t pages = flash.page_count();
  size_t newest = 0;
  uint32_t best_seq = 0;
  bool found = false;
  for (size_t p = 0; p < pages; p++) {
    T candidate{};
    // As in save().
    if (!flash.read(p, 0, reinterpret_cast<uint8_t*>(&candidate),
                    sizeof(candidate)))
      return false;
    if (!candidate.valid()) continue;
    if (!found || static_cast<int32_t>(candidate.seq - best_seq) > 0) {
      best_seq = candidate.seq;
      newest = p;
      found = true;
    }
  }
  for (size_t i = 1; i <= pages; i++) {
    if (!flash.erase_page((newest + i) % pages)) return false;
  }
  record = T::defaults();
  return true;
}

}  // namespace mucore::flash_store
