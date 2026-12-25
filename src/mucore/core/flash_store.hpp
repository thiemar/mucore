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

namespace detail {

// Read page p into `out`, which may not be a valid record.
template <typename T>
bool read_page(const hal::FlashStorage& flash, size_t p, T& out) {
  static_assert(std::is_trivially_copyable_v<T>,
                "flash_store record must be trivially copyable");
  return flash.read(p, 0, reinterpret_cast<uint8_t*>(&out), sizeof(T));
}

struct Newest {
  bool found = false;
  // Every page could be read. If not, there may be a newer record, which
  // save() and erase() must not erase first.
  bool complete = true;
  size_t page = 0;
  uint32_t seq = 0;
};

// Find the newest valid record, using `scratch` to read into.
template <typename T>
Newest find_newest(const hal::FlashStorage& flash, T& scratch) {
  Newest best;
  const size_t pages = flash.page_count();
  for (size_t p = 0; p < pages; p++) {
    if (!read_page(flash, p, scratch)) {
      best.complete = false;
      continue;
    }
    if (!scratch.valid()) continue;
    const uint32_t seq = scratch.seq;
    if (!best.found || static_cast<int32_t>(seq - best.seq) > 0) {
      best.found = true;
      best.page = p;
      best.seq = seq;
    }
  }
  return best;
}

// Compare page p with n bytes in RAM, in small pieces to save stack.
inline bool holds(const hal::FlashStorage& flash, size_t p, const void* data,
                  size_t n) {
  const auto* want = static_cast<const uint8_t*>(data);
  uint32_t chunk[8];
  for (size_t at = 0; at < n; at += sizeof(chunk)) {
    const size_t len = n - at < sizeof(chunk) ? n - at : sizeof(chunk);
    if (!flash.read(p, at, reinterpret_cast<uint8_t*>(chunk), len) ||
        std::memcmp(chunk, want + at, len) != 0) {
      return false;
    }
  }
  return true;
}

}  // namespace detail

// Load the newest valid record into `out`, or the defaults if there is none.
// `out` also serves as the read buffer: no copy of the record goes on the
// stack.
template <typename T>
bool load(const hal::FlashStorage& flash, T& out) {
  const detail::Newest newest = detail::find_newest(flash, out);
  if (!newest.found || !detail::read_page(flash, newest.page, out) ||
      !out.valid()) {
    out = T::defaults();
    return false;
  }
  out.clamp();
  out.update_crc();
  return true;
}

// Write `record` to the page after the newest one. Does nothing, and leaves
// record.seq at its stored value, if the newest page already holds exactly
// these settings: that saves an erase cycle and the time it takes.
template <typename T>
bool save(hal::FlashStorage& flash, T& record) {
  const size_t pages = flash.page_count();
  if (pages == 0 || flash.page_size() < sizeof(T)) return false;

  detail::Newest newest;
  {
    T scratch{};
    newest = detail::find_newest(flash, scratch);
  }
  if (!newest.complete) return false;

  record.clamp();
  if (newest.found) {
    record.seq = newest.seq;
    record.update_crc();
    if (detail::holds(flash, newest.page, &record, sizeof(record))) return true;
  }
  const size_t target = newest.found ? (newest.page + 1U) % pages : 0U;
  record.seq = newest.found ? newest.seq + 1U : 1U;
  record.update_crc();

  return flash.erase_page(target) &&
         flash.program(target, 0, reinterpret_cast<const uint8_t*>(&record),
                       sizeof(record)) &&
         detail::holds(flash, target, &record, sizeof(record));
}

// Erase every page and reset `record` to its defaults. Pages go oldest first
// and the newest record last, so that a power loss or an erase failure part way
// through leaves the current settings in force instead of bringing back older
// ones. On failure `record` is unchanged, matching the flash.
template <typename T>
bool erase(hal::FlashStorage& flash, T& record) {
  detail::Newest newest;
  {
    T scratch{};
    newest = detail::find_newest(flash, scratch);
  }
  if (!newest.complete) return false;
  const size_t pages = flash.page_count();
  for (size_t i = 1; i <= pages; i++) {
    if (!flash.erase_page((newest.page + i) % pages)) return false;
  }
  record = T::defaults();
  return true;
}

}  // namespace mucore::flash_store
