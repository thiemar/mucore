// IRAM-safe external SPI NOR flash storage (4 KiB sectors) for ESP32-C3.
// All SPI flash operations run strictly from IRAM with global interrupts masked
// and the ICache suspended so XIP instruction/rodata fetches never collide with
// SPI1 flash writes or sector erases.
#include <cstdint>
#include <cstring>

#include "esp32c3/rom/cache.h"
#include "esp32c3/rom/spi_flash.h"
#include "mucore/chip/esp32c3/peripherals.hpp"

namespace mucore::esp32c3 {

namespace {

constexpr uint32_t kSectorBytes = 4096U;
constexpr size_t kChunkBytes = 256U;
constexpr uint32_t kMaxFlashBytes = 16U * 1024U * 1024U;
uint32_t g_configured_flash_size = 2U * 1024U * 1024U;

__attribute__((always_inline)) inline uint32_t irq_disable() {
  uint32_t mstatus = 0;
  __asm volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
  return mstatus;
}

__attribute__((always_inline)) inline void irq_restore(uint32_t mstatus) {
  if ((mstatus & 8U) != 0U) {
    __asm volatile("csrsi mstatus, 8" ::: "memory");
  }
}

// ESP32-C3 mask ROM defaults g_rom_flashchip.chip_size to 2 MiB under Direct
// Boot because no 0xE9 header flash-size field is parsed. Expand the ROM flash
// geometry parameter before accessing sectors above 2 MiB (4/8/16 MiB chips).
__attribute__((section(".iram.text"), noinline)) bool iram_ensure_flash_size(
    uint32_t base_offset, size_t sectors) {
  if (sectors == 0U || sectors > (kMaxFlashBytes / kSectorBytes)) return false;
  const uint32_t span = static_cast<uint32_t>(sectors) * kSectorBytes;
  if (base_offset > (kMaxFlashBytes - span)) return false;
  const uint32_t min_bytes = base_offset + span;
  if (min_bytes <= g_configured_flash_size) return true;
  uint32_t size = 4U * 1024U * 1024U;
  while (size < min_bytes && size < kMaxFlashBytes) {
    size <<= 1;
  }
  const uint32_t m = irq_disable();
  const uint32_t autoload = Cache_Suspend_ICache();
  const bool ok =
      (esp_rom_spiflash_config_param(0U, size, 65536U, kSectorBytes, 256U,
                                     0xFFFFU) == ESP_ROM_SPIFLASH_RESULT_OK);
  if (ok) {
    g_configured_flash_size = size;
  }
  Cache_Resume_ICache(autoload);
  irq_restore(m);
  return ok;
}

__attribute__((section(".iram.text"), noinline)) bool iram_erase_sector(
    uint32_t sector) {
  const uint32_t m = irq_disable();
  const uint32_t autoload = Cache_Suspend_ICache();
  bool ok = (esp_rom_spiflash_unlock() == ESP_ROM_SPIFLASH_RESULT_OK);
  if (ok) {
    ok = (esp_rom_spiflash_erase_sector(sector) == ESP_ROM_SPIFLASH_RESULT_OK);
  }
  Cache_Invalidate_ICache_All();
  Cache_Resume_ICache(autoload);
  irq_restore(m);
  return ok;
}

// Writes up to kChunkBytes from a DRAM-resident, 4-byte-aligned buffer.
__attribute__((section(".iram.text"), noinline)) bool iram_write_chunk(
    uint32_t flash_addr, const uint32_t* dram_buf, size_t nbytes) {
  const uint32_t m = irq_disable();
  const uint32_t autoload = Cache_Suspend_ICache();
  bool ok = (esp_rom_spiflash_unlock() == ESP_ROM_SPIFLASH_RESULT_OK);
  if (ok) {
    ok = (esp_rom_spiflash_write(flash_addr, dram_buf,
                                 static_cast<int32_t>(nbytes)) ==
          ESP_ROM_SPIFLASH_RESULT_OK);
  }
  Cache_Invalidate_ICache_All();
  Cache_Resume_ICache(autoload);
  irq_restore(m);
  return ok;
}

__attribute__((section(".iram.text"), noinline)) bool iram_read_chunk(
    uint32_t flash_addr, uint32_t* dram_buf, size_t nbytes) {
  const uint32_t m = irq_disable();
  const uint32_t autoload = Cache_Suspend_ICache();
  const bool ok = (esp_rom_spiflash_read(flash_addr, dram_buf,
                                         static_cast<int32_t>(nbytes)) ==
                   ESP_ROM_SPIFLASH_RESULT_OK);
  Cache_Resume_ICache(autoload);
  irq_restore(m);
  return ok;
}

}  // namespace

SpiFlashStorage::SpiFlashStorage(uint32_t base_offset, size_t sector_count)
    : base_offset_(base_offset), sectors_(sector_count) {}

bool SpiFlashStorage::read(size_t page, size_t offset, uint8_t* out,
                           size_t n) const {
  if (page >= sectors_ || out == nullptr || offset > kSectorBytes ||
      n > kSectorBytes - offset) {
    return false;
  }
  if (n == 0U) return true;
  if ((base_offset_ & (kSectorBytes - 1U)) != 0U) return false;
  if (!iram_ensure_flash_size(base_offset_, sectors_)) return false;

  uint32_t addr =
      base_offset_ + static_cast<uint32_t>(page * kSectorBytes + offset);
  size_t done = 0U;
  alignas(4) uint8_t tmp[kChunkBytes];
  while (done < n) {
    const uint32_t aligned_addr = addr & ~3U;
    const size_t lead = addr - aligned_addr;
    size_t take = n - done;
    if (lead + take > kChunkBytes) take = kChunkBytes - lead;
    const size_t aligned_len = (lead + take + 3U) & ~3U;
    if (!iram_read_chunk(aligned_addr, reinterpret_cast<uint32_t*>(tmp),
                         aligned_len)) {
      return false;
    }
    std::memcpy(out + done, tmp + lead, take);
    addr += static_cast<uint32_t>(take);
    done += take;
  }
  return true;
}

bool SpiFlashStorage::erase_page(size_t page) {
  if (page >= sectors_ || (base_offset_ & (kSectorBytes - 1U)) != 0U) {
    return false;
  }
  if (!iram_ensure_flash_size(base_offset_, sectors_)) return false;
  const uint32_t sector =
      (base_offset_ / kSectorBytes) + static_cast<uint32_t>(page);
  return iram_erase_sector(sector);
}

bool SpiFlashStorage::program(size_t page, size_t offset, const uint8_t* data,
                              size_t n) {
  if (page >= sectors_ || data == nullptr || (offset & 3U) != 0U ||
      offset > kSectorBytes || n > kSectorBytes - offset ||
      (base_offset_ & (kSectorBytes - 1U)) != 0U) {
    return false;
  }
  if (n == 0U) return true;
  if (!iram_ensure_flash_size(base_offset_, sectors_)) return false;

  uint32_t addr =
      base_offset_ + static_cast<uint32_t>(page * kSectorBytes + offset);
  size_t done = 0U;
  alignas(4) uint8_t stage[kChunkBytes];
  while (done < n) {
    const size_t take = (n - done) < kChunkBytes ? (n - done) : kChunkBytes;
    const size_t aligned_len = (take + 3U) & ~3U;
    // Pad trailing partial word with 0xFF (NOR flash erased value) and stage
    // into DRAM so caller buffers in DROM are safe while ICache is suspended.
    std::memset(stage, 0xFF, aligned_len);
    std::memcpy(stage, data + done, take);
    if (!iram_write_chunk(addr, reinterpret_cast<const uint32_t*>(stage),
                          aligned_len)) {
      return false;
    }
    addr += static_cast<uint32_t>(aligned_len);
    done += take;
  }
  return true;
}

}  // namespace mucore::esp32c3
