#include <cstring>

#include "mucore/chip/stm32f4/peripherals.hpp"
#include "mucore/hal/platform.hpp"

namespace mucore::stm32f4 {

namespace {

constexpr uint32_t flash_key1 = 0x45670123U;
constexpr uint32_t flash_key2 = 0xCDEF89ABU;
constexpr uint32_t flash_sr_errors = FLASH_SR_EOP | FLASH_SR_OPERR |
                                     FLASH_SR_WRPERR | FLASH_SR_PGAERR |
                                     FLASH_SR_PGPERR | FLASH_SR_PGSERR;

bool wait_ready() {
  uint32_t limit = 50000000U;
  while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
    if (limit-- == 0U) return false;
  }
  return true;
}

void unlock() {
  if ((FLASH->CR & FLASH_CR_LOCK) != 0U) {
    FLASH->KEYR = flash_key1;
    FLASH->KEYR = flash_key2;
  }
}

void lock_and_flush_caches() {
  FLASH->CR = FLASH_CR_LOCK;
  const uint32_t acr = FLASH->ACR;
  FLASH->ACR = acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
  FLASH->ACR = (acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN)) | FLASH_ACR_ICRST |
               FLASH_ACR_DCRST;
  FLASH->ACR = acr;
  __DSB();
  __ISB();
}

}  // namespace

bool FlashStorage::read(size_t page, size_t offset, uint8_t* dst,
                        size_t len) const {
  if (page >= sector_count_ || offset > sector_bytes_ ||
      len > sector_bytes_ - offset || dst == nullptr) {
    return false;
  }
  const auto* src = reinterpret_cast<const uint8_t*>(
      base_addr_ + page * sector_bytes_ + offset);
  std::memcpy(dst, src, len);
  return true;
}

bool FlashStorage::erase_page(size_t page) {
  if (page >= sector_count_) return false;
  platform::watchdog_kick();
  if (!wait_ready()) return false;
  unlock();
  FLASH->SR = flash_sr_errors;
  const uint32_t sector = static_cast<uint32_t>(first_sector_ + page);
  // 32-bit parallelism (PSIZE = 0b10, valid for VDD 2.7-3.6 V).
  FLASH->CR =
      FLASH_CR_SER | (2U << FLASH_CR_PSIZE_Pos) | (sector << FLASH_CR_SNB_Pos);
  FLASH->CR |= FLASH_CR_STRT;
  __DSB();
  const bool ok =
      wait_ready() && ((FLASH->SR & (flash_sr_errors & ~FLASH_SR_EOP)) == 0U);
  FLASH->SR = flash_sr_errors;
  lock_and_flush_caches();
  platform::watchdog_kick();
  return ok;
}

bool FlashStorage::program(size_t page, size_t offset, const uint8_t* src,
                           size_t len) {
  if (page >= sector_count_ || offset > sector_bytes_ ||
      len > sector_bytes_ - offset || src == nullptr) {
    return false;
  }
  if ((offset & 3U) != 0U || (len & 3U) != 0U) return false;
  if (len == 0U) return true;

  platform::watchdog_kick();
  if (!wait_ready()) return false;
  unlock();
  FLASH->SR = flash_sr_errors;
  FLASH->CR = FLASH_CR_PG | (2U << FLASH_CR_PSIZE_Pos);

  bool ok = true;
  const uint32_t addr =
      base_addr_ + static_cast<uint32_t>(page * sector_bytes_ + offset);
  for (size_t i = 0; i < len; i += 4U) {
    uint32_t word = 0;
    std::memcpy(&word, src + i, 4U);
    auto* dst = reinterpret_cast<volatile uint32_t*>(addr + i);
    *dst = word;
    __DSB();
    if (!wait_ready() ||
        (FLASH->SR & (flash_sr_errors & ~FLASH_SR_EOP)) != 0U) {
      ok = false;
      break;
    }
    if (*dst != word) {
      ok = false;
      break;
    }
  }
  FLASH->SR = flash_sr_errors;
  lock_and_flush_caches();
  platform::watchdog_kick();
  return ok;
}

}  // namespace mucore::stm32f4
