// STM32G4 internal flash storage (2 KiB pages, 64-bit double-word programming).
#include <cstring>

#include "mucore/chip/stm32g4/flash_page.hpp"
#include "mucore/chip/stm32g4/peripherals.hpp"

namespace mucore::stm32g4 {

namespace {

constexpr uint32_t flash_key1 = 0x45670123U;
constexpr uint32_t flash_key2 = 0xCDEF89ABU;
constexpr uint32_t flash_all_errors =
    FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
    FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR |
    FLASH_SR_RDERR;

bool wait_ready() {
  uint32_t guard = 5000000U;
  while (FLASH->SR & FLASH_SR_BSY) {
    if (--guard == 0) return false;
  }
  return true;
}

bool unlock() {
  if ((FLASH->CR & FLASH_CR_LOCK) == 0) return true;
  FLASH->KEYR = flash_key1;
  FLASH->KEYR = flash_key2;
  return (FLASH->CR & FLASH_CR_LOCK) == 0;
}

void lock() { FLASH->CR |= FLASH_CR_LOCK; }

void flush_caches() {
  const uint32_t acr = FLASH->ACR;
  FLASH->ACR = acr & ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
  FLASH->ACR |= FLASH_ACR_ICRST | FLASH_ACR_DCRST;
  FLASH->ACR &= ~(FLASH_ACR_ICRST | FLASH_ACR_DCRST);
  FLASH->ACR = acr;
}

}  // namespace

InternalFlash::InternalFlash(uint32_t base_addr, size_t first_page,
                             size_t pages)
    : base_addr_(base_addr), first_page_(first_page), pages_(pages) {}

bool InternalFlash::read(size_t page, size_t offset, uint8_t* out,
                         size_t n) const {
  if (page >= pages_ || offset > page_size() || n > page_size() - offset)
    return false;
  const auto* src = reinterpret_cast<const uint8_t*>(
      base_addr_ + page * page_size() + offset);
  std::memcpy(out, src, n);
  return true;
}

bool InternalFlash::erase_page(size_t page) {
  if (page >= pages_) return false;
#if defined(FLASH_OPTR_DBANK)
  // With DBANK cleared these parts erase 4 KiB at a time, so a 2 KiB page
  // cannot be erased without its neighbour. The factory setting is dual bank.
  if ((FLASH->OPTR & FLASH_OPTR_DBANK) == 0U) return false;
  constexpr bool dual_bank = true;
#else
  constexpr bool dual_bank = false;
#endif
  if (!wait_ready() || !unlock()) return false;
  FLASH->SR = flash_all_errors;

  const FlashPage target =
      flash_page(static_cast<uint32_t>(first_page_ + page), dual_bank);
  uint32_t cr = FLASH->CR & ~(FLASH_CR_PNB | FLASH_CR_PG | FLASH_CR_MER1);
#if defined(FLASH_CR_BKER)
  cr &= ~(FLASH_CR_MER2 | FLASH_CR_BKER);
  if (target.bank2) cr |= FLASH_CR_BKER;
#endif
  cr |= FLASH_CR_PER | (target.number << FLASH_CR_PNB_Pos);
  FLASH->CR = cr;
  FLASH->CR |= FLASH_CR_STRT;

  const bool ok = wait_ready() && ((FLASH->SR & flash_all_errors) == 0);
  FLASH->CR &= ~FLASH_CR_PER;
  flush_caches();
  lock();
  return ok;
}

bool InternalFlash::program(size_t page, size_t offset, const uint8_t* data,
                            size_t n) {
  if (page >= pages_ || (offset & 7U) != 0 || offset > page_size() ||
      n > page_size() - offset)
    return false;
  if (!wait_ready() || !unlock()) return false;
  FLASH->SR = flash_all_errors;
  FLASH->CR |= FLASH_CR_PG;

  bool ok = true;
  const uint32_t addr0 =
      base_addr_ + static_cast<uint32_t>(page * page_size() + offset);
  for (size_t i = 0; i < n; i += 8) {
    uint8_t chunk[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    const size_t take = (n - i < 8) ? (n - i) : 8;
    std::memcpy(chunk, data + i, take);
    uint32_t w0 = 0;
    uint32_t w1 = 0;
    std::memcpy(&w0, chunk, 4);
    std::memcpy(&w1, chunk + 4, 4);
    auto* dst =
        reinterpret_cast<volatile uint32_t*>(addr0 + static_cast<uint32_t>(i));
    dst[0] = w0;
    dst[1] = w1;
    __DSB();
    if (!wait_ready() || (FLASH->SR & flash_all_errors) != 0) {
      ok = false;
      break;
    }
  }

  FLASH->CR &= ~FLASH_CR_PG;
  flush_caches();
  lock();
  return ok;
}

}  // namespace mucore::stm32g4
