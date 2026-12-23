// Host tests for the SG2002 TPU port (chip/sg2002/tpu_port.cpp): opening,
// claiming, arming and closing. The registers are host memory at their own
// addresses, and stand-ins below replace the SRAM handover (tested by
// test_sg2002_sram.cpp) and the interrupt controller.
#include <sys/mman.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "check.hpp"
#include "mucore/arch/riscv64/irq.hpp"
#include "mucore/arch/riscv64/mmio.hpp"
#include "mucore/chip/sg2002/sram.hpp"
#include "mucore/chip/sg2002/tpu_port.hpp"

extern "C" uint64_t mucore_riscv64_host_time();

namespace sram = mucore::sg2002::sram;
namespace tpu = mucore::sg2002::tpu;
namespace irq = mucore::irq;
namespace mmio = mucore::mmio;

namespace {

constexpr uintptr_t kClockGates = 0x03002000U;
constexpr uintptr_t kResets = 0x03003000U;
constexpr uintptr_t kTdma = 0x0C100000U;
constexpr uint32_t kGates = 0x30U;
constexpr int kTdmaIrq = 52;

uint64_t ticks = 0;

struct {
  bool vacated = false;
  bool unfinished = false;
  bool restore_works = true;
  unsigned restores = 0;
} ram;

struct {
  irq::Handler handler = nullptr;
  bool pending = false;
  uint8_t priority = 0;  // 0: silenced
  unsigned silenced = 0;
} line;

// The TDMA's array base registers are cleared after every reset, and only then:
// other jobs rely on them.
void test_bases() {
  const auto fill = [](uint32_t v) {
    for (uintptr_t r = 0x70U; r <= 0x94U; r += 4U) mmio::write(kTdma + r, v);
  };
  const auto all = [](uint32_t v) {
    for (uintptr_t r = 0x70U; r <= 0x94U; r += 4U) {
      if (mmio::read(kTdma + r) != v) return false;
    }
    return true;
  };
  constexpr uint32_t kOther = 0x12345678U;  // what a reset might leave
  tpu::Options options;
  options.keep_clocked = true;
  options.recovery = tpu::Recovery::reset_and_settle;
  CHECK(tpu::open(options) == tpu::Status::ok);
  const tpu_platform p = tpu::platform();
  fill(kOther);
  CHECK(p.prepare(nullptr) && all(0U));
  p.release(nullptr);
  fill(kOther);  // no reset: left alone
  CHECK(p.prepare(nullptr) && all(kOther));
  CHECK(p.recover(nullptr) && all(0U));
  p.release(nullptr);
  options.keep_clocked = false;
  CHECK(tpu::set_options(options));
  for (int i = 0; i < 2; i++) {
    fill(kOther);
    CHECK(p.prepare(nullptr) && all(0U));
    p.release(nullptr);
  }
  CHECK(tpu::close());
}

void test_job(const tpu::Options& options) {
  mmio::write(kClockGates, 0x100U);
  CHECK(tpu::open(options) == tpu::Status::ok && tpu::is_open());
  CHECK(tpu::open(options) == tpu::Status::already_open);
  const tpu_platform p = tpu::platform();
  for (unsigned i = 0; i < 2; i++) {
    CHECK(p.prepare(nullptr) && !p.prepare(nullptr));
    CHECK(!tpu::close());  // a job is in flight
    CHECK(mmio::read(kClockGates) == (0x100U | kGates));
    line.silenced = 0;
    p.arm(nullptr);
    CHECK((line.priority != 0U) == options.irq);
    // The interrupt comes before the driver sees the end of the first job, and
    // not at all in the second one.
    if (options.irq && i == 0U) line.handler();
    p.disarm(nullptr);
    p.release(nullptr);
    CHECK(line.priority == 0U && line.silenced == (options.irq ? 1U : 0U));
    CHECK((mmio::read(kClockGates) == 0x100U) == !options.keep_clocked);
  }
  CHECK(tpu::close() && !tpu::is_open() && !ram.vacated);
  CHECK(mmio::read(kClockGates) == 0x100U && line.handler == nullptr);
  CHECK(!p.prepare(nullptr));
}

// close() reports a restore that has not finished, however often it is called,
// and the port cannot be opened again until it has.
void test_unfinished_restore() {
  const tpu::Options options;
  CHECK(tpu::close());  // not open: nothing to do
  CHECK(tpu::open(options) == tpu::Status::ok);
  ram.restore_works = false;
  ram.restores = 0;
  CHECK(!tpu::close() && !tpu::is_open());
  CHECK(tpu::open(options) == tpu::Status::sram_busy);
  CHECK(!tpu::close() && ram.restores == 2U);
  ram.restore_works = true;
  CHECK(tpu::close() && ram.restores == 3U);
  CHECK(tpu::close() && ram.restores == 3U);
  CHECK(tpu::open(options) == tpu::Status::ok);
  CHECK(tpu::close());
}

// Map a page of registers at its own address.
bool map(uintptr_t base) {
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  void* const at = reinterpret_cast<void*>(base);
  return mmap(at, 0x1000U, PROT_READ | PROT_WRITE,
              MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) == at;
}

}  // namespace

uint64_t mucore_riscv64_host_time() { return ticks += 5U; }

namespace mucore::sg2002::sram {

Status vacate(uint32_t /*timeout_us*/) {
  if (ram.unfinished) return Status::restoring;
  ram.vacated = true;
  return Status::ok;
}

bool vacated() { return ram.vacated; }
bool restore_unfinished() { return ram.unfinished; }
void set_user(Quiesce /*quiesce*/, void* /*ctx*/) {}

bool restore() {
  ram.restores++;
  ram.vacated = false;
  ram.unfinished = !ram.restore_works;
  return ram.restore_works;
}

mubl::Sg2002Ddr ddr() {
  mubl::Sg2002Ddr d;
  d.base = MUBL_SG2002_DDR_BASE;
  d.bytes = uint64_t{256U} << 20U;
  return d;
}

}  // namespace mucore::sg2002::sram

namespace mucore::irq {

void set_handler(int source, Handler handler) {
  CHECK(source == kTdmaIrq);
  line.handler = handler;
}

void enable(int source, uint8_t priority) {
  CHECK(source == kTdmaIrq);
  line.priority = priority;
}

void disable(int source) { CHECK(source == kTdmaIrq); }

void silence(int source) {
  CHECK(source == kTdmaIrq);
  line.priority = 0U;
  line.silenced++;
}

bool is_pending(int /*source*/) { return line.pending; }
void wait_masked(uint64_t max_ticks) { ticks += max_ticks; }

}  // namespace mucore::irq

int main() {
  if (!map(kClockGates) || !map(kResets) || !map(kTdma)) {
    std::perror("mapping the registers");
    return 1;
  }
  for (unsigned i = 0; i < 4; i++) {
    tpu::Options options;
    options.keep_clocked = (i & 1U) != 0U;
    options.irq = (i & 2U) != 0U;
    test_job(options);
  }
  test_bases();
  test_unfinished_restore();
  return test::result();
}
