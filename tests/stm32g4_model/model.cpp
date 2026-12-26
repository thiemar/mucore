#include "model.hpp"

#include <sys/mman.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "mucore/arch/cortex_m/irq.hpp"

uint32_t SystemCoreClock = 170000000U;
ModelDwt model_dwt;

namespace model {

State state;

namespace {

constexpr uint32_t dma_enable = DMA_CCR_EN;

struct Channel {
  DMA_TypeDef* dma;
  DMA_Channel_TypeDef* regs;
  DMAMUX_Channel_TypeDef* mux;
  int irqn;
  unsigned shift;     // of its flags
  uint32_t reload;    // CNDTR when it was enabled
  uint32_t position;  // items moved in this turn
  uint32_t wait;      // steps until it serves the next request
};
Channel channels[12];

struct Irq {
  mucore::irq::Handler handler;
  uint8_t priority;
  bool enabled;
  bool pended;  // by software
};
Irq irqs[128];
uint32_t basepri = 0;

std::deque<uint8_t> tx_fifo;
std::deque<uint8_t> rx_fifo;
unsigned spi_left = 0;  // steps until the byte in the shift register is through
uint8_t spi_shift = 0;
bool cs_low = false;
uint32_t polled_reads = 0;  // of SPI1->SR in a frame that is not by DMA

bool tdr_full = false;
uint8_t uart_shift = 0;
unsigned uart_tx_left = 0;
unsigned uart_rx_left = 0;

bool chance(unsigned one_in) { return state.rng() % one_in == 0U; }

void map(uintptr_t base, size_t size) {
  // NOLINTNEXTLINE(performance-no-int-to-ptr)
  void* const want = reinterpret_cast<void*>(base);
  void* const got =
      mmap(want, size, PROT_READ | PROT_WRITE,
           MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
  if (got != want) fail("cannot map the peripherals at their addresses");
}

Channel* channel_of(const ModelReg* r) {
  for (Channel& c : channels) {
    if (r == &c.regs->CCR || r == &c.regs->CNDTR || r == &c.regs->CPAR ||
        r == &c.regs->CMAR) {
      return &c;
    }
  }
  return nullptr;
}

Channel* serving(uint32_t request) {
  for (Channel& c : channels) {
    if (c.mux->CCR.raw == request && (c.regs->CCR.raw & dma_enable) != 0U &&
        c.regs->CNDTR.raw != 0U) {
      return &c;
    }
  }
  return nullptr;
}

bool request_enabled(uint32_t request) {
  for (const Channel& c : channels) {
    if (c.mux->CCR.raw == request) {
      return (c.regs->CCR.raw & dma_enable) != 0U;
    }
  }
  return false;
}

// Move one byte between a data register and memory.
bool dma_move(uint32_t request, const ModelReg& data, uint8_t& byte) {
  Channel* c = serving(request);
  if (!c) return false;
  if (c->wait != 0U) {
    c->wait--;
    return false;
  }
  c->wait = static_cast<uint32_t>(state.rng()) % state.dma_latency;
  DMA_Channel_TypeDef& r = *c->regs;
  if (state.dma_fault == request) {
    state.dma_fault = 0;
    c->dma->ISR.raw |= (DMA_ISR_TEIF1 | DMA_ISR_GIF1) << c->shift;
    r.CCR.raw &= ~dma_enable;
    return false;
  }
  if (r.CPAR.raw != static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&data))) {
    fail("a channel is given the wrong data register");
  }
  // NOLINTBEGIN(performance-no-int-to-ptr)
  const uint32_t offset = (r.CCR.raw & DMA_CCR_MINC) != 0U ? c->position : 0U;
  auto* memory = reinterpret_cast<uint8_t*>(uintptr_t{r.CMAR.raw} + offset);
  // NOLINTEND(performance-no-int-to-ptr)
  if ((r.CCR.raw & DMA_CCR_DIR) != 0U) {
    byte = *memory;
  } else {
    *memory = byte;
  }
  c->position++;
  r.CNDTR.raw--;
  if (r.CNDTR.raw == 0U) {
    c->dma->ISR.raw |= (DMA_ISR_TCIF1 | DMA_ISR_GIF1) << c->shift;
    if ((r.CCR.raw & DMA_CCR_CIRC) != 0U) {
      r.CNDTR.raw = c->reload;
      c->position = 0;
    }
  }
  return true;
}

void spi_step() {
  if ((SPI1->CR1.raw & SPI_CR1_SPE) == 0U) return;
  uint8_t byte = 0;
  if ((SPI1->CR2.raw & SPI_CR2_TXDMAEN) != 0U && tx_fifo.size() <= 2U &&
      dma_move(11, SPI1->DR, byte)) {
    tx_fifo.push_back(byte);
  }
  const bool shifting = spi_left != 0U && !state.spi_stalled;
  if (shifting) spi_left--;
  if (shifting && spi_left == 0U) {
    if (cs_low) state.frames.back().mosi.push_back(spi_shift);
    uint8_t in = 0;
    if (!state.miso.empty()) {
      in = state.miso.front();
      state.miso.pop_front();
    }
    if (rx_fifo.size() < 4U) {
      rx_fifo.push_back(in);
    } else if (!state.may_abort) {
      fail("the SPI's RX FIFO overflowed");
    }
  }
  if (spi_left == 0U && !tx_fifo.empty()) {
    spi_shift = tx_fifo.front();
    tx_fifo.pop_front();
    spi_left = state.spi_byte_steps;
  }
  if ((SPI1->CR2.raw & SPI_CR2_RXDMAEN) != 0U && !rx_fifo.empty()) {
    byte = rx_fifo.front();
    if (dma_move(10, SPI1->DR, byte)) rx_fifo.pop_front();
  }
}

void uart_step() {
  if ((USART1->CR1.raw & USART_CR1_UE) == 0U) return;
  uint8_t byte = 0;
  if ((USART1->CR3.raw & USART_CR3_DMAT) != 0U && !tdr_full &&
      dma_move(25, USART1->TDR, byte)) {
    USART1->TDR.raw = byte;
    tdr_full = true;
    USART1->ISR.raw &= ~USART_ISR_TC;
  }
  const bool sending = uart_tx_left != 0U;
  if (sending) uart_tx_left--;
  if (sending && uart_tx_left == 0U) {
    state.uart_out.push_back(uart_shift);
    if (!tdr_full) USART1->ISR.raw |= USART_ISR_TC;
  }
  if (uart_tx_left == 0U && tdr_full) {
    uart_shift = static_cast<uint8_t>(USART1->TDR.raw);
    tdr_full = false;
    uart_tx_left = state.uart_byte_steps;
  }
  state.uart_shifting = uart_tx_left != 0U || tdr_full;

  if (uart_rx_left != 0U) {
    uart_rx_left--;
  } else if (!state.uart_in.empty()) {
    if ((USART1->ISR.raw & USART_ISR_RXNE) != 0U) {
      USART1->ISR.raw |= USART_ISR_ORE;
    } else {
      USART1->RDR.raw = state.uart_in.front();
      USART1->ISR.raw |= USART_ISR_RXNE;
    }
    state.uart_in.pop_front();
    uart_rx_left = state.uart_byte_steps - 1U;
  }
  if ((USART1->CR3.raw & USART_CR3_DMAR) != 0U &&
      (USART1->ISR.raw & USART_ISR_RXNE) != 0U) {
    byte = static_cast<uint8_t>(USART1->RDR.raw);
    if (dma_move(24, USART1->RDR, byte)) USART1->ISR.raw &= ~USART_ISR_RXNE;
  }
}

bool line(int n) {
  if (n == USART1_IRQn) {
    return (USART1->CR3.raw & USART_CR3_EIE) != 0U &&
           (USART1->ISR.raw & (USART_ISR_ORE | USART_ISR_FE)) != 0U;
  }
  for (const Channel& c : channels) {
    if (c.irqn != n) continue;
    const uint32_t flags = c.dma->ISR.raw >> c.shift;
    return ((c.regs->CCR.raw & DMA_CCR_TCIE) != 0U &&
            (flags & DMA_ISR_TCIF1) != 0U) ||
           ((c.regs->CCR.raw & DMA_CCR_TEIE) != 0U &&
            (flags & DMA_ISR_TEIF1) != 0U);
  }
  return false;
}

void take_interrupt() {
  Irq* best = nullptr;
  for (int n = 0; n < 128; n++) {
    Irq& irq = irqs[n];
    if (!irq.enabled || (!irq.pended && !line(n))) continue;
    if (irq.priority >= state.priority) continue;
    if (basepri != 0U && irq.priority >= (basepri >> 4U)) continue;
    if (!best || irq.priority < best->priority) best = &irq;
  }
  if (!best) return;
  best->pended = false;
  state.interrupts++;
  at_priority(best->priority, best->handler);
}

void step() {
  state.steps++;
  spi_step();
  uart_step();
  if (chance(state.irq_latency)) take_interrupt();
}

uint32_t spi_status() {
  // The CPU's own byte accesses to DR bypass ModelReg. A frame without DMA
  // reads SR twice for each byte, before it writes the byte and before it reads
  // the answer, which is the byte itself.
  if (cs_low && (SPI1->CR2.raw & SPI_CR2_TXDMAEN) == 0U && spi_left == 0U &&
      tx_fifo.empty()) {
    if (++polled_reads % 2U == 0U) {
      state.frames.back().mosi.push_back(static_cast<uint8_t>(SPI1->DR.raw));
    }
    return SPI_SR_TXE | SPI_SR_RXNE;
  }
  const bool busy = spi_left != 0U || !tx_fifo.empty();
  // Reading RXNE is all that emptying the FIFO shows here.
  const bool some = !rx_fifo.empty();
  if (some && !cs_low) rx_fifo.pop_front();
  return (tx_fifo.size() <= 2U ? SPI_SR_TXE : 0U) | (some ? SPI_SR_RXNE : 0U) |
         (busy ? SPI_SR_BSY : 0U);
}

void gpio_a(uint32_t v) {
  const uint32_t old = GPIOA->ODR.raw;
  const uint32_t now = (old & ~(v >> 16U)) | (v & 0xFFFFU);
  GPIOA->ODR.raw = now;
  const uint32_t fell = old & ~now & state.cs_pins;
  const uint32_t rose = ~old & now & state.cs_pins;
  if (fell != 0U) {
    if (cs_low) fail("two devices selected at once");
    cs_low = true;
    polled_reads = 0;
    state.frames.push_back({static_cast<unsigned>(__builtin_ctz(fell)), {}});
  }
  if (rose != 0U && cs_low) {
    if (!state.may_abort &&
        (spi_left != 0U || !tx_fifo.empty() || !rx_fifo.empty())) {
      fail("CS released during a transfer");
    }
    cs_low = false;
  }
}

void enable_channel(Channel& c, uint32_t v) {
  const uint32_t flags = c.dma->ISR.raw >> c.shift;
  if ((flags & DMA_ISR_TEIF1) != 0U) fail("a channel enabled after an error");
  const uint32_t clock =
      c.dma == DMA1 ? RCC_AHB1ENR_DMA1EN : RCC_AHB1ENR_DMA2EN;
  if ((RCC->AHB1ENR.raw & clock) == 0U ||
      (RCC->AHB1ENR.raw & RCC_AHB1ENR_DMAMUX1EN) == 0U) {
    fail("a channel enabled without its clock");
  }
  const uint32_t request = c.mux->CCR.raw;
  if (request == 0U) fail("a channel enabled without a request");
  if ((request == 10U || request == 11U) &&
      (SPI1->CR2.raw & SPI_CR2_RXDMAEN) == 0U) {
    fail("an SPI channel enabled before RXDMAEN");
  }
  const bool outward = request == 11U || request == 25U;
  if (((v & DMA_CCR_DIR) != 0U) != outward) fail("the wrong direction");
  if ((v & (DMA_CCR_PINC | DMA_CCR_MEM2MEM | DMA_CCR_MSIZE | DMA_CCR_PSIZE)) !=
      0U) {
    fail("not a byte-wide transfer with one register");
  }
  c.reload = c.regs->CNDTR.raw;
  c.position = 0;
}

// The peripheral may ask this channel for a transfer at any time.
bool may_be_asked(const Channel& c) {
  switch (c.mux->CCR.raw) {
    case 10:
      return (SPI1->CR2.raw & SPI_CR2_RXDMAEN) != 0U;
    case 11:
      return (SPI1->CR2.raw & SPI_CR2_TXDMAEN) != 0U;
    case 24:
      return (USART1->CR1.raw & USART_CR1_UE) != 0U &&
             (USART1->CR3.raw & USART_CR3_DMAR) != 0U;
    case 25:
      return (USART1->CR1.raw & USART_CR1_UE) != 0U &&
             (USART1->CR3.raw & USART_CR3_DMAT) != 0U;
    default:
      return false;
  }
}

void write_channel(Channel& c, ModelReg& r, uint32_t v) {
  const bool enabled = (c.regs->CCR.raw & dma_enable) != 0U;
  if (&r == &c.regs->CCR) {
    // RM0440 12.4.5: or it cannot be set up and enabled again.
    if (enabled && (v & dma_enable) == 0U && c.regs->CNDTR.raw != 0U &&
        may_be_asked(c)) {
      fail("a channel stopped while it may be asked for a transfer");
    }
    if (!enabled && (v & dma_enable) != 0U) enable_channel(c, v);
  } else if (enabled) {
    fail("a channel set up while it is enabled");
  }
  r.raw = v;
}

void write(ModelReg& r, uint32_t v) {
  if (Channel* c = channel_of(&r)) return write_channel(*c, r, v);
  for (DMA_TypeDef* dma : {DMA1, DMA2}) {
    if (&r != &dma->IFCR) continue;
    if ((v & 0x11111111U) != 0U) fail("a global flag cleared (ES0431 2.3.1)");
    dma->ISR.raw &= ~v;
    return;
  }
  for (const Channel& c : channels) {
    if (&r != &c.mux->CCR) continue;
    if (v > 0x7FU) fail("DMAMUX synchronization is not used");
    for (const Channel& other : channels) {
      if (&other != &c && v != 0U && other.mux->CCR.raw == v) {
        fail("two channels given the same request");
      }
    }
  }
  if (&r == &GPIOA->BSRR) return gpio_a(v);
  if (&r == &SPI1->CR2 && (v & ~r.raw & SPI_CR2_TXDMAEN) != 0U &&
      (!request_enabled(10) || !request_enabled(11))) {
    fail("TXDMAEN set before the channels are enabled");
  }
  if (&r == &USART1->ICR) {
    if ((v & USART_ICR_ORECF) != 0U) USART1->ISR.raw &= ~USART_ISR_ORE;
    if ((v & USART_ICR_FECF) != 0U) USART1->ISR.raw &= ~USART_ISR_FE;
    if ((v & USART_ICR_TCCF) != 0U) USART1->ISR.raw &= ~USART_ISR_TC;
    return;
  }
  if (&r == &USART1->BRR || &r == &USART1->PRESC) {
    if ((USART1->CR1.raw & USART_CR1_UE) != 0U) {
      fail("the bit rate changed while the port is enabled");
    }
  }
  if (&r == &USART1->CR1 && (r.raw & ~v & USART_CR1_UE) != 0U) {
    if (state.uart_shifting) fail("the port disabled while it sends");
    if (request_enabled(24)) fail("the port disabled before its RX channel");
    USART1->ISR.raw &= ~USART_ISR_RXNE;
    uart_rx_left = 0;
  }
  r.raw = v;
}

}  // namespace

void fail(const char* what) {
  std::fprintf(stderr, "STM32G4 model, step %llu: %s\n",
               static_cast<unsigned long long>(state.steps), what);
  std::abort();
}

// NOLINTBEGIN(performance-no-int-to-ptr)
void reset(uint32_t seed) {
  static bool mapped = false;
  if (!mapped) {
    map(PERIPH_BASE, 0x30000);
    map(AHB2PERIPH_BASE, 0x2000);
    mapped = true;
  }
  std::memset(reinterpret_cast<void*>(PERIPH_BASE), 0, 0x30000);
  std::memset(reinterpret_cast<void*>(AHB2PERIPH_BASE), 0, 0x2000);
  state = State{};
  state.rng.seed(seed);
  for (unsigned i = 0; i < 12; i++) {
    const bool first = i < 6;
    const unsigned n = first ? i : i - 6U;
    Channel& c = channels[i];
    c = Channel{};
    c.dma = first ? DMA1 : DMA2;
    c.regs = (first ? DMA1_Channel1 : DMA2_Channel1);
    c.regs = reinterpret_cast<DMA_Channel_TypeDef*>(
        reinterpret_cast<uintptr_t>(c.regs) + uintptr_t{0x14U} * n);
    c.mux = (first ? DMAMUX1_Channel0 : DMAMUX1_Channel6) + n;
    c.irqn = first    ? DMA1_Channel1_IRQn + static_cast<int>(n)
             : n < 5U ? DMA2_Channel1_IRQn + static_cast<int>(n)
                      : DMA2_Channel6_IRQn;
    c.shift = 4U * n;
  }
  for (Irq& irq : irqs) irq = Irq{};
  basepri = 0;
  tx_fifo.clear();
  rx_fifo.clear();
  spi_left = 0;
  cs_low = false;
  tdr_full = false;
  uart_tx_left = 0;
  uart_rx_left = 0;
  USART1->ISR.raw = USART_ISR_TC;
}
// NOLINTEND(performance-no-int-to-ptr)

void (*handler(int irqn))() { return irqs[irqn].handler; }

void run(uint32_t steps) {
  while (steps-- > 0U) step();
}

}  // namespace model

ModelReg::operator uint32_t() const {
  model::step();
  if (this == &SPI1->SR) return model::spi_status();
  if (this == &model_dwt.CYCCNT) {
    return static_cast<uint32_t>(model::state.steps * 16U);
  }
  return raw;
}

void ModelReg::operator=(uint32_t v) {
  model::step();
  model::write(*this, v);
}

void NVIC_SetPendingIRQ(IRQn_Type irqn) {
  model::irqs[irqn].pended = true;
  model::step();
}

uint32_t __get_BASEPRI() { return model::basepri; }

void __set_BASEPRI(uint32_t v) {
  model::basepri = v;
  model::step();
}

void __set_BASEPRI_MAX(uint32_t v) {
  model::step();
  if (v != 0U && (model::basepri == 0U || v < model::basepri)) {
    model::basepri = v;
  }
}

void __DMB() { model::run(model::state.barrier_steps); }

namespace mucore::irq {

void attach(int irqn, Handler handler, uint8_t priority) {
  model::irqs[irqn] = {handler, priority, true, false};
}

}  // namespace mucore::irq

namespace mucore::stm32g4::clock {

uint32_t pclk1_hz() { return SystemCoreClock; }
uint32_t pclk2_hz() { return SystemCoreClock; }

}  // namespace mucore::stm32g4::clock
