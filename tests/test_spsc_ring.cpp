#include <cstdint>
#include <deque>

#include "check.hpp"
#include "mucore/core/isr_mailbox.hpp"
#include "mucore/core/spsc_ring.hpp"

namespace {

void test_spsc_basic_and_wraparound() {
  using namespace mucore;

  SpscRing<uint32_t, 4> r;
  CHECK(r.empty());
  CHECK(r.capacity() == 3);
  CHECK(r.free() == 3);

  CHECK(r.push(10));
  CHECK(r.push(20));
  CHECK(r.push(30));
  CHECK(!r.push(40));
  CHECK(r.dropped() == 1);
  CHECK(r.size() == 3);
  CHECK(r.free() == 0);

  uint32_t v = 0;
  CHECK(r.pop(v) && v == 10);
  CHECK(r.push(40));
  CHECK(r.pop(v) && v == 20);
  CHECK(r.pop(v) && v == 30);
  CHECK(r.pop(v) && v == 40);
  CHECK(!r.pop(v));
  CHECK(r.empty());

  // Stress wraparound across many cycles with varying batch sizes.
  uint32_t next_in = 0;
  uint32_t next_out = 0;
  for (int cycle = 0; cycle < 200; cycle++) {
    const int burst = (cycle % 3) + 1;
    for (int i = 0; i < burst; i++) {
      CHECK(r.push(next_in++));
    }
    CHECK(r.size() == static_cast<size_t>(burst));
    CHECK(r.free() == r.capacity() - static_cast<size_t>(burst));
    for (int i = 0; i < burst; i++) {
      CHECK(r.pop(v));
      CHECK(v == next_out++);
    }
    CHECK(r.empty());
  }

  // clear() discards queued items cleanly.
  CHECK(r.push(1));
  CHECK(r.push(2));
  r.clear();
  CHECK(r.empty());
  CHECK(r.size() == 0);
  CHECK(r.free() == 3);
  CHECK(!r.pop(v));
}

void test_spsc_in_place() {
  using namespace mucore;

  struct Item {
    uint32_t id;
    uint8_t data[64];
  };
  SpscRing<Item, 4> r;
  CHECK(r.peek() == nullptr);

  // Fill and drain in place across many wraparounds.
  uint32_t next_in = 0;
  uint32_t next_out = 0;
  for (int cycle = 0; cycle < 50; cycle++) {
    const int burst = (cycle % 3) + 1;
    for (int i = 0; i < burst; i++) {
      Item* const slot = r.reserve();
      CHECK(slot != nullptr);
      if (slot == nullptr) return;
      slot->id = next_in;
      slot->data[63] = static_cast<uint8_t>(next_in);
      next_in++;
      r.commit();
    }
    CHECK(r.size() == static_cast<size_t>(burst));
    for (int i = 0; i < burst; i++) {
      const Item* const item = r.peek();
      CHECK(item != nullptr);
      if (item == nullptr) return;
      CHECK(item == r.peek());  // looking does not take it
      CHECK(item->id == next_out);
      CHECK(item->data[63] == static_cast<uint8_t>(next_out));
      next_out++;
      r.consume();
    }
    CHECK(r.empty());
  }

  // A reserved slot is not queued until it is committed.
  Item* const slot = r.reserve();
  CHECK(slot != nullptr);
  CHECK(r.empty() && r.peek() == nullptr);
  CHECK(r.reserve() == slot);

  // Full: no slot, and one drop counted, as push() does. The two styles mix.
  const Item item{7U, {}};
  CHECK(r.push(item) && r.push(item) && r.push(item));
  CHECK(r.dropped() == 0);
  CHECK(r.reserve() == nullptr);
  CHECK(r.dropped() == 1);
  r.consume();
  CHECK(r.reserve() != nullptr);
  Item out{};
  CHECK(r.pop(out) && out.id == 7U);
  CHECK(r.size() == 1);
}

void test_byte_ring_wraparound_and_edges() {
  using namespace mucore;

  ByteRing<8> b;
  CHECK(b.empty());
  CHECK(b.capacity() == 7);
  CHECK(b.free() == 7);

  // Zero-length read/write are safe no-ops.
  uint8_t dummy = 0;
  CHECK(b.write(nullptr, 0) == 0);
  CHECK(b.read(&dummy, 0) == 0);

  const uint8_t in[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
  CHECK(b.write(in, sizeof(in)) == 7);
  CHECK(b.size() == 7);
  CHECK(b.free() == 0);
  CHECK(!b.push(99));

  uint8_t out[8]{};
  CHECK(b.read(out, 4) == 4);
  CHECK(out[0] == 1 && out[1] == 2 && out[2] == 3 && out[3] == 4);
  CHECK(b.size() == 3);
  CHECK(b.free() == 4);

  // Write wrapping around the end of the internal 8-byte buffer.
  const uint8_t more[5] = {11, 12, 13, 14, 15};
  CHECK(b.write(more, sizeof(more)) == 4);
  CHECK(b.size() == 7);

  CHECK(b.read(out, sizeof(out)) == 7);
  CHECK(out[0] == 5 && out[1] == 6 && out[2] == 7);
  CHECK(out[3] == 11 && out[4] == 12 && out[5] == 13 && out[6] == 14);
  CHECK(b.empty());
  CHECK(b.read(out, sizeof(out)) == 0);

  // Single-element capacity ring (Capacity = 2 -> usable capacity = 1).
  ByteRing<2> tiny;
  CHECK(tiny.capacity() == 1);
  for (uint8_t k = 0; k < 20; k++) {
    CHECK(tiny.push(k));
    CHECK(!tiny.push(static_cast<uint8_t>(k + 1)));
    uint8_t got = 0;
    CHECK(tiny.pop(got) && got == k);
    CHECK(tiny.empty());
  }

  CHECK(b.push(42));
  b.clear();
  CHECK(b.empty());

  // Zero-copy block write_all / peek / consume across wraparound.
  ByteRing<16> blk;
  const uint8_t data[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
  CHECK(blk.write_all(data, 12));
  CHECK(!blk.write_all(data, 5));
  CHECK(blk.dropped_bytes() == 5);
  const uint8_t* ptr = nullptr;
  CHECK(blk.peek(&ptr) == 12 && ptr[0] == 1);
  blk.consume(10);
  CHECK(blk.used() == 2);
  CHECK(blk.write_all(data, 12));
  size_t n = blk.peek(&ptr);
  CHECK(n == 6 && ptr[0] == 11 && ptr[1] == 12 && ptr[2] == 1);
  blk.consume(n);
  n = blk.peek(&ptr);
  CHECK(n == 8 && ptr[0] == 5);
  blk.consume(n);
  CHECK(blk.empty());
}

// Random writes and reads against a plain queue, over many wraparounds.
void test_byte_ring_matches_a_queue() {
  mucore::ByteRing<32> ring;
  std::deque<uint8_t> model;
  uint32_t dropped = 0;
  uint32_t random = 1;
  uint8_t next = 0;
  bool match = true;
  for (int i = 0; i < 20000; i++) {
    random = random * 1664525U + 1013904223U;
    const size_t n = (random >> 16) % 40U;
    uint8_t bytes[40]{};
    if ((random >> 31) != 0U) {
      for (uint8_t& b : bytes) b = next++;
      const size_t room = ring.capacity() - model.size();
      const size_t fits = n < room ? n : room;
      if (fits < n) dropped++;  // a short write counts as one
      match = match && ring.write(bytes, n) == fits;
      for (size_t k = 0; k < fits; k++) model.push_back(bytes[k]);
    } else {
      const size_t ready = n < model.size() ? n : model.size();
      match = match && ring.read(bytes, n) == ready;
      for (size_t k = 0; k < ready; k++) {
        match = match && bytes[k] == model.front();
        model.pop_front();
      }
    }
    match =
        match && ring.size() == model.size() && ring.dropped_bytes() == dropped;
  }
  CHECK(match);
  CHECK(dropped > 100U);
}

// A value whose copy can be interrupted between its two halves.
struct Pair {
  uint32_t a = 0;
  uint32_t b = 0;
  static inline void (*interrupt)() = nullptr;

  Pair() = default;
  Pair(uint32_t first, uint32_t second) : a(first), b(second) {}
  Pair(const Pair&) = default;
  Pair& operator=(const Pair& other) {
    if (this == &other) return *this;
    a = other.a;
    if (void (*isr)() = interrupt; isr != nullptr) {
      interrupt = nullptr;
      isr();
    }
    b = other.b;
    return *this;
  }
};

mucore::IsrMailbox<Pair> pair_mailbox;

void test_isr_mailbox() {
  Pair out;
  CHECK(!pair_mailbox.take(out));
  pair_mailbox.post(Pair(1U, 1U));
  pair_mailbox.post(Pair(2U, 2U));
  CHECK(pair_mailbox.take(out) && out.a == 2U && out.b == 2U);
  CHECK(!pair_mailbox.take(out));

  // An interrupt posts halfway through the copy: no mixture, and the new value
  // is reported once.
  pair_mailbox.post(Pair(3U, 3U));
  Pair::interrupt = [] { pair_mailbox.post(Pair(4U, 4U)); };
  CHECK(pair_mailbox.take(out) && out.a == 4U && out.b == 4U);
  CHECK(!pair_mailbox.take(out));

  pair_mailbox.post(Pair(5U, 5U));
  pair_mailbox.clear();
  CHECK(!pair_mailbox.take(out));
}

}  // namespace

int main() {
  test_spsc_basic_and_wraparound();
  test_spsc_in_place();
  test_byte_ring_wraparound_and_edges();
  test_byte_ring_matches_a_queue();
  test_isr_mailbox();
  return test::result();
}
