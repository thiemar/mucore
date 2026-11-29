#include "check.hpp"
#include "mucore/core/spsc_ring.hpp"

int main()
{
    using namespace mucore;

    SpscRing<uint32_t, 4> r;
    CHECK(r.empty());
    CHECK(r.capacity() == 3);
    CHECK(r.free() == 3);

    CHECK(r.push(10));
    CHECK(r.push(20));
    CHECK(r.push(30));
    CHECK(!r.push(40));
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

    ByteRing<8> b;
    const uint8_t in[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    CHECK(b.write(in, sizeof(in)) == 7);
    uint8_t out[8]{};
    CHECK(b.read(out, 4) == 4);
    CHECK(out[0] == 1 && out[3] == 4);
    CHECK(b.size() == 3);
    b.clear();
    CHECK(b.empty());

    return test::result();
}
