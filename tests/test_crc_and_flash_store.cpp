#include "check.hpp"
#include "mucore/chip/host/platform.hpp"
#include "mucore/core/crc.hpp"
#include "mucore/core/flash_store.hpp"

#include <cstddef>
#include <cstring>

namespace {

struct TestRecord {
    uint32_t magic = 0;
    uint16_t version = 0;
    uint16_t reserved = 0;
    uint32_t seq = 0;
    int32_t value = 0;
    uint32_t crc32_val = 0;

    static constexpr uint32_t kMagic = 0x54535431U;
    static constexpr uint16_t kVersion = 1;

    static TestRecord defaults()
    {
        TestRecord r{};
        r.magic = kMagic;
        r.version = kVersion;
        r.value = 10;
        r.update_crc();
        return r;
    }

    void clamp()
    {
        if (value < 0) value = 0;
        if (value > 100) value = 100;
    }

    void update_crc()
    {
        magic = kMagic;
        version = kVersion;
        reserved = 0;
        crc32_val = mucore::crc32(reinterpret_cast<const uint8_t*>(this), offsetof(TestRecord, crc32_val));
    }

    bool valid() const
    {
        if (magic != kMagic || version != kVersion) return false;
        return crc32_val == mucore::crc32(reinterpret_cast<const uint8_t*>(this), offsetof(TestRecord, crc32_val));
    }
};

}  // namespace

int main()
{
    using namespace mucore;

    // Standard IEEE 802.3 CRC-32 test vector "123456789" == 0xCBF43926.
    const char* vec = "123456789";
    CHECK(crc32(reinterpret_cast<const uint8_t*>(vec), 9) == 0xCBF43926U);

    host::MemoryFlash flash(2048, 2);
    TestRecord rec{};
    CHECK(!flash_store::load(flash, rec));
    CHECK(rec.value == 10);

    // Ping-pong save across page 0 -> page 1 -> page 0.
    rec.value = 42;
    CHECK(flash_store::save(flash, rec));
    CHECK(rec.seq == 1);

    rec.value = 77;
    CHECK(flash_store::save(flash, rec));
    CHECK(rec.seq == 2);

    TestRecord loaded{};
    CHECK(flash_store::load(flash, loaded));
    CHECK(loaded.seq == 2);
    CHECK(loaded.value == 77);

    // Corrupting the newer page (page 1) falls back cleanly to previous valid page (page 0, value 42).
    flash.raw_page(1)[0] ^= 0xFFU;
    CHECK(flash_store::load(flash, loaded));
    CHECK(loaded.seq == 1);
    CHECK(loaded.value == 42);

    // Erase restores defaults.
    CHECK(flash_store::erase(flash, loaded));
    CHECK(loaded.value == 10);
    CHECK(!flash_store::load(flash, loaded));

    return test::result();
}
