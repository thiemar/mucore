#pragma once

#include <cstdio>
#include <cstdlib>

namespace test {

inline int failures = 0;

inline void check(bool ok, const char* expr, const char* file, int line)
{
    if (!ok) {
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
        failures++;
    }
}

inline int result()
{
    if (failures > 0) {
        std::fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    return 0;
}

}  // namespace test

#define CHECK(expr) ::test::check(static_cast<bool>(expr), #expr, __FILE__, __LINE__)
