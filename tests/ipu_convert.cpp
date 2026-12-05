// The SIMD colour conversion of the IPU (AVX2 or NEON, whichever the build has) against the plain version, no game needed:
// ninja ps2iputest. Random macroblocks and alpha thresholds, RGB32 and RGB16 output.
#include <cstdio>

#include "ipu/ipu.hpp"

int main() {
    int bad = 0;
    for (unsigned seed = 1; seed <= 4; ++seed) bad += ps2::ipu::convert_check(seed * 2654435761u, 25000);
    std::printf("%s ps2iputest: %d of 200000 converted blocks differ from the plain version\n", bad ? "FAIL" : "PASS", bad);
    return bad ? 1 : 0;
}
