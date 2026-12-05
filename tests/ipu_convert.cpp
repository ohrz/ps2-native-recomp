// The SIMD colour conversion of the IPU (AVX2 or NEON, whichever the build has) against the plain version, and the IDCT against the
// plain 8 x 8 x 8 sums, and the two-level DCT tables against the flat tables, no game needed: ninja ps2iputest. Random macroblocks and alpha thresholds, RGB32 and RGB16 output.
#include <cstdio>

#include "ipu/ipu.hpp"

int main() {
    int bad = 0;
    for (unsigned seed = 1; seed <= 4; ++seed) bad += ps2::ipu::convert_check(seed * 2654435761u, 25000);
    std::printf("%s ps2iputest: %d of 200000 converted blocks differ from the plain version\n", bad ? "FAIL" : "PASS", bad);
    int bad_idct = 0;
    for (unsigned seed = 1; seed <= 4; ++seed) bad_idct += ps2::ipu::idct_check(seed * 2246822519u, 50000);
    std::printf("%s ps2iputest: %d of 200000 IDCT blocks differ from the plain sums\n", bad_idct ? "FAIL" : "PASS", bad_idct);
    const int bad_table = ps2::ipu::dct_table_check();
    std::printf("%s ps2iputest: %d of 131072 entries of the two-level DCT tables differ from the flat tables\n", bad_table ? "FAIL" : "PASS", bad_table);
    return bad || bad_idct || bad_table ? 1 : 0;
}
