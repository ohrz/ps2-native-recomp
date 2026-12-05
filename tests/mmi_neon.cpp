// The interleave and pack operations of mmi.hpp (NEON on AArch64, lane loops elsewhere) against the lane formulas of the
// EE manual, on random registers, also with the destination equal to a source. No game needed: ninja ps2mmitest.
#include <cstdio>
#include <cstring>

#include "ps2/mmi.hpp"

using ps2::Reg128;

namespace {

#define REF(name, field, count, expr) \
    void ref_##name(Reg128 &d, const Reg128 &s, const Reg128 &t) { \
        Reg128 r; \
        for (int i = 0; i < count; ++i) r.field[i] = (expr); \
        d = r; \
    }
REF(pextlw, w, 4, (i & 1) ? s.w[i >> 1] : t.w[i >> 1])
REF(pextuw, w, 4, (i & 1) ? s.w[2 + (i >> 1)] : t.w[2 + (i >> 1)])
REF(pextlh, h, 8, (i & 1) ? s.h[i >> 1] : t.h[i >> 1])
REF(pextuh, h, 8, (i & 1) ? s.h[4 + (i >> 1)] : t.h[4 + (i >> 1)])
REF(pextlb, b, 16, (i & 1) ? s.b[i >> 1] : t.b[i >> 1])
REF(pextub, b, 16, (i & 1) ? s.b[8 + (i >> 1)] : t.b[8 + (i >> 1)])
REF(ppacw, w, 4, i < 2 ? t.w[i * 2] : s.w[(i - 2) * 2])
REF(ppach, h, 8, i < 4 ? t.h[i * 2] : s.h[(i - 4) * 2])
REF(ppacb, b, 16, i < 8 ? t.b[i * 2] : s.b[(i - 8) * 2])
REF(pinth, h, 8, (i & 1) ? s.h[4 + (i >> 1)] : t.h[i >> 1])
REF(pinteh, h, 8, (i & 1) ? s.h[i & ~1] : t.h[i & ~1])
#undef REF

using Op = void (*)(Reg128 &, const Reg128 &, const Reg128 &);
struct Case {
    const char *name;
    Op got, want;
};

std::uint32_t g_x = 0x12345678u;
std::uint8_t next() {
    g_x ^= g_x << 13;
    g_x ^= g_x >> 17;
    g_x ^= g_x << 5;
    return static_cast<std::uint8_t>(g_x);
}

}  // namespace

int main() {
    namespace m = ps2::mmi;
    const Case cases[] = {{"pextlw", m::pextlw, ref_pextlw}, {"pextuw", m::pextuw, ref_pextuw}, {"pextlh", m::pextlh, ref_pextlh},
                          {"pextuh", m::pextuh, ref_pextuh}, {"pextlb", m::pextlb, ref_pextlb}, {"pextub", m::pextub, ref_pextub},
                          {"ppacw", m::ppacw, ref_ppacw},    {"ppach", m::ppach, ref_ppach},    {"ppacb", m::ppacb, ref_ppacb},
                          {"pinth", m::pinth, ref_pinth},    {"pinteh", m::pinteh, ref_pinteh}};
    int bad = 0, checks = 0;
    for (const Case &c : cases) {
        for (int n = 0; n < 20000; ++n) {
            Reg128 s, t, want, got;
            for (int i = 0; i < 16; ++i) s.b[i] = next(), t.b[i] = next();
            c.want(want, s, t);
            c.got(got, s, t);
            Reg128 d1 = s, d2 = t;  // the destination is also a source
            c.got(d1, d1, t);
            c.got(d2, s, d2);
            checks += 3;
            if (std::memcmp(&got, &want, 16) || std::memcmp(&d1, &want, 16) || std::memcmp(&d2, &want, 16)) {
                if (bad++ < 5) std::printf("FAIL %s\n", c.name);
            }
        }
    }
    std::printf("%s ps2mmitest: %d of %d checks differ\n", bad ? "FAIL" : "PASS", bad, checks);
    return bad ? 1 : 0;
}
