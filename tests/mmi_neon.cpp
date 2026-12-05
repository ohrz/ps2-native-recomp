// The interleave and pack operations, the shifts by an immediate and QFSRV of mmi.hpp against the lane formulas of the EE
// manual, on random registers, also with the destination equal to a source. No game needed: ninja ps2mmitest.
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
    // The shifts by an immediate (also in place) and QFSRV for each shift amount, against the formulas of the EE manual
    for (int n = 0; n < 20000; ++n) {
        Reg128 s, t;
        for (int i = 0; i < 16; ++i) s.b[i] = next(), t.b[i] = next();
        const unsigned sa = next() & 31u;
        Reg128 want, got, in_place;
        auto check = [&](const char *name) {
            checks += 2;
            if (std::memcmp(&got, &want, 16) || std::memcmp(&in_place, &want, 16))
                if (bad++ < 5) std::printf("FAIL %s sa %u\n", name, sa);
        };
#define SHIFT(name, field, count, expr) \
        for (int i = 0; i < count; ++i) want.field[i] = (expr); \
        m::name(got, t, sa); \
        in_place = t; \
        m::name(in_place, in_place, sa); \
        check(#name);
        SHIFT(psllh, h, 8, static_cast<std::uint16_t>(t.h[i] << (sa & 15)))
        SHIFT(psrlh, h, 8, static_cast<std::uint16_t>(t.h[i] >> (sa & 15)))
        SHIFT(psrah, sh, 8, static_cast<std::int16_t>(t.sh[i] >> (sa & 15)))
        SHIFT(psllw, w, 4, t.w[i] << (sa & 31))
        SHIFT(psrlw, w, 4, t.w[i] >> (sa & 31))
        SHIFT(psraw, sw, 4, t.sw[i] >> (sa & 31))
#undef SHIFT
        for (unsigned q = 0; q < 16; ++q) {
            for (int i = 0; i < 16; ++i) want.b[i] = i + q < 16 ? t.b[i + q] : s.b[i + q - 16];  // the 32 bytes s:t shifted right by q bytes
            m::qfsrv(got, s, t, q + (n & 1 ? 16u : 0u));  // only the low 4 bits of SA count
            in_place = s;
            m::qfsrv(in_place, in_place, t, q);
            check("qfsrv");
        }
    }
    std::printf("%s ps2mmitest: %d of %d checks differ\n", bad ? "FAIL" : "PASS", bad, checks);
    return bad ? 1 : 0;
}
