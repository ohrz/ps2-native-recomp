// The operations of mmi.hpp (add, subtract, compare, minimum and maximum, logic, PCPYLD and PCPYUD, interleave and pack, the
// shifts by an immediate and QFSRV) and hld128 and hst128 of memory.hpp against the lane formulas of the EE manual, on random
// registers, also with the destination equal to a source. No game needed: ninja ps2mmitest.
#include <cstdio>
#include <cstring>

#include "ps2/memory.hpp"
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
REF(paddw, w, 4, s.w[i] + t.w[i])
REF(psubw, w, 4, s.w[i] - t.w[i])
REF(paddh, h, 8, static_cast<std::uint16_t>(s.h[i] + t.h[i]))
REF(psubh, h, 8, static_cast<std::uint16_t>(s.h[i] - t.h[i]))
REF(paddb, b, 16, static_cast<std::uint8_t>(s.b[i] + t.b[i]))
REF(psubb, b, 16, static_cast<std::uint8_t>(s.b[i] - t.b[i]))
REF(pcgtw, w, 4, s.sw[i] > t.sw[i] ? 0xFFFFFFFFu : 0u)
REF(pcgth, h, 8, static_cast<std::uint16_t>(s.sh[i] > t.sh[i] ? 0xFFFFu : 0u))
REF(pcgtb, b, 16, static_cast<std::uint8_t>(s.sb[i] > t.sb[i] ? 0xFFu : 0u))
REF(pceqw, w, 4, s.w[i] == t.w[i] ? 0xFFFFFFFFu : 0u)
REF(pceqh, h, 8, static_cast<std::uint16_t>(s.h[i] == t.h[i] ? 0xFFFFu : 0u))
REF(pceqb, b, 16, static_cast<std::uint8_t>(s.b[i] == t.b[i] ? 0xFFu : 0u))
REF(pmaxw, sw, 4, s.sw[i] > t.sw[i] ? s.sw[i] : t.sw[i])
REF(pminw, sw, 4, s.sw[i] < t.sw[i] ? s.sw[i] : t.sw[i])
REF(pmaxh, sh, 8, s.sh[i] > t.sh[i] ? s.sh[i] : t.sh[i])
REF(pminh, sh, 8, s.sh[i] < t.sh[i] ? s.sh[i] : t.sh[i])
REF(pand, d, 2, s.d[i] & t.d[i])
REF(por, d, 2, s.d[i] | t.d[i])
REF(pxor, d, 2, s.d[i] ^ t.d[i])
REF(pnor, d, 2, ~(s.d[i] | t.d[i]))
REF(pcpyld, d, 2, i ? s.d[0] : t.d[0])
REF(pcpyud, d, 2, i ? t.d[1] : s.d[1])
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
                          {"pinth", m::pinth, ref_pinth},    {"pinteh", m::pinteh, ref_pinteh},
#define CASE(name) {#name, m::name, ref_##name}
                          CASE(paddw), CASE(psubw), CASE(paddh), CASE(psubh), CASE(paddb), CASE(psubb), CASE(pcgtw), CASE(pcgth),
                          CASE(pcgtb), CASE(pceqw), CASE(pceqh), CASE(pceqb), CASE(pmaxw), CASE(pminw), CASE(pmaxh), CASE(pminh),
                          CASE(pand), CASE(por), CASE(pxor), CASE(pnor), CASE(pcpyld), CASE(pcpyud)};
#undef CASE
    int bad = 0, checks = 0;
    for (const Case &c : cases) {
        for (int n = 0; n < 20000; ++n) {
            Reg128 s, t, want, got;
            for (int i = 0; i < 16; ++i) s.b[i] = next(), t.b[i] = next();
            if (n & 1)  // equal lanes for the compare operations: a part of the bytes of t is equal to s
                for (int i = 0; i < 16; ++i)
                    if (next() & 1) t.b[i] = s.b[i];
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
    // hld128 and hst128 at each byte offset: the same bytes as memcpy
    for (int n = 0; n < 2000; ++n) {
        std::uint8_t memory[48], copy[48];
        for (std::uint8_t &b : memory) b = next();
        std::memcpy(copy, memory, sizeof memory);
        const unsigned at = n % 32u;
        Reg128 r, want;
        ps2::hld128(memory + at, r);
        std::memcpy(&want, memory + at, 16);
        for (int i = 0; i < 16; ++i) r.b[i] ^= 0x5Au, want.b[i] ^= 0x5Au;
        ps2::hst128(memory + (31u - at), r);
        std::memcpy(copy + (31u - at), &want, 16);
        checks += 1;
        if (std::memcmp(memory, copy, sizeof memory))
            if (bad++ < 5) std::printf("FAIL hld128 and hst128 at %u\n", at);
    }
    std::printf("%s ps2mmitest: %d of %d checks differ\n", bad ? "FAIL" : "PASS", bad, checks);
    return bad ? 1 : 0;
}
