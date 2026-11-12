#include "raster.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <cstdlib>
#include <cstring>

namespace ps2::gs::raster {

namespace {

struct Setup {
    bool iip, tme, fge, abe, fst;
    std::uint32_t fbp, fbw, fpsm, fbmsk;
    std::uint32_t zbp, zpsm;
    bool zmsk;
    bool ate, date, datm, zte;
    int atst, afail, ztst;
    std::uint32_t aref;
    int a, b, c, d;
    std::uint32_t fix;
    bool pabe, colclamp, fba;
    int scax0, scax1, scay0, scay1;
    int ofx, ofy;
    std::uint32_t tbp, tbw, tpsm, tw, th, cpsm, csa;
    bool tcc, bilinear;
    int tfx, wms, wmt;
    std::uint32_t minu, maxu, minv, maxv;
    std::uint32_t ta0, ta1;
    bool aem;
    std::uint32_t fogcol;
    int scanmsk;
    const std::uint32_t *clut;
};

struct Attr {
    float r, g, b, a, s, t, q, f;
    double z;
};

int clamp255(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

std::uint32_t expand16(std::uint32_t c, const Setup &s) {
    const std::uint32_t r = (c & 0x1Fu) << 3, g = ((c >> 5) & 0x1Fu) << 3, b = ((c >> 10) & 0x1Fu) << 3;
    std::uint32_t a;
    if (c & 0x8000u) a = s.ta1;
    else a = (s.aem && !(c & 0x7FFFu)) ? 0u : s.ta0;
    return r | (g << 8) | (b << 16) | (a << 24);
}

std::uint32_t fetch(const Setup &s, int x, int y) {
    const auto wrap = [](int v, int size, int mode, std::uint32_t min, std::uint32_t max) {
        switch (mode) {
        case 0: return v & (size - 1);
        case 1: return std::clamp(v, 0, size - 1);
        case 2: return std::clamp(v, static_cast<int>(min), static_cast<int>(max));
        default: return static_cast<int>((static_cast<std::uint32_t>(v) & min) | max);
        }
    };
    x = wrap(x, 1 << s.tw, s.wms, s.minu, s.maxu);
    y = wrap(y, 1 << s.th, s.wmt, s.minv, s.maxv);
    ovl::tex = true;
    const std::uint32_t raw = read_pixel(s.tpsm, s.tbp, s.tbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
    ovl::tex = false;
    switch (s.tpsm) {
    case PSMCT32: case PSMZ32: return raw;
    case PSMCT24: case PSMZ24: return (raw & 0xFFFFFFu) | (((s.aem && !(raw & 0xFFFFFFu)) ? 0u : s.ta0) << 24);
    case PSMCT16: case PSMCT16S: case PSMZ16: case PSMZ16S: return expand16(raw, s);
    case PSMT8: case PSMT8H: {
        const std::uint32_t e = s.clut[raw & 255u];
        return s.cpsm == PSMCT32 || s.cpsm == PSMCT24 ? e : expand16(e, s);
    }
    case PSMT4: case PSMT4HL: case PSMT4HH: {
        const std::uint32_t e = s.clut[((s.csa & 15u) * 16u + (raw & 15u)) & 511u];
        return s.cpsm == PSMCT32 || s.cpsm == PSMCT24 ? e : expand16(e, s);
    }
    default: return raw;
    }
}

std::uint32_t sample(const Setup &s, float u, float v) {
    if (!s.bilinear) return fetch(s, static_cast<int>(std::floor(u)), static_cast<int>(std::floor(v)));
    u -= 0.5f;
    v -= 0.5f;
    const int x0 = static_cast<int>(std::floor(u)), y0 = static_cast<int>(std::floor(v));
    const float fx = u - static_cast<float>(x0), fy = v - static_cast<float>(y0);
    const std::uint32_t c00 = fetch(s, x0, y0), c10 = fetch(s, x0 + 1, y0), c01 = fetch(s, x0, y0 + 1), c11 = fetch(s, x0 + 1, y0 + 1);
    std::uint32_t out = 0;
    // PS2_GS_LIN_FIXED=N (N from 1 to 8): fixed point filter with N fraction bits in each weight. The two horizontal steps
    // are exact. Only the last step rounds to the nearest integer. This is the reference of the fixed point filter of the
    // FPGA GS (fpga-recomp PLAN D17). PS2_GS_LIN_FIXED=T: 4 fraction bits and each step truncates (experiment).
    static const int fixed = [] {
        const char *e = std::getenv("PS2_GS_LIN_FIXED");
        return !e ? 0 : *e == 'T' ? -1 : (*e >= '1' && *e <= '8') ? *e - '0' : 0;
    }();
    if (fixed < 0) {
        const int wx = static_cast<int>(fx * 16.0f), wy = static_cast<int>(fy * 16.0f);
        for (int ch = 0; ch < 32; ch += 8) {
            const int a = static_cast<int>((c00 >> ch) & 0xFFu), b = static_cast<int>((c10 >> ch) & 0xFFu);
            const int c = static_cast<int>((c01 >> ch) & 0xFFu), d = static_cast<int>((c11 >> ch) & 0xFFu);
            const int top = a + (((b - a) * wx) >> 4), bottom = c + (((d - c) * wx) >> 4);
            out |= static_cast<std::uint32_t>(top + (((bottom - top) * wy) >> 4)) << ch;
        }
        return out;
    }
    if (fixed > 0) {
        const int n = fixed, one = 1 << n;
        const int wx = static_cast<int>(fx * static_cast<float>(one)), wy = static_cast<int>(fy * static_cast<float>(one));
        for (int ch = 0; ch < 32; ch += 8) {
            const int a = static_cast<int>((c00 >> ch) & 0xFFu), b = static_cast<int>((c10 >> ch) & 0xFFu);
            const int c = static_cast<int>((c01 >> ch) & 0xFFu), d = static_cast<int>((c11 >> ch) & 0xFFu);
            const int top = a * one + (b - a) * wx, bottom = c * one + (d - c) * wx;          // value * 2^n, exact
            const int r = (top * one + (bottom - top) * wy + (1 << (2 * n - 1))) >> (2 * n);   // 0 to 255
            out |= static_cast<std::uint32_t>(r) << ch;
        }
        return out;
    }
    for (int ch = 0; ch < 32; ch += 8) {
        const float a = static_cast<float>((c00 >> ch) & 0xFFu), b = static_cast<float>((c10 >> ch) & 0xFFu);
        const float c = static_cast<float>((c01 >> ch) & 0xFFu), d = static_cast<float>((c11 >> ch) & 0xFFu);
        const float top = a + (b - a) * fx, bottom = c + (d - c) * fx;
        out |= static_cast<std::uint32_t>(std::clamp(top + (bottom - top) * fy + 0.5f, 0.0f, 255.0f)) << ch;
    }
    return out;
}

std::uint32_t read_frame(const Setup &s, int x, int y) {
    const std::uint32_t raw = read_pixel(s.fpsm, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
    switch (s.fpsm) {
    case PSMCT24: return raw | 0x80000000u;
    case PSMCT16: case PSMCT16S:
        return ((raw & 0x1Fu) << 3) | (((raw >> 5) & 0x1Fu) << 11) | (((raw >> 10) & 0x1Fu) << 19) | ((raw & 0x8000u) ? 0x80000000u : 0u);
    default: return raw;
    }
}

void write_frame(const Setup &s, int x, int y, std::uint32_t c, std::uint32_t mask) {
    switch (s.fpsm) {
    case PSMCT16: case PSMCT16S: {
        const std::uint32_t old = read_pixel(s.fpsm, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
        const auto pack = [](std::uint32_t v) {
            return ((v >> 3) & 0x1Fu) | (((v >> 11) & 0x1Fu) << 5) | (((v >> 19) & 0x1Fu) << 10) | ((v & 0x80000000u) ? 0x8000u : 0u);
        };
        const std::uint32_t m16 = pack(mask) | ((mask & 0x80000000u) ? 0x8000u : 0u);
        write_pixel(s.fpsm, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y), (pack(c) & ~m16) | (old & m16));
        break;
    }
    case PSMCT24: {
        const std::uint32_t old = read_pixel(PSMCT32, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
        const std::uint32_t m = mask | 0xFF000000u;
        write_pixel(PSMCT32, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y), (c & ~m) | (old & m));
        break;
    }
    default: {
        if (mask) {
            const std::uint32_t old = read_pixel(s.fpsm, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
            c = (c & ~mask) | (old & mask);
        }
        write_pixel(s.fpsm, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y), c);
        break;
    }
    }
}

std::uint32_t z_max(std::uint32_t psm) {
    switch (psm) {
    case PSMZ24: return 0xFFFFFFu;
    case PSMZ16: case PSMZ16S: return 0xFFFFu;
    default: return 0xFFFFFFFFu;
    }
}

// Returns what became of the pixel, for the pixel history.
const char *shade(const Setup &s, int x, int y, const Attr &at) {
    if (x < s.scax0 || x > s.scax1 || y < s.scay0 || y > s.scay1) return "outside the scissor";
    if (s.scanmsk == 2 && !(y & 1)) return "scanmsk";
    if (s.scanmsk == 3 && (y & 1)) return "scanmsk";

    const std::uint32_t zmax = z_max(s.zpsm);
    const double zf = std::clamp(at.z, 0.0, static_cast<double>(zmax));
    const std::uint32_t z = static_cast<std::uint32_t>(zf);

    int r = static_cast<int>(at.r), g = static_cast<int>(at.g), b = static_cast<int>(at.b), a = static_cast<int>(at.a);
    if (s.tme) {
        float u, v;
        if (s.fst) {
            u = at.s / 16.0f;
            v = at.t / 16.0f;
        } else {
            const float q = at.q != 0.0f ? at.q : 1.0f;
            u = at.s / q * static_cast<float>(1 << s.tw);
            v = at.t / q * static_cast<float>(1 << s.th);
        }
        const std::uint32_t t = sample(s, u, v);
        const int tr = static_cast<int>(t & 0xFFu), tg = static_cast<int>((t >> 8) & 0xFFu), tb = static_cast<int>((t >> 16) & 0xFFu), ta = static_cast<int>(t >> 24);
        switch (s.tfx) {
        case 0:
            r = clamp255((tr * r) >> 7);
            g = clamp255((tg * g) >> 7);
            b = clamp255((tb * b) >> 7);
            a = s.tcc ? clamp255((ta * a) >> 7) : a;
            break;
        case 1:
            r = tr; g = tg; b = tb;
            a = s.tcc ? ta : a;
            break;
        case 2:
            r = clamp255(((tr * r) >> 7) + a);
            g = clamp255(((tg * g) >> 7) + a);
            b = clamp255(((tb * b) >> 7) + a);
            a = s.tcc ? clamp255(ta + a) : a;
            break;
        default:
            r = clamp255(((tr * r) >> 7) + a);
            g = clamp255(((tg * g) >> 7) + a);
            b = clamp255(((tb * b) >> 7) + a);
            a = s.tcc ? ta : a;
            break;
        }
    }
    if (s.fge) {
        const int f = static_cast<int>(at.f);
        const int fr = static_cast<int>(s.fogcol & 0xFFu), fg = static_cast<int>((s.fogcol >> 8) & 0xFFu), fb = static_cast<int>((s.fogcol >> 16) & 0xFFu);
        r = (f * r + (255 - f) * fr) >> 8;
        g = (f * g + (255 - f) * fg) >> 8;
        b = (f * b + (255 - f) * fb) >> 8;
    }

    bool write_fb = true, write_z = !s.zmsk, write_alpha = true;
    if (s.ate) {
        bool pass;
        const std::uint32_t av = static_cast<std::uint32_t>(a);
        switch (s.atst) {
        case 0: pass = false; break;
        case 1: pass = true; break;
        case 2: pass = av < s.aref; break;
        case 3: pass = av <= s.aref; break;
        case 4: pass = av == s.aref; break;
        case 5: pass = av >= s.aref; break;
        case 6: pass = av > s.aref; break;
        default: pass = av != s.aref; break;
        }
        if (!pass) {
            switch (s.afail) {
            case 0: return "alpha test failed, nothing written";
            case 1: write_z = false; break;
            case 2: write_fb = false; break;
            default: write_z = false; write_alpha = false; break;
            }
        }
    }

    std::uint32_t dst = 0;
    bool have_dst = false;
    if (s.date) {
        dst = read_frame(s, x, y);
        have_dst = true;
        const bool bit = (s.fpsm == PSMCT16 || s.fpsm == PSMCT16S) ? (dst & 0x80000000u) != 0 : (dst & 0x80000000u) != 0;
        if (bit != s.datm) return "destination alpha test failed";
    }

    if (s.zte) {
        const std::uint32_t old = read_pixel(s.zpsm, s.zbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y)) & zmax;
        bool pass;
        switch (s.ztst) {
        case 0: pass = false; break;
        case 1: pass = true; break;
        case 2: pass = z >= old; break;
        default: pass = z > old; break;
        }
        if (!pass) return "depth test failed";
    }

    if (write_fb) {
        if (s.abe && (!s.pabe || (a & 0x80))) {
            if (!have_dst) dst = read_frame(s, x, y);
            const int cd[3] = {static_cast<int>(dst & 0xFFu), static_cast<int>((dst >> 8) & 0xFFu), static_cast<int>((dst >> 16) & 0xFFu)};
            const int cs[3] = {r, g, b};
            const int ad = static_cast<int>(dst >> 24);
            const int cc = s.c == 0 ? a : s.c == 1 ? ad : static_cast<int>(s.fix);
            int out[3];
            for (int i = 0; i < 3; ++i) {
                const int av = s.a == 0 ? cs[i] : s.a == 1 ? cd[i] : 0;
                const int bv = s.b == 0 ? cs[i] : s.b == 1 ? cd[i] : 0;
                const int dv = s.d == 0 ? cs[i] : s.d == 1 ? cd[i] : 0;
                const int v = (((av - bv) * cc) >> 7) + dv;
                out[i] = s.colclamp ? clamp255(v) : (v & 0xFF);
            }
            r = out[0];
            g = out[1];
            b = out[2];
        } else if (!s.colclamp) {
            r &= 0xFF;
            g &= 0xFF;
            b &= 0xFF;
        }
        std::uint32_t out_a = static_cast<std::uint32_t>(a & 0xFF);
        if (s.fba) out_a |= 0x80u;
        std::uint32_t mask = s.fbmsk;
        if (!write_alpha) mask |= 0xFF000000u;
        write_frame(s, x, y, static_cast<std::uint32_t>(r) | (static_cast<std::uint32_t>(g) << 8) | (static_cast<std::uint32_t>(b) << 16) | (out_a << 24), mask);
    }
    if (write_z && s.zte) {
        if (s.zpsm == PSMZ24) {
            write_pixel(PSMZ24, s.zbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y), z);
        } else {
            write_pixel(s.zpsm, s.zbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y), z);
        }
    }
    return write_fb ? "drawn" : "alpha test failed, depth only";
}

// PS2_GS_PIXSTAT: class of the current primitive (see raster.hpp)
bool g_pix_on = false;
int g_pix_cls = 0;
std::uint64_t g_pix[4][3][2] = {};
std::uint64_t g_pix_prims[4][3][2] = {};
std::uint64_t g_pix_box[4][3][2] = {};  // positions of the box of each triangle (the scan positions of the FPGA GS)
std::uint64_t g_pix_vsyncs = 0;         // vsyncs that pixel_vsync() counted
std::uint64_t g_pix_from = 0, g_pix_to = ~0ull;  // PS2_GS_PIXSTAT_WIN=A,B: count only after vsync A up to vsync B

// PS2_GS_OVLSTAT=1: for each textured primitive, count the pixels with a texel read of a word that an earlier pixel
// of the same primitive wrote (a true order between the pixels), by the distance in pixels. "own" counts the pixels
// that write a word that they read as a texel. The table has one line for each kind of primitive.
struct OvlCount {
    std::uint64_t prims = 0, prims_conf = 0, pixels = 0, pixels_in_conf = 0, own = 0;
    std::uint64_t hist[6] = {};
};
OvlCount g_ovl_cur;
std::map<std::string, OvlCount> g_ovl_tab;

void plot(const Setup &s, int x, int y, const Attr &at) {
    if (g_pix_on) [[unlikely]] if (g_pix_vsyncs >= g_pix_from && g_pix_vsyncs < g_pix_to) ++g_pix[g_pix_cls][s.tme ? (s.bilinear ? 2 : 1) : 0][s.abe ? 1 : 0];
    if (g_probe.on) [[unlikely]] {
        static const char *spec = std::getenv("PS2_TRACE_PIXEL");
        static const int px = spec ? std::atoi(spec) : -1, py = spec && std::strchr(spec, ',') ? std::atoi(std::strchr(spec, ',') + 1) : -1;
        if (x == px && y == py) {
            const std::uint32_t before = read_pixel(s.fpsm, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
            const std::uint32_t zbefore = read_pixel(s.zpsm, s.zbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y)) & z_max(s.zpsm);
            const char *what = shade(s, x, y, at);
            const std::uint32_t after = read_pixel(s.fpsm, s.fbp, s.fbw, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
            std::fprintf(stderr, "[gs-pixel] f%llu #%llu %d,%d fbp %X psm %02X: %s | pixel %08X -> %08X | z %.1f, buffer %X | rgba %.3f,%.3f,%.3f,%.3f stq %g,%g,%g\n",
                         static_cast<unsigned long long>(g_probe.frame), static_cast<unsigned long long>(g_probe.number), x, y, s.fbp, s.fpsm, what, before, after, at.z,
                         zbefore, at.r, at.g, at.b, at.a, at.s, at.t, at.q);
            return;
        }
    }
    if (ovl::on) [[unlikely]] {
        ++ovl::serial;
        ovl::rd_n = 0;
        ovl::min_dist = ~0u;
        ovl::own = false;
        shade(s, x, y, at);
        ++g_ovl_cur.pixels;
        if (ovl::own) ++g_ovl_cur.own;
        if (ovl::min_dist != ~0u) {
            const std::uint32_t d = ovl::min_dist;
            ++g_ovl_cur.hist[d <= 1 ? 0 : d <= 4 ? 1 : d <= 16 ? 2 : d <= 64 ? 3 : d <= 256 ? 4 : 5];
        }
        return;
    }
    shade(s, x, y, at);
}

Setup make_setup(const State &st) {
    Setup s{};
    std::uint64_t attr = st.prim;
    if (!(st.prmodecont & 1u)) attr = (st.prim & 7u) | (st.prmode & ~7ull);
    s.iip = attr & 0x8u;
    s.tme = attr & 0x10u;
    s.fge = attr & 0x20u;
    s.abe = attr & 0x40u;
    s.fst = attr & 0x100u;
    const Context &c = st.ctx[(attr >> 9) & 1u];
    s.fbp = (static_cast<std::uint32_t>(c.frame) & 0x1FFu) * 32u;
    s.fbw = static_cast<std::uint32_t>(c.frame >> 16) & 0x3Fu;
    s.fpsm = static_cast<std::uint32_t>(c.frame >> 24) & 0x3Fu;
    s.fbmsk = static_cast<std::uint32_t>(c.frame >> 32);
    s.zbp = (static_cast<std::uint32_t>(c.zbuf) & 0x1FFu) * 32u;
    s.zpsm = 0x30u | (static_cast<std::uint32_t>(c.zbuf >> 24) & 0xFu);
    s.zmsk = (c.zbuf >> 32) & 1u;
    s.ate = c.test & 1u;
    s.atst = static_cast<int>(c.test >> 1) & 7;
    s.aref = static_cast<std::uint32_t>(c.test >> 4) & 0xFFu;
    s.afail = static_cast<int>(c.test >> 12) & 3;
    s.date = (c.test >> 14) & 1u;
    s.datm = (c.test >> 15) & 1u;
    s.zte = (c.test >> 16) & 1u;
    s.ztst = static_cast<int>(c.test >> 17) & 3;
    s.a = static_cast<int>(c.alpha) & 3;
    s.b = static_cast<int>(c.alpha >> 2) & 3;
    s.c = static_cast<int>(c.alpha >> 4) & 3;
    s.d = static_cast<int>(c.alpha >> 6) & 3;
    s.fix = static_cast<std::uint32_t>(c.alpha >> 32) & 0xFFu;
    s.pabe = st.pabe & 1u;
    s.colclamp = st.colclamp & 1u;
    s.fba = c.fba & 1u;
    s.scax0 = static_cast<int>(c.scissor & 0x7FFu);
    s.scax1 = static_cast<int>((c.scissor >> 16) & 0x7FFu);
    s.scay0 = static_cast<int>((c.scissor >> 32) & 0x7FFu);
    s.scay1 = static_cast<int>((c.scissor >> 48) & 0x7FFu);
    s.ofx = static_cast<int>(c.xyoffset & 0xFFFFu);
    s.ofy = static_cast<int>((c.xyoffset >> 32) & 0xFFFFu);
    s.tbp = static_cast<std::uint32_t>(c.tex0) & 0x3FFFu;
    s.tbw = static_cast<std::uint32_t>(c.tex0 >> 14) & 0x3Fu;
    s.tpsm = static_cast<std::uint32_t>(c.tex0 >> 20) & 0x3Fu;
    s.tw = std::min<std::uint32_t>(static_cast<std::uint32_t>(c.tex0 >> 26) & 0xFu, 10u);
    s.th = std::min<std::uint32_t>(static_cast<std::uint32_t>(c.tex0 >> 30) & 0xFu, 10u);
    s.tcc = (c.tex0 >> 34) & 1u;
    s.tfx = static_cast<int>(c.tex0 >> 35) & 3;
    s.cpsm = static_cast<std::uint32_t>(c.tex0 >> 51) & 0xFu;
    s.csa = static_cast<std::uint32_t>(c.tex0 >> 56) & 0x1Fu;
    s.bilinear = (c.tex1 >> 5) & 1u;
    s.wms = static_cast<int>(c.clamp) & 3;
    s.wmt = static_cast<int>(c.clamp >> 2) & 3;
    s.minu = static_cast<std::uint32_t>(c.clamp >> 4) & 0x3FFu;
    s.maxu = static_cast<std::uint32_t>(c.clamp >> 14) & 0x3FFu;
    s.minv = static_cast<std::uint32_t>(c.clamp >> 24) & 0x3FFu;
    s.maxv = static_cast<std::uint32_t>(c.clamp >> 34) & 0x3FFu;
    s.ta0 = static_cast<std::uint32_t>(st.texa) & 0xFFu;
    s.aem = (st.texa >> 15) & 1u;
    s.ta1 = static_cast<std::uint32_t>(st.texa >> 32) & 0xFFu;
    s.fogcol = static_cast<std::uint32_t>(st.fogcol) & 0xFFFFFFu;
    s.scanmsk = static_cast<int>(st.scanmsk) & 3;
    s.clut = st.clut;
    return s;
}

Attr attr_of(const Setup &s, const Vertex &v) {
    Attr a;
    a.r = v.r;
    a.g = v.g;
    a.b = v.b;
    a.a = v.a;
    if (s.fst) {
        a.s = static_cast<float>(v.u);
        a.t = static_cast<float>(v.v);
        a.q = 1.0f;
    } else {
        a.s = v.s;
        a.t = v.t;
        a.q = v.q;
    }
    a.f = v.f;
    a.z = static_cast<double>(v.z);
    return a;
}

// Colour, fog and depth are the first vertex's value plus the weighted differences to the others, so a value that is the
// same at all three vertices (flat shading, one colour, no fog) comes out exactly, as on the GS. Summing a*wa + b*wb + c*wc
// instead gives 254.99 for 255 now and then, which truncates to 254: God of War II counts its shadow volumes with +1 and -1
// (0x01 and 0xFF) colours added into the green channel, and those slips left dots in every shadow.
Attr lerp3(const Attr &a, const Attr &b, const Attr &c, float wa, float wb, float wc) {
    Attr r;
    r.r = a.r + (b.r - a.r) * wb + (c.r - a.r) * wc;
    r.g = a.g + (b.g - a.g) * wb + (c.g - a.g) * wc;
    r.b = a.b + (b.b - a.b) * wb + (c.b - a.b) * wc;
    r.a = a.a + (b.a - a.a) * wb + (c.a - a.a) * wc;
    r.s = a.s * wa + b.s * wb + c.s * wc;
    r.t = a.t * wa + b.t * wb + c.t * wc;
    r.q = a.q * wa + b.q * wb + c.q * wc;
    r.f = a.f + (b.f - a.f) * wb + (c.f - a.f) * wc;
    r.z = a.z + (b.z - a.z) * wb + (c.z - a.z) * wc;
    return r;
}

// PS2_GS_TRI_FIXED=1 (or VB,PF,DB,CF,RB): integer model of the attribute path of a triangle. It is the reference of the
// DDA lanes of the FPGA GS (fpga-recomp PLAN_PERFROMANCE S5). The coverage does not change. Only integer operations
// follow, thus hardware can give the same bits. X, Y are the vertex positions minus XYOFFSET in 1/16 pixel.
//   A  = (X1 - X0) * (Y2 - Y0) - (X2 - X0) * (Y1 - Y0)         area, not 0
//   n  = number of bits of |A|,  R = floor(2^(RB + n - 1) / |A|)   reciprocal, RB = 24, 2^(RB - 1) < R <= 2^RB
// Each attribute c (integers c0, c1, c2, F fraction bits) is a plane:
//   NX = (c0 - c2) * (Y1 - Y2) + (c1 - c2) * (Y2 - Y0),   NY = (c0 - c2) * (X2 - X1) + (c1 - c2) * (X0 - X2)
//   DX = round(sign(A) * NX * R / 2^(RB + n - 1 - F - 4)),  DY the same with NY        (step for one pixel)
//   O  = c2 * 2^F + floor((DX * (16 * minx - X2) + DY * (16 * miny - Y2)) / 16)       (value at the pixel minx, miny)
//   value(x, y) = O + (x - minx) * DX + (y - miny) * DY                                (hardware: one add for each pixel)
// A value that is the same at the three vertices has DX = DY = 0, thus it is exact (see lerp3).
// Each plane has a word of W bits: DX, DY, O and the value are two's complement numbers modulo 2^W. Thus hardware
// needs only W bits (W + 4 bits of DX and DY for O). The value of a pixel is the signed number of W bits.
//   Colour, fog: F = CF (12), W = F + 12. The pixel value is floor(value / 2^F), clamped to 0..255.
//   Z:           F = 16, W = 52. The pixel value is floor(value / 2^16), clamped to 0..2^32 - 1.
//   U, V (FST):  F = CF, W = F + 16. The coordinate with 8 fraction bits is U8 = floor(value / 2^(F - 4)).
//   S, T, Q:     A float that is not a normal number (0, denormal, infinity, NaN) counts as 0. 2^ex is the first power
//                of 2 above the largest of the 9 absolute values. c = trunc(value * 2^(VB - ex)), VB = 24, |c| < 2^24.
//                F = PF (12), W = VB + PF + 4. The divider uses floor(value / 2^(VB + PF - DB)), DB = 24. A Q of 0
//                becomes 1. U8 = floor(S * 2^(TW + 8) / Q), V8 = floor(T * 2^(TH + 8) / Q), each clamped to
//                -2^23..2^23 - 1 (texel coordinate with 8 fraction bits).
// PS2_GS_PIXSTAT: the register state of the textured triangles (primitives and box pixels for each state)
std::map<std::string, std::pair<std::uint64_t, std::uint64_t>> g_tri_state;
void tri_state(const Setup &s, std::uint64_t box) {
    char k[200];
    std::snprintf(k, sizeof k, "tpsm %02X %s %s tfx %d tcc %d wm %d%d tw %u th %u | fpsm %02X fbmsk %08X | zte %d ztst %d zpsm %02X zmsk %d | ate %d atst %d afail %d "
                  "date %d | abe %d abcd %d%d%d%d | iip %d fge %d", s.tpsm, s.bilinear ? "lin" : "near", s.fst ? "fst" : "stq", s.tfx, s.tcc, s.wms, s.wmt,
                  s.tw, s.th, s.fpsm, s.fbmsk, s.zte, s.ztst, s.zpsm, s.zmsk, s.ate, s.atst, s.afail, s.date, s.abe, s.a, s.b, s.c, s.d, s.iip, s.fge);
    auto &e = g_tri_state[k];
    ++e.first;
    e.second += box;
}

struct TriFixed {
    bool on = false;
    int vb = 24, pf = 12, db = 24, cf = 12, rb = 24;
};
const TriFixed &tri_fixed() {
    static const TriFixed f = [] {
        TriFixed r;
        if (const char *e = std::getenv("PS2_GS_TRI_FIXED")) {
            r.on = true;
            if (std::strchr(e, ',')) std::sscanf(e, "%d,%d,%d,%d,%d", &r.vb, &r.pf, &r.db, &r.cf, &r.rb);
            if (r.vb < 8 || r.vb > 36 || r.pf < 0 || r.pf > 20 || r.db < 4 || r.db > r.vb + r.pf || r.cf < 4 || r.cf > 24 || r.rb < 8 || r.rb > 40)
                r.on = false;
        }
        return r;
    }();
    return f;
}
using I128 = __int128;
struct Plane {
    std::uint64_t o, dx, dy;   // modulo 2^64, the low W bits count
    int w;
    // the signed value of W bits at the pixel (x, y) relative to the origin pixel
    std::int64_t at(int x, int y) const {
        const std::uint64_t v = o + static_cast<std::uint64_t>(x) * dx + static_cast<std::uint64_t>(y) * dy;
        return static_cast<std::int64_t>(v << (64 - w)) >> (64 - w);
    }
};
// arithmetic shift right with the round to the nearest integer (sh > 0), or a shift left
std::int64_t shr_round(I128 v, int sh) {
    if (sh <= 0) return static_cast<std::int64_t>(v << -sh);
    return static_cast<std::int64_t>((v + (static_cast<I128>(1) << (sh - 1))) >> sh);
}
std::int64_t floor_div(I128 n, std::int64_t d) {
    I128 q = n / d;
    if ((n % d != 0) && ((n < 0) != (d < 0))) --q;
    return static_cast<std::int64_t>(q);
}

void triangle(const Setup &s, const Vertex *v, bool box = false) {
    const float x0 = (static_cast<float>(v[0].x) - static_cast<float>(s.ofx)) / 16.0f, y0 = (static_cast<float>(v[0].y) - static_cast<float>(s.ofy)) / 16.0f;
    const float x1 = (static_cast<float>(v[1].x) - static_cast<float>(s.ofx)) / 16.0f, y1 = (static_cast<float>(v[1].y) - static_cast<float>(s.ofy)) / 16.0f;
    const float x2 = (static_cast<float>(v[2].x) - static_cast<float>(s.ofx)) / 16.0f, y2 = (static_cast<float>(v[2].y) - static_cast<float>(s.ofy)) / 16.0f;
    const float area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
    if (area == 0.0f) return;
    Attr a0 = attr_of(s, v[0]), a1 = attr_of(s, v[1]), a2 = attr_of(s, v[2]);
    if (!s.iip || box) {
        a0.r = a1.r = a2.r;
        a0.g = a1.g = a2.g;
        a0.b = a1.b = a2.b;
        a0.a = a1.a = a2.a;
    }
    const int minx = std::max(s.scax0, static_cast<int>(std::ceil(std::min({x0, x1, x2}))));
    const int maxx = std::min(s.scax1, static_cast<int>(std::ceil(std::max({x0, x1, x2}))) - 1);
    const int miny = std::max(s.scay0, static_cast<int>(std::ceil(std::min({y0, y1, y2}))));
    const int maxy = std::min(s.scay1, static_cast<int>(std::ceil(std::max({y0, y1, y2}))) - 1);
    if (minx > maxx || miny > maxy) return;
    if (g_pix_on && !box) [[unlikely]] if (g_pix_vsyncs >= g_pix_from && g_pix_vsyncs < g_pix_to)
    {
        g_pix_box[2][s.tme ? (s.bilinear ? 2 : 1) : 0][s.abe ? 1 : 0] += static_cast<std::uint64_t>(maxx - minx + 1) * static_cast<std::uint64_t>(maxy - miny + 1);
        if (s.tme) tri_state(s, static_cast<std::uint64_t>(maxx - minx + 1) * static_cast<std::uint64_t>(maxy - miny + 1));
    }
    const float inv = 1.0f / area;
    const float sg = area > 0.0f ? 1.0f : -1.0f;
    const auto edge_in = [](float e, float gx, float gy) { return e > 0.0f || (e == 0.0f && (gx > 0.0f || (gx == 0.0f && gy > 0.0f))); };
    // integer planes (PS2_GS_TRI_FIXED)
    const TriFixed &tf = tri_fixed();
    Plane pr{}, pg{}, pb{}, pa{}, pf{}, pz{}, ps{}, pt{}, pq{};
    if (tf.on) [[unlikely]] {
        const std::int64_t X0 = static_cast<std::int64_t>(v[0].x) - s.ofx, Y0 = static_cast<std::int64_t>(v[0].y) - s.ofy;
        const std::int64_t X1 = static_cast<std::int64_t>(v[1].x) - s.ofx, Y1 = static_cast<std::int64_t>(v[1].y) - s.ofy;
        const std::int64_t X2 = static_cast<std::int64_t>(v[2].x) - s.ofx, Y2 = static_cast<std::int64_t>(v[2].y) - s.ofy;
        const std::int64_t A = (X1 - X0) * (Y2 - Y0) - (X2 - X0) * (Y1 - Y0);
        const std::uint64_t absa = static_cast<std::uint64_t>(A < 0 ? -A : A);
        const int n = 64 - __builtin_clzll(absa);
        const std::int64_t R = static_cast<std::int64_t>((static_cast<I128>(1) << (tf.rb + n - 1)) / absa);
        const std::int64_t ox = 16 * static_cast<std::int64_t>(minx) - X2, oy = 16 * static_cast<std::int64_t>(miny) - Y2;
        const auto plane = [&](std::int64_t c0, std::int64_t c1, std::int64_t c2, int f, int w) {
            const std::int64_t nx = (c0 - c2) * (Y1 - Y2) + (c1 - c2) * (Y2 - Y0), ny = (c0 - c2) * (X2 - X1) + (c1 - c2) * (X0 - X2);
            const int sh = tf.rb + n - 1 - f - 4;
            const std::int64_t dx = shr_round(static_cast<I128>(A < 0 ? -nx : nx) * R, sh), dy = shr_round(static_cast<I128>(A < 0 ? -ny : ny) * R, sh);
            Plane p;
            p.w = w;
            p.dx = static_cast<std::uint64_t>(dx);
            p.dy = static_cast<std::uint64_t>(dy);
            p.o = static_cast<std::uint64_t>((static_cast<I128>(c2) << f) + ((static_cast<I128>(dx) * ox + static_cast<I128>(dy) * oy) >> 4));
            return p;
        };
        const bool flat = !s.iip || box;   // the colour of vertex 2 (see above)
        pr = plane(flat ? v[2].r : v[0].r, flat ? v[2].r : v[1].r, v[2].r, tf.cf, tf.cf + 12);
        pg = plane(flat ? v[2].g : v[0].g, flat ? v[2].g : v[1].g, v[2].g, tf.cf, tf.cf + 12);
        pb = plane(flat ? v[2].b : v[0].b, flat ? v[2].b : v[1].b, v[2].b, tf.cf, tf.cf + 12);
        pa = plane(flat ? v[2].a : v[0].a, flat ? v[2].a : v[1].a, v[2].a, tf.cf, tf.cf + 12);
        pf = plane(v[0].f, v[1].f, v[2].f, tf.cf, tf.cf + 12);
        pz = plane(v[0].z, v[1].z, v[2].z, 16, 52);
        if (s.fst) {
            ps = plane(v[0].u, v[1].u, v[2].u, tf.cf, tf.cf + 16);
            pt = plane(v[0].v, v[1].v, v[2].v, tf.cf, tf.cf + 16);
        } else {
            const auto nz = [](float c) { return std::isnormal(c) ? static_cast<double>(c) : 0.0; };
            const double m = std::max({std::fabs(nz(v[0].s)), std::fabs(nz(v[1].s)), std::fabs(nz(v[2].s)), std::fabs(nz(v[0].t)), std::fabs(nz(v[1].t)),
                                       std::fabs(nz(v[2].t)), std::fabs(nz(v[0].q)), std::fabs(nz(v[1].q)), std::fabs(nz(v[2].q))});
            int ex = 0;
            if (m > 0.0) std::frexp(m, &ex);   // m = f * 2^ex, 0.5 <= f < 1
            const auto fx = [&](float c) { return static_cast<std::int64_t>(std::trunc(std::ldexp(nz(c), tf.vb - ex))); };
            const int w = tf.vb + tf.pf + 4;
            ps = plane(fx(v[0].s), fx(v[1].s), fx(v[2].s), tf.pf, w);
            pt = plane(fx(v[0].t), fx(v[1].t), fx(v[2].t), tf.pf, w);
            pq = plane(fx(v[0].q), fx(v[1].q), fx(v[2].q), tf.pf, w);
        }
    }
    for (int y = miny; y <= maxy; ++y) {
        const float py = static_cast<float>(y);
        for (int x = minx; x <= maxx; ++x) {
            const float px = static_cast<float>(x);
            const float e0 = (x1 - px) * (y2 - py) - (x2 - px) * (y1 - py);
            const float e1 = (x2 - px) * (y0 - py) - (x0 - px) * (y2 - py);
            const float e2 = (x0 - px) * (y1 - py) - (x1 - px) * (y0 - py);
            if (!box && (!edge_in(e0 * sg, (y1 - y2) * sg, (x2 - x1) * sg) || !edge_in(e1 * sg, (y2 - y0) * sg, (x0 - x2) * sg) ||
                         !edge_in(e2 * sg, (y0 - y1) * sg, (x1 - x0) * sg)))
                continue;
            if (tf.on) [[unlikely]] {
                const int dx = x - minx, dy = y - miny;
                const auto c8 = [&](const Plane &p) { return static_cast<float>(std::clamp<std::int64_t>(p.at(dx, dy) >> tf.cf, 0, 255)); };
                Attr at;
                at.r = c8(pr);
                at.g = c8(pg);
                at.b = c8(pb);
                at.a = c8(pa);
                at.f = c8(pf);
                at.z = static_cast<double>(std::clamp<std::int64_t>(pz.at(dx, dy) >> 16, 0, 0xFFFFFFFFll));
                at.q = 1.0f;
                if (s.fst) {
                    at.s = std::ldexp(static_cast<float>(ps.at(dx, dy) >> (tf.cf - 4)), -4);   // shade divides by 16
                    at.t = std::ldexp(static_cast<float>(pt.at(dx, dy) >> (tf.cf - 4)), -4);
                } else {
                    const int k = tf.vb + tf.pf - tf.db;
                    const std::int64_t sd = ps.at(dx, dy) >> k, td = pt.at(dx, dy) >> k;
                    std::int64_t qd = pq.at(dx, dy) >> k;
                    if (qd == 0) qd = 1;
                    const std::int64_t lim = 1 << 23;
                    const std::int64_t u8 = std::clamp<std::int64_t>(floor_div(static_cast<I128>(sd) << (s.tw + 8), qd), -lim, lim - 1);
                    const std::int64_t v8 = std::clamp<std::int64_t>(floor_div(static_cast<I128>(td) << (s.th + 8), qd), -lim, lim - 1);
                    at.s = std::ldexp(static_cast<float>(u8), -8 - static_cast<int>(s.tw));
                    at.t = std::ldexp(static_cast<float>(v8), -8 - static_cast<int>(s.th));
                }
                plot(s, x, y, at);
                continue;
            }
            const float w0 = e0 * inv;
            const float w1 = e1 * inv;
            const float w2 = 1.0f - w0 - w1;
            plot(s, x, y, lerp3(a0, a1, a2, w0, w1, w2));
        }
    }
}

// PS2_GS_SPR_FIXED=1 (with PS2_GS_TRI_FIXED): a SPRITE with texture uses the integer planes of the triangle. It is the
// reference of the FPGA GS (fpga-recomp PLAN_PERFROMANCE S6). The three vertices are (X0, Y0), (X1, Y0) and (X1, Y1).
// The texture coordinate of the first vertex is (U0, V0), of the second (U1, V0), of the third (U1, V1). The colour,
// the fog, Z and Q come from the second vertex of the sprite. All positions of the box are in the sprite.
bool spr_fixed() {
    static const bool on = [] { const char *e = std::getenv("PS2_GS_SPR_FIXED"); return e && *e == '1'; }();
    return on;
}

void sprite(const Setup &s, const Vertex *v) {
    const Vertex &p = v[0], &q = v[1];
    if (s.tme && spr_fixed() && tri_fixed().on) [[unlikely]] {
        Vertex t[3] = {q, q, q};
        t[0].x = p.x; t[0].y = p.y; t[0].u = p.u; t[0].v = p.v; t[0].s = p.s; t[0].t = p.t;
        t[1].y = p.y; t[1].v = p.v; t[1].t = p.t;
        triangle(s, t, true);
        return;
    }
    const float x0 = (static_cast<float>(p.x) - static_cast<float>(s.ofx)) / 16.0f, y0 = (static_cast<float>(p.y) - static_cast<float>(s.ofy)) / 16.0f;
    const float x1 = (static_cast<float>(q.x) - static_cast<float>(s.ofx)) / 16.0f, y1 = (static_cast<float>(q.y) - static_cast<float>(s.ofy)) / 16.0f;
    const Attr a = attr_of(s, p), b = attr_of(s, q);
    const float left = std::min(x0, x1), right = std::max(x0, x1), top = std::min(y0, y1), bottom = std::max(y0, y1);
    const int minx = std::max(s.scax0, static_cast<int>(std::ceil(left)));
    const int maxx = std::min(s.scax1, static_cast<int>(std::ceil(right)) - 1);
    const int miny = std::max(s.scay0, static_cast<int>(std::ceil(top)));
    const int maxy = std::min(s.scay1, static_cast<int>(std::ceil(bottom)) - 1);
    if (minx > maxx || miny > maxy) return;
    const float dx = x1 - x0, dy = y1 - y0;
    Attr at = b;
    for (int y = miny; y <= maxy; ++y) {
        const float ty = dy != 0.0f ? (static_cast<float>(y) - y0) / dy : 0.0f;
        at.t = a.t + (b.t - a.t) * ty;
        for (int x = minx; x <= maxx; ++x) {
            const float tx = dx != 0.0f ? (static_cast<float>(x) - x0) / dx : 0.0f;
            at.s = a.s + (b.s - a.s) * tx;
            at.q = s.fst ? 1.0f : b.q;
            plot(s, x, y, at);
        }
    }
}

void line(const Setup &s, const Vertex *v) {
    const float x0 = (static_cast<float>(v[0].x) - static_cast<float>(s.ofx)) / 16.0f, y0 = (static_cast<float>(v[0].y) - static_cast<float>(s.ofy)) / 16.0f;
    const float x1 = (static_cast<float>(v[1].x) - static_cast<float>(s.ofx)) / 16.0f, y1 = (static_cast<float>(v[1].y) - static_cast<float>(s.ofy)) / 16.0f;
    Attr a = attr_of(s, v[0]), b = attr_of(s, v[1]);
    if (!s.iip) a = Attr{b.r, b.g, b.b, b.a, a.s, a.t, a.q, a.f, a.z};
    const int steps = static_cast<int>(std::max(std::fabs(x1 - x0), std::fabs(y1 - y0)));
    for (int i = 0; i < std::max(steps, 1); ++i) {
        const float t = steps ? static_cast<float>(i) / static_cast<float>(steps) : 0.0f;
        Attr at = lerp3(a, b, b, 1.0f - t, t, 0.0f);
        if (tri_fixed().on) {
            // PS2_GS_TRI_FIXED: the integer rule of the FPGA GS (gs_line.vhd, rule 9): z0 + sign * floor(|z1 - z0| * i / steps)
            const std::uint64_t z0 = v[0].z, z1 = v[1].z, mag = z1 >= z0 ? z1 - z0 : z0 - z1;
            const std::uint64_t m = steps ? mag * static_cast<std::uint64_t>(i) / static_cast<std::uint64_t>(steps) : 0;
            at.z = static_cast<double>(z1 >= z0 ? z0 + m : z0 - m);
        }
        plot(s, static_cast<int>(std::lround(x0 + (x1 - x0) * t)), static_cast<int>(std::lround(y0 + (y1 - y0) * t)), at);
    }
}

}

Probe g_probe;

void reset() {}

void pixel_stats() {
    if (!g_pix_on) return;
    for (const auto &[k, c] : g_tri_state)
        std::fprintf(stderr, "[gs-tristate] %s | primitives %llu box %llu\n", k.c_str(), static_cast<unsigned long long>(c.first),
                     static_cast<unsigned long long>(c.second));
    static const char *cls[4] = {"point", "line", "triangle", "sprite"};
    static const char *tex[3] = {"no texture", "texture nearest", "texture bilinear"};
    for (int c = 0; c < 4; ++c)
        for (int t = 0; t < 3; ++t)
            for (int a = 0; a < 2; ++a)
                if (g_pix_prims[c][t][a])
                    std::fprintf(stderr, "[gs-pixstat] %-8s %-16s %-8s primitives %10llu pixels %12llu box %12llu\n", cls[c], tex[t],
                                 a ? "blend" : "no blend", static_cast<unsigned long long>(g_pix_prims[c][t][a]),
                                 static_cast<unsigned long long>(g_pix[c][t][a]), static_cast<unsigned long long>(g_pix_box[c][t][a]));
}

void pixel_vsync() { ++g_pix_vsyncs; }

void ovl_stats() {
    for (const auto &[k, c] : g_ovl_tab)
        std::fprintf(stderr, "[gs-ovlstat] %s | primitives %llu, with conflict %llu | pixels %llu, in primitives with conflict %llu, own word %llu | "
                             "conflict pixels by distance 1: %llu, 2-4: %llu, 5-16: %llu, 17-64: %llu, 65-256: %llu, more: %llu\n",
                     k.c_str(), static_cast<unsigned long long>(c.prims), static_cast<unsigned long long>(c.prims_conf),
                     static_cast<unsigned long long>(c.pixels), static_cast<unsigned long long>(c.pixels_in_conf),
                     static_cast<unsigned long long>(c.own), static_cast<unsigned long long>(c.hist[0]),
                     static_cast<unsigned long long>(c.hist[1]), static_cast<unsigned long long>(c.hist[2]),
                     static_cast<unsigned long long>(c.hist[3]), static_cast<unsigned long long>(c.hist[4]),
                     static_cast<unsigned long long>(c.hist[5]));
}

void draw(const State &st, const Vertex *v, int count) {
    const Setup s = make_setup(st);
    static const bool pix_env = [] { const char *e = std::getenv("PS2_GS_PIXSTAT"); return e && *e == '1'; }();
    if (pix_env) [[unlikely]] {
        static const bool win = [] {
            if (const char *e = std::getenv("PS2_GS_PIXSTAT_WIN")) {
                unsigned long long a = 0, b = 0;
                if (std::sscanf(e, "%llu,%llu", &a, &b) == 2) g_pix_from = a, g_pix_to = b;
            }
            return true;
        }();
        (void)win;
        g_pix_on = true;
        const unsigned p = st.prim & 7u;
        g_pix_cls = p == 0 ? 0 : p <= 2 ? 1 : p <= 5 ? 2 : 3;
        if (g_pix_vsyncs >= g_pix_from && g_pix_vsyncs < g_pix_to) ++g_pix_prims[g_pix_cls][s.tme ? (s.bilinear ? 2 : 1) : 0][s.abe ? 1 : 0];
    }
    static const bool ovl_env = [] { const char *e = std::getenv("PS2_GS_OVLSTAT"); return e && *e == '1'; }();
    if (ovl_env) [[unlikely]] {
        static const bool win = [] {
            if (const char *e = std::getenv("PS2_GS_PIXSTAT_WIN")) {
                unsigned long long a = 0, b = 0;
                if (std::sscanf(e, "%llu,%llu", &a, &b) == 2) g_pix_from = a, g_pix_to = b;
            }
            return true;
        }();
        (void)win;
        static const bool all = [] { const char *e = std::getenv("PS2_GS_OVLSTAT_ALL"); return e && *e == '1'; }();
        ovl::on = (s.tme || all) && g_pix_vsyncs >= g_pix_from && g_pix_vsyncs < g_pix_to;
        ovl::prim_start = ovl::serial;
        g_ovl_cur = OvlCount{};
    }
    switch (st.prim & 7u) {
    case 0: {
        const Attr a = attr_of(s, v[0]);
        plot(s, static_cast<int>((static_cast<float>(v[0].x) - static_cast<float>(s.ofx)) / 16.0f),
             static_cast<int>((static_cast<float>(v[0].y) - static_cast<float>(s.ofy)) / 16.0f), a);
        break;
    }
    case 1: case 2: line(s, v); break;
    case 3: case 4: case 5: if (count >= 3) triangle(s, v); break;
    case 6: sprite(s, v); break;
    default: break;
    }
    if (ovl_env && ovl::on) [[unlikely]] {
        ovl::on = false;
        std::uint64_t conf = 0;
        for (const std::uint64_t h : g_ovl_cur.hist) conf += h;
        char key[256];
        const unsigned p = st.prim & 7u;
        // Model of the page rule of the FPGA GS (gs_core, "Overlap rule"): the range of the texture pages against the
        // pages of the scissor rectangle in the frame and in the Z buffer. The address wrap at 4 MiB is not in the model.
        struct Geo { int pw, ph; bool half; };
        const auto geo = [](std::uint32_t psm) -> Geo {
            switch (psm) {
            case PSMCT16: case PSMCT16S: case PSMZ16: case PSMZ16S: return {64, 64, false};
            case PSMT8: return {128, 64, true};
            case PSMT4: return {128, 128, true};
            default: return {64, 32, false};
            }
        };
        const auto per_row = [](std::uint32_t bw, bool half) { return std::max(1, static_cast<int>(half ? bw / 2 : bw)); };
        const bool known = p == 6 && s.fst;
        const auto range = [&](int c0, int c1, int mode, int lg, int mn, int mx, int &lo, int &hi) {
            const int sm = (1 << std::min(lg, 10)) - 1, b = s.bilinear ? 1 : 0;
            lo = (std::min(c0, c1) >> 4) - b;
            hi = (std::max(c0, c1) >> 4) + b;
            switch (mode) {
            case 0: if (!(known && lo >= 0 && hi <= sm)) lo = 0, hi = sm; break;
            case 1: if (known) lo = std::clamp(lo, 0, sm), hi = std::clamp(hi, 0, sm); else lo = 0, hi = sm; break;
            case 2: if (known) lo = std::clamp(lo, mn, mx), hi = std::clamp(hi, mn, mx); else lo = mn, hi = mx; break;
            default: lo = mx, hi = mx | mn; break;
            }
        };
        int ulo, uhi, vlo, vhi;
        range(v[0].u, v[1].u, s.wms, static_cast<int>(s.tw), static_cast<int>(s.minu), static_cast<int>(s.maxu), ulo, uhi);
        range(v[0].v, v[1].v, s.wmt, static_cast<int>(s.th), static_cast<int>(s.minv), static_cast<int>(s.maxv), vlo, vhi);
        const Geo tg = geo(s.tpsm), fg = geo(s.fpsm), zg = geo(s.zpsm);
        const int tpr = per_row(s.tbw, tg.half);
        const int tlo = static_cast<int>(s.tbp / 32) + (vlo / tg.ph) * tpr + ulo / tg.pw;
        const int thi = static_cast<int>(s.tbp / 32) + (vhi / tg.ph) * tpr + uhi / tg.pw + ((s.tbp % 32) ? 1 : 0);
        const auto hit = [&](std::uint32_t bp, const Geo &g) {
            const int pr = per_row(s.fbw, g.half);
            const int lo = static_cast<int>(bp / 32) + (s.scay0 / g.ph) * pr + s.scax0 / g.pw;
            const int hi = static_cast<int>(bp / 32) + (s.scay1 / g.ph) * pr + s.scax1 / g.pw;
            return tlo <= hi && lo <= thi;
        };
        const std::uint32_t fall = (s.fpsm == PSMCT24 || s.fpsm == PSMZ24) ? 0xFFFFFFu : (geo(s.fpsm).ph == 64 && !geo(s.fpsm).half) ? 0x80F8F8F8u : 0xFFFFFFFFu;
        const bool rule = ((s.fbmsk & fall) != fall && hit(s.fbp, fg)) || (s.zte && !s.zmsk && hit(s.zbp, zg));
        // finer model: the pages of the box of the primitive (inside the scissor rectangle)
        int bx0 = s.scax0, bx1 = s.scax1, by0 = s.scay0, by1 = s.scay1;
        {
            const int nv = p == 6 ? 2 : 3;
            int xl = 1 << 30, xh = -(1 << 30), yl = 1 << 30, yh = -(1 << 30);
            for (int i = 0; i < nv; ++i) {
                const int X = static_cast<int>(v[i].x) - static_cast<int>(s.ofx), Y = static_cast<int>(v[i].y) - static_cast<int>(s.ofy);
                xl = std::min(xl, X); xh = std::max(xh, X); yl = std::min(yl, Y); yh = std::max(yh, Y);
            }
            bx0 = std::max(bx0, (xl + 15) >> 4); bx1 = std::min(bx1, ((xh + 15) >> 4) - 1);
            by0 = std::max(by0, (yl + 15) >> 4); by1 = std::min(by1, ((yh + 15) >> 4) - 1);
        }
        const auto hit2 = [&](std::uint32_t bp, const Geo &g) {
            if (bx0 > bx1 || by0 > by1) return false;
            const int pr = per_row(s.fbw, g.half);
            const int lo = static_cast<int>(bp / 32) + (by0 / g.ph) * pr + bx0 / g.pw;
            const int hi = static_cast<int>(bp / 32) + (by1 / g.ph) * pr + bx1 / g.pw;
            return tlo <= hi && lo <= thi;
        };
        const bool rule2 = ((s.fbmsk & fall) != fall && hit2(s.fbp, fg)) || (s.zte && !s.zmsk && hit2(s.zbp, zg));
        if (rule) {
            static std::map<std::string, int> shown3;
            char k3[64];
            std::snprintf(k3, sizeof k3, "%u %d %02X %u", p, s.bilinear ? 1 : 0, s.tpsm, s.tbp);
            if (g_ovl_cur.pixels > 0 && shown3[k3]++ < 4) {
                std::fprintf(stderr, "[gs-ovlp] p %u lin %d tbp %u tbw %u tpsm %02X tw %u th %u tfx %d tcc %d wm %d%d min %u,%u max %u,%u fbp %u fbw %u fpsm %02X fbmsk %08X zbp %u zpsm %02X zte %d ztst %d zmsk %d ate %d atst %d aref %u afail %d date %d abe %d abcd %d%d%d%d fix %u iip %d fst %d sc %d,%d-%d,%d pixels %llu own %llu conf %llu |",
                             p, s.bilinear ? 1 : 0, s.tbp, s.tbw, s.tpsm, s.tw, s.th, s.tfx, s.tcc, s.wms, s.wmt, s.minu, s.minv, s.maxu, s.maxv, s.fbp, s.fbw, s.fpsm, s.fbmsk, s.zbp, s.zpsm,
                             s.zte ? 1 : 0, s.ztst, s.zmsk ? 1 : 0, s.ate ? 1 : 0, s.atst, static_cast<unsigned>(s.aref), s.afail, s.date ? 1 : 0, s.abe ? 1 : 0, s.a, s.b, s.c, s.d, static_cast<unsigned>(s.fix), s.iip ? 1 : 0, s.fst ? 1 : 0,
                             s.scax0, s.scay0, s.scax1, s.scay1, static_cast<unsigned long long>(g_ovl_cur.pixels), static_cast<unsigned long long>(g_ovl_cur.own), static_cast<unsigned long long>(conf));
                for (int i = 0; i < (p == 6 ? 2 : 3); ++i)
                    std::fprintf(stderr, " v%d xy %.4f,%.4f uv %.4f,%.4f rgba %u,%u,%u,%u z %u", i, (v[i].x - s.ofx) / 16.0, (v[i].y - s.ofy) / 16.0, v[i].u / 16.0, v[i].v / 16.0,
                                 static_cast<unsigned>(v[i].r), static_cast<unsigned>(v[i].g), static_cast<unsigned>(v[i].b), static_cast<unsigned>(v[i].a), static_cast<unsigned>(v[i].z));
                std::fprintf(stderr, "\n");
            }
        }
        // Exact rules of the FPGA GS (gs_core): "own" is a TRIANGLE with the nearest filter that reads the frame word of
        // its own pixel (the overlap rule is false then). "diag" is a SPRITE that copies the frame on itself with the
        // bilinear filter, one texel for each pixel, texels x - 1, x and y - 1, y (the diagonal order of gs_tri_cov).
        const bool zwr = s.zte && !s.zmsk;
        const bool same = s.tbp == s.fbp && s.tbw == s.fbw && (s.fpsm == PSMCT32 || s.fpsm == PSMCT24) && s.tw <= 10 && s.th <= 10 && !zwr && s.fst;
        bool own = same && p >= 3 && p <= 5 && !s.bilinear && s.wms <= 1 && s.wmt <= 1 &&
                   (s.tpsm == PSMCT32 || s.tpsm == PSMCT24 || s.tpsm == 0x1B || s.tpsm == 0x24 || s.tpsm == 0x2C);
        for (int i = 0; i < 3 && own; ++i) {
            const int X = static_cast<int>(v[i].x) - static_cast<int>(s.ofx), Y = static_cast<int>(v[i].y) - static_cast<int>(s.ofy);
            const int cu = static_cast<int>(v[i].u) - X, cv = static_cast<int>(v[i].v) - Y;
            const int cu0 = static_cast<int>(v[0].u) - (static_cast<int>(v[0].x) - static_cast<int>(s.ofx));
            const int cv0 = static_cast<int>(v[0].v) - (static_cast<int>(v[0].y) - static_cast<int>(s.ofy));
            own = cu == cu0 && cv == cv0 && cu >= 0 && cu < 16 && cv >= 0 && cv < 16 && X >= 0 && X <= (16 << s.tw) && Y >= 0 && Y <= (16 << s.th);
        }
        bool diag = same && p == 6 && s.bilinear && s.wms == 1 && s.wmt == 1 && (s.tpsm == PSMCT32 || s.tpsm == PSMCT24);
        if (diag) {
            const int X0 = static_cast<int>(v[0].x) - static_cast<int>(s.ofx), Y0 = static_cast<int>(v[0].y) - static_cast<int>(s.ofy);
            const int X1 = static_cast<int>(v[1].x) - static_cast<int>(s.ofx), Y1 = static_cast<int>(v[1].y) - static_cast<int>(s.ofy);
            const int ou = static_cast<int>(v[0].u) - X0 + 8, ov = static_cast<int>(v[0].v) - Y0 + 8;
            diag = X1 > X0 && Y1 > Y0 && X1 - X0 == static_cast<int>(v[1].u) - static_cast<int>(v[0].u) &&
                   Y1 - Y0 == static_cast<int>(v[1].v) - static_cast<int>(v[0].v) && ou >= 0 && ou < 16 && ov >= 0 && ov < 16 &&
                   X1 <= (16 << s.tw) && Y1 <= (16 << s.th);
        }
        std::snprintf(key, sizeof key, "rule %d%d%s %s %s tpsm %02X fpsm %02X %s fbmsk %08X fst %d abe %d zwrite %d", rule ? 1 : 0, rule2 ? 1 : 0,
                      own ? " own " : diag ? " diag" : "     ",
                      p == 6 ? "sprite  " : p >= 3 ? "triangle" : "other   ", s.bilinear ? "bilinear" : "nearest ", s.tpsm, s.fpsm,
                      s.tbp == s.fbp ? "tex=frame" : s.tbp == s.zbp ? "tex=z    " : "tex other", s.fbmsk, s.fst ? 1 : 0, s.abe ? 1 : 0,
                      (s.zte && !s.zmsk) ? 1 : 0);
        static const bool all2 = [] { const char *e = std::getenv("PS2_GS_OVLSTAT_ALL"); return e && *e == '1'; }();
        if (all2) {
            // PS2_GS_OVLSTAT_ALL=1: one line for each pixel state of all primitives (work list of the pixel path)
            std::snprintf(key, sizeof key, "%s tme %d lin %d iip %d fpsm %02X fbmsk %08X zpsm %02X zte %d ztst %d zmsk %d ate %d atst %d afail %d date %d abe %d abcd %d%d%d%d fix %02X pabe %d fba %d fge %d",
                          p == 6 ? "sprite  " : p >= 3 ? "triangle" : "other   ", s.tme ? 1 : 0, s.bilinear ? 1 : 0, s.iip ? 1 : 0, s.fpsm, s.fbmsk, s.zpsm,
                          s.zte ? 1 : 0, s.ztst, s.zmsk ? 1 : 0, s.ate ? 1 : 0, s.atst, s.afail, s.date ? 1 : 0, s.abe ? 1 : 0, s.a, s.b, s.c, s.d, s.fix,
                          s.pabe ? 1 : 0, s.fba ? 1 : 0, s.fge ? 1 : 0);
        }
        OvlCount &c = g_ovl_tab[key];
        ++c.prims;
        c.pixels += g_ovl_cur.pixels;
        c.own += g_ovl_cur.own;
        if (conf) {
            ++c.prims_conf;
            c.pixels_in_conf += g_ovl_cur.pixels;
            static int shown = 0;
            if (shown < 16 && p == 6) {
                ++shown;
                std::fprintf(stderr, "[gs-ovlstat] example sprite: xy (%.2f,%.2f)-(%.2f,%.2f) uv (%.2f,%.2f)-(%.2f,%.2f) pixels %llu conflict %llu d1 %llu\n",
                             (v[0].x - s.ofx) / 16.0, (v[0].y - s.ofy) / 16.0, (v[1].x - s.ofx) / 16.0, (v[1].y - s.ofy) / 16.0,
                             v[0].u / 16.0, v[0].v / 16.0, v[1].u / 16.0, v[1].v / 16.0,
                             static_cast<unsigned long long>(g_ovl_cur.pixels), static_cast<unsigned long long>(conf),
                             static_cast<unsigned long long>(g_ovl_cur.hist[0]));
            }
        }
        for (int i = 0; i < 6; ++i) c.hist[i] += g_ovl_cur.hist[i];
    }
}

}
