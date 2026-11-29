#include "Textures.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

namespace tex {
namespace {

struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed * 747796405u + 2891336453u) {}
    float f() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s & 0xFFFFFF) / float(0x1000000); }
    float r(float a, float b) { return a + (b - a) * f(); }
};

float hashi(int x, int y, uint32_t seed) {
    uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u + seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return ((h ^ (h >> 16)) & 0xFFFFFF) / float(0x1000000);
}
// value noise that tiles with the given period (in lattice cells)
float tnoise(float x, float y, int period, uint32_t seed) {
    int xi = int(std::floor(x)), yi = int(std::floor(y));
    float fx = x - xi, fy = y - yi;
    float ux = fx * fx * (3 - 2 * fx), uy = fy * fy * (3 - 2 * fy);
    auto H = [&](int a, int b) { return hashi(((a % period) + period) % period, ((b % period) + period) % period, seed); };
    float a = H(xi, yi), b = H(xi + 1, yi), c = H(xi, yi + 1), d = H(xi + 1, yi + 1);
    return a + (b - a) * ux + (c - a) * uy + (a - b - c + d) * ux * uy;
}
float tfbm(float u, float v, int base, int oct, uint32_t seed) {  // u,v in 0..1
    float s = 0, amp = 0.5f, norm = 0;
    int p = base;
    for (int i = 0; i < oct; ++i) {
        s += tnoise(u * p, v * p, p, seed + i * 31) * amp;
        norm += amp;
        amp *= 0.5f;
        p *= 2;
    }
    return s / norm;
}

// ---- gradient + cellular noise (tiling), domain warping: the TerraForged toolbox in 2D
float grad2(int x, int y, int period, uint32_t seed, float dx, float dy) {
    float a = hashi(((x % period) + period) % period, ((y % period) + period) % period, seed) * 6.2831853f;
    return std::cos(a) * dx + std::sin(a) * dy;
}
float gnoise(float x, float y, int period, uint32_t seed) {   // ~[-0.7, 0.7]
    int xi = int(std::floor(x)), yi = int(std::floor(y));
    float fx = x - xi, fy = y - yi;
    float ux = fx * fx * fx * (fx * (fx * 6 - 15) + 10), uy = fy * fy * fy * (fy * (fy * 6 - 15) + 10);
    float a = grad2(xi, yi, period, seed, fx, fy), b = grad2(xi + 1, yi, period, seed, fx - 1, fy);
    float c = grad2(xi, yi + 1, period, seed, fx, fy - 1), d = grad2(xi + 1, yi + 1, period, seed, fx - 1, fy - 1);
    return a + (b - a) * ux + (c - a) * uy + (a - b - c + d) * ux * uy;
}
float gfbm(float u, float v, int base, int oct, uint32_t seed, float gain = 0.5f) {  // 0..1
    float s = 0, amp = 1, norm = 0;
    int p = base;
    for (int i = 0; i < oct; ++i) { s += gnoise(u * p, v * p, p, seed + i * 17) * amp; norm += amp; amp *= gain; p *= 2; }
    return std::clamp(s / norm * 1.1f + 0.5f, 0.f, 1.f);
}
// domain-warped fbm: organic, flowing variation instead of round blobs
float warped(float u, float v, int base, int oct, uint32_t seed, float amt) {
    float wu = gfbm(u, v, base, 3, seed + 101) - 0.5f, wv = gfbm(u, v, base, 3, seed + 202) - 0.5f;
    return gfbm(u + wu * amt, v + wv * amt, base, oct, seed);
}
struct Cell { float f1, f2; int id; float cx, cy; };  // distances to nearest two sites, nearest site
Cell cellular(float u, float v, int cells, uint32_t seed, float jitter = 0.9f) {
    float x = u * cells, y = v * cells;
    int xi = int(std::floor(x)), yi = int(std::floor(y));
    Cell c{9, 9, 0, 0, 0};
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
            int cx = xi + dx, cy = yi + dy;
            int wx = ((cx % cells) + cells) % cells, wy = ((cy % cells) + cells) % cells;
            float px = cx + 0.5f + (hashi(wx, wy, seed) - 0.5f) * jitter, py = cy + 0.5f + (hashi(wx, wy, seed + 7) - 0.5f) * jitter;
            float d = std::sqrt((px - x) * (px - x) + (py - y) * (py - y));
            if (d < c.f1) { c.f2 = c.f1; c.f1 = d; c.id = wy * cells + wx; c.cx = px - x; c.cy = py - y; }
            else if (d < c.f2) c.f2 = d;
        }
    return c;
}
template <class F>
void rows(int n, F&& fn) {
    unsigned T = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
    std::vector<std::thread> th;
    for (unsigned t = 0; t < T; ++t) th.emplace_back([&, t] { for (int y = int(t); y < n; y += int(T)) fn(y); });
    for (auto& x : th) x.join();
}

struct Img {
    int n;
    std::vector<float> r, g, b, h;
    explicit Img(int size) : n(size), r(size * size), g(size * size), b(size * size), h(size * size) {}
    int idx(int x, int y) const { return ((y % n + n) % n) * n + ((x % n + n) % n); }
    Texture2D upload(bool mips) const {
        std::vector<unsigned char> px(size_t(n) * n * 4);
        for (int i = 0; i < n * n; ++i) {
            px[i * 4 + 0] = (unsigned char)std::clamp(r[i] * 255.f, 0.f, 255.f);
            px[i * 4 + 1] = (unsigned char)std::clamp(g[i] * 255.f, 0.f, 255.f);
            px[i * 4 + 2] = (unsigned char)std::clamp(b[i] * 255.f, 0.f, 255.f);
            px[i * 4 + 3] = (unsigned char)std::clamp(h[i] * 255.f, 0.f, 255.f);
        }
        Image im{px.data(), n, n, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
        Texture2D t = LoadTextureFromImage(im);
        if (mips) {
            GenTextureMipmaps(&t);
            SetTextureFilter(t, TEXTURE_FILTER_ANISOTROPIC_16X);
        } else SetTextureFilter(t, TEXTURE_FILTER_BILINEAR);
        SetTextureWrap(t, TEXTURE_WRAP_REPEAT);
        return t;
    }
};

// ---------------------------------------------------------------- grass: soft layered turf & blades
// Smooth multi-scale turf base with anti-aliased grass blades so there is no 1-pixel static.
Texture2D makeGrass(int n) {
    Img im(n);
    rows(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float m = warped(u, v, 4, 4, 11, 0.35f);
            float clump = gfbm(u, v, 16, 3, 12);
            int i = y * n + x;
            im.r[i] = 0.14f + 0.08f * m + 0.04f * clump;
            im.g[i] = 0.26f + 0.12f * m + 0.06f * clump;
            im.b[i] = 0.06f + 0.03f * m;
            im.h[i] = 0.18f + 0.22f * clump;
        }
    });
    Rng rng(7);
    int blades = n * n / 7;
    for (int k = 0; k < blades; ++k) {
        float x0 = rng.f() * n, y0 = rng.f() * n;
        float ang = rng.f() * 6.2832f;
        float len = rng.r(0.012f, 0.028f) * n;
        float tall = rng.r(0.55f, 1.f);
        float w = rng.r(0.8f, 1.6f) * n / 1024.f + 0.55f;
        float hue = rng.f();
        float cr, cg, cb;
        if (hue < 0.65f) { cr = rng.r(0.14f, 0.22f); cg = rng.r(0.32f, 0.44f); cb = rng.r(0.07f, 0.11f); }
        else if (hue < 0.92f) { cr = rng.r(0.22f, 0.31f); cg = rng.r(0.38f, 0.48f); cb = rng.r(0.08f, 0.13f); }
        else { cr = rng.r(0.36f, 0.46f); cg = rng.r(0.38f, 0.46f); cb = rng.r(0.16f, 0.22f); }
        float dx = std::cos(ang), dy = std::sin(ang);
        int steps = int(len * 1.4f) + 1;
        for (int s = 0; s <= steps; ++s) {
            float t = float(s) / steps;
            float bend = t * t * 0.22f * len;
            float px = x0 + dx * len * t - dy * bend, py = y0 + dy * len * t + dx * bend;
            float hh = tall * (0.30f + 0.70f * t);
            float lit = 0.72f + 0.36f * t;
            float ww = w * (1.f - 0.65f * t);
            int r = int(std::ceil(ww + 0.5f));
            for (int oy = -r; oy <= r; ++oy)
                for (int ox = -r; ox <= r; ++ox) {
                    float d = std::sqrt(float(ox * ox + oy * oy));
                    if (d > ww + 0.7f) continue;
                    // soft anti-aliased edge feathering (eliminates harsh 1-pixel speckles)
                    float cov = std::clamp((ww + 0.7f - d) / 1.1f, 0.f, 1.f);
                    int i = im.idx(int(px) + ox, int(py) + oy);
                    float hv = hh * (0.8f + 0.2f * cov);
                    if (hv <= im.h[i] - 0.08f) continue;
                    float a = cov * (hv >= im.h[i] ? 0.85f : 0.4f);
                    im.h[i] = std::max(im.h[i], hv);
                    im.r[i] = im.r[i] * (1.f - a) + cr * lit * a;
                    im.g[i] = im.g[i] * (1.f - a) + cg * lit * a;
                    im.b[i] = im.b[i] * (1.f - a) + cb * lit * a;
                }
        }
    }
    return im.upload(true);
}

// ---------------------------------------------------------------- asphalt: bitumen with aggregate
Texture2D makeAsphalt(int n) {
    Img im(n);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float m = tfbm(u, v, 16, 4, 21), f = tnoise(u * 256, v * 256, 256, 22);
            float g = 0.095f + 0.02f * m + 0.008f * f;
            int i = y * n + x;
            im.r[i] = g; im.g[i] = g; im.b[i] = g * 1.04f;
            im.h[i] = 0.18f + 0.1f * f;
        }
    Rng rng(3);
    int stones = n * n / 22;
    for (int k = 0; k < stones; ++k) {
        float cx = rng.f() * n, cy = rng.f() * n;
        float rad = rng.r(0.7f, 3.2f) * n / 1024.f + 0.4f;
        float ex = rng.r(0.7f, 1.3f), rot = rng.f() * 6.28f;
        float pick = rng.f();
        // aggregate close to the binder's tone: a calm, even surface (no salt-and-pepper)
        float c = pick < 0.03f ? rng.r(0.22f, 0.28f) : pick < 0.35f ? rng.r(0.14f, 0.19f) : rng.r(0.10f, 0.15f);
        float tint = rng.r(-0.02f, 0.02f);
        int r = int(std::ceil(rad * 1.4f)) + 1;
        for (int oy = -r; oy <= r; ++oy)
            for (int ox = -r; ox <= r; ++ox) {
                float lx = ox * std::cos(rot) + oy * std::sin(rot), ly = (-ox * std::sin(rot) + oy * std::cos(rot)) * ex;
                float d = std::sqrt(lx * lx + ly * ly) / rad;
                if (d > 1) continue;
                int i = im.idx(int(cx) + ox, int(cy) + oy);
                float dome = std::sqrt(1 - d * d);
                float hv = 0.35f + 0.6f * dome;
                if (hv <= im.h[i]) continue;
                im.h[i] = hv;
                float sh = 0.8f + 0.25f * dome;
                im.r[i] = (c + tint) * sh; im.g[i] = c * sh; im.b[i] = (c - tint) * sh * 1.02f;
            }
    }
    return im.upload(true);
}

// ---------------------------------------------------------------- gravel: rounded pebbles on dusty ground
Texture2D makeGravel(int n) {
    Img im(n);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float m = tfbm(u, v, 8, 4, 31);
            int i = y * n + x;
            im.r[i] = 0.30f + 0.08f * m; im.g[i] = 0.26f + 0.07f * m; im.b[i] = 0.20f + 0.05f * m;
            im.h[i] = 0.1f;
        }
    Rng rng(5);
    int stones = n * n / 26;
    for (int k = 0; k < stones; ++k) {
        float cx = rng.f() * n, cy = rng.f() * n;
        float rad = rng.r(2.5f, 9.f) * n / 512.f;
        float ex = rng.r(0.65f, 1.f), rot = rng.f() * 6.28f;
        float pick = rng.f();
        float cr, cg, cb;
        if (pick < 0.45f) { float g = rng.r(0.38f, 0.6f); cr = g; cg = g * 0.98f; cb = g * 0.95f; }      // grey limestone
        else if (pick < 0.8f) { cr = rng.r(0.5f, 0.66f); cg = rng.r(0.44f, 0.56f); cb = rng.r(0.32f, 0.42f); }  // beige
        else { cr = rng.r(0.35f, 0.48f); cg = rng.r(0.26f, 0.34f); cb = rng.r(0.18f, 0.24f); }             // brown
        int r = int(std::ceil(rad)) + 1;
        for (int oy = -r; oy <= r; ++oy)
            for (int ox = -r; ox <= r; ++ox) {
                float lx = ox * std::cos(rot) + oy * std::sin(rot), ly = (-ox * std::sin(rot) + oy * std::cos(rot)) / ex;
                float d = std::sqrt(lx * lx + ly * ly) / rad;
                if (d > 1) continue;
                int i = im.idx(int(cx) + ox, int(cy) + oy);
                float dome = std::sqrt(std::max(0.f, 1.f - d * d));
                float cov = std::clamp((1.f - d) * 4.5f, 0.f, 1.f);   // soft anti-aliased pebble rim
                float hv = 0.3f + 0.7f * dome * (rad / (9.f * n / 512.f) * 0.5f + 0.5f);
                if (hv <= im.h[i]) continue;
                im.h[i] = im.h[i] * (1.f - cov) + hv * cov;
                // light from the top-left, a little ambient occlusion at the rim
                float lit = 0.66f + 0.34f * dome + 0.12f * (-lx - ly) / (rad * 1.4f);
                im.r[i] = im.r[i] * (1.f - cov) + cr * lit * cov;
                im.g[i] = im.g[i] * (1.f - cov) + cg * lit * cov;
                im.b[i] = im.b[i] * (1.f - cov) + cb * lit * cov;
            }
    }
    return im.upload(true);
}

// ---------------------------------------------------------------- rock: bedded sandstone / limestone
// Strata (bands that wobble), sub-bedding laminations, offset vertical joints, chipped
// bevel highlights along block edges, iron-stained weathering and lichen.
Texture2D makeRock(int n) {
    Img im(n);
    rows(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float warp = tfbm(u, v, 4, 4, 51);
            float warp2 = tfbm(u, v, 12, 3, 50);
            float bed = v * 10.f + warp * 2.2f + (warp2 - 0.5f) * 0.45f;   // 10 beds per tile, warped
            float band = bed - std::floor(bed);
            int bedId = int(std::floor(bed));
            float bedTone = hashi(bedId, 0, 52);
            // fine sub-bedding laminations inside each stratum
            float subBed = std::sin((bed * 4.f + warp2 * 1.5f) * 6.2831853f) * 0.5f + 0.5f;
            // vertical joints, offset per bed, with jagged micro-wander
            float ju = u * (4 + (bedId & 1) * 2) + hashi(bedId, 1, 53) * 3.f + tfbm(u, v, 16, 3, 54) * 0.30f;
            float joint = std::fabs(ju - std::round(ju));
            // secondary hairline fracture cracks
            float fNoise = tfbm(u + warp * 0.12f, v - warp2 * 0.08f, 20, 3, 60);
            float fissure = std::clamp(1.f - std::fabs(fNoise - 0.5f) * 38.f, 0.f, 1.f);
            float grain = tfbm(u, v, 64, 3, 55), fine = tfbm(u, v, 128, 2, 56), blotch = tfbm(u, v, 8, 4, 57);
            float crack = std::min(band, 1.f - band);              // bedding planes
            float bedEdge = std::min(crack * 10.f, 1.f);
            float jEdge = std::min(joint * 24.f, 1.f);
            float edge = bedEdge * jEdge * (1.f - 0.65f * fissure);
            // subtle chipped bevel highlight just inside block edges
            float bevel = std::clamp(1.f - std::fabs(crack - 0.09f) * 16.f, 0.f, 1.f) * jEdge * (0.5f + 0.5f * grain);
            int i = y * n + x;
            float g = 0.40f + 0.16f * bedTone + 0.05f * (subBed - 0.5f) + 0.14f * (grain - 0.5f) + 0.08f * (fine - 0.5f) + 0.08f * bevel;
            float r = g * (1.05f + 0.08f * bedTone), gg = g * (0.99f + 0.02f * bedTone), b = g * (0.91f - 0.05f * bedTone);
            // weathering: darker, iron-stained hollows and vertical water streaks
            float streak = tfbm(u * 2.f, v * 0.5f, 12, 3, 61);
            float stain = std::clamp((blotch - 0.52f) * 2.8f + (streak - 0.62f) * 1.4f, 0.f, 1.f);
            r = r * (1 - 0.25f * stain) + 0.05f * stain; gg *= 1 - 0.30f * stain; b *= 1 - 0.36f * stain;
            // lichen patches (grey-green and rust-orange)
            float lich = std::clamp((tfbm(u, v, 32, 3, 58) - 0.65f) * 6.f, 0.f, 1.f) * (0.4f + 0.6f * edge);
            float lichO = std::clamp((tfbm(u, v, 32, 3, 59) - 0.74f) * 6.f, 0.f, 1.f) * edge;
            r = r * (1 - lich) + 0.48f * lich; gg = gg * (1 - lich) + 0.52f * lich; b = b * (1 - lich) + 0.40f * lich;
            r = r * (1 - lichO * 0.7f) + 0.62f * lichO * 0.7f; gg = gg * (1 - lichO * 0.7f) + 0.40f * lichO * 0.7f; b = b * (1 - lichO * 0.7f) + 0.18f * lichO * 0.7f;
            float ao = (0.32f + 0.68f * edge);
            im.r[i] = r * ao; im.g[i] = gg * ao; im.b[i] = b * ao;
            im.h[i] = std::clamp(0.08f + 0.64f * edge * (0.72f + 0.28f * bedTone) + 0.12f * subBed * edge + 0.18f * grain + 0.08f * fine, 0.f, 1.f);
        }
    });
    return im.upload(true);
}

// ---------------------------------------------------------------- sand / silt: smooth wind-rippled sand & river sediment
Texture2D makeSand(int n) {
    Img im(n);
    rows(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float rip = std::sin((v * 12.f + gfbm(u, v, 4, 3, 61) * 2.6f) * 6.2831853f) * 0.5f + 0.5f;  // smooth ripples
            float fine = gfbm(u, v, 48, 3, 63), m = warped(u, v, 6, 4, 64, 0.35f);
            int i = y * n + x;
            float base = 0.54f + 0.09f * (m - 0.5f) + 0.045f * (fine - 0.5f) + 0.03f * (rip - 0.5f);
            float silt = std::clamp((m - 0.58f) * 2.6f, 0.f, 1.f);  // muddier patches
            im.r[i] = base * (1.03f - 0.22f * silt); im.g[i] = base * (0.94f - 0.20f * silt); im.b[i] = base * (0.76f - 0.14f * silt);
            im.h[i] = 0.35f + 0.32f * rip * (1.f - silt) + 0.08f * fine;
        }
    });
    // subtle scatter of smooth water-worn pebbles
    Rng rng(7);
    int stones = n * n / 700;
    for (int k = 0; k < stones; ++k) {
        float cx = rng.f() * n, cy = rng.f() * n, rad = rng.r(1.5f, 4.2f) * n / 1024.f;
        float g = rng.r(0.36f, 0.60f);
        int r = int(std::ceil(rad)) + 1;
        for (int oy = -r; oy <= r; ++oy)
            for (int ox = -r; ox <= r; ++ox) {
                float d = std::sqrt(float(ox * ox + oy * oy)) / rad;
                if (d > 1) continue;
                int i = im.idx(int(cx) + ox, int(cy) + oy);
                float dome = std::sqrt(1 - d * d);
                float cov = std::clamp((1.f - d) * 3.5f, 0.f, 1.f);
                im.r[i] = im.r[i] * (1 - cov) + g * (0.75f + 0.25f * dome) * cov;
                im.g[i] = im.g[i] * (1 - cov) + g * 0.95f * (0.75f + 0.25f * dome) * cov;
                im.b[i] = im.b[i] * (1 - cov) + g * 0.88f * (0.75f + 0.25f * dome) * cov;
                im.h[i] = std::max(im.h[i], 0.55f + 0.35f * dome);
            }
    }
    return im.upload(true);
}

// ---------------------------------------------------------------- soil: bare, eroded earth (smooth organic clods, no 1-px static)
Texture2D makeSoil(int n) {
    Img im(n);
    rows(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float m = warped(u, v, 6, 4, 71, 0.35f), c = gfbm(u, v, 20, 3, 72), f = gfbm(u, v, 56, 2, 73);
            // gentle desiccation rills
            float w = gfbm(u, v, 14, 3, 74);
            float rill = std::clamp(1.f - std::fabs(w - 0.5f) * 20.f, 0.f, 1.f);
            int i = y * n + x;
            float base = 0.31f + 0.09f * (m - 0.5f) + 0.045f * (f - 0.5f);
            float red = std::clamp((c - 0.5f) * 1.8f, 0.f, 1.f);
            im.r[i] = base * (1.24f + 0.14f * red); im.g[i] = base * (0.98f - 0.05f * red); im.b[i] = base * 0.72f;
            float ao = 1.f - 0.40f * rill;
            im.r[i] *= ao; im.g[i] *= ao; im.b[i] *= ao;
            im.h[i] = 0.5f + 0.22f * (m - 0.5f) - 0.28f * rill + 0.08f * f;
        }
    });
    Rng rng(9);
    int stones = n * n / 360;
    for (int k = 0; k < stones; ++k) {
        float cx = rng.f() * n, cy = rng.f() * n, rad = rng.r(2.0f, 6.5f) * n / 1024.f;
        float g = rng.r(0.34f, 0.54f);
        int r = int(std::ceil(rad)) + 1;
        for (int oy = -r; oy <= r; ++oy)
            for (int ox = -r; ox <= r; ++ox) {
                float d = std::sqrt(float(ox * ox + oy * oy)) / rad;
                if (d > 1) continue;
                int i = im.idx(int(cx) + ox, int(cy) + oy);
                float dome = std::sqrt(1 - d * d);
                float cov = std::clamp((1.f - d) * 3.5f, 0.f, 1.f);
                float lit = 0.65f + 0.35f * dome;
                im.r[i] = im.r[i] * (1 - cov) + g * lit * cov;
                im.g[i] = im.g[i] * (1 - cov) + g * 0.96f * lit * cov;
                im.b[i] = im.b[i] * (1 - cov) + g * 0.90f * lit * cov;
                im.h[i] = std::max(im.h[i], 0.52f + 0.40f * dome);
            }
    }
    return im.upload(true);
}


// ---------------------------------------------------------------- granite: crystalline, jointed into blocks
// Two scales of warped Voronoi joints break it into blocks; the surface is speckled with
// feldspar, quartz and biotite crystals; patina and lichen weather it.
Texture2D makeGranite(int n) {
    Img im(n);
    const int crystals = std::max(32, n / 6);
    rows(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float wu = (gfbm(u, v, 4, 3, 301) - 0.5f) * 0.09f, wv = (gfbm(u, v, 4, 3, 302) - 0.5f) * 0.09f;
            Cell a = cellular(u + wu, v + wv, 5, 311, 0.85f);
            Cell b = cellular(u + wu * 1.5f, v + wv * 1.5f, 13, 312, 0.9f);
            float joint = std::clamp((a.f2 - a.f1) * 7.f, 0.f, 1.f);
            float joint2 = std::clamp((b.f2 - b.f1) * 9.f, 0.f, 1.f);
            float tone = hashi(a.id, 0, 321);
            Cell k = cellular(u, v, crystals, 331, 1.f);
            float m = hashi(k.id, 1, 332);
            float cr, cg, cb;
            if (m < 0.30f) { cr = 0.70f; cg = 0.54f; cb = 0.47f; }        // pink K-feldspar
            else if (m < 0.55f) { cr = 0.80f; cg = 0.79f; cb = 0.76f; }   // quartz
            else if (m < 0.68f) { cr = 0.14f; cg = 0.13f; cb = 0.13f; }   // biotite
            else { cr = 0.60f; cg = 0.60f; cb = 0.57f; }                  // plagioclase
            float facet = 0.85f + 0.15f * std::clamp(1.f - k.f1 * 1.4f, 0.f, 1.f);
            float base = 0.5f + 0.12f * (tone - 0.5f);
            float r = (cr * 0.55f + base * 0.45f) * facet, g = (cg * 0.55f + base * 0.97f * 0.45f) * facet, bb = (cb * 0.55f + base * 0.93f * 0.45f) * facet;
            // warm iron patina in hollows, cool grey on exposed faces
            float pat = warped(u, v, 3, 4, 341, 0.7f);
            float stain = std::clamp((pat - 0.55f) * 3.f, 0.f, 1.f);
            r = r * (1 - 0.3f * stain) + 0.32f * 0.3f * stain; g = g * (1 - 0.35f * stain) + 0.2f * 0.35f * stain; bb = bb * (1 - 0.4f * stain) + 0.12f * 0.4f * stain;
            float lich = std::clamp((warped(u, v, 8, 3, 351, 0.5f) - 0.64f) * 5.f, 0.f, 1.f) * joint;
            r = r * (1 - lich) + 0.56f * lich; g = g * (1 - lich) + 0.6f * lich; bb = bb * (1 - lich) + 0.47f * lich;
            float ao = (0.35f + 0.65f * joint) * (0.75f + 0.25f * joint2);
            int i = y * n + x;
            im.r[i] = r * ao; im.g[i] = g * ao; im.b[i] = bb * ao;
            float dome = std::clamp(1.f - a.f1 * 0.7f, 0.f, 1.f);
            im.h[i] = std::clamp(0.12f + 0.55f * joint * (0.6f + 0.4f * dome) * (0.7f + 0.3f * joint2) + 0.08f * facet, 0.f, 1.f);
        }
    });
    return im.upload(true);
}

// ---------------------------------------------------------------- scree: angular broken rock
// Three scales of faceted angular stones (fine grit, medium chips, larger talus blocks) with
// internal rock grain, chipped edges and deep crevice shadows.
Texture2D makeScree(int n) {
    Img im(n);
    rows(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float wu = (gfbm(u, v, 8, 2, 401) - 0.5f) * 0.035f, wv = (gfbm(u, v, 8, 2, 402) - 0.5f) * 0.035f;
            float grain = tfbm(u, v, 96, 2, 405);
            float r = 0.14f + 0.04f * grain, g = 0.12f + 0.03f * grain, b = 0.10f + 0.02f * grain, h = 0.04f;   // dark fines
            static const int CELLS[3] = {15, 37, 79};
            for (int layer = 2; layer >= 0; --layer) {           // grit -> chips -> big angular blocks on top
                Cell c = cellular(u + wu, v + wv, CELLS[layer], 411 + layer * 7, 0.96f);
                float gap = c.f2 - c.f1;
                float edge = std::clamp((gap - 0.035f) * 16.f, 0.f, 1.f);
                if (edge <= 0.f) continue;
                float tone = hashi(c.id, 3, 421 + layer), kind = hashi(c.id, 5, 431 + layer);
                float sr, sg, sb;
                if (kind < 0.48f) { sr = sg = sb = 0.40f + 0.22f * tone; sb *= 0.96f; }                 // limestone grey
                else if (kind < 0.78f) { sr = 0.28f + 0.12f * tone; sg = sr * 0.98f; sb = sr * 1.05f; } // dark slate
                else { sr = 0.50f + 0.12f * tone; sg = sr * 0.85f; sb = sr * 0.68f; }                   // ochre sandstone
                // facets: quantise the direction to the stone's centre into flat cleavage faces
                float ang = std::atan2(c.cy, c.cx) + hashi(c.id, 9, 441 + layer) * 6.2832f;
                float faces = 4.f + std::floor(hashi(c.id, 11, 451 + layer) * 3.f);
                float fa = std::floor(ang / 6.2832f * faces) / faces * 6.2832f;
                float lit = 0.70f + 0.32f * std::cos(fa - 2.3f) * std::clamp(c.f1 * 2.6f, 0.f, 1.f);
                float rim = std::clamp(1.f - std::fabs(gap - 0.10f) * 14.f, 0.f, 1.f) * 0.10f;   // chipped ridge
                float baseH = layer == 2 ? 0.18f : (layer == 1 ? 0.40f : 0.64f);
                float hh = baseH + 0.34f * std::clamp(gap * 3.2f, 0.f, 1.f) + 0.06f * (grain - 0.5f);
                if (hh * edge <= h) continue;
                float shade = (lit + rim) * (0.45f + 0.55f * edge) * (0.90f + 0.20f * grain);
                r = sr * shade; g = sg * shade; b = sb * shade;
                h = hh * edge;
            }
            int i = y * n + x;
            im.r[i] = r; im.g[i] = g; im.b[i] = b; im.h[i] = std::clamp(h, 0.f, 1.f);
        }
    });
    return im.upload(true);
}

// ---------------------------------------------------------------- moorland: heather, moss, bracken, bilberry
// Clumps of each plant, chosen by large warped patch fields, over dark peat.
Texture2D makeMoor(int n) {
    Img im(n);
    rows(n, [&](int y) {
        for (int x = 0; x < n; ++x) {
            float u = float(x) / n, v = float(y) / n;
            float heather = warped(u, v, 2, 4, 501, 0.9f), moss = warped(u, v, 2, 4, 502, 0.9f), bracken = warped(u, v, 3, 4, 503, 0.8f);
            float r = 0.11f, g = 0.085f, b = 0.065f, h = 0.05f;   // peat
            for (int layer = 0; layer < 2; ++layer) {
                Cell c = cellular(u, v, layer ? 150 : 70, 511 + layer, 0.95f);
                float rad = layer ? 0.62f : 0.72f;
                float dome = std::clamp(1.f - c.f1 / rad, 0.f, 1.f);
                if (dome <= 0.f) continue;
                float pick = hashi(c.id, 1, 521 + layer), t = hashi(c.id, 2, 531 + layer);
                float wh = heather * 1.2f, wm = moss, wb = bracken * 0.9f, wl = 0.35f;
                float sum = wh + wm + wb + wl, p = pick * sum;
                float cr, cg, cb, ch;
                if (p < wh) { cr = 0.30f + 0.12f * t; cg = 0.19f + 0.04f * t; cb = 0.24f + 0.12f * t; ch = 0.8f; }         // heather, purple-brown
                else if (p < wh + wm) { cr = 0.27f + 0.1f * t; cg = 0.32f + 0.1f * t; cb = 0.11f + 0.03f * t; ch = 0.4f; } // moss
                else if (p < wh + wm + wb) { cr = 0.47f + 0.1f * t; cg = 0.27f + 0.05f * t; cb = 0.11f; ch = 0.9f; }      // dead bracken
                else { cr = 0.17f + 0.05f * t; cg = 0.29f + 0.06f * t; cb = 0.11f; ch = 0.6f; }                           // bilberry
                float fine = 0.8f + 0.4f * gnoise(u * 512.f, v * 512.f, 512, 541 + layer);
                float lit = (0.5f + 0.6f * dome) * fine;
                float hh = ch * (0.35f + 0.65f * dome) * (layer ? 0.7f : 1.f);
                if (hh <= h) continue;
                r = cr * lit; g = cg * lit; b = cb * lit; h = hh;
            }
            int i = y * n + x;
            im.r[i] = r; im.g[i] = g; im.b[i] = b; im.h[i] = h;
        }
    });
    return im.upload(true);
}

Texture2D sprite(int w, int h, float (*fn)(float u, float v)) {
    std::vector<unsigned char> px(size_t(w) * h * 4);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            float a = std::clamp(fn((x + 0.5f) / w, (y + 0.5f) / h), 0.f, 1.f);
            size_t i = (size_t(y) * w + x) * 4;
            px[i] = px[i + 1] = px[i + 2] = 255;
            px[i + 3] = (unsigned char)(a * 255);
        }
    Image im{px.data(), w, h, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
    Texture2D t = LoadTextureFromImage(im);
    GenTextureMipmaps(&t);
    SetTextureFilter(t, TEXTURE_FILTER_TRILINEAR);
    SetTextureWrap(t, TEXTURE_WRAP_CLAMP);
    return t;
}

// Load an optional PBR texture set from assets/textures/<name>/ (basecolor.jpg,
// normalogl.jpg, roughness.jpg, ao.jpg, height.jpg). Returns true if loaded.
bool loadPbrSet(const char* name, int maxRes, Texture2D& outAlbH, Texture2D& outNorm, Texture2D& outORM) {
    std::string appDir = GetApplicationDirectory();
    std::string base;
    for (const std::string& cand : {appDir + "assets/textures/" + name + "/",
                                    std::string("assets/textures/") + name + "/",
                                    appDir + "../Resources/assets/textures/" + name + "/"}) {
        if (FileExists((cand + "basecolor.jpg").c_str())) { base = cand; break; }
    }
    if (base.empty()) return false;

    auto loadResized = [&](const std::string& path) -> Image {
        if (!FileExists(path.c_str())) return Image{};
        Image im = LoadImage(path.c_str());
        if (!im.data) return Image{};
        if (im.width > maxRes || im.height > maxRes) ImageResize(&im, maxRes, maxRes);
        ImageFormat(&im, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);
        return im;
    };
    Image col = loadResized(base + "basecolor.jpg");
    if (!col.data) return false;
    Image nrm = loadResized(base + "normalogl.jpg");
    Image rgh = loadResized(base + "roughness.jpg");
    Image ao  = loadResized(base + "ao.jpg");
    Image hgt = loadResized(base + "height.jpg");

    const int W = col.width, H = col.height;
    const size_t N = size_t(W) * H;
    unsigned char* cpx = (unsigned char*)col.data;
    unsigned char* hpx = hgt.data && hgt.width == W && hgt.height == H ? (unsigned char*)hgt.data : nullptr;
    unsigned char* rpx = rgh.data && rgh.width == W && rgh.height == H ? (unsigned char*)rgh.data : nullptr;
    unsigned char* apx = ao.data && ao.width == W && ao.height == H ? (unsigned char*)ao.data : nullptr;

    // Pack basecolor RGB + height A
    for (size_t i = 0; i < N; ++i) cpx[i * 4 + 3] = hpx ? hpx[i * 4] : 128;

    auto uploadTex = [](const Image& im) {
        Texture2D t = LoadTextureFromImage(im);
        GenTextureMipmaps(&t);
        SetTextureFilter(t, TEXTURE_FILTER_ANISOTROPIC_16X);
        SetTextureWrap(t, TEXTURE_WRAP_REPEAT);
        return t;
    };
    outAlbH = uploadTex(col);

    // Normal map (fallback flat normal if missing)
    if (nrm.data) {
        outNorm = uploadTex(nrm);
    } else {
        Image flat = GenImageColor(4, 4, Color{128, 128, 255, 255});
        outNorm = uploadTex(flat);
        UnloadImage(flat);
    }

    // Packed ORM: R = AO, G = Roughness, B = Height, A = 255
    std::vector<unsigned char> ormPx(N * 4, 255);
    for (size_t i = 0; i < N; ++i) {
        ormPx[i * 4 + 0] = apx ? apx[i * 4] : 255;
        ormPx[i * 4 + 1] = rpx ? rpx[i * 4] : 200;
        ormPx[i * 4 + 2] = hpx ? hpx[i * 4] : 128;
    }
    Image ormIm{ormPx.data(), W, H, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
    outORM = uploadTex(ormIm);

    UnloadImage(col);
    if (nrm.data) UnloadImage(nrm);
    if (rgh.data) UnloadImage(rgh);
    if (ao.data)  UnloadImage(ao);
    if (hgt.data) UnloadImage(hgt);
    std::fprintf(stderr, "[tex] loaded PBR set '%s' (%dx%d)\n", name, W, H);
    return true;
}

}  // namespace

Set generate(int quality) {
    Set s;
    int big = quality >= 2 ? 1024 : quality == 1 ? 1024 : 512;
    int pbrRes = quality >= 2 ? 2048 : 1024;
    {
        Texture2D gn{}, go{};
        if (loadPbrSet("grass", pbrRes, s.grass, gn, go)) {
            if (gn.id) UnloadTexture(gn);
            if (go.id) UnloadTexture(go);
        } else {
            s.grass = makeGrass(big);
        }
    }
    s.asphaltPbr = loadPbrSet("asphalt", pbrRes, s.asphalt, s.asphaltNormal, s.asphaltORM);
    if (!s.asphaltPbr) {
        s.asphalt = makeAsphalt(big);
        Image flatN = GenImageColor(4, 4, Color{128, 128, 255, 255});
        Image flatO = GenImageColor(4, 4, Color{255, 210, 128, 255});
        s.asphaltNormal = LoadTextureFromImage(flatN);
        s.asphaltORM = LoadTextureFromImage(flatO);
        UnloadImage(flatN); UnloadImage(flatO);
    }
    s.gravel = makeGravel(quality >= 1 ? 1024 : 512);
    s.rock = makeRock(big);
    s.sand = makeSand(quality >= 1 ? 1024 : 512);
    s.soil = makeSoil(quality >= 1 ? 1024 : 512);
    s.granite = makeGranite(quality >= 1 ? 1024 : 512);
    s.scree = makeScree(quality >= 1 ? 1024 : 512);
    s.moor = makeMoor(quality >= 1 ? 1024 : 512);
    s.soft = sprite(64, 64, [](float u, float v) {
        float d = std::sqrt((u - 0.5f) * (u - 0.5f) + (v - 0.5f) * (v - 0.5f)) * 2;
        return std::exp(-d * d * 4.5f) * (1 - std::clamp((d - 0.9f) * 10.f, 0.f, 1.f));
    });
    s.streak = sprite(16, 128, [](float u, float v) {
        float x = (u - 0.5f) * 2;
        float body = std::exp(-x * x * 6.f);
        float along = std::pow(std::sin(3.14159f * v), 0.7f) * (0.35f + 0.65f * v);  // brighter at the leading end
        return body * along;
    });
    s.ring = sprite(64, 64, [](float u, float v) {
        float d = std::sqrt((u - 0.5f) * (u - 0.5f) + (v - 0.5f) * (v - 0.5f)) * 2;
        float ring = std::exp(-std::pow((d - 0.78f) / 0.09f, 2.f));
        return ring + 0.15f * std::exp(-d * d * 8.f);
    });
    return s;
}

void unload(Set& s) {
    for (Texture2D* t : {&s.grass, &s.asphalt, &s.asphaltNormal, &s.asphaltORM, &s.gravel, &s.rock, &s.sand, &s.soil, &s.granite, &s.scree, &s.moor, &s.soft, &s.streak, &s.ring})
        if (t->id) { UnloadTexture(*t); *t = Texture2D{}; }
}

}  // namespace tex
