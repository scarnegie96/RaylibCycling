#pragma once
// Shared helpers for the world generator (noise, grids, threads).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <thread>
#include <vector>

namespace wmap::detail {

constexpr float PI = 3.14159265358979f;

inline uint32_t hashu(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}
inline uint32_t hash3(int a, int b, uint32_t s) { return hashu(uint32_t(a) * 0x9E3779B1u ^ hashu(uint32_t(b) * 0x85EBCA77u ^ s)); }
inline float hashf(int a, int b, uint32_t s) { return (hash3(a, b, s) >> 8) * (1.f / 16777216.f); }

// 2D gradient noise in -1..1
inline float gnoise(float x, float y, uint32_t s) {
    int xi = int(std::floor(x)), yi = int(std::floor(y));
    float fx = x - xi, fy = y - yi;
    auto grad = [&](int i, int j, float dx, float dy) {
        float a = hashf(i, j, s) * 2 * PI;
        return std::cos(a) * dx + std::sin(a) * dy;
    };
    float u = fx * fx * fx * (fx * (fx * 6 - 15) + 10), v = fy * fy * fy * (fy * (fy * 6 - 15) + 10);
    float n00 = grad(xi, yi, fx, fy), n10 = grad(xi + 1, yi, fx - 1, fy);
    float n01 = grad(xi, yi + 1, fx, fy - 1), n11 = grad(xi + 1, yi + 1, fx - 1, fy - 1);
    float a = n00 + (n10 - n00) * u, b = n01 + (n11 - n01) * u;
    return (a + (b - a) * v) * 1.41f;
}
// fractal sum in about -1..1
inline float fbm(float x, float y, int oct, uint32_t s, float lac = 2.03f, float gain = 0.5f) {
    float sum = 0, amp = 1, norm = 0;
    for (int i = 0; i < oct; ++i) {
        sum += gnoise(x, y, s + uint32_t(i) * 101u) * amp;
        norm += amp;
        float nx = x * 0.8f - y * 0.6f, ny = x * 0.6f + y * 0.8f;
        x = nx * lac; y = ny * lac;
        amp *= gain;
    }
    return sum / norm;
}
// ridged multifractal in 0..1 (sharp crests)
inline float ridged(float x, float y, int oct, uint32_t s) {
    float sum = 0, amp = 0.5f, w = 1, norm = 0;
    for (int i = 0; i < oct; ++i) {
        float r = 1.f - std::fabs(gnoise(x, y, s + uint32_t(i) * 131u));
        r *= r;
        r *= w;
        w = std::clamp(r * 1.8f, 0.f, 1.f);
        sum += r * amp;
        norm += amp;
        float nx = x * 0.8f - y * 0.6f, ny = x * 0.6f + y * 0.8f;
        x = nx * 2.1f; y = ny * 2.1f;
        amp *= 0.5f;
    }
    return sum / norm;
}
inline float sstep(float a, float b, float x) {
    float t = std::clamp((x - a) / (b - a), 0.f, 1.f);
    return t * t * (3 - 2 * t);
}
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float smin(float a, float b, float k) {
    float h = std::max(k - std::fabs(a - b), 0.f) / k;
    return std::min(a, b) - h * h * k * 0.25f;
}

template <class F>
void parallelFor(int n, F&& fn) {
    unsigned T = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
    if (n < 64 || T == 1) { for (int i = 0; i < n; ++i) fn(i); return; }
    std::vector<std::thread> th;
    for (unsigned t = 0; t < T; ++t) th.emplace_back([&, t] { for (int i = int(t); i < n; i += int(T)) fn(i); });
    for (auto& x : th) x.join();
}

// How a world's size sets the generator's scales. Worlds are compact (5 or 10 km square),
// each a designed little region with valleys, ridges, towns and plenty of road; bigger
// sizes still work and keep the old regional character. Everything is in real metres.
inline float autoCell(float size) { return std::clamp(std::round(size / 1024.f), 5.f, 20.f); }
struct Scale {
    float size = 20480, cell = 20;
    float k = 1;               // linear size relative to a 20 km world (clamped 0.25 .. 1)
    bool compact = false;      // 12 km or less: a designed region, not a slice of a continent
    float gq = 4;              // game scale on runoff (small maps: more, bigger streams)
    float land = 1;            // wavelength scale for relief and landforms
    float biomeWarp = 260, biomeWarpLen = 900;
    // towns, POIs and links (road builder)
    float townSpacing = 4200, villageSpacing = 1350, hamletSpacing = 650;
    float passSpacing = 1400, viewSpacing = 1100, landmarkSpacing = 1000, crossingSpacing = 1100;
    float edge = 900, maxLink = 11000;
    float loopMin = 600, loopMax = 14000;
    int maxTowns = 7, maxVillages = 40, maxHamlets = 10;
    int maxPasses = 4, maxViews = 6, maxLandmarks = 8, maxCrossings = 6;
};
inline Scale scaleFor(float size, float cell) {
    Scale s;
    s.size = size;
    s.cell = cell;
    s.k = std::clamp(size / 20480.f, 0.25f, 1.f);
    s.compact = size <= 12288.f;
    const float k = s.k, sk = std::sqrt(k), area = (size / 20480.f) * (size / 20480.f);
    s.gq = 4.f / std::pow(k, 0.75f);
    s.land = s.compact ? 0.55f + 0.45f * (k - 0.25f) / 0.75f : 1.f;
    s.biomeWarp = 260.f * sk;
    s.biomeWarpLen = 900.f * sk;
    s.townSpacing = std::max(1450.f, 4200.f * k);
    s.villageSpacing = std::max(780.f, 1350.f * sk);
    s.hamletSpacing = std::max(520.f, 1100.f * sk);
    s.passSpacing = std::max(850.f, 1800.f * sk);
    s.viewSpacing = std::max(780.f, 1600.f * sk);
    s.landmarkSpacing = std::max(720.f, 1500.f * sk);
    s.crossingSpacing = std::max(750.f, 1600.f * sk);
    s.edge = std::max(240.f, 900.f * k);
    s.maxLink = s.compact ? size * 0.48f : 11000.f * sk;
    s.loopMin = std::max(280.f, 600.f * sk);
    s.loopMax = std::max(3200.f, 14000.f * k);
    if (s.compact) {
        // Clean, purposeful density for 5 km (a5=1) and 10 km (a5=4) without tangled webs
        const float a5 = (size / 5120.f) * (size / 5120.f);   // 1 at 5 km, 4 at 10 km
        const float f = std::pow(a5, 0.55f);                  // 1 at 5 km, ~2.14 at 10 km
        s.maxTowns = std::max(2, int(std::lround(2.f * f)));
        s.maxVillages = std::max(3, int(std::lround(3.f * f)));
        s.maxHamlets = std::max(2, int(std::lround(3.f * f)));
        s.maxPasses = std::max(1, int(std::lround(1.5f * f)));
        s.maxViews = std::max(2, int(std::lround(2.f * f)));
        s.maxLandmarks = std::max(2, int(std::lround(3.f * f)));
        s.maxCrossings = std::max(2, int(std::lround(2.f * f)));
    } else {
        // Large multi-region worlds (20 km+): spacious lowland town networks + scenic alpine climbs
        const float f = std::pow(area, 0.6f);
        s.maxTowns = std::max(4, int(std::lround(6.f * f)));
        s.maxVillages = std::max(6, int(std::lround(10.f * f)));
        s.maxHamlets = std::max(5, int(std::lround(8.f * f)));
        s.maxPasses = std::max(3, int(std::lround(4.f * f)));
        s.maxViews = std::max(3, int(std::lround(5.f * f)));
        s.maxLandmarks = std::max(5, int(std::lround(8.f * f)));
        s.maxCrossings = std::max(4, int(std::lround(6.f * f)));
    }
    return s;
}

inline int64_t ckey(int a, int b) { return (int64_t(a) << 32) ^ int64_t(uint32_t(b)); }
constexpr float HASH = 64.f;   // spatial hash cell (m)

// distance from p to segment ab, with the parameter t
inline float segDist(float px, float pz, float ax, float az, float bx, float bz, float& t) {
    float ex = bx - ax, ez = bz - az;
    t = std::clamp(((px - ax) * ex + (pz - az) * ez) / std::max(1e-9f, ex * ex + ez * ez), 0.f, 1.f);
    float dx = ax + ex * t - px, dz = az + ez * t - pz;
    return std::sqrt(dx * dx + dz * dz);
}

}  // namespace wmap::detail
