// World queries: smooth height, biome weights, the full sample with fine detail (channels,
// road formation, terraces, micro relief), the road network, the binary cache.
#include <cstdio>
#include <cstring>
#include <fstream>

#include "world/WorldInternal.h"
#include "world/WorldMap.h"

namespace wmap {
using namespace detail;

namespace {
constexpr float HW = 3.6f;
constexpr float SHORE = 0.3f;
inline float cr(float p0, float p1, float p2, float p3, float t) {
    return p1 + 0.5f * t * (p2 - p0 + t * (2 * p0 - 5 * p1 + 4 * p2 - p3 + t * (3 * (p1 - p2) + p3 - p0)));
}
}  // namespace

bool Map::inside(float x, float z, float m) const {
    return x >= x0 + m && z >= z0 + m && x <= x0 + (n - 1) * cell - m && z <= z0 + (n - 1) * cell - m;
}

float Map::height(float x, float z) const {
    float fx = std::clamp((x - x0) / cell, 0.f, float(n - 1) - 1e-3f), fz = std::clamp((z - z0) / cell, 0.f, float(n - 1) - 1e-3f);
    int i = int(fx), k = int(fz);
    float tx = fx - i, tz = fz - k;
    auto G = [&](int a, int b) { return h[size_t(std::clamp(b, 0, n - 1)) * n + std::clamp(a, 0, n - 1)]; };
    float r[4];
    for (int q = 0; q < 4; ++q) {
        int b = k - 1 + q;
        r[q] = cr(G(i - 1, b), G(i, b), G(i + 1, b), G(i + 2, b), tx);
    }
    float v = cr(r[0], r[1], r[2], r[3], tz);
    // Catmull-Rom overshoots at sharp steps: keep within the local cell's range (+ a little)
    float lo = std::min({G(i, k), G(i + 1, k), G(i, k + 1), G(i + 1, k + 1)}), hi = std::max({G(i, k), G(i + 1, k), G(i, k + 1), G(i + 1, k + 1)});
    v = std::clamp(v, lo - 0.5f, hi + 0.5f);
    if (hasOcean) {   // beyond the edge the seabed runs on to the horizon
        float ox = std::max({0.f, x0 - x, x - (x0 + (n - 1) * cell)}), oz = std::max({0.f, z0 - z, z - (z0 + (n - 1) * cell)});
        float out = std::max(ox, oz);
        if (out > 0) v = lerpf(std::min(v, seaLevel - 0.5f), seaLevel - 18.f, sstep(0.f, 600.f, out));
    }
    return v;
}

bool Map::isOcean(float x, float z) const {
    if (!hasOcean) return false;
    if (!inside(x, z)) return true;
    if (ocean.empty()) return height(x, z) < seaLevel;
    int i = std::clamp(int(std::lround((x - x0) / cell)), 0, n - 1), k = std::clamp(int(std::lround((z - z0) / cell)), 0, n - 1);
    return ocean[size_t(k) * n + i] != 0;
}

float Map::coastDistance(float x, float z) const {
    if (!hasOcean || coast.empty()) return 1e4f;
    if (!inside(x, z)) {
        float ox = std::max({0.f, x0 - x, x - (x0 + (n - 1) * cell)}), oz = std::max({0.f, z0 - z, z - (z0 + (n - 1) * cell)});
        float fx = std::clamp((x - x0) / ccell, 0.f, float(cn - 1)), fz = std::clamp((z - z0) / ccell, 0.f, float(cn - 1));
        return coast[size_t(int(fz)) * cn + int(fx)] - std::max(ox, oz);
    }
    float fx = std::clamp((x - x0) / ccell, 0.f, float(cn - 1) - 1e-3f), fz = std::clamp((z - z0) / ccell, 0.f, float(cn - 1) - 1e-3f);
    int i = int(fx), k = int(fz);
    float tx = fx - i, tz = fz - k;
    auto G = [&](int a, int b) { return coast[size_t(b) * cn + a]; };
    return lerpf(lerpf(G(i, k), G(i + 1, k), tx), lerpf(G(i, k + 1), G(i + 1, k + 1), tx), tz);
}

void Map::biomeAt(float x, float z, float w[BIOMES]) const {
    float fx = std::clamp((x - x0) / ccell, 0.f, float(cn - 1) - 1e-3f), fz = std::clamp((z - z0) / ccell, 0.f, float(cn - 1) - 1e-3f);
    int i = int(fx), k = int(fz);
    float tx = fx - i, tz = fz - k;
    const auto& a = biome[size_t(k) * cn + i];
    const auto& b = biome[size_t(k) * cn + i + 1];
    const auto& c = biome[size_t(k + 1) * cn + i];
    const auto& d = biome[size_t(k + 1) * cn + i + 1];
    for (int q = 0; q < BIOMES; ++q) w[q] = lerpf(lerpf(a[q], b[q], tx), lerpf(c[q], d[q], tx), tz);
}

float Map::roadNearest(float x, float z, float& px, float& pz, float& py, int* cls) const {
    int gx = int(std::floor(x / HASH)), gz = int(std::floor(z / HASH));
    float best = 1e30f;
    for (int dz = -2; dz <= 2; ++dz)
        for (int dx = -2; dx <= 2; ++dx) {
            auto it = roadCells.find(ckey(gx + dx, gz + dz));
            if (it == roadCells.end()) continue;
            for (const Ref& r : it->second) {
                const Road& rd = roads[r.a];
                const RoadPt& a = rd.pts[r.b];
                const RoadPt& b = rd.pts[r.b + 1];
                float t;
                float d = segDist(x, z, a.x, a.z, b.x, b.z, t);
                if (d < best) {
                    best = d;
                    px = lerpf(a.x, b.x, t); pz = lerpf(a.z, b.z, t); py = lerpf(a.y, b.y, t);
                    if (cls) *cls = rd.cls;
                }
            }
        }
    return best > 1e29f ? 1e4f : best;
}

std::vector<Bridge> Map::bridgesNear(float x, float z, float r) const {
    std::vector<Bridge> out;
    int c = int(std::ceil(r / HASH)) + 1;
    int gx = int(std::floor(x / HASH)), gz = int(std::floor(z / HASH));
    for (int dz = -c; dz <= c; ++dz)
        for (int dx = -c; dx <= c; ++dx) {
            auto it = bridgeCells.find(ckey(gx + dx, gz + dz));
            if (it == bridgeCells.end()) continue;
            for (int b : it->second)
                if (std::hypot(bridges[b].x - x, bridges[b].z - z) <= r) out.push_back(bridges[b]);
        }
    return out;
}

void Map::index() {
    riverCells.clear();
    roadCells.clear();
    bridgeCells.clear();
    for (size_t r = 0; r < rivers.size(); ++r)
        for (size_t j = 0; j + 1 < rivers[r].pts.size(); ++j) {
            const RiverPt& a = rivers[r].pts[j];
            const RiverPt& b = rivers[r].pts[j + 1];
            float pad = std::max(a.half, b.half) + 28.f;
            int gx0 = int(std::floor((std::min(a.x, b.x) - pad) / HASH));
            int gx1 = int(std::floor((std::max(a.x, b.x) + pad) / HASH));
            int gz0 = int(std::floor((std::min(a.z, b.z) - pad) / HASH));
            int gz1 = int(std::floor((std::max(a.z, b.z) + pad) / HASH));
            for (int gz = gz0; gz <= gz1; ++gz)
                for (int gx = gx0; gx <= gx1; ++gx)
                    riverCells[ckey(gx, gz)].push_back({int(r), int(j)});
        }
    for (size_t r = 0; r < roads.size(); ++r)
        for (size_t j = 0; j + 1 < roads[r].pts.size(); ++j) {
            const RoadPt& a = roads[r].pts[j];
            const RoadPt& b = roads[r].pts[j + 1];
            roadCells[ckey(int(std::floor((a.x + b.x) * 0.5f / HASH)), int(std::floor((a.z + b.z) * 0.5f / HASH)))].push_back({int(r), int(j)});
        }
    for (size_t b = 0; b < bridges.size(); ++b)
        bridgeCells[ckey(int(std::floor(bridges[b].x / HASH)), int(std::floor(bridges[b].z / HASH)))].push_back(int(b));
}

Sample Map::sample(float x, float z) const {
    Sample s;
    const uint32_t seed = params.seed * 747796405u + 2891336453u;
    float base = height(x, z);
    if (hasOcean && !inside(x, z, cell)) {   // the open sea to the horizon
        biomeAt(x, z, s.w);
        s.h = base;
        s.water = seaLevel;
        s.waterW = 1e4f;
        s.sand = 1.f;
        s.moist = 1.f;
        s.temp = temp.empty() ? 15.f : temp[0];
        return s;
    }
    // biome weights (warped like the landforms, so detail agrees with the shapes)
    {
        const Scale S = scaleFor(params.size, cell);
        float wx = x + S.biomeWarp * fbm(x / S.biomeWarpLen, z / S.biomeWarpLen, 3, seed + 61);
        float wz = z + S.biomeWarp * fbm(x / S.biomeWarpLen + 7.f, z / S.biomeWarpLen, 3, seed + 62);
        biomeAt(wx, wz, s.w);
    }
    // grid fields
    float lakeLvl = -1e9f;
    {
        float fx = std::clamp((x - x0) / cell, 0.f, float(n - 1) - 1e-3f), fz = std::clamp((z - z0) / cell, 0.f, float(n - 1) - 1e-3f);
        int i = int(fx), k = int(fz);
        float tx = fx - i, tz = fz - k;
        auto bl = [&](const std::vector<float>& g) {
            size_t a = size_t(k) * n + i;
            return lerpf(lerpf(g[a], g[a + 1], tx), lerpf(g[a + n], g[a + n + 1], tx), tz);
        };
        s.moist = bl(moist);
        s.sand = bl(sand);
        s.temp = bl(temp);
        // lakes, ponds, salt flats around this point
        float lvl = -1e9f;
        bool playa = false;
        for (int dk = -1; dk <= 2; ++dk)
            for (int di = -1; di <= 2; ++di) {
                int a = std::clamp(i + di, 0, n - 1), b = std::clamp(k + dk, 0, n - 1);
                int l = lakeId[size_t(b) * n + a];
                if (l < 0) continue;
                if (lakes[l].playa) { if (di >= 0 && di <= 1 && dk >= 0 && dk <= 1) playa = true; continue; }
                lvl = std::max(lvl, lakes[l].level);
            }
        lakeLvl = lvl;
        if (lvl > -1e8f) {
            if (base < lvl + 0.05f) { s.water = lvl; s.waterW = 1e3f; }
            s.bank = 1.f - sstep(0.f, 2.5f, base - lvl);
            s.bankLevel = lvl;
            s.wet = std::max(s.wet, s.bank * 0.6f);
        }
        if (playa) { s.sediment = 1.f; s.sand = std::max(s.sand, 0.5f); }
    }
    // micro relief by biome: hummocks, rocks breaking the surface, dune ripples...
    float rough = 0.6f * s.w[Meadow] + 0.9f * s.w[Forest] + 1.3f * s.w[Boreal] + 2.2f * s.w[Alpine] + 0.4f * s.w[Steppe] + 0.5f * s.w[Savanna] +
                  1.6f * s.w[Scrub] + 0.9f * s.w[Dunes] + 1.4f * s.w[Badlands] + 0.15f * s.w[Wetland];
    float detail = rough * (fbm(x / 45.f, z / 45.f, 3, seed + 201) + 0.35f * fbm(x / 14.f, z / 14.f, 2, seed + 202));
    // mesa country: sharpen the grid's smooth slopes into ledges and cliffs
    float terr = 0;
    if (s.w[Badlands] > 0.05f) {
        const float stepH = 7.f;
        float q = base / stepH;
        float f = q - std::floor(q);
        float tq = std::floor(q) + sstep(0.55f, 0.95f, f);
        terr = (tq * stepH - base) * sstep(0.3f, 0.75f, s.w[Badlands]) * 0.85f;   // only in real mesa country
    }
    // rivers and washes (segments are indexed into every overlapped 64 m cell, so a single cell lookup covers even 90 m trunk rivers)
    float forced = 0, bestF = 0, bestDD = 1e9f;
    bool bestWet = false;
    float water = -1e9f, fvx = 0, fvz = 0, wW = 0, bank = 0, bankLevel = -1e9f, sed = 0, wet = 0;
    float fade = 1.f;   // detail fades towards water and roads
    {
        int gx = int(std::floor(x / HASH)), gz = int(std::floor(z / HASH));
        auto it = riverCells.find(ckey(gx, gz));
        if (it != riverCells.end()) {
            for (const Ref& r : it->second) {
                const River& R = rivers[r.a];
                const RiverPt& a = R.pts[r.b];
                const RiverPt& b = R.pts[r.b + 1];
                float t;
                float dd = segDist(x, z, a.x, a.z, b.x, b.z, t);
                float half = lerpf(a.half, b.half, t);
                float L = lerpf(a.level, b.level, t);
                if (R.dry) {
                    if (dd > half + 6.f) continue;
                    float f = 1.f - sstep(half * 0.7f, half + 5.f, dd);
                    sed = std::max(sed, f);
                    wet = std::max(wet, 0.12f * f);
                    float ch = L + std::max(0.f, dd - half * 0.6f) * 0.12f;
                    if (!bestWet && f > bestF) { bestF = f * 0.8f; forced = ch; }
                    fade = std::min(fade, sstep(half * 0.5f, half + 10.f, dd));
                    continue;
                }
                float depth = lerpf(a.depth, b.depth, t);
                float bankW = std::clamp(3.2f + half * 0.34f, 3.5f, 13.f);
                float bankH = 0.65f + depth * 0.25f;
                fade = std::min(fade, sstep(half, half + bankW + 14.f, dd));
                if (dd > half + bankW + 18.f) continue;
                // Gentle organic shoreline wobble so banks form natural coves & gravel bars instead of straight canals
                float wobScale = 18.f + half * 0.8f;
                float wob = fbm(x / wobScale, z / wobScale, 2, seed + 301)
                          * std::min(half * 0.16f, 2.8f) * sstep(half * 0.35f, half * 0.85f, dd);
                float ddEff = std::max(0.f, dd + wob);
                // Deep U-shaped river channel with smooth, natural sloping riverbanks (avoids grid-faceted cliffs)
                float u = ddEff / std::max(0.5f, half);
                float bed = L - depth * std::pow(std::max(0.f, 1.f - 0.90f * std::min(1.f, u * u)), 0.55f);
                float bankSlope = L + smin(std::max(0.f, ddEff - half) * (bankH / std::max(2.2f, bankW * 0.85f)), bankH, 0.45f);
                float bankBlend = sstep(half * 0.80f, half + bankW * 0.72f, ddEff);
                float ch = lerpf(bed, bankSlope, bankBlend);
                float f = 1.f - sstep(half + bankW * 0.65f, half + bankW + 5.f, ddEff);
                // Wet channel always beats a neighbouring river's dry bank; where two wet channels meet
                // at a confluence, the deeper carved channel wins so tributaries never dam the mainstem.
                bool candWet = ch < L - 0.02f;
                bool take = false;
                if (candWet && bestWet) {
                    if (ch < forced - 0.05f || (std::fabs(ch - forced) <= 0.05f && ddEff < bestDD)) take = true;
                } else if (candWet && !bestWet) {
                    take = true;
                } else if (!candWet && !bestWet) {
                    if (f > bestF + 1e-3f || (f >= bestF - 1e-3f && ddEff < bestDD)) take = true;
                }
                if (take) {
                    bestWet = candWet;
                    bestF = std::max(bestF, f); forced = ch; bestDD = ddEff;
                    if (candWet || ddEff < half + bankW) {
                        water = L;
                        float tx = b.x - a.x, tz = b.z - a.z, tl = std::max(1e-3f, std::hypot(tx, tz));
                        float slope = std::max(0.f, a.level - b.level) / tl;
                        float speed = std::clamp(std::sqrt(slope) * 9.f, 0.25f, 2.6f);
                        fvx = tx / tl * speed; fvz = tz / tl * speed;
                        wW = 2 * half;
                    }
                }
                // Tight, realistic damp cobble/shingle shoreline (1.8..4.2 m) so meadows & trees grow up to the bank
                float shorePad = std::clamp(1.6f + half * 0.12f, 1.8f, 4.2f);
                bank = std::max(bank, 1.f - sstep(half * 0.92f, half + shorePad, ddEff));
                if (ddEff < half + bankW + 10.f) bankLevel = std::max(bankLevel, L);
                wet = std::max(wet, 1.f - sstep(half * 0.90f, half + shorePad * 0.85f, ddEff));
            }
        }
    }
    // the road network: the land is formed to the nearest road
    // nearest road, and the nearest one at a clearly different level (the next leg of a
    // switchback, a road passing above): between the two the slope runs from one to the other
    bool overTunnel = false;
    float rd = 1e4f, ry = 0, rd2 = 1e4f, ry2 = 0, rdF = 1e4f, ryF = 0, rdT = 1e4f, ryT = 0;   // F: the nearest stretch on the land (formation), T: in a tunnel
    float rdB = 1e4f, ryB = 0, hwB = HW;   // B: the nearest bridge span
    int cls = -1;
    uint8_t surf = SurfAsphalt;
    float hwF = HW, juncDrop = 0.f;
    {
        struct C { float d, y; int cls, road, seg; uint8_t surf; bool form; };
        C cand[48];
        int nc = 0;
        int gx = int(std::floor(x / HASH)), gz = int(std::floor(z / HASH));
        for (int dz = -2; dz <= 2; ++dz)
            for (int dx = -2; dx <= 2; ++dx) {
                auto it = roadCells.find(ckey(gx + dx, gz + dz));
                if (it == roadCells.end()) continue;
                for (const Ref& r : it->second) {
                    const Road& R = roads[r.a];
                    const RoadPt& a = R.pts[r.b];
                    const RoadPt& b = R.pts[r.b + 1];
                    float t;
                    float d = segDist(x, z, a.x, a.z, b.x, b.z, t);
                    if (d > 110.f) continue;
                    if (a.kind == 1 && b.kind == 1) { if (d < rdT) { rdT = d; ryT = lerpf(a.y, b.y, t); } continue; }   // in a tunnel: the land above is untouched
                    if (a.kind == 2 && b.kind == 2 && d < rdB) { rdB = d; ryB = lerpf(a.y, b.y, t); hwB = roadHalfWidth(R.cls); }
                    // Land segments and abutment transition segments form the approach embankment right up to the abutment;
                    // pure bridge spans (a.kind == 2 && b.kind == 2) leave the valley/river open beneath the deck.
                    bool form = !(a.kind == 2 && b.kind == 2);
                    // past a tunnel portal (beyond the open end of the cutting) nothing is formed
                    if (form && (a.kind == 1 || b.kind == 1)) {
                        float ex = b.x - a.x, ez = b.z - a.z;
                        float tr = ((x - a.x) * ex + (z - a.z) * ez) / std::max(1e-6f, ex * ex + ez * ez);
                        if ((b.kind == 1 && tr > 0.6f) || (a.kind == 1 && tr < 0.4f)) form = false;
                    }
                    C c{d, lerpf(a.y, b.y, t), R.cls, r.a, r.b, t < 0.5f ? a.surface : b.surface, form};
                    if (nc < 48) cand[nc++] = c;
                    else {
                        int w = 0;
                        for (int q = 1; q < 48; ++q) if (cand[q].d > cand[w].d) w = q;
                        if (c.d < cand[w].d) cand[w] = c;
                    }
                }
            }
        int best = -1;
        for (int q = 0; q < nc; ++q) {
            if (cand[q].d < rd) { rd = cand[q].d; ry = cand[q].y; cls = cand[q].cls; surf = cand[q].surf; }
            if (cand[q].form && cand[q].d < rdF) { rdF = cand[q].d; ryF = cand[q].y; hwF = roadHalfWidth(cand[q].cls); best = q; }
        }
        overTunnel = rdT < rdF;
        if (overTunnel) { rdF = 1e4f; best = -1; }   // over a tunnel (past its portal): the hill stays whole
        if (best >= 0) {
            const float ryBest = ryF;
            // Smoothly blend formation height across distinct roads at the same level (junctions & merging branches),
            // eliminating vertical Voronoi terrain cliffs where meeting branches have different grades.
            struct RBest { int road; float d, sd, y; };
            RBest rb[12];
            int nrb = 0;
            for (int q = 0; q < nc; ++q) {
                if (!cand[q].form || std::fabs(cand[q].y - ryBest) > 3.0f) continue;
                float sd = cand[q].d - roadHalfWidth(cand[q].cls);
                int idx = -1;
                for (int k = 0; k < nrb; ++k) if (rb[k].road == cand[q].road) { idx = k; break; }
                if (idx >= 0) {
                    if (cand[q].d < rb[idx].d) rb[idx] = {cand[q].road, cand[q].d, sd, cand[q].y};
                } else if (nrb < 12) {
                    rb[nrb++] = {cand[q].road, cand[q].d, sd, cand[q].y};
                }
            }
            if (nrb > 1) {
                float minSD = 1e9f;
                for (int k = 0; k < nrb; ++k) minSD = std::min(minSD, rb[k].sd);
                float wSum = 0.f, ySum = 0.f, yMin = 1e9f, yMax = -1e9f, wOther = 0.f;
                for (int k = 0; k < nrb; ++k) {
                    float diff = rb[k].sd - minSD;
                    if (diff > 16.f) continue;
                    float w = std::exp(-diff / 2.6f);
                    wSum += w;
                    ySum += w * rb[k].y;
                    if (w > 0.12f) { yMin = std::min(yMin, rb[k].y); yMax = std::max(yMax, rb[k].y); }
                    if (rb[k].road != cand[best].road) wOther = std::max(wOther, w);
                }
                if (wSum > 0.f) {
                    ryF = ySum / wSum;
                    if (wOther > 0.15f && yMax > yMin + 0.15f) {
                        juncDrop = 0.22f * std::min(1.f, (yMax - yMin) * 0.6f)
                                 * sstep(0.15f, 0.70f, wOther)
                                 * (1.f - sstep(hwF + 1.5f, hwF + 6.f, rdF));
                    }
                }
            }
            for (int q = 0; q < nc; ++q) {
                if (!cand[q].form || std::fabs(cand[q].y - ryBest) <= 2.5f || cand[q].d >= rd2) continue;
                // the same road just along from here isn't a second level
                if (cand[q].road == cand[best].road && std::abs(cand[q].seg - cand[best].seg) < 14) continue;
                rd2 = cand[q].d; ry2 = cand[q].y;
            }
        }
    }
    fade = std::min(fade, sstep(HW + 2.f, 40.f, rdF));
    if (hasOcean) fade = std::min(fade, sstep(seaLevel + 0.4f, seaLevel + 3.5f, base));   // smooth beaches and seabed
    float land = base + (detail + terr) * fade;
    const float natLand = land;
    float protect = 1.f;
    if (rdF < 90.f) {
        // the formation (road + shoulders), then batters at the angle of repose (1:2.5 in soil,
        // 1:1.5 in rock) back up or down to the natural ground - which, once met, is left alone:
        // a shallow road barely touches the land, a hillside bench gets a natural cut slope
        float carved = ryF - 0.30f - juncDrop - sstep(5.f, 9.f, rdF) * (1.f - sstep(10.f, 16.f, rdF)) * 0.35f;
        float rock = std::clamp(s.w[Alpine] + s.w[Badlands] + 0.6f * s.w[Scrub] + 0.3f * s.w[Savanna], 0.f, 1.f);
        float batter = lerpf(0.40f, 0.67f, rock);
        float w0 = hwF + 1.4f;
        float lim = std::max(0.f, rdF - w0) * batter;
        float dv = land - carved;
        const float k = 0.5f;   // soft clamp: no crease where the batter meets the land
        float cl = dv;
        if (dv > lim - k) cl = dv > lim + k ? lim : dv - (dv - lim + k) * (dv - lim + k) / (4.f * k);
        if (dv < -lim + k) cl = dv < -lim - k ? -lim : dv + (-lim + k - dv) * (-lim + k - dv) / (4.f * k);
        float blendOut = std::clamp(12.f + std::fabs(dv) * 2.8f, 14.f, 38.f);
        land = carved + lerpf(cl, dv, sstep(blendOut, blendOut + 30.f, rdF));
        if (rd2 < 110.f) {
            float c2 = ry2 - 0.30f;
            float t = sstep(HW + 1.f, std::max(HW + 2.f, rdF + rd2 - HW - 1.f), rdF);
            float between = carved + (c2 - carved) * t;
            float w = 1.f - sstep(70.f, 150.f, rdF + rd2);
            land = lerpf(land, between, w);
        }
    }
    float brSpanProtect = 0.f;
    float brDeckCap = 1e9f, brCapW = 0.f;
    if (rdB < hwB + 26.f && !overTunnel) {
        // Longitudinal distance past the concrete abutment into the open bridge span
        float alongBr = std::sqrt(std::max(0.f, rdF * rdF - rdB * rdB));
        float inSpan = sstep(1.5f, 7.5f, alongBr);
        float nearBr = 1.f - sstep(hwB + 6.f, hwB + 26.f, rdB);
        float onBr = 1.f - sstep(0.f, 2.5f, rdB - rdF);  // 0 on land approach, 1 from abutment into span
        brSpanProtect = inSpan * nearBr;
        // Never allow an uphill abutment's embankment fill to spill under the bridge span
        land = lerpf(land, std::min(land, natLand), brSpanProtect);
        // Never allow natural banks or cuttings to protrude through or above the bridge deck
        brDeckCap = ryB - lerpf(0.32f, 0.80f, inSpan) + std::max(0.f, rdB - (hwB + 2.0f)) * 0.85f;
        brCapW = (1.f - sstep(hwB + 8.f, hwB + 22.f, rdB)) * onBr;
        if (land > brDeckCap) land = lerpf(land, brDeckCap, brCapW);
    }
    if (rdF < 90.f) {   // (under bridges the river keeps its channel)
        protect = std::max(sstep(HW + 2.f, HW + 10.f, rdF), brSpanProtect);
        for (const Bridge& b : bridgesNear(x, z, 120.f)) {
            float db = std::hypot(x - b.x, z - b.z);
            protect = std::max(protect, 1.f - sstep(b.span * 0.5f - 2.f, b.span * 0.5f + 4.f, db));
        }
    }
    // Never let a much lower river's bank carving breach the natural rim of an adjacent perched lake
    if (lakeLvl > -1e8f && bestF > 0.f && water < lakeLvl - 2.0f && base >= lakeLvl + 0.05f)
        forced = std::max(forced, lakeLvl + 0.4f);
    s.h = lerpf(land, forced, bestF * protect);
    if (brCapW > 0.f && s.h > brDeckCap) s.h = lerpf(s.h, brDeckCap, brCapW);
    if (overTunnel && rdT < 30.f) {
        // cover over the tube: the classification only asks for depth over the centre line, so
        // on a spur or under a dip the land can sit below the vault. Backfill it like a
        // cut-and-cover portal: 1.4 m over the crown out past the walls, then a 1:1 batter.
        float cover = ryT + 8.0f - std::max(0.f, rdT - 6.4f);
        float k = 1.2f, d = cover - s.h;   // soft max, no crease where the batter meets the land
        if (d > -k) s.h += d > k ? d : (d + k) * (d + k) / (4.f * k);
    }
    if (hasOcean && !ocean.empty()) {   // the sea: wherever the ground dips under it near open water
        int i = std::clamp(int(std::lround((x - x0) / cell)), 0, n - 1), k = std::clamp(int(std::lround((z - z0) / cell)), 0, n - 1);
        bool nearSea = false;
        for (int dk = -1; dk <= 1 && !nearSea; ++dk)
            for (int di = -1; di <= 1 && !nearSea; ++di)
                nearSea = ocean[size_t(std::clamp(k + dk, 0, n - 1)) * n + std::clamp(i + di, 0, n - 1)] != 0;
        if (nearSea && s.h < seaLevel + 0.05f && seaLevel >= s.water) { s.water = seaLevel; s.waterW = 1e4f; s.flowX = s.flowZ = 0; }
        if (nearSea) {
            float b = 1.f - sstep(0.f, 1.6f, s.h - seaLevel);
            s.bank = std::max(s.bank, b);
            if (b > 0) s.bankLevel = std::max(s.bankLevel, seaLevel);
            s.wet = std::max(s.wet, 0.5f * b);
        }
    }
    if (rdF < HW + 3.f && s.waterW >= 1e3f) { s.water = -1e9f; s.waterW = 0; }   // the road's formation holds the lake (or sea) back
    if (protect > 0.5f && water > -1e8f && water > s.water) { s.water = water; s.flowX = fvx; s.flowZ = fvz; s.waterW = wW; }
    s.bank = std::max(s.bank, bank * protect);
    if (protect > 0.5f) s.bankLevel = std::max(s.bankLevel, bankLevel);
    s.wet = std::max(s.wet, wet * protect + s.w[Wetland] * 0.6f);
    s.sediment = std::max(s.sediment, sed * protect);
    if (sed > 0) s.sand = std::max(s.sand, sed * 0.8f);
    s.road = rd;
    s.roadY = ry;
    s.tunnel = rdT;
    s.roadCls = cls;
    s.roadSurface = surf;
    s.roadHalfW = cls >= 0 ? roadHalfWidth(cls) : HW;
    return s;
}

// ------------------------------------------------------------------ cache
namespace {
struct Out {
    std::ofstream f;
    template <class T> void pod(const T& v) { f.write(reinterpret_cast<const char*>(&v), sizeof(T)); }
    template <class T> void vec(const std::vector<T>& v) { uint64_t s = v.size(); pod(s); if (s) f.write(reinterpret_cast<const char*>(v.data()), std::streamsize(s * sizeof(T))); }
    void str(const std::string& s) { uint64_t n = s.size(); pod(n); f.write(s.data(), std::streamsize(n)); }
};
struct In {
    std::ifstream f;
    template <class T> void pod(T& v) { f.read(reinterpret_cast<char*>(&v), sizeof(T)); }
    template <class T> void vec(std::vector<T>& v) {
        uint64_t s = 0; pod(s);
        if (!f || s > (uint64_t(1) << 32)) { f.setstate(std::ios::failbit); return; }
        v.resize(size_t(s));
        if (s) f.read(reinterpret_cast<char*>(v.data()), std::streamsize(s * sizeof(T)));
    }
    void str(std::string& s) { uint64_t n = 0; pod(n); if (n > 4096) { f.setstate(std::ios::failbit); return; } s.resize(size_t(n)); f.read(s.data(), std::streamsize(n)); }
};
constexpr uint32_t MAGIC = 0x4D575243;   // "CRWM"
}  // namespace

bool Map::save(const std::string& path) const {
    Out o;
    o.f.open(path, std::ios::binary);
    if (!o.f) return false;
    o.pod(MAGIC); o.pod(VERSION);
    o.pod(params); o.pod(n); o.pod(cell); o.pod(x0); o.pod(z0); o.pod(cn); o.pod(ccell);
    o.pod(windX); o.pod(windZ); o.pod(snowLine); o.pod(stats);
    o.pod(hasOcean); o.pod(seaLevel); o.pod(heroX); o.pod(heroZ); o.pod(heroH); o.pod(hasHero);
    o.vec(h); o.vec(temp); o.vec(precip); o.vec(moist); o.vec(q); o.vec(sand); o.vec(lakeId); o.vec(wash); o.vec(biome);
    o.vec(ocean); o.vec(coast);
    uint64_t nr = rivers.size(); o.pod(nr);
    for (const River& r : rivers) { o.vec(r.pts); o.pod(r.into); o.pod(r.dry); }
    o.vec(lakes);
    uint64_t nt = towns.size(); o.pod(nt);
    for (const Town& t : towns) { o.pod(t.x); o.pod(t.z); o.pod(t.y); o.pod(t.rank); o.str(t.name); }
    uint64_t np = pois.size(); o.pod(np);
    for (const Poi& p : pois) { o.pod(p.x); o.pod(p.z); o.pod(p.y); o.pod(p.type); o.pod(p.node); o.str(p.name); }
    uint64_t nrd = roads.size(); o.pod(nrd);
    for (const Road& r : roads) { o.vec(r.pts); o.pod(r.cls); o.pod(r.a); o.pod(r.b); o.pod(r.length); o.pod(r.flags); o.pod(r.surface); }
    uint64_t nn = nodes.size(); o.pod(nn);
    for (const Node& d : nodes) { o.pod(d.x); o.pod(d.z); o.pod(d.y); o.vec(d.roads); o.pod(d.town); o.pod(d.type); o.pod(d.poi); }
    o.vec(bridges);
    o.vec(tunnels);
    uint64_t ns = segments.size(); o.pod(ns);
    for (const WorldSegment& g : segments) {
        o.pod(g.id); o.pod(g.kind); o.str(g.name); o.str(g.category); o.vec(g.roads); o.vec(g.fwd); o.pod(g.startPt); o.pod(g.endPt);
        o.pod(g.lengthM); o.pod(g.gainM); o.pod(g.avgGradePct); o.pod(g.maxGradePct);
        o.pod(g.sx); o.pod(g.sz); o.pod(g.ex); o.pod(g.ez); o.pod(g.sy); o.pod(g.ey); o.vec(g.hairpins);
    }
    uint64_t nrt = routes.size(); o.pod(nrt);
    for (const WorldRoute& r : routes) {
        o.pod(r.id); o.pod(r.archetype); o.str(r.name); o.str(r.subtitle); o.vec(r.roads); o.vec(r.fwd); o.pod(r.startNode); o.pod(r.isLoop);
        o.pod(r.distanceM); o.pod(r.gainM); o.pod(r.maxGradePct); o.pod(r.asphaltFrac); o.pod(r.difficulty); o.vec(r.segmentIds);
    }
    return bool(o.f);
}

bool Map::load(const std::string& path) {
    In i;
    i.f.open(path, std::ios::binary);
    if (!i.f) return false;
    uint32_t magic = 0;
    int ver = 0;
    i.pod(magic); i.pod(ver);
    if (magic != MAGIC || ver != VERSION) return false;
    i.pod(params); i.pod(n); i.pod(cell); i.pod(x0); i.pod(z0); i.pod(cn); i.pod(ccell);
    i.pod(windX); i.pod(windZ); i.pod(snowLine); i.pod(stats);
    i.pod(hasOcean); i.pod(seaLevel); i.pod(heroX); i.pod(heroZ); i.pod(heroH); i.pod(hasHero);
    i.vec(h); i.vec(temp); i.vec(precip); i.vec(moist); i.vec(q); i.vec(sand); i.vec(lakeId); i.vec(wash); i.vec(biome);
    i.vec(ocean); i.vec(coast);
    uint64_t nr = 0; i.pod(nr);
    if (!i.f || nr > 10000000) return false;
    rivers.resize(size_t(nr));
    for (River& r : rivers) { i.vec(r.pts); i.pod(r.into); i.pod(r.dry); }
    i.vec(lakes);
    uint64_t nt = 0; i.pod(nt);
    if (!i.f || nt > 100000) return false;
    towns.resize(size_t(nt));
    for (Town& t : towns) { i.pod(t.x); i.pod(t.z); i.pod(t.y); i.pod(t.rank); i.str(t.name); }
    uint64_t np = 0; i.pod(np);
    if (!i.f || np > 100000) return false;
    pois.resize(size_t(np));
    for (Poi& p : pois) { i.pod(p.x); i.pod(p.z); i.pod(p.y); i.pod(p.type); i.pod(p.node); i.str(p.name); }
    uint64_t nrd = 0; i.pod(nrd);
    if (!i.f || nrd > 10000000) return false;
    roads.resize(size_t(nrd));
    for (Road& r : roads) { i.vec(r.pts); i.pod(r.cls); i.pod(r.a); i.pod(r.b); i.pod(r.length); i.pod(r.flags); i.pod(r.surface); }
    uint64_t nn = 0; i.pod(nn);
    if (!i.f || nn > 10000000) return false;
    nodes.resize(size_t(nn));
    for (Node& d : nodes) { i.pod(d.x); i.pod(d.z); i.pod(d.y); i.vec(d.roads); i.pod(d.town); i.pod(d.type); i.pod(d.poi); }
    i.vec(bridges);
    i.vec(tunnels);
    uint64_t ns = 0; i.pod(ns);
    if (!i.f || ns > 100000) return false;
    segments.resize(size_t(ns));
    for (WorldSegment& g : segments) {
        i.pod(g.id); i.pod(g.kind); i.str(g.name); i.str(g.category); i.vec(g.roads); i.vec(g.fwd); i.pod(g.startPt); i.pod(g.endPt);
        i.pod(g.lengthM); i.pod(g.gainM); i.pod(g.avgGradePct); i.pod(g.maxGradePct);
        i.pod(g.sx); i.pod(g.sz); i.pod(g.ex); i.pod(g.ez); i.pod(g.sy); i.pod(g.ey); i.vec(g.hairpins);
    }
    uint64_t nrt = 0; i.pod(nrt);
    if (!i.f || nrt > 100000) return false;
    routes.resize(size_t(nrt));
    for (WorldRoute& r : routes) {
        i.pod(r.id); i.pod(r.archetype); i.str(r.name); i.str(r.subtitle); i.vec(r.roads); i.vec(r.fwd); i.pod(r.startNode); i.pod(r.isLoop);
        i.pod(r.distanceM); i.pod(r.gainM); i.pod(r.maxGradePct); i.pod(r.asphaltFrac); i.pod(r.difficulty); i.vec(r.segmentIds);
    }
    if (!i.f || h.size() != size_t(n) * n || biome.size() != size_t(cn) * cn) return false;
    if (hasOcean && (ocean.size() != h.size() || coast.size() != biome.size())) return false;
    index();
    return true;
}

}  // namespace wmap
