// World generation: relief, climate, biomes, landforms, erosion, hydrology.
// (Roads: WorldRoads.cpp. Queries and fine detail: WorldSample.cpp.)
#include "world/WorldMap.h"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <numeric>
#include <queue>
#include <random>

#include "world/WorldInternal.h"

namespace wmap {
using namespace detail;

const char* biomeName(int b) {
    static const char* N[BIOMES] = {"meadow", "forest", "boreal", "alpine", "steppe", "savanna", "scrub", "dunes", "badlands", "wetland"};
    return b >= 0 && b < BIOMES ? N[b] : "?";
}
const char* roadClassName(int c) {
    static const char* N[ROAD_CLASSES] = {"primary", "secondary", "lane", "gravel"};
    return c >= 0 && c < ROAD_CLASSES ? N[c] : "?";
}
float roadHalfWidth(int cls) {
    static const float W[ROAD_CLASSES] = {4.0f, 3.4f, 2.5f, 2.1f};
    return W[std::clamp(cls, 0, ROAD_CLASSES - 1)];
}
const char* roadSurfaceName(int s) {
    static const char* N[ROAD_SURFACES] = {"asphalt", "cobble", "gravel", "dirt"};
    return s >= 0 && s < ROAD_SURFACES ? N[s] : "?";
}
const char* nodeTypeName(int t) {
    static const char* N[NODE_TYPES] = {"junction", "town", "village", "hamlet", "viewpoint", "pass", "landmark", "crossing", "summit"};
    return t >= 0 && t < NODE_TYPES ? N[t] : "?";
}
const char* topologyName(int t) {
    static const char* N[TOPOLOGIES] = {"island", "archipelago", "continental"};
    return t >= 0 && t < TOPOLOGIES ? N[t] : "?";
}
const char* climateName(int c) {
    static const char* N[CLIMATES] = {"island mix", "temperate", "desert", "alpine", "mediterranean", "tropical"};
    return c >= 0 && c < CLIMATES ? N[c] : "?";
}
const char* segmentKindName(int k) {
    static const char* N[SEGMENT_KINDS] = {"sprint", "KOM", "gravel", "cobbles", "lap"};
    return k >= 0 && k < SEGMENT_KINDS ? N[k] : "?";
}
const char* routeArchetypeName(int a) {
    static const char* N[ROUTE_ARCHETYPES] = {"flat", "crit", "rolling", "gravel", "summit", "fondo"};
    return a >= 0 && a < ROUTE_ARCHETYPES ? N[a] : "?";
}

void buildRoads(Map& M, std::mt19937& rng, const Progress& progress);   // WorldRoads.cpp
void buildCycling(Map& M);                                                // WorldCycling.cpp

namespace {

constexpr float LAPSE = 0.0065f;      // C per m
constexpr float GQ = 4.f;             // game scale on runoff: rivers a little bigger than life
constexpr float YEAR = 3.156e7f;
constexpr float Q_STREAM = 0.15f;     // m3/s: the smallest stream drawn as water
constexpr float Q_WASH = 0.45f;       // potential discharge that cuts a dry wash

const int DX8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
const int DZ8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

struct Range { std::vector<float> xs, zs; float H, W; };
struct Basin { float x, z, r, depth; };

struct Gen {
    Map& M;
    const Params& P;
    Scale S;
    std::mt19937 rng;
    int n;
    float cell, x0, z0;
    uint32_t seed;
    float micro = 0.5f;                  // seed-driven local microclimate / biome variety
    std::vector<float> macro;            // relief before landforms
    std::vector<float> tbase;            // sea-level temperature (coarse)
    std::vector<float> pc;               // precipitation (coarse)
    std::vector<float> erg;              // sand supply (coarse)
    std::vector<Range> ranges;
    std::vector<Basin> basins;
    // island worlds
    bool ocean = false;
    std::vector<uint8_t> seaMask;        // n x n, sea (set by relief, refreshed after erosion)
    std::vector<float> styleAmp;         // n x n, how much biome landform relief is allowed (flat plains: little)
    std::vector<float> massifW;          // n x n, 0..1 on the massif (its shoulders erode gently: the climbs' spurs survive)
    std::vector<float> coastD;           // n x n, + metres inland / - metres offshore
    float heroPX = 0, heroPZ = 0, heroPeak = 0;
    float lapse = LAPSE;                 // effective lapse rate (island worlds compress it)
    float tseaV = 10.f;

    Gen(Map& m, const Params& p) : M(m), P(p), rng(p.seed * 2654435761u + 7u) {
        seed = p.seed * 747796405u + 2891336453u;
        cell = p.cell > 0.f ? p.cell : autoCell(p.size);
        S = scaleFor(p.size, cell);
        n = int(std::lround(p.size / cell)) + 1;
        x0 = z0 = -0.5f * (n - 1) * cell;
        M.params = p;
        M.params.cell = cell;
        M.n = n; M.cell = cell; M.x0 = x0; M.z0 = z0;
        M.ccell = cell * 4;
        M.cn = (n - 1) / 4 + 1;
        ocean = p.topology != TopoContinental;
        M.hasOcean = ocean;
        M.seaLevel = SEA_LEVEL;
    }
    // two-pass chamfer distance (in metres) on the fine grid; cells start at 0 (source) or big
    void chamfer(std::vector<float>& d) const {
        for (int k = 0; k < n; ++k)
            for (int i = 0; i < n; ++i) {
                float& v = d[id(i, k)];
                if (i > 0) v = std::min(v, d[id(i - 1, k)] + cell);
                if (k > 0) v = std::min(v, d[id(i, k - 1)] + cell);
                if (i > 0 && k > 0) v = std::min(v, d[id(i - 1, k - 1)] + 1.414f * cell);
                if (i < n - 1 && k > 0) v = std::min(v, d[id(i + 1, k - 1)] + 1.414f * cell);
            }
        for (int k = n - 1; k >= 0; --k)
            for (int i = n - 1; i >= 0; --i) {
                float& v = d[id(i, k)];
                if (i < n - 1) v = std::min(v, d[id(i + 1, k)] + cell);
                if (k < n - 1) v = std::min(v, d[id(i, k + 1)] + cell);
                if (i < n - 1 && k < n - 1) v = std::min(v, d[id(i + 1, k + 1)] + 1.414f * cell);
                if (i > 0 && k < n - 1) v = std::min(v, d[id(i - 1, k + 1)] + 1.414f * cell);
            }
    }
    // the sea: every cell at or below sea level connected to the map edge (inland hollows below
    // sea level stay land - they are lakes or get filled), then the signed distance to the coast
    void findSea(const std::vector<float>& hg) {
        const size_t NN = size_t(n) * n;
        seaMask.assign(NN, 0);
        std::vector<int> st;
        for (int k = 0; k < n; ++k)
            for (int i = 0; i < n; ++i)
                if ((i == 0 || k == 0 || i == n - 1 || k == n - 1) && hg[id(i, k)] <= SEA_LEVEL) { seaMask[id(i, k)] = 1; st.push_back(int(id(i, k))); }
        while (!st.empty()) {
            int c = st.back();
            st.pop_back();
            int i = c % n, k = c / n;
            for (int q = 0; q < 8; ++q) {
                int a = i + DX8[q], b = k + DZ8[q];
                if (a < 0 || b < 0 || a >= n || b >= n) continue;
                size_t nc = id(a, b);
                if (seaMask[nc] || hg[nc] > SEA_LEVEL) continue;
                seaMask[nc] = 1;
                st.push_back(int(nc));
            }
        }
        std::vector<float> dIn(NN, 1e9f), dOut(NN, 1e9f);
        for (size_t c = 0; c < NN; ++c) (seaMask[c] ? dIn : dOut)[c] = 0.f;
        chamfer(dIn);
        chamfer(dOut);
        coastD.assign(NN, 0.f);
        for (size_t c = 0; c < NN; ++c) coastD[c] = seaMask[c] ? -dOut[c] : dIn[c];
    }

    // ------------------------------------------------------------ 1b. island relief
    // Geology creates cycling: the island is built from a few overlapping, domain-warped lobes
    // (a highland massif, a broad alluvial plain, a dry leeward bench, a headland, maybe an
    // islet), each with its own landform, then ringed by a shelving seabed. Flat ground is
    // found on the plains and terraces, climbs on the massif's broad spurs - nothing is cut.
    void reliefIsland() {
        float wa = U() * 2 * PI;
        M.windX = std::cos(wa); M.windZ = std::sin(wa);
        const float L = P.size, half = 0.5f * L;
        // (a compact island keeps its slopes rideable: heights shrink faster than lengths below 10 km)
        const float hScale = L < 10240.f ? std::pow(L / 10240.f, 0.8f) : std::pow(L / 10240.f, 0.42f);
        const float lk = std::clamp(L / 10240.f, 0.5f, 2.f);           // lengths scale with the island
        const float margin = std::max(520.f, 0.085f * L);              // open sea round the edge
        const float Ru = half - margin;
        const bool arch = P.topology == TopoArchipelago;
        struct Lobe { float x, z, rx, rz, ang; int type; };            // 0 highland, 1 plain, 2 leeward bench, 3 headland, 4 islet / second island
        std::vector<Lobe> lobes;
        const float upw = wa + PI;                                     // the wind comes from here
        // the highland massif: roughly central (off-centre towards the wind on archipelagos)
        float hx = (U() - 0.5f) * 0.3f * Ru, hz = (U() - 0.5f) * 0.3f * Ru;
        float hr = Ru * (arch ? 0.44f : 0.56f + 0.1f * U());
        if (arch) { hx -= std::cos(wa) * 0.28f * Ru; hz -= std::sin(wa) * 0.28f * Ru; }
        lobes.push_back({hx, hz, hr, hr * (0.72f + 0.18f * U()), U() * PI, 0});
        // the alluvial plain on the windward (wet, green) side
        float pa = upw + (U() - 0.5f) * 1.6f;
        float pd = Ru * (arch ? 0.36f : 0.5f + 0.1f * U());
        lobes.push_back({hx + std::cos(pa) * pd, hz + std::sin(pa) * pd, Ru * (0.46f + 0.08f * U()), Ru * (0.32f + 0.06f * U()), pa + PI * 0.5f, 1});
        // the leeward bench: the rain-shadow plateau behind the mountains (its own island on archipelagos)
        float la = wa + (U() - 0.5f) * 1.2f;
        float ld = Ru * (arch ? 0.78f : 0.52f + 0.1f * U());
        lobes.push_back({hx + std::cos(la) * ld, hz + std::sin(la) * ld, Ru * (arch ? 0.42f : 0.44f + 0.06f * U()), Ru * (0.30f + 0.06f * U()), la + PI * 0.5f, 2});
        // a headland: a long spur out into the sea, crosswind
        float ha = wa + (U() < 0.5f ? 0.5f : -0.5f) * PI + (U() - 0.5f) * 0.8f;
        float hd = Ru * (0.62f + 0.12f * U());
        lobes.push_back({hx + std::cos(ha) * hd, hz + std::sin(ha) * hd, Ru * (0.30f + 0.08f * U()), Ru * (0.12f + 0.04f * U()), ha, 3});
        // an islet across a shallow strait (half the islands), or the archipelago's third island
        bool islet = arch ? U() < 0.6f : U() < 0.5f;
        float ia = ha + PI + (U() - 0.5f) * 0.9f;
        if (islet) {
            float id2 = Ru * (arch ? 0.9f : 0.86f);
            float ir = Ru * (arch ? 0.24f : 0.12f + 0.04f * U());
            lobes.push_back({hx + std::cos(ia) * id2, hz + std::sin(ia) * id2, ir, ir * 0.75f, ia, 4});
        }
        // the straits: shallow sounds between the main island and its neighbours (a bridge or causeway)
        struct Strait { float ax, az, bx, bz, half; };
        std::vector<Strait> straits;
        auto lobeAt = [&](const Lobe& o, float x, float z) {
            float c = std::cos(o.ang), s = std::sin(o.ang);
            float u = ((x - o.x) * c + (z - o.z) * s) / o.rx, v = (-(x - o.x) * s + (z - o.z) * c) / o.rz;
            return 1.f - std::sqrt(u * u + v * v);
        };
        // a sound runs along the bisector between a separate island and the rest of the land, only
        // where the two would touch (sep: the lobe type kept apart)
        struct Sound { int sep; float half, rs, rm, cx, cz; };
        std::vector<Sound> sounds;
        auto soundFor = [&](int sepType, float width) {
            const Lobe* sl = nullptr;
            for (const Lobe& o : lobes) if (o.type == sepType) sl = &o;
            if (!sl) return;
            sounds.push_back({sepType, 0.5f * width, std::max(sl->rx, sl->rz), hr, sl->x, sl->z});
            // for the router: the channel runs perpendicular to the line between the two
            float dx = sl->x - hx, dz = sl->z - hz, dl = std::max(1.f, std::hypot(dx, dz));
            float px = -dz / dl, pz = dx / dl, mx = 0.5f * (sl->x + hx), mz = 0.5f * (sl->z + hz);
            straits.push_back({mx - px * Ru, mz - pz * Ru, mx + px * Ru, mz + pz * Ru, 0.5f * width});
        };
        if (arch) soundFor(2, (150.f + 140.f * U()) * std::sqrt(lk));
        if (islet) soundFor(4, (120.f + 120.f * U()) * std::sqrt(lk));
        for (const Strait& st : straits) M.straits.push_back({st.ax, st.az, st.bx, st.bz, st.half});
        auto soundDist = [&](const float* f, const Sound& sd) {   // metres from the bisector (1e9: not near)
            float fs = f[sd.sep], fm = -9.f;
            for (int q = 0; q < 5; ++q) if (q != sd.sep) fm = std::max(fm, f[q]);
            if (std::max(fs, fm) < -0.25f) return 1e9f;
            return std::fabs(fs - fm) / (1.f / sd.rs + 1.f / sd.rm);
        };
        if (arch) {   // the leeward island is its own: pull the plain and headland off it
            lobes[2].rx *= 1.05f;
        }
        // the hero summit sits on the massif, off the lobe centre a little
        heroPX = hx + (U() - 0.5f) * 0.2f * hr;
        heroPZ = hz + (U() - 0.5f) * 0.2f * hr;
        const float peakH = (480.f + 260.f * U()) * hScale * (arch ? 0.85f : 1.f);
        heroPeak = peakH;
        const float coneR = std::clamp(peakH / (0.19f + 0.05f * U()), 0.55f * Ru, 0.88f * Ru);   // broad flanks: ~14-26 %, ending short of most of the coast
        // a second, lower summit with a saddle (a pass) between them
        float sa = U() * 2 * PI;
        float sDist = coneR * (0.5f + 0.15f * U());
        float s2x = heroPX + std::cos(sa) * sDist, s2z = heroPZ + std::sin(sa) * sDist;
        if (lobeAt(lobes[0], s2x, s2z) < 0.f) { s2x = heroPX - std::cos(sa) * sDist; s2z = heroPZ - std::sin(sa) * sDist; }
        const float peak2 = peakH * (0.58f + 0.14f * U()), cone2 = coneR * 0.55f;
        // broad spurs radiating from the summit (where the climbs go), valleys between
        const int nSpur = 3 + int(U() * 2.f);
        float spurA[5];
        // the first spur points at the plain (where the harbour town will be): the hero climb's way up
        float a0 = std::atan2(lobes[1].z - heroPZ, lobes[1].x - heroPX) + (U() - 0.5f) * 0.5f;
        for (int q = 0; q < nSpur; ++q) spurA[q] = a0 + 2 * PI * q / nSpur + (q ? (U() - 0.5f) * 0.6f : 0.f);
        const float spurW = (700.f + 600.f * U()) * 0.5f * std::sqrt(lk);
        const float plainLen = 900.f * std::clamp(lk, 0.6f, 1.4f);
        const float cliffH = (35.f + 70.f * U()) * hScale;
        const size_t NN = size_t(n) * n;
        std::vector<float> field(NN), wPlain(NN), wLee(NN), wHigh(NN), wHead(NN), wPs(NN), wLs(NN), soundW(NN, 1e9f);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                float x = X(i), z = Z(k);
                // coastline warp: big bays and capes, then small coves
                float wx = x + 0.075f * L * fbm(x / (0.32f * L), z / (0.32f * L), 3, seed + 401) + 55.f * lk * fbm(x / 260.f, z / 260.f, 3, seed + 403);
                float wz = z + 0.075f * L * fbm(x / (0.32f * L) + 5.3f, z / (0.32f * L) - 2.2f, 3, seed + 402) + 55.f * lk * fbm(x / 260.f + 3.1f, z / 260.f, 3, seed + 404);
                float best = -1e9f, f[5] = {-9, -9, -9, -9, -9};
                for (const Lobe& o : lobes) {
                    float v = lobeAt(o, wx, wz);
                    f[o.type] = std::max(f[o.type], v);
                    best = std::max(best, v);
                }
                // keep the island off the map edge
                float edgeD = half - std::max(std::fabs(x), std::fabs(z));
                best = std::min(best, (edgeD - 0.7f * margin) / (0.3f * margin));
                size_t c = id(i, k);
                float sdMin = 1e9f;
                for (const Sound& sd : sounds) {
                    float d = soundDist(f, sd);
                    sdMin = std::min(sdMin, d / sd.half);
                    if (d < sd.half) best = std::min(best, -0.02f - 0.04f * (1.f - d / sd.half));
                }
                soundW[c] = sdMin;
                field[c] = best;
                // soft lobe membership (which landform this ground belongs to)
                float e[5], es = 0;
                for (int q = 0; q < 5; ++q) { e[q] = std::exp(7.f * f[q]); es += e[q]; }
                wHigh[c] = (e[0] + 0.6f * e[4]) / es;
                wPlain[c] = e[1] / es;
                wLee[c] = (e[2] + 0.4f * e[4]) / es;
                wHead[c] = e[3] / es;
                // and a broad version (how far the lowlands reach into the mountain's foot)
                float e2[5], es2 = 0;
                for (int q = 0; q < 5; ++q) { e2[q] = std::exp(2.5f * f[q]); es2 += e2[q]; }
                wPs[c] = e2[1] / es2;
                wLs[c] = e2[2] / es2;
            }
        });
        // signed coast distance from the lobe field
        std::vector<float> dIn(NN, 1e9f), dOut(NN, 1e9f);
        for (size_t c = 0; c < NN; ++c) (field[c] > 0.f ? dOut : dIn)[c] = 0.f;
        chamfer(dIn);
        chamfer(dOut);
        std::vector<float> inStrait(NN, 0.f);   // in a sound (shallow, -1..-2 m)
        for (size_t c = 0; c < NN; ++c) inStrait[c] = soundW[c] < 1e8f ? 1.f - sstep(0.8f, 2.6f, soundW[c]) : 0.f;
        // and a shallow sandbar straight across, from the neighbour's heart towards the massif:
        // where the bridge (or causeway) goes
        M.straitMask.assign(NN, 0);
        for (const Sound& sd : sounds)
            parallelFor(n, [&](int k) {
                for (int i = 0; i < n; ++i) {
                    size_t c = id(i, k);
                    if (field[c] > 0.f) continue;
                    float t;
                    float d = segDist(X(i), Z(k), sd.cx, sd.cz, hx, hz, t);
                    float bar = 1.f - sstep(60.f, 220.f, d);
                    if (bar > 0.f) inStrait[c] = std::max(inStrait[c], bar);
                    if (d < 70.f) M.straitMask[c] = 1;
                }
            });
        macro.assign(NN, 0.f);
        styleAmp.assign(NN, 1.f);
        massifW.assign(NN, 0.f);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                float x = X(i), z = Z(k);
                size_t c = id(i, k);
                if (field[c] <= 0.f) {
                    // the seabed: shallow sandy bays shelving to deep water; sounds stay shallow
                    float d = dOut[c];
                    float shelf = 160.f * (0.6f + 0.8f * (0.5f + 0.5f * fbm(x / 1500.f, z / 1500.f, 2, seed + 411)));
                    float depth = 0.6f + 1.9f * sstep(0.f, shelf, d) + 15.5f * sstep(shelf, shelf + 850.f, d);
                    depth += 0.6f * fbm(x / 140.f, z / 140.f, 2, seed + 412) * sstep(30.f, 200.f, d);
                    depth = lerpf(depth, std::min(depth, 1.4f + 0.6f * fbm(x / 90.f, z / 90.f, 2, seed + 413)), inStrait[c]);
                    macro[c] = SEA_LEVEL - std::max(0.35f, depth);
                    styleAmp[c] = 0.f;
                    continue;
                }
                float d = dIn[c];
                const float wP = wPlain[c], wL = wLee[c], wH = wHigh[c], wD = wHead[c];
                // ---- the massif: a concave cone with a domed top, broad spurs and valleys
                float r1 = std::hypot(x - heroPX, z - heroPZ);
                float re = std::sqrt(r1 * r1 + 80.f * 80.f) - 80.f;   // rounded top
                // the plain and the bench reach into the mountain's foot: its flank is shorter (and a
                // little steeper) on their side, meeting the flat ground at a natural break of slope
                // and the spurs reach out further (long gentle ridges, steeper valleys between)
                float ang0 = std::atan2(z - heroPZ, x - heroPX);
                float spurR = 0;
                for (int q = 0; q < nSpur; ++q) {
                    float da = std::remainder(ang0 - spurA[q], 2 * PI);
                    float lat = da * std::max(r1, 300.f);
                    spurR = std::max(spurR, std::exp(-(lat / (1.4f * spurW)) * (lat / (1.4f * spurW))));
                }
                float cR = coneR * (1.f - 0.35f * wPs[c] - 0.15f * wLs[c]) * (0.86f + 0.38f * spurR);
                float cone = peakH * std::pow(std::max(0.f, 1.f - re / cR), 1.12f);
                float r2 = std::hypot(x - s2x, z - s2z);
                float re2 = std::sqrt(r2 * r2 + 60.f * 60.f) - 60.f;
                float cone2 = peak2 * std::pow(std::max(0.f, 1.f - re2 / cone2), 1.12f);
                float ang = std::atan2(z - heroPZ, x - heroPX);
                float spur = 0;
                for (int q = 0; q < nSpur; ++q) {
                    float da = std::remainder(ang - spurA[q], 2 * PI);
                    float lat = da * std::max(r1, 1.f);
                    spur = std::max(spur, std::exp(-(lat / spurW) * (lat / spurW)));
                }
                float valley = sstep(250.f, 900.f, r1);
                float m = std::max(cone * (1.f - valley * 0.22f * (1.f - spur)), cone2);
                // crisp crests up high (off the spurs), clean shoulders lower down
                float rd = ridged(x / (1100.f * lk), z / (1100.f * lk), 4, seed + 421);
                float upper = sstep(0.55f * peakH, 0.9f * peakH, m) * (1.f - 0.7f * spur) * sstep(110.f, 260.f, r1);
                m += peakH * (0.11f * (rd - 0.45f) * upper + 0.02f * fbm(x / 600.f, z / 600.f, 3, seed + 422) * (1.f - upper));
                m = std::max(0.f, m);
                // ---- foothills: punchy rolling spurs between the massif and the coast
                float fn = 0.5f + 0.5f * fbm(x / (1700.f * lk), z / (1700.f * lk), 3, seed + 431);
                float fr = ridged(x / (1300.f * lk), z / (1300.f * lk), 3, seed + 432);
                float hills = (80.f + 160.f * fn) * hScale * (0.35f + 0.65f * fr) * sstep(0.2f, 0.75f, fn + 0.25f);
                float hillMask = sstep(250.f, 1100.f, d) * (1.f - wP) * (1.f - 0.65f * wL) * (0.35f + 0.65f * (1.f - sstep(0.f, 1.f, wH)) + 0.4f * wD);
                hills *= hillMask;
                // ---- the coast: an alluvial ramp on low shores, bluffs where high ground meets the sea
                float cliff = std::clamp(sstep(0.1f, 0.5f, 0.8f * fbm(x / (0.2f * L), z / (0.2f * L), 2, seed + 441) + 0.7f * wD + 0.12f * wH - 0.9f * wP), 0.f, 1.f);
                float alluvial = 0.4f + 0.09f * std::min(d, 18.f) + 12.f * sstep(0.f, plainLen, d) + 0.0045f * std::max(0.f, d - plainLen);
                float bluff = 0.4f + cliffH * (1.f - std::exp(-d / 45.f)) + 0.01f * d;
                float base = lerpf(alluvial, bluff, cliff);
                // the alluvial plain: dead flat swells, a gentle rise over kilometres
                float plainH = 0.4f + 0.09f * std::min(d, 18.f) + 6.f * sstep(0.f, plainLen, d) + 0.0052f * std::max(0.f, d - plainLen) + 2.5f * fbm(x / 1100.f, z / 1100.f, 2, seed + 451) * sstep(40.f, 300.f, d);
                // the leeward bench: a dry shelf (15-90 m) with low rises
                float benchH = lerpf(alluvial, bluff, 0.5f * cliff) + (15.f + 45.f * (0.5f + 0.5f * fbm(x / 2400.f, z / 2400.f, 2, seed + 461))) * hScale * sstep(150.f, 1100.f, d) +
                               6.f * fbm(x / 700.f, z / 700.f, 2, seed + 462);
                hills *= 1.f - 0.8f * sstep(60.f, 250.f, m);   // (the massif's own flanks carry no extra knobs)
                // the lowland bases blend over broad memberships (no walls where landforms meet); the
                // mountain and the hills stand on whatever base is under them
                float wPb = sstep(0.15f, 0.75f, wPs[c]), wLb = sstep(0.15f, 0.75f, wLs[c]) * (1.f - wPb);
                float baseMix = lerpf(lerpf(base, plainH, wPb), benchH, wLb);
                float land = baseMix + smin(-m, -hills * (1.f - 0.7f * wPb), 40.f) * -1.f;
                // bluffs are capped so no headland is a wall: at most ~45 % from the waterline
                land = std::min(land, 1.2f + 0.48f * d + 0.3f * cliff * d);
                macro[c] = std::max(0.25f, land);
                // flat country keeps its biome landforms small
                // (the massif's spurs stay smooth enough to engineer a road up; crests between them stay crisp)
                float massifCalm = 1.f - 0.85f * sstep(40.f, 160.f, m) * (0.7f + 0.3f * spur) * (1.f - 0.5f * upper);
                massifW[c] = sstep(40.f, 220.f, m) * (0.55f + 0.45f * spur);
                styleAmp[c] = std::clamp(0.12f + 0.88f * sstep(25.f, 160.f, m + hills) * (1.f - 0.85f * wP) * massifCalm, 0.1f, 1.f) * sstep(0.f, 60.f, d);
            }
        });
        // a little extra prominence for the second island / islet
        for (size_t c = 0; c < NN; ++c) if (field[c] > 0.f && wHigh[c] < 0.2f && wLee[c] > 0.5f) macro[c] += 0.f;
        findSea(macro);
    }

    float U() { return std::uniform_real_distribution<float>(0.f, 1.f)(rng); }
    float X(int i) const { return x0 + i * cell; }
    float Z(int k) const { return z0 + k * cell; }
    size_t id(int i, int k) const { return size_t(k) * n + i; }
    float CX(int i) const { return x0 + i * M.ccell; }
    float CZ(int k) const { return z0 + k * M.ccell; }
    template <class V>
    float bilinC(const V& g, float x, float z) const {   // coarse-grid lookup
        float fx = std::clamp((x - x0) / M.ccell, 0.f, float(M.cn - 1) - 1e-3f), fz = std::clamp((z - z0) / M.ccell, 0.f, float(M.cn - 1) - 1e-3f);
        int i = int(fx), k = int(fz);
        float tx = fx - i, tz = fz - k;
        auto G = [&](int a, int b) { return g[size_t(b) * M.cn + a]; };
        return lerpf(lerpf(G(i, k), G(i + 1, k), tx), lerpf(G(i, k + 1), G(i + 1, k + 1), tx), tz);
    }

    // ------------------------------------------------------------ 1. relief
    void relief() {
        float wa = U() * 2 * PI;
        M.windX = std::cos(wa); M.windZ = std::sin(wa);
        const float half = 0.5f * P.size;
        const float L = P.size;
        // Multi-region cycling world (inspired by SimpleHydrology + Watopia):
        // - Dramatic interlocking alpine/highland massif zones with sharp dendritic ridges
        // - Broad flatter lowland valley & town plains where trunk rivers widen and meander
        // - Gentle macro drainage tilt from the highland massif side toward the lowland outlet
        const float drainAng = wa + (U() - 0.5f) * 1.1f;
        const float dx = std::cos(drainAng), dz = std::sin(drainAng);
        const float px = -dz, pz = dx;
        const float hScale = std::pow(L / 10240.f, 0.42f);   // ~0.75 at 5 km, 1.0 at 10 km, ~1.34 at 20 km
        const float wl = S.land;

        // Place 2-3 major highland massif spines + 2-3 broad flat lowland basins
        auto addRange = [&](float cx, float cz, float dir, float len, float H, float W) {
            Range r;
            r.H = H; r.W = W;
            const int K = 14;
            float x = cx - std::cos(dir) * len * 0.5f, z = cz - std::sin(dir) * len * 0.5f;
            float d = dir;
            for (int i = 0; i < K; ++i) {
                r.xs.push_back(x); r.zs.push_back(z);
                d += (U() - 0.5f) * 0.55f;
                d = dir + std::clamp(d - dir, -0.7f, 0.7f);
                x += std::cos(d) * len / (K - 1);
                z += std::sin(d) * len / (K - 1);
            }
            ranges.push_back(r);
        };
        const int nMassifs = L >= 15000.f ? 3 : 2;
        for (int m = 0; m < nMassifs; ++m) {
            // Bias highland massifs toward the upper/flanking sides of the drainage gradient
            float along = m == 0 ? -half * (0.20f + 0.25f * U()) : (U() - 0.65f) * L * 0.48f;
            float side = m == 0 ? (U() - 0.5f) * L * 0.35f : (m == 1 ? -1.f : 1.f) * L * (0.20f + 0.18f * U());
            float cx = dx * along + px * side;
            float cz = dz * along + pz * side;
            float dir = drainAng + PI * 0.5f + (U() - 0.5f) * 1.1f;
            float rLen = L * (0.48f + 0.28f * U());
            float rH = (480.f + 340.f * U()) * hScale * (m == 0 ? 1.0f : 0.78f);
            float rW = L * (0.14f + 0.07f * U());
            addRange(cx, cz, dir, rLen, rH, rW);
        }
        // Broad flatter lowland valley / town plains on the downstream & flanking sides
        const int nBasin = L >= 15000.f ? 3 : 2;
        for (int b = 0; b < nBasin; ++b) {
            float bOff = b == 0 ? half * (0.22f + 0.28f * U()) : (U() - 0.35f) * L * 0.45f;
            float bSide = (b == 0 ? (U() - 0.5f) * 0.45f : (b == 1 ? 0.28f : -0.28f) + (U() - 0.5f) * 0.22f) * L;
            basins.push_back({dx * bOff + px * bSide, dz * bOff + pz * bSide, L * (0.18f + 0.10f * U()), (55.f + 45.f * U()) * hScale});
        }

        // Domain-warped macro zoning: highland dendritic alpine ranges vs flatter rolling lowlands
        const float tiltH = 115.f * hScale;
        const float ridgeScale = std::max(1400.f, L * 0.26f);
        macro.assign(size_t(n) * n, 0.f);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                float x = X(i), z = Z(k);
                // Smooth regional highland/lowland mask (0 = flat lowland plain, 1 = rugged alpine massif)
                float wx = x + L * 0.12f * fbm(x / (L * 0.45f), z / (L * 0.45f), 2, seed + 13);
                float wz = z + L * 0.12f * fbm(x / (L * 0.45f) + 7.1f, z / (L * 0.45f) - 3.4f, 2, seed + 17);
                float regionN = fbm(wx / (L * 0.52f), wz / (L * 0.52f), 3, seed + 5);
                // Gentle macro drainage tilt from upstream (-dx,-dz) down to downstream (+dx,+dz)
                float drainPos = std::clamp(0.5f - (x * dx + z * dz) / L, 0.f, 1.f);
                float mtnMask = sstep(-0.22f, 0.42f, regionN + 0.42f * (drainPos - 0.42f));

                // Lowland rolling base: smooth, fast-flowing terrain for towns, tempo rides & wide meandering rivers
                float lowland = 95.f + tiltH * drainPos +
                                28.f * hScale * fbm(x / (L * 0.42f), z / (L * 0.42f), 2, seed + 1) +
                                8.f * hScale * fbm(x / (L * 0.18f), z / (L * 0.18f), 2, seed + 2);

                // Multi-scale dendritic ridged mountains with bold, stylized alpine silhouettes
                float r1 = ridged(wx / ridgeScale, wz / ridgeScale, 5, seed + 3);
                float r2 = ridged(x / (ridgeScale * 0.48f) + 3.7f, z / (ridgeScale * 0.48f) - 2.1f, 4, seed + 7);
                // Crisp stylized arête shaping: flatter foothills rising cleanly into dramatic sculpted peaks
                float crestShape = std::pow(std::clamp(r1, 0.f, 1.f), 1.45f);
                float alpineField = (470.f * crestShape + 165.f * r2 * r1) * hScale * mtnMask;

                // Add macro massif spines for dramatic silhouettes & high passes
                float m = 0;
                for (const Range& r : ranges) {
                    float best = 1e9f, along = 0, acc = 0, total = 0;
                    for (size_t s = 0; s + 1 < r.xs.size(); ++s) total += std::hypot(r.xs[s + 1] - r.xs[s], r.zs[s + 1] - r.zs[s]);
                    for (size_t s = 0; s + 1 < r.xs.size(); ++s) {
                        float t;
                        float sl = std::hypot(r.xs[s + 1] - r.xs[s], r.zs[s + 1] - r.zs[s]);
                        float d = segDist(x, z, r.xs[s], r.zs[s], r.xs[s + 1], r.zs[s + 1], t);
                        if (d < best) { best = d; along = (acc + t * sl) / total; }
                        acc += sl;
                    }
                    float taper = sstep(0.f, 0.16f, along) * sstep(1.f, 0.84f, along);
                    float wob = r.W * 0.32f * fbm(x / (3200.f * wl), z / (3200.f * wl), 2, seed + 9);
                    float d = std::max(0.f, best + wob);
                    float core = r.H * taper * std::exp(-1.55f * (d / r.W) * (d / r.W)) * (0.40f + 0.85f * r1);
                    m += core;
                }
                // Carve broad flat lowland plains where basins sit (damps mountain relief cleanly)
                float flatFactor = 1.f;
                float dep = 0.f;
                for (const Basin& b : basins) {
                    float d2 = (x - b.x) * (x - b.x) + (z - b.z) * (z - b.z);
                    float g = std::exp(-d2 / (b.r * b.r));
                    flatFactor *= (1.f - 0.78f * g);
                    dep += b.depth * g;
                }
                macro[id(i, k)] = std::max(18.f, lowland + (alpineField + m) * flatFactor - dep * 0.45f);
            }
        });
    }

    // ------------------------------------------------------------ 2. climate
    void climate() {
        const int cn = M.cn;
        const float cc = M.ccell;
        std::vector<float> hc(size_t(cn) * cn);
        for (int k = 0; k < cn; ++k)
            for (int i = 0; i < cn; ++i) hc[size_t(k) * cn + i] = macro[id(std::min(i * 4, n - 1), std::min(k * 4, n - 1))];
        auto HC = [&](float x, float z) { return bilinC(hc, x, z); };
        // temperature at sea level: the seed's climate, a regional gradient, some noise
        float tsea = 7.5f + 9.5f * U();
        if (P.climate == ClimateTemperate) tsea = 9.f + 4.f * U();
        if (P.climate == ClimateDesert) tsea = 16.f + 4.f * U();
        if (P.climate == ClimateAlpineNordic) tsea = 3.f + 4.f * U();
        if (P.climate == ClimateMediterranean) tsea = 15.f + 3.f * U();
        if (P.climate == ClimateTropical) tsea = 23.f + 3.f * U();
        if (ocean && P.climate == ClimateIslandMix) tsea = 15.f + 4.f * U();   // a warm sea-level coast
        tseaV = tsea;
        if (ocean) {
            // a compressed island lapse rate: the hero summit reaches a crisp alpine top (snow on
            // the cold presets, bare rock on the warm ones) while the coast stays warm, so a single
            // climb crosses three or four life zones
            float peak = 0;
            for (float v : macro) peak = std::max(peak, v);
            float topT = -1.5f;
            if (P.climate == ClimateAlpineNordic) topT = -8.f;
            if (P.climate == ClimateMediterranean) topT = 0.5f;
            if (P.climate == ClimateDesert) topT = 2.f;
            if (P.climate == ClimateTropical) topT = 6.f;
            lapse = std::clamp((tsea + 1.f - topT) / std::max(200.f, 0.95f * peak), LAPSE, 0.032f);
        }
        // seed-driven microclimate / biome variety: some seeds stay cohesive (1-2 biomes),
        // others shift across 3-4 landscapes via rain shadow, aspect and elevation
        micro = 0.25f + 0.95f * U();
        const float ga = U() * 2 * PI, gx = std::cos(ga), gz = std::sin(ga);
        const float wl = S.land;
        const float tGrad = 0.3f * (S.compact ? (0.8f + 1.1f * micro) / std::sqrt(S.k) : 1.f);
        tbase.assign(size_t(cn) * cn, 0.f);
        for (int k = 0; k < cn; ++k)
            for (int i = 0; i < cn; ++i) {
                float x = CX(i), z = CZ(k);
                tbase[size_t(k) * cn + i] = tsea + tGrad * (x * gx + z * gz) / 1000.f +
                                            (1.3f + 0.9f * micro) * fbm(x / (7000.f * wl), z / (7000.f * wl), 3, seed + 21);
            }
        // precipitation: moist air comes in on the wind and rains out - steadily over the
        // plains, heavily up windward slopes; it sinks and dries behind the mountains
        const float wx = M.windX, wz = M.windZ;
        const float ds = 2 * cc;
        std::vector<int> order(size_t(cn) * cn);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            return CX(a % cn) * wx + CZ(a / cn) * wz < CX(b % cn) * wx + CZ(b / cn) * wz;
        });
        std::vector<float> qv(size_t(cn) * cn, 1.f);
        pc.assign(size_t(cn) * cn, 0.f);
        // the seed's climate: about one map in three is a dry one, with true deserts in its lee
        float dry = U() < 0.33f ? 0.6f + 0.5f * U() : 0.f;
        if (ocean && P.climate == ClimateIslandMix) dry = 0.15f + 0.2f * U();   // the island mix: rain on the windward side, a desert in the lee
        if (P.climate == ClimateTemperate) dry = -0.2f;
        if (P.climate == ClimateDesert) dry = 1.6f + 0.4f * U();   // a desert: only the windward mountains get real rain
        if (P.climate == ClimateAlpineNordic) dry = 0.1f;
        if (P.climate == ClimateMediterranean) dry = 0.75f + 0.2f * U();
        if (P.climate == ClimateTropical) dry = -0.5f;
        const float wet = std::exp(-0.6f * (P.aridity + dry)) * (0.85f + 0.3f * U());
        float orog = S.compact ? (0.9f + 0.45f * micro) : 1.f;
        float lee = 4.5f, leeCap = 0.75f;
        if (ocean) {   // island orography: rain wrung out on the windward slopes, a sharp rain shadow
            orog *= P.climate == ClimateIslandMix ? 2.2f : 1.6f;
            lee = P.climate == ClimateIslandMix ? 9.f : 6.5f;
            leeCap = 0.9f;
        }
        const float kb = 0.22f / 20000.f, ko = 6.5e-4f * orog;
        for (int c : order) {
            int i = c % cn, k = c / cn;
            float x = CX(i), z = CZ(k);
            float ux = x - wx * ds, uz = z - wz * ds;
            float qin = 1.f;
            if (ux >= x0 && uz >= z0 && ux <= x0 + P.size && uz <= z0 + P.size) qin = bilinC(qv, ux, uz);
            float dz = HC(x, z) - HC(ux, uz);
            float up = std::max(0.f, dz), down = std::max(0.f, -dz);
            float frac = 1.f - std::exp(-(kb * ds + ko * up));
            float rain = qin * frac * (1.f - std::min(leeCap, down / ds * lee));   // sinking air: less rain
            // moisture recycled from the land below slowly refills the air downwind (the open sea: quickly)
            float refill = 0.032f * ds / (1000.f * wl);
            if (ocean && HC(x, z) <= SEA_LEVEL) refill = 0.25f * ds / 1000.f;
            qv[c] = qin - rain + (1.f - (qin - rain)) * std::min(1.f, refill);
            pc[c] = rain / ds;
        }
        // to mm/yr: ~850 mm on the windward plains
        const float scale = 850.f / kb * wet;
        for (int c = 0; c < cn * cn; ++c) {
            float x = CX(c % cn), z = CZ(c / cn);
            pc[c] = std::clamp(pc[c] * scale * std::exp((0.22f + 0.18f * micro) * fbm(x / (5000.f * wl), z / (5000.f * wl), 3, seed + 31)), 40.f, 3200.f);
        }
        for (int pass = 0; pass < 3; ++pass) {   // weather systems don't follow grid lines
            std::vector<float> s(pc);
            for (int k = 1; k < cn - 1; ++k)
                for (int i = 1; i < cn - 1; ++i) {
                    float a = 0;
                    for (int dk = -1; dk <= 1; ++dk) for (int di = -1; di <= 1; ++di) a += pc[size_t(k + dk) * cn + i + di];
                    s[size_t(k) * cn + i] = a / 9.f;
                }
            pc.swap(s);
        }
        erg.assign(size_t(cn) * cn, 0.f);
        for (int c = 0; c < cn * cn; ++c) {
            float x = CX(c % cn), z = CZ(c / cn);
            erg[c] = sstep(-0.35f, 0.15f, fbm(x / (6500.f * wl), z / (6500.f * wl), 3, seed + 41));
        }
        double tsum = 0;
        for (float t : tbase) tsum += t;
        M.snowLine = float(tsum / tbase.size()) / lapse + 150.f * (LAPSE / lapse);
    }

    // ------------------------------------------------------------ 3. biomes
    void biomes(const std::vector<float>& hgt, bool withWetland, const std::vector<float>* wetFine) {
        const int cn = M.cn;
        M.biome.assign(size_t(cn) * cn, {});
        struct C { float t, p, st; };
        static const C cen[BIOMES] = {
            {10.f, 800.f, 4.5f},   // meadow
            {9.f, 1450.f, 4.5f},   // forest
            {3.f, 650.f, 3.5f},    // boreal
            {-2.5f, 900.f, 3.f},   // alpine
            {8.f, 330.f, 4.5f},    // steppe
            {18.5f, 650.f, 3.5f},  // savanna
            {15.f, 470.f, 3.5f},   // scrub
            {16.f, 170.f, 7.f},    // dunes
            {12.f, 190.f, 5.f},    // badlands
            {0.f, 1.f, 1.f},       // wetland (from hydrology)
        };
        const float wl = S.land;
        const float effLapse = ocean ? lapse : LAPSE * (S.compact ? 1.f + 0.35f * (1.f - S.k) * micro : 1.f);
        parallelFor(cn, [&](int k) {
            for (int i = 0; i < cn; ++i) {
                size_t c = size_t(k) * cn + i;
                float x = CX(i), z = CZ(k);
                auto HG = [&](int a, int b) { return hgt[id(std::clamp(a * 4, 0, n - 1), std::clamp(b * 4, 0, n - 1))]; };
                float hh = HG(i, k);
                // dunes gather in low, open basins; dry mountains are rock
                float gx = (HG(i + 2, k) - HG(i - 2, k)) / (4 * M.ccell);
                float gz = (HG(i, k + 2) - HG(i, k - 2)) / (4 * M.ccell);
                float slope = std::hypot(gx, gz);
                float basin = sstep(0.09f, 0.03f, slope) * sstep(950.f, 550.f, hh);
                // local microclimate: sunny (+z) vs shady (-z) aspect, plus sheltered valleys vs exposed ridges
                float aspect = std::clamp(gz * 3.f, -1.f, 1.f);   // south-facing warms slightly
                float localMean = 0.25f * (HG(i + 3, k) + HG(i - 3, k) + HG(i, k + 3) + HG(i, k - 3));
                float shelter = std::clamp((localMean - hh) / 45.f, -1.f, 1.f);   // + in valleys, - on ridges
                float T = tbase[c] - effLapse * std::max(0.f, hh) + 1.3f * micro * aspect +
                          (1.2f + 0.8f * micro) * fbm(x / (1500.f * wl), z / (1500.f * wl), 3, seed + 51);
                float lp = std::log(pc[c]) + 0.16f * micro * shelter +
                           (0.18f + 0.14f * micro) * fbm(x / (1700.f * wl), z / (1700.f * wl), 3, seed + 52);
                std::array<float, BIOMES> w{};
                float sum = 0;
                for (int b = 0; b < Wetland; ++b) {
                    float dt = (T - cen[b].t) / cen[b].st, dp = (lp - std::log(cen[b].p)) / (b == Dunes ? 0.62f : 0.5f);
                    float v = std::exp(-(dt * dt + dp * dp));
                    if (b == Dunes) v *= erg[c] * basin;
                    if (b == Badlands) v *= 1.f - 0.85f * erg[c];
                    if (b == Alpine) v = std::max(v, sstep(1.5f, -1.5f, T));   // cold is alpine whatever the rain
                    w[b] = std::pow(v, 2.4f);   // a sharper softmax: distinct biomes, borders still ragged (warped)
                    sum += w[b];
                }
                if (sum <= 1e-12f) { w[Meadow] = 1; sum = 1; }
                for (auto& v : w) v /= sum;
                if (withWetland && wetFine) {   // average the fine wetland weight over the coarse cell
                    float a = 0;
                    int cnt = 0;
                    for (int dk = -2; dk <= 2; ++dk)
                        for (int di = -2; di <= 2; ++di) {
                            int fi = std::clamp(i * 4 + di, 0, n - 1), fk = std::clamp(k * 4 + dk, 0, n - 1);
                            a += (*wetFine)[id(fi, fk)];
                            ++cnt;
                        }
                    float ww = std::min(0.9f, a / cnt);
                    for (auto& v : w) v *= 1.f - ww;
                    w[Wetland] = ww;
                }
                M.biome[c] = w;
            }
        });
    }
    std::array<float, BIOMES> wAt(float x, float z) const {
        // biome weights at a point, its position warped so borders are ragged
        float wx = x + S.biomeWarp * fbm(x / S.biomeWarpLen, z / S.biomeWarpLen, 3, seed + 61);
        float wz = z + S.biomeWarp * fbm(x / S.biomeWarpLen + 7.f, z / S.biomeWarpLen, 3, seed + 62);
        float fx = std::clamp((wx - x0) / M.ccell, 0.f, float(M.cn - 1) - 1e-3f), fz = std::clamp((wz - z0) / M.ccell, 0.f, float(M.cn - 1) - 1e-3f);
        int i = int(fx), k = int(fz);
        float tx = fx - i, tz = fz - k;
        std::array<float, BIOMES> r{};
        auto& a = M.biome[size_t(k) * M.cn + i];
        auto& b = M.biome[size_t(k) * M.cn + i + 1];
        auto& c = M.biome[size_t(k + 1) * M.cn + i];
        auto& d = M.biome[size_t(k + 1) * M.cn + i + 1];
        for (int q = 0; q < BIOMES; ++q) r[q] = lerpf(lerpf(a[q], b[q], tx), lerpf(c[q], d[q], tx), tz);
        return r;
    }

    // ------------------------------------------------------------ 4. landforms
    float dune(float x, float z) const {
        const float wx = M.windX, wz = M.windZ;
        float u = x * wx + z * wz, v = -x * wz + z * wx;
        float vw = v + 700.f * fbm(u / 3500.f, v / 3500.f, 2, seed + 71);
        float uw = u + 260.f * fbm(u / 2500.f + 3.f, v / 2500.f, 2, seed + 72);
        // transverse dunes: a gentle windward slope, a steep slip face; crests break into
        // segments (barchanoid ridges)
        float ph = uw / 430.f + 0.35f * fbm(vw / 1100.f, 0.5f, 2, seed + 73);
        float t = ph - std::floor(ph);
        float prof = t < 0.74f ? std::pow(t / 0.74f, 1.4f) : std::pow(1.f - (t - 0.74f) / 0.26f, 0.7f);
        prof = prof * prof * (3 - 2 * prof);
        float seg = sstep(-0.25f, 0.45f, fbm(vw / 1300.f, uw / 2400.f, 3, seed + 74));
        // linear (seif) dunes running with the wind where sand is scarcer
        float seif = 1.f - std::fabs(std::sin(vw / 380.f * PI));
        seif = seif * seif * sstep(-0.1f, 0.5f, fbm(u / 4500.f, v / 4500.f, 2, seed + 75));
        return 24.f * prof * seg + 18.f * seif * (1.f - seg) + 3.f * fbm(x / 160.f, z / 160.f, 2, seed + 76);
    }
    float mesa(float x, float z) const {
        float wx = x + 500.f * fbm(x / 2500.f, z / 2500.f, 3, seed + 81), wz = z + 500.f * fbm(x / 2500.f, z / 2500.f + 9.f, 3, seed + 82);
        float nn = 0.5f + 0.5f * fbm(wx / 2300.f, wz / 2300.f, 4, seed + 83);
        // tier edges are cliffs, broken here and there by talus ramps and gaps (the way up)
        float brk = sstep(0.15f, 0.55f, fbm(x / 900.f, z / 900.f, 2, seed + 85));
        float w = 0.03f + 0.16f * brk;
        float tiers = 75.f * sstep(0.50f, 0.50f + w, nn) + 45.f * sstep(0.62f, 0.62f + 0.85f * w, nn) + 30.f * sstep(0.735f, 0.735f + 0.7f * w, nn);
        return tiers + 7.f * fbm(x / 500.f, z / 500.f, 3, seed + 84);
    }
    float style(int b, float x, float z) const {
        const float wl = S.land, amp = std::sqrt(wl);
        const float sx = x / wl, sz = z / wl;
        switch (b) {
            case Meadow: return amp * (38.f * fbm(sx / 1500.f, sz / 1500.f, 4, seed + 91) + 15.f * fbm(sx / 560.f, sz / 560.f, 3, seed + 92));
            case Forest: return amp * (62.f * fbm(sx / 1300.f, sz / 1300.f, 4, seed + 93) + 18.f * fbm(sx / 480.f, sz / 480.f, 3, seed + 94));
            case Boreal: {   // knobby glacial country: hummocks and kettle hollows
                float hum = 13.f * fbm(sx / 520.f, sz / 520.f, 3, seed + 95);
                float ket = sstep(0.25f, 0.65f, fbm(sx / 460.f, sz / 460.f, 2, seed + 96));
                return amp * (hum - 16.f * ket);
            }
            case Alpine: return amp * 170.f * (ridged(sx / 1700.f, sz / 1700.f, 5, seed + 97) - 0.42f);
            case Steppe: return amp * (11.f * fbm(sx / 2600.f, sz / 2600.f, 3, seed + 98) + 3.f * fbm(sx / 500.f, sz / 500.f, 2, seed + 99));
            case Savanna: {  // flat plains with the odd granite dome (inselberg)
                float dome = sstep(0.42f, 0.85f, fbm(sx / 1400.f, sz / 1400.f, 3, seed + 101) * 0.5f + 0.5f);
                return amp * (8.f * fbm(sx / 2000.f, sz / 2000.f, 3, seed + 102) + 85.f * dome * dome * dome);
            }
            case Scrub: return amp * (48.f * (ridged(sx / 1150.f, sz / 1150.f, 4, seed + 103) - 0.38f) + 9.f * fbm(sx / 380.f, sz / 380.f, 3, seed + 104));
            case Dunes: return amp * dune(sx, sz);
            case Badlands: return amp * mesa(sx, sz);
            default: return 0.f;
        }
    }
    void landforms() {
        M.h.assign(size_t(n) * n, 0.f);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                float x = X(i), z = Z(k);
                auto w = wAt(x, z);
                float add = 0;
                for (int b = 0; b < BIOMES; ++b)
                    if (w[b] > 0.004f) {
                        float v = style(b, x, z);
                        // island worlds: mesa tiers and dune fields belong to the low dry bench, not the massif
                        if (ocean && (b == Badlands || b == Dunes)) v *= sstep(240.f, 110.f, macro[id(i, k)]);
                        add += w[b] * v;
                    }
                // dunes and playa basins sit on smoothed-out ground
                if (ocean) {   // island worlds: flat country keeps its landforms small, the seabed none
                    size_t c = id(i, k);
                    add *= styleAmp[c];
                    float v = macro[c] + add;
                    if (!seaMask[c]) v = std::max(v, 0.25f + 0.02f * std::max(0.f, coastD[c]));   // no new hollows below the sea
                    else v = std::min(v, SEA_LEVEL - 0.3f);
                    M.h[c] = v;
                    continue;
                }
                M.h[id(i, k)] = macro[id(i, k)] + add;
            }
        });
    }

    // ------------------------------------------------------------ 5. erosion
    void erode() {
        if (P.erosion <= 0) return;
        const std::vector<float> preErode = ocean ? M.h : std::vector<float>();
        const float K = 30.f * cell;             // height units for the droplet model
        std::vector<float> hn(M.h.size());
        // the droplet model wants positive heights (the seabed sits below zero): work offset
        float hOff = 0;
        for (float v : M.h) hOff = std::min(hOff, v);
        hOff = hOff < 0 ? hOff - 1.f : 0.f;
        for (size_t c = 0; c < hn.size(); ++c) hn[c] = (M.h[c] - hOff) / K;
        // per-cell rain and erodibility
        std::vector<float> rainW(size_t(n) * n), soft(size_t(n) * n);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                float x = X(i), z = Z(k);
                auto w = wAt(x, z);
                float p = bilinC(pc, x, z);
                rainW[id(i, k)] = std::clamp(p / 900.f, 0.04f, 1.8f) * (1.f - 0.97f * w[Dunes]);
                soft[id(i, k)] = 1.f + 0.6f * w[Badlands] - 0.3f * w[Alpine] - 0.2f * w[Savanna];
                if (ocean) soft[id(i, k)] *= 1.f - 0.7f * massifW[id(i, k)];
            }
        });
        const int R = 2;
        struct BW { int dx, dz; float w; };
        std::vector<BW> brush;
        float bsum = 0;
        for (int dz = -R; dz <= R; ++dz)
            for (int dx = -R; dx <= R; ++dx) {
                float d = std::sqrt(float(dx * dx + dz * dz));
                if (d <= R) { brush.push_back({dx, dz, 1.f - d / R}); bsum += 1.f - d / R; }
            }
        for (auto& b : brush) b.w /= bsum;
        // (island massifs are smooth cones that gather every droplet: they get a lighter hand)
        const int drops = int(float(n) * n * 0.85f * P.erosion * (ocean ? 0.5f : 1.f));
        // SimpleHydrology-inspired coupled hydraulic erosion with explicit discharge & momentum maps:
        // Long-range droplets travel across valley basins, linking alpine headwaters into wide trunk valleys.
        const int strips = n >= 256 ? 4 : 2;
        const int sw = (n + strips - 1) / strips;
        const int pad = std::min(122, std::max(0, sw / 2 - R - 2));
        std::vector<float> erodeQ(size_t(n) * n, 0.f);
        std::vector<float> erodeMx(size_t(n) * n, 0.f);
        std::vector<float> erodeMz(size_t(n) * n, 0.f);
        std::atomic<int> total{0};
        const int passes = 2;
        for (int mp = 0; mp < passes; ++mp) {
            for (int phase = 0; phase < 2; ++phase) {
                std::vector<std::thread> th;
                for (int s = phase; s < strips; s += 2)
                    th.emplace_back([&, s, mp] {
                        std::mt19937 r(seed + uint32_t(s) * 7919u + uint32_t(phase) * 31u + uint32_t(mp) * 1009u);
                        std::uniform_real_distribution<float> uf(0.f, 1.f);
                        const int k0 = s * sw, k1 = std::min(n - 1, (s + 1) * sw);
                        const int budget = int(float(drops) * float(k1 - k0) / float(n) / float(passes));
                        int done = 0;
                        for (int attempt = 0; attempt < budget * 3 && done < budget; ++attempt) {
                            float px = 2 + uf(r) * (n - 5), pz = k0 + uf(r) * (k1 - k0 - 1);
                            if (pz < 2 || pz > n - 3) continue;
                            if (uf(r) > rainW[id(int(px), int(pz))] / 1.8f) continue;
                            if (ocean && seaMask[id(int(px), int(pz))]) continue;
                            ++done;
                            float dxv = 0, dzv = 0, speed = 1.f, water = 1.f, sed = 0.f;
                            for (int life = 0; life < 240; ++life) {
                                int ix = int(px), iz = int(pz);
                                if (ix < 1 || iz < 1 || ix >= n - 2 || iz >= n - 2) break;
                                if (iz < k0 - pad || iz > k1 + pad) break;
                                size_t cid = id(ix, iz);
                                float fx = px - ix, fz = pz - iz;
                                float h00 = hn[cid], h10 = hn[id(ix + 1, iz)], h01 = hn[id(ix, iz + 1)], h11 = hn[id(ix + 1, iz + 1)];
                                float gx = (h10 - h00) * (1 - fz) + (h11 - h01) * fz;
                                float gz = (h01 - h00) * (1 - fx) + (h11 - h10) * fx;
                                float hOld = h00 * (1 - fx) * (1 - fz) + h10 * fx * (1 - fz) + h01 * (1 - fx) * fz + h11 * fx * fz;
                                if (ocean && hOld * K + hOff < SEA_LEVEL + 0.3f) break;   // reached the sea: its load is lost offshore
                                // Blend gravity gradient with droplet inertia and accumulated channel momentum (SimpleHydrology)
                                float qLocal = erodeQ[cid];
                                float momW = std::min(0.42f, qLocal * 0.018f);
                                dxv = dxv * 0.24f - gx * 0.76f + erodeMx[cid] * momW;
                                dzv = dzv * 0.24f - gz * 0.76f + erodeMz[cid] * momW;
                                float l = std::sqrt(dxv * dxv + dzv * dzv);
                                if (l < 1e-9f) break;
                                dxv /= l; dzv /= l;
                                erodeQ[cid] += water;
                                erodeMx[cid] = erodeMx[cid] * 0.85f + dxv * 0.15f;
                                erodeMz[cid] = erodeMz[cid] * 0.85f + dzv * 0.15f;
                                float nx = px + dxv, nz = pz + dzv;
                                int jx = int(nx), jz = int(nz);
                                if (jx < 1 || jz < 1 || jx >= n - 2 || jz >= n - 2) break;
                                float gx2 = nx - jx, gz2 = nz - jz;
                                float hNew = hn[id(jx, jz)] * (1 - gx2) * (1 - gz2) + hn[id(jx + 1, jz)] * gx2 * (1 - gz2) + hn[id(jx, jz + 1)] * (1 - gx2) * gz2 + hn[id(jx + 1, jz + 1)] * gx2 * gz2;
                                float dh = hNew - hOld;
                                // Discharge-boosted sediment capacity carves crisp dendritic valleys & broadens floodplains
                                float qBoost = 1.f + 0.42f * std::min(8.f, std::sqrt(qLocal));
                                float cap = std::max(-dh * speed * water * 4.8f * qBoost, 0.0004f);
                                if (sed > cap || dh > 0) {
                                    float dep = dh > 0 ? std::min(dh, sed) : (sed - cap) * 0.26f;
                                    sed -= dep;
                                    hn[cid] += dep * (1 - fx) * (1 - fz);
                                    hn[id(ix + 1, iz)] += dep * fx * (1 - fz);
                                    hn[id(ix, iz + 1)] += dep * (1 - fx) * fz;
                                    hn[id(ix + 1, iz + 1)] += dep * fx * fz;
                                } else {
                                    float er = std::min((cap - sed) * 0.36f * soft[cid], -dh * 0.95f);
                                    for (const BW& b : brush) {
                                        int cx = ix + b.dx, cz = iz + b.dz;
                                        if (cx < 0 || cz < 0 || cx >= n || cz >= n) continue;
                                        float& hv = hn[id(cx, cz)];
                                        float e = std::min(hv, er * b.w);
                                        hv -= e;
                                        sed += e;
                                    }
                                }
                                speed = std::clamp(std::sqrt(std::max(0.f, speed * speed - dh * 4.2f)), 0.1f, 6.f);
                                water *= 0.992f;
                                px = nx; pz = nz;
                            }
                        }
                        total += done;
                    });
                for (auto& t : th) t.join();
            }
            // Stream-power valley incision between passes: deepens trunk channels & sharpens alpine divides
            // (pass 2 droplets then smoothly grade & polish the incised valley walls)
            if (mp == 0) {
                std::vector<float> inc(hn.size(), 0.f);
                parallelFor(n - 2, [&](int kk) {
                    int k = kk + 1;
                    for (int i = 1; i < n - 1; ++i) {
                        size_t c = id(i, k);
                        float q = erodeQ[c];
                        if (q < 1.5f) continue;
                        float gx = 0.5f * (hn[id(i + 1, k)] - hn[id(i - 1, k)]);
                        float gz = 0.5f * (hn[id(i, k + 1)] - hn[id(i, k - 1)]);
                        float sl = std::hypot(gx, gz);
                        inc[c] = std::min(hn[c] * 0.08f, (ocean ? 0.010f * (1.f - 0.7f * massifW[c]) : 0.020f) * std::sqrt(std::min(q, 65.f)) * sl);
                    }
                });
                for (size_t c = 0; c < hn.size(); ++c) hn[c] = std::max(0.f, hn[c] - inc[c]);
            }
        }
        M.stats.droplets = total;
        for (size_t c = 0; c < hn.size(); ++c) M.h[c] = hn[c] * K + hOff;
        // island worlds: erosion textures the land but doesn't reshape it - gullies at most ~35 m
        // deep (20 m on the massif's shoulders, so its spurs stay climbable), fans at most 12 m
        if (ocean)
            for (size_t c = 0; c < hn.size(); ++c) {
                float cut = lerpf(35.f, 20.f, massifW[c]);
                float v = std::clamp(M.h[c], preErode[c] - cut, preErode[c] + 12.f);
                M.h[c] = lerpf(v, preErode[c], 0.4f * massifW[c]);
            }
        // thermal slumping to each material's angle of repose (sand ~32 deg, rock steeper,
        // mesa caprock steeper still)
        std::vector<float> talus(size_t(n) * n);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                auto w = wAt(X(i), Z(k));
                float t = 0.80f * (1 - w[Dunes] - w[Badlands] - w[Alpine]) + 0.62f * w[Dunes] + 1.6f * w[Badlands] + 1.1f * w[Alpine];
                talus[id(i, k)] = t * cell;
            }
        });
        for (int it = 0; it < 10; ++it) {
            std::vector<float> d(M.h.size(), 0.f);
            parallelFor(n - 2, [&](int kk) {
                int k = kk + 1;
                for (int i = 1; i < n - 1; ++i) {
                    float hc = M.h[id(i, k)];
                    float maxd = 0, tot = 0;
                    float ex[8];
                    for (int q = 0; q < 8; ++q) {
                        float dist = (q & 1) ? 1.4142f : 1.f;
                        float diff = hc - M.h[id(i + DX8[q], k + DZ8[q])] - talus[id(i, k)] * dist;
                        ex[q] = diff > 0 ? diff : 0;
                        tot += ex[q];
                        maxd = std::max(maxd, ex[q]);
                    }
                    if (tot <= 0) continue;
                    float move = maxd * 0.25f;
                    d[id(i, k)] -= move;   // the receivers are credited in a second sweep
                    (void)move;
                }
            });
            // second sweep: hand the material to the neighbours in proportion (gather form)
            std::vector<float> g(M.h.size(), 0.f);
            parallelFor(n - 2, [&](int kk) {
                int k = kk + 1;
                for (int i = 1; i < n - 1; ++i) {
                    float gain = 0;
                    for (int q = 0; q < 8; ++q) {
                        int si = i + DX8[q], sk = k + DZ8[q];
                        if (si < 1 || sk < 1 || si >= n - 1 || sk >= n - 1) continue;
                        float mv = -d[id(si, sk)];
                        if (mv <= 0) continue;
                        // share of the source's excess that falls towards this cell
                        float hs = M.h[id(si, sk)];
                        float tot = 0, mine = 0;
                        for (int r = 0; r < 8; ++r) {
                            float dist = (r & 1) ? 1.4142f : 1.f;
                            float diff = hs - M.h[id(si + DX8[r], sk + DZ8[r])] - talus[id(si, sk)] * dist;
                            if (diff > 0) { tot += diff; if (si + DX8[r] == i && sk + DZ8[r] == k) mine = diff; }
                        }
                        if (tot > 0) gain += mv * mine / tot;
                    }
                    g[id(i, k)] = gain;
                }
            });
            for (size_t c = 0; c < M.h.size(); ++c) M.h[c] += d[c] + g[c];
        }
        // Slope-preserving lowland polish: removes small muddy micro-rumples on rideable valley floors
        // & plains (slope < 9%) while preserving crisp alpine cliffs, arêtes, and eroded river channels.
        for (int pass = 0; pass < 2; ++pass) {
            std::vector<float> sm = M.h;
            parallelFor(n - 2, [&](int kk) {
                int k = kk + 1;
                for (int i = 1; i < n - 1; ++i) {
                    size_t c = id(i, k);
                    if (erodeQ[c] > 3.f) continue;   // preserve carved river channels
                    float gx = (M.h[id(i + 1, k)] - M.h[id(i - 1, k)]) / (2.f * cell);
                    float gz = (M.h[id(i, k + 1)] - M.h[id(i, k - 1)]) / (2.f * cell);
                    float sl = std::hypot(gx, gz);
                    float w = 1.f - sstep(0.055f, 0.12f, sl);
                    if (w <= 0.01f) continue;
                    float avg = 0.25f * (M.h[id(i - 1, k)] + M.h[id(i + 1, k)] + M.h[id(i, k - 1)] + M.h[id(i, k + 1)]);
                    sm[c] = lerpf(M.h[c], avg, 0.55f * w);
                }
            });
            M.h.swap(sm);
        }
    }

    // after erosion: the sea again (rivers may have opened inlets), no inland hollow below the
    // sea, and the hero summit's broad dome (a knoll for the turnaround loop, slope < 9 %)
    void islandFinish() {
        if (!ocean) return;
        // the coast stays where the relief put it: erosion rills don't turn into a fringe of inlets
        // (and a beach rises clear of the waves: ~10 % for the first 20 m, then the land as eroded)
        for (size_t c = 0; c < M.h.size(); ++c) if (!seaMask[c]) M.h[c] = std::max(M.h[c], SEA_LEVEL + 0.25f + 0.1f * std::min(coastD[c], 20.f));
        findSea(M.h);
        for (size_t c = 0; c < M.h.size(); ++c) {
            if (seaMask[c]) M.h[c] = std::min(M.h[c], SEA_LEVEL - 0.3f);
            else M.h[c] = std::max(M.h[c], SEA_LEVEL + 0.25f);
        }
        // the highest ground near the planned summit
        int bi = -1;
        float bh = -1e9f;
        const int rr = int(450.f / cell);
        int ci = int(std::lround((heroPX - x0) / cell)), ck = int(std::lround((heroPZ - z0) / cell));
        for (int k = std::max(2, ck - rr); k <= std::min(n - 3, ck + rr); ++k)
            for (int i = std::max(2, ci - rr); i <= std::min(n - 3, ci + rr); ++i)
                if (M.h[id(i, k)] > bh) { bh = M.h[id(i, k)]; bi = int(id(i, k)); }
        if (bi < 0) return;
        const float hx = X(bi % n), hz = Z(bi / n);
        const float R0 = 85.f, R1 = 150.f, kq = 0.00045f;
        // the ring at R0: the dome's rim sits on it
        float ring = 0;
        int cnt = 0;
        for (int a = 0; a < 32; ++a) {
            float ang = 2 * PI * a / 32;
            ring += M.height(hx + std::cos(ang) * R0, hz + std::sin(ang) * R0);
            ++cnt;
        }
        ring /= cnt;
        const float T = ring + kq * R0 * R0 + 1.5f;
        const int r2 = int(R1 / cell) + 1;
        const int hi0 = bi % n, hk0 = bi / n;
        for (int k = std::max(0, hk0 - r2); k <= std::min(n - 1, hk0 + r2); ++k)
            for (int i = std::max(0, hi0 - r2); i <= std::min(n - 1, hi0 + r2); ++i) {
                float d = std::hypot(X(i) - hx, Z(k) - hz);
                if (d > R1) continue;
                float dome = T - kq * d * d;
                float& v = M.h[id(i, k)];
                if (d < R0) v = lerpf(v, dome, 0.85f + 0.15f * sstep(R0, 0.f, d));
                else v = lerpf(std::min(v, dome), v, sstep(R0, R1, d));
            }
        M.heroX = hx; M.heroZ = hz; M.heroH = T;
        M.hasHero = true;
    }

    // ------------------------------------------------------------ 6. hydrology
    std::vector<double> F;
    std::vector<int> recv;
    std::vector<float> qn;            // discharge with no losses (potential)
    std::vector<float> area;          // upstream cells
    std::vector<float> ai;            // aridity index P / PET
    std::vector<int> comp;            // depression id
    std::vector<int> compOut;         // depression -> outlet cell
    std::vector<std::vector<int>> compCells;

    void flood() {
        const size_t NN = size_t(n) * n;
        F.assign(NN, 0.0);
        std::vector<uint8_t> closed(NN, 0);
        using QE = std::pair<double, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        for (int k = 0; k < n; ++k)
            for (int i = 0; i < n; ++i)
                if (i == 0 || k == 0 || i == n - 1 || k == n - 1 || (ocean && seaMask[id(i, k)])) {   // the sea drains everything
                    size_t c = id(i, k);
                    F[c] = M.h[c];
                    closed[c] = 1;
                    pq.push({F[c], int(c)});
                }
        const double eps = 2e-5;
        while (!pq.empty()) {
            auto [f, c] = pq.top();
            pq.pop();
            int i = c % n, k = c / n;
            for (int q = 0; q < 8; ++q) {
                int a = i + DX8[q], b = k + DZ8[q];
                if (a < 0 || b < 0 || a >= n || b >= n) continue;
                size_t nc = id(a, b);
                if (closed[nc]) continue;
                closed[nc] = 1;
                F[nc] = std::max(double(M.h[nc]), f + eps);
                pq.push({F[nc], int(nc)});
            }
        }
        recv.assign(NN, -1);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                if (i == 0 || k == 0 || i == n - 1 || k == n - 1) continue;
                size_t c = id(i, k);
                if (ocean && seaMask[c]) continue;   // a sink
                double best = 0;
                int r = -1;
                for (int q = 0; q < 8; ++q) {
                    size_t nc = id(i + DX8[q], k + DZ8[q]);
                    double s = (F[c] - F[nc]) / ((q & 1) ? 1.41421356 : 1.0);
                    if (s > best) { best = s; r = int(nc); }
                }
                recv[c] = r;
            }
        });
        // depressions worth a lake: connected cells filled more than 0.3 m
        comp.assign(NN, -1);
        compOut.clear();
        compCells.clear();
        for (size_t s = 0; s < NN; ++s) {
            if (comp[s] >= 0 || F[s] - M.h[s] < 0.3 || (ocean && seaMask[s])) continue;
            int cid = int(compCells.size());
            compCells.emplace_back();
            std::vector<int> st{int(s)};
            comp[s] = cid;
            int out = int(s);
            while (!st.empty()) {
                int c = st.back();
                st.pop_back();
                compCells[cid].push_back(c);
                if (F[c] < F[out]) out = c;
                int i = c % n, k = c / n;
                for (int q = 0; q < 8; ++q) {
                    int a = i + DX8[q], b = k + DZ8[q];
                    if (a < 0 || b < 0 || a >= n || b >= n) continue;
                    size_t nc = id(a, b);
                    if (comp[nc] >= 0 || F[nc] - M.h[nc] < 0.3 || (ocean && seaMask[nc])) continue;
                    comp[nc] = cid;
                    st.push_back(int(nc));
                }
            }
            compOut.push_back(out);
        }
    }

    void discharge() {
        const size_t NN = size_t(n) * n;
        std::vector<int> order(NN);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b) { return F[a] > F[b]; });
        M.temp.assign(NN, 0.f);
        M.precip.assign(NN, 0.f);
        ai.assign(NN, 1.f);
        std::vector<float> runoff(NN), pet(NN);
        const float gq = S.gq;
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                size_t c = id(i, k);
                float x = X(i), z = Z(k);
                float T = bilinC(tbase, x, z) - lapse * std::max(0.f, M.h[c]);
                float Pm = bilinC(pc, x, z);
                M.temp[c] = T;
                M.precip[c] = Pm;
                float pe = std::max(200.f, 350.f + 45.f * T);
                float aet = Pm * pe / std::sqrt(Pm * Pm + pe * pe);   // Budyko-style water balance
                runoff[c] = (ocean && seaMask[c]) ? 0.f : (Pm - aet) / 1000.f * cell * cell / YEAR * gq;
                pet[c] = pe;
                ai[c] = Pm / pe;
            }
        });
        M.q.assign(NN, 0.f);
        qn.assign(NN, 0.f);
        area.assign(NN, 0.f);
        M.lakes.clear();
        lakeFlow.clear();
        M.lakeId.assign(NN, -1);
        std::vector<int> outComp(NN, -1);
        for (int c = 0; c < int(compOut.size()); ++c) outComp[compOut[c]] = c;
        for (int c : order) {
            M.q[c] += runoff[c];
            qn[c] += runoff[c];
            area[c] += 1.f;
            if (ocean && seaMask[c]) continue;   // reached the sea
            int cid = outComp[c];
            if (cid >= 0) {   // a lake's evaporation, or an endorheic basin's total loss
                lake(cid, M.q[c], pet[c], M.precip[c]);
                M.q[c] = std::max(0.f, M.q[c] - lastLoss);
            }
            // rivers in dry country lose water through their beds
            if (comp[c] < 0 && ai[c] < 1.f && M.q[c] > 0) {
                float w = 4.5f * std::sqrt(M.q[c]);
                M.q[c] = std::max(0.f, M.q[c] - (1.f - ai[c]) * 3e-5f * gq * w * cell);
            }
            // Convergent valley routing: use MFD on unconfined hillslopes (area < 12 cells) so slopes drain smoothly,
            // then rapidly converge to 100% single-thalweg routing once a gully/valley forms (area >= 60 cells)
            // so rivers conserve their full watershed discharge instead of leaking laterally across valley floors.
            float conv = sstep(12.f, 60.f, area[c]);
            if ((comp[c] >= 0 && cid < 0) || conv >= 0.99f) {
                int r = recv[c];
                if (r >= 0) { M.q[r] += M.q[c]; qn[r] += qn[c]; area[r] += area[c]; }
            } else {
                int i = c % n, k = c / n;
                if (i == 0 || k == 0 || i == n - 1 || k == n - 1) continue;
                float pExp = 1.4f + 6.0f * conv;
                float ws[8];
                int nbs[8];
                int cnt = 0;
                float wsum = 0;
                for (int q = 0; q < 8; ++q) {
                    int nc = int(id(i + DX8[q], k + DZ8[q]));
                    double df = F[c] - F[nc];
                    if (df <= 0.0) continue;
                    double sl = df / ((q & 1) ? 1.41421356 : 1.0);
                    float w = float(std::pow(sl, double(pExp)));
                    ws[cnt] = w; nbs[cnt] = nc; wsum += w; ++cnt;
                }
                if (cnt > 0 && wsum > 0.f) {
                    float inv = 1.f / wsum;
                    for (int j = 0; j < cnt; ++j) {
                        float f = ws[j] * inv;
                        M.q[nbs[j]] += M.q[c] * f;
                        qn[nbs[j]] += qn[c] * f;
                        area[nbs[j]] += area[c] * f;
                    }
                } else {
                    int r = recv[c];
                    if (r >= 0) { M.q[r] += M.q[c]; qn[r] += qn[c]; area[r] += area[c]; }
                }
            }
        }
        // Keep only the top intelligent river-fed lakes (4 on compact maps, 6 on 20 km maps)
        // plus desert playas; smaller depressions drain continuously as rivers instead of random lakes.
        {
            const int maxLakes = S.compact ? 4 : 6;
            std::vector<int> realLakes;
            for (int lid = 0; lid < int(M.lakes.size()); ++lid)
                if (!M.lakes[lid].playa) realLakes.push_back(lid);
            if (int(realLakes.size()) > maxLakes) {
                std::sort(realLakes.begin(), realLakes.end(), [&](int a, int b) { return M.lakes[a].area > M.lakes[b].area; });
                std::vector<uint8_t> keep(M.lakes.size(), 0);
                for (int lid = 0; lid < int(M.lakes.size()); ++lid) if (M.lakes[lid].playa) keep[lid] = 1;
                for (int k = 0; k < maxLakes; ++k) keep[realLakes[k]] = 1;
                std::vector<int> remap(M.lakes.size(), -1);
                std::vector<Lake> kept;
                std::vector<float> keptFlow;
                for (size_t lid = 0; lid < M.lakes.size(); ++lid) {
                    if (!keep[lid]) continue;
                    remap[lid] = int(kept.size());
                    kept.push_back(M.lakes[lid]);
                    keptFlow.push_back(lakeFlow[lid]);
                }
                for (size_t c = 0; c < NN; ++c) {
                    int lid = M.lakeId[c];
                    M.lakeId[c] = lid >= 0 ? int16_t(remap[lid]) : int16_t(-1);
                }
                M.lakes.swap(kept);
                lakeFlow.swap(keptFlow);
            }
        }
    }
    int lastLakeComp = -1;
    float lastLoss = 0;
    std::vector<float> lakeFlow;
    // decide what a depression holds: a lake to its spill point, a smaller endorheic lake
    // where evaporation balances the inflow, a salt flat, or nothing
    void lake(int cid, float inflow, float pe, float precipMm) {
        lastLakeComp = cid;
        lastLoss = 0;
        auto& cells = compCells[cid];
        std::vector<float> hs;
        hs.reserve(cells.size());
        for (int c : cells) hs.push_back(M.h[c]);
        std::sort(hs.begin(), hs.end());
        float spill = float(F[compOut[cid]]);
        float evap = std::max(0.f, (1.1f * pe - precipMm) / 1000.f / YEAR * S.gq);   // m/s over open water
        float A_full = float(cells.size()) * cell * cell;
        Lake L;
        L.depth = -1;
        float level;
        if (inflow >= evap * A_full) {
            level = spill - 0.05f;
            L.full = true;
            lastLoss = evap * A_full;
        } else {
            size_t k = 0;
            while (k + 1 < hs.size() && inflow >= evap * float(k + 2) * cell * cell) ++k;
            level = std::min(spill - 0.05f, hs[k] + 0.25f);
            L.full = false;
            lastLoss = 1e30f;    // nothing leaves
        }
        float depth = level - hs.front();
        int wetCells = 0;
        for (float v : hs) wetCells += v < level;
        // Intelligent river-fed lakes only: require a genuine river inflow and a substantial deep basin
        // so rivers stay the continuous base of the map and lakes only form where water naturally pools.
        if (inflow < Q_STREAM * 2.8f || depth < 3.2f || wetCells < 110) {
            // too shallow or no real river feeding it: a salt flat in a big dry basin, else let the river flow through
            if (!L.full && cells.size() > 60 && ai[compOut[cid]] < 0.6f) {
                L.playa = true;
                L.level = hs.front() + 1.2f;
            } else return;
        } else L.level = level;
        double sx = 0, sz = 0;
        int cnt = 0;
        int lid = int(M.lakes.size());
        for (int c : cells)
            if (M.h[c] < L.level) {
                M.lakeId[c] = int16_t(lid);
                sx += X(c % n); sz += Z(c / n);
                ++cnt;
            }
        if (cnt == 0 || lid > 30000) { if (cnt) for (int c : cells) if (M.lakeId[c] == lid) M.lakeId[c] = -1; return; }
        L.cx = float(sx / cnt); L.cz = float(sz / cnt);
        L.area = cnt * cell * cell;
        L.depth = L.level - hs.front();
        M.lakes.push_back(L);
        lakeFlow.push_back((!L.playa && L.full) ? std::max(0.f, inflow - lastLoss) : 0.f);
    }

    // trace rivers (and dry washes) into smooth polylines
    void rivers() {
        const size_t NN = size_t(n) * n;
        // Follow the converged valley thalweg: once runoff is concentrated in a channel, follow
        // the exact convergent receiver recv[c] so 100% of watershed discharge stays intact.
        std::vector<int> flowTo(NN, -1);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                if (i == 0 || k == 0 || i == n - 1 || k == n - 1) continue;
                size_t c = id(i, k);
                if (area[c] >= 60.f && recv[c] >= 0) {
                    flowTo[c] = recv[c];
                    continue;
                }
                int best = recv[c];
                float bestQ = -1.f;
                double bestS = 0.0;
                for (int q = 0; q < 8; ++q) {
                    int nc = int(id(i + DX8[q], k + DZ8[q]));
                    double df = F[c] - F[nc];
                    if (df <= 0.0) continue;
                    double sl = df / ((q & 1) ? 1.41421356 : 1.0);
                    float nq = qn[nc];
                    if (nq > bestQ + 1e-6f || (std::fabs(nq - bestQ) <= 1e-6f && sl > bestS)) {
                        bestQ = nq; bestS = sl; best = nc;
                    }
                }
                flowTo[c] = best;
            }
        });
        auto isLake = [&](size_t c) { return M.lakeId[c] >= 0 && !M.lakes[M.lakeId[c]].playa; };
        // Lake outflows: propagate full upstream watershed discharge out of every overflowing lake
        // so trunk rivers stay continuous and substantial below lakes.
        {
            std::vector<int> lakeOut(M.lakes.size(), -1);
            std::vector<float> lakeOutH(M.lakes.size(), 1e30f);
            for (int k = 2; k < n - 2; ++k)
                for (int i = 2; i < n - 2; ++i) {
                    size_t c = id(i, k);
                    if (!isLake(c)) continue;
                    int lid = M.lakeId[c];
                    if (M.lakes[lid].pond || !M.lakes[lid].full || M.lakes[lid].area < 6000.f) continue;
                    for (int q = 0; q < 8; ++q) {
                        size_t nc = id(i + DX8[q], k + DZ8[q]);
                        if (isLake(nc) || flowTo[nc] < 0) continue;
                        if (M.h[nc] < lakeOutH[lid]) {
                            lakeOutH[lid] = M.h[nc];
                            lakeOut[lid] = int(nc);
                        }
                    }
                }
            for (size_t lid = 0; lid < M.lakes.size(); ++lid) {
                int cur = lakeOut[lid];
                if (cur < 0) continue;
                float minQ = Q_STREAM * (1.8f + 0.55f * std::sqrt(M.lakes[lid].area / 15000.f));
                float addQ = std::max(lid < lakeFlow.size() ? lakeFlow[lid] : 0.f, minQ);
                for (int guard = 0; guard < n * 2 && cur >= 0; ++guard) {
                    if (isLake(size_t(cur))) break;
                    M.q[cur] = std::max(M.q[cur], addQ);
                    qn[cur] = std::max(qn[cur], addQ);
                    int nxt = flowTo[cur];
                    if (nxt == cur) break;
                    cur = nxt;
                }
            }
        }
        // Keep a rich dendritic hierarchy (crisp mountain streams swelling into grand trunk rivers)
        const float qStreamMin = Q_STREAM * (0.50f + 0.70f * S.k);
        const float qToScale = 5.5f / std::pow(S.k, 1.15f);
        for (int kind = 0; kind < 2; ++kind) {
            auto on = [&](size_t c) -> bool {
                if (isLake(c)) return false;
                if (ocean && seaMask[c]) return false;
                if (kind == 0) return M.q[c] >= qStreamMin;
                return M.q[c] < qStreamMin && qn[c] >= Q_WASH && ai[c] < 0.65f;
            };
            // main donor of every channel cell: the biggest inflow
            std::vector<int> mainDonor(NN, -1);
            for (size_t c = 0; c < NN; ++c) {
                if (!on(c) || flowTo[c] < 0) continue;
                int r = flowTo[c];
                if (!on(size_t(r))) continue;
                if (mainDonor[r] < 0 || qn[c] > qn[mainDonor[r]]) mainDonor[r] = int(c);
            }
            std::vector<int> owner(NN, -1);
            std::vector<uint8_t> trickle(NN, 0);
            std::vector<std::vector<int>> chains;
            for (size_t c = 0; c < NN; ++c) {
                if (!on(c)) continue;
                // a head: no channel cell flows in as the main stem
                if (mainDonor[c] >= 0) continue;
                std::vector<int> ch{int(c)};
                int cur = int(c);
                int fade = 0;
                while (true) {
                    int r = flowTo[cur];
                    if (r < 0 || r == cur) break;
                    ch.push_back(r);
                    if (!on(size_t(r))) {
                        // on an island a river that fades (soaking into its bed) still finds its way
                        // on as a trickle to the sea, a lake or another river - never just stopping
                        bool endHere = !ocean || kind != 0 || seaMask[r] || isLake(size_t(r)) || trickle[r] || ++fade > 400;
                        if (endHere) break;
                        trickle[r] = 1;
                        cur = r;
                        continue;
                    }
                    if (mainDonor[r] != cur && fade == 0) break;   // a lake, the end of a wash, or a confluence
                    if (fade > 0) break;                            // a trickle that met a channel: a confluence
                    cur = r;
                }
                chains.push_back(std::move(ch));
            }
            const int base = int(M.rivers.size());
            for (size_t ci = 0; ci < chains.size(); ++ci)
                for (size_t j = 0; j + 1 < chains[ci].size(); ++j) owner[chains[ci][j]] = base + int(ci);
            for (size_t ci = 0; ci < chains.size(); ++ci) {
                auto& ch = chains[ci];
                if (ch.size() < 4) continue;
                River R;
                R.dry = kind == 1;
                int last = ch.back();
                if (owner[last] >= 0 && owner[last] != base + int(ci)) R.into = owner[last];
                // cell centres -> Chaikin-smoothed curve
                std::vector<float> xs, zs, qs, hs;
                float run = 1e30f;
                for (int c : ch) {
                    xs.push_back(X(c % n)); zs.push_back(Z(c / n));
                    qs.push_back(kind == 0 ? M.q[c] : qn[c] * 0.15f);
                    float hc = M.h[c];
                    if (isLake(size_t(c))) hc = std::max(hc, M.lakes[M.lakeId[c]].level);
                    if (ocean) hc = std::max(hc, SEA_LEVEL + 0.05f);   // a river ends at the sea (an estuary)
                    run = std::min(run, hc);
                    hs.push_back(run);
                }
                for (int it = 0; it < 3; ++it) {
                    std::vector<float> a, b, cq, ch2;
                    a.push_back(xs.front()); b.push_back(zs.front()); cq.push_back(qs.front()); ch2.push_back(hs.front());
                    for (size_t j = 0; j + 1 < xs.size(); ++j) {
                        for (float t : {0.25f, 0.75f}) {
                            a.push_back(lerpf(xs[j], xs[j + 1], t)); b.push_back(lerpf(zs[j], zs[j + 1], t));
                            cq.push_back(lerpf(qs[j], qs[j + 1], t)); ch2.push_back(lerpf(hs[j], hs[j + 1], t));
                        }
                    }
                    a.push_back(xs.back()); b.push_back(zs.back()); cq.push_back(qs.back()); ch2.push_back(hs.back());
                    xs.swap(a); zs.swap(b); qs.swap(cq); hs.swap(ch2);
                }
                // Natural width-scaled meanders on valley flats: wavelength ~11x channel width,
                // damped against steep slopes & valley walls so rivers never cut awkwardly into cliffs.
                const float maxHalf = std::clamp(22.f + 22.f * (S.k - 0.25f) / 0.75f, 22.f, 44.f);
                // Smooth monotonic discharge envelope (still allowing desert transmission losses)
                std::vector<float> qEff(qs.size());
                {
                    float qRun = 0.f;
                    for (size_t j = 0; j < qs.size(); ++j) {
                        if (qs[j] >= qRun * 0.65f) qRun = std::max(qRun, qs[j]);
                        else qRun = lerpf(qRun, qs[j], 0.35f);
                        qEff[j] = qRun;
                    }
                    // Gentle moving average on qEff so width swells smoothly across confluences
                    for (int sp = 0; sp < 4; ++sp) {
                        std::vector<float> nq = qEff;
                        for (size_t j = 1; j + 1 < qEff.size(); ++j)
                            nq[j] = 0.25f * qEff[j - 1] + 0.5f * qEff[j] + 0.25f * qEff[j + 1];
                        qEff.swap(nq);
                    }
                }
                // Hydraulic geometry scaled to regional basin size so 5-20 km maps develop
                // crisp 4-7 m headwaters swelling cleanly into 30-80 m meandering trunk rivers.
                auto widthFor = [&](float qv) {
                    float qscl = qv * qToScale;
                    return std::clamp(1.5f + 2.55f * std::pow(std::max(0.f, qscl - 0.8f), 0.62f), 1.8f, maxHalf);
                };
                auto depthFor = [&](float qv) {
                    float qscl = qv * qToScale;
                    return std::clamp(1.35f + 0.88f * std::pow(std::max(0.1f, qscl), 0.44f), 1.4f, 7.2f);
                };
                float acc = 0;
                for (size_t j = 0; j < xs.size(); ++j) {
                    size_t a = j > 0 ? j - 1 : j, b = j + 1 < xs.size() ? j + 1 : j;
                    float tx = xs[b] - xs[a], tz = zs[b] - zs[a], tl = std::max(1e-3f, std::hypot(tx, tz));
                    if (j) acc += std::hypot(xs[j] - xs[j - 1], zs[j] - zs[j - 1]);
                    float slope = std::fabs(hs[a] - hs[b]) / tl;
                    float half = widthFor(qEff[j]);
                    float endFade = sstep(0.f, 45.f, acc) * sstep(0.f, 45.f, float(xs.size() - 1 - j) * (cell * 0.25f));
                    float flatW = 1.f - sstep(0.010f, 0.058f, slope);
                    float amp = std::min(half * 2.6f, 5.0f + 2.1f * half) * flatW * endFade;
                    float wl = std::clamp(60.f + 7.5f * 2.f * half, 75.f, 260.f);
                    float wave = 0.72f * gnoise(acc / wl, float(ci) * 0.37f, seed + 111)
                               + 0.28f * gnoise(acc / (wl * 0.48f), float(ci) * 0.73f + 4.1f, seed + 113);
                    float off = amp * wave;
                    float nx = xs[j] + tz / tl * off, nz = zs[j] - tx / tl * off;
                    // Damp meander if it pushes sideways into a rising hillside or cliff
                    float gOff = M.height(nx, nz);
                    float wallDamp = 1.f - sstep(4.5f, 18.f, gOff - hs[j]);
                    xs[j] += tz / tl * off * wallDamp;
                    zs[j] -= tx / tl * off * wallDamp;
                }
                // Extra smoothing passes on river centrelines to keep bends smooth & fold-free relative to width
                for (int sp = 0; sp < 4; ++sp) {
                    std::vector<float> nx = xs, nz = zs;
                    for (size_t j = 1; j + 1 < xs.size(); ++j) {
                        nx[j] = 0.25f * xs[j - 1] + 0.5f * xs[j] + 0.25f * xs[j + 1];
                        nz[j] = 0.25f * zs[j - 1] + 0.5f * zs[j] + 0.25f * zs[j + 1];
                    }
                    xs.swap(nx); zs.swap(nz);
                }
                // Re-sync ground elevation at the meandered centerline so bends never sit above or pinch into terrain
                if (kind == 0) {
                    float hRun = 1e30f;
                    for (size_t j = 0; j < xs.size(); ++j) {
                        float gh = M.height(xs[j], zs[j]);
                        float synced = std::min(hs[j], std::max(hs[j] - 3.5f, gh));
                        hRun = std::min(hRun, synced);
                        hs[j] = hRun;
                    }
                }
                // Check if river enters a lake at its end or leaves a lake at its head
                int endLake = isLake(size_t(last)) ? M.lakeId[last] : -1;
                int startLake = -1;
                {
                    int si = ch.front() % n, sk = ch.front() / n;
                    for (int q = 0; q < 8 && startLake < 0; ++q) {
                        int ai = si + DX8[q], bk = sk + DZ8[q];
                        if (ai >= 0 && bk >= 0 && ai < n && bk < n && isLake(id(ai, bk))) startLake = M.lakeId[id(ai, bk)];
                    }
                }
                for (size_t j = 0; j < xs.size(); ++j) {
                    RiverPt p;
                    p.x = xs[j]; p.z = zs[j]; p.q = qEff[j];
                    float baseHalf = kind == 0 ? widthFor(qEff[j])
                                               : std::clamp(3.f + 1.8f * std::sqrt(qn[ch[std::min(ch.size() - 1, j * ch.size() / xs.size())]]), 3.f, 14.f);
                    // Smoothly expand river mouth into a lake (estuary flare) and funnel out of a lake outlet
                    if (kind == 0 && startLake >= 0 && j < 10) {
                        float u = 1.f - float(j) / 10.f;
                        baseHalf = std::min(maxHalf * 1.35f, baseHalf * (1.f + 0.85f * u * u));
                    }
                    if (kind == 0 && endLake >= 0 && j + 12 >= xs.size()) {
                        float u = float(j + 12 - xs.size()) / 12.f;
                        baseHalf = std::min(maxHalf * 1.45f, baseHalf * (1.f + 1.05f * u * u));
                    }
                    p.half = baseHalf;
                    p.depth = kind == 0 ? depthFor(qEff[j]) : 0.5f;
                    p.level = hs[j] - (kind == 0 ? 0.35f + 0.06f * p.depth : 0.3f);
                    R.pts.push_back(p);
                }
                if (kind == 0 && startLake >= 0 && !R.pts.empty())
                    R.pts.front().level = std::min(R.pts.front().level, M.lakes[startLake].level);
                if (kind == 0 && endLake >= 0 && !R.pts.empty())
                    R.pts.back().level = M.lakes[endLake].level;
                M.rivers.push_back(std::move(R));
            }
            // fix up "into" indices: chain index -> river index (short chains were dropped)
        }
        // remap into: chains were indexed before dropping; rebuild by nearest end match
        for (auto& R : M.rivers) {
            if (R.into < 0) continue;
            R.into = -1;
            const RiverPt& e = R.pts.back();
            float best = 30.f;
            for (size_t j = 0; j < M.rivers.size(); ++j) {
                const River& O = M.rivers[j];
                if (&O == &R || O.dry != R.dry) continue;
                for (size_t q = 0; q < O.pts.size(); q += 2) {
                    float d = std::hypot(O.pts[q].x - e.x, O.pts[q].z - e.z);
                    if (d < best) { best = d; R.into = int(j); }
                }
            }
        }
        // a tributary meets the main river at its level (never below it), and every river
        // flows strictly downhill (MFD or transmission loss can make q dip slightly)
        for (auto& R : M.rivers)
            for (size_t j = 1; j < R.pts.size(); ++j)
                R.pts[j].level = std::min(R.pts[j].level, R.pts[j - 1].level - 0.001f);
        for (int pass = 0; pass < 3; ++pass)
            for (auto& R : M.rivers) {
                if (R.into < 0) continue;
                const River& O = M.rivers[R.into];
                const RiverPt& e = R.pts.back();
                float best = 1e9f, lv = e.level;
                for (const auto& p : O.pts) {
                    float d = std::hypot(p.x - e.x, p.z - e.z);
                    if (d < best) { best = d; lv = p.level; }
                }
                R.pts.back().level = lv;
                for (int j = int(R.pts.size()) - 2; j >= 0; --j) R.pts[j].level = std::max(R.pts[j].level, R.pts[j + 1].level + 0.001f);
            }
        int nr = 0;
        for (auto& R : M.rivers) nr += !R.dry;
        M.stats.rivers = nr;
    }

    // carve valleys around the channels: multi-scale by discharge (major rivers get broad
    // flat-floored valleys with gradual walls, small streams get local gullies), blended
    // smoothly into the surrounding hillsides with no sharp creases or cutoff cliffs.
    void carve() {
        if (std::getenv("WMAP_NOCARVE")) { M.wash.assign(M.h.size(), 0); return; }
        struct Seed { float x, z, level, half, depth, q, wall, flood, reach, smoothK; bool dry; };
        std::vector<Seed> seeds;
        const size_t NN = size_t(n) * n;
        std::vector<int> near(NN, -1);
        for (const River& R : M.rivers)
            for (size_t j = 0; j < R.pts.size(); ++j) {
                const RiverPt& p = R.pts[j];
                int i = int(std::lround((p.x - x0) / cell)), k = int(std::lround((p.z - z0) / cell));
                if (i < 0 || k < 0 || i >= n || k >= n) continue;
                size_t c = id(i, k);
                if (near[c] >= 0) {   // one seed per cell: the lowest (the bigger river at a confluence)
                    Seed& o = seeds[near[c]];
                    if (p.level >= o.level && !(o.dry && !R.dry)) continue;
                }
                auto w = wAt(p.x, p.z);
                float baseWall = 0.22f + 0.08f * w[Forest] + 1.25f * w[Badlands] + 0.55f * w[Alpine] + 0.42f * w[Scrub] - 0.08f * w[Steppe] - 0.1f * w[Wetland];
                baseWall = std::max(0.08f, baseWall);
                // watercourse scale: 0 = small stream, 0.5 = secondary river, 1 = major trunk river
                float sc = std::clamp((p.half - 2.f) / 26.f, 0.f, 1.f);
                float wall = baseWall * (R.dry ? 1.15f : lerpf(1.45f, 0.44f, sc));
                float flood = p.half + (R.dry ? 2.f : lerpf(2.5f, 44.f, sc * sc));
                float reach = R.dry ? flood + 50.f * S.land
                                    : std::min(520.f * S.land, flood + lerpf(36.f, 340.f, sc) * S.land / std::max(0.35f, wall));
                float smoothK = R.dry ? 2.5f : lerpf(3.f, 20.f, sc);
                Seed sd{p.x, p.z, p.level, p.half, p.depth, p.q, wall, flood, reach, smoothK, R.dry};
                if (near[c] >= 0) seeds[near[c]] = sd;
                else { near[c] = int(seeds.size()); seeds.push_back(sd); }
            }
        auto dist2 = [&](int s, int i, int k) { float dx = X(i) - seeds[s].x, dz = Z(k) - seeds[s].z; return dx * dx + dz * dz; };
        auto profile = [&](const Seed& p, float d) {
            if (d > p.reach) return 1e30f;
            float bankH = p.dry ? 0.3f : 0.85f + p.depth * 0.28f;
            float u = std::max(0.f, d - p.flood);
            float t = p.level + bankH + p.wall * u + 0.0005f * u * u;
            if (!p.dry && d < p.half + 3.0f) {
                // Deep U-shaped incised riverbed so water always sits cleanly above terrain across the full width
                float frac = std::clamp(d / std::max(1.f, p.half), 0.f, 1.f);
                float bed = p.level - p.depth * std::pow(std::max(0.f, 1.f - 0.82f * frac * frac), 0.6f);
                float bankBlend = sstep(p.half * 0.88f, p.half + 3.0f, d);
                t = std::min(t, lerpf(bed, p.level + bankH, bankBlend));
            } else if (d < p.half) {
                t = std::min(t, p.level - p.depth * 0.6f);
            }
            return t;
        };
        std::vector<float> best(NN, 1e30f);
        std::vector<int> owner(NN, -1);
        using QE = std::pair<float, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        for (int k = 0; k < n; ++k)
            for (int i = 0; i < n; ++i) {
                size_t c = id(i, k);
                if (near[c] < 0) continue;
                float t = profile(seeds[near[c]], std::sqrt(dist2(near[c], i, k)));
                if (t < best[c]) { best[c] = t; owner[c] = near[c]; pq.push({t, int(c)}); }
            }
        while (!pq.empty()) {
            auto [t, c] = pq.top();
            pq.pop();
            if (t > best[c]) continue;
            if (t >= M.h[c] + seeds[owner[c]].smoothK) continue;   // above land + shoulder: nothing beyond is carved
            int i = c % n, k = c / n, s = owner[c];
            for (int q = 0; q < 8; ++q) {
                int a = i + DX8[q], b = k + DZ8[q];
                if (a < 0 || b < 0 || a >= n || b >= n) continue;
                size_t nc = id(a, b);
                float tv = profile(seeds[s], std::sqrt(dist2(s, a, b)));
                if (tv < best[nc]) { best[nc] = tv; owner[nc] = s; pq.push({tv, int(nc)}); }
            }
        }
        // Protect natural dam rims around perched lakes so a deeper nearby river valley never breaches a lake rim
        std::vector<float> dwL(NN, 1e9f), lLvl(NN, -1e9f);
        for (size_t c = 0; c < NN; ++c)
            if (M.lakeId[c] >= 0 && !M.lakes[M.lakeId[c]].playa) { dwL[c] = 0.f; lLvl[c] = M.lakes[M.lakeId[c]].level; }
        auto relaxL = [&](size_t c, size_t nc, float stepD) {
            if (dwL[nc] + stepD < dwL[c]) { dwL[c] = dwL[nc] + stepD; lLvl[c] = lLvl[nc]; }
        };
        for (int k = 0; k < n; ++k)
            for (int i = 0; i < n; ++i) {
                size_t c = id(i, k);
                if (i > 0) relaxL(c, id(i - 1, k), cell);
                if (k > 0) relaxL(c, id(i, k - 1), cell);
                if (i > 0 && k > 0) relaxL(c, id(i - 1, k - 1), 1.414f * cell);
                if (i < n - 1 && k > 0) relaxL(c, id(i + 1, k - 1), 1.414f * cell);
            }
        for (int k = n - 1; k >= 0; --k)
            for (int i = n - 1; i >= 0; --i) {
                size_t c = id(i, k);
                if (i < n - 1) relaxL(c, id(i + 1, k), cell);
                if (k < n - 1) relaxL(c, id(i, k + 1), cell);
                if (i < n - 1 && k < n - 1) relaxL(c, id(i + 1, k + 1), 1.414f * cell);
                if (i > 0 && k < n - 1) relaxL(c, id(i - 1, k + 1), 1.414f * cell);
            }
        // apply smoothly with rounded valley shoulders and a fade-out before reach (no cliffs)
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                size_t c = id(i, k);
                if (M.lakeId[c] >= 0 || owner[c] < 0) continue;
                const Seed& sd = seeds[owner[c]];
                float d = std::sqrt(dist2(owner[c], i, k));
                if (d >= sd.reach) continue;
                float fade = 1.f - sstep(sd.reach * 0.55f, sd.reach, d);
                float carved = smin(M.h[c], best[c], sd.smoothK);
                if (d < sd.half) carved = std::min(carved, best[c]);
                // Keep a solid rim holding in any perched lake whose level sits well above this valley
                if (dwL[c] < 46.f && sd.level < lLvl[c] - 2.0f) {
                    float rimW = 1.f - sstep(18.f, 46.f, dwL[c]);
                    float rimFloor = std::min(M.h[c], lLvl[c] + 1.5f);
                    carved = lerpf(carved, std::max(carved, rimFloor), rimW);
                }
                M.h[c] = lerpf(M.h[c], carved, fade);
            }
        });
        // wash beds and their sand
        M.wash.assign(M.h.size(), 0);
        for (const River& R : M.rivers) {
            if (!R.dry) continue;
            for (const RiverPt& p : R.pts) {
                int i = int(std::lround((p.x - x0) / cell)), k = int(std::lround((p.z - z0) / cell));
                int r = int(std::ceil(p.half / cell));
                for (int dk = -r; dk <= r; ++dk)
                    for (int di = -r; di <= r; ++di) {
                        int a = i + di, b = k + dk;
                        if (a >= 0 && b >= 0 && a < n && b < n) M.wash[id(a, b)] = 1;
                    }
            }
        }
    }

    // wetlands where flat ground gathers water in a humid climate, with marsh pools
    void wetlands(std::vector<float>& wetW) {
        const size_t NN = size_t(n) * n;
        wetW.assign(NN, 0.f);
        parallelFor(n - 2, [&](int kk) {
            int k = kk + 1;
            for (int i = 1; i < n - 1; ++i) {
                size_t c = id(i, k);
                float sx = (M.h[id(i + 1, k)] - M.h[id(i - 1, k)]) / (2 * cell);
                float sz = (M.h[id(i, k + 1)] - M.h[id(i, k - 1)]) / (2 * cell);
                float slope = std::sqrt(sx * sx + sz * sz);
                float twi = std::log((area[c] * cell + 1.f) / std::max(slope, 0.0015f));
                float wv = sstep(11.5f, 14.5f, twi) * sstep(0.75f, 1.15f, ai[c]) * sstep(1.f, 4.f, M.temp[c]);
                if (ocean && (seaMask[c] || coastD[c] < 40.f)) wv = 0.f;
                wetW[c] = wv;
            }
        });
        for (int pass = 0; pass < 3; ++pass) {
            std::vector<float> s(wetW);
            parallelFor(n - 2, [&](int kk) {
                int k = kk + 1;
                for (int i = 1; i < n - 1; ++i) {
                    float a = 0;
                    for (int dk = -1; dk <= 1; ++dk) for (int di = -1; di <= 1; ++di) a += wetW[id(i + di, k + dk)];
                    s[id(i, k)] = a / 9.f;
                }
            });
            wetW.swap(s);
        }
        // marsh ground is flat: ease it towards its surroundings' mean
        std::vector<float> blur(M.h);
        parallelFor(n - 4, [&](int kk) {
            int k = kk + 2;
            for (int i = 2; i < n - 2; ++i) {
                float a = 0;
                for (int dk = -2; dk <= 2; ++dk) for (int di = -2; di <= 2; ++di) a += M.h[id(i + di, k + dk)];
                blur[id(i, k)] = a / 25.f;
            }
        });
        for (size_t c = 0; c < NN; ++c)
            if (M.lakeId[c] < 0 && M.q[c] < Q_STREAM * 0.5f) M.h[c] = lerpf(M.h[c], std::min(M.h[c], blur[c]), wetW[c] * 0.8f);
        // pools: patches of standing water in the wettest parts (never inside active rivers)
        std::vector<uint8_t> seen(NN, 0);
        int ponds = 0;
        for (int k = 2; k < n - 2; ++k)
            for (int i = 2; i < n - 2; ++i) {
                size_t c = id(i, k);
                auto isPool = [&](size_t cc) {
                    int a = int(cc % n), b = int(cc / n);
                    return wetW[cc] > 0.5f && M.lakeId[cc] < 0 && M.q[cc] < Q_STREAM * 0.5f
                        && gnoise(X(a) / 140.f, Z(b) / 140.f, seed + 121) > 0.25f - 0.4f * (wetW[cc] - 0.5f);
                };
                if (seen[c] || !isPool(c)) continue;
                std::vector<int> st{int(c)}, cells;
                seen[c] = 1;
                double hs = 0;
                while (!st.empty()) {
                    int cc = st.back();
                    st.pop_back();
                    cells.push_back(cc);
                    hs += M.h[cc];
                    int a = cc % n, b = cc / n;
                    for (int q = 0; q < 8; q += 2) {
                        int na = a + DX8[q], nb = b + DZ8[q];
                        if (na < 1 || nb < 1 || na >= n - 1 || nb >= n - 1) continue;
                        size_t nc = id(na, nb);
                        if (seen[nc] || !isPool(nc)) continue;
                        seen[nc] = 1;
                        st.push_back(int(nc));
                    }
                }
                if (cells.size() < 3 || M.lakes.size() > 30000) continue;
                Lake L;
                L.pond = true;
                L.level = float(hs / cells.size()) + 0.2f;
                double sx = 0, sz = 0;
                int lid = int(M.lakes.size()), cnt = 0;
                for (int cc : cells) {
                    M.h[cc] = std::min(M.h[cc], L.level - 0.35f);
                    M.lakeId[cc] = int16_t(lid);
                    sx += X(cc % n); sz += Z(cc / n);
                    ++cnt;
                }
                L.cx = float(sx / cnt); L.cz = float(sz / cnt);
                L.area = cnt * cell * cell;
                L.depth = 0.35f;
                L.full = true;
                M.lakes.push_back(L);
                ++ponds;
            }
        (void)ponds;
    }

    void surfaceFields(const std::vector<float>& wetW) {
        const size_t NN = size_t(n) * n;
        M.moist.assign(NN, 0.f);
        M.sand.assign(NN, 0.f);
        // distance to water (all water for riparian moisture; lakes only for dry-country sandy beaches)
        auto chamfer = [&](std::vector<float>& d) {
            for (int k = 0; k < n; ++k)
                for (int i = 0; i < n; ++i) {
                    float& v = d[id(i, k)];
                    if (i > 0) v = std::min(v, d[id(i - 1, k)] + cell);
                    if (k > 0) v = std::min(v, d[id(i, k - 1)] + cell);
                    if (i > 0 && k > 0) v = std::min(v, d[id(i - 1, k - 1)] + 1.414f * cell);
                    if (i < n - 1 && k > 0) v = std::min(v, d[id(i + 1, k - 1)] + 1.414f * cell);
                }
            for (int k = n - 1; k >= 0; --k)
                for (int i = n - 1; i >= 0; --i) {
                    float& v = d[id(i, k)];
                    if (i < n - 1) v = std::min(v, d[id(i + 1, k)] + cell);
                    if (k < n - 1) v = std::min(v, d[id(i, k + 1)] + cell);
                    if (i < n - 1 && k < n - 1) v = std::min(v, d[id(i + 1, k + 1)] + 1.414f * cell);
                    if (i > 0 && k < n - 1) v = std::min(v, d[id(i - 1, k + 1)] + 1.414f * cell);
                }
        };
        std::vector<float> dwLake(NN, 1e9f);
        for (size_t c = 0; c < NN; ++c)
            if (M.lakeId[c] >= 0 && !M.lakes[M.lakeId[c]].playa && !M.lakes[M.lakeId[c]].pond) dwLake[c] = 0;
        std::vector<float> dw = dwLake;
        for (size_t c = 0; c < NN; ++c)
            if (M.lakeId[c] >= 0 && !M.lakes[M.lakeId[c]].playa) dw[c] = 0;
        for (const River& R : M.rivers) {
            if (R.dry) continue;
            for (const RiverPt& p : R.pts) {
                int i = int(std::lround((p.x - x0) / cell)), k = int(std::lround((p.z - z0) / cell));
                if (i >= 0 && k >= 0 && i < n && k < n) dw[id(i, k)] = 0;
            }
        }
        chamfer(dwLake);
        chamfer(dw);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                size_t c = id(i, k);
                float x = X(i), z = Z(k);
                auto w = wAt(x, z);
                float base = std::clamp(0.62f * ai[c], 0.f, 1.f);
                float riparian = std::exp(-dw[c] / (60.f + 120.f * (1.f - std::min(1.f, ai[c]))));
                M.moist[c] = std::clamp(base + 0.55f * riparian * (1.f - base * 0.5f) + 0.5f * wetW[c], 0.f, 1.f);
                float s = sstep(0.05f, 0.45f, w[Dunes] + 0.2f * gnoise(x / 300.f, z / 300.f, seed + 131));
                // sand sheets: flat ground in true desert is sand even between the dune fields
                {
                    float sx = (M.h[id(std::min(i + 1, n - 1), k)] - M.h[id(std::max(i - 1, 0), k)]) / (2 * cell);
                    float sz = (M.h[id(i, std::min(k + 1, n - 1))] - M.h[id(i, std::max(k - 1, 0))]) / (2 * cell);
                    float flat = sstep(0.12f, 0.03f, std::hypot(sx, sz));
                    float desert = sstep(320.f, 160.f, M.precip[c]);
                    s = std::max(s, desert * flat * sstep(-0.3f, 0.3f, gnoise(x / 700.f, z / 700.f, seed + 132)) * 0.9f);
                }
                if (M.wash[c]) s = std::max(s, 0.85f);
                if (M.lakeId[c] >= 0 && M.lakes[M.lakeId[c]].playa) s = std::max(s, 0.6f);
                // sandy beaches strictly on actual lake shores in dry country (never wide sand strips along rivers)
                if (dwLake[c] < 14.f && ai[c] < 0.65f) s = std::max(s, 0.55f * (1.f - dwLake[c] / 14.f));
                if (ocean) {
                    // the sea floor is sand; low, gentle shores get a golden beach (18-35 m wide),
                    // steep bluffs keep their bare rock
                    float sx = (M.h[id(std::min(i + 1, n - 1), k)] - M.h[id(std::max(i - 1, 0), k)]) / (2 * cell);
                    float sz = (M.h[id(i, std::min(k + 1, n - 1))] - M.h[id(i, std::max(k - 1, 0))]) / (2 * cell);
                    float sl = std::hypot(sx, sz);
                    float cd = coastD[c];
                    float width = 18.f + 17.f * (0.5f + 0.5f * gnoise(x / 400.f, z / 400.f, seed + 133));
                    if (seaMask[c]) s = 1.f;
                    else if (cd < width + 10.f && M.h[c] < SEA_LEVEL + 4.5f)
                        s = std::max(s, (1.f - sstep(width, width + 10.f, cd)) * (1.f - sstep(0.14f, 0.22f, sl)));
                }
                M.sand[c] = s;
            }
        });
    }
};

}  // namespace

std::shared_ptr<Map> generate(const Params& p, const Progress& progress) {
    auto M = std::make_shared<Map>();
    Gen G(*M, p);
    auto t = std::chrono::steady_clock::now();
    int stage = 0;
    auto lap = [&](const char* what, float frac) {
        auto now = std::chrono::steady_clock::now();
        M->stats.ms[std::min(stage++, 9)] = std::chrono::duration<double, std::milli>(now - t).count();
        t = now;
        if (progress) progress(what, frac);
    };
    if (progress) progress("relief", 0.f);
    if (G.ocean) G.reliefIsland();
    else G.relief();
    lap("climate", 0.08f);
    G.climate();
    G.biomes(G.macro, false, nullptr);
    lap("landforms", 0.14f);
    G.landforms();
    lap("erosion", 0.3f);
    G.erode();
    G.islandFinish();
    lap("hydrology", 0.55f);
    const bool prof = std::getenv("WMAP_PROFILE") != nullptr;
    auto sub = [&, t0 = std::chrono::steady_clock::now()](const char* what) mutable {
        auto now = std::chrono::steady_clock::now();
        if (prof) std::printf("    %-10s %7.0f ms\n", what, std::chrono::duration<double, std::milli>(now - t0).count());
        t0 = now;
    };
    G.flood(); sub("flood");
    G.discharge(); sub("discharge");
    G.rivers(); sub("rivers");
    G.carve();
    sub("carve");
    if (G.ocean) G.findSea(M->h);
    std::vector<float> wetW;
    G.wetlands(wetW); sub("wetlands");
    G.biomes(M->h, true, &wetW);
    G.surfaceFields(wetW); sub("surface");
    for (const auto& L : M->lakes) { M->stats.lakes += !L.playa && !L.pond; M->stats.playas += L.playa; }
    if (G.ocean) {
        M->ocean = G.seaMask;
        M->coast.assign(size_t(M->cn) * M->cn, 0.f);
        for (int k = 0; k < M->cn; ++k)
            for (int i = 0; i < M->cn; ++i) M->coast[size_t(k) * M->cn + i] = G.coastD[G.id(std::min(i * 4, G.n - 1), std::min(k * 4, G.n - 1))];
    }
    lap("roads", 0.7f);
    G.macro.clear(); G.macro.shrink_to_fit();
    if (p.roads) buildRoads(*M, G.rng, progress);
    lap("index", 0.97f);
    M->index();
    if (p.roads) buildCycling(*M);   // segments and curated routes
    M->straits.clear(); M->straits.shrink_to_fit();
    M->straitMask.clear(); M->straitMask.shrink_to_fit();
    M->tempoWay.clear();
    lap("done", 1.f);
    return M;
}

}  // namespace wmap
