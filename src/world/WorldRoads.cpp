// Towns and the road network laid over the finished land.
#include <atomic>
#include <cstdlib>
#include <functional>
#include <cstdio>
#include <map>
#include <numeric>
#include <queue>
#include <random>
#include <set>

#include "world/WorldInternal.h"
#include "world/WorldMap.h"

namespace wmap {
using namespace detail;

namespace {

// 32 directions (~8 degrees apart): a road can traverse a steep face nearly on the contour,
// so it winds up a mountainside in hairpins instead of having to go through it
const int NB = 32;
const int MX[NB] = {1, 0, -1, 0, 1, -1, 1, -1, 2, 1, -1, -2, -2, -1, 1, 2, 3, 1, -1, -3, -3, -1, 1, 3, 3, 2, -2, -3, -3, -2, 2, 3};
const int MZ[NB] = {0, 1, 0, -1, 1, 1, -1, -1, 1, 2, 2, 1, -1, -2, -2, -1, 1, 3, 3, 1, -1, -3, -3, -1, 2, 3, 3, 2, -2, -3, -3, -2};
const int DX8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
const int DZ8[8] = {0, 1, 1, 1, 0, -1, -1, -1};
constexpr float HW = 3.6f;   // road half width (matches Course::roadHalfWidth)

struct RoadProfile {
    float gs, gmax, gc;        // soft grade, router max grade, final profile grade cap
    float turnW, hairpinW;     // bend and hairpin penalties
    float climbW;              // per-metre climb cost
    float bridgeBase, bridgePerM;
    float biomeMul;            // rough-biome penalty scale
    float scenicW;             // cost discount along scenic corridors (0..0.25)
};
// Stage A: the flat coastal / basin tempo road (a primary road routed for flatness above all)
static const RoadProfile PROF_FLAT = {0.015f, 0.032f, 0.035f, 40.f, 400.f, 35.f, 120.f, 12.f, 1.00f, 0.00f};
static const RoadProfile PROF[ROAD_CLASSES] = {
    // Primary: direct, manageable grades, smooth curves, prefers bridges
    {0.050f, 0.088f, 0.105f, 95.f, 280.f, 5.5f, 120.f, 12.f, 1.00f, 0.00f},
    // Secondary: balanced cycling road connecting villages, passes, crossings
    {0.068f, 0.112f, 0.130f, 65.f, 190.f, 3.8f, 155.f, 14.f, 0.85f, 0.04f},
    // Lane: country lane to hamlets & lakeshore landmarks
    {0.082f, 0.132f, 0.148f, 45.f, 130.f, 2.8f, 240.f, 18.f, 0.65f, 0.08f},
    // Gravel: rugged trails to viewpoints, passes & remote landmarks
    {0.095f, 0.148f, 0.155f, 32.f, 95.f,  2.0f, 340.f, 22.f, 0.40f, 0.10f},
};

// Regional naming (Endless Watopia): names that sound like their landscape. Styles: 0 temperate
// (English / Celtic), 1 warm coast (Mediterranean / Iberian), 2 alpine (Franco-Alpine / Germanic),
// 3 desert (south-western Spanish / English).
int nameStyle(const Map& M, float x, float z) {
    float w[BIOMES];
    M.biomeAt(x, z, w);
    float t = 10.f;
    {
        int i = std::clamp(int(std::lround((x - M.x0) / M.cell)), 0, M.n - 1), k = std::clamp(int(std::lround((z - M.z0) / M.cell)), 0, M.n - 1);
        if (!M.temp.empty()) t = M.temp[size_t(k) * M.n + i];
    }
    float alpine = w[Alpine] + w[Boreal];
    float desert = w[Badlands] + w[Dunes] + 0.6f * w[Steppe];
    bool coast = M.hasOcean && M.coastDistance(x, z) < 900.f;
    if (alpine > 0.45f || t < 3.f) return 2;
    if (desert > 0.45f) return 3;
    if ((coast && t > 11.f) || w[Scrub] + w[Savanna] > 0.5f) return 1;
    return 0;
}
std::string placeNameStyled(std::mt19937& r, int rank, int style) {
    auto pick = [&](const std::vector<const char*>& v) { return std::string(v[r() % v.size()]); };
    switch (style) {
        case 1: {
            static const std::vector<const char*> A = {"Porto", "Punta", "Cala", "Santa", "Villa", "Costa", "Marina", "Baia", "Cabo", "Sant"};
            static const std::vector<const char*> B = {"Sol", "Brava", "Azul", "Dorada", "Bella", "Rocca", "Verde", "Mar", "Luna", "Coral", "Serena", "Blanca"};
            static const std::vector<const char*> C = {"Coral Cove", "Sunset Bay", "Driftwood Bay", "Saltpans", "Shell Beach", "Palm Harbour"};
            if (r() % 5 == 0) return pick(C);
            return pick(A) + " " + pick(B);
        }
        case 2: {
            static const std::vector<const char*> A = {"Col de", "Alpe", "Mont", "Val", "Sankt", "Ober", "Pra", "Combe"};
            static const std::vector<const char*> B = {"Roche", "Verde", "Blanc", "Soleil", "Moritz", "Lune", "Neige", "Clair", "Fleur", "Sapin"};
            static const std::vector<const char*> C = {"Weissgrat", "Schneeberg", "Larchwald", "Hochmatt", "Grünalp", "Steinach"};
            if (r() % 4 == 0) return pick(C);
            return pick(A) + " " + pick(B);
        }
        case 3: {
            static const std::vector<const char*> A = {"Red", "Sunstone", "Dry", "Copper", "Painted", "Dust", "Sand", "Sage", "Coyote", "Mesa"};
            static const std::vector<const char*> B = {" Mesa", " Flat", " Wells", " Springs", " Butte", " Gulch", " Wash", " Creek"};
            static const std::vector<const char*> C = {"Arroyo Seco", "Agua Fria", "Piedra Roja", "Los Olivos", "Tres Palos", "San Lorenzo"};
            if (r() % 3 == 0) return pick(C);
            return pick(A) + pick(B);
        }
        default: break;
    }
    return std::string();
}
std::string placeName(std::mt19937& r, int rank) {
    static const char* A[] = {"Ash", "Bram", "Cal", "Dun", "Eld", "Fen", "Gil", "Hart", "Ivy", "Kel", "Lang", "Mar", "Nor", "Oak", "Pen",
                              "Quar", "Rook", "Sand", "Thorn", "Ul", "Ven", "Wes", "Yar", "Brack", "Cold", "Red", "Stone", "High", "Elm", "Wolf"};
    static const char* B[] = {"ford", "by", "ton", "ley", "wick", "stead", "bridge", "mere", "dale", "thorpe", "holm", "field", "combe",
                              "well", "burn", "haven", "moor", "cross", "gate", "worth"};
    std::string s = std::string(A[r() % (sizeof(A) / sizeof(*A))]) + B[r() % (sizeof(B) / sizeof(*B))];
    if (rank == 2 && r() % 4 == 0) s = "Great " + s;
    return s;
}

std::string poiName(std::mt19937& r, NodeType type, int subtype = 0) {
    static const char* P[] = {"Alder", "Black", "Cairn", "Crow", "Deer", "Eagle", "Fern", "Gorse", "Hawk", "Heather",
                              "Iron", "Kestrel", "Lark", "Moss", "Pine", "Raven", "Rowan", "Silver", "Slate", "Stag", "Windy", "Wren"};
    const char* pre = P[r() % (sizeof(P) / sizeof(*P))];
    switch (type) {
        case NodeHamlet: {
            static const char* S[] = {" Croft", " End", " Green", " Farm", " Fold", " Stead", " Cot"};
            return std::string(pre) + S[r() % (sizeof(S) / sizeof(*S))];
        }
        case NodePass: {
            if (subtype == 2) {   // alpine country
                static const char* A[] = {"Col de ", "Col du ", "Passo ", "Joch "};
                static const char* B[] = {"Roche", "Lune", "Vent", "Neige", "Sapin", "Fer", "Loup", "Aigle"};
                return std::string(A[r() % 4]) + B[r() % 8];
            }
            static const char* S[] = {" Pass", " Col", " Saddle", " Gap", " Notch"};
            return std::string(pre) + S[r() % (sizeof(S) / sizeof(*S))];
        }
        case NodeViewpoint: {
            static const char* S[] = {" Overlook", " Crag", " Point", " Tor", " Crest", " Lookout"};
            return std::string(pre) + S[r() % (sizeof(S) / sizeof(*S))];
        }
        case NodeCrossing: {
            static const char* S[] = {" Bridge", " Ford", " Crossing", " Weir"};
            return std::string(pre) + S[r() % (sizeof(S) / sizeof(*S))];
        }
        case NodeLandmark: {
            if (subtype == 0) {
                static const char* S[] = {" Cove", " Mere", " Waters", " Landing", " Tarn"};
                return std::string(pre) + S[r() % (sizeof(S) / sizeof(*S))];
            }
            if (subtype == 1) {
                static const char* S[] = {" Falls", " Gorge", " Cascades", " Rapids"};
                return std::string(pre) + S[r() % (sizeof(S) / sizeof(*S))];
            }
            static const char* S[] = {" Abbey", " Ruin", " Stones", " Tower", " Cairn"};
            return std::string(pre) + S[r() % (sizeof(S) / sizeof(*S))];
        }
        default: return pre;
    }
}

// Bowyer-Watson 2D Delaunay triangulation returning unique edges (a < b)
std::vector<std::pair<int, int>> delaunayEdges(const std::vector<std::pair<float, float>>& pts) {
    const int N = int(pts.size());
    if (N < 2) return {};
    if (N == 2) return {{0, 1}};
    double minX = 1e30, maxX = -1e30, minZ = 1e30, maxZ = -1e30;
    for (auto [x, z] : pts) {
        minX = std::min(minX, double(x)); maxX = std::max(maxX, double(x));
        minZ = std::min(minZ, double(z)); maxZ = std::max(maxZ, double(z));
    }
    double dmax = std::max(1.0, std::max(maxX - minX, maxZ - minZ));
    double midX = 0.5 * (minX + maxX), midZ = 0.5 * (minZ + maxZ);
    std::vector<std::pair<double, double>> P;
    P.reserve(N + 3);
    for (auto [x, z] : pts) P.push_back({x, z});
    // super-triangle
    P.push_back({midX - 20.0 * dmax, midZ - dmax});
    P.push_back({midX, midZ + 20.0 * dmax});
    P.push_back({midX + 20.0 * dmax, midZ - dmax});
    struct Tri { int a, b, c; };
    std::vector<Tri> tris{{N, N + 1, N + 2}};
    auto inCircum = [&](const Tri& t, double px, double pz) {
        double ax = P[t.a].first, az = P[t.a].second;
        double bx = P[t.b].first, bz = P[t.b].second;
        double cx = P[t.c].first, cz = P[t.c].second;
        double d = 2.0 * (ax * (bz - cz) + bx * (cz - az) + cx * (az - bz));
        if (std::fabs(d) < 1e-12) return false;
        double a2 = ax * ax + az * az, b2 = bx * bx + bz * bz, c2 = cx * cx + cz * cz;
        double ux = (a2 * (bz - cz) + b2 * (cz - az) + c2 * (az - bz)) / d;
        double uz = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
        double r2 = (ax - ux) * (ax - ux) + (az - uz) * (az - uz);
        double d2 = (px - ux) * (px - ux) + (pz - uz) * (pz - uz);
        return d2 <= r2 + 1e-6;
    };
    for (int i = 0; i < N; ++i) {
        double px = P[i].first, pz = P[i].second;
        std::vector<Tri> bad, keep;
        for (const Tri& t : tris) {
            if (inCircum(t, px, pz)) bad.push_back(t);
            else keep.push_back(t);
        }
        std::map<std::pair<int, int>, int> edgeCnt;
        auto addE = [&](int u, int v) {
            if (u > v) std::swap(u, v);
            edgeCnt[{u, v}]++;
        };
        for (const Tri& t : bad) { addE(t.a, t.b); addE(t.b, t.c); addE(t.c, t.a); }
        for (const auto& [e, cnt] : edgeCnt)
            if (cnt == 1) keep.push_back({e.first, e.second, i});
        tris.swap(keep);
    }
    std::set<std::pair<int, int>> out;
    for (const Tri& t : tris) {
        if (t.a >= N || t.b >= N || t.c >= N) continue;
        int v[3] = {t.a, t.b, t.c};
        for (int q = 0; q < 3; ++q) {
            int a = v[q], b = v[(q + 1) % 3];
            if (a > b) std::swap(a, b);
            out.insert({a, b});
        }
    }
    return {out.begin(), out.end()};
}

struct Router {
    Map& M;
    int n;
    float cell;
    std::vector<float> hs;          // smoothed ground for grades
    std::vector<uint8_t> lake;      // impassable water
    std::vector<float> riverW;      // channel width under the cell (0 = none)
    std::vector<float> rdx, rdz;    // river direction
    std::vector<float> biomeCost;   // dunes, marsh, ...
    std::vector<float> scenic;      // scenic appeal 0..1 (rivers, lakeshores, ridges)
    std::vector<int> roadOf;        // cell -> road id
    std::vector<uint8_t> sea;       // open sea (impassable unless in a strait)
    std::vector<uint8_t> strait;    // a shallow sound a road may bridge
    std::vector<float> coastD;      // + inland / - offshore (m); 1e4 on landlocked worlds
    std::vector<float> slopeG;      // local slope of the smoothed ground
    explicit Router(Map& m) : M(m), n(m.n), cell(m.cell) {}
    size_t id(int i, int k) const { return size_t(k) * n + i; }
    float X(int i) const { return M.x0 + i * cell; }
    float Z(int k) const { return M.z0 + k * cell; }

    void prepare() {
        const size_t NN = size_t(n) * n;
        hs = M.h;
        const int blurPasses = std::max(2, int(std::lround(40.f / cell)));
        for (int pass = 0; pass < blurPasses; ++pass) {
            std::vector<float> s(hs);
            parallelFor(n - 2, [&](int kk) {
                int k = kk + 1;
                for (int i = 1; i < n - 1; ++i) {
                    float a = 0;
                    for (int dk = -1; dk <= 1; ++dk) for (int di = -1; di <= 1; ++di) a += hs[id(i + di, k + dk)];
                    s[id(i, k)] = a / 9.f;
                }
            });
            hs.swap(s);
        }
        lake.assign(NN, 0);
        for (size_t c = 0; c < NN; ++c)
            if (M.lakeId[c] >= 0 && !M.lakes[M.lakeId[c]].playa) lake[c] = 1;
        sea.assign(NN, 0);
        strait.assign(NN, 0);
        coastD.assign(NN, 1e4f);
        if (M.hasOcean && M.ocean.size() == NN) {
            for (size_t c = 0; c < NN; ++c) sea[c] = M.ocean[c];
            // fine signed coast distance
            std::vector<float> dIn(NN, 1e9f), dOut(NN, 1e9f);
            for (size_t c = 0; c < NN; ++c) (sea[c] ? dIn : dOut)[c] = 0.f;
            auto cham = [&](std::vector<float>& d) {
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
            cham(dIn);
            cham(dOut);
            for (size_t c = 0; c < NN; ++c) coastD[c] = sea[c] ? -dOut[c] : dIn[c];
            if (M.straitMask.size() == NN)
                for (size_t c = 0; c < NN; ++c) strait[c] = sea[c] && M.straitMask[c] && M.h[c] > M.seaLevel - 3.5f;
            for (size_t c = 0; c < NN; ++c) if (sea[c] && !strait[c]) lake[c] = 1;
        }
        riverW.assign(NN, 0.f);
        rdx.assign(NN, 0.f);
        rdz.assign(NN, 0.f);
        for (const River& R : M.rivers) {
            if (R.dry) continue;
            for (size_t j = 0; j + 1 < R.pts.size(); ++j) {
                const RiverPt& p = R.pts[j];
                const RiverPt& q = R.pts[j + 1];
                float w = 2 * p.half;
                if (w < 1.2f) continue;
                int r = std::max(0, int(std::ceil((p.half + 2.f) / cell)));
                int ci = int(std::lround((p.x - M.x0) / cell)), ck = int(std::lround((p.z - M.z0) / cell));
                float tx = q.x - p.x, tz = q.z - p.z, tl = std::max(1e-3f, std::hypot(tx, tz));
                for (int dk = -r; dk <= r; ++dk)
                    for (int di = -r; di <= r; ++di) {
                        int a = ci + di, b = ck + dk;
                        if (a < 0 || b < 0 || a >= n || b >= n) continue;
                        if (std::hypot(X(a) - p.x, Z(b) - p.z) > p.half + 0.75f * cell) continue;
                        size_t c = id(a, b);
                        if (w > riverW[c]) { riverW[c] = w; rdx[c] = tx / tl; rdz[c] = tz / tl; }
                    }
            }
        }
        // the sounds: crossed square, like a wide river (the bridge across is short and straight)
        // estuaries: where a river's mouth has become sea, it is still crossed like the river
        for (size_t c = 0; c < NN; ++c)
            if (sea[c] && !strait[c] && riverW[c] > 0.f && coastD[c] > -80.f) lake[c] = 0;
        for (size_t c = 0; c < NN; ++c) {   // (the channel's direction: the nearest sound's)
            if (!strait[c]) continue;
            float bd = 1e30f;
            for (const Map::Strait& st : M.straits) {
                float t;
                float d = segDist(X(int(c % n)), Z(int(c / n)), st.ax, st.az, st.bx, st.bz, t);
                if (d >= bd) continue;
                bd = d;
                float dx = st.bx - st.ax, dz = st.bz - st.az, dl = std::max(1.f, std::hypot(dx, dz));
                riverW[c] = 100.f; rdx[c] = dx / dl; rdz[c] = dz / dl;
            }
        }
        for (size_t c = 0; c < NN; ++c) if (strait[c] && riverW[c] <= 0.f) { strait[c] = 0; lake[c] = 1; }
        biomeCost.assign(NN, 1.f);
        scenic.assign(NN, 0.f);
        slopeG.assign(NN, 0.f);
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i)
                slopeG[id(i, k)] = std::hypot(hs[id(std::min(n - 1, i + 1), k)] - hs[id(std::max(0, i - 1), k)],
                                              hs[id(i, std::min(n - 1, k + 1))] - hs[id(i, std::max(0, k - 1))]) / (2.f * cell);
        });
        // distance to water (lakes or significant rivers) for scenic corridors
        std::vector<float> dwScenic(NN, 1e9f);
        for (size_t c = 0; c < NN; ++c)
            if (lake[c] || riverW[c] > 2.f) dwScenic[c] = 0.f;
        for (int k = 0; k < n; ++k)
            for (int i = 0; i < n; ++i) {
                float& v = dwScenic[id(i, k)];
                if (i > 0) v = std::min(v, dwScenic[id(i - 1, k)] + cell);
                if (k > 0) v = std::min(v, dwScenic[id(i, k - 1)] + cell);
            }
        for (int k = n - 1; k >= 0; --k)
            for (int i = n - 1; i >= 0; --i) {
                float& v = dwScenic[id(i, k)];
                if (i < n - 1) v = std::min(v, dwScenic[id(i + 1, k)] + cell);
                if (k < n - 1) v = std::min(v, dwScenic[id(i, k + 1)] + cell);
            }
        parallelFor(n, [&](int k) {
            for (int i = 0; i < n; ++i) {
                size_t c = id(i, k);
                float w[BIOMES];
                M.biomeAt(X(i), Z(k), w);
                biomeCost[c] = 1.f + 3.5f * w[Dunes] + 2.5f * w[Wetland] + 0.4f * w[Badlands] + (M.wash[c] ? 0.6f : 0.f);
                // the beach and the storm line: roads keep 1.8 m and more above the sea
                if (M.hasOcean && !sea[c] && M.h[c] < M.seaLevel + 1.8f) biomeCost[c] += 6.f;
                float nearWater = std::exp(-((dwScenic[c] - 55.f) * (dwScenic[c] - 55.f)) / (2.f * 90.f * 90.f)) * sstep(12.f, 35.f, dwScenic[c]);
                float alpineForest = 0.35f * w[Forest] + 0.45f * w[Alpine] + 0.25f * w[Meadow];
                scenic[c] = std::clamp(0.65f * nearWater + alpineForest, 0.f, 1.f);
            }
        });
        roadOf.assign(NN, -1);
    }

    // A* between two cells; returns cells (start..end) or empty
    // mode 0: the class's own profile; mode 1: the flat coastal tempo road (stage A)
    std::vector<int> route(int s, int t, int cls, float relax = 1.f, const std::vector<uint8_t>* avoid = nullptr, float reuseFac = 0.3f, int mode = 0) {
        const RoadProfile& P = mode == 1 ? PROF_FLAT : PROF[std::clamp(cls, 0, ROAD_CLASSES - 1)];
        const float gs = P.gs, gmax = P.gmax;   // (slack under the profile caps for the land's steps)
        int si = s % n, sk = s / n, ti = t % n, tk = t / n;
        float dist = std::hypot(float(si - ti), float(sk - tk));
        // room to wind up and down: big climbs need a longer road than the straight line
        float dh = std::fabs(hs[s] - hs[t]);
        int margin = int(std::max({70.f, dist * 0.55f, dh / std::max(0.06f, gmax) / cell * 0.35f}) * relax);
        int i0 = std::max(1, std::min(si, ti) - margin), i1 = std::min(n - 2, std::max(si, ti) + margin);
        int k0 = std::max(1, std::min(sk, tk) - margin), k1 = std::min(n - 2, std::max(sk, tk) + margin);
        int W = i1 - i0 + 1, H = k1 - k0 + 1;
        auto L = [&](int i, int k) { return (k - k0) * W + (i - i0); };
        std::vector<float> g(size_t(W) * H, 1e30f);
        std::vector<int> par(size_t(W) * H, -1);
        std::vector<int8_t> pdir(size_t(W) * H, -1);
        std::vector<uint8_t> closed(size_t(W) * H, 0);
        std::vector<float> leg(size_t(W) * H, 1e4f);   // straight distance since the last real turn
        using QE = std::pair<float, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        g[L(si, sk)] = 0;
        pq.push({0, L(si, sk)});
        const float tx = X(ti), tz = Z(tk);
        float dl[NB];
        for (int d = 0; d < NB; ++d) dl[d] = std::hypot(float(MX[d]), float(MZ[d]));
        bool found = false;
        while (!pq.empty()) {
            auto [f, l] = pq.top();
            pq.pop();
            if (closed[l]) continue;
            closed[l] = 1;
            int i = l % W + i0, k = l / W + k0;
            if (i == ti && k == tk) { found = true; break; }
            size_t c = id(i, k);
            int pd = pdir[l];
            for (int d = 0; d < NB; ++d) {
                int a = i + MX[d], b = k + MZ[d];
                if (a < i0 || b < k0 || a > i1 || b > k1) continue;
                int nl = L(a, b);
                if (closed[nl]) continue;
                size_t nc = id(a, b);
                if (lake[nc]) continue;
                if (avoid && (*avoid)[nc]) continue;
                // cells a long move passes over
                size_t mids[3];
                int nm = 0;
                bool blocked = false;
                {
                    int st = std::max(std::abs(MX[d]), std::abs(MZ[d]));
                    for (int q = 1; q < st; ++q) {
                        int mi = i + int(std::lround(float(MX[d] * q) / st)), mk = k + int(std::lround(float(MZ[d] * q) / st));
                        size_t mc = id(mi, mk);
                        if (mc == c || mc == nc) continue;
                        if (lake[mc]) blocked = true;
                        mids[nm++] = mc;
                    }
                }
                if (blocked) continue;
                float len = dl[d] * cell;
                // grade on the real ground (a smoothed grid would hide mesa cliffs and canyon walls),
                // the larger of the step itself and the smoothed trend
                float gr = std::max(std::fabs(M.h[nc] - M.h[c]), std::fabs(hs[nc] - hs[c])) / len;
                if (nm) {   // (and no hidden step along a long move)
                    float seg = len / float(nm + 1);
                    size_t prev = c;
                    for (int q = 0; q <= nm; ++q) {
                        size_t cur = q < nm ? mids[q] : nc;
                        gr = std::max(gr, 0.7f * std::fabs(M.h[cur] - M.h[prev]) / seg);
                        prev = cur;
                    }
                }
                // steeper than a road can ride: it has to go through (a cutting, then a tunnel),
                // which costs heavily - so the router prefers to snake up hillsides in clean
                // switchbacks, only tunneling through a ridge when going round is much longer
                float fac = 1.f + 1.4f * (std::min(gr, gmax) / gs) * (std::min(gr, gmax) / gs);
                if (gr > gmax) fac += 120.f + 85.f * std::min(gr - gmax, 0.5f);
                float bc = 1.f + P.biomeMul * (0.5f * (biomeCost[c] + biomeCost[nc]) - 1.f);
                fac *= bc * (1.f - P.scenicW * scenic[nc]);
                if (mode == 1) {   // the coastal plain: low ground, 2-18 m up, gentle
                    float hh = M.h[nc];
                    fac *= hh < 2.f ? 2.5f : (hh <= 18.f ? 0.8f : 1.f + 0.03f * (hh - 18.f));
                    fac *= 1.f + 6.f * std::max(0.f, slopeG[nc] - 0.05f);
                }
                bool reuse = roadOf[nc] >= 0 && roadOf[c] >= 0;
                if (reuse) fac *= reuseFac;
                float cost = len * fac;
                // bridges: short and square to the current (supports multi-span bridges over wide trunk rivers)
                float rw = riverW[nc];
                for (int q = 0; q < nm; ++q) rw = std::max(rw, riverW[mids[q]]);
                if (rw > 0 && !reuse && riverW[c] <= 0) {
                    if (rw > 105.f) continue;
                    size_t rc = nc;
                    for (int q = 0; q < nm; ++q) if (riverW[mids[q]] > 0) { rc = mids[q]; break; }
                    float mxn = MX[d] / dl[d], mzn = MZ[d] / dl[d];
                    float along = std::fabs(mxn * rdx[rc] + mzn * rdz[rc]);
                    cost += P.bridgeBase + P.bridgePerM * std::min(rw, 26.f) + 600.f * along * along;
                }
                if (riverW[c] > 0 && riverW[nc] > 0 && !reuse) {
                    // Allow stepping straight across multi-cell-wide trunk rivers, but forbid running lengthwise along a river
                    float mxn = MX[d] / dl[d], mzn = MZ[d] / dl[d];
                    float along = std::fabs(mxn * rdx[nc] + mzn * rdz[nc]);
                    cost += 28.f + 450.f * along * along;
                }
                // every metre climbed costs (engineers and cyclists both go round when they can)
                cost += std::min(std::fabs(M.h[nc] - M.h[c]), gmax * len) * P.climbW;
                if (pd >= 0) {
                    float dot = (MX[d] * MX[pd] + MZ[d] * MZ[pd]) / (dl[d] * dl[pd]);
                    float ang = std::acos(std::clamp(dot, -1.f, 1.f));
                    // Local terrain steepness: keep roads straight & sweeping on flat ground,
                    // allow tight switchbacks only when actually climbing/descending a hillside!
                    float hillSlope = std::hypot(
                        hs[id(std::min(n - 1, a + 1), b)] - hs[id(std::max(0, a - 1), b)],
                        hs[id(a, std::min(n - 1, b + 1))] - hs[id(a, std::max(0, b - 1))]) / (2.f * cell);
                    float flatMul = hillSlope < 0.055f ? 3.2f : (hillSlope < 0.09f ? 1.6f : 0.85f);
                    cost += ang * ang * P.turnW * flatMul;
                    // no turn sharper than ~100 degrees; hairpins ONLY on hillsides with a straight leg
                    if (ang > 1.75f) continue;
                    if (ang > 1.15f) {
                        if (leg[l] < 75.f) continue;               // clean straight switchback legs
                        cost += hillSlope < 0.055f ? P.hairpinW * 4.f : P.hairpinW;
                    }
                }
                float ng = g[l] + cost;
                if (ng < g[nl]) {
                    g[nl] = ng;
                    par[nl] = l;
                    pdir[nl] = int8_t(d);
                    {
                        float ang = 0;
                        if (pd >= 0) ang = std::acos(std::clamp((MX[d] * MX[pd] + MZ[d] * MZ[pd]) / (dl[d] * dl[pd]), -1.f, 1.f));
                        leg[nl] = ang > 0.5f ? len : leg[l] + len;
                    }
                    float h = 0.72f * std::hypot(X(a) - tx, Z(b) - tz);
                    pq.push({ng + h, nl});
                }
            }
        }
        if (!found) return {};
        std::vector<int> path;
        for (int l = L(ti, tk); l >= 0; l = par[l]) path.push_back(int(id(l % W + i0, l / W + k0)));
        std::reverse(path.begin(), path.end());
        return path;
    }
    void mark(const std::vector<int>& path, int road) {
        for (size_t j = 0; j + 1 < path.size(); ++j) {
            int a = path[j], b = path[j + 1];
            int ai = a % n, ak = a / n, bi = b % n, bk = b / n;
            int steps = std::max(std::abs(bi - ai), std::abs(bk - ak)) * 2;
            for (int s = 0; s <= steps; ++s) {
                int i = int(std::lround(ai + (bi - ai) * float(s) / steps)), k = int(std::lround(ak + (bk - ak) * float(s) / steps));
                // the road and ~20 m either side: a later route that comes this close joins it
                const int mr = std::max(1, int(std::lround(20.f / cell)));
                for (int dk = -mr; dk <= mr; ++dk)
                    for (int di = -mr; di <= mr; ++di) {
                        int a2 = i + di, b2 = k + dk;
                        if (a2 < 0 || b2 < 0 || a2 >= n || b2 >= n) continue;
                        size_t c = id(a2, b2);
                        if (roadOf[c] < 0) roadOf[c] = road;
                    }
            }
        }
    }
};

struct Proto {                     // a road before the network is split at its junctions
    std::vector<RoadPt> pts;
    int cls = 1;
    uint8_t flags = 0;             // RoadFlag bits, inherited by every road it is split into
    int joinA = -1, joinB = -1;    // road it branches from at each end
    int townA = -1, townB = -1;
};

void chaikin(std::vector<RoadPt>& p, int iters) {
    for (int it = 0; it < iters; ++it) {
        if (p.size() < 3) return;
        std::vector<RoadPt> o;
        o.push_back(p.front());
        for (size_t j = 0; j + 1 < p.size(); ++j) {
            const RoadPt& a = p[j];
            const RoadPt& b = p[j + 1];
            o.push_back({lerpf(a.x, b.x, 0.25f), lerpf(a.z, b.z, 0.25f), lerpf(a.y, b.y, 0.25f), a.kind, a.cls, a.surface});
            o.push_back({lerpf(a.x, b.x, 0.75f), lerpf(a.z, b.z, 0.75f), lerpf(a.y, b.y, 0.75f), b.kind, b.cls, b.surface});
        }
        o.push_back(p.back());
        p.swap(o);
    }
}
std::vector<RoadPt> resample(const std::vector<RoadPt>& p, float step) {
    std::vector<RoadPt> o;
    if (p.size() < 2) return p;
    std::vector<float> acc(p.size(), 0.f);
    for (size_t j = 1; j < p.size(); ++j) acc[j] = acc[j - 1] + std::hypot(p[j].x - p[j - 1].x, p[j].z - p[j - 1].z);
    int N = std::max(1, int(std::lround(acc.back() / step)));
    size_t j = 0;
    for (int s = 0; s <= N; ++s) {
        float t = acc.back() * s / N;
        while (j + 2 < p.size() && acc[j + 1] < t) ++j;
        float f = (t - acc[j]) / std::max(1e-6f, acc[j + 1] - acc[j]);
        f = std::clamp(f, 0.f, 1.f);
        o.push_back({lerpf(p[j].x, p[j + 1].x, f), lerpf(p[j].z, p[j + 1].z, f), lerpf(p[j].y, p[j + 1].y, f),
                     f < 0.5f ? p[j].kind : p[j + 1].kind, f < 0.5f ? p[j].cls : p[j + 1].cls, f < 0.5f ? p[j].surface : p[j + 1].surface});
    }
    return o;
}
// Enforce a width-safe minimum turning radius along a road centerline (endpoints pinned),
// followed by a centripetal Catmull-Rom spline pass so corners never fold/overlap their ribbon.
void enforceMinRadius(std::vector<RoadPt>& p, float minR, const std::function<bool(float, float)>& ok = nullptr) {
    if (p.size() < 4 || minR <= 1.f) return;
    // the radius is judged over 5, 10 and 15 m chords (a 5 m chord alone can't see a 35 m curve),
    // and each too-tight point eases towards its neighbours' midpoint; the two end points stay
    // (junction approach angles are kept), so the curvature spreads along the bend
    const int passes = minR > 30.f ? 140 : 110;
    for (int pass = 0; pass < passes; ++pass) {
        bool any = false;
        std::vector<RoadPt> nxt = p;
        const size_t N = p.size();
        for (size_t i = 2; i + 2 < N; ++i) {
            float Rmin = 1e6f;
            float dotMin = 1.f;
            for (size_t k = 1; k <= 3; ++k) {
                if (i < k || i + k >= N) break;
                float v1x = p[i].x - p[i - k].x, v1z = p[i].z - p[i - k].z;
                float v2x = p[i + k].x - p[i].x, v2z = p[i + k].z - p[i].z;
                float cx = p[i + k].x - p[i - k].x, cz = p[i + k].z - p[i - k].z;
                float l1 = std::hypot(v1x, v1z), l2 = std::hypot(v2x, v2z), lc = std::hypot(cx, cz);
                if (l1 < 0.25f || l2 < 0.25f) continue;
                float cross = std::fabs(v1x * v2z - v1z * v2x);
                dotMin = std::min(dotMin, (v1x * v2x + v1z * v2z) / (l1 * l2));
                Rmin = std::min(Rmin, cross > 1e-4f ? (l1 * l2 * lc) / (2.f * cross) : 1e6f);
            }
            if (Rmin < minR * 0.985f || dotMin < 0.15f) {
                float w = std::clamp(0.5f * (1.f - Rmin / minR) + (dotMin < 0.15f ? 0.35f : 0.f), 0.1f, 0.5f);
                float mx = 0.5f * (p[i - 1].x + p[i + 1].x);
                float mz = 0.5f * (p[i - 1].z + p[i + 1].z);
                float nx = lerpf(p[i].x, mx, w), nz = lerpf(p[i].z, mz, w);
                if (!ok || ok(nx, nz)) {
                    nxt[i].x = nx;
                    nxt[i].z = nz;
                    any = true;
                }
            }
        }
        p.swap(nxt);
        if (pass % 10 == 9) p = resample(p, 5.f);
        if (!any) break;
    }
    p = resample(p, 5.f);
    // Light Catmull-Rom spline interpolation at midpoints, then resample back to uniform spacing
    if (p.size() >= 4) {
        std::vector<RoadPt> sp;
        sp.reserve(p.size() * 2);
        sp.push_back(p.front());
        for (size_t i = 0; i + 1 < p.size(); ++i) {
            const RoadPt& p0 = p[i > 0 ? i - 1 : 0];
            const RoadPt& p1 = p[i];
            const RoadPt& p2 = p[i + 1];
            const RoadPt& p3 = p[i + 2 < p.size() ? i + 2 : p.size() - 1];
            // t = 0.5 Catmull-Rom midpoint: (-p0 + 9*p1 + 9*p2 - p3) / 16
            float mx = (-p0.x + 9.f * p1.x + 9.f * p2.x - p3.x) * 0.0625f;
            float mz = (-p0.z + 9.f * p1.z + 9.f * p2.z - p3.z) * 0.0625f;
            float my = 0.5f * (p1.y + p2.y);
            if (!ok || ok(mx, mz))
                sp.push_back({mx, mz, my, p1.kind, p1.cls, p1.surface});
            sp.push_back(p2);
        }
        p = resample(sp, 5.f);
    }
}
// cycling-grade minimum centreline radius: 35 m on fast primary / coastal roads, 22 m on
// climbs and lanes (hairpins), a little less on gravel tracks
float minRadiusFor(int cls, uint8_t flags) {
    if (flags & RoadClimb) return 22.f;
    if (flags & RoadSummitLoop) return 22.f;
    if (cls == RoadPrimary || (flags & RoadCoastal)) return 35.f;
    if (cls == RoadSecondary) return 26.f;
    if (cls == RoadLane) return 22.f;
    return 18.f;
}
float polyLen(const std::vector<RoadPt>& p) {
    float L = 0;
    for (size_t j = 1; j < p.size(); ++j) L += std::hypot(p[j].x - p[j - 1].x, p[j].z - p[j - 1].z);
    return L;
}
// nearest point on a polyline: segment index and parameter
float nearestOn(const std::vector<RoadPt>& p, float x, float z, size_t& seg, float& t) {
    float best = 1e30f;
    seg = 0; t = 0;
    for (size_t j = 0; j + 1 < p.size(); ++j) {
        float tt;
        float d = segDist(x, z, p[j].x, p[j].z, p[j + 1].x, p[j + 1].z, tt);
        if (d < best) { best = d; seg = j; t = tt; }
    }
    return best;
}

// ==================================================================== stage B: the hero climb
// A civil-engineered switchback ascent: heading-aware A* over (lattice node, heading) on a
// ~20 m lattice inside the mountain's box. Grades cost least at 6-8.5 %, more below 3 % and
// above 10.5 %, never over 12 %. No step on ground steeper than ~27 % across (the road never
// notches a cliff). A hairpin is a macro move: on a bench (slope < 0.34) the road turns round a
// >= 23 m radius semicircle onto the leg 46 m along the slope, then runs at least 180 m before
// the next one - so switchback tiers never crowd each other.
struct ClimbResult {
    std::vector<std::pair<float, float>> pts;   // xz, ~5 m apart, anchor -> summit loop entry
    std::vector<float> hairpinAt;               // index into pts of each hairpin apex
    float cost = 0;
};
// 32 lattice headings sorted by angle (~11 degrees apart): on a 35 % flank only headings within
// ~20 degrees of the contour climb at <= 12 %, so the road needs them to wind upwards at all
static int D16X[32], D16Z[32];
static const int ND = 32;
static bool initDirs() {
    std::vector<std::pair<float, int>> v;
    for (int d = 0; d < NB; ++d) v.push_back({std::atan2(float(MZ[d]), float(MX[d])), d});
    std::sort(v.begin(), v.end());
    for (int q = 0; q < ND; ++q) { D16X[q] = MX[v[q].second]; D16Z[q] = MZ[v[q].second]; }
    return true;
}
static const bool dirsReady = initDirs();

// How close a road comes to itself: the smallest gap between two of its points that are more
// than `apart` metres apart along it. Switchback tiers closer than a road's formation overlap.
static float selfClearance(const std::vector<std::pair<float, float>>& p, float apart) {
    if (p.size() < 3) return 1e9f;
    std::vector<float> s(p.size(), 0.f);
    for (size_t j = 1; j < p.size(); ++j) s[j] = s[j - 1] + std::hypot(p[j].first - p[j - 1].first, p[j].second - p[j - 1].second);
    float best = 1e9f;
    for (size_t a = 0; a < p.size(); a += 2)
        for (size_t b = a + 1; b < p.size(); b += 2) {
            if (s[b] - s[a] < apart) continue;
            best = std::min(best, std::hypot(p[a].first - p[b].first, p[a].second - p[b].second));
        }
    return best;
}
static const float CLIMB_CLEAR = 24.f;   // m between switchback tier centrelines (a formation is ~15 m wide)

// partialLoopR > 0: when the goal can't be reached, end at the highest node the search reached
// that has room for a summit loop of that radius straight ahead (on gentle ground).
static bool climbRoute(const Router& R, const Map& M, float ax, float az, float gx, float gz, float goalR, ClimbResult& out, float relax = 0.f,
                       float partialLoopR = 0.f) {
    const int n = R.n;
    const float cell = R.cell;
    const int st = std::max(1, int(std::lround(20.f / cell)));
    const float Ls = st * cell;
    const float margin = 900.f;
    float bx0 = std::min(ax, gx) - margin, bx1 = std::max(ax, gx) + margin;
    float bz0 = std::min(az, gz) - margin, bz1 = std::max(az, gz) + margin;
    int i0 = std::max(2, int((bx0 - M.x0) / cell)), i1 = std::min(n - 3, int((bx1 - M.x0) / cell));
    int k0 = std::max(2, int((bz0 - M.z0) / cell)), k1 = std::min(n - 3, int((bz1 - M.z0) / cell));
    const int W = (i1 - i0) / st + 1, H = (k1 - k0) / st + 1;
    if (W < 4 || H < 4) return false;
    auto gi = [&](int a) { return i0 + a * st; };
    auto gk = [&](int b) { return k0 + b * st; };
    auto PX = [&](int a) { return M.x0 + gi(a) * cell; };
    auto PZ = [&](int b) { return M.z0 + gk(b) * cell; };
    std::vector<float> hl(size_t(W) * H), sl(size_t(W) * H);
    std::vector<uint8_t> bad(size_t(W) * H, 0);
    for (int b = 0; b < H; ++b)
        for (int a = 0; a < W; ++a) {
            size_t c = R.id(gi(a), gk(b));
            hl[size_t(b) * W + a] = R.hs[c];   // the smoothed ground: the formation evens out what's under ~20 m
            sl[size_t(b) * W + a] = R.slopeG[c];
            bad[size_t(b) * W + a] = R.lake[c] || R.sea[c] || R.strait[c] || R.riverW[c] > 6.f;
        }
    auto HL = [&](int a, int b) { return hl[size_t(b) * W + a]; };
    auto inBox = [&](int a, int b) { return a >= 0 && b >= 0 && a < W && b < H; };
    const float slMax = 0.52f + 0.12f * relax, benchMax = 0.46f + 0.1f * relax;
    auto okNode = [&](int a, int b) { return inBox(a, b) && !bad[size_t(b) * W + a] && sl[size_t(b) * W + a] <= slMax; };
    auto band = [&](float g) {
        if (g > 0.12f + 0.01f * relax) return -1.f;
        if (g >= 0.06f && g <= 0.085f) return 0.f;
        if (g > 0.085f && g <= 0.105f) return 1.5f * (g - 0.085f) / 0.02f;
        if (g > 0.105f) return 1.5f + 8.f * (g - 0.105f) / 0.015f;
        if (g >= 0.03f) return 0.6f * (0.06f - g) / 0.03f;
        return 0.6f + (0.03f - g) * 22.f;   // flat or downhill on the way up: costly
    };
    const int A0 = std::clamp(int(std::lround((ax - M.x0) / cell - i0) / st), 0, W - 1);
    const int B0 = std::clamp(int(std::lround((az - M.z0) / cell - k0) / st), 0, H - 1);
    const float hGoal = M.height(gx, gz);
    const size_t NS = size_t(W) * H * ND;
    // States a later pass of the road may not use: when a search's road comes back within
    // CLIMB_CLEAR of itself, the later pass is banned from those cells and headings and the search
    // runs again, so it finds a way up that doesn't pile tiers on top of each other.
    std::vector<uint8_t> ban(NS, 0);
    float dirAng[ND];
    for (int d = 0; d < ND; ++d) dirAng[d] = std::atan2(float(D16Z[d]), float(D16X[d]));
    for (int attempt = 0;; ++attempt) {
    std::vector<float> g(NS, 1e30f);
    std::vector<int> par(NS, -1);
    std::vector<uint8_t> kind(NS, 0), closed(NS, 0);   // kind 1: reached by a hairpin macro move
    auto SID = [&](int a, int b, int d) { return (size_t(b) * W + a) * ND + d; };
    using QE = std::pair<float, int>;
    std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
    auto heur = [&](int a, int b) {
        float e = std::hypot(PX(a) - gx, PZ(b) - gz);
        float dh = std::max(0.f, hGoal - HL(a, b));
        return std::max(e, dh / 0.12f);
    };
    for (int d = 0; d < ND; ++d) {
        size_t s0 = SID(A0, B0, d);
        g[s0] = 0;
        pq.push({heur(A0, B0), int(s0)});
    }
    float dl[ND];
    for (int d = 0; d < ND; ++d) dl[d] = std::hypot(float(D16X[d]), float(D16Z[d])) * Ls;
    int goal = -1;
    int expanded = 0;
    auto moveGrade = [&](int a, int b, int a2, int b2, float len, float& gr) {
        float h0 = HL(a, b), h1 = HL(a2, b2);
        gr = (h1 - h0) / len;
        // a long move must not hide a gully or a knob (or a cliff) along the way
        int stepsM = std::max(std::abs(a2 - a), std::abs(b2 - b));
        for (int q = 1; q < stepsM; ++q) {
            int am = a + int(std::lround(float(a2 - a) * q / stepsM)), bm = b + int(std::lround(float(b2 - b) * q / stepsM));
            if (!okNode(am, bm)) return false;
            float hm = HL(am, bm), mid = lerpf(h0, h1, float(q) / stepsM);
            if (std::fabs(hm - mid) > 0.05f * len + 1.f) return false;
        }
        return true;
    };
    // does a new switchback tier (x0,z0)->(x1,z1) come within CLIMB_CLEAR of the road this path has
    // already built? (walks the parent chain; only asked for hairpin moves, which are rare)
    auto segD = [](float px, float pz, float ax, float az, float bx, float bz) {
        float vx = bx - ax, vz = bz - az, L2 = vx * vx + vz * vz;
        float t = L2 > 0 ? std::clamp(((px - ax) * vx + (pz - az) * vz) / L2, 0.f, 1.f) : 0.f;
        return std::hypot(px - ax - t * vx, pz - az - t * vz);
    };
    auto tierClash = [&](int si, float x0, float z0, float x1, float z1) {
        const int NSmp = std::max(2, int(std::hypot(x1 - x0, z1 - z0) / 20.f));
        for (int cur = si; cur >= 0 && par[cur] >= 0; cur = par[cur]) {
            int c0 = cur / ND, c1 = par[cur] / ND;
            float ax = PX(c0 % W), az = PZ(c0 / W), bx = PX(c1 % W), bz = PZ(c1 / W);
            for (int q = 0; q <= NSmp; ++q) {
                float t = float(q) / NSmp;
                if (segD(lerpf(x0, x1, t), lerpf(z0, z1, t), ax, az, bx, bz) < CLIMB_CLEAR) return true;
            }
        }
        return false;
    };
    while (!pq.empty()) {
        auto [f, si] = pq.top();
        pq.pop();
        if (closed[si]) continue;
        closed[si] = 1;
        if (++expanded > 4000000) break;
        int d = si % ND, cellI = si / ND, a = cellI % W, b = cellI / W;
        if (std::hypot(PX(a) - gx, PZ(b) - gz) <= goalR) { goal = si; break; }
        float gc = g[si];
        // ordinary moves: straight on or bending up to 45 degrees
        for (int dd = -3; dd <= 3; ++dd) {
            int nd = (d + dd + ND) % ND;
            int a2 = a + D16X[nd], b2 = b + D16Z[nd];
            if (!okNode(a2, b2)) continue;
            float gr;
            if (!moveGrade(a, b, a2, b2, dl[nd], gr)) continue;
            float bc = band(gr);
            if (bc < 0) continue;
            float cost = dl[nd] * (1.f + bc) + (dd == 0 ? 0.f : (std::abs(dd) == 1 ? 3.f : (std::abs(dd) == 2 ? 12.f : 34.f)));
            size_t ns = SID(a2, b2, nd);
            if (ban[ns] || closed[ns] || gc + cost >= g[ns]) continue;
            g[ns] = gc + cost;
            par[ns] = int(si);
            kind[ns] = 0;
            pq.push({g[ns] + heur(a2, b2), int(ns)});
        }
        // a hairpin: only on a bench, then a straight leg of >= 180 m
        if (kind[si] == 1) continue;   // (the leg after a hairpin is its own macro move)
        const float benchSl = sl[size_t(b) * W + a];
        if (benchSl > benchMax) continue;
        float ux = D16X[d] / (dl[d] / Ls), uz = D16Z[d] / (dl[d] / Ls);
        for (int side = -1; side <= 1; side += 2) {
            float px = -uz * side, pz = ux * side;
            const float off = 46.f;
            int da = int(std::lround(px * off / Ls)), db = int(std::lround(pz * off / Ls));
            while (std::hypot(float(da), float(db)) * Ls < 44.f) {   // (the lattice must not shrink the turn below R 22)
                if (std::fabs(px) >= std::fabs(pz)) da += px > 0 ? 1 : -1;
                else db += pz > 0 ? 1 : -1;
            }
            int a2 = a + da, b2 = b + db;
            // the apex (the far side of the turn) and the landing must be benign
            int aa = a + int(std::lround((ux * 23.f + px * 23.f) / Ls)), ba = b + int(std::lround((uz * 23.f + pz * 23.f) / Ls));
            if (!okNode(a2, b2) || !okNode(aa, ba) || sl[size_t(ba) * W + aa] > benchMax) continue;
            float arcLen = PI * 23.f;
            float gArc = (HL(a2, b2) - HL(a, b)) / arcLen;
            float bc = band(gArc);
            if (bc < 0) continue;
            for (int nd : {(d + ND / 2) % ND, (d + ND / 2 - 1) % ND, (d + ND / 2 + 1) % ND, (d + ND / 2 - 2) % ND, (d + ND / 2 + 2) % ND}) {
                // the forced leg
                int ca = a2, cb = b2;
                float legCost = 0;
                bool ok = true;
                const int steps = int(std::ceil(180.f / dl[nd]));
                for (int q = 0; q < steps && ok; ++q) {
                    int na = ca + D16X[nd], nb = cb + D16Z[nd];
                    if (!okNode(na, nb)) { ok = false; break; }
                    float gr;
                    if (!moveGrade(ca, cb, na, nb, dl[nd], gr)) { ok = false; break; }
                    float b2c = band(gr);
                    if (b2c < 0 || gr < -0.01f) { ok = false; break; }
                    legCost += dl[nd] * (1.f + b2c);
                    ca = na; cb = nb;
                }
                if (!ok) continue;
                // every switchback is a real step up the mountain (>= 3.5 % over the turn and its leg),
                // so the tiers stack up the slope instead of zigzagging across one contour
                if ((HL(ca, cb) - HL(a, b)) / (arcLen + steps * dl[nd]) < 0.035f - 0.005f * relax) continue;
                // the new leg runs parallel to the one it turned off or opens away from it, never
                // converging onto it, and it keeps clear of every tier already built below
                if ((PX(ca) - PX(a)) * px + (PZ(cb) - PZ(b)) * pz < 42.f) continue;
                if (tierClash(int(si), PX(a2), PZ(b2), PX(ca), PZ(cb))) continue;
                // (benches preferred: a hairpin on a steep flank needs more cut and fill)
                float cost = arcLen * (1.f + bc) + 140.f + 900.f * std::max(0.f, std::max(benchSl, sl[size_t(ba) * W + aa]) - 0.26f) + legCost;
                size_t ns = SID(ca, cb, nd);
                if (ban[ns] || closed[ns] || gc + cost >= g[ns]) continue;
                g[ns] = gc + cost;
                par[ns] = int(si);
                kind[ns] = 1;
                pq.push({g[ns] + heur(ca, cb), int(ns)});
            }
        }
    }
    if (goal < 0 && partialLoopR > 0) {
        // the highest reached nodes with room for the loop ahead, best first; take the first whose
        // way up keeps its tiers apart (checked on the lattice nodes of its chain)
        std::vector<std::pair<float, int>> cand;
        for (size_t q = 0; q < NS; ++q) {
            if (!closed[q] || par[q] < 0) continue;
            const int c = int(q / ND), d = int(q % ND), a = c % W, b = c / W;
            const float ux = D16X[d] / (dl[d] / Ls), uz = D16Z[d] / (dl[d] / Ls);
            const float cx = PX(a) + ux * partialLoopR, cz = PZ(b) + uz * partialLoopR;
            bool room = true;
            for (int k = 0; k <= 12 && room; ++k) {
                float x = k == 12 ? cx : cx + std::cos(2 * PI * k / 12) * partialLoopR, z = k == 12 ? cz : cz + std::sin(2 * PI * k / 12) * partialLoopR;
                int aa = int(std::lround((x - M.x0) / cell - i0) / st), bb = int(std::lround((z - M.z0) / cell - k0) / st);
                room = okNode(aa, bb) && sl[size_t(bb) * W + aa] <= 0.48f;
            }
            if (room) cand.push_back({HL(a, b), int(q)});
        }
        std::sort(cand.begin(), cand.end(), [](const auto& u, const auto& v) { return u.first > v.first; });
        int tried = 0;
        std::vector<uint8_t> seen(size_t(W) * H, 0);
        for (const auto& [h, q] : cand) {
            if (h < 0.55f * hGoal || tried > 2000) break;
            if (seen[size_t(q / ND)]) continue;   // one try per lattice node
            seen[size_t(q / ND)] = 1;
            ++tried;
            std::vector<std::pair<float, float>> chainP;
            for (int c = q; c >= 0; c = par[c]) {
                int cc = c / ND;
                float px = PX(cc % W), pz = PZ(cc / W);
                if (!chainP.empty()) {   // densify long (macro) moves so the check sees the legs
                    auto [lx, lz] = chainP.back();
                    int N = int(std::hypot(px - lx, pz - lz) / 20.f);
                    for (int k = 1; k < N; ++k) chainP.push_back({lerpf(lx, px, float(k) / N), lerpf(lz, pz, float(k) / N)});
                }
                chainP.push_back({px, pz});
            }
            if (selfClearance(chainP, 150.f) < CLIMB_CLEAR) continue;
            goal = q;
            if (std::getenv("WMAP_PROFILE")) std::printf("      climb A*: tops out at %.0f m (goal %.0f m)\n", h, hGoal);
            break;
        }
    }
    if (goal < 0) {
        if (std::getenv("WMAP_PROFILE")) {
            float bestD = 1e9f, bestH = -1e9f;
            int nbad = 0, nsteep = 0;
            for (size_t q = 0; q < NS; ++q) if (closed[q]) { int c = int(q / ND); bestD = std::min(bestD, std::hypot(PX(c % W) - gx, PZ(c / W) - gz)); bestH = std::max(bestH, HL(c % W, c / W)); }
            for (size_t q = 0; q < size_t(W) * H; ++q) { nbad += bad[q]; nsteep += sl[q] > 0.52f; }
            std::printf("      climb A*: %d expanded, closest %.0f m, highest %.0f m (goal %.0f); box %dx%d, %d wet, %d steep\n", expanded, bestD, bestH, hGoal, W, H, nbad, nsteep);
            if (const char* dump = std::getenv("WMAP_CLIMBDUMP")) {
                static int cnt = 0;
                std::string fn = std::string(dump) + std::to_string(cnt++) + ".ppm";
                FILE* f = std::fopen(fn.c_str(), "wb");
                std::fprintf(f, "P6 %d %d 255\n", W, H);
                for (int b = 0; b < H; ++b)
                    for (int a = 0; a < W; ++a) {
                        size_t q = size_t(b) * W + a;
                        bool cl = false;
                        for (int d = 0; d < ND; ++d) cl |= closed[q * ND + d] != 0;
                        unsigned char px[3] = {(unsigned char)std::min(255.f, sl[q] / 0.6f * 255.f), (unsigned char)(cl ? 220 : 40), (unsigned char)(bad[q] ? 255 : 40)};
                        std::fwrite(px, 1, 3, f);
                    }
                std::fclose(f);
            }
        }
        return false;
    }
    // walk back
    std::vector<int> chain;
    for (int s = goal; s >= 0; s = par[s]) chain.push_back(s);
    std::reverse(chain.begin(), chain.end());
    out.pts.clear();
    out.hairpinAt.clear();
    out.cost = g[goal];
    auto addSeg = [&](float x0, float z0, float x1, float z1) {
        float L = std::hypot(x1 - x0, z1 - z0);
        int N = std::max(1, int(std::ceil(L / 5.f)));
        for (int q = 1; q <= N; ++q) out.pts.push_back({lerpf(x0, x1, float(q) / N), lerpf(z0, z1, float(q) / N)});
    };
    {
        int c0 = chain[0] / ND;
        out.pts.push_back({PX(c0 % W), PZ(c0 / W)});
    }
    for (size_t j = 1; j < chain.size(); ++j) {
        int sp = chain[j - 1], sn = chain[j];
        int cp = sp / ND, cn2 = sn / ND;
        float x0 = PX(cp % W), z0 = PZ(cp / W), x1 = PX(cn2 % W), z1 = PZ(cn2 / W);
        if (kind[sn] == 0) { addSeg(x0, z0, x1, z1); continue; }
        // hairpin: semicircle from (x0,z0) bulging forward, then the leg
        int d = sp % ND, nd = sn % ND;
        float ux = D16X[d] / (dl[d] / Ls), uz = D16Z[d] / (dl[d] / Ls);
        // the landing: the leg's start, steps back from the end
        const int steps = int(std::ceil(180.f / dl[nd]));
        float lx = x1 - D16X[nd] * Ls * steps, lz = z1 - D16Z[nd] * Ls * steps;
        float cx = 0.5f * (x0 + lx), cz = 0.5f * (z0 + lz), r = 0.5f * std::hypot(lx - x0, lz - z0);
        float vx = x0 - cx, vz = z0 - cz;
        r = std::max(r, 1.f);
        float bulge = std::max(22.f, r);   // (a true semicircle: the lattice keeps the diameter >= 44 m)
        out.hairpinAt.push_back(float(out.pts.size()) + float(int(PI * bulge / 5.f)) * 0.5f);
        int N = std::max(8, int(std::ceil(PI * bulge / 5.f)));
        for (int q = 1; q <= N; ++q) {
            float th = PI * float(q) / N;
            out.pts.push_back({cx + vx * std::cos(th) + ux * bulge * std::sin(th), cz + vz * std::cos(th) + uz * bulge * std::sin(th)});
        }
        addSeg(lx, lz, x1, z1);
    }
    // does the road come back over itself? ban the later pass and search again
    if (attempt < 10) {
        const auto& P = out.pts;
        std::vector<float> sAl(P.size(), 0.f);
        for (size_t j = 1; j < P.size(); ++j) sAl[j] = sAl[j - 1] + std::hypot(P[j].first - P[j - 1].first, P[j].second - P[j - 1].second);
        int banned = 0;
        for (size_t j = 1; j + 1 < P.size(); j += 2) {
            bool near = false;
            for (size_t i = 0; i < j && !near; i += 2)
                near = sAl[j] - sAl[i] > 150.f && std::hypot(P[i].first - P[j].first, P[i].second - P[j].second) < CLIMB_CLEAR;
            if (!near) continue;
            float ang = std::atan2(P[j + 1].second - P[j].second, P[j + 1].first - P[j].first);
            int a = int(std::lround((P[j].first - M.x0) / cell - i0) / st), b = int(std::lround((P[j].second - M.z0) / cell - k0) / st);
            for (int db = -1; db <= 1; ++db)
                for (int da = -1; da <= 1; ++da) {
                    if (!inBox(a + da, b + db)) continue;
                    for (int d = 0; d < ND; ++d) {
                        float dd = std::fabs(std::remainder(dirAng[d] - ang, 2.f * PI));
                        if (dd < 0.6f) { ban[SID(a + da, b + db, d)] = 1; ++banned; }
                    }
                }
        }
        if (banned) {
            if (std::getenv("WMAP_PROFILE")) std::printf("      climb A*: the road crosses itself, %d states banned, searching again\n", banned);
            continue;
        }
    }
    return true;
    }   // attempts
}

}  // namespace

void buildRoads(Map& M, std::mt19937& rng, const Progress& progress) {
    Scale S = scaleFor(M.params.size, M.cell);
    if (M.hasOcean) {   // an island is a designed playground: a denser web of lanes and places
        S.maxHamlets += std::max(3, S.maxHamlets);
        S.maxViews += 1;
        S.maxLandmarks += 2;
        S.maxCrossings += 1;
        S.hamletSpacing *= 0.8f;
    }
    Router R(M);
    R.prepare();
    const int n = M.n;
    const float cell = M.cell;
    auto X = [&](int i) { return M.x0 + i * cell; };
    auto Z = [&](int k) { return M.z0 + k * cell; };
    auto U = [&]() { return std::uniform_real_distribution<float>(0.f, 1.f)(rng); };

    // ---------------------------------------------------------------- towns
    {
        // distance to permanent water
        const size_t NN = size_t(n) * n;
        std::vector<float> dw(NN, 1e9f);
        for (size_t c = 0; c < NN; ++c)
            if ((R.lake[c] && !R.sea[c]) || R.riverW[c] > 2.f) dw[c] = 0;
        for (int k = 0; k < n; ++k)
            for (int i = 0; i < n; ++i) {
                float& v = dw[R.id(i, k)];
                if (i > 0) v = std::min(v, dw[R.id(i - 1, k)] + cell);
                if (k > 0) v = std::min(v, dw[R.id(i, k - 1)] + cell);
            }
        for (int k = n - 1; k >= 0; --k)
            for (int i = n - 1; i >= 0; --i) {
                float& v = dw[R.id(i, k)];
                if (i < n - 1) v = std::min(v, dw[R.id(i + 1, k)] + cell);
                if (k < n - 1) v = std::min(v, dw[R.id(i, k + 1)] + cell);
            }
        struct Cand { float s; int i, k; };
        std::vector<Cand> cands;
        const int rSlope = std::max(2, int(std::lround(100.f / cell)));
        const int rFlat = std::max(2, int(std::lround(80.f / cell)));
        const int rStep = std::max(1, rFlat / 2);
        const int edge = std::max(rSlope + 2, int(S.edge / cell));
        const int st = std::max(2, int(std::lround(80.f / cell)));
        for (int k = edge; k < n - edge; k += st)
            for (int i = edge; i < n - edge; i += st) {
                size_t c = R.id(i, k);
                if (R.lake[c] || R.riverW[c] > 0) continue;
                float sx = (R.hs[R.id(i + rSlope, k)] - R.hs[R.id(i - rSlope, k)]) / (2.f * rSlope * cell);
                float sz = (R.hs[R.id(i, k + rSlope)] - R.hs[R.id(i, k - rSlope)]) / (2.f * rSlope * cell);
                float slope = std::hypot(sx, sz);
                float flat = sstep(0.09f, 0.015f, slope);
                // and no cliff or canyon edge anywhere close
                float lo = 1e9f, hi = -1e9f;
                for (int dk = -rFlat; dk <= rFlat; dk += rStep)
                    for (int di = -rFlat; di <= rFlat; di += rStep) { float v = M.h[R.id(i + di, k + dk)]; lo = std::min(lo, v); hi = std::max(hi, v); }
                if (hi - lo > 22.f) continue;
                float d = dw[c];
                float water = std::exp(-((d - 180.f) * (d - 180.f)) / (2 * 380.f * 380.f)) * sstep(25.f, 70.f, d);
                float w[BIOMES];
                M.biomeAt(X(i), Z(k), w);
                float pen = 0.95f * w[Dunes] + 0.75f * w[Wetland] + 0.7f * w[Alpine] + 0.35f * w[Badlands] + 0.2f * w[Boreal];
                if (M.temp[c] < 1.f) pen = 1;
                float s = flat * (0.35f + 0.65f * water) * (1.f - std::min(1.f, pen)) + 0.08f * hashf(i, k, M.params.seed + 7);
                if (s > 0.2f) cands.push_back({s, i, k});
            }
        std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.s > b.s; });
        const int maxTowns = S.maxTowns, maxVillages = S.maxVillages;
        auto farEnough = [&](float x, float z, float d) {
            for (const Town& t : M.towns) if (std::hypot(t.x - x, t.z - z) < d) return false;
            return true;
        };
        if (M.hasOcean) {
            // Natural geography, natural hub: the harbour town first - flat coastal ground 3-15 m
            // up by the main river's mouth or a sheltered bay - then villages round the coastal
            // plain (they make the flat coastal ring), then villages up the valleys.
            const float lk = std::clamp(M.params.size / 10240.f, 0.5f, 2.f);
            std::vector<std::pair<float, float>> mouths;   // rivers reaching the sea, weighted by flow
            std::vector<float> mouthQ;
            for (const River& Rv : M.rivers) {
                if (Rv.dry || Rv.pts.empty() || Rv.into >= 0) continue;
                const RiverPt& e = Rv.pts.back();
                if (M.coastDistance(e.x, e.z) > 60.f) continue;
                mouths.push_back({e.x, e.z});
                mouthQ.push_back(e.q);
            }
            float qMax = 1e-3f;
            for (float q : mouthQ) qMax = std::max(qMax, q);
            struct CC { float s; int i, k; float cd, h; };
            std::vector<CC> coastal;
            for (int k = edge; k < n - edge; k += st)
                for (int i = edge; i < n - edge; i += st) {
                    size_t c = R.id(i, k);
                    if (R.lake[c] || R.sea[c] || R.riverW[c] > 0) continue;
                    float cd = R.coastD[c], hh = M.h[c];
                    if (cd < 70.f || cd > 650.f * std::sqrt(lk) || hh < 2.5f || hh > 24.f) continue;
                    float sx = (R.hs[R.id(i + rSlope, k)] - R.hs[R.id(i - rSlope, k)]) / (2.f * rSlope * cell);
                    float sz = (R.hs[R.id(i, k + rSlope)] - R.hs[R.id(i, k - rSlope)]) / (2.f * rSlope * cell);
                    float slope = std::hypot(sx, sz);
                    if (slope > 0.07f) continue;
                    float lo = 1e9f, hi = -1e9f;
                    for (int dk = -rFlat; dk <= rFlat; dk += rStep)
                        for (int di = -rFlat; di <= rFlat; di += rStep) { float v = M.h[R.id(i + di, k + dk)]; lo = std::min(lo, v); hi = std::max(hi, v); }
                    if (hi - lo > 16.f || lo < 1.2f) continue;
                    float w[BIOMES];
                    M.biomeAt(X(i), Z(k), w);
                    float pen = 0.9f * w[Dunes] + 0.7f * w[Wetland] + 0.3f * w[Badlands];
                    float mouth = 0;
                    for (size_t q = 0; q < mouths.size(); ++q) {
                        float d = std::hypot(mouths[q].first - X(i), mouths[q].second - Z(k));
                        mouth = std::max(mouth, std::exp(-d / (700.f * lk)) * (0.3f + 0.7f * mouthQ[q] / qMax));
                    }
                    float sc = sstep(0.07f, 0.01f, slope) * (1.f - std::min(1.f, pen)) * (0.6f + 0.4f * sstep(1.5f, 15.f, hh) * sstep(24.f, 12.f, hh)) +
                               0.08f * hashf(i, k, M.params.seed + 9);
                    coastal.push_back({sc, i, k, cd, hh});
                    (void)mouth;
                }
            // the harbour hub: flat, low, by the biggest river mouth, not out on a limb
            {
                float best = -1e9f;
                int bi = -1;
                for (size_t q = 0; q < coastal.size(); ++q) {
                    const CC& c = coastal[q];
                    if (c.h > 15.f || c.h < 3.f) continue;
                    float mouth = 0;
                    for (size_t m = 0; m < mouths.size(); ++m) {
                        float d = std::hypot(mouths[m].first - X(c.i), mouths[m].second - Z(c.k));
                        mouth = std::max(mouth, std::exp(-d / (650.f * lk)) * (0.3f + 0.7f * mouthQ[m] / qMax));
                    }
                    float central = 1.f - std::min(1.f, std::hypot(X(c.i), Z(c.k)) / (0.5f * M.params.size));
                    // on the plain: plenty of flat land around (room for the flat loop and the town)
                    float flatShare = 0;
                    int fs = 0;
                    const int rr = int(1500.f * std::sqrt(lk) / cell);
                    for (int dk = -rr; dk <= rr; dk += std::max(1, rr / 6))
                        for (int di = -rr; di <= rr; di += std::max(1, rr / 6)) {
                            int a2 = std::clamp(c.i + di, 1, n - 2), b2 = std::clamp(c.k + dk, 1, n - 2);
                            size_t cc = R.id(a2, b2);
                            if (R.sea[cc]) continue;
                            ++fs;
                            flatShare += R.slopeG[cc] < 0.04f && M.h[cc] < 40.f;
                        }
                    flatShare = fs ? flatShare / fs : 0.f;
                    central += 2.f * flatShare;
                    float sc = c.s + 1.2f * mouth + 0.5f * central + (M.hasHero ? 0.3f * (1.f - std::min(1.f, std::hypot(X(c.i) - M.heroX, Z(c.k) - M.heroZ) / (0.6f * M.params.size))) : 0.f);
                    if (sc > best) { best = sc; bi = int(q); }
                }
                if (bi < 0 && !coastal.empty()) bi = 0;
                if (bi >= 0) M.towns.push_back({X(coastal[bi].i), Z(coastal[bi].k), M.grid(coastal[bi].i, coastal[bi].k), 2, ""});
            }
            // coastal villages round the plain, ~2-2.5 km apart along the shore
            std::sort(coastal.begin(), coastal.end(), [](const CC& a, const CC& b) { return a.s > b.s; });
            const float coastSpacing = 1700.f * std::sqrt(lk);
            const int maxCoastal = std::max(3, int(std::lround(7.f * lk)));
            int placed = 0;
            for (const CC& c : coastal) {
                if (placed >= maxCoastal) break;
                if (c.s < 0.18f) break;
                if (!farEnough(X(c.i), Z(c.k), coastSpacing)) continue;
                M.towns.push_back({X(c.i), Z(c.k), M.grid(c.i, c.k), 1, ""});
                ++placed;
            }
            if (std::getenv("WMAP_PROFILE")) std::printf("    coastal sites: %zu candidates, %d villages placed (+ hub)\n", coastal.size(), placed);
            // a second town on the far side of the island (big islands)
            if (lk >= 0.9f) {
                for (Town& t : M.towns) {
                    if (&t == &M.towns.front() || t.rank != 1) continue;
                    if (std::hypot(t.x - M.towns.front().x, t.z - M.towns.front().z) > 0.45f * M.params.size) { t.rank = 2; break; }
                }
            }
            // basin villages: dead-flat interior plain sites (the flat tempo loop runs through them)
            {
                struct BC { float s; int i, k; };
                std::vector<BC> basin;
                for (int k = edge; k < n - edge; k += st)
                    for (int i = edge; i < n - edge; i += st) {
                        size_t c = R.id(i, k);
                        if (R.lake[c] || R.sea[c] || R.riverW[c] > 0) continue;
                        float cd = R.coastD[c], hh = M.h[c];
                        if (cd < 500.f || hh < 3.f || hh > 32.f) continue;
                        float sx = (R.hs[R.id(i + rSlope, k)] - R.hs[R.id(i - rSlope, k)]) / (2.f * rSlope * cell);
                        float sz = (R.hs[R.id(i, k + rSlope)] - R.hs[R.id(i, k - rSlope)]) / (2.f * rSlope * cell);
                        float slope = std::hypot(sx, sz);
                        if (slope > 0.035f) continue;
                        // flat all round (the plain, not a terrace)
                        float lo = 1e9f, hi = -1e9f;
                        const int rr = std::max(2, int(std::lround(300.f / cell)));
                        for (int dk = -rr; dk <= rr; dk += std::max(1, rr / 3))
                            for (int di = -rr; di <= rr; di += std::max(1, rr / 3)) {
                                int a2 = std::clamp(i + di, 0, n - 1), b2 = std::clamp(k + dk, 0, n - 1);
                                float v = M.h[R.id(a2, b2)];
                                lo = std::min(lo, v); hi = std::max(hi, v);
                            }
                        if (hi - lo > 18.f) continue;
                        basin.push_back({sstep(18.f, 4.f, hi - lo) + 0.1f * hashf(i, k, M.params.seed + 13), i, k});
                    }
                std::sort(basin.begin(), basin.end(), [](const BC& a, const BC& b) { return a.s > b.s; });
                int nb = 0;
                const int maxBasin = std::max(1, int(std::lround(3.f * lk)));
                for (const BC& c : basin) {
                    if (nb >= maxBasin) break;
                    if (!farEnough(X(c.i), Z(c.k), 1400.f * std::sqrt(lk))) continue;
                    M.towns.push_back({X(c.i), Z(c.k), M.grid(c.i, c.k), 1, ""});
                    ++nb;
                }
            }
            // inland: valley villages on river terraces and foothill benches
            const int maxInland = std::max(2, int(std::lround(5.f * lk)));
            int inl = 0;
            for (const Cand& c : cands) {
                if (inl >= maxInland) break;
                if (c.s < 0.27f) break;
                if (R.coastD[R.id(c.i, c.k)] < 700.f) continue;
                if (!farEnough(X(c.i), Z(c.k), S.villageSpacing * 1.1f)) continue;
                M.towns.push_back({X(c.i), Z(c.k), M.grid(c.i, c.k), 1, ""});
                ++inl;
            }
        }
        for (const Cand& c : cands) {
            if (M.hasOcean) break;
            if (int(M.towns.size()) >= maxTowns) break;
            if (!farEnough(X(c.i), Z(c.k), S.townSpacing)) continue;
            M.towns.push_back({X(c.i), Z(c.k), M.grid(c.i, c.k), 2, ""});
        }
        int nt = int(M.towns.size());
        for (const Cand& c : cands) {
            if (M.hasOcean) break;
            if (int(M.towns.size()) >= nt + maxVillages) break;
            if (c.s < 0.27f) break;
            if (!farEnough(X(c.i), Z(c.k), S.villageSpacing)) continue;
            M.towns.push_back({X(c.i), Z(c.k), M.grid(c.i, c.k), 1, ""});
        }
        // every map has at least three places, so its roads can make a loop (harsh deserts,
        // ice and dune seas can leave too few good sites): take the flattest dry ground left
        if (M.towns.size() < 3) {
            std::vector<Cand> any;
            for (int k = edge; k < n - edge; k += st)
                for (int i = edge; i < n - edge; i += st) {
                    size_t c = R.id(i, k);
                    if (R.lake[c] || R.riverW[c] > 0) continue;
                    float lo = 1e9f, hi = -1e9f;
                    for (int dk = -rFlat; dk <= rFlat; dk += rStep)
                        for (int di = -rFlat; di <= rFlat; di += rStep) { float v = M.h[R.id(i + di, k + dk)]; lo = std::min(lo, v); hi = std::max(hi, v); }
                    any.push_back({-(hi - lo) + 2.f * hashf(i, k, M.params.seed + 11), i, k});
                }
            std::sort(any.begin(), any.end(), [](const Cand& a, const Cand& b) { return a.s > b.s; });
            for (float spacing : {S.townSpacing * 0.6f, S.villageSpacing, S.villageSpacing * 0.6f})
                for (const Cand& c : any) {
                    if (M.towns.size() >= 3) break;
                    if (!farEnough(X(c.i), Z(c.k), spacing)) continue;
                    M.towns.push_back({X(c.i), Z(c.k), M.grid(c.i, c.k), 1, ""});
                }
        }
        std::set<std::string> used;
        for (Town& t : M.towns) {
            std::string s;
            const int style = M.hasOcean ? nameStyle(M, t.x, t.z) : 0;
            int guard = 0;
            do {
                s = style ? placeNameStyled(rng, t.rank, style) : placeName(rng, t.rank);
                if (s.empty()) s = placeName(rng, t.rank);
            } while (used.count(s) && ++guard < 50);
            if (used.count(s)) s += " " + std::to_string(used.size());
            used.insert(s);
            t.name = s;
        }
        M.stats.towns = int(M.towns.size());

        // ------------------------------------------------------------ terrain-derived POIs
        // Hamlets, mountain passes (saddles), viewpoints (prominence), scenic landmarks
        // (lakeshores, falls/gorges, knolls) and river crossings, spaced with minimum radii.
        M.pois.clear();
        auto farFromAll = [&](float x, float z, float dTown, float dSame, NodeType sameType, float dAny = 260.f) {
            for (const Town& t : M.towns) if (std::hypot(t.x - x, t.z - z) < dTown) return false;
            for (const Poi& p : M.pois) {
                float d = std::hypot(p.x - x, p.z - z);
                if (d < dAny) return false;
                if (p.type == sameType && d < dSame) return false;
            }
            return true;
        };
        auto addPoi = [&](float x, float z, NodeType type, int subtype = 0) {
            std::string nm;
            for (int tries = 0; tries < 24; ++tries) {
                int sub = subtype;
                if (type == NodePass && M.hasOcean && nameStyle(M, x, z) == 2) sub = 2;
                nm = poiName(rng, type, sub);
                if (!used.count(nm)) break;
            }
            used.insert(nm);
            M.pois.push_back({x, z, M.height(x, z), type, -1, nm});
        };
        // Elevation percentiles (for pass / viewpoint thresholds)
        std::vector<float> hSample;
        hSample.reserve(2500);
        for (int k = edge; k < n - edge; k += std::max(1, (n - 2 * edge) / 48))
            for (int i = edge; i < n - edge; i += std::max(1, (n - 2 * edge) / 48))
                hSample.push_back(R.hs[R.id(i, k)]);
        std::sort(hSample.begin(), hSample.end());
        const float hP45 = hSample.empty() ? 200.f : hSample[hSample.size() * 45 / 100];
        const float hP65 = hSample.empty() ? 350.f : hSample[hSample.size() * 65 / 100];

        // 1. Hamlets: smaller valley / hillside settlements (gentle slopes, habitable)
        {
            std::vector<Cand> hc;
            for (int k = edge; k < n - edge; k += st)
                for (int i = edge; i < n - edge; i += st) {
                    size_t c = R.id(i, k);
                    if (R.lake[c] || R.riverW[c] > 0) continue;
                    float sx = (R.hs[R.id(i + rSlope, k)] - R.hs[R.id(i - rSlope, k)]) / (2.f * rSlope * cell);
                    float sz = (R.hs[R.id(i, k + rSlope)] - R.hs[R.id(i, k - rSlope)]) / (2.f * rSlope * cell);
                    float slope = std::hypot(sx, sz);
                    if (slope > 0.115f) continue;
                    float lo = 1e9f, hi = -1e9f;
                    for (int dk = -rFlat; dk <= rFlat; dk += rStep)
                        for (int di = -rFlat; di <= rFlat; di += rStep) { float v = M.h[R.id(i + di, k + dk)]; lo = std::min(lo, v); hi = std::max(hi, v); }
                    if (hi - lo > 30.f) continue;
                    float w[BIOMES];
                    M.biomeAt(X(i), Z(k), w);
                    float pen = 0.9f * w[Dunes] + 0.7f * w[Wetland] + 0.65f * w[Alpine] + 0.3f * w[Badlands];
                    if (M.temp[c] < 0.5f || pen > 0.85f) continue;
                    float sc = sstep(0.115f, 0.025f, slope) * (1.f - pen) * (0.5f + 0.5f * std::exp(-dw[c] / 500.f)) +
                               0.15f * hashf(i, k, M.params.seed + 31);
                    if (sc > 0.25f) hc.push_back({sc, i, k});
                }
            std::sort(hc.begin(), hc.end(), [](const Cand& a, const Cand& b) { return a.s > b.s; });
            int placed = 0;
            for (const Cand& c : hc) {
                if (placed >= S.maxHamlets) break;
                if (!farFromAll(X(c.i), Z(c.k), S.hamletSpacing, S.hamletSpacing, NodeHamlet)) continue;
                addPoi(X(c.i), Z(c.k), NodeHamlet);
                ++placed;
            }
        }

        // 2. Mountain passes (saddle points on elevated ridges)
        {
            std::vector<Cand> pc;
            const int rSad = std::max(4, int(std::lround((S.compact ? 150.f : 220.f) / cell)));
            const int rSadD = std::max(3, int(std::lround(rSad * 0.7071f)));
            const int pEdge = std::max(edge, rSad + 2);
            for (int k = pEdge; k < n - pEdge; k += st)
                for (int i = pEdge; i < n - pEdge; i += st) {
                    size_t c = R.id(i, k);
                    if (R.lake[c] || R.riverW[c] > 0) continue;
                    float h0 = R.hs[c];
                    if (h0 < hP45) continue;
                    float sx = (R.hs[R.id(i + rSlope, k)] - R.hs[R.id(i - rSlope, k)]) / (2.f * rSlope * cell);
                    float sz = (R.hs[R.id(i, k + rSlope)] - R.hs[R.id(i, k - rSlope)]) / (2.f * rSlope * cell);
                    if (std::hypot(sx, sz) > 0.17f) continue;
                    float bestSad = 0.f;
                    // check 2 orthogonal axis pairs: (E-W vs N-S) and (NE-SW vs NW-SE)
                    const int ox[2][2] = {{rSad, 0}, {rSadD, -rSadD}};
                    const int oz[2][2] = {{0, rSad}, {rSadD, rSadD}};
                    for (int p = 0; p < 2; ++p) {
                        float a1 = R.hs[R.id(i + ox[p][0], k + oz[p][0])], a2 = R.hs[R.id(i - ox[p][0], k - oz[p][0])];
                        float b1 = R.hs[R.id(i + ox[p][1], k + oz[p][1])], b2 = R.hs[R.id(i - ox[p][1], k - oz[p][1])];
                        float riseA = std::min(a1, a2) - h0, dropB = h0 - std::max(b1, b2);
                        float riseB = std::min(b1, b2) - h0, dropA = h0 - std::max(a1, a2);
                        if (riseA > 12.f && dropB > 8.f) bestSad = std::max(bestSad, std::min(riseA, dropB));
                        if (riseB > 12.f && dropA > 8.f) bestSad = std::max(bestSad, std::min(riseB, dropA));
                    }
                    if (bestSad > 8.f) pc.push_back({bestSad + 3.f * hashf(i, k, M.params.seed + 41), i, k});
                }
            std::sort(pc.begin(), pc.end(), [](const Cand& a, const Cand& b) { return a.s > b.s; });
            int placed = 0;
            for (const Cand& c : pc) {
                if (placed >= S.maxPasses) break;
                if (!farFromAll(X(c.i), Z(c.k), 450.f, S.passSpacing, NodePass, 350.f)) continue;
                addPoi(X(c.i), Z(c.k), NodePass);
                ++placed;
            }
        }

        // 3. Viewpoints (elevated overlooks / high prominence with cyclable approach)
        {
            std::vector<Cand> vc;
            const int rRing = std::max(6, int(std::lround((S.compact ? 260.f : 380.f) / cell)));
            const int vEdge = std::max(edge, rRing + 2);
            for (int k = vEdge; k < n - vEdge; k += st)
                for (int i = vEdge; i < n - vEdge; i += st) {
                    size_t c = R.id(i, k);
                    if (R.lake[c] || R.riverW[c] > 0) continue;
                    float h0 = R.hs[c];
                    if (h0 < hP45) continue;
                    float sx = (R.hs[R.id(i + rSlope, k)] - R.hs[R.id(i - rSlope, k)]) / (2.f * rSlope * cell);
                    float sz = (R.hs[R.id(i, k + rSlope)] - R.hs[R.id(i, k - rSlope)]) / (2.f * rSlope * cell);
                    if (std::hypot(sx, sz) > 0.13f) continue;
                    float lo = 1e9f, hi = -1e9f;
                    for (int dk = -rFlat; dk <= rFlat; dk += rStep)
                        for (int di = -rFlat; di <= rFlat; di += rStep) { float v = M.h[R.id(i + di, k + dk)]; lo = std::min(lo, v); hi = std::max(hi, v); }
                    if (hi - lo > 28.f) continue;
                    float rSum = 0.f, rMin = 1e9f;
                    for (int q = 0; q < 8; ++q) {
                        int ai = i + int(std::lround(DX8[q] * rRing * ((q & 1) ? 0.7071f : 1.f)));
                        int bk = k + int(std::lround(DZ8[q] * rRing * ((q & 1) ? 0.7071f : 1.f)));
                        float hv = R.hs[R.id(ai, bk)];
                        rSum += hv; rMin = std::min(rMin, hv);
                    }
                    float prom = h0 - rSum * 0.125f;
                    float drop = h0 - rMin;
                    if (prom > 22.f && drop > 40.f)
                        vc.push_back({prom + 0.35f * drop + 5.f * hashf(i, k, M.params.seed + 53), i, k});
                }
            std::sort(vc.begin(), vc.end(), [](const Cand& a, const Cand& b) { return a.s > b.s; });
            int placed = 0;
            for (const Cand& c : vc) {
                if (placed >= S.maxViews) break;
                if (!farFromAll(X(c.i), Z(c.k), 420.f, S.viewSpacing, NodeViewpoint, 350.f)) continue;
                addPoi(X(c.i), Z(c.k), NodeViewpoint);
                ++placed;
            }
        }

        // 4. Scenic landmarks (lakeshores, falls/gorges, scenic knolls)
        {
            struct LCand { float s; int i, k, sub; };
            std::vector<LCand> lc;
            // (a) Lakeshore coves on real lakes
            for (int k = edge; k < n - edge; k += st)
                for (int i = edge; i < n - edge; i += st) {
                    size_t c = R.id(i, k);
                    if (R.lake[c] || R.riverW[c] > 0) continue;
                    if (dw[c] >= 22.f && dw[c] <= 65.f) {
                        // verify a real lake (area >= 15000 m2) is nearby
                        int bestL = -1;
                        int sr = std::max(2, int(std::ceil(70.f / cell)));
                        for (int dk = -sr; dk <= sr && bestL < 0; dk += 2)
                            for (int di = -sr; di <= sr && bestL < 0; di += 2) {
                                int a2 = i + di, b2 = k + dk;
                                if (a2 < 0 || b2 < 0 || a2 >= n || b2 >= n) continue;
                                int lid = M.lakeId[R.id(a2, b2)];
                                if (lid >= 0 && !M.lakes[lid].playa && !M.lakes[lid].pond && M.lakes[lid].area >= 15000.f) bestL = lid;
                            }
                        if (bestL >= 0) {
                            float sx = (R.hs[R.id(i + rSlope, k)] - R.hs[R.id(i - rSlope, k)]) / (2.f * rSlope * cell);
                            float sz = (R.hs[R.id(i, k + rSlope)] - R.hs[R.id(i, k - rSlope)]) / (2.f * rSlope * cell);
                            if (std::hypot(sx, sz) < 0.14f)
                                lc.push_back({1.2f + 0.00001f * std::min(M.lakes[bestL].area, 150000.f) + 0.3f * hashf(i, k, M.params.seed + 61), i, k, 0});
                        }
                    }
                }
            // (b) Falls / gorges near steep wet rivers
            for (const River& Rv : M.rivers) {
                if (Rv.dry || Rv.pts.size() < 6) continue;
                for (size_t j = 2; j + 2 < Rv.pts.size(); j += 4) {
                    const RiverPt& a = Rv.pts[j - 2], &b = Rv.pts[j + 2];
                    float dl = std::hypot(b.x - a.x, b.z - a.z);
                    if (dl < 5.f) continue;
                    float sl = (a.level - b.level) / dl;
                    if (sl < 0.045f || Rv.pts[j].q < 0.35f) continue;
                    float nx = -(b.z - a.z) / dl, nz = (b.x - a.x) / dl;
                    float px = Rv.pts[j].x + nx * (Rv.pts[j].half + 24.f), pz = Rv.pts[j].z + nz * (Rv.pts[j].half + 24.f);
                    int ci = int(std::lround((px - M.x0) / cell)), ck = int(std::lround((pz - M.z0) / cell));
                    if (ci < edge || ck < edge || ci >= n - edge || ck >= n - edge) continue;
                    size_t c = R.id(ci, ck);
                    if (R.lake[c] || R.riverW[c] > 0) continue;
                    lc.push_back({1.0f + sl * 6.f + 0.2f * hashf(ci, ck, M.params.seed + 67), ci, ck, 1});
                }
            }
            // (c) Historic / scenic knolls (abbey, ruin, standing stones)
            for (int k = edge; k < n - edge; k += st * 2)
                for (int i = edge; i < n - edge; i += st * 2) {
                    size_t c = R.id(i, k);
                    if (R.lake[c] || R.riverW[c] > 0) continue;
                    float sx = (R.hs[R.id(i + rSlope, k)] - R.hs[R.id(i - rSlope, k)]) / (2.f * rSlope * cell);
                    float sz = (R.hs[R.id(i, k + rSlope)] - R.hs[R.id(i, k - rSlope)]) / (2.f * rSlope * cell);
                    if (std::hypot(sx, sz) > 0.12f) continue;
                    float w[BIOMES];
                    M.biomeAt(X(i), Z(k), w);
                    if (w[Wetland] > 0.4f || w[Dunes] > 0.5f) continue;
                    lc.push_back({0.55f + 0.35f * (w[Forest] + w[Meadow] + w[Badlands]) + 0.4f * hashf(i, k, M.params.seed + 71), i, k, 2});
                }
            std::sort(lc.begin(), lc.end(), [](const LCand& a, const LCand& b) { return a.s > b.s; });
            int placed = 0;
            for (const LCand& c : lc) {
                if (placed >= S.maxLandmarks) break;
                if (!farFromAll(X(c.i), Z(c.k), 420.f, S.landmarkSpacing, NodeLandmark, 340.f)) continue;
                addPoi(X(c.i), Z(c.k), NodeLandmark, c.sub);
                ++placed;
            }
        }

        // 5. River crossings (narrow, straight channel sites with level banks)
        {
            std::vector<Cand> cc;
            for (const River& Rv : M.rivers) {
                if (Rv.dry || Rv.pts.size() < 6) continue;
                for (size_t j = 3; j + 3 < Rv.pts.size(); j += 4) {
                    const RiverPt& p = Rv.pts[j];
                    float rw = 2.f * p.half;
                    if (rw < 3.5f || rw > 85.f) continue;
                    float tx = Rv.pts[j + 2].x - Rv.pts[j - 2].x, tz = Rv.pts[j + 2].z - Rv.pts[j - 2].z;
                    float tl = std::hypot(tx, tz);
                    if (tl < 1.f) continue;
                    float nx = -tz / tl, nz = tx / tl;
                    float off = p.half + 22.f;
                    int i1 = int(std::lround((p.x + nx * off - M.x0) / cell)), k1 = int(std::lround((p.z + nz * off - M.z0) / cell));
                    int i2 = int(std::lround((p.x - nx * off - M.x0) / cell)), k2 = int(std::lround((p.z - nz * off - M.z0) / cell));
                    if (i1 < edge || k1 < edge || i1 >= n - edge || k1 >= n - edge) continue;
                    if (i2 < edge || k2 < edge || i2 >= n - edge || k2 >= n - edge) continue;
                    size_t c1 = R.id(i1, k1), c2 = R.id(i2, k2);
                    if (R.lake[c1] || R.lake[c2] || R.riverW[c1] > 0 || R.riverW[c2] > 0) continue;
                    float dh = std::fabs(M.h[c1] - M.h[c2]);
                    if (dh > 8.f) continue;
                    float sc = (1.f / (1.f + 0.08f * rw)) * (1.f - dh / 10.f) + 0.15f * hashf(i1, k1, M.params.seed + 83);
                    cc.push_back({sc, i1, k1});
                }
            }
            std::sort(cc.begin(), cc.end(), [](const Cand& a, const Cand& b) { return a.s > b.s; });
            int placed = 0;
            for (const Cand& c : cc) {
                if (placed >= S.maxCrossings) break;
                if (!farFromAll(X(c.i), Z(c.k), 380.f, S.crossingSpacing, NodeCrossing, 320.f)) continue;
                addPoi(X(c.i), Z(c.k), NodeCrossing);
                ++placed;
            }
        }
        M.stats.pois = int(M.pois.size());
    }
    if (M.towns.size() < 2) return;

    // ---------------------------------------------------------------- stage B: the hero climb
    // From a foothill anchor up the massif's broadest spur to the summit dome, in switchbacks,
    // ending in a turnaround loop round the top (no dead end, no second road down a cliff).
    ClimbResult climb;
    bool haveClimb = false;
    const float loopR = 52.f;
    if (M.hasOcean && M.hasHero) {
        const float lk = std::clamp(M.params.size / 10240.f, 0.5f, 2.f);
        const float peak = M.heroH;
        const float baseH = std::max(25.f, 0.07f * peak);
        struct Ray { float score, x, z, h; };
        std::vector<Ray> rays;
        for (int a = 0; a < 24; ++a) {
            float ang = 2 * PI * a / 24;
            float cx = std::cos(ang), cz = std::sin(ang);
            float lastX = M.heroX, lastZ = M.heroZ, maxSl = 0, slSum = 0;
            int cnt = 0;
            bool found = false;
            for (float d = 120.f; d < 0.55f * M.params.size; d += 20.f) {
                float x = M.heroX + cx * d, z = M.heroZ + cz * d;
                if (!M.inside(x, z, 300.f)) break;
                int ci = int(std::lround((x - M.x0) / cell)), ck = int(std::lround((z - M.z0) / cell));
                size_t c = R.id(ci, ck);
                if (R.sea[c] || R.lake[c] || R.coastD[c] < 120.f) break;
                maxSl = std::max(maxSl, R.slopeG[c]);
                slSum += R.slopeG[c];
                ++cnt;
                lastX = x; lastZ = z;
                if (M.h[c] <= baseH + 0.04f * (peak - baseH) && d > 900.f * std::sqrt(lk)) { found = true; break; }
            }
            if (!cnt) continue;
            float hEnd = M.height(lastX, lastZ);
            float gain = peak - hEnd;
            if (gain < 0.45f * peak) continue;
            // near a town is best (the climb starts where people are); not up a cliff
            float town = 1e9f;
            for (const Town& t : M.towns) town = std::min(town, std::hypot(t.x - lastX, t.z - lastZ));
            // and near the harbour hub (the summit challenge starts and ends there)
            float hubD = M.towns.empty() ? 0.f : std::hypot(M.towns[0].x - lastX, M.towns[0].z - lastZ);
            float sc = gain / peak - 0.6f * std::max(0.f, maxSl - 0.45f) - 0.25f * sstep(400.f, 2500.f, town) - 0.35f * sstep(1500.f, 5000.f, hubD) +
                       (found ? 0.2f : 0.f) + 0.1f * hashf(a, 0, M.params.seed + 401);
            rays.push_back({sc, lastX, lastZ, hEnd});
        }
        std::sort(rays.begin(), rays.end(), [](const Ray& a, const Ray& b) { return a.score > b.score; });
        if (std::getenv("WMAP_PROFILE")) std::printf("    hero summit (%.0f, %.0f) %.0f m: %zu rays\n", M.heroX, M.heroZ, M.heroH, rays.size());
        float bestQ = -1e9f;
        // up to three rounds over the best five feet: then a little steeper, then steeper again
        // (14 % ramps, rougher ground) - better a hard climb than switchbacks piled on each other
        const size_t perRound = std::min<size_t>(rays.size(), 5);
        for (size_t qq = 0; qq < perRound * 3 && !haveClimb; ++qq) {
            const size_t q = qq % perRound;
            const float relax = float(qq / perRound);
            ClimbResult cr;
            if (!climbRoute(R, M, rays[q].x, rays[q].z, M.heroX, M.heroZ, loopR + 14.f, cr, relax) || cr.pts.size() < 20) {
                if (std::getenv("WMAP_PROFILE")) std::printf("    hero climb try %zu from (%.0f, %.0f) %.0f m: no route\n", q, rays[q].x, rays[q].z, rays[q].h);
                continue;
            }
            float len = 5.f * float(cr.pts.size());
            float gain = peak - rays[q].h;
            if (float clr = selfClearance(cr.pts, 150.f); clr < CLIMB_CLEAR) {
                if (std::getenv("WMAP_PROFILE")) std::printf("    hero climb try %zu: tiers only %.0f m apart, rejected (%.1f km, %zu hairpins)\n", q, clr, len / 1000, cr.hairpinAt.size());
                continue;
            }
            float quality = gain / 100.f - 0.002f * std::max(0.f, cr.cost - 1.6f * len) - 0.15f * float(cr.hairpinAt.size() > 18 ? cr.hairpinAt.size() - 18 : 0);
            if (std::getenv("WMAP_PROFILE")) std::printf("    hero climb try %zu: %.1f km, +%.0f m, %zu hairpins, cost %.0f\n", q, len / 1000, gain, cr.hairpinAt.size(), cr.cost);
            if (quality > bestQ) { bestQ = quality; climb = cr; haveClimb = true; }
        }
        // a crown too steep for any road: the climb tops out on the highest gentle shoulder
        // instead (the summit loop, the observatory and the KOM banner go there)
        if (!haveClimb && !rays.empty()) {
            struct Sh { float s, x, z, h; };
            std::vector<Sh> sh;
            const int rr = int(1100.f / cell);
            const int hi0 = int(std::lround((M.heroX - M.x0) / cell)), hk0 = int(std::lround((M.heroZ - M.z0) / cell));
            for (int k = std::max(2, hk0 - rr); k <= std::min(n - 3, hk0 + rr); ++k)
                for (int i = std::max(2, hi0 - rr); i <= std::min(n - 3, hi0 + rr); ++i) {
                    size_t c = R.id(i, k);
                    float h = M.h[c];
                    if (h < 0.62f * peak || R.sea[c] || R.lake[c]) continue;
                    float sl = 0;   // the slope round about (room for a loop)
                    for (int dk = -2; dk <= 2; ++dk)
                        for (int di = -2; di <= 2; ++di) sl = std::max(sl, R.slopeG[R.id(i + di, k + dk)]);
                    if (sl > 0.30f) continue;
                    sh.push_back({h - 260.f * sl, M.x0 + i * cell, M.z0 + k * cell, h});
                }
            std::sort(sh.begin(), sh.end(), [](const Sh& a, const Sh& b) { return a.s > b.s; });
            if (std::getenv("WMAP_PROFILE")) std::printf("    hero shoulders: %zu (best %.0f m)\n", sh.size(), sh.empty() ? 0.f : sh[0].h);
            for (float cap : {0.88f, 0.78f, 0.68f}) {
                if (haveClimb) break;
                const Sh* pick = nullptr;
                for (const Sh& c : sh) if (c.h <= cap * peak) { pick = &c; break; }
                if (!pick) continue;
                for (size_t q = 0; q < std::min<size_t>(rays.size(), 3) && !haveClimb; ++q) {
                    ClimbResult cr;
                    if (!climbRoute(R, M, rays[q].x, rays[q].z, pick->x, pick->z, loopR + 14.f, cr, 2.f) || cr.pts.size() < 20) continue;
                    if (selfClearance(cr.pts, 150.f) < CLIMB_CLEAR) continue;
                    if (std::getenv("WMAP_PROFILE")) std::printf("    hero climb to the shoulder (%.0f, %.0f) %.0f m: %.1f km, %zu hairpins\n", pick->x, pick->z, pick->h, 5.f * cr.pts.size() / 1000, cr.hairpinAt.size());
                    climb = cr;
                    haveClimb = true;
                    M.heroX = pick->x; M.heroZ = pick->z; M.heroH = pick->h;
                }
            }
        }
        // still nothing: the climb tops out wherever the road can cleanly get to (the highest point
        // with room for the summit loop), if that's still a proper mountain climb
        if (!haveClimb && !rays.empty()) {
            ClimbResult best;
            float bestH = 0.6f * peak;
            for (size_t q = 0; q < std::min<size_t>(rays.size(), 3); ++q) {
                ClimbResult cr;
                if (!climbRoute(R, M, rays[q].x, rays[q].z, M.heroX, M.heroZ, loopR + 14.f, cr, 2.f, loopR) || cr.pts.size() < 20) continue;
                if (selfClearance(cr.pts, 150.f) < CLIMB_CLEAR) continue;
                auto [ex, ez] = cr.pts.back();
                if (M.height(ex, ez) > bestH) { bestH = M.height(ex, ez); best = cr; }
            }
            if (!best.pts.empty()) {
                auto [ex, ez] = best.pts.back();
                auto [px, pz] = best.pts[best.pts.size() - 2];
                float dx = ex - px, dz = ez - pz, dlen = std::max(1e-3f, std::hypot(dx, dz));
                climb = best;
                haveClimb = true;
                M.heroX = ex + dx / dlen * loopR; M.heroZ = ez + dz / dlen * loopR; M.heroH = M.height(M.heroX, M.heroZ);
                if (std::getenv("WMAP_PROFILE")) std::printf("    hero climb tops out at %.0f m: %.1f km, %zu hairpins\n", M.heroH, 5.f * best.pts.size() / 1000, best.hairpinAt.size());
            }
        }
        if (haveClimb) {
            // the foot of the climb is a place: an existing village if one is close, else a hamlet
            float fx = climb.pts.front().first, fz = climb.pts.front().second;
            bool nearTown = false;
            for (const Town& t : M.towns) nearTown |= std::hypot(t.x - fx, t.z - fz) < 60.f;
            if (!nearTown) M.pois.push_back({fx, fz, M.height(fx, fz), NodeHamlet, -1, ""});
            M.pois.push_back({M.heroX, M.heroZ, M.heroH, NodeSummit, -1, ""});
            M.stats.hairpins = int(climb.hairpinAt.size());
        }
    }
    // the climb's foot gets a name like any hamlet; the summit is named after the island's mountain
    for (Poi& p : M.pois) {
        if (!p.name.empty()) continue;
        if (p.type == NodeSummit) {
            static const char* S0[] = {"Ben Varra", "Mount Tallis", "Mount Aurora", "Cairn Mhor", "High Fell"};
            static const char* S1[] = {"Monte Sol", "Pico Alto", "Monte Corvo", "Pico do Mar", "Monte Leone"};
            static const char* S2[] = {"Pic de Lune", "Mont Ventoux Nuevo", "Weisshorn", "Alpe Grande", "Piz Clair"};
            static const char* S3[] = {"Cerro Blanco", "Mount Caldera", "Mount Ember", "Cerro Rojo", "Sunstone Peak"};
            const char** S[4] = {S0, S1, S2, S3};
            int st = M.hasOcean ? nameStyle(M, p.x, p.z) : 0;
            // the summit itself is cold; name the mountain by its foothills' country
            if (st == 2) st = M.towns.empty() ? 2 : nameStyle(M, M.towns[0].x, M.towns[0].z) == 0 ? 2 : nameStyle(M, M.towns[0].x, M.towns[0].z);
            p.name = S[st][rng() % 5];
        } else if (p.type == NodeHamlet) {
            p.name = poiName(rng, NodeHamlet);
        }
    }
    if (progress) progress("roads", 0.75f);

    // ---------------------------------------------------------------- unified sites & planned graph
    // Build a Delaunay triangulation over all towns and terrain-derived POIs, extract a
    // terrain-weighted MST backbone, add loop-closing edges for cycling variety, and assign
    // the 4 road classes (Primary, Secondary, Lane, Gravel).
    struct Site {
        float x, z, y;
        NodeType type;
        int townIdx = -1;
        int poiIdx = -1;
        std::string name;
    };
    std::vector<Site> sites;
    sites.reserve(M.towns.size() + M.pois.size());
    for (size_t i = 0; i < M.towns.size(); ++i)
        sites.push_back({M.towns[i].x, M.towns[i].z, M.towns[i].y, M.towns[i].rank >= 2 ? NodeTown : NodeVillage, int(i), -1, M.towns[i].name});
    for (size_t i = 0; i < M.pois.size(); ++i) {
        if (M.pois[i].type == NodeSummit) continue;   // reached only by the hero climb
        sites.push_back({M.pois[i].x, M.pois[i].z, M.pois[i].y, M.pois[i].type, -1, int(i), M.pois[i].name});
    }

    const int P = int(sites.size());
    struct E { int a, b; float len, weight; int cls; bool tree = false; int mode = 0; uint8_t flags = 0; };
    std::vector<std::pair<float, float>> sPts;
    sPts.reserve(P);
    for (const Site& s : sites) sPts.push_back({s.x, s.z});
    auto delEdges = delaunayEdges(sPts);

    std::vector<E> candEdges;
    candEdges.reserve(delEdges.size());
    for (auto [a, b] : delEdges) {
        float len = std::hypot(sites[a].x - sites[b].x, sites[a].z - sites[b].z);
        float dh = std::fabs(sites[a].y - sites[b].y);
        // Sample along the straight chord to detect intervening mountain ridges or lakes
        float maxMid = std::max(sites[a].y, sites[b].y);
        int lakeHits = 0;
        for (int s = 1; s <= 7; ++s) {
            float f = float(s) / 8.f;
            float px = lerpf(sites[a].x, sites[b].x, f), pz = lerpf(sites[a].z, sites[b].z, f);
            maxMid = std::max(maxMid, M.height(px, pz));
            int ci = std::clamp(int(std::lround((px - M.x0) / cell)), 0, n - 1);
            int ck = std::clamp(int(std::lround((pz - M.z0) / cell)), 0, n - 1);
            if (R.lake[R.id(ci, ck)]) ++lakeHits;
        }
        float ridgeBump = std::max(0.f, maxMid - std::max(sites[a].y, sites[b].y));
        float gradeW = 1.f + 4.5f * (dh + 1.8f * ridgeBump) / std::max(100.f, len) + 0.35f * lakeHits;
        bool majorA = sites[a].type == NodeTown || sites[a].type == NodeVillage;
        bool majorB = sites[b].type == NodeTown || sites[b].type == NodeVillage;
        float typeW = (majorA && majorB) ? 0.85f : (majorA || majorB ? 1.0f : 1.15f);
        candEdges.push_back({a, b, len, len * gradeW * typeW, RoadSecondary, false});
    }
    std::sort(candEdges.begin(), candEdges.end(), [](const E& x, const E& y) { return x.weight < y.weight; });

    // 1. MST backbone
    std::vector<int> uf(P);
    std::iota(uf.begin(), uf.end(), 0);
    std::function<int(int)> find = [&](int x) { return uf[x] == x ? x : uf[x] = find(uf[x]); };
    std::vector<E> links;
    std::vector<E> extras;
    std::vector<std::vector<std::pair<int, float>>> adj(P);
    for (E e : candEdges) {
        int ra = find(e.a), rb = find(e.b);
        if (ra != rb) {
            uf[ra] = rb;
            e.tree = true;
            links.push_back(e);
            adj[e.a].push_back({e.b, e.len});
            adj[e.b].push_back({e.a, e.len});
        } else if (e.len <= S.maxLink) {
            extras.push_back(e);
        }
    }

    // 2. Loop-quality extra edges: close meaningful loops (detour ratio >= 1.55) and give
    // leaf sites (viewpoints, hamlets, landmarks) a second exit so the network has rich loops.
    auto graphDist = [&](int src, int dst) {
        std::vector<float> d(P, 1e30f);
        using QE = std::pair<float, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        d[src] = 0.f;
        pq.push({0.f, src});
        while (!pq.empty()) {
            auto [cd, u] = pq.top();
            pq.pop();
            if (u == dst) return cd;
            if (cd > d[u]) continue;
            for (auto [v, w] : adj[u])
                if (cd + w < d[v]) { d[v] = cd + w; pq.push({d[v], v}); }
        }
        return 1e30f;
    };
    const int maxDeg = M.hasOcean ? 4 : (S.compact ? 3 : 4);
    for (E e : extras) {
        int da = int(adj[e.a].size()), db = int(adj[e.b].size());
        if (da >= maxDeg || db >= maxDeg) continue;
        // Don't force a second destructive road up a steep mountain just to add a loop
        float avgGrade = std::fabs(sites[e.a].y - sites[e.b].y) / std::max(100.f, e.len);
        if (avgGrade > 0.095f) continue;
        float gd = graphDist(e.a, e.b);
        bool settleLeaf = (da == 1 && (sites[e.a].type == NodeTown || sites[e.a].type == NodeVillage || sites[e.a].type == NodeHamlet)) ||
                          (db == 1 && (sites[e.b].type == NodeTown || sites[e.b].type == NodeVillage || sites[e.b].type == NodeHamlet));
        bool goodLoop = gd >= e.len * (M.hasOcean ? 1.6f : 1.90f);
        if ((settleLeaf && gd > e.len * 1.35f) || goodLoop) {
            links.push_back(e);
            adj[e.a].push_back({e.b, e.len});
            adj[e.b].push_back({e.a, e.len});
        }
    }

    // 3. Assign the 4 road classes (Primary, Secondary, Lane, Gravel)
    // Shortest paths between Towns (rank 2) form the Primary road backbone.
    std::vector<std::vector<std::pair<int, int>>> eAdj(P);
    for (int i = 0; i < int(links.size()); ++i) {
        eAdj[links[i].a].push_back({links[i].b, i});
        eAdj[links[i].b].push_back({links[i].a, i});
    }
    std::vector<uint8_t> isPrimary(links.size(), 0);
    std::vector<int> majorSites;
    for (int i = 0; i < P; ++i) if (sites[i].type == NodeTown) majorSites.push_back(i);
    if (majorSites.size() < 2) {
        for (int i = 0; i < P && majorSites.size() < 3; ++i)
            if (sites[i].type == NodeVillage) majorSites.push_back(i);
    }
    for (size_t i = 0; i < majorSites.size(); ++i) {
        int src = majorSites[i];
        std::vector<float> d(P, 1e30f);
        std::vector<int> viaE(P, -1), viaN(P, -1);
        using QE = std::pair<float, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        d[src] = 0.f;
        pq.push({0.f, src});
        while (!pq.empty()) {
            auto [cd, u] = pq.top();
            pq.pop();
            if (cd > d[u]) continue;
            for (auto [v, ei] : eAdj[u]) {
                float w = links[ei].weight;
                if (cd + w < d[v]) { d[v] = cd + w; viaE[v] = ei; viaN[v] = u; pq.push({d[v], v}); }
            }
        }
        for (size_t j = i + 1; j < majorSites.size(); ++j) {
            int cur = majorSites[j];
            while (cur != src && viaE[cur] >= 0) {
                isPrimary[viaE[cur]] = 1;
                cur = viaN[cur];
            }
        }
    }
    for (size_t i = 0; i < links.size(); ++i) {
        E& e = links[i];
        NodeType ta = sites[e.a].type, tb = sites[e.b].type;
        auto isSettle = [](NodeType t) { return t == NodeTown || t == NodeVillage; };
        auto isInfra = [](NodeType t) { return t == NodeTown || t == NodeVillage || t == NodeCrossing || t == NodePass; };
        if (isPrimary[i]) e.cls = RoadPrimary;
        else if (ta == NodeViewpoint || tb == NodeViewpoint ||
                 ((ta == NodeLandmark || tb == NodeLandmark) && !isSettle(ta) && !isSettle(tb)) ||
                 ((ta == NodePass || tb == NodePass) && !isSettle(ta) && !isSettle(tb)))
            e.cls = RoadGravel;
        else if (isInfra(ta) && isInfra(tb))
            e.cls = RoadSecondary;
        else
            e.cls = RoadLane;
    }
    // Primary first, then Secondary, Lane, Gravel — shortest first within each class
    std::stable_sort(links.begin(), links.end(), [](const E& x, const E& y) {
        return x.cls != y.cls ? x.cls < y.cls : x.len < y.len;
    });

    // ---------------------------------------------------------------- route them
    std::vector<Proto> protos;
    std::vector<int> built(P);
    std::iota(built.begin(), built.end(), 0);
    std::function<int(int)> bfind = [&](int x) { return built[x] == x ? x : built[x] = bfind(built[x]); };
    auto lay = [&](const E& e, const std::vector<int>& path) {
        // split into runs of new road; where it runs along an existing road it reuses it
        std::vector<int> run;
        int joinFrom = -1;
        bool fresh = false;
        auto flush = [&](int joinTo, bool endsAtTown) {
            if (run.size() >= 2) {
                Proto p;
                p.cls = e.cls;
                p.flags = e.flags;
                p.joinA = joinFrom; p.joinB = joinTo;
                if (joinFrom < 0) p.townA = sites[e.a].townIdx;
                if (endsAtTown) p.townB = sites[e.b].townIdx;
                for (int c : run) p.pts.push_back({X(c % n), Z(c / n), M.h[c]});
                if (joinFrom >= 0 && joinTo == joinFrom && polyLen(p.pts) < 120.f) { run.clear(); return; }
                if (joinFrom >= 0 && joinTo >= 0 && polyLen(p.pts) < 68.f) { run.clear(); return; }
                int rid = int(protos.size());
                R.mark(run, rid);
                protos.push_back(std::move(p));
            }
            run.clear();
        };
        for (size_t j = 0; j < path.size(); ++j) {
            int c = path[j];
            int owner = R.roadOf[c];
            if (owner >= 0) {
                if (fresh) { run.push_back(c); flush(owner, false); }
                run.clear();
                run.push_back(c);
                joinFrom = owner;
                fresh = false;
            } else {
                run.push_back(c);
                fresh = true;
            }
        }
        if (fresh) flush(-1, true);
        built[bfind(e.a)] = bfind(e.b);
    };
    auto cellOf = [&](const Site& T) {
        return int(R.id(std::clamp(int(std::lround((T.x - M.x0) / cell)), 1, n - 2),
                        std::clamp(int(std::lround((T.z - M.z0) / cell)), 1, n - 2)));
    };
    // ---- stage B (laid first: everything else joins it, nothing runs over it)
    if (haveClimb) {
        auto toCells = [&](const std::vector<RoadPt>& pts) {
            std::vector<int> cs;
            for (const RoadPt& q : pts) {
                int c = int(R.id(std::clamp(int(std::lround((q.x - M.x0) / cell)), 1, n - 2), std::clamp(int(std::lround((q.z - M.z0) / cell)), 1, n - 2)));
                if (cs.empty() || cs.back() != c) cs.push_back(c);
            }
            return cs;
        };
        Proto cp;
        cp.cls = RoadSecondary;
        cp.flags = RoadProtected | RoadClimb;
        for (auto [x, z] : climb.pts) cp.pts.push_back({x, z, M.height(x, z)});
        // run on to the loop: the entry is the point of the summit circle nearest the end
        float ex = cp.pts.back().x - M.heroX, ez = cp.pts.back().z - M.heroZ, el = std::max(1.f, std::hypot(ex, ez));
        float ea = std::atan2(ez, ex);
        float Ex = M.heroX + ex / el * loopR, Ez = M.heroZ + ez / el * loopR;
        {
            float lx = cp.pts.back().x, lz = cp.pts.back().z, L = std::hypot(Ex - lx, Ez - lz);
            int N = int(std::ceil(L / 5.f));
            for (int q = 1; q <= N; ++q) cp.pts.push_back({lerpf(lx, Ex, float(q) / N), lerpf(lz, Ez, float(q) / N), 0.f});
        }
        R.mark(toCells(cp.pts), int(protos.size()));
        protos.push_back(cp);
        // the turnaround loop: two halves round the dome, meeting at the far side (the summit node)
        for (int half = 0; half < 2; ++half) {
            Proto lp;
            lp.cls = RoadSecondary;
            lp.flags = RoadProtected | RoadSummitLoop;
            const int N = int(std::ceil(PI * loopR / 5.f));
            for (int q = 0; q <= N; ++q) {
                float a = half == 0 ? ea + PI * float(q) / N : ea + PI + PI * float(q) / N;
                float x = M.heroX + std::cos(a) * loopR, z = M.heroZ + std::sin(a) * loopR;
                lp.pts.push_back({x, z, M.height(x, z)});
            }
            R.mark(toCells(lp.pts), int(protos.size()));
            protos.push_back(lp);
        }
        float len = polyLen(protos[protos.size() - 3].pts);
        M.stats.heroLength = len;
        M.stats.heroGain = M.heroH - M.height(climb.pts.front().first, climb.pts.front().second);
    }
    // ---- stage A: the flat coastal ring through the harbour hub and the coastal villages
    if (M.hasOcean) {
        std::vector<int> ring;
        for (int t = 0; t < int(M.towns.size()); ++t) {
            int ci = std::clamp(int(std::lround((M.towns[t].x - M.x0) / cell)), 0, n - 1), ck = std::clamp(int(std::lround((M.towns[t].z - M.z0) / cell)), 0, n - 1);
            if (R.coastD[R.id(ci, ck)] < 750.f) ring.push_back(t);
        }
        // order round the island's centre of land
        double cxs = 0, czs = 0;
        int cnt = 0;
        for (int k = 0; k < n; k += 8)
            for (int i = 0; i < n; i += 8)
                if (!R.sea[R.id(i, k)]) { cxs += X(i); czs += Z(k); ++cnt; }
        float cx = cnt ? float(cxs / cnt) : 0.f, cz = cnt ? float(czs / cnt) : 0.f;
        std::sort(ring.begin(), ring.end(), [&](int a, int b) {
            return std::atan2(M.towns[a].z - cz, M.towns[a].x - cx) < std::atan2(M.towns[b].z - cz, M.towns[b].x - cx);
        });
        const int nr = int(ring.size());
        for (int q = 0; q < nr && nr >= 2; ++q) {
            int a = ring[q], b = ring[(q + 1) % nr];
            if (nr == 2 && q == 1) break;
            float d = std::hypot(M.towns[a].x - M.towns[b].x, M.towns[a].z - M.towns[b].z);
            float aa = std::atan2(M.towns[a].z - cz, M.towns[a].x - cx), ab = std::atan2(M.towns[b].z - cz, M.towns[b].x - cx);
            float gap = std::fabs(std::remainder(ab - aa, 2 * PI));
            if (std::getenv("WMAP_PROFILE")) std::printf("    ring %s - %s: %.1f km, gap %.2f\n", M.towns[a].name.c_str(), M.towns[b].name.c_str(), d / 1000, gap);
            if (d > 0.6f * M.params.size) continue;
            auto plenOfP = [&](const std::vector<int>& path) {
                float L = 0;
                for (size_t j = 1; j < path.size(); ++j) L += std::hypot(float(path[j] % n - path[j - 1] % n), float(path[j] / n - path[j - 1] / n)) * cell;
                return L;
            };
            std::vector<int> path;
            if (gap <= 1.9f) path = R.route(cellOf(sites[a]), cellOf(sites[b]), RoadPrimary, 1.6f, nullptr, 0.3f, 1);
            float plen = plenOfP(path);
            bool flatLeg = path.size() >= 2 && plen <= 2.3f * d;
            if (!flatLeg) {   // round a headland or over a col: an ordinary (rolling) road closes the ring
                path = R.route(cellOf(sites[a]), cellOf(sites[b]), RoadSecondary, 1.8f);
                plen = plenOfP(path);
                if (path.size() < 2 || plen > 2.6f * d) { if (std::getenv("WMAP_PROFILE")) std::printf("      no path\n"); continue; }
            }
            if (std::getenv("WMAP_PROFILE")) std::printf("      path %.1f km (%s)\n", plen / 1000, flatLeg ? "flat" : "rolling");
            E e{a, b, d, d, flatLeg ? RoadPrimary : RoadSecondary, true, flatLeg ? 1 : 0, uint8_t(flatLeg ? RoadCoastal : 0)};
            lay(e, path);
            if (flatLeg) M.stats.coastalKm += plen / 1000.f;
        }
    }
    // ---- stage A (cont.): the flat tempo loop - the hub and two or three plain villages, every
    // leg routed for flatness, closing a 9-16 km circuit on the alluvial plain
    if (M.hasOcean && !M.towns.empty()) {
        const float lk = std::clamp(M.params.size / 10240.f, 0.5f, 2.f);
        const int hub = 0;
        std::vector<int> flat;   // (site indices: villages, hamlets, crossings... anything low and level)
        for (int t = 1; t < int(sites.size()); ++t) {
            if (sites[t].type == NodeViewpoint || sites[t].type == NodePass) continue;
            int ci = std::clamp(int(std::lround((sites[t].x - M.x0) / cell)), 1, n - 2), ck = std::clamp(int(std::lround((sites[t].z - M.z0) / cell)), 1, n - 2);
            if (M.h[R.id(ci, ck)] <= 34.f && R.slopeG[R.id(ci, ck)] < 0.06f && std::hypot(sites[t].x - sites[hub].x, sites[t].z - sites[hub].z) < 5200.f * lk) flat.push_back(t);
        }
        std::map<std::pair<int, int>, std::pair<std::vector<int>, float>> legs;   // path, p95 grade
        auto leg = [&](int a, int b) -> const std::pair<std::vector<int>, float>& {
            auto key = std::make_pair(std::min(a, b), std::max(a, b));
            auto it = legs.find(key);
            if (it != legs.end()) return it->second;
            auto path = R.route(cellOf(sites[a]), cellOf(sites[b]), RoadPrimary, 1.6f, nullptr, 0.3f, 1);
            // grades over ~60 m (what the finished, smoothed road will ride), river crossings aside
            std::vector<float> gs;
            {
                std::vector<float> acc(path.size(), 0.f);
                for (size_t j = 1; j < path.size(); ++j) acc[j] = acc[j - 1] + std::hypot(float(path[j] % n - path[j - 1] % n), float(path[j] / n - path[j - 1] / n)) * cell;
                size_t q = 0;
                for (size_t j = 0; j < path.size(); ++j) {
                    while (q < path.size() && acc[q] - acc[j] < 60.f) ++q;
                    if (q >= path.size()) break;
                    bool wet = false;
                    for (size_t m = j; m <= q && !wet; ++m) wet = R.riverW[path[m]] > 0;
                    if (!wet) gs.push_back(std::fabs(R.hs[path[q]] - R.hs[path[j]]) / (acc[q] - acc[j]));
                }
            }
            std::sort(gs.begin(), gs.end());
            float p95 = gs.empty() ? 1.f : gs[gs.size() * 95 / 100];
            return legs.emplace(key, std::make_pair(path, path.size() < 2 ? 1.f : p95)).first->second;
        };
        auto plenOf = [&](const std::vector<int>& path) {
            float L = 0;
            for (size_t j = 1; j < path.size(); ++j) L += std::hypot(float(path[j] % n - path[j - 1] % n), float(path[j] / n - path[j - 1] / n)) * cell;
            return L;
        };
        float bestScore = -1e9f;
        std::vector<int> bestCycle;
        const float lo = 8000.f * lk, hi = 17000.f * lk;
        for (size_t i = 0; i < flat.size(); ++i)
            for (size_t j = i + 1; j < flat.size(); ++j) {
                int a = flat[i], b = flat[j];
                auto D = [&](int u, int v) { return std::hypot(sites[u].x - sites[v].x, sites[u].z - sites[v].z); };
                float per = D(hub, a) + D(a, b) + D(b, hub);
                if (per < 0.55f * lo || per > hi) continue;
                // (a cheap pre-score; the legs are only routed for promising triangles)
                float pre = -std::fabs(per - 0.5f * (lo + hi)) / 1000.f;
                if (pre < bestScore - 6.f) continue;
                const auto& l1 = leg(hub, a);
                const auto& l2 = leg(a, b);
                const auto& l3 = leg(b, hub);
                if (l1.first.size() < 2 || l2.first.size() < 2 || l3.first.size() < 2) continue;
                float P = plenOf(l1.first) + plenOf(l2.first) + plenOf(l3.first);
                float worst = std::max({l1.second, l2.second, l3.second});
                if (std::getenv("WMAP_PROFILE")) std::printf("      flat loop try %s-%s: %.1f km, p95 grades %.3f %.3f %.3f\n", sites[a].name.c_str(), sites[b].name.c_str(), P / 1000, l1.second, l2.second, l3.second);
                if (P < lo || P > hi * 1.15f || worst > 0.035f) continue;
                float sc = -std::fabs(P - 0.5f * (lo + hi)) / 1000.f - 60.f * worst;
                if (sc > bestScore) { bestScore = sc; bestCycle = {hub, a, b}; }
            }
        if (bestCycle.empty()) {   // no flat triangle: a quadrilateral of flat legs
            std::vector<int> good;
            for (int a : flat) if (leg(hub, a).second <= 0.035f && leg(hub, a).first.size() >= 2) good.push_back(a);
            for (size_t i = 0; i < good.size(); ++i)
                for (size_t j = 0; j < flat.size(); ++j)
                    for (size_t k = 0; k < good.size(); ++k) {
                        int a = good[i], b = flat[j], c = good[k];
                        if (a == b || b == c || a == c || a > c) continue;
                        auto D = [&](int u, int v) { return std::hypot(sites[u].x - sites[v].x, sites[u].z - sites[v].z); };
                        float per = D(hub, a) + D(a, b) + D(b, c) + D(c, hub);
                        if (per < 0.55f * lo || per > hi) continue;
                        const auto& l2 = leg(a, b);
                        if (l2.second > 0.035f || l2.first.size() < 2) continue;
                        const auto& l3 = leg(b, c);
                        if (l3.second > 0.035f || l3.first.size() < 2) continue;
                        float P = plenOf(leg(hub, a).first) + plenOf(l2.first) + plenOf(l3.first) + plenOf(leg(c, hub).first);
                        if (P < lo || P > hi * 1.15f) continue;
                        float worst = std::max({leg(hub, a).second, l2.second, l3.second, leg(c, hub).second});
                        float sc = -std::fabs(P - 0.5f * (lo + hi)) / 1000.f - 60.f * worst;
                        if (sc > bestScore) { bestScore = sc; bestCycle = {hub, a, b, c}; }
                    }
        }
        if (!bestCycle.empty()) {
            M.tempoWay.clear();
            for (int q : bestCycle) M.tempoWay.push_back({sites[q].x, sites[q].z});
            const int nc = int(bestCycle.size());
            for (int q = 0; q < nc; ++q) {
                int a = bestCycle[q], b = bestCycle[(q + 1) % nc];
                const auto& l = leg(a, b);
                E e{a, b, 0.f, 0.f, RoadPrimary, true, 1, uint8_t(RoadCoastal | RoadTempoLoop)};
                lay(e, l.first);
                M.stats.coastalKm += plenOf(l.first) / 1000.f;
            }
            if (std::getenv("WMAP_PROFILE")) std::printf("    flat loop: %s - %s - %s\n", sites[bestCycle[0]].name.c_str(), sites[bestCycle[1]].name.c_str(), sites[bestCycle[2]].name.c_str());
        } else if (std::getenv("WMAP_PROFILE")) std::printf("    flat loop: none (%zu flat places)\n", flat.size());
    }
    // how far a path's ground falls (or rises) faster than a road of grade gc can follow, over
    // any stretch of up to ~400 m: a cliff the road would have to fly off on an embankment
    auto cliffExcess = [&](const std::vector<int>& path, float gc) {
        std::vector<float> sd(path.size(), 0.f);
        for (size_t j = 1; j < path.size(); ++j) sd[j] = sd[j - 1] + std::hypot(float(path[j] % n - path[j - 1] % n), float(path[j] / n - path[j - 1] / n)) * cell;
        float worst = 0;
        for (size_t j = 0; j < path.size(); ++j)
            for (size_t k = j + 1; k < path.size() && sd[k] - sd[j] <= 400.f; ++k) {
                if (R.riverW[path[k]] > 0 || (!R.sea.empty() && R.sea[path[k]])) continue;
                worst = std::max(worst, std::fabs(M.h[path[k]] - M.h[path[j]]) - gc * (sd[k] - sd[j]));
            }
        return worst;
    };
    int done = 0;
    for (const E& e : links) {
        auto path = R.route(cellOf(sites[e.a]), cellOf(sites[e.b]), e.cls, 1.f, nullptr, 0.3f, e.mode);
        if (std::getenv("WMAP_PROFILE")) std::printf("    link %s-%s %.1f km cls %d: %zu cells\n", sites[e.a].name.c_str(), sites[e.b].name.c_str(), e.len / 1000, e.cls, path.size());
        if (progress) progress("roads", 0.75f + 0.15f * float(++done) / links.size());
        if (path.size() < 2) continue;
        if (!e.tree) {   // optional links that scar mountains, need excessive hairpins, or detour wildly aren't built
            int hairpins = 0, steepSteps = 0;
            float plen = 0;
            const float gmax = PROF[std::clamp(e.cls, 0, ROAD_CLASSES - 1)].gmax;
            for (size_t j = 1; j < path.size(); ++j) {
                float ds = std::hypot(float(path[j] % n - path[j - 1] % n), float(path[j] / n - path[j - 1] / n)) * cell;
                plen += ds;
                bool inRiver = R.riverW[path[j]] > 0 || R.riverW[path[j - 1]] > 0;
                if (!inRiver && ds > 1.f && std::fabs(M.h[path[j]] - M.h[path[j - 1]]) / ds > gmax * 1.05f) ++steepSteps;
                if (j + 1 < path.size()) {
                    float ax = float(path[j] % n - path[j - 1] % n), az = float(path[j] / n - path[j - 1] / n);
                    float bx = float(path[j + 1] % n - path[j] % n), bz = float(path[j + 1] / n - path[j] / n);
                    float c = (ax * bx + az * bz) / std::max(1e-3f, std::hypot(ax, az) * std::hypot(bx, bz));
                    hairpins += c < 0.35f;
                }
            }
            int maxHairpins = e.cls >= RoadLane ? 5 : 3;
            float maxDetour = e.cls >= RoadLane ? 2.2f : 1.9f;
            // Reject optional road if it would carve/tunnel deeply into a mountainside
            if (steepSteps > int(path.size()) / 12 + 2) continue;
            if (cliffExcess(path, PROF[std::clamp(e.cls, 0, ROAD_CLASSES - 1)].gc) > 18.f) continue;
            if (hairpins > maxHairpins || plen > maxDetour * e.len) continue;
        }
        lay(e, path);
    }
    // every place reachable: any site left on its own is joined to the nearest connected one
    // (with a wider search), until the network is one piece
    for (int pass = 0; pass < 3; ++pass) {
        std::map<int, int> size;
        for (int t = 0; t < P; ++t) size[bfind(t)]++;
        if (size.size() <= 1) break;
        int mainRoot = std::max_element(size.begin(), size.end(), [](auto& a, auto& b) { return a.second < b.second; })->first;
        for (int t = 0; t < P; ++t) {
            if (bfind(t) == mainRoot) continue;
            int best = -1;
            float bd = 1e30f;
            for (int u = 0; u < P; ++u)
                if (bfind(u) == mainRoot) {
                    float d = std::hypot(sites[t].x - sites[u].x, sites[t].z - sites[u].z);
                    if (d < bd) { bd = d; best = u; }
                }
            if (best < 0) continue;
            int fallbackCls = (sites[t].type == NodeViewpoint || sites[t].type == NodeLandmark) ? RoadGravel : RoadLane;
            E e{t, best, bd, bd, fallbackCls, true};
            auto path = R.route(cellOf(sites[t]), cellOf(sites[best]), fallbackCls, 2.5f);
            if (path.size() >= 2) lay(e, path);
        }
    }

    // ---------------------------------------------------------------- stage D: the white roads
    // A coherent gravel sector: a new 4-12 km track between two places of the network, across a
    // forest bench, a highland shelf or the dry leeward mesa, touching no other road on the way
    // (so it is one continuous sector, joined to the paved roads at both ends).
    if (M.hasOcean) {
        const float lk = std::clamp(M.params.size / 10240.f, 0.5f, 2.f);
        const size_t NN = size_t(n) * n;
        struct GC { float s; int a, b; };
        std::vector<GC> gcs;
        for (int a = 0; a < P; ++a)
            for (int b = a + 1; b < P; ++b) {
                float d = std::hypot(sites[a].x - sites[b].x, sites[a].z - sites[b].z);
                if (d < 2200.f * lk || d > 6500.f * lk) continue;
                // scenic interior country along the way: woods, highland, the dry bench; not the coast
                float sc = 0;
                int cnt = 0;
                for (int q = 1; q < 8; ++q) {
                    float x = lerpf(sites[a].x, sites[b].x, q / 8.f), z = lerpf(sites[a].z, sites[b].z, q / 8.f);
                    int ci = std::clamp(int(std::lround((x - M.x0) / cell)), 0, n - 1), ck = std::clamp(int(std::lround((z - M.z0) / cell)), 0, n - 1);
                    size_t c = R.id(ci, ck);
                    if (R.sea[c] || R.lake[c]) { sc -= 3.f; continue; }
                    float w[BIOMES];
                    M.biomeAt(x, z, w);
                    sc += w[Forest] + w[Boreal] + w[Steppe] + w[Savanna] + w[Scrub] + w[Badlands] - 0.5f * w[Wetland] - 0.8f * w[Alpine];
                    sc += 0.5f * sstep(200.f, 900.f, R.coastD[c]);
                    sc -= 2.f * std::max(0.f, R.slopeG[c] - 0.25f);
                    ++cnt;
                }
                if (cnt) gcs.push_back({sc / cnt + 0.1f * hashf(a, b, M.params.seed + 501), a, b});
            }
        std::sort(gcs.begin(), gcs.end(), [](const GC& x, const GC& y) { return x.s > y.s; });
        int tried = 0;
        for (const GC& g : gcs) {
            if (++tried > 6) break;
            int ca = cellOf(sites[g.a]), cb = cellOf(sites[g.b]);
            std::vector<uint8_t> clean(NN, 0);
            for (size_t c = 0; c < NN; ++c) {
                if (R.roadOf[c] < 0) continue;
                float x = X(int(c % n)), z = Z(int(c / n));
                if (std::hypot(x - sites[g.a].x, z - sites[g.a].z) < 90.f || std::hypot(x - sites[g.b].x, z - sites[g.b].z) < 90.f) continue;
                clean[c] = 1;
            }
            clean[ca] = clean[cb] = 0;
            auto path = R.route(ca, cb, RoadGravel, 1.8f, &clean, 1.f);
            float plen = 0;
            for (size_t j = 1; j < path.size(); ++j) plen += std::hypot(float(path[j] % n - path[j - 1] % n), float(path[j] / n - path[j - 1] / n)) * cell;
            if (path.size() < 2 || plen < 3500.f * lk || plen > 12500.f * lk) continue;
            E e{g.a, g.b, plen, plen, RoadGravel, true, 0, uint8_t(RoadGravelSector | RoadProtected)};
            lay(e, path);
            M.stats.gravelKm = plen / 1000.f;
            if (std::getenv("WMAP_PROFILE")) std::printf("    gravel sector %s - %s: %.1f km\n", sites[g.a].name.c_str(), sites[g.b].name.c_str(), plen / 1000);
            break;
        }
    }

    // ---------------------------------------------------------------- town street loops
    // Give major towns (rank 2) a small cobbled side-street loop / market-square bypass
    // anchored to their main road, so riding into a town offers real town junctions.
    {
        auto cellOk = [&](float x, float z, float refY) {
            int ci = int(std::lround((x - M.x0) / cell)), ck = int(std::lround((z - M.z0) / cell));
            if (ci < 4 || ck < 4 || ci >= n - 4 || ck >= n - 4) return false;
            size_t c = R.id(ci, ck);
            if (R.lake[c] || R.riverW[c] > 0) return false;
            return std::fabs(M.h[c] - refY) < 10.f;
        };
        for (size_t ti = 0; ti < M.towns.size(); ++ti) {
            const Town& T = M.towns[ti];
            if (T.rank < 2) continue;
            // find a proto road starting/ending near this town
            int anchorR = -1;
            bool atStart = true;
            for (size_t r = 0; r < protos.size(); ++r) {
                if (protos[r].pts.size() < 6) continue;
                if (std::hypot(protos[r].pts.front().x - T.x, protos[r].pts.front().z - T.z) < 40.f) {
                    anchorR = int(r); atStart = true; break;
                }
                if (std::hypot(protos[r].pts.back().x - T.x, protos[r].pts.back().z - T.z) < 40.f) {
                    anchorR = int(r); atStart = false; break;
                }
            }
            if (anchorR < 0) continue;
            const auto& Q = protos[anchorR].pts;
            // pick a point ~140 m along the anchor road to rejoin it (leaving room for clean junctions)
            float acc = 0, qLen = polyLen(Q);
            if (qLen < 300.f) continue;
            size_t jRejoin = 0;
            bool found = false;
            for (size_t s = 1; s < Q.size(); ++s) {
                size_t qi = atStart ? s : Q.size() - 1 - s;
                size_t qp = atStart ? qi - 1 : qi + 1;
                acc += std::hypot(Q[qi].x - Q[qp].x, Q[qi].z - Q[qp].z);
                if (acc >= 140.f && qLen - acc >= 140.f) { jRejoin = qi; found = true; break; }
            }
            if (!found) continue;
            const RoadPt& p0 = atStart ? Q.front() : Q.back();
            const RoadPt& p1 = Q[jRejoin];
            // ensure p1 isn't close to another proto's junction on Q
            bool nearOther = false;
            for (size_t r = 0; r < protos.size(); ++r) {
                if (int(r) == anchorR || protos[r].pts.empty()) continue;
                if (std::hypot(protos[r].pts.front().x - p1.x, protos[r].pts.front().z - p1.z) < 95.f ||
                    std::hypot(protos[r].pts.back().x - p1.x, protos[r].pts.back().z - p1.z) < 95.f) { nearOther = true; break; }
            }
            if (nearOther) continue;
            float dx = p1.x - p0.x, dz = p1.z - p0.z, dl = std::max(1e-3f, std::hypot(dx, dz));
            float nx = -dz / dl, nz = dx / dl;
            // try both sides of the road for a clean, flat square loop (~75 m deep, ~270 m long)
            for (float side : {1.f, -1.f}) {
                const float depth = 75.f * side;
                RoadPt c1{p0.x + dx * 0.15f + nx * depth, p0.z + dz * 0.15f + nz * depth, 0.f};
                RoadPt c2{p0.x + dx * 0.85f + nx * depth, p0.z + dz * 0.85f + nz * depth, 0.f};
                bool ok = cellOk(c1.x, c1.z, T.y) && cellOk(c2.x, c2.z, T.y) &&
                          cellOk(0.5f * (c1.x + c2.x), 0.5f * (c1.z + c2.z), T.y) &&
                          cellOk(0.5f * (p0.x + c1.x), 0.5f * (p0.z + c1.z), T.y) &&
                          cellOk(0.5f * (p1.x + c2.x), 0.5f * (p1.z + c2.z), T.y);
                if (!ok) continue;
                Proto st;
                st.cls = RoadLane;
                st.joinA = anchorR;
                st.joinB = anchorR;
                st.pts = {p0, c1, c2, p1};
                int rid = int(protos.size());
                std::vector<int> scells;
                for (const RoadPt& pt : st.pts) {
                    int ci = std::clamp(int(std::lround((pt.x - M.x0) / cell)), 1, n - 2);
                    int ck = std::clamp(int(std::lround((pt.z - M.z0) / cell)), 1, n - 2);
                    scells.push_back(int(R.id(ci, ck)));
                }
                R.mark(scells, rid);
                protos.push_back(std::move(st));
                break;
            }
        }
    }

    // ---------------------------------------------------------------- shape them, then the graph
    // Terrain-aware path simplification before spline smoothing: removes unnecessary A*
    // wiggles on flat/gentle ground while preserving hillside switchbacks and avoiding lakes.
    auto simplifyPath = [&](const std::vector<RoadPt>& pts, int cls) {
        if (pts.size() <= 3) return pts;
        const float gc = PROF[std::clamp(cls, 0, ROAD_CLASSES - 1)].gc;
        auto chordValid = [&](const RoadPt& a, const RoadPt& b) {
            float L = std::hypot(b.x - a.x, b.z - a.z);
            if (L < 1.f) return true;
            int steps = std::max(2, int(std::ceil(L / (cell * 1.2f))));
            float prevH = M.height(a.x, a.z);
            float ds = L / steps;
            for (int s = 1; s <= steps; ++s) {
                float f = float(s) / steps;
                float px = lerpf(a.x, b.x, f), pz = lerpf(a.z, b.z, f);
                int ci = std::clamp(int(std::lround((px - M.x0) / cell)), 0, n - 1);
                int ck = std::clamp(int(std::lround((pz - M.z0) / cell)), 0, n - 1);
                if (R.lake[R.id(ci, ck)]) return false;
                float curH = M.height(px, pz);
                if (std::fabs(curH - prevH) / ds > gc * 0.95f) return false;
                prevH = curH;
            }
            return true;
        };
        std::vector<uint8_t> keep(pts.size(), 0);
        keep.front() = keep.back() = 1;
        std::function<void(size_t, size_t)> dp = [&](size_t a, size_t b) {
            if (b <= a + 1) return;
            float maxD = 0.f;
            size_t best = a;
            float maxSlope = 0.f;
            for (size_t j = a + 1; j < b; ++j) {
                float t;
                float d = segDist(pts[j].x, pts[j].z, pts[a].x, pts[a].z, pts[b].x, pts[b].z, t);
                if (d > maxD) { maxD = d; best = j; }
                int ci = std::clamp(int(std::lround((pts[j].x - M.x0) / cell)), 1, n - 2);
                int ck = std::clamp(int(std::lround((pts[j].z - M.z0) / cell)), 1, n - 2);
                float sl = std::hypot(R.hs[R.id(ci + 1, ck)] - R.hs[R.id(ci - 1, ck)],
                                      R.hs[R.id(ci, ck + 1)] - R.hs[R.id(ci, ck - 1)]) / (2.f * cell);
                maxSlope = std::max(maxSlope, sl);
            }
            // Larger tolerance on flat plains (straightens needless wiggles), tight on mountain switchbacks
            float tol = maxSlope < 0.055f ? 22.f : (maxSlope < 0.09f ? 10.f : 4.5f);
            if (maxD > tol || !chordValid(pts[a], pts[b])) {
                if (best == a) best = (a + b) / 2;
                keep[best] = 1;
                dp(a, best);
                dp(best, b);
            }
        };
        dp(0, pts.size() - 1);
        std::vector<RoadPt> out;
        for (size_t j = 0; j < pts.size(); ++j) if (keep[j]) out.push_back(pts[j]);
        return out;
    };
    // (a function: it is rebuilt after the dead-end pass below adds roads)
    auto buildGraph = [&](std::vector<Proto> protos) {
        auto dryOk = [&](float x, float z) {
            int ci = std::clamp(int(std::lround((x - M.x0) / cell)), 0, n - 1);
            int ck = std::clamp(int(std::lround((z - M.z0) / cell)), 0, n - 1);
            return !R.lake[R.id(ci, ck)];
        };
        for (Proto& p : protos) {
            if (p.flags & (RoadClimb | RoadSummitLoop)) {   // engineered geometry: keep its arcs, just ease the lattice kinks
                if (p.flags & RoadClimb) { chaikin(p.pts, 1); p.pts = resample(p.pts, 5.f); }
                enforceMinRadius(p.pts, minRadiusFor(p.cls, p.flags), dryOk);
                continue;
            }
            p.pts = simplifyPath(p.pts, p.cls);
            chaikin(p.pts, 3);
            p.pts = resample(p.pts, 5.f);
            enforceMinRadius(p.pts, minRadiusFor(p.cls, p.flags), dryOk);
            if ((p.joinA >= 0 || p.joinB >= 0) && polyLen(p.pts) < 68.f) p.pts.clear();
        }
        // branch roads start exactly on the road they leave
        struct Split { int road; size_t seg; float t; float x, z; };
        std::vector<Split> splits;
        struct Taken { float along; size_t seg; float t, x, z; };
        std::vector<std::vector<Taken>> accepted(protos.size());
        for (size_t r = 0; r < protos.size(); ++r) {
            Proto& p = protos[r];
            for (int end = 0; end < 2; ++end) {
                int j = end == 0 ? p.joinA : p.joinB;
                if (j < 0 || j == int(r) || p.pts.size() < 3) continue;
                RoadPt& e = end == 0 ? p.pts.front() : p.pts.back();
                size_t seg;
                float t;
                float d = nearestOn(protos[j].pts, e.x, e.z, seg, t);
                if (d > 60.f) continue;
                const auto& a = protos[j].pts[seg];
                const auto& b = protos[j].pts[seg + 1];
                float sx = lerpf(a.x, b.x, t), sz = lerpf(a.z, b.z, t);
                // a junction a few metres from the other road's end is that end, and one a few
                // metres from another junction on that road is that junction (no stub roads)
                bool atEnd = false;
                {
                    const auto& Q = protos[j].pts;
                    float along = 0, total = polyLen(Q);
                    for (size_t q = 0; q < seg; ++q) along += std::hypot(Q[q + 1].x - Q[q].x, Q[q + 1].z - Q[q].z);
                    along += t * std::hypot(b.x - a.x, b.z - a.z);
                    if (along < 90.f) { sx = Q.front().x; sz = Q.front().z; atEnd = true; }
                    else if (total - along < 90.f) { sx = Q.back().x; sz = Q.back().z; atEnd = true; }
                    else {
                        for (const auto& ex : accepted[j])
                            if (std::fabs(ex.along - along) < 80.f) { seg = ex.seg; t = ex.t; sx = ex.x; sz = ex.z; along = ex.along; break; }
                        accepted[j].push_back({along, seg, t, sx, sz});
                    }
                }
                // ease the last stretch onto the junction
                float dx = sx - e.x, dz = sz - e.z;
                float accd = 0, easeLen = std::max(60.f, 2.5f * std::hypot(dx, dz));
                int N = int(p.pts.size());
                for (int q = 0; q < N; ++q) {
                    int qi = end == 0 ? q : N - 1 - q;
                    if (q > 0) {
                        int qp = end == 0 ? qi - 1 : qi + 1;
                        accd += std::hypot(p.pts[qi].x - p.pts[qp].x, p.pts[qi].z - p.pts[qp].z);
                    }
                    float f = 1.f - sstep(0.f, easeLen, accd);
                    if (f <= 0) break;
                    p.pts[qi].x += dx * f;
                    p.pts[qi].z += dz * f;
                }
                if (!atEnd) splits.push_back({j, seg, t, sx, sz});
            }
        }
        // ---------------------------------------------------------------- the network graph
        // split every road where another branches off it, then join ends into nodes
        std::vector<std::vector<std::pair<size_t, float>>> cuts(protos.size());
        for (const Split& sp : splits) cuts[sp.road].push_back({sp.seg, sp.t});
        M.roads.clear();
        M.nodes.clear();
        auto nodeAt = [&](float x, float z) {
            for (size_t i = 0; i < M.nodes.size(); ++i)
                if (std::hypot(M.nodes[i].x - x, M.nodes[i].z - z) < 6.f) return int(i);
            Node nd;
            nd.x = x; nd.z = z;
            M.nodes.push_back(nd);
            return int(M.nodes.size() - 1);
        };
        for (size_t r = 0; r < protos.size(); ++r) {
            const Proto& p = protos[r];
            if (p.pts.size() < 2) continue;
            auto cs = cuts[r];
            std::sort(cs.begin(), cs.end(), [](auto& a, auto& b) { return a.first < b.first || (a.first == b.first && a.second < b.second); });
            std::vector<RoadPt> cur;
            cur.push_back(p.pts[0]);
            size_t ci = 0;
            auto emit = [&]() {
                if (cur.size() < 2 || polyLen(cur) < 3.f) return;
                Road rd;
                rd.pts = cur;
                rd.cls = p.cls;
                rd.flags = p.flags;
                rd.length = polyLen(cur);
                M.roads.push_back(rd);
            };
            for (size_t j = 0; j + 1 < p.pts.size(); ++j) {
                while (ci < cs.size() && cs[ci].first == j) {
                    const auto& a = p.pts[j];
                    const auto& b = p.pts[j + 1];
                    float t = cs[ci].second;
                    RoadPt m{lerpf(a.x, b.x, t), lerpf(a.z, b.z, t), 0.f};
                    cur.push_back(m);
                    emit();
                    cur.clear();
                    cur.push_back(m);
                    ++ci;
                }
                cur.push_back(p.pts[j + 1]);
            }
            emit();
        }
        for (size_t r = 0; r < M.roads.size(); ++r) {
            Road& rd = M.roads[r];
            rd.pts = resample(rd.pts, 5.f);
            enforceMinRadius(rd.pts, minRadiusFor(rd.cls, rd.flags), dryOk);
            rd.length = polyLen(rd.pts);
            rd.a = nodeAt(rd.pts.front().x, rd.pts.front().z);
            rd.b = nodeAt(rd.pts.back().x, rd.pts.back().z);
            M.nodes[rd.a].roads.push_back(int(r));
            M.nodes[rd.b].roads.push_back(int(r));
        }
    };
    buildGraph(protos);

    // ---------------------------------------------------------------- no dead ends
    // Every road must lead on: a place joined by a single road (or any other end of the
    // network) gets a second road to another part of the network, far enough away by road
    // that it makes a real loop, leaving in a different direction from the road it has.
    // Then the graph is rebuilt, until no node has a single road.
    {
        const size_t NN = size_t(n) * n;
        auto cellAt = [&](float x, float z) {
            int i = std::clamp(int(std::lround((x - M.x0) / cell)), 1, n - 2), k = std::clamp(int(std::lround((z - M.z0) / cell)), 1, n - 2);
            return int(R.id(i, k));
        };
        auto nearestSite = [&](float x, float z) {
            int best = 0;
            float bd = 1e30f;
            for (int t = 0; t < P; ++t) {
                float d = std::hypot(sites[t].x - x, sites[t].z - z);
                if (d < bd) { bd = d; best = t; }
            }
            return best;
        };
        for (int iter = 0; iter < 5; ++iter) {
            std::vector<int> dead;
            for (size_t i = 0; i < M.nodes.size(); ++i)
                if (M.nodes[i].roads.size() == 1) dead.push_back(int(i));
            if (std::getenv("WMAP_PROFILE")) std::printf("    dead ends pass %d: %zu\n", iter, dead.size());
            if (dead.empty()) break;
            std::vector<uint8_t> fixedNode(M.nodes.size(), 0);
            bool added = false;
            for (int u : dead) {
                if (fixedNode[u]) continue;
                const Node& U0 = M.nodes[u];
                // road distance from u to every node
                std::vector<float> gd(M.nodes.size(), 1e30f);
                std::vector<int> viaRoad(M.nodes.size(), -1);
                {
                    using QE = std::pair<float, int>;
                    std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
                    gd[u] = 0;
                    q.push({0.f, u});
                    while (!q.empty()) {
                        auto [d, x] = q.top();
                        q.pop();
                        if (d > gd[x]) continue;
                        for (int r : M.nodes[x].roads) {
                            int y = M.roads[r].a == x ? M.roads[r].b : M.roads[r].a;
                            if (d + M.roads[r].length < gd[y]) { gd[y] = d + M.roads[r].length; viaRoad[y] = r; q.push({gd[y], y}); }
                        }
                    }
                }
                struct Cand { int v; float score; bool alongside; };
                std::vector<Cand> cands;
                for (size_t v = 0; v < M.nodes.size(); ++v) {
                    if (int(v) == u || M.nodes[v].roads.empty()) continue;
                    float eu = std::hypot(M.nodes[v].x - U0.x, M.nodes[v].z - U0.z);
                    if (eu < S.loopMin * 0.4f || eu > S.loopMax) continue;
                    // the loop it closes must be worth riding (not a short-cut across the stub's own bend)
                    if (gd[v] - eu < S.loopMin) continue;
                    float sc = eu * (M.nodes[v].roads.size() == 1 ? 0.6f : 1.f);
                    cands.push_back({int(v), sc, false});
                }
                std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.score < y.score; });
                auto isSettlementNode = [&](float x, float z) {
                    for (const Town& t : M.towns)
                        if (std::hypot(t.x - x, t.z - z) < 85.f) return true;
                    return false;
                };
                // (the foot of a designed road - the hero climb - must be joined, whatever the ground)
                bool uDesigned = false;
                for (int r : U0.roads) uDesigned |= (M.roads[r].flags & RoadProtected) != 0;
                const bool uIsTown = isSettlementNode(U0.x, U0.z) || uDesigned;
                // last resort ONLY when the whole network is a single road between two places:
                // never create parallel twin tracks alongside existing roads in a normal network
                if (M.roads.size() <= 2) {
                    for (size_t v = 0; v < M.nodes.size(); ++v) {
                        if (int(v) == u || M.nodes[v].roads.empty() || gd[v] > 1e29f) continue;
                        float eu = std::hypot(M.nodes[v].x - U0.x, M.nodes[v].z - U0.z);
                        if (eu < S.loopMin || eu > S.loopMax) continue;
                        cands.push_back({int(v), 1e6f + eu, true});
                    }
                }
                std::stable_sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.score < y.score; });
                // keep off the road u already has (the router's own cells for it, which can sit a
                // little off the smoothed line) for its first ~650 m, so the new one leaves another way
                auto ownersOf = [&](int r, float maxFromStart, bool fromA) {
                    std::set<int> own;
                    const auto& Q = M.roads[r].pts;
                    float acc = 0;
                    for (size_t j = 0; j < Q.size(); ++j) {
                        size_t qi = fromA ? j : Q.size() - 1 - j;
                        if (j) {
                            size_t qp = fromA ? qi - 1 : qi + 1;
                            acc += std::hypot(Q[qi].x - Q[qp].x, Q[qi].z - Q[qp].z);
                        }
                        if (acc > maxFromStart) break;
                        int c = cellAt(Q[qi].x, Q[qi].z), ci = c % n, ck = c / n;
                        for (int dk = -2; dk <= 2; ++dk)
                            for (int di = -2; di <= 2; ++di) {
                                int a2 = ci + di, b2 = ck + dk;
                                if (a2 >= 0 && b2 >= 0 && a2 < n && b2 < n && R.roadOf[R.id(a2, b2)] >= 0) own.insert(R.roadOf[R.id(a2, b2)]);
                            }
                    }
                    return own;
                };
                // mask cells owned by `own` lying between rmin and rmax of (x, z), and the smoothed line itself
                auto maskOwned = [&](std::vector<uint8_t>& av, const std::set<int>& own, float x, float z, float rmin, float rmax) {
                    int ci = cellAt(x, z) % n, ck = cellAt(x, z) / n;
                    int rad = int(rmax / cell) + 3;
                    for (int k = std::max(0, ck - rad); k <= std::min(n - 1, ck + rad); ++k)
                        for (int i = std::max(0, ci - rad); i <= std::min(n - 1, ci + rad); ++i) {
                            size_t c = R.id(i, k);
                            if (R.roadOf[c] < 0 || !own.count(R.roadOf[c])) continue;
                            float d = std::hypot(X(i) - x, Z(k) - z);
                            if (d >= rmin && d <= rmax) av[c] = 1;
                        }
                };
                std::vector<uint8_t> avoid(NN, 0);
                for (int r : U0.roads) {
                    bool fromA = M.roads[r].a == u;
                    auto own = ownersOf(r, 700.f, fromA);
                    maskOwned(avoid, own, U0.x, U0.z, 45.f, 650.f);
                    // and the smoothed line, as before
                    const auto& Q = M.roads[r].pts;
                    float acc = 0;
                    for (size_t j = 0; j < Q.size(); ++j) {
                        size_t qi = fromA ? j : Q.size() - 1 - j;
                        if (j) {
                            size_t qp = fromA ? qi - 1 : qi + 1;
                            acc += std::hypot(Q[qi].x - Q[qp].x, Q[qi].z - Q[qp].z);
                        }
                        if (acc > 650.f) break;
                        if (acc < 45.f) continue;
                        int c = cellAt(Q[qi].x, Q[qi].z), ci = c % n, ck = c / n;
                        for (int dk = -2; dk <= 2; ++dk)
                            for (int di = -2; di <= 2; ++di) {
                                int a2 = ci + di, b2 = ck + dk;
                                if (a2 >= 0 && b2 >= 0 && a2 < n && b2 < n) avoid[R.id(a2, b2)] = 1;
                            }
                    }
                }
                int cu = cellAt(U0.x, U0.z);
                avoid[cu] = 0;
                if (std::getenv("WMAP_PROFILE")) std::printf("      dead end %d (%.0f, %.0f): %zu candidates, town %d\n", u, U0.x, U0.z, cands.size(), U0.town);
                auto markRoad = [&](std::vector<uint8_t>& av, int r, float skipA, float skipB) {
                    const auto& Q = M.roads[r].pts;
                    float total = M.roads[r].length, acc = 0;
                    for (size_t j = 0; j < Q.size(); ++j) {
                        if (j) acc += std::hypot(Q[j].x - Q[j - 1].x, Q[j].z - Q[j - 1].z);
                        if (acc < skipA || total - acc < skipB) continue;
                        int c = cellAt(Q[j].x, Q[j].z), ci = c % n, ck = c / n;
                        for (int dk = -2; dk <= 2; ++dk)
                            for (int di = -2; di <= 2; ++di) {
                                int a2 = ci + di, b2 = ck + dk;
                                if (a2 >= 0 && b2 >= 0 && a2 < n && b2 < n) av[R.id(a2, b2)] = 1;
                            }
                    }
                };
                int tried = 0;
                for (size_t ci = 0; ci < cands.size() && tried < 6; ++ci) {
                    int v = cands[ci].v;
                    if (cands[ci].alongside && tried > 3) break;
                    ++tried;
                    std::vector<uint8_t> av2;
                    const std::vector<uint8_t>* use = &avoid;
                    if (cands[ci].alongside) {   // keep off every road of the existing way from u to v
                        av2 = avoid;
                        for (int x = v; x != u && viaRoad[x] >= 0;) {
                            int r = viaRoad[x];
                            int y = M.roads[r].a == x ? M.roads[r].b : M.roads[r].a;
                            markRoad(av2, r, y == u || x == u ? 45.f : 0.f, x == v || y == v ? 45.f : 0.f);
                            auto own = ownersOf(r, 1e9f, true);
                            float mx = 0.5f * (M.nodes[x].x + M.nodes[y].x), mz = 0.5f * (M.nodes[x].z + M.nodes[y].z);
                            std::vector<uint8_t> tmp(NN, 0);
                            maskOwned(tmp, own, mx, mz, 0.f, M.roads[r].length * 0.6f + 200.f);
                            for (size_t c = 0; c < NN; ++c)
                                if (tmp[c] && std::hypot(X(int(c % n)) - U0.x, Z(int(c / n)) - U0.z) > 45.f &&
                                    std::hypot(X(int(c % n)) - M.nodes[v].x, Z(int(c / n)) - M.nodes[v].z) > 45.f) av2[c] = 1;
                            x = y;
                        }
                        av2[cu] = 0;
                        use = &av2;
                    }
                    // a clean new road: first try touching no other road on the way (one piece, no
                    // braiding across the old one); then allow crossings; no discount for running along roads
                    const int cv = cellAt(M.nodes[v].x, M.nodes[v].z);
                    std::vector<uint8_t> clean(*use);
                    for (size_t c = 0; c < NN; ++c) {
                        if (R.roadOf[c] < 0) continue;
                        float x = X(int(c % n)), z = Z(int(c / n));
                        if (std::hypot(x - U0.x, z - U0.z) < 60.f || std::hypot(x - M.nodes[v].x, z - M.nodes[v].z) < 120.f) continue;
                        clean[c] = 1;
                    }
                    clean[cu] = 0;
                    clean[cv] = 0;
                    int loopCls = U0.roads.empty() ? RoadLane : std::max(int(RoadSecondary), M.roads[U0.roads[0]].cls);
                    auto path = R.route(cu, cv, loopCls, 2.5f, &clean, 1.f);
                    if (path.size() < 2) path = R.route(cu, cv, loopCls, 6.f, &clean, 1.f);
                    if (path.size() < 2) path = R.route(cu, cv, loopCls, 2.5f, use, 1.f);
                    if (path.size() < 2) path = R.route(cu, cv, loopCls, 6.f, use, 1.f);   // boxed in: search wider
                    if (path.size() < 2) continue;
                    // Don't carve a destructive second road across a mountain just to close a non-town spur:
                    // let the spur pruner drop it cleanly instead of scarring the hillside.
                    if (!uIsTown) {
                        int steepS = 0;
                        float plen = 0.f;
                        const float gmax = PROF[std::clamp(loopCls, 0, ROAD_CLASSES - 1)].gmax;
                        for (size_t j = 1; j < path.size(); ++j) {
                            float ds = std::hypot(float(path[j] % n - path[j - 1] % n), float(path[j] / n - path[j - 1] / n)) * cell;
                            plen += ds;
                            bool inRiver = R.riverW[path[j]] > 0 || R.riverW[path[j - 1]] > 0;
                            if (!inRiver && ds > 1.f && std::fabs(M.h[path[j]] - M.h[path[j - 1]]) / ds > gmax * 1.05f) ++steepS;
                        }
                        if (steepS > int(path.size()) / 14 + 1 || plen > 2.1f * std::hypot(M.nodes[v].x - U0.x, M.nodes[v].z - U0.z)) continue;
                        if (cliffExcess(path, PROF[std::clamp(loopCls, 0, ROAD_CLASSES - 1)].gc) > 18.f) continue;
                    }
                    E e{nearestSite(U0.x, U0.z), nearestSite(M.nodes[v].x, M.nodes[v].z), cands[ci].score, cands[ci].score, loopCls, true};
                    size_t before = protos.size();
                    lay(e, path);
                    if (std::getenv("WMAP_PROFILE")) {
                        std::printf("      path %zu cells, start owner %d, end owner %d, %zu new pieces:", path.size(), R.roadOf[path.front()], R.roadOf[path.back()], protos.size() - before);
                        for (size_t q = before; q < protos.size(); ++q) std::printf(" [%zu pts join %d/%d]", protos[q].pts.size(), protos[q].joinA, protos[q].joinB);
                        std::printf("\n");
                    }
                    fixedNode[u] = 1;
                    if (M.nodes[v].roads.size() == 1) fixedNode[v] = 1;
                    added = true;
                    if (std::getenv("WMAP_PROFILE")) std::printf("      dead end %d (%.0f, %.0f) -> node %d, %.1f km by road before\n", u, U0.x, U0.z, v, gd[v] / 1000);
                    break;
                }
            }
            if (!added) break;
            buildGraph(protos);
        }
        // last resort: a spur that could not be joined anywhere is taken out (back to its
        // junction), so what is left is all loops - unless that would leave no network at all
        {
            std::vector<int> deg(M.nodes.size(), 0);
            for (const Road& rd : M.roads) { deg[rd.a]++; deg[rd.b]++; }
            std::vector<uint8_t> gone(M.roads.size(), 0);
            std::vector<int> st;
            for (size_t i = 0; i < deg.size(); ++i) if (deg[i] == 1) st.push_back(int(i));
            while (!st.empty()) {
                int x = st.back();
                st.pop_back();
                if (deg[x] != 1) continue;
                for (int r : M.nodes[x].roads) {
                    if (gone[r]) continue;
                    if (M.roads[r].flags & RoadProtected) break;   // designed climbs and loops stay
                    gone[r] = 1;
                    int y = M.roads[r].a == x ? M.roads[r].b : M.roads[r].a;
                    deg[x]--;
                    if (--deg[y] == 1) st.push_back(y);
                    break;
                }
            }
            size_t kept = 0;
            for (size_t r = 0; r < gone.size(); ++r) kept += !gone[r];
            if (kept > 0 && kept < M.roads.size()) {
                if (std::getenv("WMAP_PROFILE")) std::printf("    pruned %zu spur roads that could not be looped\n", M.roads.size() - kept);
                std::vector<Road> roads;
                for (size_t r = 0; r < M.roads.size(); ++r) if (!gone[r]) roads.push_back(std::move(M.roads[r]));
                std::vector<int> remap(M.nodes.size(), -1);
                std::vector<Node> nodes;
                for (Road& rd : roads)
                    for (int* e : {&rd.a, &rd.b}) {
                        if (remap[*e] < 0) { remap[*e] = int(nodes.size()); Node nd = M.nodes[*e]; nd.roads.clear(); nodes.push_back(nd); }
                        *e = remap[*e];
                    }
                for (size_t r = 0; r < roads.size(); ++r) { nodes[roads[r].a].roads.push_back(int(r)); nodes[roads[r].b].roads.push_back(int(r)); }
                M.roads = std::move(roads);
                M.nodes = std::move(nodes);
            }
        }
    }

    // ---------------------------------------------------------------- profiles
    // The road lies on the land: the ground under it, lightly smoothed, held to a rideable
    // grade per class (10.5% primary .. 15.5% gravel). First relax node heights across the
    // graph so every road's endpoints are mutually reachable within its grade cap; then
    // profile each road inside that feasible corridor so every junction matches cleanly and
    // no step ever exceeds the class grade cap.
    struct Lift { float s, need, reach = 1e9f; };   // (reach: how far its ramps may run)
    std::vector<float> nodeY(M.nodes.size(), 0.f);
    // (in an ocean world no junction sits in the waves: the shore ones keep 1.8 m above the sea)
    const float nodeFloor = M.hasOcean ? M.seaLevel + 1.8f : -1e9f;
    for (size_t i = 0; i < M.nodes.size(); ++i) nodeY[i] = std::max(nodeFloor, M.height(M.nodes[i].x, M.nodes[i].z));
    for (int iter = 0; iter < 40; ++iter) {
        bool moved = false;
        for (const Road& rd : M.roads) {
            if (rd.a < 0 || rd.b < 0 || rd.a == rd.b) continue;
            float gc = PROF[std::clamp(rd.cls, 0, ROAD_CLASSES - 1)].gc;
            float maxDh = gc * rd.length * 0.92f;
            float dh = nodeY[rd.b] - nodeY[rd.a];
            if (std::fabs(dh) <= maxDh) continue;
            float ex = std::fabs(dh) - maxDh;
            // pull the higher node down (never lift a node above ground into a flying viaduct) -
            // unless that would put it in the sea: then the lower one comes up instead
            int hi = dh > 0 ? rd.b : rd.a, lo = dh > 0 ? rd.a : rd.b;
            if (nodeY[hi] - ex >= nodeFloor) nodeY[hi] -= ex;
            else nodeY[lo] += ex;
            moved = true;
        }
        if (!moved) break;
    }
    for (size_t i = 0; i < M.nodes.size(); ++i) M.nodes[i].y = nodeY[i];

    for (size_t ri = 0; ri < M.roads.size(); ++ri) {
        Road& rd = M.roads[ri];
        const size_t N = rd.pts.size();
        std::vector<float> g(N), y(N), s(N, 0.f);
        for (size_t j = 0; j < N; ++j) {
            g[j] = M.height(rd.pts[j].x, rd.pts[j].z);
            if (j) s[j] = s[j - 1] + std::hypot(rd.pts[j].x - rd.pts[j - 1].x, rd.pts[j].z - rd.pts[j - 1].z);
        }
        y = g;
        for (int pass = 0; pass < 2; ++pass) {   // ~ +-15 m smoothing
            std::vector<float> o(y);
            for (size_t j = 0; j < N; ++j) {
                float a = 0, w = 0;
                for (int k = -3; k <= 3; ++k) {
                    long q = long(j) + k;
                    if (q < 0 || q >= long(N)) continue;
                    float ww = std::exp(-0.5f * (k / 1.6f) * (k / 1.6f));
                    a += y[q] * ww; w += ww;
                }
                o[j] = a / w;
            }
            y.swap(o);
        }
        std::vector<Lift> lifts;
        for (size_t j = 0; j + 1 < N; ++j) {
            int ci = int(std::lround((rd.pts[j].x - M.x0) / cell)), ck = int(std::lround((rd.pts[j].z - M.z0) / cell));
            if (ci < 0 || ck < 0 || ci >= n || ck >= n) continue;
            if (R.riverW[R.id(ci, ck)] > 0) {
                for (const River& Rv : M.rivers) {
                    if (Rv.dry) continue;
                    for (size_t q = 0; q + 1 < Rv.pts.size(); ++q) {
                        const RiverPt& a = Rv.pts[q];
                        const RiverPt& b = Rv.pts[q + 1];
                        if (std::fabs(a.x - rd.pts[j].x) > 40.f || std::fabs(a.z - rd.pts[j].z) > 40.f) continue;
                        float rx = rd.pts[j + 1].x - rd.pts[j].x, rz = rd.pts[j + 1].z - rd.pts[j].z;
                        float sx2 = b.x - a.x, sz2 = b.z - a.z;
                        float den = rx * sz2 - rz * sx2;
                        if (std::fabs(den) < 1e-9f) continue;
                        float qx = a.x - rd.pts[j].x, qz = a.z - rd.pts[j].z;
                        float tt = (qx * sz2 - qz * sx2) / den, uu = (qx * rz - qz * rx) / den;
                        if (tt < 0 || tt > 1 || uu < 0 || uu > 1) continue;
                        float level = lerpf(a.level, b.level, uu), half = lerpf(a.half, b.half, uu);
                        if (half < 0.6f) continue;   // a culvert
                        float rLen = std::max(1e-4f, std::hypot(rx, rz));
                        float sLen = std::max(1e-4f, std::hypot(sx2, sz2));
                        float sinTh = std::clamp(std::fabs(den) / (rLen * sLen), 0.45f, 1.f);
                        float crossHalf = half / sinTh;
                        lifts.push_back({lerpf(s[j], s[j + 1], tt), level + std::min(10.5f, 4.2f + 0.12f * half)});   // room for an arch
                        rd.cross.push_back({lerpf(s[j], s[j + 1], tt), crossHalf});
                    }
                }
            }
            // lake shores at the road's own level
            float lv = -1e9f;
            for (int dk = -2; dk <= 2; ++dk)
                for (int di = -2; di <= 2; ++di) {
                    int a2 = ci + di, b2 = ck + dk;
                    if (a2 < 0 || b2 < 0 || a2 >= n || b2 >= n) continue;
                    int l = M.lakeId[R.id(a2, b2)];
                    if (l >= 0 && !M.lakes[l].playa) lv = std::max(lv, M.lakes[l].level);
                }
            if (lv > -1e8f && y[j] < lv + 1.2f && lv < g[j] + 3.f) lifts.push_back({s[j], lv + 1.2f, 40.f});   // a shore: only locally
            // the sea: over an estuary or a sound the deck clears the water; on the shore the road
            // keeps 1.8 m above the waves
            if (M.hasOcean) {
                bool sea = R.sea[R.id(ci, ck)] != 0 || g[j] < M.seaLevel + 0.4f;
                if (sea) {
                    lifts.push_back({s[j], M.seaLevel + 5.5f, 160.f});
                    rd.cross.push_back({s[j], 3.f});
                } else if (g[j] < M.seaLevel + 1.8f) lifts.push_back({s[j], M.seaLevel + 1.8f, 30.f});
            }
        }
        // rideable: cut down through what's too steep, rather than up and over it
        float gc = PROF[std::clamp(rd.cls, 0, ROAD_CLASSES - 1)].gc;
        if (rd.flags & RoadClimb) gc = 0.12f;          // the hero climb: never over 12 %
        if (rd.flags & RoadSummitLoop) gc = 0.10f;
        const float pinA = nodeY[rd.a], pinB = nodeY[rd.b], L = s[N - 1];
        y.front() = pinA;
        y.back() = pinB;
        std::vector<float> up(y), dn(y);
        for (size_t j = 1; j < N; ++j) up[j] = std::min(up[j], up[j - 1] + gc * (s[j] - s[j - 1]));
        for (long j = long(N) - 2; j >= 0; --j) up[j] = std::min(up[j], up[j + 1] + gc * (s[j + 1] - s[j]));
        for (size_t j = 1; j < N; ++j) dn[j] = std::max(dn[j], dn[j - 1] - gc * (s[j] - s[j - 1]));
        for (long j = long(N) - 2; j >= 0; --j) dn[j] = std::max(dn[j], dn[j + 1] - gc * (s[j + 1] - s[j]));
        for (size_t j = 0; j < N; ++j) up[j] += 0.25f * std::min(dn[j] - up[j], 6.f);   // stay hugging the land (no flying viaducts)
        // a river or shore far above the road's own line is passed under (the road is in a
        // tunnel or a deep cutting there), not climbed to
        {
            auto lineAt = [&](float sq) {
                size_t j = size_t(std::lower_bound(s.begin(), s.end(), sq) - s.begin());
                return up[std::min(j, N - 1)];
            };
            std::vector<Lift> keep;
            for (const Lift& Lf : lifts) {
                if (Lf.need - lineAt(Lf.s) < 18.f) { keep.push_back(Lf); continue; }
                for (size_t q = 0; q < rd.cross.size(); ++q)
                    if (std::fabs(rd.cross[q].first - Lf.s) < 0.01f) { rd.cross.erase(rd.cross.begin() + long(q)); break; }
            }
            lifts.swap(keep);
        }
        // ... and where something (a bridge) has to stay up, its ramps fill in
        for (size_t j = 0; j < N; ++j) {
            float need = -1e9f;
            for (const Lift& Lf : lifts)
                if (std::fabs(s[j] - Lf.s) < Lf.reach) need = std::max(need, Lf.need - gc * std::max(0.f, std::fabs(s[j] - Lf.s) - 8.f));
            y[j] = std::max(up[j], need);
        }
        // hold inside the mutually-reachable corridor between pinA and pinB, then enforce gc
        for (size_t j = 0; j < N; ++j) {
            float lo = std::max(pinA - gc * s[j], pinB - gc * (L - s[j]));
            float hi = std::min(pinA + gc * s[j], pinB + gc * (L - s[j]));
            if (lo <= hi) y[j] = std::clamp(y[j], lo, hi);
            else y[j] = lerpf(pinA, pinB, L > 1e-3f ? s[j] / L : 0.f);
        }
        y.front() = pinA;
        y.back() = pinB;
        for (size_t j = 1; j < N; ++j) {
            float d = gc * (s[j] - s[j - 1]);
            y[j] = std::clamp(y[j], y[j - 1] - d, y[j - 1] + d);
        }
        for (long j = long(N) - 2; j >= 0; --j) {
            float d = gc * (s[j + 1] - s[j]);
            y[j] = std::clamp(y[j], y[j + 1] - d, y[j + 1] + d);
        }
        // ---- cycling-grade polish: hug the natural ground (cut and fill within ~3 m where the grade
        // allows), then round off the vertical curves so a smart trainer never feels a step
        {
            std::vector<float> needAt(N, -1e9f);
            for (size_t j = 0; j < N; ++j)
                for (const Lift& Lf : lifts)
                    if (std::fabs(s[j] - Lf.s) < std::min(Lf.reach, 120.f)) needAt[j] = std::max(needAt[j], Lf.need - gc * std::max(0.f, std::fabs(s[j] - Lf.s) - 8.f));
            const float gc2 = gc + 0.012f;
            auto clampGrade = [&](float cap) {
                // inside the corridor both junctions can reach, then the cap both ways (ends stay pinned)
                y.front() = pinA; y.back() = pinB;
                for (size_t j = 1; j + 1 < N; ++j) {
                    float lo = std::max(pinA - cap * s[j], pinB - cap * (L - s[j]));
                    float hi = std::min(pinA + cap * s[j], pinB + cap * (L - s[j]));
                    y[j] = lo <= hi ? std::clamp(y[j], lo, hi) : lerpf(pinA, pinB, L > 1e-3f ? s[j] / L : 0.f);
                }
                for (size_t j = 1; j + 1 < N; ++j) { float d = cap * (s[j] - s[j - 1]); y[j] = std::clamp(y[j], y[j - 1] - d, y[j - 1] + d); }
                for (long j = long(N) - 2; j >= 1; --j) { float d = cap * (s[j + 1] - s[j]); y[j] = std::clamp(y[j], y[j + 1] - d, y[j + 1] + d); }
            };
            auto smoothGrades = [&](int half, int passes) {
                if (N <= size_t(2 * half + 4)) return;
                std::vector<float> gr(N - 1);
                for (size_t j = 0; j + 1 < N; ++j) gr[j] = (y[j + 1] - y[j]) / std::max(0.5f, s[j + 1] - s[j]);
                for (int pass = 0; pass < passes; ++pass) {
                    std::vector<float> o(gr);
                    for (size_t j = 0; j < gr.size(); ++j) {
                        float a = 0, w = 0;
                        for (int k = -half; k <= half; ++k) {
                            long q = long(j) + k;
                            if (q < 0 || q >= long(gr.size())) continue;
                            float ww = 1.f - std::fabs(float(k)) / float(half + 1);
                            a += gr[q] * ww; w += ww;
                        }
                        o[j] = a / w;
                    }
                    gr.swap(o);
                }
                std::vector<float> yy(N);
                yy[0] = pinA;
                for (size_t j = 1; j < N; ++j) yy[j] = yy[j - 1] + gr[j - 1] * (s[j] - s[j - 1]);
                float err = pinB - yy[N - 1];
                for (size_t j = 0; j < N; ++j) yy[j] += err * (L > 1e-3f ? s[j] / L : 0.f);
                for (size_t j = 0; j < N; ++j) if (needAt[j] > -1e8f) yy[j] = std::max(yy[j], needAt[j]);   // bridge ramps stay
                y.swap(yy);
            };
            auto hug = [&](float tol, int iters) {
                for (int it = 0; it < iters; ++it) {
                    bool moved = false;
                    for (size_t j = 1; j + 1 < N; ++j) {
                        if (needAt[j] > -1e8f && y[j] <= needAt[j] + 0.5f) continue;   // a bridge ramp stays up
                        float dv = y[j] - g[j];
                        if (std::fabs(dv) <= tol) continue;
                        float target = g[j] + (dv > 0 ? tol : -tol);
                        if (needAt[j] > -1e8f) target = std::max(target, needAt[j]);
                        y[j] = lerpf(y[j], target, 0.6f);
                        moved = true;
                    }
                    clampGrade(gc2);
                    if (!moved) break;
                }
            };
            smoothGrades(4, 2);     // vertical curves (~45 m)
            clampGrade(gc2);
            hug(1.6f, 12);          // back onto the natural ground where the grade allows
            smoothGrades(1, 1);     // and ease the corners that left
            clampGrade(gc2);
            hug(2.4f, 4);
        }
        for (size_t j = 0; j < N; ++j) rd.pts[j].y = y[j];
        // drop river-crossing bridge markers where endpoint pinning pushed the road under the river
        {
            std::vector<std::pair<float, float>> keepC;
            for (auto [sc, half] : rd.cross) {
                size_t j = size_t(std::lower_bound(s.begin(), s.end(), sc) - s.begin());
                j = std::min(j, N - 1);
                if (rd.pts[j].y >= g[j] + 1.5f) keepC.push_back({sc, half});
            }
            rd.cross.swap(keepC);
        }
    }

    // ---------------------------------------------------------------- butchering roads out
    // An ordinary link that cannot follow the land (a long embankment high above a falling
    // valley, a cutting too short to tunnel yet far too deep) is taken out when the network
    // stays one piece with no dead ends without it: the designed roads (climb, loops, coast,
    // gravel sector) always stay.
    {
        auto worst = [&](const Road& rd) {
            const int N = int(rd.pts.size());
            std::vector<uint8_t> skip(N, 0);
            float sj = 0;
            for (int j = 0; j < N; ++j) {
                if (j) sj += std::hypot(rd.pts[j].x - rd.pts[j - 1].x, rd.pts[j].z - rd.pts[j - 1].z);
                for (auto [sc, half] : rd.cross) if (std::fabs(sj - sc) < half + 90.f) skip[j] = 1;
            }
            std::vector<float> dv(N);
            for (int j = 0; j < N; ++j) dv[j] = rd.pts[j].y - M.height(rd.pts[j].x, rd.pts[j].z);
            float w = 0;
            for (int j = 0; j < N; ++j) {
                if (skip[j]) continue;
                if (dv[j] > 0) { if (dv[j] > 7.f) { int a = j, b = j; while (a > 0 && dv[a - 1] > 7.f) --a; while (b + 1 < N && dv[b + 1] > 7.f) ++b; if (5.f * (b - a + 1) <= 250.f) continue; } w = std::max(w, dv[j]); }
                else {
                    int a = j, b = j;   // a run deep enough and long enough becomes a tunnel
                    while (a > 0 && dv[a - 1] < -7.5f) --a;
                    while (b + 1 < N && dv[b + 1] < -7.5f) ++b;
                    if (dv[j] < -7.5f && 5.f * (b - a + 1) >= 40.f) continue;
                    w = std::max(w, -dv[j]);
                }
            }
            return w;
        };
        std::vector<std::pair<float, int>> bad;
        for (size_t r = 0; r < M.roads.size(); ++r) {
            if (M.roads[r].flags != 0) continue;
            float w = worst(M.roads[r]);
            if (std::getenv("WMAP_PROFILE") && w > 8.f) std::printf("    road %zu (cls %d) worst %.1f m, ends deg %zu/%zu\n", r, M.roads[r].cls, w, M.nodes[M.roads[r].a].roads.size(), M.nodes[M.roads[r].b].roads.size());
            if (w > 14.f) bad.push_back({-w, int(r)});
        }
        std::sort(bad.begin(), bad.end());
        std::vector<uint8_t> gone(M.roads.size(), 0);
        std::vector<int> deg(M.nodes.size(), 0);
        for (const Road& rd : M.roads) { deg[rd.a]++; deg[rd.b]++; }
        for (auto [nw, r] : bad) {
            const Road& rd = M.roads[r];
            if (gone[r]) continue;
            // the whole corridor it belongs to (through places with just two roads), so no dead end is left
            std::vector<int> corr{r};
            bool ok = true;
            for (int side = 0; side < 2 && ok; ++side) {
                int prevR = r, x = side ? rd.b : rd.a;
                while (ok && deg[x] == 2) {
                    int nx = -1;
                    for (int q : M.nodes[x].roads) if (q != prevR && !gone[q]) nx = q;
                    if (nx < 0 || nx == r) { ok = false; break; }
                    if (M.roads[nx].flags != 0 || M.nodes[x].town >= 0) { ok = false; break; }
                    corr.push_back(nx);
                    x = M.roads[nx].a == x ? M.roads[nx].b : M.roads[nx].a;
                    prevR = nx;
                    if (corr.size() > 12) ok = false;
                }
            }
            if (!ok) { if (std::getenv("WMAP_PROFILE")) std::printf("    road %d: corridor blocked (%zu roads)\n", r, corr.size()); continue; }
            std::vector<int> d2(deg);
            for (int q : corr) { gone[q] = 1; d2[M.roads[q].a]--; d2[M.roads[q].b]--; }
            // what it leaves hanging (a spur to nowhere) goes with it, within reason
            bool dead = false;
            for (int guard = 0; guard < 16; ++guard) {
                int hang = -1;
                for (int q : corr) for (int e : {M.roads[q].a, M.roads[q].b}) if (d2[e] == 1) hang = e;
                if (hang < 0) break;
                int nx = -1;
                for (int q : M.nodes[hang].roads) if (!gone[q]) nx = q;
                if (nx < 0 || M.roads[nx].flags != 0 || M.nodes[hang].town >= 0) { dead = true; break; }
                gone[nx] = 1;
                corr.push_back(nx);
                d2[M.roads[nx].a]--; d2[M.roads[nx].b]--;
            }
            for (int q : corr) for (int e : {M.roads[q].a, M.roads[q].b}) dead |= d2[e] == 1;
            float lost = 0;
            for (int q : corr) lost += M.roads[q].length;
            dead |= lost > 6000.f;
            std::vector<int> uf(M.nodes.size());
            std::iota(uf.begin(), uf.end(), 0);
            std::function<int(int)> f = [&](int x) { return uf[x] == x ? x : uf[x] = f(uf[x]); };
            for (size_t q = 0; q < M.roads.size(); ++q) if (!gone[q]) uf[f(M.roads[q].a)] = f(M.roads[q].b);
            int roots = 0;
            for (size_t i = 0; i < uf.size(); ++i) roots += d2[i] > 0 && f(int(i)) == int(i);
            bool townLost = false;   // every place keeps a road
            for (size_t i = 0; i < M.nodes.size(); ++i) townLost |= M.nodes[i].town >= 0 && deg[i] > 0 && d2[i] == 0;
            if (dead || roots != 1 || townLost) {
                if (std::getenv("WMAP_PROFILE")) std::printf("    road %d: kept (dead %d, pieces %d, town %d)\n", r, int(dead), roots, int(townLost));
                for (int q : corr) gone[q] = 0;
                continue;
            }
            deg.swap(d2);
            if (std::getenv("WMAP_PROFILE")) std::printf("    dropped road %d (cls %d, %.0f m) and %zu more: %.1f m off the land\n", r, rd.cls, rd.length, corr.size() - 1, -nw);
        }
        size_t kept = 0;
        for (uint8_t gg : gone) kept += !gg;
        if (kept < M.roads.size()) {
            std::vector<Road> roads;
            for (size_t r = 0; r < M.roads.size(); ++r) if (!gone[r]) roads.push_back(std::move(M.roads[r]));
            std::vector<int> remap(M.nodes.size(), -1);
            std::vector<Node> nodes;
            for (Road& rd : roads)
                for (int* e : {&rd.a, &rd.b}) {
                    if (remap[*e] < 0) { remap[*e] = int(nodes.size()); Node nd = M.nodes[*e]; nd.roads.clear(); nodes.push_back(nd); }
                    *e = remap[*e];
                }
            for (size_t r = 0; r < roads.size(); ++r) { nodes[roads[r].a].roads.push_back(int(r)); nodes[roads[r].b].roads.push_back(int(r)); }
            M.roads = std::move(roads);
            M.nodes = std::move(nodes);
        }
    }

    // ---------------------------------------------------------------- tunnels and bridges
    // deeper than a portal's height below the land for a while: a tunnel; well above the land
    // (a valley, a river, a lake): a bridge
    const float TUNNEL_DEPTH = 7.5f, BRIDGE_CLEAR = 7.f;   // (lower than that: an embankment)
    M.bridges.clear();
    M.tunnels.clear();
    for (size_t r = 0; r < M.roads.size(); ++r) {
        Road& rd = M.roads[r];
        const int N = int(rd.pts.size());
        std::vector<float> g(N);
        std::vector<uint8_t> wet(N, 0);
        for (int j = 0; j < N; ++j) {
            g[j] = M.height(rd.pts[j].x, rd.pts[j].z);
            int ci = std::clamp(int(std::lround((rd.pts[j].x - M.x0) / cell)), 0, n - 1), ck = std::clamp(int(std::lround((rd.pts[j].z - M.z0) / cell)), 0, n - 1);
            (void)ci; (void)ck;
            rd.pts[j].kind = 0;
        }
        // the river crossings found while profiling: bridged across their width and banks
        {
            float sj = 0;
            for (int j = 0; j < N; ++j) {
                if (j) sj += std::hypot(rd.pts[j].x - rd.pts[j - 1].x, rd.pts[j].z - rd.pts[j - 1].z);
                for (auto [sc, half] : rd.cross) if (std::fabs(sj - sc) < half + 4.f) wet[j] = 1;
            }
        }
        auto runs = [&](auto pred, float minLen, auto fn) {
            int j = 0;
            while (j < N) {
                if (!pred(j)) { ++j; continue; }
                int a = j;
                while (j + 1 < N && pred(j + 1)) ++j;
                int b = j;
                float len = 5.f * (b - a + 1);
                if (len >= minLen) fn(a, b);
                ++j;
            }
        };
        // deep under the land, with short gaps between closed up (one tunnel, not a string of them)
        std::vector<uint8_t> deep(N, 0);
        for (int j = 0; j < N; ++j) deep[j] = g[j] - rd.pts[j].y > TUNNEL_DEPTH;
        for (int j = 0, last = -1; j < N; ++j) {
            if (!deep[j]) continue;
            if (last >= 0 && j - last > 1 && j - last <= 12)
                for (int q = last + 1; q < j; ++q) deep[q] = g[q] - rd.pts[q].y > 2.f;
            last = j;
        }
        runs([&](int j) { return deep[j] != 0; }, 40.f, [&](int a, int b) {
            for (int q = a; q <= b; ++q) rd.pts[q].kind = 1;
            M.tunnels.push_back({int(r), a, b});
        });
        auto bridgeRun = [&](int a, int b) {
            // a little onto the banks either side
            a = std::max(0, a - 1);
            b = std::min(N - 1, b + 1);
            for (int q = a; q <= b; ++q) if (rd.pts[q].kind == 0) rd.pts[q].kind = 2;
            int m = (a + b) / 2;
            float lvl = 1e9f, width = 0;
            for (int q = a; q <= b; ++q) lvl = std::min(lvl, g[q]);
            // the river it crosses, if any: its surface and width
            for (const River& Rv : M.rivers) {
                if (Rv.dry) continue;
                float searchR = std::max(60.f, 5.f * (b - a + 2) + 30.f);
                for (const RiverPt& rp : Rv.pts)
                    if (std::fabs(rp.x - rd.pts[m].x) < searchR && std::fabs(rp.z - rd.pts[m].z) < searchR) {
                        size_t sg;
                        float tt;
                        if (nearestOn(rd.pts, rp.x, rp.z, sg, tt) < rp.half + 2.f && int(sg) >= a - 1 && int(sg) <= b) { lvl = std::min(lvl, rp.level); width = std::max(width, 2 * rp.half); }
                    }
            }
            if (M.hasOcean)   // over the sea: the water is at sea level
                for (int q = a; q <= b; ++q) if (g[q] < M.seaLevel + 0.3f) { lvl = std::max(std::min(lvl, M.seaLevel), M.seaLevel); width = std::max(width, 5.f * (b - a)); break; }
            if (rd.pts[m].y <= lvl + 2.2f) return;
            float hx = rd.pts[std::min(b, N - 1)].x - rd.pts[a].x, hz = rd.pts[std::min(b, N - 1)].z - rd.pts[a].z, hl = std::max(1e-3f, std::hypot(hx, hz));
            Bridge br;
            br.x = rd.pts[m].x; br.z = rd.pts[m].z; br.roadY = rd.pts[m].y;
            br.level = lvl; br.span = 5.f * (b - a) + 2.f; br.width = width;
            br.hx = hx / hl; br.hz = hz / hl;
            br.road = int(r); br.i0 = a; br.i1 = b;
            M.bridges.push_back(br);
        };
        // the sea (a sound or an estuary) is crossed like a river
        if (M.hasOcean)
            for (int j = 0; j < N; ++j) if (g[j] < M.seaLevel + 0.3f && rd.pts[j].y > M.seaLevel + 2.f) wet[j] = 1;
        // a narrow ravine (well above the ground for no more than ~250 m): a bridge, not an embankment
        runs([&](int j) { return rd.pts[j].kind == 0 && !wet[j] && rd.pts[j].y - g[j] > BRIDGE_CLEAR; }, 15.f, [&](int a, int b) {
            if (5.f * (b - a + 1) > 235.f) return;
            for (int q = a; q <= b; ++q) wet[q] = 2;
        });
        // river crossings only: across the water and low banks (up to ~40 m each side; no giant dry-land viaducts)
        runs([&](int j) { return rd.pts[j].kind == 0 && wet[j]; }, 1.f, [&](int a, int b) {
            bool water = false;
            for (int q = a; q <= b; ++q) water |= wet[q] == 1;
            const int cap = water ? 1 << 20 : 46;   // a dry ravine's bridge stays under ~240 m
            for (int q = 0; q < 8 && a > 0 && b - a < cap && rd.pts[a - 1].kind == 0 && rd.pts[a - 1].y - g[a - 1] > 3.5f; ++q) --a;
            for (int q = 0; q < 8 && b < N - 1 && b - a < cap && rd.pts[b + 1].kind == 0 && rd.pts[b + 1].y - g[b + 1] > 3.5f; ++q) ++b;
            bridgeRun(a, b);
        });
        (void)BRIDGE_CLEAR;
    }

    // ---------------------------------------------------------------- engineering audit
    // (the natural ground under a road: the mean over its footprint, ~8 m wide and 10 m long)
    auto footprint = [&](const Road& rd, size_t j) {
        const RoadPt& p = rd.pts[j];
        const RoadPt& a = rd.pts[j > 0 ? j - 1 : j];
        const RoadPt& b = rd.pts[j + 1 < rd.pts.size() ? j + 1 : j];
        float tx = b.x - a.x, tz = b.z - a.z, tl = std::max(1e-3f, std::hypot(tx, tz));
        float nx = -tz / tl * 4.f, nz = tx / tl * 4.f;
        return 0.2f * (M.height(p.x, p.z) + M.height(p.x + nx, p.z + nz) + M.height(p.x - nx, p.z - nz) + M.height(a.x, a.z) + M.height(b.x, b.z));
    };
    // how far every land point of every road sits from the natural ground (before the land is
    // formed to the roads), the tightest curve, and bridges with no water under them
    {
        std::vector<float> dev;
        float minR = 1e9f;
        int dry = 0;
        float devBy[4] = {0, 0, 0, 0}, tunBy[4] = {0, 0, 0, 0};
        int cntBy[4] = {0, 0, 0, 0};
        // (bridge approaches and tunnel portals are engineered structures, not the open road)
        std::vector<std::vector<uint8_t>> approach(M.roads.size());
        for (size_t r = 0; r < M.roads.size(); ++r) approach[r].assign(M.roads[r].pts.size(), 0);
        for (const Bridge& b : M.bridges)
            for (int j = std::max(0, b.i0 - 16); j <= std::min(int(approach[b.road].size()) - 1, b.i1 + 16); ++j) approach[b.road][j] = 1;
        for (const Tunnel& t : M.tunnels)
            for (int j = std::max(0, t.i0 - 6); j <= std::min(int(approach[t.road].size()) - 1, t.i1 + 6); ++j) approach[t.road][j] = 1;
        for (size_t r = 0; r < M.roads.size(); ++r) {
            const Road& rd = M.roads[r];
            int grp = (rd.flags & (RoadClimb | RoadSummitLoop)) ? 1 : (rd.flags & RoadCoastal) ? 2 : (rd.flags & RoadGravelSector) ? 3 : 0;
            const size_t N = rd.pts.size();
            for (size_t j = 0; j < N; ++j) {
                const RoadPt& p = rd.pts[j];
                if (p.kind == 1) { tunBy[grp] += 5.f; continue; }
                if (p.kind != 0 || approach[r][j]) continue;
                float d = std::fabs(p.y - footprint(rd, j));
                dev.push_back(d);
                devBy[grp] = std::max(devBy[grp], d);
                ++cntBy[grp];
            }
            // radius over 10 m chords, away from the junction ends
            for (size_t j = 4; j + 4 < N; ++j) {
                const RoadPt& a = rd.pts[j - 2];
                const RoadPt& b = rd.pts[j];
                const RoadPt& c = rd.pts[j + 2];
                float v1x = b.x - a.x, v1z = b.z - a.z, v2x = c.x - b.x, v2z = c.z - b.z;
                float l1 = std::hypot(v1x, v1z), l2 = std::hypot(v2x, v2z), lc = std::hypot(c.x - a.x, c.z - a.z);
                float cr = std::fabs(v1x * v2z - v1z * v2x);
                if (l1 < 1.f || l2 < 1.f || cr < 1e-4f) continue;
                float Rr = l1 * l2 * lc / (2.f * cr);
                if (Rr < 15.f && std::getenv("WMAP_PROFILE")) std::printf("      tight curve %.1f m on road %d (cls %d flags %d) at %zu/%zu (%.0f, %.0f)\n", Rr, int(&rd - &M.roads[0]), rd.cls, rd.flags, j, N, b.x, b.z);
                minR = std::min(minR, Rr);
            }
        }
        for (const Bridge& b : M.bridges) {
            bool water = b.width > 0.5f;
            if (!water) {
                const Road& rd = M.roads[b.road];
                for (int j = b.i0; j <= b.i1 && !water; ++j) {
                    const RoadPt& p = rd.pts[j];
                    if (M.hasOcean && M.isOcean(p.x, p.z)) water = true;
                    int ci = std::clamp(int(std::lround((p.x - M.x0) / cell)), 0, n - 1), ck = std::clamp(int(std::lround((p.z - M.z0) / cell)), 0, n - 1);
                    if (R.riverW[R.id(ci, ck)] > 0 || R.lake[R.id(ci, ck)]) water = true;
                }
            }
            dry += !water && b.span > 250.f;
        }
        std::sort(dev.begin(), dev.end());
        M.stats.cutFillP95 = dev.empty() ? 0.f : dev[dev.size() * 95 / 100];
        M.stats.cutFillMax = dev.empty() ? 0.f : dev.back();
        M.stats.minRadius = minR > 1e8f ? 0.f : minR;
        M.stats.dryViaducts = dry;
        if (std::getenv("WMAP_PROFILE")) {
            std::printf("    cut/fill p95 %.2f m, max %.1f m; min radius %.1f m; %d dry viaducts\n", M.stats.cutFillP95, M.stats.cutFillMax, M.stats.minRadius, dry);
            const char* G[4] = {"network", "climb", "coastal", "gravel"};
            for (int q = 0; q < 4; ++q) std::printf("      %-8s %5d pts, max dev %.1f m, tunnels %.0f m\n", G[q], cntBy[q], devBy[q], tunBy[q]);
            for (size_t r = 0; r < M.roads.size(); ++r) {
                const Road& rd = M.roads[r];
                float mx = 0, sx = 0, sz = 0, sy = 0, sg = 0;
                for (size_t j = 0; j < rd.pts.size(); ++j) {
                    const RoadPt& p = rd.pts[j];
                    if (p.kind != 0) continue;
                    float g = footprint(rd, j), d = std::fabs(p.y - g);
                    if (d > mx) { mx = d; sx = p.x; sz = p.z; sy = p.y; sg = g; }
                }
                if (mx > 5.f) std::printf("      road %zu cls %d flags %d %.0f m: dev %.1f at (%.0f, %.0f) road %.1f ground %.1f\n", r, rd.cls, rd.flags, rd.length, mx, sx, sz, sy, sg);
            }
        }
    }

    // ---------------------------------------------------------------- cut and fill
    // where the road is on the land, the grid is shaped gently to it (tight corridor so roads
    // don't carve wide scars into mountainsides); tunnels and bridges leave the land alone
    {
        const size_t NN = size_t(n) * n;
        std::vector<float> nd(NN, 1e9f), ny(NN, 0.f);
        std::vector<uint8_t> free(NN, 0);
        const float reach = 38.f;   // (deep cuts reach further: blendOut = 12 + 2.8 |cut|, 14..38 m)
        for (const Road& rd : M.roads)
            for (size_t j = 0; j < rd.pts.size(); j += 2) {
                const RoadPt& p = rd.pts[j];
                int ci = int(std::lround((p.x - M.x0) / cell)), ck = int(std::lround((p.z - M.z0) / cell));
                int rr = int(std::ceil(reach / cell));
                for (int dk = -rr; dk <= rr; ++dk)
                    for (int di = -rr; di <= rr; ++di) {
                        int a = ci + di, b = ck + dk;
                        if (a < 0 || b < 0 || a >= n || b >= n) continue;
                        float d = std::hypot(X(a) - p.x, Z(b) - p.z);
                        size_t c = R.id(a, b);
                        if (p.kind != 0) { if (d < 14.f) free[c] = 1; continue; }
                        if (d < nd[c]) { nd[c] = d; ny[c] = p.y; }
                    }
            }
        for (size_t c = 0; c < NN; ++c) {
            if (nd[c] > reach || R.lake[c] || free[c] || R.riverW[c] > 0) continue;
            float w0 = HW + 1.5f;
            float target = ny[c] - 0.3f;
            float cut = M.h[c] - target;
            float blendOut = std::clamp(12.f + std::fabs(cut) * 2.8f, 14.f, 38.f);
            if (nd[c] > blendOut) continue;
            float lim = std::max(0.f, nd[c] - w0) * 0.55f;   // batter (soil 1:2.5 .. rock 1:1.5)
            float shaped = target + std::clamp(cut, -lim, lim);
            M.h[c] = lerpf(shaped, M.h[c], sstep(0.6f * blendOut, blendOut, nd[c]));
        }
    }
    for (size_t t = 0; t < M.towns.size(); ++t) {
        Town& T = M.towns[t];
        float best = 1e9f;
        int bn = -1;
        for (size_t i = 0; i < M.nodes.size(); ++i) {
            float d = std::hypot(M.nodes[i].x - T.x, M.nodes[i].z - T.z);
            if (d < best) { best = d; bn = int(i); }
        }
        if (bn >= 0 && best < 120.f && M.nodes[bn].town < 0) {
            M.nodes[bn].town = int(t);
            M.nodes[bn].type = T.rank >= 2 ? NodeTown : NodeVillage;
            T.y = M.nodes[bn].y;
        }
    }
    for (size_t p = 0; p < M.pois.size(); ++p) {
        Poi& Q = M.pois[p];
        float best = 1e9f;
        int bn = -1;
        for (size_t i = 0; i < M.nodes.size(); ++i) {
            float d = std::hypot(M.nodes[i].x - Q.x, M.nodes[i].z - Q.z);
            if (d < best) { best = d; bn = int(i); }
        }
        if (bn >= 0 && best < 120.f && M.nodes[bn].town < 0 && M.nodes[bn].poi < 0) {
            M.nodes[bn].poi = int(p);
            M.nodes[bn].type = Q.type;
            Q.node = bn;
            Q.y = M.nodes[bn].y;
        }
    }
    // ---------------------------------------------------------------- edge-level surfaces
    // A surface belongs to a whole road between junctions (never flickering with local biome
    // noise): primary and secondary roads are asphalt; a lane is asphalt or gravel end to end by
    // the country it crosses; tracks are gravel (rocky, dry, high) or dirt (woods, lush valleys);
    // cobbles only on a town's own square loop and on one designated cobbled berg.
    {
        int bergs = 0;
        for (Road& rd : M.roads) {
            const size_t N = rd.pts.size();
            float wsum[BIOMES] = {};
            float townFar = 0;
            for (size_t j = 0; j < N; j += 4) {
                float w[BIOMES];
                M.biomeAt(rd.pts[j].x, rd.pts[j].z, w);
                for (int b = 0; b < BIOMES; ++b) wsum[b] += w[b];
                float nt = 1e9f;
                for (const Town& T : M.towns) nt = std::min(nt, std::hypot(T.x - rd.pts[j].x, T.z - rd.pts[j].z));
                townFar += nt;
            }
            const float cntS = float((N + 3) / 4);
            for (float& v : wsum) v /= cntS;
            townFar /= cntS;
            float rocky = wsum[Alpine] + wsum[Badlands] + wsum[Scrub] + wsum[Dunes] + wsum[Steppe] + 0.5f * wsum[Savanna];
            uint8_t sf = SurfAsphalt;
            if (rd.cls == RoadGravel || (rd.flags & RoadGravelSector)) sf = rocky > 0.42f ? SurfGravel : SurfDirt;
            else if (rd.cls == RoadLane) {
                bool rough = wsum[Wetland] + wsum[Alpine] + wsum[Dunes] > 0.4f || wsum[Scrub] > 0.55f || (townFar > 650.f && wsum[Forest] + wsum[Boreal] > 0.65f);
                sf = rough ? SurfGravel : SurfAsphalt;
                // a town's square loop: both ends at the same rank-2 town
                for (const Town& T : M.towns)
                    if (T.rank >= 2 && std::hypot(T.x - rd.pts.front().x, T.z - rd.pts.front().z) < 240.f && std::hypot(T.x - rd.pts.back().x, T.z - rd.pts.back().z) < 240.f && rd.length < 450.f)
                        sf = SurfCobble;
            }
            rd.surface = sf;
        }
        // one cobbled berg: a short steep paved lane or secondary by a village
        float bestB = 0;
        int bestR = -1;
        for (size_t r = 0; r < M.roads.size(); ++r) {
            Road& rd = M.roads[r];
            if (rd.flags & (RoadProtected | RoadCoastal) || rd.surface != SurfAsphalt || rd.cls == RoadPrimary) continue;
            if (rd.length < 300.f || rd.length > 1300.f) continue;
            float gain = std::fabs(rd.pts.back().y - rd.pts.front().y);
            float g = gain / rd.length;
            if (g < 0.055f) continue;
            bool kind = false;
            for (const RoadPt& p : rd.pts) kind |= p.kind != 0;
            if (kind) continue;
            float nt = 1e9f;
            for (const Town& T : M.towns) nt = std::min({nt, std::hypot(T.x - rd.pts.front().x, T.z - rd.pts.front().z), std::hypot(T.x - rd.pts.back().x, T.z - rd.pts.back().z)});
            if (nt > 500.f) continue;
            float sc = g * 10.f + gain / 100.f;
            if (sc > bestB) { bestB = sc; bestR = int(r); }
        }
        if (bestR >= 0) { M.roads[bestR].surface = SurfCobble; ++bergs; }
        for (Road& rd : M.roads) {
            for (RoadPt& p : rd.pts) {
                p.cls = uint8_t(std::clamp(rd.cls, 0, ROAD_CLASSES - 1));
                p.surface = rd.surface;
            }
        }
        (void)bergs;
    }

    // culverts: a stream crossing a road with no bridge runs under it, below the formation
    M.index();
    for (River& Rv : M.rivers) {
        bool changed = false;
        for (RiverPt& p : Rv.pts) {
            float px, pz, py;
            float d = M.roadNearest(p.x, p.z, px, pz, py);
            if (d > HW + p.half + 6.f) continue;
            bool bridged = false;
            for (const Bridge& b : M.bridgesNear(p.x, p.z, 60.f)) bridged |= std::hypot(b.x - p.x, b.z - p.z) < b.span * 0.5f + 6.f;
            if (bridged) continue;
            float cap = py - 1.2f - p.depth;
            if (p.level > cap) { p.level = cap; changed = true; }
        }
        if (changed)
            for (size_t j = 1; j < Rv.pts.size(); ++j) Rv.pts[j].level = std::min(Rv.pts[j].level, Rv.pts[j - 1].level - 0.001f);
    }
    float km = 0, tkm = 0;
    for (const Road& rd : M.roads) km += rd.length / 1000.f;
    for (const Tunnel& t : M.tunnels) tkm += 5.f * (t.i1 - t.i0) / 1000.f;
    M.stats.roads = int(M.roads.size());
    M.stats.roadKm = km;
    M.stats.bridges = int(M.bridges.size());
    M.stats.tunnels = int(M.tunnels.size());
    M.stats.tunnelKm = tkm;
}

// ==================================================================== loops on the network
std::vector<RoadPt> Map::loop(float targetKm, uint32_t seed, float sx, float sz, std::string* name) const {
    std::vector<RoadPt> out;
    if (nodes.empty() || roads.empty()) return out;
    const float L = targetKm * 1000.f;
    auto dijkstra = [&](int src, const std::vector<float>& pen, std::vector<float>& dist, std::vector<int>& via) {
        dist.assign(nodes.size(), 1e30f);
        via.assign(nodes.size(), -1);
        using QE = std::pair<float, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        dist[src] = 0;
        pq.push({0, src});
        while (!pq.empty()) {
            auto [d, u] = pq.top();
            pq.pop();
            if (d > dist[u]) continue;
            for (int r : nodes[u].roads) {
                const Road& rd = roads[r];
                int v = rd.a == u ? rd.b : rd.a;
                float nd = d + rd.length * pen[r];
                if (nd < dist[v]) { dist[v] = nd; via[v] = r; pq.push({nd, v}); }
            }
        }
    };
    auto pathTo = [&](int src, int dst, const std::vector<int>& via) {
        std::vector<int> rs;
        int u = dst;
        while (u != src && via[u] >= 0) {
            int r = via[u];
            rs.push_back(r);
            u = roads[r].a == u ? roads[r].b : roads[r].a;
        }
        std::reverse(rs.begin(), rs.end());
        return u == src ? rs : std::vector<int>{};
    };
    // starts: the towns and junctions nearest the requested point
    std::vector<std::pair<float, int>> starts;
    for (size_t i = 0; i < nodes.size(); ++i)
        if (!nodes[i].roads.empty())   // through-places: a dead end would start the loop with a U-turn
            starts.push_back({std::hypot(nodes[i].x - sx, nodes[i].z - sz) * (nodes[i].town >= 0 ? 0.7f : 1.f) * (nodes[i].roads.size() < 2 ? 4.f : 1.f), int(i)});
    if (starts.empty()) return out;
    std::sort(starts.begin(), starts.end());
    if (starts.size() > 8) starts.resize(8);
    std::mt19937 rng(seed * 2654435761u + 99u);
    std::vector<int> bestRoads;
    float bestScore = 1e30f;
    int A = starts[0].second;
    for (auto [sd, a] : starts) {
        std::vector<float> pen(roads.size(), 1.f), d1;
        std::vector<int> v1;
        dijkstra(a, pen, d1, v1);
        std::vector<int> cand;
        for (size_t i = 0; i < nodes.size(); ++i)
            if (int(i) != a && d1[i] < 1e29f && d1[i] > 0.15f * L && d1[i] < 0.75f * L) cand.push_back(int(i));
        std::shuffle(cand.begin(), cand.end(), rng);
        if (cand.size() > 24) cand.resize(24);
        for (int B : cand) {
            auto p1 = pathTo(a, B, v1);
            if (p1.empty()) continue;
            std::vector<float> pen2(roads.size(), 1.f);
            for (int r : p1) pen2[r] = 6.f;
            std::vector<float> d2;
            std::vector<int> v2;
            dijkstra(B, pen2, d2, v2);
            auto p2 = pathTo(B, a, v2);
            if (p2.empty()) continue;
            float len = 0, overlap = 0;
            std::set<int> s1(p1.begin(), p1.end());
            for (int r : p1) len += roads[r].length;
            for (int r : p2) { len += roads[r].length; if (s1.count(r)) overlap += 2 * roads[r].length; }
            // a lollipop (a stem ridden both ways to a loop) is fine; a pure out-and-back is not
            float score = std::fabs(len - L) / L + 1.5f * overlap / len + 0.15f * sd / 5000.f;
            if (len < 0.55f * L) score += (0.55f * L - len) / L * 2.5f;
            if (overlap > 0.97f * len) score += 2.f;
            if (score < bestScore) {
                bestScore = score;
                A = a;
                bestRoads = p1;
                bestRoads.insert(bestRoads.end(), p2.begin(), p2.end());
            }
        }
    }
    if (bestRoads.empty()) return out;
    // stitch the polylines in travel order
    int u = A;
    std::vector<RoadPt> pts;
    for (int r : bestRoads) {
        const Road& rd = roads[r];
        bool fwd = rd.a == u;
        if (fwd) for (size_t j = 0; j < rd.pts.size(); ++j) { if (!pts.empty() && j == 0) continue; pts.push_back(rd.pts[j]); }
        else for (size_t j = rd.pts.size(); j-- > 0;) { if (!pts.empty() && j + 1 == rd.pts.size()) continue; pts.push_back(rd.pts[j]); }
        u = fwd ? rd.b : rd.a;
    }
    // Gently ease sharp junction turns while staying strictly on the road network (no corner-cutting into terrain)
    chaikin(pts, 1);
    out = resample(pts, 4.f);
    if (out.size() > 2 && std::hypot(out.front().x - out.back().x, out.front().z - out.back().z) < 1.f) out.pop_back();
    if (name) {
        int ta = nodes[A].town;
        std::string nm = ta >= 0 ? towns[ta].name : "the crossroads";
        *name = "Loop from " + nm;
    }
    return out;
}

}  // namespace wmap
