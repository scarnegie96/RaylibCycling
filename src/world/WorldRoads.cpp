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
        biomeCost.assign(NN, 1.f);
        scenic.assign(NN, 0.f);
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
                float nearWater = std::exp(-((dwScenic[c] - 55.f) * (dwScenic[c] - 55.f)) / (2.f * 90.f * 90.f)) * sstep(12.f, 35.f, dwScenic[c]);
                float alpineForest = 0.35f * w[Forest] + 0.45f * w[Alpine] + 0.25f * w[Meadow];
                scenic[c] = std::clamp(0.65f * nearWater + alpineForest, 0.f, 1.f);
            }
        });
        roadOf.assign(NN, -1);
    }

    // A* between two cells; returns cells (start..end) or empty
    std::vector<int> route(int s, int t, int cls, float relax = 1.f, const std::vector<uint8_t>* avoid = nullptr, float reuseFac = 0.3f) {
        const RoadProfile& P = PROF[std::clamp(cls, 0, ROAD_CLASSES - 1)];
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
                bool reuse = roadOf[nc] >= 0 && roadOf[c] >= 0;
                if (reuse) fac *= reuseFac;
                float cost = len * fac;
                // bridges: short and square to the current
                float rw = riverW[nc];
                for (int q = 0; q < nm; ++q) rw = std::max(rw, riverW[mids[q]]);
                if (rw > 0 && !reuse && riverW[c] <= 0) {
                    if (rw > 65.f) continue;
                    size_t rc = nc;
                    for (int q = 0; q < nm; ++q) if (riverW[mids[q]] > 0) { rc = mids[q]; break; }
                    float mxn = MX[d] / dl[d], mzn = MZ[d] / dl[d];
                    float along = std::fabs(mxn * rdx[rc] + mzn * rdz[rc]);
                    cost += P.bridgeBase + P.bridgePerM * rw + 600.f * along * along;
                }
                if (riverW[c] > 0 && riverW[nc] > 0 && !reuse) cost += 400.f;   // never along a river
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
    for (int pass = 0; pass < 18; ++pass) {
        bool any = false;
        std::vector<RoadPt> nxt = p;
        for (size_t i = 1; i + 1 < p.size(); ++i) {
            float v1x = p[i].x - p[i - 1].x, v1z = p[i].z - p[i - 1].z;
            float v2x = p[i + 1].x - p[i].x, v2z = p[i + 1].z - p[i].z;
            float cx = p[i + 1].x - p[i - 1].x, cz = p[i + 1].z - p[i - 1].z;
            float l1 = std::hypot(v1x, v1z), l2 = std::hypot(v2x, v2z), lc = std::hypot(cx, cz);
            if (l1 < 0.25f || l2 < 0.25f) continue;
            float cross = std::fabs(v1x * v2z - v1z * v2x);
            float dot = (v1x * v2x + v1z * v2z) / (l1 * l2);
            float R = cross > 1e-4f ? (l1 * l2 * lc) / (2.f * cross) : 1e6f;
            if (R < minR || dot < 0.15f) {
                float w = std::clamp(0.45f * (1.f - R / minR) + (dot < 0.15f ? 0.35f : 0.f), 0.12f, 0.55f);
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
        if (pass == 8) p = resample(p, 5.f);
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

}  // namespace

void buildRoads(Map& M, std::mt19937& rng, const Progress& progress) {
    const Scale S = scaleFor(M.params.size, M.cell);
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
            if (R.lake[c] || R.riverW[c] > 2.f) dw[c] = 0;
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
        for (const Cand& c : cands) {
            if (int(M.towns.size()) >= maxTowns) break;
            if (!farEnough(X(c.i), Z(c.k), S.townSpacing)) continue;
            M.towns.push_back({X(c.i), Z(c.k), M.grid(c.i, c.k), 2, ""});
        }
        int nt = int(M.towns.size());
        for (const Cand& c : cands) {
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
            do s = placeName(rng, t.rank); while (used.count(s));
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
                nm = poiName(rng, type, subtype);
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
                    if (rw < 3.5f || rw > 36.f) continue;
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
    for (size_t i = 0; i < M.pois.size(); ++i)
        sites.push_back({M.pois[i].x, M.pois[i].z, M.pois[i].y, M.pois[i].type, -1, int(i), M.pois[i].name});

    const int P = int(sites.size());
    struct E { int a, b; float len, weight; int cls; bool tree = false; };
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
    const int maxDeg = S.compact ? 3 : 4;
    for (E e : extras) {
        int da = int(adj[e.a].size()), db = int(adj[e.b].size());
        if (da >= maxDeg || db >= maxDeg) continue;
        // Don't force a second destructive road up a steep mountain just to add a loop
        float avgGrade = std::fabs(sites[e.a].y - sites[e.b].y) / std::max(100.f, e.len);
        if (avgGrade > 0.095f) continue;
        float gd = graphDist(e.a, e.b);
        bool settleLeaf = (da == 1 && (sites[e.a].type == NodeTown || sites[e.a].type == NodeVillage || sites[e.a].type == NodeHamlet)) ||
                          (db == 1 && (sites[e.b].type == NodeTown || sites[e.b].type == NodeVillage || sites[e.b].type == NodeHamlet));
        bool goodLoop = gd >= e.len * 1.90f;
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
    int done = 0;
    for (const E& e : links) {
        auto path = R.route(cellOf(sites[e.a]), cellOf(sites[e.b]), e.cls);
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
                if (ds > 1.f && std::fabs(M.h[path[j]] - M.h[path[j - 1]]) / ds > gmax * 1.05f) ++steepSteps;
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
            p.pts = simplifyPath(p.pts, p.cls);
            chaikin(p.pts, 3);
            p.pts = resample(p.pts, 5.f);
            enforceMinRadius(p.pts, roadHalfWidth(p.cls) + 5.5f, dryOk);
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
            enforceMinRadius(rd.pts, roadHalfWidth(rd.cls) + 5.5f, dryOk);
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
                const bool uIsTown = isSettlementNode(U0.x, U0.z);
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
                            if (ds > 1.f && std::fabs(M.h[path[j]] - M.h[path[j - 1]]) / ds > gmax * 1.05f) ++steepS;
                        }
                        if (steepS > int(path.size()) / 14 + 1 || plen > 2.1f * std::hypot(M.nodes[v].x - U0.x, M.nodes[v].z - U0.z)) continue;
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
    for (size_t i = 0; i < M.nodes.size(); ++i) nodeY[i] = M.height(M.nodes[i].x, M.nodes[i].z);
    for (int iter = 0; iter < 40; ++iter) {
        bool moved = false;
        for (const Road& rd : M.roads) {
            if (rd.a < 0 || rd.b < 0 || rd.a == rd.b) continue;
            float gc = PROF[std::clamp(rd.cls, 0, ROAD_CLASSES - 1)].gc;
            float maxDh = gc * rd.length * 0.92f;
            float dh = nodeY[rd.b] - nodeY[rd.a];
            if (std::fabs(dh) <= maxDh) continue;
            float ex = std::fabs(dh) - maxDh;
            // only pull the higher node down (never lift a node above ground into a flying viaduct)
            if (dh > 0) nodeY[rd.b] -= ex;
            else        nodeY[rd.a] -= ex;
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
                        lifts.push_back({lerpf(s[j], s[j + 1], tt), level + 4.2f + 0.15f * half});   // room for an arch
                        rd.cross.push_back({lerpf(s[j], s[j + 1], tt), half});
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
        }
        // rideable: cut down through what's too steep, rather than up and over it
        const float gc = PROF[std::clamp(rd.cls, 0, ROAD_CLASSES - 1)].gc;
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

    // ---------------------------------------------------------------- tunnels and bridges
    // deeper than a portal's height below the land for a while: a tunnel; well above the land
    // (a valley, a river, a lake): a bridge
    const float TUNNEL_DEPTH = 7.f, BRIDGE_CLEAR = 7.f;   // (lower than that: an embankment)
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
                for (const RiverPt& rp : Rv.pts)
                    if (std::fabs(rp.x - rd.pts[m].x) < 5.f * (b - a + 2) && std::fabs(rp.z - rd.pts[m].z) < 5.f * (b - a + 2)) {
                        size_t sg;
                        float tt;
                        if (nearestOn(rd.pts, rp.x, rp.z, sg, tt) < rp.half + 2.f && int(sg) >= a - 1 && int(sg) <= b) { lvl = std::min(lvl, rp.level); width = std::max(width, 2 * rp.half); }
                    }
            }
            if (rd.pts[m].y <= lvl + 2.2f) return;
            float hx = rd.pts[std::min(b, N - 1)].x - rd.pts[a].x, hz = rd.pts[std::min(b, N - 1)].z - rd.pts[a].z, hl = std::max(1e-3f, std::hypot(hx, hz));
            Bridge br;
            br.x = rd.pts[m].x; br.z = rd.pts[m].z; br.roadY = rd.pts[m].y;
            br.level = lvl; br.span = 5.f * (b - a) + 2.f; br.width = width;
            br.hx = hx / hl; br.hz = hz / hl;
            br.road = int(r); br.i0 = a; br.i1 = b;
            M.bridges.push_back(br);
        };
        // river crossings only: across the water and low banks (up to ~40 m each side; no giant dry-land viaducts)
        runs([&](int j) { return rd.pts[j].kind == 0 && wet[j]; }, 1.f, [&](int a, int b) {
            for (int q = 0; q < 8 && a > 0 && rd.pts[a - 1].kind == 0 && rd.pts[a - 1].y - g[a - 1] > 3.5f; ++q) --a;
            for (int q = 0; q < 8 && b < N - 1 && rd.pts[b + 1].kind == 0 && rd.pts[b + 1].y - g[b + 1] > 3.5f; ++q) ++b;
            bridgeRun(a, b);
        });
        (void)BRIDGE_CLEAR;
    }

    // ---------------------------------------------------------------- cut and fill
    // where the road is on the land, the grid is shaped gently to it (tight corridor so roads
    // don't carve wide scars into mountainsides); tunnels and bridges leave the land alone
    {
        const size_t NN = size_t(n) * n;
        std::vector<float> nd(NN, 1e9f), ny(NN, 0.f);
        std::vector<uint8_t> free(NN, 0);
        const float reach = 20.f;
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
            float lim = std::max(0.f, nd[c] - w0) * 0.9f;
            float target = ny[c] - 0.3f;
            float shaped = target + std::clamp(M.h[c] - target, -lim, lim);
            M.h[c] = lerpf(shaped, M.h[c], sstep(7.f, 18.f, nd[c]));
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
    // ---------------------------------------------------------------- biome-aware surfaces
    // Kept separate from topology & geometry: each point selects Asphalt, Cobble, Gravel or
    // Dirt from road class, local biome, and proximity to towns/villages.
    for (Road& rd : M.roads) {
        const size_t N = rd.pts.size();
        for (size_t j = 0; j < N; ++j) {
            RoadPt& p = rd.pts[j];
            p.cls = uint8_t(std::clamp(rd.cls, 0, ROAD_CLASSES - 1));
            float nearTown = 1e9f;
            int nearRank = 0;
            for (const Town& T : M.towns) {
                float d = std::hypot(T.x - p.x, T.z - p.z);
                if (d < nearTown) { nearTown = d; nearRank = T.rank; }
            }
            float w[BIOMES];
            M.biomeAt(p.x, p.z, w);
            uint8_t s = SurfAsphalt;
            if (p.kind != 0) {
                // bridges and tunnels stay paved (asphalt or stone)
                s = rd.cls == RoadGravel ? SurfGravel : SurfAsphalt;
            } else if (rd.cls == RoadPrimary) {
                s = (nearRank >= 2 && nearTown < 90.f) ? SurfCobble : SurfAsphalt;
            } else if (rd.cls == RoadSecondary) {
                s = (nearTown < (nearRank >= 2 ? 95.f : 65.f)) ? SurfCobble : SurfAsphalt;
            } else if (rd.cls == RoadLane) {
                if (nearTown < (nearRank >= 2 ? 115.f : 70.f)) s = SurfCobble;
                else if (w[Wetland] > 0.35f || w[Alpine] > 0.45f || w[Dunes] > 0.35f || w[Scrub] > 0.55f) s = SurfGravel;
                else if (nearTown > 650.f && (w[Forest] + w[Boreal]) > 0.65f) s = SurfGravel;
                else s = SurfAsphalt;
            } else {
                // RoadGravel: dirt in lush/forested country, gravel in rocky/alpine/arid country
                float rocky = w[Alpine] + w[Badlands] + w[Scrub] + w[Dunes] + w[Steppe];
                s = rocky > 0.42f ? SurfGravel : SurfDirt;
            }
            p.surface = s;
        }
        // smooth out short (< 35 m) surface flickers
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t j = 3; j + 3 < N; ++j)
                if (rd.pts[j - 3].surface == rd.pts[j + 3].surface && rd.pts[j].surface != rd.pts[j - 3].surface)
                    rd.pts[j].surface = rd.pts[j - 3].surface;
        }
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
            if (int(i) != a && d1[i] < 1e29f && d1[i] > 0.15f * L && d1[i] < 0.6f * L) cand.push_back(int(i));
        std::shuffle(cand.begin(), cand.end(), rng);
        if (cand.size() > 16) cand.resize(16);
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
    // round the corners at junctions with a width-safe minimum turning radius and resample
    chaikin(pts, 1);
    enforceMinRadius(pts, 9.5f);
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
