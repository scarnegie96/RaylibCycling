// Streaming world: 512 m terrain chunks at four levels of detail, built on worker threads
// around the camera (so roads of any length work), vegetation per chunk, the road ribbon,
// km posts, start / finish arches and the night-time lanterns.
#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <map>

#include "RenderUtil.h"
#include "Renderer.h"
#include "world/WorldMap.h"
#include "Profiler.h"
#include "Terrain.h"
#include "Ui.h"

using namespace rutil;

namespace {
constexpr float CS = 512.f;  // chunk size (m)
// quads per 512 m chunk by quality and detail level; the nearest level is fine enough for
// stream banks (16-bit indices allow up to 224 quads + skirts)
const int QUADS[3][4] = {{80, 48, 16, 8}, {160, 96, 24, 12}, {224, 112, 32, 16}};
const float VIEW[3] = {3800.f, 5500.f, 7500.f};
const float VEG_DIST[3] = {1400.f, 2200.f, 3200.f};
const float VEG_SPACING[3] = {12.f, 9.f, 7.f};
constexpr float LANTERN_SPACING = 100.f;  // a lamp every 100 m, alternating sides

// (far views: the near levels stay where they are, the trees' level reaches further)
int lodFor(float d, float vs = 1.f) { return d < 700 ? 0 : d < 1700 ? 1 : d < 3600 * vs ? 2 : 3; }
float boxDist(int cx, int cz, Vector3 f) {
    float x0 = cx * CS, z0 = cz * CS;
    float dx = std::max({x0 - f.x, 0.f, f.x - (x0 + CS)}), dz = std::max({z0 - f.z, 0.f, f.z - (z0 + CS)});
    return std::sqrt(dx * dx + dz * dz);
}

// ------------------------------------------------------------------ squared-off roads & real-world junctions
constexpr float ROAD_Y_OFF = 0.03f;
constexpr float VERGE_MID = 0.85f;
constexpr float VERGE_OUT = 3.0f;
constexpr float JUNC_UV_V = -2000.f;  // sentinel for FS_ROAD junction hub / corner verge mode

inline int surfRank(int s) {
    switch (s) {
        case wmap::SurfAsphalt: return 0;
        case wmap::SurfCobble:  return 1;
        case wmap::SurfGravel:  return 2;
        default:                return 3;
    }
}

inline Color roadSurfCol(int surf, int cls, float paintScale = 1.f) {
    unsigned char r = surf == wmap::SurfGravel ? 255 : 0;
    unsigned char g = surf == wmap::SurfDirt ? 255 : 0;
    unsigned char b = surf == wmap::SurfCobble ? 255 : 0;
    float baseA = surf == wmap::SurfAsphalt ? (cls == wmap::RoadPrimary ? 255.f : cls == wmap::RoadSecondary ? 140.f : 0.f) : 0.f;
    unsigned char a = (unsigned char)std::clamp(int(std::lround(baseA * std::clamp(paintScale, 0.f, 1.f))), 0, 255);
    return {r, g, b, a};
}

inline float cross2D(float ax, float az, float bx, float bz, float cx, float cz) {
    // Matches ((B - A) x (C - A)).y in raylib Y-up coords (> 0 means upward normal)
    return (bz - az) * (cx - ax) - (bx - ax) * (cz - az);
}

inline void addTriUp(MeshBuilder& rb, unsigned short i0, unsigned short i1, unsigned short i2) {
    float ax = rb.v[i0 * 3], az = rb.v[i0 * 3 + 2];
    float bx = rb.v[i1 * 3], bz = rb.v[i1 * 3 + 2];
    float cx = rb.v[i2 * 3], cz = rb.v[i2 * 3 + 2];
    float cr = cross2D(ax, az, bx, bz, cx, cz);
    if (std::fabs(cr) < 1e-6f) return;
    if (cr < 0.f) rb.tri(i0, i2, i1);
    else rb.tri(i0, i1, i2);
}

bool segIntersect2D(float ax, float az, float bx, float bz, float cx, float cz, float dx, float dz,
                    float& t, float& u, float& ix, float& iz) {
    float rx = bx - ax, rz = bz - az;
    float sx = dx - cx, sz = dz - cz;
    float den = rx * sz - rz * sx;
    if (std::fabs(den) < 1e-7f) return false;
    float qpx = cx - ax, qpz = cz - az;
    t = (qpx * sz - qpz * sx) / den;
    u = (qpx * rz - qpz * rx) / den;
    if (t < -1e-3f || t > 1.001f || u < -1e-3f || u > 1.001f) return false;
    t = std::clamp(t, 0.f, 1.f);
    u = std::clamp(u, 0.f, 1.f);
    ix = ax + rx * t;
    iz = az + rz * t;
    return true;
}

float segDist2D(float px, float pz, float ax, float az, float bx, float bz, float& tOut) {
    float ex = bx - ax, ez = bz - az;
    float l2 = ex * ex + ez * ez;
    float t = l2 > 1e-6f ? std::clamp(((px - ax) * ex + (pz - az) * ez) / l2, 0.f, 1.f) : 0.f;
    tOut = t;
    return std::hypot(px - (ax + ex * t), pz - (az + ez * t));
}

struct RoadCurve {
    const wmap::Road* rd = nullptr;
    std::vector<float> s;
    std::vector<Vector2> tng;  // unit horizontal tangent in forward (a -> b) order
    float total = 0.f;

    void init(const wmap::Road& R) {
        rd = &R;
        const size_t n = R.pts.size();
        s.assign(n, 0.f);
        tng.assign(n, {0.f, 1.f});
        for (size_t i = 1; i < n; ++i)
            s[i] = s[i - 1] + std::hypot(R.pts[i].x - R.pts[i - 1].x, R.pts[i].z - R.pts[i - 1].z);
        total = n ? s.back() : 0.f;
        for (size_t i = 0; i < n; ++i) {
            size_t ia = i > 0 ? i - 1 : 0;
            size_t ib = i + 1 < n ? i + 1 : (n ? n - 1 : 0);
            float dx = R.pts[ib].x - R.pts[ia].x, dz = R.pts[ib].z - R.pts[ia].z;
            float dl = std::hypot(dx, dz);
            if (dl > 1e-4f) tng[i] = {dx / dl, dz / dl};
            else if (i > 0) tng[i] = tng[i - 1];
        }
    }

    struct Sample {
        Vector3 pos;
        Vector3 fwd;    // unit horizontal direction pointing away from the chosen end
        Vector3 left;   // (fwd.z, 0, -fwd.x)
        Vector3 right;  // (-fwd.z, 0, fwd.x)
        int surf;
        int kind;
    };

    Sample at(bool fromA, float dist) const {
        const auto& P = rd->pts;
        const size_t n = P.size();
        float dFwd = fromA ? std::clamp(dist, 0.f, total) : std::clamp(total - dist, 0.f, total);
        size_t i = 0;
        if (n >= 2) {
            auto it = std::upper_bound(s.begin(), s.end(), dFwd);
            i = it == s.begin() ? 0 : size_t(it - s.begin() - 1);
            if (i + 1 >= n) i = n - 2;
        }
        size_t i1 = std::min(n - 1, i + 1);
        float segL = s[i1] - s[i];
        float f = segL > 1e-5f ? std::clamp((dFwd - s[i]) / segL, 0.f, 1.f) : 0.f;
        Vector3 pos{
            P[i].x + (P[i1].x - P[i].x) * f,
            P[i].y + (P[i1].y - P[i].y) * f,
            P[i].z + (P[i1].z - P[i].z) * f,
        };
        float tx = tng[i].x + (tng[i1].x - tng[i].x) * f;
        float tz = tng[i].y + (tng[i1].y - tng[i].y) * f;
        float tl = std::hypot(tx, tz);
        if (tl > 1e-4f) { tx /= tl; tz /= tl; }
        else { tx = tng[i].x; tz = tng[i].y; }
        if (!fromA) { tx = -tx; tz = -tz; }
        Vector3 fwd{tx, 0.f, tz};
        Vector3 right{-tz, 0.f, tx};
        Vector3 left{tz, 0.f, -tx};
        int surf = f < 0.5f ? P[i].surface : P[i1].surface;
        int kind = f < 0.5f ? P[i].kind : P[i1].kind;
        return {pos, fwd, left, right, surf, kind};
    }
};

// Ear-clipping triangulator for simple 2D (XZ) polygons; emits upward-facing triangles
void triangulatePolyXZ(MeshBuilder& rb, const std::vector<unsigned short>& poly) {
    const size_t n0 = poly.size();
    if (n0 < 3) return;
    std::vector<unsigned short> v = poly;
    // Remove consecutive duplicate vertices
    for (size_t i = 0; i < v.size();) {
        size_t nxt = (i + 1) % v.size();
        float dx = rb.v[v[nxt] * 3] - rb.v[v[i] * 3];
        float dz = rb.v[v[nxt] * 3 + 2] - rb.v[v[i] * 3 + 2];
        if (dx * dx + dz * dz < 1e-6f && v.size() > 3) v.erase(v.begin() + long(nxt));
        else ++i;
    }
    if (v.size() < 3) return;
    // Ensure positive signed area in our cross2D convention (CCW from +Y)
    double area = 0.0;
    for (size_t i = 0; i < v.size(); ++i) {
        size_t j = (i + 1) % v.size();
        area += double(rb.v[v[i] * 3 + 2]) * double(rb.v[v[j] * 3]) - double(rb.v[v[i] * 3]) * double(rb.v[v[j] * 3 + 2]);
    }
    if (area < 0.0) std::reverse(v.begin(), v.end());
    auto ptInTri = [&](float px, float pz, float ax, float az, float bx, float bz, float cx, float cz) {
        float c1 = cross2D(ax, az, bx, bz, px, pz);
        float c2 = cross2D(bx, bz, cx, cz, px, pz);
        float c3 = cross2D(cx, cz, ax, az, px, pz);
        return c1 >= -1e-4f && c2 >= -1e-4f && c3 >= -1e-4f;
    };
    int guard = int(v.size()) * int(v.size()) + 16;
    while (v.size() > 3 && guard-- > 0) {
        bool clipped = false;
        const size_t m = v.size();
        for (size_t i = 0; i < m; ++i) {
            unsigned short ia = v[(i + m - 1) % m], ib = v[i], ic = v[(i + 1) % m];
            float ax = rb.v[ia * 3], az = rb.v[ia * 3 + 2];
            float bx = rb.v[ib * 3], bz = rb.v[ib * 3 + 2];
            float cx = rb.v[ic * 3], cz = rb.v[ic * 3 + 2];
            if (cross2D(ax, az, bx, bz, cx, cz) <= 1e-5f) continue;
            bool empty = true;
            for (size_t k = 0; k < m; ++k) {
                unsigned short ik = v[k];
                if (ik == ia || ik == ib || ik == ic) continue;
                if (ptInTri(rb.v[ik * 3], rb.v[ik * 3 + 2], ax, az, bx, bz, cx, cz)) { empty = false; break; }
            }
            if (!empty) continue;
            addTriUp(rb, ia, ib, ic);
            v.erase(v.begin() + long(i));
            clipped = true;
            break;
        }
        if (!clipped) {
            // Degenerate/collinear fallback: clip best-area ear
            size_t best = 0;
            float bestA = -1e30f;
            const size_t m2 = v.size();
            for (size_t i = 0; i < m2; ++i) {
                unsigned short ia = v[(i + m2 - 1) % m2], ib = v[i], ic = v[(i + 1) % m2];
                float cr = cross2D(rb.v[ia * 3], rb.v[ia * 3 + 2], rb.v[ib * 3], rb.v[ib * 3 + 2], rb.v[ic * 3], rb.v[ic * 3 + 2]);
                if (cr > bestA) { bestA = cr; best = i; }
            }
            addTriUp(rb, v[(best + m2 - 1) % m2], v[best], v[(best + 1) % m2]);
            v.erase(v.begin() + long(best));
        }
    }
    if (v.size() == 3) addTriUp(rb, v[0], v[1], v[2]);
}

struct JuncBranch {
    int road = -1;
    bool fromA = true;
    float hw = 3.0f;
    int cls = 1;
    int surf = 0;
    float len = 0.f;
    float alpha = 0.f;
    bool isHub = true;
    RoadCurve curve;
    // Computed outputs for road ribbon seam matching
    float trim = 0.f;
    float yEdgeL = 0.f;
    float yEdgeR = 0.f;
    // For minor (hard-cut) branches
    int gapIdx = -1;
    float sGammaR = 0.f, sGammaL = 0.f;
    float tHitR = 0.f, tHitL = 0.f;
    Vector3 hitR{}, hitL{};
    std::vector<Vector3> mouthPts;
};

struct GammaPt {
    Vector3 pos;
    int owner;          // 0 = h_a left edge, 1 = corner C_a, 2 = h_b right edge
    float distOnBranch; // arc-length on h_a (owner 0) or h_b (owner 2)
    float s;            // cumulative 2D arc-length along gamma
};

struct JuncGap {
    Vector3 corner{};
    float tL = 0.f;  // arc-length on hub[a]
    float tR = 0.f;  // arc-length on hub[b]
    bool straight = false;
    std::vector<GammaPt> gamma;
    struct Mouth { float s0, s1; int minorIdx; };
    std::vector<Mouth> mouths;
};

struct JunctionSpec {
    bool valid = false;
    int node = -1;
    Vector3 center{};
    int hubSurf = wmap::SurfAsphalt;
    int bestCls = wmap::RoadGravel;
    float maxHW = 2.5f;
    std::vector<JuncBranch> hub;
    std::vector<JuncBranch> minor;
    std::vector<JuncGap> gaps;

    const JuncBranch* findBranch(int roadId, bool fromA) const {
        for (const auto& b : hub) if (b.road == roadId && b.fromA == fromA) return &b;
        for (const auto& b : minor) if (b.road == roadId && b.fromA == fromA) return &b;
        return nullptr;
    }
};

Vector3 sampleGamma(const std::vector<GammaPt>& G, float sq, int* ownerOut = nullptr, float* distOut = nullptr) {
    if (G.empty()) return {};
    if (sq <= G.front().s) {
        if (ownerOut) *ownerOut = G.front().owner;
        if (distOut) *distOut = G.front().distOnBranch;
        return G.front().pos;
    }
    if (sq >= G.back().s) {
        if (ownerOut) *ownerOut = G.back().owner;
        if (distOut) *distOut = G.back().distOnBranch;
        return G.back().pos;
    }
    size_t i = 0;
    while (i + 2 < G.size() && G[i + 1].s < sq) ++i;
    float ds = G[i + 1].s - G[i].s;
    float f = ds > 1e-5f ? std::clamp((sq - G[i].s) / ds, 0.f, 1.f) : 0.f;
    if (ownerOut) *ownerOut = f < 0.5f ? G[i].owner : G[i + 1].owner;
    if (distOut) {
        if (G[i].owner == G[i + 1].owner) *distOut = G[i].distOnBranch + (G[i + 1].distOnBranch - G[i].distOnBranch) * f;
        else *distOut = f < 0.5f ? G[i].distOnBranch : G[i + 1].distOnBranch;
    }
    return Vector3Lerp(G[i].pos, G[i + 1].pos, f);
}

// Compute exact deterministic squared-off junction geometry for node `ni`
JunctionSpec computeJunction(const wmap::Map& M, int ni) {
    JunctionSpec J;
    if (ni < 0 || ni >= int(M.nodes.size())) return J;
    const auto& nd = M.nodes[ni];
    if (nd.roads.size() < 3) return J;

    std::vector<JuncBranch> all;
    std::vector<std::pair<int, bool>> seen;
    for (int r : nd.roads) {
        if (r < 0 || r >= int(M.roads.size())) continue;
        const auto& RD = M.roads[r];
        if (RD.pts.size() < 2) continue;
        auto addEnd = [&](bool fromA) {
            for (auto [sr, sf] : seen) if (sr == r && sf == fromA) return;
            seen.push_back({r, fromA});
            JuncBranch br;
            br.road = r;
            br.fromA = fromA;
            br.hw = wmap::roadHalfWidth(RD.cls);
            br.cls = RD.cls;
            br.surf = fromA ? RD.pts.front().surface : RD.pts.back().surface;
            br.curve.init(RD);
            br.len = br.curve.total;
            auto s0 = br.curve.at(fromA, 0.f);
            // Use outgoing direction over the first ~4 m for robust angular ordering
            auto s1 = br.curve.at(fromA, std::min(4.f, br.len * 0.25f));
            float dx = s1.pos.x - s0.pos.x, dz = s1.pos.z - s0.pos.z;
            if (std::hypot(dx, dz) < 0.1f) { dx = s0.fwd.x; dz = s0.fwd.z; }
            br.alpha = std::atan2(dx, dz);
            all.push_back(std::move(br));
        };
        if (RD.a == ni) addEnd(true);
        if (RD.b == ni) addEnd(false);
    }
    if (all.size() < 3) return J;

    J.valid = true;
    J.node = ni;
    J.center = {nd.x, nd.y + ROAD_Y_OFF, nd.z};
    int surfCnt[4] = {};
    int surfBestCls[4] = {99, 99, 99, 99};
    for (const auto& br : all) {
        J.maxHW = std::max(J.maxHW, br.hw);
        J.bestCls = std::min(J.bestCls, br.cls);
        int s = std::clamp(br.surf, 0, 3);
        surfCnt[s]++;
        surfBestCls[s] = std::min(surfBestCls[s], br.cls);
    }
    // Pick dominant hub surface: highest-priority surface appearing >= 2 times, else highest-priority surface overall
    bool anyPair = false;
    for (int s = 0; s < 4; ++s) if (surfCnt[s] >= 2) anyPair = true;
    int bestS = 0, bestKey = 999999;
    for (int s = 0; s < 4; ++s) {
        if (surfCnt[s] == 0) continue;
        if (anyPair && surfCnt[s] < 2) continue;
        int key = surfBestCls[s] * 10 + surfRank(s);
        if (key < bestKey) { bestKey = key; bestS = s; }
    }
    J.hubSurf = bestS;

    for (auto& br : all) {
        br.isHub = (br.surf == J.hubSurf);
        if (br.isHub) J.hub.push_back(std::move(br));
        else J.minor.push_back(std::move(br));
    }
    auto byAlpha = [](const JuncBranch& a, const JuncBranch& b) { return a.alpha < b.alpha; };
    std::sort(J.hub.begin(), J.hub.end(), byAlpha);
    std::sort(J.minor.begin(), J.minor.end(), byAlpha);

    // Edge-case: all branches have distinct surfaces (H == 1): promote all to angular corner layout
    // while keeping hubSurf on the core polygon and hard-cutting the non-hub branches cleanly.
    const bool singleHub = J.hub.size() == 1;
    if (singleHub) {
        // Compute mutual corners around all branches in angular order, keeping isHub flags
        for (auto& br : J.minor) J.hub.push_back(std::move(br));
        J.minor.clear();
        std::sort(J.hub.begin(), J.hub.end(), byAlpha);
    }

    const size_t H = J.hub.size();
    J.gaps.resize(H);

    // Helper: sample edge polyline (side = -1 for left, +1 for right)
    auto sampleEdge = [](const JuncBranch& br, float side, float maxD) {
        struct EP { Vector3 p; float d; };
        std::vector<EP> out;
        int steps = std::max(2, int(std::ceil(maxD / 2.f)));
        for (int k = 0; k <= steps; ++k) {
            float d = maxD * float(k) / steps;
            auto sm = br.curve.at(br.fromA, d);
            Vector3 q = Vector3Add(sm.pos, Vector3Scale(sm.right, side * br.hw));
            q.y = sm.pos.y + ROAD_Y_OFF;
            out.push_back({q, d});
        }
        return out;
    };

    // 1. Compute corner C[a] and continuous outer boundary polyline gamma[a] for each hub gap (a -> b)
    for (size_t a = 0; a < H; ++a) {
        size_t b = (a + 1) % H;
        const auto& ha = J.hub[a];
        const auto& hb = J.hub[b];
        float delta = hb.alpha - ha.alpha;
        if (delta <= 0.f) delta += 2.f * PI_F;

        float maxA = std::min(22.f, ha.len * 0.40f);
        float maxB = std::min(22.f, hb.len * 0.40f);
        auto eL = sampleEdge(ha, -1.f, maxA);
        auto eR = sampleEdge(hb, +1.f, maxB);

        JuncGap& gap = J.gaps[a];
        if (delta >= 2.75f) {
            // Straight or reflex exterior edge (back side of a T/Y junction)
            gap.straight = true;
            gap.tL = 0.f;
            gap.tR = 0.f;
            auto sa = ha.curve.at(ha.fromA, 0.f);
            auto sb = hb.curve.at(hb.fromA, 0.f);
            Vector3 midDir = Vector3Add(sa.left, sb.right);
            float ml = std::hypot(midDir.x, midDir.z);
            if (ml < 1e-3f) midDir = sa.left;
            else { midDir.x /= ml; midDir.z /= ml; }
            float cosHalf = std::max(0.75f, ml * 0.5f);
            float reach = std::min(std::max(ha.hw, hb.hw) * 1.15f, 0.5f * (ha.hw + hb.hw) / cosHalf);
            gap.corner = {nd.x + midDir.x * reach, nd.y + ROAD_Y_OFF, nd.z + midDir.z * reach};
        } else {
            // Search for outermost 2D polyline edge-edge intersection
            bool hit = false;
            float bestSum = -1.f, bestDA = 0.f, bestDB = 0.f, bestX = nd.x, bestZ = nd.z;
            for (size_t i = 0; i + 1 < eL.size(); ++i) {
                for (size_t k = 0; k + 1 < eR.size(); ++k) {
                    float t, u, ix, iz;
                    if (segIntersect2D(eL[i].p.x, eL[i].p.z, eL[i + 1].p.x, eL[i + 1].p.z,
                                       eR[k].p.x, eR[k].p.z, eR[k + 1].p.x, eR[k + 1].p.z, t, u, ix, iz)) {
                        float da = eL[i].d + (eL[i + 1].d - eL[i].d) * t;
                        float db = eR[k].d + (eR[k + 1].d - eR[k].d) * u;
                        if (da + db > bestSum) {
                            bestSum = da + db; bestDA = da; bestDB = db; bestX = ix; bestZ = iz; hit = true;
                        }
                    }
                }
            }
            if (hit) {
                gap.tL = bestDA;
                gap.tR = bestDB;
                float yA = ha.curve.at(ha.fromA, bestDA).pos.y + ROAD_Y_OFF;
                float yB = hb.curve.at(hb.fromA, bestDB).pos.y + ROAD_Y_OFF;
                gap.corner = {bestX, 0.5f * (yA + yB), bestZ};
            } else {
                // Analytical fallback for obtuse mismatched widths or very acute angles
                float sinD = std::max(0.18f, std::sin(delta));
                float cosD = std::cos(delta);
                float ta = (hb.hw + ha.hw * cosD) / sinD;
                float sb = (ha.hw + hb.hw * cosD) / sinD;
                gap.tL = std::clamp(ta, 0.f, maxA);
                gap.tR = std::clamp(sb, 0.f, maxB);
                auto pa = ha.curve.at(ha.fromA, gap.tL);
                auto pb = hb.curve.at(hb.fromA, gap.tR);
                Vector3 qA = Vector3Add(pa.pos, Vector3Scale(pa.left, ha.hw));
                Vector3 qB = Vector3Add(pb.pos, Vector3Scale(pb.right, hb.hw));
                qA.y = pa.pos.y + ROAD_Y_OFF;
                qB.y = pb.pos.y + ROAD_Y_OFF;
                if (ta >= 0.f && sb < 0.f) gap.corner = qA;
                else if (sb >= 0.f && ta < 0.f) gap.corner = qB;
                else gap.corner = Vector3Lerp(qA, qB, 0.5f);
            }
        }

        // Build continuous outer boundary polyline gamma[a]: h_a left edge (maxA -> tL) -> corner -> h_b right edge (tR -> maxB)
        auto pushG = [&](Vector3 p, int owner, float dBranch) {
            if (!gap.gamma.empty()) {
                float dd = std::hypot(p.x - gap.gamma.back().pos.x, p.z - gap.gamma.back().pos.z);
                if (dd < 0.05f) return;
                gap.gamma.push_back({p, owner, dBranch, gap.gamma.back().s + dd});
            } else {
                gap.gamma.push_back({p, owner, dBranch, 0.f});
            }
        };
        for (int i = int(eL.size()) - 1; i >= 0; --i) {
            if (eL[i].d > gap.tL + 0.15f) pushG(eL[i].p, 0, eL[i].d);
        }
        pushG(gap.corner, 1, 0.f);
        for (size_t k = 0; k < eR.size(); ++k) {
            if (eR[k].d > gap.tR + 0.15f) pushG(eR[k].p, 2, eR[k].d);
        }
    }

    // 2. Intersect every hard-cut minor branch against its gap's outer boundary polyline gamma[a]
    std::vector<float> mouthTrim(H, 0.f);
    for (size_t mi = 0; mi < J.minor.size(); ++mi) {
        auto& m = J.minor[mi];
        // Locate which hub gap (a -> b) contains m.alpha
        int gIdx = int(H) - 1;
        for (size_t a = 0; a < H; ++a) {
            size_t b = (a + 1) % H;
            float da = m.alpha - J.hub[a].alpha;
            if (da < 0.f) da += 2.f * PI_F;
            float span = J.hub[b].alpha - J.hub[a].alpha;
            if (span <= 0.f) span += 2.f * PI_F;
            if (da <= span + 1e-4f) { gIdx = int(a); break; }
        }
        m.gapIdx = gIdx;
        JuncGap& gap = J.gaps[gIdx];
        const auto& G = gap.gamma;
        float maxM = std::min(22.f, m.len * 0.40f);
        auto eR = sampleEdge(m, +1.f, maxM);
        auto eL = sampleEdge(m, -1.f, maxM);

        auto hitGamma = [&](const decltype(eR)& edge, float& tHit, float& sHit, Vector3& pHit) -> bool {
            bool ok = false;
            float bestT = -1.f;
            for (size_t i = 0; i + 1 < edge.size(); ++i) {
                for (size_t k = 0; k + 1 < G.size(); ++k) {
                    float t, u, ix, iz;
                    if (segIntersect2D(edge[i].p.x, edge[i].p.z, edge[i + 1].p.x, edge[i + 1].p.z,
                                       G[k].pos.x, G[k].pos.z, G[k + 1].pos.x, G[k + 1].pos.z, t, u, ix, iz)) {
                        float dm = edge[i].d + (edge[i + 1].d - edge[i].d) * t;
                        if (dm > bestT) {
                            bestT = dm;
                            tHit = dm;
                            sHit = G[k].s + (G[k + 1].s - G[k].s) * u;
                            pHit = {ix, G[k].pos.y + (G[k + 1].pos.y - G[k].pos.y) * u, iz};
                            ok = true;
                        }
                    }
                }
            }
            if (ok) return true;
            // Closest point fallback onto gamma
            float bestD = 1e9f;
            for (size_t i = 0; i < edge.size(); ++i) {
                for (size_t k = 0; k + 1 < G.size(); ++k) {
                    float u;
                    float dd = segDist2D(edge[i].p.x, edge[i].p.z, G[k].pos.x, G[k].pos.z, G[k + 1].pos.x, G[k + 1].pos.z, u);
                    if (dd < bestD) {
                        bestD = dd;
                        tHit = edge[i].d;
                        sHit = G[k].s + (G[k + 1].s - G[k].s) * u;
                        pHit = Vector3Lerp(G[k].pos, G[k + 1].pos, u);
                    }
                }
            }
            return bestD < 1e8f;
        };

        hitGamma(eR, m.tHitR, m.sGammaR, m.hitR);
        hitGamma(eL, m.tHitL, m.sGammaL, m.hitL);
        if (m.sGammaR > m.sGammaL) {
            std::swap(m.sGammaR, m.sGammaL);
            std::swap(m.hitR, m.hitL);
            std::swap(m.tHitR, m.tHitL);
        }
        // Extract exact mouth polyline along gamma from sGammaR to sGammaL
        m.mouthPts.clear();
        m.mouthPts.push_back(m.hitR);
        for (const auto& gp : G)
            if (gp.s > m.sGammaR + 0.1f && gp.s < m.sGammaL - 0.1f) m.mouthPts.push_back(gp.pos);
        m.mouthPts.push_back(m.hitL);

        gap.mouths.push_back({m.sGammaR, m.sGammaL, int(mi)});

        // Ensure hub branches trim at least out to the hard-cut mouth endpoints so their verges never cover the mouth
        int owR = 1, owL = 1;
        float dR = 0.f, dL = 0.f;
        sampleGamma(G, m.sGammaR, &owR, &dR);
        sampleGamma(G, m.sGammaL, &owL, &dL);
        size_t bIdx = (size_t(gIdx) + 1) % H;
        if (owR == 0) mouthTrim[gIdx] = std::max(mouthTrim[gIdx], dR);
        if (owL == 0) mouthTrim[gIdx] = std::max(mouthTrim[gIdx], dL);
        if (owR == 2) mouthTrim[bIdx] = std::max(mouthTrim[bIdx], dR);
        if (owL == 2) mouthTrim[bIdx] = std::max(mouthTrim[bIdx], dL);

        m.trim = std::clamp(std::max(m.tHitR, m.tHitL), 0.5f, maxM);
        auto smT = m.curve.at(m.fromA, m.trim);
        float yMid = smT.pos.y + ROAD_Y_OFF;
        // Match exact mouth corner heights at the ribbon seam
        m.yEdgeR = (std::fabs(m.trim - m.tHitR) < 0.25f) ? m.hitR.y : yMid;
        m.yEdgeL = (std::fabs(m.trim - m.tHitL) < 0.25f) ? m.hitL.y : yMid;
    }

    // Sort mouths along each gap by s0
    for (auto& gap : J.gaps)
        std::sort(gap.mouths.begin(), gap.mouths.end(), [](const auto& a, const auto& b) { return a.s0 < b.s0; });

    // 3. Finalize trim & edge heights for every hub branch
    for (size_t a = 0; a < H; ++a) {
        size_t prev = (a + H - 1) % H;
        auto& h = J.hub[a];
        float maxH = std::min(22.f, h.len * 0.40f);
        h.trim = std::clamp(std::max({0.5f, J.gaps[a].tL, J.gaps[prev].tR, mouthTrim[a]}), 0.5f, maxH);
        auto sm = h.curve.at(h.fromA, h.trim);
        float yBase = sm.pos.y + ROAD_Y_OFF;
        h.yEdgeL = (!J.gaps[a].straight && std::fabs(h.trim - J.gaps[a].tL) < 0.25f) ? J.gaps[a].corner.y : yBase;
        h.yEdgeR = (!J.gaps[prev].straight && std::fabs(h.trim - J.gaps[prev].tR) < 0.25f) ? J.gaps[prev].corner.y : yBase;
    }

    return J;
}
}  // namespace

struct Renderer::ChunkData {
    int cx = 0, cz = 0, lod = 0, version = 0, world = 0;
    MeshBuilder mb, water, roads;
    Vector3 center{};
    float radius = 0;
    bool hasVeg = false, fine = false;
    std::vector<Matrix> veg[VEG_SETS];
    std::vector<Vector3> vegPos[VEG_SETS];
    std::vector<float> hgrid, rgrid, wgrid;
    int gridQ = 0;
};

// ------------------------------------------------------------------ workers
void Renderer::startWorkers() {
    quit_ = false;
    unsigned n = std::max(2u, std::min(6u, std::thread::hardware_concurrency() > 1 ? std::thread::hardware_concurrency() - 1 : 1u));
    for (unsigned i = 0; i < n; ++i) workers_.emplace_back([this] { workerLoop(); });
}

void Renderer::stopWorkers() {
    {
        std::lock_guard<std::mutex> lk(qm_);
        quit_ = true;
        jobs_.clear();
    }
    qcv_.notify_all();
    for (auto& t : workers_) if (t.joinable()) t.join();
    workers_.clear();
    for (auto* d : done_) delete d;
    done_.clear();
    inFlight_.clear();
}

void Renderer::workerLoop() {
    for (;;) {
        Job j;
        {
            std::unique_lock<std::mutex> lk(qm_);
            qcv_.wait(lk, [&] { return quit_ || !jobs_.empty(); });
            if (quit_) return;
            j = jobs_.front();
            jobs_.pop_front();
            ++active_;
        }
        if (j.lod < 0) {  // an erosion tile: run it, nothing to upload
            j.course->field().prepareTile(j.cx, j.cz);
            std::lock_guard<std::mutex> lk(qm_);
            --active_;
            continue;
        }
        auto* d = new ChunkData(buildChunk(j, quality_));
        d->world = j.version >> 16;
        d->version = j.version & 0xFFFF;
        {
            std::lock_guard<std::mutex> lk(qm_);
            done_.push_back(d);
            --active_;
        }
    }
}

Renderer::ChunkData Renderer::buildChunk(const Job& j, int quality) {
    const Course& C = *j.course;
    ChunkData d;
    d.cx = j.cx; d.cz = j.cz; d.lod = j.lod;
    const int Q = QUADS[std::clamp(quality, 0, 2)][j.lod];
    const float step = CS / Q;
    const float x0 = j.cx * CS, z0 = j.cz * CS;
    // border of K samples: normals need one, curvature is taken over ~8 m whatever the LOD
    const int K = std::clamp(int(std::lround(8.f / step)), 1, 4);
    const int G = Q + 1 + 2 * K;
    // near chunks get the particle-eroded surface (the erosion tiles are built here, on the
    // worker, the first time any chunk needs them); far chunks the landform + rivers only
    const terrain::Field& F = C.field();
    const wmap::Map* WM = C.world();   // a generated world, or null
    // erosion runs as its own job; until it's done near chunks use the landform + rivers
    const bool fine = j.lod <= 1 && F.tileReady(j.cx, j.cz);
    d.fine = fine;
    std::vector<terrain::Sample> sm(size_t(G) * G);
    std::vector<float> h(size_t(G) * G), rd(size_t(G) * G);
    for (int z = 0; z < G; ++z)
        for (int x = 0; x < G; ++x) {
            float wx = x0 + (x - K) * step, wz = z0 + (z - K) * step;
            size_t id = size_t(z) * G + x;
            sm[id] = fine ? F.sample(wx, wz) : F.macro(wx, wz);
            h[id] = sm[id].h;
            rd[id] = sm[id].road;
        }
    auto H = [&](int x, int z) { return h[size_t(z + K) * G + (x + K)]; };  // x,z in -K..Q+K
    auto SM = [&](int x, int z) -> const terrain::Sample& { return sm[size_t(z + K) * G + (x + K)]; };
    float minY = 1e9f, maxY = -1e9f;
    MeshBuilder& b = d.mb;
    const float hw = C.roadHalfWidth();
    auto u8 = [](float v) { return (unsigned char)std::clamp(int(v * 255.f + 0.5f), 0, 255); };
    for (int z = 0; z <= Q; ++z)
        for (int x = 0; x <= Q; ++x) {
            float y = H(x, z);
            minY = std::min(minY, y); maxY = std::max(maxY, y);
            Vector3 nn = Vector3Normalize({H(x - 1, z) - H(x + 1, z), 2 * step, H(x, z - 1) - H(x, z + 1)});
            const terrain::Sample& q = SM(x, z);
            float shoulder = 1.f - smooth(hw + 1.f, 11.f, q.road);
            float under = q.water > y ? std::min(1.f, (q.water - y) / 3.f) : 0.f;
            // colour: road shoulder, streams, fresh sediment; uv: scoured ground, shore / underwater
            float shore = std::max(q.bank * 0.5f, under > 0.f ? 0.5f + 0.5f * under : 0.f);
            // alpha = curvature (0.5 flat, > 0.5 concave: hollows, valley floors, the foot of
            // cliffs; < 0.5 convex: ridges, spurs, crests), scaled per metre so LODs agree
            float cs = K * step;
            float lap = (H(x - K, z) + H(x + K, z) + H(x, z - K) + H(x, z + K) - 4.f * y) / (cs * cs);
            float curv = std::clamp(0.5f + lap * 14.f, 0.f, 1.f);
            b.add({x0 + x * step, y, z0 + z * step}, nn, {q.scour, shore},
                  {u8(shoulder), u8(q.wet), u8(q.sediment), u8(curv)});
            {   // low-frequency texturing fields (geology, moisture, patches, tone, strata), so the
                // terrain shader doesn't evaluate ~20 noise octaves per pixel
                const float X = x0 + x * step, Z = z0 + z * step;
                float wx = fbm(X * 0.0018f + 3.1f, Z * 0.0018f, 3, 901) - 0.5f, wz = fbm(X * 0.0018f, Z * 0.0018f + 7.7f, 3, 902) - 0.5f;
                float region = fbm(X * 0.0009f + wx * 1.6f, Z * 0.0009f + wz * 1.6f, 3, 903);
                float moist = fbm(X * 0.0024f + wx * 1.2f + 11.f, Z * 0.0024f + wz * 1.2f, 3, 904);
                if (q.moist >= 0) {   // a generated world: its geology and soil moisture, with a little texture
                    region = std::clamp(q.geology + (region - 0.5f) * 0.25f, 0.f, 1.f);
                    moist = std::clamp(q.moist + (moist - 0.5f) * 0.2f, 0.f, 1.f);
                }
                float patch = fbm(X * 0.011f + wx * 2.f, Z * 0.011f + wz * 2.f, 3, 905);
                float tone = fbm(X * 0.03f + wx * 3.f, Z * 0.03f + wz * 3.f, 3, 906);
                float band = wx * 2.5f + fbm(X * 0.004f, Z * 0.004f, 3, 907) * 0.9f;
                // generated worlds: the broad tone channel carries the desert tint instead
                // (the shader takes its tone from the patches), the second uv channel the sand
                if (q.moist >= 0) tone = q.arid;
                b.extra({region, moist, patch, tone}, {band, q.moist >= 0 ? q.sand : 0.f});
            }
        }
    for (int z = 0; z < Q; ++z)
        for (int x = 0; x < Q; ++x) {
            unsigned short a = z * (Q + 1) + x, bb = (z + 1) * (Q + 1) + x;
            b.tri(a, bb, a + 1);
            b.tri(a + 1, bb, bb + 1);
        }
    // skirts hide cracks between neighbouring chunks of different detail
    const float skirt = step * 1.5f + 2.f;
    auto edge = [&](int x, int z) { return (unsigned short)(z * (Q + 1) + x); };
    auto addSkirt = [&](std::vector<unsigned short> e, bool flip) {
        std::vector<unsigned short> lo;
        for (auto i : e) {
            Vector3 p{b.v[i * 3], b.v[i * 3 + 1] - skirt, b.v[i * 3 + 2]};
            Vector3 nn{b.n[i * 3], b.n[i * 3 + 1], b.n[i * 3 + 2]};
            lo.push_back(b.add(p, nn, {b.t[i * 2], b.t[i * 2 + 1]}, {b.c[i * 4], 0, 0, b.c[i * 4 + 3]}));
            b.extra({b.tg[i * 4], b.tg[i * 4 + 1], b.tg[i * 4 + 2], b.tg[i * 4 + 3]}, {b.t2[i * 2], 0});
        }
        for (size_t k = 0; k + 1 < e.size(); ++k) {
            if (flip) { b.tri(e[k], e[k + 1], lo[k]); b.tri(lo[k], e[k + 1], lo[k + 1]); }
            else { b.tri(e[k], lo[k], e[k + 1]); b.tri(lo[k], lo[k + 1], e[k + 1]); }
        }
    };
    std::vector<unsigned short> e0, e1, e2, e3;
    for (int i = 0; i <= Q; ++i) { e0.push_back(edge(i, 0)); e1.push_back(edge(i, Q)); e2.push_back(edge(0, i)); e3.push_back(edge(Q, i)); }
    addSkirt(e0, false); addSkirt(e1, true); addSkirt(e2, true); addSkirt(e3, false);
    // water: each river as a ribbon along its smooth centreline and each lake as a disc,
    // both with an analytic, soft edge (the water pass covers terrain that sits only a hair
    // above the surface, so shores follow these curves, not the terrain grid)
    {
        std::vector<terrain::Waterway> ways;
        std::vector<terrain::LakeShape> lakes;
        F.waterIn(x0, z0, x0 + CS, z0 + CS, ways, lakes);
        MeshBuilder& wb = d.water;
        const float minW = j.lod >= 2 ? 4.5f : 0.f;  // keep substantial rivers visible from mountain viewpoints
        const float cols[7] = {-1.f, -0.78f, -0.40f, 0.f, 0.40f, 0.78f, 1.f};
        for (const auto& w : ways) {
            const size_t n = w.v.size();
            if (n < 2 || w.v[0].half * 2 < minW) continue;
            // Precompute fold-free 7-column cross-sections extending cleanly into the bank contour
            // so FS_WATER depth-feathering carves organic, curved shorelines even on 80 m trunk rivers.
            std::vector<Vector3> rows(n * 7);
            for (size_t i = 0; i < n; ++i) {
                const auto& v = w.v[i];
                const auto& pa = w.v[i > 0 ? i - 1 : i];
                const auto& pb = w.v[i + 1 < n ? i + 1 : i];
                float tx = pb.x - pa.x, tz = pb.z - pa.z, tl = std::max(1e-3f, std::hypot(tx, tz));
                float fx = tx / tl, fz = tz / tl;
                float rx = fz, rz = -fx;
                float we = v.half + std::clamp(2.2f + v.half * 0.16f, 2.2f, 6.2f);  // tuck past organic bank coves
                for (int c = 0; c < 7; ++c) {
                    Vector3 q{v.x + rx * we * cols[c], v.level, v.z + rz * we * cols[c]};
                    if (i > 0) {
                        const Vector3& prev = rows[(i - 1) * 7 + c];
                        float along = (q.x - prev.x) * fx + (q.z - prev.z) * fz;
                        if (along < 0.04f) {
                            float push = 0.04f - along;
                            q.x += fx * push;
                            q.z += fz * push;
                        }
                    }
                    rows[i * 7 + c] = q;
                }
            }
            auto emitRow = [&](size_t i) {
                const auto& v = w.v[i];
                float speed = std::hypot(v.vx, v.vz);
                float rScale = std::clamp(v.half / 32.f, 0.f, 1.f);
                unsigned short first = 0;
                for (int c = 0; c < 7; ++c) {
                    unsigned short id = wb.add(rows[i * 7 + c], {0, 1, 0}, {v.vx, v.vz},
                                               {u8(std::fabs(cols[c])), u8(speed / 4.2f), u8(rScale), 255});
                    if (c == 0) first = id;
                }
                return first;
            };
            unsigned short prevBase = 0;
            bool havePrev = false;
            for (size_t i = 0; i + 1 < n; ++i) {
                float mx = 0.5f * (w.v[i].x + w.v[i + 1].x), mz = 0.5f * (w.v[i].z + w.v[i + 1].z);
                if (mx < x0 || mx >= x0 + CS || mz < z0 || mz >= z0 + CS) { havePrev = false; continue; }
                if (wb.v.size() / 3 > 60000) break;
                unsigned short a0 = havePrev ? prevBase : emitRow(i);
                unsigned short b0 = emitRow(i + 1);
                for (int c = 0; c < 6; ++c) {
                    wb.tri(a0 + c, a0 + c + 1, b0 + c);
                    wb.tri(a0 + c + 1, b0 + c + 1, b0 + c);
                }
                prevBase = b0;
                havePrev = true;
            }
        }
        if (WM) {   // a generated world's lakes follow their basins: flat water sheet clipped cleanly by the smooth terrain contour
            std::vector<terrain::LakeCell> lc;
            F.lakeCellsIn(x0, z0, x0 + CS, z0 + CS, lc);
            for (const auto& L : lc) {
                if (wb.v.size() / 3 > 60000) break;
                float hsz = L.size * 0.5f + 0.6f;
                // r = 0 (open water): FS_WATER uses true physical depth vDepth for smooth curved shoreline & shoreline-only foam
                // (g = 255 marks the sea: swell, surf on the shore, deep ocean colour)
                const unsigned char sg = L.sea ? 255 : 0;
                unsigned short a0 = wb.add({L.x - hsz, L.level, L.z - hsz}, {0, 1, 0}, {0, 0}, {0, sg, 0, 255});
                wb.add({L.x + hsz, L.level, L.z - hsz}, {0, 1, 0}, {0, 0}, {0, sg, 0, 255});
                wb.add({L.x + hsz, L.level, L.z + hsz}, {0, 1, 0}, {0, 0}, {0, sg, 0, 255});
                wb.add({L.x - hsz, L.level, L.z + hsz}, {0, 1, 0}, {0, 0}, {0, sg, 0, 255});
                wb.tri(a0, a0 + 2, a0 + 1);
                wb.tri(a0, a0 + 3, a0 + 2);
            }
        }
        for (const auto& L : lakes) {
            if (wb.v.size() / 3 > 60000) break;
            const int N = terrain::LakeShape::N;
            unsigned short c0 = wb.add({L.x, L.level, L.z}, {0, 1, 0}, {0, 0}, {0, 0, 0, 255});
            unsigned short ring = 0;
            for (int a = 0; a < N; ++a) {
                float ang = 6.2831853f * a / N, cx = std::cos(ang), cz = std::sin(ang);
                for (int q = 0; q < 2; ++q) {  // inner ring (fully opaque), shore ring (fades)
                    float rr = L.radius[a] * (q == 0 ? 0.82f : 1.04f);
                    unsigned short id = wb.add({L.x + cx * rr, L.level, L.z + cz * rr}, {0, 1, 0}, {0, 0}, {u8(q == 0 ? 0.8f : 1.f), 0, 0, 255});
                    if (a == 0 && q == 0) ring = id;
                }
            }
            for (int a = 0; a < N; ++a) {
                unsigned short i0 = ring + 2 * a, i1 = ring + 2 * ((a + 1) % N);
                wb.tri(c0, i1, i0);
                wb.tri(i0, i1, i0 + 1);
                wb.tri(i1, i1 + 1, i0 + 1);
            }
        }
    }
    // Generated world roads: unified 7-column ribbons + squared-off CAD junctions with hard surface cuts
    if (WM && j.lod <= 2) {
        MeshBuilder& rb = d.roads;
        const float HC = 64.f;
        auto ground = [&](float wx, float wz) { return (fine ? F.sample(wx, wz) : F.macro(wx, wz)).h; };

        // Voronoi verge clearance: clamp outward verge distance so no road's gravel/grass verge
        // ever crosses onto an intersecting or parallel road's pavement.
        auto vergeReach = [&](Vector3 edgePos, Vector3 outDir, int ignA, int ignB, float maxOut) -> float {
            if (maxOut <= 0.01f) return 0.f;
            int gx0 = int(std::floor(edgePos.x / HC)), gz0 = int(std::floor(edgePos.z / HC));
            float lx = edgePos.x - gx0 * HC, lz = edgePos.z - gz0 * HC;
            int dx0 = lx < 18.f ? -1 : 0, dx1 = lx > HC - 18.f ? 1 : 0;
            int dz0 = lz < 18.f ? -1 : 0, dz1 = lz > HC - 18.f ? 1 : 0;
            float best = maxOut;
            for (int dz = dz0; dz <= dz1; ++dz)
                for (int dx = dx0; dx <= dx1; ++dx) {
                    auto it = WM->roadCells.find((int64_t(gx0 + dx) << 32) ^ int64_t(uint32_t(gz0 + dz)));
                    if (it == WM->roadCells.end()) continue;
                    for (const auto& rf : it->second) {
                        if (rf.a == ignA || rf.a == ignB) continue;
                        const auto& OR = WM->roads[rf.a];
                        const auto& pa = OR.pts[rf.b];
                        const auto& pb = OR.pts[rf.b + 1];
                        if (pa.kind == 1 && pb.kind == 1) continue;
                        float mx = 0.5f * (pa.x + pb.x), mz = 0.5f * (pa.z + pb.z);
                        if (std::fabs(edgePos.x - mx) > 18.f || std::fabs(edgePos.z - mz) > 18.f) continue;
                        float ohw = wmap::roadHalfWidth(OR.cls);
                        float t0;
                        float d0 = segDist2D(edgePos.x, edgePos.z, pa.x, pa.z, pb.x, pb.z, t0);
                        float oy = pa.y + (pb.y - pa.y) * t0;
                        if (std::fabs(oy - (edgePos.y - ROAD_Y_OFF)) > 3.2f) continue;
                        if (d0 - ohw <= 0.06f) return 0.f;
                        float px = edgePos.x + outDir.x * best, pz = edgePos.z + outDir.z * best;
                        float t1;
                        float d1 = segDist2D(px, pz, pa.x, pa.z, pb.x, pb.z, t1);
                        if (d1 - ohw >= best + 0.06f) continue;
                        // Binary search largest s in [0, best] staying on our side of the Voronoi bisector
                        float lo = 0.f, hi = best;
                        for (int itB = 0; itB < 6; ++itB) {
                            float mid = 0.5f * (lo + hi);
                            float qx = edgePos.x + outDir.x * mid, qz = edgePos.z + outDir.z * mid;
                            float tm;
                            float dm = segDist2D(qx, qz, pa.x, pa.z, pb.x, pb.z, tm);
                            if (dm - ohw >= mid + 0.06f) lo = mid;
                            else hi = mid;
                        }
                        best = lo;
                        if (best <= 0.02f) return 0.f;
                    }
                }
            return best;
        };

        auto groundNormal = [&](float wx, float wz) {
            float hx = ground(wx - 1.f, wz) - ground(wx + 1.f, wz);
            float hz = ground(wx, wz - 1.f) - ground(wx, wz + 1.f);
            return Vector3Normalize({hx, 2.f, hz});
        };

        struct VergePt {
            Vector3 pos;
            int ignA = -1, ignB = -1;
            bool forceZero = false;
            bool onBridge = false;
        };

        // Helper: emit a clean 3-column exterior verge strip (pavement edge -> gravel -> grass)
        // along a CCW exterior boundary chain E[0..S-1], matching adjacent road ribbon verges.
        auto emitExteriorVerge = [&](const std::vector<VergePt>& E, Vector3 startOut, Vector3 endOut,
                                     bool useStartOut, bool useEndOut, Vector3 surfNrm, Color col) {
            if (E.size() < 2 || rb.v.size() / 3 > 60000) return;
            const size_t n = E.size();
            std::vector<Vector3> outN(n);
            for (size_t i = 0; i < n; ++i) {
                if (i == 0 && useStartOut) { outN[i] = startOut; continue; }
                if (i + 1 == n && useEndOut) { outN[i] = endOut; continue; }
                Vector3 nSum{0, 0, 0};
                if (i > 0) {
                    float dx = E[i].pos.x - E[i - 1].pos.x, dz = E[i].pos.z - E[i - 1].pos.z, dl = std::hypot(dx, dz);
                    if (dl > 1e-4f) nSum = Vector3Add(nSum, {-dz / dl, 0.f, dx / dl});
                }
                if (i + 1 < n) {
                    float dx = E[i + 1].pos.x - E[i].pos.x, dz = E[i + 1].pos.z - E[i].pos.z, dl = std::hypot(dx, dz);
                    if (dl > 1e-4f) nSum = Vector3Add(nSum, {-dz / dl, 0.f, dx / dl});
                }
                float nl = std::hypot(nSum.x, nSum.z);
                outN[i] = nl > 1e-4f ? Vector3{nSum.x / nl, 0.f, nSum.z / nl} : Vector3{1, 0, 0};
            }
            unsigned short base = (unsigned short)(rb.v.size() / 3);
            for (size_t i = 0; i < n; ++i) {
                float maxO = E[i].forceZero ? 0.f
                           : E[i].onBridge  ? 0.22f
                           : vergeReach(E[i].pos, outN[i], E[i].ignA, E[i].ignB, VERGE_OUT);
                float midO = std::min(VERGE_MID, maxO);
                Vector3 p0 = E[i].pos;
                Vector3 p1 = Vector3Add(p0, Vector3Scale(outN[i], midO));
                Vector3 p2 = Vector3Add(p0, Vector3Scale(outN[i], maxO));
                Vector3 n1 = surfNrm, n2 = surfNrm;
                if (E[i].onBridge) {
                    p1.y = p2.y = p0.y - 0.08f;
                } else {
                    if (midO > 0.02f) {
                        float ty1 = ground(p1.x, p1.z) + 0.035f;
                        p1.y = std::min(p0.y - 0.04f, std::max(ty1, p0.y - 0.12f));
                        n1 = Vector3Normalize(Vector3Lerp(surfNrm, groundNormal(p1.x, p1.z), 0.5f));
                    }
                    if (maxO > 0.02f) {
                        float ty2 = ground(p2.x, p2.z) + 0.035f;
                        p2.y = maxO < VERGE_MID + 0.05f ? std::min(p0.y - 0.04f, std::max(ty2, p0.y - 0.12f)) : ty2;
                        n2 = groundNormal(p2.x, p2.z);
                    }
                }
                float uvMid = E[i].onBridge ? 0.14f : midO;
                float uvOut = E[i].onBridge ? 0.16f : maxO;
                rb.add(p0, surfNrm, {0.f, JUNC_UV_V}, col);
                rb.add(p1, n1, {uvMid, JUNC_UV_V}, col);
                rb.add(p2, n2, {uvOut, JUNC_UV_V}, col);
            }
            for (size_t i = 0; i + 1 < n; ++i) {
                unsigned short a0 = base + i * 3, b0 = base + (i + 1) * 3;
                addTriUp(rb, a0, a0 + 1, b0);
                addTriUp(rb, b0, a0 + 1, b0 + 1);
                addTriUp(rb, a0 + 1, a0 + 2, b0 + 1);
                addTriUp(rb, b0 + 1, a0 + 2, b0 + 2);
            }
        };

        // Helper: emit a 3-ray exterior corner verge fan ONLY at obtuse/convex corners (Delta > ~97 deg)
        // where dirA and dirB diverge strictly outward away from both roads. At acute/right inner corners,
        // the two roads' Voronoi-clamped verges already meet cleanly in the V-gore with zero gap.
        auto emitCornerVergeFan = [&](Vector3 C, Vector3 dirA, Vector3 dirB, int roadA, int roadB,
                                      bool onBridge, Vector3 surfNrm, Color col) {
            if (onBridge || rb.v.size() / 3 > 60000) return;
            if (Vector3DotProduct(dirA, dirB) <= 0.12f) return;
            Vector3 mid = Vector3Add(dirA, dirB);
            float ml = std::hypot(mid.x, mid.z);
            if (ml < 1e-3f) return;
            mid = {mid.x / ml, 0.f, mid.z / ml};
            Vector3 dirs[3] = {dirA, mid, dirB};
            int ignAs[3] = {roadA, roadA, roadB};
            int ignBs[3] = {-1,    roadB, -1};
            unsigned short base = (unsigned short)(rb.v.size() / 3);
            for (int r = 0; r < 3; ++r) {
                float maxO = vergeReach(C, dirs[r], ignAs[r], ignBs[r], VERGE_OUT);
                float midO = std::min(VERGE_MID, maxO);
                Vector3 p1 = Vector3Add(C, Vector3Scale(dirs[r], midO));
                Vector3 p2 = Vector3Add(C, Vector3Scale(dirs[r], maxO));
                Vector3 n1 = surfNrm, n2 = surfNrm;
                if (midO > 0.02f) {
                    float ty1 = ground(p1.x, p1.z) + 0.035f;
                    p1.y = std::min(C.y - 0.04f, std::max(ty1, C.y - 0.12f));
                    n1 = Vector3Normalize(Vector3Lerp(surfNrm, groundNormal(p1.x, p1.z), 0.5f));
                }
                if (maxO > 0.02f) {
                    float ty2 = ground(p2.x, p2.z) + 0.035f;
                    p2.y = maxO < VERGE_MID + 0.05f ? std::min(C.y - 0.04f, std::max(ty2, C.y - 0.12f)) : ty2;
                    n2 = groundNormal(p2.x, p2.z);
                }
                rb.add(C, surfNrm, {0.f, JUNC_UV_V}, col);
                rb.add(p1, n1, {midO, JUNC_UV_V}, col);
                rb.add(p2, n2, {maxO, JUNC_UV_V}, col);
            }
            for (int r = 0; r < 2; ++r) {
                unsigned short a0 = base + r * 3, b0 = base + (r + 1) * 3;
                addTriUp(rb, a0, a0 + 1, b0 + 1);
                addTriUp(rb, a0 + 1, a0 + 2, b0 + 1);
                addTriUp(rb, b0 + 1, a0 + 2, b0 + 2);
            }
        };

        // Gather all unique roads whose segments appear near this chunk
        std::vector<int> chunkRoads;
        for (int gz = int(std::floor(z0 / HC)) - 1; gz <= int(std::floor((z0 + CS) / HC)) + 1; ++gz)
            for (int gx = int(std::floor(x0 / HC)) - 1; gx <= int(std::floor((x0 + CS) / HC)) + 1; ++gx) {
                auto it = WM->roadCells.find((int64_t(gx) << 32) ^ int64_t(uint32_t(gz)));
                if (it == WM->roadCells.end()) continue;
                for (const auto& r : it->second) chunkRoads.push_back(r.a);
            }
        std::sort(chunkRoads.begin(), chunkRoads.end());
        chunkRoads.erase(std::unique(chunkRoads.begin(), chunkRoads.end()), chunkRoads.end());

        // Cache JunctionSpec per 3+ way node touched by this chunk
        std::unordered_map<int, JunctionSpec> jcache;
        auto getJunc = [&](int ni) -> const JunctionSpec& {
            auto it = jcache.find(ni);
            if (it != jcache.end()) return it->second;
            return jcache.emplace(ni, computeJunction(*WM, ni)).first->second;
        };

        // 1. Emit trimmed 7-column road ribbons (all roads of the world, unified — no road_ duplicate)
        for (int rid : chunkRoads) {
            if (rb.v.size() / 3 > 56000) break;
            const auto& RD = WM->roads[rid];
            if (RD.pts.size() < 2) continue;
            RoadCurve curve;
            curve.init(RD);
            if (curve.total < 0.5f) continue;

            const float hw = wmap::roadHalfWidth(RD.cls);
            const float W = 2.f * hw;
            const bool juncA = RD.a >= 0 && WM->nodes[RD.a].roads.size() >= 3;
            const bool juncB = RD.b >= 0 && WM->nodes[RD.b].roads.size() >= 3;
            float trimA = 0.f, trimB = 0.f;
            float yLA = 0.f, yRA = 0.f, yLB = 0.f, yRB = 0.f;
            bool warpA = false, warpB = false;
            if (juncA) {
                const auto& J = getJunc(RD.a);
                if (const auto* br = J.findBranch(rid, true)) {
                    trimA = br->trim;
                    yLA = br->yEdgeL;
                    yRA = br->yEdgeR;
                    warpA = true;
                }
            }
            if (juncB) {
                const auto& J = getJunc(RD.b);
                if (const auto* br = J.findBranch(rid, false)) {
                    trimB = br->trim;
                    // fromA==false looks backward along RD, so branch left/right flip relative to RD forward
                    yLA = warpA ? yLA : 0.f;
                    yLB = br->yEdgeR;
                    yRB = br->yEdgeL;
                    warpB = true;
                }
            }
            if (trimA + trimB >= curve.total - 0.3f) continue;

            // Build sorted arc-length stations from trimA to (total - trimB)
            const float dEnd = curve.total - trimB;
            std::vector<float> ds;
            ds.reserve(RD.pts.size() + 8);
            ds.push_back(trimA);
            for (float extra : {trimA + 2.5f, trimA + 5.5f, dEnd - 5.5f, dEnd - 2.5f})
                if (extra > trimA + 0.6f && extra < dEnd - 0.6f) ds.push_back(extra);
            for (size_t i = 0; i < curve.s.size(); ++i)
                if (curve.s[i] > trimA + 0.35f && curve.s[i] < dEnd - 0.35f) ds.push_back(curve.s[i]);
            ds.push_back(dEnd);
            std::sort(ds.begin(), ds.end());
            // Deduplicate stations closer than 0.25 m
            {
                std::vector<float> clean;
                clean.reserve(ds.size());
                for (float v : ds) if (clean.empty() || v - clean.back() > 0.25f) clean.push_back(v);
                if (clean.size() >= 2) clean.back() = dEnd;
                ds.swap(clean);
            }
            if (ds.size() < 2) continue;

            // Pre-sample every station
            struct St {
                RoadCurve::Sample sm;
                float d;
                Vector3 pts[7];
                float us[7];
                Color col;
            };
            std::vector<St> st(ds.size());
            for (size_t i = 0; i < ds.size(); ++i) {
                float d0 = ds[i];
                st[i].d = d0;
                st[i].sm = curve.at(true, d0);
                // Match exact road surface at endpoints & interior
                const auto& sm = st[i].sm;
                Vector3 c{sm.pos.x, sm.pos.y + ROAD_Y_OFF, sm.pos.z};
                // Smooth cross-slope edge warping over 10 m from each junction seam
                float eLY = c.y, eRY = c.y;
                if (warpA && d0 - trimA < 10.f) {
                    float w = 1.f - smooth(0.f, 10.f, d0 - trimA);
                    eLY += (yLA - c.y) * w;
                    eRY += (yRA - c.y) * w;
                }
                if (warpB && dEnd - d0 < 10.f) {
                    float w = 1.f - smooth(0.f, 10.f, dEnd - d0);
                    eLY += (yLB - c.y) * w;
                    eRY += (yRB - c.y) * w;
                }

                Vector3 pL = Vector3Add(c, Vector3Scale(sm.left, hw)); pL.y = eLY;
                Vector3 pR = Vector3Add(c, Vector3Scale(sm.right, hw)); pR.y = eRY;
                float midL = VERGE_MID, outL = VERGE_OUT, midR = VERGE_MID, outR = VERGE_OUT;
                if (sm.kind == 2) {
                    // Bridge deck: tight curb onto the concrete slab — never overhang grass off bridge sides
                    midL = outL = midR = outR = 0.24f;
                } else if (sm.kind == 1) {
                    // Tunnel: level gravel shoulders inside tunnel walls
                    midL = 0.85f; outL = 1.35f;
                    midR = 0.85f; outR = 1.35f;
                } else {
                    float maxV = VERGE_OUT;
                    // Smoothly narrow the grass verge over 5 m before a bridge abutment so it tucks cleanly into the bank
                    if ((d0 + 5.f < curve.total && curve.at(true, d0 + 5.f).kind == 2)
                     || (d0 - 5.f > 0.f && curve.at(true, d0 - 5.f).kind == 2)) {
                        float dBr = 5.f;
                        for (float probe : {1.f, 2.f, 3.f, 4.f, 5.f}) {
                            if ((d0 + probe < curve.total && curve.at(true, d0 + probe).kind == 2)
                             || (d0 - probe > 0.f && curve.at(true, d0 - probe).kind == 2)) {
                                dBr = probe;
                                break;
                            }
                        }
                        maxV = 0.24f + (VERGE_OUT - 0.24f) * smooth(0.5f, 5.f, dBr);
                    }
                    outL = vergeReach(pL, sm.left, rid, -1, maxV);
                    midL = std::min(VERGE_MID, outL);
                    outR = vergeReach(pR, sm.right, rid, -1, maxV);
                    midR = std::min(VERGE_MID, outR);
                }

                Vector3 q0 = Vector3Add(pL, Vector3Scale(sm.left, outL));
                Vector3 q1 = Vector3Add(pL, Vector3Scale(sm.left, midL));
                Vector3 q5 = Vector3Add(pR, Vector3Scale(sm.right, midR));
                Vector3 q6 = Vector3Add(pR, Vector3Scale(sm.right, outR));

                if (sm.kind == 2) {
                    q0.y = q1.y = pL.y - 0.09f;
                    q5.y = q6.y = pR.y - 0.09f;
                } else if (sm.kind == 1) {
                    q0.y = q1.y = pL.y - 0.03f;
                    q5.y = q6.y = pR.y - 0.03f;
                } else {
                    auto vergeY = [&](Vector3& q, float baseY, float off) {
                        if (off <= 0.02f) { q.y = baseY; return; }
                        float ty = ground(q.x, q.z) + 0.035f;
                        if (off < VERGE_MID + 0.05f) q.y = std::min(baseY - 0.04f, std::max(ty, baseY - 0.12f));
                        else q.y = ty;
                    };
                    vergeY(q1, pL.y, midL);
                    vergeY(q0, pL.y, outL);
                    vergeY(q5, pR.y, midR);
                    vergeY(q6, pR.y, outR);
                }

                st[i].pts[0] = q0; st[i].pts[1] = q1; st[i].pts[2] = pL; st[i].pts[3] = c;
                st[i].pts[4] = pR; st[i].pts[5] = q5; st[i].pts[6] = q6;
                // Bridge u clamped inside curb so FS_ROAD never paints grass on bridge decks
                float uOutL = sm.kind == 2 ? -0.16f / W : -outL / W;
                float uMidL = sm.kind == 2 ? -0.14f / W : -midL / W;
                float uMidR = sm.kind == 2 ? 1.f + 0.14f / W : 1.f + midR / W;
                float uOutR = sm.kind == 2 ? 1.f + 0.16f / W : 1.f + outR / W;
                st[i].us[0] = uOutL; st[i].us[1] = uMidL; st[i].us[2] = 0.f; st[i].us[3] = 0.5f;
                st[i].us[4] = 1.f;   st[i].us[5] = uMidR; st[i].us[6] = uOutR;

                // Fade lane stripes cleanly over 3 m entering any 3+ way junction
                float pScale = 1.f;
                if (juncA) pScale = std::min(pScale, smooth(0.f, 3.f, d0 - trimA));
                if (juncB) pScale = std::min(pScale, smooth(0.f, 3.f, dEnd - d0));
                st[i].col = roadSurfCol(sm.surf, RD.cls, pScale);
            }

            // Emit segments owned by this chunk (midpoint inside [x0, x0+CS) x [z0, z0+CS));
            // break strips at surface changes so different surfaces are always a hard cut.
            auto emitRow = [&](const St& row, Color colOverride, const Vector3& f3) {
                unsigned short base = (unsigned short)(rb.v.size() / 3);
                Vector3 roadAcross = Vector3Subtract(row.pts[4], row.pts[2]);
                Vector3 roadN = Vector3CrossProduct(roadAcross, f3);
                roadN = Vector3LengthSqr(roadN) > 1e-8f ? Vector3Normalize(roadN) : Vector3{0.f, 1.f, 0.f};
                if (roadN.y < 0.f) roadN = Vector3Negate(roadN);
                for (int k = 0; k < 7; ++k) {
                    Vector3 acrossV = Vector3Subtract(row.pts[std::min(6, k + 1)], row.pts[std::max(0, k - 1)]);
                    Vector3 cv = Vector3CrossProduct(acrossV, f3);
                    Vector3 nn = Vector3LengthSqr(cv) > 1e-8f ? Vector3Normalize(cv) : roadN;
                    if (nn.y < 0.f) nn = Vector3Negate(nn);
                    rb.add(row.pts[k], nn, {row.us[k], row.d}, colOverride);
                }
                return base;
            };

            bool havePrev = false;
            int prevSurf = -1;
            unsigned short prevBase = 0;
            for (size_t i = 0; i + 1 < st.size(); ++i) {
                float mx = 0.5f * (st[i].pts[3].x + st[i + 1].pts[3].x);
                float mz = 0.5f * (st[i].pts[3].z + st[i + 1].pts[3].z);
                if (mx < x0 || mx >= x0 + CS || mz < z0 || mz >= z0 + CS) { havePrev = false; continue; }
                if (rb.v.size() / 3 > 58000) break;

                // Segment surface = st[i].sm.surf (hard cut at st[i+1] if surface changes!)
                int segSurf = st[i].sm.surf;
                Vector3 df = Vector3Subtract(st[i + 1].pts[3], st[i].pts[3]);
                float dl = Vector3Length(df);
                Vector3 f3 = dl > 1e-4f ? Vector3Scale(df, 1.f / dl) : st[i].sm.fwd;
                Color c0 = st[i].col;
                Color c1 = (st[i + 1].sm.surf == segSurf) ? st[i + 1].col : Color{c0.r, c0.g, c0.b, st[i + 1].col.a};

                if (!havePrev || prevSurf != segSurf) {
                    prevBase = emitRow(st[i], c0, f3);
                }
                unsigned short nextBase = emitRow(st[i + 1], c1, f3);
                for (int k = 0; k < 6; ++k) {
                    rb.tri(prevBase + k, prevBase + k + 1, nextBase + k);
                    rb.tri(nextBase + k, prevBase + k + 1, nextBase + k + 1);
                }
                prevBase = nextBase;
                prevSurf = segSurf;
                havePrev = (st[i + 1].sm.surf == segSurf);
            }
        }

        // 2. Emit squared-off polygonal junctions + hard-cut minor connectors for every 3+ way node in this chunk
        for (size_t ni = 0; ni < WM->nodes.size(); ++ni) {
            const auto& nd = WM->nodes[ni];
            if (nd.roads.size() < 3) continue;
            if (nd.x < x0 || nd.x >= x0 + CS || nd.z < z0 || nd.z >= z0 + CS) continue;
            if (rb.v.size() / 3 > 58000) break;

            const JunctionSpec& J = getJunc(int(ni));
            if (!J.valid || J.hub.size() < 2) continue;
            const size_t H = J.hub.size();
            const Color hubCol = roadSurfCol(J.hubSurf, J.bestCls, 0.f);
            // Fit local tilted surface normal from incident branches over the first 5 m so sloped junctions shade seamlessly
            Vector3 hubNrm{0.f, 1.f, 0.f};
            {
                double sxx = 0, sxz = 0, szz = 0, sxy = 0, szy = 0;
                for (const auto& br : J.hub) {
                    auto sm = br.curve.at(br.fromA, std::min(5.f, br.len * 0.5f));
                    double dx = sm.pos.x - nd.x, dz = sm.pos.z - nd.z, dy = sm.pos.y - nd.y;
                    sxx += dx * dx; sxz += dx * dz; szz += dz * dz; sxy += dx * dy; szy += dz * dy;
                }
                double det = sxx * szz - sxz * sxz;
                if (det > 1e-2) {
                    float gx = std::clamp(float((szz * sxy - sxz * szy) / det), -0.25f, 0.25f);
                    float gz = std::clamp(float((sxx * szy - sxz * sxy) / det), -0.25f, 0.25f);
                    hubNrm = Vector3Normalize({-gx, 1.f, -gz});
                }
            }

            // Helper: extract ordered boundary points along gap[a] from trim[a] to trim[b],
            // tagged as exterior (u=0) or hard-cut mouth (u=-0.35), and emit exterior verges.
            struct GapEdgePt { Vector3 pos; float u; };
            auto buildGapBoundary = [&](size_t a) -> std::vector<GapEdgePt> {
                size_t b = (a + 1) % H;
                const auto& ha = J.hub[a];
                const auto& hb = J.hub[b];
                const auto& gap = J.gaps[a];
                const auto& G = gap.gamma;
                auto smA = ha.curve.at(ha.fromA, ha.trim);
                auto smB = hb.curve.at(hb.fromA, hb.trim);
                Vector3 pStart = Vector3Add(smA.pos, Vector3Scale(smA.left, ha.hw)); pStart.y = ha.yEdgeL;
                Vector3 pEnd   = Vector3Add(smB.pos, Vector3Scale(smB.right, hb.hw)); pEnd.y = hb.yEdgeR;
                const bool acuteCorner = !gap.straight && Vector3DotProduct(smA.left, smB.right) <= 0.12f;
                const bool brA = smA.kind == 2, brB = smB.kind == 2;

                // Locate sStart and sEnd along G corresponding to ha.trim (owner 0) and hb.trim (owner 2)
                float sCorner = 0.f;
                for (const auto& gp : G) if (gp.owner == 1) { sCorner = gp.s; break; }
                float sStart = sCorner;
                if (ha.trim > gap.tL + 0.05f) {
                    for (size_t k = 0; k + 1 < G.size(); ++k) {
                        if (G[k].owner == 0 && (G[k + 1].owner == 0 || G[k + 1].owner == 1)) {
                            float d0 = G[k].distOnBranch;
                            float d1 = G[k + 1].owner == 0 ? G[k + 1].distOnBranch : gap.tL;
                            if (ha.trim <= d0 + 1e-3f && ha.trim >= d1 - 1e-3f && d0 > d1 + 1e-4f) {
                                float f = std::clamp((d0 - ha.trim) / (d0 - d1), 0.f, 1.f);
                                sStart = G[k].s + (G[k + 1].s - G[k].s) * f;
                                break;
                            }
                        }
                    }
                }
                float sEnd = sCorner;
                if (hb.trim > gap.tR + 0.05f) {
                    for (size_t k = 0; k + 1 < G.size(); ++k) {
                        if ((G[k].owner == 1 || G[k].owner == 2) && G[k + 1].owner == 2) {
                            float d0 = G[k].owner == 2 ? G[k].distOnBranch : gap.tR;
                            float d1 = G[k + 1].distOnBranch;
                            if (hb.trim >= d0 - 1e-3f && hb.trim <= d1 + 1e-3f && d1 > d0 + 1e-4f) {
                                float f = std::clamp((hb.trim - d0) / (d1 - d0), 0.f, 1.f);
                                sEnd = G[k].s + (G[k + 1].s - G[k].s) * f;
                                break;
                            }
                        }
                    }
                }
                if (sEnd < sStart) std::swap(sStart, sEnd);

                // If sEnd ~= sStart (sharp squared/angled corner where pStart == C == pEnd) and no mouths:
                // emit a clean exterior corner verge fan (only for obtuse/convex corners) and return the corner vertex.
                if (sEnd - sStart < 0.15f && gap.mouths.empty()) {
                    emitCornerVergeFan(gap.corner, smA.left, smB.right, ha.road, hb.road, brA || brB, hubNrm, hubCol);
                    return {{pStart, 0.f}};
                }

                // Walk [sStart, sEnd], splitting by any hard-cut mouths [m.s0, m.s1]
                std::vector<GapEdgePt> out;
                auto makeVergePt = [&](Vector3 pos, int owner) -> VergePt {
                    if (owner == 0) return {pos, ha.road, -1, false, brA};
                    if (owner == 2) return {pos, hb.road, -1, false, brB};
                    return {pos, ha.road, hb.road, acuteCorner, brA || brB};
                };
                auto appendSpan = [&](float u0, float u1, bool isMouth, bool atStart, bool atEnd) {
                    u0 = std::clamp(u0, sStart, sEnd);
                    u1 = std::clamp(u1, sStart, sEnd);
                    if (u1 - u0 < 0.04f) return;
                    std::vector<VergePt> vpts;
                    int ow0 = 1, ow1 = 1;
                    Vector3 p0 = sampleGamma(G, u0, &ow0);
                    Vector3 p1 = sampleGamma(G, u1, &ow1);
                    if (atStart && !isMouth) p0 = pStart;
                    if (atEnd && !isMouth) p1 = pEnd;
                    vpts.push_back(makeVergePt(p0, ow0));
                    for (const auto& gp : G)
                        if (gp.s > u0 + 0.08f && gp.s < u1 - 0.08f) vpts.push_back(makeVergePt(gp.pos, gp.owner));
                    vpts.push_back(makeVergePt(p1, ow1));
                    float uvU = isMouth ? -0.35f : 0.f;
                    for (const auto& vp : vpts) out.push_back({vp.pos, uvU});
                    if (!isMouth) {
                        bool useS = atStart && (ow0 == 0);
                        bool useE = atEnd && (ow1 == 2);
                        emitExteriorVerge(vpts, smA.left, smB.right, useS, useE, hubNrm, hubCol);
                    }
                };

                float cur = sStart;
                for (const auto& m : gap.mouths) {
                    float ms0 = std::clamp(m.s0, sStart, sEnd);
                    float ms1 = std::clamp(m.s1, sStart, sEnd);
                    if (ms0 > cur + 0.05f) appendSpan(cur, ms0, false, cur <= sStart + 0.05f, false);
                    appendSpan(ms0, ms1, true, false, false);
                    cur = std::max(cur, ms1);
                }
                if (sEnd > cur + 0.05f) appendSpan(cur, sEnd, false, cur <= sStart + 0.05f, true);
                if (out.empty()) out.push_back({pStart, 0.f});
                return out;
            };

            std::vector<std::vector<GapEdgePt>> gapChains(H);
            for (size_t a = 0; a < H; ++a) gapChains[a] = buildGapBoundary(a);

            // Emit the hub pavement polygon
            if (H == 2) {
                // 2-branch hub (e.g. paved through-road + 1+ hard-cut dirt/gravel branches):
                // build a curve-following centerline strip so even sharp curves or long acute mouths stay 100% clean.
                const auto& h0 = J.hub[0];
                const auto& h1 = J.hub[1];
                std::vector<Vector3> ctrPts;
                std::vector<float> ctrU;
                int n0 = std::max(1, int(std::ceil(h0.trim / 2.5f)));
                for (int k = n0; k >= 1; --k) {
                    auto sm = h0.curve.at(h0.fromA, h0.trim * float(k) / n0);
                    ctrPts.push_back({sm.pos.x, sm.pos.y + ROAD_Y_OFF, sm.pos.z});
                    ctrU.push_back(-h0.hw);
                }
                ctrPts.push_back(J.center);
                ctrU.push_back(-0.5f * (h0.hw + h1.hw));
                int n1 = std::max(1, int(std::ceil(h1.trim / 2.5f)));
                for (int k = 1; k <= n1; ++k) {
                    auto sm = h1.curve.at(h1.fromA, h1.trim * float(k) / n1);
                    ctrPts.push_back({sm.pos.x, sm.pos.y + ROAD_Y_OFF, sm.pos.z});
                    ctrU.push_back(-h1.hw);
                }

                std::vector<unsigned short> ctrIdx(ctrPts.size());
                for (size_t i = 0; i < ctrPts.size(); ++i)
                    ctrIdx[i] = rb.add(ctrPts[i], hubNrm, {ctrU[i], JUNC_UV_V}, hubCol);

                auto zipSide = [&](const std::vector<GapEdgePt>& side) {
                    if (side.empty()) return;
                    std::vector<unsigned short> sIdx(side.size());
                    for (size_t i = 0; i < side.size(); ++i)
                        sIdx[i] = rb.add(side[i].pos, hubNrm, {side[i].u, JUNC_UV_V}, hubCol);
                    std::vector<float> pC(ctrPts.size(), 0.f), pS(side.size(), 0.f);
                    for (size_t i = 1; i < ctrPts.size(); ++i)
                        pC[i] = pC[i - 1] + std::hypot(ctrPts[i].x - ctrPts[i - 1].x, ctrPts[i].z - ctrPts[i - 1].z);
                    if (pC.back() > 1e-4f) for (float& v : pC) v /= pC.back();
                    for (size_t i = 1; i < side.size(); ++i)
                        pS[i] = pS[i - 1] + std::hypot(side[i].pos.x - side[i - 1].pos.x, side[i].pos.z - side[i - 1].pos.z);
                    if (pS.back() > 1e-4f) for (float& v : pS) v /= pS.back();
                    size_t ic = 0, is = 0;
                    while (ic + 1 < ctrIdx.size() || is + 1 < sIdx.size()) {
                        if (is + 1 >= sIdx.size() || (ic + 1 < ctrIdx.size() && pC[ic + 1] <= pS[is + 1])) {
                            addTriUp(rb, ctrIdx[ic], ctrIdx[ic + 1], sIdx[is]);
                            ++ic;
                        } else {
                            addTriUp(rb, ctrIdx[ic], sIdx[is + 1], sIdx[is]);
                            ++is;
                        }
                    }
                };
                // gapChains[0] runs h0.left -> h1.right; gapChains[1] reversed runs h0.right -> h1.left
                zipSide(gapChains[0]);
                auto side1Rev = gapChains[1];
                std::reverse(side1Rev.begin(), side1Rev.end());
                zipSide(side1Rev);
            } else {
                // 3+ way hub (T-junction, Y-junction, 4-way crossroads, etc.)
                std::vector<GapEdgePt> ring;
                for (size_t a = 0; a < H; ++a) {
                    const auto& ha = J.hub[a];
                    auto sm = ha.curve.at(ha.fromA, ha.trim);
                    Vector3 pR = Vector3Add(sm.pos, Vector3Scale(sm.right, ha.hw)); pR.y = ha.yEdgeR;
                    Vector3 pC = {sm.pos.x, sm.pos.y + ROAD_Y_OFF, sm.pos.z};
                    Vector3 pL = Vector3Add(sm.pos, Vector3Scale(sm.left, ha.hw));  pL.y = ha.yEdgeL;
                    // For single-surface-distinct junctions where a branch in hub is actually a hard cut, keep solid u
                    float uSide = ha.isHub ? 0.f : -0.35f;
                    ring.push_back({pR, uSide});
                    ring.push_back({pC, -ha.hw});
                    ring.push_back({pL, uSide});
                    for (const auto& gp : gapChains[a]) ring.push_back(gp);
                }
                // Check star-shapedness from J.center
                bool star = true;
                for (size_t k = 0; k < ring.size(); ++k) {
                    const auto& p0 = ring[k].pos;
                    const auto& p1 = ring[(k + 1) % ring.size()].pos;
                    if (std::hypot(p1.x - p0.x, p1.z - p0.z) < 0.05f) continue;
                    if (cross2D(J.center.x, J.center.z, p0.x, p0.z, p1.x, p1.z) < -0.15f) { star = false; break; }
                }
                std::vector<unsigned short> rIdx(ring.size());
                for (size_t k = 0; k < ring.size(); ++k)
                    rIdx[k] = rb.add(ring[k].pos, hubNrm, {star ? ring[k].u : -0.45f, JUNC_UV_V}, hubCol);
                if (star) {
                    unsigned short ctrIdx = rb.add(J.center, hubNrm, {-J.maxHW, JUNC_UV_V}, hubCol);
                    for (size_t k = 0; k < rIdx.size(); ++k)
                        addTriUp(rb, ctrIdx, rIdx[k], rIdx[(k + 1) % rIdx.size()]);
                } else {
                    triangulatePolyXZ(rb, rIdx);
                }
            }

            // 3. Emit hard-cut minor branch connectors (different surface meeting the hub edge flush!)
            for (const auto& m : J.minor) {
                if (m.mouthPts.size() < 2 || rb.v.size() / 3 > 60000) continue;
                const Color mCol = roadSurfCol(m.surf, m.cls, 0.f);
                auto sm = m.curve.at(m.fromA, m.trim);
                auto smPrev = m.curve.at(m.fromA, std::max(0.f, m.trim - 2.f));
                Vector3 mFwd3 = Vector3Subtract(sm.pos, smPrev.pos);
                float mFl = Vector3Length(mFwd3);
                Vector3 mNrm = hubNrm;
                if (mFl > 0.05f) {
                    Vector3 cv = Vector3CrossProduct(sm.right, Vector3Scale(mFwd3, 1.f / mFl));
                    if (Vector3LengthSqr(cv) > 1e-6f) {
                        mNrm = Vector3Normalize(cv);
                        if (mNrm.y < 0.f) mNrm = Vector3Negate(mNrm);
                    }
                }
                Vector3 pR = Vector3Add(sm.pos, Vector3Scale(sm.right, m.hw)); pR.y = m.yEdgeR;
                Vector3 pC = {sm.pos.x, sm.pos.y + ROAD_Y_OFF, sm.pos.z};
                Vector3 pL = Vector3Add(sm.pos, Vector3Scale(sm.left, m.hw));  pL.y = m.yEdgeL;

                // Exposed side edge of the minor branch wedge (between trim and min(tHitR, tHitL))
                std::vector<Vector3> expR, expL;
                if (m.tHitL > m.tHitR + 0.25f) {
                    int steps = std::max(1, int(std::ceil((m.trim - m.tHitR) / 2.5f)));
                    for (int k = 0; k <= steps; ++k) {
                        float f = float(k) / steps;
                        float dd = m.trim + (m.tHitR - m.trim) * f;
                        auto sk = m.curve.at(m.fromA, dd);
                        Vector3 q = Vector3Add(sk.pos, Vector3Scale(sk.right, m.hw));
                        q.y = pR.y + (m.hitR.y - pR.y) * f;
                        if (k == 0) q = pR;
                        if (k == steps) q = m.hitR;
                        expR.push_back(q);
                    }
                    std::vector<VergePt> vR;
                    for (int k = int(expR.size()) - 1; k >= 0; --k)
                        vR.push_back({expR[k], m.road, -1, k == int(expR.size()) - 1, sm.kind == 2});
                    emitExteriorVerge(vR, sm.right, sm.right, false, true, mNrm, mCol);
                } else if (m.tHitR > m.tHitL + 0.25f) {
                    int steps = std::max(1, int(std::ceil((m.trim - m.tHitL) / 2.5f)));
                    for (int k = 0; k <= steps; ++k) {
                        float f = float(k) / steps;
                        float dd = m.trim + (m.tHitL - m.trim) * f;
                        auto sk = m.curve.at(m.fromA, dd);
                        Vector3 q = Vector3Add(sk.pos, Vector3Scale(sk.left, m.hw));
                        q.y = pL.y + (m.hitL.y - pL.y) * f;
                        if (k == 0) q = pL;
                        if (k == steps) q = m.hitL;
                        expL.push_back(q);
                    }
                    std::vector<VergePt> vL;
                    for (size_t k = 0; k < expL.size(); ++k)
                        vL.push_back({expL[k], m.road, -1, k + 1 == expL.size(), sm.kind == 2});
                    emitExteriorVerge(vL, sm.left, sm.left, true, false, mNrm, mCol);
                }

                // Project connector vertices into branch m's road-space (u, v) so dirt/gravel/cobble tracks
                // and brightness continue seamlessly right up to the hard cut against the hub edge!
                const float mW = 2.f * m.hw;
                const float vBase = m.fromA ? m.trim : (m.len - m.trim);
                const float vSign = m.fromA ? 1.f : -1.f;
                auto roadUV = [&](Vector3 p, bool onMouth, float forceU = -1.f) -> Vector2 {
                    Vector3 rel = Vector3Subtract(p, sm.pos);
                    float lat = rel.x * sm.right.x + rel.z * sm.right.z;
                    float al = rel.x * sm.fwd.x + rel.z * sm.fwd.z;
                    float u = forceU >= 0.f ? forceU : std::clamp(0.5f + lat / mW, 0.f, 1.f);
                    if (onMouth) u = std::clamp(u, 0.06f, 0.94f);
                    float v = std::max(0.f, vBase + vSign * al);
                    return {u, v};
                };

                struct MinorPolyPt { Vector3 pos; Vector2 uv; };
                std::vector<MinorPolyPt> poly;
                auto pushP = [&](Vector3 p, Vector2 uv) {
                    if (!poly.empty() && std::hypot(p.x - poly.back().pos.x, p.z - poly.back().pos.z) < 0.04f) return;
                    poly.push_back({p, uv});
                };
                pushP(pR, roadUV(pR, false, 1.f));
                for (size_t k = 1; k + 1 < expR.size(); ++k) pushP(expR[k], roadUV(expR[k], false, 1.f));
                for (size_t k = 0; k < m.mouthPts.size(); ++k) pushP(m.mouthPts[k], roadUV(m.mouthPts[k], true));
                for (int k = int(expL.size()) - 2; k >= 1; --k) pushP(expL[k], roadUV(expL[k], false, 0.f));
                pushP(pL, roadUV(pL, false, 0.f));
                pushP(pC, roadUV(pC, false, 0.5f));

                if (poly.size() >= 3) {
                    Vector3 cen{0, 0, 0};
                    for (const auto& vp : poly) cen = Vector3Add(cen, vp.pos);
                    cen = Vector3Scale(cen, 1.f / float(poly.size()));
                    bool star = true;
                    for (size_t k = 0; k < poly.size(); ++k) {
                        const auto& a0 = poly[k].pos;
                        const auto& a1 = poly[(k + 1) % poly.size()].pos;
                        if (cross2D(cen.x, cen.z, a0.x, a0.z, a1.x, a1.z) < -0.05f) { star = false; break; }
                    }
                    std::vector<unsigned short> pIdx(poly.size());
                    for (size_t k = 0; k < poly.size(); ++k)
                        pIdx[k] = rb.add(poly[k].pos, mNrm, poly[k].uv, mCol);
                    if (star) {
                        unsigned short cIdx = rb.add(cen, mNrm, roadUV(cen, true), mCol);
                        for (size_t k = 0; k < pIdx.size(); ++k)
                            addTriUp(rb, cIdx, pIdx[k], pIdx[(k + 1) % pIdx.size()]);
                    } else {
                        triangulatePolyXZ(rb, pIdx);
                    }
                }
            }

            // 4. Flush dashed give-way bar ONLY on minor paved branches entering a paved 3+ way intersection
            if (H >= 3 && J.hubSurf == wmap::SurfAsphalt) {
                // Find the straightest highest-priority through-pair so the main through-road stays unbroken
                int thruA = -1, thruB = -1;
                float bestScore = -1e9f;
                for (size_t a = 0; a < H; ++a)
                    for (size_t b = a + 1; b < H; ++b) {
                        if (J.hub[a].cls != J.bestCls || J.hub[b].cls != J.bestCls) continue;
                        float dAng = std::fabs(J.hub[b].alpha - J.hub[a].alpha);
                        if (dAng > PI_F) dAng = 2.f * PI_F - dAng;
                        if (dAng > 2.35f && dAng > bestScore) { bestScore = dAng; thruA = int(a); thruB = int(b); }
                    }
                for (size_t a = 0; a < H; ++a) {
                    if (int(a) == thruA || int(a) == thruB) continue;
                    const auto& br = J.hub[a];
                    if (br.surf != wmap::SurfAsphalt || br.trim + 1.0f >= br.len) continue;
                    auto s0 = br.curve.at(br.fromA, br.trim + 0.25f);
                    auto s1 = br.curve.at(br.fromA, br.trim + 0.65f);
                    float bhw = br.hw - 0.35f;
                    auto barPt = [&](const RoadCurve::Sample& s, float side, float yL, float yR) {
                        Vector3 p = Vector3Add(s.pos, Vector3Scale(s.right, side * bhw));
                        float yCenter = s.pos.y + ROAD_Y_OFF;
                        float yEdge = side < 0.f ? yL : yR;
                        p.y = yCenter + (yEdge - yCenter) * (bhw / br.hw) + 0.008f;
                        return p;
                    };
                    float w0 = 1.f - smooth(0.f, 10.f, 0.25f), w1 = 1.f - smooth(0.f, 10.f, 0.65f);
                    float yL0 = s0.pos.y + ROAD_Y_OFF + (br.yEdgeL - (s0.pos.y + ROAD_Y_OFF)) * w0;
                    float yR0 = s0.pos.y + ROAD_Y_OFF + (br.yEdgeR - (s0.pos.y + ROAD_Y_OFF)) * w0;
                    float yL1 = s1.pos.y + ROAD_Y_OFF + (br.yEdgeL - (s1.pos.y + ROAD_Y_OFF)) * w1;
                    float yR1 = s1.pos.y + ROAD_Y_OFF + (br.yEdgeR - (s1.pos.y + ROAD_Y_OFF)) * w1;
                    Color barCol = roadSurfCol(wmap::SurfAsphalt, br.cls, 0.f);
                    unsigned short q0 = rb.add(barPt(s0, -1.f, yL0, yR0), {0, 1, 0}, {0.f, -200.f}, barCol);
                    rb.add(barPt(s0,  1.f, yL0, yR0), {0, 1, 0}, {1.f, -200.f}, barCol);
                    rb.add(barPt(s1,  1.f, yL1, yR1), {0, 1, 0}, {1.f, -200.f}, barCol);
                    rb.add(barPt(s1, -1.f, yL1, yR1), {0, 1, 0}, {0.f, -200.f}, barCol);
                    addTriUp(rb, q0, q0 + 1, q0 + 2);
                    addTriUp(rb, q0, q0 + 2, q0 + 3);
                }
            }
        }
    }
    if (j.lod == 0) {  // keep the exact surface for grass placement
        d.gridQ = Q;
        d.hgrid.resize(size_t(Q + 1) * (Q + 1));
        d.rgrid.resize(size_t(Q + 1) * (Q + 1));
        d.wgrid.resize(size_t(Q + 1) * (Q + 1));
        for (int z = 0; z <= Q; ++z)
            for (int x = 0; x <= Q; ++x) {
                d.hgrid[size_t(z) * (Q + 1) + x] = H(x, z);
                d.rgrid[size_t(z) * (Q + 1) + x] = rd[size_t(z + K) * G + (x + K)];
                const terrain::Sample& q = SM(x, z);
                d.wgrid[size_t(z) * (Q + 1) + x] = q.water > -1e8f ? q.water - H(x, z) : -50.f;
            }
    }
    d.center = {x0 + CS / 2, (minY + maxY) / 2, z0 + CS / 2};
    d.radius = std::sqrt(2 * (CS / 2) * (CS / 2) + (maxY - minY) * (maxY - minY) / 4);

    // vegetation (deterministic per world cell, so trees don't move when detail changes)
    if (j.lod <= 2) {
        d.hasVeg = true;
        auto sample = [&](float wx, float wz) {
            float fx = (wx - x0) / step, fz = (wz - z0) / step;
            int ix = std::clamp(int(fx), -1, Q), iz = std::clamp(int(fz), -1, Q);
            float tx = std::clamp(fx - ix, 0.f, 1.f), tz = std::clamp(fz - iz, 0.f, 1.f);
            return (H(ix, iz) * (1 - tx) + H(ix + 1, iz) * tx) * (1 - tz) + (H(ix, iz + 1) * (1 - tx) + H(ix + 1, iz + 1) * tx) * tz;
        };
        const float sp = VEG_SPACING[std::clamp(quality, 0, 2)];
        const float snow = WM ? WM->snowLine + 150.f : C.maxElevation() + 120.f;
        auto SMat = [&](float wx, float wz) -> const terrain::Sample& {   // nearest grid sample
            int ix = std::clamp(int(std::lround((wx - x0) / step)), -1, Q + 1), iz = std::clamp(int(std::lround((wz - z0) / step)), -1, Q + 1);
            return SM(ix, iz);
        };
        auto roadAt = [&](float wx, float wz) {   // the ridden road, or any road of a generated world
            float d = C.roadDistance(wx, wz);
            if (WM) { float px, pz, py; d = std::min(d, WM->roadNearest(wx, wz, px, pz, py)); }
            return d;
        };
        const auto bridges = F.bridgesNear(x0 + CS / 2, z0 + CS / 2, CS);
        auto wetAt = [&](float wx, float wz) {  // water depth at the nearest grid sample (+ = submerged)
            int ix = std::clamp(int(std::lround((wx - x0) / step)), -1, Q + 1), iz = std::clamp(int(std::lround((wz - z0) / step)), -1, Q + 1);
            const terrain::Sample& q = SM(ix, iz);
            return q.water > -1e8f ? q.water - q.h : -50.f;
        };
        int i0 = int(std::ceil(x0 / sp)), i1 = int(std::ceil((x0 + CS) / sp));
        int k0 = int(std::ceil(z0 / sp)), k1 = int(std::ceil((z0 + CS) / sp));
        for (int k = k0; k < k1; ++k)
            for (int i = i0; i < i1; ++i) {
                float jx = (i + hash2(i, k, 71) * 0.9f - 0.45f) * sp, jz = (k + hash2(i, k, 72) * 0.9f - 0.45f) * sp;
                if (jx < x0 || jx >= x0 + CS || jz < z0 || jz >= z0 + CS) continue;
                float forest = fbm(jx * 0.0035f, jz * 0.0035f, 4, 77);
                float p = smooth(0.48f, 0.62f, forest) * 0.8f + 0.015f;
                float conifer = -1.f;
                float palm = 0, cypress = 0, acacia = 0, cactus = 0;
                if (WM) {   // the biome decides how thick the woods are; the noise still clumps them
                    const terrain::Sample& q = SMat(jx, jz);
                    p = std::min(0.95f, q.trees * (0.3f + 1.1f * smooth(0.36f, 0.62f, forest)));
                    conifer = q.conifer;
                    palm = q.palm; cypress = q.cypress; acacia = q.acacia; cactus = q.cactus;
                    // cypress and palm avenues along the roads near warm towns
                    float rdv = roadAt(jx, jz);
                    if (rdv < hw + 14.f) { palm *= 1.6f; cypress *= 1.8f; }
                }
                float roll = hash2(i, k, 73);
                const bool rock = false;   // (rocks have their own scatter below)
                if (roll > p && !rock) continue;
                float y = sample(jx, jz);
                if (wetAt(jx, jz) > -1.2f || y > snow - 30.f) continue;
                float sx = sample(jx + 3, jz) - sample(jx - 3, jz), sz = sample(jx, jz + 3) - sample(jx, jz - 3);
                float slope = std::sqrt(sx * sx + sz * sz) / 6.f;
                if (slope > (rock ? 1.2f : 0.75f)) continue;
                if (roadAt(jx, jz) < hw + (rock ? 5.f : 6.5f)) continue;
                bool nearBridge = false;
                for (const auto& br : bridges) nearBridge |= std::hypot(br.x - jx, br.z - jz) < br.span * 0.5f + 12.f;
                if (nearBridge) continue;
                float rot = hash2(i, k, 74) * 2 * PI_F;
                if (rock) {
                    float sc = 0.6f + hash2(i, k, 75) * 2.2f;
                    (void)sc;
                    continue;
                }
                float alt = WM ? smooth(snow - 1700.f, snow - 150.f, y) : smooth(C.minElevation() + 10.f, C.maxElevation() + 40.f, y);
                int type = conifer >= 0 ? (palm + cypress + acacia + cactus > 0.01f ? trees::pickTypeWarm(alt, conifer, palm, cypress, acacia, cactus, hash2(i, k, 77), hash2(i, k, 78))
                                                                                     : trees::pickTypeWorld(alt, conifer, hash2(i, k, 77), hash2(i, k, 78)))
                                        : trees::pickType(alt, forest, hash2(i, k, 77), hash2(i, k, 78));
                float sc = 0.72f + hash2(i, k, 79) * 0.5f;
                float aspect = 0.92f + hash2(i, k, 80) * 0.16f;
                d.veg[type].push_back(MatrixMultiply(MatrixMultiply(MatrixScale(sc, sc * aspect, sc), MatrixRotateY(rot)), MatrixTranslate(jx, y - 0.15f, jz)));
                d.vegPos[type].push_back({jx, y, jz});
            }
        // bushes and rocks (near chunks): a finer scatter. Bushes crowd the forest margins and
        // sprinkle the meadows; rocks gather in boulder fields and on the steeper ground.
        if (j.lod <= 1) {
            const float bs = quality >= 2 ? 4.5f : quality == 1 ? 6.f : 8.f;
            int b0 = int(std::ceil(x0 / bs)), b1 = int(std::ceil((x0 + CS) / bs));
            int c0 = int(std::ceil(z0 / bs)), c1 = int(std::ceil((z0 + CS) / bs));
            for (int k = c0; k < c1; ++k)
                for (int i = b0; i < b1; ++i) {
                    float jx = (i + hash2(i, k, 171) * 0.9f - 0.45f) * bs, jz = (k + hash2(i, k, 172) * 0.9f - 0.45f) * bs;
                    if (jx < x0 || jx >= x0 + CS || jz < z0 || jz >= z0 + CS) continue;
                    float forest = fbm(jx * 0.0035f, jz * 0.0035f, 4, 77);
                    float rocky = fbm(jx * 0.006f, jz * 0.006f, 3, 501);
                    float clump = vnoise(jx * 0.06f, jz * 0.06f, 503);
                    float edge = 1.f - std::min(1.f, std::fabs(forest - 0.5f) * 7.f);           // the forest's margin
                    // in clumps: along the forest's margin, under its canopy, and the odd thicket out in the open
                    float pBush = (0.004f + 0.3f * edge + 0.08f * smooth(0.55f, 0.7f, forest)) * smooth(0.35f, 0.7f, clump) * 1.6f;
                    float pRock = (0.002f + 0.16f * smooth(0.6f, 0.78f, rocky)) * (0.4f + 1.2f * smooth(0.45f, 0.8f, clump));
                    static const float show = std::getenv("CORERAY_SHOWCASE") ? 10.f : 1.f;   // dev: pack them in to look at
                    pBush *= show; pRock *= show * show * 0.4f;
                    if (WM) {
                        const terrain::Sample& q = SMat(jx, jz);
                        pBush *= 0.2f + 1.9f * q.shrubs;
                        pRock = pRock * (0.3f + 2.2f * q.rocks) + 0.04f * q.rocks * q.rocks;
                    }
                    float roll = hash2(i, k, 173);
                    float y = sample(jx, jz);
                    float sx = sample(jx + 2, jz) - sample(jx - 2, jz), sz = sample(jx, jz + 2) - sample(jx, jz - 2);
                    float slope = std::sqrt(sx * sx + sz * sz) / 4.f;
                    float rd = roadAt(jx, jz);
                    // Rockside / road-cut talus boost: steep banks & rocky road cuts naturally shed stones
                    float rockside = smooth(0.28f, 0.68f, slope) * (0.45f + 0.85f * (1.f - smooth(hw + 4.f, hw + 18.f, rd)));
                    pRock += 0.18f * rockside * (0.45f + 0.85f * clump);
                    bool rock = roll < pRock, bush = !rock && roll < pRock + pBush;
                    if (!rock && !bush) continue;
                    if (wetAt(jx, jz) > -0.6f || y > snow - 30.f) continue;
                    if (slope > (rock ? 1.35f : 0.7f)) continue;
                    if (rd < hw + (rock ? 2.4f : 3.f)) continue;
                    bool nearBridge = false;
                    for (const auto& br : bridges) nearBridge |= std::hypot(br.x - jx, br.z - jz) < br.span * 0.5f + 8.f;
                    if (nearBridge) continue;
                    float rot = hash2(i, k, 174) * 2 * PI_F;
                    if (rock) {
                        // mix of roadside stones, talus clusters and occasional big boulders
                        float u = hash2(i, k, 175);
                        float sc = 0.28f + 2.2f * u * u * u + 0.55f * smooth(0.68f, 0.85f, rocky) * u;
                        // smaller stones right beside the road verge, larger boulders further up the bank
                        if (rd < hw + 5.5f) sc = std::min(sc, 0.85f);
                        int set = VEG_ROCK0 + int(hash2(i, k, 176) * trees::ROCKS) % trees::ROCKS;
                        if (WM) {   // the local geology picks the stone: red sandstone in the desert, pale limestone on
                                    // the coast, cool granite up high, dark basalt on the volcanic massif's flanks
                            const terrain::Sample& q = SMat(jx, jz);
                            float r2 = hash2(i, k, 186);
                            bool coast = WM->hasOcean && WM->coastDistance(jx, jz) < 250.f;
                            if (q.arid > 0.45f) set = VEG_ROCK0 + (r2 < 0.5f ? 1 : 4);
                            else if (coast) set = VEG_ROCK0 + 3;
                            else if (q.geology > 0.7f) set = VEG_ROCK0 + (r2 < 0.5f ? 0 : 2);
                            else if (WM->hasHero && y > WM->heroH * 0.45f) set = VEG_ROCK0 + 5;
                        }
                        // tilt gently into the hillside slope so rockside stones sit naturally on banks
                        float tx = std::clamp(-sz * 0.14f, -0.35f, 0.35f), tz = std::clamp(sx * 0.14f, -0.35f, 0.35f);
                        Matrix R = MatrixMultiply(MatrixRotateY(rot), MatrixRotateXYZ({tx, 0.f, tz}));
                        Matrix S = MatrixScale(sc, sc * (0.72f + hash2(i, k, 177) * 0.52f), sc);
                        d.veg[set].push_back(MatrixMultiply(MatrixMultiply(S, R),
                                                            MatrixTranslate(jx, y - 0.14f * sc - slope * 0.35f * sc, jz)));
                        d.vegPos[set].push_back({jx, y, jz});
                        // satellite cobbles/chips around larger boulders for natural rockside clusters
                        if (sc > 0.75f && j.lod == 0) {
                            int nSat = 1 + (hash2(i, k, 181) > 0.45f ? 1 : 0);
                            for (int q = 0; q < nSat; ++q) {
                                float ang = rot + 1.8f + q * 2.5f + hash2(i + q, k, 182) * 1.2f;
                                float dist = sc * (0.95f + hash2(i, k + q, 183) * 0.85f);
                                float qx = jx + std::cos(ang) * dist, qz = jz + std::sin(ang) * dist;
                                if (roadAt(qx, qz) < hw + 2.2f || wetAt(qx, qz) > -0.5f) continue;
                                float qy = sample(qx, qz);
                                float qsc = sc * (0.22f + 0.25f * hash2(i + q, k + q, 184));
                                int qset = VEG_ROCK0 + int(hash2(i + q, k, 185) * trees::ROCKS) % trees::ROCKS;
                                Matrix qM = MatrixMultiply(MatrixScale(qsc, qsc * 0.75f, qsc), MatrixRotateY(ang));
                                d.veg[qset].push_back(MatrixMultiply(qM, MatrixTranslate(qx, qy - 0.16f * qsc, qz)));
                                d.vegPos[qset].push_back({qx, qy, qz});
                            }
                        }
                    } else {
                        float sc = 0.7f + hash2(i, k, 178) * 0.65f;
                        int set = VEG_BUSH0 + int(hash2(i, k, 179) * trees::BUSHES) % trees::BUSHES;
                        d.veg[set].push_back(MatrixMultiply(MatrixMultiply(MatrixScale(sc, sc * (0.85f + hash2(i, k, 180) * 0.3f), sc), MatrixRotateY(rot)),
                                                            MatrixTranslate(jx, y - 0.1f, jz)));
                        d.vegPos[set].push_back({jx, y, jz});
                    }
                }
        }
    }
    return d;
}

void Renderer::uploadChunk(ChunkData&& d) {
    auto key = std::make_pair(d.cx, d.cz);
    inFlight_.erase(key);
    if (d.world != (worldId_ & 0x7FFF)) return;  // built for a previous course
    Chunk& c = chunks_[key];
    if (c.mesh.vaoId) UnloadMesh(c.mesh);
    c.cx = d.cx; c.cz = d.cz; c.lod = d.lod; c.version = d.version;
    c.mesh = d.mb.build(true);
    if (c.water.vaoId) UnloadMesh(c.water);
    c.water = Mesh{};
    if (!d.water.idx.empty()) c.water = d.water.build(true);
    if (c.roads.vaoId) UnloadMesh(c.roads);
    c.roads = Mesh{};
    if (!d.roads.idx.empty()) c.roads = d.roads.build(true);
    c.center = d.center;
    c.radius = d.radius;
    c.hasVeg = d.hasVeg;
    c.fine = d.fine;
    for (int i = 0; i < VEG_SETS; ++i) { c.veg[i] = std::move(d.veg[i]); c.vegPos[i] = std::move(d.vegPos[i]); }
    c.hgrid = std::move(d.hgrid);
    c.rgrid = std::move(d.rgrid);
    c.wgrid = std::move(d.wgrid);
    c.gridQ = d.gridQ;
}

void Renderer::streamWorld(const Vector3& focus, double riderDist, int maxUploads) {
    (void)riderDist;
    streamFocus_ = focus;
    // 1. upload what the workers finished
    std::vector<ChunkData*> ready;
    {
        std::lock_guard<std::mutex> lk(qm_);
        // nearest first
        std::sort(done_.begin(), done_.end(), [&](ChunkData* a, ChunkData* b) {
            return boxDist(a->cx, a->cz, focus) < boxDist(b->cx, b->cz, focus);
        });
        size_t n = maxUploads < 0 ? done_.size() : std::min(done_.size(), size_t(maxUploads));
        ready.assign(done_.begin(), done_.begin() + n);
        done_.erase(done_.begin(), done_.begin() + n);
    }
    for (auto* d : ready) { uploadChunk(std::move(*d)); delete d; }

    // 2. what should exist, at what detail
    const int q = std::clamp(quality_, 0, 2);
    const float view = VIEW[q] * viewScale_;
    const int R = int(std::ceil(view / CS)) + 1;
    const int fcx = int(std::floor(focus.x / CS)), fcz = int(std::floor(focus.z / CS));
    struct Need { int cx, cz, lod; float prio; };
    std::vector<Need> need, erodeNeed;
    const terrain::Field& F = course_->field();
    int wanted = 0, have = 0;
    const int ver = courseVersion_ & 0xFFFF;
    for (int dz = -R; dz <= R; ++dz)
        for (int dx = -R; dx <= R; ++dx) {
            int cx = fcx + dx, cz = fcz + dz;
            float dd = boxDist(cx, cz, focus);
            if (dd > view) continue;
            int lod = lodFor(dd, viewScale_);
            auto it = chunks_.find({cx, cz});
            bool ok = it != chunks_.end() && it->second.lod == lod && it->second.version == ver;
            if (lod <= 1) {
                bool ready = F.tileReady(cx, cz);
                if (!ready && !eroding_.count({cx, cz})) erodeNeed.push_back({cx, cz, -1, dd});
                if (ok && !it->second.fine && ready) ok = false;  // eroded surface arrived: rebuild
                if (ready) eroding_.erase({cx, cz});
                if (dd < 1200) { ++wanted; if (ok && it->second.fine) ++have; }
            } else if (dd < 1200) { ++wanted; if (ok) ++have; }
            if (ok) continue;
            auto fl = inFlight_.find({cx, cz});
            if (fl != inFlight_.end() && fl->second == lod) continue;
            bool missing = it == chunks_.end();
            need.push_back({cx, cz, lod, dd + (missing ? 0.f : 900.f)});
        }
    wantedNear_ = wanted;
    haveNear_ = have;
    std::sort(need.begin(), need.end(), [](const Need& a, const Need& b) { return a.prio < b.prio; });
    {
        std::lock_guard<std::mutex> lk(qm_);
        size_t cap = workers_.size() * 3;
        size_t queued = jobs_.size();
        // erosion tiles first (nearest first), but leave room for chunks
        std::sort(erodeNeed.begin(), erodeNeed.end(), [](const Need& a, const Need& b) { return a.prio < b.prio; });
        size_t ecap = std::max<size_t>(2, workers_.size());
        size_t equeued = 0;
        for (auto& j : jobs_) equeued += j.lod < 0;
        for (auto& n : erodeNeed) {
            if (equeued >= ecap) break;
            jobs_.push_back({n.cx, n.cz, -1, ((worldId_ & 0x7FFF) << 16) | ver, course_, n.prio});
            eroding_.insert({n.cx, n.cz});
            ++equeued;
        }
        for (auto& n : need) {
            if (queued >= cap) break;
            if (inFlight_.count({n.cx, n.cz})) continue;  // a different detail is cooking; wait for it
            jobs_.push_back({n.cx, n.cz, n.lod, ((worldId_ & 0x7FFF) << 16) | ver, course_, n.prio});
            inFlight_[{n.cx, n.cz}] = n.lod;
            ++queued;
        }
    }
    qcv_.notify_all();

    // 3. forget what's far behind (and the terrain caches for it, now and then)
    if (GetTime() - lastTrim_ > 8.0) {
        lastTrim_ = GetTime();
        course_->field().trim(focus.x, focus.z, view + 2500.f);
    }
    for (auto it = chunks_.begin(); it != chunks_.end();) {
        if (boxDist(it->first.first, it->first.second, focus) > view + 1200) {
            if (it->second.mesh.vaoId) UnloadMesh(it->second.mesh);
            if (it->second.water.vaoId) UnloadMesh(it->second.water);
            if (it->second.roads.vaoId) UnloadMesh(it->second.roads);
            it = chunks_.erase(it);
        } else ++it;
    }
}

float Renderer::loadProgress() const { return wantedNear_ ? float(haveNear_) / float(wantedNear_) : 0.f; }

void Renderer::preload(double dist) {
    if (!course_) return;
    riderDist_ = dist;
    updateRoad(dist);
    auto p = course_->at(dist);
    Vector3 focus = toV(p.pos);
    double t0 = GetTime();
    for (;;) {
        streamWorld(focus, dist, -1);
        if (loadProgress() >= 1.f || GetTime() - t0 > 30) break;
        BeginDrawing();
        // CoreKick's loading veil: warm sand
        int W = GetScreenWidth(), H = GetScreenHeight();
        DrawRectangleGradientV(0, 0, W, H, Color{246, 227, 196, 255}, Color{232, 207, 168, 255});
        const char* msg = "Building a new world...";
        Font& f = ui::font(ui::F::Title);
        Vector2 m = MeasureTextEx(f, msg, 22, -0.2f);
        DrawTextEx(f, msg, {(W - m.x) / 2, H / 2.f - 44}, 22, -0.2f, Color{107, 74, 42, 255});
        DrawRectangleRounded({W / 2.f - 150, H / 2.f, 300, 6}, 1, 6, Color{107, 74, 42, 40});
        DrawRectangleRounded({W / 2.f - 150, H / 2.f, 300 * loadProgress(), 6}, 1, 6, Color{107, 74, 42, 200});
        EndDrawing();
    }
}

// ------------------------------------------------------------------ road, posts, arches, lanterns
void Renderer::updateRoad(double riderDist) {
    const Course& C = *course_;
    const auto& P = C.points();
    const int N = int(P.size());
    if (N < 2) return;
    const float step = C.length() / float(C.loop() ? N : N - 1);
    const int per = 400;
    double lap = C.loop() ? std::fmod(std::fmod(riderDist, C.length()) + C.length(), C.length()) : riderDist;
    int ri = int(lap / step);
    std::vector<int> want;
    for (int i = ri - 1500; i <= ri + 4400; i += per) {
        int k = i;
        if (C.loop()) k = ((k % N) + N) % N;
        else if (k < 0 || k >= N - 1) continue;
        int first = (k / per) * per;
        if (std::find(want.begin(), want.end(), first) == want.end()) want.push_back(first);
    }
    // drop unwanted / stale
    for (auto it = road_.begin(); it != road_.end();) {
        bool keep = std::find(want.begin(), want.end(), it->first) != want.end() && it->version == courseVersion_;
        if (!keep) { if (it->mesh.vaoId) UnloadMesh(it->mesh); it = road_.erase(it); }
        else ++it;
    }
    const float hw = C.roadHalfWidth();
    // river crossings along the road that's about to be built (or already is)
    {
        int sig = int(want.size()) * 7919 + (want.empty() ? 0 : want.front()) + courseVersion_ * 131;
        if (sig != bridgesFor_) {
            bridgesFor_ = sig;
            bridges_.clear();
            const terrain::Field& F = C.field();
            for (int first : want) {
                int end = std::min(N - 1, first + per);
                for (int i = first; i <= end; i += 25) {
                    const auto& p = P[i % N];
                    for (const auto& b : F.bridgesNear(p.pos.x, p.pos.z, 40.f)) {
                        bool dup = false;
                        for (auto& o : bridges_) dup |= std::hypot(o.c.x - b.x, o.c.z - b.z) < 2.f;
                        if (dup) continue;
                        float nd = C.nearestDist(b.x, b.z);
                        if (nd < 0) continue;
                        auto cp = C.at(nd);
                        bridges_.push_back({{b.x, cp.pos.y, b.z}, cp.heading, b.span, b.level, b.width, cp.grade});
                    }
                }
            }
            if (C.world()) {   // a generated world: the other roads' bridges around the rider too
                const auto& rp = P[std::clamp(ri, 0, N - 1) % N].pos;
                for (const auto& b : F.bridgesNear(rp.x, rp.z, 1600.f)) {
                    bool dup = false;
                    for (auto& o : bridges_) dup |= std::hypot(o.c.x - b.x, o.c.z - b.z) < 4.f;
                    if (dup || (b.hx == 0 && b.hz == 0)) continue;
                    bridges_.push_back({{b.x, b.roadY, b.z}, std::atan2(b.hx, b.hz), b.span, b.level, b.width, 0.f});
                }
            }
        }
    }
    auto onBridge = [&](Vector3 c) {
        for (auto& b : bridges_) {
            float dx = c.x - b.c.x, dz = c.z - b.c.z;
            float along = dx * std::sin(b.heading) + dz * std::cos(b.heading);
            float lat = dx * std::cos(b.heading) - dz * std::sin(b.heading);
            if (std::fabs(along) < b.span * 0.5f + 0.5f && std::fabs(lat) < 12.f) return true;
        }
        return false;
    };
    // Generated worlds render all roads & junctions uniformly through chunk road meshes (c.roads)
    if (C.world()) {
        for (auto& r : road_) if (r.mesh.vaoId) UnloadMesh(r.mesh);
        road_.clear();
    }
    for (int first : want) {
        if (C.world()) break;
        bool have = false;
        for (auto& r : road_) if (r.first == first) have = true;
        if (have) continue;
        MeshBuilder b;
        int end = C.loop() ? std::min(N, first + per) : std::min(N - 1, first + per);
        Vector3 cmin{1e9f, 1e9f, 1e9f}, cmax{-1e9f, -1e9f, -1e9f};
        // six columns across: grass verge, gravel, road edge | road edge, gravel, grass verge.
        // u runs 0..1 across the road surface (width varies by road class) and beyond on the verges.
        const float outerM = 3.0f, midM = 0.85f, edgeM = 0.25f;
        for (int i = first; i <= end; ++i) {
            const auto& p = P[i % N];
            const float phw = std::clamp(p.halfW, 1.8f, 4.5f);
            const float W = 2.f * phw;
            Vector3 r = rightOf(p.heading);
            Vector3 f = Vector3Normalize({std::sin(p.heading), p.grade, std::cos(p.heading)});
            Vector3 c = toV(p.pos);
            c.y += 0.03f;
            float v = (i == N) ? C.length() : p.dist;
            Vector3 pts[6];
            const bool brDeck = onBridge(c) || p.kind == 2;
            const bool deck = brDeck || p.kind != 0;   // bridges and tunnels: level across
            float us[6] = {-outerM / W, -midM / W, -edgeM / W, 1 + edgeM / W, 1 + midM / W, 1 + outerM / W};
            if (brDeck) {
                us[0] = -0.26f / W; us[1] = -0.24f / W;
                us[4] = 1 + 0.24f / W; us[5] = 1 + 0.26f / W;
            }
            for (int k = 0; k < 6; ++k) {
                float off = (us[k] - 0.5f) * W;  // metres from the centre line (negative = left)
                Vector3 q = Vector3Add(c, Vector3Scale(r, off));
                float ao = std::fabs(off);
                if (deck && ao > phw + edgeM + 0.01f) q.y = c.y - 0.03f;  // level across a bridge
                else if (ao > phw + edgeM + 0.01f) {
                    float ty = C.terrainHeight(q.x, q.z) + 0.035f;
                    if (ao < phw + midM + 0.01f) q.y = std::min(c.y - 0.04f, std::max(ty, c.y - 0.12f));  // gravel just below the tar
                    else q.y = ty;
                }
                pts[k] = q;
            }
            // Encode surface & road-paint weights into vertex color:
            // r = gravel, g = dirt, b = cobble, a = paint weight (255 primary/endless, 140 secondary, 0 lane/unpaved)
            unsigned char cr = p.surface == 2 ? 255 : 0;
            unsigned char cg = p.surface == 3 ? 255 : 0;
            unsigned char cb = p.surface == 1 ? 255 : 0;
            unsigned char ca = p.surface == 0 ? (C.world() ? (p.cls == 0 ? 255 : (p.cls == 1 ? 140 : 0)) : 255) : 0;
            Color scol{cr, cg, cb, ca};
            for (int k = 0; k < 6; ++k) {
                Vector3 acrossV = Vector3Subtract(pts[std::min(5, k + 1)], pts[std::max(0, k - 1)]);
                Vector3 cv = Vector3CrossProduct(acrossV, f);
                Vector3 nn = Vector3LengthSqr(cv) > 1e-8f ? Vector3Normalize(cv) : Vector3{0.f, 1.f, 0.f};
                if (nn.y < 0) nn = Vector3Negate(nn);
                b.add(pts[k], nn, {us[k], v}, scol);
            }
            cmin = Vector3Min(cmin, c); cmax = Vector3Max(cmax, c);
        }
        int rows = end - first + 1;
        for (int i = 0; i < rows - 1; ++i)
            for (int k = 0; k < 5; ++k) {
                unsigned short a0 = i * 6 + k, a1 = i * 6 + k + 1, b0 = (i + 1) * 6 + k, b1 = (i + 1) * 6 + k + 1;
                b.tri(a0, a1, b0);
                b.tri(b0, a1, b1);
            }
        RoadChunk rc;
        rc.first = first;
        rc.version = courseVersion_;
        rc.mesh = b.build(true);
        rc.center = Vector3Scale(Vector3Add(cmin, cmax), 0.5f);
        rc.radius = Vector3Distance(cmin, cmax) * 0.5f + hw + 4.f;
        road_.push_back(rc);
    }
    // km posts near the rider
    signposts_.clear();
    for (int k = int(lap / 1000) - 1; k <= int(lap / 1000) + 2; ++k) {
        double d = k * 1000.0;
        if (d <= 0 || d >= C.length() - 100) continue;
        auto p = C.at(d);
        Vector3 pos = Vector3Add(toV(p.pos), Vector3Scale(rightOf(p.heading), hw + 1.6f));
        pos.y = C.terrainHeight(pos.x, pos.z);
        signposts_.push_back(MatrixMultiply(MatrixRotateY(p.heading), MatrixTranslate(pos.x, pos.y, pos.z)));
    }
    auto p0 = C.at(0);
    archBase_ = MatrixMultiply(MatrixRotateY(p0.heading), MatrixTranslate(p0.pos.x, p0.pos.y, p0.pos.z));
    hasFinish_ = !C.loop();
    if (hasFinish_) {
        auto pe = C.at(C.length());
        finishBase_ = MatrixMultiply(MatrixRotateY(pe.heading), MatrixTranslate(pe.pos.x, pe.pos.y, pe.pos.z));
    }
    // lanterns along the verge, alternating sides
    lanterns_.clear();
    int k0 = int(std::floor((lap - 350) / LANTERN_SPACING)), k1 = int(std::ceil((lap + 1500) / LANTERN_SPACING));
    int perLap = std::max(1, int(C.length() / LANTERN_SPACING));
    for (int k = k0; k <= k1; ++k) {
        int kk = k;
        if (C.loop()) kk = ((k % perLap) + perLap) % perLap;
        double d = kk * double(LANTERN_SPACING) + 20;
        if (d < 0 || d > C.length() - 10) continue;
        auto p = C.at(d);
        if (onBridge(toV(p.pos)) || C.kindAt(d) != 0) continue;  // no lamp posts standing in the river, or in a tunnel
        float side = (kk % 2) ? 1.f : -1.f;
        Vector3 pos = Vector3Add(toV(p.pos), Vector3Scale(rightOf(p.heading), side * (hw + 1.3f)));
        pos.y = C.terrainHeight(pos.x, pos.z);
        lanterns_.push_back({pos, float(d), side});
        (void)kk;
    }
}

void Renderer::updateLanterns(const SceneState& s, float dt) {
    (void)dt;
    lights_.clear();
    wxNow_ = s.wx;
    shaftDensity_ = 0.35f + s.wx.fog * 1.6f + s.wx.rain * 0.9f + s.wx.snow * 0.9f + s.wx.hail * 0.5f;
    const Course& C = *course_;
    bool on = s.lanterns && (L_.night > 0.35f || (s.wx.dark > 0.8f && L_.night > 0.15f));
    double lap = C.loop() ? std::fmod(std::fmod(s.dist, C.length()) + C.length(), C.length()) : s.dist;
    if (!on) { lit_.clear(); }
    else {
        for (auto& l : lanterns_) {
            double delta = l.dist - lap;
            if (C.loop()) { if (delta > C.length() / 2) delta -= C.length(); if (delta < -C.length() / 2) delta += C.length(); }
            int key = int(std::lround(l.dist));
            if (delta < 220 && delta > -400 && !lit_.count(key)) lit_[key] = time_;
        }
        std::vector<std::pair<float, Light>> cand;
        for (auto& l : lanterns_) {
            auto it = lit_.find(int(std::lround(l.dist)));
            if (it == lit_.end()) continue;
            float age = time_ - it->second;
            float k = age < 0.9f ? std::max(0.f, (0.55f + 0.45f * std::sin(age * 47.f) * std::sin(age * 13.f)) * age / 0.9f) : 1.f;
            auto p = C.at(l.dist);
            Vector3 lamp = Vector3Add(l.pos, Vector3Add(Vector3Scale(rightOf(p.heading), -l.side * 0.95f), {0, 3.66f, 0}));
            Light L;
            L.pos = Vector3Add(lamp, {0, -0.16f, 0});   // the lamp's emitting face, under the glass
            L.col = Vector3Scale({1.0f, 0.74f, 0.45f}, 17.f * k);   // warm ~3000 K
            // aimed slightly out over the road; the beam is stretched along the road (batwing)
            L.dir = Vector3Normalize(Vector3Add({0, -1, 0}, Vector3Scale(rightOf(p.heading), -l.side * 0.28f)));
            L.axis = fwdOf(p.heading);
            L.elong = 1.9f;
            L.cosIn = 0.84f;
            L.cosOut = 0.22f;
            cand.push_back({Vector3Distance(lamp, cam_.position), L});
        }
        std::sort(cand.begin(), cand.end(), [](auto& a, auto& b) { return a.first < b.first; });
        for (size_t i = 0; i < cand.size() && lights_.size() < 15; ++i) lights_.push_back(cand[i].second);
    }
    // the bike's headlight: a real spot down the road after dusk, and in tunnels
    const bool tunnel = C.world() && (C.kindAt(s.dist) == 1 || C.kindAt(s.dist + 25) == 1);
    if (L_.night > 0.25f || tunnel) {
        auto p = C.at(s.dist);
        auto ahead = C.at(s.dist + 12);
        Vector3 lp = Vector3Add(Vector3Add(toV(p.pos), Vector3Scale(rightOf(p.heading), 1.4f)), Vector3Add(Vector3Scale(fwdOf(p.heading), 0.7f), {0, 1.0f, 0}));
        Vector3 aim = Vector3Add(toV(ahead.pos), Vector3Scale(rightOf(ahead.heading), 1.2f));
        Light L;
        L.pos = lp;
        L.dir = Vector3Normalize(Vector3Subtract(aim, lp));
        L.col = Vector3Scale({0.92f, 0.95f, 1.0f}, 55.f * std::max(L_.night, tunnel ? 0.8f : 0.f));
        L.cosIn = 0.975f;
        L.cosOut = 0.90f;
        L.vol = 0.06f;   // a bike light barely shows in the air from behind
        lights_.push_back(L);
    }
}

void Renderer::drawLanterns(bool sp, const Vector3& focus, float radius) {
    if (lanterns_.empty()) return;
    const Color iron{26, 28, 31, 255};
    for (auto& l : lanterns_) {
        if (sp ? (std::fabs(l.pos.x - focus.x) > radius || std::fabs(l.pos.z - focus.z) > radius) : Vector3Distance(l.pos, cam_.position) > 1400.f * viewScale_) continue;
        auto p = course_->at(l.dist);
        Matrix base = MatrixMultiply(MatrixRotateY(p.heading), MatrixTranslate(l.pos.x, l.pos.y, l.pos.z));
        bool near = Vector3Distance(l.pos, cam_.position) < 120.f;
        // fluted base, pole with collars, finial
        drawPart(cyl_, MatrixScale(0.17f, 0.42f, 0.17f), base, iron, 0.45f, 0.5f, sp);
        drawPart(sphere_, MatrixMultiply(MatrixScale(0.15f, 0.07f, 0.15f), MatrixTranslate(0, 0.44f, 0)), base, iron, 0.45f, 0.5f, sp);
        drawPart(cyl_, MatrixMultiply(MatrixScale(0.062f, 3.85f, 0.062f), MatrixTranslate(0, 0.45f, 0)), base, iron, 0.4f, 0.55f, sp);
        if (near && !sp) {
            for (float y : {1.25f, 3.95f}) drawPart(sphere_, MatrixMultiply(MatrixScale(0.09f, 0.04f, 0.09f), MatrixTranslate(0, y, 0)), base, iron, 0.4f, 0.6f, false);
            drawPart(sphere_, MatrixMultiply(MatrixScale(0.07f, 0.07f, 0.07f), MatrixTranslate(0, 4.36f, 0)), base, iron, 0.35f, 0.6f, false);
        }
        // swan-neck arm reaching over the verge (local +X * side is the road side)
        float sx = l.side;
        Vector3 prev{0, 4.12f, 0};
        for (int i = 1; i <= 6; ++i) {
            float t = i / 6.f;
            Vector3 q{sx * 0.95f * t, 4.12f + std::sin(t * PI_F) * 0.22f - t * 0.06f, 0};
            drawLimb(prev, q, 0.03f, base, iron, sp, 0.4f, 0.55f);
            prev = q;
        }
        if (near && !sp) {  // decorative scroll under the arm
            Vector3 pv{0.f, 3.85f, 0};
            for (int i = 1; i <= 6; ++i) {
                float a = i / 6.f * 4.2f;
                Vector3 q{sx * (0.18f + 0.12f * std::sin(a)), 3.98f - 0.1f * std::cos(a) + i * 0.012f, 0};
                drawLimb(pv, q, 0.014f, base, iron, false, 0.4f, 0.55f);
                pv = q;
            }
        }
        auto it = lit_.find(int(std::lround(l.dist)));
        float glow = 0;
        if (it != lit_.end()) {
            float age = time_ - it->second;
            glow = age < 0.9f ? std::max(0.f, (0.55f + 0.45f * std::sin(age * 47.f) * std::sin(age * 13.f)) * age / 0.9f) : 1.f;
        }
        float hx = sx * 0.95f;
        // lantern head: hook, pyramid roof, glass box with corner bars, base plate, drop finial
        drawPart(cyl_, MatrixMultiply(MatrixScale(0.012f, 0.12f, 0.012f), MatrixTranslate(hx, 3.94f, 0)), base, iron, 0.4f, 0.5f, sp);
        drawPart(pyramid_, MatrixMultiply(MatrixMultiply(MatrixScale(0.21f, 0.15f, 0.21f), MatrixRotateY(PI_F / 4)), MatrixTranslate(hx, 3.83f, 0)), base, iron, 0.4f, 0.5f, sp);
        drawPart(cube_, MatrixMultiply(MatrixScale(0.2f, 0.28f, 0.2f), MatrixTranslate(hx, 3.68f, 0)), base,
                 glow > 0 ? Color{255, 214, 150, 255} : Color{70, 74, 82, 255}, 0.08f, 1.0f, sp, 0, glow * 5.f);
        if (!sp && near && glow > 0)   // the lamp itself, hot inside the frosted glass
            drawPart(sphere_, MatrixMultiply(MatrixScale(0.055f, 0.075f, 0.055f), MatrixTranslate(hx, 3.62f, 0)), base,
                     Color{255, 236, 200, 255}, 0.1f, 0.f, false, 0, glow * 30.f);
        if (!sp) {
            for (float cx : {-0.1f, 0.1f})
                for (float cz : {-0.1f, 0.1f})
                    drawPart(cube_, MatrixMultiply(MatrixScale(0.022f, 0.31f, 0.022f), MatrixTranslate(hx + cx, 3.68f, cz)), base, iron, 0.4f, 0.5f, false);
            drawPart(cube_, MatrixMultiply(MatrixScale(0.25f, 0.03f, 0.25f), MatrixTranslate(hx, 3.53f, 0)), base, iron, 0.4f, 0.5f, false);
            drawPart(cone_, MatrixMultiply(MatrixMultiply(MatrixScale(0.05f, 0.1f, 0.05f), MatrixRotateX(PI_F)), MatrixTranslate(hx, 3.52f, 0)), base, iron, 0.4f, 0.5f, false);
        }
    }
}

void Renderer::drawLightShafts() {
    if (lit_.empty()) return;
    const bool vol = volEnabled();   // the volumetric pass draws the cones itself
    BeginBlendMode(BLEND_ADDITIVE);
    rlDisableDepthMask();
    rlDisableBackfaceCulling();
    for (auto& L : lights_) {
        if (vol || L.cosOut < 0 || L.dir.y > -0.9f) continue;  // lanterns only
        float d = Vector3Distance(L.pos, cam_.position);
        if (d > 300.f) continue;
        float ground = course_->terrainHeight(L.pos.x, L.pos.z);
        float h = std::max(1.f, L.pos.y - ground - 0.05f);
        float r = h * 0.78f;
        setV3(volumeSh_, "volColor", Vector3Scale(L.col, 0.013f));
        setF(volumeSh_, "volDensity", shaftDensity_);
        DrawMesh(shaftCone_, volumeMat_, MatrixMultiply(MatrixScale(r, h, r), MatrixTranslate(L.pos.x, L.pos.y - 0.12f, L.pos.z)));
    }
    rlDrawRenderBatchActive();
    // halos around the lamps
    Vector3 f = Vector3Normalize(Vector3Subtract(cam_.target, cam_.position));
    Vector3 rr = Vector3Normalize(Vector3CrossProduct(f, {0, 1, 0}));
    Vector3 uu = Vector3CrossProduct(rr, f);
    BeginShaderMode(particleSh_);
    setF(particleSh_, "intensity", (3.f + shaftDensity_ * 2.f) * (vol ? 0.6f : 1.f));
    rlSetTexture(tex_.soft.id);
    rlBegin(RL_QUADS);
    for (auto& L : lights_) {
        if (L.cosOut < 0 || L.dir.y > -0.9f) continue;
        float d = Vector3Distance(L.pos, cam_.position);
        if (d > 600.f) continue;
        float sz = 0.55f + std::min(1.2f, d * 0.004f);
        float k = std::min(1.f, Vector3Length(L.col) / 15.f);
        rlColor4f(1.f, 0.72f, 0.42f, 0.55f * k);
        Vector3 c = L.pos;
        Vector3 a = Vector3Add(c, Vector3Add(Vector3Scale(rr, -sz), Vector3Scale(uu, -sz)));
        Vector3 b2 = Vector3Add(c, Vector3Add(Vector3Scale(rr, sz), Vector3Scale(uu, -sz)));
        Vector3 c2 = Vector3Add(c, Vector3Add(Vector3Scale(rr, sz), Vector3Scale(uu, sz)));
        Vector3 d2 = Vector3Add(c, Vector3Add(Vector3Scale(rr, -sz), Vector3Scale(uu, sz)));
        rlTexCoord2f(0, 1); rlVertex3f(a.x, a.y, a.z);
        rlTexCoord2f(1, 1); rlVertex3f(b2.x, b2.y, b2.z);
        rlTexCoord2f(1, 0); rlVertex3f(c2.x, c2.y, c2.z);
        rlTexCoord2f(0, 0); rlVertex3f(d2.x, d2.y, d2.z);
    }
    rlEnd();
    rlSetTexture(0);
    rlDrawRenderBatchActive();
    EndShaderMode();
    rlEnableBackfaceCulling();
    rlEnableDepthMask();
    EndBlendMode();
}

// ------------------------------------------------------------------ grass tufts
bool Renderer::groundAt(float x, float z, float& y, float& rd, float* wet) const {
    int cx = int(std::floor(x / CS)), cz = int(std::floor(z / CS));
    auto it = chunks_.find({cx, cz});
    if (it == chunks_.end() || it->second.gridQ == 0 || it->second.version != (courseVersion_ & 0xFFFF)) return false;
    const Chunk& c = it->second;
    int Q = c.gridQ;
    float step = CS / Q;
    float fx = (x - cx * CS) / step, fz = (z - cz * CS) / step;
    int ix = std::clamp(int(fx), 0, Q - 1), iz = std::clamp(int(fz), 0, Q - 1);
    float tx = std::clamp(fx - ix, 0.f, 1.f), tz = std::clamp(fz - iz, 0.f, 1.f);
    auto bil = [&](const std::vector<float>& g) {
        auto G = [&](int a, int b) { return g[size_t(b) * (Q + 1) + a]; };
        return (G(ix, iz) * (1 - tx) + G(ix + 1, iz) * tx) * (1 - tz) + (G(ix, iz + 1) * (1 - tx) + G(ix + 1, iz + 1) * tx) * tz;
    };
    y = bil(c.hgrid);
    rd = bil(c.rgrid);
    if (wet) *wet = c.wgrid.empty() ? -50.f : bil(c.wgrid);
    return true;
}

namespace {
const float GRASS_RADIUS[3] = {28.f, 50.f, 72.f};
const float GRASS_SPACING[3] = {0.72f, 0.50f, 0.36f};   // lush density inside natural clumps
constexpr float GT = 16.f;
}  // namespace

void Renderer::updateGrass() {
    const int q = std::clamp(quality_, 0, 2);
    const float R = GRASS_RADIUS[q], sp = GRASS_SPACING[q];
    Vector3 c = cam_.position;
    // drop far tiles
    for (auto it = grass_.begin(); it != grass_.end();) {
        float dx = it->second.center.x - c.x, dz = it->second.center.z - c.z;
        if (std::sqrt(dx * dx + dz * dz) > R + 40) it = grass_.erase(it); else ++it;
    }
    struct Want { int tx, tz; float d; };
    std::vector<Want> want;
    int t0x = int(std::floor((c.x - R) / GT)), t1x = int(std::floor((c.x + R) / GT));
    int t0z = int(std::floor((c.z - R) / GT)), t1z = int(std::floor((c.z + R) / GT));
    for (int tz = t0z; tz <= t1z; ++tz)
        for (int tx = t0x; tx <= t1x; ++tx) {
            float cx = (tx + 0.5f) * GT, cz = (tz + 0.5f) * GT;
            float d = std::sqrt((cx - c.x) * (cx - c.x) + (cz - c.z) * (cz - c.z));
            if (d > R + GT) continue;
            auto it = grass_.find({tx, tz});
            if (it != grass_.end() && it->second.version == courseVersion_) continue;
            want.push_back({tx, tz, d});
        }
    std::sort(want.begin(), want.end(), [](const Want& a, const Want& b) { return a.d < b.d; });
    const Course& C = *course_;
    const wmap::Map* WM = C.world();
    const float hw = C.roadHalfWidth(), snowLine = WM ? WM->snowLine + 100.f : C.maxElevation() + 80.f;
    // generated worlds: how much grass the biome carries here (cheap: coarse biomes + grid fields)
    auto worldGrass = [&](float x, float z) {
        float w[wmap::BIOMES];
        WM->biomeAt(x, z, w);
        static const float g[wmap::BIOMES] = {1.f, 0.6f, 0.6f, 0.5f, 0.9f, 0.85f, 0.45f, 0.04f, 0.1f, 1.f};
        float a = 0;
        for (int b = 0; b < wmap::BIOMES; ++b) a += g[b] * w[b];
        int i = std::clamp(int(std::lround((x - WM->x0) / WM->cell)), 0, WM->n - 1), k = std::clamp(int(std::lround((z - WM->z0) / WM->cell)), 0, WM->n - 1);
        size_t c = size_t(k) * WM->n + i;
        return a * (1.f - WM->sand[c]) * smooth(0.02f, 0.3f, WM->moist[c] + 0.1f);
    };
    int built = 0;
    for (auto& w : want) {
        if (built >= 16) break;
        float y0, rd0;
        if (!groundAt((w.tx + 0.5f) * GT, (w.tz + 0.5f) * GT, y0, rd0)) continue;
        GrassTile tile;
        tile.version = courseVersion_;
        tile.center = {(w.tx + 0.5f) * GT, y0, (w.tz + 0.5f) * GT};
        int i0 = int(std::ceil(w.tx * GT / sp)), i1 = int(std::ceil((w.tx + 1) * GT / sp));
        int k0 = int(std::ceil(w.tz * GT / sp)), k1 = int(std::ceil((w.tz + 1) * GT / sp));
        for (int k = k0; k < k1; ++k)
            for (int i = i0; i < i1; ++i) {
                float x = (i + hash2(i, k, 401) * 0.9f - 0.45f) * sp, z = (k + hash2(i, k, 402) * 0.9f - 0.45f) * sp;
                float y, rd, wd;
                if (!groundAt(x, z, y, rd, &wd)) continue;
                if (rd < hw + 0.85f + hash2(i, k, 403) * 0.7f) continue;          // gravel shoulder
                if (wd > -0.25f || y > snowLine) continue;
                float yx, yz, tmp;
                if (!groundAt(x + 0.8f, z, yx, tmp) || !groundAt(x, z + 0.8f, yz, tmp)) continue;
                float slope = std::sqrt((yx - y) * (yx - y) + (yz - y) * (yz - y)) / 0.8f;
                if (slope > 0.75f) continue;
                float forest = fbm(x * 0.0035f, z * 0.0035f, 4, 77);
                float r = hash2(i, k, 404);
                if (WM && hash2(i, k, 413) > worldGrass(x, z)) continue;
                if (forest > 0.56f && r < 0.55f) continue;                        // sparse under the trees
                float meadow = vnoise(x * 0.014f, z * 0.014f, 409) * 0.65f + vnoise(x * 0.048f, z * 0.048f, 410) * 0.35f;
                // Natural patchy spread (Zwift-style): lush organic clumps with open turf
                // gaps between them, plus denser roadside verge tufts & wildflower pockets.
                float drift = vnoise(x * 0.065f, z * 0.065f, 414);
                float clump = vnoise(x * 0.19f, z * 0.19f, 411) * 0.62f + vnoise(x * 0.55f, z * 0.55f, 412) * 0.38f;
                float nearRoad = 1.f - smooth(hw + 1.2f, hw + 5.5f, rd);
                float cutoff = 0.36f + 0.16f * (1.f - drift) - 0.10f * nearRoad;
                if (clump < cutoff) continue;
                float patchCore = smooth(cutoff, cutoff + 0.24f, clump);
                float verge = smooth(hw + 0.85f, hw + 3.2f, rd);
                // ~50% smaller, delicate tufts; fuller at the core of each clump
                float hgt = (0.20f + 0.32f * meadow * meadow + 0.12f * r) * (0.58f + 0.42f * verge) * (0.62f + 0.65f * patchCore);
                float wid = (0.58f + 0.44f * hash2(i, k, 405)) * (0.72f + hgt * 0.90f);
                Matrix m = MatrixMultiply(MatrixMultiply(MatrixScale(wid, hgt, wid), MatrixRotateY(hash2(i, k, 406) * 6.283f)), MatrixTranslate(x, y - 0.015f, z));
                // Wildflowers gather in small natural pockets along verges and sunny meadows
                float flwPatch = vnoise(x * 0.28f + 13.f, z * 0.28f - 7.f, 415);
                bool flower = flwPatch > 0.58f && hash2(i, k, 407) < (0.06f + 0.12f * nearRoad) * meadow;
                (flower ? tile.flowers : tile.grass).push_back(m);
            }
        grass_[{w.tx, w.tz}] = std::move(tile);
        ++built;
    }
}

void Renderer::drawGrass(const SceneState& s) {
    if (grass_.empty()) return;
    const int q = std::clamp(quality_, 0, 2);
    const float R = GRASS_RADIUS[q];
    Vector3 camF = Vector3Normalize(Vector3Subtract(cam_.target, cam_.position));
    float cosLimit = std::cos((cam_.fovy * 0.5f * 1.9f + 8.f) * DEG2RAD);
    static std::vector<Matrix> g, f;
    g.clear(); f.clear();
    for (auto& [k, t] : grass_) {
        Vector3 v = Vector3Subtract(t.center, cam_.position);
        float d = Vector3Length(v);
        if (d - GT > R) continue;
        if (d > GT * 1.5f && Vector3DotProduct(v, camF) / d < cosLimit - GT / d) continue;
        if (!seenThroughTunnel(t.center, GT)) continue;
        g.insert(g.end(), t.grass.begin(), t.grass.end());
        f.insert(f.end(), t.flowers.begin(), t.flowers.end());
    }
    Vector2 wind{std::sin(s.wx.windDir), std::cos(s.wx.windDir)};
    setF(grassSh_, "time", time_);
    setV2(grassSh_, "windVec", wind);
    setF(grassSh_, "windAmount", 0.15f + s.wx.wind * 0.9f);
    setF(grassSh_, "gust", s.wx.gust);
    setF(grassSh_, "snowFlat", s.wx.snowCover);
    setV3(grassSh_, "riderPos", riderPos_);
    setF(grassSh_, "fadeStart", R * 0.55f);
    setF(grassSh_, "fadeEnd", R);
    rlDisableBackfaceCulling();
    if (!g.empty()) DrawMeshInstanced(tuft_, grassMat_, g.data(), int(g.size()));
    if (!f.empty()) DrawMeshInstanced(flowerTuft_, grassMat_, f.data(), int(f.size()));
    rlEnableBackfaceCulling();
}

// ------------------------------------------------------------------ world draw
void Renderer::drawWorld(bool sp, int cascade, const Vector3& focus, float radius) {
    // the view frustum (sides, top, bottom): a sphere is visible unless it's wholly outside one
    Vector3 camF = Vector3Normalize(Vector3Subtract(cam_.target, cam_.position));
    Vector3 camR = Vector3Normalize(Vector3CrossProduct(camF, {0, 1, 0}));
    Vector3 camU = Vector3CrossProduct(camR, camF);
    const float tanV = std::tan(cam_.fovy * 0.5f * DEG2RAD) * 1.04f;
    const float tanH = tanV * float(std::max(1, rtW_)) / float(std::max(1, rtH_));
    const float secV = std::sqrt(1.f + tanV * tanV), secH = std::sqrt(1.f + tanH * tanH);
    auto inFrustum = [&](Vector3 c, float r) {
        Vector3 v = Vector3Subtract(c, cam_.position);
        float z = Vector3DotProduct(v, camF);
        if (z < -r) return false;
        float x = Vector3DotProduct(v, camR), y = Vector3DotProduct(v, camU);
        if (std::fabs(x) > z * tanH + r * secH) return false;
        if (std::fabs(y) > z * tanV + r * secV) return false;
        return true;
    };
    auto visible = [&](Vector3 c, float r) {
        if (sp) return std::fabs(c.x - focus.x) < radius + r && std::fabs(c.z - focus.z) < radius + r;
        Vector3 v = Vector3Subtract(c, cam_.position);
        if (Vector3Length(v) - r > 11000.f) return false;
        return inFrustum(c, r);
    };
    tris_ = 0;
    if (!sp) {   // generated worlds: the hillside opens at tunnel portals
        float pp[12 * 4] = {}, pd[12 * 4] = {};
        int np = 0;
        std::vector<std::pair<float, int>> order;
        for (int i = 0; i < int(portals_.size()); ++i) order.push_back({Vector3Distance(portals_[i].p, cam_.position), i});
        std::sort(order.begin(), order.end());
        for (auto [d, i] : order) {
            if (np >= 12) break;
            const auto& P = portals_[i];
            // the tube's arch (Structures.cpp: half width 5.2, walls 4.2, crown 6.6), a few cm
            // inside it so the hillside's cut edge sits on the lining with no slit
            pp[np * 4] = P.p.x; pp[np * 4 + 1] = P.p.y; pp[np * 4 + 2] = P.p.z; pp[np * 4 + 3] = 5.15f;
            pd[np * 4] = std::sin(P.heading); pd[np * 4 + 1] = 0; pd[np * 4 + 2] = std::cos(P.heading); pd[np * 4 + 3] = 6.55f;
            ++np;
        }
        setI(terrainCutSh_, "numPortals", np);
        int l1 = GetShaderLocation(terrainCutSh_, "portalPos"), l2 = GetShaderLocation(terrainCutSh_, "portalDir");
        if (np > 0 && l1 >= 0) SetShaderValueV(terrainCutSh_, l1, pp, SHADER_UNIFORM_VEC4, np);
        if (np > 0 && l2 >= 0) SetShaderValueV(terrainCutSh_, l2, pd, SHADER_UNIFORM_VEC4, np);
    }
    // Terrain chunks, nearest first (so nearer hills hide farther ones before they're shaded),
    // each with the cheapest shader that does: the portal cutter only where a tunnel mouth is in
    // the chunk, the far variant from LOD 2 (~1.7 km) out. Inside a tunnel only what shows
    // through its mouths is drawn.
    {
        static const bool oneShader = std::getenv("CORERAY_ONETERRAINSHADER") != nullptr;   // dev: A/B
        static std::vector<std::pair<float, Chunk*>> order;
        order.clear();
        for (auto& [k, c] : chunks_) {
            if (!c.mesh.vaoId || !visible(c.center, c.radius)) continue;
            if (!sp && !seenThroughTunnel(c.center, c.radius)) continue;
            order.push_back({Vector3Distance(c.center, cam_.position), &c});
        }
        if (!sp) std::sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        for (auto& [d, cp] : order) {
            const Chunk& c = *cp;
            Material* m = &depthMat_;
            if (!sp) {
                bool cut = false;
                for (const auto& P : portals_)
                    if (P.p.x > c.cx * CS - 30.f && P.p.x < (c.cx + 1) * CS + 30.f && P.p.z > c.cz * CS - 30.f && P.p.z < (c.cz + 1) * CS + 30.f) { cut = true; break; }
                m = (cut || oneShader) ? &terrainCutMat_ : c.lod >= 2 ? &terrainFarMat_ : &terrainMat_;   // oneShader: the old single (cutting) shader
            }
            DrawMesh(c.mesh, *m, MatrixIdentity());
            tris_ += c.mesh.triangleCount;
        }
    }
    if (!sp && std::getenv("CORERAY_COUNT")) { static int f2 = 0; if (++f2 % 20 == 0) { int n = 0; for (auto& [k, c] : chunks_) if (c.mesh.vaoId && visible(c.center, c.radius) && seenThroughTunnel(c.center, c.radius)) ++n; std::fprintf(stderr, "[count] terrain chunks %d tris %d\n", n, tris_); } }
    if (!sp) prof::mark(prof::Terrain);
    if (!sp)
        for (auto& c : road_)
            if (visible(c.center, c.radius)) DrawMesh(c.mesh, roadMat_, MatrixIdentity());
    if (!sp)   // a generated world's other roads
        for (auto& [k, c] : chunks_)
            if (c.roads.vaoId && c.lod <= 2 && visible(c.center, c.radius)) DrawMesh(c.roads, roadMat_, MatrixIdentity());
    if (!sp) prof::mark(prof::Road);

    // vegetation (instanced), gathered from nearby chunks, culled per tree against the view
    // frustum. Three levels: the full tree near, the simplified tree to a few hundred metres,
    // an impostor (one quad) beyond. Each tree's switch distances are jittered a little so the
    // changes don't sweep along in a line.
    const int q = std::clamp(quality_, 0, 2);
    const float vegDist = VEG_DIST[q] * viewScale_;
    const float hiDist = q == 2 ? 90.f : q == 1 ? 70.f : 50.f;
    const float loDist = impAlb_.id ? (q == 2 ? 360.f : q == 1 ? 260.f : 170.f) : 1e9f;
    static const float impDev = std::getenv("CORERAY_IMPDIST") ? float(std::atof(std::getenv("CORERAY_IMPDIST"))) : -1.f;   // dev: impostors from here
    rlDisableBackfaceCulling();
    const float bushHi = q == 2 ? 45.f : q == 1 ? 35.f : 25.f, bushMax = (q == 2 ? 420.f : q == 1 ? 300.f : 200.f) * viewScale_;
    const float rockMax = (q == 2 ? 900.f : q == 1 ? 650.f : 420.f) * viewScale_;
    for (int set = 0; set < VEG_SETS; ++set) {
        const bool rocks = set >= VEG_ROCK0, bushes = !rocks && set >= VEG_BUSH0;
        const trees::Built* built = rocks ? nullptr : bushes ? &bushes_[set - VEG_BUSH0] : &trees_[set];
        visHi_.clear();
        visLo_.clear();
        visFar_.clear();
        float maxD = rocks ? rockMax : bushes ? bushMax : vegDist;
        float md2 = maxD * maxD;
        const float th = rocks ? 3.5f : built->height * 1.32f;   // tallest instance of this set
        for (auto& [k, c] : chunks_) {
            if (!c.hasVeg || c.vegPos[set].empty()) continue;
            if (sp) {
                if (std::fabs(c.center.x - focus.x) > radius + CS || std::fabs(c.center.z - focus.z) > radius + CS) continue;
            } else {
                float dx = c.center.x - cam_.position.x, dz = c.center.z - cam_.position.z;
                if (std::sqrt(dx * dx + dz * dz) - CS * 0.71f > maxD) continue;
                if (!visible(c.center, c.radius + th)) continue;
                if (!seenThroughTunnel(c.center, c.radius + th)) continue;
            }
            const auto& pos = c.vegPos[set];
            for (size_t i = 0; i < pos.size(); ++i) {
                const Vector3& p = pos[i];
                if (sp) {
                    if (std::fabs(p.x - focus.x) > radius + 14 || std::fabs(p.z - focus.z) > radius + 14) continue;
                    // near cascade: full detail; far cascade: simplified
                    (rocks || cascade == 0 ? visHi_ : visLo_).push_back(c.veg[set][i]);
                    continue;
                }
                Vector3 v = Vector3Subtract(p, cam_.position);
                float d2 = v.x * v.x + v.z * v.z;
                if (d2 > md2) continue;
                if (!inFrustum({p.x, p.y + th * 0.5f, p.z}, th * 0.6f + (rocks ? 1.f : 0.f))) continue;
                if (rocks) { visHi_.push_back(c.veg[set][i]); continue; }
                float jit = 0.85f + 0.3f * hash2(int(p.x * 4.f), int(p.z * 4.f), 31);
                float d = std::sqrt(d2);
                if (bushes) { (d < bushHi * jit ? visHi_ : visLo_).push_back(c.veg[set][i]); continue; }
                (impDev >= 0 ? (d < impDev ? visLo_ : visFar_) : d < hiDist * jit ? visHi_ : d < loDist * jit ? visLo_ : visFar_).push_back(c.veg[set][i]);
            }
        }
        Material& m = sp ? depthInstMat_ : foliageMat_;
        Shader sh = m.shader;
        setF(sh, "time", time_);
        setF(sh, "windAmount", rocks ? 0.f : bushes ? wind_ * 0.5f : wind_);
        setF(sh, "treeHeight", rocks ? 1.f : built->height);
        if (!sp) setI(sh, "kind", rocks ? 3 : 0);
        if (!sp && rocks) {   // each rock variant is a geology: granite, red sandstone, grey granite, pale limestone, ochre beds, basalt
            static const Vector3 TINT[6] = {{0.92f, 0.94f, 0.98f}, {1.22f, 0.86f, 0.68f}, {0.86f, 0.88f, 0.92f}, {1.14f, 1.10f, 1.00f}, {1.15f, 0.98f, 0.74f}, {0.56f, 0.56f, 0.6f}};
            Vector3 t = (course_ && course_->world()) ? TINT[(set - VEG_ROCK0) % 6] : Vector3{1, 1, 1};
            SetShaderValue(sh, GetShaderLocation(sh, "rockTint"), &t, SHADER_UNIFORM_VEC3);
        }
        if (rocks) {
            if (!visHi_.empty()) DrawMeshInstanced(rocks_[set - VEG_ROCK0], m, visHi_.data(), int(visHi_.size()));
            if (!sp && std::getenv("CORERAY_COUNT")) { static int fr2 = 0; if (++fr2 % 80 == 0) std::fprintf(stderr, "[count] rocks set %d: %zu\n", set, visHi_.size()); }
            continue;
        }
        if (!visHi_.empty()) DrawMeshInstanced(built->hi, m, visHi_.data(), int(visHi_.size()));
        const Mesh& loMesh = sp && cascade == 1 && built->shadow.vaoId ? built->shadow : built->lo;
        if (!visLo_.empty()) DrawMeshInstanced(loMesh, m, visLo_.data(), int(visLo_.size()));
        if (!sp && !bushes) drawImpostors(set, visFar_);
        if (!sp && std::getenv("CORERAY_COUNT")) {
            static int fr = 0;
            if (set == 0) ++fr;
            if (fr % 20 == 0) std::fprintf(stderr, "[count] set %d hi %zu x %d tris  lo %zu x %d tris  imp %zu\n", set, visHi_.size(), built->hi.triangleCount, visLo_.size(), built->lo.triangleCount, visFar_.size());
        }
    }
    rlEnableBackfaceCulling();
    if (!sp) prof::mark(prof::Foliage);

    // props
    const float hw = course_->roadHalfWidth();
    for (auto& m : signposts_) {
        Vector3 p{m.m12, m.m13, m.m14};
        if (sp ? (std::fabs(p.x - focus.x) > radius || std::fabs(p.z - focus.z) > radius) : Vector3Distance(p, cam_.position) > 900.f) continue;
        drawPart(cyl_, MatrixScale(0.06f, 2.2f, 0.06f), m, {200, 200, 200, 255}, 0.4f, 0.5f, sp);
        drawPart(cube_, MatrixMultiply(MatrixScale(0.08f, 0.6f, 0.9f), MatrixTranslate(0, 2.0f, 0)), m, {250, 200, 40, 255}, 0.5f, 0.3f, sp, 2);
    }
    auto arch = [&](const Matrix& base, Color band) {
        Vector3 p{base.m12, base.m13, base.m14};
        bool near = sp ? (std::fabs(p.x - focus.x) < radius + 10 && std::fabs(p.z - focus.z) < radius + 10) : Vector3Distance(p, cam_.position) < 2500.f;
        if (!near) return;
        for (float x : {-(hw + 1.0f), hw + 1.0f})
            drawPart(cube_, MatrixMultiply(MatrixScale(0.5f, 6.5f, 0.5f), MatrixTranslate(x, 3.0f, 0)), base, {30, 30, 36, 255}, 0.5f, 0.3f, sp);
        drawPart(cube_, MatrixMultiply(MatrixScale(2 * hw + 2.5f, 1.2f, 0.3f), MatrixTranslate(0, 6.0f, 0)), base, WHITE, 0.6f, 0.2f, sp, 1);
        drawPart(cube_, MatrixMultiply(MatrixScale(2 * hw + 2.6f, 0.25f, 0.35f), MatrixTranslate(0, 6.7f, 0)), base, band, 0.5f, 0.3f, sp, 0, 0.3f + L_.night * 3.f);
    };
    drawStructures(sp, focus, radius);   // generated worlds: tunnels, portals, bridges
    // stone bridges where rivers pass under the road (classic scenery)
    for (auto& b : bridges_) {
        if (course_->world()) break;
        bool near = sp ? (std::fabs(b.c.x - focus.x) < radius + b.span && std::fabs(b.c.z - focus.z) < radius + b.span)
                       : Vector3Distance(b.c, cam_.position) < 2200.f;
        if (!near) continue;
        Matrix base = MatrixMultiply(MatrixMultiply(MatrixRotateX(-std::atan(b.grade)), MatrixRotateY(b.heading)), MatrixTranslate(b.c.x, b.c.y, b.c.z));
        const Color stone{150, 142, 128, 255}, cap{176, 170, 158, 255};
        float drop = std::max(2.f, b.c.y - b.level + 2.2f);
        float wDeck = 2 * hw + 2.6f;
        setF(objectSh_, "waterLine", b.level);
        drawPart(cube_, MatrixMultiply(MatrixScale(wDeck, 0.8f, b.span + 1.f), MatrixTranslate(0, -0.46f, 0)), base, stone, 0.85f, 0.1f, sp, 3);
        for (float x : {-(hw + 1.05f), hw + 1.05f}) {
            drawPart(cube_, MatrixMultiply(MatrixScale(0.42f, 1.0f, b.span + 1.2f), MatrixTranslate(x, 0.45f, 0)), base, stone, 0.9f, 0.08f, sp, 3);
            drawPart(cube_, MatrixMultiply(MatrixScale(0.56f, 0.12f, b.span + 1.4f), MatrixTranslate(x, 1.0f, 0)), base, cap, 0.8f, 0.1f, sp);
        }
        for (float z : {-(b.span * 0.5f + 0.6f), b.span * 0.5f + 0.6f})  // abutments (tops just under the tar)
            drawPart(cube_, MatrixMultiply(MatrixScale(wDeck + 0.4f, drop, 2.2f), MatrixTranslate(0, -0.12f - drop * 0.5f, z)), base, stone, 0.9f, 0.08f, sp, 3);
        if (b.span > 16.f)  // a pier mid-stream
            drawPart(cube_, MatrixMultiply(MatrixScale(wDeck - 0.8f, drop + 1.f, 1.6f), MatrixTranslate(0, -0.6f - drop * 0.5f, 0)), base, stone, 0.9f, 0.08f, sp, 3);
        setF(objectSh_, "waterLine", -1e6f);
    }

    arch(archBase_, {232, 64, 48, 255});
    if (hasFinish_) arch(finishBase_, {74, 222, 128, 255});
}

// ------------------------------------------------------------------ terrain sun shadows
// The cascaded shadow maps reach a kilometre or two; a low sun behind a ridge further off
// used to light the valley (and the fog) straight through the mountain. This is the classic
// height-field horizon map: S(p) = the height a point at p must be above to see the sun, from
// S(p) = max(H(q), S(q)) - step * tan(elevation) with q one step up-sun - one sweep over the
// texels in up-sun-first order, so every q is already done. 512 x 20 m = 10 km, the camera
// 2.5 km from the down-sun edge (7.7 km of ridges up-sun).
namespace {
Renderer::SunMap buildSunMap(std::shared_ptr<const Course> course, Vector3 L, Vector2 cam) {
    auto t0 = std::chrono::steady_clock::now();
    constexpr int N = 512;
    constexpr float CELL = 20.f, SIZE = N * CELL;
    Renderer::SunMap out;
    out.dir = L;
    out.at = cam;
    out.course = course.get();
    float lh = std::hypot(L.x, L.z);
    Vector2 u{L.x / lh, L.z / lh};
    float tanE = std::max(L.y, 0.01f) / lh;
    float cx = cam.x + u.x * (SIZE * 0.5f - 2500.f), cz = cam.y + u.y * (SIZE * 0.5f - 2500.f);
    float x0 = std::round((cx - SIZE * 0.5f) / CELL) * CELL, z0 = std::round((cz - SIZE * 0.5f) / CELL) * CELL;
    const terrain::Field& F = course->field();
    std::vector<float> H(size_t(N) * N);
    for (int iz = 0; iz < N; ++iz)
        for (int ix = 0; ix < N; ++ix) H[size_t(iz) * N + ix] = F.height(x0 + (ix + 0.5f) * CELL, z0 + (iz + 0.5f) * CELL);
    std::vector<int> order(size_t(N) * N);
    std::vector<float> proj(order.size());
    for (int k = 0; k < N * N; ++k) { order[k] = k; proj[k] = (k % N) * u.x + (k / N) * u.y; }
    std::sort(order.begin(), order.end(), [&](int a, int b) { return proj[a] > proj[b]; });
    const float STEP = 1.5f;   // texels: q's four neighbours all lie further up-sun than p
    const float drop = STEP * CELL * tanE;
    std::vector<float> S(size_t(N) * N, -1e6f);
    for (int k : order) {
        float qx = (k % N) + u.x * STEP, qz = (k / N) + u.y * STEP;
        if (qx < 0 || qz < 0 || qx > N - 1 || qz > N - 1) continue;   // the edge: nothing further up-sun
        int ix = std::min(int(qx), N - 2), iz = std::min(int(qz), N - 2);
        float fx = qx - ix, fz = qz - iz;
        auto bl = [&](const std::vector<float>& g) {
            size_t a = size_t(iz) * N + ix;
            return (g[a] * (1 - fx) + g[a + 1] * fx) * (1 - fz) + (g[a + N] * (1 - fx) + g[a + N + 1] * fx) * fz;
        };
        S[k] = std::max(bl(H), bl(S)) - drop;
    }
    out.S = std::move(S);
    out.rect = {x0, z0, 1.f / SIZE, float(N)};
    static int logged = 0;
    if (logged++ < 3)
        std::fprintf(stderr, "[sun] terrain shadow map %.0f ms (elevation %.1f deg, dir %.3f %.3f %.3f)\n",
                     std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(), std::atan(tanE) * 57.2958f, L.x, L.y, L.z);
    return out;
}
}  // namespace

void Renderer::updateSunTerrain() {
    static const bool off = std::getenv("CORERAY_NOSUNTERRAIN") != nullptr;   // dev: compare without
    if (!course_ || off) { sunRect_.z = 0; return; }
    if (course_.get() != sunMapFor_) { sunRect_.z = 0; sunMapFor_ = course_.get(); sunMapAt_ = {1e9f, 1e9f}; }
    if (sunJob_.valid() && sunJob_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        SunMap m = sunJob_.get();
        if (m.course == course_.get()) {
            constexpr int N = 512;
            if (!sunTex_) {
                sunTex_ = rlLoadTexture(m.S.data(), N, N, PIXELFORMAT_UNCOMPRESSED_R32, 1);
                rlTextureParameters(sunTex_, RL_TEXTURE_MIN_FILTER, RL_TEXTURE_FILTER_BILINEAR);
                rlTextureParameters(sunTex_, RL_TEXTURE_MAG_FILTER, RL_TEXTURE_FILTER_BILINEAR);
                rlTextureParameters(sunTex_, RL_TEXTURE_WRAP_S, RL_TEXTURE_WRAP_CLAMP);
                rlTextureParameters(sunTex_, RL_TEXTURE_WRAP_T, RL_TEXTURE_WRAP_CLAMP);
            } else {
                rlUpdateTexture(sunTex_, 0, 0, N, N, PIXELFORMAT_UNCOMPRESSED_R32, m.S.data());
            }
            sunRect_ = m.rect;
            sunMapDir_ = m.dir;
            sunMapAt_ = m.at;
        }
    }
    if (sunJob_.valid()) return;   // one at a time
    Vector3 L = Vector3Normalize(L_.lightDir);
    float lh = std::hypot(L.x, L.z);
    if (lh < 0.05f || L.y > 0.75f) { sunRect_.z = 0; return; }   // sun near overhead: no ridge shadows worth it
    Vector2 cam{cam_.position.x, cam_.position.z};
    bool moved = std::hypot(cam.x - sunMapAt_.x, cam.y - sunMapAt_.y) > 700.f;
    bool turned = Vector3DotProduct(L, sunMapDir_) < 0.99996f;   // ~0.5 degrees
    if (!moved && !turned) return;
    sunJob_ = std::async(std::launch::async, buildSunMap, course_, L, cam);
}
