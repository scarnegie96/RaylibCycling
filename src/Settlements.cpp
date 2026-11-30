// Dynamic untextured procedural architecture for generated worlds (Milestone 6):
//   - Road-aligned settlements: Towns (church/clock spire + townhouses + cottages),
//     Villages (village square monument + cottages + barns), Hamlets (farmsteads/longhouses).
//   - Landmarks & POIs: Mountain pass monuments, viewpoint observation decks & toposcopes,
//     lakeshore piers + boathouses, abbey ruins, stone watchtowers, standing stone circles, cairns.
//   - Junction fingerpost signposts with directional arms aligned to each outgoing road.
// All meshes are completely untextured with clean real-world metre-scaled UVs ready for textures.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "RenderUtil.h"
#include "Renderer.h"
#include "raymath.h"
#include "world/WorldMap.h"

using namespace rutil;

namespace {

constexpr float PI_F = 3.14159265358979f;

inline uint32_t hashU(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352du;
    x ^= x >> 15; x *= 0x846ca68bu;
    x ^= x >> 16;
    return x;
}
inline float rngF(uint32_t& s) {
    s = hashU(s + 0x9E3779B9u);
    return (s >> 8) * (1.f / 16777216.f);
}
inline float rngRange(uint32_t& s, float lo, float hi) { return lo + (hi - lo) * rngF(s); }

// ------------------------------------------------------------------ modular geometry primitives
// Every primitive emits outward-facing triangles with metre-scaled UVs for future texturing.

void addQuad(MeshBuilder& b, Vector3 p0, Vector3 p1, Vector3 p2, Vector3 p3, Vector3 nrm, float uLen, float vLen) {
    if (b.v.size() / 3 > 62000) return;
    unsigned short base = (unsigned short)(b.v.size() / 3);
    b.add(p0, nrm, {0.f, 0.f});
    b.add(p1, nrm, {uLen, 0.f});
    b.add(p2, nrm, {uLen, vLen});
    b.add(p3, nrm, {0.f, vLen});
    Vector3 cn = Vector3CrossProduct(Vector3Subtract(p1, p0), Vector3Subtract(p2, p0));
    if (Vector3DotProduct(cn, nrm) < 0) {
        b.tri(base, base + 2, base + 1);
        b.tri(base, base + 3, base + 2);
    } else {
        b.tri(base, base + 1, base + 2);
        b.tri(base, base + 2, base + 3);
    }
}

void addTri(MeshBuilder& b, Vector3 p0, Vector3 p1, Vector3 p2, Vector3 nrm, Vector2 uv0, Vector2 uv1, Vector2 uv2) {
    if (b.v.size() / 3 > 62000) return;
    unsigned short base = (unsigned short)(b.v.size() / 3);
    b.add(p0, nrm, uv0);
    b.add(p1, nrm, uv1);
    b.add(p2, nrm, uv2);
    Vector3 cn = Vector3CrossProduct(Vector3Subtract(p1, p0), Vector3Subtract(p2, p0));
    if (Vector3DotProduct(cn, nrm) < 0) b.tri(base, base + 2, base + 1);
    else b.tri(base, base + 1, base + 2);
}

// Local-to-world transform for a structure placed at `origin` rotated by `yaw` around +Y
struct Xform {
    Vector3 o;
    float c, s;
    Xform(Vector3 origin, float yaw) : o(origin), c(std::cos(yaw)), s(std::sin(yaw)) {}
    Vector3 pt(float x, float y, float z) const { return {o.x + x * c + z * s, o.y + y, o.z - x * s + z * c}; }
    Vector3 dir(float x, float y, float z) const { return Vector3Normalize({x * c + z * s, y, -x * s + z * c}); }
};

// Oriented box in local space: [x0..x1] x [y0..y1] x [z0..z1]
void addBox(MeshBuilder& b, const Xform& T, float x0, float y0, float z0, float x1, float y1, float z1, bool bottom = false) {
    float wx = std::fabs(x1 - x0), wy = std::fabs(y1 - y0), wz = std::fabs(z1 - z0);
    Vector3 p000 = T.pt(x0, y0, z0), p100 = T.pt(x1, y0, z0), p110 = T.pt(x1, y1, z0), p010 = T.pt(x0, y1, z0);
    Vector3 p001 = T.pt(x0, y0, z1), p101 = T.pt(x1, y0, z1), p111 = T.pt(x1, y1, z1), p011 = T.pt(x0, y1, z1);
    addQuad(b, p001, p101, p111, p011, T.dir(0, 0, 1), wx, wy);   // +Z front
    addQuad(b, p100, p000, p010, p110, T.dir(0, 0, -1), wx, wy);  // -Z back
    addQuad(b, p101, p100, p110, p111, T.dir(1, 0, 0), wz, wy);   // +X right
    addQuad(b, p000, p001, p011, p010, T.dir(-1, 0, 0), wz, wy);  // -X left
    addQuad(b, p011, p111, p110, p010, {0, 1, 0}, wx, wz);        // +Y top
    if (bottom) addQuad(b, p000, p100, p101, p001, {0, -1, 0}, wx, wz);
}

// Pitched gable roof over [-hw..hw] x [-hd..hd] starting at y = eaveY, rising to eaveY + rise (ridge along X)
void addGableRoof(MeshBuilder& walls, MeshBuilder& roofs, const Xform& T, float hw, float hd, float eaveY, float rise, float overhang = 0.45f) {
    // Gable wall triangles on -X and +X ends
    Vector3 wL0 = T.pt(-hw, eaveY, -hd), wL1 = T.pt(-hw, eaveY, hd), wLt = T.pt(-hw, eaveY + rise, 0);
    Vector3 wR0 = T.pt( hw, eaveY, -hd), wR1 = T.pt( hw, eaveY, hd), wRt = T.pt( hw, eaveY + rise, 0);
    addTri(walls, wL0, wL1, wLt, T.dir(-1, 0, 0), {0, 0}, {2 * hd, 0}, {hd, rise});
    addTri(walls, wR1, wR0, wRt, T.dir( 1, 0, 0), {0, 0}, {2 * hd, 0}, {hd, rise});

    // Two pitched roof slopes with eaves overhang
    float rhw = hw + overhang, rhd = hd + overhang;
    float eaveDrop = overhang * (rise / std::max(0.2f, hd));
    float ey = eaveY - eaveDrop;
    float slopeLen = std::hypot(rhd, rise + eaveDrop);
    Vector3 f0 = T.pt(-rhw, ey, rhd), f1 = T.pt(rhw, ey, rhd), rt1 = T.pt(rhw, eaveY + rise, 0), rt0 = T.pt(-rhw, eaveY + rise, 0);
    Vector3 b0 = T.pt(rhw, ey, -rhd), b1 = T.pt(-rhw, ey, -rhd);
    Vector3 nF = T.dir(0, rhd, rise + eaveDrop);
    Vector3 nB = T.dir(0, rhd, -(rise + eaveDrop));
    addQuad(roofs, f0, f1, rt1, rt0, nF, 2 * rhw, slopeLen);
    addQuad(roofs, b0, b1, rt0, rt1, nB, 2 * rhw, slopeLen);
    // Thin underside fascia soffit so overhanging eaves aren't paper-thin from below
    addQuad(roofs, f1, f0, rt0, rt1, Vector3Negate(nF), 2 * rhw, slopeLen);
    addQuad(roofs, b1, b0, rt1, rt0, Vector3Negate(nB), 2 * rhw, slopeLen);
}

// Pyramidal spire / hip cap over [-hw..hw] x [-hd..hd] at baseY rising to baseY + rise
void addPyramid(MeshBuilder& b, const Xform& T, float hw, float hd, float baseY, float rise) {
    Vector3 p0 = T.pt(-hw, baseY,  hd), p1 = T.pt( hw, baseY,  hd);
    Vector3 p2 = T.pt( hw, baseY, -hd), p3 = T.pt(-hw, baseY, -hd);
    Vector3 top = T.pt(0, baseY + rise, 0);
    addTri(b, p0, p1, top, T.dir(0, hd, rise),  {0, 0}, {2 * hw, 0}, {hw, std::hypot(hd, rise)});
    addTri(b, p1, p2, top, T.dir(rise, hw, 0),  {0, 0}, {2 * hd, 0}, {hd, std::hypot(hw, rise)});
    addTri(b, p2, p3, top, T.dir(0, hd, -rise), {0, 0}, {2 * hw, 0}, {hw, std::hypot(hd, rise)});
    addTri(b, p3, p0, top, T.dir(-rise, hw, 0), {0, 0}, {2 * hd, 0}, {hd, std::hypot(hw, rise)});
}

// Tapered octagonal/circular cylinder pillar or watchtower
void addCylinder(MeshBuilder& b, const Xform& T, float cx, float cz, float y0, float y1, float r0, float r1, int segs = 10, bool capTop = true) {
    float h = std::fabs(y1 - y0);
    for (int i = 0; i < segs; ++i) {
        float a0 = 2.f * PI_F * i / segs, a1 = 2.f * PI_F * (i + 1) / segs;
        float am = 0.5f * (a0 + a1);
        Vector3 p00 = T.pt(cx + std::cos(a0) * r0, y0, cz + std::sin(a0) * r0);
        Vector3 p10 = T.pt(cx + std::cos(a1) * r0, y0, cz + std::sin(a1) * r0);
        Vector3 p11 = T.pt(cx + std::cos(a1) * r1, y1, cz + std::sin(a1) * r1);
        Vector3 p01 = T.pt(cx + std::cos(a0) * r1, y1, cz + std::sin(a0) * r1);
        Vector3 nrm = T.dir(std::cos(am), (r0 - r1) / std::max(0.1f, h), std::sin(am));
        addQuad(b, p00, p10, p11, p01, nrm, 2.f * PI_F * r0 / segs, h);
        if (capTop && r1 > 0.01f)
            addTri(b, T.pt(cx, y1, cz), p01, p11, {0, 1, 0}, {0.5f, 0.5f}, {0.5f + 0.5f * std::cos(a0), 0.5f + 0.5f * std::sin(a0)},
                   {0.5f + 0.5f * std::cos(a1), 0.5f + 0.5f * std::sin(a1)});
    }
}

// ------------------------------------------------------------------ building archetypes
// All buildings extend a foundation plinth down by `foundDepth` so sloped ground never leaves gaps.

void addHouse(MeshBuilder& walls, MeshBuilder& roofs, MeshBuilder& trim, const Xform& T,
              float w, float d, float h, float roofH, bool hasChimney, bool hasPorch, uint32_t& rng) {
    const float hw = w * 0.5f, hd = d * 0.5f;
    const float found = 2.6f;
    // Foundation plinth (slightly wider) + main walls
    addBox(walls, T, -hw - 0.12f, -found, -hd - 0.12f, hw + 0.12f, 0.35f, hd + 0.12f);
    addBox(walls, T, -hw, 0.35f, -hd, hw, h, hd);
    addGableRoof(walls, roofs, T, hw, hd, h, roofH, 0.45f);
    // Front door frame & entry step on +Z face (facing road)
    addBox(trim, T, -0.58f, 0.35f, hd - 0.02f, 0.58f, 2.35f, hd + 0.10f);
    addBox(walls, T, -0.95f, -0.6f, hd, 0.95f, 0.35f, hd + 0.85f);
    if (hasPorch) {
        // Simple cantilevered front canopy / awning
        addBox(roofs, T, -1.5f, 2.45f, hd, 1.5f, 2.65f, hd + 1.25f, true);
        addBox(trim, T, -1.35f, 0.35f, hd + 1.05f, -1.18f, 2.45f, hd + 1.22f);
        addBox(trim, T,  1.18f, 0.35f, hd + 1.05f,  1.35f, 2.45f, hd + 1.22f);
    }
    // Recessed window shutters/frames along front & back walls (scaled by width & stories)
    int floors = h > 5.4f ? 2 : 1;
    int cols = std::max(2, int(w / 3.2f));
    for (int fl = 0; fl < floors; ++fl) {
        float wy0 = fl == 0 ? 1.15f : 3.95f;
        float wy1 = wy0 + 1.15f;
        for (int c = 0; c < cols; ++c) {
            float wx = -hw + w * (float(c) + 0.5f) / cols;
            if (fl == 0 && std::fabs(wx) < 1.15f) continue; // skip front door
            addBox(trim, T, wx - 0.48f, wy0, hd - 0.02f, wx + 0.48f, wy1, hd + 0.09f);
            addBox(trim, T, wx - 0.48f, wy0, -hd - 0.09f, wx + 0.48f, wy1, -hd + 0.02f);
        }
    }
    if (hasChimney) {
        float cx = (rngF(rng) < 0.5f ? -1.f : 1.f) * hw * 0.55f;
        addBox(walls, T, cx - 0.42f, h + roofH * 0.35f, -0.42f, cx + 0.42f, h + roofH + 1.25f, 0.42f);
        addBox(trim, T, cx - 0.52f, h + roofH + 1.20f, -0.52f, cx + 0.52f, h + roofH + 1.38f, 0.52f);
    }
}

void addChurchSpire(MeshBuilder& walls, MeshBuilder& roofs, MeshBuilder& trim, const Xform& T) {
    // Nave (16 m x 9 m x 6.5 m) + tall square belfry tower + pyramidal spire (~24 m total skyline landmark)
    addBox(walls, T, -8.2f, -3.0f, -4.7f, 8.2f, 0.5f, 4.7f);
    addBox(walls, T, -8.0f, 0.5f, -4.5f, 8.0f, 6.8f, 4.5f);
    addGableRoof(walls, roofs, T, 8.0f, 4.5f, 6.8f, 4.2f, 0.5f);
    // Square bell tower at -X end
    addBox(walls, T, -10.4f, -3.0f, -2.6f, -5.6f, 15.5f, 2.6f);
    addBox(trim, T, -10.6f, 15.2f, -2.8f, -5.4f, 15.8f, 2.8f); // cornice
    // Tall spire centered on tower (-8.0, 0)
    Xform towerT(T.pt(-8.0f, 0.f, 0.f), std::atan2(T.s, T.c));
    addPyramid(roofs, towerT, 2.45f, 2.45f, 15.8f, 9.2f);
    // Front arched portal & tall lancet window frames
    addBox(trim, T, 7.95f, 0.5f, -1.2f, 8.25f, 3.6f, 1.2f);
    for (int i = -2; i <= 2; ++i) {
        float wx = i * 2.6f + 1.0f;
        addBox(trim, T, wx - 0.45f, 2.2f, 4.45f, wx + 0.45f, 5.2f, 4.62f);
        addBox(trim, T, wx - 0.45f, 2.2f, -4.62f, wx + 0.45f, 5.2f, -4.45f);
    }
}

void addVillageMonument(MeshBuilder& stone, MeshBuilder& trim, const Xform& T) {
    // Stepped octagonal/square village square plinth + tapered obelisk/cross
    addBox(stone, T, -2.2f, -1.5f, -2.2f, 2.2f, 0.35f, 2.2f);
    addBox(stone, T, -1.5f, 0.35f, -1.5f, 1.5f, 0.85f, 1.5f);
    addBox(stone, T, -0.85f, 0.85f, -0.85f, 0.85f, 1.85f, 0.85f);
    addCylinder(stone, T, 0.f, 0.f, 1.85f, 5.2f, 0.42f, 0.22f, 8);
    addPyramid(trim, T, 0.24f, 0.24f, 5.2f, 0.65f);
}

// ------------------------------------------------------------------ road distance helper (spatial hash)
float nearestRoadInfo(const wmap::Map& M, float wx, float wz, float& roadHW, float& roadHeading) {
    const int gx0 = int(std::floor(wx / 64.f)), gz0 = int(std::floor(wz / 64.f));
    float best2 = 1e30f;
    roadHW = 3.5f;
    roadHeading = 0.f;
    for (int dz = -1; dz <= 1; ++dz)
        for (int dx = -1; dx <= 1; ++dx) {
            auto it = M.roadCells.find((int64_t(gx0 + dx) << 32) ^ int64_t(uint32_t(gz0 + dz)));
            if (it == M.roadCells.end()) continue;
            for (const auto& rc : it->second) {
                const auto& RD = M.roads[rc.a];
                const auto& a = RD.pts[rc.b];
                const auto& b = RD.pts[rc.b + 1];
                float ex = b.x - a.x, ez = b.z - a.z, l2 = ex * ex + ez * ez;
                float t = l2 > 1e-6f ? std::clamp(((wx - a.x) * ex + (wz - a.z) * ez) / l2, 0.f, 1.f) : 0.f;
                float d2 = (wx - (a.x + ex * t)) * (wx - (a.x + ex * t)) + (wz - (a.z + ez * t)) * (wz - (a.z + ez * t));
                if (d2 < best2) {
                    best2 = d2;
                    roadHW = wmap::roadHalfWidth(RD.cls);
                    roadHeading = std::atan2(ex, ez);
                }
            }
        }
    return std::sqrt(best2);
}

// ------------------------------------------------------------------ settlement generator
struct SettlementMeshes { Mesh walls{}, roofs{}, trim{}; };

// The building style of a place (Endless Watopia): 0 temperate rural, 1 coastal harbour,
// 2 alpine / boreal, 3 arid / Mediterranean - from the biome, the climate and the sea.
int settlementStyle(const wmap::Map& M, float x, float z) {
    float w[wmap::BIOMES];
    M.biomeAt(x, z, w);
    using namespace wmap;
    float t = 10.f;
    int i = std::clamp(int(std::lround((x - M.x0) / M.cell)), 0, M.n - 1), k = std::clamp(int(std::lround((z - M.z0) / M.cell)), 0, M.n - 1);
    if (!M.temp.empty()) t = M.temp[size_t(k) * M.n + i];
    if (w[Alpine] + w[Boreal] > 0.35f || t < 4.f) return 2;
    if (w[Badlands] + w[Dunes] + w[Steppe] + w[Scrub] + 0.6f * w[Savanna] > 0.5f || M.params.climate == ClimateDesert || M.params.climate == ClimateMediterranean) {
        if (M.hasOcean && M.coastDistance(x, z) < 700.f && M.params.climate != ClimateDesert) return 1;
        return 3;
    }
    if (M.hasOcean && M.coastDistance(x, z) < 900.f && t > 9.f) return 1;
    return 0;
}
Color styleWall(int style, uint32_t seed) {
    switch (style) {
        case 1: return (seed & 1) ? Color{244, 240, 230, 255} : Color{236, 226, 204, 255};   // sunlit white / cream plaster
        case 2: return Color{122, 88, 62, 255};                                             // dark timber over stone
        case 3: return (seed & 1) ? Color{214, 172, 116, 255} : Color{200, 150, 104, 255};  // ochre / sandstone
        default: return Color{0, 0, 0, 0};
    }
}
Color styleRoof(int style, uint32_t seed) {
    switch (style) {
        case 1: return (seed % 3 == 0) ? Color{66, 108, 164, 255} : Color{186, 94, 60, 255};   // blue or terracotta
        case 2: return Color{68, 72, 80, 255};                                                // dark slate
        case 3: return Color{182, 98, 66, 255};                                               // terracotta tile
        default: return Color{0, 0, 0, 0};
    }
}

SettlementMeshes buildSettlement(const wmap::Map& M, float cx, float cz, int tier, uint32_t seed, int style = 0) {
    // tier: 2 = Town, 1 = Village, 0 = Hamlet; style: settlementStyle()
    MeshBuilder walls, roofs, trim;
    uint32_t rng = hashU(seed ^ uint32_t(std::lround(cx * 7.f)) ^ (uint32_t(std::lround(cz * 13.f)) << 16));
    const float radius = tier >= 2 ? 155.f : (tier == 1 ? 95.f : 58.f);
    const int targetCount = tier >= 2 ? 32 : (tier == 1 ? 15 : 6);

    struct Placed { float x, z, r; };
    std::vector<Placed> placed;
    auto spotOk = [&](float x, float z, float r) -> bool {
        if (std::hypot(x - cx, z - cz) > radius + 12.f) return false;
        auto sm = M.sample(x, z);
        if (sm.water > sm.h - 0.3f) return false;
        float h1 = M.height(x + 4.f, z), h2 = M.height(x - 4.f, z), h3 = M.height(x, z + 4.f), h4 = M.height(x, z - 4.f);
        float slope = std::hypot(h1 - h2, h3 - h4) / 8.f;
        if (slope > 0.24f) return false;
        float rhw, rhd;
        float dr = nearestRoadInfo(M, x, z, rhw, rhd);
        if (dr < rhw + r + 1.8f) return false;
        for (const auto& p : placed)
            if (std::hypot(p.x - x, p.z - z) < p.r + r + 2.2f) return false;
        return true;
    };

    // 1. Focal landmark building near the settlement core (Church Spire for Towns, Square Monument for Villages)
    if (tier >= 1) {
        float rhw, rhd;
        nearestRoadInfo(M, cx, cz, rhw, rhd);
        for (int attempt = 0; attempt < 24; ++attempt) {
            float ang = rhd + float(attempt) * 0.65f;
            float dist = (tier >= 2 ? 16.f : 11.f) + rngRange(rng, 0.f, tier >= 2 ? 28.f : 16.f);
            float fx = cx + std::cos(ang) * dist, fz = cz + std::sin(ang) * dist;
            float needR = tier >= 2 ? 10.5f : 3.2f;
            if (!spotOk(fx, fz, needR)) continue;
            float fy = M.height(fx, fz);
            float dummyHW, nearHd;
            nearestRoadInfo(M, fx, fz, dummyHW, nearHd);
            Xform T({fx, fy, fz}, nearHd);
            if (tier >= 2) addChurchSpire(walls, roofs, trim, T);
            else addVillageMonument(walls, trim, T);
            placed.push_back({fx, fz, needR});
            break;
        }
    }

    // 2. Road-aligned building lots along every road segment passing through the settlement
    const int gx0 = int(std::floor((cx - radius) / 64.f)), gx1 = int(std::floor((cx + radius) / 64.f));
    const int gz0 = int(std::floor((cz - radius) / 64.f)), gz1 = int(std::floor((cz + radius) / 64.f));
    std::vector<std::pair<int, int>> segs;
    for (int gz = gz0; gz <= gz1; ++gz)
        for (int gx = gx0; gx <= gx1; ++gx) {
            auto it = M.roadCells.find((int64_t(gx) << 32) ^ int64_t(uint32_t(gz)));
            if (it == M.roadCells.end()) continue;
            for (const auto& rc : it->second) {
                const auto& a = M.roads[rc.a].pts[rc.b];
                if (a.kind != 0) continue; // skip bridges & tunnels
                if (std::hypot(a.x - cx, a.z - cz) <= radius) segs.push_back({rc.a, rc.b});
            }
        }
    // Subsample segments deterministically along each road so lots space naturally (~13-18 m)
    for (size_t idx = 0; idx < segs.size() && int(placed.size()) < targetCount; idx += 3) {
        const auto& RD = M.roads[segs[idx].first];
        int bi = segs[idx].second;
        if (bi + 1 >= int(RD.pts.size())) continue;
        const auto& a = RD.pts[bi];
        const auto& b = RD.pts[bi + 1];
        float dx = b.x - a.x, dz = b.z - a.z, dl = std::hypot(dx, dz);
        if (dl < 0.5f) continue;
        float fx = dx / dl, fz = dz / dl;
        float rx = fz, rz = -fx;
        float roadHW = wmap::roadHalfWidth(RD.cls);
        for (float side : {-1.f, 1.f}) {
            if (int(placed.size()) >= targetCount) break;
            if (rngF(rng) > (tier >= 2 ? 0.78f : (tier == 1 ? 0.65f : 0.55f))) continue;
            float distFromCore = std::hypot(a.x - cx, a.z - cz) / std::max(1.f, radius);
            bool coreTown = tier >= 2 && distFromCore < 0.52f;
            bool isBarn = (tier == 0 || distFromCore > 0.65f) && rngF(rng) < 0.35f;
            float bw = isBarn ? rngRange(rng, 10.5f, 14.f) : (coreTown ? rngRange(rng, 8.0f, 11.5f) : rngRange(rng, 6.8f, 9.5f));
            float bd = isBarn ? rngRange(rng, 6.0f, 7.6f) : rngRange(rng, 5.4f, 7.4f);
            float bh = isBarn ? rngRange(rng, 3.8f, 4.6f) : (coreTown ? rngRange(rng, 5.8f, 8.2f) : rngRange(rng, 3.4f, 5.2f));
            float rh = isBarn ? rngRange(rng, 2.2f, 2.8f) : rngRange(rng, 2.0f, 3.4f);
            // the style's roofline: steep alpine gables, low Mediterranean pitches, near-flat courtyard houses
            if (style == 2) rh *= 1.65f;
            else if (style == 3) rh *= rngF(rng) < 0.5f ? 0.12f : 0.45f;
            else if (style == 1) rh *= 0.75f;
            float lotR = 0.5f * std::hypot(bw, bd);
            float setback = roadHW + bd * 0.5f + rngRange(rng, 3.2f, 6.5f);
            float bx = a.x + rx * side * setback, bz = a.z + rz * side * setback;
            if (!spotOk(bx, bz, lotR)) continue;
            float by = M.height(bx, bz);
            // Face the road: +Z local points toward the road (-side * right)
            float faceYaw = std::atan2(-rx * side, -rz * side);
            Xform T({bx, by, bz}, faceYaw);
            addHouse(walls, roofs, trim, T, bw, bd, bh, rh, !isBarn && rngF(rng) < 0.72f, coreTown && rngF(rng) < 0.5f, rng);
            placed.push_back({bx, bz, lotR});
        }
    }

    // a harbour: a seawall and wooden piers out into the bay, for a town on the sea
    if (style == 1 && tier >= 1 && M.hasOcean) {
        float bestD = 1e9f, sx = 0, sz = 0;
        for (int a = 0; a < 24; ++a)
            for (float d = 30.f; d < radius + 260.f; d += 15.f) {
                float x = cx + std::cos(a * 0.2618f) * d, z = cz + std::sin(a * 0.2618f) * d;
                if (M.isOcean(x, z) && M.height(x, z) < M.seaLevel - 0.6f) { if (d < bestD) { bestD = d; sx = x; sz = z; } break; }
            }
        if (bestD < 1e8f) {
            float dx = sx - cx, dz = sz - cz, dl = std::max(1.f, std::hypot(dx, dz));
            float yaw = std::atan2(dx / dl, dz / dl);
            // back along the line to the waterline
            float ex = sx, ez = sz;
            for (float q = 0; q < bestD; q += 4.f) {
                float x = sx - dx / dl * q, z = sz - dz / dl * q;
                if (M.height(x, z) > M.seaLevel + 0.3f) { ex = x; ez = z; break; }
            }
            const float deck = M.seaLevel + 1.4f;
            for (int p = -1; p <= 1; p += 2) {
                Xform T({ex + dz / dl * p * 22.f, deck, ez - dx / dl * p * 22.f}, yaw);
                addBox(trim, T, -1.6f, -0.35f, 0.f, 1.6f, 0.f, 46.f);                // the deck
                for (float q = 4.f; q < 46.f; q += 6.f) {                          // its piles
                    addBox(trim, T, -1.5f, -4.5f, q - 0.2f, -1.1f, -0.3f, q + 0.2f);
                    addBox(trim, T, 1.1f, -4.5f, q - 0.2f, 1.5f, -0.3f, q + 0.2f);
                }
            }
            Xform W({ex, deck - 0.4f, ez}, yaw + PI_F * 0.5f);
            addBox(walls, W, -60.f, -4.f, -1.2f, 60.f, 1.1f, 1.2f);                 // the seawall along the front
        }
    }

    SettlementMeshes out;
    if (!walls.idx.empty()) out.walls = walls.build();
    if (!roofs.idx.empty()) out.roofs = roofs.build();
    if (!trim.idx.empty()) out.trim = trim.build();
    return out;
}

// ------------------------------------------------------------------ landmarks, viewpoints & passes
struct PoiMeshes { Mesh stone{}, trim{}; };

PoiMeshes buildPoiStructure(const wmap::Map& M, const wmap::Poi& poi, uint32_t seed) {
    MeshBuilder stone, trim;
    uint32_t rng = hashU(seed ^ uint32_t(std::lround(poi.x * 11.f)) ^ (uint32_t(std::lround(poi.z * 17.f)) << 16));
    float rhw, rhd;
    float dr = nearestRoadInfo(M, poi.x, poi.z, rhw, rhd);
    // Offset slightly off the road so nothing ever sits on the carriageway
    float px = poi.x, pz = poi.z;
    if (dr < rhw + 5.5f) {
        float rx = std::cos(rhd), rz = -std::sin(rhd);
        px += rx * (rhw + 6.5f);
        pz += rz * (rhw + 6.5f);
    }
    float py = M.height(px, pz);

    // Downhill direction (for viewpoint decks facing out over the valley)
    float gx = M.height(px + 8.f, pz) - M.height(px - 8.f, pz);
    float gz = M.height(px, pz + 8.f) - M.height(px, pz - 8.f);
    float downYaw = (gx * gx + gz * gz > 0.01f) ? std::atan2(-gx, -gz) : rhd + PI_F * 0.5f;

    if (poi.type == wmap::NodePass) {
        // Mountain Pass Monument: stepped stone plinth + tall summit pillar + roadside stone parapet
        Xform T({px, py, pz}, rhd);
        addBox(stone, T, -2.6f, -2.5f, -2.0f, 2.6f, 0.45f, 2.0f);
        addBox(stone, T, -1.6f, 0.45f, -1.3f, 1.6f, 1.15f, 1.3f);
        addBox(stone, T, -0.65f, 1.15f, -0.55f, 0.65f, 4.6f, 0.55f);
        addPyramid(trim, T, 0.72f, 0.62f, 4.6f, 0.85f);
        // Low roadside parapet wall flanking the pass monument
        addBox(stone, T, -0.45f, -1.8f, -6.5f, 0.45f, 1.05f, -2.1f);
        addBox(stone, T, -0.45f, -1.8f,  2.1f, 0.45f, 1.05f,  6.5f);
    } else if (poi.type == wmap::NodeViewpoint) {
        // Viewpoint Observation Deck / Belvedere facing downhill + panoramic toposcope pedestal
        Xform T({px, py, pz}, downYaw);
        // Deck slab on pilings extending out over the view
        addBox(trim, T, -4.0f, 0.65f, -2.5f, 4.0f, 0.95f, 4.5f, true);
        for (float sx : {-3.6f, 0.f, 3.6f})
            for (float sz : {-2.1f, 1.2f, 4.1f})
                addBox(stone, T, sx - 0.22f, -4.5f, sz - 0.22f, sx + 0.22f, 0.65f, sz + 0.22f);
        // Safety railing posts & top rail around the 3 viewing sides
        for (int i = -4; i <= 4; ++i) addBox(trim, T, i * 0.95f - 0.08f, 0.95f, 4.32f, i * 0.95f + 0.08f, 2.05f, 4.48f);
        addBox(trim, T, -4.0f, 1.95f, 4.30f, 4.0f, 2.10f, 4.50f);
        addBox(trim, T, -4.0f, 1.95f, -2.5f, -3.82f, 2.10f, 4.50f);
        addBox(trim, T,  3.82f, 1.95f, -2.5f,  4.0f, 2.10f, 4.50f);
        // Central toposcope dial pedestal
        addCylinder(stone, T, 0.f, 2.2f, 0.95f, 2.05f, 0.32f, 0.26f, 10);
        addCylinder(trim, T, 0.f, 2.2f, 2.05f, 2.18f, 0.48f, 0.48f, 12);
    } else if (poi.type == wmap::NodeLandmark) {
        const std::string& nm = poi.name;
        bool isWater = nm.find("Cove") != std::string::npos || nm.find("Mere") != std::string::npos ||
                       nm.find("Waters") != std::string::npos || nm.find("Landing") != std::string::npos ||
                       nm.find("Tarn") != std::string::npos;
        bool isTower = nm.find("Tower") != std::string::npos;
        bool isStones = nm.find("Stones") != std::string::npos;
        bool isRuin = nm.find("Abbey") != std::string::npos || nm.find("Ruin") != std::string::npos;

        if (isWater) {
            // Find direction toward nearest lake water and build a wooden jetty/pier + shore boathouse
            float lakeYaw = downYaw;
            float waterY = py - 0.5f;
            bool foundW = false;
            for (int a = 0; a < 16 && !foundW; ++a) {
                float ang = a * (2.f * PI_F / 16.f);
                for (float d = 12.f; d <= 70.f; d += 8.f) {
                    auto sm = M.sample(px + std::sin(ang) * d, pz + std::cos(ang) * d);
                    if (sm.water > sm.h + 0.15f) { lakeYaw = ang; waterY = sm.water; foundW = true; break; }
                }
            }
            Xform T({px, std::max(py, waterY + 0.55f), pz}, lakeYaw);
            // Jetty deck extending 16 m out toward the water on pilings
            addBox(trim, T, -1.6f, 0.25f, 0.f, 1.6f, 0.48f, 16.f, true);
            for (float sz = 1.f; sz <= 15.5f; sz += 3.5f) {
                addBox(trim, T, -1.45f, -4.5f, sz - 0.14f, -1.18f, 0.95f, sz + 0.14f);
                addBox(trim, T,  1.18f, -4.5f, sz - 0.14f,  1.45f, 0.95f, sz + 0.14f);
            }
            // Small lakeside boathouse shed at the shore end
            addBox(stone, T, -3.2f, -2.5f, -5.5f, 3.2f, 3.2f, -0.2f);
            addGableRoof(stone, trim, T, 3.2f, 2.65f, 3.2f, 1.8f, 0.4f);
        } else if (isTower) {
            // Cylindrical stone watchtower with buttressed base & crenellated parapet
            Xform T({px, py, pz}, rhd);
            addCylinder(stone, T, 0.f, 0.f, -2.8f, 2.2f, 4.1f, 3.5f, 12);
            addCylinder(stone, T, 0.f, 0.f, 2.2f, 13.5f, 3.4f, 3.1f, 12);
            addCylinder(trim, T, 0.f, 0.f, 13.3f, 14.0f, 3.45f, 3.45f, 12);
            // 8 crenellation merlons around the top
            for (int i = 0; i < 8; ++i) {
                float a = i * (2.f * PI_F / 8.f);
                Xform mt(T.pt(std::cos(a) * 3.1f, 14.0f, std::sin(a) * 3.1f), rhd + a);
                addBox(stone, mt, -0.35f, 0.f, -0.65f, 0.35f, 1.1f, 0.65f);
            }
        } else if (isStones) {
            // Megalithic standing stone circle (8 leaning monoliths + central altar stone)
            Xform T({px, py, pz}, rhd);
            addBox(stone, T, -1.2f, -1.2f, -0.8f, 1.2f, 0.9f, 0.8f);
            for (int i = 0; i < 8; ++i) {
                float a = i * (2.f * PI_F / 8.f) + rngRange(rng, -0.12f, 0.12f);
                float rad = rngRange(rng, 7.0f, 8.8f);
                float sx = px + std::cos(a) * rad, sz = pz + std::sin(a) * rad;
                float sy = M.height(sx, sz);
                Xform st({sx, sy, sz}, a + rngRange(rng, -0.3f, 0.3f));
                float sh = rngRange(rng, 2.8f, 4.6f), sw = rngRange(rng, 0.55f, 0.9f);
                addBox(stone, st, -sw, -1.5f, -sw * 0.55f, sw, sh, sw * 0.55f);
            }
        } else if (isRuin) {
            // Historic stone abbey ruin: broken gable end wall + rhythmic stone colonnade piers
            Xform T({px, py, pz}, rhd);
            addBox(stone, T, -7.5f, -2.5f, -5.2f, 7.5f, 0.45f, 5.2f);
            // Broken east gable wall
            addBox(stone, T, -7.4f, 0.45f, -5.0f, -6.4f, 7.2f, -1.8f);
            addBox(stone, T, -7.4f, 0.45f,  1.8f, -6.4f, 6.4f,  5.0f);
            addBox(stone, T, -7.4f, 5.4f,  -2.2f, -6.4f, 7.6f,  2.2f); // broken arch lintel
            // Colonnade piers along both nave sides
            for (int i = 0; i < 4; ++i) {
                float wx = -3.8f + i * 3.4f;
                float hL = rngRange(rng, 3.2f, 5.8f), hR = rngRange(rng, 2.4f, 5.4f);
                addBox(stone, T, wx - 0.55f, 0.45f, -4.9f, wx + 0.55f, hL, -3.8f);
                addBox(stone, T, wx - 0.55f, 0.45f,  3.8f, wx + 0.55f, hR,  4.9f);
            }
        } else {
            // Summit cairn / pavilion shelter (falls, gorges, cairns)
            Xform T({px, py, pz}, downYaw);
            addBox(stone, T, -2.4f, -2.2f, -2.4f, 2.4f, 0.4f, 2.4f);
            for (float sx : {-1.9f, 1.9f})
                for (float sz : {-1.9f, 1.9f})
                    addBox(stone, T, sx - 0.22f, 0.4f, sz - 0.22f, sx + 0.22f, 3.2f, sz + 0.22f);
            addPyramid(trim, T, 2.65f, 2.65f, 3.2f, 1.8f);
        }
    }

    PoiMeshes out;
    if (!stone.idx.empty()) out.stone = stone.build();
    if (!trim.idx.empty()) out.trim = trim.build();
    return out;
}

// ------------------------------------------------------------------ junction fingerpost signposts
Mesh buildJunctionSignpost(const wmap::Map& M, int nodeIdx) {
    const auto& nd = M.nodes[nodeIdx];
    if (nd.roads.size() < 3) return Mesh{};
    float maxHW = 3.0f;
    std::vector<float> dirs;
    for (int r : nd.roads) {
        const auto& RD = M.roads[r];
        if (RD.pts.size() < 2) continue;
        maxHW = std::max(maxHW, wmap::roadHalfWidth(RD.cls));
        bool fromA = RD.a == nodeIdx;
        const auto& p0 = fromA ? RD.pts.front() : RD.pts.back();
        const auto& p1 = fromA ? RD.pts[std::min<size_t>(2, RD.pts.size() - 1)] : RD.pts[RD.pts.size() - 1 - std::min<size_t>(2, RD.pts.size() - 1)];
        dirs.push_back(std::atan2(p1.x - p0.x, p1.z - p0.z));
    }
    if (dirs.empty()) return Mesh{};
    std::sort(dirs.begin(), dirs.end());
    // Place the post in the widest angular gap between outgoing roads, just outside the junction apron
    float bestGap = -1.f, bestAng = 0.f;
    for (size_t i = 0; i < dirs.size(); ++i) {
        float a0 = dirs[i], a1 = (i + 1 < dirs.size()) ? dirs[i + 1] : dirs[0] + 2.f * PI_F;
        if (a1 - a0 > bestGap) { bestGap = a1 - a0; bestAng = 0.5f * (a0 + a1); }
    }
    float dist = maxHW + 2.6f;
    float px = nd.x + std::sin(bestAng) * dist, pz = nd.z + std::cos(bestAng) * dist;
    float py = M.height(px, pz);

    MeshBuilder b;
    Xform postT({px, py, pz}, 0.f);
    // Vertical chamfered post + collar base + finial cap
    addCylinder(b, postT, 0.f, 0.f, -0.8f, 0.35f, 0.16f, 0.13f, 8);
    addCylinder(b, postT, 0.f, 0.f, 0.35f, 3.15f, 0.085f, 0.075f, 8);
    addPyramid(b, postT, 0.11f, 0.11f, 3.15f, 0.18f);
    // One directional finger-blade arm per outgoing road, stacked neatly down from top
    for (size_t i = 0; i < dirs.size() && i < 4; ++i) {
        float armY = 2.88f - float(i) * 0.28f;
        Xform armT({px, py, pz}, dirs[i]);
        addBox(b, armT, -0.025f, armY - 0.09f, 0.06f, 0.025f, armY + 0.09f, 1.05f, true);
        // Pointed arrow tip at end of blade
        Vector3 tip = armT.pt(0.f, armY, 1.24f);
        Vector3 l0 = armT.pt(-0.025f, armY - 0.09f, 1.05f), l1 = armT.pt(-0.025f, armY + 0.09f, 1.05f);
        Vector3 r0 = armT.pt( 0.025f, armY - 0.09f, 1.05f), r1 = armT.pt( 0.025f, armY + 0.09f, 1.05f);
        addTri(b, l0, l1, tip, armT.dir(-1, 0, 0), {0, 0}, {0, 0.18f}, {0.19f, 0.09f});
        addTri(b, r1, r0, tip, armT.dir( 1, 0, 0), {0, 0}, {0, 0.18f}, {0.19f, 0.09f});
    }
    return b.build();
}

}  // namespace

// Called from Renderer::updateStructures() to stream untextured settlements, landmarks & signposts
// ------------------------------------------------------------------ skyline anchors & road furniture
// A coastal lighthouse on the most prominent headland, the summit observatory with its radio mast
// inside the hero climb's turnaround loop, timing gantries over the road at every segment's start
// and finish, and a numbered sign at every hairpin of the hero climb.
struct Lighthouse { bool ok = false; float x = 0, z = 0, y = 0; };
Lighthouse findLighthouse(const wmap::Map& M) {
    Lighthouse L;
    if (!M.hasOcean) return L;
    float best = -1e9f;
    for (int k = 4; k < M.n - 4; k += 4)
        for (int i = 4; i < M.n - 4; i += 4) {
            size_t c = size_t(k) * M.n + i;
            if (M.ocean[c]) continue;
            float x = M.x0 + i * M.cell, z = M.z0 + k * M.cell;
            float cd = M.coastDistance(x, z);
            if (cd > 70.f || cd < 12.f) continue;
            float h = M.h[c];
            if (h < 12.f) continue;
            // out on a limb: sea on many sides
            int sea = 0;
            for (int a = 0; a < 12; ++a) sea += M.isOcean(x + std::cos(a * 0.5236f) * 260.f, z + std::sin(a * 0.5236f) * 260.f);
            float town = 1e9f;
            for (const auto& t : M.towns) town = std::min(town, std::hypot(t.x - x, t.z - z));
            float px, pz, py;
            float road = M.roadNearest(x, z, px, pz, py);
            if (road < 14.f) continue;
            float sc = h * 0.6f + sea * 18.f + std::min(town, 1500.f) * 0.02f;
            if (sc > best) { best = sc; L = {true, x, z, M.height(x, z)}; }
        }
    return L;
}
Mesh buildLighthouse(float x, float y, float z, Mesh* lantern) {
    MeshBuilder b, l;
    Xform T({x, y, z}, 0.f);
    addCylinder(b, T, 0, 0, -3.f, 1.2f, 5.2f, 5.0f, 16);          // the rock plinth
    addCylinder(b, T, 0, 0, 1.2f, 24.f, 3.6f, 2.6f, 16);           // the tower
    addCylinder(b, T, 0, 0, 24.f, 24.6f, 3.6f, 3.6f, 16);          // the gallery
    addCylinder(l, T, 0, 0, 24.6f, 27.6f, 1.9f, 1.9f, 12);         // the lantern room
    addCylinder(l, T, 0, 0, 27.6f, 29.4f, 2.1f, 0.2f, 12);         // its cap
    // a keeper's cottage
    addBox(b, T, 5.f, -1.f, -3.f, 12.f, 3.4f, 3.f);
    if (lantern) *lantern = l.build();
    return b.build();
}
Mesh buildObservatory(float x, float y, float z, Mesh* dome) {
    MeshBuilder b, d;
    Xform T({x, y, z}, 0.f);
    addCylinder(b, T, 0, 0, -2.f, 7.f, 8.f, 8.f, 20);              // the drum
    // the dome (a stepped hemisphere)
    for (int q = 0; q < 6; ++q) {
        float a0 = q * 3.14159265f / 12.f, a1 = (q + 1) * 3.14159265f / 12.f;
        addCylinder(d, T, 0, 0, 7.f + 8.2f * std::sin(a0), 7.f + 8.2f * std::sin(a1), 8.2f * std::cos(a0), 8.2f * std::cos(a1), 20, q == 5);
    }
    // the refuge alongside and the radio mast behind
    addBox(b, T, 10.f, -2.f, -5.f, 22.f, 4.2f, 5.f);
    addGableRoof(b, d, T, 6.f, 5.f, 4.2f, 2.2f, 0.5f);
    Xform Mx({x - 14.f, y, z + 10.f}, 0.f);
    addCylinder(b, Mx, 0, 0, -1.f, 42.f, 0.55f, 0.18f, 6);
    for (float hh = 8.f; hh < 40.f; hh += 8.f) addBox(b, Mx, -1.6f, hh, -0.08f, 1.6f, hh + 0.2f, 0.08f);
    if (dome) *dome = d.build();
    return b.build();
}
// a timing gantry across the road at road point j of road r
Mesh buildGantry(const wmap::Map& M, int r, int j) {
    MeshBuilder b;
    const auto& P = M.roads[r].pts;
    const int n = int(P.size());
    j = std::clamp(j, 0, n - 1);
    const auto& a = P[std::max(0, j - 2)];
    const auto& c = P[std::min(n - 1, j + 2)];
    float yaw = std::atan2(c.x - a.x, c.z - a.z);
    const float hw = wmap::roadHalfWidth(M.roads[r].cls) + 1.2f;
    Xform T({P[j].x, P[j].y, P[j].z}, yaw);
    addBox(b, T, -hw - 0.3f, -0.6f, -0.3f, -hw + 0.3f, 6.2f, 0.3f);
    addBox(b, T, hw - 0.3f, -0.6f, -0.3f, hw + 0.3f, 6.2f, 0.3f);
    addBox(b, T, -hw - 0.4f, 5.2f, -0.45f, hw + 0.4f, 6.6f, 0.45f, true);   // the banner beam
    return b.build();
}
Mesh buildHairpinSign(const wmap::Map& M, float x, float y, float z) {
    MeshBuilder b;
    // on the outside of the bend, off the verge
    float px, pz, py;
    M.roadNearest(x, z, px, pz, py);
    float dx = x - px, dz = z - pz, dl = std::hypot(dx, dz);
    float ox = dl > 0.5f ? dx / dl : 1.f, oz = dl > 0.5f ? dz / dl : 0.f;
    float sx = px + ox * (3.4f + 1.8f), sz = pz + oz * (3.4f + 1.8f);
    float yaw = std::atan2(-ox, -oz);
    Xform T({sx, M.height(sx, sz), sz}, yaw);
    addBox(b, T, -0.06f, -0.5f, -0.06f, 0.06f, 2.3f, 0.06f);
    addBox(b, T, -0.55f, 1.6f, -0.04f, 0.55f, 2.4f, 0.04f, true);
    return b.build();
}

void Renderer::updateSettlements(const wmap::Map* M) {
    if (!M) return;
    const Vector3 c = cam_.position;
    int builds = 0;
    auto stream = [&](int kind, int idx, Vector3 ctr, float rad, float maxD, auto make) {
        float d = Vector3Distance(ctr, c) - rad;
        auto key = std::make_pair(kind, idx);
        auto it = structs_.find(key);
        if (d > maxD * viewScale_) {
            if (it != structs_.end()) {
                if (it->second.mesh.vaoId) UnloadMesh(it->second.mesh);
                structs_.erase(it);
            }
            return;
        }
        if (it == structs_.end() && builds < 3) {
            Structure st;
            st.mesh = make();
            st.center = ctr;
            st.radius = rad;
            structs_[key] = st;
            ++builds;
        }
    };

    // 1. Towns & Villages (kinds 10 = walls, 11 = roofs, 13 = trim)
    for (size_t i = 0; i < M->towns.size(); ++i) {
        const auto& T = M->towns[i];
        Vector3 ctr{T.x, T.y, T.z};
        float rad = T.rank >= 2 ? 175.f : 115.f;
        float d = Vector3Distance(ctr, c) - rad;
        auto kw = std::make_pair(10, int(i)), kr = std::make_pair(11, int(i)), kt = std::make_pair(13, int(i));
        if (d > 2400.f * viewScale_) {
            for (auto k : {kw, kr, kt}) {
                auto it = structs_.find(k);
                if (it != structs_.end()) { if (it->second.mesh.vaoId) UnloadMesh(it->second.mesh); structs_.erase(it); }
            }
            continue;
        }
        if (structs_.find(kw) == structs_.end() && builds < 2) {
            const int style = settlementStyle(*M, T.x, T.z);
            const uint32_t sseed = M->params.seed + uint32_t(i) * 97u;
            auto sm = buildSettlement(*M, T.x, T.z, T.rank >= 2 ? 2 : 1, sseed, style);
            structs_[kw] = {sm.walls, ctr, rad, styleWall(style, sseed)};
            structs_[kr] = {sm.roofs, ctr, rad, styleRoof(style, sseed)};
            structs_[kt] = {sm.trim, ctr, rad};
            ++builds;
        }
    }

    // 2. POIs: Hamlets (settlements), Landmarks, Viewpoints, Passes
    for (size_t i = 0; i < M->pois.size(); ++i) {
        const auto& P = M->pois[i];
        if (P.type == wmap::NodeCrossing) continue;
        Vector3 ctr{P.x, P.y, P.z};
        int pid = 10000 + int(i);
        if (P.type == wmap::NodeHamlet) {
            float rad = 75.f;
            float d = Vector3Distance(ctr, c) - rad;
            auto kw = std::make_pair(10, pid), kr = std::make_pair(11, pid), kt = std::make_pair(13, pid);
            if (d > 1800.f * viewScale_) {
                for (auto k : {kw, kr, kt}) {
                    auto it = structs_.find(k);
                    if (it != structs_.end()) { if (it->second.mesh.vaoId) UnloadMesh(it->second.mesh); structs_.erase(it); }
                }
                continue;
            }
            if (structs_.find(kw) == structs_.end() && builds < 2) {
                const int style = settlementStyle(*M, P.x, P.z);
                const uint32_t sseed = M->params.seed + uint32_t(i) * 193u;
                auto sm = buildSettlement(*M, P.x, P.z, 0, sseed, style);
                structs_[kw] = {sm.walls, ctr, rad, styleWall(style, sseed)};
                structs_[kr] = {sm.roofs, ctr, rad, styleRoof(style, sseed)};
                structs_[kt] = {sm.trim, ctr, rad};
                ++builds;
            }
        } else {
            float rad = 28.f;
            float d = Vector3Distance(ctr, c) - rad;
            auto ks = std::make_pair(12, pid), kt = std::make_pair(13, pid);
            if (d > 1800.f * viewScale_) {
                for (auto k : {ks, kt}) {
                    auto it = structs_.find(k);
                    if (it != structs_.end()) { if (it->second.mesh.vaoId) UnloadMesh(it->second.mesh); structs_.erase(it); }
                }
                continue;
            }
            if (structs_.find(ks) == structs_.end() && builds < 3) {
                auto pm = buildPoiStructure(*M, P, M->params.seed + uint32_t(i) * 271u);
                structs_[ks] = {pm.stone, ctr, rad};
                structs_[kt] = {pm.trim, ctr, rad};
                ++builds;
            }
        }
    }

    // 2b. Skyline anchors, seen from far off (kinds 14 = white masonry, 15 = red / dark accents)
    {
        static const wmap::Map* lhFor = nullptr;
        static Lighthouse lh;
        if (lhFor != M) { lh = findLighthouse(*M); lhFor = M; }
        if (lh.ok) {
            Vector3 ctr{lh.x, lh.y, lh.z};
            auto k1 = std::make_pair(14, 1), k2 = std::make_pair(15, 1);
            float d = Vector3Distance(ctr, c);
            if (d > 7000.f * viewScale_) {
                for (auto k : {k1, k2}) { auto it = structs_.find(k); if (it != structs_.end()) { if (it->second.mesh.vaoId) UnloadMesh(it->second.mesh); structs_.erase(it); } }
            } else if (structs_.find(k1) == structs_.end()) {
                Mesh lantern{};
                Mesh tower = buildLighthouse(lh.x, lh.y, lh.z, &lantern);
                structs_[k1] = {tower, ctr, 30.f, Color{246, 246, 242, 255}};
                structs_[k2] = {lantern, ctr, 30.f, Color{196, 48, 40, 255}};
            }
        }
        if (M->hasHero) {
            Vector3 ctr{M->heroX, M->height(M->heroX, M->heroZ), M->heroZ};
            auto k1 = std::make_pair(14, 2), k2 = std::make_pair(15, 2);
            float d = Vector3Distance(ctr, c);
            if (d > 9000.f * viewScale_) {
                for (auto k : {k1, k2}) { auto it = structs_.find(k); if (it != structs_.end()) { if (it->second.mesh.vaoId) UnloadMesh(it->second.mesh); structs_.erase(it); } }
            } else if (structs_.find(k1) == structs_.end()) {
                Mesh dome{};
                Mesh obs = buildObservatory(ctr.x, ctr.y, ctr.z, &dome);
                structs_[k1] = {obs, ctr, 45.f, Color{232, 232, 228, 255}};
                structs_[k2] = {dome, ctr, 45.f, Color{196, 204, 214, 255}};
            }
        }
    }
    // 2c. Segment gantries (start and finish) and the hero climb's hairpin signs (kind 16)
    for (size_t g = 0; g < M->segments.size(); ++g) {
        const auto& S = M->segments[g];
        if (S.roads.empty() || S.kind == wmap::SegLap) continue;
        Color tc = S.kind == wmap::SegKom ? Color{226, 62, 52, 255} : S.kind == wmap::SegSprint ? Color{20, 184, 212, 255} : S.kind == wmap::SegGravel ? Color{222, 160, 60, 255} : Color{150, 116, 92, 255};
        const int rs = S.roads.front(), re = S.roads.back();
        stream(16, 40000 + int(g) * 2, {S.sx, S.sy, S.sz}, 10.f, 1400.f, [&] { return buildGantry(*M, rs, S.startPt); });
        stream(16, 40001 + int(g) * 2, {S.ex, S.ey, S.ez}, 10.f, 1400.f, [&] { return buildGantry(*M, re, S.endPt); });
        for (int q : {40000 + int(g) * 2, 40001 + int(g) * 2}) { auto it = structs_.find({16, q}); if (it != structs_.end()) it->second.tint = tc; }
        for (size_t h = 0; h < S.hairpins.size(); ++h) {
            const auto& hp = S.hairpins[h];
            stream(16, 50000 + int(g) * 100 + int(h), {hp.x, hp.y, hp.z}, 4.f, 700.f, [&] { return buildHairpinSign(*M, hp.x, hp.y, hp.z); });
            auto it = structs_.find({16, 50000 + int(g) * 100 + int(h)});
            if (it != structs_.end()) it->second.tint = Color{244, 214, 60, 255};
        }
    }

    // 3. Junction fingerpost signposts (within 600 m)
    for (size_t i = 0; i < M->nodes.size(); ++i) {
        const auto& nd = M->nodes[i];
        if (nd.roads.size() < 3) continue;
        stream(13, 30000 + int(i), {nd.x, nd.y, nd.z}, 8.f, 650.f, [&] { return buildJunctionSignpost(*M, int(i)); });
    }
}
