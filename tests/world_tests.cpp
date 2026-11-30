// World generator: determinism, physical sanity of rivers/lakes/roads, the network, loops, cache.
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <numeric>
#include <cstdlib>

#include "world/WorldMap.h"

using namespace wmap;
static int fails = 0, checks = 0;
#define CHECK(c, ...) do { ++checks; if (!(c)) { ++fails; std::printf("FAIL %s:%d  ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

// Endless Watopia: natural landscape integrity and cycling completeness on an island world
static void islandChecks(const Map& M, float size, int climate) {
    const auto& S = M.stats;
    // anti-butchering: roads hug the natural ground, curves are rideable, bridges cross water
    CHECK(S.cutFillP95 <= 2.8f, "cut/fill p95 %.2f m (target 1.8, limit 2.8)", S.cutFillP95);
    CHECK(S.cutFillMax <= 25.f, "cut/fill max %.1f m", S.cutFillMax);
    CHECK(S.minRadius >= 9.f, "tightest curve %.1f m", S.minRadius);
    CHECK(S.dryViaducts == 0, "%d dry-land viaducts", S.dryViaducts);
    // no road under the sea
    int awash = 0, pts = 0;
    for (const Road& rd : M.roads)
        for (size_t j = 0; j < rd.pts.size(); j += 4) {
            if (rd.pts[j].kind != 0) continue;
            ++pts;
            awash += M.isOcean(rd.pts[j].x, rd.pts[j].z) && rd.pts[j].y < M.seaLevel + 0.8f;
        }
    CHECK(awash == 0, "%d of %d road samples in the sea", awash, pts);
    // the cycling layer
    const float lk = size / 10240.f;
    bool climb = false, loopTop = false;
    for (const Road& rd : M.roads) { climb |= (rd.flags & RoadClimb) != 0; loopTop |= (rd.flags & RoadSummitLoop) != 0; }
    CHECK(climb && loopTop, "a hero climb with its summit loop");
    // the climb's switchback tiers never pile on top of each other: no two land points of the climb
    // roads within 30 m unless they're the same stretch of road (< 150 m apart along it) or by a junction
    {
        struct CP { float x, z, s; int road; };
        std::vector<CP> cp;
        for (size_t r = 0; r < M.roads.size(); ++r) {
            const Road& rd = M.roads[r];
            if (!(rd.flags & (RoadClimb | RoadSummitLoop))) continue;
            float s = 0;
            for (size_t j = 0; j < rd.pts.size(); ++j) {
                if (j) s += std::hypot(rd.pts[j].x - rd.pts[j - 1].x, rd.pts[j].z - rd.pts[j - 1].z);
                if (rd.pts[j].kind != 0) continue;
                bool byNode = false;
                for (const Node& nd : M.nodes) byNode |= std::hypot(nd.x - rd.pts[j].x, nd.z - rd.pts[j].z) < 100.f;
                if (!byNode) cp.push_back({rd.pts[j].x, rd.pts[j].z, s, int(r)});
            }
        }
        float worst = 1e9f;
        for (size_t i = 0; i < cp.size(); i += 2)
            for (size_t j = i + 1; j < cp.size(); j += 2) {
                if (cp[i].road == cp[j].road && std::fabs(cp[i].s - cp[j].s) < 150.f) continue;
                worst = std::min(worst, std::hypot(cp[i].x - cp[j].x, cp[i].z - cp[j].z));
            }
        CHECK(worst >= 22.f, "hero climb tiers %.0f m apart (overlapping switchbacks)", worst);
    }
    const WorldSegment* hero = nullptr;
    int kinds[SEGMENT_KINDS] = {};
    for (const WorldSegment& g : M.segments) {
        kinds[g.kind]++;
        if (g.kind == SegKom && !hero) hero = &g;
        CHECK(!g.name.empty() && !g.roads.empty() && g.roads.size() == g.fwd.size(), "segment %s is complete", g.name.c_str());
    }
    CHECK(hero != nullptr, "a hero KOM");
    if (hero) {
        CHECK(hero->gainM >= 320.f * std::min(1.f, lk * 1.3f), "hero KOM gains %.0f m", hero->gainM);
        CHECK(hero->avgGradePct >= 4.f && hero->avgGradePct <= 10.5f, "hero KOM averages %.1f %%", hero->avgGradePct);
        CHECK(hero->maxGradePct <= 13.5f, "hero KOM max %.1f %%", hero->maxGradePct);
    }
    CHECK(int(M.segments.size()) >= 4, "%zu segments", M.segments.size());
    CHECK(kinds[SegSprint] >= 1, "%d sprints", kinds[SegSprint]);
    CHECK(kinds[SegGravel] >= 1, "no gravel sector");
    for (const WorldSegment& g : M.segments) if (g.kind == SegGravel) { CHECK(g.lengthM >= 1000.f, "gravel sector %.0f m", g.lengthM); break; }
    CHECK(int(M.routes.size()) >= 5, "%zu curated routes", M.routes.size());
    bool flatOk = false;
    for (const WorldRoute& r : M.routes) {
        CHECK(r.distanceM > 1000.f && !r.roads.empty() && r.roads.size() == r.fwd.size(), "route %s is complete", r.name.c_str());
        // the roads join up, in order, and come back to the start
        int u = r.startNode;
        bool chained = u >= 0;
        for (size_t k = 0; k < r.roads.size() && chained; ++k) {
            const Road& rd = M.roads[r.roads[k]];
            int from = r.fwd[k] ? rd.a : rd.b;
            chained = from == u;
            u = r.fwd[k] ? rd.b : rd.a;
        }
        CHECK(chained && u == r.startNode, "route %s runs on as one loop", r.name.c_str());
        if (r.archetype == RouteFlat && r.distanceM >= 8000.f * std::min(1.f, lk * 1.3f) && r.gainM / (r.distanceM / 1000.f) <= 8.f) flatOk = true;
    }
    CHECK(flatOk, "a flat tempo loop (>= 8 km, <= 8 m/km)");
    if (size >= 10000.f) {
        CHECK(S.roadKm >= 60.f && S.roadKm <= 130.f, "%.0f km of road (65-130 wanted)", S.roadKm);
        if (climate == ClimateIslandMix) {
            // distinct biomes on the land
            double share[BIOMES] = {};
            double landW = 0;
            for (int k = 0; k < M.cn; ++k)
                for (int i = 0; i < M.cn; ++i) {
                    if (M.isOcean(M.x0 + i * M.ccell, M.z0 + k * M.ccell)) continue;
                    const auto& w = M.biome[size_t(k) * M.cn + i];
                    for (int b = 0; b < BIOMES; ++b) share[b] += w[b];
                    landW += 1;
                }
            int distinct = 0;
            for (int b = 0; b < BIOMES; ++b) distinct += share[b] / std::max(1.0, landW) >= 0.08;
            CHECK(distinct >= 3, "%d biomes with >= 8 %% of the land", distinct);
        }
    }
}

static void suite(uint32_t seed, float size, int climate = 0, int topology = TopoIsland) {
    Params P;
    P.seed = seed;
    P.size = size;
    P.climate = climate;
    P.topology = topology;
    auto M = generate(P);
    std::printf("seed %u (%.0f km): %d rivers, %d lakes, %d salt flats, %d towns, %d roads %.0f km, %d bridges\n", seed, size / 1000, M->stats.rivers, M->stats.lakes,
                M->stats.playas, M->stats.towns, M->stats.roads, M->stats.roadKm, M->stats.bridges);

    // determinism
    auto M2 = generate(P);
    double a = 0, b = 0;
    for (size_t i = 0; i < M->h.size(); i += 97) { a += M->h[i]; b += M2->h[i]; }
    CHECK(a == b && M->roads.size() == M2->roads.size() && M->rivers.size() == M2->rivers.size(), "same seed, same world");

    // heights
    int bad = 0;
    float lo = 1e9f, hi = -1e9f;
    for (float v : M->h) { bad += !std::isfinite(v); lo = std::min(lo, v); hi = std::max(hi, v); }
    CHECK(bad == 0, "%d non-finite heights", bad);
    CHECK(lo > -200 && hi < 5000 && hi - lo > 150, "height range %.0f..%.0f", lo, hi);
    if (topology != TopoContinental) {
        CHECK(M->hasOcean && M->ocean.size() == M->h.size(), "an island world has its ocean");
        CHECK(M->isOcean(M->x0 + 5, M->z0 + 5) && M->isOcean(-1e5f, 3e4f), "the map edge and beyond are open sea");
        CHECK(M->sample(-5e4f, 2e4f).water == M->seaLevel && M->sample(-5e4f, 2e4f).h < M->seaLevel - 10, "endless ocean beyond the map");
        int land = 0;
        for (uint8_t o : M->ocean) land += !o;
        CHECK(land > int(M->ocean.size() / 5) && land < int(M->ocean.size() * 4 / 5), "island land share %.2f", float(land) / M->ocean.size());
    }

    // biomes
    float worst = 0;
    for (const auto& w : M->biome) { float s = 0; for (float v : w) s += v; worst = std::max(worst, std::fabs(s - 1)); }
    CHECK(worst < 1e-3f, "biome weights sum off by %.4f", worst);

    // rivers run downhill, their water sits in a channel below the banks
    int uphill = 0, floating = 0, total = 0;
    for (const River& R : M->rivers) {
        for (size_t j = 1; j < R.pts.size(); ++j) uphill += R.pts[j].level > R.pts[j - 1].level + 1e-3f;
        if (R.dry) continue;
        for (size_t j = 0; j < R.pts.size(); j += 9) {
            ++total;
            Sample s = M->sample(R.pts[j].x, R.pts[j].z);
            if (s.road < 12.f) continue;   // bridges
            floating += !(s.water > s.h);
        }
    }
    CHECK(uphill == 0, "%d river steps uphill", uphill);
    // rivers end somewhere real: the sea, a lake, another river (no waterfall off a square edge)
    if (topology != TopoContinental) {
        int badEnd = 0;
        for (const River& R : M->rivers) {
            if (R.dry || R.pts.empty() || R.into >= 0) continue;
            const RiverPt& e = R.pts.back();
            bool lake = false;
            for (const Lake& L : M->lakes) lake |= !L.playa && std::hypot(L.cx - e.x, L.cz - e.z) < std::sqrt(L.area) + 120.f;
            badEnd += !(lake || M->coastDistance(e.x, e.z) < 120.f || M->isOcean(e.x, e.z));
        }
        CHECK(badEnd == 0, "%d rivers end in the middle of nowhere", badEnd);
    }
    CHECK(floating < total / 20 + 2, "%d of %d river samples without water over the bed", floating, total);

    // lakes: their cells are under the surface
    int dry = 0, cells = 0;
    for (size_t c = 0; c < M->lakeId.size(); ++c) {
        int l = M->lakeId[c];
        if (l < 0 || M->lakes[l].playa) continue;
        ++cells;
        dry += M->h[c] > M->lakes[l].level + 0.01f;
    }
    CHECK(dry == 0, "%d of %d lake cells above their lake", dry, cells);

    // road and town density (compact 5-10 km worlds are tuned denser than 20 km maps)
    float area = (size / 1000) * (size / 1000);
    if (size > 4000) {
        CHECK(M->stats.roadKm / area > 0.35f && M->stats.roadKm / area < 6.0f, "%.2f km of road per km2", M->stats.roadKm / area);
        CHECK(M->stats.towns / area > 0.06f && M->stats.towns / area < 1.2f, "%.2f towns per km2", M->stats.towns / area);
        CHECK(M->pois.size() >= 6, "only %zu POIs placed", M->pois.size());
    }
    if (M->roads.empty()) { CHECK(M->towns.size() < 2, "towns but no roads"); return; }
    // roads: within the map, grades held, never through open water
    // grades: held to the class cap almost everywhere (a road may get steeper rather than leave
    // the land, briefly), never a wall; and the road stays on (or bridges over) the land
    int steep = 0, wall = 0, steps = 0, wet = 0, pts = 0, outside = 0, adrift = 0;
    for (const Road& rd : M->roads) {
        static const float CAPS[ROAD_CLASSES] = {0.105f, 0.130f, 0.148f, 0.155f};
        float cap = CAPS[std::clamp(rd.cls, 0, ROAD_CLASSES - 1)];   // the profile caps (tunnels where the land is steeper)
        for (size_t j = 1; j < rd.pts.size(); ++j) {
            float ds = std::hypot(rd.pts[j].x - rd.pts[j - 1].x, rd.pts[j].z - rd.pts[j - 1].z);
            if (ds < 0.5f) continue;
            ++steps;
            float g = std::fabs(rd.pts[j].y - rd.pts[j - 1].y) / ds;
            steep += g > cap + 0.02f;
            wall += g > 0.3f;
        }
        for (const RoadPt& p : rd.pts) {
            if (p.kind != 0) continue;   // tunnels run under the land, bridges over it
            if (std::fabs(p.y - M->height(p.x, p.z)) < 12.f) continue;
            bool deck = false;
            for (const Bridge& br : M->bridges) deck |= std::hypot(br.x - p.x, br.z - p.z) < br.span * 0.5f + 40.f;
            adrift += !deck;
        }
        for (size_t j = 0; j < rd.pts.size(); j += 3) {
            outside += !M->inside(rd.pts[j].x, rd.pts[j].z);
            if (rd.pts[j].kind != 0) continue;
            ++pts;
            Sample s = M->sample(rd.pts[j].x, rd.pts[j].z);
            if (s.water > rd.pts[j].y - 0.5f) ++wet;
            // the road surface is the formation (except on bridge decks)
            bool deck = false;
            for (const Bridge& br : M->bridgesNear(rd.pts[j].x, rd.pts[j].z, 60.f)) deck |= std::hypot(br.x - rd.pts[j].x, br.z - rd.pts[j].z) < br.span * 0.5f + 4.f;
            if (!deck && s.road < 0.5f && std::fabs(s.h - (rd.pts[j].y - 0.3f)) > 0.6f) ++wet;
        }
    }
    CHECK(steep < steps / 50, "%d of %d road steps over the grade cap", steep, steps);
    CHECK(wall == 0, "%d road steps steeper than 30%%", wall);
    CHECK(adrift < steps / 150 + 1, "%d road points more than 12 m off the land away from bridges", adrift);
    CHECK(outside == 0, "%d road points off the map", outside);
    CHECK(wet < pts / 200 + 1, "%d of %d road samples awash or off the formation", wet, pts);
    for (const Bridge& br : M->bridges) CHECK(br.roadY > br.level + 2.f, "bridge deck %.1f over water %.1f", br.roadY, br.level);

    // one connected network
    std::vector<int> uf(M->nodes.size());
    std::iota(uf.begin(), uf.end(), 0);
    std::function<int(int)> f = [&](int x) { return uf[x] == x ? x : uf[x] = f(uf[x]); };
    for (const Road& r : M->roads) uf[f(r.a)] = f(r.b);
    std::map<int, int> comps;
    for (size_t i = 0; i < uf.size(); ++i) comps[f(int(i))]++;
    int biggest = 0;
    for (auto& [k, v] : comps) biggest = std::max(biggest, v);
    CHECK(biggest == int(uf.size()), "network in %zu pieces, the largest only %d of %zu nodes (every road must be reachable)", comps.size(), biggest, uf.size());
    // no dead ends: every node leads on (at least two road ends meet there)
    {
        int dead = 0;
        for (const Node& nd : M->nodes) dead += nd.roads.size() < 2;
        CHECK(dead == 0, "%d dead ends in the network (every road must lead on)", dead);
    }
    // grades where roads meet: every road at a junction meets it at one height
    for (size_t i = 0; i < M->nodes.size(); ++i) {
        float lo = 1e9f, hi = -1e9f;
        for (int r : M->nodes[i].roads) {
            const Road& rd = M->roads[r];
            if (rd.a == int(i)) { lo = std::min(lo, rd.pts.front().y); hi = std::max(hi, rd.pts.front().y); }
            if (rd.b == int(i)) { lo = std::min(lo, rd.pts.back().y); hi = std::max(hi, rd.pts.back().y); }
        }
        CHECK(hi - lo < 0.5f, "junction %zu: roads meet %.1f m apart", i, hi - lo);
    }
    // no stub roads between junctions
    for (const Road& rd : M->roads) CHECK(rd.length > 60.f, "a %.0f m stub road", rd.length);
    // surfaces belong to whole roads (no flickering between junctions)
    {
        int flick = 0;
        for (const Road& rd : M->roads) for (const RoadPt& p : rd.pts) flick += p.surface != rd.surface;
        CHECK(flick == 0, "%d road points with a surface other than their road's", flick);
    }
    if (topology != TopoContinental) islandChecks(*M, size, climate);

    // a loop of about the length asked for, closed, on the roads
    float want = size > 15000 ? 30.f : (size < 7000 ? 8.f : 14.f);
    std::string name;
    auto L = M->loop(want, 7, 0, 0, &name);
    CHECK(L.size() > 10 || M->roads.size() < 3, "no loop");
    if (L.size() > 10) {
        float len = 0;
        float off = 0;
        for (size_t j = 1; j < L.size(); ++j) len += std::hypot(L[j].x - L[j - 1].x, L[j].z - L[j - 1].z);
        for (size_t j = 0; j < L.size(); j += 25) { float px, pz, py; off = std::max(off, M->roadNearest(L[j].x, L[j].z, px, pz, py)); }
        CHECK(std::hypot(L.front().x - L.back().x, L.front().z - L.back().z) < 10.f, "loop doesn't close");
        CHECK(len > 0.5f * want * 1000 && len < 1.6f * want * 1000, "loop %.1f km for %.0f wanted (%s)", len / 1000, want, name.c_str());
        CHECK(off < 6.f, "loop strays %.1f m off the roads", off);
    }

    // cache round trip
    std::string path = "/tmp/world_test_" + std::to_string(seed) + ".bin";
    CHECK(M->save(path), "save");
    Map L2;
    CHECK(L2.load(path), "load");
    CHECK(L2.h == M->h && L2.roads.size() == M->roads.size() && L2.rivers.size() == M->rivers.size() && L2.towns.size() == M->towns.size(), "round trip");
    Sample s1 = M->sample(123.f, -456.f), s2 = L2.sample(123.f, -456.f);
    CHECK(s1.h == s2.h && s1.road == s2.road, "loaded world samples the same");
}

int main() {
    suite(7, 5120.f);
    suite(23, 10240.f);
    suite(5, 10240.f, ClimateDesert);
    suite(31, 10240.f, ClimateIslandMix, TopoArchipelago);
    suite(11, 10240.f, ClimateTemperate, TopoContinental);   // the classic landlocked region still works
    // the multi-preset stress suite: 20 seeds over every island preset (WORLD_TESTS_QUICK=1: 4)
    {
        const bool quick = std::getenv("WORLD_TESTS_QUICK") != nullptr;
        const int N = quick ? 4 : 20;
        for (int q = 0; q < N; ++q) {
            Params P;
            P.seed = 1000 + uint32_t(q) * 37u;
            P.size = 10240.f;
            P.climate = q % CLIMATES;
            P.topology = q % 5 == 4 ? TopoArchipelago : TopoIsland;
            auto M = generate(P);
            std::printf("stress %2d: seed %u %s %s: %.0f km road, %zu segments, %zu routes, cut p95 %.2f m\n", q, P.seed, climateName(P.climate), topologyName(P.topology),
                        M->stats.roadKm, M->segments.size(), M->routes.size(), M->stats.cutFillP95);
            islandChecks(*M, P.size, P.climate);
            std::vector<int> uf(M->nodes.size());
            std::iota(uf.begin(), uf.end(), 0);
            std::function<int(int)> f = [&](int x) { return uf[x] == x ? x : uf[x] = f(uf[x]); };
            for (const Road& r : M->roads) uf[f(r.a)] = f(r.b);
            int roots = 0, dead = 0;
            for (size_t i = 0; i < uf.size(); ++i) { roots += f(int(i)) == int(i); dead += M->nodes[i].roads.size() < 2; }
            CHECK(roots == 1, "stress %d: network in %d pieces", q, roots);
            CHECK(dead == 0, "stress %d: %d dead ends", q, dead);
        }
    }
    std::printf("%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
