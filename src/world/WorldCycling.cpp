// The cycling layer baked into every seed (Endless Watopia, phase 3): permanent timed
// segments - the hero KOM with its numbered hairpins, the island's other categorised climbs,
// flat sprints, gravel and cobble sectors, a crit lap - and six curated routes from the harbour
// hub (flat tempo, crit, rolling classic, gravel explorer, hero summit, grand fondo).
// Pure functions of the finished network: the same seed always gets the same segments and
// routes, so times on them can be compared ride to ride.
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <queue>
#include <set>

#include "world/WorldInternal.h"
#include "world/WorldMap.h"

namespace wmap {
using namespace detail;

namespace {

struct Step { int road; bool fwd; };

// a walk over the network as one polyline: distance, height, position, surface, owning step
struct Walk {
    std::vector<float> d, y, x, z;
    std::vector<uint8_t> surf;
    std::vector<int> step, pt;   // which step / which road point each sample is
};

Walk walkOf(const Map& M, const std::vector<Step>& steps) {
    Walk w;
    for (size_t s = 0; s < steps.size(); ++s) {
        const Road& rd = M.roads[steps[s].road];
        const int N = int(rd.pts.size());
        for (int q = 0; q < N; ++q) {
            int j = steps[s].fwd ? q : N - 1 - q;
            if (!w.d.empty() && q == 0) continue;   // the shared node
            const RoadPt& p = rd.pts[j];
            float d = w.d.empty() ? 0.f : w.d.back() + std::hypot(p.x - w.x.back(), p.z - w.z.back());
            w.d.push_back(d); w.y.push_back(p.y); w.x.push_back(p.x); w.z.push_back(p.z);
            w.surf.push_back(p.surface);
            w.step.push_back(int(s)); w.pt.push_back(j);
        }
    }
    return w;
}

float maxGradeIn(const Walk& w, size_t i0, size_t i1, float win = 50.f) {
    float mg = 0;
    size_t q = i0;
    for (size_t i = i0; i < i1; ++i) {
        while (q < i1 && w.d[q] - w.d[i] < win) ++q;
        if (q >= i1 + 1 || w.d[q] - w.d[i] < win * 0.6f) break;
        mg = std::max(mg, (w.y[q] - w.y[i]) / (w.d[q] - w.d[i]));
    }
    return mg;
}

const char* categoryOf(float score) {
    if (score >= 80000) return "HC";
    if (score >= 64000) return "Cat 1";
    if (score >= 32000) return "Cat 2";
    if (score >= 16000) return "Cat 3";
    if (score >= 8000) return "Cat 4";
    return "";
}

uint32_t idOf(uint32_t seed, int kind, const std::vector<int>& roads) {
    uint32_t h = hashu(seed * 2654435761u + uint32_t(kind) * 97u);
    for (int r : roads) h = hashu(h ^ (uint32_t(r) * 0x9E3779B1u));
    return h;
}

}  // namespace

void buildCycling(Map& M) {
    M.segments.clear();
    M.routes.clear();
    if (M.roads.empty() || M.nodes.empty()) return;
    const uint32_t seed = M.params.seed;
    auto other = [&](int r, int u) { return M.roads[r].a == u ? M.roads[r].b : M.roads[r].a; };
    auto stepFrom = [&](int r, int u) { return Step{r, M.roads[r].a == u}; };
    auto nearestPlace = [&](float x, float z, float maxD = 1e9f) -> std::string {
        std::string best;
        float bd = maxD;
        for (const Town& t : M.towns) { float d = std::hypot(t.x - x, t.z - z); if (d < bd) { bd = d; best = t.name; } }
        for (const Poi& p : M.pois) {
            if (p.type == NodeSummit) continue;
            float d = std::hypot(p.x - x, p.z - z) * 1.3f;
            if (d < bd) { bd = d; best = p.name; }
        }
        return best;
    };

    // ------------------------------------------------------------ per-road facts
    struct RoadInfo { float gainF = 0, gainB = 0, p95 = 0, maxG = 0; bool paved = true; };
    std::vector<RoadInfo> info(M.roads.size());
    for (size_t r = 0; r < M.roads.size(); ++r) {
        Walk w = walkOf(M, {{int(r), true}});
        RoadInfo& I = info[r];
        std::vector<float> gs;
        size_t q = 0;
        for (size_t i = 0; i < w.d.size(); ++i) {
            if (i) { float dy = w.y[i] - w.y[i - 1]; (dy > 0 ? I.gainF : I.gainB) += std::fabs(dy); }
            while (q < w.d.size() && w.d[q] - w.d[i] < 50.f) ++q;
            if (q < w.d.size()) gs.push_back(std::fabs(w.y[q] - w.y[i]) / (w.d[q] - w.d[i]));
        }
        if (gs.empty() && w.d.size() > 1) gs.push_back(std::fabs(w.y.back() - w.y.front()) / std::max(1.f, w.d.back()));
        std::sort(gs.begin(), gs.end());
        I.p95 = gs.empty() ? 0.f : gs[gs.size() * 95 / 100];
        I.maxG = gs.empty() ? 0.f : gs.back();
        I.paved = M.roads[r].surface == SurfAsphalt || M.roads[r].surface == SurfCobble;
    }

    // ------------------------------------------------------------ segments
    std::set<int> heroRoads;
    // the hero KOM: the climb roads from the foot to the summit loop
    {
        // (the climb was laid foot first, so its first piece starts at the foot)
        int foot = -1;
        for (size_t r = 0; r < M.roads.size() && foot < 0; ++r)
            if (M.roads[r].flags & RoadClimb) foot = M.roads[r].a;
        if (foot >= 0) {
            std::vector<Step> steps;
            std::set<int> used;
            int u = foot;
            for (int guard = 0; guard < 200; ++guard) {
                bool atTop = false;
                for (int r : M.nodes[u].roads) atTop |= (M.roads[r].flags & RoadSummitLoop) != 0;
                if (atTop) break;
                int next = -1;
                for (int r : M.nodes[u].roads)
                    if ((M.roads[r].flags & RoadClimb) && !used.count(r)) { next = r; break; }
                if (next < 0) break;
                used.insert(next);
                steps.push_back(stepFrom(next, u));
                u = other(next, u);
            }
            if (!steps.empty()) {
                Walk w = walkOf(M, steps);
                WorldSegment g;
                g.kind = SegKom;
                for (const Step& s : steps) { g.roads.push_back(s.road); g.fwd.push_back(s.fwd); heroRoads.insert(s.road); }
                g.startPt = w.pt.front(); g.endPt = w.pt.back();
                g.lengthM = w.d.back();
                g.gainM = w.y.back() - w.y.front();
                g.avgGradePct = g.lengthM > 1 ? g.gainM / g.lengthM * 100.f : 0.f;
                g.maxGradePct = maxGradeIn(w, 0, w.d.size() - 1) * 100.f;
                g.sx = w.x.front(); g.sz = w.z.front(); g.sy = w.y.front();
                g.ex = w.x.back(); g.ez = w.z.back(); g.ey = w.y.back();
                const char* cat = categoryOf(g.lengthM * g.avgGradePct);
                g.category = *cat ? cat : "Cat 4";
                std::string summit = "Summit";
                for (const Poi& p : M.pois) if (p.type == NodeSummit) summit = p.name;
                g.name = summit + " KOM";
                // hairpins: where the heading turns more than 110 degrees within ~30 m
                std::vector<float> turn(w.d.size(), 0.f);
                for (size_t i = 0; i < w.d.size(); ++i) {
                    size_t a = i, b = i;
                    while (a > 0 && w.d[i] - w.d[a] < 15.f) --a;
                    while (b + 1 < w.d.size() && w.d[b] - w.d[i] < 15.f) ++b;
                    if (a == i || b == i) continue;
                    size_t a2 = a > 0 ? a - 1 : a, b2 = std::min(w.d.size() - 1, b + 1);
                    float h0 = std::atan2(w.z[a] - w.z[a2], w.x[a] - w.x[a2]), h1 = std::atan2(w.z[b2] - w.z[b], w.x[b2] - w.x[b]);
                    turn[i] = std::fabs(std::remainder(h1 - h0, 2 * PI));
                }
                std::vector<size_t> apex;
                for (size_t i = 1; i + 1 < w.d.size(); ++i) {
                    if (turn[i] < 1.92f || turn[i] < turn[i - 1] || turn[i] < turn[i + 1]) continue;
                    if (!apex.empty() && w.d[i] - w.d[apex.back()] < 60.f) { if (turn[i] > turn[apex.back()]) apex.back() = i; continue; }
                    apex.push_back(i);
                }
                for (size_t k = 0; k < apex.size(); ++k) {
                    size_t i = apex[k], j = i;
                    while (j + 1 < w.d.size() && w.d[j] - w.d[i] < 200.f) ++j;
                    float ng = j > i ? (w.y[j] - w.y[i]) / std::max(1.f, w.d[j] - w.d[i]) * 100.f : 0.f;
                    g.hairpins.push_back({w.d[i], w.x[i], w.y[i], w.z[i], ng, int(apex.size() - k)});
                }
                g.id = idOf(seed, SegKom, g.roads);
                M.segments.push_back(g);
            }
        }
    }

    // corridors: maximal chains of roads through places where only two roads meet
    std::vector<std::vector<Step>> corridors;
    {
        std::vector<uint8_t> seen(M.roads.size(), 0);
        for (size_t r0 = 0; r0 < M.roads.size(); ++r0) {
            if (seen[r0]) continue;
            // walk back to a chain end
            int r = int(r0), u = M.roads[r].a;
            for (int guard = 0; guard < 400 && M.nodes[u].roads.size() == 2; ++guard) {
                int rn = M.nodes[u].roads[0] == r ? M.nodes[u].roads[1] : M.nodes[u].roads[0];
                if (rn == int(r0) || rn == r) break;
                r = rn;
                u = other(r, u);
            }
            // then forwards from u along r
            std::vector<Step> ch;
            int cu = u, cr = r;
            for (int guard = 0; guard < 400; ++guard) {
                if (seen[cr]) break;
                seen[cr] = 1;
                ch.push_back(stepFrom(cr, cu));
                cu = other(cr, cu);
                if (M.nodes[cu].roads.size() != 2) break;
                int rn = M.nodes[cu].roads[0] == cr ? M.nodes[cu].roads[1] : M.nodes[cu].roads[0];
                if (rn == cr) break;
                cr = rn;
            }
            if (!ch.empty()) corridors.push_back(ch);
        }
    }
    auto reversed = [&](std::vector<Step> v) {
        std::reverse(v.begin(), v.end());
        for (Step& s : v) s.fwd = !s.fwd;
        return v;
    };
    // a sub-walk [i0, i1] of a corridor as segment roads
    auto fillSpan = [&](WorldSegment& g, const std::vector<Step>& ch, const Walk& w, size_t i0, size_t i1) {
        int s0 = w.step[i0], s1 = w.step[i1];
        for (int s = s0; s <= s1; ++s) { g.roads.push_back(ch[s].road); g.fwd.push_back(ch[s].fwd); }
        g.startPt = w.pt[i0]; g.endPt = w.pt[i1];
        g.lengthM = w.d[i1] - w.d[i0];
        g.gainM = w.y[i1] - w.y[i0];
        g.avgGradePct = g.lengthM > 1 ? g.gainM / g.lengthM * 100.f : 0.f;
        g.maxGradePct = maxGradeIn(w, i0, i1) * 100.f;
        g.sx = w.x[i0]; g.sz = w.z[i0]; g.sy = w.y[i0];
        g.ex = w.x[i1]; g.ez = w.z[i1]; g.ey = w.y[i1];
    };

    // the island's other climbs (Cat 4 and up), best first, none sharing a road
    {
        std::vector<WorldSegment> cands;
        for (const auto& ch0 : corridors)
            for (int dir = 0; dir < 2; ++dir) {
                std::vector<Step> ch = dir ? reversed(ch0) : ch0;
                bool hero = false;
                for (const Step& s : ch) hero |= heroRoads.count(s.road) > 0 || (M.roads[s.road].flags & RoadSummitLoop);
                if (hero) continue;
                Walk w = walkOf(M, ch);
                if (w.d.size() < 4) continue;
                size_t start = 0, peak = 0;
                auto emit = [&](size_t a, size_t b) {
                    while (a < b && w.y[a + 1] <= w.y[a] + 0.05f) ++a;
                    if (b <= a) return;
                    float len = w.d[b] - w.d[a], gain = w.y[b] - w.y[a];
                    if (len < 500.f || gain < 35.f) return;
                    float avg = gain / len * 100.f;
                    if (avg < 3.f) return;
                    const char* cat = categoryOf(len * avg);
                    if (!*cat) return;
                    WorldSegment g;
                    g.kind = SegKom;
                    g.category = cat;
                    fillSpan(g, ch, w, a, b);
                    cands.push_back(g);
                };
                for (size_t i = 1; i < w.d.size(); ++i) {
                    float e = w.y[i];
                    if (e <= w.y[start] && peak == start) { start = peak = i; continue; }
                    if (e >= w.y[peak]) peak = i;
                    else {
                        float drop = w.y[peak] - e, gain = w.y[peak] - w.y[start];
                        if (drop > std::max(10.f, 0.25f * gain)) { emit(start, peak); start = peak = i; }
                    }
                    if (e < w.y[start]) start = peak = i;
                }
                emit(start, peak);
            }
        std::sort(cands.begin(), cands.end(), [](const WorldSegment& a, const WorldSegment& b) { return a.lengthM * a.avgGradePct > b.lengthM * b.avgGradePct; });
        std::set<int> usedR;
        int taken = 0;
        for (WorldSegment& g : cands) {
            if (taken >= 3) break;
            bool clash = false;
            for (int r : g.roads) clash |= usedR.count(r) > 0;
            if (clash) continue;
            for (int r : g.roads) usedR.insert(r);
            std::string place = nearestPlace(g.ex, g.ez, 1500.f);
            g.name = place.empty() ? "Island Climb" : place + " Climb";
            g.id = idOf(seed, SegKom, g.roads);
            M.segments.push_back(g);
            ++taken;
        }
    }

    // sprints: straight, flat 300-500 m on primary / coastal roads, clear of junctions
    {
        struct SC { float score; WorldSegment g; };
        std::vector<SC> cands;
        for (size_t r = 0; r < M.roads.size(); ++r) {
            const Road& rd = M.roads[r];
            if (!(rd.cls == RoadPrimary || (rd.flags & RoadCoastal) || rd.cls == RoadSecondary) || rd.surface != SurfAsphalt) continue;
            if (rd.flags & (RoadClimb | RoadSummitLoop)) continue;
            std::vector<Step> ch{{int(r), true}};
            Walk w = walkOf(M, ch);
            const size_t N = w.d.size();
            if (N < 100 || w.d.back() < 600.f) continue;
            float best = -1e9f;
            size_t bi = 0, bj = 0;
            for (size_t i = 0; i < N; i += 4) {
                if (w.d[i] < 150.f) continue;
                size_t j = i;
                while (j + 1 < N && w.d[j] - w.d[i] < 400.f) ++j;
                if (w.d[j] - w.d[i] < 300.f || w.d.back() - w.d[j] < 150.f) break;
                if (std::fabs(w.y[j] - w.y[i]) > 4.f || maxGradeIn(w, i, j) > 0.016f) continue;
                // downhill too: no 50 m stretch steeper than 1.6 % either way
                bool flat = true;
                for (size_t q = i; q + 10 <= j && flat; q += 2) flat = std::fabs(w.y[q + 10] - w.y[q]) / std::max(1.f, w.d[q + 10] - w.d[q]) <= 0.016f;
                if (!flat) continue;
                float maxK = 0;
                for (size_t q = i + 2; q + 2 <= j; ++q) {
                    float ax = w.x[q] - w.x[q - 2], az = w.z[q] - w.z[q - 2], bx = w.x[q + 2] - w.x[q], bz = w.z[q + 2] - w.z[q];
                    float la = std::hypot(ax, az), lb = std::hypot(bx, bz), lc = std::hypot(w.x[q + 2] - w.x[q - 2], w.z[q + 2] - w.z[q - 2]);
                    float cr = std::fabs(ax * bz - az * bx);
                    if (la > 0.5f && lb > 0.5f) maxK = std::max(maxK, 2.f * cr / std::max(1e-3f, la * lb * lc));
                }
                if (maxK > 0.008f) continue;
                float sc = -maxK * 100.f - std::fabs(w.y[j] - w.y[i]) + ((rd.flags & RoadCoastal) ? 2.f : 0.f);
                if (sc > best) { best = sc; bi = i; bj = j; }
            }
            if (best > -1e8f) {
                SC c;
                c.score = best;
                c.g.kind = SegSprint;
                c.g.category = "Sprint";
                fillSpan(c.g, ch, w, bi, bj);
                cands.push_back(c);
            }
        }
        std::sort(cands.begin(), cands.end(), [](const SC& a, const SC& b) { return a.score > b.score; });
        std::vector<WorldSegment*> taken;
        int k = 0;
        for (SC& c : cands) {
            if (k >= 3) break;
            bool near = false;
            for (const WorldSegment& o : M.segments)
                if (o.kind == SegSprint && std::hypot(o.sx - c.g.sx, o.sz - c.g.sz) < 1500.f) near = true;
            if (near) continue;
            std::string place = nearestPlace(0.5f * (c.g.sx + c.g.ex), 0.5f * (c.g.sz + c.g.ez), 2500.f);
            bool coast = M.hasOcean && M.coastDistance(c.g.sx, c.g.sz) < 400.f;
            c.g.name = (place.empty() ? std::string("Island") : place) + (coast ? " Bayfront Sprint" : " Sprint");
            c.g.id = idOf(seed, SegSprint, c.g.roads);
            M.segments.push_back(c.g);
            ++k;
        }
    }

    // gravel sectors (the designed white road first) and the cobbled berg
    {
        int nG = 0;
        std::vector<std::pair<float, std::vector<Step>>> gchains;
        for (const auto& ch : corridors) {
            // split the corridor into runs of unpaved road
            std::vector<Step> run;
            auto flush = [&]() {
                if (run.empty()) return;
                float L = 0;
                bool designed = false;
                for (const Step& s : run) { L += M.roads[s.road].length; designed |= (M.roads[s.road].flags & RoadGravelSector) != 0; }
                if (L >= 1000.f) gchains.push_back({L + (designed ? 1e5f : 0.f), run});
                run.clear();
            };
            for (const Step& s : ch) {
                uint8_t sf = M.roads[s.road].surface;
                if (sf == SurfGravel || sf == SurfDirt) run.push_back(s);
                else flush();
            }
            flush();
        }
        std::sort(gchains.begin(), gchains.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        for (auto& [sc, ch] : gchains) {
            if (nG >= 2) break;
            Walk w = walkOf(M, ch);
            WorldSegment g;
            g.kind = SegGravel;
            g.category = "Gravel";
            fillSpan(g, ch, w, 0, w.d.size() - 1);
            std::string place = nearestPlace(0.5f * (g.sx + g.ex), 0.5f * (g.sz + g.ez), 3000.f);
            bool dirt = M.roads[ch.front().road].surface == SurfDirt;
            g.name = (place.empty() ? std::string("Island") : place) + (dirt ? " Forest Track" : " White Roads");
            g.id = idOf(seed, SegGravel, g.roads);
            M.segments.push_back(g);
            ++nG;
        }
        for (size_t r = 0; r < M.roads.size(); ++r) {
            const Road& rd = M.roads[r];
            if (rd.surface != SurfCobble || rd.length < 350.f) continue;
            bool up = rd.pts.back().y >= rd.pts.front().y;
            std::vector<Step> ch{{int(r), up}};
            Walk w = walkOf(M, ch);
            WorldSegment g;
            g.kind = SegCobble;
            g.category = "Cobbles";
            fillSpan(g, ch, w, 0, w.d.size() - 1);
            std::string place = nearestPlace(g.ex, g.ez, 1500.f);
            g.name = (place.empty() ? std::string("Old Town") : place) + " Cobbled Berg";
            g.id = idOf(seed, SegCobble, g.roads);
            M.segments.push_back(g);
            break;
        }
    }

    // ------------------------------------------------------------ routes
    int hub = -1;
    {
        float bd = 1e9f;
        for (size_t u = 0; u < M.nodes.size(); ++u) {
            if (M.nodes[u].roads.empty() || M.towns.empty()) continue;
            float d = std::hypot(M.nodes[u].x - M.towns[0].x, M.nodes[u].z - M.towns[0].z) * (M.nodes[u].town == 0 ? 0.1f : 1.f);
            if (d < bd) { bd = d; hub = int(u); }
        }
    }
    if (hub < 0) return;
    auto dijkstra = [&](int src, const std::function<float(int)>& w, std::vector<float>& dist, std::vector<int>& via) {
        dist.assign(M.nodes.size(), 1e30f);
        via.assign(M.nodes.size(), -1);
        using QE = std::pair<float, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        dist[src] = 0;
        pq.push({0.f, src});
        while (!pq.empty()) {
            auto [d, u] = pq.top();
            pq.pop();
            if (d > dist[u]) continue;
            for (int r : M.nodes[u].roads) {
                int v = other(r, u);
                float nd = d + w(r);
                if (nd < dist[v]) { dist[v] = nd; via[v] = r; pq.push({nd, v}); }
            }
        }
    };
    auto pathTo = [&](int src, int dst, const std::vector<int>& via) {
        std::vector<Step> out;
        int u = dst;
        for (int guard = 0; u != src && via[u] >= 0 && guard < 10000; ++guard) {
            int r = via[u];
            int p = other(r, u);
            out.push_back(stepFrom(r, p));
            u = p;
        }
        std::reverse(out.begin(), out.end());
        return u == src ? out : std::vector<Step>{};
    };
    auto shortest = [&](int a, int b, const std::function<float(int)>& w) {
        std::vector<float> d;
        std::vector<int> v;
        dijkstra(a, w, d, v);
        return pathTo(a, b, v);
    };
    struct RStat { float dist = 0, gain = 0, maxG = 0, paved = 0, unpaved = 0, p95 = 0; };
    auto statOf = [&](const std::vector<Step>& steps) {
        RStat st;
        Walk w = walkOf(M, steps);
        if (w.d.size() < 2) return st;
        st.dist = w.d.back();
        // elevation gain as a bike computer counts it: a rise only counts once it is more than
        // 1 m above the last low (the road's centimetre ripples are not climbing)
        float ref = w.y[0];
        for (size_t i = 1; i < w.d.size(); ++i) {
            if (w.y[i] < ref) ref = w.y[i];
            else if (w.y[i] - ref >= 1.f) { st.gain += w.y[i] - ref; ref = w.y[i]; }
            float ds = w.d[i] - w.d[i - 1];
            (w.surf[i] == SurfAsphalt || w.surf[i] == SurfCobble ? st.paved : st.unpaved) += ds;
        }
        st.maxG = maxGradeIn(w, 0, w.d.size() - 1);
        std::vector<float> gs;
        size_t q = 0;
        for (size_t i = 0; i < w.d.size(); ++i) {
            while (q < w.d.size() && w.d[q] - w.d[i] < 50.f) ++q;
            if (q < w.d.size()) gs.push_back(std::fabs(w.y[q] - w.y[i]) / (w.d[q] - w.d[i]));
        }
        std::sort(gs.begin(), gs.end());
        st.p95 = gs.empty() ? 0.f : gs[gs.size() * 95 / 100];
        return st;
    };
    // a loop from the hub: out to a turning node by one way, back by another (the way out is
    // penalised on the way back), scored by the caller
    auto findLoop = [&](const std::function<float(int)>& w, const std::function<float(const std::vector<Step>&, const RStat&)>& score, uint8_t viaFlag = 0) {
        std::vector<float> d1;
        std::vector<int> v1;
        dijkstra(hub, w, d1, v1);
        std::vector<Step> best;
        float bestS = -1e30f;
        for (size_t B = 0; B < M.nodes.size(); ++B) {
            if (int(B) == hub || d1[B] > 1e29f || M.nodes[B].roads.empty()) continue;
            if (viaFlag) {   // turn only where the designed loop goes
                bool on = false;
                for (int r : M.nodes[B].roads) on |= (M.roads[r].flags & viaFlag) != 0;
                if (!on) continue;
            }
            auto p1 = pathTo(hub, int(B), v1);
            if (p1.empty()) continue;
            std::set<int> s1;
            for (const Step& s : p1) s1.insert(s.road);
            auto p2 = shortest(int(B), hub, [&](int r) { return w(r) * (s1.count(r) ? 8.f : 1.f); });
            if (p2.empty()) continue;
            std::vector<Step> all = p1;
            all.insert(all.end(), p2.begin(), p2.end());
            float overlap = 0;
            for (const Step& s : p2) if (s1.count(s.road)) overlap += M.roads[s.road].length;
            RStat st = statOf(all);
            if (st.dist < 1.f || overlap > 0.35f * st.dist) continue;
            float sc = score(all, st) - 3.f * overlap / st.dist;
            if (sc > bestS) { bestS = sc; best = all; }
        }
        return best;
    };
    auto addRoute = [&](RouteArchetype a, const std::vector<Step>& steps, const std::string& name, const std::string& sub) {
        if (steps.empty()) return;
        WorldRoute rt;
        rt.archetype = a;
        rt.name = name;
        rt.subtitle = sub;
        for (const Step& s : steps) { rt.roads.push_back(s.road); rt.fwd.push_back(s.fwd); }
        rt.startNode = hub;
        rt.isLoop = true;
        RStat st = statOf(steps);
        rt.distanceM = st.dist;
        rt.gainM = st.gain;
        rt.maxGradePct = st.maxG * 100.f;
        rt.asphaltFrac = st.dist > 0 ? st.paved / st.dist : 1.f;
        float dens = st.dist > 0 ? st.gain / (st.dist / 1000.f) : 0.f;
        float ds = 1.6f * std::log2(1.f + st.gain / 200.f) + dens / 10.f + std::max(0.f, st.maxG * 100.f - 6.f) / 3.f;
        rt.difficulty = std::clamp(std::round(ds / 2.f) + 1.f, 1.f, 5.f);
        // the segments it rides, in order
        std::vector<std::pair<size_t, int>> found;
        for (size_t g = 0; g < M.segments.size(); ++g) {
            const WorldSegment& sg = M.segments[g];
            if (sg.roads.empty()) continue;
            for (size_t i = 0; i + sg.roads.size() <= steps.size(); ++i) {
                bool ok = true;
                for (size_t k = 0; k < sg.roads.size() && ok; ++k) ok = steps[i + k].road == sg.roads[k] && steps[i + k].fwd == (sg.fwd[k] != 0);
                if (ok) { found.push_back({i, int(g)}); break; }
            }
        }
        std::sort(found.begin(), found.end());
        for (auto& f : found) rt.segmentIds.push_back(f.second);
        rt.id = idOf(seed, 100 + a, rt.roads);
        M.routes.push_back(rt);
    };
    auto countKind = [&](const std::vector<Step>& steps, SegmentKind k) {
        int c = 0;
        for (const WorldSegment& sg : M.segments) {
            if (sg.kind != k || sg.roads.empty()) continue;
            for (size_t i = 0; i + sg.roads.size() <= steps.size(); ++i) {
                bool ok = true;
                for (size_t q = 0; q < sg.roads.size() && ok; ++q) ok = steps[i + q].road == sg.roads[q] && steps[i + q].fwd == (sg.fwd[q] != 0);
                if (ok) { ++c; break; }
            }
        }
        return c;
    };
    const std::string hubName = M.towns.empty() ? std::string("Harbour") : M.towns[0].name;
    const float lk = std::clamp(M.params.size / 10240.f, 0.5f, 2.f);
    char sub[160];

    // 1. flat tempo loop
    {
        bool tempo = false;
        auto w = [&](int r) { const Road& rd = M.roads[r]; return rd.length * (1.f + 60.f * std::max(0.f, info[r].p95 - 0.015f) + 30.f * std::max(0.f, info[r].maxG - 0.04f) + (info[r].paved ? 0.f : 2.f)) * ((rd.flags & RoadTempoLoop) ? 0.1f : (rd.flags & RoadCoastal) ? 0.25f : 1.f); };
        auto steps = findLoop(w, [&](const std::vector<Step>& s, const RStat& st) {
            float L = st.dist / 1000.f;
            float coastal = 0;
            for (const Step& q : s) if (M.roads[q.road].flags & RoadCoastal) coastal += M.roads[q.road].length;
            float sc = -3.f * std::max(0.f, 10.f * lk - L) - std::max(0.f, L - 18.f * lk) - 0.08f * std::max(0.f, st.gain - 40.f * lk) - 300.f * std::max(0.f, st.p95 - 0.02f) - 30.f * std::max(0.f, st.maxG - 0.06f);
            return sc + 1.5f * countKind(s, SegSprint) - 3.f * (st.unpaved / std::max(1.f, st.dist)) + 3.f * coastal / std::max(1.f, st.dist);
        }, tempo ? uint8_t(RoadTempoLoop) : uint8_t(0));
        // the designed tempo loop (stage A): through its places in order, on the flat roads
        if (M.tempoWay.size() >= 3) {
            std::vector<int> wn;
            for (auto [x, z] : M.tempoWay) {
                int best = -1;
                float bd = 1e9f;
                for (size_t u = 0; u < M.nodes.size(); ++u) {
                    if (M.nodes[u].roads.empty()) continue;
                    bool onLoop = false;   // the loop's own junctions first
                    for (int r : M.nodes[u].roads) onLoop |= (M.roads[r].flags & RoadTempoLoop) != 0;
                    float d = std::hypot(M.nodes[u].x - x, M.nodes[u].z - z) * (onLoop ? 0.5f : 1.f);
                    if (d < bd) { bd = d; best = int(u); }
                }
                if (best >= 0 && bd < 300.f && (wn.empty() || wn.back() != best)) wn.push_back(best);
                else if (std::getenv("WMAP_PROFILE")) std::printf("    tempo way: no junction near (%.0f, %.0f) (%.0f m)\n", x, z, bd);
            }
            if (wn.size() >= 3) {
                wn[0] = hub;
                std::vector<Step> all;
                std::map<int, int> used;
                bool ok = true;
                for (size_t q = 0; q < wn.size() && ok; ++q) {
                    int a = wn[q], b = wn[(q + 1) % wn.size()];
                    auto leg = shortest(a, b, [&](int r) { return w(r) * (1.f + 6.f * float(used[r])); });
                    if (leg.empty() && a != b) { ok = false; break; }
                    for (const Step& s2 : leg) { all.push_back(s2); ++used[s2.road]; }
                }
                RStat st = statOf(all), st0 = statOf(steps);
                if (std::getenv("WMAP_PROFILE")) std::printf("    tempo way: %zu places, ok %d, %.1f km +%.0f m (found loop %.1f km)\n", wn.size(), int(ok), st.dist / 1000, st.gain, st0.dist / 1000);
                if (ok && !all.empty() && (steps.empty() || st.dist >= 8000.f * lk || st.dist > st0.dist)) steps = all;
            }
        }
        RStat st = statOf(steps);
        int sp = countKind(steps, SegSprint);
        std::snprintf(sub, sizeof sub, "Flat %s loop \xC2\xB7 %d sprint%s", M.hasOcean ? "coastal" : "valley", sp, sp == 1 ? "" : "s");
        addRoute(RouteFlat, steps, hubName + (M.hasOcean ? " Coastal Tempo" : " Valley Tempo"), sub);
        (void)st;
    }
    // 2. crit circuit: the tightest clean loop near the hub
    {
        auto w = [&](int r) { return M.roads[r].length * (info[r].paved ? 1.f : 3.f); };
        auto steps = findLoop(w, [&](const std::vector<Step>&, const RStat& st) {
            float L = st.dist / 1000.f;
            return -std::max(0.f, 5.f * lk - L) * 2.f - std::max(0.f, L - 9.f * lk) * 2.f - 0.1f * std::max(0.f, st.gain - 40.f) - 0.4f * L - 4.f * (st.unpaved / std::max(1.f, st.dist));
        });
        RStat st = statOf(steps);
        std::snprintf(sub, sizeof sub, "%.1f km lap \xC2\xB7 %s", st.dist / 1000.f, st.gain < 60.f ? "fast and flat" : "punchy");
        addRoute(RouteCrit, steps, hubName + " Crit Circuit", sub);
        if (!steps.empty()) {   // the crit is also a timed lap
            WorldSegment g;
            g.kind = SegLap;
            g.category = "Lap";
            Walk wk = walkOf(M, steps);
            for (const Step& s : steps) { g.roads.push_back(s.road); g.fwd.push_back(s.fwd); }
            g.startPt = wk.pt.front(); g.endPt = wk.pt.back();
            g.lengthM = wk.d.back(); g.gainM = st.gain;
            g.avgGradePct = 0; g.maxGradePct = st.maxG * 100.f;
            g.sx = g.ex = wk.x.front(); g.sz = g.ez = wk.z.front(); g.sy = g.ey = wk.y.front();
            g.name = hubName + " Crit Lap";
            g.id = idOf(seed, SegLap, g.roads);
            M.segments.push_back(g);
            M.routes.back().segmentIds.push_back(int(M.segments.size()) - 1);
        }
    }
    // 3. rolling classic: 18-28 km with 220-420 m of climbing, a categorised climb or two
    {
        auto w = [&](int r) { return M.roads[r].length * (info[r].paved ? 1.f : 2.5f) * ((M.roads[r].flags & (RoadClimb | RoadSummitLoop)) ? 4.f : 1.f); };
        auto steps = findLoop(w, [&](const std::vector<Step>& s, const RStat& st) {
            float L = st.dist / 1000.f;
            return -std::max(0.f, 18.f * lk - L) - std::max(0.f, L - 28.f * lk) - 0.02f * std::max(0.f, 220.f * lk - st.gain) - 0.02f * std::max(0.f, st.gain - 420.f * lk) +
                   1.5f * std::min(2, countKind(s, SegKom)) - 4.f * (st.unpaved / std::max(1.f, st.dist));
        });
        RStat st = statOf(steps);
        int k = countKind(steps, SegKom);
        std::snprintf(sub, sizeof sub, "Valley rollers \xC2\xB7 %.0f m climbing%s", st.gain, k ? (k > 1 ? " \xC2\xB7 2 climbs" : " \xC2\xB7 1 climb") : "");
        std::string via;
        for (const Step& s : steps) { int t = M.nodes[M.roads[s.road].b].town; if (t > 0) { via = M.towns[t].name; break; } }
        addRoute(RouteRolling, steps, (via.empty() ? hubName : via) + " Classic", sub);
    }
    // 4. gravel explorer: out to the white roads, ride them, back another way
    {
        const WorldSegment* gs = nullptr;
        for (const WorldSegment& g : M.segments) if (g.kind == SegGravel) { gs = &g; break; }
        if (gs) {
            int a = M.roads[gs->roads.front()].a, b = M.roads[gs->roads.back()].b;
            if (!gs->fwd.front()) a = M.roads[gs->roads.front()].b;
            if (!gs->fwd.back()) b = M.roads[gs->roads.back()].a;
            std::set<int> sector(gs->roads.begin(), gs->roads.end());
            auto w = [&](int r) { return M.roads[r].length * (sector.count(r) ? 50.f : 1.f); };
            auto p1 = shortest(hub, a, w);
            std::vector<Step> mid;
            for (size_t k = 0; k < gs->roads.size(); ++k) mid.push_back({gs->roads[k], gs->fwd[k] != 0});
            std::set<int> used;
            for (const Step& s : p1) used.insert(s.road);
            auto p3 = shortest(b, hub, [&](int r) { return w(r) * (used.count(r) ? 6.f : 1.f); });
            if ((!p1.empty() || a == hub) && (!p3.empty() || b == hub)) {
                std::vector<Step> all = p1;
                all.insert(all.end(), mid.begin(), mid.end());
                all.insert(all.end(), p3.begin(), p3.end());
                RStat st = statOf(all);
                std::snprintf(sub, sizeof sub, "Mixed surface \xC2\xB7 %.0f%% unpaved", 100.f * st.unpaved / std::max(1.f, st.dist));
                addRoute(RouteGravel, all, gs->name.substr(0, gs->name.rfind(' ')) + " Gravel Explorer", sub);
            }
        }
    }
    // 5. hero summit challenge: to the foot, up the switchbacks, round the top, back down
    {
        const WorldSegment* kom = nullptr;
        for (const WorldSegment& g : M.segments) if (g.kind == SegKom && (M.roads[g.roads.front()].flags & RoadClimb)) { kom = &g; break; }
        if (kom) {
            int foot = kom->fwd.front() ? M.roads[kom->roads.front()].a : M.roads[kom->roads.front()].b;
            int top = kom->fwd.back() ? M.roads[kom->roads.back()].b : M.roads[kom->roads.back()].a;
            auto w = [&](int r) { return M.roads[r].length * ((M.roads[r].flags & (RoadClimb | RoadSummitLoop)) ? 20.f : 1.f) * (info[r].paved ? 1.f : 2.f); };
            auto p1 = shortest(hub, foot, w);
            std::vector<Step> up;
            for (size_t k = 0; k < kom->roads.size(); ++k) up.push_back({kom->roads[k], kom->fwd[k] != 0});
            // round the summit loop: both halves
            std::vector<Step> loop;
            int u = top;
            std::set<int> lu;
            for (int guard = 0; guard < 8; ++guard) {
                int next = -1;
                for (int r : M.nodes[u].roads) if ((M.roads[r].flags & RoadSummitLoop) && !lu.count(r)) { next = r; break; }
                if (next < 0) break;
                lu.insert(next);
                loop.push_back(stepFrom(next, u));
                u = other(next, u);
                if (u == top) break;
            }
            std::vector<Step> down = reversed(up);
            std::set<int> used;
            for (const Step& s : p1) used.insert(s.road);
            auto p3 = shortest(foot, hub, [&](int r) { return w(r) * (used.count(r) ? 3.f : 1.f); });
            if ((!p1.empty() || foot == hub) && (!p3.empty() || foot == hub)) {
                std::vector<Step> all = p1;
                for (auto* v : {&up, &loop, &down, &p3}) all.insert(all.end(), v->begin(), v->end());
                RStat st = statOf(all);
                std::snprintf(sub, sizeof sub, "%s \xC2\xB7 %.1f km at %.1f%% \xC2\xB7 %zu hairpins", kom->category.c_str(), kom->lengthM / 1000.f, kom->avgGradePct, kom->hairpins.size());
                std::string summit = kom->name.substr(0, kom->name.size() - 4);
                addRoute(RouteSummit, all, summit + " Ascent", sub);
                (void)st;
            }
        }
    }
    // 6. grand island fondo: round the island through its far towns, over the hero climb
    {
        std::vector<int> way;   // node ids in angular order round the island
        float cx = 0, cz = 0;
        for (const Town& t : M.towns) { cx += t.x; cz += t.z; }
        cx /= std::max<size_t>(1, M.towns.size()); cz /= std::max<size_t>(1, M.towns.size());
        std::vector<std::pair<float, int>> ang;
        for (size_t u = 0; u < M.nodes.size(); ++u)
            if (M.nodes[u].town >= 0 && int(u) != hub) ang.push_back({std::atan2(M.nodes[u].z - cz, M.nodes[u].x - cx), int(u)});
        float a0 = std::atan2(M.nodes[hub].z - cz, M.nodes[hub].x - cx);
        for (auto& a : ang) a.first = std::fmod(a.first - a0 + 4 * PI, 2 * PI);
        std::sort(ang.begin(), ang.end());
        const WorldSegment* kom = nullptr;
        for (const WorldSegment& g : M.segments) if (g.kind == SegKom && (M.roads[g.roads.front()].flags & RoadClimb)) { kom = &g; break; }
        int foot = kom ? (kom->fwd.front() ? M.roads[kom->roads.front()].a : M.roads[kom->roads.front()].b) : -1;
        for (auto& a : ang) {
            if (!way.empty() && std::hypot(M.nodes[a.second].x - M.nodes[way.back()].x, M.nodes[a.second].z - M.nodes[way.back()].z) < 1500.f * lk) continue;
            way.push_back(a.second);
        }
        // the tour, its legs penalising what was already ridden; the climb as an out-and-back from its foot
        for (int attempt = 0; attempt < 6; ++attempt) {
            std::vector<Step> all;
            std::map<int, int> used;
            int cur = hub;
            bool ok = true;
            bool climbed = false;
            std::vector<int> wp = way;
            wp.push_back(hub);
            for (int target : wp) {
                auto leg = shortest(cur, target, [&](int r) { return M.roads[r].length * (1.f + 3.f * float(used[r])) * ((M.roads[r].flags & (RoadClimb | RoadSummitLoop)) ? 30.f : 1.f); });
                if (leg.empty() && cur != target) { ok = false; break; }
                for (const Step& s : leg) {
                    all.push_back(s);
                    ++used[s.road];
                    int at = s.fwd ? M.roads[s.road].b : M.roads[s.road].a;
                    if (kom && !climbed && at == foot) {   // up and back down the hero climb
                        for (size_t k = 0; k < kom->roads.size(); ++k) all.push_back({kom->roads[k], kom->fwd[k] != 0});
                        for (int k = int(kom->roads.size()) - 1; k >= 0; --k) all.push_back({kom->roads[k], kom->fwd[k] == 0});
                        climbed = true;
                    }
                }
                cur = target;
            }
            if (!ok) { if (!way.empty()) way.pop_back(); continue; }
            if (kom && !climbed) {   // the foot wasn't on the way: a detour to it from the hub at the end
                auto to = shortest(hub, foot, [&](int r) { return M.roads[r].length * (1.f + 2.f * float(used[r])); });
                auto back = shortest(foot, hub, [&](int r) { return M.roads[r].length * (1.f + 2.f * float(used[r])); });
                if (!to.empty() && !back.empty()) {
                    all.insert(all.end(), to.begin(), to.end());
                    for (size_t k = 0; k < kom->roads.size(); ++k) all.push_back({kom->roads[k], kom->fwd[k] != 0});
                    for (int k = int(kom->roads.size()) - 1; k >= 0; --k) all.push_back({kom->roads[k], kom->fwd[k] == 0});
                    all.insert(all.end(), back.begin(), back.end());
                }
            }
            RStat st = statOf(all);
            if (st.dist > 62000.f * lk && way.size() > 2) { way.erase(way.begin() + long(way.size() / 2)); continue; }
            std::snprintf(sub, sizeof sub, "Grand tour \xC2\xB7 %.0f km \xC2\xB7 %.0f m climbing", st.dist / 1000.f, st.gain);
            addRoute(RouteFondo, all, "Grand " + hubName + " Fondo", sub);
            break;
        }
    }
}

}  // namespace wmap
