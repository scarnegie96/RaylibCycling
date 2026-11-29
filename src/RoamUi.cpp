// Free roaming on a generated map: the ride follows the road network, one road at a time.
// Approaching a junction the rider is offered the ways on (left / straight on / right, or
// turn around at a dead end) with what lies ahead on each (the next KOM, sprint or gravel
// sector, the next place, the climbing and the surface); the choice is taken ~320 m before
// the junction and the 3D road and the trainer's profile grow along it.
// Endless Watopia: a curated route can be followed (its way is pre-selected at every junction
// and tagged ROUTE; take another and the ride carries on as free roaming), the rider can turn
// round in the road at any time (U), and timed segments (KOMs, sprints, gravel and cobble
// sectors, crit laps) are announced, timed live against the rider's best and kept in the Db.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

#include "App.h"
#include "Audio.h"
#include "core/Dates.h"
#include "raymath.h"
#include "world/WorldMap.h"

using namespace ui;

namespace {
constexpr float PIf = 3.14159265f;
float wrapPi(float a) {
    while (a > PIf) a -= 2 * PIf;
    while (a < -PIf) a += 2 * PIf;
    return a;
}
// the heading a road leaves a node by (over its first ~25 m)
float leaveHeading(const wmap::Road& R, bool fwd) {
    const auto& P = R.pts;
    int n = int(P.size());
    int a = fwd ? 0 : n - 1, b = fwd ? std::min(n - 1, 5) : std::max(0, n - 6);
    return std::atan2(P[b].x - P[a].x, P[b].z - P[a].z);
}
std::string segTime(double s) {
    int t = int(std::lround(std::fabs(s)));
    char b[32];
    if (t >= 3600) std::snprintf(b, sizeof b, "%d:%02d:%02d", t / 3600, t / 60 % 60, t % 60);
    else std::snprintf(b, sizeof b, "%d:%02d", t / 60, t % 60);
    return b;
}
}  // namespace

std::vector<App::RoamChoice> App::roamOptions(int node, int fromRoad, float inHeading) const {
    std::vector<RoamChoice> out;
    if (!map_ || node < 0) return out;
    const wmap::Map& M = *map_;
    const auto& N = M.nodes[node];
    // what lies ahead on a way: follow it (straightest at each junction) for up to ~5 km, noting
    // the first timed segment that starts on it, the next place, the climbing and the surface
    auto destination = [&](int road, bool fwd, float& km) -> std::string {
        int r = road, at = node;
        bool f = fwd;
        km = 0;
        float gain = 0, unpaved = 0, total = 0;
        std::string place, seg;
        float segKm = 0;
        for (int hop = 0; hop < 30; ++hop) {
            const auto& R = M.roads[r];
            // a segment starting on this road, this way
            if (seg.empty())
                for (const auto& g : M.segments)
                    if (!g.roads.empty() && g.roads.front() == r && (g.fwd.front() != 0) == f && g.kind != wmap::SegLap) {
                        char b[120];
                        if (g.kind == wmap::SegKom) std::snprintf(b, sizeof b, "%s  \xC2\xB7  %.1f km  \xC2\xB7  +%.0f m (%.1f%%)", g.name.c_str(), g.lengthM / 1000.f, g.gainM, g.avgGradePct);
                        else std::snprintf(b, sizeof b, "%s  \xC2\xB7  %.1f km", g.name.c_str(), g.lengthM / 1000.f);
                        seg = b;
                        segKm = km;
                        break;
                    }
            const float dy = (f ? 1.f : -1.f) * (R.pts.back().y - R.pts.front().y);
            gain += std::max(0.f, dy);
            total += R.length;
            if (R.surface == wmap::SurfGravel || R.surface == wmap::SurfDirt) unpaved += R.length;
            km += R.length / 1000.f;
            int next = f ? R.b : R.a;
            if (place.empty() && M.nodes[next].town >= 0) place = M.towns[M.nodes[next].town].name;
            if (place.empty() && M.nodes[next].poi >= 0 && M.pois[M.nodes[next].poi].type != wmap::NodeHamlet) place = M.pois[M.nodes[next].poi].name;
            if (!place.empty() || km > 5.f) break;
            float hin = leaveHeading(R, !f) + PIf;   // arriving heading
            int best = -1;
            float bestTurn = 9;
            for (int q : M.nodes[next].roads) {
                if (q == r) continue;
                bool qf = M.roads[q].a == next;
                float t = std::fabs(wrapPi(leaveHeading(M.roads[q], qf) - hin));
                if (t < bestTurn) { bestTurn = t; best = q; }
            }
            if (best < 0) return "dead end";
            at = next;
            f = M.roads[best].a == at;
            r = best;
        }
        if (!seg.empty()) return segKm < 0.05f ? seg : seg + "  ahead";
        char b[160];
        const char* terrain = gain / std::max(1.f, km) < 8.f ? "Flat" : (gain / std::max(1.f, km) > 40.f ? "Climbing" : "Rolling");
        std::string surf = unpaved > 0.5f * total ? "  \xC2\xB7  Gravel" : "";
        if (place.empty()) std::snprintf(b, sizeof b, "%.1f km  \xC2\xB7  %s%s", km, terrain, surf.c_str());
        else if (gain > 25.f) std::snprintf(b, sizeof b, "%s  \xC2\xB7  %.1f km  \xC2\xB7  +%.0f m%s", place.c_str(), km, gain, surf.c_str());
        else std::snprintf(b, sizeof b, "%s  \xC2\xB7  %.1f km  \xC2\xB7  %s%s", place.c_str(), km, terrain, surf.c_str());
        return b;
    };
    // the curated route's way on from here, if the ride is following one
    int routeRoad = -1;
    bool routeFwd = true;
    if (roam_.onRoute && roam_.route >= 0 && roam_.route < int(M.routes.size())) {
        const auto& rt = M.routes[roam_.route];
        if (!rt.roads.empty()) {
            size_t k = roam_.routeStep % rt.roads.size();
            routeRoad = rt.roads[k];
            routeFwd = rt.fwd[k] != 0;
        }
    }
    for (int r : N.roads) {
        const auto& R = M.roads[r];
        bool fwd = R.a == node;
        if (r == fromRoad && N.roads.size() > 1 && !(r == routeRoad && fwd == routeFwd)) continue;
        if (R.a == R.b) continue;
        float hOut = r == fromRoad ? inHeading + PIf : leaveHeading(R, fwd);
        float dh = wrapPi(hOut - inHeading);
        RoamChoice c;
        c.road = r;
        c.fwd = fwd;
        c.turn = dh;
        c.onRoute = r == routeRoad && fwd == routeFwd;
        // heading grows turning left here (right of +z is -x)
        if (r == fromRoad) c.label = "TURN AROUND";
        else if (std::fabs(dh) < 0.42f) c.label = "STRAIGHT ON";
        else if (dh > 0) c.label = dh > 1.9f ? "SHARP LEFT" : "LEFT";
        else c.label = dh < -1.9f ? "SHARP RIGHT" : "RIGHT";
        float km;
        std::string d = destination(r, fwd, km);
        c.deadEnd = d == "dead end";
        c.dest = d.empty() ? TextFormat("%.1f km of road", km) : d == "dead end" ? TextFormat("dead end, %.1f km", km) : d;
        out.push_back(c);
    }
    // left to right as they are on the road
    std::sort(out.begin(), out.end(), [](const RoamChoice& a, const RoamChoice& b) { return a.turn > b.turn; });
    return out;
}

void App::roamRecordPoint(int road, int idx) {
    const auto& p = mapPath_.back();
    double d = roam_.ptD.empty() ? 0.0 : roam_.ptD.back() + std::hypot(double(p.x - mapPath_[mapPath_.size() - 2].x), double(p.z - mapPath_[mapPath_.size() - 2].z));
    roam_.ptRoad.push_back(road);
    roam_.ptIdx.push_back(idx);
    roam_.ptD.push_back(d);
}

void App::roamAppend(int road, int fromNode) {
    const wmap::Road& R = map_->roads[road];
    bool fwd = R.a == fromNode;
    const int n = int(R.pts.size());
    for (int q = 0; q < n; ++q) {
        int j = fwd ? q : n - 1 - q;
        const auto& p = R.pts[j];
        if (q == 0 && !mapPath_.empty()) continue;   // the junction point is already there
        mapPath_.push_back(p);
        roamRecordPoint(road, j);
    }
    roam_.node = fwd ? R.b : R.a;
    roam_.recent.push_back(road);
    if (roam_.recent.size() > 12) roam_.recent.erase(roam_.recent.begin());
    roam_.fromRoad = road;
    roam_.opts.clear();
    // following a curated route: on it, or off it for good (free roaming from here)
    if (roam_.onRoute && roam_.route >= 0 && roam_.route < int(map_->routes.size())) {
        const auto& rt = map_->routes[roam_.route];
        size_t k = roam_.routeStep % std::max<size_t>(1, rt.roads.size());
        if (!rt.roads.empty() && rt.roads[k] == road && (rt.fwd[k] != 0) == fwd) {
            if (++roam_.routeStep >= rt.roads.size()) { roam_.routeStep = 0; ++roam_.laps; }
        } else {
            roam_.onRoute = false;
            if (eng_) toast("Off the route - free roaming", TEXT);
        }
    }
    roamFindSegments();
}

static float pathHeading(const std::vector<wmap::RoadPt>& P) {
    size_t n = P.size();
    if (n < 2) return 0;
    size_t a = n > 6 ? n - 6 : 0;
    return std::atan2(P[n - 1].x - P[a].x, P[n - 1].z - P[a].z);
}

int App::roamDefault(const std::vector<RoamChoice>& o) const {
    for (int i = 0; i < int(o.size()); ++i) if (o[i].onRoute) return i;   // the route's way
    int best = 0;
    float bt = 1e9f;
    for (int i = 0; i < int(o.size()); ++i) {
        // the straightest way on, preferring main roads, roads not ridden lately and not dead ends
        float t = std::fabs(o[i].turn) + (o[i].label == "TURN AROUND" ? 10.f : 0.f) - (map_->roads[o[i].road].cls == 0 ? 0.15f : 0.f) + (o[i].deadEnd ? 1.5f : 0.f);
        for (size_t k = 0; k < roam_.recent.size(); ++k)
            if (roam_.recent[k] == o[i].road) t += 2.f + 0.1f * float(k);
        if (t < bt) { bt = t; best = i; }
    }
    return best;
}

bool App::roamStart(Route& out) {
    requestMap();
    map_ = mapFuture_.get();
    if (!map_ || map_->roads.empty()) return false;
    const wmap::Map& M = *map_;
    segOcc_.clear();
    segLive_ = SegLive{};
    std::mt19937 rng(worldSeed_ ? worldSeed_ : uint32_t(std::random_device{}()));
    std::uniform_real_distribution<float> U(-0.3f, 0.3f);
    float sx = U(rng) * M.params.size, sz = U(rng) * M.params.size;
    if (const char* at = std::getenv("CORERAY_MAPSTART")) std::sscanf(at, "%f,%f", &sx, &sz);
    auto finish = [&](const std::string& name) {
        out = Route{};
        out.id = "map-" + std::to_string(M.params.seed);
        out.name = name;
        out.isLoop = false;
        out.source = RouteSource::Generated;
        for (size_t j = 0; j < mapPath_.size(); ++j) out.points.push_back({roam_.ptD[j], double(mapPath_[j].y)});
        return out.points.empty() ? 0.0 : out.points.back().d;
    };
    // a curated route picked on the Ride page: start at its start and follow it
    const bool freeOnMap = setupKind_ == RideKind::Free && prefs_.freeWorld >= 1;
    if (freeOnMap && prefs_.mapRoute >= 0 && prefs_.mapRoute < int(M.routes.size()) && spawnKey_ == mapFor_ && !M.routes[prefs_.mapRoute].roads.empty()) {
        const auto& rt = M.routes[prefs_.mapRoute];
        roam_ = Roam{};
        roam_.on = true;
        roam_.route = prefs_.mapRoute;
        roam_.onRoute = true;
        mapPath_.clear();
        const wmap::Road& R0 = M.roads[rt.roads.front()];
        int from = rt.fwd.front() ? R0.a : R0.b;
        roamAppend(rt.roads.front(), from);
        while (mapPath_.size() < 400) {
            auto o = roamOptions(roam_.node, roam_.fromRoad, pathHeading(mapPath_));
            if (o.empty()) break;
            roamAppend(o[roamDefault(o)].road, roam_.node);
        }
        double d = finish(rt.name);
        std::fprintf(stderr, "[map] riding the route %s (%.1f km), %.1f km laid\n", rt.name.c_str(), rt.distanceM / 1000, d / 1000);
        rideMapStart_ = MapStart{};
        rideMapStart_.set = true;
        rideMapStart_.road = rt.roads.front();
        rideMapStart_.fwd = rt.fwd.front() != 0;
        rideMapStart_.idx = rideMapStart_.fwd ? 0 : int(R0.pts.size()) - 1;
        rideMapStart_.x = mapPath_[0].x; rideMapStart_.z = mapPath_[0].z;
        float hx = mapPath_[std::min<size_t>(4, mapPath_.size() - 1)].x - mapPath_[0].x, hz = mapPath_[std::min<size_t>(4, mapPath_.size() - 1)].z - mapPath_[0].z, hl = std::max(1e-3f, std::hypot(hx, hz));
        rideMapStart_.hx = hx / hl; rideMapStart_.hz = hz / hl;
        return true;
    }
    // a start picked on the Ride page's 3D map: begin on that road point, heading the chosen way
    if (freeOnMap && spawn_.set && spawnKey_ == mapFor_ && spawn_.road >= 0 &&
        spawn_.road < int(M.roads.size()) && M.roads[spawn_.road].pts.size() >= 2) {
        const wmap::Road& R = M.roads[spawn_.road];
        const int n = int(R.pts.size());
        int i0 = std::clamp(spawn_.idx, 0, n - 1);
        if (spawn_.fwd && i0 > n - 2) i0 = n - 2;   // leave at least one step of road
        if (!spawn_.fwd && i0 < 1) i0 = 1;
        roam_ = Roam{};
        roam_.on = true;
        mapPath_.clear();
        if (spawn_.fwd) for (int q = i0; q < n; ++q) { mapPath_.push_back(R.pts[q]); roamRecordPoint(spawn_.road, q); }
        else for (int q = i0; q >= 0; --q) { mapPath_.push_back(R.pts[q]); roamRecordPoint(spawn_.road, q); }
        roam_.node = spawn_.fwd ? R.b : R.a;
        roam_.fromRoad = spawn_.road;
        roam_.recent.push_back(spawn_.road);
        while (mapPath_.size() < 400) {
            auto o = roamOptions(roam_.node, roam_.fromRoad, pathHeading(mapPath_));
            if (o.empty()) break;
            roamAppend(o[roamDefault(o)].road, roam_.node);
        }
        roamFindSegments();
        std::string det;
        std::string where = spawnLabel(spawn_, &det);
        double d = finish(where.empty() ? std::string("Roaming map ") + std::to_string(M.params.seed) : (where.rfind("In ", 0) == 0 ? "Roaming from " + where.substr(3) : "Roaming: " + where));
        std::fprintf(stderr, "[map] roaming from the picked start: road %d point %d (%s), %.1f km laid\n", spawn_.road, i0, spawn_.fwd ? "forwards" : "backwards", d / 1000);
        rideMapStart_ = pickedStart(M);
        rideMapStart_.idx = i0;
        return true;
    }
    // start at a through-place (a town if there's one close) near that point
    int start = -1;
    float bd = 1e30f;
    for (size_t i = 0; i < M.nodes.size(); ++i) {
        if (M.nodes[i].roads.size() < 2) continue;
        float d = std::hypot(M.nodes[i].x - sx, M.nodes[i].z - sz) * (M.nodes[i].town >= 0 ? 0.6f : 1.f);
        if (d < bd) { bd = d; start = int(i); }
    }
    if (start < 0) return false;
    roam_ = Roam{};
    roam_.on = true;
    mapPath_.clear();
    int first = M.nodes[start].roads[0];
    for (int r : M.nodes[start].roads) if (M.roads[r].length > M.roads[first].length) first = r;
    roamAppend(first, start);
    while (mapPath_.size() < 400) {   // ~2 km to begin with
        auto o = roamOptions(roam_.node, roam_.fromRoad, pathHeading(mapPath_));
        if (o.empty()) break;
        roamAppend(o[roamDefault(o)].road, roam_.node);
    }
    int t = M.nodes[start].town;
    double d = finish(t >= 0 ? "Roaming from " + M.towns[t].name : std::string("Roaming map ") + std::to_string(M.params.seed));
    std::fprintf(stderr, "[map] roaming from node %d (%.0f, %.0f), %.1f km laid\n", start, M.nodes[start].x, M.nodes[start].z, d / 1000);
    {   // where this ride begins: the first road, leaving the start node
        const auto& R0 = M.roads[first];
        bool fwd = R0.a == start;
        int n0 = int(R0.pts.size());
        rideMapStart_ = MapStart{};
        rideMapStart_.set = true;
        rideMapStart_.road = first;
        rideMapStart_.fwd = fwd;
        rideMapStart_.idx = fwd ? std::min(2, n0 - 1) : std::max(0, n0 - 3);
        const auto& p0 = R0.pts[rideMapStart_.idx];
        const auto& p1 = R0.pts[std::clamp(rideMapStart_.idx + (fwd ? 4 : -4), 0, n0 - 1)];
        float hx = p1.x - p0.x, hz = p1.z - p0.z, hl = std::max(1e-3f, std::hypot(hx, hz));
        rideMapStart_.x = p0.x; rideMapStart_.z = p0.z; rideMapStart_.hx = hx / hl; rideMapStart_.hz = hz / hl;
    }
    return true;
}

// ---------------------------------------------------------------- timed segments on the way
// The roads laid so far as runs (road, way, first..last path index); a segment is met where its
// roads follow each other the same way, from its start point to its end point.
void App::roamFindSegments() {
    if (!map_) return;
    const wmap::Map& M = *map_;
    struct Run { int road; bool fwd; size_t i0, i1; };
    std::vector<Run> runs;
    for (size_t j = 0; j < roam_.ptRoad.size(); ++j) {
        if (!runs.empty() && runs.back().road == roam_.ptRoad[j] && runs.back().i1 + 1 == j) { runs.back().i1 = j; continue; }
        runs.push_back({roam_.ptRoad[j], true, j, j});
    }
    for (auto& r : runs) {   // the way along each run, from its point indices
        if (r.i1 > r.i0) r.fwd = roam_.ptIdx[r.i1] > roam_.ptIdx[r.i0];
        else r.fwd = !(roam_.ptIdx[r.i0] > 0 && roam_.ptIdx[r.i0] == int(M.roads[r.road].pts.size()) - 1);
    }
    std::vector<SegOcc> occ;
    for (size_t g = 0; g < M.segments.size(); ++g) {
        const auto& sg = M.segments[g];
        if (sg.roads.empty()) continue;
        for (size_t k = 0; k + sg.roads.size() <= runs.size(); ++k) {
            bool ok = true;
            for (size_t q = 0; q < sg.roads.size() && ok; ++q) ok = runs[k + q].road == sg.roads[q] && runs[k + q].fwd == (sg.fwd[q] != 0);
            if (!ok) continue;
            // the start point on the first run, the end point on the last (a lap: the whole loop)
            double d0 = -1, d1 = -1;
            const Run& a = runs[k];
            const Run& b = runs[k + sg.roads.size() - 1];
            for (size_t j = a.i0; j <= a.i1; ++j) if (roam_.ptIdx[j] == sg.startPt) { d0 = roam_.ptD[j]; break; }
            if (d0 < 0 && a.i0 > 0 && roam_.ptIdx[a.i0 - 1] == sg.startPt) d0 = roam_.ptD[a.i0 - 1];   // (its junction point)
            for (size_t j = b.i0; j <= b.i1; ++j) if (roam_.ptIdx[j] == sg.endPt) d1 = roam_.ptD[j];
            if (sg.kind == wmap::SegLap) { d0 = a.i0 > 0 ? roam_.ptD[a.i0 - 1] : roam_.ptD[a.i0]; d1 = roam_.ptD[b.i1]; }
            if (d0 < 0 || d1 <= d0) continue;
            occ.push_back({int(g), d0, d1});
        }
    }
    std::sort(occ.begin(), occ.end(), [](const SegOcc& x, const SegOcc& y) { return x.d0 < y.d0; });
    // keep the live one's index valid
    int liveSeg = segLive_.occ >= 0 && segLive_.occ < int(segOcc_.size()) ? segOcc_[segLive_.occ].seg : -1;
    double liveD0 = segLive_.occ >= 0 && segLive_.occ < int(segOcc_.size()) ? segOcc_[segLive_.occ].d0 : 0;
    segOcc_ = occ;
    segLive_.occ = -1;
    if (liveSeg >= 0)
        for (size_t q = 0; q < segOcc_.size(); ++q)
            if (segOcc_[q].seg == liveSeg && std::fabs(segOcc_[q].d0 - liveD0) < 1.0) segLive_.occ = int(q);
}

void App::roamSegmentsUpdate() {
    if (!map_ || !eng_) return;
    const double d = eng_->distance(), t = eng_->elapsedS();
    if (segLive_.occ >= 0 && segLive_.occ < int(segOcc_.size())) {
        const auto& o = segOcc_[segLive_.occ];
        if (d >= o.d1) {   // across the line
            const auto& g = map_->segments[o.seg];
            double time = t - segLive_.t0;
            double kj = eng_->workKj() - segLive_.kj0;
            double avgW = time > 0 ? kj * 1000.0 / time : 0;
            const std::string key = worldKey(*map_);
            bool pr = !segLive_.pr || time < *segLive_.pr;
            db_.addSegmentEffort(key, g.id, rideStartedAt_, dates::nowRfc3339(), time, avgW);
            char b[200];
            if (pr && segLive_.pr) std::snprintf(b, sizeof b, "%s  %s  -  a new PR by %s", g.name.c_str(), segTime(time).c_str(), segTime(*segLive_.pr - time).c_str());
            else if (pr) std::snprintf(b, sizeof b, "%s  %s  -  your first time", g.name.c_str(), segTime(time).c_str());
            else std::snprintf(b, sizeof b, "%s  %s  (PR %s)", g.name.c_str(), segTime(time).c_str(), segTime(*segLive_.pr).c_str());
            segToast_ = b;
            segToastUntil_ = GetTime() + 8;
            sfx::play(pr ? sfx::StepChange : sfx::StepChange);
            segLive_ = SegLive{};
        } else if (d < o.d0 - 5) segLive_ = SegLive{};   // (a U-turn took us off it)
        return;
    }
    for (size_t q = 0; q < segOcc_.size(); ++q) {
        const auto& o = segOcc_[q];
        if (d >= o.d0 && d < o.d0 + 30 && d < o.d1) {
            segLive_.occ = int(q);
            segLive_.t0 = t;
            segLive_.kj0 = eng_->workKj();
            segLive_.pr = db_.bestSegmentTime(worldKey(*map_), map_->segments[o.seg].id);
            break;
        }
    }
    // a finished lap of a curated route is a finished route
    if (roam_.route >= 0 && roam_.laps > 0 && roam_.route < int(map_->routes.size())) {
        static int recorded = -1;
        if (recorded != roam_.laps) {
            recorded = roam_.laps;
            db_.addRouteDone(worldKey(*map_), map_->routes[roam_.route].id, rideStartedAt_, dates::nowRfc3339());
        }
    }
}

// ---------------------------------------------------------------- U-turn
// Turn round in the road: the road laid ahead of the rider is cut ~12 m on, a tight turn is
// spliced in, and the ride goes back the way it came, to the junction it came through.
void App::roamUTurn() {
    if (!roam_.on || !eng_ || !course_ || !map_ || mapPath_.size() < 4 || roam_.ptD.size() != mapPath_.size()) return;
    const double d = eng_->distance() + 12.0;
    size_t i = size_t(std::lower_bound(roam_.ptD.begin(), roam_.ptD.end(), d) - roam_.ptD.begin());
    if (i + 1 >= mapPath_.size() || i < 2) return;
    const int road = roam_.ptRoad[i];
    // back to the start of this road's run (the junction we came through)
    size_t i0 = i;
    while (i0 > 0 && roam_.ptRoad[i0 - 1] == road) --i0;
    const wmap::Road& R = map_->roads[road];
    bool fwdOnRoad = roam_.ptIdx[i] >= roam_.ptIdx[i0];
    int backNode = fwdOnRoad ? R.a : R.b;
    // the road ahead of the cut goes
    mapPath_.resize(i + 1);
    roam_.ptRoad.resize(i + 1); roam_.ptIdx.resize(i + 1); roam_.ptD.resize(i + 1);
    // a teardrop turn within the road: forward and across, then round
    const auto& p = mapPath_[i];
    const auto& q = mapPath_[i - 1];
    float hx = p.x - q.x, hz = p.z - q.z, hl = std::max(1e-3f, std::hypot(hx, hz));
    hx /= hl; hz /= hl;
    float lx = -hz, lz = hx;   // to the left
    const float rad = std::max(2.5f, wmap::roadHalfWidth(R.cls) * 0.8f);
    for (int k = 1; k <= 10; ++k) {
        float th = PIf * float(k) / 10.f;
        wmap::RoadPt t = p;
        t.x = p.x + hx * rad * std::sin(th) + lx * rad * (1.f - std::cos(th));
        t.z = p.z + hz * rad * std::sin(th) + lz * rad * (1.f - std::cos(th));
        mapPath_.push_back(t);
        roamRecordPoint(road, roam_.ptIdx[i]);
    }
    // and back along the road to the junction
    {
        int j = roam_.ptIdx[i];
        int step = fwdOnRoad ? -1 : 1;
        for (j += step; j >= 0 && j < int(R.pts.size()); j += step) {
            mapPath_.push_back(R.pts[j]);
            roamRecordPoint(road, j);
            if ((fwdOnRoad && j == 0) || (!fwdOnRoad && j == int(R.pts.size()) - 1)) break;
        }
    }
    roam_.node = backNode;
    roam_.fromRoad = road;
    roam_.opts.clear();
    roam_.onRoute = false;
    segLive_ = SegLive{};
    roamFindSegments();
    // the engine's road and the course from the cut on
    const double cutD = roam_.ptD[i];
    std::vector<RoutePoint> add;
    for (size_t j = i + 1; j < mapPath_.size(); ++j) add.push_back({roam_.ptD[j], double(mapPath_[j].y)});
    eng_->replaceRouteTail(cutD, add);
    const Route& r = eng_->route();
    auto nc = std::make_shared<Course>(*course_);
    auto box = nc->spliceWorld(*course_, r, mapPath_, float(cutD));
    course_ = nc;
    renderer_.extendCourse(nc, box.x0, box.z0, box.x1, box.z1);
    worldRouteKey_ = r.id + ":" + std::to_string(r.points.size()) + ":" + std::to_string(int(r.distance())) + ":" + (r.isLoop ? "L" : "P");
    worldRoute_ = r;
    toast("U-turn", TEXT);
    sfx::play(sfx::StepChange);
}

void App::roamUpdate() {
    if (!roam_.on || !eng_ || !course_ || !map_ || !course_->world()) return;
    if (IsKeyPressed(KEY_U) && !anyTextActive()) roamUTurn();
    roamSegmentsUpdate();
    const double ahead = course_->length() - eng_->distance();
    if (roam_.opts.empty()) {
        roam_.opts = roamOptions(roam_.node, roam_.fromRoad, pathHeading(mapPath_));
        roam_.sel = roam_.opts.empty() ? 0 : roamDefault(roam_.opts);
    }
    // the rider's pick (number keys or bound Turn Left / Turn Right keys & controller buttons)
    if (ahead < 1400 && roam_.opts.size() > 1 && !anyTextActive()) {
        const int keys[4] = {KEY_ONE, KEY_TWO, KEY_THREE, KEY_FOUR};
        for (int i = 0; i < int(roam_.opts.size()) && i < 4; ++i)
            if (IsKeyPressed(keys[i])) { roam_.sel = i; sfx::play(sfx::StepChange); }
        if (actPressed(ActTurnLeft)) {
            roam_.sel = (roam_.sel + int(roam_.opts.size()) - 1) % int(roam_.opts.size());
            sfx::play(sfx::StepChange);
        }
        if (actPressed(ActTurnRight)) {
            roam_.sel = (roam_.sel + 1) % int(roam_.opts.size());
            sfx::play(sfx::StepChange);
        }
    }
    if (ahead > 320 || roam_.opts.empty()) return;
    // commit: lay the chosen road on the end of the course
    const size_t before = mapPath_.size();
    const auto& c = roam_.opts[std::clamp(roam_.sel, 0, int(roam_.opts.size()) - 1)];
    if (std::getenv("CORERAY_ROAMLOG")) std::fprintf(stderr, "[roam] at node %d: %zu ways, taking road %d (%s%s), course %.0f m\n", roam_.node, roam_.opts.size(), c.road, c.label.c_str(), c.onRoute ? ", route" : "", course_->length());
    roamAppend(c.road, roam_.node);
    std::vector<RoutePoint> add;
    for (size_t j = before; j < mapPath_.size(); ++j) add.push_back({roam_.ptD[j], double(mapPath_[j].y)});
    eng_->appendRoutePoints(add);
    const Route& r = eng_->route();
    auto nc = std::make_shared<Course>(*course_);
    auto box = nc->extendWorld(*course_, r, mapPath_);
    course_ = nc;
    renderer_.extendCourse(nc, box.x0, box.z0, box.x1, box.z1);
    worldRouteKey_ = r.id + ":" + std::to_string(r.points.size()) + ":" + std::to_string(int(r.distance())) + ":" + (r.isLoop ? "L" : "P");
    worldRoute_ = r;
}

void App::drawRoamChoices() {
    if (!roam_.on || !eng_ || !course_) return;
    const float W = ui::screenW(), H = ui::screenH();
    // the U-turn button (and key U), always there while roaming
    {
        Rectangle ub{W / 2 - 46, H * 0.73f + 76, 92, 28};
        bool h = CheckCollisionPointRec(ui::mouseLogical(), ub);
        DrawRectangleRounded(ub, 0.5f, 8, h ? Color{60, 64, 72, 225} : Color{24, 26, 30, 170});
        textCentered("U-TURN  (U)", ub, F::Small, {235, 235, 240, 255}, 12);
        if (h && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) roamUTurn();
    }
    drawSegmentHud();
    if (roam_.opts.size() < 2) return;
    const double ahead = course_->length() - eng_->distance();
    if (ahead > 1400 || ahead < 0) return;
    const int n = int(std::min<size_t>(roam_.opts.size(), 4));
    const float bw = 300, bh = 66, gap = 12;
    float x = (W - (n * bw + (n - 1) * gap)) / 2, y = H * 0.73f;
    Rectangle head{W / 2 - 180, y - 40, 360, 30};
    DrawRectangleRounded(head, 0.5f, 8, {20, 22, 26, 200});
    textCentered(TextFormat("Junction in %.0f m  -  choose your way", ahead), head, F::Small, {235, 235, 240, 255});
    for (int i = 0; i < n; ++i) {
        Rectangle b{x + i * (bw + gap), y, bw, bh};
        bool sel = i == roam_.sel;
        bool hover = CheckCollisionPointRec(ui::mouseLogical(), b);
        if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) { roam_.sel = i; sfx::play(sfx::StepChange); }
        DrawRectangleRounded(b, 0.18f, 8, sel ? Color{232, 64, 48, 235} : hover ? Color{60, 64, 72, 225} : Color{24, 26, 30, 210});
        const auto& c = roam_.opts[i];
        text(TextFormat("%d  %s", i + 1, c.label.c_str()), b.x + 14, b.y + 10, F::Body, {245, 245, 248, 255});
        if (c.onRoute) {   // the curated route's way
            Vector2 m = measure(TextFormat("%d  %s", i + 1, c.label.c_str()), F::Body);
            Rectangle tag{b.x + 22 + m.x, b.y + 11, 52, 18};
            DrawRectangleRounded(tag, 1, 6, sel ? Color{255, 255, 255, 230} : Color{16, 160, 96, 255});
            textCentered("ROUTE", tag, F::Small, sel ? Color{232, 64, 48, 255} : Color{255, 255, 255, 255}, 11);
        }
        std::string dest = c.dest;
        while (dest.size() > 6 && measure(dest, F::Small).x > bw - 24) dest = dest.substr(0, dest.size() - 2);
        if (dest != c.dest) dest += "\xE2\x80\xA6";
        text(dest, b.x + 14, b.y + 38, F::Small, sel ? Color{255, 230, 225, 255} : Color{180, 184, 192, 255});
    }
}

// ---------------------------------------------------------------- live segment HUD
void App::drawSegmentHud() {
    if (!map_ || !eng_) return;
    const float W = ui::screenW();
    const double d = eng_->distance();
    auto banner = [&](const std::string& top, const std::string& line, Color accent) {
        Vector2 m1 = measure(top, F::Small, 12), m2 = measure(line, F::Body, 17);
        float bw = std::max(m1.x, m2.x) + 40;
        Rectangle b{W / 2 - bw / 2, 86, bw, 54};
        DrawRectangleRounded(b, 0.3f, 8, Color{20, 22, 26, 215});
        DrawRectangleRounded({b.x, b.y, 6, b.height}, 1, 4, accent);
        textCentered(top, {b.x, b.y + 6, b.width, 16}, F::Small, accent, 12);
        textCentered(line, {b.x, b.y + 24, b.width, 24}, F::Body, {245, 245, 248, 255}, 17);
    };
    auto accentOf = [](int k) {
        switch (k) {
            case wmap::SegKom: return Color{226, 62, 52, 255};
            case wmap::SegSprint: return Color{20, 184, 212, 255};
            case wmap::SegGravel: return Color{222, 160, 60, 255};
            case wmap::SegCobble: return Color{170, 132, 104, 255};
            default: return Color{16, 160, 96, 255};
        }
    };
    if (segLive_.occ >= 0 && segLive_.occ < int(segOcc_.size())) {
        const auto& o = segOcc_[segLive_.occ];
        const auto& g = map_->segments[o.seg];
        double t = eng_->elapsedS() - segLive_.t0;
        double frac = std::clamp((d - o.d0) / std::max(1.0, o.d1 - o.d0), 0.0, 1.0);
        char b[200];
        std::string delta;
        if (segLive_.pr && frac > 0.02) {
            double ref = *segLive_.pr * frac;   // the PR's pace, evenly spread
            double dt = t - ref;
            delta = std::string("  \xC2\xB7  ") + (dt <= 0 ? "-" : "+") + segTime(dt) + " vs PR";
        }
        std::snprintf(b, sizeof b, "%s  \xC2\xB7  %.2f km to go%s", segTime(t).c_str(), (o.d1 - d) / 1000.0, delta.c_str());
        banner(g.name + (g.category.empty() || g.kind == wmap::SegSprint ? "" : "  " + g.category), b, accentOf(g.kind));
        return;
    }
    if (GetTime() < segToastUntil_) { banner("SEGMENT", segToast_, Color{16, 160, 96, 255}); return; }
    for (const auto& o : segOcc_) {
        if (o.d0 < d || o.d0 - d > 300) continue;
        const auto& g = map_->segments[o.seg];
        char b[200];
        if (g.kind == wmap::SegKom) std::snprintf(b, sizeof b, "%s  -  %.1f km  \xC2\xB7  %.1f%%", g.name.c_str(), g.lengthM / 1000.f, g.avgGradePct);
        else std::snprintf(b, sizeof b, "%s  -  %.1f km", g.name.c_str(), g.lengthM / 1000.f);
        banner(TextFormat("APPROACHING  \xC2\xB7  %.0f m", o.d0 - d), b, accentOf(g.kind));
        break;
    }
}

// ---------------------------------------------------------------- in-world labels
// The hero climb's hairpin signs ("Turn N · 812 m · 8 %") and the segment gantries' names,
// drawn as crisp screen-space plates over their 3D posts when they're close and in view.
void App::drawWorldLabels() {
    if (!map_ || !eng_ || !course_ || !course_->world()) return;
    const Camera3D& cam = renderer_.camera();
    const Vector3 cp = cam.position;
    auto plate = [&](Vector3 p, const std::string& s, Color c, float maxD) {
        float dist = Vector3Distance(p, cp);
        if (dist > maxD) return;
        Vector3 fwd = Vector3Subtract(cam.target, cam.position);
        if (Vector3DotProduct(Vector3Subtract(p, cp), fwd) <= 0) return;
        Vector2 sp = GetWorldToScreenEx(p, cam, GetScreenWidth(), GetScreenHeight());
        Vector2 at{sp.x / std::max(0.01f, ui::scale()), sp.y / std::max(0.01f, ui::scale())};
        float a = std::clamp(1.f - (dist - maxD * 0.6f) / (maxD * 0.4f), 0.f, 1.f);
        Vector2 m = measure(s, F::Small, 12);
        Rectangle b{at.x - m.x / 2 - 8, at.y - 22, m.x + 16, 20};
        DrawRectangleRounded(b, 0.4f, 6, Fade(c, 0.9f * a));
        text(s, b.x + 8, b.y + 3, F::Small, Fade(WHITE, a), 12);
    };
    for (const auto& g : map_->segments) {
        if (g.kind == wmap::SegKom)
            for (const auto& hp : g.hairpins) {
                char b[64];
                std::snprintf(b, sizeof b, "Turn %d  \xC2\xB7  %.0f m  \xC2\xB7  %.0f%%", hp.numFromTop, hp.y, hp.nextGradePct);
                plate({hp.x, hp.y + 3.2f, hp.z}, b, Color{40, 44, 52, 255}, 160.f);
            }
        if (g.kind == wmap::SegLap) continue;
        static const char* K[4] = {"SPRINT", "KOM", "GRAVEL", "COBBLES"};
        Color c = g.kind == wmap::SegKom ? Color{226, 62, 52, 255} : g.kind == wmap::SegSprint ? Color{20, 184, 212, 255} : g.kind == wmap::SegGravel ? Color{222, 160, 60, 255} : Color{150, 116, 92, 255};
        plate({g.sx, g.sy + 7.f, g.sz}, std::string(K[g.kind]) + " START", c, 260.f);
        plate({g.ex, g.ey + 7.f, g.ez}, std::string(K[g.kind]) + " FINISH", c, 260.f);
    }
}
