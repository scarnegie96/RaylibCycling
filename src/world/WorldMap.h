#pragma once
// A whole world, generated up front: 20 x 20 km (by default) of land with climate, biomes,
// erosion, rivers and lakes, towns, and a road network laid over it by an engineer's rules.
//
//   1. Relief: mountain ranges along wandering spines, uplands and basins.
//   2. Climate: temperature (lapse rate, regional gradient) and precipitation carried by a
//      prevailing wind - heavy on the windward slopes, a rain shadow (and desert) behind.
//   3. Biomes as blended weights from temperature x precipitation (Whittaker-style), so every
//      border is a wide, ragged transition. Each biome brings its own landform: rolling
//      farmland, knobby boreal country with kettle lakes, alpine ridges, long steppe swells,
//      savanna with inselbergs, rocky scrub hills, wind-aligned dunes, stepped mesas.
//   4. Droplet erosion scaled by rainfall (deserts barely erode), thermal slumping to each
//      material's angle of repose.
//   5. Hydrology on the whole map: priority-flood, D8 flow, runoff from a Budyko water
//      balance, transmission losses in dry country (rivers shrink crossing a desert), lakes
//      filled only as far as inflow beats evaporation (endorheic lakes, salt flats), dry
//      washes, wetlands where flat, wet ground collects water. Rivers carve their valleys.
//   6. Towns at good sites (flat, by water, not in dunes or marsh), joined by a neighbour
//      graph with loops; each link routed by A* over grade (capped), turning, bridging
//      (short, square crossings only), biome cost and reuse of existing road, so junctions
//      and a road hierarchy emerge. Roads are smoothed, given a grade-limited profile, and
//      the land is cut and filled to them; rivers pass under bridges.
//
// Pure C++ (no raylib), deterministic for a seed.
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace wmap {

enum Biome : int { Meadow, Forest, Boreal, Alpine, Steppe, Savanna, Scrub, Dunes, Badlands, Wetland, BIOMES };
const char* biomeName(int b);

enum RoadClass : int { RoadPrimary = 0, RoadSecondary = 1, RoadLane = 2, RoadGravel = 3, ROAD_CLASSES = 4 };
const char* roadClassName(int c);
float roadHalfWidth(int cls);

enum RoadSurface : uint8_t { SurfAsphalt = 0, SurfCobble = 1, SurfGravel = 2, SurfDirt = 3, ROAD_SURFACES = 4 };
const char* roadSurfaceName(int s);

enum NodeType : uint8_t {
    NodeJunction = 0,
    NodeTown,
    NodeVillage,
    NodeHamlet,
    NodeViewpoint,
    NodePass,
    NodeLandmark,
    NodeCrossing,
    NodeSummit,               // the hero climb's summit (a turnaround loop round the top)
    NODE_TYPES
};
const char* nodeTypeName(int t);

// The shape of the land (Endless Watopia): an island ringed by ocean (the default), two or
// three islands across shallow sounds, or the classic landlocked region.
enum WorldTopology : uint8_t { TopoIsland = 0, TopoArchipelago = 1, TopoContinental = 2, TOPOLOGIES = 3 };
const char* topologyName(int t);
// Climate presets. The first four keep the numbering of the original presets (saved worlds and
// prefs carry the number): 0 lets the seed decide, as an island mix (windward lush, leeward
// arid, alpine peak, coast), 1 temperate, 2 desert, 3 alpine / nordic (cold), then two new ones.
enum ClimatePreset : uint8_t {
    ClimateIslandMix = 0,
    ClimateTemperate = 1,
    ClimateDesert = 2,
    ClimateAlpineNordic = 3,
    ClimateMediterranean = 4,
    ClimateTropical = 5,
    CLIMATES = 6
};
const char* climateName(int c);
constexpr float SEA_LEVEL = 0.f;

struct Params {
    uint32_t seed = 1;
    float size = 10240.f;      // metres, square, centred on the origin
    float cell = 0.f;          // grid spacing (m); 0 picks it from the size (5 km: 5 m, 10 km: 10 m)
    float erosion = 1.f;       // droplet budget scale (0 = none)
    bool roads = true;
    float aridity = 0.f;       // -1 wetter .. +1 drier than the seed's own climate
    int climate = 0;           // ClimatePreset
    int topology = TopoIsland; // WorldTopology
};

struct RiverPt { float x, z, level, half, depth, q; };
struct River {
    std::vector<RiverPt> pts;
    int into = -1;             // river it joins (or -1: a lake or the map edge)
    bool dry = false;          // a wash: a channel that only runs after storms
};
struct Lake {
    float level = 0, area = 0, depth = 0;
    float cx = 0, cz = 0;
    bool full = false;         // spills (has an outflow)
    bool playa = false;        // dry salt flat
    bool pond = false;         // marsh pool
};
struct Town { float x = 0, z = 0, y = 0; int rank = 1; std::string name; };
struct Poi {
    float x = 0, z = 0, y = 0;
    NodeType type = NodeLandmark;
    int node = -1;
    std::string name;
};
struct RoadPt { float x, z, y; uint8_t kind = 0; uint8_t cls = RoadSecondary; uint8_t surface = SurfAsphalt; };   // kind: 0 land, 1 tunnel, 2 bridge
struct Bridge {
    float x, z, roadY, level, span, width, hx, hz;
    int road = -1, i0 = 0, i1 = 0;   // the stretch of road it carries (points i0..i1)
};
struct Tunnel { int road = -1, i0 = 0, i1 = 0; };
// What a road is for (set by the staged builder; the pruners never remove protected roads)
enum RoadFlag : uint8_t {
    RoadProtected = 1,         // part of a designed climb / loop: never pruned as a spur
    RoadCoastal = 2,           // the flat coastal / basin tempo ring (stage A)
    RoadClimb = 4,             // the hero switchback ascent (stage B)
    RoadSummitLoop = 8,        // the turnaround loop round the summit (stage B)
    RoadGravelSector = 16,     // the white-road gravel sector (stage D)
    RoadTempoLoop = 32,        // the flat tempo loop through the hub (stage A)
};
struct Road {
    std::vector<RoadPt> pts;
    int cls = RoadSecondary;   // RoadClass: 0 primary, 1 secondary, 2 lane, 3 gravel
    int a = -1, b = -1;        // graph nodes at the ends
    float length = 0;
    uint8_t flags = 0;         // RoadFlag bits
    uint8_t surface = SurfAsphalt;   // the edge's surface (the whole road between junctions)
    std::vector<std::pair<float, float>> cross;   // generation only: river crossings (distance along, half width)
};

// ---- the cycling layer: named timed segments and curated routes, baked into every seed
enum SegmentKind : uint8_t { SegSprint = 0, SegKom = 1, SegGravel = 2, SegCobble = 3, SegLap = 4, SEGMENT_KINDS = 5 };
const char* segmentKindName(int k);
struct WorldSegment {
    uint32_t id = 0;           // deterministic: seed + road anchors
    SegmentKind kind = SegKom;
    std::string name;          // "Monte Sol KOM", "Bayfront Sprint"
    std::string category;      // "HC", "Cat 1".."Cat 4", "Sprint", "Gravel", "Cobbles"
    std::vector<int> roads;    // ordered road ids
    std::vector<uint8_t> fwd;  // 1: along the road a -> b
    int startPt = 0, endPt = 0;   // point index on the first / last road
    float lengthM = 0, gainM = 0, avgGradePct = 0, maxGradePct = 0;
    float sx = 0, sz = 0, ex = 0, ez = 0;   // start / finish positions (gantries)
    float sy = 0, ey = 0;
    struct Hairpin { float distM, x, y, z, nextGradePct; int numFromTop; };
    std::vector<Hairpin> hairpins;
};
enum RouteArchetype : uint8_t { RouteFlat = 0, RouteCrit = 1, RouteRolling = 2, RouteGravel = 3, RouteSummit = 4, RouteFondo = 5, ROUTE_ARCHETYPES = 6 };
const char* routeArchetypeName(int a);
struct WorldRoute {
    uint32_t id = 0;
    RouteArchetype archetype = RouteRolling;
    std::string name;          // "Coral Bay Tempo"
    std::string subtitle;      // "Flat coastal loop · 2 sprints"
    std::vector<int> roads;    // ordered road ids (a road may repeat: out and back to a summit)
    std::vector<uint8_t> fwd;
    int startNode = -1;
    bool isLoop = true;
    float distanceM = 0, gainM = 0, maxGradePct = 0;
    float asphaltFrac = 1.f;
    float difficulty = 0;      // 1..5
    std::vector<int> segmentIds;   // indices into Map::segments, in riding order
};
struct Node {
    float x = 0, z = 0, y = 0;
    std::vector<int> roads;
    int town = -1;
    NodeType type = NodeJunction;
    int poi = -1;
};

struct Sample {
    float h = 0;
    float water = -1e9f;       // water surface (dry where below h)
    float flowX = 0, flowZ = 0;
    float waterW = 0;          // river width (lakes 1e3)
    float bank = 0, bankLevel = -1e9f;
    float wet = 0;             // damp ground: streams, marsh, washes (0..1)
    float sediment = 0;        // fresh deposits, wash beds, playas (0..1)
    float road = 1e4f, roadY = 0;  // nearest road of the network (not counting tunnels)
    float tunnel = 1e4f;           // nearest tunnel centreline
    int roadCls = -1;
    uint8_t roadSurface = SurfAsphalt;
    float roadHalfW = 3.6f;
    float moist = 0.5f;        // soil moisture (0 dry .. 1 wet)
    float sand = 0;            // loose sand at the surface (dunes, washes, playas)
    float temp = 10;           // mean annual temperature (C)
    float w[BIOMES] = {};      // biome weights (sum 1)
};

struct GenStats {
    double ms[10] = {};
    int droplets = 0, rivers = 0, lakes = 0, playas = 0, towns = 0, pois = 0, roads = 0, bridges = 0, tunnels = 0;
    float roadKm = 0, tunnelKm = 0;
    // road engineering, measured against the natural ground before the land was formed to the roads
    float cutFillP95 = 0, cutFillMax = 0;   // |road - natural ground| over land points (m)
    float minRadius = 0;                    // smallest centreline radius away from junctions (m)
    int dryViaducts = 0;                    // bridges with no water under them
    int hairpins = 0;                       // on the hero climb
    float heroGain = 0, heroLength = 0;     // the hero climb
    float coastalKm = 0, gravelKm = 0;      // stage A ring, stage D sector
};

class Map {
public:
    Params params;
    int n = 0;                 // grid points per side
    float cell = 20, x0 = 0, z0 = 0;
    // grids (n x n, row-major z then x)
    std::vector<float> h;      // final carved height
    std::vector<float> temp, precip;   // C, mm/yr
    std::vector<float> moist;  // soil moisture 0..1
    std::vector<float> q;      // discharge (m3/s)
    std::vector<float> sand;   // 0..1
    std::vector<int16_t> lakeId;
    std::vector<uint8_t> wash; // dry channel beds
    // biome weights on a coarse grid (cn x cn, spacing ccell)
    int cn = 0;
    float ccell = 80;
    std::vector<std::array<float, BIOMES>> biome;
    float windX = 1, windZ = 0;
    float snowLine = 2500;     // mean height of the 0 C isotherm
    // the sea (island and archipelago worlds): every cell below seaLevel that is open to the
    // map edge is ocean; outside the map the seabed runs on at -18 m to the horizon
    bool hasOcean = false;
    float seaLevel = SEA_LEVEL;
    std::vector<uint8_t> ocean;    // n x n: 1 = sea
    std::vector<float> coast;      // cn x cn (coarse grid): distance to the coast, + inland, - offshore (m)
    float heroX = 0, heroZ = 0, heroH = 0;   // the hero summit (a broad dome at the top of the massif)
    bool hasHero = false;

    std::vector<River> rivers;
    std::vector<Lake> lakes;
    std::vector<Town> towns;
    std::vector<Poi> pois;
    std::vector<Road> roads;
    std::vector<Node> nodes;
    std::vector<Bridge> bridges;
    std::vector<Tunnel> tunnels;
    std::vector<WorldSegment> segments;
    std::vector<WorldRoute> routes;
    GenStats stats;
    // generation only (not saved): the shallow sounds between islands, which roads may bridge
    struct Strait { float ax, az, bx, bz, half; };
    std::vector<Strait> straits;           // (direction: along the channel)
    std::vector<uint8_t> straitMask;       // n x n: cells of the sounds
    std::vector<std::pair<float, float>> tempoWay;   // the flat tempo loop's places, in order (hub first)

    // ---- queries (thread-safe once built)
    float grid(int i, int k) const { return h[size_t(k) * n + i]; }
    float height(float x, float z) const;              // smooth (bicubic) grid height (seabed beyond the map on ocean worlds)
    bool isOcean(float x, float z) const;              // open sea here (always beyond the edge of an ocean world)
    float coastDistance(float x, float z) const;       // rough distance to the coast (+ inland, - offshore; 1e4 without an ocean)
    Sample sample(float x, float z) const;             // everything, with fine detail
    void biomeAt(float x, float z, float w[BIOMES]) const;
    float roadNearest(float x, float z, float& px, float& pz, float& py, int* cls = nullptr) const;
    std::vector<Bridge> bridgesNear(float x, float z, float r) const;
    bool inside(float x, float z, float margin = 0) const;
    // A loop on the network about targetKm long, starting near (sx, sz). Points every ~4 m.
    std::vector<RoadPt> loop(float targetKm, uint32_t seed, float sx, float sz, std::string* name = nullptr) const;

    bool save(const std::string& path) const;
    bool load(const std::string& path);
    void index();              // spatial hashes (after generate / load)

    // river pieces and road pieces bucketed by 64 m cell
    struct Ref { int a, b; };
    std::unordered_map<int64_t, std::vector<Ref>> riverCells, roadCells;
    std::unordered_map<int64_t, std::vector<int>> bridgeCells;
};

using Progress = std::function<void(const char* stage, float frac)>;
std::shared_ptr<Map> generate(const Params& p, const Progress& progress = {});

// version of the generator (cache files carry it)
constexpr int VERSION = 23;

}  // namespace wmap
