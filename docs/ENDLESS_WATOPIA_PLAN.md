# Endless Watopia — Architectural Transition Plan

> **Goal:** Transform CoreRay’s procedural world and road generator from a *realistic rural countryside map* into an **endlessly varied, Watopia-grade indoor cycling world engine**—capable of producing infinite, deterministic, multi-biome cycling islands with curated routes, timed segments, and rich training variety—**while strictly preserving natural, unbutchered landscapes and civil-engineered, cycling-friendly roads.**

---

## 1. Core Design Philosophy: *Geology Creates Cycling, Never Bulldozers*

Real-world cycling paradises—**Mallorca, Tenerife, Corsica, Gran Canaria, Madeira, and Hawaii’s Big Island**—naturally deliver every functional cycling experience Watopia offers inside a compact ~10–15 km footprint without a single unnatural polygon:

| Cycling Need | Naive "Theme-Park" Mistake (Avoid) | Natural Geological Solution (CoreRay) |
| :--- | :--- | :--- |
| **Dead-Flat Tempo / TT / ERG Loop** | Bulldozing a flat trench across rolling hills with sheer retaining walls | **Coastal alluvial plains, sheltered bay terraces, and dry leeward basins** shaped organically in Stage 1 relief |
| **Hero HC / Cat 1 Switchback Climb** | Forcing a tight zigzag staircase straight up a sheer noise cliff | **Broad-flanked massif ridges (`14–28%` shoulder slopes)** climbed via contour-hugging civil-engineered switchbacks (`R >= 22 m`) to a natural saddle or summit dome |
| **Multi-Biome Contrast in One Ride** | Hard polygonal Voronoi biome walls pasted onto a flat heightmap | **Island orographic meteorology**: moist ocean air rains out on windward forested valleys, dries into a leeward rain-shadow desert/badlands basin, cools up the alpine ridge, and meets sandy/limestone coasts |
| **Punchy Race Kickers (Cat 3/4)** | Stamping arbitrary speed-bump cones along roads | **Incised river valleys, foothill spurs, and coastal headlands** naturally rising `60–180 m` between valley crossings |
| **Gravel / Strade Bianche Loop** | Randomly flickering asphalt/dirt patches mid-road | **Coherent country tracks** laid across natural forest benches, rolling meadows, or dry mesa plateaus |
| **Zero Invisible Map Borders** | Hitting a square edge `240–900 m` from the border | **Island / Archipelago topology** surrounded by open ocean with continuous bathymetry and horizon water |

### The 6 Non-Negotiable Anti-Butchering Invariants

Every phase and every seed must pass automated verification against these invariants:

1. **Terrain-First Flatness:** Flat corridors are *discovered* across naturally formed coastal plains, estuaries, and lowland basins—never carved out of hillsides.
2. **Strict Cut-and-Fill Budget:** For all land road points (`kind == 0`, outside tunnel portals and bridge approaches), target `p95(|roadY - naturalGroundY|) <= 1.8 m` and hard limit `<= 4.5 m`. Road verges taper back into terrain at realistic angle-of-repose batters (`1:1.5` rock, `1:2.5` soil).
3. **Rideable, Natural Curve Geometry:** Minimum horizontal centerline radius `R >= 22 m` on switchback hairpins (`R >= 35 m` on fast primary/coastal roads). No sharp V-kinks, no self-overlapping switchback ramps, and smooth vertical curvature (`d(grade)/ds` clamped so smart trainers never feel jagged "staircase" steps).
4. **Honest Bridges & Tunnels:** Bridges cross genuine water (rivers, narrow coves/estuaries, sheltered lagoons) or narrow ravines—no giant dry-land viaducts. Tunnels enter hillsides only where solid overburden exists (`>= 7.5 m`) with realistic cut-and-cover rock portals.
5. **Organic Biome Boundaries:** Every biome edge retains ragged domain-warped transitions driven by altitude, windward/leeward rain shadow, moisture, and distance to coast—distinct enough to feel unmistakable within a 30-minute ride, natural enough to look photographed.
6. **Edge-Cohesive Road Surfaces:** Road surface (`Asphalt`, `Cobble`, `Gravel`, `Dirt`) belongs to a whole road edge or named sector—never flickering back and forth mid-segment due to local biome noise.

---

## 2. Architecture Overview & Phase Roadmap

```mermaid
flowchart LR
    P1["Phase 1: Island Topology & Multi-Biome Meteorology (WorldMap, WorldSample, World, Shaders)"]
    P2["Phase 2: Archetype Road Engineering & Switchback Climbs (WorldRoads, Physics)"]
    P3["Phase 3: Watopia Gameplay Layer - Routes, KOMs, Sprints & Smart Roam (WorldMap, FreeWorldUi, RoamUi, World)"]
    P4["Phase 4: Biome Identity, Architecture & Skyline Anchors (Trees, Settlements, World)"]

    P1 --> P2
    P2 --> P3
    P1 --> P4
    P3 --> P4
```

### Target World Format & Scale

Watopia itself fits inside roughly **10 × 10 km** containing **~80–120 km** of tightly interlocking roads. CoreRay’s existing `10 km` mode (`cell = 10 m`, `n = 1025`) hits that exact sweet spot for generation speed (`~4–6 s`), chunk streaming, and ride density.

| World Size | Topology Default | Target Road Network | Ideal Use Case |
| :--- | :--- | :--- | :--- |
| **6 km ("Compact Island")** | Island | `35–55 km` of road | Fast generation, dense crit & punchy hill loops |
| **10 km ("Watopia Scale" — Default)** | Island / Archipelago | `75–115 km` of road | Full commercial playground: flat TT loop + HC climb + gravel + 45–60 km fondo |
| **16–20 km ("Grand Region")** | Archipelago / Continental | `120–180 km` of road | Epic multi-pass endurance rides & classic continental valleys |

---

## 3. Phase 1 — Natural Island Geomorphology & Multi-Biome Meteorology

**Primary files:**
- `src/world/WorldMap.h`
- `src/world/WorldMap.cpp`
- `src/world/WorldInternal.h`
- `src/world/WorldSample.cpp`
- `src/Terrain.cpp`
- `src/World.cpp`
- `src/Shaders.h`
- `src/MapPreview.cpp`
- `src/MiniMapBake.cpp`

### 1.1 Sea Level, Organic Island Mask & Bathymetry

Currently `WorldMap.cpp` floors all terrain at `macro >= 18.f` inside a landlocked square (`WorldMap.cpp:205`). We introduce a clean sea level (`SEA_LEVEL = 0.0f`) and a `WorldTopology` parameter:

```cpp
// src/world/WorldMap.h
enum WorldTopology : uint8_t {
    TopoIsland = 0,       // Main cycling island + 1-2 optional near-shore islets
    TopoArchipelago = 1,  // 2-3 islands across sheltered turquoise channels
    TopoContinental = 2,  // Classic landlocked valley/mountain region
};

enum ClimatePreset : uint8_t {
    ClimateIslandMix = 0,     // Default "Endless Watopia": windward lush + leeward arid + alpine peak + coast
    ClimateMediterranean = 1, // Warm coastal cliffs, scrub/cypress hills, dry limestone ridges
    ClimateTemperate = 2,     // Lush green valleys, boreal highlands, alpine crest
    ClimateDesert = 3,        // Red-rock canyons, flat desert basin, high arid mesas, coastal oasis
    ClimateAlpineNordic = 4,  // Glacial fjords, pine valleys, snow-capped peaks
    ClimateTropical = 5,      // Volcanic ridges, emerald jungle valleys, sandy palm bays
};
```

**How to build natural, non-circular coastlines (`Gen::relief()`):**
- **Multi-lobe organic landmass:** Instead of a circular radial falloff, construct the island footprint from **3–4 overlapping domain-warped geological lobes** (an elongated highland massif lobe, a broad low-lying coastal plain lobe on the sheltered side, a dramatic headland peninsula, and optionally 1 small offshore islet separated by a `120–300 m` shallow strait for a natural coastal bridge/causeway).
- **Natural bathymetry (`h < 0`):** Seafloor descends smoothly from `0 m` at the shoreline to `-2.5 m` across shallow turquoise bays/sandbars and down to `-18 m` offshore. Because `FS_WATER` already computes Beer-Lambert depth absorption (`water - h`), realistic underwater bathymetry gives glowing turquoise lagoons and deep ocean blue automatically.
- **Asymmetric Coastal Profiles (No Uniform Ring):**
  - **Alluvial Coast (40–60% of shoreline):** Gentle marine terrace rising smoothly from `0 m` beach to `3–14 m` elevation over `350–900 m` inland (`slope <= 0.018`). Produces natural sandy beaches and an effortless **dead-flat coastal cycling plain**.
  - **Headland / Cliff Coast (20–35% of shoreline):** Where a mountain spur meets the sea, slopes steepen into rocky coastal bluffs (`30–110 m`) with a natural mid-slope coastal bench or inland saddle behind it.
  - **Sheltered Cove / Estuary (15–25% of shoreline):** Where the primary trunk river meets `SEA_LEVEL`, carving a wide tidal estuary/bay that forms a dramatic natural harbor for the main Hub Town.

### 1.2 Geologically Authentic Relief Composition (Built for Natural Roads)

To guarantee both stunning scenery and cycling-friendly road corridors **without bulldozing**, `Gen::relief()` composes 4 physical landforms cleanly before erosion:

1. **Primary Massif with Climbable Shoulders (`480–900 m` on 10 km):**
   - Built from a wandering tectonic/volcanic spine plus 2–3 **broad radial spur ridges** (`width = 700–1300 m`) descending gradually toward the lowlands at an average flank slope of **`14–26%`**.
   - Crucially, high-frequency ridged noise (`r2`) is damped slightly on the *lower/mid climb shoulders* while staying crisp on dramatic ridge crests and summit peaks—so mountain silhouettes look sharp and alpine, while the shoulders remain clean enough for civil-engineered `6–9%` switchbacks with `< 3 m` cut-and-fill.
   - Give the primary summit (or a dramatic high saddle just below the jagged peak) a **broad natural dome/knoll (`radius ~65–95 m`, local slope `< 9%`)** so a summit turnaround loop sits effortlessly on natural ground instead of hanging off a knife-edge spike.
2. **Broad Lowland Alluvial / Basin Plain (`3–22 m`, slope `< 1.5%`):**
   - Replaces the current steep `+115 m` macro tilt + `±28 m` lowland fbm bumps (`WorldMap.cpp:167–169`) inside the coastal/basin lobe with a genuinely gentle alluvial gradient (`+18–35 m` over `5 km`, `±4 m` gentle swells).
   - Gives every seed a natural, un-bulldozed **flat tempo & sprint corridor (`6–14 km`)** along the coast and lower river valley.
3. **Foothill Rollers & Secondary Ridge (`80–240 m`):**
   - Organic rolling spurs between the massif and the coastal plain, naturally cut by tributaries into **punchy `0.8–2.5 km` Cat 3/4 hills** (`5–8.5%`).
4. **Leeward Bench / Dry Basin (`15–90 m`):**
   - Behind the main massif (downwind of `windX, windZ`), a flatter rain-shadow plain / steppe / badlands bench forms naturally—giving a fast desert/canyon flat (*Tempus Fugit* role) or rolling gravel sector (*Strade Bianche* role) right next to the mountain range.

### 1.3 Hydrology Integration with Sea Level (`WorldMap.cpp`, `WorldSample.cpp`, `World.cpp`)

- **Clean Ocean Drainage:** In `flood()`, `discharge()`, and `rivers()`, all cells with `h <= SEA_LEVEL` act as infinite-capacity zero-elevation ocean sinks (`seaMask`). Priority-flood drains from the entire coastline inward rather than only the square map perimeter!
- **Estuaries, Not Abrupt Walls:** Rivers stop cleanly at `SEA_LEVEL`, flaring naturally at the mouth where channel floor meets bathymetry (`level = max(SEA_LEVEL, ...)`).
- **Ocean Water Sampling (`WorldSample.cpp`):**
  - If `M.hasOcean` and `s.h < SEA_LEVEL + 0.05f` (and not inside an inland perched lake above sea level), set `s.water = SEA_LEVEL`, `s.waterW = 1e4f` (distinct from rivers/lakes so `FS_WATER` can render subtle ocean swell ripples, coastal shore break foam, and deep-sea color).
  - Outside map bounds (`!M.inside(x, z)`), smoothly taper seabed to `-18 m` with `water = SEA_LEVEL` so `World.cpp` renders an **endless ocean horizon** in every direction instead of floating in a void or stopping at a square edge!
- **Coastal Beaches (`surfaceFields`):** Add `dwSea` (distance to coastline) chamfer alongside `dwLake`; low-slope shorelines (`slope < 0.14`) within `18–35 m` of sea level automatically gain golden/warm coastal sand (`M.sand`), while steep coastal bluffs (`slope >= 0.22`) expose clean coastal rock/limestone without artificial sand aprons.

### 1.4 Island Microclimate & Multi-Biome Contrast (`WorldMap.cpp`)

To achieve Watopia’s signature **3–4 distinct biomes inside a 10 km ride** *physically*:
- **Stronger Island Orographic Rain Shadow:** In `ClimateIslandMix`, tune `ko` (orographic condensation) and downwind drying (`down / ds`) so windward slopes receive `1500–2400 mm/yr` (lush **Forest / Meadow**), while the leeward side behind the `600–900 m` massif drops sharply to `160–380 mm/yr` (warm **Steppe / Savanna / Badlands / Dunes**).
- **Compressed Island Lapse Rate:** Slightly strengthen `effLapse` on 6–10 km islands (`~0.0095–0.0115 °C/m` with warm sea-level `tsea = 15–19 °C`) so coastal plains feel sunny and warm, mid-elevations transition through temperate/boreal woods, and `> 550–750 m` peaks reach crisp **Alpine rock & snow**—all physically correlated with altitude and wind!
- **Sharper Biome Softmax Exponent:** Increase the Whittaker exponent in `biomes()` (`WorldMap.cpp:341`) from `1.6f` to `2.2–2.6f` (while keeping `biomeWarp` organic). Transitions stay natural and ragged, never muddy grey-brown soups across the whole map.

### 1.5 MapPreview & MiniMap Ocean Support (`MapPreview.cpp`, `MiniMapBake.cpp`)

- Update `MapPreview.cpp` to clamp the 3D block skirt cleanly around `SEA_LEVEL`, shade ocean water by true bathymetric depth (turquoise bays -> deep marine blue) with a crisp white coastline shoreline contour, and extend `MiniMapBake.cpp` with matching coastal bathymetry & contour styling.

---

## 4. Phase 2 — Cycling-Friendly, Non-Destructive Road Engineering

**Primary files:**
- `src/world/WorldRoads.cpp`
- `src/world/WorldSample.cpp`
- `src/world/WorldMap.h`
- `src/core/Physics.h` & `src/core/Engine.cpp`

### 2.1 Hub-and-Cloverleaf Site Placement (Natural Geography -> Natural Hub)

Instead of uniform random town scatter, anchor the island’s settlement hierarchy to real geography:
1. **Harbor Hub Town (`rank = 2`, guaranteed 1st site):** Placed on flat coastal ground (`h = 3–15 m`, `slope < 0.04`) near the primary river estuary or main sheltered bay, centrally positioned between the flat plain and valley mouth. Acts as the natural "Downtown" where flat, rolling, gravel, and alpine loops converge.
2. **Coastal / Basin Villages (`2–4` sites):** Placed around the flat coastal plain and opposite bay/leeward flat so the coastal tempo ring links real destinations.
3. **Inland Valley Villages & River Crossings (`3–5` sites):** Placed along river terraces and foothill benches to anchor rolling loops and Cat 3/4 climbs.
4. **Hero Summit Site (`NodeSummit`, 1–2 sites):** Explicitly selects the highest *climbable* mountain dome or major saddle (`prominence >= 350 m` on 10 km, flank climbability score high, natural flat knoll/shoulder at top).
5. **High Passes (`NodePass`), Coastal Headland Viewpoints (`NodeViewpoint`), and Interior Gravel Landmarks (`NodeLandmark`).**

### 2.2 Staged Archetype Road Construction

Replace the single-pass Delaunay graph with **5 purposeful engineering stages** inside `buildRoads()`, reusing CoreRay’s proven `lay()` / `R.roadOf` sharing so junctions form naturally without duplicate parallel roads:

```mermaid
flowchart TD
    A["Stage A: Coastal / Alluvial Flat Loop (Primary, <= 1.8% target, <= 3% cap)"] --> B["Stage B: Hero Summit Switchback Ascent + Teardrop Turnaround Loop (Secondary, steady 6-9.5%)"]
    B --> C["Stage C: Valley Spine & Rolling Race Loops (Primary/Secondary, Cat 3/4 kickers)"]
    C --> D["Stage D: Coherent Gravel / White-Road Loop (RoadGravel, 4-12 km continuous off-road)"]
    D --> E["Stage E: Dead-End Closing, Protected Summit Loops & Anti-Butchering Validation"]
```

#### Stage A — Flat Coastal / Tempo Corridor (`RoadPrimary`)
- Custom `RoadProfile` (`ProfFlat`): `gs = 0.015`, `gmax = 0.032`, `gc = 0.035`, very high `climbW = 35.0`, low `turnW`, strong preference for coastal elevation `2–18 m` and flat basin cells (`slope < 0.05`).
- Routes a sweeping loop linking the Harbor Hub -> Coastal/Basin Villages -> back to Hub, using clean low bridges across river estuaries or narrow coves (`span <= 180 m`).
- **Naturalness guarantee:** Because Stage 1 shaped the alluvial plain/bay naturally, A* simply glides along the natural contour with near-zero cut-and-fill (`< 1.2 m`).

#### Stage B — Civil-Engineered Hero Switchback Ascent + Summit Turnaround Loop
This directly fixes the three current issues in `WorldRoads.cpp` (high `climbW` avoiding peaks, `hairpins > 3` rejection at lines `1113–1117`, and spur-pruning deleting mountain climbs at lines `1604–1671`):

1. **Progressive Contour-Band Switchback Router:**
   - Standard 2D A* struggles to generate clean switchbacks because turning 180° back across a hillside without crossing itself requires heading awareness.
   - Instead, climb from a chosen valley foothill anchor up to the `NodeSummit` using a **heading-aware state-space A*** (`state = (coarseCell, dir8)` on a 20 m climb lattice inside the mountain corridor, fast because the search box is bounded to ~`2.5 × 2.5 km`):
     - **Target grade band:** Lowest cost at **`6.0% – 8.5%`** (rhythmic cycling climb!), penalized below `3%` (prevents pointless flat meandering) and heavily penalized above `10.5%` (hard cap `12%`).
     - **Natural Terrain Respect (No Cliff Gouging):** Strictly forbids cells where local terrain cross-slope `> 0.52` (`~27°`)—so the road *never* cuts a massive notch into a sheer cliff face; it stays on natural ridge flanks and gentle shoulders!
     - **Clean Hairpin Mechanics:** Turning `135°–180°` is **permitted** (not banned!) ONLY on gentler bench/shoulder cells (`slope < 0.34`) and only after traveling at least `>= 180 m` since the previous hairpin, enforcing a **minimum vertical & horizontal separation** (`>= 45 m` planimetric clearance from prior climb path, except at the apex turn) so stacked switchback tiers never collide or carve into each other!
2. **Natural Summit Turnaround Loop (Zero Dead Ends, Zero Mountain Scarring):**
   - At the `NodeSummit` knoll (`radius ~45–65 m`), synthesize a smooth closed **teardrop / roundabout turnaround loop** hugging the local terrain contour around the summit overlook/monument.
   - Mark the summit climb + turnaround loop edges with `road.flags |= RoadProtected` so the dead-end/spur pruner (`WorldRoads.cpp:1636–1672`) **never deletes them**.
   - Result: Riders climb 5–10 km of gorgeous, rhythmic, terrain-hugging alpine switchbacks, cross the summit KOM arch, glide around the scenic overlook loop, and descend without needing a destructive second road blasted down the back cliff! (If a natural mountain *pass* has gentle flanks on both sides, Stage C still builds a classic through-pass over it.)

#### Stage C — Valley Spine, Rolling Loops & Punchy Kickers
- Connect remaining villages, inland river crossings, and natural passes (`NodePass`) via Delaunay + loop-quality scoring (existing `WorldRoads.cpp` strength!).
- Ensure at least **2–3 punchy rolling loops** connect back into the Harbor Hub with `1.0–2.5 km` Cat 3/4 hills (`5–8.5%`)—giving racers breakaway terrain and bridging the flat zone to the alpine foothills.

#### Stage D — Coherent Gravel / White-Road Sector (`RoadGravel`)
- Select a scenic interior forest valley, highland bench, or leeward dry mesa (`4–12 km` loop or chord between two paved junctions) and route a dedicated `RoadGravel` loop with `gmax = 0.115`, soft grades, and scenic river/ridge preference.
- Every gravel branch meets paved roads cleanly using CoreRay’s existing **squared-off hard-cut junctions**.

### 2.3 Cycling-Grade Horizontal & Vertical Smoothing + Anti-Butchering Clamp

After graph topology is finalized (`WorldRoads.cpp:1675+`), add a dedicated **Cycling Geometry Polish Pass**:

1. **Minimum-Radius Arc / Clothoid Horizontal Smoothing:**
   - Replace sharp polyline corners (especially on switchback hairpins and A* 32-dir steps) with smooth circular-arc / Catmull-Rom blends guaranteeing centerline radius **`R >= 22 m`** on climbs/lanes and **`R >= 35 m`** on fast primary roads.
   - Verify no two non-adjacent road edges are pushed closer than `18 m` horizontally during smoothing.
2. **Smooth Vertical Profile + Cut-and-Fill Compliance:**
   - First apply a cycling-comfort vertical curvature filter (eliminating rapid `< 20 m` grade oscillations that feel noisy on smart trainers, limiting grade rate-of-change `|dg/ds| <= 0.0012 / m`).
   - Then run a **terrain-hug compliance clamp**: wherever `|roadY - naturalGroundY| > 3.5 m` (outside bridges/tunnels), relax `roadY` back toward natural ground within the class grade cap; if an optional non-backbone edge still violates `> 5.5 m` cut/fill for `> 40 m` (meaning it would scar a cliff), either convert that span cleanly into a rock tunnel (if overburden `>= 7.5 m`) or drop that optional shortcut!
3. **Natural Verge Grading (`WorldRoads.cpp:1915`, `WorldSample.cpp:352`):**
   - Scale the terrain cut-and-fill blend radius dynamically by local cut depth (`blendOut = clamp(12.f + abs(cut) * 2.8f, 14.f, 38.f)`) so shallow lowland roads leave surrounding ground virtually untouched (`14 m`), while hillside bench roads slope smoothly at a natural soil/rock angle of repose instead of forming sharp vertical ditches.

### 2.4 Edge-Level Surface Cohesion & Real Rolling Resistance

- **Clean Surface Rules:** Replace the per-point biome-weight flip (`WorldRoads.cpp:2000–2005`) with **edge-level surface assignment**:
  - `RoadPrimary` & `RoadSecondary`: `SurfAsphalt` end-to-end (with optional intentional `SurfCobble` strictly inside major historic town squares or explicitly designated **Cobbled Berg** kicker edges).
  - `RoadLane`: cohesive `SurfAsphalt` or cohesive `SurfGravel` across the entire edge between junctions (determined by edge average biome/role—zero mid-road flickering!).
  - `RoadGravel`: cohesive `SurfGravel` (arid/alpine/rocky) or `SurfDirt` (forest/lush valley) for the full sector.
- **Physics Integration (`src/core/Physics.h`, `src/core/Engine.cpp`):**
  - Sample `RoadPt::surface` under the rider to modulate effective rolling resistance `crr`:
    - `SurfAsphalt`: `0.0040` (baseline)
    - `SurfCobble`: `0.0062` (subtle realistic cobble drag + optional gentle audio/camera micro-rumble)
    - `SurfGravel`: `0.0078`
    - `SurfDirt`: `0.0092`

---

## 5. Phase 3 — The "Watopia" Cycling Gameplay Layer

**Primary files:**
- `src/world/WorldMap.h`
- `src/world/WorldRoads.cpp` (or new `src/world/WorldCycling.cpp`)
- `src/world/WorldSample.cpp` (binary `.wmap` serialization)
- `src/FreeWorldUi.cpp`
- `src/MapPreview.cpp`
- `src/RoamUi.cpp`
- `src/RideUi.cpp`
- `src/World.cpp` & `src/Shaders.h`
- `src/core/Db.h` & `src/core/Db.cpp`

### 3.1 First-Class `WorldSegment` Table (Baked Into Every Seed)

Every generated `wmap::Map` automatically discovers and persists permanent named cycling segments:

```cpp
// src/world/WorldMap.h
enum SegmentKind : uint8_t {
    SegSprint = 0,       // 250-500 m flat fast straightaway
    SegKom = 1,          // Categorized climb (HC, Cat 1..4)
    SegGravel = 2,       // Named unpaved gravel/dirt sector (>= 800 m)
    SegCobble = 3,       // Named cobbled climb or town sector (>= 400 m)
    SegLap = 4,          // Closed crit / volcano-style lap circuit
};

struct WorldSegment {
    uint32_t id = 0;          // Deterministic hash of world seed + road anchors
    SegmentKind kind = SegKom;
    std::string name;         // Biome-matched name, e.g. "Monte Sol KOM", "Bayfront Sprint"
    std::string category;     // "HC", "Cat 1".."Cat 4", "Sprint", "Gravel"
    std::vector<int> roads;   // Ordered road IDs along the segment
    std::vector<uint8_t> fwd; // Direction per road
    int startPt = 0, endPt = 0;
    float lengthM = 0, gainM = 0, avgGradePct = 0, maxGradePct = 0;
    // Optional switchback marker coordinates (index along segment + world pos) for HC/Cat 1 climbs
    struct Hairpin { float distM, x, y, z, nextGradePct; int numFromTop; };
    std::vector<Hairpin> hairpins;
};
```

**Deterministic Auto-Detection Algorithm (`WorldCycling.cpp`):**
- **Sprints (`2–3` per 10 km world):** Scan `RoadPrimary` / coastal flat edges for straight (`maxCurvature < 0.008`), flat (`|grade| <= 1.6%`, `|netElev| <= 4 m`) spans of `300–500 m` located `>= 150 m` clear of major junctions. Rank by scenic visibility + distance separation; pick top 2–3.
- **KOM / QOM Climbs (`2–4` per 10 km world):**
  1. Always register the **Hero Summit Ascent** from the valley foothill junction up to the summit turnaround entry (`HC` or `Cat 1`), automatically identifying every hairpin apex (`turn > 110°`) to place reverse-numbered switchback signs (`Turn 14` → `Turn 1`)!
  2. Walk connected ascending chains across `Primary` / `Secondary` / `Lane` edges, feed their elevation profiles into CoreRay’s existing `detectClimbs()` (`src/core/Route.h:38`), and promote the top 2–3 non-overlapping Cat 2 / Cat 3 / Cat 4 climbs (preferring iconic mountain passes and punchy race kickers).
- **Gravel / Cobble Sectors (`1–2` per world):** Detect continuous `SurfGravel` / `SurfDirt` stretches `>= 1000 m` and `SurfCobble` climbs/stretches `>= 350 m`.

### 3.2 Auto-Synthesized Curated `WorldRoute` Catalog

Most indoor cyclists want to choose a clear ride objective (*"I have 45 minutes and want flat tempo"* or *"I want a 600 m climb"*) rather than manually clicking a blank road map—while retaining full freedom to deviate at any junction.

```cpp
// src/world/WorldMap.h
enum RouteArchetype : uint8_t {
    RouteFlat = 0,     // Coastal / Basin Tempo Loop
    RouteCrit = 1,     // Short Repeatable Flat/Fast Lap Circuit
    RouteRolling = 2,  // Valley Rollers & Race Kickers
    RouteGravel = 3,   // Mixed-Surface / White Roads Loop
    RouteSummit = 4,   // Hero Climb Challenge (Out-and-Summit or Summit-Loop-Return)
    RouteFondo = 5,    // Grand Multi-Biome Island Tour
};

struct WorldRoute {
    uint32_t id = 0;
    RouteArchetype archetype = RouteRolling;
    std::string name;          // e.g. "Coral Bay Tempo", "Mount Caldera Ascent"
    std::string subtitle;      // e.g. "Flat coastal loop · 2 sprints"
    std::vector<int> roads;    // Ordered road IDs (supports repeating for summit descent)
    std::vector<uint8_t> fwd;
    int startNode = -1;
    bool isLoop = true;
    float distanceM = 0, gainM = 0, maxGradePct = 0;
    float asphaltFrac = 1.f;   // 0..1 paved share
    float difficulty = 0;      // 1..5 stars via Route.h::difficultyScore()
    std::vector<int> segmentIds;
};
```

**Guaranteed Route Synthesizer (6 Curated Routes per 10 km Seed):**
Using constrained Yen/Dijkstra loop search over the road graph from the Harbor Hub (avoiding immediate U-turns except at protected summit turnaround loops):
1. **Flat Tempo Loop (`10–18 km`, `< 90 m` gain, `>= 90%` asphalt):** Traces the Stage A coastal/alluvial ring; includes at least 1 Sprint.
2. **Crit Circuit (`5–9 km`, `< 60 m` gain, repeatable lap):** Tightest clean loop near the Hub Town for interval sessions & fast lap races.
3. **Rolling Classic (`18–28 km`, `220–420 m` gain):** Links Hub → Foothills → 1–2 Cat 3/4 kickers → River bridges → Hub.
4. **Gravel Explorer (`12–22 km`, `>= 45%` gravel/dirt):** Links Hub → Stage D Gravel Sector → Hub.
5. **Hero Summit Challenge (`12–24 km`, `450–900 m` gain):** Hub → Hero Switchback Climb → Summit KOM Arch → Turnaround Loop → (optionally fast descent back to Hub, or summit finish).
6. **Grand Island Fondo (`35–60 km`, `750–1,400 m` gain):** Long perimeter + mountain pass + interior biomes loop touching all major zones.

### 3.3 Upgraded World & Route Picker UI (`FreeWorldUi.cpp`, `MapPreview.cpp`)

- Keep the existing seed / size / climate / 3D miniature layout in `FreeWorldUi.cpp`, and add a **Route List panel** right alongside/under the 3D miniature:
  - Lists the seed’s **6 Curated Routes** (with distance, elevation gain, surface bar, difficulty badge, mini elevation sparkline, and completion checkmark if ridden before) + a **"Free Roam (Pick any road)"** mode.
  - Selecting or hovering a `WorldRoute` highlights its **glowing colored path + Start/KOM/Sprint pins directly on the 3D `MapPreview` miniature**!
  - Riding a saved/shared world seed (`#4821 · 10 km · Island Mix`) always generates the **exact same 6 routes and KOM segments**, enabling fair apples-to-apples comparisons, personal records, and future community events.

### 3.4 Route-Guided Roaming, Cycling Turn Prompts & Mid-Road U-Turn (`RoamUi.cpp`, `App.h`)

- **Hybrid Guided Roam (Zwift Model):**
  - When riding a `WorldRoute`, `Roam` holds a cursor `routeStep` along `WorldRoute::roads`. At every upcoming junction (320 m out), `roamDefault()` selects the planned route branch automatically and displays a subtle **"ROUTE"** tag on that card.
  - If the rider presses Left/Right to take a different turn, `roam_.onRoute` smoothly transitions to free-roam mode without interrupting the ride, and continues dynamically appending roads!
- **Rich Junction Lookahead (`RoamUi::roamOptions()`):**
  - Upgrade `destination()` (`RoamUi.cpp:38–64`) to scan forward for **Segments (`KOM`, `Sprint`, `Gravel`)**, **POIs (`Pass`, `Summit`, `Viewpoint`, `Landmark`)**, and **Towns**, while accumulating `gainAhead` and dominant `surface` over the next `2–5 km` (or until the next major feature).
  - Display clear cycling cards:
    - **`LEFT — Mount Sol KOM · 4.8 km · +360 m (7.5%)`**
    - **`STRAIGHT — Coral Bay · 3.1 km · Flat · Sprint ahead`**
    - **`RIGHT — Cedar Trail · 5.4 km · Gravel`**
- **On-Demand Mid-Road U-Turn:**
  - Add a U-turn action (`U` key + compact HUD button) during any world ride. When triggered, splice a smooth turnaround curve (`~12 m` arc) into `mapPath_` and reverse along the current road back toward `fromNode`, rebuilding the `Course` tail cleanly (`Course::extendWorld`) and clearing/recomputing upcoming junction choices.

### 3.5 Physical In-World Cycling Furniture & Live Segment HUD (`World.cpp`, `Settlements.cpp`, `RideUi.cpp`, `Db.cpp`)

- **Tasteful, Grounded 3D Road Furniture** (clean modern cycling aesthetic, not neon clutter):
  - **Start / Finish, KOM & Sprint Gantries:** Clean timber-and-steel or brushed-aluminum overhead arch frames spanning `roadHalfWidth * 2 + 2 m`, color-coded subtly (Emerald = Start/Finish, Polka/Red-Orange = KOM, Electric Cyan = Sprint, Warm Amber = Gravel Sector).
  - **Painted Road Lines:** Crisp white/accent start & finish stripes rendered cleanly on the road ribbon (`FS_ROAD` or thin decal strips tucked `+0.015 m` above road surface).
  - **Distance Countdown Markers (`500 m`, `200 m`) & Switchback Turn Signs:** Small realistic European-style roadside markers placed `roadHalfWidth + 1.8 m` off the verge—on Hero climbs, each hairpin displays **`Turn N · Elev m · Next Grade %`**.
- **Live Segment HUD & PR Persistence (`RideUi.cpp`, `Db.cpp`):**
  - Approaching within `300 m` of a `WorldSegment` shows an unobtrusive top banner (*"Approaching Mount Sol KOM — 4.8 km · 7.5%"*).
  - Entering the segment starts a live split timer, distance remaining, live PR pace delta (stored in SQLite `Db` keyed by `(worldKey, segmentId)`), and summary toast on crossing the arch.

---

## 6. Phase 4 — Biome Visual Identity, Cultural Architecture & Skyline Anchors

**Primary files:**
- `src/Trees.h` & `src/Trees.cpp`
- `src/World.cpp`
- `src/Terrain.cpp`
- `src/Settlements.cpp`
- `src/world/WorldRoads.cpp`
- `src/Shaders.h`

### 4.1 Biome-Specific Flora & Natural Rock Tinting

Currently `Trees.h:11` only defines 6 temperate/boreal species (`Oak, Beech, Birch, Poplar, Spruce, Pine`). Add **4 lightweight procedural species** using the same instanced mesh pipeline:

| New Species | Silhouette / Mesh Style | Target Biomes |
| :--- | :--- | :--- |
| **`Palm`** | Gently curved segmented trunk + 7–9 arched frond quads | Warm Coastal beaches, Tropical bays, Oasis valleys |
| **`Cypress`** | Tall narrow columnar spire (Tuscan/Mediterranean roadsides) | Mediterranean hills, Scrub, warm Meadow margins |
| **`Acacia`** | Forked trunk + wide umbrella-flat foliage canopy | Savanna, warm Steppe |
| **`Cactus / AridScrub`** | Columnar ribbed saguaro/cardon + branching desert scrub | Dunes, Badlands, dry leeward flats |

- **Biome-Matched Rocks:** Pass local `geology` & `arid` vertex/instance tint into `VEG_ROCK0..5` so Badlands/Desert boulders match warm red-ochre sandstone, Coastal headlands show pale limestone, Alpine peaks show cool grey granite, and dark volcanic ridges show charcoal basalt.
- **Roadside Variety:** Slightly bias Cypress/Palm avenues near coastal towns and alpine pines near mountain passes—creating natural "sense of place" as you climb from sea level to snow line.

### 4.2 Biome-Matched Settlements & Regional Place Naming

- **4 Procedural Architecture Styles in `Settlements.cpp`** (driven by local biome weights at each Town/Village):
  1. **Coastal Harbor:** Sunlit white/cream plaster walls, blue or terracotta hipped roofs, harbor seawall, wooden piers & boathouses along the bay.
  2. **Alpine / Boreal:** Warm dark-timber gables, stone lower stories, steep dark slate roofs with wide eaves.
  3. **Arid / Mediterranean:** Ochre/sandstone walls, low-pitched terracotta tile roofs, flat-roofed courtyard houses, stone garden walls.
  4. **Temperate Rural:** Existing gabled stone/plaster cottages, village churches, and hedgerow farmsteads.
- **Regional Naming Pools in `WorldRoads.cpp`:** Replace uniform English names (`"Great Bramley"`, `"Alder Croft"`) with biome-aware name generators so places, passes, and KOMs sound authentic to their landscape (e.g., *Coral Cove / Porto Sol / Punta Brava* on warm coasts; *Col de Roche / Weissgrat Pass / Alpe Verde* in alpine zones; *Red Mesa / Arroyo Seco / Sunstone Flat* in deserts; classic English/Celtic names in temperate valleys).

### 4.3 Grounded Macro Sightline Landmarks

Give every 10 km island **2–3 tall, architecturally grounded skyline anchors** visible from 3–6 km away so riders naturally build a mental map of the island:
1. **Coastal Lighthouse** on the most prominent rocky headland overlooking the coastal loop.
2. **Summit Observatory / Mountain Refuge & Radio Mast** inside the Hero HC climb’s summit turnaround loop (visible rising above the valley as you warm up on the coastal flats!).
3. **Signature Trunk Estuary / Gorge Bridge** (upgraded steel arch or suspension cable-stay bridge span for the longest water crossing `>= 60 m`).

---

## 7. Data Format, Performance & Automated Verification Plan

### 7.1 Cache Versioning & Backward Compatibility

| Milestone | `wmap::VERSION` | New Serialized Fields in `Map::save/load` (`WorldSample.cpp`) |
| :--- | :---: | :--- |
| **Phase 1** | `20` | `params.topology`, `params.climate` expansion, `hasOcean`, `seaLevel` |
| **Phase 2** | `21` | `Road::flags` (`RoadProtected`, `RoadArchetype`), `NodeSummit`, edge-coherent surfaces |
| **Phase 3** | `22` | `std::vector<WorldSegment> segments`, `std::vector<WorldRoute> routes` |

Existing cached `.wmap` files with older versions are cleanly skipped and regenerated automatically by the existing `ver != VERSION` check (`WorldSample.cpp:469`).

### 7.2 Performance Budget (`10 km` Island, `cell = 10 m`, `n = 1025`)

| Stage | Target Budget | Strategy |
| :--- | :---: | :--- |
| Relief + Coastline + Microclimate + Landforms | `< 0.5 s` | Fully parallelized (`parallelFor`) |
| Erosion + Hydrology + River Carving | `< 2.5 s` | Existing SimpleHydrology budget; ocean cells skip droplet erosion (`~20–30%` faster on islands!) |
| Staged Roads (Coastal + Switchback + Valley + Gravel + Polish) | `< 1.8 s` | Bound heading-aware switchback A* strictly to the `~2.5 km` mountain box; reuse `R.roadOf` |
| Segment Detection + 6-Route Synthesis + Indexing | `< 0.2 s` | Graph has `< 250` nodes; Dijkstra/Yen runs in single-digit milliseconds |
| **Total First-Time Generation** | **`<= 5.0 s`** | Cached to disk immediately for instant `< 0.15 s` reloads |

### 7.3 Automated Quality Gates (`tests/world_tests.cpp` + `tools/world_map.cpp`)

Extend `world_tests` with a **20-seed Multi-Preset Stress Suite** asserting both **Natural Landscape Integrity** and **Watopia Cycling Completeness** on every build:

- **Natural Landscape Assertions (Anti-Butchering):**
  - `p95(|roadY - naturalGroundY|) <= 2.2 m` and `max <= 5.5 m` across all non-bridge, non-tunnel land points.
  - Minimum horizontal curve radius `R >= 18 m` everywhere (no sharp switchback kinks).
  - `0` dry-land viaducts, `0` bridges with terrain protruding through deck, `0` underwater roads (`roadY >= water + 0.8 m` on land).
  - `100%` of rivers terminate smoothly at sea level, a valid lake, or another river (zero square-edge cutoff waterfalls on Island/Archipelago maps).
  - `0` short mid-road surface flickers (`< 250 m` isolated surface change between junctions).
- **Cycling Function Assertions (Endless Watopia):**
  - `0` unlooped dead-end roads (every climb ends in either a through-pass or a valid summit turnaround loop).
  - Every `10 km` `IslandMix` seed generates:
    - `>= 3` distinct biomes each covering `>= 8%` of land area.
    - `>= 1` **Flat Loop Route** (`>= 8 km`, `p95(|grade|) <= 2.0%`, `gain/km <= 8 m/km`).
    - `>= 1` **Hero Summit KOM** (`>= 320 m` continuous elevation gain, `avgGrade` in `5.0–10.5%`, `maxGrade <= 13.0%`).
    - `>= 1` **Gravel / Unpaved Sector** (`>= 1.5 km` continuous).
    - `>= 5` curated `WorldRoute`s and `>= 4` timed `WorldSegment`s.
    - Total network length within `65–130 km`.
- **Visual Verification Workflow:**
  - Extend `tools/world_map` to render debug overlays for **coastlines/bathymetry**, **cut-and-fill heatmaps** (flagging any road point `> 3.5 m` off natural terrain in bright red), **switchback hairpins**, **KOM/Sprint segments**, and **curated routes**.
  - Capture headless in-game flythrough screenshots across 3+ seeds at: coastal flat bay road, Hero switchback climb & summit turnaround loop, biome transition boundary, gravel/asphalt hard-cut junction, and distant skyline vista.

---

## 8. Milestone Execution Plan & Key Risks

| Milestone | Scope | Key Deliverables | Main Technical Risk & Mitigation |
| :--- | :--- | :--- | :--- |
| **M1 — Island & Multi-Biome Foundation** | Phase 1 (`WorldMap`, `WorldSample`, `World`, `Shaders`, `MapPreview`, `MiniMapBake`) | Organic Island/Archipelago coastlines, bathymetry, endless ocean horizon, natural alluvial flats + climbable massif shoulders, `IslandMix` + themed presets | *Risk:* Coastal roads dipping underwater or rivers stalling at flat estuaries. *Mitigation:* Seafloor buffer `>= +1.8 m` for coastal road cells; monotone estuary bed gradient down to `-1.5 m` below sea level. |
| **M2 — Natural Cycling Roads & Hero Climbs** | Phase 2 (`WorldRoads`, `WorldSample`, `Physics`, `Engine`) | Harbor Hub placement, Flat Coastal Ring, Heading-Aware Switchback Climber + Summit Turnaround Loop, Coherent Gravel Loop, Min-Radius & Cut/Fill Polish, Surface `Crr` | *Risk:* Switchback tiers crowding or scarring steep ridges. *Mitigation:* Hard `slope <= 0.52` mask, `>= 45 m` tier separation, `R >= 22 m` smooth arcs, and automated cut/fill heatmap CI gate. |
| **M3 — Watopia Gameplay Layer** | Phase 3 (`WorldCycling`, `FreeWorldUi`, `MapPreview`, `RoamUi`, `RideUi`, `World`, `Db`) | Permanent `WorldSegment`s (KOM/Sprint/Gravel), 6 Curated `WorldRoute`s per seed, 3D miniature route preview, guided hybrid roam + rich turn cards + U-turn, physical arches/turn signs + PR persistence | *Risk:* Route synthesizer creating tangled figure-eights or awkward overlaps. *Mitigation:* Penalize repeated edges strictly (except protected summit descent), enforce clean junction turn angles, and validate route graph continuity in `world_tests`. |
| **M4 — Biome Identity & Skyline Anchors** | Phase 4 (`Trees`, `Settlements`, `WorldRoads`, `World`, `Shaders`) | 4 new flora species + biome rock tinting, 4 architectural settlement palettes + regional naming, Lighthouse / Summit Observatory / Signature Estuary Bridge | *Risk:* Asset bloat or chunk upload stutter. *Mitigation:* Keep all new trees/buildings procedural and instanced inside the existing `VEG_SETS` / `Settlements` mesh-builder pipeline with LOD/impostors. |

---

## 9. Definition of Done (Commercial Readiness Check)

When Milestones M1–M4 are complete, a cyclist launching CoreRay can:
1. Pick any seed (or a featured Daily/Weekly Island) and inspect a **natural, sunlit multi-biome island** on the 3D miniature—surrounded by turquoise bays, snow-dusted peaks, lush valleys, and sunlit arid plains.
2. Choose immediately from **6 tailored routes** (*Flat Coastal Tempo*, *Crit Lap*, *Rolling Classic*, *White Roads Gravel*, *Hero Switchback Summit*, *Grand Island Fondo*)—or click any road to **Free Roam**.
3. Ride **silky-smooth, civil-engineered roads** that hug real hillsides naturally without grotesque terrain scars, transition across **3–4 distinct biomes** with matching flora, settlements, and skyline landmarks, chase **live KOMs and Sprints** through physical arches and numbered hairpins, deviate at **elevation-aware junctions**, and U-turn seamlessly at will.
