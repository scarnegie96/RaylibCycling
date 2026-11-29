#pragma once
#include <atomic>
#include <ctime>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "Ble.h"
#include "Course.h"
#include "world/WorldMap.h"
#include <future>
#include "Db.h"
#include "MapPreview.h"
#include "MiniMap.h"
#include "HudLayout.h"
#include "Renderer.h"
#include "Store.h"
#include "Ui.h"
#include "core/Engine.h"
#include "core/Records.h"
#include "core/Route.h"
#include "core/Sim.h"
#include "core/Weather.h"
#include "core/Workout.h"

class App {
public:
    int run(int argc, char** argv);

private:
    enum class Screen { Home, Ride, Summary, Explore };
    enum Page { PHome, PRide, PRoutes, PWorkouts, PEvents, PActivities, PStats, PDevices, PProfile, PAGE_COUNT };

    // ---- lifecycle / flow (App.cpp)
    void loadData();
    void refreshHistory();
    void showRoute(const Route& r, bool force = false);
    void startRide();
    void startEvent(const Event& e);
    void endRide(bool save);
    void afterSave(RideRecord& rec);
    void reassessFtp(const std::optional<std::string>& trigger, bool allowAuto);
    void applyFtp(double ftp, const std::string& source);
    void frameUpdate(float dt);
    void updateWorld(float dt, double dist);
    SceneState scene();
    void handleRideKeys(float dt);
    void pollGamepads();
    bool padButtonPressed(int btn) const;
    int firstPadButtonPressed() const;
    bool actPressed(int act, bool allowRepeat = false) const;
    void handleEvents();
    void hrAlerts();
    void toast(const std::string& s, Color c = ui::TEXT);
    void drawToasts();
    void handleDroppedFiles();
    TrainerInput currentInput(float dt);
    bool simActive() const;
    const wk::Workout* findWorkout(const std::string& id) const;
    std::vector<const wk::Workout*> allWorkouts() const;
    const Route* findRoute(const std::string& id) const;
    const RouteProfile& profileFor(const Route& r);
    void async(std::function<void()> work);          // run on a worker thread
    void onMain(std::function<void()> fn);           // queue for the main thread (thread-safe)
    void stravaUpload(const std::string& rideId, bool quiet);
    void fetchLiveWeather();
    void cycleWeather();
    void cycleTime();

    // ---- home + navigation (HomeUi.cpp)
    void drawShell();
    void drawSidebar(Rectangle r);
    void drawHomePage(Rectangle r);
    void drawRidePage(Rectangle r);

    // ---- routes + workouts (LibraryUi.cpp)
    void drawRoutesPage(Rectangle r);
    void drawRouteDetail(Rectangle r, const Route& rt);
    void drawRouteGenerator(Rectangle r);
    void drawRouteBuilder(Rectangle r);
    void drawWorkoutsPage(Rectangle r);
    void drawWorkoutEditor(Rectangle r);

    // ---- events (EventsUi.cpp)
    void drawEventsPage(Rectangle r);
    void drawEventEditor(Rectangle r);

    // ---- history (HistoryUi.cpp)
    void drawActivitiesPage(Rectangle r);
    void drawStatsPage(Rectangle r);
    // titleIndent: room left of the title (the Activities page puts "< All rides" there)
    void drawRideDetail(Rectangle r, RideRecord& rec, bool fresh, float titleIndent = 0);

    // ---- settings (SettingsUi.cpp)
    void drawDevicesPage(Rectangle r);
    void drawShifterTest(Rectangle r);
    void drawDeviceList(Rectangle L);          // trainer / HRM / shifter links, scan, found devices
    void drawDevicesModal();                   // the same, over the ride (cog button)
    bool devicesModal_ = false;
    double devicesOpenedAt_ = 0;
    int lastGear_ = -1;                        // to tick on every gear change
    Texture2D cogTex_{};
    void drawSimPanel(Rectangle r, bool compact);
    void drawProfilePage(Rectangle r);

    // ---- ride (RideUi.cpp)
    void drawRideHud();
    void updateFlow(float dt);
    void extendEndless();
    double flow_ = 0, flowMean_ = 0, flowVar_ = 0, flowStreak_ = 0, flowBest_ = 0;
    void drawDashboard2d();
    void drawStepPanel(Rectangle r);
    void drawSectorBanner(float x, float& y, float w);
    void drawEditDrawer();
    void drawRoadAhead(float x, float& y, float w);
    void drawPauseMenu();
    // ---- movable / resizable HUD widgets (pause menu > Modify UI)
    hud::Layout hudLayout_;
    bool hudLayoutLoaded_ = false;
    bool layoutEdit_ = false;                 // the editor is open (the ride stays paused)
    struct WidgetFrame { bool on = false; Rectangle def{}, at{}; float scale = 1; };
    WidgetFrame wid_[hud::COUNT];             // this frame: built-in rect and where it landed
    int edSel_ = -1, edHover_ = -1, edDrag_ = 0;   // drag: 1 move, 2 resize
    Vector2 edGrab_{};
    Rectangle edAt0_{};
    float edS0_ = 1;
    float edGuideX_ = -1, edGuideY_ = -1;     // snap guides being shown
    Vector2 edBar_{};                         // the editor toolbar's offset from the centre (drag 3)
    void beginWidget(int id, Rectangle def);
    void endWidget();
    void drawLayoutEditor();
    void closeLayoutEditor();
    void drawHelp();
    void drawPerf();   // FPS counter / frame-time breakdown (mid-right)

    // ---- summary (SummaryUi.cpp)
    void drawSummary();

    // state ---------------------------------------------------------------
    Profile prof_;
    Prefs prefs_;
    Db db_;
    BleManager ble_;
    Renderer renderer_;
    std::shared_ptr<Course> course_;
    std::string worldRouteKey_;
    Route worldRoute_;
    std::unique_ptr<sim::SimTrainer> sim_;
    std::vector<wk::Workout> builtin_, custom_;
    std::vector<Route> routes_;
    std::vector<Event> events_;
    std::vector<RideSummary> rides_;
    AccountStats stats_;
    std::optional<FtpAssessment> assessment_;
    std::map<std::string, RouteProfile> profileCache_;

    Screen screen_ = Screen::Home;
    int page_ = PHome;

    // ride setup
    RideKind setupKind_ = RideKind::Route;
    std::string selRoute_;
    int setupLaps_ = 1;
    bool raceGhost_ = true;
    bool sceneryEndless_ = true;
    // endless road (free rides and scenery): built a kilometre at a time ahead of the rider
    static constexpr int ENDLESS_AHEAD_KM = 3;
    bool endlessRide_ = false;
    EndlessGen endless_;
    Hilliness hillNext_ = Hilliness::Rolling;  // for kilometres not yet built
    int netNext_ = 0;                          // metres up (+) or down (-) per kilometre
    uint32_t worldSeed_ = 0;                   // 0 = random every ride
    // generated map scenery (prefs_.scenery == 1): built off-thread, cached on disk
    std::shared_future<std::shared_ptr<const wmap::Map>> mapFuture_;
    std::string mapFor_;                       // seed / size / climate the future is for
    std::shared_ptr<const wmap::Map> map_;
    std::vector<wmap::RoadPt> mapPath_;        // the loop being ridden
    void requestMap();                         // start generating / loading prefs_.mapSeed
    bool mapRoute(double km, Route& out);      // a loop on the map as a Route (waits for the map)
    wmap::Params mapParams() const;
    // ---- free roaming on a generated map (RoamUi.cpp): the way on is chosen at junctions
    struct RoamChoice { int road = -1; bool fwd = true, deadEnd = false, onRoute = false; float turn = 0; std::string label, dest; };
    struct Roam {
        bool on = false; int node = -1, fromRoad = -1; std::vector<RoamChoice> opts; int sel = 0; std::vector<int> recent;
        int route = -1; size_t routeStep = 0; bool onRoute = false; int laps = 0;   // a curated route being followed (Zwift-style: deviate any time)
        std::vector<int> ptRoad, ptIdx;   // per mapPath_ point: which road, which of its points
        std::vector<double> ptD;          // per mapPath_ point: distance along the ride's road
    } roam_;
    // timed segments met on the road ahead (KOMs, sprints, gravel, cobbles, laps)
    struct SegOcc { int seg = -1; double d0 = 0, d1 = 0; };
    std::vector<SegOcc> segOcc_;
    struct SegLive { int occ = -1; double t0 = 0, kj0 = 0; std::optional<double> pr; } segLive_;
    double segToastUntil_ = 0;
    std::string segToast_;
    void roamRecordPoint(int road, int idx);
    void roamFindSegments();
    void roamSegmentsUpdate();
    void drawSegmentHud();
    void roamUTurn();
    void drawWorldLabels();   // hairpin signs and segment gantries, labelled in screen space
    bool roamStart(Route& out);
    // ---- free ride on a generated world (FreeWorldUi.cpp): a 3D miniature to pick the start on
    MapPreview mapPreview_;
    MiniMap miniMap_;               // in-ride topographic minimap of a generated world
    void drawMiniMap(Vector2 centre, float radius, float x, float z, float heading, double dist);
    MapPreview::Spawn spawn_;
    std::string spawnKey_;                     // the map (mapFor_) the spawn belongs to
    double mapReqAt_ = 0;                      // when the current map was requested (for the progress text)
    std::shared_ptr<const wmap::Map> mapIfReady();   // non-blocking: the requested map once it's built, else null
    void drawWorldPicker(Rectangle r);
    void drawWorldOptions(float x, float& y, float w);
    void drawRouteList(Rectangle r, const wmap::Map& M);   // curated routes beside the miniature
    void highlightRoute(const wmap::Map& M, int idx);
    std::string worldKey(const wmap::Map& M) const;          // segment PRs / finished routes are kept per world
    void defaultSpawn();
    // saved generated worlds (store::SavedWorld, ~/.coreray/saved_worlds.json)
    struct MapStart { bool set = false; int road = -1, idx = 0; bool fwd = true; float x = 0, z = 0, hx = 0, hz = 1; };
    MapStart rideMapStart_;
    double wxTempC_ = 10, wxWindKmh_ = 0, wxSeasonC_ = 10, wxEleForTemp_ = 0, wxSunEle_ = 30;   // the weather card's readings
    void drawWeatherCard(Rectangle r);
    float weatherCardH() const;                    // where the current ride on a generated map began
    std::vector<store::SavedWorld> savedWorlds_;
    bool savedWorldsLoaded_ = false;
    std::optional<store::SavedWorld> pendingStart_;   // apply this start once its map is ready
    std::vector<store::SavedWorld>& savedWorlds();
    store::SavedWorld* savedWorldFor(uint32_t seed, int km, int climate, int topology);
    store::SavedWorld* savedWorldFor(uint32_t seed, int km, int climate) { return savedWorldFor(seed, km, climate, prefs_.mapTopology); }
    bool saveWorld(const wmap::Map& M, const MapStart& st);   // add (or update the start of) this world
    MapStart pickedStart(const wmap::Map& M) const;           // the Ride page's pin as a MapStart
    void selectSavedWorld(const store::SavedWorld& w);
    bool resolveStart(const wmap::Map& M, const store::SavedWorld& w);   // -> spawn_
    void drawSavedWorlds(float x, float& y, float w, float bottom);
    void drawSaveWorldButton(Rectangle r);
    std::string spawnLabel(const MapPreview::Spawn& s, std::string* detail = nullptr) const;
    void roamAppend(int road, int fromNode);
    void roamUpdate();
    void drawRoamChoices();
    int roamDefault(const std::vector<RoamChoice>& o) const;
    std::vector<RoamChoice> roamOptions(int node, int fromRoad, float inHeading) const;
    // ---- explore mode (ExploreUi.cpp): fly over a generated map without riding it
    void startExplore();
    void exploreFrame(float dt);
    void drawExplore();
    void exploreLoad();                        // the map is ready: lay a road, place the camera
    Vector3 exPos_{0, 300, 0};
    float exYaw_ = 0, exPitch_ = -0.3f, exSpeed_ = 80.f;
    bool exGround_ = false, exMini_ = true, exPending_ = false;
    float exViewScale_ = 3.f;   // explore draws three times as far
    Rectangle exPanelRect() const;
    void exStepWeather(int dir);
    void exStepHour(double dh);
    void drawExplorePanel();
    double exDist_ = 0;
    Texture2D exMiniTex_{};
    const wmap::Map* exMiniFor_ = nullptr;
    std::string selWorkout_ = "builtin-sweet-spot-2x20";
    bool workoutResistance_ = false;
    wk::TestKind selTest_ = wk::TestKind::Ramp;
    FreeMode setupFreeMode_ = FreeMode::Gradient;
    Goal setupGoal_;
    std::optional<std::string> pendingEvent_;

    // routes page
    int routeView_ = 0;  // 0 library, 1 generator, 2 builder
    float routeScroll_ = 0;
    int routeFilter_ = 0;
    GenParams gen_;
    std::optional<Route> genPreview_;
    ui::TextBox genName_, builderName_, builderText_;
    std::vector<SegmentSpec> builderSegs_;
    std::string builderErr_;
    bool builderLoop_ = false;
    std::string routeDeleteArm_;

    // workouts page
    int wkCategory_ = 0;
    int wkSort_ = 0;
    std::string wkSelected_ = "builtin-sweet-spot-2x20";
    float wkScroll_ = 0;
    bool editorOpen_ = false;
    std::string editingId_;
    ui::TextBox edName_, edDesc_, edText_;
    std::string edErr_;

    // events page
    bool eventEditor_ = false;
    Event evDraft_;
    ui::TextBox evName_, evTime_;
    float evScroll_ = 0;
    int calMonthOffset_ = 0;
    std::string eventDeleteArm_;

    // activities / stats
    std::string selRide_;
    std::optional<RideRecord> detail_;
    float actScroll_ = 0;
    ui::TextBox renameBox_, notesBox_;
    bool deleteArm_ = false;
    bool curveWkg_ = false;
    int fitnessRange_ = 1;  // 0 6 weeks, 1 3 months, 2 1 year

    // profile page
    ui::TextBox stravaId_, stravaSecret_, placeBox_;
    std::vector<weather::Place> placeResults_;
    double ftpOnOpen_ = 0;
    int profileTab_ = 0;
    int rebindAct_ = -1;
    bool rebindPad_ = false;
    bool padSeen_[4] = {};
    bool padLT_[4] = {}, padRT_[4] = {};
    bool padLTPressed_[4] = {}, padRTPressed_[4] = {};

    // ride
    std::unique_ptr<RideEngine> eng_;
    std::recursive_mutex engMu_;
    std::thread engineThread_;
    std::atomic<bool> engineRunning_{false};
    void startEngineLoop();
    void stopEngineLoop();
    std::string rideStartedAt_;
    std::time_t rideStart_ = 0;
    int enginePlanVersion_ = 0;
    size_t routeSectorsSeen_ = 0;
    bool view3d_ = true;
    bool hudHidden_ = false;
    bool drawerOpen_ = false;
    int drawerTab_ = 0;
    bool testPanel_ = false;
    bool helpOpen_ = false;
    bool pauseMenu_ = false;
    bool hrAlertsOn_ = false;
    ui::TextBox insertText_;
    std::string insertErr_;
    SectorSpec sector_;
    CamMode cam_ = CamMode::Chase;
    double wheelAngle_ = 0, wheelDist_ = -1;  // rider wheel spin (rad) and the distance it was last advanced at
    double crank_ = 0, animTime_ = 0, lean_ = 0, stand_ = 0, tuck_ = 0, standTimer_ = 0;
    double lastAlertT_ = -1e9;
    int lastHrState_ = 0;

    // world: sky + weather
    weather::Sim wx_{1};
    double wxElapsed_ = 0;
    std::optional<weather::Live> live_;
    double liveFetchedAt_ = -1e9;
    bool liveFetching_ = false;
    double cycleHours_ = 0;   // day/night cycle clock
    SkyState sky_;
    WeatherFx fx_;
    double homeDist_ = 0;
    float thunderCooldown_ = 0;

    // summary
    std::optional<RideRecord> summaryRec_;
    std::string savedDir_;
    bool newPb_ = false, ftpApplied_ = false;

    // async
    std::mutex mainQm_;
    std::vector<std::function<void()>> mainQ_;
    std::vector<std::thread> threads_;
    std::map<std::string, std::string> uploadState_;  // ride id -> "uploading" / "processing" / error

    struct Toast { std::string text; double t; Color c; };
    std::deque<Toast> toasts_;
    std::string importMsg_;
};
