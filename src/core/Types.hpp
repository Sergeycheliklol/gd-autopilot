#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace autopilot {

struct Vec2 {
    float x = 0.f;
    float y = 0.f;
};

struct Rect {
    float minX = 0.f;
    float minY = 0.f;
    float maxX = 0.f;
    float maxY = 0.f;

    [[nodiscard]] constexpr float width() const noexcept { return maxX - minX; }
    [[nodiscard]] constexpr float height() const noexcept { return maxY - minY; }
    [[nodiscard]] constexpr float centerX() const noexcept { return (minX + maxX) * 0.5f; }
    [[nodiscard]] constexpr float centerY() const noexcept { return (minY + maxY) * 0.5f; }

    [[nodiscard]] constexpr bool intersects(Rect const& o) const noexcept {
        return minX < o.maxX && maxX > o.minX && minY < o.maxY && maxY > o.minY;
    }

    [[nodiscard]] constexpr Rect expanded(float pad) const noexcept {
        return { minX - pad, minY - pad, maxX + pad, maxY + pad };
    }
};

enum class BotMode : uint8_t {
    Hybrid = 0,         // Live AI + Practice Mode checkpoint backtrack solver
    LiveAI = 1,         // Real-time lookahead trajectory AI only
    PracticeSolver = 2, // Exact-physics Practice Mode search + macro capture
    Replay = 3          // Play back saved 100% macro
};

enum class PlayerMode : uint8_t {
    Cube = 0,
    Ship = 1,
    Ball = 2,
    UFO = 3,
    Wave = 4,
    Robot = 5,
    Spider = 6,
    Swing = 7
};

enum class ObjectKind : uint8_t {
    None = 0,
    Solid,
    Breakable,
    Hazard,
    Slope,
    HazardSlope,

    // Special gameplay modifier blocks (D / H / S / J / F blocks)
    BlockD, // ID 1755: allows Wave to slide safely on solids/slopes
    BlockH, // ID 1859: allows Cube/Robot to survive ceiling headbonks
    BlockS, // ID 1829: stops active Dash orb immediately
    BlockJ, // ID 1813: disables Cube auto-jump while holding
    BlockF, // ID 2866: ceiling headbonk flips gravity instead of killing

    // Jump pads (automatic)
    YellowPad,
    PinkPad,
    RedPad,
    GravityPad,
    SpiderPad,

    // Jump orbs (triggered by press)
    YellowOrb,
    PinkOrb,
    RedOrb,
    BlueOrb,
    GreenOrb,
    BlackOrb,
    SpiderOrb,
    DashOrb,
    GravityDashOrb,
    TeleportOrb,
    TriggerOrb,   // CustomRing (ID 1594): toggles/spawns group triggers on click
    TriggerTouch, // Touch-triggered Move(901)/Toggle(1049)/Spawn(1268) or Collectible switch (Geometrical Dominator 84%!)

    // Gamemode portals
    PortalCube,
    PortalShip,
    PortalBall,
    PortalUFO,
    PortalWave,
    PortalRobot,
    PortalSpider,
    PortalSwing,

    // Physics / size / speed / teleport / reverse portals & triggers
    PortalGravityNormal,
    PortalGravityInverse,
    PortalGravityToggle,
    PortalMini,
    PortalRegular,
    PortalDual,
    PortalSolo,
    PortalTeleport,
    TriggerReverse,
    TriggerTimeWarp, // ID 1935: 2.2 TimeWarp speed scaling trigger
    TriggerGravity,  // ID 2066: 2.2 Gravity multiplier trigger
    PortalSpeedSlow,
    PortalSpeedNormal,
    PortalSpeedFast,
    PortalSpeedFaster,
    PortalSpeedFastest
};

struct TriggerAction {
    int16_t groupId = 0;
    int16_t moveX = 0;
    int16_t moveY = 0;
    uint16_t durationMs = 0; // milliseconds for Move transition (0 = instant)
    uint8_t isToggle = 0;
    uint8_t toggleActivate = 0; // 0 = disable target group (open barrier), 1 = enable
};

struct ActiveGroupEffect {
    int16_t groupId = 0;
    int16_t moveX = 0;
    int16_t moveY = 0;
    uint16_t durationMs = 0;
    float elapsed = 0.f;
    uint8_t disabled = 0;
};

struct WorldObject {
    int uniqueId = 0;
    ObjectKind kind = ObjectKind::None;
    Rect hitbox{};
    float rotationDeg = 0.f;
    int slopeDirection = 0; // Exact GD m_slopeDirection (0..7): floor / (0,7), floor \ (2,4), ceil \ (1,5), ceil / (3,6)
    bool isCircle = false;  // True for circular sawblades/hazards (m_objectRadius > 0)
    bool isOBB = false;     // True for non-axis-aligned rotated OBB hazards (tilted spikes/lasers)
    float obbHalfW = 0.f;
    float obbHalfH = 0.f;
    float obbCos = 1.f;
    float obbSin = 0.f;
    bool passable = false;
    bool noBoostY = false;  // True if slope has m_isDontBoostY (no slope launch boost)
    bool alreadyActivated = false;
    bool alreadyActivatedP2 = false;
    bool isMultiActivate = false;
    bool facingDown = false;
    bool reversesPlayer = false;
    float triggerValue = 0.f; // TimeWarp scale (TriggerTimeWarp) or Gravity mod (TriggerGravity)
    float dashEndBoost = 0.f;    // GD 2.2 DashRingObject::m_endBoost (prop 588)
    float dashMaxDuration = 0.f; // GD 2.2 DashRingObject::m_maxDuration (prop 590, 0 = unlimited)
    bool dashAllowCollide = false; // GD 2.2 DashRingObject::m_allowCollide (prop 587)
    bool hasTeleportTarget = false;
    float teleportX = 0.f;
    float teleportY = 0.f;
    bool teleportSaveOffset = false;
    bool teleportIgnoreX = false;
    bool teleportIgnoreY = false;
    int teleportGravityMode = 0; // 0=keep, 1=normal, 2=upsideDown, 3=flip

    // Live velocity (units/sec) for dynamically moving objects (Move triggers / Boss lasers).
    float vx = 0.f;
    float vy = 0.f;

    // Interactive trigger-group links (only populated for objects affected by a Touch/Orb trigger!).
    std::array<int16_t, 4> targetGroups{};
    uint8_t groupCount = 0;
    static constexpr uint8_t kMaxTriggerActions = 4;
    std::array<TriggerAction, kMaxTriggerActions> triggerActions{};
    uint8_t triggerActionCount = 0;
};

inline constexpr float kGroundFloorY = 90.0f;
inline constexpr float kDefaultSpeedMultiplier = 5.77000189f;

struct SimState {
    float x = 0.f;
    float y = kGroundFloorY + 15.f;
    float vy = 0.f;
    float playerSpeed = 0.9f;
    float speedMultiplier = kDefaultSpeedMultiplier;
    float timeWarp = 1.f;
    float gravityMod = 1.f;

    PlayerMode mode = PlayerMode::Cube;
    bool mini = false;
    bool upsideDown = false;
    bool goingLeft = false;
    bool onGround = true;
    bool holding = false;
    bool jumpBuffered = false;

    // Robot jump boost state (exact GD 2.2: m_isRising && !m_touchedPad && m_accelerationOrSpeed < 1.5)
    bool robotBoosting = false;
    float robotBoostProgress = 0.f;

    // Legacy 2.1 vs 2.2 upside-down Ship/UFO gravity flag (PlayerObject::m_fixGravityBug)
    bool fixGravityBug = true;
    bool freeMode = false; // 2.2 Free Mode (no portal-locked 300u ceiling/floor bounds)

    // Exact GD slope tangential launch velocity (u/s) carried when riding an uphill ramp
    float slopeLaunchVy = 0.f;
    bool onSlope = false;

    // Dash orb state
    bool isDashing = false;
    float dashAngleRad = 0.f;
    float dashSpeed = 576.f;
    float dashElapsed = 0.f;
    float dashMaxDuration = 0.f;
    float dashEndBoost = 0.f;

    // Special block state flags (D-block Wave slide, H-block safe headbonk, J/F blocks, Force blocks)
    bool dartSlide = false;
    bool hitHeadSafe = false;
    bool noAutoJump = false;
    bool flipGravityOnHead = false;
    float forceAccelY = 0.f;

    // Vertical gameplay boundaries (GD floor is at Y = 90.0)
    float floorY = kGroundFloorY;
    float ceilingY = 3000.f;
    bool hasCeiling = false;

    // Active Move/Toggle group effects triggered inside this simulated branch (supports up to 4 co-op key pairs!).
    static constexpr uint8_t kMaxGroupEffects = 8;
    std::array<ActiveGroupEffect, kMaxGroupEffects> groupEffects{};
    uint8_t groupEffectCount = 0;

    // Outcome
    bool alive = true;
};

struct DeathZone {
    float x = 0.f;
    float y = 0.f;
    bool wasHolding = false;
    int weight = 1;
};

struct BotConfig {
    bool enabled = false;
    BotMode mode = BotMode::Hybrid;
    bool safeMode = true;
    bool autoPractice = true;
    bool autoReplayAfterSolve = true;
    bool replayAccuracyFix = true;

    float lookaheadSeconds = 1.55f;
    int beamWidth = 32;
    int replanIntervalTicks = 2;
    bool matchGameFps = true;
    float detectedGameFps = 240.f;

    float checkpointIntervalSec = 0.70f;
    int maxAttemptsPerCheckpoint = 24;

    bool showHud = true;
    bool hideHudInReplay = false;
    bool drawTrajectory = true;
};

struct PlanResult {
    bool holdButton = false;
    bool survivedHorizon = true;
    bool fallDoomed = false;
    bool precision240Hz = false;
    bool hasMovingObjects = false;
    bool appliedMemoryLesson = false;
    float survivedSeconds = 0.f;
    float minClearance = 999.f;
    float score = 0.f;

    // Planned action sequence so the engine executes crisp timings between replans.
    // stepProgressUnitsF = exact m_currentProgress units per action entry (480.0 / plannedFps),
    // preventing phase drift on non-integer divisors such as 75Hz, 144Hz, or 165Hz!
    int stepProgressUnits = 8;
    float stepProgressUnitsF = 8.f;
    float plannedFps = 60.f;
    std::vector<bool> actionSchedule;
    std::vector<Vec2> bestPath;
    std::vector<Vec2> bestDualPath;
    std::vector<std::vector<Vec2>> rejectedPaths;
};

inline const char* botModeToString(BotMode mode) noexcept {
    switch (mode) {
        case BotMode::Hybrid: return "hybrid";
        case BotMode::LiveAI: return "live-ai";
        case BotMode::PracticeSolver: return "practice-solver";
        case BotMode::Replay: return "replay";
    }
    return "hybrid";
}

inline const char* botModeToDisplayName(BotMode mode) noexcept {
    switch (mode) {
        case BotMode::Hybrid: return "HYBRID AI+SOLVE";
        case BotMode::LiveAI: return "LIVE AI";
        case BotMode::PracticeSolver: return "PRACTICE SOLVER";
        case BotMode::Replay: return "MACRO REPLAY";
    }
    return "HYBRID AI+SOLVE";
}

inline BotMode botModeFromString(std::string const& s) noexcept {
    if (s == "live-ai") return BotMode::LiveAI;
    if (s == "practice-solver") return BotMode::PracticeSolver;
    if (s == "replay") return BotMode::Replay;
    return BotMode::Hybrid;
}

inline const char* playerModeToString(PlayerMode mode) noexcept {
    switch (mode) {
        case PlayerMode::Cube: return "CUBE";
        case PlayerMode::Ship: return "SHIP";
        case PlayerMode::Ball: return "BALL";
        case PlayerMode::UFO: return "UFO";
        case PlayerMode::Wave: return "WAVE";
        case PlayerMode::Robot: return "ROBOT";
        case PlayerMode::Spider: return "SPIDER";
        case PlayerMode::Swing: return "SWING";
    }
    return "CUBE";
}

} // namespace autopilot
