#pragma once

#include "bridge/LevelScanner.hpp"
#include "core/LevelMemory.hpp"
#include "core/LivePlanner.hpp"
#include "core/MacroManager.hpp"
#include "core/PracticeSolver.hpp"
#include "core/Types.hpp"

#include <Geode/Geode.hpp>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace autopilot {

struct HudSnapshot {
    bool enabled = false;
    bool safeMode = true;
    bool isPlatformer = false;
    bool holdingP1 = false;
    bool holdingP2 = false;
    bool isTwoPlayerDual = false;
    bool hasSavedMacro = false;
    bool usingMutatedTrial = false;
    bool survivedHorizon = true;
    bool appliedMemoryLesson = false;
    BotMode mode = BotMode::Hybrid;
    PlayerMode playerMode = PlayerMode::Cube;
    int currentTick = 0;
    float currentPercent = 0.f;
    float activeFps = 60.f;
    size_t memoryNodes = 0;
    size_t deathLessons = 0;
    SolverStats solverStats{};
    std::string statusNote;
};

// Exact unrounded PlayerObject physics state saved per Practice checkpoint
// to eliminate GD's Practice Mode velocity/state desync during Normal Mode Replay.
struct PlayerFixState {
    bool valid = false;
    cocos2d::CCPoint position{};
    cocos2d::CCPoint lastPosition{};
    double yVelocity = 0.0;
    double fallSpeed = 0.0;
    double gravity = 0.958199024;
    double yStart = 11.1800318;
    double speedMultiplier = 5.77000189;
    float playerSpeed = 0.9f;
    float gravityMod = 1.f;
    bool isOnGround = false;
    bool touchingGround = false;
    bool isRising = false;
    bool hasStartedFalling = false;
    bool touchedPad = false;
    double accelerationOrSpeed = 0.0;
    bool isDashing = false;
    double dashX = 0.0;
    double dashY = 0.0;
    double dashAngle = 0.0;
    double dashStartTime = 0.0;
    float rotationSpeed = 0.f;
    float rotateSpeed = 0.f;
    bool isRotating = false;
    bool ballSpinning = false;
    double lastFlipTime = 0.0;
    double lastLandTime = 0.0;
    double lastJumpTime = 0.0;
    bool isOnSlope = false;
    bool wasOnSlope = false;
    float slopeVelocity = 0.f;
    float slopeAngle = 0.f;
    double currentSlopeYVelocity = 0.0;
    double groundYVelocity = 0.0;
    double yVelocityRelated = 0.0;
};

struct CheckpointFixData {
    int progressFrame = 0;
    uint64_t randomSeed = 0;
    PlayerFixState p1{};
    PlayerFixState p2{};
};

// Central singleton orchestrating LevelScanner, LivePlanner (Brain 1),
// PracticeSolver (Brain 2), MacroManager, Practice Fix, and Safe Mode.
class AutoPilotEngine {
public:
    static AutoPilotEngine& get();

    // Settings synchronization
    void syncConfigFromSettings();
    void setEnabled(bool enabled, bool showNotif = true);
    void setMode(BotMode mode, bool showNotif = true);
    void cycleMode();
    void setSafeMode(bool safe);
    void setDrawTrajectory(bool draw);
    void setShowHud(bool show);
    void setHideHudInReplay(bool hide);
    void setAutoPractice(bool autoPractice);
    void setReplayAccuracyFix(bool fix);
    void setMatchGameFps(bool match);

    [[nodiscard]] BotConfig const& config() const noexcept { return m_config; }

    // PlayLayer lifecycle hooks (order: Entering -> Ready -> Initialized)
    void onLevelEntering(GJGameLevel* level);
    void onLevelReady(PlayLayer* playLayer);
    void onLevelInitialized(PlayLayer* playLayer);
    void onBeforeLevelReset(PlayLayer* playLayer);
    void onAfterLevelReset(PlayLayer* playLayer);
    void onPostUpdate(PlayLayer* playLayer, float dt);
    void onLevelQuit();

    void onCheckpointStored(PlayLayer* playLayer, CheckpointObject* cp);
    void onCheckpointRemoved(CheckpointObject* cp, bool first = false);
    void onAllCheckpointsRemoved();
    void onCheckpointLoaded(PlayLayer* playLayer, CheckpointObject* cp);

    // Core tick hook called right AFTER GJBaseGameLayer::processCommands
    // so m_gameState.m_currentProgress is already updated to the exact physics frame.
    void onPhysicsTick(PlayLayer* playLayer, float dt, bool isHalfTick);

    void onPlayerDestroyed(PlayLayer* playLayer, PlayerObject* player);
    void onLevelComplete(PlayLayer* playLayer);

    // Input guard so we distinguish bot-injected handleButton calls from manual presses
    [[nodiscard]] bool isInjectingInput() const noexcept { return m_injectingInput; }
    [[nodiscard]] bool shouldBlockManualInput() const noexcept {
        return m_config.enabled && m_inLevel && !m_isPlatformer;
    }

    // Safe Mode protection
    [[nodiscard]] bool shouldBlockProgressSave() const noexcept {
        return m_config.safeMode && (m_config.enabled || m_botUsedThisAttempt);
    }

    // Macro & Memory file operations
    bool loadMacroForCurrentLevel();
    bool saveMacroForCurrentLevel();
    bool clearMacroForCurrentLevel();
    bool loadMemoryForCurrentLevel();
    bool saveMemoryForCurrentLevel();
    bool clearMemoryForCurrentLevel();
    [[nodiscard]] bool hasSavedMacroForCurrentLevel() const noexcept {
        return m_savedMacro.hasCompletedMacro();
    }
    [[nodiscard]] size_t memoryEntryCount() const noexcept {
        return m_memory.dangerZoneCount()
            + m_memory.safeWaypointCount()
            + m_memory.trapOrbCount()
            + m_memory.deathLessonCount();
    }

    // Quick actions from Pause popup
    void startPracticeSolveNow();
    void startNormalReplayNow();

    // Telemetry & debug rendering data
    [[nodiscard]] HudSnapshot hudSnapshot() const;
    [[nodiscard]] PlanResult const& lastPlan() const noexcept { return m_lastPlan; }
    [[nodiscard]] PlanResult const& lastPlanP2() const noexcept { return m_lastPlanP2; }
    [[nodiscard]] uint64_t planVersion() const noexcept { return m_planVersion; }

private:
    AutoPilotEngine() = default;

    struct RunBreadcrumb {
        float x = 0.f;
        float y = 0.f;
        int progress = 0;
    };

    static PlayerFixState capturePlayerFix(PlayerObject* p);
    static void applyPlayerFix(PlayerObject* p, PlayerFixState const& fix);
    static std::string sanitizeLevelFileName(int levelId, std::string const& levelName);
    static float snapStandardFps(float rawFps) noexcept;
    static float readConfiguredRefreshRate() noexcept;

    void refreshConfiguredFps() noexcept;
    void refreshEffectiveFps() noexcept;
    void applyButtonP1(PlayLayer* playLayer, bool hold, int frame);
    void applyButtonP2(PlayLayer* playLayer, bool hold, int frame);
    void releaseBotButtons(PlayLayer* playLayer);
    void ensurePracticeModeIfNeeded(PlayLayer* playLayer);
    [[nodiscard]] asp::fs::Path macroPathForLevel(int levelId, std::string const& levelName) const;
    [[nodiscard]] asp::fs::Path memoryPathForLevel(int levelId, std::string const& levelName) const;

    BotConfig m_config{};
    LevelScanner m_scanner{};
    LivePlanner m_planner{};
    LivePlanner m_plannerP2{};
    PracticeSolver m_solver{};
    PracticeSolver m_solverP2{};
    LevelMemory m_memory{};

    MacroManager m_recordingMacro{};
    MacroManager m_savedMacro{};

    bool m_inLevel = false;
    bool m_isPlatformer = false;
    bool m_botUsedThisAttempt = false;
    bool m_injectingInput = false;
    bool m_botHoldingP1 = false;
    bool m_botHoldingP2 = false;
    bool m_deathHandledThisAttempt = false;
    bool m_pendingSwitchToReplay = false;
    bool m_pendingPracticeEnable = false;
    bool m_pendingSolverCheckpoint = false;
    bool m_poppingCheckpointInBacktrack = false;

    int m_levelId = 0;
    std::string m_levelName;
    int m_currentProgress = 0;
    int m_lastAnchorProgress = 0;
    int m_lastAnchorProgressP2 = 0;
    int m_ticksSinceReplan = 0;
    int m_planStartProgress = 0;
    int m_replansThisRenderFrame = 0;
    int m_substepInRenderFrame = 0;
    bool m_pendingUrgentReplan = false;
    bool m_wasPaused = false;
    int m_fpsRefreshFrameCounter = 0;
    float m_configuredFps = 60.f;
    float m_detectedPhysicsTps = 240.f;
    int m_progressPerPhysicsTick = 2;
    int m_prevPhysicsProgress = -1;
    int m_lastConquerCheckProgress = 0;
    int m_deathsSinceMemorySave = 0;
    bool m_prevOnGround = true;
    bool m_prevUpsideDown = false;
    bool m_prevMini = false;
    bool m_prevIsDashing = false;
    bool m_prevDualMode = false;
    bool m_wasTwoPlayerDualActive = false;
    bool m_prevDualP2OnGround = true;
    bool m_prevDualP2IsDashing = false;
    bool m_prevDualP2UpsideDown = false;
    bool m_prevDualP2Mini = false;
    PlayerMode m_prevDualP2Mode = PlayerMode::Cube;
    float m_prevPlayerSpeed = 0.9f;
    float m_prevDualP2Speed = 0.9f;
    PlayerMode m_prevPlayerMode = PlayerMode::Cube;
    void* m_prevTouchingOrbP1 = nullptr;
    int m_prevTouchingOrbCountP1 = 0;
    int m_ticksSinceReplanP2 = 0;
    int m_planStartProgressP2 = 0;
    int m_replansThisRenderFrameP2 = 0;
    bool m_pendingUrgentReplanP2 = false;
    bool m_prevOnGroundP2 = true;
    bool m_prevUpsideDownP2 = false;
    bool m_prevMiniP2 = false;
    bool m_prevIsDashingP2 = false;
    float m_prevPlayerSpeedP2 = 0.9f;
    PlayerMode m_prevPlayerModeP2 = PlayerMode::Cube;
    void* m_prevTouchingOrbP2 = nullptr;
    int m_prevTouchingOrbCountP2 = 0;
    uint64_t m_planVersion = 0;
    float m_currentPercent = 0.f;
    PlayerMode m_lastPlayerMode = PlayerMode::Cube;
    std::string m_statusNote;

    CheckpointObject* m_lastLoadedCheckpoint = nullptr;
    std::unordered_map<CheckpointObject*, CheckpointFixData> m_checkpointFixes;
    std::vector<WorldObject> m_nearbyScratch;
    std::vector<MacroEvent> m_replayEventsScratch;
    MemorySlice m_memorySliceScratch{};
    std::vector<RunBreadcrumb> m_runBreadcrumbs;
    std::vector<TraceSample> m_recentTrace;
    std::vector<TraceSample> m_recentTraceP2;
    std::unordered_set<int> m_seenUsedRingsP1;
    std::unordered_set<int> m_seenUsedRingsP2;
    int m_lastClickedOrbId = 0;
    int m_lastClickedOrbProgress = -1;
    int m_lastClickedOrbIdP2 = 0;
    int m_lastClickedOrbProgressP2 = -1;
    int m_lastSolverOverrideProgress = -10000;
    int m_lastSolverOverrideProgressP2 = -10000;
    float m_lastClickedOrbX = 0.f;
    float m_lastClickedOrbY = 0.f;
    float m_lastClickedOrbXP2 = 0.f;
    float m_lastClickedOrbYP2 = 0.f;
    PlanResult m_lastPlan{};
    PlanResult m_lastPlanP2{};
};

} // namespace autopilot
