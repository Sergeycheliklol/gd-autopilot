#pragma once

#include "bridge/LevelScanner.hpp"
#include "core/LivePlanner.hpp"
#include "core/MacroManager.hpp"
#include "core/PracticeSolver.hpp"
#include "core/Types.hpp"

#include <Geode/Geode.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace autopilot {

struct HudSnapshot {
    bool enabled = false;
    bool safeMode = true;
    bool isPlatformer = false;
    bool holdingP1 = false;
    bool hasSavedMacro = false;
    bool usingMutatedTrial = false;
    bool survivedHorizon = true;
    BotMode mode = BotMode::Hybrid;
    PlayerMode playerMode = PlayerMode::Cube;
    int currentTick = 0;
    float currentPercent = 0.f;
    SolverStats solverStats{};
    std::string statusNote;
};

// Central singleton orchestrating LevelScanner, LivePlanner (Brain 1),
// PracticeSolver (Brain 2), MacroManager, Safe Mode, and PlayLayer lifecycle.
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
    void setAutoPractice(bool autoPractice);

    [[nodiscard]] BotConfig const& config() const noexcept { return m_config; }

    // PlayLayer lifecycle hooks
    void onLevelEntered(PlayLayer* playLayer);
    void onLevelReady(PlayLayer* playLayer);
    void onBeforeLevelReset(PlayLayer* playLayer);
    void onAfterLevelReset(PlayLayer* playLayer);
    void onLevelQuit();

    void onCheckpointStored(PlayLayer* playLayer, CheckpointObject* cp);
    void onCheckpointLoaded(PlayLayer* playLayer, CheckpointObject* cp);

    // Core 240Hz tick hook (called inside GJBaseGameLayer::processCommands)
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

    // Macro file operations
    bool loadMacroForCurrentLevel();
    bool saveMacroForCurrentLevel();
    bool clearMacroForCurrentLevel();
    [[nodiscard]] bool hasSavedMacroForCurrentLevel() const noexcept {
        return m_savedMacro.hasCompletedMacro();
    }

    // Quick actions from Pause popup
    void startPracticeSolveNow();
    void startNormalReplayNow();

    // Telemetry & debug rendering data
    [[nodiscard]] HudSnapshot hudSnapshot() const;
    [[nodiscard]] PlanResult const& lastPlan() const noexcept { return m_lastPlan; }

private:
    AutoPilotEngine() = default;

    void applyButtonP1(PlayLayer* playLayer, bool hold);
    void applyButtonP2(PlayLayer* playLayer, bool hold);
    void releaseBotButtons(PlayLayer* playLayer);
    void ensurePracticeModeIfNeeded(PlayLayer* playLayer);
    [[nodiscard]] asp::fs::Path macroPathForLevel(int levelId, std::string const& levelName) const;

    BotConfig m_config{};
    LevelScanner m_scanner{};
    LivePlanner m_planner{};
    LivePlanner m_plannerP2{};
    PracticeSolver m_solver{};

    // Keep live recording separate from saved 100% replay so re-solving never
    // overwrites a completed replay unless the new run reaches 100%.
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

    int m_levelId = 0;
    std::string m_levelName;
    int m_engineTick = 0;
    int m_ticksSinceReplan = 0;
    float m_currentPercent = 0.f;
    PlayerMode m_lastPlayerMode = PlayerMode::Cube;
    std::string m_statusNote;

    std::unordered_map<CheckpointObject*, int> m_checkpointTicks;
    std::vector<WorldObject> m_nearbyScratch;
    std::vector<MacroEvent> m_replayEventsScratch;
    PlanResult m_lastPlan{};
};

} // namespace autopilot
