#include "bridge/AutoPilotEngine.hpp"

#include <Geode/ui/Notification.hpp>
#include <asp/fs/fs.hpp>
#include <algorithm>
#include <cctype>

using namespace geode::prelude;

namespace autopilot {

AutoPilotEngine& AutoPilotEngine::get() {
    static AutoPilotEngine instance;
    return instance;
}

void AutoPilotEngine::syncConfigFromSettings() {
    auto* mod = Mod::get();
    m_config.enabled = mod->getSettingValue<bool>("enabled");
    m_config.mode = botModeFromString(mod->getSettingValue<std::string>("mode"));
    m_config.safeMode = mod->getSettingValue<bool>("safe-mode");
    m_config.autoPractice = mod->getSettingValue<bool>("auto-practice");
    m_config.autoReplayAfterSolve = mod->getSettingValue<bool>("auto-replay-after-solve");

    m_config.lookaheadSeconds = static_cast<float>(mod->getSettingValue<double>("lookahead-seconds"));
    m_config.beamWidth = static_cast<int>(mod->getSettingValue<int64_t>("beam-width"));
    m_config.replanIntervalTicks = static_cast<int>(mod->getSettingValue<int64_t>("replan-interval-ticks"));

    m_config.checkpointIntervalSec = static_cast<float>(mod->getSettingValue<double>("checkpoint-interval-sec"));
    m_config.maxAttemptsPerCheckpoint = static_cast<int>(mod->getSettingValue<int64_t>("max-attempts-per-checkpoint"));

    m_config.showHud = mod->getSettingValue<bool>("show-hud");
    m_config.drawTrajectory = mod->getSettingValue<bool>("draw-trajectory");
}

void AutoPilotEngine::setEnabled(bool enabled, bool showNotif) {
    m_config.enabled = enabled;
    Mod::get()->setSettingValue<bool>("enabled", enabled);

    if (auto* pl = PlayLayer::get()) {
        if (!enabled) {
            releaseBotButtons(pl);
        } else {
            m_botUsedThisAttempt = true;
            ensurePracticeModeIfNeeded(pl);
        }
    }

    if (showNotif) {
        Notification::create(
            enabled ? fmt::format("AutoPilot ON ({})", botModeToDisplayName(m_config.mode))
                    : "AutoPilot OFF",
            enabled ? NotificationIcon::Success : NotificationIcon::Info,
            1.4f
        )->show();
    }
}

void AutoPilotEngine::setMode(BotMode mode, bool showNotif) {
    m_config.mode = mode;
    Mod::get()->setSettingValue<std::string>("mode", botModeToString(mode));

    if (mode == BotMode::Replay) {
        if (!m_savedMacro.hasCompletedMacro()) {
            loadMacroForCurrentLevel();
        }
        m_savedMacro.resetReplayCursor(m_engineTick);
    }

    if (auto* pl = PlayLayer::get(); pl && m_config.enabled) {
        ensurePracticeModeIfNeeded(pl);
    }

    if (showNotif) {
        Notification::create(
            fmt::format("AutoPilot Mode: {}", botModeToDisplayName(mode)),
            NotificationIcon::Info,
            1.4f
        )->show();
    }
}

void AutoPilotEngine::cycleMode() {
    BotMode next = BotMode::Hybrid;
    switch (m_config.mode) {
        case BotMode::Hybrid:         next = BotMode::LiveAI; break;
        case BotMode::LiveAI:         next = BotMode::PracticeSolver; break;
        case BotMode::PracticeSolver: next = BotMode::Replay; break;
        case BotMode::Replay:         next = BotMode::Hybrid; break;
    }
    setMode(next, true);
}

void AutoPilotEngine::setSafeMode(bool safe) {
    m_config.safeMode = safe;
    Mod::get()->setSettingValue<bool>("safe-mode", safe);
}

void AutoPilotEngine::setDrawTrajectory(bool draw) {
    m_config.drawTrajectory = draw;
    Mod::get()->setSettingValue<bool>("draw-trajectory", draw);
}

void AutoPilotEngine::setAutoPractice(bool autoPractice) {
    m_config.autoPractice = autoPractice;
    Mod::get()->setSettingValue<bool>("auto-practice", autoPractice);
}

asp::fs::Path AutoPilotEngine::macroPathForLevel(int levelId, std::string const& levelName) const {
    auto dir = Mod::get()->getSaveDir() / "macros";
    if (levelId > 0) {
        return dir / fmt::format("level_{}.json", levelId);
    }

    std::string safeName;
    safeName.reserve(levelName.size());
    for (char c : levelName) {
        if (std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-') {
            safeName.push_back(c);
        } else if (c == ' ') {
            safeName.push_back('_');
        }
    }
    if (safeName.empty()) safeName = "local_level";
    return dir / fmt::format("local_{}.json", safeName);
}

bool AutoPilotEngine::loadMacroForCurrentLevel() {
    auto path = macroPathForLevel(m_levelId, m_levelName);
    auto readRes = utils::file::readString(path);
    if (!readRes) return false;

    MacroData loaded{};
    if (!MacroManager::deserializeJson(readRes.unwrap(), loaded)) {
        return false;
    }

    m_savedMacro.loadMacro(std::move(loaded));
    if (m_savedMacro.hasCompletedMacro()) {
        m_statusNote = "Loaded saved 100% macro";
        return true;
    }
    return false;
}

bool AutoPilotEngine::saveMacroForCurrentLevel() {
    auto dir = Mod::get()->getSaveDir() / "macros";
    (void)utils::file::createDirectoryAll(dir);

    auto path = macroPathForLevel(m_levelId, m_levelName);
    auto json = m_savedMacro.serializeJson();
    auto res = utils::file::writeString(path, json);
    if (!res) {
        log::warn("AutoPilot failed to save macro: {}", res.unwrapErr().toString());
        return false;
    }
    return true;
}

bool AutoPilotEngine::clearMacroForCurrentLevel() {
    m_savedMacro.clear();
    auto path = macroPathForLevel(m_levelId, m_levelName);
    (void)asp::fs::remove(path);
    m_statusNote = "Macro cleared";
    return true;
}

void AutoPilotEngine::onLevelEntered(PlayLayer* playLayer) {
    syncConfigFromSettings();
    m_inLevel = true;
    m_isPlatformer = playLayer && playLayer->m_isPlatformer;
    m_botUsedThisAttempt = m_config.enabled;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_deathHandledThisAttempt = false;
    m_pendingSwitchToReplay = false;
    m_pendingPracticeEnable = false;
    m_engineTick = 0;
    m_ticksSinceReplan = 0;
    m_currentPercent = 0.f;
    m_statusNote.clear();
    m_checkpointTicks.clear();
    m_lastPlan = PlanResult{};

    m_planner.reset();
    m_plannerP2.reset();
    m_solver.reset();
    m_scanner.clear();
    m_savedMacro.clear();

    if (playLayer && playLayer->m_level) {
        m_levelId = playLayer->m_level->m_levelID.value();
        m_levelName = playLayer->m_level->m_levelName;
    } else {
        m_levelId = 0;
        m_levelName = "Unknown";
    }

    m_recordingMacro.startRecording(m_levelId, m_levelName);
    (void)loadMacroForCurrentLevel();
}

void AutoPilotEngine::onLevelReady(PlayLayer* playLayer) {
    if (!playLayer) return;
    m_isPlatformer = playLayer->m_isPlatformer;
    m_scanner.indexLevel(playLayer);

    log::info(
        "GD AutoPilot indexed '{}' (id={}): {} static, {} dynamic interactive objects",
        m_levelName, m_levelId, m_scanner.indexedStaticCount(), m_scanner.indexedDynamicCount()
    );

    if (m_config.enabled) {
        ensurePracticeModeIfNeeded(playLayer);
    }
}

void AutoPilotEngine::onBeforeLevelReset(PlayLayer* playLayer) {
    if (!playLayer) return;

    if (m_pendingSwitchToReplay) {
        m_pendingSwitchToReplay = false;
        if (playLayer->m_isPracticeMode) {
            playLayer->togglePracticeMode(false);
        }
        m_config.mode = BotMode::Replay;
        Mod::get()->setSettingValue<std::string>("mode", "replay");
        m_statusNote = "Replaying 100% solution";
    }
}

void AutoPilotEngine::onAfterLevelReset(PlayLayer* playLayer) {
    if (!playLayer) return;

    m_deathHandledThisAttempt = false;
    m_ticksSinceReplan = 0;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_planner.reset();
    m_plannerP2.reset();
    m_lastPlan = PlanResult{};

    bool hasActiveCheckpoints = playLayer->m_isPracticeMode
        && playLayer->m_checkpointArray
        && playLayer->m_checkpointArray->count() > 0;

    if (!hasActiveCheckpoints) {
        m_engineTick = 0;
        m_botUsedThisAttempt = m_config.enabled;

        if (m_config.mode == BotMode::Replay) {
            m_savedMacro.resetReplayCursor(0);
        } else {
            m_recordingMacro.startRecording(m_levelId, m_levelName);
            m_solver.onRespawnAtCheckpoint(0);
        }
    }
}

void AutoPilotEngine::onLevelQuit() {
    m_inLevel = false;
    m_isPlatformer = false;
    m_botUsedThisAttempt = false;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_pendingSwitchToReplay = false;
    m_pendingPracticeEnable = false;
    m_checkpointTicks.clear();
    m_scanner.clear();
    m_planner.reset();
    m_plannerP2.reset();
    m_solver.reset();
    m_lastPlan = PlanResult{};
}

void AutoPilotEngine::onCheckpointStored(PlayLayer* /*playLayer*/, CheckpointObject* cp) {
    if (!cp) return;
    m_checkpointTicks[cp] = m_engineTick;
}

void AutoPilotEngine::onCheckpointLoaded(PlayLayer* playLayer, CheckpointObject* cp) {
    if (!playLayer) return;

    int restoredTick = 0;
    if (cp) {
        if (auto it = m_checkpointTicks.find(cp); it != m_checkpointTicks.end()) {
            restoredTick = it->second;
        } else if (cp->m_tickIndex > 0) {
            restoredTick = cp->m_tickIndex;
        }
    }

    m_engineTick = restoredTick;
    m_deathHandledThisAttempt = false;
    m_ticksSinceReplan = 0;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_planner.reset();
    m_plannerP2.reset();

    if (m_config.mode == BotMode::Replay) {
        m_savedMacro.resetReplayCursor(restoredTick);
    } else {
        m_recordingMacro.truncateAfterTick(restoredTick);
        m_solver.onRespawnAtCheckpoint(restoredTick);
    }
}

void AutoPilotEngine::ensurePracticeModeIfNeeded(PlayLayer* playLayer) {
    if (!playLayer || !m_config.enabled || !m_config.autoPractice || m_isPlatformer) return;
    bool wantsPractice = (m_config.mode == BotMode::Hybrid || m_config.mode == BotMode::PracticeSolver);
    if (wantsPractice && !playLayer->m_isPracticeMode) {
        m_pendingPracticeEnable = true;
    }
}

void AutoPilotEngine::applyButtonP1(PlayLayer* playLayer, bool hold) {
    if (!playLayer || hold == m_botHoldingP1) return;
    m_botHoldingP1 = hold;
    m_injectingInput = true;
    playLayer->handleButton(hold, static_cast<int>(PlayerButton::Jump), true);
    m_injectingInput = false;

    if (m_config.mode != BotMode::Replay) {
        m_recordingMacro.recordInput(m_engineTick, hold, static_cast<int>(PlayerButton::Jump), false);
    }
}

void AutoPilotEngine::applyButtonP2(PlayLayer* playLayer, bool hold) {
    if (!playLayer || hold == m_botHoldingP2) return;
    m_botHoldingP2 = hold;
    m_injectingInput = true;
    playLayer->handleButton(hold, static_cast<int>(PlayerButton::Jump), false);
    m_injectingInput = false;

    if (m_config.mode != BotMode::Replay) {
        m_recordingMacro.recordInput(m_engineTick, hold, static_cast<int>(PlayerButton::Jump), true);
    }
}

void AutoPilotEngine::releaseBotButtons(PlayLayer* playLayer) {
    if (!playLayer) {
        m_botHoldingP1 = false;
        m_botHoldingP2 = false;
        return;
    }
    if (m_botHoldingP1) {
        m_botHoldingP1 = false;
        m_injectingInput = true;
        playLayer->handleButton(false, static_cast<int>(PlayerButton::Jump), true);
        m_injectingInput = false;
    }
    if (m_botHoldingP2) {
        m_botHoldingP2 = false;
        m_injectingInput = true;
        playLayer->handleButton(false, static_cast<int>(PlayerButton::Jump), false);
        m_injectingInput = false;
    }
}

void AutoPilotEngine::onPhysicsTick(PlayLayer* playLayer, float /*dt*/, bool isHalfTick) {
    if (!playLayer || !playLayer->m_player1) return;
    if (playLayer->m_isPaused || playLayer->m_playerDied || playLayer->m_player1->m_isDead) return;
    if (playLayer->m_levelEndAnimationStarted || playLayer->m_hasCompletedLevel) return;

    m_currentPercent = playLayer->getCurrentPercent();

    if (!m_config.enabled || m_isPlatformer) {
        return;
    }

    m_botUsedThisAttempt = true;

    if (m_pendingPracticeEnable) {
        m_pendingPracticeEnable = false;
        if (!playLayer->m_isPracticeMode) {
            playLayer->togglePracticeMode(true);
            m_statusNote = "Practice Mode auto-enabled";
        }
    }

    if (!isHalfTick) {
        ++m_engineTick;
    }

    // ---- Mode 4: Deterministic Macro Replay ----
    if (m_config.mode == BotMode::Replay) {
        if (!m_savedMacro.hasAnyEvents()) {
            m_statusNote = "No saved macro - solve in Hybrid first";
            return;
        }
        m_savedMacro.consumeEventsUpTo(m_engineTick, m_replayEventsScratch);
        for (auto const& ev : m_replayEventsScratch) {
            if (ev.player2) {
                if (ev.down != m_botHoldingP2) {
                    m_botHoldingP2 = ev.down;
                    m_injectingInput = true;
                    playLayer->handleButton(ev.down, ev.button, false);
                    m_injectingInput = false;
                }
            } else {
                if (ev.down != m_botHoldingP1) {
                    m_botHoldingP1 = ev.down;
                    m_injectingInput = true;
                    playLayer->handleButton(ev.down, ev.button, true);
                    m_injectingInput = false;
                }
            }
        }
        m_statusNote = fmt::format("Replay tick {}/{}", m_engineTick, m_savedMacro.data().totalTicks);
        return;
    }

    // ---- Extract Live Player State ----
    SimState p1State = LevelScanner::extractPlayerState(playLayer, playLayer->m_player1, m_botHoldingP1);
    m_lastPlayerMode = p1State.mode;

    bool usePracticeSolver = (m_config.mode == BotMode::Hybrid || m_config.mode == BotMode::PracticeSolver)
        && playLayer->m_isPracticeMode;
    bool useLiveAI = (m_config.mode == BotMode::Hybrid || m_config.mode == BotMode::LiveAI);

    std::optional<bool> solverOverride;
    if (usePracticeSolver) {
        solverOverride = m_solver.decideInput(m_engineTick);
    }

    bool desiredHoldP1 = m_botHoldingP1;

    if (solverOverride.has_value()) {
        desiredHoldP1 = *solverOverride;
        m_statusNote = "Solver exploring timing variation";
    } else if (useLiveAI) {
        int interval = std::clamp(m_config.replanIntervalTicks, 1, 16);
        bool forceReplan = (m_ticksSinceReplan == 0)
            || (p1State.mode == PlayerMode::Wave && m_ticksSinceReplan >= 2);

        if (forceReplan || m_ticksSinceReplan >= interval) {
            float lookaheadDist = std::max(
                280.f,
                PhysicsSim::horizontalSpeed(p1State) * (m_config.lookaheadSeconds + 0.15f)
            );
            m_scanner.queryLookahead(p1State, lookaheadDist, m_nearbyScratch);
            m_lastPlan = m_planner.plan(
                p1State,
                m_nearbyScratch,
                m_solver.deathZones(),
                m_config
            );
            m_ticksSinceReplan = 0;
        }
        ++m_ticksSinceReplan;
        desiredHoldP1 = m_lastPlan.holdButton;
        m_statusNote = m_lastPlan.survivedHorizon
            ? fmt::format("AI clear ({:.0f}u)", std::min(m_lastPlan.minClearance, 99.f))
            : "AI evading tight obstacle";
    } else {
        desiredHoldP1 = false;
        m_statusNote = "Practice Solver probing";
    }

    applyButtonP1(playLayer, desiredHoldP1);

    // Handle 2-player Dual Mode if active.
    if (playLayer->m_gameState.m_isDualMode
        && playLayer->m_player2
        && playLayer->m_level
        && playLayer->m_level->m_twoPlayerMode
        && useLiveAI
        && m_ticksSinceReplan <= 1) {
        SimState p2State = LevelScanner::extractPlayerState(playLayer, playLayer->m_player2, m_botHoldingP2);
        float lookaheadDist = std::max(
            260.f,
            PhysicsSim::horizontalSpeed(p2State) * (m_config.lookaheadSeconds + 0.1f)
        );
        m_scanner.queryLookahead(p2State, lookaheadDist, m_nearbyScratch);
        auto p2Plan = m_plannerP2.plan(p2State, m_nearbyScratch, m_solver.deathZones(), m_config);
        applyButtonP2(playLayer, p2Plan.holdButton);
    }

    if (usePracticeSolver && !isHalfTick) {
        m_solver.observeAppliedInput(m_engineTick, m_botHoldingP1);

        bool isStable = (!useLiveAI || m_lastPlan.survivedHorizon)
            && (p1State.onGround
                || p1State.mode == PlayerMode::Ship
                || p1State.mode == PlayerMode::Wave
                || p1State.mode == PlayerMode::UFO
                || p1State.mode == PlayerMode::Swing);

        if (m_solver.shouldPlaceCheckpoint(m_engineTick, p1State.x, isStable, m_config)) {
            if (auto* cp = playLayer->markCheckpoint()) {
                m_checkpointTicks[cp] = m_engineTick;
                m_solver.onCheckpointPlaced(m_engineTick, p1State.x, p1State.y, m_botHoldingP1);
                m_statusNote = fmt::format("Checkpoint #{} placed", m_solver.stats().checkpointsPlaced);
            }
        }
    }
}

void AutoPilotEngine::onPlayerDestroyed(PlayLayer* playLayer, PlayerObject* player) {
    if (!m_config.enabled || !playLayer || !player || m_deathHandledThisAttempt) return;
    m_deathHandledThisAttempt = true;

    releaseBotButtons(playLayer);

    if (m_config.mode == BotMode::Replay) {
        m_statusNote = "Replay desynced - re-solve in Hybrid";
        return;
    }

    SolverAction action = m_solver.onPlayerDeath(
        m_engineTick,
        player->m_position.x,
        player->m_position.y,
        m_config
    );

    if (action == SolverAction::BacktrackPopCheckpoint && playLayer->m_isPracticeMode) {
        if (playLayer->m_checkpointArray && playLayer->m_checkpointArray->count() > 0) {
            playLayer->removeCheckpoint(false);
            m_statusNote = fmt::format("Backtracked (#{})", m_solver.stats().backtracks);
        }
    }
}

void AutoPilotEngine::onLevelComplete(PlayLayer* playLayer) {
    if (!playLayer) return;
    releaseBotButtons(playLayer);

    if (!m_config.enabled) return;

    if (m_config.mode != BotMode::Replay) {
        m_recordingMacro.markCompleted(m_engineTick);
        m_savedMacro.loadMacro(m_recordingMacro.data());
        bool saved = saveMacroForCurrentLevel();

        if (saved) {
            Notification::create(
                fmt::format("AutoPilot 100%! Saved macro ({} inputs)", m_savedMacro.data().events.size()),
                NotificationIcon::Success,
                3.0f
            )->show();
        }

        if (playLayer->m_isPracticeMode && m_config.autoReplayAfterSolve && saved) {
            m_pendingSwitchToReplay = true;
            m_statusNote = "Solved! Restart to watch 100% Normal Replay";
        } else {
            m_statusNote = "Level Completed!";
        }
    } else {
        Notification::create("AutoPilot Replay 100% Complete!", NotificationIcon::Success, 2.5f)->show();
        m_statusNote = "Replay 100% Complete!";
    }
}

void AutoPilotEngine::startPracticeSolveNow() {
    setMode(BotMode::Hybrid, false);
    setEnabled(true, false);

    if (auto* pl = PlayLayer::get()) {
        if (!pl->m_isPracticeMode) {
            pl->togglePracticeMode(true);
        }
        m_solver.reset();
        m_recordingMacro.startRecording(m_levelId, m_levelName);
        Notification::create("AutoPilot: Solving in Practice Mode!", NotificationIcon::Info, 2.0f)->show();
    }
}

void AutoPilotEngine::startNormalReplayNow() {
    if (!m_savedMacro.hasCompletedMacro() && !loadMacroForCurrentLevel()) {
        Notification::create("No saved 100% macro for this level yet!", NotificationIcon::Warning, 2.2f)->show();
        return;
    }

    setMode(BotMode::Replay, false);
    setEnabled(true, false);

    if (auto* pl = PlayLayer::get()) {
        if (pl->m_isPracticeMode) {
            pl->togglePracticeMode(false);
        }
        m_engineTick = 0;
        m_savedMacro.resetReplayCursor(0);
        pl->resetLevelFromStart();
        Notification::create("AutoPilot: Replaying 100% Macro!", NotificationIcon::Success, 2.0f)->show();
    }
}

HudSnapshot AutoPilotEngine::hudSnapshot() const {
    HudSnapshot snap{};
    snap.enabled = m_config.enabled;
    snap.safeMode = m_config.safeMode;
    snap.isPlatformer = m_isPlatformer;
    snap.holdingP1 = m_botHoldingP1;
    snap.hasSavedMacro = m_savedMacro.hasCompletedMacro();
    snap.usingMutatedTrial = m_solver.stats().usingMutatedTrial;
    snap.survivedHorizon = m_lastPlan.survivedHorizon;
    snap.mode = m_config.mode;
    snap.playerMode = m_lastPlayerMode;
    snap.currentTick = m_engineTick;
    snap.currentPercent = m_currentPercent;
    snap.solverStats = m_solver.stats();
    snap.statusNote = m_statusNote;
    return snap;
}

} // namespace autopilot
