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

PlayerFixState AutoPilotEngine::capturePlayerFix(PlayerObject* p) {
    PlayerFixState s{};
    if (!p) return s;
    s.valid = true;
    s.position = p->m_position;
    s.yVelocity = p->m_yVelocity;
    s.fallSpeed = p->m_fallSpeed;
    s.gravity = p->m_gravity;
    s.yStart = p->m_yStart;
    s.speedMultiplier = p->m_speedMultiplier;
    s.playerSpeed = p->m_playerSpeed;
    s.gravityMod = p->m_gravityMod;
    s.isOnGround = p->m_isOnGround;
    s.touchingGround = p->m_touchingGround;
    s.isRising = p->m_isRising;
    s.hasStartedFalling = p->m_hasStartedFalling;
    s.isDashing = p->m_isDashing;
    s.dashX = p->m_dashX;
    s.dashY = p->m_dashY;
    s.dashAngle = p->m_dashAngle;
    s.dashStartTime = p->m_dashStartTime;
    s.rotationSpeed = p->m_rotationSpeed;
    s.rotateSpeed = p->m_rotateSpeed;
    s.isRotating = p->m_isRotating;
    s.ballSpinning = p->m_ballSpinning;
    s.lastFlipTime = p->m_lastFlipTime;
    s.lastLandTime = p->m_lastLandTime;
    s.lastJumpTime = p->m_lastJumpTime;
    s.isOnSlope = p->m_isOnSlope;
    s.wasOnSlope = p->m_wasOnSlope;
    s.slopeVelocity = p->m_slopeVelocity;
    s.slopeAngle = p->m_slopeAngle;
    s.currentSlopeYVelocity = p->m_currentSlopeYVelocity;
    s.groundYVelocity = p->m_groundYVelocity;
    s.yVelocityRelated = p->m_yVelocityRelated;
    return s;
}

void AutoPilotEngine::applyPlayerFix(PlayerObject* p, PlayerFixState const& s) {
    if (!p || !s.valid) return;
    p->setPosition(s.position);
    p->m_position = s.position;
    p->m_yVelocity = s.yVelocity;
    p->m_fallSpeed = s.fallSpeed;
    p->m_gravity = s.gravity;
    p->m_yStart = s.yStart;
    p->m_speedMultiplier = s.speedMultiplier;
    p->m_playerSpeed = s.playerSpeed;
    p->m_gravityMod = s.gravityMod;
    p->m_isOnGround = s.isOnGround;
    p->m_touchingGround = s.touchingGround;
    p->m_isRising = s.isRising;
    p->m_hasStartedFalling = s.hasStartedFalling;
    p->m_isDashing = s.isDashing;
    p->m_dashX = s.dashX;
    p->m_dashY = s.dashY;
    p->m_dashAngle = s.dashAngle;
    p->m_dashStartTime = s.dashStartTime;
    p->m_rotationSpeed = s.rotationSpeed;
    p->m_rotateSpeed = s.rotateSpeed;
    p->m_isRotating = s.isRotating;
    p->m_ballSpinning = s.ballSpinning;
    p->m_lastFlipTime = s.lastFlipTime;
    p->m_lastLandTime = s.lastLandTime;
    p->m_lastJumpTime = s.lastJumpTime;
    p->m_isOnSlope = s.isOnSlope;
    p->m_wasOnSlope = s.wasOnSlope;
    p->m_slopeVelocity = s.slopeVelocity;
    p->m_slopeAngle = s.slopeAngle;
    p->m_currentSlopeYVelocity = s.currentSlopeYVelocity;
    p->m_groundYVelocity = s.groundYVelocity;
    p->m_yVelocityRelated = s.yVelocityRelated;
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
        m_savedMacro.resetReplayCursor(m_currentProgress);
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

    // Migrate legacy v1.0.0 240-tick macros to GD's native 480-unit m_currentProgress clock.
    if (loaded.tps == 240) {
        for (auto& ev : loaded.events) {
            ev.tick *= 2;
        }
        loaded.totalTicks *= 2;
        loaded.tps = 480;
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

void AutoPilotEngine::onLevelEntering(GJGameLevel* level) {
    syncConfigFromSettings();
    m_inLevel = false;
    m_isPlatformer = level && (level->m_levelLength == 5);
    m_botUsedThisAttempt = m_config.enabled;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_deathHandledThisAttempt = false;
    m_pendingSwitchToReplay = false;
    m_pendingPracticeEnable = false;
    m_wantPlaceCheckpointAfterStep = false;
    m_currentProgress = 0;
    m_ticksSinceReplan = 0;
    m_planStartProgress = 0;
    m_prevOnGround = true;
    m_prevPlayerMode = PlayerMode::Cube;
    m_currentPercent = 0.f;
    m_statusNote.clear();
    m_lastLoadedCheckpoint = nullptr;
    m_checkpointFixes.clear();
    m_lastPlan = PlanResult{};

    m_planner.reset();
    m_plannerP2.reset();
    m_solver.reset();
    m_scanner.clear();
    m_savedMacro.clear();

    if (level) {
        m_levelId = level->m_levelID.value();
        m_levelName = level->m_levelName;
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

void AutoPilotEngine::onLevelInitialized(PlayLayer* playLayer) {
    if (!playLayer) return;
    m_inLevel = true;
    m_isPlatformer = playLayer->m_isPlatformer;

    // Fallback: if setupHasCompleted did not index yet, index now without clearing.
    if (m_scanner.indexedStaticCount() == 0 && m_scanner.indexedDynamicCount() == 0
        && playLayer->m_objects && playLayer->m_objects->count() > 0) {
        m_scanner.indexLevel(playLayer);
        log::info(
            "GD AutoPilot fallback-indexed '{}' (id={}): {} static, {} dynamic objects",
            m_levelName, m_levelId, m_scanner.indexedStaticCount(), m_scanner.indexedDynamicCount()
        );
    }

    if (m_config.enabled) {
        ensurePracticeModeIfNeeded(playLayer);
    }
}

void AutoPilotEngine::onBeforeLevelReset(PlayLayer* playLayer) {
    if (!playLayer) return;
    m_lastLoadedCheckpoint = nullptr;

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
    m_wantPlaceCheckpointAfterStep = false;
    m_ticksSinceReplan = 0;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_planner.reset();
    m_plannerP2.reset();
    m_lastPlan = PlanResult{};

    int frame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    m_currentProgress = frame;
    m_planStartProgress = frame;

    bool hasActiveCheckpoints = playLayer->m_isPracticeMode
        && playLayer->m_checkpointArray
        && playLayer->m_checkpointArray->count() > 0;

    if (hasActiveCheckpoints) {
        // Re-apply Practice Fix snapshot after resetLevel finishes so m_yVelocity and
        // exact player physics state stay bit-exact with Normal Mode!
        if (m_lastLoadedCheckpoint) {
            if (auto it = m_checkpointFixes.find(m_lastLoadedCheckpoint); it != m_checkpointFixes.end()) {
                applyPlayerFix(playLayer->m_player1, it->second.p1);
                if (playLayer->m_player2) {
                    applyPlayerFix(playLayer->m_player2, it->second.p2);
                }
                playLayer->m_randomSeed = it->second.randomSeed;
            }
        }

        if (m_config.mode == BotMode::Replay) {
            m_savedMacro.resetReplayCursor(frame);
        } else {
            // Checkpoints are placed in postUpdate (AFTER step `frame` completed),
            // so keep events <= frame and schedule a clean release at `frame + 1`
            // (fires on the first tick after reload, matching GD's button release!).
            m_recordingMacro.truncateAfterTick(frame);
            m_recordingMacro.syncCheckpointRelease(frame + 1, static_cast<int>(PlayerButton::Jump), false);
            if (playLayer->m_player1) {
                playLayer->m_player1->releaseAllButtons();
                playLayer->m_player1->m_jumpBuffered = false;
                playLayer->m_player1->m_isDashing = false;
            }
            if (playLayer->m_gameState.m_isDualMode && playLayer->m_level && playLayer->m_level->m_twoPlayerMode) {
                m_recordingMacro.syncCheckpointRelease(frame + 1, static_cast<int>(PlayerButton::Jump), true);
                if (playLayer->m_player2) {
                    playLayer->m_player2->releaseAllButtons();
                    playLayer->m_player2->m_jumpBuffered = false;
                    playLayer->m_player2->m_isDashing = false;
                }
            }
            m_solver.onRespawnAtCheckpoint(frame);
        }
    } else {
        m_currentProgress = 0;
        m_planStartProgress = 0;
        m_botUsedThisAttempt = m_config.enabled;

        if (m_config.mode == BotMode::Replay) {
            m_savedMacro.resetReplayCursor(0);
        } else {
            m_recordingMacro.startRecording(m_levelId, m_levelName);
            m_solver.onRespawnAtCheckpoint(0);
        }
    }
}

void AutoPilotEngine::onPostUpdate(PlayLayer* playLayer) {
    if (!playLayer || !m_wantPlaceCheckpointAfterStep) return;
    m_wantPlaceCheckpointAfterStep = false;

    if (!m_config.enabled || m_isPlatformer || !playLayer->m_isPracticeMode) return;
    if (!playLayer->m_player1 || playLayer->m_playerDied || playLayer->m_player1->m_isDead) return;
    if (playLayer->m_levelEndAnimationStarted || playLayer->m_hasCompletedLevel) return;

    int frame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    if (auto* cp = playLayer->markCheckpoint()) {
        onCheckpointStored(playLayer, cp);
        m_solver.onCheckpointPlaced(
            frame,
            playLayer->m_player1->m_position.x,
            playLayer->m_player1->m_position.y,
            m_botHoldingP1
        );
        m_statusNote = fmt::format("Checkpoint #{} placed", m_solver.stats().checkpointsPlaced);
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
    m_wantPlaceCheckpointAfterStep = false;
    m_lastLoadedCheckpoint = nullptr;
    m_checkpointFixes.clear();
    m_scanner.clear();
    m_planner.reset();
    m_plannerP2.reset();
    m_solver.reset();
    m_lastPlan = PlanResult{};
}

void AutoPilotEngine::onCheckpointStored(PlayLayer* playLayer, CheckpointObject* cp) {
    if (!playLayer || !cp) return;
    CheckpointFixData fix{};
    fix.progressFrame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    fix.randomSeed = playLayer->m_randomSeed;
    fix.p1 = capturePlayerFix(playLayer->m_player1);
    fix.p2 = capturePlayerFix(playLayer->m_player2);
    m_checkpointFixes[cp] = fix;
}

void AutoPilotEngine::onCheckpointLoaded(PlayLayer* playLayer, CheckpointObject* cp) {
    if (!playLayer || !cp) return;
    m_lastLoadedCheckpoint = cp;

    if (auto it = m_checkpointFixes.find(cp); it != m_checkpointFixes.end()) {
        applyPlayerFix(playLayer->m_player1, it->second.p1);
        if (playLayer->m_player2) {
            applyPlayerFix(playLayer->m_player2, it->second.p2);
        }
        playLayer->m_randomSeed = it->second.randomSeed;
    }
}

void AutoPilotEngine::ensurePracticeModeIfNeeded(PlayLayer* playLayer) {
    if (!playLayer || !m_config.enabled || !m_config.autoPractice || m_isPlatformer) return;
    bool wantsPractice = (m_config.mode == BotMode::Hybrid || m_config.mode == BotMode::PracticeSolver);
    if (wantsPractice && !playLayer->m_isPracticeMode) {
        m_pendingPracticeEnable = true;
    }
}

void AutoPilotEngine::applyButtonP1(PlayLayer* playLayer, bool hold, int frame) {
    if (!playLayer || hold == m_botHoldingP1) return;
    m_botHoldingP1 = hold;
    m_injectingInput = true;
    playLayer->handleButton(hold, static_cast<int>(PlayerButton::Jump), true);
    m_injectingInput = false;

    if (m_config.mode != BotMode::Replay) {
        m_recordingMacro.recordInput(frame, hold, static_cast<int>(PlayerButton::Jump), false);
    }
}

void AutoPilotEngine::applyButtonP2(PlayLayer* playLayer, bool hold, int frame) {
    if (!playLayer || hold == m_botHoldingP2) return;
    m_botHoldingP2 = hold;
    m_injectingInput = true;
    playLayer->handleButton(hold, static_cast<int>(PlayerButton::Jump), false);
    m_injectingInput = false;

    if (m_config.mode != BotMode::Replay) {
        m_recordingMacro.recordInput(frame, hold, static_cast<int>(PlayerButton::Jump), true);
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

    int frame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    m_currentProgress = frame;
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

    // ---- Mode 4: Frame-Exact Deterministic Macro Replay ----
    if (m_config.mode == BotMode::Replay) {
        if (!m_savedMacro.hasAnyEvents()) {
            m_statusNote = "No saved macro - solve in Hybrid first";
            return;
        }
        m_savedMacro.consumeEventsUpTo(frame, m_replayEventsScratch);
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
        m_statusNote = fmt::format("Replay {}/{}", frame, m_savedMacro.data().totalTicks);
        return;
    }

    // Safety net: ensure objects are indexed even if setupHasCompleted fired unexpectedly.
    if (m_scanner.indexedStaticCount() == 0 && m_scanner.indexedDynamicCount() == 0
        && playLayer->m_objects && playLayer->m_objects->count() > 0) {
        m_scanner.indexLevel(playLayer);
    }

    // ---- Extract Live Player State ----
    SimState p1State = LevelScanner::extractPlayerState(playLayer, playLayer->m_player1, m_botHoldingP1);
    m_lastPlayerMode = p1State.mode;

    bool usePracticeSolver = (m_config.mode == BotMode::Hybrid || m_config.mode == BotMode::PracticeSolver)
        && playLayer->m_isPracticeMode;
    bool useLiveAI = (m_config.mode == BotMode::Hybrid || m_config.mode == BotMode::LiveAI);

    std::optional<bool> solverOverride;
    if (usePracticeSolver) {
        solverOverride = m_solver.decideInput(frame);
    }

    bool desiredHoldP1 = m_botHoldingP1;

    if (solverOverride.has_value()) {
        desiredHoldP1 = *solverOverride;
        m_statusNote = "Solver exploring timing variation";
    } else if (useLiveAI) {
        int interval = std::clamp(m_config.replanIntervalTicks, 1, 16);
        bool stateTransition = (p1State.onGround != m_prevOnGround) || (p1State.mode != m_prevPlayerMode);
        bool forceReplan = (m_ticksSinceReplan == 0)
            || stateTransition
            || (p1State.mode == PlayerMode::Wave && m_ticksSinceReplan >= 1);

        if (forceReplan || m_ticksSinceReplan >= interval) {
            float lookaheadDist = std::max(
                320.f,
                PhysicsSim::horizontalSpeed(p1State) * (m_config.lookaheadSeconds + 0.18f)
            );
            m_scanner.queryLookahead(p1State, lookaheadDist, m_nearbyScratch);
            m_lastPlan = m_planner.plan(
                p1State,
                m_nearbyScratch,
                m_solver.deathZones(),
                m_config
            );
            m_planStartProgress = frame;
            m_ticksSinceReplan = 0;
        }

        // Follow planned 60Hz action schedule cleanly between replans (8 progress units = 1/60s).
        size_t schedIdx = static_cast<size_t>(std::max(0, (frame - m_planStartProgress) / 8));
        if (schedIdx < m_lastPlan.actionSchedule.size()) {
            desiredHoldP1 = m_lastPlan.actionSchedule[schedIdx];
        } else {
            desiredHoldP1 = m_lastPlan.holdButton;
        }

        ++m_ticksSinceReplan;
        m_statusNote = m_lastPlan.survivedHorizon
            ? fmt::format("AI clear ({:.0f}u)", std::min(m_lastPlan.minClearance, 99.f))
            : "AI evading tight obstacle";
    } else {
        desiredHoldP1 = false;
        m_statusNote = "Practice Solver probing";
    }

    m_prevOnGround = p1State.onGround;
    m_prevPlayerMode = p1State.mode;

    applyButtonP1(playLayer, desiredHoldP1, frame);

    // Handle 2-player Dual Mode if active.
    if (playLayer->m_gameState.m_isDualMode
        && playLayer->m_player2
        && playLayer->m_level
        && playLayer->m_level->m_twoPlayerMode
        && useLiveAI
        && m_ticksSinceReplan <= 1) {
        SimState p2State = LevelScanner::extractPlayerState(playLayer, playLayer->m_player2, m_botHoldingP2);
        float lookaheadDist = std::max(
            280.f,
            PhysicsSim::horizontalSpeed(p2State) * (m_config.lookaheadSeconds + 0.12f)
        );
        m_scanner.queryLookahead(p2State, lookaheadDist, m_nearbyScratch);
        auto p2Plan = m_plannerP2.plan(p2State, m_nearbyScratch, m_solver.deathZones(), m_config);
        applyButtonP2(playLayer, p2Plan.holdButton, frame);
    }

    if (usePracticeSolver && !isHalfTick) {
        m_solver.observeAppliedInput(frame, m_botHoldingP1);

        // Place progress checkpoints when safely advancing and NOT mid-dash.
        bool isSafeAir = p1State.mode == PlayerMode::Ship
            || p1State.mode == PlayerMode::Wave
            || p1State.mode == PlayerMode::UFO
            || p1State.mode == PlayerMode::Swing;

        bool isStable = !p1State.isDashing
            && (!useLiveAI || (m_lastPlan.survivedHorizon && m_lastPlan.minClearance > 6.f))
            && (p1State.onGround || isSafeAir);

        if (m_solver.shouldPlaceCheckpoint(frame, p1State.x, isStable, m_botHoldingP1, m_config)) {
            // Defer markCheckpoint() until PlayLayer::postUpdate AFTER the full physics
            // step finishes so m_gameState.m_currentProgress stays 100% aligned with Normal Mode!
            m_wantPlaceCheckpointAfterStep = true;
        }
    }
}

void AutoPilotEngine::onPlayerDestroyed(PlayLayer* playLayer, PlayerObject* player) {
    if (!m_config.enabled || !playLayer || !player || m_deathHandledThisAttempt) return;
    m_deathHandledThisAttempt = true;
    m_wantPlaceCheckpointAfterStep = false;

    int deathFrame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    releaseBotButtons(playLayer);

    if (m_config.mode == BotMode::Replay) {
        m_statusNote = "Replay desynced - re-solve in Hybrid";
        return;
    }

    SolverAction action = m_solver.onPlayerDeath(
        deathFrame,
        player->m_position.x,
        player->m_position.y,
        m_lastPlayerMode,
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
    int finalFrame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    releaseBotButtons(playLayer);

    if (!m_config.enabled) return;

    if (m_config.mode != BotMode::Replay) {
        m_recordingMacro.markCompleted(finalFrame);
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
        m_currentProgress = 0;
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
    snap.currentTick = m_currentProgress;
    snap.currentPercent = m_currentPercent;
    snap.solverStats = m_solver.stats();
    snap.statusNote = m_statusNote;
    return snap;
}

} // namespace autopilot
