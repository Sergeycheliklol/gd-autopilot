#include "bridge/AutoPilotEngine.hpp"

#include <Geode/ui/Notification.hpp>
#include <asp/fs/fs.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>

using namespace geode::prelude;

namespace autopilot {

namespace {

PlayerMode detectPlayerMode(PlayerObject* player) noexcept {
    if (!player) return PlayerMode::Cube;
    if (player->m_isShip)   return PlayerMode::Ship;
    if (player->m_isBall)   return PlayerMode::Ball;
    if (player->m_isBird)   return PlayerMode::UFO;
    if (player->m_isDart)   return PlayerMode::Wave;
    if (player->m_isRobot)  return PlayerMode::Robot;
    if (player->m_isSpider) return PlayerMode::Spider;
    if (player->m_isSwing)  return PlayerMode::Swing;
    return PlayerMode::Cube;
}

} // namespace

AutoPilotEngine& AutoPilotEngine::get() {
    static AutoPilotEngine instance;
    return instance;
}

PlayerFixState AutoPilotEngine::capturePlayerFix(PlayerObject* p) {
    PlayerFixState s{};
    if (!p) return s;
    s.valid = true;
    s.position = p->getPosition();
    s.lastPosition = p->m_lastPosition;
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
    s.touchedPad = p->m_touchedPad;
    s.accelerationOrSpeed = p->m_accelerationOrSpeed;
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
    // Safety guard: never teleport the player if a checkpoint snapshot doesn't match GD's restored pos!
    cocos2d::CCPoint const curPos = p->getPosition();
    if (std::abs(curPos.x - s.position.x) > 4.0f || std::abs(curPos.y - s.position.y) > 4.0f) {
        return;
    }
    p->setPosition(s.position);
    p->m_position = s.position;
    p->m_lastPosition = s.lastPosition;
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
    p->m_touchedPad = s.touchedPad;
    p->m_accelerationOrSpeed = s.accelerationOrSpeed;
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
    m_config.replayAccuracyFix = mod->getSettingValue<bool>("replay-accuracy-fix");

    m_config.lookaheadSeconds = static_cast<float>(mod->getSettingValue<double>("lookahead-seconds"));
    m_config.beamWidth = static_cast<int>(mod->getSettingValue<int64_t>("beam-width"));
    m_config.replanIntervalTicks = static_cast<int>(mod->getSettingValue<int64_t>("replan-interval-ticks"));

    m_config.checkpointIntervalSec = static_cast<float>(mod->getSettingValue<double>("checkpoint-interval-sec"));
    m_config.maxAttemptsPerCheckpoint = static_cast<int>(mod->getSettingValue<int64_t>("max-attempts-per-checkpoint"));

    m_config.showHud = mod->getSettingValue<bool>("show-hud");
    m_config.hideHudInReplay = mod->getSettingValue<bool>("hide-hud-in-replay");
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

void AutoPilotEngine::setShowHud(bool show) {
    m_config.showHud = show;
    Mod::get()->setSettingValue<bool>("show-hud", show);
}

void AutoPilotEngine::setHideHudInReplay(bool hide) {
    m_config.hideHudInReplay = hide;
    Mod::get()->setSettingValue<bool>("hide-hud-in-replay", hide);
}

void AutoPilotEngine::setAutoPractice(bool autoPractice) {
    m_config.autoPractice = autoPractice;
    Mod::get()->setSettingValue<bool>("auto-practice", autoPractice);
}

void AutoPilotEngine::setReplayAccuracyFix(bool fix) {
    m_config.replayAccuracyFix = fix;
    Mod::get()->setSettingValue<bool>("replay-accuracy-fix", fix);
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

asp::fs::Path AutoPilotEngine::memoryPathForLevel(int levelId, std::string const& levelName) const {
    auto dir = Mod::get()->getSaveDir() / "memory";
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
    (void)clearMemoryForCurrentLevel();
    m_statusNote = "Macro & memory cleared";
    return true;
}

bool AutoPilotEngine::loadMemoryForCurrentLevel() {
    auto path = memoryPathForLevel(m_levelId, m_levelName);
    auto readRes = utils::file::readString(path);
    if (!readRes) return false;
    if (!m_memory.deserializeJson(readRes.unwrap())) {
        // Automatically clean up outdated v1 memory files so stale danger zones/traps never linger.
        (void)asp::fs::remove(path);
        return false;
    }
    log::info(
        "GD AutoPilot loaded memory for '{}': {} danger zones, {} safe waypoints, {} trap orbs",
        m_levelName, m_memory.dangerZoneCount(), m_memory.safeWaypointCount(), m_memory.trapOrbCount()
    );
    return true;
}

bool AutoPilotEngine::saveMemoryForCurrentLevel() {
    if (!m_memory.isDirty()) return true;
    auto dir = Mod::get()->getSaveDir() / "memory";
    (void)utils::file::createDirectoryAll(dir);
    auto path = memoryPathForLevel(m_levelId, m_levelName);
    auto res = utils::file::writeString(path, m_memory.serializeJson());
    if (!res) {
        log::warn("AutoPilot failed to save level memory: {}", res.unwrapErr().toString());
        return false;
    }
    m_memory.markClean();
    return true;
}

bool AutoPilotEngine::clearMemoryForCurrentLevel() {
    m_memory.clear();
    m_runBreadcrumbs.clear();
    auto path = memoryPathForLevel(m_levelId, m_levelName);
    (void)asp::fs::remove(path);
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
    m_pendingSolverCheckpoint = false;
    m_currentProgress = 0;
    m_lastAnchorProgress = 0;
    m_ticksSinceReplan = 0;
    m_planStartProgress = 0;
    m_replansThisRenderFrame = 0;
    m_prevOnGround = true;
    m_prevUpsideDown = false;
    m_prevMini = false;
    m_prevIsDashing = false;
    m_prevDualMode = false;
    m_prevDualP2OnGround = true;
    m_prevDualP2IsDashing = false;
    m_prevPlayerMode = PlayerMode::Cube;
    m_prevTouchingOrbP1 = nullptr;
    m_prevTouchingOrbCountP1 = 0;
    m_ticksSinceReplanP2 = 0;
    m_planStartProgressP2 = 0;
    m_replansThisRenderFrameP2 = 0;
    m_prevOnGroundP2 = true;
    m_prevUpsideDownP2 = false;
    m_prevMiniP2 = false;
    m_prevIsDashingP2 = false;
    m_prevPlayerModeP2 = PlayerMode::Cube;
    m_prevTouchingOrbP2 = nullptr;
    m_prevTouchingOrbCountP2 = 0;
    m_currentPercent = 0.f;
    m_statusNote.clear();
    m_lastLoadedCheckpoint = nullptr;
    m_checkpointFixes.clear();
    m_lastPlan = PlanResult{};
    m_lastPlanP2 = PlanResult{};

    m_planner.reset();
    m_plannerP2.reset();
    m_solver.reset();
    m_scanner.clear();
    m_savedMacro.clear();
    m_memory.clear();
    m_runBreadcrumbs.clear();
    m_seenUsedRingsP1.clear();
    m_seenUsedRingsP2.clear();
    m_lastClickedOrbId = 0;
    m_lastClickedOrbProgress = -1;
    m_lastSolverOverrideProgress = -10000;

    if (level) {
        m_levelId = level->m_levelID.value();
        m_levelName = level->m_levelName;
    } else {
        m_levelId = 0;
        m_levelName = "Unknown";
    }

    m_recordingMacro.startRecording(m_levelId, m_levelName);
    (void)loadMacroForCurrentLevel();
    (void)loadMemoryForCurrentLevel();
}

void AutoPilotEngine::onLevelReady(PlayLayer* playLayer) {
    if (!playLayer) return;
    m_isPlatformer = playLayer->m_isPlatformer;
    m_scanner.indexLevel(playLayer);

    log::info(
        "GD AutoPilot indexed '{}' (id={}): {} static, {} dynamic ({} unbounded-X) interactive objects",
        m_levelName, m_levelId, m_scanner.indexedStaticCount(),
        m_scanner.indexedDynamicCount(), m_scanner.indexedUnboundedDynamicCount()
    );

    if (m_config.enabled) {
        ensurePracticeModeIfNeeded(playLayer);
    }
}

void AutoPilotEngine::onLevelInitialized(PlayLayer* playLayer) {
    if (!playLayer) return;
    m_inLevel = true;
    m_isPlatformer = playLayer->m_isPlatformer;
    m_lastPlayerMode = detectPlayerMode(playLayer->m_player1);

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
    m_pendingSolverCheckpoint = false;
    playLayer->m_tryPlaceCheckpoint = false;
    m_ticksSinceReplan = 0;
    m_ticksSinceReplanP2 = 0;
    m_replansThisRenderFrame = 0;
    m_replansThisRenderFrameP2 = 0;
    m_prevTouchingOrbP1 = nullptr;
    m_prevTouchingOrbCountP1 = 0;
    m_prevTouchingOrbP2 = nullptr;
    m_prevTouchingOrbCountP2 = 0;
    m_prevDualP2OnGround = true;
    m_prevIsDashing = false;
    m_prevDualP2IsDashing = false;
    m_prevIsDashingP2 = false;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_planner.reset();
    m_plannerP2.reset();
    m_lastPlan = PlanResult{};
    m_lastPlanP2 = PlanResult{};
    ++m_planVersion;
    m_scanner.resetDynamicMotionTracking();
    m_prevDualMode = false;
    m_seenUsedRingsP1.clear();
    m_seenUsedRingsP2.clear();
    m_lastClickedOrbId = 0;
    m_lastClickedOrbProgress = -1;
    m_lastSolverOverrideProgress = -10000;

    int frame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    m_currentProgress = frame;
    m_planStartProgress = frame;
    m_planStartProgressP2 = frame;
    m_lastPlayerMode = detectPlayerMode(playLayer->m_player1);

    bool hasActiveCheckpoints = playLayer->m_isPracticeMode
        && playLayer->m_checkpointArray
        && playLayer->m_checkpointArray->count() > 0;

    if (hasActiveCheckpoints) {
        // Re-apply Practice Fix snapshot ONLY when progressFrame matches GD's restored tick!
        if (m_lastLoadedCheckpoint) {
            if (auto it = m_checkpointFixes.find(m_lastLoadedCheckpoint);
                it != m_checkpointFixes.end() && it->second.progressFrame == frame) {
                applyPlayerFix(playLayer->m_player1, it->second.p1);
                if (playLayer->m_player2) {
                    applyPlayerFix(playLayer->m_player2, it->second.p2);
                }
                playLayer->m_randomSeed = it->second.randomSeed;
            }
        }

        if (m_config.mode == BotMode::Replay) {
            m_savedMacro.resetReplayCursor(frame + 1);
        } else {
            // Checkpoints are placed via processCheckpoints() at the end of substep `frame`,
            // so keep events <= frame and anchor the exact respawn state at `frame + 2`
            // (the very first 240Hz physics substep executed after reload!).
            int nextTick = frame + 2;
            m_recordingMacro.truncateAfterTick(frame);
            if (playLayer->m_player1) {
                cocos2d::CCPoint p1Pos = playLayer->m_player1->getPosition();
                m_recordingMacro.syncCheckpointRelease(
                    nextTick,
                    static_cast<int>(PlayerButton::Jump),
                    false,
                    true,
                    p1Pos.x,
                    p1Pos.y,
                    playLayer->m_player1->m_yVelocity
                );
                playLayer->m_player1->releaseAllButtons();
                playLayer->m_player1->m_jumpBuffered = false;
                playLayer->m_player1->m_isDashing = false;
            } else {
                m_recordingMacro.syncCheckpointRelease(nextTick, static_cast<int>(PlayerButton::Jump), false);
            }

            if (playLayer->m_gameState.m_isDualMode && playLayer->m_level && playLayer->m_level->m_twoPlayerMode) {
                if (playLayer->m_player2) {
                    cocos2d::CCPoint p2Pos = playLayer->m_player2->getPosition();
                    m_recordingMacro.syncCheckpointRelease(
                        nextTick,
                        static_cast<int>(PlayerButton::Jump),
                        true,
                        true,
                        p2Pos.x,
                        p2Pos.y,
                        playLayer->m_player2->m_yVelocity
                    );
                    playLayer->m_player2->releaseAllButtons();
                    playLayer->m_player2->m_jumpBuffered = false;
                    playLayer->m_player2->m_isDashing = false;
                } else {
                    m_recordingMacro.syncCheckpointRelease(nextTick, static_cast<int>(PlayerButton::Jump), true);
                }
            }
            m_lastAnchorProgress = nextTick;
            if (playLayer->m_player1) {
                float restoredX = playLayer->m_player1->getPosition().x;
                std::erase_if(m_runBreadcrumbs, [restoredX](Vec2 const& pt) {
                    return pt.x > restoredX + 20.f;
                });
            }
            m_solver.onRespawnAtCheckpoint(frame);
        }
    } else {
        m_currentProgress = 0;
        m_lastAnchorProgress = 0;
        m_planStartProgress = 0;
        m_botUsedThisAttempt = m_config.enabled;
        m_runBreadcrumbs.clear();

        if (m_config.mode == BotMode::Replay) {
            m_savedMacro.resetReplayCursor(0);
        } else {
            m_recordingMacro.startRecording(m_levelId, m_levelName);
            m_solver.onRespawnAtCheckpoint(0);
        }
    }
}

void AutoPilotEngine::onPostUpdate(PlayLayer* /*playLayer*/) {
    // Reset per-render-frame replan budgets once per visual frame so GD 2.2 multi-substep
    // catch-up frames (up to 16 substeps/frame) can NEVER spiral into a 1-4 FPS lag loop!
    m_replansThisRenderFrame = 0;
    m_replansThisRenderFrameP2 = 0;
}

void AutoPilotEngine::onLevelQuit() {
    (void)saveMemoryForCurrentLevel();
    m_inLevel = false;
    m_isPlatformer = false;
    m_botUsedThisAttempt = false;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_pendingSwitchToReplay = false;
    m_pendingPracticeEnable = false;
    m_pendingSolverCheckpoint = false;
    m_lastLoadedCheckpoint = nullptr;
    m_checkpointFixes.clear();
    m_scanner.clear();
    m_planner.reset();
    m_plannerP2.reset();
    m_solver.reset();
    m_memory.clear();
    m_runBreadcrumbs.clear();
    m_seenUsedRingsP1.clear();
    m_seenUsedRingsP2.clear();
    m_lastClickedOrbId = 0;
    m_lastClickedOrbProgress = -1;
    m_lastSolverOverrideProgress = -10000;
    m_replansThisRenderFrame = 0;
    m_replansThisRenderFrameP2 = 0;
    m_prevTouchingOrbP1 = nullptr;
    m_prevTouchingOrbCountP1 = 0;
    m_prevTouchingOrbP2 = nullptr;
    m_prevTouchingOrbCountP2 = 0;
    m_lastPlan = PlanResult{};
    m_lastPlanP2 = PlanResult{};
}

void AutoPilotEngine::onCheckpointStored(PlayLayer* playLayer, CheckpointObject* cp) {
    if (!playLayer || !cp) return;
    int frame = static_cast<int>(playLayer->m_gameState.m_currentProgress);

    CheckpointFixData fix{};
    fix.progressFrame = frame;
    fix.randomSeed = playLayer->m_randomSeed;
    fix.p1 = capturePlayerFix(playLayer->m_player1);
    fix.p2 = capturePlayerFix(playLayer->m_player2);
    m_checkpointFixes[cp] = fix;

    if (m_pendingSolverCheckpoint) {
        m_pendingSolverCheckpoint = false;
        cocos2d::CCPoint pos = playLayer->m_player1
            ? playLayer->m_player1->getPosition()
            : cocos2d::CCPoint{ 0.f, kGroundFloorY + 15.f };
        m_solver.onCheckpointPlaced(frame, pos.x, pos.y, m_botHoldingP1);
        if (m_solver.stats().totalAttempts > 0 || m_memory.dangerZoneCount() > 0) {
            m_memory.recordSafePath(m_solver.lastSafeSegment());
        }
        m_statusNote = fmt::format("Checkpoint #{} placed", m_solver.stats().checkpointsPlaced);
    }
}

void AutoPilotEngine::onCheckpointRemoved(CheckpointObject* cp) {
    if (!cp) return;
    m_checkpointFixes.erase(cp);
    if (m_lastLoadedCheckpoint == cp) {
        m_lastLoadedCheckpoint = nullptr;
    }
}

void AutoPilotEngine::onAllCheckpointsRemoved() {
    m_checkpointFixes.clear();
    m_lastLoadedCheckpoint = nullptr;
}

void AutoPilotEngine::onCheckpointLoaded(PlayLayer* playLayer, CheckpointObject* cp) {
    if (!playLayer || !cp) return;
    m_lastLoadedCheckpoint = cp;

    int const restoredFrame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    if (auto it = m_checkpointFixes.find(cp);
        it != m_checkpointFixes.end() && it->second.progressFrame == restoredFrame) {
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

    // Capture exact pre-input player physics state BEFORE handleButton runs (since ringJump,
    // Ball flip, or Spider teleport can mutate velocity/position inside pushButton!).
    bool hasState = (playLayer->m_player1 != nullptr);
    cocos2d::CCPoint prePos = hasState ? playLayer->m_player1->getPosition() : cocos2d::CCPoint{ 0.f, 0.f };
    double preYVel = hasState ? playLayer->m_player1->m_yVelocity : 0.0;

    m_botHoldingP1 = hold;
    m_injectingInput = true;
    playLayer->handleButton(hold, static_cast<int>(PlayerButton::Jump), true);
    m_injectingInput = false;

    if (m_config.mode != BotMode::Replay) {
        m_recordingMacro.recordInput(
            frame, hold, static_cast<int>(PlayerButton::Jump), false,
            hasState, prePos.x, prePos.y, preYVel
        );
        m_lastAnchorProgress = frame;
    }
}

void AutoPilotEngine::applyButtonP2(PlayLayer* playLayer, bool hold, int frame) {
    if (!playLayer || hold == m_botHoldingP2) return;

    bool hasState = (playLayer->m_player2 != nullptr);
    cocos2d::CCPoint prePos = hasState ? playLayer->m_player2->getPosition() : cocos2d::CCPoint{ 0.f, 0.f };
    double preYVel = hasState ? playLayer->m_player2->m_yVelocity : 0.0;

    m_botHoldingP2 = hold;
    m_injectingInput = true;
    playLayer->handleButton(hold, static_cast<int>(PlayerButton::Jump), false);
    m_injectingInput = false;

    if (m_config.mode != BotMode::Replay) {
        m_recordingMacro.recordInput(
            frame, hold, static_cast<int>(PlayerButton::Jump), true,
            hasState, prePos.x, prePos.y, preYVel
        );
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
    m_lastPlayerMode = detectPlayerMode(playLayer->m_player1);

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

    // ---- Mode 4: Frame-Exact State-Anchored Macro Replay ----
    if (m_config.mode == BotMode::Replay) {
        if (!m_savedMacro.hasAnyEvents()) {
            m_statusNote = "No saved macro - solve in Hybrid first";
            return;
        }
        m_savedMacro.consumeEventsUpTo(frame, m_replayEventsScratch);
        for (auto const& ev : m_replayEventsScratch) {
            PlayerObject* tp = ev.player2 ? playLayer->m_player2 : playLayer->m_player1;

            // Frame-Fix Accuracy Anchor: lock player pre-step (x, y, yVelocity) to recorded trajectory
            // so FPS jitter, TPS hooks, or checkpoint boundaries can never accumulate drift!
            if (m_config.replayAccuracyFix && ev.hasState && tp && !tp->m_isDead
                && std::abs(frame - ev.tick) <= 2) {
                cocos2d::CCPoint cur = tp->getPosition();
                if (std::abs(cur.x - ev.x) < 48.f && std::abs(cur.y - ev.y) < 72.f) {
                    cocos2d::CCPoint const anchorPos{ ev.x, ev.y };
                    tp->setPosition(anchorPos);
                    tp->m_position = anchorPos;
                    tp->m_yVelocity = ev.yVel;
                }
            }

            if (ev.button <= 0) {
                continue; // Periodic trajectory state anchor (no button transition)
            }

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

    // Record breadcrumbs & track recently clicked orbs for persistent LevelMemory learning.
    if (!isHalfTick) {
        if (usePracticeSolver) {
            m_solver.observePosition(p1State.x, p1State.y);
        }
        if (m_runBreadcrumbs.size() < 2048) {
            if (m_runBreadcrumbs.empty()) {
                m_runBreadcrumbs.push_back({ p1State.x, p1State.y });
            } else {
                Vec2 const& lastPt = m_runBreadcrumbs.back();
                float dx = p1State.x - lastPt.x;
                float dy = p1State.y - lastPt.y;
                if (dx * dx + dy * dy >= 70.f * 70.f) {
                    m_runBreadcrumbs.push_back({ p1State.x, p1State.y });
                }
            }
        }
    }

    // Track EACH newly activated orb ONCE on its first activation tick (never ping-ponging
    // between P1 and P2 in Dual Mode or across multiple held orbs in m_usedRings!).
    auto inspectUsedRings = [&](PlayerObject* p, std::unordered_set<int>& seen) {
        if (!p) return;
        if (p->m_usedRings.empty()) {
            if (!seen.empty()) seen.clear();
            return;
        }
        cocos2d::CCPoint pPos = p->getPosition();
        for (int ringId : p->m_usedRings) {
            if (ringId != 0 && seen.insert(ringId).second) {
                m_lastClickedOrbId = ringId;
                m_lastClickedOrbProgress = frame;
                m_lastClickedOrbX = pPos.x;
                m_lastClickedOrbY = pPos.y;
            }
        }
    };
    inspectUsedRings(playLayer->m_player1, m_seenUsedRingsP1);
    if (playLayer->m_gameState.m_isDualMode && playLayer->m_player2
        && !(playLayer->m_level && playLayer->m_level->m_twoPlayerMode)) {
        inspectUsedRings(playLayer->m_player2, m_seenUsedRingsP2);
    }
    if (m_lastClickedOrbId != 0 && frame - m_lastClickedOrbProgress >= 140) {
        // Survived >= 0.29s cleanly past the orb: immediately exonerate it from trap suspicion!
        m_memory.recordOrbSucceeded(m_lastClickedOrbId);
        m_lastClickedOrbId = 0;
    }

    bool const isOnePlayerDual = playLayer->m_gameState.m_isDualMode
        && playLayer->m_player2
        && !(playLayer->m_level && playLayer->m_level->m_twoPlayerMode);

    // Edge-triggered orb detection: triggers an instant crisp replan when entering a NEW orb,
    // without spamming 240 replans/sec while coasting through a 40-orb wall (Silent Clubstep 2%!).
    int const orbCountP1 = playLayer->m_player1->m_touchingRings
        ? static_cast<int>(playLayer->m_player1->m_touchingRings->count())
        : 0;
    void* const firstOrbP1 = (orbCountP1 > 0)
        ? static_cast<void*>(playLayer->m_player1->m_touchingRings->objectAtIndex(0))
        : nullptr;
    bool const enteredNewOrbP1 = (orbCountP1 > 0)
        && (firstOrbP1 != m_prevTouchingOrbP1 || orbCountP1 != m_prevTouchingOrbCountP1);

    int orbCountDualP2 = 0;
    void* firstOrbDualP2 = nullptr;
    bool enteredNewOrbDualP2 = false;
    bool dualP2OnGroundNow = m_prevDualP2OnGround;
    bool dualP2IsDashingNow = m_prevDualP2IsDashing;
    if (isOnePlayerDual) {
        dualP2OnGroundNow = playLayer->m_player2->m_isOnGround;
        dualP2IsDashingNow = playLayer->m_player2->m_isDashing;
        orbCountDualP2 = playLayer->m_player2->m_touchingRings
            ? static_cast<int>(playLayer->m_player2->m_touchingRings->count())
            : 0;
        firstOrbDualP2 = (orbCountDualP2 > 0)
            ? static_cast<void*>(playLayer->m_player2->m_touchingRings->objectAtIndex(0))
            : nullptr;
        enteredNewOrbDualP2 = (orbCountDualP2 > 0)
            && (firstOrbDualP2 != m_prevTouchingOrbP2 || orbCountDualP2 != m_prevTouchingOrbCountP2);
    }
    bool const touchingOrbNow = (orbCountP1 > 0) || (isOnePlayerDual && orbCountDualP2 > 0);
    bool const enteredNewOrb = enteredNewOrbP1 || enteredNewOrbDualP2;

    std::optional<bool> solverOverride;
    if (usePracticeSolver) {
        solverOverride = m_solver.decideInput(frame);
    }

    bool desiredHoldP1 = m_botHoldingP1;

    if (solverOverride.has_value()) {
        desiredHoldP1 = *solverOverride;
        m_lastSolverOverrideProgress = frame;
        m_ticksSinceReplan = 0; // Immediately replan on handoff back to Live AI
        m_statusNote = fmt::format("Solver: {}", m_solver.activeStrategyName());
    } else if (useLiveAI) {
        int interval = std::clamp(m_config.replanIntervalTicks, 1, 16);
        bool stateTransition = (p1State.onGround != m_prevOnGround)
            || (p1State.mode != m_prevPlayerMode)
            || (p1State.upsideDown != m_prevUpsideDown)
            || (p1State.mini != m_prevMini)
            || (p1State.isDashing != m_prevIsDashing)
            || (isOnePlayerDual != m_prevDualMode)
            || (isOnePlayerDual && (dualP2OnGroundNow != m_prevDualP2OnGround))
            || (isOnePlayerDual && (dualP2IsDashingNow != m_prevDualP2IsDashing));
        bool waveUrgentReplan = (p1State.mode == PlayerMode::Wave)
            && (m_ticksSinceReplan >= 2
                || (m_ticksSinceReplan >= 1 && (!m_lastPlan.survivedHorizon || m_lastPlan.minClearance < 10.f)));
        bool shipUrgentReplan = (p1State.mode == PlayerMode::Ship)
            && ((!m_lastPlan.survivedHorizon || m_lastPlan.minClearance < 14.f) && m_ticksSinceReplan >= 2);
        bool ufoUrgentReplan = (p1State.mode == PlayerMode::UFO || p1State.mode == PlayerMode::Swing)
            && ((!m_lastPlan.survivedHorizon || m_lastPlan.minClearance < 14.f) && m_ticksSinceReplan >= 2);
        bool robotActiveBoostReplan = (p1State.mode == PlayerMode::Robot)
            && p1State.robotBoosting
            && (m_ticksSinceReplan >= 2);
        bool fpUrgentReplan = !m_lastPlan.survivedHorizon
            || m_lastPlan.fallDoomed
            || (m_lastPlan.minClearance < 4.5f);
        bool fpCrispReplan = (m_lastPlan.precision240Hz
            || (m_lastPlan.minClearance < 8.f)
            || (usePracticeSolver && m_solver.stats().currentCheckpointAttempts > 0 && m_lastPlan.minClearance < 16.f))
            && (m_ticksSinceReplan >= 2);
        bool forceReplan = (m_ticksSinceReplan == 0)
            || stateTransition
            || enteredNewOrb
            || fpUrgentReplan
            || fpCrispReplan
            || waveUrgentReplan
            || shipUrgentReplan
            || ufoUrgentReplan
            || robotActiveBoostReplan;

        // Adaptive cadence:
        // - Full 240Hz (every 4.167ms tick!) when evading frame-perfects (<4.5u), tight falls, or
        //   no-horizon survival so a 200/240 FPS single-tick window is NEVER skipped!
        // - Crisp 120Hz (with exact 240Hz schedule + edge-triggered replans) on solved 240Hz plans.
        // - Relax to 60Hz ONLY when cruising cleanly at <=1x speed with >24u margin and no fall hazard!
        int effectiveInterval = fpUrgentReplan ? 1 : interval;
        if (!fpUrgentReplan && !m_lastPlan.precision240Hz
            && m_lastPlan.survivedHorizon && !m_lastPlan.fallDoomed && m_lastPlan.minClearance > 24.f
            && p1State.playerSpeed <= 1.0f
            && p1State.mode != PlayerMode::Wave) {
            effectiveInterval = std::max(interval, 4);
        }

        // Per-render-frame replan budget: prevents GD 2.2 multi-substep catch-up loops from
        // running 8..16 heavy replans in a single visual frame (1-4 FPS death spiral!).
        // On 240Hz normal play (1 substep/frame), m_replansThisRenderFrame is always 0.
        // On multi-substep frames, subsequent substeps play the exact 240Hz actionSchedule
        // unless an emergency stateTransition / new orb / unsolved plan allows 1 extra replan (cap 2).
        int const curStepUnits = std::max(1, m_lastPlan.stepProgressUnits);
        size_t const curSchedIdx = static_cast<size_t>(std::max(0, (frame - m_planStartProgress) / curStepUnits));
        bool const hasValidSchedule = m_lastPlan.survivedHorizon
            && !m_lastPlan.fallDoomed
            && (curSchedIdx < m_lastPlan.actionSchedule.size());
        bool const withinRenderBudget = (m_replansThisRenderFrame == 0)
            || (m_replansThisRenderFrame < 2 && (stateTransition || enteredNewOrb || !hasValidSchedule));

        if (withinRenderBudget && (forceReplan || m_ticksSinceReplan >= effectiveInterval)) {
            float effLookaheadSec = (p1State.mode == PlayerMode::Wave)
                ? std::min(m_config.lookaheadSeconds, 0.90f)
                : m_config.lookaheadSeconds;
            float lookaheadDist = std::max(
                320.f,
                PhysicsSim::horizontalSpeed(p1State) * (effLookaheadSec + 0.18f)
            );
            float memMinX = p1State.goingLeft ? (p1State.x - lookaheadDist - 120.f) : (p1State.x - 120.f);
            float memMaxX = p1State.goingLeft ? (p1State.x + 120.f) : (p1State.x + lookaheadDist + 120.f);
            m_memory.queryWindow(memMinX, memMaxX, m_memorySliceScratch);
            MemorySlice const* memPtr = m_memorySliceScratch.empty() ? nullptr : &m_memorySliceScratch;

            if (isOnePlayerDual) {
                SimState p2State = LevelScanner::extractPlayerState(
                    playLayer, playLayer->m_player2, m_botHoldingP1
                );
                m_scanner.queryLookaheadDual(p1State, p2State, lookaheadDist, m_nearbyScratch, frame);
                m_lastPlan = m_planner.plan(
                    p1State,
                    m_nearbyScratch,
                    m_solver.deathZones(),
                    m_config,
                    &p2State,
                    memPtr
                );
            } else {
                m_scanner.queryLookahead(p1State, lookaheadDist, m_nearbyScratch, false, frame);
                m_lastPlan = m_planner.plan(
                    p1State,
                    m_nearbyScratch,
                    m_solver.deathZones(),
                    m_config,
                    nullptr,
                    memPtr
                );
            }
            ++m_planVersion;
            ++m_replansThisRenderFrame;
            m_planStartProgress = frame;
            m_ticksSinceReplan = 0;
        }

        // Follow planned action schedule cleanly between replans
        // (stepProgressUnits = 2 for 240Hz Pass 2, 4 for 120Hz Wave, 8 for 60Hz other modes).
        int stepUnits = std::max(1, m_lastPlan.stepProgressUnits);
        size_t schedIdx = static_cast<size_t>(std::max(0, (frame - m_planStartProgress) / stepUnits));
        if (schedIdx < m_lastPlan.actionSchedule.size()) {
            desiredHoldP1 = m_lastPlan.actionSchedule[schedIdx];
            // Trigger fresh replan right before a planned button edge so jumps/clicks fire on exact state!
            if (schedIdx + 1 < m_lastPlan.actionSchedule.size()
                && m_lastPlan.actionSchedule[schedIdx + 1] != desiredHoldP1) {
                m_ticksSinceReplan = std::max(m_ticksSinceReplan, effectiveInterval - 1);
            }
        } else {
            desiredHoldP1 = m_lastPlan.holdButton;
        }

        ++m_ticksSinceReplan;
        if (usePracticeSolver && m_solver.stats().currentCheckpointAttempts > 0) {
            m_statusNote = fmt::format(
                "AI{} retry #{} ({:.1f}u)",
                m_lastPlan.precision240Hz ? " 240Hz" : "",
                m_solver.stats().currentCheckpointAttempts,
                std::min(m_lastPlan.minClearance, 99.f)
            );
        } else if (m_lastPlan.precision240Hz && m_lastPlan.survivedHorizon && !m_lastPlan.fallDoomed) {
            m_statusNote = fmt::format("AI 240Hz FP ({:.1f}u)", std::min(m_lastPlan.minClearance, 99.f));
        } else if (m_lastPlan.fallDoomed) {
            m_statusNote = "AI avoiding pit fall";
        } else {
            m_statusNote = m_lastPlan.survivedHorizon
                ? fmt::format("AI clear ({:.0f}u)", std::min(m_lastPlan.minClearance, 99.f))
                : "AI evading tight obstacle";
        }
    } else {
        desiredHoldP1 = false;
        m_statusNote = "Practice Solver probing";
    }

    m_prevOnGround = p1State.onGround;
    m_prevUpsideDown = p1State.upsideDown;
    m_prevMini = p1State.mini;
    m_prevIsDashing = p1State.isDashing;
    m_prevDualMode = isOnePlayerDual;
    m_prevDualP2OnGround = dualP2OnGroundNow;
    m_prevDualP2IsDashing = dualP2IsDashingNow;
    m_prevPlayerMode = p1State.mode;
    m_prevTouchingOrbP1 = firstOrbP1;
    m_prevTouchingOrbCountP1 = orbCountP1;
    if (isOnePlayerDual) {
        m_prevTouchingOrbP2 = firstOrbDualP2;
        m_prevTouchingOrbCountP2 = orbCountDualP2;
    }

    cocos2d::CCPoint const prePosP1 = playLayer->m_player1->getPosition();
    double const preYVelP1 = playLayer->m_player1->m_yVelocity;

    applyButtonP1(playLayer, desiredHoldP1, frame);

    // Emit periodic trajectory state anchors every 0.25s (120 progress units) so even long
    // Ship/Wave glides or flat runs stay 100% immune to floating-point drift during Replay!
    if (!isHalfTick && frame > 0 && frame - m_lastAnchorProgress >= 120) {
        m_recordingMacro.recordStateAnchor(frame, false, prePosP1.x, prePosP1.y, preYVelP1);
        m_lastAnchorProgress = frame;
    }

    // Handle 2-player Dual Mode independently with its own 240Hz/120Hz/60Hz adaptive cadence,
    // edge-triggered orb/transition triggers, render-frame budget, and action-schedule playback!
    if (playLayer->m_gameState.m_isDualMode
        && playLayer->m_player2
        && !playLayer->m_player2->m_isDead
        && playLayer->m_level
        && playLayer->m_level->m_twoPlayerMode
        && useLiveAI) {
        SimState p2State = LevelScanner::extractPlayerState(playLayer, playLayer->m_player2, m_botHoldingP2);
        int intervalP2 = std::clamp(m_config.replanIntervalTicks, 1, 16);
        bool stateTransitionP2 = (p2State.onGround != m_prevOnGroundP2)
            || (p2State.mode != m_prevPlayerModeP2)
            || (p2State.upsideDown != m_prevUpsideDownP2)
            || (p2State.mini != m_prevMiniP2)
            || (p2State.isDashing != m_prevIsDashingP2);
        int const orbCount2P = playLayer->m_player2->m_touchingRings
            ? static_cast<int>(playLayer->m_player2->m_touchingRings->count())
            : 0;
        void* const firstOrb2P = (orbCount2P > 0)
            ? static_cast<void*>(playLayer->m_player2->m_touchingRings->objectAtIndex(0))
            : nullptr;
        bool const enteredNewOrbP2 = (orbCount2P > 0)
            && (firstOrb2P != m_prevTouchingOrbP2 || orbCount2P != m_prevTouchingOrbCountP2);
        bool waveUrgentP2 = (p2State.mode == PlayerMode::Wave)
            && (m_ticksSinceReplanP2 >= 2
                || (m_ticksSinceReplanP2 >= 1 && (!m_lastPlanP2.survivedHorizon || m_lastPlanP2.minClearance < 10.f)));
        bool fpUrgentP2 = !m_lastPlanP2.survivedHorizon
            || m_lastPlanP2.fallDoomed
            || (m_lastPlanP2.minClearance < 4.5f);
        bool fpCrispP2 = (m_lastPlanP2.precision240Hz || m_lastPlanP2.minClearance < 8.f)
            && (m_ticksSinceReplanP2 >= 2);
        int effIntervalP2 = fpUrgentP2 ? 1 : intervalP2;
        int const curStepUnitsP2 = std::max(1, m_lastPlanP2.stepProgressUnits);
        size_t const curSchedIdxP2 = static_cast<size_t>(std::max(0, (frame - m_planStartProgressP2) / curStepUnitsP2));
        bool const hasValidSchedP2 = m_lastPlanP2.survivedHorizon
            && !m_lastPlanP2.fallDoomed
            && (curSchedIdxP2 < m_lastPlanP2.actionSchedule.size());
        bool const withinBudgetP2 = (m_replansThisRenderFrameP2 == 0)
            || (m_replansThisRenderFrameP2 < 2 && (stateTransitionP2 || enteredNewOrbP2 || !hasValidSchedP2));

        if (withinBudgetP2 && (m_ticksSinceReplanP2 == 0 || stateTransitionP2 || enteredNewOrbP2
            || fpUrgentP2 || fpCrispP2 || waveUrgentP2
            || m_ticksSinceReplanP2 >= effIntervalP2)) {
            float effLookSecP2 = (p2State.mode == PlayerMode::Wave)
                ? std::min(m_config.lookaheadSeconds, 0.90f)
                : m_config.lookaheadSeconds;
            float lookaheadDistP2 = std::max(
                320.f,
                PhysicsSim::horizontalSpeed(p2State) * (effLookSecP2 + 0.18f)
            );
            m_scanner.queryLookahead(p2State, lookaheadDistP2, m_nearbyScratch, true, frame);
            float p2MemMinX = p2State.goingLeft ? (p2State.x - lookaheadDistP2 - 120.f) : (p2State.x - 120.f);
            float p2MemMaxX = p2State.goingLeft ? (p2State.x + 120.f) : (p2State.x + lookaheadDistP2 + 120.f);
            m_memory.queryWindow(p2MemMinX, p2MemMaxX, m_memorySliceScratch);
            MemorySlice const* p2MemPtr = m_memorySliceScratch.empty() ? nullptr : &m_memorySliceScratch;
            m_lastPlanP2 = m_plannerP2.plan(
                p2State, m_nearbyScratch, m_solver.deathZones(), m_config, nullptr, p2MemPtr
            );
            ++m_replansThisRenderFrameP2;
            m_planStartProgressP2 = frame;
            m_ticksSinceReplanP2 = 0;
        }

        int stepUnitsP2 = std::max(1, m_lastPlanP2.stepProgressUnits);
        size_t schedIdxP2 = static_cast<size_t>(std::max(0, (frame - m_planStartProgressP2) / stepUnitsP2));
        bool desiredHoldP2 = m_botHoldingP2;
        if (schedIdxP2 < m_lastPlanP2.actionSchedule.size()) {
            desiredHoldP2 = m_lastPlanP2.actionSchedule[schedIdxP2];
            if (schedIdxP2 + 1 < m_lastPlanP2.actionSchedule.size()
                && m_lastPlanP2.actionSchedule[schedIdxP2 + 1] != desiredHoldP2) {
                m_ticksSinceReplanP2 = std::max(m_ticksSinceReplanP2, effIntervalP2 - 1);
            }
        } else {
            desiredHoldP2 = m_lastPlanP2.holdButton;
        }
        ++m_ticksSinceReplanP2;
        m_prevOnGroundP2 = p2State.onGround;
        m_prevUpsideDownP2 = p2State.upsideDown;
        m_prevMiniP2 = p2State.mini;
        m_prevIsDashingP2 = p2State.isDashing;
        m_prevPlayerModeP2 = p2State.mode;
        m_prevTouchingOrbP2 = firstOrb2P;
        m_prevTouchingOrbCountP2 = orbCount2P;
        applyButtonP2(playLayer, desiredHoldP2, frame);
    }

    if (usePracticeSolver) {
        // Observe every applied input edge unconditionally (240Hz & half-tick / CBF exact!).
        m_solver.observeAppliedInput(frame, m_botHoldingP1);
    }

    if (usePracticeSolver && !isHalfTick) {
        // Place progress checkpoints when safely advancing and NOT inside an orb wall, mid-dash,
        // mid-air on Dual P2 grounded mode, escaping into sky, or plunging into an unverified pit!
        bool isSafeAir = p1State.mode == PlayerMode::Ship
            || p1State.mode == PlayerMode::Wave
            || p1State.mode == PlayerMode::UFO
            || p1State.mode == PlayerMode::Swing;
        bool escapingIntoSky = p1State.upsideDown && !p1State.hasCeiling && p1State.vy > 150.f;
        bool plungingUnbounded = !p1State.upsideDown && !p1State.hasCeiling && !p1State.onGround && p1State.vy < -280.f;
        bool p2UnstableAir = false;
        if (isOnePlayerDual && playLayer->m_player2) {
            PlayerMode p2m = detectPlayerMode(playLayer->m_player2);
            bool p2SafeAir = (p2m == PlayerMode::Ship || p2m == PlayerMode::Wave
                || p2m == PlayerMode::UFO || p2m == PlayerMode::Swing);
            p2UnstableAir = !playLayer->m_player2->m_isOnGround && !p2SafeAir;
        }

        bool isStable = !p1State.isDashing
            && !(isOnePlayerDual && playLayer->m_player2 && playLayer->m_player2->m_isDashing)
            && !touchingOrbNow
            && !p2UnstableAir
            && !escapingIntoSky
            && !plungingUnbounded
            && (!useLiveAI || (m_lastPlan.survivedHorizon && !m_lastPlan.fallDoomed && m_lastPlan.minClearance > 2.5f))
            && (p1State.onGround || isSafeAir);

        if (m_solver.shouldPlaceCheckpoint(frame, p1State.x, p1State.mode, isStable, m_botHoldingP1, m_config)) {
            // Schedule GD's native PlayLayer::processCheckpoints() to call markCheckpoint()
            // at the exact end of THIS 240Hz substep!
            playLayer->m_tryPlaceCheckpoint = true;
            m_pendingSolverCheckpoint = true;
        }
    }
}

void AutoPilotEngine::onPlayerDestroyed(PlayLayer* playLayer, PlayerObject* player) {
    if (!m_config.enabled || !playLayer || !player || m_deathHandledThisAttempt) return;
    m_deathHandledThisAttempt = true;
    m_pendingSolverCheckpoint = false;
    playLayer->m_tryPlaceCheckpoint = false;

    int deathFrame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    cocos2d::CCPoint deathPos = player->getPosition();
    releaseBotButtons(playLayer);

    if (m_config.mode == BotMode::Replay) {
        m_statusNote = "Replay desynced - re-solve in Hybrid";
        return;
    }

    // Feed persistent LevelMemory: record death point & blame ONLY an orb clicked <= 0.15s ago
    // during genuine Live AI control (never during dashing or PracticeSolver blind sweeps,
    // which click orbs at arbitrary wrong frames and smash into narrow tunnels!).
    // Otherwise auto-exonerate any falsely suspected trap orb near the death point!
    bool const diedWhileDashing = player->m_isDashing
        || (playLayer->m_gameState.m_isDualMode && playLayer->m_player2 && playLayer->m_player2->m_isDashing);
    bool const diedInSolverSweep = (m_lastSolverOverrideProgress >= 0)
        && (deathFrame - m_lastSolverOverrideProgress <= 180);
    if (!diedInSolverSweep) {
        m_memory.recordDeath(deathPos.x, deathPos.y);
        if (!diedWhileDashing && m_lastClickedOrbId != 0 && deathFrame - m_lastClickedOrbProgress <= 72) {
            m_memory.recordOrbLedToDeath(m_lastClickedOrbId, m_lastClickedOrbX, m_lastClickedOrbY);
        } else {
            m_memory.exonerateTrapOrbsNear(deathPos.x, deathPos.y);
        }
    }
    m_lastClickedOrbId = 0;
    m_lastClickedOrbProgress = -1;
    m_lastSolverOverrideProgress = -10000;
    m_lastClickedOrbX = 0.f;
    m_lastClickedOrbY = 0.f;

    SolverAction action = m_solver.onPlayerDeath(
        deathFrame,
        deathPos.x,
        deathPos.y,
        m_lastPlayerMode,
        m_config
    );

    if (action == SolverAction::BacktrackPopCheckpoint && playLayer->m_isPracticeMode) {
        auto const& btInfo = m_solver.lastBacktrackInfo();
        m_memory.recordDoomedPath(btInfo.doomedPath, btInfo.forkX, btInfo.doomedX, btInfo.doomedY);

        if (playLayer->m_checkpointArray && playLayer->m_checkpointArray->count() > 0) {
            playLayer->removeCheckpoint(false);
            m_statusNote = fmt::format("Memorized dead-end (BT #{})", m_solver.stats().backtracks);
        }
    }
}

void AutoPilotEngine::onLevelComplete(PlayLayer* playLayer) {
    if (!playLayer) return;
    int finalFrame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    releaseBotButtons(playLayer);

    if (!m_config.enabled) return;

    if (m_config.mode != BotMode::Replay) {
        m_memory.recordSafePath(m_runBreadcrumbs);
        (void)saveMemoryForCurrentLevel();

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
        m_lastAnchorProgress = 0;
        m_recordingMacro.startRecording(m_levelId, m_levelName);
        pl->resetLevelFromStart();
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
    snap.memoryNodes = memoryEntryCount();
    snap.solverStats = m_solver.stats();
    snap.statusNote = m_statusNote;
    return snap;
}

} // namespace autopilot
