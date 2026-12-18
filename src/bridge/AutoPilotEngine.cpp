#include "bridge/AutoPilotEngine.hpp"

#include <Geode/ui/Notification.hpp>
#include <asp/fs/fs.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>

#ifdef GEODE_IS_WINDOWS
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#endif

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

// Compute real-time replan interval in active decision frames so CPU load stays low & constant
// across 60Hz, 120Hz, 144Hz, 240Hz, and 360Hz while preserving full native-Hz schedule execution!
int computeReplanIntervalTicks(
    SimState const& state,
    PlanResult const& plan,
    bool hasValidSchedule,
    float activeFps,
    int rawReplanSetting,
    bool hasRecentRetry,
    bool isTwoPlayerDual = false
) noexcept {
    float const userScale = static_cast<float>(std::clamp(rawReplanSetting, 1, 12)) * 0.5f;
    auto msToTicks = [activeFps](float ms) noexcept -> int {
        return std::max(1, static_cast<int>(std::lround((ms * 0.001f) * activeFps)));
    };

    bool const isWave = (state.mode == PlayerMode::Wave);
    bool const isShip = (state.mode == PlayerMode::Ship);
    bool const isBallOrSpider = (state.mode == PlayerMode::Ball || state.mode == PlayerMode::Spider);
    bool const isUfoOrSwing = (state.mode == PlayerMode::UFO || state.mode == PlayerMode::Swing);
    bool const isRobotBoost = (state.mode == PlayerMode::Robot) && state.robotBoosting;

    // When the planner already failed to find a surviving path (e.g. unavoidable wall ahead),
    // Pass 1 + Pass 2 both execute — throttle to ~32ms solo (~45ms in 2P Dual) so failing plans
    // NEVER trigger a 18 FPS lag spiral! Genuine state transitions / new orbs still replan instantly.
    if (!plan.survivedHorizon) {
        return msToTicks((isTwoPlayerDual ? 45.f : 32.f) * userScale);
    }

    // Ultra-crisp ~16ms (60 Hz) cadence for immediate surviving emergencies or razor-thin (< 4.5u) Demon gaps.
    bool const needsUltraCrisp = !hasValidSchedule
        || plan.fallDoomed
        || (plan.minClearance < 4.5f);
    if (needsUltraCrisp) {
        return msToTicks((isTwoPlayerDual ? 22.f : 16.f) * userScale);
    }

    // Crisp ~25ms (40 Hz) cadence for tight clearance, Wave, moving triggers, dashing, tight Ball/Spider, or Robot boost.
    bool const needsCrisp = plan.hasMovingObjects
        || plan.precision240Hz
        || state.isDashing
        || (plan.minClearance < 8.f)
        || isWave
        || isRobotBoost
        || (isBallOrSpider && plan.minClearance < 12.f)
        || ((isShip || isUfoOrSwing) && plan.minClearance < 14.f)
        || (hasRecentRetry && plan.minClearance < 16.f);
    if (needsCrisp) {
        return msToTicks((isTwoPlayerDual ? 30.f : 25.f) * userScale);
    }

    // Relaxed ~66ms (15 Hz) cruising cadence in wide-open static terrain (zero wasted CPU!).
    if (plan.minClearance > 20.f && state.playerSpeed <= 1.15f) {
        return msToTicks(66.f * userScale);
    }

    // Standard ~40ms (25 Hz) cadence for normal Ship / UFO / Cube / Ball / Spider / Robot gameplay.
    return msToTicks(40.f * userScale);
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
    m_config.matchGameFps = mod->getSettingValue<bool>("match-game-fps");
    refreshConfiguredFps();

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
            // Cleanly flush any pre-held manual physical jump button so PlayerObject and m_botHolding
            // start 100% synchronized, and trigger an immediate replan on the next physics tick!
            m_botHoldingP1 = false;
            m_botHoldingP2 = false;
            m_injectingInput = true;
            pl->handleButton(false, static_cast<int>(PlayerButton::Jump), true);
            if (pl->m_player2) {
                pl->handleButton(false, static_cast<int>(PlayerButton::Jump), false);
            }
            m_injectingInput = false;
            m_ticksSinceReplan = 0;
            m_ticksSinceReplanP2 = 0;
            m_pendingUrgentReplan = true;
            m_pendingUrgentReplanP2 = true;
            if (m_config.mode == BotMode::Replay) {
                if (!m_savedMacro.hasCompletedMacro()) {
                    loadMacroForCurrentLevel();
                }
                m_savedMacro.resetReplayCursor(m_currentProgress);
            }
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
        if (auto* pl = PlayLayer::get(); pl && m_config.enabled && m_savedMacro.hasAnyEvents()) {
            bool const wantHold1 = m_savedMacro.isHoldingAtTick(m_currentProgress, 1, false);
            bool const wantHold2 = m_savedMacro.isHoldingAtTick(m_currentProgress, 1, true);
            if (wantHold1 != m_botHoldingP1) {
                m_botHoldingP1 = wantHold1;
                m_injectingInput = true;
                pl->handleButton(wantHold1, static_cast<int>(PlayerButton::Jump), true);
                m_injectingInput = false;
            }
            if (pl->m_player2 && wantHold2 != m_botHoldingP2) {
                m_botHoldingP2 = wantHold2;
                m_injectingInput = true;
                pl->handleButton(wantHold2, static_cast<int>(PlayerButton::Jump), false);
                m_injectingInput = false;
            }
            m_savedMacro.resetReplayCursor(m_currentProgress + 1);
        }
    } else {
        m_ticksSinceReplan = 0;
        m_ticksSinceReplanP2 = 0;
        m_pendingUrgentReplan = true;
        m_pendingUrgentReplanP2 = true;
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

void AutoPilotEngine::setMatchGameFps(bool match) {
    m_config.matchGameFps = match;
    Mod::get()->setSettingValue<bool>("match-game-fps", match);
    refreshConfiguredFps();
}

float AutoPilotEngine::snapStandardFps(float rawFps) noexcept {
    float const clamped = std::clamp(rawFps, 30.f, 360.f);
    static constexpr float kStd[] = {
        60.f, 75.f, 90.f, 100.f, 120.f, 144.f, 165.f, 180.f, 200.f, 240.f, 300.f, 360.f
    };
    for (float s : kStd) {
        if (std::abs(clamped - s) <= s * 0.035f) {
            return s;
        }
    }
    return std::round(clamped);
}

float AutoPilotEngine::readConfiguredRefreshRate() noexcept {
    // Reads the CONFIGURED target refresh rate / FPS from GD settings & monitor settings
    // (100% immune to temporary frame drops or CPU load!).
    auto* gm = GameManager::get();
    bool const vsyncOn = gm ? gm->getGameVariable("0030") : false;
    bool const customFpsOn = gm ? gm->getGameVariable("0116") : false;

    float directorFps = 0.f;
    if (auto* dir = CCDirector::sharedDirector()) {
        double const iv = dir->getAnimationInterval();
        if (iv >= 0.0005 && iv <= 0.05) {
            directorFps = static_cast<float>(1.0 / iv);
        }
    }

    // 1. VSync ON ("0030"): game locks to monitor's configured display refresh rate (Hz).
    if (vsyncOn) {
#ifdef GEODE_IS_WINDOWS
        DEVMODEW dm{};
        dm.dmSize = sizeof(dm);
        if (EnumDisplaySettingsW(nullptr, ENUM_CURRENT_SETTINGS, &dm)
            && dm.dmDisplayFrequency >= 30 && dm.dmDisplayFrequency <= 480) {
            return std::clamp(static_cast<float>(dm.dmDisplayFrequency), 30.f, 360.f);
        }
#endif
        if (directorFps >= 30.f) {
            return snapStandardFps(directorFps);
        }
        return 60.f;
    }

    // 2. GD 2.2 Graphics Settings -> Unlock FPS ("0116") with custom target (`m_customFPSTarget`).
    if (gm && customFpsOn && gm->m_customFPSTarget >= 30.f && gm->m_customFPSTarget <= 2400.f) {
        // Honor an external FPS bypass mod (MegaHack/Eclipse/QOLMod) if it explicitly overrode
        // CCDirector's animationInterval away from both 60Hz and m_customFPSTarget.
        if (directorFps >= 30.f
            && std::abs(directorFps - 60.f) > 2.f
            && std::abs(directorFps - gm->m_customFPSTarget) > 4.f) {
            return std::round(std::clamp(directorFps, 30.f, 360.f));
        }
        return std::round(std::clamp(gm->m_customFPSTarget, 30.f, 360.f));
    }

    // 3. External FPS bypass mod modifying CCDirector::animationInterval while "0116" is off.
    if (directorFps >= 30.f && std::abs(directorFps - 60.f) > 2.f) {
        return std::round(std::clamp(directorFps, 30.f, 360.f));
    }

    // 4. Default GD 60 FPS cap (VSync OFF, Unlock FPS OFF).
    return 60.f;
}

void AutoPilotEngine::refreshConfiguredFps() noexcept {
    m_configuredFps = readConfiguredRefreshRate();
    refreshEffectiveFps();
}

void AutoPilotEngine::refreshEffectiveFps() noexcept {
    if (m_config.matchGameFps) {
        m_config.detectedGameFps = std::clamp(
            std::min(m_configuredFps, m_detectedPhysicsTps),
            30.f,
            360.f
        );
    } else {
        m_config.detectedGameFps = 240.f;
    }
}

std::string AutoPilotEngine::sanitizeLevelFileName(int levelId, std::string const& levelName) {
    if (levelId > 0) {
        return fmt::format("level_{}.json", levelId);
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
    return fmt::format("local_{}.json", safeName);
}

asp::fs::Path AutoPilotEngine::macroPathForLevel(int levelId, std::string const& levelName) const {
    return (Mod::get()->getSaveDir() / "macros") / sanitizeLevelFileName(levelId, levelName);
}

asp::fs::Path AutoPilotEngine::memoryPathForLevel(int levelId, std::string const& levelName) const {
    return (Mod::get()->getSaveDir() / "memory") / sanitizeLevelFileName(levelId, levelName);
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
        "GD AutoPilot loaded memory for '{}': {} danger zones, {} safe waypoints, {} trap orbs, {} death lessons",
        m_levelName, m_memory.dangerZoneCount(), m_memory.safeWaypointCount(),
        m_memory.trapOrbCount(), m_memory.deathLessonCount()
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
    m_solver.clearLearnedZones();
    m_solverP2.clearLearnedZones();
    m_runBreadcrumbs.clear();
    m_recentTrace.clear();
    m_recentTraceP2.clear();
    m_deathsSinceMemorySave = 0;
    auto path = memoryPathForLevel(m_levelId, m_levelName);
    (void)asp::fs::remove(path);
    return true;
}

void AutoPilotEngine::onLevelEntering(GJGameLevel* level) {
    syncConfigFromSettings();
    m_detectedPhysicsTps = 240.f;
    m_progressPerPhysicsTick = 2;
    m_prevPhysicsProgress = -1;
    m_substepInRenderFrame = 0;
    m_wasPaused = false;
    m_fpsRefreshFrameCounter = 0;
    refreshConfiguredFps();
    m_inLevel = false;
    m_isPlatformer = level && (level->m_levelLength == 5);
    m_botUsedThisAttempt = m_config.enabled;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_deathHandledThisAttempt = false;
    m_pendingSwitchToReplay = false;
    m_pendingPracticeEnable = false;
    m_pendingSolverCheckpoint = false;
    m_poppingCheckpointInBacktrack = false;
    m_currentProgress = 0;
    m_lastAnchorProgress = 0;
    m_lastAnchorProgressP2 = 0;
    m_lastConquerCheckProgress = 0;
    m_deathsSinceMemorySave = 0;
    m_ticksSinceReplan = 0;
    m_planStartProgress = 0;
    m_replansThisRenderFrame = 0;
    m_pendingUrgentReplan = false;
    m_prevOnGround = true;
    m_prevUpsideDown = false;
    m_prevMini = false;
    m_prevIsDashing = false;
    m_prevDualMode = false;
    m_wasTwoPlayerDualActive = false;
    m_prevDualP2OnGround = true;
    m_prevDualP2IsDashing = false;
    m_prevDualP2UpsideDown = false;
    m_prevDualP2Mini = false;
    m_prevDualP2Mode = PlayerMode::Cube;
    m_prevPlayerSpeed = 0.9f;
    m_prevDualP2Speed = 0.9f;
    m_prevPlayerMode = PlayerMode::Cube;
    m_prevTouchingOrbP1 = nullptr;
    m_prevTouchingOrbCountP1 = 0;
    m_ticksSinceReplanP2 = 0;
    m_planStartProgressP2 = 0;
    m_replansThisRenderFrameP2 = 0;
    m_pendingUrgentReplanP2 = false;
    m_prevOnGroundP2 = true;
    m_prevUpsideDownP2 = false;
    m_prevMiniP2 = false;
    m_prevIsDashingP2 = false;
    m_prevPlayerSpeedP2 = 0.9f;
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
    m_solverP2.reset();
    m_scanner.clear();
    m_savedMacro.clear();
    m_memory.clear();
    m_runBreadcrumbs.clear();
    m_recentTrace.clear();
    m_recentTraceP2.clear();
    m_seenUsedRingsP1.clear();
    m_seenUsedRingsP2.clear();
    m_lastClickedOrbId = 0;
    m_lastClickedOrbProgress = -1;
    m_lastClickedOrbIdP2 = 0;
    m_lastClickedOrbProgressP2 = -1;
    m_lastSolverOverrideProgress = -10000;
    m_lastSolverOverrideProgressP2 = -10000;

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
        "GD AutoPilot indexed '{}' (id={}): {} static, {} dynamic ({} unbounded-X, {} trigger-switches) interactive objects",
        m_levelName, m_levelId, m_scanner.indexedStaticCount(),
        m_scanner.indexedDynamicCount(), m_scanner.indexedUnboundedDynamicCount(),
        m_scanner.indexedTriggerSwitchCount()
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
    refreshConfiguredFps();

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
    m_pendingUrgentReplan = false;
    m_pendingUrgentReplanP2 = false;
    m_substepInRenderFrame = 0;
    m_prevPhysicsProgress = -1;
    m_lastConquerCheckProgress = 0;
    refreshConfiguredFps();
    m_recentTrace.clear();
    m_recentTraceP2.clear();
    m_prevTouchingOrbP1 = nullptr;
    m_prevTouchingOrbCountP1 = 0;
    m_prevTouchingOrbP2 = nullptr;
    m_prevTouchingOrbCountP2 = 0;
    m_prevDualP2OnGround = true;
    m_prevIsDashing = false;
    m_prevDualP2IsDashing = false;
    m_prevDualP2UpsideDown = false;
    m_prevDualP2Mini = false;
    m_prevDualP2Mode = PlayerMode::Cube;
    m_prevPlayerSpeed = 0.9f;
    m_prevDualP2Speed = 0.9f;
    m_prevIsDashingP2 = false;
    m_prevPlayerSpeedP2 = 0.9f;
    m_botHoldingP1 = false;
    m_botHoldingP2 = false;
    m_planner.reset();
    m_plannerP2.reset();
    m_lastPlan = PlanResult{};
    m_lastPlanP2 = PlanResult{};
    ++m_planVersion;
    m_scanner.resetDynamicMotionTracking();
    m_prevDualMode = false;
    m_wasTwoPlayerDualActive = false;
    m_seenUsedRingsP1.clear();
    m_seenUsedRingsP2.clear();
    m_lastClickedOrbId = 0;
    m_lastClickedOrbProgress = -1;
    m_lastClickedOrbIdP2 = 0;
    m_lastClickedOrbProgressP2 = -1;
    m_lastSolverOverrideProgress = -10000;
    m_lastSolverOverrideProgressP2 = -10000;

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
            bool const hold1 = m_savedMacro.isHoldingAtTick(frame, 1, false);
            bool const hold2 = m_savedMacro.isHoldingAtTick(frame, 1, true);
            if (hold1) {
                m_botHoldingP1 = true;
                m_injectingInput = true;
                playLayer->handleButton(true, static_cast<int>(PlayerButton::Jump), true);
                m_injectingInput = false;
            }
            if (hold2 && playLayer->m_player2) {
                m_botHoldingP2 = true;
                m_injectingInput = true;
                playLayer->handleButton(true, static_cast<int>(PlayerButton::Jump), false);
                m_injectingInput = false;
            }
            m_savedMacro.resetReplayCursor(frame + 1);
        } else {
            // Checkpoints are placed via processCheckpoints() at the end of substep `frame`,
            // so keep events <= frame and anchor the exact respawn state at `frame + step`
            // (the very first physics substep executed after reload!).
            int nextTick = frame + std::max(1, m_progressPerPhysicsTick);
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
            m_lastAnchorProgressP2 = nextTick;
            std::erase_if(m_runBreadcrumbs, [frame](RunBreadcrumb const& pt) {
                return pt.progress > frame;
            });
            m_solver.onRespawnAtCheckpoint(frame);
            m_solverP2.onRespawnAtCheckpoint(frame);
        }
    } else {
        m_currentProgress = 0;
        m_lastAnchorProgress = 0;
        m_lastAnchorProgressP2 = 0;
        m_planStartProgress = 0;
        m_planStartProgressP2 = 0;
        m_botUsedThisAttempt = m_config.enabled;
        m_runBreadcrumbs.clear();
        m_recentTrace.clear();
        m_recentTraceP2.clear();

        if (m_config.mode == BotMode::Replay) {
            m_savedMacro.resetReplayCursor(0);
        } else {
            m_recordingMacro.startRecording(m_levelId, m_levelName);
            m_solver.onRespawnAtCheckpoint(0);
            m_solverP2.onRespawnAtCheckpoint(0);
        }
    }
}

void AutoPilotEngine::onPostUpdate(PlayLayer* playLayer, float /*dt*/) {
    // Reset per-render-frame replan/substep counters once per visual frame so GD 2.2 multi-substep
    // catch-up frames can NEVER spiral into a lag loop and inputs stay synced to configured Hz.
    m_replansThisRenderFrame = 0;
    m_replansThisRenderFrameP2 = 0;
    m_substepInRenderFrame = 0;

    if (!playLayer) return;
    if (playLayer->m_isPaused) {
        m_wasPaused = true;
        return;
    }

    // Re-read GD/monitor configured refresh rate immediately on unpause (in case player changed
    // Graphics -> FPS / VSync in Options) and once every ~240 frames (never measuring live lag!).
    if (m_wasPaused) {
        m_wasPaused = false;
        refreshConfiguredFps();
        m_fpsRefreshFrameCounter = 0;
    } else if (++m_fpsRefreshFrameCounter >= 240) {
        m_fpsRefreshFrameCounter = 0;
        refreshConfiguredFps();
    }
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
    m_poppingCheckpointInBacktrack = false;
    m_lastLoadedCheckpoint = nullptr;
    m_checkpointFixes.clear();
    m_scanner.clear();
    m_planner.reset();
    m_plannerP2.reset();
    m_solver.reset();
    m_solverP2.reset();
    m_memory.clear();
    m_runBreadcrumbs.clear();
    m_recentTrace.clear();
    m_recentTraceP2.clear();
    m_wasTwoPlayerDualActive = false;
    m_wasPaused = false;
    m_fpsRefreshFrameCounter = 0;
    m_substepInRenderFrame = 0;
    m_prevPhysicsProgress = -1;
    m_deathsSinceMemorySave = 0;
    m_seenUsedRingsP1.clear();
    m_seenUsedRingsP2.clear();
    m_lastClickedOrbId = 0;
    m_lastClickedOrbProgress = -1;
    m_lastClickedOrbIdP2 = 0;
    m_lastClickedOrbProgressP2 = -1;
    m_lastSolverOverrideProgress = -10000;
    m_lastSolverOverrideProgressP2 = -10000;
    m_replansThisRenderFrame = 0;
    m_replansThisRenderFrameP2 = 0;
    m_pendingUrgentReplan = false;
    m_pendingUrgentReplanP2 = false;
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

    // PlayLayer::markCheckpoint invokes createCheckpoint() followed immediately by storeCheckpoint(cp)
    // on the exact same CheckpointObject*; deduplicate so we capture & sync each checkpoint ONCE!
    bool const isNewCheckpoint = !m_checkpointFixes.contains(cp);
    if (isNewCheckpoint) {
        CheckpointFixData fix{};
        fix.progressFrame = frame;
        fix.randomSeed = playLayer->m_randomSeed;
        fix.p1 = capturePlayerFix(playLayer->m_player1);
        fix.p2 = capturePlayerFix(playLayer->m_player2);
        m_checkpointFixes[cp] = fix;
    }

    bool const wasSolverCheckpoint = m_pendingSolverCheckpoint;
    if (wasSolverCheckpoint || (isNewCheckpoint && playLayer->m_isPracticeMode)) {
        m_pendingSolverCheckpoint = false;
        cocos2d::CCPoint pos = playLayer->m_player1
            ? playLayer->m_player1->getPosition()
            : cocos2d::CCPoint{ 0.f, kGroundFloorY + 15.f };
        PlayerMode const cpMode = playLayer->m_player1
            ? detectPlayerMode(playLayer->m_player1)
            : PlayerMode::Cube;
        m_solver.onCheckpointPlaced(frame, pos.x, pos.y, m_botHoldingP1, cpMode);

        // Keep P2's checkpoint stack 1-to-1 aligned for 2-Player Asymmetric Duals (Duelo Maestro!).
        bool const hasDualP2 = playLayer->m_gameState.m_isDualMode && playLayer->m_player2;
        cocos2d::CCPoint pos2 = hasDualP2 ? playLayer->m_player2->getPosition() : pos;
        PlayerMode const cpMode2 = hasDualP2 ? detectPlayerMode(playLayer->m_player2) : cpMode;
        m_solverP2.onCheckpointPlaced(frame, pos2.x, pos2.y, m_botHoldingP2, cpMode2);

        if (wasSolverCheckpoint) {
            if (m_solver.stats().totalAttempts > 0 || m_memory.dangerZoneCount() > 0) {
                m_memory.recordSafePath(m_solver.lastSafeSegment());
            }
            if (hasDualP2 && (m_solverP2.stats().totalAttempts > 0 || m_memory.dangerZoneCount() > 0)) {
                m_memory.recordSafePath(m_solverP2.lastSafeSegment());
            }
            m_statusNote = fmt::format("Checkpoint #{} placed", m_solver.stats().checkpointsPlaced);
        }
    }
}

void AutoPilotEngine::onCheckpointRemoved(CheckpointObject* cp, bool first) {
    if (!cp) return;
    m_checkpointFixes.erase(cp);
    if (m_lastLoadedCheckpoint == cp) {
        m_lastLoadedCheckpoint = nullptr;
    }
    if (!m_poppingCheckpointInBacktrack) {
        if (first) {
            m_solver.dropOldestCheckpoint();
            m_solverP2.dropOldestCheckpoint();
        } else {
            bool const isHybrid = (m_config.mode == BotMode::Hybrid);
            m_solver.popCheckpointForSync(isHybrid);
            m_solverP2.popCheckpointForSync(isHybrid);
        }
    }
}

void AutoPilotEngine::onAllCheckpointsRemoved() {
    m_checkpointFixes.clear();
    m_lastLoadedCheckpoint = nullptr;
    m_solver.clearAllCheckpointsKeepMemory();
    m_solverP2.clearAllCheckpointsKeepMemory();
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
        m_lastAnchorProgressP2 = frame;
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

void AutoPilotEngine::onPhysicsTick(PlayLayer* playLayer, float dt, bool isHalfTick) {
    if (!playLayer || !playLayer->m_player1) return;
    if (playLayer->m_isPaused || playLayer->m_playerDied || playLayer->m_player1->m_isDead) return;
    if (playLayer->m_levelEndAnimationStarted || playLayer->m_hasCompletedLevel) return;

    int frame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    m_currentProgress = frame;
    m_currentPercent = playLayer->getCurrentPercent();
    m_lastPlayerMode = detectPlayerMode(playLayer->m_player1);

    if (!isHalfTick && dt >= 0.002f && dt <= 0.04f) {
        m_detectedPhysicsTps = snapStandardFps(1.0f / dt);
        if (m_prevPhysicsProgress >= 0 && frame > m_prevPhysicsProgress && frame - m_prevPhysicsProgress <= 16) {
            m_progressPerPhysicsTick = frame - m_prevPhysicsProgress;
        }
        m_prevPhysicsProgress = frame;
        refreshEffectiveFps();
    }
    int const substepIdx = m_substepInRenderFrame++;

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

    bool const isTwoPlayerDual = playLayer->m_gameState.m_isDualMode
        && playLayer->m_player2
        && !playLayer->m_player2->m_isDead
        && playLayer->m_level
        && playLayer->m_level->m_twoPlayerMode;
    bool const isOnePlayerDual = playLayer->m_gameState.m_isDualMode
        && playLayer->m_player2
        && !playLayer->m_player2->m_isDead
        && !(playLayer->m_level && playLayer->m_level->m_twoPlayerMode);

    // Cleanly wake up or release P2 when entering/exiting 2-Player Dual sections (Duelo Maestro!).
    if (isTwoPlayerDual && !m_wasTwoPlayerDualActive) {
        m_plannerP2.reset();
        m_ticksSinceReplanP2 = 0;
        m_pendingUrgentReplanP2 = true;
        m_recentTraceP2.clear();
        m_lastPlanP2 = PlanResult{};
    } else if (!isTwoPlayerDual && m_wasTwoPlayerDualActive) {
        applyButtonP2(playLayer, false, frame);
        m_lastPlanP2 = PlanResult{};
        m_recentTraceP2.clear();
    }
    m_wasTwoPlayerDualActive = isTwoPlayerDual;

    // Extract P2 state once when Dual Mode is active (used for tracing, 2P planning, and checkpoint safety!).
    SimState p2LiveState{};
    bool const hasLiveDualP2 = (isOnePlayerDual || isTwoPlayerDual);
    if (hasLiveDualP2) {
        p2LiveState = LevelScanner::extractPlayerState(
            playLayer, playLayer->m_player2, isTwoPlayerDual ? m_botHoldingP2 : m_botHoldingP1
        );
    }

    // Record breadcrumbs, recent causal traces (~1.6s for BOTH P1 & P2!), & clicked orbs for LevelMemory learning.
    if (!isHalfTick) {
        if (usePracticeSolver) {
            m_solver.observePosition(p1State.x, p1State.y);
            if (isTwoPlayerDual) {
                m_solverP2.observePosition(p2LiveState.x, p2LiveState.y);
            }
        }
        if (m_recentTrace.empty() || frame - m_recentTrace.back().progress >= 12) {
            if (m_recentTrace.size() >= 64) {
                m_recentTrace.erase(m_recentTrace.begin());
            }
            m_recentTrace.push_back(TraceSample{
                p1State.x,
                p1State.y,
                frame,
                m_botHoldingP1,
                p1State.mode,
                p1State.upsideDown
            });
        }
        if (hasLiveDualP2 && (m_recentTraceP2.empty() || frame - m_recentTraceP2.back().progress >= 12)) {
            if (m_recentTraceP2.size() >= 64) {
                m_recentTraceP2.erase(m_recentTraceP2.begin());
            }
            m_recentTraceP2.push_back(TraceSample{
                p2LiveState.x,
                p2LiveState.y,
                frame,
                isTwoPlayerDual ? m_botHoldingP2 : m_botHoldingP1,
                p2LiveState.mode,
                p2LiveState.upsideDown
            });
        }
        if ((useLiveAI || usePracticeSolver)
            && (m_memory.deathLessonCount() > 0 || m_memory.dangerZoneCount() > 0)
            && frame - m_lastConquerCheckProgress >= 48) {
            m_memory.recordConqueredRegion(m_recentTrace, p1State.x, p1State.goingLeft);
            if (hasLiveDualP2 && !m_recentTraceP2.empty()) {
                m_memory.recordConqueredRegion(m_recentTraceP2, p2LiveState.x, p2LiveState.goingLeft);
            }
            m_lastConquerCheckProgress = frame;
        }
        if (m_runBreadcrumbs.size() < 2048) {
            if (m_runBreadcrumbs.empty()) {
                m_runBreadcrumbs.push_back(RunBreadcrumb{ p1State.x, p1State.y, frame });
            } else {
                auto const& lastPt = m_runBreadcrumbs.back();
                float dx = p1State.x - lastPt.x;
                float dy = p1State.y - lastPt.y;
                if (dx * dx + dy * dy >= 70.f * 70.f) {
                    m_runBreadcrumbs.push_back(RunBreadcrumb{ p1State.x, p1State.y, frame });
                }
            }
        }
    }

    // Track EACH newly activated orb ONCE per player so trap-orb learning works in Solo, 1P Dual, AND 2P Dual!
    auto inspectUsedRings = [&](PlayerObject* p, std::unordered_set<int>& seen,
                                int& outId, int& outProg, float& outX, float& outY) {
        if (!p) return;
        if (p->m_usedRings.empty()) {
            if (!seen.empty()) seen.clear();
            return;
        }
        cocos2d::CCPoint pPos = p->getPosition();
        for (int ringId : p->m_usedRings) {
            if (ringId != 0 && seen.insert(ringId).second) {
                outId = ringId;
                outProg = frame;
                outX = pPos.x;
                outY = pPos.y;
            }
        }
    };
    inspectUsedRings(playLayer->m_player1, m_seenUsedRingsP1,
                     m_lastClickedOrbId, m_lastClickedOrbProgress, m_lastClickedOrbX, m_lastClickedOrbY);
    if (isOnePlayerDual) {
        inspectUsedRings(playLayer->m_player2, m_seenUsedRingsP2,
                         m_lastClickedOrbId, m_lastClickedOrbProgress, m_lastClickedOrbX, m_lastClickedOrbY);
    } else if (isTwoPlayerDual) {
        inspectUsedRings(playLayer->m_player2, m_seenUsedRingsP2,
                         m_lastClickedOrbIdP2, m_lastClickedOrbProgressP2, m_lastClickedOrbXP2, m_lastClickedOrbYP2);
    }
    if (m_lastClickedOrbId != 0 && frame - m_lastClickedOrbProgress >= 140) {
        m_memory.recordOrbSucceeded(m_lastClickedOrbId);
        m_lastClickedOrbId = 0;
    }
    if (m_lastClickedOrbIdP2 != 0 && frame - m_lastClickedOrbProgressP2 >= 140) {
        m_memory.recordOrbSucceeded(m_lastClickedOrbIdP2);
        m_lastClickedOrbIdP2 = 0;
    }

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
    bool dualP2UpsideDownNow = m_prevDualP2UpsideDown;
    bool dualP2MiniNow = m_prevDualP2Mini;
    PlayerMode dualP2ModeNow = m_prevDualP2Mode;
    float dualP2SpeedNow = m_prevDualP2Speed;
    if (isOnePlayerDual) {
        dualP2OnGroundNow = p2LiveState.onGround;
        dualP2IsDashingNow = p2LiveState.isDashing;
        dualP2UpsideDownNow = p2LiveState.upsideDown;
        dualP2MiniNow = p2LiveState.mini;
        dualP2ModeNow = p2LiveState.mode;
        dualP2SpeedNow = p2LiveState.playerSpeed;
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

    // When matching the player's configured refresh rate / FPS (e.g. 60Hz, 120Hz, 144Hz on GD 2.2's
    // 240 TPS internal physics), only update inputs & replan on the FIRST physics substep of each
    // visual render frame — matching real human input cadence and eliminating wasted mid-frame replans!
    bool const holdWithinRenderFrame = m_config.matchGameFps
        && (m_configuredFps < m_detectedPhysicsTps - 5.f)
        && (substepIdx > 0);
    float const activeFps = m_config.detectedGameFps;

    std::optional<bool> solverOverride;
    if (usePracticeSolver) {
        solverOverride = m_solver.decideInput(frame);
    }

    bool desiredHoldP1 = m_botHoldingP1;

    if (holdWithinRenderFrame) {
        desiredHoldP1 = m_botHoldingP1;
    } else if (solverOverride.has_value()) {
        desiredHoldP1 = *solverOverride;
        m_lastSolverOverrideProgress = frame;
        m_ticksSinceReplan = 0; // Immediately replan on handoff back to Live AI
        m_pendingUrgentReplan = false;
        m_statusNote = fmt::format("Solver: {}", m_solver.activeStrategyName());
    } else if (useLiveAI) {
        bool const stateTransition = (p1State.onGround != m_prevOnGround)
            || (p1State.mode != m_prevPlayerMode)
            || (p1State.upsideDown != m_prevUpsideDown)
            || (p1State.mini != m_prevMini)
            || (p1State.isDashing != m_prevIsDashing)
            || (std::abs(p1State.playerSpeed - m_prevPlayerSpeed) > 0.02f)
            || (isOnePlayerDual != m_prevDualMode)
            || (isOnePlayerDual && (dualP2OnGroundNow != m_prevDualP2OnGround
                || dualP2IsDashingNow != m_prevDualP2IsDashing
                || dualP2ModeNow != m_prevDualP2Mode
                || dualP2UpsideDownNow != m_prevDualP2UpsideDown
                || dualP2MiniNow != m_prevDualP2Mini
                || std::abs(dualP2SpeedNow - m_prevDualP2Speed) > 0.02f));

        float const curStepUnitsF = std::max(1.f, m_lastPlan.stepProgressUnitsF);
        size_t const curSchedIdx = static_cast<size_t>(std::max(0.f, static_cast<float>(frame - m_planStartProgress) / curStepUnitsF));
        bool const hasValidSchedule = m_lastPlan.survivedHorizon
            && !m_lastPlan.fallDoomed
            && !m_lastPlan.actionSchedule.empty()
            && (curSchedIdx < m_lastPlan.actionSchedule.size());
        // Only trigger early schedule-low refresh when a VALID surviving schedule is about to run out
        // (never let a short failing !survivedHorizon plan bypass effectiveInterval and spam 240Hz replans!).
        bool const scheduleLow = hasValidSchedule
            && (curSchedIdx + 4 >= m_lastPlan.actionSchedule.size());

        bool const hasRecentRetry = usePracticeSolver && (m_solver.stats().currentCheckpointAttempts > 0);
        int const effectiveInterval = computeReplanIntervalTicks(
            p1State, m_lastPlan, hasValidSchedule, activeFps, m_config.replanIntervalTicks, hasRecentRetry, isTwoPlayerDual
        );
        bool const urgentEvent = stateTransition || enteredNewOrb || scheduleLow || m_pendingUrgentReplan;
        bool const wantReplan = (m_ticksSinceReplan == 0)
            || urgentEvent
            || (m_ticksSinceReplan >= effectiveInterval);

        // Strictly cap to AT MOST 1 replan per visual render frame so multi-substep catch-up
        // frames can NEVER enter a lag death spiral! Preserve urgent transitions for next frame.
        bool const withinRenderBudget = (m_replansThisRenderFrame == 0);
        if (!withinRenderBudget && urgentEvent) {
            m_pendingUrgentReplan = true;
        }

        if (withinRenderBudget && wantReplan) {
            float effLookaheadSec = (p1State.mode == PlayerMode::Wave)
                ? std::min(m_config.lookaheadSeconds, 0.90f)
                : m_config.lookaheadSeconds;
            // Floor scan speed at 420 u/s so Slow (0.5x) sections right before a 3x/4x speed portal
            // (e.g. Bloodbath 6.9% Slow Ship -> 3x Mini Ball) never clip upcoming high-speed obstacles!
            float const scanSpeed = std::max(PhysicsSim::horizontalSpeed(p1State), 420.f);
            float lookaheadDist = std::max(
                420.f,
                scanSpeed * (effLookaheadSec + 0.18f)
            );

            if (isOnePlayerDual) {
                SimState p2State = LevelScanner::extractPlayerState(
                    playLayer, playLayer->m_player2, m_botHoldingP1
                );
                float const loDualX = std::min(p1State.x, p2State.x);
                float const hiDualX = std::max(p1State.x, p2State.x);
                float memMinX = p1State.goingLeft ? (loDualX - lookaheadDist - 120.f) : (loDualX - 120.f);
                float memMaxX = p1State.goingLeft ? (hiDualX + 120.f) : (hiDualX + lookaheadDist + 120.f);
                m_memory.queryWindow(memMinX, memMaxX, m_memorySliceScratch);
                MemorySlice const* memPtr = m_memorySliceScratch.empty() ? nullptr : &m_memorySliceScratch;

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
                float memMinX = p1State.goingLeft ? (p1State.x - lookaheadDist - 120.f) : (p1State.x - 120.f);
                float memMaxX = p1State.goingLeft ? (p1State.x + 120.f) : (p1State.x + lookaheadDist + 120.f);
                m_memory.queryWindow(memMinX, memMaxX, m_memorySliceScratch);
                MemorySlice const* memPtr = m_memorySliceScratch.empty() ? nullptr : &m_memorySliceScratch;

                m_scanner.queryLookahead(p1State, lookaheadDist, m_nearbyScratch, false, frame);
                // In 2-Player Asymmetric Dual (Duelo Maestro!), project BOTH partner Speed Portals
                // AND complementary Co-op Dual Keys / TriggerSwitches so P1 sees a genuinely solvable
                // horizon if and only if it collects its own assigned key!
                if (isTwoPlayerDual) {
                    LivePlanner::projectTwoPlayerCoopObjects(
                        p1State, p2LiveState, m_lastPlanP2, false, m_nearbyScratch
                    );
                }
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
            m_pendingUrgentReplan = false;
        }

        // Follow planned action schedule using exact float progress-units-per-step so non-integer
        // refresh rates (75Hz, 144Hz, 165Hz, 180Hz) never accumulate phase drift!
        float const stepUnitsF = std::max(1.f, m_lastPlan.stepProgressUnitsF);
        size_t schedIdx = static_cast<size_t>(std::max(0.f, static_cast<float>(frame - m_planStartProgress) / stepUnitsF));
        if (schedIdx < m_lastPlan.actionSchedule.size()) {
            desiredHoldP1 = m_lastPlan.actionSchedule[schedIdx];
            // Refresh right before a discrete click/release edge in jump/orb modes (NOT in Ship/Wave/Swing
            // where straight-fly oscillates every 1-2 ticks and would otherwise spam 120+ replans/sec!).
            bool const continuousFlight = (p1State.mode == PlayerMode::Ship
                || p1State.mode == PlayerMode::Wave
                || p1State.mode == PlayerMode::Swing);
            int const minEdgeTicks = std::max(1, static_cast<int>(std::lround(0.020f * activeFps)));
            if ((!continuousFlight || p1State.isDashing)
                && m_ticksSinceReplan >= minEdgeTicks
                && schedIdx + 1 < m_lastPlan.actionSchedule.size()
                && m_lastPlan.actionSchedule[schedIdx + 1] != desiredHoldP1) {
                m_ticksSinceReplan = std::max(m_ticksSinceReplan, effectiveInterval - 1);
            }
        } else {
            desiredHoldP1 = m_lastPlan.holdButton;
        }

        ++m_ticksSinceReplan;
        int const dispFps = static_cast<int>(std::lround(m_lastPlan.plannedFps > 1.f ? m_lastPlan.plannedFps : activeFps));
        if (m_lastPlan.appliedMemoryLesson && m_lastPlan.survivedHorizon && !m_lastPlan.fallDoomed) {
            m_statusNote = fmt::format("AI {}Hz [Learned L:{}] ({:.1f}u)", dispFps, m_memory.deathLessonCount(), std::min(m_lastPlan.minClearance, 99.f));
        } else if (usePracticeSolver && m_solver.stats().currentCheckpointAttempts > 0) {
            m_statusNote = fmt::format(
                "AI {}Hz retry #{} ({:.1f}u)",
                dispFps,
                m_solver.stats().currentCheckpointAttempts,
                std::min(m_lastPlan.minClearance, 99.f)
            );
        } else if (m_lastPlan.precision240Hz && m_lastPlan.survivedHorizon && !m_lastPlan.fallDoomed) {
            m_statusNote = fmt::format("AI {}Hz FP ({:.1f}u)", dispFps, std::min(m_lastPlan.minClearance, 99.f));
        } else if (m_lastPlan.fallDoomed) {
            m_statusNote = "AI avoiding pit fall";
        } else {
            m_statusNote = m_lastPlan.survivedHorizon
                ? fmt::format("AI {}Hz clear ({:.0f}u)", dispFps, std::min(m_lastPlan.minClearance, 99.f))
                : "AI evading tight obstacle";
        }
    } else {
        desiredHoldP1 = false;
        m_statusNote = "Practice Solver probing";
    }

    if (!holdWithinRenderFrame) {
        m_prevOnGround = p1State.onGround;
        m_prevUpsideDown = p1State.upsideDown;
        m_prevMini = p1State.mini;
        m_prevIsDashing = p1State.isDashing;
        m_prevPlayerSpeed = p1State.playerSpeed;
        m_prevDualMode = isOnePlayerDual;
        m_prevDualP2OnGround = dualP2OnGroundNow;
        m_prevDualP2IsDashing = dualP2IsDashingNow;
        m_prevDualP2Mode = dualP2ModeNow;
        m_prevDualP2UpsideDown = dualP2UpsideDownNow;
        m_prevDualP2Mini = dualP2MiniNow;
        m_prevDualP2Speed = dualP2SpeedNow;
        m_prevPlayerMode = p1State.mode;
        m_prevTouchingOrbP1 = firstOrbP1;
        m_prevTouchingOrbCountP1 = orbCountP1;
        if (isOnePlayerDual) {
            m_prevTouchingOrbP2 = firstOrbDualP2;
            m_prevTouchingOrbCountP2 = orbCountDualP2;
        }
    }

    cocos2d::CCPoint const prePosP1 = playLayer->m_player1->getPosition();
    double const preYVelP1 = playLayer->m_player1->m_yVelocity;

    if (!holdWithinRenderFrame) {
        applyButtonP1(playLayer, desiredHoldP1, frame);
    }

    // Emit periodic trajectory state anchors every 0.25s (120 progress units) so even long
    // Ship/Wave glides or flat runs stay 100% immune to floating-point drift during Replay!
    if (!isHalfTick && frame > 0 && frame - m_lastAnchorProgress >= 120) {
        m_recordingMacro.recordStateAnchor(frame, false, prePosP1.x, prePosP1.y, preYVelP1);
        m_lastAnchorProgress = frame;
    }

    // Handle 2-Player Asymmetric Dual Mode (Duelo Maestro!) with independent Live AI + dedicated P2 PracticeSolver!
    int orbCount2PLive = 0;
    if (isTwoPlayerDual && (useLiveAI || usePracticeSolver)) {
        cocos2d::CCPoint const prePosP2 = playLayer->m_player2->getPosition();
        double const preYVelP2 = playLayer->m_player2->m_yVelocity;
        orbCount2PLive = playLayer->m_player2->m_touchingRings
            ? static_cast<int>(playLayer->m_player2->m_touchingRings->count())
            : 0;
        if (!holdWithinRenderFrame) {
            SimState const& p2State = p2LiveState;
            std::optional<bool> solverOverrideP2;
            if (usePracticeSolver) {
                solverOverrideP2 = m_solverP2.decideInput(frame);
            }

            void* const firstOrb2P = (orbCount2PLive > 0)
                ? static_cast<void*>(playLayer->m_player2->m_touchingRings->objectAtIndex(0))
                : nullptr;
            bool const enteredNewOrbP2 = (orbCount2PLive > 0)
                && (firstOrb2P != m_prevTouchingOrbP2 || orbCount2PLive != m_prevTouchingOrbCountP2);

            bool desiredHoldP2 = m_botHoldingP2;
            if (solverOverrideP2.has_value()) {
                desiredHoldP2 = *solverOverrideP2;
                m_lastSolverOverrideProgressP2 = frame;
                m_ticksSinceReplanP2 = 0;
                m_pendingUrgentReplanP2 = false;
                if (!solverOverride.has_value()) {
                    m_statusNote = fmt::format("P2 Solver: {}", m_solverP2.activeStrategyName());
                }
            } else if (useLiveAI) {
                bool const stateTransitionP2 = (p2State.onGround != m_prevOnGroundP2)
                    || (p2State.mode != m_prevPlayerModeP2)
                    || (p2State.upsideDown != m_prevUpsideDownP2)
                    || (p2State.mini != m_prevMiniP2)
                    || (p2State.isDashing != m_prevIsDashingP2)
                    || (std::abs(p2State.playerSpeed - m_prevPlayerSpeedP2) > 0.02f);

                float const curStepUnitsP2F = std::max(1.f, m_lastPlanP2.stepProgressUnitsF);
                size_t const curSchedIdxP2 = static_cast<size_t>(std::max(0.f, static_cast<float>(frame - m_planStartProgressP2) / curStepUnitsP2F));
                bool const hasValidSchedP2 = m_lastPlanP2.survivedHorizon
                    && !m_lastPlanP2.fallDoomed
                    && !m_lastPlanP2.actionSchedule.empty()
                    && (curSchedIdxP2 < m_lastPlanP2.actionSchedule.size());
                bool const schedLowP2 = hasValidSchedP2
                    && (curSchedIdxP2 + 4 >= m_lastPlanP2.actionSchedule.size());

                bool const hasRecentRetryP2 = usePracticeSolver && (m_solverP2.stats().currentCheckpointAttempts > 0);
                int const effIntervalP2 = computeReplanIntervalTicks(
                    p2State, m_lastPlanP2, hasValidSchedP2, activeFps, m_config.replanIntervalTicks, hasRecentRetryP2, true
                );
                bool const criticalTransitionP2 = stateTransitionP2 || enteredNewOrbP2 || (m_ticksSinceReplanP2 == 0);
                bool const urgentEventP2 = stateTransitionP2 || enteredNewOrbP2 || schedLowP2 || m_pendingUrgentReplanP2;
                bool const wantReplanP2 = (m_ticksSinceReplanP2 == 0)
                    || urgentEventP2
                    || (m_ticksSinceReplanP2 >= effIntervalP2);
                // Stagger routine P2 replans to the next visual frame whenever P1 already replanned
                // on this render frame, preventing 2x peak frame-time spikes in 2-Player Dual!
                bool const withinBudgetP2 = (m_replansThisRenderFrameP2 == 0)
                    && (m_replansThisRenderFrame == 0 || criticalTransitionP2);
                if (!withinBudgetP2 && (urgentEventP2 || wantReplanP2)) {
                    m_pendingUrgentReplanP2 = true;
                }

                if (withinBudgetP2 && wantReplanP2) {
                    float effLookSecP2 = (p2State.mode == PlayerMode::Wave)
                        ? std::min(m_config.lookaheadSeconds, 0.90f)
                        : m_config.lookaheadSeconds;
                    float const scanSpeedP2 = std::max(PhysicsSim::horizontalSpeed(p2State), 420.f);
                    float lookaheadDistP2 = std::max(
                        420.f,
                        scanSpeedP2 * (effLookSecP2 + 0.18f)
                    );
                    m_scanner.queryLookahead(p2State, lookaheadDistP2, m_nearbyScratch, true, frame);
                    // Project partner Speed Portals AND complementary Co-op Dual Keys / TriggerSwitches!
                    LivePlanner::projectTwoPlayerCoopObjects(
                        p2State, p1State, m_lastPlan, true, m_nearbyScratch
                    );
                    float p2MemMinX = p2State.goingLeft ? (p2State.x - lookaheadDistP2 - 120.f) : (p2State.x - 120.f);
                    float p2MemMaxX = p2State.goingLeft ? (p2State.x + 120.f) : (p2State.x + lookaheadDistP2 + 120.f);
                    m_memory.queryWindow(p2MemMinX, p2MemMaxX, m_memorySliceScratch);
                    MemorySlice const* p2MemPtr = m_memorySliceScratch.empty() ? nullptr : &m_memorySliceScratch;
                    m_lastPlanP2 = m_plannerP2.plan(
                        p2State, m_nearbyScratch, m_solverP2.deathZones(), m_config, nullptr, p2MemPtr
                    );
                    ++m_planVersion;
                    ++m_replansThisRenderFrameP2;
                    m_planStartProgressP2 = frame;
                    m_ticksSinceReplanP2 = 0;
                    m_pendingUrgentReplanP2 = false;
                }

                float const stepUnitsP2F = std::max(1.f, m_lastPlanP2.stepProgressUnitsF);
                size_t schedIdxP2 = static_cast<size_t>(std::max(0.f, static_cast<float>(frame - m_planStartProgressP2) / stepUnitsP2F));
                if (schedIdxP2 < m_lastPlanP2.actionSchedule.size()) {
                    desiredHoldP2 = m_lastPlanP2.actionSchedule[schedIdxP2];
                    bool const contFlightP2 = (p2State.mode == PlayerMode::Ship
                        || p2State.mode == PlayerMode::Wave
                        || p2State.mode == PlayerMode::Swing);
                    int const minEdgeTicksP2 = std::max(1, static_cast<int>(std::lround(0.020f * activeFps)));
                    if ((!contFlightP2 || p2State.isDashing)
                        && m_ticksSinceReplanP2 >= minEdgeTicksP2
                        && schedIdxP2 + 1 < m_lastPlanP2.actionSchedule.size()
                        && m_lastPlanP2.actionSchedule[schedIdxP2 + 1] != desiredHoldP2) {
                        m_ticksSinceReplanP2 = std::max(m_ticksSinceReplanP2, effIntervalP2 - 1);
                    }
                } else {
                    desiredHoldP2 = m_lastPlanP2.holdButton;
                }
                ++m_ticksSinceReplanP2;
            } else {
                desiredHoldP2 = false;
            }

            m_prevOnGroundP2 = p2State.onGround;
            m_prevUpsideDownP2 = p2State.upsideDown;
            m_prevMiniP2 = p2State.mini;
            m_prevIsDashingP2 = p2State.isDashing;
            m_prevPlayerSpeedP2 = p2State.playerSpeed;
            m_prevPlayerModeP2 = p2State.mode;
            m_prevTouchingOrbP2 = firstOrb2P;
            m_prevTouchingOrbCountP2 = orbCount2PLive;
            applyButtonP2(playLayer, desiredHoldP2, frame);
        }
        if (!isHalfTick && frame > 0 && frame - m_lastAnchorProgressP2 >= 120) {
            m_recordingMacro.recordStateAnchor(frame, true, prePosP2.x, prePosP2.y, preYVelP2);
            m_lastAnchorProgressP2 = frame;
        }
    }

    if (usePracticeSolver || useLiveAI) {
        // Track applied inputs in BOTH Hybrid AND LiveAI so DeathZone::wasHolding is always accurate!
        m_solver.observeAppliedInput(frame, m_botHoldingP1);
        if (isTwoPlayerDual) {
            m_solverP2.observeAppliedInput(frame, m_botHoldingP2);
        }
    }

    if (usePracticeSolver && !isHalfTick) {
        // Place progress checkpoints when BOTH players are safely advancing (including P2 in 2P Dual!).
        bool isSafeAir = p1State.mode == PlayerMode::Ship
            || p1State.mode == PlayerMode::Wave
            || p1State.mode == PlayerMode::UFO
            || p1State.mode == PlayerMode::Swing;
        bool escapingIntoSky = p1State.upsideDown && !p1State.hasCeiling && p1State.vy > 150.f;
        bool plungingUnbounded = !p1State.upsideDown && !p1State.hasCeiling && !p1State.onGround && p1State.vy < -280.f;
        bool p2Unsafe = false;
        if (hasLiveDualP2) {
            bool p2SafeAir = (p2LiveState.mode == PlayerMode::Ship || p2LiveState.mode == PlayerMode::Wave
                || p2LiveState.mode == PlayerMode::UFO || p2LiveState.mode == PlayerMode::Swing);
            bool p2UnstableAir = !p2LiveState.onGround && !p2SafeAir;
            bool p2Sky = p2LiveState.upsideDown && !p2LiveState.hasCeiling && p2LiveState.vy > 150.f;
            bool p2Pit = !p2LiveState.upsideDown && !p2LiveState.hasCeiling && !p2LiveState.onGround && p2LiveState.vy < -280.f;
            bool p2PlanUnsafe = isTwoPlayerDual && useLiveAI
                && (!m_lastPlanP2.survivedHorizon || m_lastPlanP2.fallDoomed || m_lastPlanP2.minClearance <= 1.35f);
            p2Unsafe = p2LiveState.isDashing || p2UnstableAir || p2Sky || p2Pit || p2PlanUnsafe
                || (isTwoPlayerDual && orbCount2PLive > 0);
        }

        bool isStable = !p1State.isDashing
            && !touchingOrbNow
            && !p2Unsafe
            && !escapingIntoSky
            && !plungingUnbounded
            && (!useLiveAI || (m_lastPlan.survivedHorizon && !m_lastPlan.fallDoomed && m_lastPlan.minClearance > 1.35f))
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
    PlayerMode const deathMode = detectPlayerMode(player);
    bool const diedP2 = (playLayer->m_player2 && player == playLayer->m_player2);
    bool const isTwoPlayerDual = playLayer->m_gameState.m_isDualMode
        && playLayer->m_player2
        && playLayer->m_level
        && playLayer->m_level->m_twoPlayerMode;
    bool const deathHolding = diedP2
        ? (isTwoPlayerDual ? m_botHoldingP2 : m_botHoldingP1)
        : m_botHoldingP1;
    bool const deathUpsideDown = player->m_isUpsideDown;
    releaseBotButtons(playLayer);

    if (m_config.mode == BotMode::Replay) {
        m_statusNote = "Replay desynced - re-solve in Hybrid";
        return;
    }

    // Feed persistent LevelMemory (BOTH Live AI AND Hybrid Mode!) using the DEAD player's own
    // pre-death trace & clicked orb so 1P Dual AND 2P Dual (Duelo Maestro!) learn accurately!
    bool const diedWhileDashing = player->m_isDashing
        || (playLayer->m_gameState.m_isDualMode && playLayer->m_player2 && playLayer->m_player2->m_isDashing);
    int const activeOverrideProg = (diedP2 && isTwoPlayerDual)
        ? m_lastSolverOverrideProgressP2
        : m_lastSolverOverrideProgress;
    bool const diedInSolverSweep = (activeOverrideProg >= 0)
        && (deathFrame - activeOverrideProg <= 180);
    std::vector<TraceSample> const& deathTrace = (diedP2 && !m_recentTraceP2.empty())
        ? m_recentTraceP2
        : m_recentTrace;
    int const lastOrbId = (diedP2 && isTwoPlayerDual) ? m_lastClickedOrbIdP2 : m_lastClickedOrbId;
    int const lastOrbProg = (diedP2 && isTwoPlayerDual) ? m_lastClickedOrbProgressP2 : m_lastClickedOrbProgress;
    float const lastOrbX = (diedP2 && isTwoPlayerDual) ? m_lastClickedOrbXP2 : m_lastClickedOrbX;
    float const lastOrbY = (diedP2 && isTwoPlayerDual) ? m_lastClickedOrbYP2 : m_lastClickedOrbY;

    if (!diedInSolverSweep) {
        m_memory.recordDeathWithTrace(
            deathPos.x, deathPos.y, deathMode, deathUpsideDown, deathHolding, deathTrace
        );
        if (!diedWhileDashing && lastOrbId != 0 && deathFrame - lastOrbProg <= 72) {
            m_memory.recordOrbLedToDeath(lastOrbId, lastOrbX, lastOrbY);
        } else {
            m_memory.exonerateTrapOrbsNear(deathPos.x, deathPos.y, player->m_isGoingLeft);
        }
        ++m_deathsSinceMemorySave;
        // Persist promptly (every death in Live AI, every 2 deaths in Hybrid) so lessons are never lost!
        if (m_config.mode == BotMode::LiveAI || m_deathsSinceMemorySave >= 2) {
            (void)saveMemoryForCurrentLevel();
            m_deathsSinceMemorySave = 0;
        }
    }
    m_lastClickedOrbId = 0;
    m_lastClickedOrbProgress = -1;
    m_lastClickedOrbIdP2 = 0;
    m_lastClickedOrbProgressP2 = -1;
    m_lastSolverOverrideProgress = -10000;
    m_lastSolverOverrideProgressP2 = -10000;
    m_lastClickedOrbX = 0.f;
    m_lastClickedOrbY = 0.f;
    m_lastClickedOrbXP2 = 0.f;
    m_lastClickedOrbYP2 = 0.f;

    // Route P2 deaths in 2-Player Dual to m_solverP2 (mutates ONLY P2 while Live AI keeps flying P1!)
    // and P1 deaths to m_solver (mutates ONLY P1 while Live AI keeps flying P2!).
    // Enforce a COMBINED backtrack budget across P1+P2 so alternating deaths don't double the
    // attempt cap, AND pop BOTH checkpoint stacks in 1-to-1 lockstep on every backtrack!
    bool const routeToP2 = (diedP2 && isTwoPlayerDual);
    PracticeSolver& targetSolver = routeToP2 ? m_solverP2 : m_solver;
    PracticeSolver& otherSolver = routeToP2 ? m_solver : m_solverP2;
    SolverAction action = targetSolver.onPlayerDeath(
        deathFrame,
        deathPos.x,
        deathPos.y,
        deathMode,
        m_config
    );

    if (action != SolverAction::BacktrackPopCheckpoint
        && isTwoPlayerDual
        && playLayer->m_isPracticeMode
        && targetSolver.canBacktrack()) {
        int const combinedStagnant = m_solver.currentStagnantAttempts() + m_solverP2.currentStagnantAttempts();
        int const combinedCap = std::max(6, m_config.maxAttemptsPerCheckpoint);
        if (combinedStagnant >= combinedCap) {
            action = targetSolver.forceBacktrackPop(
                deathFrame, deathPos.x, deathPos.y, deathMode, m_config
            );
        }
    }

    if (action == SolverAction::BacktrackPopCheckpoint && playLayer->m_isPracticeMode) {
        otherSolver.popCheckpointForSync(m_config.mode == BotMode::Hybrid);

        auto const& btInfo = targetSolver.lastBacktrackInfo();
        if (!btInfo.crossModeOrDistant) {
            m_memory.recordDoomedPath(btInfo.doomedPath, btInfo.forkX, btInfo.doomedX, btInfo.doomedY);
        } else {
            m_memory.recordDeath(btInfo.doomedX, btInfo.doomedY);
        }
        (void)saveMemoryForCurrentLevel();
        m_deathsSinceMemorySave = 0;

        if (playLayer->m_checkpointArray && playLayer->m_checkpointArray->count() > 0) {
            m_poppingCheckpointInBacktrack = true;
            playLayer->removeCheckpoint(false);
            m_poppingCheckpointInBacktrack = false;
            m_statusNote = fmt::format("Memorized dead-end (BT #{})", m_solver.stats().backtracks + m_solverP2.stats().backtracks);
        }
    }
}

void AutoPilotEngine::onLevelComplete(PlayLayer* playLayer) {
    if (!playLayer) return;
    int finalFrame = static_cast<int>(playLayer->m_gameState.m_currentProgress);
    releaseBotButtons(playLayer);

    if (!m_config.enabled) return;

    if (m_config.mode != BotMode::Replay) {
        std::vector<Vec2> safePts;
        safePts.reserve(m_runBreadcrumbs.size());
        for (auto const& b : m_runBreadcrumbs) {
            safePts.push_back(Vec2{ b.x, b.y });
        }
        m_memory.recordSafePath(safePts);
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
        m_solverP2.reset();
        m_lastAnchorProgress = 0;
        m_lastAnchorProgressP2 = 0;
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
    snap.holdingP2 = m_botHoldingP2;
    snap.isTwoPlayerDual = m_wasTwoPlayerDualActive;
    snap.hasSavedMacro = m_savedMacro.hasCompletedMacro();
    snap.usingMutatedTrial = m_solver.stats().usingMutatedTrial || m_solverP2.stats().usingMutatedTrial;
    snap.survivedHorizon = m_lastPlan.survivedHorizon && (!m_wasTwoPlayerDualActive || m_lastPlanP2.survivedHorizon);
    snap.appliedMemoryLesson = m_lastPlan.appliedMemoryLesson || (m_wasTwoPlayerDualActive && m_lastPlanP2.appliedMemoryLesson);
    snap.mode = m_config.mode;
    snap.playerMode = m_lastPlayerMode;
    snap.currentTick = m_currentProgress;
    snap.currentPercent = m_currentPercent;
    snap.activeFps = m_config.detectedGameFps;
    snap.memoryNodes = memoryEntryCount();
    snap.deathLessons = m_memory.deathLessonCount();
    snap.solverStats = m_solver.stats();
    snap.solverStats.totalAttempts += m_solverP2.stats().totalAttempts;
    snap.solverStats.backtracks += m_solverP2.stats().backtracks;
    snap.statusNote = m_statusNote;
    return snap;
}

} // namespace autopilot
