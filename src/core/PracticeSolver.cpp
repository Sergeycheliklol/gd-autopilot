#include "core/PracticeSolver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace autopilot {

PracticeSolver::PracticeSolver()
    : m_rng(0x6D2B79F5u) {
    reset();
}

void PracticeSolver::reset() {
    m_stack.clear();
    m_currentAttemptIntervals.clear();
    m_blacklistedCheckpointX.clear();
    m_deathZones.clear();
    m_attemptBreadcrumbs.clear();
    m_lastSafeSegment.clear();
    m_lastBacktrackInfo = BacktrackMemoryInfo{};

    CheckpointNode root{};
    root.tick = 0;
    root.x = 0.f;
    root.y = kGroundFloorY + 15.f;
    root.initialHolding = false;
    root.isRoot = true;
    root.checkpointMode = PlayerMode::Cube;
    root.trialStartTick = -1;
    root.trialEndTick = -1;
    m_stack.push_back(std::move(root));

    m_trackingHold = false;
    m_currentHoldStart = 0;
    m_minStepUnits = 2;
    m_totalAttempts = 0;
    m_checkpointsPlaced = 0;
    m_backtracks = 0;
    m_bestTickOverall = 0;
    m_bestXOverall = 0.f;
}

void PracticeSolver::normalizeIntervals(std::vector<HoldInterval>& intervals, int minTick) {
    for (auto& iv : intervals) {
        if (iv.startTick < minTick) iv.startTick = minTick;
        if (iv.endTick < iv.startTick) iv.endTick = iv.startTick;
    }

    std::erase_if(intervals, [](HoldInterval const& iv) {
        return iv.endTick <= iv.startTick;
    });

    std::sort(
        intervals.begin(), intervals.end(),
        [](HoldInterval const& a, HoldInterval const& b) {
            return a.startTick < b.startTick;
        }
    );

    if (intervals.size() <= 1) return;

    std::vector<HoldInterval> merged;
    merged.reserve(intervals.size());
    merged.push_back(intervals.front());
    for (size_t i = 1; i < intervals.size(); ++i) {
        auto& back = merged.back();
        if (intervals[i].startTick <= back.endTick) {
            back.endTick = std::max(back.endTick, intervals[i].endTick);
        } else {
            merged.push_back(intervals[i]);
        }
    }
    intervals = std::move(merged);
}

void PracticeSolver::invertWindow(std::vector<HoldInterval>& intervals, int winStart, int winEnd) {
    if (winEnd <= winStart) return;
    normalizeIntervals(intervals, 0);

    std::vector<HoldInterval> result;
    result.reserve(intervals.size() + 2);

    // Keep intervals outside [winStart, winEnd] intact, and build complement inside [winStart, winEnd].
    int cursor = winStart;
    for (auto const& iv : intervals) {
        if (iv.endTick <= winStart || iv.startTick >= winEnd) {
            result.push_back(iv);
            continue;
        }
        // Left overhang before winStart
        if (iv.startTick < winStart) {
            result.push_back({ iv.startTick, winStart });
        }
        // Gap inside [winStart, winEnd] becomes held!
        int clippedStart = std::max(iv.startTick, winStart);
        int clippedEnd = std::min(iv.endTick, winEnd);
        if (clippedStart > cursor) {
            result.push_back({ cursor, clippedStart });
        }
        cursor = std::max(cursor, clippedEnd);

        // Right overhang after winEnd
        if (iv.endTick > winEnd) {
            result.push_back({ winEnd, iv.endTick });
        }
    }
    if (cursor < winEnd) {
        result.push_back({ cursor, winEnd });
    }

    intervals = std::move(result);
}

bool PracticeSolver::isHoldingInIntervals(std::vector<HoldInterval> const& intervals, int tick) noexcept {
    if (intervals.empty()) return false;
    auto it = std::upper_bound(
        intervals.begin(), intervals.end(),
        tick,
        [](int t, HoldInterval const& iv) { return t < iv.startTick; }
    );
    if (it == intervals.begin()) return false;
    --it;
    return tick >= it->startTick && tick < it->endTick;
}

std::optional<bool> PracticeSolver::decideInput(int currentProgress) const noexcept {
    if (m_stack.empty()) return std::nullopt;
    auto const& top = m_stack.back();
    int const startTick = (top.trialStartTick >= top.tick) ? top.trialStartTick : top.tick;
    if (top.trialEndTick >= startTick && currentProgress >= startTick && currentProgress <= top.trialEndTick) {
        return isHoldingInIntervals(top.activeTrial, currentProgress);
    }
    return std::nullopt;
}

void PracticeSolver::observeAppliedInput(int currentProgress, bool holding) {
    if (holding && !m_trackingHold) {
        m_trackingHold = true;
        m_currentHoldStart = currentProgress;
    } else if (!holding && m_trackingHold) {
        m_trackingHold = false;
        if (currentProgress > m_currentHoldStart) {
            m_currentAttemptIntervals.push_back({ m_currentHoldStart, currentProgress });
        }
    }
}

void PracticeSolver::observePosition(float x, float y) {
    if (m_attemptBreadcrumbs.size() >= 256) return;
    if (m_attemptBreadcrumbs.empty()) {
        m_attemptBreadcrumbs.push_back({ x, y });
        return;
    }
    Vec2 const& last = m_attemptBreadcrumbs.back();
    float dx = x - last.x;
    float dy = y - last.y;
    if (dx * dx + dy * dy >= 42.f * 42.f) {
        m_attemptBreadcrumbs.push_back({ x, y });
    }
}

void PracticeSolver::finalizeCurrentAttemptIntervals(int endTick) {
    if (m_trackingHold && endTick > m_currentHoldStart) {
        m_currentAttemptIntervals.push_back({ m_currentHoldStart, endTick });
    }
    m_trackingHold = false;
}

bool PracticeSolver::shouldPlaceCheckpoint(
    int currentProgress,
    float playerX,
    PlayerMode mode,
    bool isStable,
    bool isHolding,
    BotConfig const& config
) const noexcept {
    if (m_stack.empty() || !isStable) return false;
    auto const& top = m_stack.back();

    int baseInterval = std::max(120, static_cast<int>(config.checkpointIntervalSec * kProgressPerSecond));
    float minDist = 130.f;

    // Fast 3x/4x Wave, steady Ship, and fast Ball sections cover huge ground quickly; lock in safe
    // checkpoints more frequently (crucial for Zodiac, Tidal Wave, Bloodbath, Slaughterhouse, Sonic Wave!).
    if (mode == PlayerMode::Wave) {
        baseInterval = std::min(baseInterval, static_cast<int>(0.45f * kProgressPerSecond));
        minDist = 100.f;
    } else if (mode == PlayerMode::Ship) {
        baseInterval = std::min(baseInterval, static_cast<int>(0.50f * kProgressPerSecond));
        minDist = 105.f;
    } else if (mode == PlayerMode::Ball || mode == PlayerMode::Spider) {
        baseInterval = std::min(baseInterval, static_cast<int>(0.50f * kProgressPerSecond));
        minDist = 95.f;
    }

    // Smart adaptive micro-checkpoint: if we just pushed past our previous hardest spot
    // (after dying earlier), lock in progress much sooner so we don't lose hard-won gains!
    // Uses BOTH monotonic progress ticks (works in 2.2 Reverse -X & vertical climbs!) and +X advance.
    bool clearedHardSection = (m_totalAttempts > 0)
        && ((playerX > m_bestXOverall + 35.f) || (currentProgress > m_bestTickOverall + 56));
    if (clearedHardSection) {
        baseInterval = std::min(baseInterval, static_cast<int>(0.32f * kProgressPerSecond));
        minDist = 70.f;
    }

    int elapsed = currentProgress - top.tick;
    if (elapsed < baseInterval) return false;
    if (std::abs(playerX - top.x) < minDist) return false;

    // Never place checkpoints mid-hold in grounded/tap modes (prevents cutting Robot/Cube/UFO jumps).
    // Wave has zero vertical inertia, and Ship straight-fly pulses continuously at 50% duty cycle,
    // so both can safely place checkpoints while holding once stable!
    if (isHolding && mode != PlayerMode::Wave && mode != PlayerMode::Ship) {
        return false;
    }

    // Do not drop a checkpoint while inside an active exploratory trial window
    // (but allow progress checkpoints during the clean Live AI prefix before a surgical trial!).
    int const trialStart = (top.trialStartTick >= top.tick) ? top.trialStartTick : top.tick;
    if (top.trialEndTick >= trialStart
        && currentProgress >= trialStart - 24
        && currentProgress <= top.trialEndTick + 24) {
        return false;
    }

    // Avoid regions where a previous checkpoint proved doomed.
    for (float badX : m_blacklistedCheckpointX) {
        if (std::abs(playerX - badX) < 145.f) {
            return false;
        }
    }

    return true;
}

void PracticeSolver::onCheckpointPlaced(
    int progress,
    float playerX,
    float playerY,
    bool isHolding,
    PlayerMode mode
) {
    if (progress > m_bestTickOverall) {
        m_bestTickOverall = progress;
    }
    if (playerX > m_bestXOverall) {
        m_bestXOverall = playerX;
    }

    CheckpointNode node{};
    node.tick = progress;
    node.x = playerX;
    node.y = playerY;
    node.initialHolding = isHolding;
    node.isRoot = false;
    node.checkpointMode = mode;
    node.bestTickReached = progress;
    node.bestXReached = playerX;
    node.bestDeathMode = mode;
    node.trialStartTick = -1;
    node.trialEndTick = -1;

    if (m_attemptBreadcrumbs.empty()
        || std::abs(m_attemptBreadcrumbs.back().x - playerX) > 10.f
        || std::abs(m_attemptBreadcrumbs.back().y - playerY) > 10.f) {
        m_attemptBreadcrumbs.push_back({ playerX, playerY });
    }
    node.entryBreadcrumbs = m_attemptBreadcrumbs;
    m_lastSafeSegment = m_attemptBreadcrumbs;

    m_stack.push_back(std::move(node));
    ++m_checkpointsPlaced;

    m_currentAttemptIntervals.clear();
    m_attemptBreadcrumbs.clear();
    m_attemptBreadcrumbs.push_back({ playerX, playerY });
    m_trackingHold = isHolding;
    m_currentHoldStart = progress;
}

SolverAction PracticeSolver::onPlayerDeath(
    int deathProgress,
    float deathX,
    float deathY,
    PlayerMode modeAtDeath,
    BotConfig const& config
) {
    ++m_totalAttempts;
    if (m_stack.empty()) {
        reset();
    }

    float const effFps = config.matchGameFps
        ? std::clamp(config.detectedGameFps, 30.f, 360.f)
        : 240.f;
    m_minStepUnits = std::clamp(static_cast<int>(std::lround(480.0f / effFps)), 2, 16);
    int const qStep = m_minStepUnits;

    bool wasHoldingAtDeath = m_trackingHold;
    finalizeCurrentAttemptIntervals(deathProgress);

    // Record/reinforce death zone for LivePlanner avoidance.
    bool mergedDz = false;
    for (auto& dz : m_deathZones) {
        float dx = dz.x - deathX;
        float dy = dz.y - deathY;
        if (dx * dx + dy * dy < 36.f * 36.f && dz.wasHolding == wasHoldingAtDeath) {
            dz.weight = std::min(dz.weight + 1, 10);
            mergedDz = true;
            break;
        }
    }
    if (!mergedDz) {
        if (m_deathZones.size() >= 64) {
            m_deathZones.erase(m_deathZones.begin());
        }
        m_deathZones.push_back(DeathZone{ deathX, deathY, wasHoldingAtDeath, 1 });
    }

    auto& top = m_stack.back();
    ++top.attempts;
    bool const isHybrid = (config.mode == BotMode::Hybrid);
    int const activeTrialStart = (top.trialStartTick >= top.tick) ? top.trialStartTick : top.tick;
    bool const wasSurgicalTrial = isHybrid
        && (top.trialEndTick >= activeTrialStart)
        && (activeTrialStart > top.tick);
    bool const diedBeforeSurgicalWindow = wasSurgicalTrial && (deathProgress < activeTrialStart);

    top.lastDeathMode = modeAtDeath;
    top.lastWasHoldingAtDeath = wasHoldingAtDeath;
    top.lastDeathY = deathY;
    if (top.bestTickReached <= top.tick || deathProgress >= top.bestTickReached - 24) {
        top.bestDeathMode = modeAtDeath;
    }

    if (deathProgress > m_bestTickOverall) {
        m_bestTickOverall = deathProgress;
    }
    if (deathX > m_bestXOverall) {
        m_bestXOverall = deathX;
    }

    std::vector<HoldInterval> normalizedAttempt = m_currentAttemptIntervals;
    normalizeIntervals(normalizedAttempt, top.tick);
    recordElite(top, deathProgress, normalizedAttempt);

    // Directional timing gradient & binary-bisection learning (quantized to the game's FPS step `qStep`):
    // - If our last timing shift improved survival even by 1 native game frame (+qStep progress units),
    //   immediately keep walking in that exact direction!
    // - If a coarse shift improved and the next step overshot, binary-bisect halfway back (down to ±qStep)!
    // Skip gradient updates when a Hybrid attempt tripped early before reaching the surgical Solver window.
    if (diedBeforeSurgicalWindow) {
        ++top.earlyPrefixFails;
        top.gradientDir = 0;
        top.gradientStep = 0;
        top.pendingBisectDelta = 0;
        top.lastImproved = false;
        top.lastShiftDelta = 0;
    } else {
        top.earlyPrefixFails = 0;
        if (top.lastShiftDelta != 0 && top.prevAttemptDeathTick > top.tick) {
            if (deathProgress >= top.prevAttemptDeathTick + qStep) {
                top.gradientDir = (top.lastShiftDelta < 0) ? -1 : 1;
                top.pendingBisectDelta = 0;
                top.lastImproved = true;
            } else if (top.lastImproved && std::abs(top.lastShiftDelta) >= qStep * 2) {
                int halfBack = -(top.lastShiftDelta / 2);
                halfBack = (halfBack / qStep) * qStep;
                if (halfBack == 0) {
                    halfBack = (top.lastShiftDelta > 0) ? -qStep : qStep;
                }
                top.pendingBisectDelta = halfBack;
                top.gradientDir = 0;
                top.gradientStep = 0;
                top.lastImproved = false;
            } else {
                top.gradientDir = 0;
                top.gradientStep = 0;
                top.pendingBisectDelta = 0;
                top.lastImproved = false;
            }
        }
    }

    bool const wasLiveAttempt = (top.trialEndTick < top.tick) || diedBeforeSurgicalWindow;
    bool const majorProgress = (deathProgress > top.bestTickReached + std::max(10, qStep * 2) || top.bestTickReached <= top.tick);
    bool const microProgress = !majorProgress
        && (deathProgress >= top.bestTickReached + qStep)
        && (top.microProgressStreak < 16);
    if (majorProgress) {
        int const prevBest = top.bestTickReached;
        top.bestTickReached = std::max(top.bestTickReached, deathProgress);
        top.bestXReached = std::max(top.bestXReached, deathX);
        top.bestDeathMode = modeAtDeath;
        top.bestGenome = std::move(normalizedAttempt);
        top.stagnantAttempts = 0;
        top.microProgressStreak = 0;
        top.earlyPrefixFails = 0;
        // Grant fresh Live AI recovery when Live AI itself advanced or Solver broke cleanly
        // past the obstacle (>= 0.20s further), without interrupting Solver mid-sequence!
        if (wasLiveAttempt || (prevBest > top.tick && deathProgress >= prevBest + 96)) {
            top.liveRecoveryUsed = 0;
        }
    } else if (microProgress) {
        // Lock onto genuine +2..+10 tick 240Hz frame-perfect convergence without discarding progress!
        top.bestTickReached = std::max(top.bestTickReached, deathProgress);
        top.bestXReached = std::max(top.bestXReached, deathX);
        top.bestDeathMode = modeAtDeath;
        top.bestGenome = std::move(normalizedAttempt);
        ++top.microProgressStreak;
        if (top.stagnantAttempts > 0) {
            --top.stagnantAttempts;
        }
    } else {
        ++top.stagnantAttempts;
    }
    top.prevAttemptDeathTick = deathProgress;

    // Fast dead-checkpoint backtracking if stuck or dying almost immediately after spawn.
    int maxBeforeBacktrack = std::max(4, config.maxAttemptsPerCheckpoint);
    if (top.bestTickReached - top.tick > 360) {
        maxBeforeBacktrack += 4; // Extra patience when deep into a hard conquered segment.
    }
    if (top.microProgressStreak >= 2) {
        maxBeforeBacktrack += 4; // Extra patience while actively converging on a 240Hz frame-perfect!
    }
    bool diedImmediately = (deathProgress - top.tick < 36) && (top.stagnantAttempts >= 2);

    if (!top.isRoot && (top.stagnantAttempts >= maxBeforeBacktrack || diedImmediately)) {
        return forceBacktrackPop(deathProgress, deathX, deathY, modeAtDeath, config);
    }

    // If Live AI tripped early before reaching a surgical Solver window, give Live AI an immediate
    // retry (with its newly learned prefix DeathLesson) before escalating Solver onto the prefix.
    if (diedBeforeSurgicalWindow) {
        if (top.earlyPrefixFails <= 2) {
            top.activeTrial.clear();
            top.trialStartTick = -1;
            top.trialEndTick = -1;
            top.strategyName = "AI prefix retry";
            return SolverAction::None;
        }
        buildNextTrial(top, deathProgress, isHybrid, true);
        return SolverAction::None;
    }

    // Smart Hybrid Handoff:
    // Let Live AI self-correct first (up to 2 retries armed with the new DeathZone + LevelMemory
    // / trap-orb memory) before engaging PracticeSolver, AND periodically give Live AI a fresh
    // global retry once DeathZone / DeathLesson pressure escalates!
    bool const allowLiveRetry = isHybrid
        && (deathProgress - top.tick >= 48)
        && (top.liveRecoveryUsed < 2
            || (top.stagnantAttempts >= 4 && (top.stagnantAttempts % 3 == 0)));

    if (allowLiveRetry) {
        if (top.liveRecoveryUsed < 2) {
            ++top.liveRecoveryUsed;
        }
        top.lastShiftDelta = 0;
        top.activeTrial.clear();
        top.trialStartTick = -1;
        top.trialEndTick = -1;
        top.strategyName = "AI self-correct";
        return SolverAction::None;
    }

    buildNextTrial(top, deathProgress, isHybrid, false);
    return SolverAction::None;
}

void PracticeSolver::onRespawnAtCheckpoint(int restoredProgress) {
    while (m_stack.size() > 1 && m_stack.back().tick > restoredProgress + 8) {
        m_stack.pop_back();
    }
    beginAttemptFromTop();
}

int PracticeSolver::currentStagnantAttempts() const noexcept {
    return m_stack.empty() ? 0 : m_stack.back().stagnantAttempts;
}

SolverAction PracticeSolver::forceBacktrackPop(
    int deathProgress,
    float deathX,
    float deathY,
    PlayerMode modeAtDeath,
    BotConfig const& config
) {
    if (m_stack.size() <= 1 || m_stack.back().isRoot) {
        return SolverAction::None;
    }
    bool const isHybrid = (config.mode == BotMode::Hybrid);
    auto& top = m_stack.back();

    m_blacklistedCheckpointX.push_back(top.x);
    if (m_blacklistedCheckpointX.size() > 32) {
        m_blacklistedCheckpointX.erase(m_blacklistedCheckpointX.begin());
    }

    m_lastBacktrackInfo.doomedX = top.x;
    m_lastBacktrackInfo.doomedY = top.y;
    m_lastBacktrackInfo.forkX = (m_stack.size() >= 2) ? m_stack[m_stack.size() - 2].x : 0.f;
    m_lastBacktrackInfo.crossModeOrDistant = (modeAtDeath != top.checkpointMode)
        || (std::abs(deathX - top.x) > 360.f);
    m_lastBacktrackInfo.doomedPath = top.entryBreadcrumbs;
    m_lastBacktrackInfo.doomedPath.push_back({ top.x, top.y });
    if (std::abs(deathX - top.x) > 20.f) {
        m_lastBacktrackInfo.doomedPath.push_back({ deathX, deathY });
    }

    float const doomedX = top.x;
    int const doomedTick = top.tick;
    m_stack.pop_back();
    ++m_backtracks;

    if (!m_stack.empty()) {
        auto& parent = m_stack.back();
        ++parent.stagnantAttempts;
        parent.lastDeathMode = modeAtDeath;
        parent.gradientDir = 0;
        parent.gradientStep = 0;
        parent.lastShiftDelta = 0;
        parent.lastShiftTarget = 0;
        parent.pendingBisectDelta = 0;
        parent.lastImproved = false;
        parent.microProgressStreak = 0;
        parent.earlyPrefixFails = 0;
        if (isHybrid) {
            bool const reachedDoomedRegion = (doomedX >= parent.x)
                ? (parent.bestXReached >= doomedX - 30.f)
                : (parent.bestTickReached >= doomedTick - 48);
            if (reachedDoomedRegion) {
                parent.bestGenome.clear();
                parent.elites.clear();
            }
            parent.liveRecoveryUsed = 0;
            parent.activeTrial.clear();
            parent.trialStartTick = -1;
            parent.trialEndTick = -1;
            parent.strategyName = "AI fork retry";
        } else {
            buildNextTrial(parent, deathProgress, false, false);
        }
    }
    return SolverAction::BacktrackPopCheckpoint;
}

void PracticeSolver::popCheckpointForSync(bool isHybrid) {
    if (m_stack.size() <= 1 || m_stack.back().isRoot) return;
    float const doomedX = m_stack.back().x;
    int const doomedTick = m_stack.back().tick;
    m_stack.pop_back();
    if (!m_stack.empty()) {
        auto& parent = m_stack.back();
        parent.gradientDir = 0;
        parent.gradientStep = 0;
        parent.lastShiftDelta = 0;
        parent.lastShiftTarget = 0;
        parent.pendingBisectDelta = 0;
        parent.lastImproved = false;
        parent.microProgressStreak = 0;
        parent.earlyPrefixFails = 0;
        if (isHybrid) {
            bool const reachedDoomedRegion = (doomedX >= parent.x)
                ? (parent.bestXReached >= doomedX - 30.f)
                : (parent.bestTickReached >= doomedTick - 48);
            if (reachedDoomedRegion) {
                parent.bestGenome.clear();
                parent.elites.clear();
            }
            parent.liveRecoveryUsed = 0;
            parent.activeTrial.clear();
            parent.trialStartTick = -1;
            parent.trialEndTick = -1;
            parent.strategyName = "AI fork retry";
        }
    }
    beginAttemptFromTop();
}

void PracticeSolver::dropOldestCheckpoint() {
    if (m_stack.size() > 1) {
        m_stack.erase(m_stack.begin() + 1);
    }
}

void PracticeSolver::clearAllCheckpointsKeepMemory() {
    if (m_stack.size() > 1) {
        m_stack.resize(1);
    }
    auto& root = m_stack.front();
    root.activeTrial.clear();
    root.trialStartTick = -1;
    root.trialEndTick = -1;
    root.gradientDir = 0;
    root.gradientStep = 0;
    root.lastShiftDelta = 0;
    root.pendingBisectDelta = 0;
    root.lastImproved = false;
    beginAttemptFromTop();
}

void PracticeSolver::clearLearnedZones() noexcept {
    m_deathZones.clear();
    m_blacklistedCheckpointX.clear();
}

void PracticeSolver::beginAttemptFromTop() {
    m_currentAttemptIntervals.clear();
    m_attemptBreadcrumbs.clear();
    if (!m_stack.empty()) {
        m_attemptBreadcrumbs.push_back({ m_stack.back().x, m_stack.back().y });
    }
    m_trackingHold = false;
    m_currentHoldStart = activeCheckpointTick();
}

int PracticeSolver::genomeDistance(
    std::vector<HoldInterval> const& a,
    std::vector<HoldInterval> const& b
) noexcept {
    int dist = std::abs(static_cast<int>(a.size()) - static_cast<int>(b.size())) * 40;
    size_t n = std::min(a.size(), b.size());
    size_t start = (n > 4) ? (n - 4) : 0;
    for (size_t i = start; i < n; ++i) {
        dist += std::abs(a[i].startTick - b[i].startTick)
              + std::abs(a[i].endTick - b[i].endTick);
    }
    return dist;
}

void PracticeSolver::recordElite(
    CheckpointNode& node,
    int deathTick,
    std::vector<HoldInterval> const& genome
) {
    if (deathTick <= node.tick) return;
    for (auto& e : node.elites) {
        if (genomeDistance(e.intervals, genome) < 6) {
            if (deathTick > e.bestTick) {
                e.bestTick = deathTick;
                e.intervals = genome;
            }
            std::sort(
                node.elites.begin(), node.elites.end(),
                [](EliteGenome const& lhs, EliteGenome const& rhs) {
                    return lhs.bestTick > rhs.bestTick;
                }
            );
            return;
        }
    }

    if (node.elites.size() < 5) {
        node.elites.push_back(EliteGenome{ deathTick, genome });
    } else if (deathTick > node.elites.back().bestTick) {
        node.elites.back() = EliteGenome{ deathTick, genome };
    } else {
        return;
    }

    std::sort(
        node.elites.begin(), node.elites.end(),
        [](EliteGenome const& lhs, EliteGenome const& rhs) {
            return lhs.bestTick > rhs.bestTick;
        }
    );
}

int PracticeSolver::firstDiffTick(
    std::vector<HoldInterval> const& a,
    std::vector<HoldInterval> const& b,
    int fallbackTick
) noexcept {
    size_t const n = std::min(a.size(), b.size());
    for (size_t i = 0; i < n; ++i) {
        if (a[i].startTick != b[i].startTick) {
            return std::min(a[i].startTick, b[i].startTick);
        }
        if (a[i].endTick != b[i].endTick) {
            return std::min(a[i].endTick, b[i].endTick);
        }
    }
    if (a.size() > n) return a[n].startTick;
    if (b.size() > n) return b[n].startTick;
    return fallbackTick;
}

void PracticeSolver::buildNextTrial(
    CheckpointNode& node,
    int lastDeathTick,
    bool hybridMode,
    bool forceEarlyAnchor
) {
    int anchorTick = forceEarlyAnchor
        ? lastDeathTick
        : std::max(node.bestTickReached, lastDeathTick);
    if (anchorTick <= node.tick) {
        anchorTick = node.tick + 120;
    }

    std::vector<HoldInterval> trial = node.bestGenome;
    int k = node.stagnantAttempts;
    PlayerMode const mode = (!forceEarlyAnchor && node.bestTickReached > node.tick && lastDeathTick < node.bestTickReached - 24)
        ? node.bestDeathMode
        : node.lastDeathMode;
    bool const isCubeMode = (mode == PlayerMode::Cube);
    bool const isWaveMode = (mode == PlayerMode::Wave);
    bool const isShipMode = (mode == PlayerMode::Ship);
    bool const isSwingMode = (mode == PlayerMode::Swing);
    bool const isUfoMode = (mode == PlayerMode::UFO);
    bool const isFlipMode = (mode == PlayerMode::Ball || mode == PlayerMode::Spider);
    bool const isRobotMode = (mode == PlayerMode::Robot);
    bool const isCrossModeOrDistant = !forceEarlyAnchor
        && ((mode != node.checkpointMode) || (anchorTick - node.tick > 420));
    int const prevShiftDelta = node.lastShiftDelta;
    int const prevShiftTarget = node.lastShiftTarget;
    node.lastShiftDelta = 0;
    node.lastShiftTarget = 0;
    int customTrialEnd = -1;
    bool allowSurgicalWindow = true;

    int const qStep = std::max(2, m_minStepUnits);
    bool const is240Step = (qStep == 2);
    auto finalizeTrial = [&](std::vector<HoldInterval>& outTrial, int endTick, bool surgicalAllowed) {
        normalizeIntervals(outTrial, node.tick);
        int startTick = node.tick;
        if (hybridMode && surgicalAllowed && isCrossModeOrDistant) {
            int const diffTick = firstDiffTick(node.bestGenome, outTrial, anchorTick);
            if (diffTick > node.tick + 120) {
                startTick = std::max(node.tick, diffTick - 36);
            }
        }
        node.activeTrial = std::move(outTrial);
        node.trialStartTick = startTick;
        node.trialEndTick = std::max(startTick, endTick);
    };

    auto applyDeltaToTarget = [qStep](HoldInterval& iv, int delta, int target) {
        if (target == 1) {
            iv.endTick = std::max(iv.startTick + qStep, iv.endTick + delta);
        } else if (target == 2) {
            iv.startTick += delta;
            if (iv.endTick < iv.startTick + qStep) iv.endTick = iv.startTick + qStep;
        } else {
            iv.startTick += delta;
            iv.endTick += delta;
        }
    };

    auto clearWindow = [](std::vector<HoldInterval>& ivs, int ws, int we) {
        if (we <= ws) return;
        std::vector<HoldInterval> out;
        out.reserve(ivs.size() + 2);
        for (auto const& iv : ivs) {
            if (iv.endTick <= ws || iv.startTick >= we) {
                out.push_back(iv);
            } else {
                if (iv.startTick < ws) out.push_back({ iv.startTick, ws });
                if (iv.endTick > we) out.push_back({ we, iv.endTick });
            }
        }
        ivs = std::move(out);
    };

    // Find last hold interval near the death window (~0.95s = 456 progress units, tighter when
    // cross-mode/distant so Ball/Spider never mutates an earlier Ship/Wave hold before the portal!).
    int const lastIdxLookback = (hybridMode && isCrossModeOrDistant) ? 300 : 456;
    int lastIdx = -1;
    for (int i = static_cast<int>(trial.size()) - 1; i >= 0; --i) {
        if (trial[i].startTick <= anchorTick && anchorTick - trial[i].endTick <= lastIdxLookback) {
            if (isFlipMode && isCrossModeOrDistant) {
                int const dur = trial[i].endTick - trial[i].startTick;
                if (dur > 60 || (anchorTick - trial[i].endTick > 150)) {
                    break; // Earlier Ship/Wave hold before portal — insert clean Ball/Spider flips instead!
                }
            }
            lastIdx = i;
            break;
        }
    }

    // Phase 0a: 240Hz Binary Bisection — if a directional shift overshot, immediately bisect halfway
    // back (quantized to exact 240Hz ticks ±2) to nail the exact single frame in O(log2 N) tries!
    if (node.pendingBisectDelta != 0 && lastIdx >= 0) {
        int step = node.pendingBisectDelta;
        node.pendingBisectDelta = 0;
        applyDeltaToTarget(trial[lastIdx], step, prevShiftTarget);
        node.lastShiftDelta = step;
        node.lastShiftTarget = prevShiftTarget;
        node.strategyName = is240Step ? "FP 240Hz bisect" : "FP bisect";
        finalizeTrial(trial, anchorTick + 48, true);
        return;
    }

    // Phase 0b: Native-FPS Directional Gradient Follow (ALL modes!)
    if (node.gradientDir != 0 && lastIdx >= 0 && std::abs(node.gradientStep) < std::max(48, qStep * 16)) {
        int mag = (std::abs(prevShiftDelta) <= qStep * 2) ? qStep : (qStep * 2);
        int step = node.gradientDir * mag;
        node.gradientStep += step;
        applyDeltaToTarget(trial[lastIdx], step, prevShiftTarget);
        node.lastShiftDelta = step;
        node.lastShiftTarget = prevShiftTarget;
        node.strategyName = is240Step ? "FP 240Hz grad" : "FP grad";
        finalizeTrial(trial, anchorTick + 48, true);
        return;
    }

    // Offset k relative to when Solver actually started so Phase A covers all cases cleanly!
    int const sk = std::max(0, k - node.liveRecoveryUsed);

    // Gamemode-aware Phase A sweeps quantized to the game's refresh-rate step `qStep`.
    if (isWaveMode && sk <= 17) {
        node.strategyName = is240Step ? "Wave 240Hz" : "Wave fine";
        auto applyZigZag = [&](int ws, int we, int period, int phase) {
            clearWindow(trial, ws, we);
            int p = std::max(qStep * 2, period);
            int halfP = std::max(qStep, p / 2);
            for (int t = ws + phase; t < we; t += p) {
                trial.push_back({ t, std::min(we, t + halfP) });
            }
        };
        if (lastIdx >= 0 && sk <= 7) {
            auto& iv = trial[lastIdx];
            switch (sk) {
                case 0: applyDeltaToTarget(iv, -qStep, 1);     node.lastShiftDelta = -qStep;     node.lastShiftTarget = 1; break;
                case 1: applyDeltaToTarget(iv, +qStep, 1);     node.lastShiftDelta = +qStep;     node.lastShiftTarget = 1; break;
                case 2: applyDeltaToTarget(iv, -qStep, 2);     node.lastShiftDelta = -qStep;     node.lastShiftTarget = 2; break;
                case 3: applyDeltaToTarget(iv, +qStep, 2);     node.lastShiftDelta = +qStep;     node.lastShiftTarget = 2; break;
                case 4: applyDeltaToTarget(iv, -qStep * 2, 1); node.lastShiftDelta = -qStep * 2; node.lastShiftTarget = 1; break;
                case 5: applyDeltaToTarget(iv, +qStep * 2, 1); node.lastShiftDelta = +qStep * 2; node.lastShiftTarget = 1; break;
                case 6: applyDeltaToTarget(iv, -qStep * 2, 2); node.lastShiftDelta = -qStep * 2; node.lastShiftTarget = 2; break;
                case 7: applyDeltaToTarget(iv, +qStep * 2, 2); node.lastShiftDelta = +qStep * 2; node.lastShiftTarget = 2; break;
                default: break;
            }
        } else {
            node.strategyName = "Wave spam";
            int const wsk = (lastIdx >= 0) ? (sk - 8) : sk;
            switch (wsk) {
                case 0:
                    invertWindow(trial, std::max(node.tick, anchorTick - 24), anchorTick + 8);
                    break;
                case 1:
                    applyZigZag(std::max(node.tick, anchorTick - 112), anchorTick + 8, qStep * 2, 0);
                    break;
                case 2:
                    applyZigZag(std::max(node.tick, anchorTick - 112), anchorTick + 8, qStep * 2, qStep);
                    break;
                case 3:
                    applyZigZag(std::max(node.tick, anchorTick - 128), anchorTick + 8, qStep * 3, 0);
                    break;
                case 4:
                    applyZigZag(std::max(node.tick, anchorTick - 136), anchorTick + 8, qStep * 4, 0);
                    break;
                case 5:
                    invertWindow(trial, std::max(node.tick, anchorTick - 52), anchorTick + 10);
                    break;
                case 6:
                    invertWindow(trial, std::max(node.tick, anchorTick - 96), std::max(node.tick, anchorTick - 20));
                    break;
                case 7:
                    applyZigZag(std::max(node.tick, anchorTick - 144), anchorTick + 8, 12, 0);
                    break;
                case 8:
                    applyZigZag(std::max(node.tick, anchorTick - 152), anchorTick + 8, 16, 0);
                    break;
                case 9:
                    trial.push_back({ std::max(node.tick, anchorTick - 108), anchorTick + 14 });
                    break;
                case 10:
                    clearWindow(trial, std::max(node.tick, anchorTick - 108), anchorTick + 14);
                    break;
                default:
                    invertWindow(trial, std::max(node.tick, anchorTick - 180), anchorTick + 10);
                    break;
            }
        }
    } else if ((isShipMode || isSwingMode) && sk <= 15) {
        if (lastIdx >= 0 && sk <= 3) {
            node.strategyName = isSwingMode
                ? (is240Step ? "Swing 240Hz" : "Swing fine")
                : (is240Step ? "Ship 240Hz" : "Ship fine");
            auto& iv = trial[lastIdx];
            if (isSwingMode) {
                int const swD[4] = { -qStep, +qStep, -qStep * 2, +qStep * 2 };
                applyDeltaToTarget(iv, swD[sk], 0);
                node.lastShiftDelta = swD[sk];
                node.lastShiftTarget = 0;
            } else {
                int const d = (sk % 2 == 0) ? -qStep : +qStep;
                int const tgt = (sk < 2) ? 1 : 2;
                applyDeltaToTarget(iv, d, tgt);
                node.lastShiftDelta = d;
                node.lastShiftTarget = tgt;
            }
        } else {
            node.strategyName = isSwingMode ? "Swing sweep" : "Ship straight-fly";
            int const ssk = (lastIdx >= 0) ? (sk - 4) : sk;
            auto applyDutyPulse = [&](int ws, int we, int period, int onTicks, int phase) {
                clearWindow(trial, ws, we);
                int p = std::max(qStep * 2, period);
                int on = std::max(qStep, onTicks);
                for (int t = ws + phase; t < we; t += p) {
                    trial.push_back({ t, std::min(we, t + on) });
                }
            };
            if (isSwingMode && ssk >= 3 && ssk <= 6) {
                int lead = (ssk == 3) ? 44 : ((ssk == 4) ? 88 : ((ssk == 5) ? 136 : 168));
                int s = std::max(node.tick, anchorTick - lead);
                clearWindow(trial, s, anchorTick + 12);
                trial.push_back({ s, s + std::max(14, qStep * 2) });
                if (ssk == 6) {
                    int s2 = std::min(anchorTick - 20, s + 76);
                    if (s2 > s + 24) trial.push_back({ s2, s2 + std::max(14, qStep * 2) });
                }
            } else {
                switch (ssk) {
                    case 0:
                        applyDutyPulse(std::max(node.tick, anchorTick - 176), anchorTick + 12, qStep * 2, qStep, 0);
                        break;
                    case 1:
                        applyDutyPulse(std::max(node.tick, anchorTick - 176), anchorTick + 12, qStep * 3, qStep * 2, 0);
                        break;
                    case 2:
                        applyDutyPulse(std::max(node.tick, anchorTick - 176), anchorTick + 12, qStep * 3, qStep, 0);
                        break;
                    case 3:
                        applyDutyPulse(std::max(node.tick, anchorTick - 184), anchorTick + 12, qStep * 3, std::max(qStep, (qStep * 3) / 2), 0);
                        break;
                    case 4:
                        invertWindow(trial, std::max(node.tick, anchorTick - 76), anchorTick + 14);
                        break;
                    case 5:
                        invertWindow(trial, std::max(node.tick, anchorTick - 148), anchorTick + 14);
                        break;
                    case 6:
                        invertWindow(trial, std::max(node.tick, anchorTick - 228), std::max(node.tick, anchorTick - 56));
                        break;
                    case 7:
                        applyDutyPulse(std::max(node.tick, anchorTick - 192), anchorTick + 12, 12, 6, 0);
                        break;
                    case 8:
                        trial.push_back({ std::max(node.tick, anchorTick - 216), anchorTick + 20 });
                        break;
                    case 9:
                        clearWindow(trial, std::max(node.tick, anchorTick - 216), anchorTick + 20);
                        break;
                    case 10:
                        invertWindow(trial, std::max(node.tick, anchorTick - 310), std::max(node.tick, anchorTick - 110));
                        break;
                    default:
                        invertWindow(trial, std::max(node.tick, anchorTick - 400), std::max(node.tick, anchorTick - 180));
                        break;
                }
            }
        }
    } else if (isUfoMode && sk <= 14) {
        node.strategyName = (lastIdx >= 0 && sk <= 5)
            ? (is240Step ? "UFO 240Hz" : "UFO fine")
            : "UFO tap sweep";
        auto shiftLast = [&](int d) {
            if (lastIdx >= 0) {
                trial[lastIdx].startTick += d;
                trial[lastIdx].endTick = trial[lastIdx].startTick + std::max(10, qStep);
                node.lastShiftDelta = d;
                node.lastShiftTarget = 0;
            }
        };
        auto insertTap = [&](int lead) {
            int s = std::max(node.tick, anchorTick - lead);
            clearWindow(trial, std::max(node.tick, s - 6), s + 18);
            trial.push_back({ s, s + std::max(10, qStep) });
        };
        if (node.lastWasHoldingAtDeath && sk == 0 && lastIdx >= 0) {
            trial.erase(trial.begin() + lastIdx);
        } else if (lastIdx >= 0 && sk <= 5) {
            int const ufoFine[6] = { -qStep, +qStep, -qStep * 2, +qStep * 2, -qStep * 3, +qStep * 3 };
            shiftLast(ufoFine[sk]);
        } else {
            int const usk = (lastIdx >= 0) ? (sk - 6) : sk;
            switch (usk) {
                case 0: insertTap(48); break;
                case 1: insertTap(88); break;
                case 2: if (lastIdx >= 0) shiftLast(-12); else insertTap(128); break;
                case 3: if (lastIdx >= 0) shiftLast(+12); else insertTap(168); break;
                case 4:
                    clearWindow(trial, std::max(node.tick, anchorTick - 132), anchorTick + 8);
                    trial.push_back({ std::max(node.tick, anchorTick - 112), std::max(node.tick, anchorTick - 98) });
                    trial.push_back({ std::max(node.tick, anchorTick - 68),  std::max(node.tick, anchorTick - 54) });
                    break;
                case 5:
                    clearWindow(trial, std::max(node.tick, anchorTick - 180), std::max(node.tick, anchorTick - 40));
                    trial.push_back({ std::max(node.tick, anchorTick - 160), std::max(node.tick, anchorTick - 146) });
                    trial.push_back({ std::max(node.tick, anchorTick - 108), std::max(node.tick, anchorTick - 94) });
                    break;
                case 6: if (lastIdx >= 0) trial.erase(trial.begin() + lastIdx); else insertTap(32); break;
                case 7: if (lastIdx >= 0) shiftLast(-26); else insertTap(68); break;
                default: if (lastIdx >= 0) shiftLast(+26); else insertTap(108); break;
            }
        }
    } else if (isFlipMode && sk <= 14) {
        node.strategyName = (lastIdx >= 0 && sk <= 5)
            ? ((mode == PlayerMode::Ball) ? (is240Step ? "Ball 240Hz" : "Ball fine") : (is240Step ? "Spider 240Hz" : "Spider fine"))
            : ((mode == PlayerMode::Ball) ? "Ball flip" : "Spider flip");
        auto insertFlip = [&](int lead) {
            int s = std::max(node.tick, anchorTick - lead);
            clearWindow(trial, std::max(node.tick, s - 6), s + 20);
            trial.push_back({ s, s + std::max(12, qStep) });
        };
        if (lastIdx >= 0) {
            auto& iv = trial[lastIdx];
            int const fDur = std::max(12, qStep);
            switch (sk) {
                case 0:  iv.startTick -= qStep;     iv.endTick = iv.startTick + fDur; node.lastShiftDelta = -qStep;     break;
                case 1:  iv.startTick += qStep;     iv.endTick = iv.startTick + fDur; node.lastShiftDelta = +qStep;     break;
                case 2:  iv.startTick -= qStep * 2; iv.endTick = iv.startTick + fDur; node.lastShiftDelta = -qStep * 2; break;
                case 3:  iv.startTick += qStep * 2; iv.endTick = iv.startTick + fDur; node.lastShiftDelta = +qStep * 2; break;
                case 4:  iv.startTick -= qStep * 4; iv.endTick = iv.startTick + fDur; node.lastShiftDelta = -qStep * 4; break;
                case 5:  iv.startTick += qStep * 4; iv.endTick = iv.startTick + fDur; node.lastShiftDelta = +qStep * 4; break;
                case 6:  trial.erase(trial.begin() + lastIdx); break;
                case 7:  iv.startTick -= 16; iv.endTick = iv.startTick + 12; node.lastShiftDelta = -16; break;
                case 8:  iv.startTick += 16; iv.endTick = iv.startTick + 12; node.lastShiftDelta = +16; break;
                case 9:  insertFlip(52); break;
                case 10: iv.startTick -= 30; iv.endTick = iv.startTick + 12; node.lastShiftDelta = -30; break;
                case 11: iv.startTick += 30; iv.endTick = iv.startTick + 12; node.lastShiftDelta = +30; break;
                case 12:
                    clearWindow(trial, std::max(node.tick, anchorTick - 156), anchorTick + 8);
                    trial.push_back({ std::max(node.tick, anchorTick - 140), std::max(node.tick, anchorTick - 124) });
                    trial.push_back({ std::max(node.tick, anchorTick - 64),  std::max(node.tick, anchorTick - 48) });
                    break;
                case 13: iv.startTick -= 48; iv.endTick = iv.startTick + 12; node.lastShiftDelta = -48; break;
                default: insertFlip(108); break;
            }
        } else {
            static constexpr int kFlipLeads[] = { 36, 64, 96, 132, 172, 216, 48, 80, 116, 152, 196, 24, 56, 88, 124 };
            insertFlip(kFlipLeads[sk % 15]);
        }
    } else if (isRobotMode && sk <= 17) {
        node.strategyName = (lastIdx >= 0 && sk <= 7) ? (is240Step ? "Robot 240Hz" : "Robot fine") : "Robot boost";
        if (lastIdx >= 0) {
            auto& iv = trial[lastIdx];
            auto addRobotOrbTap = [&](int boostDur, int orbLead) {
                iv.endTick = std::min(iv.endTick, iv.startTick + boostDur);
                int orbStart = std::max(iv.endTick + 12, anchorTick - orbLead);
                int orbEnd = orbStart + 20;
                trial.push_back({ orbStart, orbEnd });
                customTrialEnd = std::min(anchorTick + 48, orbEnd + 16);
                node.strategyName = "Robot orb tap";
            };
            switch (sk) {
                case 0:  applyDeltaToTarget(iv, -qStep, 0); node.lastShiftDelta = -qStep; node.lastShiftTarget = 0; break;
                case 1:  applyDeltaToTarget(iv, +qStep, 0); node.lastShiftDelta = +qStep; node.lastShiftTarget = 0; break;
                case 2:  applyDeltaToTarget(iv, node.lastWasHoldingAtDeath ? -qStep * 2 : +qStep * 2, 1);
                         node.lastShiftDelta = node.lastWasHoldingAtDeath ? -qStep * 2 : +qStep * 2; node.lastShiftTarget = 1; break;
                case 3:  applyDeltaToTarget(iv, node.lastWasHoldingAtDeath ? +qStep * 2 : -qStep * 2, 1);
                         node.lastShiftDelta = node.lastWasHoldingAtDeath ? +qStep * 2 : -qStep * 2; node.lastShiftTarget = 1; break;
                case 4:  applyDeltaToTarget(iv, -qStep * 2, 0); node.lastShiftDelta = -qStep * 2; node.lastShiftTarget = 0; break;
                case 5:  applyDeltaToTarget(iv, +qStep * 2, 0); node.lastShiftDelta = +qStep * 2; node.lastShiftTarget = 0; break;
                case 6:  iv.endTick = iv.startTick + (node.lastWasHoldingAtDeath ? qStep : 140);
                         node.lastShiftDelta = node.lastWasHoldingAtDeath ? -12 : +12; node.lastShiftTarget = 1; break;
                case 7:  iv.endTick = iv.startTick + (node.lastWasHoldingAtDeath ? qStep * 4 : 76);
                         node.lastShiftDelta = node.lastWasHoldingAtDeath ? -8 : +8; node.lastShiftTarget = 1; break;
                case 8:  addRobotOrbTap(52, 96); break;
                case 9:  applyDeltaToTarget(iv, -qStep * 4, 0); node.lastShiftDelta = -qStep * 4; node.lastShiftTarget = 0; break;
                case 10: applyDeltaToTarget(iv, +qStep * 4, 0); node.lastShiftDelta = +qStep * 4; node.lastShiftTarget = 0; break;
                case 11: iv.endTick = iv.startTick + 20; break;
                case 12: addRobotOrbTap(32, 132); break;
                case 13: iv.startTick -= 16; iv.endTick = iv.startTick + 140; node.lastShiftDelta = -16; break;
                case 14: iv.startTick += 16; iv.endTick += 16; node.lastShiftDelta = +16; break;
                case 15: trial.erase(trial.begin() + lastIdx); break;
                case 16: iv.startTick -= 32; iv.endTick = iv.startTick + 136; node.lastShiftDelta = -32; break;
                default: iv.endTick = iv.startTick + 104; break;
            }
        } else {
            static constexpr int kLeadRob[] = { 36, 60, 84, 112, 144, 180, 216, 48, 72, 100, 132, 168, 92, 152, 28, 42, 66, 120 };
            static constexpr int kDurRob[]  = { 136, 136, 72, 136, 20, 136, 72, 4, 104, 136, 64, 136, 48, 48, 2, 10, 36, 136 };
            int idx = sk % 18;
            int start = std::max(node.tick, anchorTick - kLeadRob[idx]);
            clearWindow(trial, std::max(node.tick, start - 10), start);
            trial.push_back({ start, start + kDurRob[idx] });
            if (sk == 12 || sk == 13) {
                int orbStart = std::max(start + kDurRob[idx] + 14, anchorTick - 56);
                trial.push_back({ orbStart, orbStart + 24 });
                customTrialEnd = std::min(anchorTick + 48, orbStart + 40);
                node.strategyName = "Robot orb tap";
            }
        }
    } else if (isCubeMode && lastIdx >= 0 && sk <= 19) {
        node.strategyName = (sk <= 7) ? (is240Step ? "Cube 240Hz" : "Cube fine") : "Cube sweep";
        auto& iv = trial[lastIdx];
        auto addOrbTapAfterJump = [&](int orbLead, int shiftJump = 0) {
            if (shiftJump != 0) {
                iv.startTick = std::max(node.tick, iv.startTick + shiftJump);
            }
            iv.endTick = std::min(iv.endTick, iv.startTick + 18);
            if (iv.endTick < iv.startTick + 12) iv.endTick = iv.startTick + 12;
            int orbStart = std::max(iv.endTick + 14, anchorTick - orbLead);
            int orbEnd = orbStart + 24;
            trial.push_back({ orbStart, orbEnd });
            customTrialEnd = std::min(anchorTick + 48, orbEnd + 16);
            node.strategyName = "Orb tap";
        };
        switch (sk) {
            case 0:  iv.startTick -= qStep;     iv.endTick -= qStep;     node.lastShiftDelta = -qStep;     break;
            case 1:  iv.startTick += qStep;     iv.endTick += qStep;     node.lastShiftDelta = +qStep;     break;
            case 2:  addOrbTapAfterJump(96); break;   // Crisp jump + mid orb click
            case 3:  iv.startTick -= qStep * 2; iv.endTick -= qStep * 2; node.lastShiftDelta = -qStep * 2; break;
            case 4:  iv.startTick += qStep * 2; iv.endTick += qStep * 2; node.lastShiftDelta = +qStep * 2; break;
            case 5:  addOrbTapAfterJump(132); break;  // Crisp jump + early orb click
            case 6:  iv.startTick -= qStep * 3; iv.endTick -= qStep * 3; node.lastShiftDelta = -qStep * 3; break;
            case 7:  iv.startTick += qStep * 3; iv.endTick += qStep * 3; node.lastShiftDelta = +qStep * 3; break;
            case 8:  addOrbTapAfterJump(62); break;   // Crisp jump + late orb click
            case 9:  iv.startTick -= qStep * 4; iv.endTick -= qStep * 4; node.lastShiftDelta = -qStep * 4; break;
            case 10: iv.startTick += qStep * 4; iv.endTick += qStep * 4; node.lastShiftDelta = +qStep * 4; break;
            case 11: { // Double-orb chain after jump!
                iv.endTick = std::min(iv.endTick, iv.startTick + 18);
                if (iv.endTick < iv.startTick + 12) iv.endTick = iv.startTick + 12;
                int orb1 = std::max(iv.endTick + 14, anchorTick - 144);
                int orb2 = std::max(orb1 + 36, anchorTick - 64);
                trial.push_back({ orb1, orb1 + 20 });
                trial.push_back({ orb2, orb2 + 20 });
                customTrialEnd = std::min(anchorTick + 48, orb2 + 36);
                node.strategyName = "Double-orb chain";
                break;
            }
            case 12: iv.startTick -= std::max(14, qStep * 5); iv.endTick -= std::max(14, qStep * 5); node.lastShiftDelta = -std::max(14, qStep * 5); break;
            case 13: iv.startTick += std::max(14, qStep * 5); iv.endTick += std::max(14, qStep * 5); node.lastShiftDelta = +std::max(14, qStep * 5); break;
            case 14: iv.endTick = iv.startTick + qStep;     break; // 1-frame native micro-tap!
            case 15: iv.endTick = iv.startTick + qStep * 2; break; // 2-frame native micro-tap!
            case 16: iv.startTick -= 26; iv.endTick -= 26; node.lastShiftDelta = -26; break;
            case 17: iv.startTick += 26; iv.endTick += 26; node.lastShiftDelta = +26; break;
            case 18:
                if (node.lastWasHoldingAtDeath) trial.erase(trial.begin() + lastIdx);
                else iv.endTick += 72;
                break;
            case 19: { // Immediate tick-0 ledge jump + orb click (for tight edge checkpoints!)
                clearWindow(trial, node.tick, anchorTick + 16);
                int jEnd = node.tick + 18;
                int orbStart = std::max(jEnd + 16, anchorTick - 96);
                trial.push_back({ node.tick, jEnd });
                trial.push_back({ orbStart, orbStart + 24 });
                customTrialEnd = std::min(anchorTick + 48, orbStart + 40);
                node.strategyName = "Ledge+orb tap";
                break;
            }
            default: break;
        }
    } else if (isCubeMode && sk <= 15) {
        node.strategyName = "Jump probe";
        if (sk >= 9 && sk <= 13) {
            // Jump + Orb-Tap pairs when previous attempt walked off without jumping at all!
            node.strategyName = "Jump+orb probe";
            int jStart = node.tick;
            int orbStart = node.tick + 64;
            if (sk == 9) {
                jStart = std::max(node.tick, anchorTick - 148);
                orbStart = std::max(jStart + 34, anchorTick - 64);
            } else if (sk == 10) {
                jStart = std::max(node.tick, anchorTick - 116);
                orbStart = std::max(jStart + 34, anchorTick - 44);
            } else if (sk == 11) {
                jStart = node.tick;
                orbStart = std::max(node.tick + 36, anchorTick - 76);
            } else if (sk == 12) {
                jStart = node.tick + 12;
                orbStart = std::max(jStart + 36, anchorTick - 56);
            } else {
                // sk == 13: Immediate jump + double orb tap!
                jStart = node.tick;
                int orb1 = node.tick + 56;
                int orb2 = node.tick + 120;
                trial.push_back({ jStart, jStart + 18 });
                trial.push_back({ orb1, orb1 + 20 });
                trial.push_back({ orb2, orb2 + 20 });
                customTrialEnd = std::min(anchorTick + 48, orb2 + 36);
            }
            if (sk != 13) {
                trial.push_back({ jStart, jStart + 18 });
                trial.push_back({ orbStart, orbStart + 24 });
                customTrialEnd = std::min(anchorTick + 48, orbStart + 40);
            }
        } else {
            static constexpr int kLeadOffsets[]   = { 28, 48, 68, 88, 110, 134, 160, 188, 220, 0, 0, 0, 0, 0, 76, 146 };
            static constexpr int kDurationsCube[] = { 20, 20, 20, 20,  20,  22,  24,  26,  28, 0, 0, 0, 0, 0, 84, 104 };
            int start = std::max(node.tick, anchorTick - kLeadOffsets[sk]);
            trial.push_back({ start, start + kDurationsCube[sk] });
        }
    } else {
        // Phase B: Multi-Elite Crossover + Guided Evolutionary Mutation
        // Supports BOTH near-death tuning AND delayed-death early-decision windows (e.g. skipped
        // upside-down orb 2–3s before hitting sky ceiling, or early memory fork on custom levels!).
        node.strategyName = "Elite evo";
        int baseWindow = isWaveMode ? 280 : 460;
        if (sk >= 16) baseWindow = isWaveMode ? 440 : 680;
        if (sk >= 22) baseWindow = isWaveMode ? 620 : 900;
        if (node.lastDeathY > 1100.f) {
            // Sky-escape death: fatal missed orb/portal occurred much earlier in the segment!
            baseWindow = std::max(baseWindow, anchorTick - node.tick);
        }
        int windowStart = std::max(node.tick, anchorTick - baseWindow);
        int windowEnd = anchorTick + 24;
        // On long segments (> 1.1s), alternate every 3rd evolution attempt into the earlier
        // upstream decision window so Solver fixes root mistakes instead of only last-0.5s tweaks.
        if (anchorTick - node.tick > 520 && (sk % 3 == 2)) {
            windowStart = node.tick;
            windowEnd = std::max(node.tick + 120, anchorTick - 240);
            node.strategyName = "Early-fork evo";
            allowSurgicalWindow = false;
        }

        // Pick parent from Elite Archive (or single-point crossover between top-2 elites!).
        if (node.elites.size() >= 2) {
            unsigned r = m_rng() % 100;
            if (r < 25) {
                // Single-point crossover combining elite[0] prefix + elite[1] suffix!
                int span = std::max(24, windowEnd - windowStart);
                int cutTick = windowStart + static_cast<int>(m_rng() % static_cast<unsigned>(span));
                std::vector<HoldInterval> child;
                for (auto const& iv : node.elites[0].intervals) {
                    if (iv.endTick <= cutTick) child.push_back(iv);
                    else if (iv.startTick < cutTick) child.push_back({ iv.startTick, cutTick });
                }
                for (auto const& iv : node.elites[1].intervals) {
                    if (iv.startTick >= cutTick) child.push_back(iv);
                    else if (iv.endTick > cutTick) child.push_back({ cutTick, iv.endTick });
                }
                trial = std::move(child);
            } else if (r < 50) {
                trial = node.elites[1].intervals;
            } else if (node.elites.size() >= 3 && r < 62) {
                trial = node.elites[2].intervals;
            }
        }

        int mutations = 1 + static_cast<int>(m_rng() % 3);
        bool const tapLikeMode = isUfoMode || isFlipMode || isSwingMode;

        for (int m = 0; m < mutations; ++m) {
            int op = static_cast<int>(m_rng() % 6);
            if (op == 0 && !trial.empty()) {
                std::vector<size_t> candidates;
                for (size_t i = 0; i < trial.size(); ++i) {
                    if (trial[i].endTick >= windowStart) candidates.push_back(i);
                }
                if (!candidates.empty()) {
                    size_t pick = candidates[m_rng() % candidates.size()];
                    // 40% exact 240Hz frame-perfect micro-jitter (±2..±8 ticks) + 60% broad exploration!
                    bool const fineFpJitter = (m_rng() % 100) < 40;
                    int shift = 0;
                    int deltaDur = 0;
                    if (fineFpJitter) {
                        shift = (static_cast<int>(m_rng() % 9) - 4) * qStep;
                        deltaDur = (static_cast<int>(m_rng() % 7) - 3) * qStep;
                    } else {
                        shift = isWaveMode
                            ? (static_cast<int>(m_rng() % 41) - 20)
                            : (static_cast<int>(m_rng() % 113) - 56);
                        deltaDur = (isWaveMode || tapLikeMode)
                            ? (static_cast<int>(m_rng() % 25) - 12)
                            : (static_cast<int>(m_rng() % 97) - 48);
                    }
                    trial[pick].startTick += shift;
                    trial[pick].endTick += shift + deltaDur;
                    if (trial[pick].endTick < trial[pick].startTick + qStep) {
                        trial[pick].endTick = trial[pick].startTick + qStep;
                    }
                    continue;
                }
            }
            if (op == 1 && !trial.empty()) {
                std::vector<size_t> candidates;
                for (size_t i = 0; i < trial.size(); ++i) {
                    if (trial[i].endTick >= windowStart) candidates.push_back(i);
                }
                if (!candidates.empty()) {
                    size_t pick = candidates[m_rng() % candidates.size()];
                    trial.erase(trial.begin() + static_cast<std::ptrdiff_t>(pick));
                    continue;
                }
            }
            if (op == 2 && !tapLikeMode) {
                int span = std::max(24, windowEnd - windowStart);
                int a = windowStart + static_cast<int>(m_rng() % static_cast<unsigned>(span));
                int len = isWaveMode
                    ? (10 + static_cast<int>(m_rng() % 42))
                    : (24 + static_cast<int>(m_rng() % 120));
                invertWindow(trial, a, std::min(windowEnd, a + len));
                continue;
            }
            if (op == 3 && !trial.empty() && !isWaveMode && !isShipMode) {
                // Split a sustained hold into a crisp tap + release gap + mid-air orb tap!
                std::vector<size_t> candidates;
                for (size_t i = 0; i < trial.size(); ++i) {
                    if (trial[i].endTick >= windowStart && trial[i].endTick - trial[i].startTick >= 24) {
                        candidates.push_back(i);
                    }
                }
                if (!candidates.empty()) {
                    size_t pick = candidates[m_rng() % candidates.size()];
                    int s0 = trial[pick].startTick;
                    int tapEnd = s0 + 18;
                    int gap = 14 + static_cast<int>(m_rng() % 44);
                    trial[pick].endTick = tapEnd;
                    trial.push_back({ tapEnd + gap, tapEnd + gap + 22 });
                    continue;
                }
            }
            int span = std::max(24, windowEnd - windowStart);
            int start = windowStart + static_cast<int>(m_rng() % static_cast<unsigned>(span));
            int dur = isWaveMode
                ? (2 + static_cast<int>(m_rng() % 28))
                : (tapLikeMode
                    ? (4 + static_cast<int>(m_rng() % 16))
                    : (isRobotMode
                        ? (2 + static_cast<int>(m_rng() % 140))
                        : ((m_rng() % 2 == 0)
                            ? (2 + static_cast<int>(m_rng() % 30))
                            : (48 + static_cast<int>(m_rng() % 136)))));
            trial.push_back({ start, start + dur });
        }
    }

    int const finalEnd = (customTrialEnd >= node.tick)
        ? customTrialEnd
        : (anchorTick + 48); // Hand back to Live AI promptly after orb clicks or 0.10s past obstacle.
    finalizeTrial(trial, finalEnd, allowSurgicalWindow);
}

int PracticeSolver::activeCheckpointTick() const noexcept {
    return m_stack.empty() ? 0 : m_stack.back().tick;
}

char const* PracticeSolver::activeStrategyName() const noexcept {
    return m_stack.empty() ? "Explore" : m_stack.back().strategyName;
}

SolverStats PracticeSolver::stats() const noexcept {
    SolverStats s{};
    s.totalAttempts = m_totalAttempts;
    s.checkpointsPlaced = m_checkpointsPlaced;
    s.backtracks = m_backtracks;
    s.activeCheckpoints = static_cast<int>(m_stack.size() > 0 ? m_stack.size() - 1 : 0);
    s.currentCheckpointAttempts = m_stack.empty() ? 0 : m_stack.back().attempts;
    s.bestTickOverall = m_bestTickOverall;
    s.bestXOverall = m_bestXOverall;
    s.usingMutatedTrial = !m_stack.empty()
        && m_stack.back().trialEndTick >= std::max(m_stack.back().tick, m_stack.back().trialStartTick);
    return s;
}

} // namespace autopilot
