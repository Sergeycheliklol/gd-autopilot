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
    root.trialEndTick = -1;
    m_stack.push_back(std::move(root));

    m_trackingHold = false;
    m_currentHoldStart = 0;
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
    for (auto const& iv : intervals) {
        if (tick >= iv.startTick && tick < iv.endTick) return true;
        if (iv.startTick > tick) break;
    }
    return false;
}

std::optional<bool> PracticeSolver::decideInput(int currentProgress) const noexcept {
    if (m_stack.empty()) return std::nullopt;
    auto const& top = m_stack.back();
    if (top.trialEndTick >= top.tick && currentProgress <= top.trialEndTick) {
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

    // Fast 3x Wave sections cover huge ground quickly; lock in safe checkpoints more frequently.
    if (mode == PlayerMode::Wave) {
        baseInterval = std::min(baseInterval, static_cast<int>(0.50f * kProgressPerSecond));
        minDist = 110.f;
    }

    // Smart adaptive micro-checkpoint: if we just pushed past our previous hardest spot
    // (after dying earlier), lock in progress much sooner so we don't lose hard-won gains!
    bool clearedHardSection = (m_totalAttempts > 0) && (playerX > m_bestXOverall + 40.f);
    if (clearedHardSection) {
        baseInterval = std::min(baseInterval, static_cast<int>(0.36f * kProgressPerSecond));
        minDist = 75.f;
    }

    int elapsed = currentProgress - top.tick;
    if (elapsed < baseInterval) return false;
    if (std::abs(playerX - top.x) < minDist) return false;

    // Never place checkpoints mid-hold in grounded/tap modes (prevents cutting Robot/Cube/UFO jumps).
    // Wave has zero vertical inertia, so placing a checkpoint while climbing is safe when stable.
    if (isHolding && mode != PlayerMode::Wave) {
        bool continuousHoldMode = (mode == PlayerMode::Ship);
        if (!continuousHoldMode || elapsed < static_cast<int>(baseInterval * 3.0f)) {
            return false;
        }
    }

    // Do not drop a checkpoint while still inside an active exploratory trial window.
    if (top.trialEndTick >= top.tick && currentProgress <= top.trialEndTick + 24) {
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

void PracticeSolver::onCheckpointPlaced(int progress, float playerX, float playerY, bool isHolding) {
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
    node.bestTickReached = progress;
    node.bestXReached = playerX;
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
    top.lastDeathMode = modeAtDeath;
    top.lastWasHoldingAtDeath = wasHoldingAtDeath;
    top.lastDeathY = deathY;

    if (deathProgress > m_bestTickOverall) {
        m_bestTickOverall = deathProgress;
    }
    if (deathX > m_bestXOverall) {
        m_bestXOverall = deathX;
    }

    std::vector<HoldInterval> normalizedAttempt = m_currentAttemptIntervals;
    normalizeIntervals(normalizedAttempt, top.tick);
    recordElite(top, deathProgress, normalizedAttempt);

    // Directional gradient learning: if our last timing shift improved survival even slightly
    // (+4 ticks = ~8ms), remember the winning direction so we immediately step further along it!
    if (top.lastShiftDelta != 0 && top.prevAttemptDeathTick > top.tick) {
        if (deathProgress > top.prevAttemptDeathTick + 4) {
            top.gradientDir = (top.lastShiftDelta < 0) ? -1 : 1;
        } else {
            top.gradientDir = 0;
            top.gradientStep = 0;
        }
    }

    bool const wasLiveAttempt = (top.trialEndTick < top.tick);
    bool const firstOrProgress = (deathProgress > top.bestTickReached + 12 || top.bestTickReached <= top.tick);
    if (firstOrProgress) {
        int const prevBest = top.bestTickReached;
        top.bestTickReached = std::max(top.bestTickReached, deathProgress);
        top.bestXReached = std::max(top.bestXReached, deathX);
        top.bestGenome = std::move(normalizedAttempt);
        top.stagnantAttempts = 0;
        // Grant fresh Live AI recovery when Live AI itself advanced or Solver broke cleanly
        // past the obstacle (>= 0.20s further), without interrupting Solver mid-sequence!
        if (wasLiveAttempt || (prevBest > top.tick && deathProgress >= prevBest + 96)) {
            top.liveRecoveryUsed = 0;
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
    bool diedImmediately = (deathProgress - top.tick < 36) && (top.stagnantAttempts >= 2);

    if (!top.isRoot && (top.stagnantAttempts >= maxBeforeBacktrack || diedImmediately)) {
        m_blacklistedCheckpointX.push_back(top.x);
        if (m_blacklistedCheckpointX.size() > 32) {
            m_blacklistedCheckpointX.erase(m_blacklistedCheckpointX.begin());
        }

        // Capture full doomed-corridor breadcrumbs from parent fork -> doomed checkpoint -> death
        // so LevelMemory can backpropagate the dead-end all the way back to the fork!
        m_lastBacktrackInfo.doomedX = top.x;
        m_lastBacktrackInfo.doomedY = top.y;
        m_lastBacktrackInfo.forkX = (m_stack.size() >= 2) ? m_stack[m_stack.size() - 2].x : 0.f;
        m_lastBacktrackInfo.doomedPath = top.entryBreadcrumbs;
        m_lastBacktrackInfo.doomedPath.push_back({ top.x, top.y });
        if (deathX > top.x + 20.f) {
            m_lastBacktrackInfo.doomedPath.push_back({ deathX, deathY });
        }

        float const doomedX = top.x;
        m_stack.pop_back();
        ++m_backtracks;

        if (!m_stack.empty()) {
            auto& parent = m_stack.back();
            ++parent.stagnantAttempts;
            parent.lastDeathMode = modeAtDeath;
            parent.gradientDir = 0;
            parent.gradientStep = 0;
            parent.lastShiftDelta = 0;
            if (config.mode == BotMode::Hybrid) {
                // Hand control straight back to LivePlanner + newly updated LevelMemory on respawn
                // so the AI immediately takes the alternate fork instead of replaying the doomed genome!
                if (parent.bestXReached >= doomedX - 30.f) {
                    parent.bestGenome.clear();
                    parent.elites.clear();
                }
                parent.liveRecoveryUsed = 0;
                parent.activeTrial.clear();
                parent.trialEndTick = -1;
                parent.strategyName = "AI fork retry";
            } else {
                buildNextTrial(parent, deathProgress);
            }
        }
        return SolverAction::BacktrackPopCheckpoint;
    }

    // Smart Hybrid Handoff:
    // Let Live AI self-correct first (up to 2 retries armed with the new DeathZone + LevelMemory
    // / trap-orb memory) before engaging PracticeSolver, AND periodically give Live AI a fresh
    // global retry once DeathZone pressure escalates!
    bool const allowLiveRetry = (config.mode == BotMode::Hybrid)
        && (deathProgress - top.tick >= 48)
        && (top.liveRecoveryUsed < 2
            || (top.stagnantAttempts >= 6 && (top.stagnantAttempts % 5 == 1)));

    if (allowLiveRetry) {
        if (top.liveRecoveryUsed < 2) {
            ++top.liveRecoveryUsed;
        }
        top.lastShiftDelta = 0;
        top.activeTrial.clear();
        top.trialEndTick = -1;
        top.strategyName = "AI self-correct";
        return SolverAction::None;
    }

    buildNextTrial(top, deathProgress);
    return SolverAction::None;
}

void PracticeSolver::onRespawnAtCheckpoint(int restoredProgress) {
    while (m_stack.size() > 1 && m_stack.back().tick > restoredProgress + 8) {
        m_stack.pop_back();
    }
    beginAttemptFromTop();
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
        if (genomeDistance(e.intervals, genome) < 24) {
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

    if (node.elites.size() < 3) {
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

void PracticeSolver::buildNextTrial(CheckpointNode& node, int lastDeathTick) {
    int anchorTick = std::max(node.bestTickReached, lastDeathTick);
    if (anchorTick <= node.tick) {
        anchorTick = node.tick + 120;
    }

    std::vector<HoldInterval> trial = node.bestGenome;
    int k = node.stagnantAttempts;
    PlayerMode const mode = node.lastDeathMode;
    bool const isWaveMode = (mode == PlayerMode::Wave);
    bool const isShipMode = (mode == PlayerMode::Ship);
    bool const isSwingMode = (mode == PlayerMode::Swing);
    bool const isUfoMode = (mode == PlayerMode::UFO);
    bool const isFlipMode = (mode == PlayerMode::Ball || mode == PlayerMode::Spider);
    bool const isRobotMode = (mode == PlayerMode::Robot);
    node.lastShiftDelta = 0;
    int customTrialEnd = -1;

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

    // Find last hold interval near the death window (~0.95s = 456 progress units).
    int lastIdx = -1;
    for (int i = static_cast<int>(trial.size()) - 1; i >= 0; --i) {
        if (trial[i].startTick <= anchorTick && anchorTick - trial[i].endTick <= 456) {
            lastIdx = i;
            break;
        }
    }

    // Phase 0: Directional Gradient Follow — if our previous timing shift moved us further past
    // the obstacle, step aggressively in that exact direction before trying opposite shifts!
    if (node.gradientDir != 0 && lastIdx >= 0 && std::abs(node.gradientStep) < 72
        && !isWaveMode && !isShipMode) {
        int step = node.gradientDir * 10;
        node.gradientStep += step;
        trial[lastIdx].startTick += node.gradientStep;
        trial[lastIdx].endTick += node.gradientStep;
        node.lastShiftDelta = step;
        node.strategyName = "Gradient tune";
        normalizeIntervals(trial, node.tick);
        node.activeTrial = std::move(trial);
        node.trialEndTick = anchorTick + 48;
        return;
    }

    // Offset k relative to when Solver actually started so Phase A covers all cases cleanly!
    int const sk = std::max(0, k - node.liveRecoveryUsed);

    // Gamemode-aware Phase A sweeps (scaled to m_currentProgress: 480 units/sec).
    if (isWaveMode && sk <= 11) {
        node.strategyName = "Wave sweep";
        auto applyZigZag = [&](int ws, int we, int period, int phase) {
            clearWindow(trial, ws, we);
            int halfP = std::max(4, period / 2);
            for (int t = ws + phase; t < we; t += period) {
                trial.push_back({ t, std::min(we, t + halfP) });
            }
        };
        switch (sk) {
            case 0:
                invertWindow(trial, std::max(node.tick, anchorTick - 28), anchorTick + 8);
                break;
            case 1:
                invertWindow(trial, std::max(node.tick, anchorTick - 56), anchorTick + 10);
                break;
            case 2:
                invertWindow(trial, std::max(node.tick, anchorTick - 96), std::max(node.tick, anchorTick - 20));
                break;
            case 3:
                applyZigZag(std::max(node.tick, anchorTick - 136), anchorTick + 8, 16, 0);
                break;
            case 4:
                applyZigZag(std::max(node.tick, anchorTick - 136), anchorTick + 8, 16, 8);
                break;
            case 5:
                applyZigZag(std::max(node.tick, anchorTick - 120), anchorTick + 8, 12, 0);
                break;
            case 6:
                applyZigZag(std::max(node.tick, anchorTick - 168), anchorTick + 8, 24, 0);
                break;
            case 7:
                trial.push_back({ std::max(node.tick, anchorTick - 108), anchorTick + 14 });
                break;
            case 8:
                clearWindow(trial, std::max(node.tick, anchorTick - 108), anchorTick + 14);
                break;
            case 9:
                invertWindow(trial, std::max(node.tick, anchorTick - 156), anchorTick + 10);
                break;
            case 10:
                invertWindow(trial, std::max(node.tick, anchorTick - 220), std::max(node.tick, anchorTick - 56));
                break;
            case 11:
                applyZigZag(std::max(node.tick, anchorTick - 200), anchorTick + 8, 32, 0);
                break;
            default:
                break;
        }
    } else if ((isShipMode || isSwingMode) && sk <= 9) {
        node.strategyName = isSwingMode ? "Swing sweep" : "Ship sweep";
        if (isSwingMode && sk >= 3 && sk <= 6) {
            // Crisp Swing flip pulses (single flip or double flip before death).
            int lead = (sk == 3) ? 44 : ((sk == 4) ? 88 : ((sk == 5) ? 136 : 168));
            int s = std::max(node.tick, anchorTick - lead);
            clearWindow(trial, s, anchorTick + 12);
            trial.push_back({ s, s + 14 });
            if (sk == 6) {
                int s2 = std::min(anchorTick - 20, s + 76);
                if (s2 > s + 24) trial.push_back({ s2, s2 + 14 });
            }
        } else {
            switch (sk) {
                case 0:
                    invertWindow(trial, std::max(node.tick, anchorTick - 76), anchorTick + 14);
                    break;
                case 1:
                    invertWindow(trial, std::max(node.tick, anchorTick - 148), anchorTick + 14);
                    break;
                case 2:
                    invertWindow(trial, std::max(node.tick, anchorTick - 228), std::max(node.tick, anchorTick - 56));
                    break;
                case 3:
                    clearWindow(trial, std::max(node.tick, anchorTick - 192), anchorTick);
                    for (int t = std::max(node.tick, anchorTick - 192); t < anchorTick; t += 24) {
                        trial.push_back({ t, t + 12 });
                    }
                    break;
                case 4:
                    clearWindow(trial, std::max(node.tick, anchorTick - 192), anchorTick);
                    for (int t = std::max(node.tick, anchorTick - 180); t < anchorTick; t += 24) {
                        trial.push_back({ t, t + 12 });
                    }
                    break;
                case 5:
                    clearWindow(trial, std::max(node.tick, anchorTick - 192), anchorTick);
                    for (int t = std::max(node.tick, anchorTick - 192); t < anchorTick; t += 40) {
                        trial.push_back({ t, t + 20 });
                    }
                    break;
                case 6:
                    trial.push_back({ std::max(node.tick, anchorTick - 216), anchorTick + 20 });
                    break;
                case 7:
                    clearWindow(trial, std::max(node.tick, anchorTick - 216), anchorTick + 20);
                    break;
                case 8:
                    invertWindow(trial, std::max(node.tick, anchorTick - 310), std::max(node.tick, anchorTick - 110));
                    break;
                case 9:
                    invertWindow(trial, std::max(node.tick, anchorTick - 400), std::max(node.tick, anchorTick - 180));
                    break;
                default:
                    break;
            }
        }
    } else if (isUfoMode && sk <= 10) {
        node.strategyName = "UFO tap sweep";
        auto shiftLast = [&](int d) {
            if (lastIdx >= 0) {
                trial[lastIdx].startTick += d;
                trial[lastIdx].endTick = trial[lastIdx].startTick + 14;
                node.lastShiftDelta = d;
            }
        };
        auto insertTap = [&](int lead) {
            int s = std::max(node.tick, anchorTick - lead);
            clearWindow(trial, std::max(node.tick, s - 8), s + 22);
            trial.push_back({ s, s + 14 });
        };
        if (node.lastWasHoldingAtDeath && sk == 0 && lastIdx >= 0) {
            // Bonked ceiling while tapping: suppress last tap first!
            trial.erase(trial.begin() + lastIdx);
        } else {
            switch (sk) {
                case 0: insertTap(48); break;
                case 1: insertTap(88); break;
                case 2: if (lastIdx >= 0) shiftLast(-12); else insertTap(128); break;
                case 3: if (lastIdx >= 0) shiftLast(+12); else insertTap(168); break;
                case 4: // Rapid 3x UFO double-tap climb!
                    clearWindow(trial, std::max(node.tick, anchorTick - 132), anchorTick + 8);
                    trial.push_back({ std::max(node.tick, anchorTick - 112), std::max(node.tick, anchorTick - 98) });
                    trial.push_back({ std::max(node.tick, anchorTick - 68),  std::max(node.tick, anchorTick - 54) });
                    break;
                case 5: // Earlier 3x UFO double-tap!
                    clearWindow(trial, std::max(node.tick, anchorTick - 180), std::max(node.tick, anchorTick - 40));
                    trial.push_back({ std::max(node.tick, anchorTick - 160), std::max(node.tick, anchorTick - 146) });
                    trial.push_back({ std::max(node.tick, anchorTick - 108), std::max(node.tick, anchorTick - 94) });
                    break;
                case 6: if (lastIdx >= 0) trial.erase(trial.begin() + lastIdx); else insertTap(32); break;
                case 7: if (lastIdx >= 0) shiftLast(-26); else insertTap(68); break;
                case 8: if (lastIdx >= 0) shiftLast(+26); else insertTap(108); break;
                case 9: insertTap(152); break;
                case 10: if (lastIdx >= 0) shiftLast(-42); else insertTap(200); break;
                default: break;
            }
        }
    } else if (isFlipMode && sk <= 10) {
        node.strategyName = (mode == PlayerMode::Ball) ? "Ball flip" : "Spider flip";
        auto insertFlip = [&](int lead) {
            int s = std::max(node.tick, anchorTick - lead);
            clearWindow(trial, std::max(node.tick, s - 8), s + 24);
            trial.push_back({ s, s + 16 });
        };
        if (lastIdx >= 0) {
            auto& iv = trial[lastIdx];
            switch (sk) {
                case 0: iv.startTick -= 8;  iv.endTick = iv.startTick + 16; node.lastShiftDelta = -8;  break;
                case 1: iv.startTick += 8;  iv.endTick = iv.startTick + 16; node.lastShiftDelta = +8;  break;
                case 2: iv.startTick -= 18; iv.endTick = iv.startTick + 16; node.lastShiftDelta = -18; break;
                case 3: iv.startTick += 18; iv.endTick = iv.startTick + 16; node.lastShiftDelta = +18; break;
                case 4: trial.erase(trial.begin() + lastIdx); break; // Suppress premature flip
                case 5: insertFlip(52); break;
                case 6: iv.startTick -= 32; iv.endTick = iv.startTick + 16; node.lastShiftDelta = -32; break;
                case 7: iv.startTick += 32; iv.endTick = iv.startTick + 16; node.lastShiftDelta = +32; break;
                case 8: // Double-flip recovery
                    clearWindow(trial, std::max(node.tick, anchorTick - 156), anchorTick + 8);
                    trial.push_back({ std::max(node.tick, anchorTick - 140), std::max(node.tick, anchorTick - 124) });
                    trial.push_back({ std::max(node.tick, anchorTick - 64),  std::max(node.tick, anchorTick - 48) });
                    break;
                case 9: iv.startTick -= 48; iv.endTick = iv.startTick + 16; node.lastShiftDelta = -48; break;
                case 10: insertFlip(108); break;
                default: break;
            }
        } else {
            static constexpr int kFlipLeads[] = { 36, 64, 96, 132, 172, 216, 48, 80, 116, 152, 196 };
            insertFlip(kFlipLeads[sk % 11]);
        }
    } else if (isRobotMode && sk <= 13) {
        node.strategyName = "Robot boost";
        if (lastIdx >= 0) {
            auto& iv = trial[lastIdx];
            auto addRobotOrbTap = [&](int boostDur, int orbLead) {
                iv.endTick = std::min(iv.endTick, iv.startTick + boostDur);
                int orbStart = std::max(iv.endTick + 14, anchorTick - orbLead);
                int orbEnd = orbStart + 24;
                trial.push_back({ orbStart, orbEnd });
                customTrialEnd = std::min(anchorTick + 48, orbEnd + 16);
                node.strategyName = "Robot orb tap";
            };
            // Diagnose whether we over-boosted (holding at death) vs under-boosted!
            if (sk == 0) {
                iv.endTick = iv.startTick + (node.lastWasHoldingAtDeath ? 20 : 140);
            } else if (sk == 1) {
                iv.endTick = iv.startTick + (node.lastWasHoldingAtDeath ? 64 : 84);
            } else {
                switch (sk) {
                    case 2:  iv.startTick -= 10; iv.endTick -= 10; node.lastShiftDelta = -10; break;
                    case 3:  iv.startTick += 10; iv.endTick += 10; node.lastShiftDelta = +10; break;
                    case 4:  iv.startTick -= 16; iv.endTick = iv.startTick + 140; node.lastShiftDelta = -16; break;
                    case 5:  iv.startTick -= 12; iv.endTick = iv.startTick + 20;  node.lastShiftDelta = -12; break;
                    case 6:  addRobotOrbTap(56, 96); break;
                    case 7:  addRobotOrbTap(36, 132); break;
                    case 8:  iv.startTick -= 24; iv.endTick -= 24; node.lastShiftDelta = -24; break;
                    case 9:  iv.startTick += 24; iv.endTick += 24; node.lastShiftDelta = +24; break;
                    case 10: trial.erase(trial.begin() + lastIdx); break;
                    case 11: iv.startTick -= 40; iv.endTick = iv.startTick + 136; node.lastShiftDelta = -40; break;
                    case 12: iv.startTick += 40; iv.endTick = iv.startTick + 72;  node.lastShiftDelta = +40; break;
                    case 13: iv.endTick = iv.startTick + 104; break;
                    default: break;
                }
            }
        } else {
            static constexpr int kLeadRob[] = { 36, 60, 84, 112, 144, 180, 216, 48, 72, 100, 132, 168, 92, 152 };
            static constexpr int kDurRob[]  = { 136, 136, 72, 136, 20, 136, 72, 20, 104, 136, 64, 136, 48, 48 };
            int idx = sk % 14;
            int start = std::max(node.tick, anchorTick - kLeadRob[idx]);
            // Ensure a clean >= 8 tick release gap before a new Robot jump so it never merges
            // with an earlier boost hold into an un-jumping continuous hold!
            clearWindow(trial, std::max(node.tick, start - 10), start);
            trial.push_back({ start, start + kDurRob[idx] });
            if (sk >= 12) {
                int orbStart = std::max(start + kDurRob[idx] + 14, anchorTick - 56);
                trial.push_back({ orbStart, orbStart + 24 });
                customTrialEnd = std::min(anchorTick + 48, orbStart + 40);
                node.strategyName = "Robot orb tap";
            }
        }
    } else if (lastIdx >= 0 && sk <= 15) {
        node.strategyName = "Cube sweep";
        // Fine-to-coarse timing sweep INTERLEAVED with dedicated Orb-Tap / Double-Orb Chain
        // insertions (essential for Deadlocked 3% jump -> YellowOrb -> BlueOrb chains!).
        auto& iv = trial[lastIdx];
        auto addOrbTapAfterJump = [&](int orbLead, int shiftJump = 0) {
            if (shiftJump != 0) {
                iv.startTick = std::max(node.tick, iv.startTick + shiftJump);
            }
            // Cap initial jump hold to a crisp 18-tick tap so holding releases cleanly in mid-air
            // BEFORE the orb click (in GD, holding continuously from a ground jump NEVER clicks orbs!).
            iv.endTick = std::min(iv.endTick, iv.startTick + 18);
            if (iv.endTick < iv.startTick + 12) iv.endTick = iv.startTick + 12;
            int orbStart = std::max(iv.endTick + 14, anchorTick - orbLead);
            int orbEnd = orbStart + 24;
            trial.push_back({ orbStart, orbEnd });
            // Hand back to Live AI shortly after the orb click so it seamlessly hits subsequent orbs!
            customTrialEnd = std::min(anchorTick + 48, orbEnd + 16);
            node.strategyName = "Orb tap";
        };
        if (node.lastWasHoldingAtDeath && sk == 2) {
            trial.erase(trial.begin() + lastIdx); // Prioritize suppressing fake-orb / ceiling hold!
        } else {
            switch (sk) {
                case 0:  iv.startTick -= 6;  iv.endTick -= 6;  node.lastShiftDelta = -6;  break;
                case 1:  iv.startTick += 6;  iv.endTick += 6;  node.lastShiftDelta = +6;  break;
                case 2:  addOrbTapAfterJump(96); break;   // Crisp jump + mid orb click
                case 3:  addOrbTapAfterJump(132); break;  // Crisp jump + early orb click
                case 4:  addOrbTapAfterJump(62); break;   // Crisp jump + late orb click
                case 5:  iv.startTick -= 16; iv.endTick -= 16; node.lastShiftDelta = -16; break;
                case 6:  iv.startTick += 16; iv.endTick += 16; node.lastShiftDelta = +16; break;
                case 7:  addOrbTapAfterJump(168); break;  // Crisp jump + very early orb click
                case 8: { // Double-orb chain after jump!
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
                case 9:  iv.startTick -= 30; iv.endTick -= 30; node.lastShiftDelta = -30; break;
                case 10: iv.startTick += 30; iv.endTick += 30; node.lastShiftDelta = +30; break;
                case 11: iv.endTick += 72; break; // Extend hold (Dash orb / continuous jump)
                case 12: iv.endTick = iv.startTick + 16; break; // Crisp short tap
                case 13: trial.erase(trial.begin() + lastIdx); break; // Suppress jump (fake orb / auto pad)
                case 14: addOrbTapAfterJump(104, -16); break; // Earlier jump + orb click!
                case 15: { // Immediate tick-0 ledge jump + orb click (for tight edge checkpoints!)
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
        }
    } else if (sk <= 15) {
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
        }

        // Pick parent from Elite Archive (or single-point crossover between top-2 elites!).
        if (node.elites.size() >= 2) {
            unsigned r = m_rng() % 100;
            if (r < 25) {
                // Single-point crossover combining elite[0] prefix + elite[1] suffix!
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
                    int shift = isWaveMode
                        ? (static_cast<int>(m_rng() % 41) - 20)
                        : (static_cast<int>(m_rng() % 113) - 56);
                    int deltaDur = (isWaveMode || tapLikeMode)
                        ? (static_cast<int>(m_rng() % 25) - 12)
                        : (static_cast<int>(m_rng() % 97) - 48);
                    trial[pick].startTick += shift;
                    trial[pick].endTick += shift + deltaDur;
                    if (trial[pick].endTick <= trial[pick].startTick + 6) {
                        trial[pick].endTick = trial[pick].startTick + (isWaveMode ? 10 : 14);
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
                ? (8 + static_cast<int>(m_rng() % 30))
                : (tapLikeMode
                    ? (12 + static_cast<int>(m_rng() % 12))
                    : (isRobotMode
                        ? (18 + static_cast<int>(m_rng() % 126))
                        : ((m_rng() % 2 == 0)
                            ? (12 + static_cast<int>(m_rng() % 30))
                            : (48 + static_cast<int>(m_rng() % 136)))));
            trial.push_back({ start, start + dur });
        }
    }

    normalizeIntervals(trial, node.tick);
    node.activeTrial = std::move(trial);
    node.trialEndTick = (customTrialEnd >= node.tick)
        ? customTrialEnd
        : (anchorTick + 48); // Hand back to Live AI promptly after orb clicks or 0.10s past obstacle.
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
    s.usingMutatedTrial = !m_stack.empty() && m_stack.back().trialEndTick >= m_stack.back().tick;
    return s;
}

} // namespace autopilot
