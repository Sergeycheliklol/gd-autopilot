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

    if (deathProgress > m_bestTickOverall) {
        m_bestTickOverall = deathProgress;
    }
    if (deathX > m_bestXOverall) {
        m_bestXOverall = deathX;
    }

    // Hill-climbing acceptance: only adopt a genome that meaningfully cleared past our best
    // (+24 progress units = 50ms / 15.6u) so micro-jitter on the same spike doesn't reset the sweep!
    if (deathProgress > top.bestTickReached + 24 || top.bestTickReached <= top.tick) {
        top.bestTickReached = std::max(top.bestTickReached, deathProgress);
        top.bestXReached = std::max(top.bestXReached, deathX);
        top.bestGenome = m_currentAttemptIntervals;
        normalizeIntervals(top.bestGenome, top.tick);
        top.stagnantAttempts = 0;
    } else {
        ++top.stagnantAttempts;
    }

    // Fast dead-checkpoint backtracking if stuck or dying immediately after spawn.
    int maxBeforeBacktrack = std::max(4, config.maxAttemptsPerCheckpoint);
    bool diedImmediately = (deathProgress - top.tick < 48) && (top.stagnantAttempts >= 3);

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
            if (config.mode == BotMode::Hybrid) {
                // Hand control straight back to LivePlanner + newly updated LevelMemory on respawn
                // so the AI immediately takes the alternate fork instead of replaying the doomed genome!
                if (parent.bestXReached >= doomedX - 30.f) {
                    parent.bestGenome.clear();
                }
                parent.activeTrial.clear();
                parent.trialEndTick = -1;
            } else {
                buildNextTrial(parent, deathProgress);
            }
        }
        return SolverAction::BacktrackPopCheckpoint;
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

void PracticeSolver::buildNextTrial(CheckpointNode& node, int lastDeathTick) {
    int anchorTick = std::max(node.bestTickReached, lastDeathTick);
    if (anchorTick <= node.tick) {
        anchorTick = node.tick + 120;
    }

    std::vector<HoldInterval> trial = node.bestGenome;
    int k = node.stagnantAttempts;
    bool isWaveMode = (node.lastDeathMode == PlayerMode::Wave);
    bool isFlightMode = (node.lastDeathMode == PlayerMode::Ship
        || node.lastDeathMode == PlayerMode::Swing);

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

    // Find last hold interval near the death window (~0.9s = 432 progress units).
    int lastIdx = -1;
    for (int i = static_cast<int>(trial.size()) - 1; i >= 0; --i) {
        if (trial[i].startTick <= anchorTick && anchorTick - trial[i].endTick <= 432) {
            lastIdx = i;
            break;
        }
    }

    // Gamemode-aware Phase A sweeps (scaled to m_currentProgress: 480 units/sec).
    if (isWaveMode && k <= 10) {
        // High-precision 3x Wave & Mini Wave sweeps (crisp 12..32 unit spam + tight bend pivots).
        auto applyZigZag = [&](int ws, int we, int period, int phase) {
            clearWindow(trial, ws, we);
            int halfP = std::max(4, period / 2);
            for (int t = ws + phase; t < we; t += period) {
                trial.push_back({ t, std::min(we, t + halfP) });
            }
        };
        switch (k) {
            case 0:
                invertWindow(trial, std::max(node.tick, anchorTick - 36), anchorTick + 12);
                break;
            case 1:
                invertWindow(trial, std::max(node.tick, anchorTick - 64), anchorTick + 12);
                break;
            case 2:
                invertWindow(trial, std::max(node.tick, anchorTick - 104), std::max(node.tick, anchorTick - 24));
                break;
            case 3:
                applyZigZag(std::max(node.tick, anchorTick - 140), anchorTick + 8, 20, 0);
                break;
            case 4:
                applyZigZag(std::max(node.tick, anchorTick - 140), anchorTick + 8, 20, 10);
                break;
            case 5:
                applyZigZag(std::max(node.tick, anchorTick - 120), anchorTick + 8, 12, 0);
                break;
            case 6:
                applyZigZag(std::max(node.tick, anchorTick - 180), anchorTick + 8, 32, 0);
                break;
            case 7:
                trial.push_back({ std::max(node.tick, anchorTick - 112), anchorTick + 16 });
                break;
            case 8:
                clearWindow(trial, std::max(node.tick, anchorTick - 112), anchorTick + 16);
                break;
            case 9:
                invertWindow(trial, std::max(node.tick, anchorTick - 156), anchorTick + 12);
                break;
            case 10:
                invertWindow(trial, std::max(node.tick, anchorTick - 216), std::max(node.tick, anchorTick - 56));
                break;
            default:
                break;
        }
    } else if (isFlightMode && k <= 8) {
        switch (k) {
            case 0:
                invertWindow(trial, std::max(node.tick, anchorTick - 96), anchorTick + 16);
                break;
            case 1:
                invertWindow(trial, std::max(node.tick, anchorTick - 168), anchorTick + 16);
                break;
            case 2:
                invertWindow(trial, std::max(node.tick, anchorTick - 240), std::max(node.tick, anchorTick - 64));
                break;
            case 3:
                // Tight straight-fly pulses (28 units = 58ms period) before death
                clearWindow(trial, std::max(node.tick, anchorTick - 196), anchorTick);
                for (int t = std::max(node.tick, anchorTick - 196); t < anchorTick; t += 28) {
                    trial.push_back({ t, t + 14 });
                }
                break;
            case 4:
                // Opposite-phase tight straight-fly pulses
                clearWindow(trial, std::max(node.tick, anchorTick - 196), anchorTick);
                for (int t = std::max(node.tick, anchorTick - 182); t < anchorTick; t += 28) {
                    trial.push_back({ t, t + 14 });
                }
                break;
            case 5:
                // Medium straight-fly pulses (48 units = 100ms period)
                clearWindow(trial, std::max(node.tick, anchorTick - 192), anchorTick);
                for (int t = std::max(node.tick, anchorTick - 192); t < anchorTick; t += 48) {
                    trial.push_back({ t, t + 24 });
                }
                break;
            case 6:
                // Hold full climb before death
                trial.push_back({ std::max(node.tick, anchorTick - 216), anchorTick + 24 });
                break;
            case 7:
                // Full drop before death
                clearWindow(trial, std::max(node.tick, anchorTick - 216), anchorTick + 24);
                break;
            case 8:
                // Early entry correction
                invertWindow(trial, std::max(node.tick, anchorTick - 320), std::max(node.tick, anchorTick - 120));
                break;
            default:
                break;
        }
    } else if (lastIdx >= 0 && k <= 12) {
        // Fine-to-coarse bidirectional timing sweep: ±8, ±16, ±26, ±40, ±56 progress units
        // (±17ms..±117ms) guaranteed to hit even a tight 26-unit triple-spike window!
        auto& iv = trial[lastIdx];
        switch (k) {
            case 0:  iv.startTick -= 8;  iv.endTick -= 8;  break;
            case 1:  iv.startTick += 8;  iv.endTick += 8;  break;
            case 2:  iv.startTick -= 16; iv.endTick -= 16; break;
            case 3:  iv.startTick += 16; iv.endTick += 16; break;
            case 4:  iv.startTick -= 26; iv.endTick -= 26; break;
            case 5:  iv.startTick += 26; iv.endTick += 26; break;
            case 6:  iv.startTick -= 40; iv.endTick -= 40; break;
            case 7:  iv.startTick += 40; iv.endTick += 40; break;
            case 8:  iv.endTick += 64; break; // Extend hold (Robot / Dash orb)
            case 9:  iv.endTick = iv.startTick + 16; break; // Crisp short tap
            case 10: trial.erase(trial.begin() + lastIdx); break; // Suppress jump (fake orb / auto pad)
            case 11: iv.startTick -= 56; iv.endTick -= 56; break;
            case 12: iv.startTick += 56; iv.endTick += 56; break;
            default: break;
        }
    } else if (k <= 12) {
        // No nearby jump in genome: sweep fresh jump lead distances every ~20 units (13u) before death!
        // For Robot, mix short taps (24) and full-boost holds (136 = 0.28s) to clear tall pillars!
        static constexpr int kLeadOffsets[]   = { 32, 52, 72, 92, 114, 138, 164, 192, 224, 62, 102, 150, 208 };
        static constexpr int kDurationsCube[] = { 24, 24, 24, 24,  24,  28,  28,  32,  32, 80,  80,  96,  96 };
        static constexpr int kDurationsRob[]  = { 132, 132, 72, 132, 24, 136, 72, 136, 24, 136, 100, 136, 136 };
        int idx = k % 13;
        int start = std::max(node.tick, anchorTick - kLeadOffsets[idx]);
        int dur = (node.lastDeathMode == PlayerMode::Robot) ? kDurationsRob[idx] : kDurationsCube[idx];
        trial.push_back({ start, start + dur });
    } else {
        // Phase B: Guided evolutionary mutation — progressively widens lookback when stuck
        // on tough transitions / moving boss obstacles so earlier alignment gets corrected too!
        int baseWindow = isWaveMode ? 280 : 480;
        if (k >= 16) {
            baseWindow = isWaveMode ? 440 : 660;
        }
        int windowStart = std::max(node.tick, anchorTick - baseWindow);
        int windowEnd = anchorTick + 24;
        int mutations = 1 + static_cast<int>(m_rng() % 3);

        for (int m = 0; m < mutations; ++m) {
            int op = static_cast<int>(m_rng() % 5);
            if (op == 0 && !trial.empty()) {
                std::vector<size_t> candidates;
                for (size_t i = 0; i < trial.size(); ++i) {
                    if (trial[i].endTick >= windowStart) candidates.push_back(i);
                }
                if (!candidates.empty()) {
                    size_t pick = candidates[m_rng() % candidates.size()];
                    int shift = isWaveMode
                        ? (static_cast<int>(m_rng() % 49) - 24)
                        : (static_cast<int>(m_rng() % 129) - 64);
                    int deltaDur = isWaveMode
                        ? (static_cast<int>(m_rng() % 33) - 16)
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
            if (op == 2) {
                int span = std::max(24, windowEnd - windowStart);
                int a = windowStart + static_cast<int>(m_rng() % static_cast<unsigned>(span));
                int len = isWaveMode
                    ? (10 + static_cast<int>(m_rng() % 42))
                    : (24 + static_cast<int>(m_rng() % 120));
                invertWindow(trial, a, std::min(windowEnd, a + len));
                continue;
            }
            int span = std::max(24, windowEnd - windowStart);
            int start = windowStart + static_cast<int>(m_rng() % static_cast<unsigned>(span));
            int dur = isWaveMode
                ? (8 + static_cast<int>(m_rng() % 32))
                : ((m_rng() % 2 == 0)
                    ? (12 + static_cast<int>(m_rng() % 32))
                    : (48 + static_cast<int>(m_rng() % 140)));
            trial.push_back({ start, start + dur });
        }
    }

    normalizeIntervals(trial, node.tick);
    node.activeTrial = std::move(trial);
    node.trialEndTick = anchorTick + 48; // Hand back to Live AI 0.10s past the cleared obstacle.
}

int PracticeSolver::activeCheckpointTick() const noexcept {
    return m_stack.empty() ? 0 : m_stack.back().tick;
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
