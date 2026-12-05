#include "core/PracticeSolver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace autopilot {

namespace {
constexpr int kTicksPerSecond = 240;
}

PracticeSolver::PracticeSolver()
    : m_rng(0x6D2B79F5u) {
    reset();
}

void PracticeSolver::reset() {
    m_stack.clear();
    m_currentAttemptIntervals.clear();
    m_blacklistedCheckpointX.clear();
    m_deathZones.clear();

    CheckpointNode root{};
    root.tick = 0;
    root.x = 0.f;
    root.y = 15.f;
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

bool PracticeSolver::isHoldingInIntervals(std::vector<HoldInterval> const& intervals, int tick) noexcept {
    for (auto const& iv : intervals) {
        if (tick >= iv.startTick && tick < iv.endTick) return true;
        if (iv.startTick > tick) break;
    }
    return false;
}

std::optional<bool> PracticeSolver::decideInput(int currentTick) const noexcept {
    if (m_stack.empty()) return std::nullopt;
    auto const& top = m_stack.back();
    if (top.trialEndTick >= top.tick && currentTick <= top.trialEndTick) {
        return isHoldingInIntervals(top.activeTrial, currentTick);
    }
    return std::nullopt;
}

void PracticeSolver::observeAppliedInput(int currentTick, bool holding) {
    if (holding && !m_trackingHold) {
        m_trackingHold = true;
        m_currentHoldStart = currentTick;
    } else if (!holding && m_trackingHold) {
        m_trackingHold = false;
        if (currentTick > m_currentHoldStart) {
            m_currentAttemptIntervals.push_back({ m_currentHoldStart, currentTick });
        }
    }
}

void PracticeSolver::finalizeCurrentAttemptIntervals(int endTick) {
    if (m_trackingHold && endTick > m_currentHoldStart) {
        m_currentAttemptIntervals.push_back({ m_currentHoldStart, endTick });
    }
    m_trackingHold = false;
}

bool PracticeSolver::shouldPlaceCheckpoint(
    int currentTick,
    float playerX,
    bool isStable,
    BotConfig const& config
) const noexcept {
    if (m_stack.empty() || !isStable) return false;
    auto const& top = m_stack.back();

    int minIntervalTicks = std::max(60, static_cast<int>(config.checkpointIntervalSec * kTicksPerSecond));
    if (currentTick - top.tick < minIntervalTicks) return false;

    // Require real spatial progress beyond the previous checkpoint.
    if (std::abs(playerX - top.x) < 220.f) return false;

    // Do not drop a checkpoint while still inside an active exploratory trial window.
    if (top.trialEndTick >= top.tick && currentTick <= top.trialEndTick + 20) return false;

    // Avoid placing right on top of a region that previously forced a backtrack.
    for (float badX : m_blacklistedCheckpointX) {
        if (std::abs(playerX - badX) < 150.f) {
            return false;
        }
    }

    // Also avoid placing right beside an active repeated death cluster.
    for (auto const& dz : m_deathZones) {
        if (dz.weight >= 2 && std::abs(playerX - dz.x) < 110.f) {
            return false;
        }
    }

    return true;
}

void PracticeSolver::onCheckpointPlaced(int tick, float playerX, float playerY, bool isHolding) {
    if (tick > m_bestTickOverall) {
        m_bestTickOverall = tick;
    }
    if (playerX > m_bestXOverall) {
        m_bestXOverall = playerX;
    }

    CheckpointNode node{};
    node.tick = tick;
    node.x = playerX;
    node.y = playerY;
    node.initialHolding = isHolding;
    node.isRoot = false;
    node.bestTickReached = tick;
    node.bestXReached = playerX;
    node.trialEndTick = -1;

    m_stack.push_back(std::move(node));
    ++m_checkpointsPlaced;

    // Reset current attempt interval tracking cleanly for the new segment.
    m_currentAttemptIntervals.clear();
    m_trackingHold = isHolding;
    m_currentHoldStart = tick;
}

SolverAction PracticeSolver::onPlayerDeath(
    int deathTick,
    float deathX,
    float deathY,
    BotConfig const& config
) {
    ++m_totalAttempts;
    if (m_stack.empty()) {
        reset();
    }

    bool wasHoldingAtDeath = m_trackingHold;
    finalizeCurrentAttemptIntervals(deathTick);

    // Record/reinforce death zone so LivePlanner also steers away from this trap.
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

    if (deathTick > m_bestTickOverall) {
        m_bestTickOverall = deathTick;
    }
    if (deathX > m_bestXOverall) {
        m_bestXOverall = deathX;
    }

    // Hill-climbing acceptance: if this attempt reached meaningfully farther than any previous
    // attempt from this checkpoint, adopt its input genome as the new parent!
    if (deathTick > top.bestTickReached + 6 || top.bestTickReached <= top.tick) {
        top.bestTickReached = std::max(top.bestTickReached, deathTick);
        top.bestXReached = std::max(top.bestXReached, deathX);
        top.bestGenome = m_currentAttemptIntervals;
        normalizeIntervals(top.bestGenome, top.tick);
        top.stagnantAttempts = 0;
    } else {
        ++top.stagnantAttempts;
    }

    // Check if this checkpoint is doomed and we should backtrack.
    int maxBeforeBacktrack = std::max(4, config.maxAttemptsPerCheckpoint);
    bool diedImmediately = (deathTick - top.tick < 22) && (top.stagnantAttempts >= 4);

    if (!top.isRoot && (top.stagnantAttempts >= maxBeforeBacktrack || diedImmediately)) {
        m_blacklistedCheckpointX.push_back(top.x);
        if (m_blacklistedCheckpointX.size() > 32) {
            m_blacklistedCheckpointX.erase(m_blacklistedCheckpointX.begin());
        }
        m_stack.pop_back();
        ++m_backtracks;

        // Immediately schedule a fresh exploratory trial on the parent checkpoint.
        if (!m_stack.empty()) {
            auto& parent = m_stack.back();
            ++parent.stagnantAttempts;
            buildNextTrial(parent, deathTick);
        }
        return SolverAction::BacktrackPopCheckpoint;
    }

    buildNextTrial(top, deathTick);
    return SolverAction::None;
}

void PracticeSolver::onRespawnAtCheckpoint(int restoredTick) {
    // Keep stack synchronized if the user manually deleted checkpoints.
    while (m_stack.size() > 1 && m_stack.back().tick > restoredTick + 4) {
        m_stack.pop_back();
    }
    beginAttemptFromTop();
}

void PracticeSolver::beginAttemptFromTop() {
    m_currentAttemptIntervals.clear();
    m_trackingHold = false;
    m_currentHoldStart = activeCheckpointTick();
}

void PracticeSolver::buildNextTrial(CheckpointNode& node, int lastDeathTick) {
    int anchorTick = std::max(node.bestTickReached, lastDeathTick);
    if (anchorTick <= node.tick) {
        anchorTick = node.tick + 60;
    }

    std::vector<HoldInterval> trial = node.bestGenome;
    int k = node.stagnantAttempts;

    // Locate the last hold interval that started or ended near the failure point.
    int lastIdx = -1;
    for (int i = static_cast<int>(trial.size()) - 1; i >= 0; --i) {
        if (trial[i].startTick <= anchorTick && anchorTick - trial[i].endTick <= 220) {
            lastIdx = i;
            break;
        }
    }

    // Phase A: Structured deterministic timing sweeps around the death point.
    if (k == 0) {
        // First retry after advancing: slight earlier shift of last click or short tap before death.
        if (lastIdx >= 0) {
            trial[lastIdx].startTick -= 12;
            trial[lastIdx].endTick -= 12;
        } else {
            int t = std::max(node.tick, anchorTick - 36);
            trial.push_back({ t, t + 14 });
        }
    } else if (k >= 1 && k <= 7 && lastIdx >= 0) {
        auto& iv = trial[lastIdx];
        switch (k) {
            case 1: // Earlier by 16 ticks (~67ms)
                iv.startTick -= 16;
                iv.endTick -= 16;
                break;
            case 2: // Later by 16 ticks
                iv.startTick += 16;
                iv.endTick += 16;
                break;
            case 3: // Earlier by 34 ticks (~142ms)
                iv.startTick -= 34;
                iv.endTick -= 34;
                break;
            case 4: // Later by 34 ticks
                iv.startTick += 34;
                iv.endTick += 34;
                break;
            case 5: // Extend hold (Ship / Wave / Robot / Dash orb)
                iv.endTick += 36;
                break;
            case 6: // Crisp tap (UFO / Orb / short Robot jump)
                iv.endTick = iv.startTick + 8;
                break;
            case 7: // Suppress last click (fake orb / auto pad / premature jump)
                trial.erase(trial.begin() + lastIdx);
                break;
            default:
                break;
        }
    } else if (k <= 14) {
        // Insert a fresh jump/hold at systematic lead distances before death.
        static constexpr int kLeadOffsets[] = { 22, 44, 68, 96, 130, 56, 84, 118 };
        static constexpr int kDurations[] = { 12, 42, 12, 54, 16, 80, 24, 64 };
        int idx = (k - 1) % 8;
        int start = std::max(node.tick, anchorTick - kLeadOffsets[idx]);
        trial.push_back({ start, start + kDurations[idx] });
    } else {
        // Phase B: Guided evolutionary mutation inside the last ~1.0s before death.
        int windowStart = std::max(node.tick, anchorTick - 240);
        int windowEnd = anchorTick + 12;
        int mutations = 1 + static_cast<int>(m_rng() % 3);

        for (int m = 0; m < mutations; ++m) {
            int op = static_cast<int>(m_rng() % 4);
            if (op == 0 && !trial.empty()) {
                // Shift & resize an interval inside the window.
                std::vector<size_t> candidates;
                for (size_t i = 0; i < trial.size(); ++i) {
                    if (trial[i].endTick >= windowStart) candidates.push_back(i);
                }
                if (!candidates.empty()) {
                    size_t pick = candidates[m_rng() % candidates.size()];
                    int shift = static_cast<int>(m_rng() % 65) - 32;
                    int deltaDur = static_cast<int>(m_rng() % 49) - 24;
                    trial[pick].startTick += shift;
                    trial[pick].endTick += shift + deltaDur;
                    if (trial[pick].endTick <= trial[pick].startTick + 3) {
                        trial[pick].endTick = trial[pick].startTick + 6;
                    }
                    continue;
                }
            }
            if (op == 1 && !trial.empty()) {
                // Delete a late interval.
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
            // Insert a new pulse (tap or hold) inside the failure window.
            int span = std::max(12, windowEnd - windowStart);
            int start = windowStart + static_cast<int>(m_rng() % static_cast<unsigned>(span));
            int dur = (m_rng() % 2 == 0)
                ? (6 + static_cast<int>(m_rng() % 16))
                : (24 + static_cast<int>(m_rng() % 76));
            trial.push_back({ start, start + dur });
        }
    }

    normalizeIntervals(trial, node.tick);
    node.activeTrial = std::move(trial);
    // Hand back to Live AI cleanly shortly after passing the death tick.
    node.trialEndTick = anchorTick + 42;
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
