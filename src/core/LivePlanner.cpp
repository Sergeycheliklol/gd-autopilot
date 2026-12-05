#include "core/LivePlanner.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace autopilot {

namespace {

constexpr float kSimDt = 1.0f / 60.0f;

inline int segmentStepsForMode(PlayerMode mode, int depth) noexcept {
    // Use finer temporal resolution right in front of the player (depth 0-2)
    // so jump timings, orb clicks, and tight wave turns are crisp.
    if (depth == 0) return 2;
    if (depth == 1) return 2;
    if (depth == 2) return 3;

    switch (mode) {
        case PlayerMode::Wave:
        case PlayerMode::Ship:
        case PlayerMode::Swing:
            return 3;
        case PlayerMode::UFO:
            return 3;
        case PlayerMode::Cube:
        case PlayerMode::Robot:
        case PlayerMode::Ball:
        case PlayerMode::Spider:
            return 4;
    }
    return 4;
}

inline bool isTapSensitiveMode(PlayerMode mode) noexcept {
    return mode == PlayerMode::UFO
        || mode == PlayerMode::Ball
        || mode == PlayerMode::Spider
        || mode == PlayerMode::Swing;
}

} // namespace

void LivePlanner::reset() noexcept {
    m_lastDecision = false;
    m_hasCommittedAction = false;
}

int LivePlanner::stateBucketKey(SimState const& state) noexcept {
    // Discretize state to preserve diverse trajectories in the beam.
    int yBucket = static_cast<int>(std::floor(state.y / 14.f));
    int vyBucket = static_cast<int>(std::floor(state.vy / 110.f));
    int flags = (static_cast<int>(state.mode) & 7)
        | (state.upsideDown ? 8 : 0)
        | (state.holding ? 16 : 0)
        | (state.onGround ? 32 : 0);
    return (yBucket * 73856093) ^ (vyBucket * 19349663) ^ (flags * 83492791);
}

float LivePlanner::evaluateNode(
    BeamNode const& node,
    float horizonSec,
    bool prevCommittedAction,
    bool hasCommittedAction,
    std::span<DeathZone const> deathZones
) noexcept {
    float score = 0.f;

    // 1. Survival is overwhelmingly the primary objective.
    if (node.state.alive) {
        score += 10000.f + node.survivedSec * 2200.f;
    } else {
        // Still reward surviving longer so we maximize reaction time even in tight traps.
        score += node.survivedSec * 1800.f - (horizonSec - node.survivedSec) * 2600.f;
    }

    // 2. Clearance from hazards & lethal walls (capped so open sky doesn't outweigh safety).
    float clampedClearance = std::min(node.minClearance, 75.f);
    score += clampedClearance * 6.5f;

    // 3. Corridor centering for bounded flight modes (Ship, Wave, UFO, Swing).
    if (node.state.hasCeiling && node.state.ceilingY > node.state.floorY + 30.f) {
        float midY = 0.5f * (node.state.floorY + node.state.ceilingY);
        float halfSpan = std::max(0.5f * (node.state.ceilingY - node.state.floorY), 30.f);
        float normDist = std::abs(node.state.y - midY) / halfSpan;
        score -= normDist * 38.f;

        // Also prefer controlled vertical speed in Ship/Swing so the bot flies smoothly.
        if (node.state.mode == PlayerMode::Ship || node.state.mode == PlayerMode::Swing) {
            score -= std::abs(node.state.vy) * 0.045f;
        }
    }

    // 4. Prefer staying grounded / stable in Cube/Robot when there is no danger.
    if ((node.state.mode == PlayerMode::Cube || node.state.mode == PlayerMode::Robot) && node.state.onGround) {
        score += 18.f;
    }

    // 5. Mildly discourage erratic rapid button fluttering when safe.
    score -= static_cast<float>(node.switches) * 3.2f;

    // 6. Plan continuity / hysteresis prevents frame-to-frame oscillation.
    if (hasCommittedAction && node.firstAction == prevCommittedAction && node.state.alive) {
        score += 14.f;
    }

    // 7. Penalize trajectories passing through previously recorded real-engine death zones
    //    with the same input that caused the death.
    if (!deathZones.empty() && !node.path.empty()) {
        for (auto const& dz : deathZones) {
            for (auto const& pt : node.path) {
                float dx = pt.x - dz.x;
                float dy = pt.y - dz.y;
                if (dx * dx + dy * dy < 32.f * 32.f) {
                    float penalty = (node.firstAction == dz.wasHolding) ? 900.f : 180.f;
                    score -= penalty * static_cast<float>(std::min(dz.weight, 5));
                    break;
                }
            }
        }
    }

    return score;
}

PlanResult LivePlanner::plan(
    SimState const& currentState,
    std::span<WorldObject const> nearbyObjects,
    std::span<DeathZone const> deathZones,
    BotConfig const& config
) {
    PlanResult result{};
    if (!currentState.alive) {
        result.holdButton = false;
        result.survivedHorizon = false;
        return result;
    }

    float const horizonSec = std::clamp(config.lookaheadSeconds, 0.4f, 2.2f);
    int const beamWidth = std::clamp(config.beamWidth, 4, 64);

    // Quick optimization: if no interactive objects are anywhere in lookahead range
    // and we're not in a flight mode needing hover control, release safely.
    bool needsHover = currentState.mode == PlayerMode::Ship
        || currentState.mode == PlayerMode::Wave
        || currentState.mode == PlayerMode::UFO
        || currentState.mode == PlayerMode::Swing
        || currentState.isDashing;

    if (nearbyObjects.empty() && !needsHover && currentState.onGround) {
        result.holdButton = false;
        result.survivedHorizon = true;
        result.survivedSeconds = horizonSec;
        result.bestPath.push_back({ currentState.x, currentState.y });
        result.bestPath.push_back({ currentState.x + PhysicsSim::horizontalSpeed(currentState) * horizonSec * (currentState.goingLeft ? -1.f : 1.f), currentState.y });
        m_lastDecision = false;
        m_hasCommittedAction = true;
        return result;
    }

    std::vector<BeamNode> frontier;
    frontier.reserve(static_cast<size_t>(beamWidth) * 2);

    BeamNode root{};
    root.state = currentState;
    root.lastAction = currentState.holding;
    root.path.reserve(24);
    root.path.push_back({ currentState.x, currentState.y });
    frontier.push_back(std::move(root));

    std::vector<BeamNode> deadBest;
    deadBest.reserve(16);

    float elapsed = 0.f;
    int depth = 0;

    while (elapsed < horizonSec && !frontier.empty()) {
        int steps = segmentStepsForMode(frontier.front().state.mode, depth);
        float segDuration = static_cast<float>(steps) * kSimDt;
        if (elapsed + segDuration > horizonSec) {
            steps = std::max(1, static_cast<int>(std::ceil((horizonSec - elapsed) / kSimDt)));
        }

        std::vector<BeamNode> nextFrontier;
        nextFrontier.reserve(frontier.size() * 2);

        for (auto const& parent : frontier) {
            // Branch on candidate actions for this segment.
            // Normally 2 actions: RELEASE (false) and HOLD (true).
            // For tap-sensitive modes (UFO, Ball, Spider, Swing), also consider a brief TAP
            // (hold for 1 step then release) if currently not holding, so the bot can double-tap!
            int const numActions = (isTapSensitiveMode(parent.state.mode) && steps >= 2 && !parent.lastAction) ? 3 : 2;

            for (int actionIdx = 0; actionIdx < numActions; ++actionIdx) {
                bool holdFirst = (actionIdx != 0);
                bool holdRest = (actionIdx == 1); // actionIdx==2 is tap (1 step hold, then release)

                BeamNode child = parent;
                if (depth == 0) {
                    child.firstAction = holdFirst;
                }
                if (holdFirst != child.lastAction) {
                    child.switches++;
                }

                // Slightly larger hazard padding early on for cautious safety margin.
                float pad = (depth < 4) ? 2.0f : 1.0f;

                for (int s = 0; s < steps; ++s) {
                    bool input = (s == 0) ? holdFirst : holdRest;
                    if (s > 0 && input != child.lastAction) {
                        child.switches++;
                    }
                    child.lastAction = input;

                    StepMetrics m = PhysicsSim::step(
                        child.state,
                        input,
                        kSimDt,
                        nearbyObjects,
                        child.activated,
                        pad
                    );

                    if (m.nearestHazardDist < child.minClearance) {
                        child.minClearance = m.nearestHazardDist;
                    }

                    if (!child.state.alive) {
                        child.path.push_back({ child.state.x, child.state.y });
                        break;
                    }
                    child.survivedSec += kSimDt;
                }

                if (child.state.alive) {
                    child.path.push_back({ child.state.x, child.state.y });
                    child.score = evaluateNode(
                        child, horizonSec, m_lastDecision, m_hasCommittedAction, deathZones
                    );
                    nextFrontier.push_back(std::move(child));
                } else {
                    child.score = evaluateNode(
                        child, horizonSec, m_lastDecision, m_hasCommittedAction, deathZones
                    );
                    if (deadBest.size() < 24) {
                        deadBest.push_back(std::move(child));
                    } else {
                        auto worstIt = std::min_element(
                            deadBest.begin(), deadBest.end(),
                            [](BeamNode const& a, BeamNode const& b) { return a.score < b.score; }
                        );
                        if (worstIt != deadBest.end() && child.score > worstIt->score) {
                            *worstIt = std::move(child);
                        }
                    }
                }
            }
        }

        // Prune & deduplicate surviving states to keep top `beamWidth` diverse trajectories.
        std::sort(
            nextFrontier.begin(), nextFrontier.end(),
            [](BeamNode const& a, BeamNode const& b) { return a.score > b.score; }
        );

        std::vector<BeamNode> pruned;
        pruned.reserve(static_cast<size_t>(beamWidth));
        std::unordered_map<int, int> bucketCounts;

        for (auto& candidate : nextFrontier) {
            if (static_cast<int>(pruned.size()) >= beamWidth) break;
            int key = stateBucketKey(candidate.state);
            int& count = bucketCounts[key];
            if (count < 2) {
                ++count;
                pruned.push_back(std::move(candidate));
            }
        }

        // Fill remaining beam slots if dedup was strict.
        if (static_cast<int>(pruned.size()) < beamWidth) {
            for (auto& candidate : nextFrontier) {
                if (static_cast<int>(pruned.size()) >= beamWidth) break;
                if (!candidate.path.empty()) {
                    pruned.push_back(std::move(candidate));
                }
            }
        }

        frontier = std::move(pruned);
        elapsed += static_cast<float>(steps) * kSimDt;
        ++depth;
    }

    // Collect up to 6 rejected lethal paths for optional debug visualization.
    size_t maxRejected = std::min<size_t>(deadBest.size(), 6);
    for (size_t i = 0; i < maxRejected; ++i) {
        result.rejectedPaths.push_back(deadBest[i].path);
    }

    if (!frontier.empty()) {
        auto bestIt = std::max_element(
            frontier.begin(), frontier.end(),
            [](BeamNode const& a, BeamNode const& b) { return a.score < b.score; }
        );
        result.holdButton = bestIt->firstAction;
        result.survivedHorizon = true;
        result.survivedSeconds = bestIt->survivedSec;
        result.minClearance = bestIt->minClearance;
        result.score = bestIt->score;
        result.bestPath = std::move(bestIt->path);
    } else if (!deadBest.empty()) {
        // Every branch died within the horizon — pick the branch that survives the longest!
        auto bestIt = std::max_element(
            deadBest.begin(), deadBest.end(),
            [](BeamNode const& a, BeamNode const& b) { return a.score < b.score; }
        );
        result.holdButton = bestIt->firstAction;
        result.survivedHorizon = false;
        result.survivedSeconds = bestIt->survivedSec;
        result.minClearance = bestIt->minClearance;
        result.score = bestIt->score;
        result.bestPath = std::move(bestIt->path);
    } else {
        result.holdButton = false;
        result.survivedHorizon = false;
    }

    m_lastDecision = result.holdButton;
    m_hasCommittedAction = true;
    return result;
}

} // namespace autopilot
