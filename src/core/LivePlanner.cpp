#include "core/LivePlanner.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace autopilot {

namespace {

constexpr float kSimDt = 1.0f / 60.0f;

inline int segmentStepsForMode(PlayerMode mode, int depth) noexcept {
    // Razor-sharp 1-step (16.7ms) branching immediately ahead of the player
    // so Cube/Orb jump timing and Wave/Ship corrections are crisp.
    if (depth == 0) return 1;
    if (depth == 1) return 2;
    if (depth == 2) return 2;
    if (depth == 3) return 3;

    switch (mode) {
        case PlayerMode::Wave:
        case PlayerMode::Ship:
        case PlayerMode::Swing:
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

inline bool isOrbKind(ObjectKind k) noexcept {
    return k == ObjectKind::YellowOrb
        || k == ObjectKind::PinkOrb
        || k == ObjectKind::RedOrb
        || k == ObjectKind::BlueOrb
        || k == ObjectKind::GreenOrb
        || k == ObjectKind::BlackOrb
        || k == ObjectKind::SpiderOrb
        || k == ObjectKind::DashOrb
        || k == ObjectKind::GravityDashOrb;
}

} // namespace

void LivePlanner::reset() noexcept {
    m_lastDecision = false;
    m_hasCommittedAction = false;
}

bool LivePlanner::hasNearbyOrb(
    SimState const& state,
    std::span<WorldObject const> objects
) noexcept {
    float minX = state.goingLeft ? (state.x - 105.f) : (state.x - 25.f);
    float maxX = state.goingLeft ? (state.x + 25.f) : (state.x + 105.f);
    for (auto const& obj : objects) {
        if (!isOrbKind(obj.kind)) continue;
        if (obj.hitbox.maxX >= minX && obj.hitbox.minX <= maxX) {
            return true;
        }
    }
    return false;
}

int LivePlanner::stateBucketKey(SimState const& state) noexcept {
    int yBucket = static_cast<int>(std::floor(state.y / 12.f));
    int vyBucket = static_cast<int>(std::floor(state.vy / 95.f));
    int flags = (static_cast<int>(state.mode) & 7)
        | (state.upsideDown ? 8 : 0)
        | (state.holding ? 16 : 0)
        | (state.onGround ? 32 : 0)
        | (state.isDashing ? 64 : 0);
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
        score += 12000.f + node.survivedSec * 2400.f;
    } else {
        score += node.survivedSec * 1900.f - (horizonSec - node.survivedSec) * 3200.f;
    }

    // 2. Smooth proximity clearance reward + danger-zone repulsion.
    //    This makes Cubes jump at the optimal sweet-spot over spikes instead of grazing tips,
    //    and keeps Ship/Wave smoothly centered inside corridors.
    float clampedClearance = std::min(node.minClearance, 65.f);
    score += clampedClearance * 9.0f;
    score -= node.dangerExposure * 58.f;

    // 3. Corridor centering & vertical smoothness for bounded flight modes.
    if (node.state.hasCeiling && node.state.ceilingY > node.state.floorY + 30.f) {
        float midY = 0.5f * (node.state.floorY + node.state.ceilingY);
        float halfSpan = std::max(0.5f * (node.state.ceilingY - node.state.floorY), 30.f);
        float normDist = std::abs(node.state.y - midY) / halfSpan;
        score -= normDist * 42.f;

        if (node.state.mode == PlayerMode::Ship || node.state.mode == PlayerMode::Swing) {
            score -= std::abs(node.state.vy) * 0.055f;
        }
    }

    // 4. Tiny tie-breaker for clean grounded travel when completely clear of danger
    //    (small enough that it NEVER delays a needed jump!).
    if ((node.state.mode == PlayerMode::Cube || node.state.mode == PlayerMode::Robot)
        && node.state.onGround && node.dangerExposure < 0.05f) {
        score += 4.f;
    }

    // 5. Mild switch penalty prevents useless rapid jitter when safe.
    score -= static_cast<float>(node.switches) * 1.8f;

    // 6. Small plan continuity hysteresis to avoid frame-to-frame flip-flopping.
    if (hasCommittedAction && node.firstAction == prevCommittedAction && node.state.alive) {
        score += 5.f;
    }

    // 7. Strong avoidance of real-engine DeathZones recorded from prior deaths.
    if (!deathZones.empty() && !node.path.empty()) {
        for (auto const& dz : deathZones) {
            for (auto const& pt : node.path) {
                float dx = pt.x - dz.x;
                float dy = pt.y - dz.y;
                if (dx * dx + dy * dy < 36.f * 36.f) {
                    float penalty = (node.firstAction == dz.wasHolding) ? 1100.f : 220.f;
                    score -= penalty * static_cast<float>(std::min(dz.weight, 6));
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

    float const horizonSec = std::clamp(config.lookaheadSeconds, 0.5f, 2.2f);
    int const beamWidth = std::clamp(config.beamWidth, 6, 64);

    bool needsHover = currentState.mode == PlayerMode::Ship
        || currentState.mode == PlayerMode::Wave
        || currentState.mode == PlayerMode::UFO
        || currentState.mode == PlayerMode::Swing
        || currentState.isDashing;

    if (nearbyObjects.empty() && !needsHover && currentState.onGround) {
        result.holdButton = false;
        result.survivedHorizon = true;
        result.survivedSeconds = horizonSec;
        result.actionSchedule.assign(8, false);
        result.bestPath.push_back({ currentState.x, currentState.y });
        result.bestPath.push_back({
            currentState.x + PhysicsSim::horizontalSpeed(currentState) * horizonSec * (currentState.goingLeft ? -1.f : 1.f),
            currentState.y
        });
        m_lastDecision = false;
        m_hasCommittedAction = true;
        return result;
    }

    std::vector<BeamNode> frontier;
    frontier.reserve(static_cast<size_t>(beamWidth) * 3);

    BeamNode root{};
    root.state = currentState;
    root.lastAction = currentState.holding;
    root.path.reserve(28);
    root.actions.reserve(90);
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
        nextFrontier.reserve(frontier.size() * 3);

        for (auto const& parent : frontier) {
            bool orbNear = hasNearbyOrb(parent.state, nearbyObjects);
            bool allowTap = (steps >= 2) && (isTapSensitiveMode(parent.state.mode) || orbNear);

            // Candidate patterns:
            // 0: RELEASE all steps
            // 1: HOLD all steps
            // 2 (optional): TAP (if not holding -> hold 1 step then release;
            //                    if holding & orb nearby -> release 1 step then press!)
            int const numActions = allowTap ? 3 : 2;

            for (int actionIdx = 0; actionIdx < numActions; ++actionIdx) {
                BeamNode child = parent;

                float pad = (depth < 5) ? 2.2f : 1.2f;

                for (int s = 0; s < steps; ++s) {
                    bool input = false;
                    if (actionIdx == 0) {
                        input = false;
                    } else if (actionIdx == 1) {
                        input = true;
                    } else {
                        if (!parent.lastAction) {
                            input = (s == 0); // Crisp tap
                        } else {
                            input = (s > 0);  // Release then re-press (for mid-air orbs!)
                        }
                    }

                    if (depth == 0 && s == 0) {
                        child.firstAction = input;
                    }
                    if (input != child.lastAction) {
                        child.switches++;
                    }
                    child.lastAction = input;
                    child.actions.push_back(input);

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
                    if (m.nearestHazardDist < 34.f) {
                        float ratio = 1.f - (m.nearestHazardDist / 34.f);
                        child.dangerExposure += ratio * ratio;
                    }

                    if (!child.state.alive) {
                        child.path.push_back({ child.state.x, child.state.y });
                        break;
                    }
                    child.survivedSec += kSimDt;
                }

                child.score = evaluateNode(
                    child, horizonSec, m_lastDecision, m_hasCommittedAction, deathZones
                );

                if (child.state.alive) {
                    child.path.push_back({ child.state.x, child.state.y });
                    nextFrontier.push_back(std::move(child));
                } else {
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
        result.actionSchedule = std::move(bestIt->actions);
        result.bestPath = std::move(bestIt->path);
    } else if (!deadBest.empty()) {
        auto bestIt = std::max_element(
            deadBest.begin(), deadBest.end(),
            [](BeamNode const& a, BeamNode const& b) { return a.score < b.score; }
        );
        result.holdButton = bestIt->firstAction;
        result.survivedHorizon = false;
        result.survivedSeconds = bestIt->survivedSec;
        result.minClearance = bestIt->minClearance;
        result.score = bestIt->score;
        result.actionSchedule = std::move(bestIt->actions);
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
