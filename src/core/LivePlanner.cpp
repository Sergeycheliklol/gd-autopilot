#include "core/LivePlanner.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace autopilot {

namespace {

constexpr float kSimDt = 1.0f / 60.0f;

inline int segmentStepsForMode(PlayerMode mode, int depth) noexcept {
    // High near-term timing resolution (5.2u..10.4u) guarantees tight triple-spike windows (~17u)
    // ALWAYS contain multiple surviving jump branches across the entire lookahead horizon.
    if (depth <= 1) return 1;
    if (depth <= 5) return 2;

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
            return 3;
    }
    return 3;
}

inline bool isGroundedJumpMode(PlayerMode mode) noexcept {
    return mode == PlayerMode::Cube
        || mode == PlayerMode::Robot
        || mode == PlayerMode::Ball
        || mode == PlayerMode::Spider;
}

inline bool isTapCapableMode(PlayerMode mode, bool onGround) noexcept {
    if (mode == PlayerMode::UFO
        || mode == PlayerMode::Ball
        || mode == PlayerMode::Spider
        || mode == PlayerMode::Swing) {
        return true;
    }
    // Allow crisp single-tap jumps on Cube/Robot when grounded so the bot never
    // accidentally pogo-bounces upon landing on short platforms!
    return (mode == PlayerMode::Cube || mode == PlayerMode::Robot) && onGround;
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
        || k == ObjectKind::GravityDashOrb
        || k == ObjectKind::TeleportOrb;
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
    float minX = state.goingLeft ? (state.x - 115.f) : (state.x - 25.f);
    float maxX = state.goingLeft ? (state.x + 25.f) : (state.x + 115.f);
    for (auto const& obj : objects) {
        if (!isOrbKind(obj.kind)) continue;
        if (obj.hitbox.maxX >= minX && obj.hitbox.minX <= maxX) {
            return true;
        }
    }
    return false;
}

int LivePlanner::stateBucketKey(SimState const& state) noexcept {
    int yBucket = static_cast<int>(std::floor(state.y / 11.f));
    int vyBucket = static_cast<int>(std::floor(state.vy / 90.f));
    int flags = (static_cast<int>(state.mode) & 7)
        | (state.upsideDown ? 8 : 0)
        | (state.holding ? 16 : 0)
        | (state.onGround ? 32 : 0)
        | (state.isDashing ? 64 : 0)
        | (state.jumpBuffered ? 128 : 0)
        | (state.goingLeft ? 256 : 0);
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

    // 1. Survival is the #1 invariant.
    if (node.state.alive) {
        score += 20000.f + node.survivedSec * 2500.f;
    } else {
        score += node.survivedSec * 2000.f - (horizonSec - node.survivedSec) * 3800.f;
    }

    // 2. Local hazard margin: ONLY care about clearance within 18 units (~0.6 blocks) of actual hazards!
    //    Never reward jumping 65u into the sky just to maximize distance from harmless ground features.
    float tightMargin = std::min(node.minClearance, 18.f);
    score += tightMargin * 8.0f;
    score -= node.dangerExposure * 65.f;

    // 3. Calm, deliberate play in Cube / Robot / Ball / Spider:
    //    - Penalize unnecessary jumps and held frames so the bot never pogo-spams on flat ground!
    //    - Slightly reward riding safe elevated block platforms (avoids dropping into spike pits!).
    if (isGroundedJumpMode(node.state.mode)) {
        score -= static_cast<float>(node.jumpCount) * 34.f;
        if (node.state.mode != PlayerMode::Robot && !node.state.isDashing) {
            score -= static_cast<float>(node.holdSteps) * 1.4f;
        } else if (node.state.mode == PlayerMode::Robot && !node.state.isDashing) {
            score -= static_cast<float>(node.holdSteps) * 0.45f;
        }
        score += static_cast<float>(std::min(node.elevatedGroundSteps, 45)) * 1.6f;
    }

    // 4. Corridor centering & smooth velocity control for Ship / Wave / UFO / Swing.
    if (node.state.hasCeiling && node.state.ceilingY > node.state.floorY + 30.f) {
        float midY = 0.5f * (node.state.floorY + node.state.ceilingY);
        float halfSpan = std::max(0.5f * (node.state.ceilingY - node.state.floorY), 30.f);
        float normDist = std::abs(node.state.y - midY) / halfSpan;
        score -= normDist * 52.f;

        if (node.state.mode == PlayerMode::Ship || node.state.mode == PlayerMode::Swing) {
            score -= std::abs(node.state.vy) * 0.065f;
        }
    }

    // 5. Mild switch penalty for smooth human-looking inputs.
    score -= static_cast<float>(node.switches) * 2.2f;

    // 6. Small plan continuity bonus prevents oscillation on equal-value frames.
    if (hasCommittedAction && node.firstAction == prevCommittedAction && node.state.alive) {
        score += 4.f;
    }

    // 7. Real-engine DeathZone avoidance (tight 16u radius so clean jumps flying ~22u over a
    //    previously-hit spike tip are NEVER penalized!).
    if (!deathZones.empty() && !node.path.empty()) {
        for (auto const& dz : deathZones) {
            for (auto const& pt : node.path) {
                float dx = pt.x - dz.x;
                float dy = pt.y - dz.y;
                if (dx * dx + dy * dy < 16.f * 16.f) {
                    float penalty = (node.firstAction == dz.wasHolding) ? 260.f : 70.f;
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

    float const horizonSec = std::clamp(config.lookaheadSeconds, 0.6f, 2.4f);
    int const beamWidth = std::clamp(config.beamWidth, 8, 64);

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
    root.path.reserve(32);
    root.actions.reserve(100);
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
            bool allowTap = (steps >= 2) && (isTapCapableMode(parent.state.mode, parent.state.onGround) || orbNear);

            int const numActions = allowTap ? 3 : 2;

            for (int actionIdx = 0; actionIdx < numActions; ++actionIdx) {
                BeamNode child = parent;

                // Tight 0.5u / 0.25u safety margin so triple spikes keep plenty of valid takeoff ticks
                // while dangerExposure steers the chosen jump to the exact center of the window!
                float pad = (depth < 4) ? 0.5f : 0.25f;

                for (int s = 0; s < steps; ++s) {
                    bool input = false;
                    if (actionIdx == 0) {
                        input = false;
                    } else if (actionIdx == 1) {
                        input = true;
                    } else {
                        if (!parent.lastAction) {
                            input = (s == 0); // Crisp single tap
                        } else {
                            input = (s > 0);  // Release 1 step then re-press (mid-air orbs!)
                        }
                    }

                    if (depth == 0 && s == 0) {
                        child.firstAction = input;
                    }
                    if (input != child.lastAction) {
                        child.switches++;
                    }
                    if (input) {
                        child.holdSteps++;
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

                    if (m.jumped) {
                        child.jumpCount++;
                    }
                    if (child.state.onGround && !child.state.upsideDown
                        && child.state.y > child.state.floorY + PhysicsSim::outerHalfSize(child.state) + 12.f) {
                        child.elevatedGroundSteps++;
                    }

                    if (m.nearestHazardDist < child.minClearance) {
                        child.minClearance = m.nearestHazardDist;
                    }
                    if (m.nearestHazardDist < 18.f) {
                        float ratio = 1.f - (m.nearestHazardDist / 18.f);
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
