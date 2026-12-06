#include "core/LivePlanner.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace autopilot {

namespace {

constexpr float kSimDt = 1.0f / 60.0f;
constexpr float kWaveSimDt = 1.0f / 120.0f;

inline int segmentStepsForMode(PlayerMode /*mode*/, int depth, bool waveHighRate) noexcept {
    if (waveHighRate) {
        // 120Hz Wave planning (8.33ms/step = 3.9u at 3x normal, 7.8u at 3x mini):
        // ultra-crisp near-term pivots + tight 2-step & 3-step zig-zag corridor tracking.
        if (depth <= 3) return 1;
        if (depth <= 9) return 2;
        return 3;
    }

    // High near-term timing resolution (5.2u..10.4u) guarantees tight triple-spike windows (~17u)
    // ALWAYS contain multiple surviving jump branches across the entire lookahead horizon.
    if (depth <= 1) return 1;
    if (depth <= 5) return 2;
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

int LivePlanner::stateBucketKey(BeamNode const& node) noexcept {
    SimState const& state = node.state;
    bool const isWave = (state.mode == PlayerMode::Wave);
    bool const isShip = (state.mode == PlayerMode::Ship);
    bool const isRobot = (state.mode == PlayerMode::Robot);
    float const yStep = isWave ? 6.f : (isShip ? 12.f : (isRobot ? 14.f : 11.f));
    int yBucket = static_cast<int>(std::floor(state.y / yStep));
    // Use std::round for vy so vy == 0 sits centered in bucket 0 (prevents vy=-1 from trapping
    // accelerating Ship dives inside the same bucket as level flight!).
    int vyBucket = isWave
        ? (state.holding ? 1 : 0)
        : static_cast<int>(std::round(state.vy / (isShip ? 38.f : (isRobot ? 120.f : 90.f))));
    int flags = (static_cast<int>(state.mode) & 7)
        | (state.upsideDown ? 8 : 0)
        | (state.mini ? 16 : 0)
        | (state.onGround ? 32 : 0)
        | (state.isDashing ? 64 : 0)
        | (state.goingLeft ? 128 : 0);
    if (isRobot) {
        flags |= (state.robotBoosting ? 256 : 0)
            | ((state.onGround && state.holding) ? 512 : 0);
    } else if (!isShip) {
        flags |= (state.holding ? 256 : 0)
            | (state.jumpBuffered ? 512 : 0);
    }
    int key = (yBucket * 73856093) ^ (vyBucket * 19349663) ^ (flags * 83492791);
    if (node.hasDual) {
        int dualYBucket = static_cast<int>(std::floor(node.dualState.y / (isWave ? 8.f : 14.f)));
        uint32_t dualHash = static_cast<uint32_t>(dualYBucket) * 2654435761u;
        key ^= static_cast<int>(dualHash) ^ (node.dualState.upsideDown ? 0x5A5A : 0);
    }
    return key;
}

float LivePlanner::evaluateNode(
    BeamNode const& node,
    float horizonSec,
    bool prevCommittedAction,
    bool hasCommittedAction,
    std::span<DeathZone const> deathZones
) noexcept {
    float score = 0.f;
    bool const isWave = (node.state.mode == PlayerMode::Wave)
        || (node.hasDual && node.dualState.mode == PlayerMode::Wave);
    bool const isShip = !isWave && (node.state.mode == PlayerMode::Ship
        || (node.hasDual && node.dualState.mode == PlayerMode::Ship));

    // 1. Survival is the #1 invariant.
    if (node.state.alive) {
        score += 20000.f + node.survivedSec * 2500.f;
    } else {
        score += node.survivedSec * 2000.f - (horizonSec - node.survivedSec) * 3800.f;
    }

    // 2. Local hazard margin: center tightly between real slopes/walls/hazards.
    //    Wave & Ship strongly reward staying centered inside real corridors!
    float const marginCap = isWave ? 22.f : (isShip ? 24.f : 18.f);
    float const marginWeight = isWave ? 12.0f : (isShip ? 11.0f : 8.0f);
    float const dangerWeight = isWave ? 95.0f : (isShip ? 90.0f : 65.0f);
    float tightMargin = std::min(node.minClearance, marginCap);
    score += tightMargin * marginWeight;
    score -= node.dangerExposure * dangerWeight;

    // 3. Calm, deliberate play in Cube / Robot / Ball / Spider:
    //    - Penalize unnecessary jumps and held frames so the bot never pogo-spams on flat ground!
    //    - Slightly reward riding safe elevated block platforms (avoids dropping into spike pits!).
    if (isGroundedJumpMode(node.state.mode)) {
        score -= static_cast<float>(node.jumpCount) * 34.f;
        if (node.state.mode != PlayerMode::Robot && !node.state.isDashing) {
            score -= static_cast<float>(node.holdSteps) * 1.4f;
        }
        score += static_cast<float>(std::min(node.elevatedGroundSteps, 45)) * 1.6f;
    }

    // 4. Corridor centering & smooth velocity control for Ship / Wave / UFO / Swing.
    //    Keep portal-span pull mild in Wave & Ship so it never fights off-center corridors!
    if (node.state.hasCeiling && node.state.ceilingY > node.state.floorY + 30.f) {
        float midY = 0.5f * (node.state.floorY + node.state.ceilingY);
        float halfSpan = std::max(0.5f * (node.state.ceilingY - node.state.floorY), 30.f);
        float normDist = std::abs(node.state.y - midY) / halfSpan;
        float spanPull = isWave ? 8.f : (isShip ? 12.f : 42.f);
        score -= normDist * spanPull;

        if (node.state.mode == PlayerMode::Ship || node.state.mode == PlayerMode::Swing) {
            score -= std::abs(node.state.vy) * 0.085f;
        }
    }

    // 5. Switch penalty: light in Wave/Ship so crisp spam and straight-fly stay responsive!
    float const switchCost = isWave ? 0.25f : (isShip ? 0.55f : 2.2f);
    score -= static_cast<float>(node.switches) * switchCost;

    // 6. Small plan continuity bonus prevents oscillation on equal-value frames.
    if (hasCommittedAction && node.firstAction == prevCommittedAction && node.state.alive) {
        score += isWave ? 1.0f : (isShip ? 2.0f : 4.0f);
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
    BotConfig const& config,
    SimState const* dualPartner
) {
    PlanResult result{};
    if (!currentState.alive) {
        result.holdButton = false;
        result.survivedHorizon = false;
        return result;
    }

    bool const hasDual = (dualPartner != nullptr && dualPartner->alive);
    bool const waveHighRate = (currentState.mode == PlayerMode::Wave)
        || (hasDual && dualPartner->mode == PlayerMode::Wave);
    float const simDt = waveHighRate ? kWaveSimDt : kSimDt;
    result.stepProgressUnits = waveHighRate ? 4 : 8;

    float const horizonSec = waveHighRate
        ? std::clamp(config.lookaheadSeconds, 0.55f, 0.90f)
        : std::clamp(config.lookaheadSeconds, 0.6f, 2.4f);
    int const beamWidth = std::clamp(config.beamWidth, 8, 64);

    bool needsHover = currentState.mode == PlayerMode::Ship
        || currentState.mode == PlayerMode::Wave
        || currentState.mode == PlayerMode::UFO
        || currentState.mode == PlayerMode::Swing
        || currentState.isDashing
        || hasDual;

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
    frontier.reserve(static_cast<size_t>(beamWidth) * 4);

    BeamNode root{};
    root.state = currentState;
    if (hasDual) {
        root.hasDual = true;
        root.dualState = *dualPartner;
    }
    root.lastAction = currentState.holding;
    root.path.reserve(44);
    root.actions.reserve(120);
    root.path.push_back({ currentState.x, currentState.y });
    frontier.push_back(std::move(root));

    std::vector<BeamNode> deadBest;
    deadBest.reserve(16);

    float elapsed = 0.f;
    int depth = 0;

    while (elapsed < horizonSec && !frontier.empty()) {
        int steps = segmentStepsForMode(frontier.front().state.mode, depth, waveHighRate);
        float segDuration = static_cast<float>(steps) * simDt;
        if (elapsed + segDuration > horizonSec) {
            steps = std::max(1, static_cast<int>(std::ceil((horizonSec - elapsed) / simDt)));
        }

        std::vector<BeamNode> nextFrontier;
        nextFrontier.reserve(frontier.size() * 4);

        for (auto const& parent : frontier) {
            bool const parentWave = (parent.state.mode == PlayerMode::Wave)
                || (parent.hasDual && parent.dualState.mode == PlayerMode::Wave);
            bool const parentShip = !parentWave && (parent.state.mode == PlayerMode::Ship
                || (parent.hasDual && parent.dualState.mode == PlayerMode::Ship));
            bool const parentRobot = (parent.state.mode == PlayerMode::Robot);
            bool orbNear = hasNearbyOrb(parent.state, nearbyObjects)
                || (parent.hasDual && hasNearbyOrb(parent.dualState, nearbyObjects));
            bool allowPulse4 = (parentWave || parentShip) && (steps >= 2);
            bool allowTap = !allowPulse4 && (steps >= 2)
                && (isTapCapableMode(parent.state.mode, parent.state.onGround)
                    || (parentRobot && (parent.state.holding || parent.state.robotBoosting))
                    || orbNear);

            // Wave & Ship get 4 branches on multi-step segments:
            //   0: full dive (F..F), 1: full climb (T..T),
            //   2: up-first pulse (T,F,T..), 3: down-first pulse (F,T,F..).
            // Enables dead-flat Ship straight-fly, 3x Wave spam, and 45-deg Mini Wave!
            int const numActions = allowPulse4 ? 4 : (allowTap ? 3 : 2);

            for (int actionIdx = 0; actionIdx < numActions; ++actionIdx) {
                BeamNode child = parent;

                // Tight 0.5u / 0.25u safety margin so triple spikes and tight Wave/Ship tunnels
                // keep valid branches while dangerExposure steers dead-center!
                float pad = (depth < 4) ? 0.5f : 0.25f;

                for (int s = 0; s < steps; ++s) {
                    bool input = false;
                    if (actionIdx == 0) {
                        input = false;
                    } else if (actionIdx == 1) {
                        input = true;
                    } else if (allowPulse4) {
                        input = (actionIdx == 2) ? ((s % 2) == 0) : ((s % 2) == 1);
                    } else if (parentRobot && parent.state.robotBoosting && parent.lastAction) {
                        // Mid-boost Robot: extend boost 1 step then release cleanly for exact arc height!
                        input = (s == 0);
                    } else {
                        if (!parent.lastAction) {
                            input = (s == 0); // Crisp single tap / micro-hop
                        } else {
                            input = (s > 0);  // Release 1 step then re-press (Robot re-jump / mid-air orbs!)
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
                        simDt,
                        nearbyObjects,
                        child.activated,
                        pad
                    );

                    float stepClearance = m.nearestHazardDist;
                    if (child.hasDual) {
                        StepMetrics m2 = PhysicsSim::step(
                            child.dualState,
                            input,
                            simDt,
                            nearbyObjects,
                            child.dualActivated,
                            pad
                        );
                        stepClearance = std::min(stepClearance, m2.nearestHazardDist);
                        if (!child.dualState.alive) {
                            child.state.alive = false;
                        }
                    }

                    if (m.jumped) {
                        child.jumpCount++;
                    }
                    if (child.state.onGround && !child.state.upsideDown
                        && child.state.y > child.state.floorY + PhysicsSim::outerHalfSize(child.state) + 12.f) {
                        child.elevatedGroundSteps++;
                    }

                    if (stepClearance < child.minClearance) {
                        child.minClearance = stepClearance;
                    }
                    float const dangerRange = (parentWave || parentShip) ? 24.f : 18.f;
                    if (stepClearance < dangerRange) {
                        float ratio = 1.f - (stepClearance / dangerRange);
                        child.dangerExposure += ratio * ratio * (waveHighRate ? 0.5f : 1.0f);
                    }

                    if (!child.state.alive) {
                        child.path.push_back({ child.state.x, child.state.y });
                        break;
                    }
                    child.survivedSec += simDt;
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

        bool const useEnvelopePruning = !nextFrontier.empty()
            && (nextFrontier.front().state.mode == PlayerMode::Ship
                || nextFrontier.front().state.mode == PlayerMode::Robot);

        if (useEnvelopePruning) {
            // Ship & Robot have wide continuous velocity / variable-boost state spaces:
            // deduplicate to 1 best node per bucket AND reserve extreme-envelope slots
            // (steepest dive/climb, highest/lowest y, S-curve setups, full Robot boost)
            // so long-horizon maneuvers are never starved by lazy/level-flight branches!
            std::vector<BeamNode> deduped;
            std::vector<BeamNode> leftover;
            deduped.reserve(nextFrontier.size());
            leftover.reserve(nextFrontier.size());
            std::unordered_map<int, bool> seenBuckets;
            seenBuckets.reserve(nextFrontier.size() * 2 + 1);

            for (auto& candidate : nextFrontier) {
                int key = stateBucketKey(candidate);
                if (seenBuckets.emplace(key, true).second) {
                    deduped.push_back(std::move(candidate));
                } else {
                    leftover.push_back(std::move(candidate));
                }
            }

            if (static_cast<int>(deduped.size()) <= beamWidth) {
                pruned = std::move(deduped);
                for (auto& extra : leftover) {
                    if (static_cast<int>(pruned.size()) >= beamWidth) break;
                    pruned.push_back(std::move(extra));
                }
            } else {
                int const reserveSlots = std::min(8, std::max(2, beamWidth / 3));
                int const coreCount = std::max(1, beamWidth - reserveSlots);

                for (int i = 0; i < coreCount; ++i) {
                    pruned.push_back(std::move(deduped[static_cast<size_t>(i)]));
                }

                std::vector<bool> picked(deduped.size(), false);
                auto pickExtreme = [&](auto&& scoreFn) {
                    if (static_cast<int>(pruned.size()) >= beamWidth) return;
                    size_t bestIdx = deduped.size();
                    float bestVal = -1e30f;
                    for (size_t i = static_cast<size_t>(coreCount); i < deduped.size(); ++i) {
                        if (picked[i]) continue;
                        float v = scoreFn(deduped[i]);
                        if (v > bestVal) {
                            bestVal = v;
                            bestIdx = i;
                        }
                    }
                    if (bestIdx < deduped.size()) {
                        picked[bestIdx] = true;
                        pruned.push_back(std::move(deduped[bestIdx]));
                    }
                };

                pickExtreme([](BeamNode const& n) { return -n.state.y; });
                pickExtreme([](BeamNode const& n) { return n.state.y; });
                pickExtreme([](BeamNode const& n) { return -n.state.vy; });
                pickExtreme([](BeamNode const& n) { return n.state.vy; });
                pickExtreme([](BeamNode const& n) { return -n.state.y - 0.15f * n.state.vy; });
                pickExtreme([](BeamNode const& n) { return n.state.y + 0.15f * n.state.vy; });
                pickExtreme([](BeamNode const& n) { return n.state.y - 0.15f * n.state.vy; });
                pickExtreme([](BeamNode const& n) { return -n.state.y + 0.15f * n.state.vy; });

                for (size_t i = static_cast<size_t>(coreCount);
                     i < deduped.size() && static_cast<int>(pruned.size()) < beamWidth; ++i) {
                    if (!picked[i]) {
                        pruned.push_back(std::move(deduped[i]));
                    }
                }
            }
        } else {
            // Discrete jump / Wave modes: keep up to 2 trajectories per bucket so adjacent
            // frame takeoff timings (e.g. tight triple-spike windows) survive pruning.
            std::unordered_map<int, int> bucketCounts;
            for (auto& candidate : nextFrontier) {
                if (static_cast<int>(pruned.size()) >= beamWidth) break;
                int key = stateBucketKey(candidate);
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
        }

        frontier = std::move(pruned);
        elapsed += static_cast<float>(steps) * simDt;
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
