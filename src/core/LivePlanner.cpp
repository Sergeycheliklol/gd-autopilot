#include "core/LivePlanner.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace autopilot {

namespace {

constexpr float kSimDt = 1.0f / 60.0f;
constexpr float kWaveSimDt = 1.0f / 120.0f;

// Stack-allocated open-addressing hash table: zero heap allocations, L1-cache resident.
struct BucketTable {
    static constexpr uint32_t kSize = 512;
    static constexpr uint32_t kMask = kSize - 1;

    struct Slot {
        int key = 0;
        uint8_t count = 0;
        bool used = false;
    };

    std::array<Slot, kSize> slots{};

    uint8_t incrementAndGet(int key) noexcept {
        uint32_t h = static_cast<uint32_t>(key);
        h ^= (h >> 16);
        uint32_t idx = h & kMask;
        for (uint32_t probe = 0; probe < kSize; ++probe) {
            Slot& s = slots[(idx + probe) & kMask];
            if (!s.used) {
                s.used = true;
                s.key = key;
                s.count = 1;
                return 1;
            }
            if (s.key == key) {
                if (s.count < 255) ++s.count;
                return s.count;
            }
        }
        return 255;
    }
};

inline int segmentStepsForMode(int depth, bool waveHighRate) noexcept {
    if (waveHighRate) {
        // 120Hz Wave planning (8.33ms/step = 3.9u at 3x normal, 7.8u at 3x mini):
        // ultra-crisp near-term pivots + tight 2-step & 3-step zig-zag corridor tracking.
        if (depth <= 3) return 1;
        if (depth <= 9) return 2;
        return 3;
    }

    // High near-term timing resolution (5.2u..10.4u) guarantees tight triple-spike windows (~17u)
    // and 3-block Robot boost takeoffs ALWAYS have surviving branches across the lookahead horizon.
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
        || k == ObjectKind::TeleportOrb
        || k == ObjectKind::TriggerOrb;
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
    bool const isUFO = (state.mode == PlayerMode::UFO);
    bool const isSwing = (state.mode == PlayerMode::Swing);
    bool const isRobot = (state.mode == PlayerMode::Robot);
    float const yStep = isWave ? 6.f : ((isShip || isUFO || isSwing) ? 12.f : (isRobot ? 14.f : 11.f));
    int yBucket = static_cast<int>(std::floor(state.y / yStep));
    // Use std::round for vy so vy == 0 sits centered in bucket 0 (prevents vy=-1 from trapping
    // accelerating Ship/UFO/Swing dives inside the same bucket as level flight!).
    float const vyStep = isShip ? 38.f : ((isUFO || isSwing) ? 55.f : (isRobot ? 120.f : 90.f));
    int vyBucket = isWave
        ? (state.holding ? 1 : 0)
        : static_cast<int>(std::round(state.vy / vyStep));
    int flags = (static_cast<int>(state.mode) & 7)
        | (state.upsideDown ? 8 : 0)
        | (state.mini ? 16 : 0)
        | (state.onGround ? 32 : 0)
        | (state.isDashing ? 64 : 0)
        | (state.goingLeft ? 128 : 0);
    if (isRobot) {
        // CRITICAL: Keep boostPhase, holding, AND jumpBuffered distinct in Robot buckets so a
        // still-holding mid-air branch NEVER evicts a released/buffered branch needed to click
        // mid-air orbs or jump immediately upon landing on the next platform!
        int boostPhase = state.robotBoosting
            ? (state.robotBoostProgress < 0.75f ? 1 : 2)
            : 0;
        flags |= (boostPhase << 8)
            | (state.holding ? 1024 : 0)
            | (state.jumpBuffered ? 2048 : 0);
    } else if (isUFO || isSwing) {
        // UFO jumps & Swing flips trigger on rising edge only (holding matters, jumpBuffered does not).
        flags |= (state.holding ? 256 : 0);
    } else if (!isShip) {
        flags |= (state.holding ? 256 : 0)
            | (state.jumpBuffered ? 512 : 0);
    }
    int key = (yBucket * 73856093) ^ (vyBucket * 19349663) ^ (flags * 83492791);
    if (node.hasDual) {
        int dualYBucket = static_cast<int>(std::floor(node.dualState.y / (isWave ? 8.f : 14.f)));
        int dualVyBucket = (node.dualState.mode == PlayerMode::Wave)
            ? (node.dualState.holding ? 1 : 0)
            : static_cast<int>(std::round(node.dualState.vy / 90.f));
        int dualFlags = (static_cast<int>(node.dualState.mode) & 7)
            | (node.dualState.upsideDown ? 8 : 0)
            | (node.dualState.onGround ? 16 : 0);
        uint32_t dualHash = (static_cast<uint32_t>(dualYBucket) * 2654435761u)
            ^ (static_cast<uint32_t>(dualVyBucket) * 2246822519u)
            ^ (static_cast<uint32_t>(dualFlags) * 3266489917u);
        key ^= static_cast<int>(dualHash);
    }
    return key;
}

float LivePlanner::evaluateNode(
    BeamNode const& node,
    float horizonSec,
    float playBandTopY,
    bool prevCommittedAction,
    bool hasCommittedAction,
    std::span<DeathZone const> deathZones,
    MemorySlice const* memory
) noexcept {
    float score = 0.f;
    bool const isWave = (node.state.mode == PlayerMode::Wave)
        || (node.hasDual && node.dualState.mode == PlayerMode::Wave);
    bool const isShip = !isWave && (node.state.mode == PlayerMode::Ship
        || (node.hasDual && node.dualState.mode == PlayerMode::Ship));
    bool const isUfoOrSwing = !isWave && !isShip && (
        node.state.mode == PlayerMode::UFO
        || node.state.mode == PlayerMode::Swing
        || (node.hasDual && (node.dualState.mode == PlayerMode::UFO || node.dualState.mode == PlayerMode::Swing))
    );

    // 1. Survival is the #1 invariant.
    if (node.state.alive) {
        score += 20000.f + node.survivedSec * 2500.f;
    } else {
        score += node.survivedSec * 2000.f - (horizonSec - node.survivedSec) * 3800.f;
    }

    // 1b. Universal Unbounded Sky-Escape Doom Guard (fixes ToE2 77% BlueOrb skip & custom levels!):
    //     An upside-down Cube/Robot/Ball/Spider with NO ceiling rising above every solid, orb, pad,
    //     and portal in the lookahead band (`playBandTopY`) has ZERO way back down and is 100% doomed
    //     to die at GD's sky-kill ceiling 2–4 seconds later (past the 1.55s lookahead horizon!).
    auto penalizeSkyEscape = [&](SimState const& st) noexcept {
        if (!st.alive || !st.upsideDown || st.hasCeiling || st.isDashing) return;
        if (!isGroundedJumpMode(st.mode) || st.vy <= 40.f) return;
        float excess = st.y - (playBandTopY + 55.f);
        if (excess <= 0.f) return;
        if (excess >= 135.f) {
            score -= 18000.f;
        } else {
            score -= 28.f * excess + 0.7f * excess * excess;
        }
    };
    penalizeSkyEscape(node.state);
    if (node.hasDual) {
        penalizeSkyEscape(node.dualState);
    }

    // 2. Mode-invariant hazard clearance & danger margin!
    //    Keeping clearance weights consistent across ALL modes prevents artificial score cliffs
    //    at mode-change portals (previously Wave->Cube dropped clearance by -120 pts and caused
    //    Mini Wave to hunt frame-perfect portal-skip swag-routes!).
    float tightMargin = std::min(node.minClearance, 22.f);
    score += tightMargin * 10.0f;
    score -= node.dangerExposure * 82.0f;

    // 3. Per-step accumulated discipline penalties (jumps, grounded holds, mode-appropriate switches)
    //    computed in the mode active ON EACH STEP — zero retroactive penalty on portal transitions!
    score -= node.stepActionPenalty;
    score += static_cast<float>(std::min(node.elevatedGroundSteps, 45)) * 1.6f;

    // 4. Strong gamemode-portal entry guidance: decisively beats "flying in open air over floor
    //    spikes" (~500 pt variance) while staying well below survival (+20000) and backpropagated
    //    LevelMemory dead-end penalties (-6500..-14000)!
    score += std::min(node.portalBonus, 3200.f);

    // 5. Corridor centering & smooth velocity control for Ship / Wave / UFO / Swing.
    //    Keep portal-span pull mild so it never fights off-center corridors!
    if (node.state.hasCeiling && node.state.ceilingY > node.state.floorY + 30.f) {
        float midY = 0.5f * (node.state.floorY + node.state.ceilingY);
        float halfSpan = std::max(0.5f * (node.state.ceilingY - node.state.floorY), 30.f);
        float normDist = std::abs(node.state.y - midY) / halfSpan;
        float spanPull = isWave ? 8.f : (isShip ? 12.f : (isUfoOrSwing ? 14.f : 42.f));
        score -= normDist * spanPull;

        if (node.state.mode == PlayerMode::Ship || node.state.mode == PlayerMode::Swing) {
            score -= std::abs(node.state.vy) * 0.085f;
        }
    }

    // 6. Small plan continuity bonus prevents oscillation on equal-value frames.
    if (hasCommittedAction && node.firstAction == prevCommittedAction && node.state.alive) {
        score += isWave ? 1.0f : (isShip ? 2.0f : (isUfoOrSwing ? 1.5f : 4.0f));
    }

    // 7. Escalating real-engine DeathZone avoidance:
    //    Tight 16u radius initially so clean jumps over spikes aren't penalized, expanding to 24u
    //    with strong steering pressure after 3+ repeated deaths at moving/trigger chokepoints!
    if (!deathZones.empty() && node.pathCount > 0) {
        for (auto const& dz : deathZones) {
            float const r = (dz.weight >= 3) ? 24.f : 16.f;
            float const r2 = r * r;
            for (uint8_t i = 0; i < node.pathCount; ++i) {
                float dx = node.path[i].x - dz.x;
                float dy = node.path[i].y - dz.y;
                if (dx * dx + dy * dy < r2) {
                    float penalty = (node.firstAction == dz.wasHolding) ? 280.f : 85.f;
                    if (dz.weight >= 4) {
                        penalty *= 2.5f;
                    }
                    score -= penalty * static_cast<float>(std::min(dz.weight, 6));
                    break;
                }
            }
        }
    }

    // 8. Persistent LevelMemory guidance:
    //    - Strongly steer away from backpropagated dead-end memory corridors BEFORE entering the fork!
    //    - Gently reward following memorized verified safe waypoints.
    //    - Strongly avoid clicking proven fake/trap orbs!
    if (memory && !memory->empty()) {
        if (node.pathCount > 0) {
            float backtrackPenaltyTotal = 0.f;
            for (auto const& dz : memory->dangerZones) {
                float const r2 = dz.radius * dz.radius;
                for (uint8_t i = 0; i < node.pathCount; ++i) {
                    float dx = node.path[i].x - dz.x;
                    float dy = node.path[i].y - dz.y;
                    if (dx * dx + dy * dy < r2) {
                        if (dz.fromBacktrack) {
                            backtrackPenaltyTotal += 4200.f + 450.f * static_cast<float>(std::min(dz.weight, 8));
                        } else {
                            score -= 180.f * static_cast<float>(std::min(dz.weight, 8));
                        }
                        break;
                    }
                }
            }
            // Cap backtrack corridor penalty below survival delta (20000) so an alive path still
            // beats frame-1 suicide if all visible options are penalized, while any clean fork
            // corridor wins effortlessly by >6000 pts!
            score -= std::min(backtrackPenaltyTotal, 14000.f);

            float safeBonusTotal = 0.f;
            constexpr float kSafeWpRadius2 = 44.f * 44.f;
            for (auto const& wp : memory->safeWaypoints) {
                for (uint8_t i = 0; i < node.pathCount; ++i) {
                    float dx = node.path[i].x - wp.x;
                    float dy = node.path[i].y - wp.y;
                    if (dx * dx + dy * dy < kSafeWpRadius2) {
                        safeBonusTotal += 55.f * static_cast<float>(std::min(wp.confidence, 4));
                        break;
                    }
                }
            }
            score += std::min(safeBonusTotal, 440.f);
        }

        for (int trapId : memory->trapOrbIds) {
            if (node.activated.contains(trapId)
                || (node.hasDual && node.dualActivated.contains(trapId))) {
                score -= 3800.f;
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
    SimState const* dualPartner,
    MemorySlice const* memory
) {
    PlanResult result{};
    if (!currentState.alive) {
        result.holdButton = false;
        result.survivedHorizon = false;
        return result;
    }

    bool const hasDual = (dualPartner != nullptr && dualPartner->alive);

    // Pre-scan nearby objects once: detect upcoming Wave portal (for early 120Hz entry alignment),
    // teleport/reverse/dash warps (which disable X-window slicing), and dynamically moving objects.
    bool hasWavePortalSoon = false;
    bool hasGlobalWarp = currentState.isDashing || (hasDual && dualPartner->isDashing);
    bool hasMoving = false;
    float maxObjWidth = 60.f;
    float maxMoveMarginX = 0.f;
    float maxPhysicalObjY = -1e9f;
    bool hasPhysicalObj = false;

    float const waveLookMinX = currentState.goingLeft ? (currentState.x - 220.f) : (currentState.x - 10.f);
    float const waveLookMaxX = currentState.goingLeft ? (currentState.x + 10.f) : (currentState.x + 220.f);

    for (auto const& obj : nearbyObjects) {
        float w = obj.hitbox.width();
        if (w > maxObjWidth) maxObjWidth = w;
        if (obj.vx != 0.f || obj.vy != 0.f) {
            hasMoving = true;
            float mx = std::abs(obj.vx) * 0.55f;
            if (mx > maxMoveMarginX) maxMoveMarginX = mx;
        }
        bool isLineTrig = (obj.kind == ObjectKind::TriggerReverse
            || obj.kind == ObjectKind::TriggerTimeWarp
            || obj.kind == ObjectKind::TriggerGravity);
        if (!isLineTrig && obj.kind != ObjectKind::None) {
            hasPhysicalObj = true;
            if (obj.hitbox.maxY > maxPhysicalObjY) {
                maxPhysicalObjY = obj.hitbox.maxY;
            }
        }
        if (obj.kind == ObjectKind::PortalWave
            && obj.hitbox.maxX >= waveLookMinX
            && obj.hitbox.minX <= waveLookMaxX) {
            hasWavePortalSoon = true;
        }
        if (obj.kind == ObjectKind::PortalTeleport
            || obj.kind == ObjectKind::TeleportOrb
            || obj.kind == ObjectKind::TriggerReverse
            || obj.kind == ObjectKind::DashOrb
            || obj.kind == ObjectKind::GravityDashOrb
            || obj.reversesPlayer) {
            hasGlobalWarp = true;
        }
    }

    float playBandTopY = hasPhysicalObj
        ? std::max(currentState.y, maxPhysicalObjY)
        : 1e9f;
    if (hasDual && hasPhysicalObj) {
        playBandTopY = std::max(playBandTopY, dualPartner->y);
    }

    bool const waveHighRate = (currentState.mode == PlayerMode::Wave)
        || (hasDual && dualPartner->mode == PlayerMode::Wave)
        || hasWavePortalSoon;
    float const simDt = waveHighRate ? kWaveSimDt : kSimDt;
    result.stepProgressUnits = waveHighRate ? 4 : 8;

    float baseHorizon = waveHighRate
        ? std::clamp(config.lookaheadSeconds, 0.55f, 0.90f)
        : std::clamp(config.lookaheadSeconds, 0.6f, 2.4f);
    // At 0.5x slow speed (e.g. ToE2 77% or custom slow memory cubes), extend lookahead time
    // slightly so spatial lookahead distance stays generous (~465u) without extra CPU cost.
    if (!waveHighRate && currentState.playerSpeed < 0.8f) {
        baseHorizon = std::min(2.05f, baseHorizon * 1.22f);
    }
    float const horizonSec = baseHorizon;
    int const beamWidth = std::clamp(config.beamWidth, 8, 64);

    bool needsHover = currentState.mode == PlayerMode::Ship
        || currentState.mode == PlayerMode::Wave
        || currentState.mode == PlayerMode::UFO
        || currentState.mode == PlayerMode::Swing
        || currentState.isDashing
        || hasDual;

    MemorySlice const* activeMemory = (memory && !memory->empty()) ? memory : nullptr;

    if (nearbyObjects.empty() && !needsHover && currentState.onGround && !activeMemory) {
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

    // Prepare spatially X-sorted object array for ultra-fast per-depth slicing (~20x fewer checks!).
    bool const useSpatialSlice = !hasGlobalWarp && nearbyObjects.size() > 16;
    if (useSpatialSlice || hasMoving) {
        m_sortedObjs.assign(nearbyObjects.begin(), nearbyObjects.end());
        if (useSpatialSlice) {
            std::sort(
                m_sortedObjs.begin(), m_sortedObjs.end(),
                [](WorldObject const& a, WorldObject const& b) { return a.hitbox.minX < b.hitbox.minX; }
            );
        }
    }

    m_frontier.clear();
    m_frontier.reserve(static_cast<size_t>(beamWidth) * 4);

    BeamNode root{};
    root.state = currentState;
    if (hasDual) {
        root.hasDual = true;
        root.dualState = *dualPartner;
    }
    root.lastAction = currentState.holding;
    root.pushPath({ currentState.x, currentState.y });
    m_frontier.push_back(root);

    m_deadBest.clear();
    m_deadBest.reserve(24);

    float elapsed = 0.f;
    int depth = 0;

    while (elapsed < horizonSec && !m_frontier.empty()) {
        int steps = segmentStepsForMode(depth, waveHighRate);
        float segDuration = static_cast<float>(steps) * simDt;
        if (elapsed + segDuration > horizonSec) {
            steps = std::max(1, static_cast<int>(std::ceil((horizonSec - elapsed) / simDt)));
            segDuration = static_cast<float>(steps) * simDt;
        }

        // Build per-depth active object slice (typically ~8..18 objects instead of ~250!)
        // and extrapolate live velocity of moving boss lasers/blocks into this time slice.
        std::span<WorldObject const> stepObjects = nearbyObjects;
        float const extT = std::min(elapsed + 0.5f * segDuration, 0.55f);

        if (useSpatialSlice) {
            float xLo = m_frontier.front().state.x;
            float xHi = xLo;
            float maxVx = 0.f;
            for (auto const& f : m_frontier) {
                xLo = std::min(xLo, f.state.x);
                xHi = std::max(xHi, f.state.x);
                float v = PhysicsSim::horizontalSpeed(f.state);
                if (v > maxVx) maxVx = v;
                if (f.hasDual) {
                    xLo = std::min(xLo, f.dualState.x);
                    xHi = std::max(xHi, f.dualState.x);
                }
            }
            float const travel = maxVx * segDuration + 48.f;
            float const sliceMinX = xLo - travel - maxObjWidth - maxMoveMarginX - 30.f;
            float const sliceMaxX = xHi + travel + maxMoveMarginX + 30.f;

            auto it = std::lower_bound(
                m_sortedObjs.begin(), m_sortedObjs.end(),
                sliceMinX,
                [](WorldObject const& o, float val) { return o.hitbox.minX < val; }
            );
            m_depthObjs.clear();
            for (; it != m_sortedObjs.end(); ++it) {
                if (it->hitbox.minX > sliceMaxX) break;
                if (it->hitbox.maxX + maxMoveMarginX < xLo - travel - 30.f) continue;
                WorldObject o = *it;
                if (hasMoving && (o.vx != 0.f || o.vy != 0.f)) {
                    float dx = o.vx * extT;
                    float dy = o.vy * extT;
                    o.hitbox.minX += dx;
                    o.hitbox.maxX += dx;
                    o.hitbox.minY += dy;
                    o.hitbox.maxY += dy;
                }
                m_depthObjs.push_back(o);
            }
            stepObjects = m_depthObjs;
        } else if (hasMoving) {
            m_depthObjs.assign(m_sortedObjs.begin(), m_sortedObjs.end());
            for (auto& o : m_depthObjs) {
                if (o.vx != 0.f || o.vy != 0.f) {
                    float dx = o.vx * extT;
                    float dy = o.vy * extT;
                    o.hitbox.minX += dx;
                    o.hitbox.maxX += dx;
                    o.hitbox.minY += dy;
                    o.hitbox.maxY += dy;
                }
            }
            stepObjects = m_depthObjs;
        }

        m_nextFrontier.clear();
        m_nextFrontier.reserve(m_frontier.size() * 5);

        for (auto const& parent : m_frontier) {
            bool const parentWave = (parent.state.mode == PlayerMode::Wave)
                || (parent.hasDual && parent.dualState.mode == PlayerMode::Wave);
            bool const parentShip = !parentWave && (parent.state.mode == PlayerMode::Ship
                || (parent.hasDual && parent.dualState.mode == PlayerMode::Ship));
            bool const parentUfoOrSwing = !parentWave && !parentShip && (
                parent.state.mode == PlayerMode::UFO
                || parent.state.mode == PlayerMode::Swing
                || (parent.hasDual && (parent.dualState.mode == PlayerMode::UFO || parent.dualState.mode == PlayerMode::Swing))
            );
            bool const parentRobot = (parent.state.mode == PlayerMode::Robot);
            bool orbNear = hasNearbyOrb(parent.state, stepObjects)
                || (parent.hasDual && hasNearbyOrb(parent.dualState, stepObjects));
            bool allowPulse4 = (parentWave || parentShip) && (steps >= 2);
            bool allowTap4 = parentUfoOrSwing && (steps >= 2);
            bool allowRobotBoost4 = parentRobot && parent.state.robotBoosting
                && parent.lastAction && (steps >= 3);
            bool allowOrbChain = !allowPulse4 && !allowTap4 && !allowRobotBoost4
                && orbNear && (steps >= 2);
            bool allowGroundedDelayedTap = !allowPulse4 && !allowTap4 && !allowRobotBoost4 && !allowOrbChain
                && (steps >= 3)
                && !parent.lastAction
                && !parentRobot
                && isGroundedJumpMode(parent.state.mode)
                && parent.state.onGround;
            bool allowTap = !allowPulse4 && !allowTap4 && !allowRobotBoost4 && !allowOrbChain && !allowGroundedDelayedTap
                && (steps >= 2)
                && (isTapCapableMode(parent.state.mode, parent.state.onGround)
                    || (parentRobot && (parent.state.holding || parent.state.robotBoosting)));

            int const numActions = (allowPulse4 || allowRobotBoost4)
                ? 4
                : (allowTap4
                    ? ((steps == 2 && parent.lastAction) ? 3 : 4)
                    : (allowOrbChain
                        ? (parent.lastAction ? ((steps >= 3) ? 4 : 3) : ((steps >= 3) ? 5 : 4))
                        : (allowGroundedDelayedTap ? 4 : (allowTap ? 3 : 2))));

            for (int actionIdx = 0; actionIdx < numActions; ++actionIdx) {
                BeamNode child = parent;

                float pad = (depth < 4) ? 0.5f : 0.25f;

                for (int s = 0; s < steps; ++s) {
                    bool input = false;
                    if (allowTap4) {
                        // Crisp UFO / Swing tap matrix: glide, immediate single-tap, delayed tap,
                        // and rapid 3x-speed double-tap (T,F,T) without locking out next-segment taps!
                        if (!parent.lastAction) {
                            if (steps == 2) {
                                if (actionIdx == 0)      input = false;
                                else if (actionIdx == 1) input = (s == 0);
                                else if (actionIdx == 2) input = (s == 1);
                                else                     input = true;
                            } else {
                                if (actionIdx == 0)      input = false;
                                else if (actionIdx == 1) input = (s == 0);
                                else if (actionIdx == 2) input = (s == 1);
                                else                     input = (s == 0 || s == 2);
                            }
                        } else {
                            if (steps == 2) {
                                if (actionIdx == 0)      input = false;
                                else if (actionIdx == 1) input = true;
                                else                     input = (s == 1);
                            } else {
                                if (actionIdx == 0)      input = false;
                                else if (actionIdx == 1) input = true;
                                else if (actionIdx == 2) input = (s == 1);
                                else                     input = (s == 2);
                            }
                        }
                    } else if (allowRobotBoost4) {
                        // Exact mid-boost Robot release options across 3-step segments:
                        // 0: F,F,F (cut now), 1: T,T,T (full hold), 2: T,F,F (1 step), 3: T,T,F (2 steps)
                        if (actionIdx == 0)      input = false;
                        else if (actionIdx == 1) input = true;
                        else if (actionIdx == 2) input = (s == 0);
                        else                     input = (s <= 1);
                    } else if (allowOrbChain) {
                        // Dedicated orb-chain action matrix: handles tight jump->orb and orb->orb
                        // timings (Deadlocked 3%!) including rapid release-and-reclick and double-tap!
                        if (!parent.lastAction) {
                            if (actionIdx == 0)      input = false;
                            else if (actionIdx == 1) input = true;
                            else if (actionIdx == 2) input = (s == 0);
                            else if (actionIdx == 3) input = (s == 1);
                            else                     input = (s == 0 || s == 2);
                        } else {
                            if (actionIdx == 0)      input = false;
                            else if (actionIdx == 1) input = true;
                            else if (actionIdx == 2) input = (s == 1);
                            else                     input = (s == 2);
                        }
                    } else if (allowGroundedDelayedTap) {
                        // Grounded Cube/Ball/Spider 4-action set:
                        // 0: F..F, 1: T..T (hold), 2: T,F.. (immediate tap), 3: F,T,F (delayed tap!)
                        if (actionIdx == 0)      input = false;
                        else if (actionIdx == 1) input = true;
                        else if (actionIdx == 2) input = (s == 0);
                        else                     input = (s == 1);
                    } else if (actionIdx == 0) {
                        input = false;
                    } else if (actionIdx == 1) {
                        input = true;
                    } else if (allowPulse4) {
                        input = (actionIdx == 2) ? ((s % 2) == 0) : ((s % 2) == 1);
                    } else if (parentRobot && parent.state.robotBoosting && parent.lastAction) {
                        input = (s == 0);
                    } else {
                        if (!parent.lastAction) {
                            input = (s == 0);
                        } else {
                            input = (s > 0);
                        }
                    }

                    PlayerMode const stepMode = child.state.mode;
                    if (depth == 0 && s == 0) {
                        child.firstAction = input;
                    }
                    if (input != child.lastAction) {
                        float stepSwCost = (stepMode == PlayerMode::Wave)
                            ? 0.25f
                            : ((stepMode == PlayerMode::Ship)
                                ? 0.55f
                                : ((stepMode == PlayerMode::UFO || stepMode == PlayerMode::Swing) ? 0.65f : 2.0f));
                        child.stepActionPenalty += stepSwCost;
                    }
                    if (input && isGroundedJumpMode(stepMode)
                        && stepMode != PlayerMode::Robot && !child.state.isDashing) {
                        child.stepActionPenalty += waveHighRate ? 0.7f : 1.4f;
                    }
                    child.lastAction = input;
                    child.pushAction(input);

                    bool const hadDualBeforeStep = child.hasDual;
                    StepMetrics m = PhysicsSim::step(
                        child.state,
                        input,
                        simDt,
                        stepObjects,
                        child.activated,
                        pad
                    );

                    float stepClearance = m.nearestHazardDist;
                    bool dualExitedThisStep = m.exitedDualPortal;
                    if (hadDualBeforeStep) {
                        StepMetrics m2 = PhysicsSim::step(
                            child.dualState,
                            input,
                            simDt,
                            stepObjects,
                            child.dualActivated,
                            pad
                        );
                        stepClearance = std::min(stepClearance, m2.nearestHazardDist);
                        if (m2.exitedDualPortal) {
                            dualExitedThisStep = true;
                        }
                        if (!child.dualState.alive) {
                            child.state.alive = false;
                        }
                    }

                    // Anticipate Dual / Solo portal transitions inside the lookahead horizon!
                    if (m.enteredDualPortal && !child.hasDual && child.state.alive) {
                        child.hasDual = true;
                        child.dualState = child.state;
                        child.dualState.upsideDown = !child.state.upsideDown;
                        child.dualState.vy = 0.f;
                        child.dualState.onGround = false;
                        child.dualActivated = child.activated;
                    } else if (dualExitedThisStep && child.hasDual) {
                        child.hasDual = false;
                    }

                    if (m.jumped && isGroundedJumpMode(stepMode)) {
                        child.stepActionPenalty += 34.f;
                    }
                    if (m.hitGamemodePortal) {
                        // Strongly reward flying dead-center through gamemode portals so Mini Wave /
                        // Ship NEVER skips a Cube/Robot/etc. portal just to dodge floor spikes!
                        child.portalBonus += 2200.f - std::min(m.portalCenterError, 45.f) * 10.0f;
                    } else if (m.hitSizeOrSpeedPortal) {
                        child.portalBonus += 320.f;
                    }
                    if (isGroundedJumpMode(stepMode) && child.state.onGround && !child.state.upsideDown
                        && child.state.y > child.state.floorY + PhysicsSim::outerHalfSize(child.state) + 12.f) {
                        child.elevatedGroundSteps++;
                    }

                    if (stepClearance < child.minClearance) {
                        child.minClearance = stepClearance;
                    }
                    float const dangerRange = (stepMode == PlayerMode::Wave
                        || stepMode == PlayerMode::Ship
                        || stepMode == PlayerMode::UFO
                        || stepMode == PlayerMode::Swing) ? 24.f : 18.f;
                    if (stepClearance < dangerRange) {
                        float ratio = 1.f - (stepClearance / dangerRange);
                        child.dangerExposure += ratio * ratio * (waveHighRate ? 0.5f : 1.0f);
                    }

                    if (!child.state.alive) {
                        child.pushPath({ child.state.x, child.state.y });
                        break;
                    }
                    child.survivedSec += simDt;
                }

                child.score = evaluateNode(
                    child, horizonSec, playBandTopY, m_lastDecision, m_hasCommittedAction, deathZones, activeMemory
                );

                if (child.state.alive) {
                    child.pushPath({ child.state.x, child.state.y });
                    m_nextFrontier.push_back(child);
                } else {
                    if (m_deadBest.size() < 24) {
                        m_deadBest.push_back(child);
                    } else {
                        auto worstIt = std::min_element(
                            m_deadBest.begin(), m_deadBest.end(),
                            [](BeamNode const& a, BeamNode const& b) { return a.score < b.score; }
                        );
                        if (worstIt != m_deadBest.end() && child.score > worstIt->score) {
                            *worstIt = child;
                        }
                    }
                }
            }
        }

        std::sort(
            m_nextFrontier.begin(), m_nextFrontier.end(),
            [](BeamNode const& a, BeamNode const& b) { return a.score > b.score; }
        );

        m_pruned.clear();
        m_pruned.reserve(static_cast<size_t>(beamWidth));

        // Unified All-Mode Corridor-Stratified + Envelope Pruning (zero heap allocations):
        // 1. Deduplicate 1 node per kinematic stateBucketKey across ALL modes so duplicate clones
        //    on a trap roof (e.g. Deadlocked 95% upper roof) can NEVER crowd out the real lower route!
        // 2. Keep top `coreCount` nodes by score.
        // 3. Protect opposite `firstAction` (so neither hold=false nor hold=true is prematurely lost),
        //    protect the highest-scoring representative of EVERY distinct 56u (altitude, gravity, mode)
        //    corridor, and protect kinematic envelope extremes (min/max Y, min/max Vy, dive/climb)!
        BucketTable buckets{};
        m_deduped.clear();
        m_leftover.clear();

        for (auto const& candidate : m_nextFrontier) {
            int key = stateBucketKey(candidate);
            if (buckets.incrementAndGet(key) == 1) {
                m_deduped.push_back(candidate);
            } else {
                m_leftover.push_back(candidate);
            }
        }

        if (static_cast<int>(m_deduped.size()) <= beamWidth) {
            m_pruned.assign(m_deduped.begin(), m_deduped.end());
            for (auto const& extra : m_leftover) {
                if (static_cast<int>(m_pruned.size()) >= beamWidth) break;
                m_pruned.push_back(extra);
            }
        } else {
            int const reserveSlots = std::min(12, std::max(4, (beamWidth * 3) / 8));
            int const coreCount = std::max(1, beamWidth - reserveSlots);

            m_pickedScratch.assign(m_deduped.size(), 0);
            std::array<int, 64> seenBands{};
            int seenBandCount = 0;

            auto corridorBandKey = [](BeamNode const& n) noexcept -> int {
                int yBand = static_cast<int>(std::floor(n.state.y / 56.f));
                return (yBand << 4)
                    | (n.state.upsideDown ? 8 : 0)
                    | (static_cast<int>(n.state.mode) & 7);
            };
            auto hasSeenBand = [&](int bk) noexcept -> bool {
                for (int b = 0; b < seenBandCount; ++b) {
                    if (seenBands[static_cast<size_t>(b)] == bk) return true;
                }
                return false;
            };
            auto addSeenBand = [&](int bk) noexcept {
                if (seenBandCount < 64 && !hasSeenBand(bk)) {
                    seenBands[static_cast<size_t>(seenBandCount++)] = bk;
                }
            };

            bool hasFirstFalse = false;
            bool hasFirstTrue = false;
            for (int i = 0; i < coreCount; ++i) {
                m_pickedScratch[static_cast<size_t>(i)] = 1;
                m_pruned.push_back(m_deduped[static_cast<size_t>(i)]);
                addSeenBand(corridorBandKey(m_deduped[static_cast<size_t>(i)]));
                if (m_deduped[static_cast<size_t>(i)].firstAction) hasFirstTrue = true;
                else hasFirstFalse = true;
            }

            // Guarantee both firstAction decisions survive if viable paths exist for both.
            if ((!hasFirstFalse || !hasFirstTrue) && static_cast<int>(m_pruned.size()) < beamWidth) {
                bool const wantAction = !hasFirstTrue;
                for (size_t i = static_cast<size_t>(coreCount); i < m_deduped.size(); ++i) {
                    if (!m_pickedScratch[i] && m_deduped[i].firstAction == wantAction) {
                        m_pickedScratch[i] = 1;
                        m_pruned.push_back(m_deduped[i]);
                        addSeenBand(corridorBandKey(m_deduped[i]));
                        break;
                    }
                }
            }

            // Rescue best surviving path in every distinct 56u (altitude, gravity, mode) corridor!
            int const maxCorridorRescues = std::min(6, std::max(2, reserveSlots / 2));
            int corridorRescued = 0;
            for (size_t i = static_cast<size_t>(coreCount);
                 i < m_deduped.size()
                 && corridorRescued < maxCorridorRescues
                 && static_cast<int>(m_pruned.size()) < beamWidth;
                 ++i) {
                if (m_pickedScratch[i]) continue;
                int bk = corridorBandKey(m_deduped[i]);
                if (!hasSeenBand(bk)) {
                    addSeenBand(bk);
                    m_pickedScratch[i] = 1;
                    m_pruned.push_back(m_deduped[i]);
                    ++corridorRescued;
                }
            }

            auto pickExtreme = [&](auto&& scoreFn) {
                if (static_cast<int>(m_pruned.size()) >= beamWidth) return;
                size_t bestIdx = m_deduped.size();
                float bestVal = -1e30f;
                for (size_t i = static_cast<size_t>(coreCount); i < m_deduped.size(); ++i) {
                    if (m_pickedScratch[i]) continue;
                    float v = scoreFn(m_deduped[i]);
                    if (v > bestVal) {
                        bestVal = v;
                        bestIdx = i;
                    }
                }
                if (bestIdx < m_deduped.size()) {
                    m_pickedScratch[bestIdx] = 1;
                    m_pruned.push_back(m_deduped[bestIdx]);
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
                 i < m_deduped.size() && static_cast<int>(m_pruned.size()) < beamWidth; ++i) {
                if (!m_pickedScratch[i]) {
                    m_pruned.push_back(m_deduped[i]);
                }
            }
        }

        m_frontier.swap(m_pruned);
        elapsed += segDuration;
        ++depth;
    }

    size_t maxRejected = std::min<size_t>(m_deadBest.size(), 6);
    result.rejectedPaths.resize(maxRejected);
    for (size_t i = 0; i < maxRejected; ++i) {
        m_deadBest[i].exportPath(result.rejectedPaths[i]);
    }

    if (!m_frontier.empty()) {
        auto bestIt = std::max_element(
            m_frontier.begin(), m_frontier.end(),
            [](BeamNode const& a, BeamNode const& b) { return a.score < b.score; }
        );
        result.holdButton = bestIt->firstAction;
        result.survivedHorizon = true;
        result.survivedSeconds = bestIt->survivedSec;
        result.minClearance = bestIt->minClearance;
        result.score = bestIt->score;
        bestIt->exportActions(result.actionSchedule);
        bestIt->exportPath(result.bestPath);
    } else if (!m_deadBest.empty()) {
        auto bestIt = std::max_element(
            m_deadBest.begin(), m_deadBest.end(),
            [](BeamNode const& a, BeamNode const& b) {
                // Prioritize clearly longer survival when all branches die, while letting
                // strong LevelMemory dead-end penalties override near-equal survival times.
                if (std::abs(a.score - b.score) > 3500.f) {
                    return a.score < b.score;
                }
                if (std::abs(a.survivedSec - b.survivedSec) > 0.04f) {
                    return a.survivedSec < b.survivedSec;
                }
                return a.score < b.score;
            }
        );
        result.holdButton = bestIt->firstAction;
        result.survivedHorizon = false;
        result.survivedSeconds = bestIt->survivedSec;
        result.minClearance = bestIt->minClearance;
        result.score = bestIt->score;
        bestIt->exportActions(result.actionSchedule);
        bestIt->exportPath(result.bestPath);
    } else {
        result.holdButton = false;
        result.survivedHorizon = false;
    }

    m_lastDecision = result.holdButton;
    m_hasCommittedAction = true;
    return result;
}

} // namespace autopilot
