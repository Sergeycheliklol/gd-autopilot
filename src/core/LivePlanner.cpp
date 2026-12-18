#include "core/LivePlanner.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace autopilot {

namespace {

constexpr float kSimDt = 1.0f / 60.0f;
constexpr float kWaveSimDt = 1.0f / 120.0f;
constexpr float kFramePerfectDt = 1.0f / 240.0f;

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

inline int segmentStepsForMode(int depth, bool waveHighRate, bool tightWaveOrShip) noexcept {
    if (waveHighRate) {
        // 120Hz Wave planning: for 3x/4x or Mini Wave (Slaughterhouse, GRIEF, Tidal Wave, Sonic Wave,
        // Cataclysm), cap at 2 steps (never 3 steps = 28.8u vertical leap at 4x Mini Wave!).
        if (tightWaveOrShip) {
            if (depth <= 4) return 1;
            return 2;
        }
        if (depth <= 3) return 1;
        if (depth <= 9) return 2;
        return 3;
    }

    // For Ship (Bloodbath, Cataclysm, Slaughterhouse, GRIEF, Acheron), cap at 2 steps so EVERY
    // depth >= 2 retains exact 50% duty-cycle (T,F)/(F,T) straight-fly instead of skewed 67%/33%!
    if (tightWaveOrShip) {
        if (depth <= 1) return 1;
        return 2;
    }

    // High near-term timing resolution (5.2u..10.4u) guarantees tight triple-spike windows (~17u)
    // and 3-block Robot boost takeoffs ALWAYS have surviving branches across the lookahead horizon.
    if (depth <= 1) return 1;
    if (depth <= 5) return 2;
    return 3;
}

// Adaptive precision schedule matching the player's actual game FPS (`effFps`):
// - >= 200Hz (e.g. 240/360Hz): exact 1/effFps ticks for early window, 2x fineDt mid-arc, 4x fineDt tail.
// - 110..199Hz (e.g. 120/144/165/180Hz): exact 1/effFps ticks for critical window, 2x fineDt tail.
// - 30..109Hz (e.g. 60/75/90Hz): pure native 1/effFps steps across the entire horizon (NEVER fakes 240Hz!).
struct PrecisionSegSpec {
    int substeps = 1;       // number of PhysicsSim::step calls in this segment
    float subDt = kFramePerfectDt;
    int ticksPerSubstep = 1; // number of native fineDt action bits recorded per substep (1, 2, or 4)
};

inline PrecisionSegSpec precisionSpecForDepth(int depth, float effFps) noexcept {
    float const fineDt = 1.0f / std::clamp(effFps, 30.f, 360.f);
    if (effFps >= 200.f) {
        if (depth <= 5) {
            return { 1, fineDt, 1 };
        }
        if (depth <= 17) {
            return { 4, fineDt, 1 };
        }
        if (depth <= 28) {
            return { 4, fineDt * 2.0f, 2 };
        }
        return { 3, fineDt * 4.0f, 4 };
    }
    if (effFps >= 110.f) {
        if (depth <= 4) {
            return { 1, fineDt, 1 };
        }
        if (depth <= 15) {
            return { 4, fineDt, 1 };
        }
        if (depth <= 24) {
            return { 4, fineDt * 2.0f, 2 };
        }
        return { 3, fineDt * 2.0f, 2 };
    }
    if (depth <= 3) {
        return { 1, fineDt, 1 };
    }
    if (depth <= 12) {
        return { 4, fineDt, 1 };
    }
    return { 3, fineDt, 1 };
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
    return k >= ObjectKind::YellowOrb && k <= ObjectKind::TriggerOrb;
}

inline bool isSupportLandingKind(ObjectKind k) noexcept {
    return k == ObjectKind::Solid
        || k == ObjectKind::Breakable
        || k == ObjectKind::Slope
        || (k >= ObjectKind::YellowPad && k <= ObjectKind::SpiderPad);
}

inline bool isPortalKind(ObjectKind k) noexcept {
    return k >= ObjectKind::PortalCube && k <= ObjectKind::PortalTeleport;
}

inline bool pointNearBounds(float px, float py, float r, Rect const& b) noexcept {
    return (px + r >= b.minX) && (px - r <= b.maxX)
        && (py + r >= b.minY) && (py - r <= b.maxY);
}

inline bool segmentIntersectsRect(Vec2 a, Vec2 b, Rect const& r) noexcept {
    if (std::max(a.x, b.x) < r.minX || std::min(a.x, b.x) > r.maxX
        || std::max(a.y, b.y) < r.minY || std::min(a.y, b.y) > r.maxY) {
        return false;
    }
    float t0 = 0.f;
    float t1 = 1.f;
    float const dx = b.x - a.x;
    float const dy = b.y - a.y;
    auto clip = [&](float p, float q) noexcept -> bool {
        if (std::abs(p) < 1e-6f) {
            return q >= 0.f;
        }
        float const t = q / p;
        if (p < 0.f) {
            if (t > t1) return false;
            if (t > t0) t0 = t;
        } else {
            if (t < t0) return false;
            if (t < t1) t1 = t;
        }
        return true;
    };
    return clip(-dx, a.x - r.minX)
        && clip( dx, r.maxX - a.x)
        && clip(-dy, a.y - r.minY)
        && clip( dy, r.maxY - a.y);
}

inline bool pathIntersectsExpandedRect(std::vector<Vec2> const& pts, Rect const& box, float pad) noexcept {
    if (pts.empty()) return false;
    Rect const exp = box.expanded(pad);
    if (pts.size() == 1) {
        return pts[0].x >= exp.minX && pts[0].x <= exp.maxX
            && pts[0].y >= exp.minY && pts[0].y <= exp.maxY;
    }
    for (size_t i = 1; i < pts.size(); ++i) {
        if (segmentIntersectsRect(pts[i - 1], pts[i], exp)) {
            return true;
        }
    }
    return false;
}

inline float distPointToSeg2(float px, float py, Vec2 a, Vec2 b) noexcept {
    float const vx = b.x - a.x;
    float const vy = b.y - a.y;
    float const len2 = vx * vx + vy * vy;
    if (len2 < 1e-4f) {
        float const dx = px - a.x;
        float const dy = py - a.y;
        return dx * dx + dy * dy;
    }
    float const t = std::clamp(((px - a.x) * vx + (py - a.y) * vy) / len2, 0.f, 1.f);
    float const cx = a.x + t * vx;
    float const cy = a.y + t * vy;
    float const dx = px - cx;
    float const dy = py - cy;
    return dx * dx + dy * dy;
}

inline void mergeDualGroupEffects(SimState& a, SimState& b) noexcept {
    auto mergeOne = [](SimState& dst, SimState const& src) noexcept {
        for (uint8_t si = 0; si < src.groupEffectCount; ++si) {
            ActiveGroupEffect const& se = src.groupEffects[si];
            bool found = false;
            for (uint8_t di = 0; di < dst.groupEffectCount; ++di) {
                ActiveGroupEffect& de = dst.groupEffects[di];
                if (de.groupId == se.groupId && de.moveX == se.moveX && de.moveY == se.moveY) {
                    if (se.moveX == 0 && se.moveY == 0) {
                        de.disabled = se.disabled;
                    } else if (se.elapsed > de.elapsed) {
                        de.elapsed = se.elapsed;
                    }
                    found = true;
                    break;
                }
            }
            if (!found) {
                if (dst.groupEffectCount < SimState::kMaxGroupEffects) {
                    dst.groupEffects[dst.groupEffectCount++] = se;
                } else {
                    for (uint8_t k = 1; k < SimState::kMaxGroupEffects; ++k) {
                        dst.groupEffects[k - 1] = dst.groupEffects[k];
                    }
                    dst.groupEffects[SimState::kMaxGroupEffects - 1] = se;
                }
            }
        }
    };
    mergeOne(a, b);
    mergeOne(b, a);
}

inline bool isBarrierKindForSwitch(ObjectKind k) noexcept {
    return k == ObjectKind::Solid
        || k == ObjectKind::Breakable
        || k == ObjectKind::Hazard
        || k == ObjectKind::Slope
        || k == ObjectKind::HazardSlope;
}

} // namespace

void LivePlanner::reset() noexcept {
    m_lastDecision = false;
    m_hasCommittedAction = false;
    m_hasCachedPlan = false;
    m_cachedStepDt = kFramePerfectDt;
    m_cachedSchedule.clear();
}

bool LivePlanner::hasNearbyOrb(
    SimState const& state,
    std::span<WorldObject const> objects
) noexcept {
    // Dynamic speed-scaled orb window (~0.32s ahead -> 184u at 4x speed for Acu / LIMBO / Zodiac chains!).
    float const ahead = std::max(115.f, PhysicsSim::horizontalSpeed(state) * 0.32f);
    float minX = state.goingLeft ? (state.x - ahead) : (state.x - 25.f);
    float maxX = state.goingLeft ? (state.x + 25.f) : (state.x + ahead);
    for (auto const& obj : objects) {
        if (!isOrbKind(obj.kind)) continue;
        if (obj.hitbox.maxX >= minX && obj.hitbox.minX <= maxX) {
            return true;
        }
    }
    return false;
}

int LivePlanner::stateBucketKey(BeamNode const& node, bool finePrecision) noexcept {
    SimState const& state = node.state;
    bool const isWave = (state.mode == PlayerMode::Wave);
    bool const isShip = (state.mode == PlayerMode::Ship);
    bool const isBallOrSpider = (state.mode == PlayerMode::Ball || state.mode == PlayerMode::Spider);
    bool const isUFO = (state.mode == PlayerMode::UFO);
    bool const isSwing = (state.mode == PlayerMode::Swing);
    bool const isRobot = (state.mode == PlayerMode::Robot);
    float const yStep = finePrecision
        ? ((isWave || state.isDashing) ? 2.f : 3.f)
        : (state.isDashing ? 4.f : (isWave ? 6.f : (isBallOrSpider ? 8.f : ((isShip || isUFO || isSwing) ? 12.f : (isRobot ? 14.f : 11.f)))));
    int yBucket = static_cast<int>(std::floor(state.y / yStep));
    // Use std::round for vy so vy == 0 sits centered in bucket 0 (prevents vy=-1 from trapping
    // accelerating Ship/UFO/Swing dives inside the same bucket as level flight!).
    // In 240Hz precision mode, 1 single 240Hz tick separates two jump parabolas by Δvy = g/240 = 11.6 u/s,
    // so vyStep = 10.f guarantees adjacent 240 FPS jump timings NEVER collide & evict each other at the apex!
    // For Ball/Spider in Pass 1, vyStep = 42.f prevents adjacent flip/teleport timings from merging!
    float const vyStep = finePrecision
        ? (isShip ? 12.f : 10.f)
        : (isShip ? 38.f : (isBallOrSpider ? 42.f : ((isUFO || isSwing) ? 55.f : (isRobot ? 120.f : 90.f))));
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
            ? (finePrecision
                ? std::clamp(static_cast<int>(state.robotBoostProgress * 4.f), 1, 6)
                : (state.robotBoostProgress < 0.75f ? 1 : 2))
            : 0;
        flags |= (boostPhase << 8)
            | (state.holding ? 2048 : 0)
            | (state.jumpBuffered ? 4096 : 0);
    } else if (isUFO || isSwing) {
        // UFO jumps & Swing flips trigger on rising edge only (holding matters, jumpBuffered does not).
        flags |= (state.holding ? 256 : 0);
    } else if (!isShip) {
        flags |= (state.holding ? 256 : 0)
            | (state.jumpBuffered ? 512 : 0);
    }
    uint32_t actHash = static_cast<uint32_t>(node.activated.count & 7u);
    for (size_t ai = 0; ai < node.activated.count; ++ai) {
        actHash ^= static_cast<uint32_t>(node.activated.ids[ai]) * 2654435761u;
    }
    flags |= (static_cast<int>(actHash & 15u) << 13);
    int key = (yBucket * 73856093) ^ (vyBucket * 19349663) ^ (flags * 83492791);
    if (state.groupEffectCount > 0) {
        uint32_t trigHash = static_cast<uint32_t>(state.groupEffectCount) * 0x9e3779b1u;
        for (uint8_t gi = 0; gi < state.groupEffectCount; ++gi) {
            trigHash ^= static_cast<uint32_t>(state.groupEffects[gi].groupId) * 2246822519u;
        }
        key ^= static_cast<int>(trigHash);
    }
    if (node.hasDual) {
        bool const dualWave = (node.dualState.mode == PlayerMode::Wave);
        float const dYStep = finePrecision ? (dualWave ? 2.f : 3.f) : (dualWave ? 8.f : 14.f);
        float const dVyStep = finePrecision ? 10.f : 90.f;
        int dualYBucket = static_cast<int>(std::floor(node.dualState.y / dYStep));
        int dualVyBucket = dualWave
            ? (node.dualState.holding ? 1 : 0)
            : static_cast<int>(std::round(node.dualState.vy / dVyStep));
        int dualFlags = (static_cast<int>(node.dualState.mode) & 7)
            | (node.dualState.upsideDown ? 8 : 0)
            | (node.dualState.onGround ? 16 : 0)
            | (node.dualState.holding ? 32 : 0)
            | (node.dualState.jumpBuffered ? 64 : 0)
            | (node.dualState.mini ? 128 : 0)
            | (node.dualState.isDashing ? 256 : 0)
            | (static_cast<int>(node.dualActivated.count & 7u) << 9);
        uint32_t dualHash = (static_cast<uint32_t>(dualYBucket) * 2654435761u)
            ^ (static_cast<uint32_t>(dualVyBucket) * 2246822519u)
            ^ (static_cast<uint32_t>(dualFlags) * 3266489917u);
        key ^= static_cast<int>(dualHash);
    }
    return key;
}

float LivePlanner::evaluateNode(
    BeamNode& node,
    float horizonSec,
    BandInfo const& band,
    std::span<DeathZone const> deathZones,
    MemorySlice const* memory
) noexcept {
    node.lessonPenalty = 0.f;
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

    // 1b. Universal Vertical Escape / Pit-Fall Awareness (both UPWARD sky-escape & DOWNWARD pit-fall!):
    //     - Upside-down rising above every object in `playBandTopY` -> doomed to sky-kill ceiling.
    //     - Normal-gravity plunging below every landable support surface `playBandBotY` when hazards
    //       or an elevated abyss sit below -> doomed to floor spikes or endless void fall!
    auto penalizeVerticalEscape = [&](SimState const& st) noexcept {
        if (!st.alive || st.hasCeiling || st.isDashing || !isGroundedJumpMode(st.mode)) return;

        // Upward Sky-Escape Doom Guard (ToE2 77% upside-down BlueOrb & custom levels)
        if (st.upsideDown && st.vy > 40.f) {
            float excess = st.y - (band.playBandTopY + 55.f);
            if (excess > 0.f) {
                if (excess >= 135.f) {
                    score -= 18000.f;
                } else {
                    score -= 28.f * excess + 0.7f * excess * excess;
                }
            }
            return;
        }

        // Downward Pit-Fall / Abyss Awareness (elevated platforms, slopes over spikes, high-Y custom levels!):
        // Uses `pitRefY = min(playBandBotY, startY)` so a ground-floor player under high ceiling
        // walls/pillars (e.g. Dual Ship ceilings) is NEVER falsely flagged for returning to the floor!
        if (!st.upsideDown && !st.onGround && st.vy < -120.f
            && band.hasSupportObj && band.pitRefY > kGroundFloorY + 95.f) {
            float dropBelow = (band.pitRefY - 20.f) - st.y;
            if (dropBelow > 0.f) {
                if (dropBelow >= 115.f) {
                    score -= 12000.f;
                } else {
                    score -= 24.f * dropBelow + 0.55f * dropBelow * dropBelow;
                }
            }
        }
    };
    penalizeVerticalEscape(node.state);
    if (node.hasDual) {
        penalizeVerticalEscape(node.dualState);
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

    // 5. Corridor centering & smooth velocity control ONLY for continuous flying modes (Ship / Wave / UFO / Swing).
    //    NEVER pull Ball or Spider toward mid-air (previously spanPull=42 penalized Ball for rolling
    //    on the floor/ceiling and triggered suicidal mid-air flips near the lookahead horizon!).
    if (node.state.hasCeiling && node.state.ceilingY > node.state.floorY + 30.f
        && (isWave || isShip || isUfoOrSwing)) {
        float midY = 0.5f * (node.state.floorY + node.state.ceilingY);
        float halfSpan = std::max(0.5f * (node.state.ceilingY - node.state.floorY), 30.f);
        float normDist = std::abs(node.state.y - midY) / halfSpan;
        float spanPull = isWave ? 8.f : (isShip ? 12.f : 14.f);
        score -= normDist * spanPull;

        if (node.state.mode == PlayerMode::Ship || node.state.mode == PlayerMode::Swing) {
            score -= std::abs(node.state.vy) * 0.085f;
        }
    }

    // 6. Escalating real-engine DeathZone avoidance (continuous segment-checked for BOTH P1 & Dual P2
    //    with O(1) path-AABB pre-rejection so 3x/4x speed trajectories never step over a death zone!).
    if (!deathZones.empty() && node.pathCount > 0) {
        for (auto const& dz : deathZones) {
            float const r = (dz.weight >= 3) ? 26.f : 18.f;
            float const r2 = r * r;
            if (pointNearBounds(dz.x, dz.y, r, node.pathBounds)) {
                for (uint8_t i = 0; i < node.pathCount; ++i) {
                    float const d2 = (i > 0)
                        ? distPointToSeg2(dz.x, dz.y, node.path[i - 1], node.path[i])
                        : ((node.path[i].x - dz.x) * (node.path[i].x - dz.x)
                            + (node.path[i].y - dz.y) * (node.path[i].y - dz.y));
                    if (d2 < r2) {
                        bool const holdAtImpact = node.pathHolding(i);
                        float penalty = (holdAtImpact == dz.wasHolding) ? 420.f : 140.f;
                        if (dz.weight >= 4) {
                            penalty *= 2.5f;
                        }
                        float const totalP = penalty * static_cast<float>(std::min(dz.weight, 6));
                        score -= totalP;
                        node.lessonPenalty += totalP;
                        break;
                    }
                }
            }
            if (node.dualPathCount > 0 && pointNearBounds(dz.x, dz.y, r, node.dualPathBounds)) {
                for (uint8_t i = 0; i < node.dualPathCount; ++i) {
                    float const d2 = (i > 0)
                        ? distPointToSeg2(dz.x, dz.y, node.dualPath[i - 1], node.dualPath[i])
                        : ((node.dualPath[i].x - dz.x) * (node.dualPath[i].x - dz.x)
                            + (node.dualPath[i].y - dz.y) * (node.dualPath[i].y - dz.y));
                    if (d2 < r2) {
                        bool const holdAtImpact = node.dualPathHolding(i);
                        float penalty = (holdAtImpact == dz.wasHolding) ? 420.f : 140.f;
                        if (dz.weight >= 4) penalty *= 2.5f;
                        float const totalP = penalty * static_cast<float>(std::min(dz.weight, 6));
                        score -= totalP;
                        node.lessonPenalty += totalP;
                        break;
                    }
                }
            } else if (node.hasDual) {
                float dx2 = node.dualState.x - dz.x;
                float dy2 = node.dualState.y - dz.y;
                if (dx2 * dx2 + dy2 * dy2 < r2) {
                    float penalty = (node.lastAction == dz.wasHolding) ? 420.f : 140.f;
                    if (dz.weight >= 4) penalty *= 2.5f;
                    float const totalP = penalty * static_cast<float>(std::min(dz.weight, 6));
                    score -= totalP;
                    node.lessonPenalty += totalP;
                }
            }
        }
    }

    // 8. Persistent LevelMemory guidance (BOTH Live AI & Hybrid Mode, P1 & Dual P2!):
    //    - Segment-continuous Causal DeathLesson credit assignment (0.08s..0.88s upstream trace):
    //      never skips a learned death circle at 3x/4x speed, and shifts route on the VERY NEXT try!
    //    - Strongly steer away from backpropagated dead-end memory corridors BEFORE entering the fork!
    //    - Reward following memorized verified safe waypoints.
    //    - Strongly avoid clicking proven fake/trap orbs!
    if (memory && !memory->empty()) {
        if (node.pathCount > 0) {
            float lessonPenaltyTotal = 0.f;
            if (!memory->deathLessons.empty()) {
                static constexpr float kApproachDecay[DeathLesson::kMaxApproach] = {
                    0.85f, 0.65f, 0.48f, 0.34f, 0.24f, 0.16f
                };
                for (auto const& lesson : memory->deathLessons) {
                    uint8_t const lessonMode = static_cast<uint8_t>(lesson.mode);
                    float const weightF = static_cast<float>(std::min(lesson.failCount, 6));
                    float const deathR = 18.f + static_cast<float>(std::min(lesson.failCount, 4)) * 2.0f;
                    float const deathR2 = deathR * deathR;

                    if (pointNearBounds(lesson.deathX, lesson.deathY, deathR, node.pathBounds)) {
                        for (uint8_t i = 0; i < node.pathCount; ++i) {
                            if (node.pathMode[i] != lessonMode || node.pathUpsideDown(i) != lesson.upsideDown) {
                                continue;
                            }
                            bool const segSameMode = (i > 0)
                                && (node.pathMode[i - 1] == lessonMode)
                                && (node.pathUpsideDown(i - 1) == lesson.upsideDown);
                            float const d2 = segSameMode
                                ? distPointToSeg2(lesson.deathX, lesson.deathY, node.path[i - 1], node.path[i])
                                : ((node.path[i].x - lesson.deathX) * (node.path[i].x - lesson.deathX)
                                    + (node.path[i].y - lesson.deathY) * (node.path[i].y - lesson.deathY));
                            if (d2 < deathR2) {
                                bool const sameHold = (node.pathHolding(i) == lesson.wasHolding)
                                    || (segSameMode && node.pathHolding(i - 1) == lesson.wasHolding);
                                lessonPenaltyTotal += (sameHold ? 750.f : 360.f) * weightF;
                                break;
                            }
                        }
                    }

                    if (node.dualPathCount > 0 && pointNearBounds(lesson.deathX, lesson.deathY, deathR, node.dualPathBounds)) {
                        for (uint8_t i = 0; i < node.dualPathCount; ++i) {
                            if (node.dualPathMode[i] != lessonMode || node.dualPathUpsideDown(i) != lesson.upsideDown) {
                                continue;
                            }
                            bool const segSameMode = (i > 0)
                                && (node.dualPathMode[i - 1] == lessonMode)
                                && (node.dualPathUpsideDown(i - 1) == lesson.upsideDown);
                            float const d2 = segSameMode
                                ? distPointToSeg2(lesson.deathX, lesson.deathY, node.dualPath[i - 1], node.dualPath[i])
                                : ((node.dualPath[i].x - lesson.deathX) * (node.dualPath[i].x - lesson.deathX)
                                    + (node.dualPath[i].y - lesson.deathY) * (node.dualPath[i].y - lesson.deathY));
                            if (d2 < deathR2) {
                                bool const sameHold = (node.dualPathHolding(i) == lesson.wasHolding)
                                    || (segSameMode && node.dualPathHolding(i - 1) == lesson.wasHolding);
                                lessonPenaltyTotal += (sameHold ? 750.f : 360.f) * weightF;
                                break;
                            }
                        }
                    } else if (node.hasDual
                        && node.dualState.mode == lesson.mode
                        && node.dualState.upsideDown == lesson.upsideDown) {
                        float dx2 = node.dualState.x - lesson.deathX;
                        float dy2 = node.dualState.y - lesson.deathY;
                        if (dx2 * dx2 + dy2 * dy2 < deathR2) {
                            bool const sameHold = (node.lastAction == lesson.wasHolding);
                            lessonPenaltyTotal += (sameHold ? 750.f : 360.f) * weightF;
                        }
                    }

                    // Upstream credit assignment: discourage repeating the exact approach (x, y, hold)
                    // up to 0.88s before death so Live AI & Hybrid Mode pivot early on the next attempt!
                    constexpr float kAppR = 18.f;
                    constexpr float kAppR2 = kAppR * kAppR;
                    for (uint8_t k = 0; k < lesson.approachCount && k < DeathLesson::kMaxApproach; ++k) {
                        auto const& ap = lesson.approach[k];
                        if (pointNearBounds(ap.x, ap.y, kAppR, node.pathBounds)) {
                            for (uint8_t i = 0; i < node.pathCount; ++i) {
                                if (node.pathMode[i] != lessonMode || node.pathUpsideDown(i) != lesson.upsideDown) {
                                    continue;
                                }
                                bool const segSameMode = (i > 0)
                                    && (node.pathMode[i - 1] == lessonMode)
                                    && (node.pathUpsideDown(i - 1) == lesson.upsideDown);
                                bool const matchedHold = (node.pathHolding(i) == ap.holding)
                                    || (segSameMode && node.pathHolding(i - 1) == ap.holding);
                                if (!matchedHold) continue;
                                float const d2 = segSameMode
                                    ? distPointToSeg2(ap.x, ap.y, node.path[i - 1], node.path[i])
                                    : ((node.path[i].x - ap.x) * (node.path[i].x - ap.x)
                                        + (node.path[i].y - ap.y) * (node.path[i].y - ap.y));
                                if (d2 < kAppR2) {
                                    lessonPenaltyTotal += kApproachDecay[k] * 420.f * weightF;
                                    break;
                                }
                            }
                        }
                        if (node.dualPathCount > 0 && pointNearBounds(ap.x, ap.y, kAppR, node.dualPathBounds)) {
                            for (uint8_t i = 0; i < node.dualPathCount; ++i) {
                                if (node.dualPathMode[i] != lessonMode || node.dualPathUpsideDown(i) != lesson.upsideDown) {
                                    continue;
                                }
                                bool const segSameMode = (i > 0)
                                    && (node.dualPathMode[i - 1] == lessonMode)
                                    && (node.dualPathUpsideDown(i - 1) == lesson.upsideDown);
                                bool const matchedHold = (node.dualPathHolding(i) == ap.holding)
                                    || (segSameMode && node.dualPathHolding(i - 1) == ap.holding);
                                if (!matchedHold) continue;
                                float const d2 = segSameMode
                                    ? distPointToSeg2(ap.x, ap.y, node.dualPath[i - 1], node.dualPath[i])
                                    : ((node.dualPath[i].x - ap.x) * (node.dualPath[i].x - ap.x)
                                        + (node.dualPath[i].y - ap.y) * (node.dualPath[i].y - ap.y));
                                if (d2 < kAppR2) {
                                    lessonPenaltyTotal += kApproachDecay[k] * 420.f * weightF;
                                    break;
                                }
                            }
                        }
                    }
                }
            }
            float const clampedLessonP = std::min(lessonPenaltyTotal, 4500.f);
            score -= clampedLessonP;
            node.lessonPenalty += clampedLessonP;

            float maxBacktrackPenalty = 0.f;
            float nonBacktrackDangerTotal = 0.f;
            for (auto const& dz : memory->dangerZones) {
                float const r2 = dz.radius * dz.radius;
                bool hitDanger = false;
                if (pointNearBounds(dz.x, dz.y, dz.radius, node.pathBounds)) {
                    for (uint8_t i = 0; i < node.pathCount; ++i) {
                        float const d2 = (i > 0)
                            ? distPointToSeg2(dz.x, dz.y, node.path[i - 1], node.path[i])
                            : ((node.path[i].x - dz.x) * (node.path[i].x - dz.x)
                                + (node.path[i].y - dz.y) * (node.path[i].y - dz.y));
                        if (d2 < r2) {
                            hitDanger = true;
                            break;
                        }
                    }
                }
                if (!hitDanger && node.dualPathCount > 0 && pointNearBounds(dz.x, dz.y, dz.radius, node.dualPathBounds)) {
                    for (uint8_t i = 0; i < node.dualPathCount; ++i) {
                        float const d2 = (i > 0)
                            ? distPointToSeg2(dz.x, dz.y, node.dualPath[i - 1], node.dualPath[i])
                            : ((node.dualPath[i].x - dz.x) * (node.dualPath[i].x - dz.x)
                                + (node.dualPath[i].y - dz.y) * (node.dualPath[i].y - dz.y));
                        if (d2 < r2) {
                            hitDanger = true;
                            break;
                        }
                    }
                }
                if (hitDanger) {
                    if (dz.fromBacktrack) {
                        // Flat max penalty per path (NOT stacking across consecutive breadcrumbs):
                        // - Real memory forks (LIMBO / Deadlocked 95% / Sonic Wave): clean alternate fork
                        //   wins decisively by 4,600..6,700 pts!
                        // - Single-corridor tunnels (Bloodbath / Slaughterhouse straight-fly): every path
                        //   through the tunnel pays the same flat cost -> ZERO incentive to hug wall spikes!
                        float p = 4600.f + 350.f * static_cast<float>(std::min(dz.weight, 6));
                        if (p > maxBacktrackPenalty) maxBacktrackPenalty = p;
                    } else {
                        nonBacktrackDangerTotal += 180.f * static_cast<float>(std::min(dz.weight, 6));
                    }
                }
            }
            // Cap non-backtrack single-corridor danger stacking so repeated precision deaths in
            // one narrow tunnel (e.g. Amethyst 0-2%) can NEVER outweigh genuine survival or route memory!
            float const totalDangerP = maxBacktrackPenalty + std::min(nonBacktrackDangerTotal, 1400.f);
            score -= totalDangerP;
            node.lessonPenalty += totalDangerP;

            float safeBonusTotal = 0.f;
            constexpr float kSafeWpRadius = 44.f;
            constexpr float kSafeWpRadius2 = kSafeWpRadius * kSafeWpRadius;
            for (auto const& wp : memory->safeWaypoints) {
                if (!pointNearBounds(wp.x, wp.y, kSafeWpRadius, node.pathBounds)) continue;
                for (uint8_t i = 0; i < node.pathCount; ++i) {
                    float const d2 = (i > 0)
                        ? distPointToSeg2(wp.x, wp.y, node.path[i - 1], node.path[i])
                        : ((node.path[i].x - wp.x) * (node.path[i].x - wp.x)
                            + (node.path[i].y - wp.y) * (node.path[i].y - wp.y));
                    if (d2 < kSafeWpRadius2) {
                        safeBonusTotal += 65.f * static_cast<float>(std::min(wp.confidence, 4));
                        break;
                    }
                }
            }
            score += std::min(safeBonusTotal, 520.f);
        }

        for (int trapId : memory->trapOrbIds) {
            if (node.activated.contains(trapId)
                || (node.hasDual && node.dualActivated.contains(trapId))) {
                score -= 3800.f;
                node.lessonPenalty += 3800.f;
            }
        }
    }

    return score;
}

void LivePlanner::probeBallisticFall(
    BeamNode& node,
    std::span<WorldObject const> sortedObjects,
    BandInfo const& band,
    bool useSpatialSlice
) noexcept {
    // Zero-branch ballistic fall-landing probe (+1.20s beyond the planning horizon!):
    // Lets the AI SEE exactly where a falling trajectory lands (floor spikes, lower spike-block,
    // sawblade, or bottomless abyss) EVEN WHEN impact occurs well past `horizonSec`!
    auto probeSingle = [&](SimState const& startSt, ActivatedSet const& startAct, bool isP2) noexcept {
        if (!startSt.alive || startSt.onGround || startSt.isDashing || !isGroundedJumpMode(startSt.mode)) {
            return;
        }

        constexpr float kProbeDt = 1.0f / 30.0f;
        constexpr int kMaxProbeSteps = 36; // +1.20s additional ballistic lookahead!

        SimState probe = startSt;
        ActivatedSet probeAct = startAct;
        bool passedOrb = false;
        int groundVerifySteps = 0;

        // Cache zero-copy X-window across ~4..6 consecutive probe steps (eliminates ~30 binary searches
        // and ~36 WorldObject vector copies per frontier node!).
        std::span<WorldObject const> slice = sortedObjects;
        bool sliceValid = false;
        float sliceCoverLo = 0.f;
        float sliceCoverHi = -1.f;

        for (int i = 0; i < kMaxProbeSteps; ++i) {
            // Stop cleanly if the ballistic arc exits the scanned lookahead X window (unknown terrain),
            // AFTER checking if it has already escaped into open sky or plunged far below the play band!
            if (band.maxAheadObjX > band.minAheadObjX) {
                bool const exitedAhead = (!probe.goingLeft && probe.x > band.maxAheadObjX + 45.f)
                    || (probe.goingLeft && probe.x < band.minAheadObjX - 45.f);
                if (exitedAhead) {
                    if (!passedOrb && !probe.hasCeiling) {
                        if (probe.upsideDown && probe.y > band.playBandTopY + 110.f && probe.vy > 40.f) {
                            node.fallDoomed = true;
                            node.score -= 14000.f;
                        } else if (!probe.upsideDown && band.hasSupportObj
                            && band.pitRefY > kGroundFloorY + 95.f
                            && probe.y < band.pitRefY - 110.f
                            && probe.vy < -150.f) {
                            node.fallDoomed = true;
                            node.score -= 12000.f;
                        }
                    }
                    return;
                }
            }

            if (useSpatialSlice && (!sliceValid || probe.x < sliceCoverLo || probe.x > sliceCoverHi)) {
                float const stepTravel = PhysicsSim::horizontalSpeed(probe) * kProbeDt;
                float const winSpan = std::max(96.f, stepTravel * 5.0f);
                float const coverLo = probe.goingLeft ? (probe.x - winSpan) : (probe.x - 16.f);
                float const coverHi = probe.goingLeft ? (probe.x + 16.f) : (probe.x + winSpan);
                float const margin = stepTravel + 36.f;
                float const sMinX = coverLo - margin - band.maxObjWidth - band.maxMoveMarginX;
                float const sMaxX = coverHi + margin + band.maxMoveMarginX;
                auto itBegin = std::lower_bound(
                    sortedObjects.begin(), sortedObjects.end(),
                    sMinX,
                    [](WorldObject const& o, float val) { return o.hitbox.minX < val; }
                );
                auto itEnd = std::upper_bound(
                    itBegin, sortedObjects.end(),
                    sMaxX,
                    [](float val, WorldObject const& o) { return val < o.hitbox.minX; }
                );
                ptrdiff_t const spanCount = itEnd - itBegin;
                if (spanCount <= 48) {
                    slice = sortedObjects.subspan(
                        static_cast<size_t>(itBegin - sortedObjects.begin()),
                        static_cast<size_t>(spanCount)
                    );
                } else {
                    m_depthObjs.clear();
                    float const backEdge = coverLo - margin;
                    for (auto it = itBegin; it != itEnd; ++it) {
                        if (it->hitbox.maxX + band.maxMoveMarginX < backEdge) continue;
                        m_depthObjs.push_back(*it);
                    }
                    slice = m_depthObjs;
                }
                sliceCoverLo = coverLo;
                sliceCoverHi = coverHi;
                sliceValid = true;
            }

            // Detect whether this fall passes through any unactivated orb that could save the player!
            Rect pBox = PhysicsSim::outerRect(probe);
            for (auto const& o : slice) {
                bool const usedByPlayer = isP2 ? o.alreadyActivatedP2 : o.alreadyActivated;
                if (isOrbKind(o.kind)
                    && !usedByPlayer
                    && !probeAct.contains(o.uniqueId)
                    && pBox.intersects(o.hitbox)) {
                    passedOrb = true;
                    break;
                }
            }

            PhysicsSim::step(probe, false, kProbeDt, slice, probeAct, 0.f, isP2);

            if (!probe.alive) {
                if (!passedOrb) {
                    node.fallDoomed = true;
                    node.score -= 15000.f;
                } else {
                    // Fall can potentially be saved by clicking a mid-air orb; still prefer solid landing.
                    node.score -= 650.f;
                }
                return;
            }

            // Entered a flying/vehicle portal safely -> no longer a helpless ballistic fall.
            if (probe.mode != startSt.mode && !isGroundedJumpMode(probe.mode)) {
                return;
            }

            if (probe.onGround) {
                float const half = PhysicsSim::outerHalfSize(probe);
                bool const landedOnGroundWithSpikes = !probe.upsideDown
                    && probe.y <= kGroundFloorY + half + 3.f
                    && band.hasFloorHazards;
                if (landedOnGroundWithSpikes && groundVerifySteps < 3) {
                    // Take 3 quick ground steps (0.10s) to confirm we didn't land right in front of floor spikes!
                    ++groundVerifySteps;
                    continue;
                }
                return; // Confirmed safe landing!
            }
        }

        // Still airborne after +1.20s of pure free-fall: check if falling into bottomless void or open sky!
        if (!passedOrb && !probe.hasCeiling) {
            if (!probe.upsideDown && band.hasSupportObj
                && band.pitRefY > kGroundFloorY + 95.f
                && probe.y < band.pitRefY - 110.f
                && probe.vy < -150.f) {
                node.fallDoomed = true;
                node.score -= 12000.f;
            } else if (probe.upsideDown && probe.y > band.playBandTopY + 130.f && probe.vy > 40.f) {
                node.fallDoomed = true;
                node.score -= 14000.f;
            }
        }
    };

    probeSingle(node.state, node.activated, false);
    if (node.hasDual && !node.fallDoomed) {
        probeSingle(node.dualState, node.dualActivated, true);
    }
}

PlanResult LivePlanner::runBeamPass(
    SimState const& currentState,
    std::span<WorldObject const> sortedObjects,
    std::span<DeathZone const> deathZones,
    BotConfig const& config,
    SimState const* dualPartner,
    MemorySlice const* activeMemory,
    BandInfo const& band,
    bool useSpatialSlice,
    bool precision240Hz
) {
    PlanResult result{};
    bool const hasDual = (dualPartner != nullptr && dualPartner->alive);

    float const effFps = config.matchGameFps
        ? std::clamp(config.detectedGameFps, 30.f, 360.f)
        : 240.f;
    float const fineDt = 1.0f / effFps;
    float const pass1NormalDt = (effFps < 58.f) ? fineDt : kSimDt;
    float const pass1WaveDt = (effFps < 115.f) ? fineDt : kWaveSimDt;

    bool const waveHighRate = !precision240Hz && (
        (currentState.mode == PlayerMode::Wave)
        || (hasDual && dualPartner->mode == PlayerMode::Wave)
        || band.hasWavePortalSoon
    );
    bool const isShipMode = (currentState.mode == PlayerMode::Ship)
        || (hasDual && dualPartner->mode == PlayerMode::Ship);
    bool const tightWaveOrShip = waveHighRate
        ? (currentState.mini || currentState.playerSpeed >= 1.25f || (hasDual && dualPartner->mini))
        : isShipMode;
    float const baseSimDt = precision240Hz
        ? fineDt
        : (waveHighRate ? pass1WaveDt : pass1NormalDt);
    result.stepProgressUnitsF = 480.0f * baseSimDt;
    result.stepProgressUnits = std::max(1, static_cast<int>(std::lround(result.stepProgressUnitsF)));
    result.plannedFps = 1.0f / baseSimDt;
    result.precision240Hz = precision240Hz;

    float baseHorizon = precision240Hz
        ? std::clamp(config.lookaheadSeconds, 0.70f, 1.55f)
        : (waveHighRate
            ? std::clamp(config.lookaheadSeconds, 0.55f, 0.90f)
            : std::clamp(config.lookaheadSeconds, 0.6f, 2.4f));
    // At 0.5x slow speed (e.g. ToE2 77% or custom slow memory cubes), extend lookahead time
    // slightly so spatial lookahead distance stays generous (~465u) in BOTH Pass 1 and Pass 2!
    if (!waveHighRate && currentState.playerSpeed < 0.8f) {
        baseHorizon = std::min(precision240Hz ? 1.85f : 2.05f, baseHorizon * 1.22f);
    }
    float const horizonSec = baseHorizon;
    int const beamWidth = precision240Hz
        ? std::clamp(config.beamWidth, 12, hasDual ? 18 : 24)
        : std::clamp(config.beamWidth, 8, hasDual ? 24 : 64);

    m_frontier.clear();
    m_frontier.reserve(static_cast<size_t>(beamWidth) * 4);

    BeamNode root{};
    root.state = currentState;
    root.lastAction = currentState.holding;
    root.pushPath({ currentState.x, currentState.y }, currentState.holding, currentState.upsideDown, currentState.mode);
    if (hasDual) {
        root.hasDual = true;
        root.dualState = *dualPartner;
        root.pushDualPath({ dualPartner->x, dualPartner->y }, currentState.holding, dualPartner->upsideDown, dualPartner->mode);
    }
    m_frontier.push_back(root);

    m_deadBest.clear();
    m_deadBest.reserve(24);
    bool hasBestWaitDead = false;
    BeamNode bestWaitDead{};

    float elapsed = 0.f;
    int depth = 0;

    while (elapsed < horizonSec && !m_frontier.empty()) {
        int steps = 1;
        float stepDt = baseSimDt;
        int ticksPerSubstep = 1;

        if (precision240Hz) {
            PrecisionSegSpec spec = precisionSpecForDepth(depth, effFps);
            steps = spec.substeps;
            stepDt = spec.subDt;
            ticksPerSubstep = spec.ticksPerSubstep;
        } else {
            steps = segmentStepsForMode(depth, waveHighRate, tightWaveOrShip);
            stepDt = baseSimDt;
            ticksPerSubstep = 1;
        }

        float segDuration = static_cast<float>(steps) * stepDt;
        if (elapsed + segDuration > horizonSec) {
            steps = std::max(1, static_cast<int>(std::ceil((horizonSec - elapsed) / stepDt)));
            segDuration = static_cast<float>(steps) * stepDt;
        }

        // Build per-depth active object slice (typically ~8..18 objects instead of ~250!)
        // and extrapolate live velocity of moving boss lasers/blocks into this time slice.
        // Cap extrapolation to 0.14s and +-42u so brief high-speed GD Move triggers (e.g. Deadlocked
        // grp=21 dropping -60u in 0.116s at -517 u/s!) NEVER hallucinate platforms 284u off-screen!
        std::span<WorldObject const> stepObjects = sortedObjects;
        float const extT = std::min(elapsed + 0.5f * segDuration, 0.14f);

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
            float const sliceMinX = xLo - travel - band.maxObjWidth - band.maxMoveMarginX - 30.f;
            float const sliceMaxX = xHi + travel + band.maxMoveMarginX + 30.f;

            auto itBegin = std::lower_bound(
                sortedObjects.begin(), sortedObjects.end(),
                sliceMinX,
                [](WorldObject const& o, float val) { return o.hitbox.minX < val; }
            );
            if (!band.hasMoving) {
                // Zero-copy L1-resident subspan for static terrain (~90% of GD gameplay)!
                auto itEnd = std::upper_bound(
                    itBegin, sortedObjects.end(),
                    sliceMaxX,
                    [](float val, WorldObject const& o) { return val < o.hitbox.minX; }
                );
                ptrdiff_t const spanCount = itEnd - itBegin;
                if (spanCount <= 48) {
                    stepObjects = sortedObjects.subspan(
                        static_cast<size_t>(itBegin - sortedObjects.begin()),
                        static_cast<size_t>(spanCount)
                    );
                } else {
                    m_depthObjs.clear();
                    float const backEdge = xLo - travel - 30.f;
                    for (auto it = itBegin; it != itEnd; ++it) {
                        if (it->hitbox.maxX + band.maxMoveMarginX < backEdge) continue;
                        m_depthObjs.push_back(*it);
                    }
                    stepObjects = m_depthObjs;
                }
            } else {
                m_depthObjs.clear();
                float const backEdge = xLo - travel - 30.f;
                for (auto it = itBegin; it != sortedObjects.end(); ++it) {
                    if (it->hitbox.minX > sliceMaxX) break;
                    if (it->hitbox.maxX + band.maxMoveMarginX < backEdge) continue;
                    WorldObject o = *it;
                    if (o.vx != 0.f || o.vy != 0.f) {
                        float dx = std::clamp(o.vx * extT, -42.f, 42.f);
                        float dy = std::clamp(o.vy * extT, -42.f, 42.f);
                        o.hitbox.minX += dx;
                        o.hitbox.maxX += dx;
                        o.hitbox.minY += dy;
                        o.hitbox.maxY += dy;
                    }
                    m_depthObjs.push_back(o);
                }
                stepObjects = m_depthObjs;
            }
        } else if (band.hasMoving) {
            m_depthObjs.assign(sortedObjects.begin(), sortedObjects.end());
            for (auto& o : m_depthObjs) {
                if (o.vx != 0.f || o.vy != 0.f) {
                    float dx = std::clamp(o.vx * extT, -42.f, 42.f);
                    float dy = std::clamp(o.vy * extT, -42.f, 42.f);
                    o.hitbox.minX += dx;
                    o.hitbox.maxX += dx;
                    o.hitbox.minY += dy;
                    o.hitbox.maxY += dy;
                }
            }
            stepObjects = m_depthObjs;
        }

        m_nextFrontier.clear();
        m_nextFrontier.reserve(m_frontier.size() * 7 + 8);

        float const dtScale = stepDt / kSimDt;
        // Zero artificial hitbox padding in 240Hz Precision Pass so true 200/240 FPS 1-tick windows
        // (< 1.0u clearance!) are NEVER falsely closed!
        float const pad = precision240Hz ? 0.0f : ((depth < 4) ? 0.5f : 0.25f);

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
            bool const parentBall = (parent.state.mode == PlayerMode::Ball)
                || (parent.hasDual && parent.dualState.mode == PlayerMode::Ball);
            bool const parentSpider = (parent.state.mode == PlayerMode::Spider)
                || (parent.hasDual && parent.dualState.mode == PlayerMode::Spider);
            bool const parentRobot = (parent.state.mode == PlayerMode::Robot);
            bool orbNear = band.hasAnyOrb && (
                hasNearbyOrb(parent.state, stepObjects)
                || (parent.hasDual && hasNearbyOrb(parent.dualState, stepObjects))
            );

            // In 240Hz Precision mode at `steps == 4` (240Hz substeps depth 6..17 AND 120Hz depth 18..23):
            // - For Ship & Wave (when NOT dashing): expose 120-CPS (T,F,T,F)/(F,T,F,T) laser straight-fly!
            // - For Cube/Robot/Ball/Spider/UFO/Swing/Dash: expose ALL 4 exact single-substep edge offsets!
            bool const anyDashing = parent.state.isDashing
                || (parent.hasDual && parent.dualState.isDashing);
            bool const anyGrounded = parent.state.onGround
                || (parent.hasDual && parent.dualState.onGround);
            bool const parentBallOrGroundedSpider = parentBall || (parentSpider && anyGrounded);
            bool const anyGroundedMode = isGroundedJumpMode(parent.state.mode)
                || (parent.hasDual && isGroundedJumpMode(parent.dualState.mode));
            bool const anyTapCapable = isTapCapableMode(parent.state.mode, parent.state.onGround)
                || (parent.hasDual && isTapCapableMode(parent.dualState.mode, parent.dualState.onGround));

            bool const useExact4TickEdges = precision240Hz && (steps == 4);
            bool const useExact4StraightFlySpam = useExact4TickEdges && !anyDashing && (parentWave || parentShip);
            bool const allowExact4CrispTap = useExact4TickEdges && !useExact4StraightFlySpam
                && !parent.lastAction
                && (anyTapCapable || orbNear);
            bool const allowExact4DoubleTap = allowExact4CrispTap && (parentUfoOrSwing || parentBallOrGroundedSpider || orbNear);
            bool const allowOrbReclick4 = useExact4TickEdges && !useExact4StraightFlySpam
                && parent.lastAction && (orbNear || parentUfoOrSwing || parentBallOrGroundedSpider || anyDashing);

            // Dash release matrix MUST take priority over Ship/Wave pulse & UFO tap so a dashing Ship/Wave/UFO
            // explores exact release substeps (steps==2: FF,TT,TF,FT; steps>=3: FFF,TTT,TFF,TTF,FTF)!
            bool allowDashRelease4 = !useExact4TickEdges && anyDashing && parent.lastAction && (steps >= 2);
            bool allowPulse4 = !useExact4TickEdges && !allowDashRelease4 && (parentWave || parentShip) && (steps >= 2);
            bool allowTap4 = !useExact4TickEdges && !allowDashRelease4 && parentUfoOrSwing && (steps >= 2);
            bool allowRobotBoost4 = !useExact4TickEdges && !allowDashRelease4 && parentRobot && parent.state.robotBoosting
                && parent.lastAction && (steps >= 3);
            // Complete zero-blind-spot tap/buffer/reclick/dash-hold matrix for Orbs, Ball, AND grounded Spider!
            bool allowOrbChain = !useExact4TickEdges && !allowDashRelease4 && !allowPulse4 && !allowTap4 && !allowRobotBoost4
                && (orbNear || parentBallOrGroundedSpider) && (steps >= 2);
            bool allowGroundedDelayedTap = !useExact4TickEdges && !allowDashRelease4 && !allowPulse4 && !allowTap4 && !allowRobotBoost4 && !allowOrbChain
                && (steps >= 3)
                && !parent.lastAction
                && !parentRobot
                && anyGroundedMode
                && anyGrounded;
            bool allowTap = !useExact4TickEdges && !allowDashRelease4 && !allowPulse4 && !allowTap4 && !allowRobotBoost4 && !allowOrbChain && !allowGroundedDelayedTap
                && (steps >= 2)
                && (anyTapCapable
                    || (parentRobot && (parent.state.holding || parent.state.robotBoosting)));

            int numActions = 2;
            if (useExact4StraightFlySpam) {
                numActions = 6;
            } else if (useExact4TickEdges) {
                numActions = allowExact4DoubleTap ? 7 : ((allowExact4CrispTap || allowOrbReclick4) ? 6 : 5);
            } else if (allowDashRelease4) {
                numActions = (steps == 2) ? 4 : (orbNear ? 5 : 4);
            } else if (allowPulse4 || allowRobotBoost4) {
                numActions = 4;
            } else if (allowTap4) {
                if (!parent.lastAction) {
                    numActions = (steps >= 3) ? 5 : 4;
                } else {
                    numActions = (steps == 2) ? 3 : 4;
                }
            } else if (allowOrbChain) {
                if (!parent.lastAction) {
                    numActions = (steps >= 3) ? (band.hasDashOrb ? 7 : 6) : 4;
                } else {
                    numActions = (steps >= 3) ? 4 : 3;
                }
            } else if (allowGroundedDelayedTap) {
                numActions = 5;
            } else if (allowTap) {
                numActions = 3;
            }

            for (int actionIdx = 0; actionIdx < numActions; ++actionIdx) {
                m_nextFrontier.push_back(parent);
                BeamNode& child = m_nextFrontier.back();

                for (int s = 0; s < steps; ++s) {
                    bool input = false;
                    if (useExact4StraightFlySpam) {
                        // Extreme-Demon 240Hz straight-fly & 4x Mini-Wave micro-spam matrix:
                        // 0: FFFF, 1: TTTT, 2: TFTF (120 CPS straight-fly/spam), 3: FTFT (opposite phase),
                        // 4: smooth 2-tick half-pivot, 5: razor 1-tick edge!
                        if (actionIdx == 0)      input = false;
                        else if (actionIdx == 1) input = true;
                        else if (actionIdx == 2) input = ((s % 2) == 0);
                        else if (actionIdx == 3) input = ((s % 2) == 1);
                        else if (actionIdx == 4) input = parent.lastAction ? (s < 2) : (s >= 2);
                        else                     input = parent.lastAction ? (s < 1) : (s >= 1);
                    } else if (useExact4TickEdges) {
                        if (!parent.lastAction) {
                            // Exact 1-tick rising-edge matrix across 4 consecutive 240Hz/120Hz ticks:
                            // - For UFO/Swing (non-dashing): crisp 1-tick taps at every offset (TFFF, FTFF, FFTF, FFFT)
                            //   so a tap never stays held and locks out the next orb/UFO tap, plus TTTT & TFTF!
                            // - For Cube/Robot/Ball/Spider/Dash: FFFF, TTTT, FTTT, FFTT, FFFT, TFFF, TFTF!
                            if (parentUfoOrSwing && !anyDashing) {
                                if (actionIdx == 0)      input = false;
                                else if (actionIdx == 1) input = (s == 0);
                                else if (actionIdx == 2) input = (s == 1);
                                else if (actionIdx == 3) input = (s == 2);
                                else if (actionIdx == 4) input = (s == 3);
                                else if (actionIdx == 5) input = true;
                                else                     input = (s == 0 || s == 2);
                            } else {
                                if (actionIdx == 0)      input = false;
                                else if (actionIdx == 1) input = true;
                                else if (actionIdx == 2) input = (s >= 1);
                                else if (actionIdx == 3) input = (s >= 2);
                                else if (actionIdx == 4) input = (s >= 3);
                                else if (actionIdx == 5) input = (s == 0);
                                else                     input = (s == 0 || s == 2);
                            }
                        } else {
                            // Exact 1-tick falling-edge matrix across 4 consecutive 240Hz ticks:
                            // 0: FFFF (cut tick 0), 1: TTTT, 2: TFFF (cut tick 1), 3: TTFF (cut tick 2),
                            // 4: TTTF (cut tick 3), + 5: FTFF (1-tick release & immediate orb reclick!)
                            if (actionIdx == 0)      input = false;
                            else if (actionIdx == 1) input = true;
                            else if (actionIdx == 2) input = (s < 1);
                            else if (actionIdx == 3) input = (s < 2);
                            else if (actionIdx == 4) input = (s < 3);
                            else                     input = (s == 1);
                        }
                    } else if (allowTap4) {
                        // Complete UFO / Swing tap matrix (ZERO step-2 blind spot!):
                        // steps==2 (!held): 0: FF, 1: TF, 2: FT, 3: TT
                        // steps>=3 (!held): 0: FFF, 1: TFF, 2: FTF, 3: FFT (step 2!), 4: TFT (double-tap!)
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
                                else if (actionIdx == 3) input = (s == 2);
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
                    } else if (allowDashRelease4) {
                        // Exact sub-segment Dash release matrix (plus release+reclick when an orb is near!):
                        // steps==2: 0: FF (release now), 1: TT (keep dashing), 2: TF (release step 1), 3: FT (release+reclick)
                        // steps>=3: 0: FFF, 1: TTT, 2: TFF, 3: TTF, 4: FTF (release+reclick next orb/dash!)
                        if (steps == 2) {
                            if (actionIdx == 0)      input = false;
                            else if (actionIdx == 1) input = true;
                            else if (actionIdx == 2) input = (s == 0);
                            else                     input = (s == 1);
                        } else {
                            if (actionIdx == 0)      input = false;
                            else if (actionIdx == 1) input = true;
                            else if (actionIdx == 2) input = (s == 0);
                            else if (actionIdx == 3) input = (s <= 1);
                            else                     input = (s == 1);
                        }
                    } else if (allowOrbChain) {
                        // Complete orb-chain + Ball/Spider + Dash-Orb hold matrix (ZERO blind spots!):
                        // steps>=3 (!held): 0: FFF, 1: TTT, 2: TFF, 3: FTF, 4: FFT, 5: TFT, 6: FTT (step-1 Dash hold!)
                        if (!parent.lastAction) {
                            if (steps == 2) {
                                if (actionIdx == 0)      input = false;
                                else if (actionIdx == 1) input = true;
                                else if (actionIdx == 2) input = (s == 0);
                                else                     input = (s == 1);
                            } else {
                                if (actionIdx == 0)      input = false;
                                else if (actionIdx == 1) input = true;
                                else if (actionIdx == 2) input = (s == 0);
                                else if (actionIdx == 3) input = (s == 1);
                                else if (actionIdx == 4) input = (s == 2);
                                else if (actionIdx == 5) input = (s == 0 || s == 2);
                                else                     input = (s >= 1); // FTT: enter Dash Orb on step 1 & keep holding!
                            }
                        } else {
                            if (actionIdx == 0)      input = false;
                            else if (actionIdx == 1) input = true;
                            else if (actionIdx == 2) input = (s == 1);
                            else                     input = (s == 2);
                        }
                    } else if (allowGroundedDelayedTap) {
                        // Grounded Cube/Ball/Spider full 5-action set (zero step-2 blind spot!):
                        // 0: F,F,F, 1: T,T,T (hold), 2: T,F,F (step 0), 3: F,T,F (step 1), 4: F,F,T (step 2!)
                        if (actionIdx == 0)      input = false;
                        else if (actionIdx == 1) input = true;
                        else if (actionIdx == 2) input = (s == 0);
                        else if (actionIdx == 3) input = (s == 1);
                        else                     input = (s == 2);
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
                                : ((stepMode == PlayerMode::UFO || stepMode == PlayerMode::Swing)
                                    ? 0.65f
                                    : ((stepMode == PlayerMode::Ball) ? 1.0f : 2.0f)));
                        child.stepActionPenalty += stepSwCost;
                    }
                    if (input && isGroundedJumpMode(stepMode)
                        && stepMode != PlayerMode::Robot
                        && !child.state.isDashing
                        && !(child.hasDual && child.dualState.isDashing)) {
                        child.stepActionPenalty += 1.4f * dtScale;
                    }
                    child.lastAction = input;
                    for (int rep = 0; rep < ticksPerSubstep; ++rep) {
                        child.pushAction(input);
                    }

                    bool const hadDualBeforeStep = child.hasDual;
                    StepMetrics m = PhysicsSim::step(
                        child.state,
                        input,
                        stepDt,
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
                            stepDt,
                            stepObjects,
                            child.dualActivated,
                            pad,
                            true
                        );
                        stepClearance = std::min(stepClearance, m2.nearestHazardDist);
                        if (m2.exitedDualPortal) {
                            dualExitedThisStep = true;
                        }
                        if (!child.dualState.alive) {
                            child.state.alive = false;
                        } else if (m.hitTriggerSwitch || m2.hitTriggerSwitch) {
                            mergeDualGroupEffects(child.state, child.dualState);
                        }
                        if (child.state.alive && child.dualState.alive && child.state.mode == child.dualState.mode) {
                            // Exact GD 2.2 GJBaseGameLayer::flipGravity symmetric-dual coupling:
                            // when both Dual players share the same gamemode (Cataclysm Dual Ship,
                            // Bloodbath, Zodiac, LIMBO), flipping one mirrors the partner to !flip!
                            if (m.flippedGravity && !m2.flippedGravity
                                && child.dualState.upsideDown == child.state.upsideDown) {
                                child.dualState.upsideDown = !child.state.upsideDown;
                                child.dualState.vy *= 0.5f;
                                child.dualState.onGround = false;
                            } else if (m2.flippedGravity && !m.flippedGravity
                                && child.state.upsideDown == child.dualState.upsideDown) {
                                child.state.upsideDown = !child.dualState.upsideDown;
                                child.state.vy *= 0.5f;
                                child.state.onGround = false;
                            }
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
                        child.pushDualPath({ child.dualState.x, child.dualState.y }, input, child.dualState.upsideDown, child.dualState.mode);
                    } else if (dualExitedThisStep && child.hasDual) {
                        child.hasDual = false;
                    }

                    if (m.jumped && isGroundedJumpMode(stepMode)) {
                        float const jumpCost = (stepMode == PlayerMode::Spider)
                            ? 85.f
                            : ((stepMode == PlayerMode::Ball) ? 16.f : 34.f);
                        child.stepActionPenalty += jumpCost;
                    }
                    if (m.hitGamemodePortal) {
                        // Strongly reward flying through gamemode portals so Mini Wave / Ship NEVER
                        // skips a Cube/Ball/Robot portal, while keeping center-bias gentle (*3.0) so
                        // required low/high portal dives (e.g. Bloodbath 7.3% Ball entry) aren't fought!
                        child.portalBonus += 2200.f - std::min(m.portalCenterError, 45.f) * 3.0f;
                    } else if (m.hitSizeOrSpeedPortal) {
                        child.portalBonus += 320.f;
                    }
                    if ((stepMode == PlayerMode::Cube || stepMode == PlayerMode::Robot)
                        && child.state.onGround && !child.state.upsideDown
                        && child.state.y > child.state.floorY + PhysicsSim::outerHalfSize(child.state) + 12.f) {
                        child.elevatedGroundSteps += std::max(1, static_cast<int>(std::round(dtScale)));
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
                        child.dangerExposure += ratio * ratio * dtScale;
                    }

                    if (!child.state.alive) {
                        child.pushPath({ child.state.x, child.state.y }, input, child.state.upsideDown, child.state.mode);
                        if (child.hasDual) {
                            child.pushDualPath({ child.dualState.x, child.dualState.y }, input, child.dualState.upsideDown, child.dualState.mode);
                        }
                        break;
                    }
                    child.survivedSec += stepDt;
                }

                if (child.state.alive) {
                    child.pushPath({ child.state.x, child.state.y }, child.lastAction, child.state.upsideDown, child.state.mode);
                    if (child.hasDual) {
                        child.pushDualPath({ child.dualState.x, child.dualState.y }, child.lastAction, child.dualState.upsideDown, child.dualState.mode);
                    }
                }

                child.score = evaluateNode(
                    child, horizonSec, band, deathZones, activeMemory
                );

                if (!child.state.alive) {
                    if (!child.firstAction
                        && (!hasBestWaitDead
                            || (std::abs(child.score - bestWaitDead.score) > 4200.f
                                ? (child.score > bestWaitDead.score)
                                : ((std::abs(child.survivedSec - bestWaitDead.survivedSec) > 0.04f)
                                    ? (child.survivedSec > bestWaitDead.survivedSec)
                                    : (child.score > bestWaitDead.score))))) {
                        bestWaitDead = child;
                        hasBestWaitDead = true;
                    }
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
                    m_nextFrontier.pop_back();
                }
            }
        }

        // Index-based sort & deduplication: moves 4-byte uint32_t indices instead of 1.2KB BeamNodes!
        size_t const nextCount = m_nextFrontier.size();
        m_orderIdx.resize(nextCount);
        for (size_t i = 0; i < nextCount; ++i) {
            m_orderIdx[i] = static_cast<uint32_t>(i);
        }
        std::sort(
            m_orderIdx.begin(), m_orderIdx.end(),
            [&](uint32_t a, uint32_t b) { return m_nextFrontier[a].score > m_nextFrontier[b].score; }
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
        m_dedupedIdx.clear();
        m_leftoverIdx.clear();
        m_dedupedIdx.reserve(nextCount);
        m_leftoverIdx.reserve(nextCount);

        bool const fineBucket = precision240Hz;
        // Keep hold=false and hold=true root decisions in separate dedup buckets during early
        // divergence (depth <= 5) so an immediate jump/orb click can NEVER be evicted by a
        // slightly-delayed clone that hasn't hit the obstacle yet!
        bool const splitFirstAction = (depth <= 5);
        for (uint32_t idx : m_orderIdx) {
            BeamNode const& candidate = m_nextFrontier[idx];
            int key = stateBucketKey(candidate, fineBucket);
            if (splitFirstAction && candidate.firstAction) {
                key ^= 0x517cc1b7;
            }
            if (buckets.incrementAndGet(key) == 1) {
                m_dedupedIdx.push_back(idx);
            } else {
                m_leftoverIdx.push_back(idx);
            }
        }

        if (static_cast<int>(m_dedupedIdx.size()) <= beamWidth) {
            for (uint32_t idx : m_dedupedIdx) {
                m_pruned.push_back(m_nextFrontier[idx]);
            }
            for (uint32_t idx : m_leftoverIdx) {
                if (static_cast<int>(m_pruned.size()) >= beamWidth) break;
                m_pruned.push_back(m_nextFrontier[idx]);
            }
        } else {
            int const reserveSlots = std::min(12, std::max(4, (beamWidth * 3) / 8));
            int const coreCount = std::max(1, beamWidth - reserveSlots);

            m_pickedScratch.assign(m_dedupedIdx.size(), 0);
            std::array<int, 64> seenBands{};
            int seenBandCount = 0;

            auto corridorBandKey = [](BeamNode const& n) noexcept -> int {
                int yBand = static_cast<int>(std::floor(n.state.y / 56.f));
                int key = (yBand << 4)
                    | (n.state.upsideDown ? 8 : 0)
                    | (static_cast<int>(n.state.mode) & 7);
                if (n.state.groupEffectCount > 0) {
                    uint32_t th = static_cast<uint32_t>(n.state.groupEffectCount) * 0x9e3779b1u;
                    for (uint8_t gi = 0; gi < n.state.groupEffectCount; ++gi) {
                        th ^= static_cast<uint32_t>(n.state.groupEffects[gi].groupId) * 2246822519u;
                    }
                    key ^= static_cast<int>((th & 0x7FFFu) << 16) ^ 0x10000;
                }
                if (n.hasDual) {
                    int yBand2 = static_cast<int>(std::floor(n.dualState.y / 56.f));
                    key ^= (yBand2 * 131) ^ (n.dualState.upsideDown ? 0x4000 : 0);
                }
                return key;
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
                BeamNode const& n = m_nextFrontier[m_dedupedIdx[static_cast<size_t>(i)]];
                m_pickedScratch[static_cast<size_t>(i)] = 1;
                m_pruned.push_back(n);
                addSeenBand(corridorBandKey(n));
                if (n.firstAction) hasFirstTrue = true;
                else hasFirstFalse = true;
            }

            // Guarantee both firstAction decisions survive if viable paths exist for both.
            if ((!hasFirstFalse || !hasFirstTrue) && static_cast<int>(m_pruned.size()) < beamWidth) {
                bool const wantAction = !hasFirstTrue;
                for (size_t i = static_cast<size_t>(coreCount); i < m_dedupedIdx.size(); ++i) {
                    if (m_pickedScratch[i]) continue;
                    BeamNode const& n = m_nextFrontier[m_dedupedIdx[i]];
                    if (n.firstAction == wantAction) {
                        m_pickedScratch[i] = 1;
                        m_pruned.push_back(n);
                        addSeenBand(corridorBandKey(n));
                        break;
                    }
                }
            }

            // Protect branches that activated the MOST interactive door/wall trigger switches
            // (including Duelo Maestro co-op key gates where partner's projected key already gives
            // every branch 1 effect, while grabbing our own key gives 2 effects!) so a temporary
            // dive/climb toward a key NEVER gets pruned before reaching the opened barrier!
            if (band.hasTriggerSwitch) {
                uint8_t maxTrigEffects = 0;
                for (uint32_t idx : m_dedupedIdx) {
                    uint8_t const cnt = m_nextFrontier[idx].state.groupEffectCount;
                    if (cnt > maxTrigEffects) maxTrigEffects = cnt;
                }
                if (maxTrigEffects > 0) {
                    int savedTrig = 0;
                    for (size_t i = static_cast<size_t>(coreCount);
                         i < m_dedupedIdx.size() && savedTrig < 4 && static_cast<int>(m_pruned.size()) < beamWidth;
                         ++i) {
                        if (m_pickedScratch[i]) continue;
                        BeamNode const& n = m_nextFrontier[m_dedupedIdx[i]];
                        if (n.state.groupEffectCount >= maxTrigEffects) {
                            m_pickedScratch[i] = 1;
                            m_pruned.push_back(n);
                            addSeenBand(corridorBandKey(n));
                            ++savedTrig;
                        }
                    }
                }
            }

            // Protect branches that cleanly avoid memorized DeathLessons / DeathZones so an
            // alternative jump/path isn't pruned early by minor jump-cost differences before reaching
            // the previously fatal spot!
            bool const hasActiveLessons = (!deathZones.empty())
                || (activeMemory && (!activeMemory->deathLessons.empty() || !activeMemory->dangerZones.empty()));
            if (hasActiveLessons) {
                int savedClean = 0;
                for (size_t i = static_cast<size_t>(coreCount);
                     i < m_dedupedIdx.size() && savedClean < 2 && static_cast<int>(m_pruned.size()) < beamWidth;
                     ++i) {
                    if (m_pickedScratch[i]) continue;
                    BeamNode const& n = m_nextFrontier[m_dedupedIdx[i]];
                    if (n.lessonPenalty <= 1.f) {
                        m_pickedScratch[i] = 1;
                        m_pruned.push_back(n);
                        addSeenBand(corridorBandKey(n));
                        ++savedClean;
                    }
                }
            }

            // Rescue best surviving path in every distinct 56u (altitude, gravity, mode) corridor!
            int const maxCorridorRescues = std::min(6, std::max(2, reserveSlots / 2));
            int corridorRescued = 0;
            for (size_t i = static_cast<size_t>(coreCount);
                 i < m_dedupedIdx.size()
                 && corridorRescued < maxCorridorRescues
                 && static_cast<int>(m_pruned.size()) < beamWidth;
                 ++i) {
                if (m_pickedScratch[i]) continue;
                BeamNode const& n = m_nextFrontier[m_dedupedIdx[i]];
                int bk = corridorBandKey(n);
                if (!hasSeenBand(bk)) {
                    addSeenBand(bk);
                    m_pickedScratch[i] = 1;
                    m_pruned.push_back(n);
                    ++corridorRescued;
                }
            }

            auto pickExtreme = [&](auto&& scoreFn) {
                if (static_cast<int>(m_pruned.size()) >= beamWidth) return;
                size_t bestIdx = m_dedupedIdx.size();
                float bestVal = -1e30f;
                for (size_t i = static_cast<size_t>(coreCount); i < m_dedupedIdx.size(); ++i) {
                    if (m_pickedScratch[i]) continue;
                    float v = scoreFn(m_nextFrontier[m_dedupedIdx[i]]);
                    if (v > bestVal) {
                        bestVal = v;
                        bestIdx = i;
                    }
                }
                if (bestIdx < m_dedupedIdx.size()) {
                    m_pickedScratch[bestIdx] = 1;
                    m_pruned.push_back(m_nextFrontier[m_dedupedIdx[bestIdx]]);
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
                 i < m_dedupedIdx.size() && static_cast<int>(m_pruned.size()) < beamWidth; ++i) {
                if (!m_pickedScratch[i]) {
                    m_pruned.push_back(m_nextFrontier[m_dedupedIdx[i]]);
                }
            }
        }

        m_frontier.swap(m_pruned);
        elapsed += segDuration;
        ++depth;
    }

    // Ballistic Fall-Landing Probe (+1.20s) on all final surviving airborne/falling frontier nodes:
    // reveals floor spikes, lower hazards, and bottomless abysses BEYOND the main planning horizon!
    for (auto& node : m_frontier) {
        probeBallisticFall(node, sortedObjects, band, useSpatialSlice);
    }

    size_t maxRejected = std::min<size_t>(m_deadBest.size(), 6);
    result.rejectedPaths.resize(maxRejected);
    for (size_t i = 0; i < maxRejected; ++i) {
        m_deadBest[i].exportPath(result.rejectedPaths[i]);
    }

    if (!m_frontier.empty()) {
        // Apply mild continuity tie-breaker ONLY at final horizon selection (never during pruning!)
        // so equal-value surviving paths stay smooth without ever evicting required jumps/clicks!
        float const contBonus = m_hasCommittedAction
            ? ((currentState.mode == PlayerMode::Wave)
                ? 1.0f
                : ((currentState.mode == PlayerMode::Ship)
                    ? 2.0f
                    : ((currentState.mode == PlayerMode::UFO || currentState.mode == PlayerMode::Swing) ? 1.5f : 3.0f)))
            : 0.f;
        auto bestIt = std::max_element(
            m_frontier.begin(), m_frontier.end(),
            [&](BeamNode const& a, BeamNode const& b) {
                float sa = a.score + ((m_hasCommittedAction && a.firstAction == m_lastDecision) ? contBonus : 0.f);
                float sb = b.score + ((m_hasCommittedAction && b.firstAction == m_lastDecision) ? contBonus : 0.f);
                return sa < sb;
            }
        );
        result.holdButton = bestIt->firstAction;
        result.survivedHorizon = true;
        result.fallDoomed = bestIt->fallDoomed;
        result.survivedSeconds = bestIt->survivedSec;
        result.minClearance = bestIt->minClearance;
        result.score = bestIt->score;
        // Flag when memory learning actively steered the winning path around a penalized branch!
        for (auto const& fNode : m_frontier) {
            if (fNode.lessonPenalty > bestIt->lessonPenalty + 120.f) {
                result.appliedMemoryLesson = true;
                break;
            }
        }
        bestIt->exportActions(result.actionSchedule);
        bestIt->exportPath(result.bestPath);
        if (bestIt->dualPathCount > 1) {
            bestIt->exportDualPath(result.bestDualPath);
        }
    } else if (!m_deadBest.empty()) {
        auto bestIt = std::max_element(
            m_deadBest.begin(), m_deadBest.end(),
            [](BeamNode const& a, BeamNode const& b) {
                // Prioritize clearly longer survival when all branches die, while letting
                // strong LevelMemory backtrack dead-end penalties (>= 4600) override near-equal survival.
                if (std::abs(a.score - b.score) > 4200.f) {
                    return a.score < b.score;
                }
                if (std::abs(a.survivedSec - b.survivedSec) > 0.04f) {
                    return a.survivedSec < b.survivedSec;
                }
                return a.score < b.score;
            }
        );
        BeamNode const* chosen = &(*bestIt);
        // Grounded Patience Guard: when ALL branches die to a distant frame-perfect (> 0.22s ahead,
        // still outside the exact 240Hz window!), never burn an unnecessary early jump just to die
        // 1..50ms later — stay grounded so we enter the 240Hz precision window ready to jump on tick!
        bool const groundedWaitSafe = currentState.onGround
            && isGroundedJumpMode(currentState.mode)
            && (!hasDual || (dualPartner->onGround && isGroundedJumpMode(dualPartner->mode)))
            && !currentState.holding
            && chosen->firstAction
            && hasBestWaitDead
            && bestWaitDead.survivedSec >= 0.22f
            && (bestWaitDead.survivedSec >= chosen->survivedSec - 0.055f)
            && (chosen->score - bestWaitDead.score <= 4200.f);
        if (groundedWaitSafe) {
            chosen = &bestWaitDead;
        }

        result.holdButton = chosen->firstAction;
        result.survivedHorizon = false;
        result.fallDoomed = chosen->fallDoomed;
        result.survivedSeconds = chosen->survivedSec;
        result.minClearance = chosen->minClearance;
        result.score = chosen->score;
        chosen->exportActions(result.actionSchedule);
        chosen->exportPath(result.bestPath);
        if (chosen->dualPathCount > 1) {
            chosen->exportDualPath(result.bestDualPath);
        }
    } else {
        result.holdButton = false;
        result.survivedHorizon = false;
    }

    return result;
}

bool LivePlanner::tryCachedPlanRescue(
    SimState const& currentState,
    std::span<WorldObject const> sortedObjects,
    std::span<DeathZone const> deathZones,
    SimState const* dualPartner,
    MemorySlice const* activeMemory,
    BandInfo const& band,
    bool useSpatialSlice,
    float horizonSec,
    PlanResult& outResult,
    bool requireFullHorizon
) {
    float const simDt = std::clamp(m_cachedStepDt, 1.0f / 360.0f, 1.0f / 30.0f);
    float const simFps = 1.0f / simDt;
    int const minCacheSteps = std::max(12, static_cast<int>(std::lround(0.20f * simFps)));
    if (!m_hasCachedPlan
        || static_cast<int>(m_cachedSchedule.size()) < minCacheSteps
        || currentState.goingLeft != m_cachedGoingLeft) {
        return false;
    }
    float const deltaX = currentState.goingLeft
        ? (m_cachedStartX - currentState.x)
        : (currentState.x - m_cachedStartX);
    if (deltaX < -0.5f || deltaX > 180.f) {
        return false;
    }
    float const avgSpeed = std::max(50.f, 0.5f * (m_cachedSpeed + PhysicsSim::horizontalSpeed(currentState)));
    int const baseOffset = std::max(0, static_cast<int>(std::lround(deltaX / (avgSpeed * simDt))));
    int const totalLen = static_cast<int>(m_cachedSchedule.size());
    if (baseOffset >= totalLen - minCacheSteps) {
        return false;
    }

    bool const hasDual = (dualPartner != nullptr && dualPartner->alive);
    int const halfSecTicks = std::max(16, static_cast<int>(std::lround(0.50f * simFps)));
    int const fullTargetTicks = std::max(halfSecTicks, static_cast<int>(std::lround(horizonSec * simFps)));
    int const maxPadTicks = std::max(5, static_cast<int>(std::lround(0.085f * simFps)));
    int const minRequiredTicks = requireFullHorizon
        ? std::max(halfSecTicks, fullTargetTicks - maxPadTicks)
        : std::min(std::min(totalLen - baseOffset, fullTargetTicks), halfSecTicks);

    float const rescueDtScale = simDt / kSimDt;
    int const elevMod = std::max(1, static_cast<int>(std::lround(kSimDt / simDt)));
    int const pathStride = std::max(1, static_cast<int>(std::lround(simFps / 30.0f)));

    bool foundRescue = false;
    float bestScore = -1e30f;
    PlanResult bestPlan{};

    int const offsets[3] = { baseOffset, baseOffset - 1, baseOffset + 1 };
    for (int off : offsets) {
        if (off < 0 || totalLen - off < minRequiredTicks) continue;
        int const availableTicks = totalLen - off;
        int const simTicks = requireFullHorizon
            ? fullTargetTicks
            : std::min(availableTicks, fullTargetTicks);

        BeamNode node{};
        node.state = currentState;
        node.firstAction = (m_cachedSchedule[static_cast<size_t>(off)] != 0);
        node.lastAction = currentState.holding;
        node.pushPath({ currentState.x, currentState.y }, currentState.holding, currentState.upsideDown, currentState.mode);
        if (hasDual) {
            node.hasDual = true;
            node.dualState = *dualPartner;
            node.pushDualPath({ dualPartner->x, dualPartner->y }, currentState.holding, dualPartner->upsideDown, dualPartner->mode);
        }

        std::span<WorldObject const> slice = sortedObjects;
        bool sliceValid = false;
        float sliceCoverLo = 0.f;
        float sliceCoverHi = -1.f;
        int sliceRefreshT = -999;

        for (int t = 0; t < simTicks; ++t) {
            bool input = false;
            if (off + t < totalLen) {
                input = (m_cachedSchedule[static_cast<size_t>(off + t)] != 0);
            } else {
                // Only used for the final <= 20 ticks of a requireFullHorizon comparison so the
                // evaluated horizon length matches the fresh beam plan tick-for-tick.
                input = isGroundedJumpMode(node.state.mode) ? false : (m_cachedSchedule.back() != 0);
            }

            PlayerMode const stepMode = node.state.mode;
            if (input != node.lastAction) {
                float stepSwCost = (stepMode == PlayerMode::Wave)
                    ? 0.25f
                    : ((stepMode == PlayerMode::Ship)
                        ? 0.55f
                        : ((stepMode == PlayerMode::UFO || stepMode == PlayerMode::Swing)
                            ? 0.65f
                            : ((stepMode == PlayerMode::Ball) ? 1.0f : 2.0f)));
                node.stepActionPenalty += stepSwCost;
            }
            if (input && isGroundedJumpMode(stepMode)
                && stepMode != PlayerMode::Robot
                && !node.state.isDashing
                && !(node.hasDual && node.dualState.isDashing)) {
                node.stepActionPenalty += 1.4f * rescueDtScale;
            }

            if (useSpatialSlice) {
                float const xLo = node.hasDual ? std::min(node.state.x, node.dualState.x) : node.state.x;
                float const xHi = node.hasDual ? std::max(node.state.x, node.dualState.x) : node.state.x;
                bool const needSliceRefresh = !sliceValid
                    || xLo < sliceCoverLo
                    || xHi > sliceCoverHi
                    || (band.hasMoving && (t - sliceRefreshT) >= 12);
                if (needSliceRefresh) {
                    float const winSpan = 96.f;
                    float const coverLo = node.state.goingLeft ? (xLo - winSpan) : (xLo - 16.f);
                    float const coverHi = node.state.goingLeft ? (xHi + 16.f) : (xHi + winSpan);
                    float const sMinX = coverLo - band.maxObjWidth - band.maxMoveMarginX - 36.f;
                    float const sMaxX = coverHi + band.maxMoveMarginX + 36.f;
                    auto itBegin = std::lower_bound(
                        sortedObjects.begin(), sortedObjects.end(),
                        sMinX,
                        [](WorldObject const& o, float val) { return o.hitbox.minX < val; }
                    );
                    if (!band.hasMoving) {
                        auto itEnd = std::upper_bound(
                            itBegin, sortedObjects.end(),
                            sMaxX,
                            [](float val, WorldObject const& o) { return val < o.hitbox.minX; }
                        );
                        ptrdiff_t const spanCount = itEnd - itBegin;
                        if (spanCount <= 48) {
                            slice = sortedObjects.subspan(
                                static_cast<size_t>(itBegin - sortedObjects.begin()),
                                static_cast<size_t>(spanCount)
                            );
                        } else {
                            m_depthObjs.clear();
                            float const backEdge = coverLo - 36.f;
                            for (auto it = itBegin; it != itEnd; ++it) {
                                if (it->hitbox.maxX + band.maxMoveMarginX < backEdge) continue;
                                m_depthObjs.push_back(*it);
                            }
                            slice = m_depthObjs;
                        }
                    } else {
                        m_depthObjs.clear();
                        float const extT = std::min(static_cast<float>(t) * simDt, 0.14f);
                        float const backEdge = coverLo - 36.f;
                        for (auto it = itBegin; it != sortedObjects.end(); ++it) {
                            if (it->hitbox.minX > sMaxX) break;
                            if (it->hitbox.maxX + band.maxMoveMarginX < backEdge) continue;
                            WorldObject o = *it;
                            if (o.vx != 0.f || o.vy != 0.f) {
                                float dx = std::clamp(o.vx * extT, -42.f, 42.f);
                                float dy = std::clamp(o.vy * extT, -42.f, 42.f);
                                o.hitbox.minX += dx; o.hitbox.maxX += dx;
                                o.hitbox.minY += dy; o.hitbox.maxY += dy;
                            }
                            m_depthObjs.push_back(o);
                        }
                        slice = m_depthObjs;
                    }
                    sliceCoverLo = coverLo;
                    sliceCoverHi = coverHi;
                    sliceRefreshT = t;
                    sliceValid = true;
                }
            }

            StepMetrics m = PhysicsSim::step(node.state, input, simDt, slice, node.activated, 0.0f);
            float stepClearance = m.nearestHazardDist;
            if (!node.state.alive) break;

            if (node.hasDual) {
                StepMetrics m2 = PhysicsSim::step(node.dualState, input, simDt, slice, node.dualActivated, 0.0f, true);
                stepClearance = std::min(stepClearance, m2.nearestHazardDist);
                if (!node.dualState.alive) {
                    node.state.alive = false;
                    break;
                }
                if (m.hitTriggerSwitch || m2.hitTriggerSwitch) {
                    mergeDualGroupEffects(node.state, node.dualState);
                }
                if (node.state.mode == node.dualState.mode) {
                    if (m.flippedGravity && !m2.flippedGravity
                        && node.dualState.upsideDown == node.state.upsideDown) {
                        node.dualState.upsideDown = !node.dualState.upsideDown;
                        node.dualState.vy *= 0.5f;
                        node.dualState.onGround = false;
                    } else if (m2.flippedGravity && !m.flippedGravity
                        && node.state.upsideDown == node.dualState.upsideDown) {
                        node.state.upsideDown = !node.state.upsideDown;
                        node.state.vy *= 0.5f;
                        node.state.onGround = false;
                    }
                }
                if (m.exitedDualPortal || m2.exitedDualPortal) node.hasDual = false;
            } else if (m.enteredDualPortal && node.state.alive) {
                node.hasDual = true;
                node.dualState = node.state;
                node.dualState.upsideDown = !node.state.upsideDown;
                node.dualState.vy = 0.f;
                node.dualState.onGround = false;
                node.dualActivated = node.activated;
                node.pushDualPath({ node.dualState.x, node.dualState.y }, input, node.dualState.upsideDown, node.dualState.mode);
            }

            if (m.jumped && isGroundedJumpMode(stepMode)) {
                float const jumpCost = (stepMode == PlayerMode::Spider)
                    ? 85.f
                    : ((stepMode == PlayerMode::Ball) ? 16.f : 34.f);
                node.stepActionPenalty += jumpCost;
            }
            if (m.hitGamemodePortal) {
                node.portalBonus += 2200.f - std::min(m.portalCenterError, 45.f) * 3.0f;
            } else if (m.hitSizeOrSpeedPortal) {
                node.portalBonus += 320.f;
            }
            if ((t % elevMod) == 0 && (stepMode == PlayerMode::Cube || stepMode == PlayerMode::Robot)
                && node.state.onGround && !node.state.upsideDown
                && node.state.y > node.state.floorY + PhysicsSim::outerHalfSize(node.state) + 12.f) {
                node.elevatedGroundSteps += 1;
            }
            if (stepClearance < node.minClearance) {
                node.minClearance = stepClearance;
            }
            float const dangerRange = (stepMode == PlayerMode::Wave
                || stepMode == PlayerMode::Ship
                || stepMode == PlayerMode::UFO
                || stepMode == PlayerMode::Swing) ? 24.f : 18.f;
            if (stepClearance < dangerRange) {
                float ratio = 1.f - (stepClearance / dangerRange);
                node.dangerExposure += ratio * ratio * rescueDtScale;
            }

            node.survivedSec += simDt;
            node.lastAction = input;
            if (((t + 1) % pathStride) == 0) {
                node.pushPath({ node.state.x, node.state.y }, input, node.state.upsideDown, node.state.mode);
                if (node.hasDual) {
                    node.pushDualPath({ node.dualState.x, node.dualState.y }, input, node.dualState.upsideDown, node.dualState.mode);
                }
            }
        }

        if (!node.state.alive) continue;
        node.score = evaluateNode(node, horizonSec, band, deathZones, activeMemory);
        probeBallisticFall(node, sortedObjects, band, useSpatialSlice);
        if (node.fallDoomed || node.score < 8000.f) continue;

        if (!foundRescue || node.score > bestScore) {
            foundRescue = true;
            bestScore = node.score;
            bestPlan = PlanResult{};
            bestPlan.holdButton = node.firstAction;
            bestPlan.survivedHorizon = true;
            bestPlan.precision240Hz = true;
            bestPlan.fallDoomed = false;
            bestPlan.stepProgressUnitsF = 480.0f * simDt;
            bestPlan.stepProgressUnits = std::max(1, static_cast<int>(std::lround(bestPlan.stepProgressUnitsF)));
            bestPlan.plannedFps = simFps;
            bestPlan.survivedSeconds = node.survivedSec;
            bestPlan.minClearance = node.minClearance;
            bestPlan.score = node.score;
            bestPlan.actionSchedule.clear();
            bestPlan.actionSchedule.reserve(static_cast<size_t>(availableTicks));
            for (int k = off; k < totalLen; ++k) {
                bestPlan.actionSchedule.push_back(m_cachedSchedule[static_cast<size_t>(k)] != 0);
            }
            node.exportPath(bestPlan.bestPath);
            if (node.dualPathCount > 1) {
                node.exportDualPath(bestPlan.bestDualPath);
            }
        }
    }

    if (foundRescue) {
        outResult = std::move(bestPlan);
        return true;
    }
    return false;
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

    // Pre-scan nearby objects once: compute vertical play band [playBandBotY..playBandTopY],
    // floor-hazard presence (for downward pit-fall vision), upcoming Wave portal, warps, and motion.
    BandInfo band{};
    band.hasGlobalWarp = currentState.isDashing || (hasDual && dualPartner->isDashing);
    float maxPhysicalObjY = -1e9f;
    float minSupportObjY = 1e9f;
    bool hasPhysicalObj = false;

    float const waveLookMinX = currentState.goingLeft ? (currentState.x - 220.f) : (currentState.x - 10.f);
    float const waveLookMaxX = currentState.goingLeft ? (currentState.x + 10.f) : (currentState.x + 220.f);
    float const aheadMinX = currentState.goingLeft ? (currentState.x - 1200.f) : (currentState.x - 35.f);
    float const aheadMaxX = currentState.goingLeft ? (currentState.x + 35.f) : (currentState.x + 1200.f);

    float const orbImmAhead = std::max(75.f, PhysicsSim::horizontalSpeed(currentState) * 0.18f);
    float const orbImmMinX = currentState.goingLeft ? (currentState.x - orbImmAhead) : (currentState.x - 24.f);
    float const orbImmMaxX = currentState.goingLeft ? (currentState.x + 24.f) : (currentState.x + orbImmAhead);
    bool orbImminent = false;
    bool dashImminent = currentState.isDashing || (hasDual && dualPartner->isDashing);

    for (auto const& obj : nearbyObjects) {
        float w = obj.hitbox.width();
        if (w > band.maxObjWidth) band.maxObjWidth = w;
        if (obj.vx != 0.f || obj.vy != 0.f) {
            band.hasMoving = true;
            float mx = std::min(std::abs(obj.vx) * 0.14f, 42.f);
            if (mx > band.maxMoveMarginX) band.maxMoveMarginX = mx;
        }
        if (isOrbKind(obj.kind) && (!obj.alreadyActivated || (hasDual && !obj.alreadyActivatedP2))) {
            band.hasAnyOrb = true;
            bool const isDashKind = (obj.kind == ObjectKind::DashOrb || obj.kind == ObjectKind::GravityDashOrb);
            if (isDashKind) {
                band.hasDashOrb = true;
            }
            if ((!orbImminent && !isDashKind && obj.kind != ObjectKind::TriggerOrb)
                || (!dashImminent && isDashKind)) {
                bool hitImm = false;
                if (!obj.alreadyActivated && obj.hitbox.maxX >= orbImmMinX && obj.hitbox.minX <= orbImmMaxX) {
                    hitImm = true;
                } else if (hasDual && !obj.alreadyActivatedP2) {
                    float dMinX = dualPartner->goingLeft ? (dualPartner->x - orbImmAhead) : (dualPartner->x - 24.f);
                    float dMaxX = dualPartner->goingLeft ? (dualPartner->x + 24.f) : (dualPartner->x + orbImmAhead);
                    if (obj.hitbox.maxX >= dMinX && obj.hitbox.minX <= dMaxX) {
                        hitImm = true;
                    }
                }
                if (hitImm) {
                    if (isDashKind) dashImminent = true;
                    else orbImminent = true;
                }
            }
        }
        if (obj.kind == ObjectKind::TriggerTouch || obj.kind == ObjectKind::TriggerOrb) {
            if (!obj.alreadyActivated || (hasDual && !obj.alreadyActivatedP2)) {
                band.hasTriggerSwitch = true;
                for (uint8_t ai = 0; ai < obj.triggerActionCount && ai < WorldObject::kMaxTriggerActions; ++ai) {
                    float tmx = std::min(std::abs(static_cast<float>(obj.triggerActions[ai].moveX)), 240.f);
                    if (tmx > band.maxMoveMarginX) band.maxMoveMarginX = tmx;
                }
            }
        }
        bool isLineTrig = (obj.kind == ObjectKind::TriggerReverse
            || obj.kind == ObjectKind::TriggerTimeWarp
            || obj.kind == ObjectKind::TriggerGravity
            || obj.kind == ObjectKind::TriggerTouch);
        if (!isLineTrig && obj.kind != ObjectKind::None) {
            hasPhysicalObj = true;
            if (obj.hitbox.maxY > maxPhysicalObjY) {
                maxPhysicalObjY = obj.hitbox.maxY;
            }
            if (obj.hitbox.minX < band.minAheadObjX) band.minAheadObjX = obj.hitbox.minX;
            if (obj.hitbox.maxX > band.maxAheadObjX) band.maxAheadObjX = obj.hitbox.maxX;
            bool const inAheadSpan = (obj.hitbox.maxX >= aheadMinX && obj.hitbox.minX <= aheadMaxX);
            if (inAheadSpan) {
                if (isSupportLandingKind(obj.kind)) {
                    band.hasSupportObj = true;
                    // Use top landing surface (maxY) so tall pillars rooted at Y=90 don't hide pit depth!
                    if (obj.hitbox.maxY < minSupportObjY) {
                        minSupportObjY = obj.hitbox.maxY;
                    }
                } else if (isOrbKind(obj.kind) || isPortalKind(obj.kind)) {
                    band.hasSupportObj = true;
                    if (obj.hitbox.minY < minSupportObjY) {
                        minSupportObjY = obj.hitbox.minY;
                    }
                } else if (obj.kind == ObjectKind::Hazard || obj.kind == ObjectKind::HazardSlope) {
                    if (obj.hitbox.minY <= currentState.y - 30.f
                        || obj.hitbox.minY <= kGroundFloorY + 55.f) {
                        band.hasFloorHazards = true;
                    }
                }
            }
        }
        if (obj.kind == ObjectKind::PortalWave
            && obj.hitbox.maxX >= waveLookMinX
            && obj.hitbox.minX <= waveLookMaxX) {
            band.hasWavePortalSoon = true;
        }
        if (obj.kind == ObjectKind::PortalTeleport
            || obj.kind == ObjectKind::TeleportOrb
            || obj.kind == ObjectKind::TriggerReverse
            || obj.reversesPlayer) {
            band.hasGlobalWarp = true;
        }
    }

    band.playBandTopY = hasPhysicalObj
        ? std::max(currentState.y, maxPhysicalObjY)
        : 1e9f;
    if (hasDual && hasPhysicalObj) {
        band.playBandTopY = std::max(band.playBandTopY, dualPartner->y);
    }
    band.playBandBotY = band.hasSupportObj ? minSupportObjY : -1e9f;
    float minStartY = hasDual ? std::min(currentState.y, dualPartner->y) : currentState.y;
    band.pitRefY = band.hasSupportObj ? std::min(band.playBandBotY, minStartY) : -1e9f;

    bool needsHover = currentState.mode == PlayerMode::Ship
        || currentState.mode == PlayerMode::Wave
        || currentState.mode == PlayerMode::UFO
        || currentState.mode == PlayerMode::Swing
        || currentState.isDashing
        || hasDual;

    MemorySlice const* activeMemory = (memory && !memory->empty()) ? memory : nullptr;

    float const effFps = config.matchGameFps
        ? std::clamp(config.detectedGameFps, 30.f, 360.f)
        : 240.f;
    float const fineDt = 1.0f / effFps;

    if (nearbyObjects.empty() && !needsHover && currentState.onGround && !activeMemory) {
        float horizonSec = std::clamp(config.lookaheadSeconds, 0.6f, 2.4f);
        float const idleDt = (effFps < 58.f) ? fineDt : kSimDt;
        result.holdButton = false;
        result.survivedHorizon = true;
        result.survivedSeconds = horizonSec;
        result.stepProgressUnitsF = 480.0f * idleDt;
        result.stepProgressUnits = std::max(1, static_cast<int>(std::lround(result.stepProgressUnitsF)));
        result.plannedFps = 1.0f / idleDt;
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

    // Prepare spatially X-sorted object view ONCE for both Pass 1 and optional Pass 2!
    // Skip copying & sorting completely when LevelScanner already delivered sorted static terrain.
    bool const useSpatialSlice = !band.hasGlobalWarp && nearbyObjects.size() > 16;
    std::span<WorldObject const> sortedSpan = nearbyObjects;
    if (useSpatialSlice) {
        bool const alreadySorted = std::is_sorted(
            nearbyObjects.begin(), nearbyObjects.end(),
            [](WorldObject const& a, WorldObject const& b) { return a.hitbox.minX < b.hitbox.minX; }
        );
        if (!alreadySorted) {
            m_sortedObjs.assign(nearbyObjects.begin(), nearbyObjects.end());
            std::sort(
                m_sortedObjs.begin(), m_sortedObjs.end(),
                [](WorldObject const& a, WorldObject const& b) { return a.hitbox.minX < b.hitbox.minX; }
            );
            sortedSpan = m_sortedObjs;
        }
    }

    // Pre-filter DeathZones to the active lookahead X-window ONCE per replan so stale deaths
    // from earlier level sections carry ZERO per-node evaluation overhead or false beam reservation!
    m_localDeathZones.clear();
    if (!deathZones.empty()) {
        float const estSpan = std::max(576.f * std::clamp(config.lookaheadSeconds, 0.6f, 2.4f) + 180.f, 750.f);
        float dzLoX = hasDual ? std::min(currentState.x, dualPartner->x) : currentState.x;
        float dzHiX = hasDual ? std::max(currentState.x, dualPartner->x) : currentState.x;
        if (band.hasGlobalWarp) {
            dzLoX -= estSpan;
            dzHiX += estSpan;
        } else if (currentState.goingLeft) {
            dzLoX -= estSpan;
            dzHiX += 80.f;
        } else {
            dzLoX -= 80.f;
            dzHiX += estSpan;
        }
        for (auto const& dz : deathZones) {
            if (dz.x >= dzLoX && dz.x <= dzHiX) {
                m_localDeathZones.push_back(dz);
            }
        }
    }
    std::span<DeathZone const> const localDzSpan(m_localDeathZones);

    // Pass 1: Fast normal beam search (60Hz / 120Hz Wave, safety padding 0.5u -> 0.25u).
    PlanResult pass1 = runBeamPass(
        currentState, sortedSpan, localDzSpan, config, dualPartner, activeMemory,
        band, useSpatialSlice, false
    );

    // Pass 2 (Adaptive Native-Hz Zero-Padding Frame-Perfect, High-Speed Orb, & Straight-Fly Rescue):
    // Runs whenever Pass 1 couldn't survive cleanly, saw a fatal pit-fall, hit tight clearance,
    // OR has an imminent unactivated orb at high refresh rates (at 4x speed / fast falls like Tidal
    // Wave's PinkOrb at X=465, 60Hz Pass 1 moves +-10u before firing the orb, so native-Hz Pass 2 is mandatory!).
    bool const isShipOrWave = (currentState.mode == PlayerMode::Ship || currentState.mode == PlayerMode::Wave)
        || (hasDual && (dualPartner->mode == PlayerMode::Ship || dualPartner->mode == PlayerMode::Wave));
    bool const isFastOrMiniBallOrSpider = ((currentState.mode == PlayerMode::Ball || currentState.mode == PlayerMode::Spider)
            && (currentState.mini || currentState.playerSpeed >= 1.05f))
        || (hasDual && (dualPartner->mode == PlayerMode::Ball || dualPartner->mode == PlayerMode::Spider)
            && (dualPartner->mini || dualPartner->playerSpeed >= 1.05f));
    float const tightClrThresh = (effFps <= 65.f)
        ? 3.0f
        : (isShipOrWave ? 4.5f : ((currentState.playerSpeed >= 1.25f || isFastOrMiniBallOrSpider || dashImminent) ? 7.5f : 5.0f));
    bool const tightOrbImminent = (effFps > 65.f)
        && ((orbImminent && (pass1.minClearance < (hasDual ? 6.0f : 11.0f)))
            || (dashImminent && (pass1.minClearance < 7.5f)));
    bool nearDeathLesson = false;
    if (activeMemory && !activeMemory->deathLessons.empty()) {
        for (auto const& l : activeMemory->deathLessons) {
            float const dxAhead = currentState.goingLeft
                ? (currentState.x - l.deathX)
                : (l.deathX - currentState.x);
            if (dxAhead >= -30.f && dxAhead <= 320.f) {
                nearDeathLesson = true;
                break;
            }
        }
    }
    bool const needPrecision240Hz = !pass1.survivedHorizon
        || pass1.fallDoomed
        || (pass1.minClearance < tightClrThresh)
        || tightOrbImminent
        || nearDeathLesson;

    if (needPrecision240Hz) {
        PlanResult pass2 = runBeamPass(
            currentState, sortedSpan, localDzSpan, config, dualPartner, activeMemory,
            band, useSpatialSlice, true
        );

        bool const p1Clean = pass1.survivedHorizon && !pass1.fallDoomed;
        bool const p2Clean = pass2.survivedHorizon && !pass2.fallDoomed;

        bool pickPass2 = false;
        if (p2Clean && !p1Clean) {
            pickPass2 = true;
        } else if ((p2Clean && p1Clean) || (pass2.survivedHorizon && pass1.survivedHorizon && pass2.fallDoomed == pass1.fallDoomed)) {
            if (isShipOrWave) {
                // For Ship & Wave, Pass 1 already has wider beamWidth (32 vs 24) and capped steps<=2;
                // prefer native-Hz Pass 2 whenever it opens cleaner clearance, outscores Pass 1, OR
                // when Pass 1 is scraping a tight (< 3.0u) funnel at >65Hz (stops 60Hz <-> 240Hz flicker!).
                bool const pass2NotDegraded = (pass2.score >= pass1.score - 150.f);
                bool const tightHighHzShip = (effFps > 65.f)
                    && (pass1.minClearance < 3.0f)
                    && pass2NotDegraded
                    && (pass2.minClearance >= std::min(pass1.minClearance - 0.35f, 1.5f));
                if (tightHighHzShip
                    || (pass2.minClearance > pass1.minClearance + 0.8f && pass2NotDegraded)
                    || (pass2.minClearance >= pass1.minClearance - 0.1f && pass2.score > pass1.score + 25.f)
                    || (tightOrbImminent && pass2.minClearance >= 1.5f && pass2NotDegraded)) {
                    pickPass2 = true;
                }
            } else {
                // For Cube/Robot/Ball/UFO/Spider, Pass 1 (60Hz) can jump 3 ticks early on tight
                // 4-spike jumps, quantize fast/mini Ball flips by +-7.8u, or fire high-velocity
                // orbs 7-10u off altitude — trust clean native-Hz Pass 2 on imminent orbs, tight
                // scrapes, fast/mini Ball (< 5.5u), or better clearance/score!
                bool const pass2NotDegraded = (pass2.score >= pass1.score - 150.f)
                    || (pass2.minClearance >= pass1.minClearance - 0.15f && pass2.score >= pass1.score - 250.f);
                bool const tightHighHzBall = (isFastOrMiniBallOrSpider || dashImminent)
                    && (effFps > 65.f)
                    && (pass1.minClearance < 5.5f)
                    && pass2NotDegraded
                    && (pass2.minClearance >= pass1.minClearance - 0.35f);
                if ((tightOrbImminent && pass2.minClearance >= 0.5f && pass2.score >= pass1.score - 400.f)
                    || tightHighHzBall
                    || (pass1.minClearance < 2.2f && pass2NotDegraded)
                    || (pass2.minClearance > pass1.minClearance + 0.25f && pass2.score >= pass1.score - 150.f)
                    || pass2.score > pass1.score + 15.f) {
                    pickPass2 = true;
                }
            }
        } else if (!p2Clean && !p1Clean) {
            if (pass2.survivedHorizon && !pass1.survivedHorizon) {
                pickPass2 = true;
            } else if (pass2.survivedSeconds > pass1.survivedSeconds + 0.015f) {
                pickPass2 = true;
            }
        }

        result = pickPass2 ? std::move(pass2) : std::move(pass1);
    } else {
        result = std::move(pass1);
    }

    // Warm-start MPC 240Hz rescue & route-stability comparison:
    // 1. If fresh beam search flickered to !survivedHorizon / fallDoomed due to a 1-tick segment-grid
    //    shift, verify the shifted previously solved schedule at exact 240Hz before panicking.
    // 2. If fresh beam search survived a tight corridor (< 4.5u) or suddenly proposes a grounded
    //    jump/flip, verify whether the shifted previously solved 240Hz schedule STILL clears the full
    //    horizon with a decisively higher quality score (+60 pts) and comparable clearance — eliminating
    //    1-tick 60Hz phase glitches that would otherwise trigger spurious Spider/Ball flips!
    bool usedCachedRescue = false;
    if ((!result.survivedHorizon || result.fallDoomed) && m_hasCachedPlan) {
        float const rescueHorizon = std::clamp(config.lookaheadSeconds, 0.70f, 1.55f);
        PlanResult rescued{};
        if (tryCachedPlanRescue(
                currentState, sortedSpan, localDzSpan, dualPartner, activeMemory,
                band, useSpatialSlice, rescueHorizon, rescued, false)) {
            result = std::move(rescued);
            usedCachedRescue = true;
        }
    } else if (result.survivedHorizon && !result.fallDoomed && m_hasCachedPlan
               && (result.minClearance < 4.5f
                   || (isGroundedJumpMode(currentState.mode) && currentState.onGround
                       && result.holdButton && !currentState.holding))) {
        float const cmpHorizon = std::clamp(result.survivedSeconds, 0.70f, 1.85f);
        PlanResult rescued{};
        if (tryCachedPlanRescue(
                currentState, sortedSpan, localDzSpan, dualPartner, activeMemory,
                band, useSpatialSlice, cmpHorizon, rescued, true)) {
            float const resQual = result.score - result.survivedSeconds * 2500.f;
            float const rscQual = rescued.score - rescued.survivedSeconds * 2500.f;
            if (rscQual > resQual + 60.f && rescued.minClearance >= result.minClearance - 0.15f) {
                result = std::move(rescued);
                usedCachedRescue = true;
            }
        }
    }

    result.hasMovingObjects = band.hasMoving;

    if (!usedCachedRescue && result.survivedHorizon && !result.fallDoomed && !result.actionSchedule.empty()) {
        float const schedStepDt = std::max(result.stepProgressUnitsF / 480.0f, 1.0f / 360.0f);
        int const rep = std::clamp(static_cast<int>(std::lround(schedStepDt / fineDt)), 1, 4);
        m_cachedStepDt = schedStepDt / static_cast<float>(rep);
        m_cachedSchedule.clear();
        m_cachedSchedule.reserve(std::min<size_t>(512, result.actionSchedule.size() * static_cast<size_t>(rep)));
        for (bool b : result.actionSchedule) {
            for (int r = 0; r < rep && m_cachedSchedule.size() < 512; ++r) {
                m_cachedSchedule.push_back(b ? 1u : 0u);
            }
        }
        m_cachedStartX = currentState.x;
        m_cachedSpeed = PhysicsSim::horizontalSpeed(currentState);
        m_cachedGoingLeft = currentState.goingLeft;
        int const minCacheSteps = std::max(12, static_cast<int>(std::lround(0.20f / m_cachedStepDt)));
        m_hasCachedPlan = (static_cast<int>(m_cachedSchedule.size()) >= minCacheSteps);
    }

    m_lastDecision = result.holdButton;
    m_hasCommittedAction = true;
    return result;
}

void LivePlanner::projectTwoPlayerCoopObjects(
    SimState const& selfState,
    SimState const& partnerState,
    PlanResult const& partnerPlan,
    bool isSelfP2,
    std::vector<WorldObject>& objects
) noexcept {
    if (objects.empty()) return;

    bool const goingLeft = selfState.goingLeft;
    float const minPlayerX = std::min(selfState.x, partnerState.x);
    float const maxPlayerX = std::max(selfState.x, partnerState.x);
    float const expandMinY = std::min(selfState.floorY, selfState.y) - 380.f;
    float const expandMaxY = std::max(selfState.ceilingY, selfState.y) + 380.f;

    auto isObjAlreadyAct = [isSelfP2](WorldObject const& o) noexcept {
        return isSelfP2 ? o.alreadyActivatedP2 : o.alreadyActivated;
    };

    float const partnerHalf = PhysicsSim::outerHalfSize(partnerState);

    // 1. Partner Speed-Portal Projection: any Speed Portal intersected by partnerPlan.bestPath
    //    (continuous segment check so 3x/4x speed steps never skip over narrow portals!)
    //    globally changes both players' horizontal speed when partner hits it!
    if (!partnerPlan.bestPath.empty()) {
        for (auto& obj : objects) {
            if (obj.kind >= ObjectKind::PortalSpeedSlow && obj.kind <= ObjectKind::PortalSpeedFastest
                && !isObjAlreadyAct(obj)) {
                if (pathIntersectsExpandedRect(partnerPlan.bestPath, obj.hitbox, partnerHalf)) {
                    obj.hitbox.minY = std::min(obj.hitbox.minY, expandMinY);
                    obj.hitbox.maxY = std::max(obj.hitbox.maxY, expandMaxY);
                }
            }
        }
    }

    // 2. Co-op Dual Key / TriggerSwitch Pairing & Projection (e.g. Duelo Maestro 61%-83%
    //    where P1 & P2 must collect separate keys to disable two stacked full-screen walls!).
    struct SwitchCand {
        size_t objIdx = 0;
        float cx = 0.f;
        float cy = 0.f;
        int16_t primaryGroup = 0;
        float wallX = 0.f;
        bool hasWall = false;
        bool paired = false;
        bool ownedBySelf = false;
        bool projected = false;
    };
    constexpr size_t kMaxCands = 24;
    std::array<SwitchCand, kMaxCands> cands{};
    size_t candCount = 0;

    for (size_t i = 0; i < objects.size() && candCount < kMaxCands; ++i) {
        WorldObject const& obj = objects[i];
        if (obj.kind != ObjectKind::TriggerTouch && obj.kind != ObjectKind::TriggerOrb) continue;
        if (isObjAlreadyAct(obj) || obj.triggerActionCount == 0) continue;
        int16_t const primaryGrp = obj.triggerActions[0].groupId;
        if (primaryGrp <= 0) continue;
        bool const ahead = goingLeft
            ? (obj.hitbox.minX <= maxPlayerX + 12.f)
            : (obj.hitbox.maxX >= minPlayerX - 12.f);
        if (!ahead) continue;

        SwitchCand& c = cands[candCount++];
        c.objIdx = i;
        c.cx = obj.hitbox.centerX();
        c.cy = obj.hitbox.centerY();
        c.primaryGroup = primaryGrp;
    }

    if (candCount == 0) return;

    // Locate the earliest ahead barrier X controlled by each switch's primary target group
    // so co-op key pairs that open two stacked walls at the same gate X (even when keys are
    // staggered up to 450u apart, like Duelo Maestro 76.4%!) are paired automatically!
    for (auto const& obj : objects) {
        if (obj.groupCount == 0 || !isBarrierKindForSwitch(obj.kind)) continue;
        float const ox = obj.hitbox.centerX();
        for (size_t ci = 0; ci < candCount; ++ci) {
            SwitchCand& c = cands[ci];
            bool const aheadOfSwitch = goingLeft ? (ox <= c.cx + 30.f) : (ox >= c.cx - 30.f);
            if (!aheadOfSwitch) continue;
            bool matchesGrp = false;
            for (uint8_t gi = 0; gi < obj.groupCount && gi < 4; ++gi) {
                if (obj.targetGroups[gi] == c.primaryGroup) {
                    matchesGrp = true;
                    break;
                }
            }
            if (!matchesGrp) continue;
            if (!c.hasWall || (goingLeft ? (ox > c.wallX) : (ox < c.wallX))) {
                c.hasWall = true;
                c.wallX = ox;
            }
        }
    }

    // Greedily pair complementary co-op switches using canonical (P1, P2) vertical assignment
    // so P1's call and P2's call ALWAYS agree 100% on who collects the lower vs upper key!
    SimState const& p1 = isSelfP2 ? partnerState : selfState;
    SimState const& p2 = isSelfP2 ? selfState : partnerState;

    for (size_t a = 0; a < candCount; ++a) {
        if (cands[a].paired) continue;
        size_t bestB = candCount;
        float bestScore = 1e9f;
        for (size_t b = a + 1; b < candCount; ++b) {
            if (cands[b].paired) continue;
            if (cands[a].primaryGroup == cands[b].primaryGroup) continue;
            float const dx = std::abs(cands[a].cx - cands[b].cx);
            float const dy = std::abs(cands[a].cy - cands[b].cy);
            bool const sameXPair = (dx <= 180.f && dy >= 40.f);
            bool const sharedGatePair = cands[a].hasWall && cands[b].hasWall
                && (std::abs(cands[a].wallX - cands[b].wallX) <= 60.f)
                && (dx <= 450.f);
            if (!sameXPair && !sharedGatePair) continue;
            float const pairCost = sharedGatePair
                ? (std::abs(cands[a].wallX - cands[b].wallX) + dx * 0.25f)
                : (100.f + dx);
            if (pairCost < bestScore) {
                bestScore = pairCost;
                bestB = b;
            }
        }
        if (bestB >= candCount) continue;

        cands[a].paired = true;
        cands[bestB].paired = true;

        size_t const lo = (cands[a].cy <= cands[bestB].cy) ? a : bestB;
        size_t const hi = (lo == a) ? bestB : a;

        float const yDiff = p2.y - p1.y;
        bool p1TakesLo = true;
        if (std::abs(yDiff) >= 24.f) {
            p1TakesLo = (yDiff > 0.f);
        } else if (p1.upsideDown != p2.upsideDown) {
            p1TakesLo = !p1.upsideDown;
        } else {
            p1TakesLo = true;
        }

        size_t const selfCand = isSelfP2 ? (p1TakesLo ? hi : lo) : (p1TakesLo ? lo : hi);
        size_t const partnerCand = (selfCand == lo) ? hi : lo;
        cands[selfCand].ownedBySelf = true;

        WorldObject& partnerObj = objects[cands[partnerCand].objIdx];
        bool const partnerCanReach = goingLeft
            ? (partnerState.x >= partnerObj.hitbox.minX - 12.f)
            : (partnerState.x <= partnerObj.hitbox.maxX + 12.f);
        if (partnerCanReach) {
            if (partnerObj.kind == ObjectKind::TriggerOrb) {
                partnerObj.kind = ObjectKind::TriggerTouch;
            }
            partnerObj.hitbox.minY = std::min(partnerObj.hitbox.minY, expandMinY);
            partnerObj.hitbox.maxY = std::max(partnerObj.hitbox.maxY, expandMaxY);
            cands[partnerCand].projected = true;
        }
    }

    // 3. Unpaired TriggerTouch switches intersected by partnerPlan.bestPath (e.g. single-lane
    //    partner door switch): project vertically so self sees partner opening the shared door!
    if (!partnerPlan.bestPath.empty()) {
        for (size_t ci = 0; ci < candCount; ++ci) {
            SwitchCand& c = cands[ci];
            if (c.ownedBySelf || c.projected) continue;
            WorldObject& obj = objects[c.objIdx];
            if (obj.kind != ObjectKind::TriggerTouch) continue;
            if (pathIntersectsExpandedRect(partnerPlan.bestPath, obj.hitbox, partnerHalf)) {
                obj.hitbox.minY = std::min(obj.hitbox.minY, expandMinY);
                obj.hitbox.maxY = std::max(obj.hitbox.maxY, expandMaxY);
                c.projected = true;
            }
        }
    }
}

} // namespace autopilot
