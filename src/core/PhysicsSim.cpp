#include "core/PhysicsSim.hpp"

#include <algorithm>
#include <cmath>

namespace autopilot {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.f;

constexpr float kNormalSize = 30.f;
constexpr float kMiniSize = 18.f;
// Exact GD PlayerObject::toggleDartMode: m_width = 10.0f, m_height = 10.0f (mini 0.6x = 6.0f).
constexpr float kWaveHalfNormal = 5.0f;
constexpr float kWaveHalfMini = 3.0f;

// Exact Geometry Dash 2.2091 physics constants (units/sec and units/sec^2).
// GD's internal physics tick is 1/54 s relative to world units (60Hz * 0.9x scaling):
// velocity = m_yVelocity * 54.0, acceleration = m_gravity * 54.0^2 (2916.0).
constexpr float kCubeMaxFall = 810.f; // 15.0 * 54.0
constexpr float kBaseVehicleGravity = 0.958199f * 2916.0f; // 2794.108 u/s^2
constexpr float kTwiceBaseGravityVel = 2.0f * 0.958199f * 54.0f; // 103.4855 u/s

constexpr float kBallGravity = 1676.46f; // Exact GD 2.2: 0.958199 * 0.6 * 2916 (same for normal & mini!)
constexpr float kBallMaxFall = 810.f;

constexpr float kRobotBoostRate = 5.4f; // GD dt/10 where scaledDt = dt*54 -> reaches 1.5 in 0.2778s
constexpr float kRobotMaxBoost = 1.5f;

constexpr float kSwingAccelNormal = 1117.6f; // 0.9582 * 0.4 * 2916
constexpr float kSwingAccelMini = 1676.5f;   // 0.9582 * 0.6 * 2916
constexpr float kSwingMaxVy = 432.f;

inline bool isFallingBugged(SimState const& state) noexcept {
    // Exact PlayerObject::playerIsFallingBugged() for both 2.2 fixed & legacy 2.1 official levels.
    if (state.fixGravityBug) {
        float gSign = state.upsideDown ? -1.f : 1.f;
        return (state.vy * gSign) < kTwiceBaseGravityVel;
    }
    if (state.upsideDown) {
        return state.vy > kTwiceBaseGravityVel;
    }
    return state.vy < kTwiceBaseGravityVel;
}

inline float cubeJumpVelocity(SimState const& state) noexcept {
    // PlayerObject::updateTimeMod exact m_yStart * 54.0 per speed tier.
    float base = 603.72f; // 1x (0.9): 11.1800318 * 54
    float sp = state.playerSpeed;
    if (sp < 0.8f) {
        base = 573.48f;   // 0.5x (0.7): 10.620032 * 54
    } else if (sp < 1.0f) {
        base = 603.72f;   // 1x (0.9)
    } else if (sp < 1.2f) {
        base = 616.68f;   // 2x (1.1): 11.420032 * 54
    } else {
        base = 606.42f;   // 3x/4x (1.3/1.6): 11.230032 * 54
    }
    return state.mini ? (base * 0.8f) : base;
}

inline float cubeGravity(SimState const& state) noexcept {
    // PlayerObject::updateTimeMod exact m_gravity * 2916.0 per speed tier.
    float sp = state.playerSpeed;
    if (sp < 0.8f) {
        return 2741.62f; // 0.5x: 0.940199 * 2916
    }
    if (sp < 1.0f) {
        return 2794.11f; // 1x: 0.958199024 * 2916
    }
    if (sp < 1.2f) {
        return 2791.19f; // 2x: 0.957199 * 2916
    }
    return 2802.86f;     // 3x/4x: 0.961199 * 2916
}

inline bool isFlyingBoundedMode(PlayerMode m) noexcept {
    return m == PlayerMode::Ship
        || m == PlayerMode::Ball
        || m == PlayerMode::UFO
        || m == PlayerMode::Wave
        || m == PlayerMode::Spider
        || m == PlayerMode::Swing;
}

inline bool isSafeCeilingSlideMode(PlayerMode m) noexcept {
    // Exact GD 2.2091 PlayerObject::collidedWithObjectInternal (0x4efd50):
    // flyBall = Ship || UFO || Wave (w/ D-block) || Swing || Ball.
    // Cube, Robot, and Spider do NOT slide on ceilings (they check inner 0.3x hitbox instead).
    return m == PlayerMode::Ship
        || m == PlayerMode::Ball
        || m == PlayerMode::UFO
        || m == PlayerMode::Swing;
}

inline float defaultSpeedMultiplierFor(float playerSpeed) noexcept {
    // Exact GD 2.2091 PlayerObject::updateTimeMod (0x4ff370) m_speedMultiplier per speed tier.
    if (playerSpeed < 0.8f) return 5.980002f;   // 0.5x (0.7) -> 251.16 u/s
    if (playerSpeed < 1.0f) return 5.77000189f; // 1x   (0.9) -> 311.58 u/s
    if (playerSpeed < 1.2f) return 5.870002f;   // 2x   (1.1) -> 387.42 u/s
    return 6.000002f;                           // 3x/4x (1.3/1.6) -> 468.00 / 576.00 u/s
}

inline bool isStandardSpeedMultiplier(float m) noexcept {
    return std::abs(m - 5.77000189f) < 0.04f
        || std::abs(m - 5.870002f) < 0.04f
        || std::abs(m - 5.980002f) < 0.04f
        || std::abs(m - 6.000002f) < 0.04f;
}

// Exact GD GameObject::slopeFloorTop() & slopeWallLeft() verified against updateDebugDraw:
//   dir 0, 7: floor /   (solid below ascending hypotenuse)
//   dir 2, 4: floor \   (solid below descending hypotenuse)
//   dir 1, 5: ceiling \ (solid above descending hypotenuse)
//   dir 3, 6: ceiling / (solid above ascending hypotenuse)
inline bool isSlopeCeiling(int dir) noexcept {
    return (dir >= 5 && dir <= 6) || ((dir & ~2) == 1);
}

inline bool isSlopeWallLeft(int dir) noexcept {
    return (dir >= 2 && dir <= 4) || dir == 6;
}

inline bool isSlopeAscending(int dir) noexcept {
    return isSlopeCeiling(dir) == isSlopeWallLeft(dir);
}

inline float computeDashAngleRad(float rotationDeg, bool goingLeft) noexcept {
    // Exact GD 2.2091 PlayerObject::startDashing (0x4f3b20):
    // negate rotation, shift into leftward frame if goingLeft, mirror into [-90, 90],
    // clamp to [-70, 70], shift back, and store atan(sin(rad) / |cos(rad)|) so tan() == m_dashY!
    float x9 = std::remainder(-rotationDeg, 360.f);
    float const off = goingLeft ? 180.f : 0.f;
    if (off != 0.f) {
        x9 = std::remainder(x9 + off, 360.f);
    }
    if (std::abs(x9) > 90.f) {
        x9 = std::remainder((x9 > 0.f ? 180.f : -180.f) - x9, 360.f);
    }
    x9 = std::clamp(x9, -70.f, 70.f);
    if (off != 0.f) {
        x9 = std::remainder(x9 - off, 360.f);
    }
    float const rad = x9 * kDegToRad;
    float const slope = std::sin(rad) / std::max(std::abs(std::cos(rad)), 1e-4f);
    return std::atan(slope);
}

inline bool resolveGroupEffectsImpl(
    SimState const& st,
    WorldObject const& orig,
    WorldObject& copy,
    WorldObject const*& outPtr
) noexcept {
    outPtr = &orig;
    if (st.groupEffectCount == 0 || orig.groupCount == 0) {
        return true;
    }
    float offX = 0.f;
    float offY = 0.f;
    bool affected = false;
    for (uint8_t ei = 0; ei < st.groupEffectCount; ++ei) {
        ActiveGroupEffect const& eff = st.groupEffects[ei];
        bool matches = false;
        for (uint8_t gi = 0; gi < orig.groupCount && gi < 4; ++gi) {
            if (orig.targetGroups[gi] == eff.groupId) {
                matches = true;
                break;
            }
        }
        if (!matches) continue;
        if (eff.disabled) {
            return false;
        }
        affected = true;
        float const durSec = static_cast<float>(eff.durationMs) * 0.001f;
        float const prog = (durSec > 0.01f)
            ? std::min(1.0f, eff.elapsed / durSec)
            : 1.0f;
        offX += static_cast<float>(eff.moveX) * prog;
        offY += static_cast<float>(eff.moveY) * prog;
    }
    if (affected && (offX != 0.f || offY != 0.f)) {
        copy = orig;
        copy.hitbox.minX += offX;
        copy.hitbox.maxX += offX;
        copy.hitbox.minY += offY;
        copy.hitbox.maxY += offY;
        outPtr = &copy;
    }
    return true;
}

} // namespace

float PhysicsSim::horizontalSpeed(SimState const& state) noexcept {
    // Exact GD 2.2 horizontal velocities in world units/sec for each m_playerSpeed tier.
    // Note: PlayerObject::m_speedMultiplier is ~5.77 (built into GD's base speed), NOT 1.0!
    float base = 311.58f;
    float sp = state.playerSpeed;
    if (sp < 0.8f) {
        base = 251.16f;
    } else if (sp < 1.0f) {
        base = 311.58f;
    } else if (sp < 1.2f) {
        base = 387.42f;
    } else if (sp < 1.45f) {
        base = 468.00f;
    } else {
        base = 576.00f;
    }

    // Exact GD 2.2091 per-tier speeds already bake in GD's tier-specific m_speedMultiplier
    // (5.98 at 0.5x, 5.77 at 1x, 5.87 at 2x, 6.00 at 3x/4x). Previously dividing by 5.77 for
    // every tier caused a +3.6%..+4.0% (+23 u/s at 4x!) horizontal desync on all non-1x speeds!
    float multScale = 1.f;
    if (state.speedMultiplier > 0.5f && !isStandardSpeedMultiplier(state.speedMultiplier)) {
        multScale = state.speedMultiplier / defaultSpeedMultiplierFor(sp);
    }
    float tw = state.timeWarp > 0.05f ? state.timeWarp : 1.f;
    return base * multScale * tw;
}

float PhysicsSim::outerHalfSize(SimState const& state) noexcept {
    if (state.mode == PlayerMode::Wave) {
        return state.mini ? kWaveHalfMini : kWaveHalfNormal;
    }
    if (state.mode == PlayerMode::Spider) {
        // Exact GD 2.2091 PlayerObject::toggleSpiderMode (0x4f9d80):
        // Spider hitbox is 27x27 normal (half=13.5) and 16.2x16.2 mini (half=8.1), NOT 30x30!
        return state.mini ? 8.1f : 13.5f;
    }
    return (state.mini ? kMiniSize : kNormalSize) * 0.5f;
}

float PhysicsSim::innerHalfSize(SimState const& state) noexcept {
    if (state.mode == PlayerMode::Wave) {
        return state.mini ? kWaveHalfMini : kWaveHalfNormal;
    }
    if (state.mode == PlayerMode::Spider) {
        // Exact GD 2.2091 collidedWithObjectInternal (0x4f186f): getObjectRect(0.3, 0.3) uses
        // m_width * 0.3 regardless of mini scale (27 * 0.3 = 8.1 -> half = 4.05)!
        return 4.05f;
    }
    // Exact GD 2.2091 collidedWithObjectInternal (0x4f186f): mini inner kill box is 9x9 (half=4.5),
    // NOT 5.4x5.4 (half=2.7)! Previously under-estimating mini inner box caused Mini Cube/Ship to
    // think it survived 1.8u-deep ceiling/wall grazes that kill instantly in real GD!
    return kNormalSize * 0.15f;
}

Rect PhysicsSim::outerRect(SimState const& state) noexcept {
    float h = outerHalfSize(state);
    return { state.x - h, state.y - h, state.x + h, state.y + h };
}

Rect PhysicsSim::innerRect(SimState const& state) noexcept {
    float h = innerHalfSize(state);
    return { state.x - h, state.y - h, state.x + h, state.y + h };
}

float PhysicsSim::rectDistance(Rect const& a, Rect const& b) noexcept {
    float dx = 0.f;
    if (a.maxX < b.minX) dx = b.minX - a.maxX;
    else if (b.maxX < a.minX) dx = a.minX - b.maxX;

    float dy = 0.f;
    if (a.maxY < b.minY) dy = b.minY - a.maxY;
    else if (b.maxY < a.minY) dy = a.minY - b.maxY;

    if (dx == 0.f && dy == 0.f) return 0.f;
    return std::sqrt(dx * dx + dy * dy);
}

float PhysicsSim::obbRectSeparation(Rect const& box, WorldObject const& obb) noexcept {
    // Exact 4-axis SAT separation between axis-aligned player `box` and rotated hazard `obb`.
    float const pCx = box.centerX();
    float const pCy = box.centerY();
    float const pHalf = 0.5f * std::max(box.width(), box.height());
    float const dx = pCx - obb.hitbox.centerX();
    float const dy = pCy - obb.hitbox.centerY();

    float const ac = std::abs(obb.obbCos);
    float const as = std::abs(obb.obbSin);

    // World X and Y axes
    float const ex = obb.obbHalfW * ac + obb.obbHalfH * as;
    float const ey = obb.obbHalfW * as + obb.obbHalfH * ac;
    float const sepX = std::abs(dx) - (ex + pHalf);
    float const sepY = std::abs(dy) - (ey + pHalf);

    // OBB local U = (cos, sin) and V = (-sin, cos) axes
    float const projU = std::abs(dx * obb.obbCos + dy * obb.obbSin);
    float const projV = std::abs(-dx * obb.obbSin + dy * obb.obbCos);
    float const pProj = pHalf * (ac + as);
    float const sepU = projU - (obb.obbHalfW + pProj);
    float const sepV = projV - (obb.obbHalfH + pProj);

    return std::max(std::max(sepX, sepY), std::max(sepU, sepV));
}

float PhysicsSim::circleRectDistance(Rect const& box, Rect const& circleBounds) noexcept {
    float cx = circleBounds.centerX();
    float cy = circleBounds.centerY();
    float r = 0.5f * std::min(circleBounds.width(), circleBounds.height());
    float closestX = std::clamp(cx, box.minX, box.maxX);
    float closestY = std::clamp(cy, box.minY, box.maxY);
    float dx = cx - closestX;
    float dy = cy - closestY;
    return std::sqrt(dx * dx + dy * dy) - r;
}

float PhysicsSim::slopeAirDistance(WorldObject const& slope, float cx, float cy) noexcept {
    float x0 = slope.hitbox.minX;
    float y0 = slope.hitbox.minY;
    float y1 = slope.hitbox.maxY;
    float w = std::max(slope.hitbox.width(), 1.f);
    float h = std::max(slope.hitbox.height(), 1.f);
    float invLen = 1.f / std::sqrt(w * w + h * h);

    bool ceiling = isSlopeCeiling(slope.slopeDirection);
    bool ascending = isSlopeAscending(slope.slopeDirection);

    if (!ceiling && ascending) {
        // Floor / : outward air normal = (-h, +w) / L through (x0, y0)
        return (-h * (cx - x0) + w * (cy - y0)) * invLen;
    }
    if (!ceiling && !ascending) {
        // Floor \ : outward air normal = (+h, +w) / L through (x0, y1)
        return (h * (cx - x0) + w * (cy - y1)) * invLen;
    }
    if (ceiling && !ascending) {
        // Ceiling \ : outward air normal = (-h, -w) / L through (x0, y1)
        return (-h * (cx - x0) - w * (cy - y1)) * invLen;
    }
    // Ceiling / : outward air normal = (+h, -w) / L through (x0, y0)
    return (h * (cx - x0) - w * (cy - y0)) * invLen;
}

float PhysicsSim::evalSlopeSurfaceY(WorldObject const& slope, float x) noexcept {
    float w = std::max(slope.hitbox.width(), 1.f);
    float t = std::clamp((x - slope.hitbox.minX) / w, 0.f, 1.f);
    if (isSlopeAscending(slope.slopeDirection)) {
        return slope.hitbox.minY + t * slope.hitbox.height();
    }
    return slope.hitbox.maxY - t * slope.hitbox.height();
}

void PhysicsSim::performSpiderTeleport(
    SimState& state,
    std::span<WorldObject const> objects,
    float hazardPadding
) noexcept {
    float half = outerHalfSize(state);
    bool goingUp = !state.upsideDown; // Normal gravity teleports upward; inverted teleports downward.
    bool foundSurface = !goingUp || state.hasCeiling;
    float targetY = goingUp
        ? (state.hasCeiling ? (state.ceilingY - half) : (state.y + 3000.f))
        : (state.floorY + half);
    bool landedOnSlope = false;

    // Search for the nearest solid/slope surface directly above/below player X.
    // Exact GD 2.2091 PlayerObject::spiderTestJumpInternal (0x4f25f0):
    // Classic mode probes the front half [x, x + half + 1] (right) or [x - half - 1, x] (left)!
    float const probeMinX = state.goingLeft ? (state.x - half - 1.0f) : state.x;
    float const probeMaxX = state.goingLeft ? state.x : (state.x + half + 1.0f);
    for (auto const& rawObj : objects) {
        WorldObject movedCopy{};
        WorldObject const* objPtr = &rawObj;
        if (state.groupEffectCount > 0 && rawObj.groupCount > 0) {
            if (!resolveGroupEffectsImpl(state, rawObj, movedCopy, objPtr)) {
                continue;
            }
        }
        WorldObject const& obj = *objPtr;
        if (obj.kind != ObjectKind::Solid
            && obj.kind != ObjectKind::Breakable
            && obj.kind != ObjectKind::Slope) {
            continue;
        }
        // Verified directly against GD 2.2091 PlayerObject::spiderTestJumpInternal &
        // GJBaseGameLayer::objectsInRect: Spider teleports land on BOTH normal and m_isPassable
        // Solid/Slope platforms (m_isPassable only applies to normal vertical/side collision!).
        if (probeMaxX < obj.hitbox.minX || probeMinX > obj.hitbox.maxX) {
            continue;
        }
        if (obj.kind == ObjectKind::Slope) {
            bool ceilSlope = isSlopeCeiling(obj.slopeDirection);
            if (goingUp != ceilSlope) continue;
            float const evalX = std::clamp(state.x, obj.hitbox.minX, obj.hitbox.maxX);
            float sy = evalSlopeSurfaceY(obj, evalX);
            if (goingUp) {
                float candidate = sy - half;
                if (candidate >= state.y && candidate < targetY) {
                    targetY = candidate;
                    foundSurface = true;
                    landedOnSlope = true;
                }
            } else {
                float candidate = sy + half;
                if (candidate <= state.y && candidate > targetY) {
                    targetY = candidate;
                    foundSurface = true;
                    landedOnSlope = true;
                }
            }
            continue;
        }
        if (goingUp) {
            float candidate = obj.hitbox.minY - half;
            if (candidate >= state.y && candidate < targetY) {
                targetY = candidate;
                foundSurface = true;
                landedOnSlope = false;
            }
        } else {
            float candidate = obj.hitbox.maxY + half;
            if (candidate <= state.y && candidate > targetY) {
                targetY = candidate;
                foundSurface = true;
                landedOnSlope = false;
            }
        }
    }

    // Exact GD 2.2091: teleporting upward with no ceiling bound and no overhead solid shoots
    // +3000u into the sky and kills the player immediately (never landing on an invisible air shelf!).
    if (!foundSurface) {
        state.alive = false;
        return;
    }

    // Check if the landing point overlaps any hazard (exact Circle / OBB / HazardSlope / AABB!).
    Rect landingBox{ state.x - half, targetY - half, state.x + half, targetY + half };
    for (auto const& rawObj : objects) {
        WorldObject movedCopy{};
        WorldObject const* objPtr = &rawObj;
        if (state.groupEffectCount > 0 && rawObj.groupCount > 0) {
            if (!resolveGroupEffectsImpl(state, rawObj, movedCopy, objPtr)) {
                continue;
            }
        }
        WorldObject const& obj = *objPtr;
        if (obj.hitbox.maxX < landingBox.minX - 60.f || obj.hitbox.minX > landingBox.maxX + 60.f) {
            continue;
        }
        if (obj.kind == ObjectKind::Hazard) {
            if (obj.isCircle) {
                if (circleRectDistance(landingBox, obj.hitbox) <= hazardPadding * 0.75f) {
                    state.alive = false;
                    return;
                }
            } else if (obj.isOBB) {
                if (obbRectSeparation(landingBox, obj) <= hazardPadding) {
                    state.alive = false;
                    return;
                }
            } else if (landingBox.intersects(obj.hitbox.expanded(hazardPadding))) {
                state.alive = false;
                return;
            }
        } else if (obj.kind == ObjectKind::HazardSlope) {
            float const dPlane = slopeAirDistance(obj, state.x, targetY) - half;
            if (landingBox.expanded(hazardPadding).intersects(obj.hitbox) && dPlane <= hazardPadding) {
                state.alive = false;
                return;
            }
        }
    }

    state.y = targetY;
    state.vy = 0.f;
    state.upsideDown = !state.upsideDown;
    state.onGround = true;
    state.onSlope = landedOnSlope;
    state.slopeLaunchVy = 0.f;
}

StepMetrics PhysicsSim::step(
    SimState& state,
    bool holdButton,
    float dt,
    std::span<WorldObject const> objects,
    ActivatedSet& activated,
    float hazardPadding,
    bool isPlayer2
) noexcept {
    StepMetrics metrics{};
    if (!state.alive || dt <= 0.f) {
        return metrics;
    }

    bool const risingEdge = holdButton && !state.holding;
    if (risingEdge) {
        state.jumpBuffered = true;
    } else if (!holdButton) {
        state.jumpBuffered = false;
    }

    float gravSign = state.upsideDown ? -1.f : 1.f;
    float dirX = state.goingLeft ? -1.f : 1.f;
    float vx = horizontalSpeed(state);
    float const gMod = state.gravityMod > 0.1f ? state.gravityMod : 1.f;

    float const prevX = state.x;
    float const prevY = state.y;
    float startVy = state.vy;
    float half = outerHalfSize(state);
    bool const wasOnSlope = state.onSlope;
    float const prevSlopeLaunchVy = state.slopeLaunchVy;

    // Advance any simulated Move/Toggle group effects triggered earlier along this branch.
    for (uint8_t gi = 0; gi < state.groupEffectCount; ++gi) {
        state.groupEffects[gi].elapsed += dt;
    }

    auto applyTriggerActions = [](SimState& st, WorldObject const& trig) noexcept {
        for (uint8_t ai = 0; ai < trig.triggerActionCount && ai < WorldObject::kMaxTriggerActions; ++ai) {
            TriggerAction const& act = trig.triggerActions[ai];
            if (act.groupId <= 0) continue;
            auto pushEffect = [&](ActiveGroupEffect const& eff) noexcept {
                if (st.groupEffectCount < SimState::kMaxGroupEffects) {
                    st.groupEffects[st.groupEffectCount++] = eff;
                } else {
                    for (uint8_t k = 1; k < SimState::kMaxGroupEffects; ++k) {
                        st.groupEffects[k - 1] = st.groupEffects[k];
                    }
                    st.groupEffects[SimState::kMaxGroupEffects - 1] = eff;
                }
            };
            if (act.isToggle) {
                bool updated = false;
                for (uint8_t gi = 0; gi < st.groupEffectCount; ++gi) {
                    if (st.groupEffects[gi].groupId == act.groupId
                        && st.groupEffects[gi].moveX == 0
                        && st.groupEffects[gi].moveY == 0) {
                        st.groupEffects[gi].disabled = act.toggleActivate ? 0u : 1u;
                        updated = true;
                        break;
                    }
                }
                if (!updated) {
                    pushEffect(ActiveGroupEffect{ act.groupId, 0, 0, 0, 0.f, act.toggleActivate ? uint8_t{ 0 } : uint8_t{ 1 } });
                }
            } else {
                pushEffect(ActiveGroupEffect{ act.groupId, act.moveX, act.moveY, act.durationMs, 0.f, 0 });
            }
        }
    };

    auto resolveGroupEffects = [](SimState const& st, WorldObject const& orig, WorldObject& copy, WorldObject const*& outPtr) noexcept -> bool {
        return resolveGroupEffectsImpl(st, orig, copy, outPtr);
    };

    auto isObjAlreadyActivated = [isPlayer2](WorldObject const& o) noexcept {
        return isPlayer2 ? o.alreadyActivatedP2 : o.alreadyActivated;
    };

    auto isFlyingToggleMode = [](PlayerMode m) noexcept {
        return m == PlayerMode::Ship
            || m == PlayerMode::UFO
            || m == PlayerMode::Wave
            || m == PlayerMode::Swing;
    };

    bool usedRegularOrbThisStep = false;
    bool deferredStackedPortalOrb = false;

    // Exact GD 2.2091 PlayerObject::pushButton -> ringJump() pre-update orb activation:
    // - On risingEdge (or buffered hold for non-flying modes), if ALREADY overlapping an
    //   unactivated orb (with no unactivated Portal/Pad stacked at the same spot), fire the
    //   orb BEFORE updateJump() and consume the press so:
    //     1) UFO NEVER fires a phantom +378 u/s UFO hop on top of PinkOrb (+240.9 u/s)
    //        (which caused +2.3u vertical error at 60Hz / +0.6u at 240Hz on Amethyst 0-2%!),
    //     2) Swing NEVER flips gravity before firing an orb,
    //     3) Grounded Cube NEVER pre-jumps +9.55u off the floor before a DashOrb (CraZy III!),
    //     4) Ship/UFO/Wave/Swing NEVER activate orbs via buffered pre-hold (playerTouchedRing).
    bool const canBufferOrbPre = !isFlyingToggleMode(state.mode);
    if (!state.isDashing && (risingEdge || (canBufferOrbPre && state.jumpBuffered))) {
        Rect const startOuter = outerRect(state);
        bool hasUnactivatedPortalOrPad = false;
        WorldObject preOrbStorage{};
        WorldObject const* preOrb = nullptr;
        for (auto const& rawObj : objects) {
            WorldObject movedCopy{};
            WorldObject const* objPtr = &rawObj;
            if (state.groupEffectCount > 0 && rawObj.groupCount > 0) {
                if (!resolveGroupEffects(state, rawObj, movedCopy, objPtr)) {
                    continue;
                }
            }
            WorldObject const& obj = *objPtr;
            if (obj.hitbox.maxX < startOuter.minX - 6.f || obj.hitbox.minX > startOuter.maxX + 6.f) {
                continue;
            }
            if (isObjAlreadyActivated(obj) || activated.contains(obj.uniqueId)) continue;
            ObjectKind const ok = obj.kind;
            if ((ok >= ObjectKind::PortalCube && ok <= ObjectKind::PortalSpeedFastest)
                || (ok >= ObjectKind::YellowPad && ok <= ObjectKind::SpiderPad)) {
                if (startOuter.intersects(obj.hitbox)) {
                    hasUnactivatedPortalOrPad = true;
                    break;
                }
            } else if (!preOrb && (ok >= ObjectKind::YellowOrb && ok <= ObjectKind::TriggerOrb)) {
                float const orbInset = (hazardPadding > 0.f
                    && obj.hitbox.width() > 10.f
                    && obj.hitbox.height() > 10.f)
                    ? std::min(hazardPadding * 2.0f, 1.5f)
                    : 0.f;
                if (startOuter.intersects(obj.hitbox.expanded(-orbInset))) {
                    if (objPtr == &movedCopy) {
                        preOrbStorage = movedCopy;
                        preOrb = &preOrbStorage;
                    } else {
                        preOrb = &rawObj;
                    }
                }
            }
        }

        if (hasUnactivatedPortalOrPad) {
            deferredStackedPortalOrb = true;
        } else if (preOrb) {
            WorldObject const& obj = *preOrb;
            if (!obj.isMultiActivate) {
                activated.insert(obj.uniqueId);
            }
            if (obj.kind != ObjectKind::TriggerOrb) {
                usedRegularOrbThisStep = true;
                state.onGround = false;
                state.onSlope = false;
                state.slopeLaunchVy = 0.f;
                state.robotBoosting = false;
            }
            state.jumpBuffered = false;
            metrics.hitOrbOrPad = true;

            if (obj.reversesPlayer) {
                state.goingLeft = !state.goingLeft;
            }

            float const gSign = state.upsideDown ? -1.f : 1.f;
            float const yJump = cubeJumpVelocity(state);
            float const orbModeScale = (state.mode == PlayerMode::Ball || state.mode == PlayerMode::Spider)
                ? 0.7f
                : (state.mode == PlayerMode::Swing ? 0.6f : 1.0f);

            switch (obj.kind) {
                case ObjectKind::YellowOrb: {
                    float mod = (state.mode == PlayerMode::Robot) ? 0.9f : 1.0f;
                    state.vy = yJump * mod * orbModeScale * gSign;
                    break;
                }
                case ObjectKind::PinkOrb: {
                    float mod = 0.72f;
                    if (state.mode == PlayerMode::Ship) mod = 0.37f;
                    else if (state.mode == PlayerMode::UFO) mod = 0.42f;
                    else if (state.mode == PlayerMode::Ball) mod = 0.77f;
                    state.vy = yJump * mod * orbModeScale * gSign;
                    break;
                }
                case ObjectKind::RedOrb: {
                    float mod = 1.38f;
                    if (state.mode == PlayerMode::Ship) mod = state.mini ? 1.40f : 1.0f;
                    else if (state.mode == PlayerMode::UFO) mod = state.mini ? 1.36f : 1.02f;
                    else if (state.mode == PlayerMode::Ball) mod = 1.34f;
                    else if (state.mode == PlayerMode::Robot) mod = 1.28f;
                    else if (state.mode == PlayerMode::Spider) mod = 1.34f;
                    state.vy = yJump * mod * orbModeScale * gSign;
                    break;
                }
                case ObjectKind::BlueOrb: {
                    state.vy = yJump * 0.4f * orbModeScale * gSign;
                    state.upsideDown = !state.upsideDown;
                    metrics.flippedGravity = true;
                    break;
                }
                case ObjectKind::GreenOrb: {
                    state.upsideDown = !state.upsideDown;
                    metrics.flippedGravity = true;
                    float const ng = state.upsideDown ? -1.f : 1.f;
                    float mod = (state.mode == PlayerMode::Ship) ? 0.7f : 1.0f;
                    state.vy = yJump * mod * orbModeScale * ng;
                    break;
                }
                case ObjectKind::BlackOrb: {
                    bool flying = isFlyingToggleMode(state.mode);
                    float dropUnits = flying
                        ? (-14.0f * (state.mode == PlayerMode::UFO ? 0.8f : 1.0f))
                        : (-15.0f * (state.mode == PlayerMode::Spider ? 1.1f : 1.0f));
                    state.vy = dropUnits * 54.0f * gSign;
                    break;
                }
                case ObjectKind::SpiderOrb: {
                    if (state.upsideDown != obj.facingDown) {
                        state.upsideDown = !state.upsideDown;
                    }
                    performSpiderTeleport(state, objects, hazardPadding);
                    if (!state.alive) {
                        state.holding = holdButton;
                        return metrics;
                    }
                    break;
                }
                case ObjectKind::DashOrb: {
                    state.isDashing = true;
                    state.dashAngleRad = computeDashAngleRad(obj.rotationDeg, state.goingLeft);
                    state.dashSpeed = horizontalSpeed(state);
                    state.dashElapsed = 0.f;
                    state.dashMaxDuration = obj.dashMaxDuration;
                    state.dashEndBoost = obj.dashEndBoost;
                    state.vy = 0.f;
                    break;
                }
                case ObjectKind::GravityDashOrb: {
                    state.upsideDown = !state.upsideDown;
                    metrics.flippedGravity = true;
                    state.isDashing = true;
                    state.dashAngleRad = computeDashAngleRad(obj.rotationDeg, state.goingLeft);
                    state.dashSpeed = horizontalSpeed(state);
                    state.dashElapsed = 0.f;
                    state.dashMaxDuration = obj.dashMaxDuration;
                    state.dashEndBoost = obj.dashEndBoost;
                    state.vy = 0.f;
                    break;
                }
                case ObjectKind::TeleportOrb: {
                    if (obj.hasTeleportTarget) {
                        if (!obj.teleportIgnoreX) {
                            state.x = obj.teleportSaveOffset
                                ? (obj.teleportX + (state.x - obj.hitbox.centerX()))
                                : obj.teleportX;
                        }
                        if (!obj.teleportIgnoreY) {
                            state.y = obj.teleportSaveOffset
                                ? (obj.teleportY + (state.y - obj.hitbox.centerY()))
                                : obj.teleportY;
                            if (state.hasCeiling) {
                                float span = std::max(state.ceilingY - state.floorY, 240.f);
                                state.floorY = std::max(kGroundFloorY, state.y - span * 0.5f);
                                state.ceilingY = state.floorY + span;
                            }
                        }
                        if (obj.teleportGravityMode == 1) state.upsideDown = false;
                        else if (obj.teleportGravityMode == 2) state.upsideDown = true;
                        else if (obj.teleportGravityMode == 3) state.upsideDown = !state.upsideDown;
                    }
                    break;
                }
                case ObjectKind::TriggerOrb:
                    applyTriggerActions(state, obj);
                    metrics.hitTriggerSwitch = true;
                    break;
                default:
                    break;
            }
            gravSign = state.upsideDown ? -1.f : 1.f;
            dirX = state.goingLeft ? -1.f : 1.f;
            vx = horizontalSpeed(state);
            startVy = state.vy;
        }
    }

    // 1. Apply input & vertical kinematics for the active gamemode.
    if (state.isDashing) {
        bool const dashExpired = (state.dashMaxDuration > 0.01f)
            && (state.dashElapsed >= state.dashMaxDuration);
        if (!holdButton || dashExpired) {
            // Exact GD 2.2091 PlayerObject::stopDashing (0x4f4850): Classic Mode keeps vy == 0.0
            // (or applies GD 2.2 DashRingObject::m_endBoost when configured on the Dash Orb).
            state.isDashing = false;
            state.vy = (std::abs(state.dashEndBoost) > 0.01f)
                ? (state.dashEndBoost * 54.0f * (state.upsideDown ? -1.f : 1.f))
                : 0.f;
            state.dashElapsed = 0.f;
            state.dashMaxDuration = 0.f;
            state.dashEndBoost = 0.f;
        } else {
            // Exact GD 2.2091 Classic Dash Orb (PlayerObject::update 0x4e6fc0):
            // uses LIVE horizontal speed `vx` (so mid-dash Speed Portals apply immediately!),
            // dy = vx * tan(clampedAngle) * dt, and m_yVelocity = 0.0!
            float const clampedRad = std::clamp(state.dashAngleRad, -1.22173048f, 1.22173048f);
            float const dashVx = vx;
            float const dashVy = dashVx * std::tan(clampedRad);
            state.x += dashVx * dirX * dt;
            state.y += dashVy * dt;
            state.dashSpeed = dashVx;
            state.dashElapsed += dt;
            state.vy = 0.f;
            state.onGround = false;
        }
    }

    if (!state.isDashing) {
        // Track velocity before continuous acceleration so coarse Pass 1 (60Hz/120Hz) uses
        // the exact N-tick GD 240Hz symplectic-Euler integral (zero height drift), while exact
        // 240Hz Pass 2 (dt <= 1/180s) uses GD 2.2091's 1-tick symplectic Euler + tap-vs-auto-jump!
        startVy = state.vy;
        bool autoJumpHoldTakeoff = false;

        switch (state.mode) {
            case PlayerMode::Cube: {
                // J-Block (ID 1813 / m_stateNoAutoJump): disables Cube auto-jump on continued hold!
                // Never fire a phantom ground jump on the exact tick a regular orb (e.g. SpiderOrb / TeleportOrb)
                // already consumed the press and placed the player onto a target surface!
                bool const canCubeJump = !usedRegularOrbThisStep && (state.noAutoJump
                    ? (risingEdge || state.jumpBuffered)
                    : holdButton);
                if (state.onGround && canCubeJump) {
                    float baseJump = cubeJumpVelocity(state) * gravSign;
                    state.vy = baseJump;
                    if (wasOnSlope && prevSlopeLaunchVy * gravSign > 0.f) {
                        // Exact GD PlayerObject::updateJump: add modifiedSlopeYVel * 0.25f, capped at 1.4x jump!
                        state.vy += prevSlopeLaunchVy * 0.25f;
                        float maxVel = baseJump * 1.4f;
                        if (gravSign > 0.f) state.vy = std::min(state.vy, maxVel);
                        else state.vy = std::max(state.vy, maxVel);
                    }
                    startVy = state.vy;
                    state.onGround = false;
                    state.onSlope = false;
                    state.slopeLaunchVy = 0.f;
                    state.jumpBuffered = false;
                    metrics.jumped = true;
                    // Exact GD 2.2091 PlayerObject::updateJump:
                    // - Held auto-jump (!risingEdge): first 1/240s tick sets vy WITHOUT subtracting gravity!
                    // - Rising-edge tap (risingEdge): pushButton() calls updateJump(0) then playerUpdate subtracts g*dt!
                    autoJumpHoldTakeoff = !risingEdge;
                }
                float const gravDt = autoJumpHoldTakeoff
                    ? std::max(0.f, dt - (1.0f / 240.0f))
                    : dt;
                if (gravDt > 0.f) {
                    float grav = cubeGravity(state) * gMod;
                    state.vy -= grav * gravSign * gravDt;
                    if (state.vy * gravSign < -kCubeMaxFall) {
                        state.vy = -kCubeMaxFall * gravSign;
                    }
                }
                break;
            }
            case PlayerMode::Ship: {
                // Exact GD 2.2091 PlayerObject::updateJump Ship acceleration (4 asymmetric regimes):
                //   Hold + falling:  +0.5 / sizeFactor * rawGrav  (+1397 normal / +1644 mini)
                //   Hold + rising:   +0.4 / sizeFactor * rawGrav  (+1118 normal / +1315 mini)
                //   Free + falling:  -0.32 / sizeFactor * grav    (-894  normal / -1052 mini)
                //   Free + rising:   -0.48 / sizeFactor * grav    (-1341 normal / -1578 mini)
                float const sizeFactor = state.mini ? 0.85f : 1.0f;
                bool const fallingBugged = isFallingBugged(state);

                float shipYVelFactor = 0.8f;
                if (holdButton) {
                    shipYVelFactor = -1.0f;
                } else if (!fallingBugged) {
                    shipYVelFactor = 1.2f;
                }

                float const effectiveBaseGrav = (shipYVelFactor >= 0.f)
                    ? (kBaseVehicleGravity * gMod)
                    : kBaseVehicleGravity;
                float const gravCoeff = (holdButton && fallingBugged) ? 0.5f : 0.4f;
                float const acc = -shipYVelFactor * effectiveBaseGrav * gravCoeff / sizeFactor;

                state.vy += acc * gravSign * dt;
                float const maxUp = (8.0f / sizeFactor) * 54.0f;
                float const maxDown = (6.4f / sizeFactor) * 54.0f;
                float const signedVy = std::clamp(state.vy * gravSign, -maxDown, maxUp);
                state.vy = signedVy * gravSign;
                state.onGround = false;
                break;
            }
            case PlayerMode::Ball: {
                // Exact GD 2.2091 PlayerObject::updateJump (0x4EA0DE) + flipGravity (0x4F8563):
                // 1. Sets vy = oldFlip * m_yStart * vehicleScale (+ slope*0.25 if on uphill slope, cap 1.4x)
                // 2. Calls flipGravity() which multiplies vy *= 0.5
                // 3. Multiplies vy *= 0.6 -> exact net initial flip velocity = 0.30 * yJump
                //    (~181.1 u/s normal, ~144.9 u/s mini — NOT 0.60 * yJump!).
                // 4. Buffered landing flip (!risingEdge) exits updateJump without tick-0 gravity;
                //    fresh tap (risingEdge) triggers updateJump(0) in pushButton then applies g*dt!
                if (state.onGround && (risingEdge || state.jumpBuffered) && !usedRegularOrbThisStep) {
                    float const oldGravSign = state.upsideDown ? -1.f : 1.f;
                    float baseFlip = cubeJumpVelocity(state) * oldGravSign;
                    float preFlipVy = baseFlip;
                    if (wasOnSlope && prevSlopeLaunchVy * oldGravSign > 0.f) {
                        preFlipVy += prevSlopeLaunchVy * 0.25f;
                        float const maxVel = baseFlip * 1.4f;
                        if (oldGravSign > 0.f) preFlipVy = std::min(preFlipVy, maxVel);
                        else preFlipVy = std::max(preFlipVy, maxVel);
                    }
                    state.upsideDown = !state.upsideDown;
                    state.vy = preFlipVy * 0.30f; // 0.5 (flipGravity) * 0.6 (updateJump Ball)
                    startVy = state.vy;
                    state.onGround = false;
                    state.onSlope = false;
                    state.slopeLaunchVy = 0.f;
                    state.jumpBuffered = false;
                    metrics.jumped = true;
                    autoJumpHoldTakeoff = !risingEdge;
                }
                float const gravDt = autoJumpHoldTakeoff
                    ? std::max(0.f, dt - (1.0f / 240.0f))
                    : dt;
                if (gravDt > 0.f) {
                    float curGrav = state.upsideDown ? -1.f : 1.f;
                    float grav = kBallGravity * gMod;
                    state.vy -= grav * curGrav * gravDt;
                    if (state.vy * curGrav < -kBallMaxFall) {
                        state.vy = -kBallMaxFall * curGrav;
                    }
                }
                break;
            }
            case PlayerMode::UFO: {
                float const sizeFactor = state.mini ? 0.85f : 1.0f;
                if (risingEdge && !usedRegularOrbThisStep) {
                    float const jumpSpeed = (state.mini ? (8.0f * 0.85f) : 7.0f) * 54.0f;
                    if (state.vy * gravSign < jumpSpeed) {
                        state.vy = jumpSpeed * gravSign;
                        startVy = state.vy;
                    }
                    state.onGround = false;
                    state.jumpBuffered = false;
                    metrics.jumped = true;
                }
                float const ufoFactor = isFallingBugged(state) ? 0.8f : 1.2f;
                float const grav = kBaseVehicleGravity * gMod * ufoFactor * 0.5f / sizeFactor;
                state.vy -= grav * gravSign * dt;
                float const maxUp = (8.0f / sizeFactor) * 54.0f;
                float const maxDown = (6.4f / sizeFactor) * 54.0f;
                float const signedVy = std::clamp(state.vy * gravSign, -maxDown, maxUp);
                state.vy = signedVy * gravSign;
                break;
            }
            case PlayerMode::Wave: {
                float slope = state.mini ? 2.0f : 1.0f;
                state.vy = (holdButton ? 1.f : -1.f) * slope * vx * gravSign;
                startVy = state.vy;
                state.onGround = false;
                break;
            }
            case PlayerMode::Robot: {
                // Exact GD 2.2091 PlayerObject::updateJump Robot physics:
                // - Takeoff requires fresh press / buffered press (m_jumpBuffered && m_stateRingJump);
                //   holding continuously across a landing or portal NEVER auto-jumps!
                // - Initial impulse = 0.5 * cubeJumpVelocity (302 u/s normal, 241 u/s mini).
                // - While holding in mid-air up to m_accelerationOrSpeed == 1.5 (0.2778s),
                //   +gravity and -gravity cancel to EXACT ZERO vertical gravity (constant climb!),
                //   yielding variable jump heights from 18u (tap) up to 102u (3.4-block full hold).
                float const robotGrav = cubeGravity(state) * 0.9f * gMod;
                if (state.onGround && (risingEdge || state.jumpBuffered) && !usedRegularOrbThisStep) {
                    float baseJump = cubeJumpVelocity(state) * 0.5f * gravSign;
                    state.vy = baseJump;
                    if (wasOnSlope && prevSlopeLaunchVy * gravSign > 0.f) {
                        state.vy += prevSlopeLaunchVy * 0.25f;
                        float maxVel = baseJump * 1.4f;
                        if (gravSign > 0.f) state.vy = std::min(state.vy, maxVel);
                        else state.vy = std::max(state.vy, maxVel);
                    }
                    startVy = state.vy;
                    state.robotBoosting = true;
                    state.robotBoostProgress = 0.f;
                    state.onGround = false;
                    state.onSlope = false;
                    state.slopeLaunchVy = 0.f;
                    state.jumpBuffered = false;
                    metrics.jumped = true;
                } else if (state.robotBoosting && holdButton && state.robotBoostProgress < kRobotMaxBoost) {
                    float const remBoostSec = (kRobotMaxBoost - state.robotBoostProgress) / kRobotBoostRate;
                    if (dt <= remBoostSec) {
                        state.robotBoostProgress += dt * kRobotBoostRate;
                    } else {
                        state.robotBoostProgress = kRobotMaxBoost;
                        float const coastDt = dt - remBoostSec;
                        state.vy -= robotGrav * gravSign * coastDt;
                    }
                    if (isFallingBugged(state)) {
                        state.robotBoosting = false;
                    }
                } else {
                    state.vy -= robotGrav * gravSign * dt;
                    if (state.vy * gravSign < -kCubeMaxFall) {
                        state.vy = -kCubeMaxFall * gravSign;
                    }
                    if (!holdButton || isFallingBugged(state)) {
                        state.robotBoosting = false;
                    }
                }
                break;
            }
            case PlayerMode::Spider: {
                if (state.onGround && (risingEdge || state.jumpBuffered) && !usedRegularOrbThisStep) {
                    state.jumpBuffered = false;
                    metrics.jumped = true;
                    performSpiderTeleport(state, objects, hazardPadding);
                    if (!state.alive) {
                        state.holding = holdButton;
                        return metrics;
                    }
                    startVy = state.vy;
                } else {
                    float grav = kBallGravity * gMod;
                    state.vy -= grav * gravSign * dt;
                    if (state.vy * gravSign < -kCubeMaxFall) {
                        state.vy = -kCubeMaxFall * gravSign;
                    }
                }
                break;
            }
            case PlayerMode::Swing: {
                if (risingEdge && !usedRegularOrbThisStep) {
                    state.upsideDown = !state.upsideDown;
                    state.vy *= 0.8f;
                    startVy = state.vy;
                    state.jumpBuffered = false;
                }
                float curGrav = state.upsideDown ? -1.f : 1.f;
                float acc = (state.mini ? kSwingAccelMini : kSwingAccelNormal) * gMod;
                state.vy -= acc * curGrav * dt;
                state.vy = std::clamp(state.vy, -kSwingMaxVy, kSwingMaxVy);
                state.onGround = false;
                break;
            }
        }

        // Apply live GD 2.2 Force Block vertical acceleration when active (exact modeForceScale).
        if (std::abs(state.forceAccelY) > 1.f && state.mode != PlayerMode::Wave) {
            float modeForceScale = 1.0f;
            switch (state.mode) {
                case PlayerMode::Ship:  modeForceScale = state.mini ? 0.5875f : 0.47f; break;
                case PlayerMode::UFO:   modeForceScale = state.mini ? 0.725f : 0.58f; break;
                case PlayerMode::Swing: modeForceScale = state.mini ? 0.615f : 0.40f; break;
                case PlayerMode::Ball:
                case PlayerMode::Spider: modeForceScale = 0.60f; break;
                case PlayerMode::Robot: modeForceScale = 0.90f; break;
                default: break;
            }
            state.vy += state.forceAccelY * modeForceScale * dt;
        }

        state.x += vx * dirX * dt;
        // Algebraically EXACT integral of N real 240Hz GD symplectic-Euler ticks over any coarse dt:
        //   Normal/tap step:  y += (0.5*(startVy + vy) + 0.5*(vy - startVy) * (1/240)/dt) * dt
        //   Held auto-jump:   tick 0 skips gravity, ticks 1..N-1 subtract g/240 -> exact sum is 0.5*(startVy + vy)*dt!
        float const exact240Ratio = autoJumpHoldTakeoff
            ? 0.0f
            : std::min(1.0f, (1.0f / 240.0f) / dt);
        float const integratedVy = 0.5f * (startVy + state.vy)
            + 0.5f * (state.vy - startVy) * exact240Ratio;
        state.y += integratedVy * dt;
    }

    state.holding = holdButton;

    bool landedThisStep = false;
    bool touchedSlopeThisStep = false;
    float newSlopeLaunchVy = 0.f;

    // 2. Floor and ceiling constraints.
    float minAllowedY = state.floorY + half;
    if (state.y <= minAllowedY) {
        state.y = minAllowedY;
        if (state.vy < 0.f) state.vy = 0.f;
        if (!state.upsideDown) {
            landedThisStep = true;
            state.robotBoosting = false;
            state.robotBoostProgress = kRobotMaxBoost;
        }
    }

    if (state.hasCeiling) {
        float maxAllowedY = state.ceilingY - half;
        if (state.y >= maxAllowedY) {
            state.y = maxAllowedY;
            if (state.vy > 0.f) state.vy = 0.f;
            if (state.upsideDown) {
                landedThisStep = true;
                state.robotBoosting = false;
                state.robotBoostProgress = kRobotMaxBoost;
            }
        }
    } else if (state.y > state.ceilingY + 250.f || state.y < state.floorY - 250.f) {
        // Out of level vertical bounds.
        state.alive = false;
        return metrics;
    }

    // 3. Collide with nearby level objects in exact GD 2.2091 GJBaseGameLayer::collisionCheckObjects
    //    (0x31bce0) phase order:
    //    - Phase A: Modifier blocks (D/H/S/J/F), Gamemode/Gravity/Size/Speed/Teleport Portals,
    //               Line Triggers, and Jump Pads (immediately refreshing hitbox on mode/size/teleport!).
    //    - Phase B: Jump Orbs (so stacked Portal+Orb combos like Amethyst x=299 PortalUFO+PinkOrb
    //               or Tidal Wave x=915 PortalRegular+Teleport+GreenOrb ALWAYS use the new mode/size!).
    //    - Phase C: Solids, Breakables, Slopes, and Hazards using the updated player rect.
    Rect pOuter = outerRect(state);
    Rect pInner = innerRect(state);
    constexpr float kSnapTolerance = 11.5f;

    bool touchedDBlock = false;
    bool touchedHBlock = false;
    bool touchedJBlock = false;
    bool touchedFBlock = false;

    // ---- Phase A: Modifier blocks, Portals, Triggers, and Jump Pads ----
    bool sawAnyOrb = false;
    for (auto const& rawObj : objects) {
        ObjectKind const ok = rawObj.kind;
        if (ok == ObjectKind::None || (static_cast<uint8_t>(ok) - 1u) < 5u) {
            continue;
        }
        WorldObject movedCopy{};
        WorldObject const* objPtr = &rawObj;
        if (state.groupEffectCount > 0 && rawObj.groupCount > 0) {
            if (!resolveGroupEffects(state, rawObj, movedCopy, objPtr)) {
                continue;
            }
        }
        WorldObject const& obj = *objPtr;
        if (obj.hitbox.maxX < pOuter.minX - 60.f || obj.hitbox.minX > pOuter.maxX + 60.f) {
            continue;
        }

        switch (ok) {
            case ObjectKind::YellowOrb:
            case ObjectKind::PinkOrb:
            case ObjectKind::RedOrb:
            case ObjectKind::BlueOrb:
            case ObjectKind::GreenOrb:
            case ObjectKind::BlackOrb:
            case ObjectKind::SpiderOrb:
            case ObjectKind::DashOrb:
            case ObjectKind::GravityDashOrb:
            case ObjectKind::TeleportOrb:
            case ObjectKind::TriggerOrb:
                sawAnyOrb = true;
                break;
            case ObjectKind::BlockD:
                if (pOuter.intersects(obj.hitbox)) { touchedDBlock = true; state.dartSlide = true; }
                break;
            case ObjectKind::BlockH:
                if (pOuter.intersects(obj.hitbox)) { touchedHBlock = true; state.hitHeadSafe = true; }
                break;
            case ObjectKind::BlockS:
                // Exact GD 2.2091 collisionCheckObjects case 0x725 (ID 1829):
                // stopDashing() with vy = 0.0 and clear buffered hold state.
                if (pOuter.intersects(obj.hitbox) && state.isDashing) {
                    state.isDashing = false;
                    state.vy = 0.f;
                    state.dashElapsed = 0.f;
                    state.dashMaxDuration = 0.f;
                    state.dashEndBoost = 0.f;
                    state.jumpBuffered = false;
                }
                break;
            case ObjectKind::BlockJ:
                if (pOuter.intersects(obj.hitbox)) { touchedJBlock = true; state.noAutoJump = true; }
                break;
            case ObjectKind::BlockF:
                if (pOuter.intersects(obj.hitbox)) { touchedFBlock = true; state.flipGravityOnHead = true; }
                break;

            // ---- Jump Pads (automatic on touch — exact GD 2.2091 getBumpMod + propellPlayer) ----
            case ObjectKind::YellowPad:
            case ObjectKind::PinkPad:
            case ObjectKind::RedPad:
            case ObjectKind::GravityPad:
            case ObjectKind::SpiderPad: {
                if (isObjAlreadyActivated(obj) || activated.contains(obj.uniqueId)) break;
                if (!pOuter.intersects(obj.hitbox)) break;

                // GravityPad ONLY activates when player gravity matches pad orientation!
                if (obj.kind == ObjectKind::GravityPad && state.upsideDown != obj.facingDown) {
                    break;
                }

                if (!obj.isMultiActivate) {
                    activated.insert(obj.uniqueId);
                }
                metrics.hitOrbOrPad = true;
                landedThisStep = false;
                state.onGround = false;
                state.robotBoosting = false;

                if (obj.reversesPlayer) {
                    state.goingLeft = !state.goingLeft;
                }

                float const gSign = state.upsideDown ? -1.f : 1.f;
                float const vehicleScale = state.mini ? 0.8f : 1.0f;
                float const padModeScale = (state.mode == PlayerMode::Ball
                    || state.mode == PlayerMode::Spider
                    || state.mode == PlayerMode::Swing) ? 0.6f : 1.0f;
                constexpr float kPadBaseVel = 864.0f; // 16.0 * 54.0

                if (obj.kind == ObjectKind::YellowPad) {
                    state.vy = 1.0f * kPadBaseVel * vehicleScale * padModeScale * gSign;
                } else if (obj.kind == ObjectKind::PinkPad) {
                    float mod = 0.65f;
                    if (state.mode == PlayerMode::Ship) mod = 0.35f;
                    else if (state.mode == PlayerMode::UFO) mod = 0.40f;
                    else if (state.mode == PlayerMode::Ball || state.mode == PlayerMode::Spider) mod = 0.70f;
                    state.vy = mod * kPadBaseVel * vehicleScale * padModeScale * gSign;
                } else if (obj.kind == ObjectKind::RedPad) {
                    float mod = 1.25f;
                    if (state.mode == PlayerMode::Ship) mod = state.mini ? 0.95f : 0.63f;
                    else if (state.mode == PlayerMode::UFO) mod = state.mini ? 0.98f : 0.60f;
                    state.vy = mod * kPadBaseVel * vehicleScale * padModeScale * gSign;
                } else if (obj.kind == ObjectKind::GravityPad) {
                    // Exact GD 2.2091 gravityPad: propellPlayer(0.8f) followed by flipGravity()
                    // which halves m_yVelocity *= 0.5 -> exact net launch = 0.4 * kPadBaseVel (345.6 u/s)!
                    state.vy = 0.4f * kPadBaseVel * vehicleScale * padModeScale * gSign;
                    state.upsideDown = !state.upsideDown;
                    metrics.flippedGravity = true;
                } else if (obj.kind == ObjectKind::SpiderPad) {
                    if (state.upsideDown != obj.facingDown) {
                        state.upsideDown = !state.upsideDown;
                    }
                    performSpiderTeleport(state, objects, hazardPadding);
                    if (!state.alive) return metrics;
                    pOuter = outerRect(state);
                    pInner = innerRect(state);
                }
                break;
            }

            // ---- Gamemode / Gravity / Size / Speed / Teleport Portals & Line Triggers ----
            case ObjectKind::PortalCube:
            case ObjectKind::PortalShip:
            case ObjectKind::PortalBall:
            case ObjectKind::PortalUFO:
            case ObjectKind::PortalWave:
            case ObjectKind::PortalRobot:
            case ObjectKind::PortalSpider:
            case ObjectKind::PortalSwing:
            case ObjectKind::PortalGravityNormal:
            case ObjectKind::PortalGravityInverse:
            case ObjectKind::PortalGravityToggle:
            case ObjectKind::PortalMini:
            case ObjectKind::PortalRegular:
            case ObjectKind::PortalDual:
            case ObjectKind::PortalSolo:
            case ObjectKind::PortalTeleport:
            case ObjectKind::TriggerReverse:
            case ObjectKind::TriggerTimeWarp:
            case ObjectKind::TriggerGravity:
            case ObjectKind::PortalSpeedSlow:
            case ObjectKind::PortalSpeedNormal:
            case ObjectKind::PortalSpeedFast:
            case ObjectKind::PortalSpeedFaster:
            case ObjectKind::PortalSpeedFastest: {
                if (isObjAlreadyActivated(obj) || activated.contains(obj.uniqueId)) break;
                if (!pOuter.intersects(obj.hitbox)) break;
                if (!obj.isMultiActivate) {
                    activated.insert(obj.uniqueId);
                }
                metrics.hitPortal = true;

                if (obj.reversesPlayer) {
                    state.goingLeft = !state.goingLeft;
                }

                PlayerMode const prevMode = state.mode;
                bool const wasWave = (prevMode == PlayerMode::Wave);
                bool const wasMini = state.mini;
                bool const wasUpsideDown = state.upsideDown;
                float const prevSpeed = state.playerSpeed;

                auto applyPreviousModeExit = [&]() {
                    if (wasWave) {
                        // Exact GD PlayerObject::toggleDartMode(false): converts Wave slope vy
                        // back to GD's halved exit velocity so Mini Wave -> Cube never launches at +-936 u/s.
                        state.vy *= wasMini ? 0.22f : 0.44f;
                    } else if (isFlyingToggleMode(prevMode)) {
                        // Exact GD 2.2091 toggleFlyMode/toggleBirdMode/toggleSwingMode(false): halves vy.
                        state.vy *= 0.5f;
                    }
                };

                auto setBoundedMode = [&](PlayerMode m, float spanHeight) {
                    if (state.mode != m) {
                        applyPreviousModeExit();
                        // Exact GD 2.2091 toggleMode: ONLY flying modes (Ship/UFO/Wave/Swing) halve vy
                        // and clear onGround on entry; Ball and Spider preserve vy without halving!
                        if (isFlyingToggleMode(m)) {
                            state.vy *= 0.5f;
                            state.onGround = false;
                            landedThisStep = false;
                        }
                    }
                    state.mode = m;
                    if (!state.freeMode) {
                        state.hasCeiling = true;
                        float portalCenterY = obj.hitbox.centerY();
                        float halfSpan = spanHeight * 0.5f;
                        state.floorY = std::max(kGroundFloorY, portalCenterY - halfSpan);
                        state.ceilingY = state.floorY + spanHeight;
                    } else {
                        state.hasCeiling = false;
                    }
                };

                switch (obj.kind) {
                    case ObjectKind::PortalCube:
                        if (state.mode != PlayerMode::Cube) applyPreviousModeExit();
                        state.mode = PlayerMode::Cube;
                        state.hasCeiling = false;
                        state.floorY = kGroundFloorY;
                        state.ceilingY = 3000.f;
                        break;
                    case ObjectKind::PortalRobot:
                        if (state.mode != PlayerMode::Robot) applyPreviousModeExit();
                        state.mode = PlayerMode::Robot;
                        state.hasCeiling = false;
                        state.floorY = kGroundFloorY;
                        state.ceilingY = 3000.f;
                        state.robotBoosting = false;
                        state.robotBoostProgress = kRobotMaxBoost;
                        break;
                    case ObjectKind::PortalShip:
                        setBoundedMode(PlayerMode::Ship, 300.f);
                        break;
                    case ObjectKind::PortalBall:
                        setBoundedMode(PlayerMode::Ball, 240.f);
                        break;
                    case ObjectKind::PortalUFO:
                        setBoundedMode(PlayerMode::UFO, 300.f);
                        break;
                    case ObjectKind::PortalWave:
                        setBoundedMode(PlayerMode::Wave, 300.f);
                        break;
                    case ObjectKind::PortalSpider:
                        setBoundedMode(PlayerMode::Spider, 270.f);
                        break;
                    case ObjectKind::PortalSwing:
                        setBoundedMode(PlayerMode::Swing, 300.f);
                        break;
                    case ObjectKind::PortalGravityNormal:
                        if (state.upsideDown) {
                            state.upsideDown = false;
                            state.vy *= 0.5f;
                            state.onGround = false;
                            landedThisStep = false;
                            metrics.flippedGravity = true;
                        }
                        break;
                    case ObjectKind::PortalGravityInverse:
                        if (!state.upsideDown) {
                            state.upsideDown = true;
                            state.vy *= 0.5f;
                            state.onGround = false;
                            landedThisStep = false;
                            metrics.flippedGravity = true;
                        }
                        break;
                    case ObjectKind::PortalGravityToggle:
                        state.upsideDown = !state.upsideDown;
                        state.vy *= 0.5f;
                        state.onGround = false;
                        landedThisStep = false;
                        metrics.flippedGravity = true;
                        break;
                    case ObjectKind::PortalMini:
                        state.mini = true;
                        break;
                    case ObjectKind::PortalRegular:
                        state.mini = false;
                        break;
                    case ObjectKind::PortalDual:
                        metrics.enteredDualPortal = true;
                        // Exact GD 2.2091 Dual Mode boundary floor & ceiling (300u span, even in Cube/Robot!):
                        if (!state.freeMode) {
                            state.hasCeiling = true;
                            float portalCenterY = obj.hitbox.centerY();
                            state.floorY = std::max(kGroundFloorY, portalCenterY - 150.f);
                            state.ceilingY = state.floorY + 300.f;
                        }
                        break;
                    case ObjectKind::PortalSolo:
                        metrics.exitedDualPortal = true;
                        if (!isFlyingBoundedMode(state.mode)) {
                            state.hasCeiling = false;
                            state.floorY = kGroundFloorY;
                            state.ceilingY = 3000.f;
                        }
                        break;
                    case ObjectKind::PortalTeleport:
                        if (obj.hasTeleportTarget) {
                            if (!obj.teleportIgnoreX) {
                                state.x = obj.teleportSaveOffset
                                    ? (obj.teleportX + (state.x - obj.hitbox.centerX()))
                                    : obj.teleportX;
                            }
                            if (!obj.teleportIgnoreY) {
                                state.y = obj.teleportSaveOffset
                                    ? (obj.teleportY + (state.y - obj.hitbox.centerY()))
                                    : obj.teleportY;
                                if (state.hasCeiling) {
                                    float span = std::max(state.ceilingY - state.floorY, 240.f);
                                    state.floorY = std::max(kGroundFloorY, state.y - span * 0.5f);
                                    state.ceilingY = state.floorY + span;
                                }
                            }
                            if (obj.teleportGravityMode == 1) state.upsideDown = false;
                            else if (obj.teleportGravityMode == 2) state.upsideDown = true;
                            else if (obj.teleportGravityMode == 3) state.upsideDown = !state.upsideDown;
                            pOuter = outerRect(state);
                            pInner = innerRect(state);
                        }
                        break;
                    case ObjectKind::TriggerReverse:
                        state.goingLeft = !state.goingLeft;
                        break;
                    case ObjectKind::TriggerTimeWarp:
                        if (obj.triggerValue >= 0.08f && obj.triggerValue <= 4.0f) {
                            state.timeWarp = obj.triggerValue;
                        }
                        break;
                    case ObjectKind::TriggerGravity:
                        if (obj.triggerValue >= 0.08f && obj.triggerValue <= 4.0f) {
                            state.gravityMod = obj.triggerValue;
                        }
                        break;
                    case ObjectKind::PortalSpeedSlow:
                        state.playerSpeed = 0.7f;
                        state.speedMultiplier = defaultSpeedMultiplierFor(0.7f);
                        break;
                    case ObjectKind::PortalSpeedNormal:
                        state.playerSpeed = 0.9f;
                        state.speedMultiplier = defaultSpeedMultiplierFor(0.9f);
                        break;
                    case ObjectKind::PortalSpeedFast:
                        state.playerSpeed = 1.1f;
                        state.speedMultiplier = defaultSpeedMultiplierFor(1.1f);
                        break;
                    case ObjectKind::PortalSpeedFaster:
                        state.playerSpeed = 1.3f;
                        state.speedMultiplier = defaultSpeedMultiplierFor(1.3f);
                        break;
                    case ObjectKind::PortalSpeedFastest:
                        state.playerSpeed = 1.6f;
                        state.speedMultiplier = defaultSpeedMultiplierFor(1.6f);
                        break;
                    default:
                        break;
                }

                if (state.mode != prevMode || state.mini != wasMini) {
                    half = outerHalfSize(state);
                    pOuter = outerRect(state);
                    pInner = innerRect(state);
                }

                if (state.mode != prevMode) {
                    metrics.hitGamemodePortal = true;
                    metrics.portalCenterError = std::abs(state.y - obj.hitbox.centerY());
                } else if (state.mini != wasMini
                    || std::abs(state.playerSpeed - prevSpeed) > 0.05f
                    || state.upsideDown != wasUpsideDown
                    || obj.kind == ObjectKind::PortalTeleport) {
                    metrics.hitSizeOrSpeedPortal = true;
                }
                break;
            }

            case ObjectKind::TriggerTouch: {
                if (isObjAlreadyActivated(obj) || activated.contains(obj.uniqueId)) break;
                Rect const touchSweep{
                    std::min(prevX, state.x) - half,
                    std::min(prevY, state.y) - half,
                    std::max(prevX, state.x) + half,
                    std::max(prevY, state.y) + half
                };
                // Aim solidly inside real collectible keys / small touch switches during Pass 1
                // (hazardPadding > 0) instead of grazing the outer 0.1u corner where 1-tick jitter misses!
                // Projected partner switches (height > 120u) and Pass 2 (hazardPadding == 0) stay exact.
                Rect trigBox = obj.hitbox;
                if (hazardPadding > 0.f && trigBox.width() > 14.f && trigBox.width() <= 80.f
                    && trigBox.height() > 14.f && trigBox.height() <= 80.f) {
                    float const inset = std::min(hazardPadding * 6.0f, 3.5f);
                    trigBox = trigBox.expanded(-inset);
                }
                if (!touchSweep.intersects(trigBox)) break;
                if (!obj.isMultiActivate) {
                    activated.insert(obj.uniqueId);
                }
                applyTriggerActions(state, obj);
                metrics.hitTriggerSwitch = true;
                break;
            }

            default:
                break;
        }
    }

    // ---- Phase B: Jump Orbs (after Portals/Pads so stacked Portal+Orb uses new mode/size/speed!) ----
    // Exact GD 2.2091 GJBaseGameLayer::playerTouchedRing (0x31f5a0) + PlayerObject::ringJump (0x4f6f50):
    // - Cannot trigger another orb while dashing.
    // - Ship / UFO / Wave / Swing NEVER activate orbs via buffered hold on touch — only via
    //   pre-update pushButton->ringJump (or a deferred stacked Portal+Orb risingEdge).
    // - Cube / Ball / Robot / Spider activate on touch whenever jumpBuffered is still armed
    //   (not already consumed by a jump/ring this step), or on a deferred stacked Portal+Orb press.
    bool const canPhaseBOrb = (!isFlyingToggleMode(state.mode) && state.jumpBuffered)
        || (deferredStackedPortalOrb && risingEdge);
    if (sawAnyOrb && !state.isDashing && canPhaseBOrb) {
        for (auto const& rawObj : objects) {
            if (rawObj.kind < ObjectKind::YellowOrb || rawObj.kind > ObjectKind::TriggerOrb) {
                continue;
            }
            WorldObject movedCopy{};
            WorldObject const* objPtr = &rawObj;
            if (state.groupEffectCount > 0 && rawObj.groupCount > 0) {
                if (!resolveGroupEffects(state, rawObj, movedCopy, objPtr)) {
                    continue;
                }
            }
            WorldObject const& obj = *objPtr;
            if (obj.hitbox.maxX < pOuter.minX - 60.f || obj.hitbox.minX > pOuter.maxX + 60.f) {
                continue;
            }
            switch (obj.kind) {
                case ObjectKind::YellowOrb:
                case ObjectKind::PinkOrb:
                case ObjectKind::RedOrb:
                case ObjectKind::BlueOrb:
                case ObjectKind::GreenOrb:
                case ObjectKind::BlackOrb:
                case ObjectKind::SpiderOrb:
                case ObjectKind::DashOrb:
                case ObjectKind::GravityDashOrb:
                case ObjectKind::TeleportOrb:
                case ObjectKind::TriggerOrb: {
                    if (isObjAlreadyActivated(obj) || activated.contains(obj.uniqueId)) break;
                    float const orbInset = (hazardPadding > 0.f
                        && obj.hitbox.width() > 10.f
                        && obj.hitbox.height() > 10.f)
                        ? std::min(hazardPadding * 2.0f, 1.5f)
                        : 0.f;
                    if (!pOuter.intersects(obj.hitbox.expanded(-orbInset))) break;
                    if (usedRegularOrbThisStep && obj.kind != ObjectKind::TriggerOrb) break;

                    if (!obj.isMultiActivate) {
                        activated.insert(obj.uniqueId);
                    }
                    if (obj.kind != ObjectKind::TriggerOrb) {
                        usedRegularOrbThisStep = true;
                    }
                    state.jumpBuffered = false;
                    metrics.hitOrbOrPad = true;
                    landedThisStep = false;
                    state.onGround = false;
                    state.robotBoosting = false;

                    if (obj.reversesPlayer) {
                        state.goingLeft = !state.goingLeft;
                    }

                    float const gSign = state.upsideDown ? -1.f : 1.f;
                    float const yJump = cubeJumpVelocity(state);
                    float const orbModeScale = (state.mode == PlayerMode::Ball || state.mode == PlayerMode::Spider)
                        ? 0.7f
                        : (state.mode == PlayerMode::Swing ? 0.6f : 1.0f);

                    switch (obj.kind) {
                        case ObjectKind::YellowOrb: {
                            float mod = (state.mode == PlayerMode::Robot) ? 0.9f : 1.0f;
                            state.vy = yJump * mod * orbModeScale * gSign;
                            break;
                        }
                        case ObjectKind::PinkOrb: {
                            float mod = 0.72f;
                            if (state.mode == PlayerMode::Ship) mod = 0.37f;
                            else if (state.mode == PlayerMode::UFO) mod = 0.42f;
                            else if (state.mode == PlayerMode::Ball) mod = 0.77f;
                            state.vy = yJump * mod * orbModeScale * gSign;
                            break;
                        }
                        case ObjectKind::RedOrb: {
                            float mod = 1.38f;
                            if (state.mode == PlayerMode::Ship) mod = state.mini ? 1.40f : 1.0f;
                            else if (state.mode == PlayerMode::UFO) mod = state.mini ? 1.36f : 1.02f;
                            else if (state.mode == PlayerMode::Ball) mod = 1.34f;
                            else if (state.mode == PlayerMode::Robot) mod = 1.28f;
                            else if (state.mode == PlayerMode::Spider) mod = 1.34f;
                            state.vy = yJump * mod * orbModeScale * gSign;
                            break;
                        }
                        case ObjectKind::BlueOrb: {
                            state.vy = yJump * 0.4f * orbModeScale * gSign;
                            state.upsideDown = !state.upsideDown;
                            metrics.flippedGravity = true;
                            break;
                        }
                        case ObjectKind::GreenOrb: {
                            state.upsideDown = !state.upsideDown;
                            metrics.flippedGravity = true;
                            float const ng = state.upsideDown ? -1.f : 1.f;
                            float mod = (state.mode == PlayerMode::Ship) ? 0.7f : 1.0f;
                            state.vy = yJump * mod * orbModeScale * ng;
                            break;
                        }
                        case ObjectKind::BlackOrb: {
                            bool flying = (state.mode == PlayerMode::Ship || state.mode == PlayerMode::UFO
                                || state.mode == PlayerMode::Wave || state.mode == PlayerMode::Swing);
                            float dropUnits = flying
                                ? (-14.0f * (state.mode == PlayerMode::UFO ? 0.8f : 1.0f))
                                : (-15.0f * (state.mode == PlayerMode::Spider ? 1.1f : 1.0f));
                            state.vy = dropUnits * 54.0f * gSign;
                            break;
                        }
                        case ObjectKind::SpiderOrb: {
                            if (state.upsideDown != obj.facingDown) {
                                state.upsideDown = !state.upsideDown;
                            }
                            performSpiderTeleport(state, objects, hazardPadding);
                            if (!state.alive) return metrics;
                            pOuter = outerRect(state);
                            pInner = innerRect(state);
                            // If the Spider Orb teleported the player directly onto a landing Pad
                            // (e.g. ceiling Yellow/Pink/Red/Gravity Pad), trigger it immediately!
                            for (auto const& padObj : objects) {
                                ObjectKind const pk = padObj.kind;
                                if (pk < ObjectKind::YellowPad || pk > ObjectKind::GravityPad) continue;
                                if (isObjAlreadyActivated(padObj) || activated.contains(padObj.uniqueId)) continue;
                                if (!pOuter.intersects(padObj.hitbox)) continue;
                                if (pk == ObjectKind::GravityPad && state.upsideDown != padObj.facingDown) continue;
                                if (!padObj.isMultiActivate) activated.insert(padObj.uniqueId);
                                state.onGround = false;
                                state.onSlope = false;
                                float const pSign = state.upsideDown ? -1.f : 1.f;
                                float const vScale = state.mini ? 0.8f : 1.0f;
                                float const pmScale = (state.mode == PlayerMode::Ball
                                    || state.mode == PlayerMode::Spider
                                    || state.mode == PlayerMode::Swing) ? 0.6f : 1.0f;
                                constexpr float kPadV = 864.0f;
                                if (pk == ObjectKind::YellowPad) {
                                    state.vy = kPadV * vScale * pmScale * pSign;
                                } else if (pk == ObjectKind::PinkPad) {
                                    float pm = (state.mode == PlayerMode::Ball || state.mode == PlayerMode::Spider) ? 0.70f : 0.65f;
                                    state.vy = pm * kPadV * vScale * pmScale * pSign;
                                } else if (pk == ObjectKind::RedPad) {
                                    state.vy = 1.25f * kPadV * vScale * pmScale * pSign;
                                } else if (pk == ObjectKind::GravityPad) {
                                    state.vy = 0.4f * kPadV * vScale * pmScale * pSign;
                                    state.upsideDown = !state.upsideDown;
                                    metrics.flippedGravity = true;
                                }
                                break;
                            }
                            break;
                        }
                        case ObjectKind::DashOrb: {
                            state.isDashing = true;
                            state.dashAngleRad = computeDashAngleRad(obj.rotationDeg, state.goingLeft);
                            state.dashSpeed = horizontalSpeed(state);
                            state.dashElapsed = 0.f;
                            state.dashMaxDuration = obj.dashMaxDuration;
                            state.dashEndBoost = obj.dashEndBoost;
                            state.vy = 0.f;
                            break;
                        }
                        case ObjectKind::GravityDashOrb: {
                            state.upsideDown = !state.upsideDown;
                            metrics.flippedGravity = true;
                            state.isDashing = true;
                            state.dashAngleRad = computeDashAngleRad(obj.rotationDeg, state.goingLeft);
                            state.dashSpeed = horizontalSpeed(state);
                            state.dashElapsed = 0.f;
                            state.dashMaxDuration = obj.dashMaxDuration;
                            state.dashEndBoost = obj.dashEndBoost;
                            state.vy = 0.f;
                            break;
                        }
                        case ObjectKind::TeleportOrb: {
                            if (obj.hasTeleportTarget) {
                                if (!obj.teleportIgnoreX) {
                                    state.x = obj.teleportSaveOffset
                                        ? (obj.teleportX + (state.x - obj.hitbox.centerX()))
                                        : obj.teleportX;
                                }
                                if (!obj.teleportIgnoreY) {
                                    state.y = obj.teleportSaveOffset
                                        ? (obj.teleportY + (state.y - obj.hitbox.centerY()))
                                        : obj.teleportY;
                                    if (state.hasCeiling) {
                                        float span = std::max(state.ceilingY - state.floorY, 240.f);
                                        state.floorY = std::max(kGroundFloorY, state.y - span * 0.5f);
                                        state.ceilingY = state.floorY + span;
                                    }
                                }
                                if (obj.teleportGravityMode == 1) state.upsideDown = false;
                                else if (obj.teleportGravityMode == 2) state.upsideDown = true;
                                else if (obj.teleportGravityMode == 3) state.upsideDown = !state.upsideDown;
                                pOuter = outerRect(state);
                                pInner = innerRect(state);
                            }
                            break;
                        }
                        case ObjectKind::TriggerOrb:
                            applyTriggerActions(state, obj);
                            metrics.hitTriggerSwitch = true;
                            break;
                        default:
                            break;
                    }
                    break;
                }
                default:
                    break;
            }
        }
    }

    // ---- Phase C: Solids, Breakables, Slopes, and Hazards ----
    // When stepping at coarser dt (120Hz/60Hz), check intermediate 240Hz tick positions for hazards
    // whose AABB overlaps the swept trajectory so a 120Hz/60Hz step NEVER tunnels past a spike corner!
    int const sweepSubTicks = (dt > (1.0f / 240.0f) + 1e-4f
        && std::abs(state.x - prevX) < 35.f
        && std::abs(state.y - prevY) < 45.f)
        ? std::clamp(static_cast<int>(std::lround(dt * 240.0f)), 1, 4)
        : 1;
    bool const useExactSubParabola = (sweepSubTicks > 1)
        && !landedThisStep && !metrics.hitOrbOrPad && !metrics.hitPortal
        && !state.isDashing && state.mode != PlayerMode::Wave;
    Rect const sweptOuter{
        std::min(prevX, state.x) - half,
        std::min(prevY, state.y) - half,
        std::max(prevX, state.x) + half,
        std::max(prevY, state.y) + half
    };

    for (auto const& rawObj : objects) {
        // Fast single-instruction skip for non-Phase-C objects (Solid=1..HazardSlope=5).
        if ((static_cast<uint8_t>(rawObj.kind) - 1u) >= 5u) {
            continue;
        }
        WorldObject movedCopy{};
        WorldObject const* objPtr = &rawObj;
        if (state.groupEffectCount > 0 && rawObj.groupCount > 0) {
            if (!resolveGroupEffects(state, rawObj, movedCopy, objPtr)) {
                continue; // Disabled by an activated Toggle trigger along this trajectory!
            }
        }
        WorldObject const& obj = *objPtr;
        if (obj.hitbox.maxX < pOuter.minX - 60.f || obj.hitbox.minX > pOuter.maxX + 60.f) {
            continue;
        }

        switch (obj.kind) {
            case ObjectKind::Hazard: {
                if (obj.isCircle) {
                    float const padC = hazardPadding * 0.75f;
                    float rawDist = circleRectDistance(pOuter, obj.hitbox);
                    float dist = std::max(0.f, rawDist);
                    if (dist < metrics.nearestHazardDist) {
                        metrics.nearestHazardDist = dist;
                    }
                    if (rawDist <= padC) {
                        state.alive = false;
                        return metrics;
                    }
                    if (sweepSubTicks > 1 && sweptOuter.intersects(obj.hitbox.expanded(padC))) {
                        float const invN = 1.0f / static_cast<float>(sweepSubTicks);
                        float const dxTotal = state.x - prevX;
                        float const dyTotal = state.y - prevY;
                        float const dVy = state.vy - startVy;
                        for (int k = 1; k < sweepSubTicks; ++k) {
                            float const u = static_cast<float>(k) * invN;
                            float const sx = prevX + u * dxTotal;
                            float const sy = (useExactSubParabola && !landedThisStep)
                                ? (prevY + u * (startVy + 0.5f * (u + invN) * dVy) * dt)
                                : (prevY + u * dyTotal);
                            Rect const subOuter{ sx - half, sy - half, sx + half, sy + half };
                            float const subRaw = circleRectDistance(subOuter, obj.hitbox);
                            float const subDist = std::max(0.f, subRaw);
                            if (subDist < metrics.nearestHazardDist) {
                                metrics.nearestHazardDist = subDist;
                            }
                            if (subRaw <= padC) {
                                state.alive = false;
                                return metrics;
                            }
                        }
                    }
                } else if (obj.isOBB) {
                    float rawSep = obbRectSeparation(pOuter, obj);
                    float dist = std::max(0.f, rawSep);
                    if (dist < metrics.nearestHazardDist) {
                        metrics.nearestHazardDist = dist;
                    }
                    if (rawSep <= hazardPadding) {
                        state.alive = false;
                        return metrics;
                    }
                } else {
                    float dist = rectDistance(pOuter, obj.hitbox);
                    if (dist < metrics.nearestHazardDist) {
                        metrics.nearestHazardDist = dist;
                    }
                    Rect const paddedHaz = obj.hitbox.expanded(hazardPadding);
                    if (pOuter.intersects(paddedHaz)) {
                        state.alive = false;
                        return metrics;
                    }
                    if (sweepSubTicks > 1 && sweptOuter.intersects(paddedHaz)) {
                        float const invN = 1.0f / static_cast<float>(sweepSubTicks);
                        float const dxTotal = state.x - prevX;
                        float const dyTotal = state.y - prevY;
                        float const dVy = state.vy - startVy;
                        for (int k = 1; k < sweepSubTicks; ++k) {
                            float const u = static_cast<float>(k) * invN;
                            float const sx = prevX + u * dxTotal;
                            float const sy = (useExactSubParabola && !landedThisStep)
                                ? (prevY + u * (startVy + 0.5f * (u + invN) * dVy) * dt)
                                : (prevY + u * dyTotal);
                            Rect const subOuter{ sx - half, sy - half, sx + half, sy + half };
                            float subDist = rectDistance(subOuter, obj.hitbox);
                            if (subDist < metrics.nearestHazardDist) {
                                metrics.nearestHazardDist = subDist;
                            }
                            if (subOuter.intersects(paddedHaz)) {
                                state.alive = false;
                                return metrics;
                            }
                        }
                    }
                }
                break;
            }

            case ObjectKind::HazardSlope: {
                float dBox = rectDistance(pOuter, obj.hitbox);
                float dPlane = slopeAirDistance(obj, state.x, state.y) - half;
                float dist = std::max(dBox, std::max(0.f, dPlane));
                if (dist < metrics.nearestHazardDist) {
                    metrics.nearestHazardDist = dist;
                }
                if (pOuter.expanded(hazardPadding).intersects(obj.hitbox) && dPlane <= hazardPadding) {
                    state.alive = false;
                    return metrics;
                }
                break;
            }

            case ObjectKind::Solid:
            case ObjectKind::Breakable: {
                if (state.mode == PlayerMode::Wave && !state.dartSlide && !obj.passable) {
                    float dist = rectDistance(pOuter, obj.hitbox);
                    if (dist < metrics.nearestHazardDist) {
                        metrics.nearestHazardDist = dist;
                    }
                    if (pOuter.intersects(obj.hitbox.expanded(hazardPadding * 0.6f))) {
                        state.alive = false;
                        return metrics;
                    }
                    break;
                }

                bool const flyMode = (state.mode == PlayerMode::Ship
                    || state.mode == PlayerMode::UFO
                    || state.mode == PlayerMode::Wave
                    || state.mode == PlayerMode::Swing);
                bool const canSlideCeiling = isSafeCeilingSlideMode(state.mode)
                    || state.hitHeadSafe
                    || (state.mode == PlayerMode::Wave && state.dartSlide);

                if (!pOuter.intersects(obj.hitbox)) {
                    if (flyMode && !obj.passable) {
                        float dist = rectDistance(pOuter, obj.hitbox);
                        if (dist < metrics.nearestHazardDist) {
                            metrics.nearestHazardDist = dist;
                        }
                    } else if (!canSlideCeiling && !obj.passable
                        && (state.mode != PlayerMode::Spider || !state.onGround)) {
                        // Cube/Robot jump vertically into overhead blocks, so track inner-box clearance
                        // for them (and for airborne Spider). Grounded Spider never jumps vertically into
                        // a non-overlapping ceiling, so avoid fake dangerExposure that makes it flip onto
                        // low ceilings unnecessarily (Amethyst 0% Spider -> RedPad -> UFO)!
                        bool overhead = (!state.upsideDown && obj.hitbox.minY >= state.y)
                            || (state.upsideDown && obj.hitbox.maxY <= state.y);
                        if (overhead) {
                            float dist = rectDistance(pInner, obj.hitbox);
                            if (dist < metrics.nearestHazardDist) {
                                metrics.nearestHazardDist = dist;
                            }
                        }
                    }
                    break;
                }

                float const snapTol = flyMode ? 6.0f : 10.0f;
                float const dynTopTol = snapTol + std::max(0.f, obj.vy) * dt * 2.5f;
                float const dynBotTol = snapTol + std::max(0.f, -obj.vy) * dt * 2.5f;

                // Continuous X-entry height interpolation for coarse 60Hz/120Hz lookahead steps:
                // - If already horizontally overlapping the block last step, use full `prevY` so fast
                //   falls (-810 u/s) never tunnel through floors.
                // - If entering the block from the front side during this step, evaluate `entryY` at
                //   the exact moment the player's front edge crossed the block's leading edge so coarse
                //   60Hz/120Hz steps NEVER falsely snap onto elevated block walls (Every End 10106)!
                float prevSnapY = prevY;
                if (dt > 0.0055f) {
                    float const dxStep = vx * dirX * dt;
                    float const stepPrevX = state.x - dxStep;
                    if (dirX > 0.f && (stepPrevX + half) < obj.hitbox.minX && dxStep > 0.01f) {
                        float const frac = std::clamp((obj.hitbox.minX - (stepPrevX + half)) / dxStep, 0.f, 1.f);
                        prevSnapY = prevY + frac * (state.y - prevY);
                    } else if (dirX < 0.f && (stepPrevX - half) > obj.hitbox.maxX && dxStep < -0.01f) {
                        float const frac = std::clamp(((stepPrevX - half) - obj.hitbox.maxX) / (-dxStep), 0.f, 1.f);
                        prevSnapY = prevY + frac * (state.y - prevY);
                    }
                }
                float const prevBottom = prevSnapY - half;
                float const curBottom = state.y - half;
                float const prevTop = prevSnapY + half;
                float const curTop = state.y + half;

                bool const footNearTop = (curBottom + dynTopTol >= obj.hitbox.maxY)
                    || (prevBottom + dynTopTol >= obj.hitbox.maxY);
                bool const headNearBot = (curTop - dynBotTol <= obj.hitbox.minY)
                    || (prevTop - dynBotTol <= obj.hitbox.minY);
                // Exact GD 2.2091 PlayerObject::collidedWithObjectInternal (0x4efd50):
                // hitGround stays true to the exact trailing edge (0.05u) for Cube/Robot/Spider and
                // exact Ball Pass 2 (hazardPadding == 0); coarse 60Hz Ball Pass 1 (hazardPadding > 0)
                // keeps a 1.25..2.5u edge safety margin so fast 2x/3x Ball schedules never balance on
                // the last 0.1u pixel of a block and walk off 1 tick early on 144Hz/240Hz!
                float const trailInset = (state.mode == PlayerMode::Ball && hazardPadding > 0.f)
                    ? std::min(hazardPadding * 5.0f, 2.5f)
                    : 0.05f;
                bool const trailingSafe = (dirX > 0.f)
                    ? (pOuter.minX <= obj.hitbox.maxX - trailInset)
                    : (pOuter.maxX >= obj.hitbox.minX + trailInset);

                bool const allowTopSection = (!state.upsideDown)
                    || ((canSlideCeiling || state.flipGravityOnHead) && !obj.passable);
                bool const allowBotSection = (state.upsideDown)
                    || ((canSlideCeiling || state.flipGravityOnHead) && !obj.passable);

                bool resolved = false;
                bool skipInnerCrush = false;
                // While dashing in Classic Mode, state.vy is 0.0 per GD, so derive vertical motion
                // from actual step displacement (state.y - prevY) / dt to classify rising vs falling.
                float const effVy = state.isDashing
                    ? ((state.y - prevY) / std::max(dt, 1e-4f))
                    : state.vy;

                auto isFaceOccludedByStackedSolid = [&](bool checkTopFace) noexcept -> bool {
                    float const ovMinX = std::max(pOuter.minX, obj.hitbox.minX);
                    float const ovMaxX = std::min(pOuter.maxX, obj.hitbox.maxX);
                    if (ovMaxX <= ovMinX) return false;
                    for (auto const& rawOther : objects) {
                        if (&rawOther == &rawObj) continue;
                        if ((static_cast<uint8_t>(rawOther.kind) - 1u) > 1u || rawOther.passable) {
                            continue;
                        }
                        WorldObject otherMovedCopy{};
                        WorldObject const* otherPtr = &rawOther;
                        if (state.groupEffectCount > 0 && rawOther.groupCount > 0) {
                            if (!resolveGroupEffects(state, rawOther, otherMovedCopy, otherPtr)) {
                                continue; // Disabled door/barrier no longer occludes adjacent block face!
                            }
                        }
                        WorldObject const& other = *otherPtr;
                        if (other.hitbox.minX > ovMinX + 0.5f || other.hitbox.maxX < ovMaxX - 0.5f) {
                            continue;
                        }
                        if (checkTopFace) {
                            if (other.hitbox.minY <= obj.hitbox.maxY + 1.0f
                                && other.hitbox.maxY > obj.hitbox.maxY + 4.0f) {
                                return true;
                            }
                        } else {
                            if (other.hitbox.maxY >= obj.hitbox.minY - 1.0f
                                && other.hitbox.minY < obj.hitbox.minY - 4.0f) {
                                return true;
                            }
                        }
                    }
                    return false;
                };

                bool const enteringFrontEdge = (dirX > 0.f)
                    ? ((prevX + half) < obj.hitbox.minX + 1.0f)
                    : ((prevX - half) > obj.hitbox.maxX - 1.0f);

                if (allowTopSection && footNearTop && !isFaceOccludedByStackedSolid(true)) {
                    if (obj.passable && state.upsideDown) {
                        resolved = true;
                    } else if (effVy > std::max(5.f, obj.vy + 5.f) && !wasOnSlope) {
                        skipInnerCrush = true;
                    } else if (!state.upsideDown || canSlideCeiling) {
                        if (enteringFrontEdge && !obj.passable) {
                            float const pen = obj.hitbox.maxY - prevBottom;
                            if (pen > 3.5f) {
                                float const margin = std::max(0.1f, dynTopTol - pen);
                                if (margin < metrics.nearestHazardDist) {
                                    metrics.nearestHazardDist = margin;
                                }
                            }
                        }
                        state.y = obj.hitbox.maxY + half;
                        if (state.vy < 0.f) state.vy = 0.f;
                        if (!state.upsideDown) {
                            if (trailingSafe) {
                                landedThisStep = true;
                                state.robotBoosting = false;
                                state.robotBoostProgress = kRobotMaxBoost;
                            } else {
                                state.onGround = false;
                            }
                        }
                        pOuter = outerRect(state);
                        pInner = innerRect(state);
                        resolved = true;
                    } else if (state.flipGravityOnHead) {
                        state.y = obj.hitbox.maxY + half;
                        state.vy = 0.f;
                        state.upsideDown = false;
                        landedThisStep = true;
                        pOuter = outerRect(state);
                        pInner = innerRect(state);
                        resolved = true;
                    }
                }

                if (!resolved && !skipInnerCrush && allowBotSection && headNearBot
                    && !isFaceOccludedByStackedSolid(false)) {
                    if (obj.passable && !state.upsideDown) {
                        resolved = true;
                    } else if (effVy < std::min(-5.f, obj.vy - 5.f) && !wasOnSlope) {
                        skipInnerCrush = true;
                    } else if (state.upsideDown || canSlideCeiling) {
                        if (enteringFrontEdge && !obj.passable) {
                            float const pen = prevTop - obj.hitbox.minY;
                            if (pen > 3.5f) {
                                float const margin = std::max(0.1f, dynBotTol - pen);
                                if (margin < metrics.nearestHazardDist) {
                                    metrics.nearestHazardDist = margin;
                                }
                            }
                        }
                        state.y = obj.hitbox.minY - half;
                        if (state.vy > 0.f) state.vy = 0.f;
                        if (state.upsideDown) {
                            if (trailingSafe) {
                                landedThisStep = true;
                                state.robotBoosting = false;
                                state.robotBoostProgress = kRobotMaxBoost;
                            } else {
                                state.onGround = false;
                            }
                        }
                        pOuter = outerRect(state);
                        pInner = innerRect(state);
                        resolved = true;
                    } else if (state.flipGravityOnHead) {
                        state.y = obj.hitbox.minY - half;
                        state.vy = 0.f;
                        state.upsideDown = true;
                        landedThisStep = true;
                        pOuter = outerRect(state);
                        pInner = innerRect(state);
                        resolved = true;
                    }
                }

                if (!resolved && !skipInnerCrush && !obj.passable) {
                    float innerDist = rectDistance(pInner, obj.hitbox);
                    if (innerDist < metrics.nearestHazardDist) {
                        metrics.nearestHazardDist = innerDist;
                    }
                    if (pInner.intersects(obj.hitbox)) {
                        if (obj.kind == ObjectKind::Breakable) {
                            break;
                        }
                        state.alive = false;
                        return metrics;
                    }
                }
                break;
            }

            case ObjectKind::Slope: {
                if (obj.passable) break;

                float dBox = rectDistance(pOuter, obj.hitbox);
                float dPlane = slopeAirDistance(obj, state.x, state.y) - half;
                float triDist = std::max(dBox, std::max(0.f, dPlane));

                if (state.mode == PlayerMode::Wave && !state.dartSlide) {
                    if (triDist < metrics.nearestHazardDist) {
                        metrics.nearestHazardDist = triDist;
                    }
                    float slopePad = hazardPadding * 0.6f;
                    if (pOuter.expanded(slopePad).intersects(obj.hitbox) && dPlane <= slopePad) {
                        state.alive = false;
                        return metrics;
                    }
                    break;
                }

                if (!pOuter.intersects(obj.hitbox)) break;

                float surfaceY = evalSlopeSurfaceY(obj, state.x);
                bool ceilingSlope = isSlopeCeiling(obj.slopeDirection);
                bool ascending = isSlopeAscending(obj.slopeDirection);
                bool uphill = (!ceilingSlope)
                    ? ((dirX > 0.f) ? ascending : !ascending)
                    : ((dirX > 0.f) ? !ascending : ascending);
                float w = std::max(obj.hitbox.width(), 1.f);
                float h = std::max(obj.hitbox.height(), 1.f);
                float cosAngle = w / std::sqrt(w * w + h * h);
                float slopeOffset = half / std::max(0.25f, cosAngle);

                float const angleRatio = h / w;
                float const slopeAngleRad = std::atan2(h, w);
                float const slopeSpeedFactor = std::min(1.1f, 0.8f / std::max(slopeAngleRad, 0.2f));
                float const gdSpeedPx = horizontalSpeed(state) * 0.9f;
                float slopeBoost = obj.noBoostY
                    ? 0.f
                    : (slopeSpeedFactor * (gdSpeedPx * angleRatio) * 1.4f);
                if (isFlyingBoundedMode(state.mode)) {
                    slopeBoost *= 0.75f;
                }

                float const fallSnapMargin = kSnapTolerance + std::max(0.f, -state.vy * dt);
                float const riseSnapMargin = kSnapTolerance + std::max(0.f, state.vy * dt);

                if (!ceilingSlope) {
                    float minY = std::min(surfaceY + slopeOffset, obj.hitbox.maxY + half);
                    if (state.y < minY && prevY >= minY - fallSnapMargin) {
                        state.y = minY;
                        if (state.vy < 0.f) state.vy = 0.f;
                        if (!state.upsideDown) {
                            landedThisStep = true;
                            touchedSlopeThisStep = true;
                            if (uphill && slopeBoost > 0.f) {
                                newSlopeLaunchVy = slopeBoost;
                            }
                        }
                        pOuter = outerRect(state);
                        pInner = innerRect(state);
                    } else if (pInner.intersects(obj.hitbox) && dPlane < -half * 0.45f) {
                        state.alive = false;
                        return metrics;
                    }
                } else {
                    float maxY = std::max(surfaceY - slopeOffset, obj.hitbox.minY - half);
                    if (state.y > maxY && prevY <= maxY + riseSnapMargin) {
                        state.y = maxY;
                        if (state.vy > 0.f) state.vy = 0.f;
                        if (state.upsideDown) {
                            landedThisStep = true;
                            touchedSlopeThisStep = true;
                            if (uphill && slopeBoost > 0.f) {
                                newSlopeLaunchVy = -slopeBoost;
                            }
                        }
                        pOuter = outerRect(state);
                        pInner = innerRect(state);
                    } else if (pInner.intersects(obj.hitbox) && dPlane < -half * 0.45f) {
                        state.alive = false;
                        return metrics;
                    }
                }
                break;
            }

            default:
                break;
        }
    }

    // Refresh temporary modifier block flags so they only persist while touching those blocks.
    state.dartSlide = touchedDBlock;
    state.hitHeadSafe = touchedHBlock;
    state.noAutoJump = touchedJBlock;
    state.flipGravityOnHead = touchedFBlock;

    // Slope launch: leaving the top of an uphill ramp without jumping imparts stored slope vy!
    if (touchedSlopeThisStep) {
        state.onSlope = true;
        state.slopeLaunchVy = newSlopeLaunchVy;
    } else {
        if (wasOnSlope && !metrics.jumped && std::abs(prevSlopeLaunchVy) > 20.f) {
            float const gSignNow = state.upsideDown ? -1.f : 1.f;
            // During padded lookahead planning (hazardPadding > 0), apply a conservative 0.85x factor
            // to passive un-jumped slope exits (matching GD's getModifiedSlopeYVel time-on-slope taper)
            // so the AI never blindly gambles on coasting across a slope gap into floor spikes!
            float const exitVy = (hazardPadding > 0.f)
                ? (prevSlopeLaunchVy * 0.85f)
                : prevSlopeLaunchVy;
            if (exitVy * gSignNow > 0.f && state.vy * gSignNow < exitVy * gSignNow) {
                state.vy = exitVy;
                landedThisStep = false;
                state.onGround = false;
            }
        }
        state.onSlope = false;
        state.slopeLaunchVy = 0.f;
    }

    if (landedThisStep) {
        state.onGround = true;
        metrics.landed = true;
    } else if (!isFlyingBoundedMode(state.mode) || state.mode == PlayerMode::Ball || state.mode == PlayerMode::Spider) {
        // Lose grounded status immediately on walking off any edge (even at 240Hz / low gravityMod,
        // 1 tick of gravity yields |vy| >= 0.7 u/s), while preserving instant Spider teleport landings (vy == 0).
        if (std::abs(state.vy) > 0.5f) {
            state.onGround = false;
        }
    }

    return metrics;
}

} // namespace autopilot
