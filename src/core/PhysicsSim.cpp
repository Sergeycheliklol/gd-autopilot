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
    return (state.mini ? kMiniSize : kNormalSize) * 0.5f;
}

float PhysicsSim::innerHalfSize(SimState const& state) noexcept {
    if (state.mode == PlayerMode::Wave) {
        return state.mini ? kWaveHalfMini : kWaveHalfNormal;
    }
    return outerHalfSize(state) * 0.30f;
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
    float targetY = goingUp
        ? (state.hasCeiling ? (state.ceilingY - half) : (state.y + 300.f))
        : (state.floorY + half);

    // Search for the nearest solid/slope surface directly above/below player X.
    for (auto const& obj : objects) {
        if (obj.kind != ObjectKind::Solid
            && obj.kind != ObjectKind::Breakable
            && obj.kind != ObjectKind::Slope) {
            continue;
        }
        if (state.x + half * 0.8f < obj.hitbox.minX || state.x - half * 0.8f > obj.hitbox.maxX) {
            continue;
        }
        if (obj.kind == ObjectKind::Slope) {
            bool ceilSlope = isSlopeCeiling(obj.slopeDirection);
            if (goingUp != ceilSlope) continue;
            float sy = evalSlopeSurfaceY(obj, state.x);
            if (goingUp) {
                float candidate = sy - half;
                if (candidate >= state.y && candidate < targetY) targetY = candidate;
            } else {
                float candidate = sy + half;
                if (candidate <= state.y && candidate > targetY) targetY = candidate;
            }
            continue;
        }
        if (goingUp) {
            float candidate = obj.hitbox.minY - half;
            if (candidate >= state.y && candidate < targetY) {
                targetY = candidate;
            }
        } else {
            float candidate = obj.hitbox.maxY + half;
            if (candidate <= state.y && candidate > targetY) {
                targetY = candidate;
            }
        }
    }

    // Check if the landing point overlaps a hazard.
    Rect landingBox{ state.x - half, targetY - half, state.x + half, targetY + half };
    for (auto const& obj : objects) {
        if (obj.kind == ObjectKind::Hazard || obj.kind == ObjectKind::HazardSlope) {
            if (landingBox.intersects(obj.hitbox.expanded(hazardPadding))) {
                state.alive = false;
                return;
            }
        }
    }

    state.y = targetY;
    state.vy = 0.f;
    state.upsideDown = !state.upsideDown;
    state.onGround = true;
}

StepMetrics PhysicsSim::step(
    SimState& state,
    bool holdButton,
    float dt,
    std::span<WorldObject const> objects,
    ActivatedSet& activated,
    float hazardPadding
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

    float const gravSign = state.upsideDown ? -1.f : 1.f;
    float const dirX = state.goingLeft ? -1.f : 1.f;
    float const vx = horizontalSpeed(state);
    float const gMod = state.gravityMod > 0.1f ? state.gravityMod : 1.f;

    float const prevY = state.y;
    float const half = outerHalfSize(state);
    bool const wasOnSlope = state.onSlope;
    float const prevSlopeLaunchVy = state.slopeLaunchVy;

    // 1. Apply input & vertical kinematics for the active gamemode.
    if (state.isDashing) {
        if (!holdButton) {
            state.isDashing = false;
        } else {
            // Exact GD 2.2091 Classic Dash Orb (PlayerObject::update 0x4e6fc0):
            // horizontal speed stays full vx, vertical speed is vx * tan(clampedAngle) (clamped +-70 deg).
            float const clampedRad = std::clamp(state.dashAngleRad, -1.22173048f, 1.22173048f);
            float const dashVx = (state.dashSpeed > 1.f ? state.dashSpeed : vx);
            float const dashVy = dashVx * std::tan(clampedRad);
            state.x += dashVx * dirX * dt;
            state.y += dashVy * dt;
            state.vy = dashVy;
            state.onGround = false;
        }
    }

    if (!state.isDashing) {
        // Track velocity before continuous acceleration so coarse Pass 1 (60Hz/120Hz) uses
        // trapezoidal integration (zero Euler height drift), while exact 240Hz Pass 2 (dt <= 1/180s)
        // uses GD 2.2091's exact symplectic Euler (`y += vy * dt`) + tap-vs-auto-jump physics!
        float startVy = state.vy;
        bool const exact240Step = (dt <= 0.0055f);

        switch (state.mode) {
            case PlayerMode::Cube: {
                // J-Block (ID 1813 / m_stateNoAutoJump): disables Cube auto-jump on continued hold!
                bool const canCubeJump = state.noAutoJump
                    ? (risingEdge || state.jumpBuffered)
                    : holdButton;
                bool autoJumpHoldTakeoff = false;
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
                    // - Held auto-jump (!risingEdge): updateJump(dt) sets vy and returns WITHOUT subtracting gravity!
                    // - Rising-edge tap (risingEdge): pushButton() calls updateJump(0) then playerUpdate subtracts g*dt!
                    autoJumpHoldTakeoff = (!risingEdge && exact240Step);
                }
                if (!autoJumpHoldTakeoff) {
                    float grav = cubeGravity(state) * gMod;
                    state.vy -= grav * gravSign * dt;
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
                // Exact GD 2.2091 PlayerObject::updateJump Ball physics:
                // Sets vy = oldFlip * m_yStart * vehicleScale * 0.6 (~362 u/s normal, ~290 u/s mini),
                // flips gravity, and clears jump buffer so Ball never auto-flips on continued hold.
                if (state.onGround && (risingEdge || state.jumpBuffered)) {
                    state.upsideDown = !state.upsideDown;
                    float newGravSign = state.upsideDown ? -1.f : 1.f;
                    state.vy = -cubeJumpVelocity(state) * 0.6f * newGravSign;
                    startVy = state.vy;
                    state.onGround = false;
                    state.jumpBuffered = false;
                    metrics.jumped = true;
                }
                float curGrav = state.upsideDown ? -1.f : 1.f;
                float grav = kBallGravity * gMod;
                state.vy -= grav * curGrav * dt;
                if (state.vy * curGrav < -kBallMaxFall) {
                    state.vy = -kBallMaxFall * curGrav;
                }
                break;
            }
            case PlayerMode::UFO: {
                float const sizeFactor = state.mini ? 0.85f : 1.0f;
                if (risingEdge) {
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
                if (state.onGround && (risingEdge || state.jumpBuffered)) {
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
                if (state.onGround && (risingEdge || state.jumpBuffered)) {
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
                if (risingEdge) {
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
        state.y += (exact240Step ? state.vy : (0.5f * (startVy + state.vy))) * dt;
    }

    state.holding = holdButton;

    bool landedThisStep = false;
    bool touchedSlopeThisStep = false;
    bool usedRegularOrbThisStep = false;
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

    // 3. Collide with nearby level objects.
    Rect pOuter = outerRect(state);
    Rect pInner = innerRect(state);
    constexpr float kSnapTolerance = 11.5f;

    // Pre-pass: Special modifier blocks (D / H / S / J / F blocks)
    // are processed before Solid/Slope collisions in GD's collisionCheckObjects.
    bool touchedDBlock = false;
    bool touchedHBlock = false;
    bool touchedJBlock = false;
    bool touchedFBlock = false;
    for (auto const& obj : objects) {
        if (obj.kind == ObjectKind::BlockD) {
            if (pOuter.intersects(obj.hitbox)) {
                touchedDBlock = true;
                state.dartSlide = true;
            }
        } else if (obj.kind == ObjectKind::BlockH) {
            if (pOuter.intersects(obj.hitbox)) {
                touchedHBlock = true;
                state.hitHeadSafe = true;
            }
        } else if (obj.kind == ObjectKind::BlockS) {
            if (pOuter.intersects(obj.hitbox)) {
                state.isDashing = false;
            }
        } else if (obj.kind == ObjectKind::BlockJ) {
            if (pOuter.intersects(obj.hitbox)) {
                touchedJBlock = true;
                state.noAutoJump = true;
            }
        } else if (obj.kind == ObjectKind::BlockF) {
            if (pOuter.intersects(obj.hitbox)) {
                touchedFBlock = true;
                state.flipGravityOnHead = true;
            }
        }
    }

    for (auto const& obj : objects) {
        // Fast X-axis rejection.
        if (obj.hitbox.maxX < pOuter.minX - 60.f || obj.hitbox.minX > pOuter.maxX + 60.f) {
            continue;
        }

        switch (obj.kind) {
            case ObjectKind::None:
            case ObjectKind::BlockD:
            case ObjectKind::BlockH:
            case ObjectKind::BlockS:
            case ObjectKind::BlockJ:
            case ObjectKind::BlockF:
                break;

            case ObjectKind::Hazard: {
                if (obj.isCircle) {
                    float rawDist = circleRectDistance(pOuter, obj.hitbox);
                    float dist = std::max(0.f, rawDist);
                    if (dist < metrics.nearestHazardDist) {
                        metrics.nearestHazardDist = dist;
                    }
                    if (rawDist <= hazardPadding * 0.75f) {
                        state.alive = false;
                        return metrics;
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
                    if (pOuter.intersects(obj.hitbox.expanded(hazardPadding))) {
                        state.alive = false;
                        return metrics;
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
                // Wave dies on touching any non-passable Solid block unless protected by a D-block!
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

                // Exact GD 2.2091 PlayerObject::collidedWithObjectInternal (0x4efd50):
                // - Ship/UFO/Wave/Swing (flyM): snapTol = 6.0f; Ship/UFO/Ball/Swing (flyBall): safe ceiling slide.
                // - Cube/Robot/Spider WITHOUT H-block or F-block: NEVER snap or die on pOuter grazing a ceiling!
                //   They skip the head section and ONLY die when pInner (0.3x = +-4.5u normal, +-2.7u mini)
                //   intersects a non-passable Solid block (explaining why 3-block ceilings like Silent Clubstep's
                //   opening 4-spike jump at wy=180 are 100% jumpable even though pOuter apex reaches 185.2!).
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
                    } else if (!canSlideCeiling && !obj.passable) {
                        // Track true inner-hitbox clearance to overhead solid ceilings for Cube/Robot/Spider.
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

                float const prevBottom = prevY - half;
                float const curBottom = state.y - half;
                float const prevTop = prevY + half;
                float const curTop = state.y + half;

                bool const footNearTop = (curBottom + dynTopTol >= obj.hitbox.maxY)
                    || (prevBottom + dynTopTol >= obj.hitbox.maxY);
                bool const headNearBot = (curTop - dynBotTol <= obj.hitbox.minY)
                    || (prevTop - dynBotTol <= obj.hitbox.minY);
                bool const trailingSafe = (dirX > 0.f)
                    ? (pOuter.minX <= obj.hitbox.maxX - 2.5f)
                    : (pOuter.maxX >= obj.hitbox.minX + 2.5f);

                bool const allowTopSection = (!state.upsideDown)
                    || ((canSlideCeiling || state.flipGravityOnHead) && !obj.passable);
                bool const allowBotSection = (state.upsideDown)
                    || ((canSlideCeiling || state.flipGravityOnHead) && !obj.passable);

                bool resolved = false;
                bool skipInnerCrush = false;

                // 1. Top surface of block (maxY): landing floor when normal gravity, ceiling when upside-down.
                if (allowTopSection && footNearTop) {
                    if (obj.passable && state.upsideDown) {
                        resolved = true;
                    } else if (state.vy > std::max(5.f, obj.vy + 5.f) && !wasOnSlope) {
                        // Exact GD line 1239: rising upward past a block's top edge -> no snap and no crush!
                        skipInnerCrush = true;
                    } else if (!state.upsideDown || canSlideCeiling) {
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
                        // F-Block (ID 2866): survive headbonk and flip gravity!
                        state.y = obj.hitbox.maxY + half;
                        state.vy = 0.f;
                        state.upsideDown = false;
                        landedThisStep = true;
                        pOuter = outerRect(state);
                        pInner = innerRect(state);
                        resolved = true;
                    }
                }

                // 2. Underside of block (minY): ceiling when normal gravity, landing floor when upside-down.
                if (!resolved && !skipInnerCrush && allowBotSection && headNearBot) {
                    if (obj.passable && !state.upsideDown) {
                        resolved = true;
                    } else if (state.vy < std::min(-5.f, obj.vy - 5.f) && !wasOnSlope) {
                        skipInnerCrush = true;
                    } else if (state.upsideDown || canSlideCeiling) {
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
                        // F-Block (ID 2866): survive ceiling headbonk and flip to upside-down!
                        state.y = obj.hitbox.minY - half;
                        state.vy = 0.f;
                        state.upsideDown = true;
                        landedThisStep = true;
                        pOuter = outerRect(state);
                        pInner = innerRect(state);
                        resolved = true;
                    }
                }

                // 3. Exact GD inner 0.3x crush check (0x4efd50 L1182-1228):
                //    Handles front-wall crashes AND Cube/Robot/Spider solid-ceiling headbonks!
                if (!resolved && !skipInnerCrush && !obj.passable) {
                    float innerDist = rectDistance(pInner, obj.hitbox);
                    if (innerDist < metrics.nearestHazardDist) {
                        metrics.nearestHazardDist = innerDist;
                    }
                    if (pInner.intersects(obj.hitbox)) {
                        if (obj.kind == ObjectKind::Breakable) {
                            // Breakable block shatters on inner contact instead of killing player!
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

                // CRITICAL: In GD (PlayerObject::collidedWithSlopeInternal), touching ANY slope kills
                // Wave unless protected by a D-block (m_stateDartSlide > 0)!
                // Using exact right-triangle signed distance matches GD's slopeHeightOffset = half/cos(theta)
                // and lets LivePlanner center dead-middle inside Deadlocked's 45-degree diagonal corridors!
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

                // Exact GD 2.2 slope launch boost (PlayerObject::collidedWithSlopeInternal):
                // angle = atan2(h, w), slopeSpeedFactor = min(1.1, 0.8 / angle),
                // slopeVerticalSpeed = (playerSpeed * speedMultiplier * 54) * (h / w).
                float const angleRatio = h / w;
                float const slopeAngleRad = std::atan2(h, w);
                float const slopeSpeedFactor = std::min(1.1f, 0.8f / std::max(slopeAngleRad, 0.2f));
                float const gdSpeedPx = vx * 0.9f;
                float slopeBoost = obj.noBoostY
                    ? 0.f
                    : (slopeSpeedFactor * (gdSpeedPx * angleRatio) * 1.4f);
                if (isFlyingBoundedMode(state.mode)) {
                    slopeBoost *= 0.75f;
                }

                // Exact GD snap check compares against riding collision height (`minY`/`maxY`),
                // NOT raw hypotenuse `surfaceY`, preventing falling players below a slope from
                // falsely teleporting upward onto the next slope across a gap!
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
                        // Head-first collision into the solid back/underside face of a floor slope.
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
                        // Head-first collision into the solid back/top face of a ceiling slope.
                        state.alive = false;
                        return metrics;
                    }
                }
                break;
            }

            // ---- Jump Pads (automatic on touch — exact GD 2.2091 getBumpMod + propellPlayer) ----
            case ObjectKind::YellowPad:
            case ObjectKind::PinkPad:
            case ObjectKind::RedPad:
            case ObjectKind::GravityPad:
            case ObjectKind::SpiderPad: {
                if (obj.alreadyActivated || activated.contains(obj.uniqueId)) break;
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

            // ---- Jump Orbs (activated on rising edge or buffered press — exact PlayerObject::ringJump) ----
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
                if (obj.alreadyActivated || activated.contains(obj.uniqueId)) break;
                // Exact GD GJBaseGameLayer::collisionCheckObjects uses obj->getObjectRect() with ZERO
                // outer inflation! Previously expanding by +4.f caused LivePlanner to fire crisp orb taps
                // 4u BEFORE actually touching the orb in GD (missing Deadlocked 3% YellowOrb!).
                // During lookahead planning (hazardPadding > 0), slightly INSET normal-sized orb hitboxes
                // so the planner only triggers orbs when solidly inside GD's real 36x36 hitbox!
                float const orbInset = (hazardPadding > 0.f
                    && obj.hitbox.width() > 10.f
                    && obj.hitbox.height() > 10.f)
                    ? std::min(hazardPadding * 2.0f, 1.5f)
                    : 0.f;
                if (!pOuter.intersects(obj.hitbox.expanded(-orbInset))) break;
                // Exact GD 2.2091 PlayerObject::ringJump: a single button press only fires ONE regular
                // orb (m_stateRingJump is cleared immediately; overlapping stacked orbs in Silent Clubstep,
                // LIMBO, or Bloodbath NEVER double-activate on one click!). TriggerOrbs may still co-fire.
                if (usedRegularOrbThisStep && obj.kind != ObjectKind::TriggerOrb) break;
                if (!(risingEdge || state.jumpBuffered)) break;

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
                float const yJump = cubeJumpVelocity(state); // Already includes speed tier & mini 0.8x!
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
                        else if (state.mode == PlayerMode::Spider) mod = 1.0f;
                        state.vy = yJump * mod * orbModeScale * gSign;
                        break;
                    }
                    case ObjectKind::BlueOrb: {
                        // Exact GD 2.2 PlayerObject::ringJump + flipGravity:
                        // Sets vy = 0.8 * yJump * oldGravSign, THEN calls flipGravity(!upsideDown)
                        // which halves m_yVelocity *= 0.5 -> exact net launch = 0.4 * yJump * oldGravSign!
                        state.vy = yJump * 0.4f * orbModeScale * gSign;
                        state.upsideDown = !state.upsideDown;
                        metrics.flippedGravity = true;
                        break;
                    }
                    case ObjectKind::GreenOrb: {
                        // Exact GD 2.2: calls flipGravity FIRST, THEN sets vy in NEW gravity direction!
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
                        break;
                    }
                    case ObjectKind::DashOrb: {
                        state.isDashing = true;
                        state.dashAngleRad = -obj.rotationDeg * kDegToRad;
                        state.dashSpeed = vx;
                        break;
                    }
                    case ObjectKind::GravityDashOrb: {
                        state.upsideDown = !state.upsideDown;
                        metrics.flippedGravity = true;
                        state.isDashing = true;
                        state.dashAngleRad = -obj.rotationDeg * kDegToRad;
                        state.dashSpeed = vx;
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
                        // CustomRing / Toggle Orb: triggers group effects without altering velocity.
                        break;
                    default:
                        break;
                }
                break;
            }

            // ---- Gamemode / Gravity / Size / Speed / Teleport Portals & Reverse Triggers ----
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
                if (obj.alreadyActivated || activated.contains(obj.uniqueId)) break;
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
                auto applyWaveExitDamping = [&]() {
                    if (wasWave) {
                        // Exact GD PlayerObject::toggleDartMode(false):
                        // In GD, Wave m_yVelocity = ±(playerSpeed * 5.77) regardless of mini size
                        // (mini only doubles dy/dt), and toggleDartMode(false) halves m_yVelocity!
                        // Converting our stored Wave vy back to GD's real exit velocity prevents
                        // Mini Wave -> Cube portals from falsely launching the Cube at ±936 u/s!
                        state.vy *= wasMini ? 0.22f : 0.44f;
                    }
                };

                auto setBoundedMode = [&](PlayerMode m, float spanHeight) {
                    // Exact GD toggleFlyMode / toggleDartMode / toggleRollMode / toggleBirdMode:
                    // switching into a bounded vehicle halves vertical velocity (m_yVelocity *= 0.5),
                    // critical for clean Mini-Wave -> Ship transitions (Deadlocked 69%/79%)!
                    if (state.mode != m) {
                        applyWaveExitDamping();
                        state.vy *= 0.5f;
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
                        if (state.mode != PlayerMode::Cube) applyWaveExitDamping();
                        state.mode = PlayerMode::Cube;
                        state.hasCeiling = false;
                        state.floorY = kGroundFloorY;
                        state.ceilingY = 3000.f;
                        break;
                    case ObjectKind::PortalRobot:
                        if (state.mode != PlayerMode::Robot) applyWaveExitDamping();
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
                            // Exact GD 2.2 PlayerObject::flipGravity: halves m_yVelocity and clears onGround!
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
                        break;
                    case ObjectKind::PortalSolo:
                        metrics.exitedDualPortal = true;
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
                                    // Keep bounded vehicle floor/ceiling centered around teleport exit
                                    // so the next step never snaps player back to pre-teleport ceiling!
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
        // Lose grounded status if we walked off an edge or jumped.
        if (std::abs(state.vy) > 5.f) {
            state.onGround = false;
        }
    }

    return metrics;
}

} // namespace autopilot
