#include "bridge/LevelScanner.hpp"
#include "core/PhysicsSim.hpp"

#include <algorithm>
#include <cmath>

using namespace geode::prelude;

namespace autopilot {

namespace {

constexpr float kYVelToWorldUnitsPerSec = 54.0f;

inline bool isBoundedPlayerMode(PlayerMode m) noexcept {
    return m == PlayerMode::Ship
        || m == PlayerMode::Ball
        || m == PlayerMode::UFO
        || m == PlayerMode::Wave
        || m == PlayerMode::Spider
        || m == PlayerMode::Swing;
}

} // namespace

void LevelScanner::clear() {
    m_staticObjects.clear();
    m_dynamicObjects.clear();
}

ObjectKind LevelScanner::classifyObject(GameObject* obj) noexcept {
    if (!obj) return ObjectKind::None;
    if (obj->m_isDecoration || obj->m_isDecoration2 || obj->m_isUIObject) {
        return ObjectKind::None;
    }

    switch (obj->m_objectType) {
        case GameObjectType::Solid:
            return ObjectKind::Solid;
        case GameObjectType::Breakable:
            return ObjectKind::Breakable;
        case GameObjectType::Hazard:
        case GameObjectType::AnimatedHazard:
            return ObjectKind::Hazard;
        case GameObjectType::Slope:
            return obj->m_slopeIsHazard ? ObjectKind::HazardSlope : ObjectKind::Slope;

        case GameObjectType::YellowJumpPad: return ObjectKind::YellowPad;
        case GameObjectType::PinkJumpPad:   return ObjectKind::PinkPad;
        case GameObjectType::RedJumpPad:    return ObjectKind::RedPad;
        case GameObjectType::GravityPad:    return ObjectKind::GravityPad;
        case GameObjectType::SpiderPad:     return ObjectKind::SpiderPad;

        case GameObjectType::YellowJumpRing:  return ObjectKind::YellowOrb;
        case GameObjectType::PinkJumpRing:    return ObjectKind::PinkOrb;
        case GameObjectType::RedJumpRing:     return ObjectKind::RedOrb;
        case GameObjectType::GravityRing:     return ObjectKind::BlueOrb;
        case GameObjectType::GreenRing:       return ObjectKind::GreenOrb;
        case GameObjectType::DropRing:        return ObjectKind::BlackOrb;
        case GameObjectType::SpiderOrb:       return ObjectKind::SpiderOrb;
        case GameObjectType::DashRing:        return ObjectKind::DashOrb;
        case GameObjectType::GravityDashRing: return ObjectKind::GravityDashOrb;
        case GameObjectType::TeleportOrb:     return ObjectKind::TeleportOrb;

        case GameObjectType::CubePortal:   return ObjectKind::PortalCube;
        case GameObjectType::ShipPortal:   return ObjectKind::PortalShip;
        case GameObjectType::BallPortal:   return ObjectKind::PortalBall;
        case GameObjectType::UfoPortal:    return ObjectKind::PortalUFO;
        case GameObjectType::WavePortal:   return ObjectKind::PortalWave;
        case GameObjectType::RobotPortal:  return ObjectKind::PortalRobot;
        case GameObjectType::SpiderPortal: return ObjectKind::PortalSpider;
        case GameObjectType::SwingPortal:  return ObjectKind::PortalSwing;

        case GameObjectType::NormalGravityPortal:  return ObjectKind::PortalGravityNormal;
        case GameObjectType::InverseGravityPortal: return ObjectKind::PortalGravityInverse;
        case GameObjectType::GravityTogglePortal:  return ObjectKind::PortalGravityToggle;
        case GameObjectType::MiniSizePortal:       return ObjectKind::PortalMini;
        case GameObjectType::RegularSizePortal:    return ObjectKind::PortalRegular;
        case GameObjectType::TeleportPortal:       return ObjectKind::PortalTeleport;

        case GameObjectType::Special: {
            switch (obj->m_objectID) {
                case 1755: return ObjectKind::BlockD;
                case 1859: return ObjectKind::BlockH;
                case 1829: return ObjectKind::BlockS;
                default:   return ObjectKind::None;
            }
        }

        case GameObjectType::Modifier: {
            switch (obj->m_objectID) {
                case 200:  return ObjectKind::PortalSpeedSlow;
                case 201:  return ObjectKind::PortalSpeedNormal;
                case 202:  return ObjectKind::PortalSpeedFast;
                case 203:  return ObjectKind::PortalSpeedFaster;
                case 1334: return ObjectKind::PortalSpeedFastest;
                case 1917: return ObjectKind::TriggerReverse;
                default:   return ObjectKind::None;
            }
        }

        default:
            return ObjectKind::None;
    }
}

void LevelScanner::indexLevel(PlayLayer* playLayer) {
    clear();
    if (!playLayer || !playLayer->m_objects) return;

    auto objects = CCArrayExt<GameObject*>(playLayer->m_objects);
    m_staticObjects.reserve(std::min<size_t>(objects.size() / 3 + 64, 16384));
    m_dynamicObjects.reserve(256);

    for (auto* obj : objects) {
        ObjectKind kind = classifyObject(obj);
        if (kind == ObjectKind::None) continue;

        IndexedObj entry{};
        entry.ptr = obj;
        entry.kind = kind;
        CCPoint startPos = obj->m_startPosition;
        entry.sortX = (startPos.x != 0.f || startPos.y != 0.f) ? startPos.x : obj->getRealPosition().x;

        // Objects belonging to trigger groups may be moved or toggled dynamically during gameplay.
        if (obj->m_groupCount > 0) {
            m_dynamicObjects.push_back(entry);
        } else {
            m_staticObjects.push_back(entry);
        }
    }

    std::sort(
        m_staticObjects.begin(), m_staticObjects.end(),
        [](IndexedObj const& a, IndexedObj const& b) { return a.sortX < b.sortX; }
    );
}

SimState LevelScanner::extractPlayerState(
    PlayLayer* playLayer,
    PlayerObject* player,
    bool currentlyHolding
) {
    SimState s{};
    if (!playLayer || !player) {
        s.alive = false;
        return s;
    }

    cocos2d::CCPoint const livePos = player->getPosition();
    s.x = livePos.x;
    s.y = livePos.y;
    s.vy = static_cast<float>(player->m_yVelocity * kYVelToWorldUnitsPerSec);
    s.playerSpeed = player->m_playerSpeed > 0.05f ? player->m_playerSpeed : 0.9f;
    s.speedMultiplier = player->m_speedMultiplier > 0.5
        ? static_cast<float>(player->m_speedMultiplier)
        : kDefaultSpeedMultiplier;
    s.timeWarp = playLayer->m_gameState.m_timeWarp > 0.05f ? playLayer->m_gameState.m_timeWarp : 1.f;
    s.gravityMod = player->m_gravityMod > 0.05f ? player->m_gravityMod : 1.f;

    if (player->m_isShip)        s.mode = PlayerMode::Ship;
    else if (player->m_isBall)   s.mode = PlayerMode::Ball;
    else if (player->m_isBird)   s.mode = PlayerMode::UFO;
    else if (player->m_isDart)   s.mode = PlayerMode::Wave;
    else if (player->m_isRobot)  s.mode = PlayerMode::Robot;
    else if (player->m_isSpider) s.mode = PlayerMode::Spider;
    else if (player->m_isSwing)  s.mode = PlayerMode::Swing;
    else                         s.mode = PlayerMode::Cube;

    s.mini = (player->m_vehicleSize > 0.01f && player->m_vehicleSize < 0.8f);
    s.upsideDown = player->m_isUpsideDown;
    s.goingLeft = player->m_isGoingLeft;
    s.onGround = player->m_isOnGround;
    s.holding = currentlyHolding;
    // Match GD's PlayerObject::ringJump & Robot updateJump: both orbs and Robot takeoffs
    // require BOTH m_jumpBuffered AND m_stateRingJump to be true!
    s.jumpBuffered = player->m_jumpBuffered && player->m_stateRingJump;

    // Exact GD 2.2 Robot variable-jump boost state (PlayerObject::updateJump).
    s.robotBoosting = player->m_isRobot
        && player->m_isRising
        && !player->m_touchedPad
        && (player->m_accelerationOrSpeed < 1.5);
    s.robotBoostProgress = static_cast<float>(std::clamp(player->m_accelerationOrSpeed, 0.0, 1.5));
    s.fixGravityBug = player->m_fixGravityBug;

    s.isDashing = player->m_isDashing;
    // PlayerObject::m_dashAngle is stored in DEGREES (converted via * 0.017453f in startDashing).
    s.dashAngleRad = static_cast<float>(player->m_dashAngle) * (3.14159265358979323846f / 180.f);
    s.dashSpeed = PhysicsSim::horizontalSpeed(s);
    s.dartSlide = (player->m_stateDartSlide > 0);
    s.hitHeadSafe = (player->m_stateHitHead > 0);

    s.alive = !player->m_isDead;

    if (isBoundedPlayerMode(s.mode) && !playLayer->m_gameState.m_isFreeMode) {
        float minY = std::max(kGroundFloorY, playLayer->getMinPortalY());
        float maxY = playLayer->getMaxPortalY();
        if (maxY > minY + 40.f) {
            s.hasCeiling = true;
            s.floorY = minY;
            s.ceilingY = maxY;
        } else {
            s.hasCeiling = false;
            s.floorY = kGroundFloorY;
            s.ceilingY = std::max(playLayer->m_maxGameplayY, 3000.f);
        }
    } else {
        s.hasCeiling = false;
        s.floorY = kGroundFloorY;
        s.ceilingY = std::max(playLayer->m_maxGameplayY, 3000.f);
    }

    return s;
}

void LevelScanner::appendIfLiveInWindow(
    IndexedObj const& entry,
    float minX,
    float maxX,
    float minY,
    float maxY,
    bool isPlayer2,
    std::vector<WorldObject>& outObjects
) {
    GameObject* obj = entry.ptr;
    if (!obj) return;
    // Match GJBaseGameLayer::collisionCheckObjects: ignore m_isDisabled2!
    if (obj->m_isDisabled || obj->m_isGroupDisabled || obj->m_isNoTouch) {
        return;
    }

    float objMinX = 0.f, objMinY = 0.f, objMaxX = 0.f, objMaxY = 0.f;
    bool isCircle = false;

    if (obj->m_objectRadius > 0.1f) {
        // Sawblades and circular hazards use circular radius collision in GD.
        CCPoint center = obj->getRealPosition();
        float scale = std::max(std::abs(obj->m_scaleX), std::abs(obj->m_scaleY));
        if (scale < 0.05f) scale = 1.f;
        float r = obj->m_objectRadius * scale;
        objMinX = center.x - r;
        objMinY = center.y - r;
        objMaxX = center.x + r;
        objMaxY = center.y + r;
        isCircle = true;
    } else {
        CCRect const& r = obj->getObjectRect();
        if (r.size.width <= 0.1f || r.size.height <= 0.1f) return;
        objMinX = r.origin.x;
        objMinY = r.origin.y;
        objMaxX = r.origin.x + r.size.width;
        objMaxY = r.origin.y + r.size.height;
    }

    // Non-touch, non-spawn X-line Reverse Triggers (ID 1917 in Dash) fire across any Y!
    if (entry.kind == ObjectKind::TriggerReverse) {
        auto* eff = typeinfo_cast<EffectGameObject*>(obj);
        if (!eff || eff->m_isSpawnTriggered) {
            return;
        }
        if (!eff->m_isTouchTriggered) {
            objMinY = minY;
            objMaxY = maxY;
        }
    }

    if (objMaxX < minX || objMinX > maxX || objMaxY < minY || objMinY > maxY) {
        return;
    }

    WorldObject wo{};
    wo.uniqueId = obj->m_uniqueID;
    wo.kind = entry.kind;
    wo.hitbox = Rect{ objMinX, objMinY, objMaxX, objMaxY };
    wo.rotationDeg = obj->getObjectRotation();
    if (obj->isFlipX()) {
        wo.rotationDeg += 180.f;
    }
    wo.slopeDirection = obj->m_slopeDirection;
    wo.isCircle = isCircle;
    wo.passable = obj->m_isPassable;
    wo.facingDown = obj->isFacingDown();

    // CRITICAL: GameObject::m_isActivated means "currently visible in viewport", NOT "already used"!
    // Real player activation state lives on EnhancedGameObject::m_activatedByPlayer1 / 2!
    if (auto* eobj = typeinfo_cast<EnhancedGameObject*>(obj)) {
        wo.isMultiActivate = eobj->m_isMultiActivate;
        wo.alreadyActivated = !eobj->m_isMultiActivate
            && (isPlayer2 ? eobj->m_activatedByPlayer2 : eobj->m_activatedByPlayer1);
    }

    if (auto* eff = typeinfo_cast<EffectGameObject*>(obj)) {
        wo.reversesPlayer = eff->m_isReverse;
    }

    if (entry.kind == ObjectKind::PortalTeleport || entry.kind == ObjectKind::TeleportOrb) {
        if (auto* tp = typeinfo_cast<TeleportPortalObject*>(obj)) {
            if (tp->m_orangePortal) {
                CCPoint dst = tp->m_orangePortal->getRealPosition();
                wo.hasTeleportTarget = true;
                wo.teleportX = dst.x;
                wo.teleportY = dst.y;
                wo.teleportIgnoreX = tp->m_ignoreX || (obj->m_objectID == 747);
                wo.teleportIgnoreY = tp->m_ignoreY;
                wo.teleportGravityMode = tp->m_gravityMode;
            } else if (tp->m_teleportPosition.x != 0.f || tp->m_teleportPosition.y != 0.f) {
                wo.hasTeleportTarget = true;
                wo.teleportX = tp->m_teleportPosition.x;
                wo.teleportY = tp->m_teleportPosition.y;
                wo.teleportIgnoreX = tp->m_ignoreX;
                wo.teleportIgnoreY = tp->m_ignoreY;
                wo.teleportGravityMode = tp->m_gravityMode;
            }
        }
    }

    outObjects.push_back(wo);
}

void LevelScanner::queryLookahead(
    SimState const& state,
    float lookaheadDist,
    std::vector<WorldObject>& outObjects,
    bool isPlayer2
) const {
    outObjects.clear();

    float minX = state.goingLeft ? (state.x - lookaheadDist) : (state.x - 150.f);
    float maxX = state.goingLeft ? (state.x + 150.f) : (state.x + lookaheadDist);
    float minY = state.y - 750.f;
    float maxY = state.y + 750.f;

    // 1. Binary search static objects sorted by X.
    auto it = std::lower_bound(
        m_staticObjects.begin(), m_staticObjects.end(),
        minX - 90.f,
        [](IndexedObj const& e, float val) { return e.sortX < val; }
    );
    for (; it != m_staticObjects.end(); ++it) {
        if (it->sortX > maxX + 90.f) break;
        appendIfLiveInWindow(*it, minX, maxX, minY, maxY, isPlayer2, outObjects);
    }

    // 2. Check grouped/dynamic objects (can move anywhere via Move triggers).
    for (auto const& entry : m_dynamicObjects) {
        appendIfLiveInWindow(entry, minX, maxX, minY, maxY, isPlayer2, outObjects);
    }
}

void LevelScanner::queryLookaheadDual(
    SimState const& state1,
    SimState const& state2,
    float lookaheadDist,
    std::vector<WorldObject>& outObjects
) const {
    outObjects.clear();

    float loX = std::min(state1.x, state2.x);
    float hiX = std::max(state1.x, state2.x);
    float minX = state1.goingLeft ? (loX - lookaheadDist) : (loX - 150.f);
    float maxX = state1.goingLeft ? (hiX + 150.f) : (hiX + lookaheadDist);
    float minY = std::min(state1.y, state2.y) - 750.f;
    float maxY = std::max(state1.y, state2.y) + 750.f;

    auto it = std::lower_bound(
        m_staticObjects.begin(), m_staticObjects.end(),
        minX - 90.f,
        [](IndexedObj const& e, float val) { return e.sortX < val; }
    );
    for (; it != m_staticObjects.end(); ++it) {
        if (it->sortX > maxX + 90.f) break;
        appendIfLiveInWindow(*it, minX, maxX, minY, maxY, false, outObjects);
    }

    for (auto const& entry : m_dynamicObjects) {
        appendIfLiveInWindow(entry, minX, maxX, minY, maxY, false, outObjects);
    }
}

} // namespace autopilot
