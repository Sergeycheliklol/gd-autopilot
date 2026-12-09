#include "bridge/LevelScanner.hpp"
#include "core/PhysicsSim.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

using namespace geode::prelude;

namespace autopilot {

namespace {

constexpr float kYVelToWorldUnitsPerSec = 54.0f;
constexpr float kProgressUnitsPerSec = 480.0f;

inline bool isBoundedPlayerMode(PlayerMode m) noexcept {
    return m == PlayerMode::Ship
        || m == PlayerMode::Ball
        || m == PlayerMode::UFO
        || m == PlayerMode::Wave
        || m == PlayerMode::Spider
        || m == PlayerMode::Swing;
}

inline bool isNonMotionTriggerId(int id) noexcept {
    switch (id) {
        // Color, Pulse, Alpha, Toggle, Spawn, Stop, Shake, Audio, Camera, Shaders, Events, Counters,
        // and Speed/Reverse/TimeWarp/Gravity triggers never translate/rotate/scale object hitboxes.
        case 29: case 30: case 105: case 200: case 201: case 202: case 203: case 744:
        case 899: case 900: case 915: case 1006: case 1007: case 1049: case 1268: case 1334:
        case 1520: case 1585: case 1595: case 1611: case 1612: case 1613: case 1616:
        case 1811: case 1812: case 1815: case 1817: case 1912: case 1913: case 1914:
        case 1915: case 1916: case 1917: case 1931: case 1932: case 1934: case 1935:
        case 2015: case 2016: case 2062: case 2063: case 2064: case 2065: case 2066: case 2068:
        case 2899: case 2900: case 2901: case 2903: case 2904: case 2905: case 2907:
        case 2909: case 2910: case 2911: case 2912: case 2913: case 2914: case 2915:
        case 2916: case 2917: case 2919: case 2920: case 2921: case 2922: case 2923:
        case 2924: case 2925: case 3022: case 3033:
        case 3600: case 3602: case 3603: case 3604: case 3605: case 3606: case 3607:
        case 3608: case 3609: case 3612: case 3613: case 3614: case 3615: case 3617:
        case 3618: case 3619: case 3620:
            return true;
        default:
            return false;
    }
}

} // namespace

void LevelScanner::clear() {
    m_staticObjects.clear();
    m_dynamicObjects.clear();
    m_hasReverseOrTeleport = false;
}

void LevelScanner::resetDynamicMotionTracking() noexcept {
    for (auto& entry : m_dynamicObjects) {
        entry.prevProgress = -1;
        entry.velX = 0.f;
        entry.velY = 0.f;
    }
}

bool LevelScanner::kindNeedsActivation(ObjectKind kind) noexcept {
    switch (kind) {
        case ObjectKind::None:
        case ObjectKind::Solid:
        case ObjectKind::Breakable:
        case ObjectKind::Hazard:
        case ObjectKind::Slope:
        case ObjectKind::HazardSlope:
        case ObjectKind::BlockD:
        case ObjectKind::BlockH:
        case ObjectKind::BlockS:
        case ObjectKind::BlockJ:
        case ObjectKind::BlockF:
            return false;
        default:
            return true;
    }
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
        case GameObjectType::CustomRing:      return ObjectKind::TriggerOrb;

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
        case GameObjectType::DualPortal:           return ObjectKind::PortalDual;
        case GameObjectType::SoloPortal:           return ObjectKind::PortalSolo;
        case GameObjectType::TeleportPortal:       return ObjectKind::PortalTeleport;

        case GameObjectType::Special: {
            switch (obj->m_objectID) {
                case 1755: return ObjectKind::BlockD;
                case 1859: return ObjectKind::BlockH;
                case 1829: return ObjectKind::BlockS;
                case 1813: return ObjectKind::BlockJ;
                case 2866: return ObjectKind::BlockF;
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
                case 1935: return ObjectKind::TriggerTimeWarp;
                case 2066: return ObjectKind::TriggerGravity;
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
    m_dynamicObjects.reserve(512);

    // Pre-scan triggers ONCE at level load to discover which trigger groups can actually move,
    // rotate, follow, or scale! On 150k-326k-object demons (Every End 99% grouped, Invisible
    // Deadlocked 100% grouped, Amethyst 83%, Society 89%), keeping Alpha/Pulse/Toggle-only
    // grouped blocks in O(log N) binary-searched m_staticObjects eliminates 10x-50x scan lag
    // while still checking live m_isDisabled / m_isGroupDisabled on every query!
    std::unordered_set<int> motionGroups;
    motionGroups.reserve(256);
    bool hasGlobalAreaMotion = false;
    for (auto* obj : objects) {
        if (!obj || obj->m_objectType != GameObjectType::Modifier) continue;
        int const oid = obj->m_objectID;
        if (isNonMotionTriggerId(oid)) continue;
        if (auto* eff = typeinfo_cast<EffectGameObject*>(obj)) {
            // Skip dummy no-op Move triggers (dx=0, dy=0, no lock/target/dynamic) commonly used as
            // decorative markers (e.g. CraZy III's 1,800+ static blocks in groups 374/463!).
            // Stationary objects still have defensive live-position drift refresh in appendStaticIfLive.
            if (oid == 901
                && std::abs(eff->m_moveOffset.x) < 1e-3f
                && std::abs(eff->m_moveOffset.y) < 1e-3f
                && !eff->m_lockToPlayerX
                && !eff->m_lockToPlayerY
                && !eff->m_lockToCameraX
                && !eff->m_lockToCameraY
                && !eff->m_useMoveTarget
                && !eff->m_isDynamicMode
                && eff->m_targetModCenterID == 0
                && std::abs(eff->m_directionModeDistance) < 1e-3f) {
                continue;
            }
            if (eff->m_targetGroupID > 0) motionGroups.insert(eff->m_targetGroupID);
            if (eff->m_centerGroupID > 0) motionGroups.insert(eff->m_centerGroupID);
            if (eff->m_rotationTargetID > 0) motionGroups.insert(eff->m_rotationTargetID);
            // Un-grouped Area Move/Rotate/Scale triggers can affect objects across all groups.
            if (oid >= 3009 && oid <= 3015 && eff->m_targetGroupID == 0) {
                hasGlobalAreaMotion = true;
            }
        }
    }

    for (auto* obj : objects) {
        ObjectKind kind = classifyObject(obj);
        if (kind == ObjectKind::None) continue;

        IndexedObj entry{};
        entry.ptr = obj;
        entry.needsActivationCheck = kindNeedsActivation(kind);

        // Pre-resolve RTTI casts ONCE at level load — ZERO runtime typeinfo_cast during gameplay!
        if (entry.needsActivationCheck) {
            entry.enhancedPtr = typeinfo_cast<EnhancedGameObject*>(obj);
            if (kind == ObjectKind::PortalTeleport || kind == ObjectKind::TeleportOrb) {
                entry.teleportPtr = typeinfo_cast<TeleportPortalObject*>(obj);
            }
        }

        if (kind == ObjectKind::TriggerReverse
            || kind == ObjectKind::TriggerTimeWarp
            || kind == ObjectKind::TriggerGravity) {
            auto* eff = typeinfo_cast<EffectGameObject*>(obj);
            if (!eff || eff->m_isSpawnTriggered) {
                continue;
            }
            entry.isLineTrigger = !eff->m_isTouchTriggered;
            if (kind == ObjectKind::TriggerReverse) {
                entry.cached.reversesPlayer = eff->m_isReverse;
                m_hasReverseOrTeleport = true;
            } else if (kind == ObjectKind::TriggerTimeWarp) {
                float tw = eff->m_timeWarpTimeMod;
                if (tw < 0.08f || tw > 4.0f) continue;
                entry.cached.triggerValue = tw;
            } else if (kind == ObjectKind::TriggerGravity) {
                float gm = eff->m_gravityMod;
                if (gm < 0.08f || gm > 4.0f) continue;
                entry.cached.triggerValue = gm;
            }
        } else if (entry.needsActivationCheck) {
            if (auto* eff = typeinfo_cast<EffectGameObject*>(obj)) {
                entry.cached.reversesPlayer = eff->m_isReverse;
                if (eff->m_isReverse) {
                    m_hasReverseOrTeleport = true;
                }
            }
            if (kind == ObjectKind::PortalTeleport || kind == ObjectKind::TeleportOrb) {
                m_hasReverseOrTeleport = true;
            }
        }

        WorldObject& wo = entry.cached;
        wo.uniqueId = obj->m_uniqueID;
        wo.kind = kind;
        wo.rotationDeg = obj->getObjectRotation();
        if (obj->isFlipX()) {
            wo.rotationDeg += 180.f;
        }
        wo.slopeDirection = obj->m_slopeDirection;
        wo.passable = obj->m_isPassable;
        wo.noBoostY = obj->m_isDontBoostY;
        wo.facingDown = obj->isFacingDown();

        if (entry.enhancedPtr) {
            wo.isMultiActivate = entry.enhancedPtr->m_isMultiActivate;
        }

        if (obj->m_objectRadius > 0.1f) {
            float scale = std::max(std::abs(obj->m_scaleX), std::abs(obj->m_scaleY));
            if (scale < 0.05f) scale = 1.f;
            entry.circleRadius = obj->m_objectRadius * scale;
            wo.isCircle = true;
            CCPoint center = obj->getRealPosition();
            wo.hitbox = Rect{
                center.x - entry.circleRadius,
                center.y - entry.circleRadius,
                center.x + entry.circleRadius,
                center.y + entry.circleRadius
            };
            entry.hasValidStaticBox = (entry.circleRadius > 0.1f);
        } else {
            CCRect const& r = obj->getObjectRect();
            if (r.size.width > 0.1f && r.size.height > 0.1f) {
                wo.hitbox = Rect{ r.origin.x, r.origin.y, r.origin.x + r.size.width, r.origin.y + r.size.height };
                entry.hasValidStaticBox = true;
            }
            // Exact GD OBB geometry for non-axis-aligned rotated hazards (45-deg spikes & tilted beams).
            if (kind == ObjectKind::Hazard && obj->m_shouldUseOuterOb) {
                float rawRot = obj->getObjectRotation();
                float mod90 = std::abs(std::fmod(rawRot, 90.f));
                if (mod90 > 2.f && mod90 < 88.f) {
                    float ow = std::abs(obj->m_width * obj->m_spriteWidthScale * obj->m_scaleX);
                    float oh = std::abs(obj->m_height * obj->m_spriteHeightScale * obj->m_scaleY);
                    if (ow > 0.5f && oh > 0.5f) {
                        wo.isOBB = true;
                        wo.obbHalfW = 0.5f * ow;
                        wo.obbHalfH = 0.5f * oh;
                        float rad = -rawRot * (3.14159265358979323846f / 180.f);
                        wo.obbCos = std::cos(rad);
                        wo.obbSin = std::sin(rad);
                    }
                }
            }
        }

        if (entry.teleportPtr) {
            auto* tp = entry.teleportPtr;
            if (tp->m_orangePortal) {
                CCPoint dst = tp->m_orangePortal->getRealPosition();
                wo.hasTeleportTarget = true;
                wo.teleportX = dst.x;
                wo.teleportY = dst.y;
                wo.teleportSaveOffset = tp->m_saveOffset;
                wo.teleportIgnoreX = tp->m_ignoreX || (obj->m_objectID == 747);
                wo.teleportIgnoreY = tp->m_ignoreY;
                wo.teleportGravityMode = tp->m_gravityMode;
            } else if (tp->m_teleportPosition.x != 0.f || tp->m_teleportPosition.y != 0.f) {
                wo.hasTeleportTarget = true;
                wo.teleportX = tp->m_teleportPosition.x;
                wo.teleportY = tp->m_teleportPosition.y;
                wo.teleportSaveOffset = tp->m_saveOffset;
                wo.teleportIgnoreX = tp->m_ignoreX;
                wo.teleportIgnoreY = tp->m_ignoreY;
                wo.teleportGravityMode = tp->m_gravityMode;
            }
        }

        CCPoint startPos = obj->m_startPosition;
        entry.sortX = (startPos.x != 0.f || startPos.y != 0.f) ? startPos.x : obj->getRealPosition().x;

        // Route grouped objects to m_dynamicObjects ONLY when at least one of their groups is
        // targeted by a motion/rotate/scale/follow trigger (or a global Area trigger exists).
        // Stationary Alpha/Pulse/Toggle-only grouped objects stay O(log N) binary-searched in
        // m_staticObjects (with live m_isGroupDisabled & position-drift checks in appendStaticIfLive!).
        bool isMotionDynamic = false;
        if (obj->m_groupCount > 0) {
            if (hasGlobalAreaMotion || !obj->m_groups || obj->m_groupCount > 10) {
                isMotionDynamic = true;
            } else {
                auto const& grpArr = *obj->m_groups;
                for (int gi = 0; gi < obj->m_groupCount; ++gi) {
                    if (motionGroups.contains(static_cast<int>(grpArr[static_cast<size_t>(gi)]))) {
                        isMotionDynamic = true;
                        break;
                    }
                }
            }
        }
        if (isMotionDynamic) {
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
    s.freeMode = playLayer->m_gameState.m_isFreeMode;
    s.onSlope = player->m_isOnSlope;
    s.slopeLaunchVy = player->m_isOnSlope
        ? static_cast<float>(player->m_slopeVelocity * kYVelToWorldUnitsPerSec)
        : 0.f;

    s.isDashing = player->m_isDashing;
    // PlayerObject::m_dashAngle is stored in DEGREES (converted via * 0.017453f in startDashing).
    s.dashAngleRad = static_cast<float>(player->m_dashAngle) * (3.14159265358979323846f / 180.f);
    s.dashSpeed = PhysicsSim::horizontalSpeed(s);
    s.dartSlide = (player->m_stateDartSlide > 0);
    s.hitHeadSafe = (player->m_stateHitHead > 0);
    s.noAutoJump = (player->m_stateNoAutoJump > 0);
    s.flipGravityOnHead = (player->m_stateFlipGravity > 0);
    s.forceAccelY = (player->m_stateForce > 0)
        ? (player->m_stateForceVector.y * 2916.0f)
        : 0.f;

    s.alive = !player->m_isDead;

    if ((isBoundedPlayerMode(s.mode) || playLayer->m_gameState.m_isDualMode)
        && !playLayer->m_gameState.m_isFreeMode) {
        float minY = std::max(kGroundFloorY, playLayer->getMinPortalY());
        float maxY = playLayer->getMaxPortalY();
        if (maxY > minY + 40.f) {
            s.hasCeiling = true;
            s.floorY = minY;
            s.ceilingY = maxY;
        } else {
            s.hasCeiling = false;
            s.floorY = kGroundFloorY;
            s.ceilingY = std::max({ playLayer->m_maxGameplayY + 250.f, s.y + 450.f, 1200.f });
        }
    } else {
        s.hasCeiling = false;
        s.floorY = kGroundFloorY;
        s.ceilingY = std::max({ playLayer->m_maxGameplayY + 250.f, s.y + 450.f, 1200.f });
    }

    return s;
}

void LevelScanner::appendStaticIfLive(
    IndexedObj& entry,
    float minX,
    float maxX,
    float minY,
    float maxY,
    bool isPlayer2,
    std::vector<WorldObject>& outObjects
) {
    GameObject* obj = entry.ptr;
    if (!obj || obj->m_isDisabled || obj->m_isGroupDisabled || obj->m_isNoTouch) {
        return;
    }

    if (!entry.hasValidStaticBox) {
        CCRect const& r = obj->getObjectRect();
        if (r.size.width <= 0.1f || r.size.height <= 0.1f) return;
        entry.cached.hitbox = Rect{ r.origin.x, r.origin.y, r.origin.x + r.size.width, r.origin.y + r.size.height };
        entry.hasValidStaticBox = true;
    }

    Rect const& hb = entry.cached.hitbox;
    if (hb.maxX < minX || hb.minX > maxX) return;
    if (!entry.isLineTrigger && (hb.maxY < minY || hb.minY > maxY)) return;

    WorldObject wo = entry.cached;
    // Defensive live-rect refresh if a stationary grouped object was unexpectedly moved
    // by an exotic 2.2 trigger (e.g., Spawn-remapped Move or Link).
    if (obj->m_groupCount > 0 && !entry.isLineTrigger) {
        float const liveX = static_cast<float>(obj->m_positionX);
        float const liveY = static_cast<float>(obj->m_positionY);
        if (std::abs(liveX - wo.hitbox.centerX()) > 1.5f || std::abs(liveY - wo.hitbox.centerY()) > 1.5f) {
            if (wo.isCircle && entry.circleRadius > 0.1f) {
                CCPoint center = obj->getRealPosition();
                wo.hitbox = Rect{
                    center.x - entry.circleRadius,
                    center.y - entry.circleRadius,
                    center.x + entry.circleRadius,
                    center.y + entry.circleRadius
                };
            } else {
                CCRect const& r = obj->getObjectRect();
                if (r.size.width > 0.1f && r.size.height > 0.1f) {
                    wo.hitbox = Rect{ r.origin.x, r.origin.y, r.origin.x + r.size.width, r.origin.y + r.size.height };
                }
            }
        }
    }
    if (entry.isLineTrigger) {
        wo.hitbox.minY = minY;
        wo.hitbox.maxY = maxY;
    }

    if (entry.needsActivationCheck && entry.enhancedPtr) {
        bool const actP1 = !wo.isMultiActivate && entry.enhancedPtr->m_activatedByPlayer1;
        bool const actP2 = !wo.isMultiActivate && entry.enhancedPtr->m_activatedByPlayer2;
        wo.alreadyActivated = isPlayer2 ? actP2 : actP1;
        wo.alreadyActivatedP2 = actP2;
    }

    // Refresh target position if orange teleport portal moved dynamically via a group.
    if (entry.teleportPtr && entry.teleportPtr->m_orangePortal
        && entry.teleportPtr->m_orangePortal->m_groupCount > 0) {
        CCPoint dst = entry.teleportPtr->m_orangePortal->getRealPosition();
        wo.teleportX = dst.x;
        wo.teleportY = dst.y;
    }

    outObjects.push_back(wo);
}

void LevelScanner::appendDynamicIfLive(
    IndexedObj& entry,
    float minX,
    float maxX,
    float minY,
    float maxY,
    bool isPlayer2,
    int currentProgress,
    std::vector<WorldObject>& outObjects
) {
    GameObject* obj = entry.ptr;
    if (!obj || obj->m_isDisabled || obj->m_isGroupDisabled || obj->m_isNoTouch) {
        return;
    }

    // Ultra-fast direct-field pre-rejection (avoids virtual getObjectRect on 95%+ of dynamic objects;
    // 360u margin safely retains huge scaled sawblades/lasers in Extreme Demons like Zodiac & Tidal Wave!).
    if (!entry.isLineTrigger) {
        float const px = static_cast<float>(obj->m_positionX);
        float const py = static_cast<float>(obj->m_positionY);
        if (px < minX - 360.f || px > maxX + 360.f || py < minY - 360.f || py > maxY + 360.f) {
            return;
        }
    }

    float objMinX = 0.f, objMinY = 0.f, objMaxX = 0.f, objMaxY = 0.f;
    if (entry.cached.isCircle) {
        CCPoint center = obj->getRealPosition();
        // Live Scale-Trigger support: update circle radius dynamically without virtual calls.
        float scale = std::max(std::abs(obj->m_scaleX), std::abs(obj->m_scaleY));
        float r = (scale >= 0.05f && obj->m_objectRadius > 0.1f)
            ? (obj->m_objectRadius * scale)
            : entry.circleRadius;
        objMinX = center.x - r;
        objMinY = center.y - r;
        objMaxX = center.x + r;
        objMaxY = center.y + r;
    } else {
        CCRect const& r = obj->getObjectRect();
        if (r.size.width <= 0.1f || r.size.height <= 0.1f) return;
        objMinX = r.origin.x;
        objMinY = r.origin.y;
        objMaxX = r.origin.x + r.size.width;
        objMaxY = r.origin.y + r.size.height;
    }

    if (entry.isLineTrigger) {
        objMinY = minY;
        objMaxY = maxY;
    }

    if (objMaxX < minX || objMinX > maxX || objMaxY < minY || objMinY > maxY) {
        return;
    }

    // Estimate smoothed live velocity (units/sec) for dynamically moving blocks / boss lasers.
    float const cx = 0.5f * (objMinX + objMaxX);
    float const cy = 0.5f * (objMinY + objMaxY);
    if (currentProgress > 0) {
        if (entry.prevProgress >= 0 && currentProgress > entry.prevProgress) {
            int const dp = currentProgress - entry.prevProgress;
            if (dp >= 2 && dp <= 60) {
                float const dtSec = static_cast<float>(dp) / kProgressUnitsPerSec;
                float const dx = cx - entry.prevX;
                float const dy = cy - entry.prevY;
                if (std::abs(dx) < 220.f && std::abs(dy) < 220.f) {
                    float vx = std::clamp(dx / dtSec, -1000.f, 1000.f);
                    float vy = std::clamp(dy / dtSec, -1000.f, 1000.f);
                    float smoothVx = (entry.velX != 0.f) ? (entry.velX * 0.45f + vx * 0.55f) : vx;
                    float smoothVy = (entry.velY != 0.f) ? (entry.velY * 0.45f + vy * 0.55f) : vy;
                    entry.velX = (std::abs(smoothVx) >= 8.f) ? smoothVx : 0.f;
                    entry.velY = (std::abs(smoothVy) >= 8.f) ? smoothVy : 0.f;
                } else {
                    entry.velX = 0.f;
                    entry.velY = 0.f;
                }
            } else if (dp > 60) {
                entry.velX = 0.f;
                entry.velY = 0.f;
            }
            entry.prevX = cx;
            entry.prevY = cy;
            entry.prevProgress = currentProgress;
        } else if (entry.prevProgress < 0 || currentProgress < entry.prevProgress) {
            entry.prevX = cx;
            entry.prevY = cy;
            entry.prevProgress = currentProgress;
            entry.velX = 0.f;
            entry.velY = 0.f;
        }
    }

    WorldObject wo = entry.cached;
    wo.hitbox = Rect{ objMinX, objMinY, objMaxX, objMaxY };
    wo.vx = entry.velX;
    wo.vy = entry.velY;

    // Live Rotate-Trigger & Scale-Trigger support for dynamically rotating/scaling OBB hazards!
    if (wo.kind == ObjectKind::Hazard && !wo.isCircle && obj->m_shouldUseOuterOb) {
        float rawRot = obj->getObjectRotation();
        float mod90 = std::abs(std::fmod(rawRot, 90.f));
        if (mod90 > 2.f && mod90 < 88.f) {
            float ow = std::abs(obj->m_width * obj->m_spriteWidthScale * obj->m_scaleX);
            float oh = std::abs(obj->m_height * obj->m_spriteHeightScale * obj->m_scaleY);
            if (ow > 0.5f && oh > 0.5f) {
                wo.isOBB = true;
                wo.obbHalfW = 0.5f * ow;
                wo.obbHalfH = 0.5f * oh;
                float rad = -rawRot * (3.14159265358979323846f / 180.f);
                wo.obbCos = std::cos(rad);
                wo.obbSin = std::sin(rad);
            }
        } else {
            wo.isOBB = false;
        }
    }

    // Live Rotate-Trigger support for dynamically rotated Dash Orbs.
    if (wo.kind == ObjectKind::DashOrb || wo.kind == ObjectKind::GravityDashOrb) {
        wo.rotationDeg = obj->getObjectRotation();
        if (obj->isFlipX()) {
            wo.rotationDeg += 180.f;
        }
    }

    if (entry.needsActivationCheck && entry.enhancedPtr) {
        bool const actP1 = !wo.isMultiActivate && entry.enhancedPtr->m_activatedByPlayer1;
        bool const actP2 = !wo.isMultiActivate && entry.enhancedPtr->m_activatedByPlayer2;
        wo.alreadyActivated = isPlayer2 ? actP2 : actP1;
        wo.alreadyActivatedP2 = actP2;
    }

    if (entry.teleportPtr && entry.teleportPtr->m_orangePortal) {
        CCPoint dst = entry.teleportPtr->m_orangePortal->getRealPosition();
        wo.hasTeleportTarget = true;
        wo.teleportX = dst.x;
        wo.teleportY = dst.y;
    }

    outObjects.push_back(wo);
}

void LevelScanner::queryRange(
    float minX,
    float maxX,
    float minY,
    float maxY,
    bool isPlayer2,
    int currentProgress,
    std::vector<WorldObject>& outObjects
) {
    outObjects.clear();

    // 1. Binary search static objects sorted by X (zero virtual calls, zero RTTI;
    //    240u margin safely retains huge scaled 3x/4x static sawblades & beams in Extreme Demons!).
    auto it = std::lower_bound(
        m_staticObjects.begin(), m_staticObjects.end(),
        minX - 240.f,
        [](IndexedObj const& e, float val) { return e.sortX < val; }
    );
    for (; it != m_staticObjects.end(); ++it) {
        if (it->sortX > maxX + 240.f) break;
        appendStaticIfLive(*it, minX, maxX, minY, maxY, isPlayer2, outObjects);
    }

    // 2. Scan grouped/dynamic objects with fast direct-field X/Y pre-rejection.
    for (auto& entry : m_dynamicObjects) {
        appendDynamicIfLive(entry, minX, maxX, minY, maxY, isPlayer2, currentProgress, outObjects);
    }
}

void LevelScanner::queryLookahead(
    SimState const& state,
    float lookaheadDist,
    std::vector<WorldObject>& outObjects,
    bool isPlayer2,
    int currentProgress
) {
    float backMargin = m_hasReverseOrTeleport ? std::min(lookaheadDist, 450.f) : 150.f;
    float minX = state.goingLeft ? (state.x - lookaheadDist) : (state.x - backMargin);
    float maxX = state.goingLeft ? (state.x + backMargin) : (state.x + lookaheadDist);
    // Never clip ground-floor hazards below elevated platforms (Y <= 1500), and keep a full
    // 1050u downward fall-vision window (~2.0s free-fall) in multi-floor high-Y custom levels!
    float minY = (state.y <= 1500.f)
        ? std::min(kGroundFloorY - 60.f, state.y - 950.f)
        : (state.y - 1050.f);
    float maxY = state.y + 900.f;
    queryRange(minX, maxX, minY, maxY, isPlayer2, currentProgress, outObjects);
}

void LevelScanner::queryLookaheadDual(
    SimState const& state1,
    SimState const& state2,
    float lookaheadDist,
    std::vector<WorldObject>& outObjects,
    int currentProgress
) {
    float loX = std::min(state1.x, state2.x);
    float hiX = std::max(state1.x, state2.x);
    float backMargin = m_hasReverseOrTeleport ? std::min(lookaheadDist, 450.f) : 150.f;
    float minX = state1.goingLeft ? (loX - lookaheadDist) : (loX - backMargin);
    float maxX = state1.goingLeft ? (hiX + backMargin) : (hiX + lookaheadDist);
    float loY = std::min(state1.y, state2.y);
    float hiY = std::max(state1.y, state2.y);
    float minY = (loY <= 1500.f)
        ? std::min(kGroundFloorY - 60.f, loY - 950.f)
        : (loY - 1050.f);
    float maxY = hiY + 900.f;
    queryRange(minX, maxX, minY, maxY, false, currentProgress, outObjects);
}

} // namespace autopilot
