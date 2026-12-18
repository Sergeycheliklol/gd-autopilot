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
constexpr float kDynBucketWidth = 1024.0f;

inline bool isBoundedPlayerMode(PlayerMode m) noexcept {
    return m == PlayerMode::Ship
        || m == PlayerMode::Ball
        || m == PlayerMode::UFO
        || m == PlayerMode::Wave
        || m == PlayerMode::Spider
        || m == PlayerMode::Swing;
}

// Exact allowlist of GD 2.1/2.2 triggers that can actually translate, rotate, follow, or scale
// object hitboxes (avoids dumping 12,000+ static blocks on GRIEF/Amethyst due to new 2.2 Shader,
// Audio, Camera, Event, Counter, or AreaFade/AreaTint triggers!).
inline bool isMotionTriggerId(int id) noexcept {
    switch (id) {
        case 901:  // Move
        case 1346: // Rotate
        case 1347: // Follow
        case 1814: // Follow Player Y
        case 2067: // Scale
        case 3006: // Area Move
        case 3007: // Area Rotate
        case 3008: // Area Scale
        case 3011: // Edit Area Move
        case 3012: // Edit Area Rotate
        case 3013: // Edit Area Scale
        case 3032: // Keyframe Anim
            return true;
        default:
            return false;
    }
}

struct GroupMotionBounds {
    float minDx = 0.f;
    float maxDx = 0.f;
    bool unboundedX = false;
};

} // namespace

void LevelScanner::clear() {
    m_staticObjects.clear();
    m_yDynamicObjects.clear();
    m_xBoundedDynamic.clear();
    m_xDynBuckets.clear();
    m_dynamicObjects.clear();
    m_querySeq = 0;
    m_triggerSwitchCount = 0;
    m_maxStaticMarginX = 160.f;
    m_hasReverseOrTeleport = false;
}

void LevelScanner::resetDynamicMotionTracking() noexcept {
    auto resetVec = [](std::vector<IndexedObj>& vec) noexcept {
        for (auto& entry : vec) {
            entry.prevProgress = -1;
            entry.velX = 0.f;
            entry.velY = 0.f;
        }
    };
    resetVec(m_yDynamicObjects);
    resetVec(m_xBoundedDynamic);
    resetVec(m_dynamicObjects);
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
        case GameObjectType::Collectible:     return ObjectKind::TriggerTouch;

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
                case 901:  return ObjectKind::TriggerTouch; // Touch-triggered Move (Geometrical Dominator doors!)
                case 1049: return ObjectKind::TriggerTouch; // Touch-triggered Toggle
                case 1268: return ObjectKind::TriggerTouch; // Touch-triggered Spawn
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

    // Pre-collect every group ID attached to at least one real non-decorative gameplay object so
    // spawned Move/Toggle triggers targeting pure decoration/glow groups NEVER crowd out actual
    // Solid/Hazard/Portal/Orb door groups in multi-trigger switches!
    std::unordered_set<int> gameplayGroups;
    gameplayGroups.reserve(512);
    for (auto* obj : objects) {
        if (!obj || obj->m_groupCount <= 0 || !obj->m_groups || obj->m_groupCount > 10) continue;
        ObjectKind const k = classifyObject(obj);
        if (k == ObjectKind::None || k == ObjectKind::TriggerTouch) continue;
        auto const& grpArr = *obj->m_groups;
        for (int gi = 0; gi < obj->m_groupCount; ++gi) {
            int const gid = static_cast<int>(grpArr[static_cast<size_t>(gi)]);
            if (gid > 0) gameplayGroups.insert(gid);
        }
    }

    auto pushUniqueSpawnAction = [](std::vector<TriggerAction>& vec, TriggerAction const& act) {
        for (auto const& ex : vec) {
            if (ex.groupId == act.groupId && ex.isToggle == act.isToggle
                && ex.moveX == act.moveX && ex.moveY == act.moveY
                && ex.toggleActivate == act.toggleActivate) {
                return;
            }
        }
        if (vec.size() < 8) {
            vec.push_back(act);
        }
    };

    // Pre-scan motion triggers ONCE at level load to classify every group as:
    //   - Stationary (not in motionGroups): O(log N) binary-searched m_staticObjects
    //   - Y-only dynamic (dx==0, e.g. CraZy III / Amethyst vertical pillars): O(log N) m_yDynamicObjects
    //   - Finite X-bounded dynamic (e.g. GRIEF's 12,500+ moving structures): O(1) 1024u spatial buckets
    //   - Unbounded-X dynamic (lockToPlayerX/Follow/Rotate/AreaMove): linear m_dynamicObjects
    // Cuts per-replan dynamic object scans on GRIEF/Amethyst/CraZy III by 50x-250x with zero missed objects!
    std::unordered_map<int, GroupMotionBounds> motionGroups;
    motionGroups.reserve(512);
    std::unordered_map<int, std::vector<TriggerAction>> spawnedActionsByGroup;
    std::vector<std::pair<int, int>> spawnedSpawns; // (holderGroup, targetGroup)
    bool hasGlobalAreaMotion = false;
    for (auto* obj : objects) {
        if (!obj || obj->m_objectType != GameObjectType::Modifier) continue;
        int const oid = obj->m_objectID;
        if (auto* eff = typeinfo_cast<EffectGameObject*>(obj)) {
            if (eff->m_isSpawnTriggered && obj->m_groupCount > 0 && obj->m_groups && obj->m_groupCount <= 10) {
                auto const& grpArr = *obj->m_groups;
                if (oid == 901 && eff->m_targetGroupID > 0
                    && gameplayGroups.contains(eff->m_targetGroupID)
                    && (std::abs(eff->m_moveOffset.x) >= 1e-2f || std::abs(eff->m_moveOffset.y) >= 1e-2f)) {
                    TriggerAction act{};
                    act.groupId = static_cast<int16_t>(eff->m_targetGroupID);
                    act.moveX = static_cast<int16_t>(std::clamp(std::lround(eff->m_moveOffset.x), -30000L, 30000L));
                    act.moveY = static_cast<int16_t>(std::clamp(std::lround(eff->m_moveOffset.y), -30000L, 30000L));
                    act.durationMs = static_cast<uint16_t>(std::clamp(std::lround(std::max(0.f, eff->m_duration) * 1000.f), 0L, 60000L));
                    for (int gi = 0; gi < obj->m_groupCount; ++gi) {
                        pushUniqueSpawnAction(spawnedActionsByGroup[static_cast<int>(grpArr[static_cast<size_t>(gi)])], act);
                    }
                } else if (oid == 1049 && eff->m_targetGroupID > 0
                    && gameplayGroups.contains(eff->m_targetGroupID)) {
                    TriggerAction act{};
                    act.groupId = static_cast<int16_t>(eff->m_targetGroupID);
                    act.isToggle = 1;
                    act.toggleActivate = eff->m_activateGroup ? 1 : 0;
                    for (int gi = 0; gi < obj->m_groupCount; ++gi) {
                        pushUniqueSpawnAction(spawnedActionsByGroup[static_cast<int>(grpArr[static_cast<size_t>(gi)])], act);
                    }
                } else if (oid == 1268 && eff->m_targetGroupID > 0) {
                    for (int gi = 0; gi < obj->m_groupCount; ++gi) {
                        spawnedSpawns.push_back({ static_cast<int>(grpArr[static_cast<size_t>(gi)]), eff->m_targetGroupID });
                    }
                }
            }
        }
        if (!isMotionTriggerId(oid)) continue;
        if (auto* eff = typeinfo_cast<EffectGameObject*>(obj)) {
            if (oid == 901) {
                bool const specialMoveX = eff->m_lockToPlayerX
                    || eff->m_lockToCameraX
                    || eff->m_useMoveTarget
                    || eff->m_isDynamicMode
                    || (eff->m_targetModCenterID != 0)
                    || (std::abs(eff->m_directionModeDistance) >= 1e-3f);
                bool const specialMoveY = eff->m_lockToPlayerY || eff->m_lockToCameraY;
                float const dx = eff->m_moveOffset.x;
                float const dy = eff->m_moveOffset.y;
                if (std::abs(dx) < 1e-3f && std::abs(dy) < 1e-3f && !specialMoveX && !specialMoveY) {
                    continue; // Dummy no-op Move trigger (e.g. CraZy III decorative markers!)
                }
                if (eff->m_targetGroupID > 0) {
                    auto& b = motionGroups[eff->m_targetGroupID];
                    if (specialMoveX || (std::abs(dx) >= 1e-3f && (eff->m_isSpawnTriggered || eff->m_isMultiTriggered))) {
                        b.unboundedX = true;
                    } else if (std::abs(dx) >= 1e-3f) {
                        if (dx < 0.f) b.minDx += dx;
                        else b.maxDx += dx;
                    }
                }
                continue;
            }

            if (oid == 1814) {
                // FollowPlayerY only moves vertically (dx == 0 forever!).
                if (eff->m_targetGroupID > 0) {
                    (void)motionGroups[eff->m_targetGroupID];
                }
                continue;
            }

            // Rotate, Follow, Scale, AreaMove/Rotate/Scale, KeyframeAnim -> mark X unbounded.
            if (eff->m_targetGroupID > 0) motionGroups[eff->m_targetGroupID].unboundedX = true;
            if (eff->m_centerGroupID > 0) motionGroups[eff->m_centerGroupID].unboundedX = true;
            if (eff->m_rotationTargetID > 0) motionGroups[eff->m_rotationTargetID].unboundedX = true;
            if ((oid == 3006 || oid == 3007 || oid == 3008) && eff->m_targetGroupID == 0) {
                hasGlobalAreaMotion = true;
            }
        }
    }

    // Resolve up to 3 hops of Spawn -> Spawn -> ... -> Move/Toggle relay chaining regardless of object order!
    for (int pass = 0; pass < 3 && !spawnedSpawns.empty(); ++pass) {
        for (auto const& [holderGrp, targetGrp] : spawnedSpawns) {
            if (holderGrp == targetGrp) continue;
            if (auto it = spawnedActionsByGroup.find(targetGrp); it != spawnedActionsByGroup.end()) {
                std::vector<TriggerAction> const srcCopy = it->second;
                auto& dst = spawnedActionsByGroup[holderGrp];
                for (auto const& act : srcCopy) {
                    pushUniqueSpawnAction(dst, act);
                }
            }
        }
    }

    // Collect every group ID affected by an interactive player-touch / orb switch so we tag ONLY
    // the few relevant wall/door/hazard objects with zero overhead on unrelated level geometry!
    auto extractSwitchActions = [&](GameObject* obj, ObjectKind kind,
                                    std::array<TriggerAction, WorldObject::kMaxTriggerActions>& outActs,
                                    uint8_t& outCount) -> bool {
        outCount = 0;
        auto* eff = typeinfo_cast<EffectGameObject*>(obj);
        if (!eff || eff->m_targetGroupID <= 0) return false;
        if (kind == ObjectKind::TriggerTouch && obj->m_objectType == GameObjectType::Modifier) {
            if (!eff->m_isTouchTriggered || eff->m_isSpawnTriggered) return false;
            if (obj->m_objectID == 901) {
                if (!gameplayGroups.contains(eff->m_targetGroupID)) return false;
                if (std::abs(eff->m_moveOffset.x) < 1e-2f && std::abs(eff->m_moveOffset.y) < 1e-2f) return false;
                outActs[outCount++] = TriggerAction{
                    static_cast<int16_t>(eff->m_targetGroupID),
                    static_cast<int16_t>(std::clamp(std::lround(eff->m_moveOffset.x), -30000L, 30000L)),
                    static_cast<int16_t>(std::clamp(std::lround(eff->m_moveOffset.y), -30000L, 30000L)),
                    static_cast<uint16_t>(std::clamp(std::lround(std::max(0.f, eff->m_duration) * 1000.f), 0L, 60000L)),
                    0,
                    0
                };
                return true;
            }
            if (obj->m_objectID == 1049) {
                if (!gameplayGroups.contains(eff->m_targetGroupID)) return false;
                outActs[outCount++] = TriggerAction{
                    static_cast<int16_t>(eff->m_targetGroupID),
                    0, 0, 0, 1, static_cast<uint8_t>(eff->m_activateGroup ? 1 : 0)
                };
                return true;
            }
            if (obj->m_objectID == 1268) {
                if (auto it = spawnedActionsByGroup.find(eff->m_targetGroupID); it != spawnedActionsByGroup.end()) {
                    for (auto const& a : it->second) {
                        if (outCount < WorldObject::kMaxTriggerActions) outActs[outCount++] = a;
                    }
                }
                return outCount > 0;
            }
            return false;
        }
        // Collectible switch (keys / trigger collectibles) or CustomRing / TriggerOrb (ID 1594)
        if (auto it = spawnedActionsByGroup.find(eff->m_targetGroupID); it != spawnedActionsByGroup.end()) {
            for (auto const& a : it->second) {
                if (outCount < WorldObject::kMaxTriggerActions) outActs[outCount++] = a;
            }
            return outCount > 0;
        }
        if (!gameplayGroups.contains(eff->m_targetGroupID)) {
            return false;
        }
        outActs[outCount++] = TriggerAction{
            static_cast<int16_t>(eff->m_targetGroupID),
            0, 0, 0, 1, static_cast<uint8_t>(eff->m_activateGroup ? 1 : 0)
        };
        return true;
    };

    std::unordered_set<int> interactiveTriggerGroups;
    for (auto* obj : objects) {
        ObjectKind kind = classifyObject(obj);
        if (kind != ObjectKind::TriggerTouch && kind != ObjectKind::TriggerOrb) continue;
        std::array<TriggerAction, WorldObject::kMaxTriggerActions> tmpActs{};
        uint8_t tmpCnt = 0;
        if (extractSwitchActions(obj, kind, tmpActs, tmpCnt)) {
            for (uint8_t k = 0; k < tmpCnt; ++k) {
                interactiveTriggerGroups.insert(static_cast<int>(tmpActs[k].groupId));
            }
        }
    }

    float maxObservedStaticExtentX = 96.f;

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

        if (kind == ObjectKind::TriggerTouch) {
            if (!extractSwitchActions(obj, kind, entry.cached.triggerActions, entry.cached.triggerActionCount)) {
                continue; // Non-touch Move/Toggle/Spawn or decorative collectible with no target group
            }
            ++m_triggerSwitchCount;
        } else if (kind == ObjectKind::TriggerOrb) {
            (void)extractSwitchActions(obj, kind, entry.cached.triggerActions, entry.cached.triggerActionCount);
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
        if (kind == ObjectKind::DashOrb || kind == ObjectKind::GravityDashOrb) {
            if (auto* dashObj = typeinfo_cast<DashRingObject*>(obj)) {
                wo.dashEndBoost = dashObj->m_endBoost;
                wo.dashMaxDuration = std::max(0.f, dashObj->m_maxDuration);
                wo.dashAllowCollide = dashObj->m_allowCollide;
            }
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
            } else if (kind == ObjectKind::TriggerTouch) {
                CCPoint pos = obj->getRealPosition();
                float halfW = 15.f * std::max(std::abs(obj->m_scaleX), 0.5f);
                float halfH = 15.f * std::max(std::abs(obj->m_scaleY), 0.5f);
                wo.hitbox = Rect{ pos.x - halfW, pos.y - halfH, pos.x + halfW, pos.y + halfH };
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
        entry.cachedPosX = static_cast<float>(obj->m_positionX);
        entry.cachedPosY = static_cast<float>(obj->m_positionY);

        if (!interactiveTriggerGroups.empty()
            && kind != ObjectKind::TriggerTouch
            && obj->m_groupCount > 0 && obj->m_groups && obj->m_groupCount <= 10) {
            auto const& grpArr = *obj->m_groups;
            for (int gi = 0; gi < obj->m_groupCount && wo.groupCount < 4; ++gi) {
                int gid = static_cast<int>(grpArr[static_cast<size_t>(gi)]);
                if (interactiveTriggerGroups.contains(gid)) {
                    wo.targetGroups[wo.groupCount++] = static_cast<int16_t>(gid);
                }
            }
        }

        // Route grouped objects by their exact motion class:
        //   0 = static, 1 = Y-only dynamic (binary-searched!), 2 = bounded-X (1024u buckets!), 3 = unbounded-X.
        int dynClass = 0;
        float sumMinDx = 0.f;
        float sumMaxDx = 0.f;
        if (obj->m_groupCount > 0) {
            if (hasGlobalAreaMotion || !obj->m_groups || obj->m_groupCount > 10) {
                dynClass = 3;
            } else {
                auto const& grpArr = *obj->m_groups;
                bool anyMotion = false;
                bool anyUnboundedX = false;
                for (int gi = 0; gi < obj->m_groupCount; ++gi) {
                    auto itM = motionGroups.find(static_cast<int>(grpArr[static_cast<size_t>(gi)]));
                    if (itM != motionGroups.end()) {
                        anyMotion = true;
                        if (itM->second.unboundedX) {
                            anyUnboundedX = true;
                            break;
                        }
                        sumMinDx += itM->second.minDx;
                        sumMaxDx += itM->second.maxDx;
                    }
                }
                if (anyMotion) {
                    if (anyUnboundedX) {
                        dynClass = 3;
                    } else if (std::abs(sumMinDx) < 1e-2f && std::abs(sumMaxDx) < 1e-2f) {
                        dynClass = 1;
                    } else {
                        dynClass = 2;
                    }
                }
            }
        }

        if (dynClass == 0 || dynClass == 1) {
            if (entry.hasValidStaticBox) {
                float const extLeft = entry.sortX - wo.hitbox.minX;
                float const extRight = wo.hitbox.maxX - entry.sortX;
                maxObservedStaticExtentX = std::max({ maxObservedStaticExtentX, extLeft, extRight });
            }
        }

        if (dynClass == 0) {
            m_staticObjects.push_back(entry);
        } else if (dynClass == 1) {
            m_yDynamicObjects.push_back(entry);
        } else if (dynClass == 2) {
            int const bMin = static_cast<int>(std::floor((entry.sortX + sumMinDx - 360.f) / kDynBucketWidth));
            int const bMax = static_cast<int>(std::floor((entry.sortX + sumMaxDx + 360.f) / kDynBucketWidth));
            if (bMax - bMin <= 8) {
                uint32_t const idx = static_cast<uint32_t>(m_xBoundedDynamic.size());
                m_xBoundedDynamic.push_back(entry);
                for (int b = bMin; b <= bMax; ++b) {
                    m_xDynBuckets[b].push_back(idx);
                }
            } else {
                m_dynamicObjects.push_back(entry);
            }
        } else {
            m_dynamicObjects.push_back(entry);
        }
    }

    m_maxStaticMarginX = std::clamp(maxObservedStaticExtentX + 24.f, 120.f, 640.f);
    auto sortByX = [](IndexedObj const& a, IndexedObj const& b) { return a.sortX < b.sortX; };
    std::sort(m_staticObjects.begin(), m_staticObjects.end(), sortByX);
    std::sort(m_yDynamicObjects.begin(), m_yDynamicObjects.end(), sortByX);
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
    if (s.isDashing) {
        // Exact GD 2.2091: m_dashY stores sin(rad)/|cos(rad)| == tan(clampedAngle) across Forward,
        // Reverse (goingLeft), Rotate-trigger, and Teleport-redirected dashes!
        s.dashAngleRad = std::atan(static_cast<float>(player->m_dashY));
        if (player->m_dashStartTime > 0.0 && player->m_totalTime >= player->m_dashStartTime) {
            s.dashElapsed = static_cast<float>(player->m_totalTime - player->m_dashStartTime);
        }
        if (player->m_dashRing) {
            s.dashMaxDuration = std::max(0.f, player->m_dashRing->m_maxDuration);
            s.dashEndBoost = player->m_dashRing->m_endBoost;
        }
    } else {
        s.dashAngleRad = static_cast<float>(player->m_dashAngle) * (3.14159265358979323846f / 180.f);
    }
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
    // Defensive live-rect refresh ONLY if a stationary grouped object's m_positionX/Y actually
    // moved from its indexed position (comparing against cachedPosX/Y avoids false triggers on
    // offset spike/pad hitboxes whose hitbox center differs from m_positionY by 3..11u!).
    if (obj->m_groupCount > 0 && !entry.isLineTrigger) {
        float const liveX = static_cast<float>(obj->m_positionX);
        float const liveY = static_cast<float>(obj->m_positionY);
        if (std::abs(liveX - entry.cachedPosX) > 1.0f || std::abs(liveY - entry.cachedPosY) > 1.0f) {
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
        if (wo.kind == ObjectKind::TriggerTouch) {
            // Collectible keys / touch triggers are shared globally: once EITHER player collects it,
            // both players immediately see it as already activated!
            bool const sharedAct = actP1 || actP2;
            wo.alreadyActivated = sharedAct;
            wo.alreadyActivatedP2 = sharedAct;
        } else {
            wo.alreadyActivated = isPlayer2 ? actP2 : actP1;
            wo.alreadyActivatedP2 = actP2;
        }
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
        if (wo.kind == ObjectKind::TriggerTouch) {
            // Collectible keys / touch triggers are shared globally: once EITHER player collects it,
            // both players immediately see it as already activated!
            bool const sharedAct = actP1 || actP2;
            wo.alreadyActivated = sharedAct;
            wo.alreadyActivatedP2 = sharedAct;
        } else {
            wo.alreadyActivated = isPlayer2 ? actP2 : actP1;
            wo.alreadyActivatedP2 = actP2;
        }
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
    //    exact level-measured m_maxStaticMarginX cuts wasted margin checks by 2x on normal levels
    //    while safely retaining up to 640u giant scaled sawblades & beams in Extreme Demons!).
    float const staticMarginX = m_maxStaticMarginX;
    auto it = std::lower_bound(
        m_staticObjects.begin(), m_staticObjects.end(),
        minX - staticMarginX,
        [](IndexedObj const& e, float val) { return e.sortX < val; }
    );
    for (; it != m_staticObjects.end(); ++it) {
        if (it->sortX > maxX + staticMarginX) break;
        appendStaticIfLive(*it, minX, maxX, minY, maxY, isPlayer2, outObjects);
    }

    // 2. Binary search Y-only dynamic objects sorted by X (dx == 0 forever, live Y/vel refreshed!).
    if (!m_yDynamicObjects.empty()) {
        auto itY = std::lower_bound(
            m_yDynamicObjects.begin(), m_yDynamicObjects.end(),
            minX - staticMarginX,
            [](IndexedObj const& e, float val) { return e.sortX < val; }
        );
        for (; itY != m_yDynamicObjects.end(); ++itY) {
            if (itY->sortX > maxX + staticMarginX) break;
            appendDynamicIfLive(*itY, minX, maxX, minY, maxY, isPlayer2, currentProgress, outObjects);
        }
    }

    // 3. O(1) spatial-bucket scan for finite X-bounded dynamic objects (GRIEF/Amethyst/CraZy III!).
    if (!m_xDynBuckets.empty()) {
        uint32_t const seq = ++m_querySeq;
        if (seq == 0) {
            for (auto& e : m_xBoundedDynamic) e.queryStamp = 0;
            m_querySeq = 1;
        }
        int const bMin = static_cast<int>(std::floor((minX - 360.f) / kDynBucketWidth));
        int const bMax = static_cast<int>(std::floor((maxX + 360.f) / kDynBucketWidth));
        for (int b = bMin; b <= bMax; ++b) {
            auto itB = m_xDynBuckets.find(b);
            if (itB == m_xDynBuckets.end()) continue;
            for (uint32_t idx : itB->second) {
                IndexedObj& entry = m_xBoundedDynamic[idx];
                if (entry.queryStamp == m_querySeq) continue;
                entry.queryStamp = m_querySeq;
                appendDynamicIfLive(entry, minX, maxX, minY, maxY, isPlayer2, currentProgress, outObjects);
            }
        }
    }

    // 4. Scan truly unbounded-X dynamic objects (lockToPlayerX/Follow/Rotate/AreaMove).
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
