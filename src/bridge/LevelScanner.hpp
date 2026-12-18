#pragma once

#include "core/Types.hpp"

#include <Geode/Geode.hpp>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace autopilot {

// Indexes interactive gameplay objects from PlayLayer once on level load and snapshots
// live player & nearby obstacle state with ZERO runtime RTTI casts and fast AABB rejection.
class LevelScanner {
public:
    LevelScanner() = default;

    void clear();
    void indexLevel(PlayLayer* playLayer);
    void resetDynamicMotionTracking() noexcept;

    // Extracts the current live state of `player` in GD world units.
    [[nodiscard]] static SimState extractPlayerState(
        PlayLayer* playLayer,
        PlayerObject* player,
        bool currentlyHolding
    );

    // Populates `outObjects` with live, active gameplay objects inside the lookahead window.
    void queryLookahead(
        SimState const& state,
        float lookaheadDist,
        std::vector<WorldObject>& outObjects,
        bool isPlayer2 = false,
        int currentProgress = 0
    );

    // Populates `outObjects` covering BOTH Player 1 and Player 2 vertically (for 1-player Dual Mode).
    void queryLookaheadDual(
        SimState const& state1,
        SimState const& state2,
        float lookaheadDist,
        std::vector<WorldObject>& outObjects,
        int currentProgress = 0
    );

    [[nodiscard]] size_t indexedStaticCount() const noexcept { return m_staticObjects.size(); }
    [[nodiscard]] size_t indexedDynamicCount() const noexcept {
        return m_yDynamicObjects.size() + m_xBoundedDynamic.size() + m_dynamicObjects.size();
    }
    [[nodiscard]] size_t indexedUnboundedDynamicCount() const noexcept { return m_dynamicObjects.size(); }
    [[nodiscard]] size_t indexedTriggerSwitchCount() const noexcept { return m_triggerSwitchCount; }

private:
    struct IndexedObj {
        GameObject* ptr = nullptr;
        EnhancedGameObject* enhancedPtr = nullptr;
        TeleportPortalObject* teleportPtr = nullptr;
        WorldObject cached{};
        float sortX = 0.f;
        float cachedPosX = 0.f;
        float cachedPosY = 0.f;
        float circleRadius = 0.f;
        bool isLineTrigger = false;
        bool needsActivationCheck = false;
        bool hasValidStaticBox = false;

        // Live dynamic motion tracking (world units/sec for moving pillars & boss lasers).
        float prevX = 0.f;
        float prevY = 0.f;
        int prevProgress = -1;
        float velX = 0.f;
        float velY = 0.f;
        uint32_t queryStamp = 0;
    };

    [[nodiscard]] static ObjectKind classifyObject(GameObject* obj) noexcept;
    [[nodiscard]] static bool kindNeedsActivation(ObjectKind kind) noexcept;

    void queryRange(
        float minX,
        float maxX,
        float minY,
        float maxY,
        bool isPlayer2,
        int currentProgress,
        std::vector<WorldObject>& outObjects
    );

    static void appendStaticIfLive(
        IndexedObj& entry,
        float minX,
        float maxX,
        float minY,
        float maxY,
        bool isPlayer2,
        std::vector<WorldObject>& outObjects
    );

    static void appendDynamicIfLive(
        IndexedObj& entry,
        float minX,
        float maxX,
        float minY,
        float maxY,
        bool isPlayer2,
        int currentProgress,
        std::vector<WorldObject>& outObjects
    );

    std::vector<IndexedObj> m_staticObjects;
    std::vector<IndexedObj> m_yDynamicObjects;   // Y-only moving objects (dx==0): O(log N) binary-searched!
    std::vector<IndexedObj> m_xBoundedDynamic;   // Finite X-bounded moving objects: O(1) 1024u spatial buckets!
    std::unordered_map<int, std::vector<uint32_t>> m_xDynBuckets;
    std::vector<IndexedObj> m_dynamicObjects;    // Truly unbounded-X moving objects (lockX/Follow/Rotate/Area).
    uint32_t m_querySeq = 0;
    size_t m_triggerSwitchCount = 0;
    float m_maxStaticMarginX = 160.f;
    bool m_hasReverseOrTeleport = false;
};

} // namespace autopilot
