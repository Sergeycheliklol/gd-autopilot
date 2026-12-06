#pragma once

#include "core/Types.hpp"

#include <Geode/Geode.hpp>
#include <vector>

namespace autopilot {

// Indexes interactive gameplay objects from PlayLayer and snapshots live
// player & nearby obstacle state for the real-time planner with minimal overhead.
class LevelScanner {
public:
    LevelScanner() = default;

    void clear();
    void indexLevel(PlayLayer* playLayer);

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
        bool isPlayer2 = false
    ) const;

    // Populates `outObjects` covering BOTH Player 1 and Player 2 vertically (for 1-player Dual Mode).
    void queryLookaheadDual(
        SimState const& state1,
        SimState const& state2,
        float lookaheadDist,
        std::vector<WorldObject>& outObjects
    ) const;

    [[nodiscard]] size_t indexedStaticCount() const noexcept { return m_staticObjects.size(); }
    [[nodiscard]] size_t indexedDynamicCount() const noexcept { return m_dynamicObjects.size(); }

private:
    struct IndexedObj {
        GameObject* ptr = nullptr;
        ObjectKind kind = ObjectKind::None;
        float sortX = 0.f;
    };

    [[nodiscard]] static ObjectKind classifyObject(GameObject* obj) noexcept;
    static void appendIfLiveInWindow(
        IndexedObj const& entry,
        float minX,
        float maxX,
        float minY,
        float maxY,
        bool isPlayer2,
        std::vector<WorldObject>& outObjects
    );

    std::vector<IndexedObj> m_staticObjects;
    std::vector<IndexedObj> m_dynamicObjects;
};

} // namespace autopilot
