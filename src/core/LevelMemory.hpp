#pragma once

#include "core/Types.hpp"

#include <cstddef>
#include <span>
#include <string>
#include <vector>

namespace autopilot {

// A memorized hazardous or dead-end region (either from repeated deaths or from
// backpropagating a proven-unsolvable memory fork checkpoint).
struct MemoryDangerZone {
    float x = 0.f;
    float y = 0.f;
    float radius = 24.f;
    int weight = 1;
    bool fromBacktrack = false;
};

// A memorized safe waypoint along a previously conquered route through a tricky/memory section.
struct SafeMemoryWaypoint {
    float x = 0.f;
    float y = 0.f;
    int confidence = 1;
};

// A suspected fake/trap orb that repeatedly caused immediate death after being clicked.
struct TrapOrbRecord {
    int uniqueId = 0;
    float x = 0.f;
    float y = 0.f;
    int failCount = 0;
};

// Compact window query passed into LivePlanner::plan (typically 0..8 entries, zero hot overhead).
struct MemorySlice {
    std::vector<MemoryDangerZone> dangerZones;
    std::vector<SafeMemoryWaypoint> safeWaypoints;
    std::vector<int> trapOrbIds;

    void clear() noexcept {
        dangerZones.clear();
        safeWaypoints.clear();
        trapOrbIds.clear();
    }

    [[nodiscard]] bool empty() const noexcept {
        return dangerZones.empty() && safeWaypoints.empty() && trapOrbIds.empty();
    }
};

// Persistent per-level Memory Brain:
// 1. Backpropagates backtracked checkpoints to mark entire dead-end memory corridors BEFORE the fork.
// 2. Records verified winning waypoints so the AI remembers memorized routes across attempts & sessions.
// 3. Detects and skips fake/trap memory orbs that consistently kill the player after clicking.
class LevelMemory {
public:
    static constexpr size_t kMaxDangerZones = 160;
    static constexpr size_t kMaxSafeWaypoints = 256;
    static constexpr size_t kMaxTrapOrbs = 64;

    void clear() noexcept;

    // Record a single real death location (reinforces if nearby).
    void recordDeath(float x, float y);

    // Backpropagate a proven-doomed checkpoint along the breadcrumbs from parent fork -> doomed CP,
    // stamping the entire dead-end memory corridor so LivePlanner avoids entering it at the fork!
    void recordDoomedPath(std::span<Vec2 const> breadcrumbs, float forkX, float doomedX, float doomedY);

    // Record verified safe breadcrumbs after conquering a difficult/memory region or beating the level.
    void recordSafePath(std::span<Vec2 const> breadcrumbs);

    // Fake/trap orb learning: increment failCount on immediate death after clicking an orb;
    // exonerate when clicking that orb leads to survival OR when skipping it kills the player nearby!
    void recordOrbLedToDeath(int orbUniqueId, float orbX = 0.f, float orbY = 0.f);
    void recordOrbSucceeded(int orbUniqueId);
    void exonerateTrapOrbsNear(float deathX, float deathY);

    // Filter only entries inside [minX, maxX] into `outSlice` (called once per replan).
    void queryWindow(float minX, float maxX, MemorySlice& outSlice) const;

    // Compact JSON serialization for cross-session persistence (memory/level_<id>.json).
    [[nodiscard]] std::string serializeJson() const;
    bool deserializeJson(std::string const& json);

    [[nodiscard]] bool isDirty() const noexcept { return m_dirty; }
    void markClean() noexcept { m_dirty = false; }

    [[nodiscard]] size_t dangerZoneCount() const noexcept { return m_dangerZones.size(); }
    [[nodiscard]] size_t safeWaypointCount() const noexcept { return m_safeWaypoints.size(); }
    [[nodiscard]] size_t trapOrbCount() const noexcept { return m_trapOrbs.size(); }

private:
    void upsertDangerZone(float x, float y, float radius, int addWeight, bool fromBacktrack);
    void upsertSafeWaypoint(float x, float y);

    std::vector<MemoryDangerZone> m_dangerZones;
    std::vector<SafeMemoryWaypoint> m_safeWaypoints;
    std::vector<TrapOrbRecord> m_trapOrbs;
    bool m_dirty = false;
};

} // namespace autopilot
