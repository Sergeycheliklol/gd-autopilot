#pragma once

#include "core/Types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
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

// A lightweight breadcrumb captured during live gameplay (used for death credit assignment
// and positive-reinforcement learning in both Live AI and Hybrid Mode).
struct TraceSample {
    float x = 0.f;
    float y = 0.f;
    int progress = 0;
    bool holding = false;
    PlayerMode mode = PlayerMode::Cube;
    bool upsideDown = false;
};

struct ApproachPoint {
    float x = 0.f;
    float y = 0.f;
    bool holding = false;
};

// Structured lesson learned from a real death in Live AI or Hybrid Mode:
// stores both the exact death spot (x, y, mode, gravity, action) AND up to 6 upstream approach
// points (0.08s..0.88s before impact) so the planner avoids repeating the causal mistake early!
struct DeathLesson {
    static constexpr size_t kMaxApproach = 6;

    float deathX = 0.f;
    float deathY = 0.f;
    PlayerMode mode = PlayerMode::Cube;
    bool upsideDown = false;
    bool wasHolding = false;
    int failCount = 1;
    uint8_t approachCount = 0;
    std::array<ApproachPoint, kMaxApproach> approach{};
};

// Compact window query passed into LivePlanner::plan (typically 0..8 entries, zero hot overhead).
struct MemorySlice {
    std::vector<MemoryDangerZone> dangerZones;
    std::vector<SafeMemoryWaypoint> safeWaypoints;
    std::vector<int> trapOrbIds;
    std::vector<DeathLesson> deathLessons;

    void clear() noexcept {
        dangerZones.clear();
        safeWaypoints.clear();
        trapOrbIds.clear();
        deathLessons.clear();
    }

    [[nodiscard]] bool empty() const noexcept {
        return dangerZones.empty()
            && safeWaypoints.empty()
            && trapOrbIds.empty()
            && deathLessons.empty();
    }
};

// Persistent per-level Memory Brain:
// 1. Learns causal DeathLessons (death spot + upstream approach trace) in BOTH Live AI & Hybrid Mode.
// 2. Backpropagates backtracked checkpoints to mark entire dead-end memory corridors BEFORE the fork.
// 3. Records verified winning waypoints whenever the AI conquers a previously fatal spot or beats the level.
// 4. Detects and skips fake/trap memory orbs that consistently kill the player after clicking.
class LevelMemory {
public:
    static constexpr size_t kMaxDangerZones = 160;
    static constexpr size_t kMaxSafeWaypoints = 256;
    static constexpr size_t kMaxTrapOrbs = 64;
    static constexpr size_t kMaxDeathLessons = 96;

    void clear() noexcept;

    // Record a single real death location (reinforces if nearby).
    void recordDeath(float x, float y);

    // Record a real death along with its recent pre-death trajectory so Live AI & Hybrid Mode
    // learn WHICH upstream timing/height/input caused the death and adjust on the very next try!
    void recordDeathWithTrace(
        float deathX,
        float deathY,
        PlayerMode mode,
        bool upsideDown,
        bool wasHolding,
        std::span<TraceSample const> recentTrace
    );

    // Positive reinforcement during live runs: when the AI cleanly advances >= 130u past a
    // previously fatal DeathLesson, store the winning bypass as safe waypoints and decay any
    // false one-off lesson that the winning path cleanly passed through!
    void recordConqueredRegion(
        std::span<TraceSample const> recentTrace,
        float currentX,
        bool goingLeft
    );

    // Backpropagate a proven-doomed checkpoint along the breadcrumbs from parent fork -> doomed CP,
    // stamping the entire dead-end memory corridor so LivePlanner avoids entering it at the fork!
    void recordDoomedPath(std::span<Vec2 const> breadcrumbs, float forkX, float doomedX, float doomedY);

    // Record verified safe breadcrumbs after conquering a difficult/memory region or beating the level.
    void recordSafePath(std::span<Vec2 const> breadcrumbs);

    // Fake/trap orb learning: increment failCount on immediate death after clicking an orb;
    // exonerate when clicking that orb leads to survival OR when skipping it kills the player nearby!
    void recordOrbLedToDeath(int orbUniqueId, float orbX = 0.f, float orbY = 0.f);
    void recordOrbSucceeded(int orbUniqueId);
    void exonerateTrapOrbsNear(float deathX, float deathY, bool goingLeft = false);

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
    [[nodiscard]] size_t deathLessonCount() const noexcept { return m_deathLessons.size(); }

private:
    void upsertDangerZone(float x, float y, float radius, int addWeight, bool fromBacktrack);
    void upsertSafeWaypoint(float x, float y);

    std::vector<MemoryDangerZone> m_dangerZones;
    std::vector<SafeMemoryWaypoint> m_safeWaypoints;
    std::vector<TrapOrbRecord> m_trapOrbs;
    std::vector<DeathLesson> m_deathLessons;
    bool m_dirty = false;
};

} // namespace autopilot
