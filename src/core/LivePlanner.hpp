#pragma once

#include "core/LevelMemory.hpp"
#include "core/PhysicsSim.hpp"
#include "core/Types.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace autopilot {

// Brain 1: Real-time receding-horizon beam-search trajectory planner.
// Zero-allocation inner loop (flat POD BeamNodes + stack hash table + per-depth X-sliced
// collision queries) for silky-smooth FPS even on 10,000+ object levels like Deadlocked.
class LivePlanner {
public:
    LivePlanner() = default;

    void reset() noexcept;

    PlanResult plan(
        SimState const& currentState,
        std::span<WorldObject const> nearbyObjects,
        std::span<DeathZone const> deathZones,
        BotConfig const& config,
        SimState const* dualPartner = nullptr,
        MemorySlice const* memory = nullptr
    );

    [[nodiscard]] bool lastDecision() const noexcept { return m_lastDecision; }

private:
    struct BeamNode {
        static constexpr size_t kMaxActions = 192;
        static constexpr size_t kMaxPathPts = 56;

        SimState state{};
        ActivatedSet activated{};
        bool hasDual = false;
        SimState dualState{};
        ActivatedSet dualActivated{};
        bool firstAction = false;
        bool lastAction = false;
        float survivedSec = 0.f;
        float minClearance = 999.f;
        float dangerExposure = 0.f;
        float stepActionPenalty = 0.f;
        float portalBonus = 0.f;
        float score = 0.f;
        int elevatedGroundSteps = 0;

        // Bit-packed actions & inline path avoid thousands of heap allocations per replan!
        std::array<uint64_t, 3> actionBits{};
        uint8_t actionCount = 0;
        std::array<Vec2, kMaxPathPts> path{};
        uint8_t pathCount = 0;

        void pushAction(bool hold) noexcept {
            if (actionCount < kMaxActions) {
                if (hold) {
                    actionBits[actionCount >> 6] |= (uint64_t{ 1 } << (actionCount & 63));
                }
                ++actionCount;
            }
        }

        void pushPath(Vec2 pt) noexcept {
            if (pathCount < kMaxPathPts) {
                path[pathCount++] = pt;
            }
        }

        void exportActions(std::vector<bool>& out) const {
            out.clear();
            out.reserve(actionCount);
            for (uint8_t i = 0; i < actionCount; ++i) {
                bool bit = ((actionBits[i >> 6] >> (i & 63)) & 1u) != 0;
                out.push_back(bit);
            }
        }

        void exportPath(std::vector<Vec2>& out) const {
            out.assign(path.begin(), path.begin() + pathCount);
        }
    };

    static float evaluateNode(
        BeamNode const& node,
        float horizonSec,
        float playBandTopY,
        bool prevCommittedAction,
        bool hasCommittedAction,
        std::span<DeathZone const> deathZones,
        MemorySlice const* memory
    ) noexcept;

    static bool hasNearbyOrb(
        SimState const& state,
        std::span<WorldObject const> objects
    ) noexcept;

    static int stateBucketKey(BeamNode const& node) noexcept;

    bool m_lastDecision = false;
    bool m_hasCommittedAction = false;

    // Reusable scratch buffers keep steady-state heap allocations at ZERO per replan.
    std::vector<BeamNode> m_frontier;
    std::vector<BeamNode> m_nextFrontier;
    std::vector<BeamNode> m_deduped;
    std::vector<BeamNode> m_leftover;
    std::vector<BeamNode> m_pruned;
    std::vector<BeamNode> m_deadBest;
    std::vector<WorldObject> m_sortedObjs;
    std::vector<WorldObject> m_depthObjs;
    std::vector<uint8_t> m_pickedScratch;
};

} // namespace autopilot
