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

    // Projects 2-Player Asymmetric Dual (Duelo Maestro!) partner interactions into `objects`
    // before planning `selfState`:
    //   1) Speed Portals hit by `partnerPlan.bestPath` (globally change both players' speed).
    //   2) Co-op Dual Keys / TriggerSwitches (paired same-X or shared-gate walls like Duelo Maestro's
    //      61%-83% key barriers!): deterministically assigns one key to P1 and the other to P2 using
    //      canonical vertical lanes, projecting the partner's assigned key vertically so each player
    //      sees a genuinely solvable horizon IF AND ONLY IF it collects its own key!
    //   3) Any unpaired TriggerTouch switch intersected by `partnerPlan.bestPath`.
    static void projectTwoPlayerCoopObjects(
        SimState const& selfState,
        SimState const& partnerState,
        PlanResult const& partnerPlan,
        bool isSelfP2,
        std::vector<WorldObject>& objects
    ) noexcept;

    [[nodiscard]] bool lastDecision() const noexcept { return m_lastDecision; }

private:
    struct BeamNode {
        static constexpr size_t kMaxActions = 512;
        static constexpr size_t kMaxPathPts = 56;

        SimState state{};
        ActivatedSet activated{};
        bool hasDual = false;
        SimState dualState{};
        ActivatedSet dualActivated{};
        bool firstAction = false;
        bool lastAction = false;
        bool fallDoomed = false;
        float survivedSec = 0.f;
        float minClearance = 999.f;
        float dangerExposure = 0.f;
        float stepActionPenalty = 0.f;
        float portalBonus = 0.f;
        float lessonPenalty = 0.f;
        float score = 0.f;
        int elevatedGroundSteps = 0;

        // Bit-packed actions & inline path avoid thousands of heap allocations per replan!
        std::array<uint64_t, 8> actionBits{};
        uint16_t actionCount = 0;
        Rect pathBounds{ 1e9f, 1e9f, -1e9f, -1e9f };
        std::array<Vec2, kMaxPathPts> path{};
        std::array<uint8_t, kMaxPathPts> pathMode{};
        uint64_t pathHoldMask = 0;
        uint64_t pathUpsideDownMask = 0;
        uint8_t pathCount = 0;

        // 1-Player Dual partner trajectory (only populated when hasDual == true).
        Rect dualPathBounds{ 1e9f, 1e9f, -1e9f, -1e9f };
        std::array<Vec2, kMaxPathPts> dualPath{};
        std::array<uint8_t, kMaxPathPts> dualPathMode{};
        uint64_t dualPathHoldMask = 0;
        uint64_t dualPathUpsideDownMask = 0;
        uint8_t dualPathCount = 0;

        void pushAction(bool hold) noexcept {
            if (actionCount < kMaxActions) {
                if (hold) {
                    actionBits[actionCount >> 6] |= (uint64_t{ 1 } << (actionCount & 63));
                }
                ++actionCount;
            }
        }

        void pushPath(Vec2 pt, bool holding = false, bool upsideDown = false, PlayerMode mode = PlayerMode::Cube) noexcept {
            if (pathCount < kMaxPathPts) {
                uint8_t const idx = pathCount++;
                path[idx] = pt;
                pathMode[idx] = static_cast<uint8_t>(mode);
                if (holding) {
                    pathHoldMask |= (uint64_t{ 1 } << idx);
                }
                if (upsideDown) {
                    pathUpsideDownMask |= (uint64_t{ 1 } << idx);
                }
                if (pt.x < pathBounds.minX) pathBounds.minX = pt.x;
                if (pt.x > pathBounds.maxX) pathBounds.maxX = pt.x;
                if (pt.y < pathBounds.minY) pathBounds.minY = pt.y;
                if (pt.y > pathBounds.maxY) pathBounds.maxY = pt.y;
            }
        }

        void pushDualPath(Vec2 pt, bool holding = false, bool upsideDown = false, PlayerMode mode = PlayerMode::Cube) noexcept {
            if (dualPathCount < kMaxPathPts) {
                uint8_t const idx = dualPathCount++;
                dualPath[idx] = pt;
                dualPathMode[idx] = static_cast<uint8_t>(mode);
                if (holding) {
                    dualPathHoldMask |= (uint64_t{ 1 } << idx);
                }
                if (upsideDown) {
                    dualPathUpsideDownMask |= (uint64_t{ 1 } << idx);
                }
                if (pt.x < dualPathBounds.minX) dualPathBounds.minX = pt.x;
                if (pt.x > dualPathBounds.maxX) dualPathBounds.maxX = pt.x;
                if (pt.y < dualPathBounds.minY) dualPathBounds.minY = pt.y;
                if (pt.y > dualPathBounds.maxY) dualPathBounds.maxY = pt.y;
            }
        }

        [[nodiscard]] bool pathHolding(uint8_t idx) const noexcept {
            return ((pathHoldMask >> idx) & uint64_t{ 1 }) != 0;
        }

        [[nodiscard]] bool pathUpsideDown(uint8_t idx) const noexcept {
            return ((pathUpsideDownMask >> idx) & uint64_t{ 1 }) != 0;
        }

        [[nodiscard]] bool dualPathHolding(uint8_t idx) const noexcept {
            return ((dualPathHoldMask >> idx) & uint64_t{ 1 }) != 0;
        }

        [[nodiscard]] bool dualPathUpsideDown(uint8_t idx) const noexcept {
            return ((dualPathUpsideDownMask >> idx) & uint64_t{ 1 }) != 0;
        }

        void exportActions(std::vector<bool>& out) const {
            out.clear();
            out.reserve(actionCount);
            for (uint16_t i = 0; i < actionCount; ++i) {
                bool bit = ((actionBits[i >> 6] >> (i & 63)) & 1u) != 0;
                out.push_back(bit);
            }
        }

        void exportPath(std::vector<Vec2>& out) const {
            out.assign(path.begin(), path.begin() + pathCount);
        }

        void exportDualPath(std::vector<Vec2>& out) const {
            out.assign(dualPath.begin(), dualPath.begin() + dualPathCount);
        }
    };

    struct BandInfo {
        float playBandTopY = 1e9f;
        float playBandBotY = -1e9f;
        float pitRefY = -1e9f;
        float minAheadObjX = 1e9f;
        float maxAheadObjX = -1e9f;
        bool hasSupportObj = false;
        bool hasFloorHazards = false;
        bool hasWavePortalSoon = false;
        bool hasGlobalWarp = false;
        bool hasMoving = false;
        bool hasAnyOrb = false;
        bool hasDashOrb = false;
        bool hasTriggerSwitch = false;
        float maxObjWidth = 60.f;
        float maxMoveMarginX = 0.f;
    };

    PlanResult runBeamPass(
        SimState const& currentState,
        std::span<WorldObject const> sortedObjects,
        std::span<DeathZone const> deathZones,
        BotConfig const& config,
        SimState const* dualPartner,
        MemorySlice const* activeMemory,
        BandInfo const& band,
        bool useSpatialSlice,
        bool precision240Hz
    );

    void probeBallisticFall(
        BeamNode& node,
        std::span<WorldObject const> sortedObjects,
        BandInfo const& band,
        bool useSpatialSlice
    ) noexcept;

    static float evaluateNode(
        BeamNode& node,
        float horizonSec,
        BandInfo const& band,
        std::span<DeathZone const> deathZones,
        MemorySlice const* memory
    ) noexcept;

    static bool hasNearbyOrb(
        SimState const& state,
        std::span<WorldObject const> objects
    ) noexcept;

    static int stateBucketKey(BeamNode const& node, bool finePrecision) noexcept;

    bool m_lastDecision = false;
    bool m_hasCommittedAction = false;

    // Warm-start MPC plan cache (dynamically matched to the game's refresh rate / FPS):
    // if a fresh replan suffers a 1-tick segment-grid phase shift and flickers to survivedHorizon=false
    // or degrades into an unnecessary Spider/Ball flip, we verify the shifted previous surviving
    // schedule at exact native cadence against live state + live objects before panicking!
    bool m_hasCachedPlan = false;
    float m_cachedStartX = 0.f;
    float m_cachedSpeed = 311.58f;
    float m_cachedStepDt = 1.0f / 240.f;
    bool m_cachedGoingLeft = false;
    std::vector<uint8_t> m_cachedSchedule;

    bool tryCachedPlanRescue(
        SimState const& currentState,
        std::span<WorldObject const> sortedObjects,
        std::span<DeathZone const> deathZones,
        SimState const* dualPartner,
        MemorySlice const* activeMemory,
        BandInfo const& band,
        bool useSpatialSlice,
        float horizonSec,
        PlanResult& outResult,
        bool requireFullHorizon = false
    );

    // Reusable scratch buffers keep steady-state heap allocations at ZERO per replan.
    std::vector<BeamNode> m_frontier;
    std::vector<BeamNode> m_nextFrontier;
    std::vector<uint32_t> m_orderIdx;
    std::vector<uint32_t> m_dedupedIdx;
    std::vector<uint32_t> m_leftoverIdx;
    std::vector<BeamNode> m_pruned;
    std::vector<BeamNode> m_deadBest;
    std::vector<WorldObject> m_sortedObjs;
    std::vector<WorldObject> m_depthObjs;
    std::vector<DeathZone> m_localDeathZones;
    std::vector<uint8_t> m_pickedScratch;
};

} // namespace autopilot
