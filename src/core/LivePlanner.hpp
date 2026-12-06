#pragma once

#include "core/PhysicsSim.hpp"
#include "core/Types.hpp"

#include <span>
#include <vector>

namespace autopilot {

// Brain 1: Real-time receding-horizon beam-search trajectory planner.
// Calm pro-human style: stays grounded when safe, executes crisp single jumps over
// spikes and onto platforms, nails mid-air orbs, and centers smoothly in flight corridors.
class LivePlanner {
public:
    LivePlanner() = default;

    void reset() noexcept;

    PlanResult plan(
        SimState const& currentState,
        std::span<WorldObject const> nearbyObjects,
        std::span<DeathZone const> deathZones,
        BotConfig const& config,
        SimState const* dualPartner = nullptr
    );

    [[nodiscard]] bool lastDecision() const noexcept { return m_lastDecision; }

private:
    struct BeamNode {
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
        float score = 0.f;
        int switches = 0;
        int jumpCount = 0;
        int holdSteps = 0;
        int elevatedGroundSteps = 0;
        std::vector<bool> actions;
        std::vector<Vec2> path;
    };

    static float evaluateNode(
        BeamNode const& node,
        float horizonSec,
        bool prevCommittedAction,
        bool hasCommittedAction,
        std::span<DeathZone const> deathZones
    ) noexcept;

    static bool hasNearbyOrb(
        SimState const& state,
        std::span<WorldObject const> objects
    ) noexcept;

    static int stateBucketKey(BeamNode const& node) noexcept;

    bool m_lastDecision = false;
    bool m_hasCommittedAction = false;
};

} // namespace autopilot
