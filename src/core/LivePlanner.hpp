#pragma once

#include "core/PhysicsSim.hpp"
#include "core/Types.hpp"

#include <span>
#include <vector>

namespace autopilot {

// Brain 1: Real-time receding-horizon beam-search trajectory planner.
// Simulates candidate hold/release action sequences forward through PhysicsSim
// against live nearby objects and selects the safest surviving action.
class LivePlanner {
public:
    LivePlanner() = default;

    void reset() noexcept;

    PlanResult plan(
        SimState const& currentState,
        std::span<WorldObject const> nearbyObjects,
        std::span<DeathZone const> deathZones,
        BotConfig const& config
    );

    [[nodiscard]] bool lastDecision() const noexcept { return m_lastDecision; }

private:
    struct BeamNode {
        SimState state{};
        ActivatedSet activated{};
        bool firstAction = false;
        bool lastAction = false;
        float survivedSec = 0.f;
        float minClearance = 999.f;
        float score = 0.f;
        int switches = 0;
        std::vector<Vec2> path;
    };

    static float evaluateNode(
        BeamNode const& node,
        float horizonSec,
        bool prevCommittedAction,
        bool hasCommittedAction,
        std::span<DeathZone const> deathZones
    ) noexcept;

    static int stateBucketKey(SimState const& state) noexcept;

    bool m_lastDecision = false;
    bool m_hasCommittedAction = false;
};

} // namespace autopilot
