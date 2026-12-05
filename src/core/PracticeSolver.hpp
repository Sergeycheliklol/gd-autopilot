#pragma once

#include "core/Types.hpp"

#include <optional>
#include <random>
#include <vector>

namespace autopilot {

struct HoldInterval {
    int startTick = 0; // inclusive
    int endTick = 0;   // exclusive
};

enum class SolverAction : uint8_t {
    None = 0,
    PlaceCheckpoint,
    BacktrackPopCheckpoint
};

struct SolverStats {
    int totalAttempts = 0;
    int checkpointsPlaced = 0;
    int backtracks = 0;
    int activeCheckpoints = 0;
    int currentCheckpointAttempts = 0;
    int bestTickOverall = 0;
    float bestXOverall = 0.f;
    bool usingMutatedTrial = false;
};

// Brain 2: Practice-Mode Exact-Physics Backtrack & Evolutionary Timing Solver.
// Works on Geometry Dash's native 240Hz physics engine via checkpoints:
// - Lets Live AI drive fresh terrain (in Hybrid mode) and places progress checkpoints.
// - On death, systematically mutates recent jump/hold intervals around the death window
//   (shift earlier/later, extend/shorten, suppress fake click, insert new tap/hold,
//   and evolutionary hill-climbing on the best-so-far interval genome).
// - Automatically deletes doomed checkpoints and backtracks when stuck.
class PracticeSolver {
public:
    PracticeSolver();

    void reset();

    // Called every physics tick during solving.
    // Returns an optional scripted hold decision (if inside a mutated trial override window);
    // std::nullopt means hand control to LivePlanner (Hybrid) or default release.
    std::optional<bool> decideInput(int currentTick) const noexcept;

    // Record the actual input applied on `currentTick` so the solver knows the exact
    // attempt genome leading up to any death.
    void observeAppliedInput(int currentTick, bool holding);

    // Query whether now is a good moment to place a native Practice Mode checkpoint.
    [[nodiscard]] bool shouldPlaceCheckpoint(
        int currentTick,
        float playerX,
        bool isStable,
        BotConfig const& config
    ) const noexcept;

    // Notify solver that a native GD checkpoint was successfully placed.
    void onCheckpointPlaced(int tick, float playerX, float playerY, bool isHolding);

    // Notify solver that the player died at `(deathTick, deathX, deathY)`.
    // Returns whether the caller should pop the latest GD checkpoint to backtrack.
    SolverAction onPlayerDeath(
        int deathTick,
        float deathX,
        float deathY,
        BotConfig const& config
    );

    // Notify solver that the level respawned at the current top checkpoint (or start).
    void onRespawnAtCheckpoint(int restoredTick);

    [[nodiscard]] int activeCheckpointTick() const noexcept;
    [[nodiscard]] std::vector<DeathZone> const& deathZones() const noexcept { return m_deathZones; }
    [[nodiscard]] SolverStats stats() const noexcept;

private:
    struct CheckpointNode {
        int tick = 0;
        float x = 0.f;
        float y = 0.f;
        bool initialHolding = false;
        bool isRoot = false;

        int attempts = 0;
        int stagnantAttempts = 0;
        int bestTickReached = 0;
        float bestXReached = 0.f;

        std::vector<HoldInterval> bestGenome;
        std::vector<HoldInterval> activeTrial;
        int trialEndTick = -1;
    };

    void beginAttemptFromTop();
    void finalizeCurrentAttemptIntervals(int endTick);
    void buildNextTrial(CheckpointNode& node, int lastDeathTick);
    static void normalizeIntervals(std::vector<HoldInterval>& intervals, int minTick);
    static bool isHoldingInIntervals(std::vector<HoldInterval> const& intervals, int tick) noexcept;

    std::vector<CheckpointNode> m_stack;
    std::vector<HoldInterval> m_currentAttemptIntervals;
    bool m_trackingHold = false;
    int m_currentHoldStart = 0;

    // Regions where a checkpoint turned out to be doomed/unwinnable (avoid re-placing right there).
    std::vector<float> m_blacklistedCheckpointX;
    std::vector<DeathZone> m_deathZones;

    int m_totalAttempts = 0;
    int m_checkpointsPlaced = 0;
    int m_backtracks = 0;
    int m_bestTickOverall = 0;
    float m_bestXOverall = 0.f;

    std::mt19937 m_rng;
};

} // namespace autopilot
