#pragma once

#include "core/Types.hpp"

#include <optional>
#include <random>
#include <vector>

namespace autopilot {

struct HoldInterval {
    int startTick = 0; // inclusive (GD m_gameState.m_currentProgress units, 480/sec)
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

struct BacktrackMemoryInfo {
    float forkX = 0.f;
    float doomedX = 0.f;
    float doomedY = 0.f;
    bool crossModeOrDistant = false;
    std::vector<Vec2> doomedPath;
};

// Brain 2: Practice-Mode Exact-Physics Backtrack & Gamemode-Aware Evolutionary Solver.
// Synchronized directly with GD 2.2's m_gameState.m_currentProgress (480 units/sec).
class PracticeSolver {
public:
    static constexpr int kProgressPerSecond = 480;

    PracticeSolver();

    void reset();

    std::optional<bool> decideInput(int currentProgress) const noexcept;
    void observeAppliedInput(int currentProgress, bool holding);
    void observePosition(float x, float y);

    [[nodiscard]] bool shouldPlaceCheckpoint(
        int currentProgress,
        float playerX,
        PlayerMode mode,
        bool isStable,
        bool isHolding,
        BotConfig const& config
    ) const noexcept;

    void onCheckpointPlaced(
        int progress,
        float playerX,
        float playerY,
        bool isHolding,
        PlayerMode mode = PlayerMode::Cube
    );

    SolverAction onPlayerDeath(
        int deathProgress,
        float deathX,
        float deathY,
        PlayerMode modeAtDeath,
        BotConfig const& config
    );

    void onRespawnAtCheckpoint(int restoredProgress);

    // Synchronized 2-Player Dual backtracking (Duelo Maestro!):
    // Lets AutoPilotEngine trigger backtrack when P1 + P2 combined attempts hit maxAttemptsPerCheckpoint
    // and pop the partner solver's checkpoint stack in 1-to-1 lockstep with GD's m_checkpointArray!
    SolverAction forceBacktrackPop(
        int deathProgress,
        float deathX,
        float deathY,
        PlayerMode modeAtDeath,
        BotConfig const& config
    );
    void popCheckpointForSync(bool isHybrid);

    // 1-to-1 PlayLayer checkpoint array sync helpers (manual X delete, oldest ring eviction, reset, Clear).
    void dropOldestCheckpoint();
    void clearAllCheckpointsKeepMemory();
    void clearLearnedZones() noexcept;

    [[nodiscard]] int currentStagnantAttempts() const noexcept;
    [[nodiscard]] bool canBacktrack() const noexcept { return m_stack.size() > 1 && !m_stack.back().isRoot; }
    [[nodiscard]] int activeCheckpointTick() const noexcept;
    [[nodiscard]] std::vector<DeathZone> const& deathZones() const noexcept { return m_deathZones; }
    [[nodiscard]] BacktrackMemoryInfo const& lastBacktrackInfo() const noexcept { return m_lastBacktrackInfo; }
    [[nodiscard]] std::vector<Vec2> const& lastSafeSegment() const noexcept { return m_lastSafeSegment; }
    [[nodiscard]] char const* activeStrategyName() const noexcept;
    [[nodiscard]] SolverStats stats() const noexcept;

private:
    struct EliteGenome {
        int bestTick = 0;
        std::vector<HoldInterval> intervals;
    };

    struct CheckpointNode {
        int tick = 0;
        float x = 0.f;
        float y = kGroundFloorY + 15.f;
        bool initialHolding = false;
        bool isRoot = false;
        PlayerMode checkpointMode = PlayerMode::Cube;

        int attempts = 0;
        int stagnantAttempts = 0;
        int microProgressStreak = 0;
        int liveRecoveryUsed = 0;
        int earlyPrefixFails = 0;
        int bestTickReached = 0;
        int prevAttemptDeathTick = 0;
        float bestXReached = 0.f;
        PlayerMode lastDeathMode = PlayerMode::Cube;
        PlayerMode bestDeathMode = PlayerMode::Cube;
        bool lastWasHoldingAtDeath = false;
        float lastDeathY = 0.f;

        // Directional 240Hz timing gradient & binary-bisection state.
        // lastShiftTarget: 0 = shift whole interval, 1 = adjust endTick (duration), 2 = adjust startTick.
        int lastShiftDelta = 0;
        int lastShiftTarget = 0;
        int pendingBisectDelta = 0;
        bool lastImproved = false;
        int gradientDir = 0;
        int gradientStep = 0;
        char const* strategyName = "Explore";

        std::vector<HoldInterval> bestGenome;
        std::vector<EliteGenome> elites;
        std::vector<HoldInterval> activeTrial;
        std::vector<Vec2> entryBreadcrumbs;
        int trialStartTick = -1;
        int trialEndTick = -1;
    };

    void beginAttemptFromTop();
    void finalizeCurrentAttemptIntervals(int endTick);
    void buildNextTrial(
        CheckpointNode& node,
        int lastDeathTick,
        bool hybridMode = false,
        bool forceEarlyAnchor = false
    );
    static int firstDiffTick(
        std::vector<HoldInterval> const& a,
        std::vector<HoldInterval> const& b,
        int fallbackTick
    ) noexcept;
    static void recordElite(CheckpointNode& node, int deathTick, std::vector<HoldInterval> const& genome);
    static int genomeDistance(std::vector<HoldInterval> const& a, std::vector<HoldInterval> const& b) noexcept;
    static void normalizeIntervals(std::vector<HoldInterval>& intervals, int minTick);
    static void invertWindow(std::vector<HoldInterval>& intervals, int winStart, int winEnd);
    static bool isHoldingInIntervals(std::vector<HoldInterval> const& intervals, int tick) noexcept;

    std::vector<CheckpointNode> m_stack;
    std::vector<HoldInterval> m_currentAttemptIntervals;
    bool m_trackingHold = false;
    int m_currentHoldStart = 0;

    std::vector<float> m_blacklistedCheckpointX;
    std::vector<DeathZone> m_deathZones;
    std::vector<Vec2> m_attemptBreadcrumbs;
    std::vector<Vec2> m_lastSafeSegment;
    BacktrackMemoryInfo m_lastBacktrackInfo{};

    int m_minStepUnits = 2;
    int m_totalAttempts = 0;
    int m_checkpointsPlaced = 0;
    int m_backtracks = 0;
    int m_bestTickOverall = 0;
    float m_bestXOverall = 0.f;

    std::mt19937 m_rng;
};

} // namespace autopilot
