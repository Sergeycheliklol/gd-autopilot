#include "core/LivePlanner.hpp"
#include "core/MacroManager.hpp"
#include "core/PhysicsSim.hpp"
#include "core/PracticeSolver.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

using namespace autopilot;

namespace {

void testCubeJumpsOverSpikes() {
    std::vector<WorldObject> objs;
    // Place a 2-spike cluster at x = 240..300 on the ground (y = 0..30).
    objs.push_back(WorldObject{ 1, ObjectKind::Hazard, { 244.f, 0.f, 266.f, 24.f } });
    objs.push_back(WorldObject{ 2, ObjectKind::Hazard, { 274.f, 0.f, 296.f, 24.f } });
    // And another spike at x = 520.
    objs.push_back(WorldObject{ 3, ObjectKind::Hazard, { 524.f, 0.f, 546.f, 24.f } });

    SimState state{};
    state.x = 0.f;
    state.y = 15.f;
    state.mode = PlayerMode::Cube;
    state.onGround = true;

    LivePlanner planner;
    BotConfig cfg{};
    cfg.lookaheadSeconds = 1.15f;
    cfg.beamWidth = 20;

    ActivatedSet act{};
    constexpr float dt = 1.f / 60.f;
    for (int step = 0; step < 180; ++step) {
        auto plan = planner.plan(state, objs, {}, cfg);
        PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
        assert(state.alive && "Cube AI should clear ground spikes!");
    }
    assert(state.x > 650.f);
    std::cout << "[PASS] testCubeJumpsOverSpikes (reached x=" << state.x << ")\n";
}

void testShipFliesThroughCorridor() {
    std::vector<WorldObject> objs;
    // Build a narrow ship corridor between y=110 and y=220 from x=150 to x=750.
    int id = 10;
    for (float x = 150.f; x < 750.f; x += 30.f) {
        objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, 0.f, x + 30.f, 110.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, 220.f, x + 30.f, 300.f } });
    }

    SimState state{};
    state.x = 0.f;
    state.y = 165.f;
    state.mode = PlayerMode::Ship;
    state.hasCeiling = true;
    state.floorY = 0.f;
    state.ceilingY = 300.f;

    LivePlanner planner;
    BotConfig cfg{};
    cfg.lookaheadSeconds = 1.0f;
    cfg.beamWidth = 20;

    ActivatedSet act{};
    constexpr float dt = 1.f / 60.f;
    for (int step = 0; step < 160; ++step) {
        auto plan = planner.plan(state, objs, {}, cfg);
        PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
        assert(state.alive && "Ship AI should fly cleanly through corridor!");
    }
    assert(state.x > 750.f);
    std::cout << "[PASS] testShipFliesThroughCorridor (reached x=" << state.x << ")\n";
}

void testWaveNavigatesTunnel() {
    std::vector<WorldObject> objs;
    // Diagonal upward then downward wave corridor.
    int id = 100;
    for (int i = 0; i < 16; ++i) {
        float x = 120.f + i * 30.f;
        float center = (i < 8) ? (100.f + i * 16.f) : (228.f - (i - 8) * 16.f);
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 0.f, x + 30.f, center - 42.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, center + 42.f, x + 30.f, 300.f } });
    }

    SimState state{};
    state.x = 0.f;
    state.y = 100.f;
    state.mode = PlayerMode::Wave;
    state.hasCeiling = true;
    state.floorY = 0.f;
    state.ceilingY = 300.f;

    LivePlanner planner;
    BotConfig cfg{};
    cfg.lookaheadSeconds = 0.9f;
    cfg.beamWidth = 24;

    ActivatedSet act{};
    constexpr float dt = 1.f / 60.f;
    for (int step = 0; step < 130; ++step) {
        auto plan = planner.plan(state, objs, {}, cfg);
        PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
        assert(state.alive && "Wave AI should navigate tunnel!");
    }
    assert(state.x > 600.f);
    std::cout << "[PASS] testWaveNavigatesTunnel (reached x=" << state.x << ")\n";
}

void testPracticeSolverBacktracks() {
    PracticeSolver solver;
    BotConfig cfg{};
    cfg.checkpointIntervalSec = 0.5f;
    cfg.maxAttemptsPerCheckpoint = 6;

    // Advance and place a checkpoint at tick 200.
    assert(solver.shouldPlaceCheckpoint(200, 300.f, true, cfg));
    solver.onCheckpointPlaced(200, 300.f, 15.f, false);
    assert(solver.activeCheckpointTick() == 200);

    // Die repeatedly right after the checkpoint -> solver must backtrack!
    SolverAction lastAct = SolverAction::None;
    for (int i = 0; i < 6; ++i) {
        solver.onRespawnAtCheckpoint(200);
        solver.observeAppliedInput(205, i % 2 == 0);
        lastAct = solver.onPlayerDeath(212, 320.f, 15.f, cfg);
        if (lastAct == SolverAction::BacktrackPopCheckpoint) break;
    }
    assert(lastAct == SolverAction::BacktrackPopCheckpoint);
    assert(solver.activeCheckpointTick() == 0);
    assert(solver.stats().backtracks == 1);
    std::cout << "[PASS] testPracticeSolverBacktracks\n";
}

void testMacroRoundTripAndTruncate() {
    MacroManager mm;
    mm.startRecording(12345, "Stereo \"Madness\"");
    mm.recordInput(10, true, 1, false);
    mm.recordInput(25, false, 1, false);
    mm.recordInput(80, true, 1, false);
    mm.recordInput(110, false, 1, false);

    mm.truncateAfterTick(50);
    assert(mm.data().events.size() == 2);
    assert(!mm.isHoldingAtTick(50, 1, false));

    mm.recordInput(60, true, 1, false);
    mm.recordInput(90, false, 1, false);
    mm.markCompleted(120);

    std::string json = mm.serializeJson();
    MacroData decoded{};
    assert(MacroManager::deserializeJson(json, decoded));
    assert(decoded.levelId == 12345);
    assert(decoded.levelName == "Stereo \"Madness\"");
    assert(decoded.completed);
    assert(decoded.events.size() == 4);
    assert(decoded.events[2].tick == 60 && decoded.events[2].down);

    MacroManager player;
    player.loadMacro(decoded);
    player.resetReplayCursor(0);
    std::vector<MacroEvent> evs;
    player.consumeEventsUpTo(10, evs);
    assert(evs.size() == 1 && evs[0].down);
    player.consumeEventsUpTo(100, evs);
    assert(evs.size() == 3);
    std::cout << "[PASS] testMacroRoundTripAndTruncate\n";
}

} // namespace

int main() {
    testCubeJumpsOverSpikes();
    testShipFliesThroughCorridor();
    testWaveNavigatesTunnel();
    testPracticeSolverBacktracks();
    testMacroRoundTripAndTruncate();
    std::cout << "All GD AutoPilot core tests passed!\n";
    return 0;
}
