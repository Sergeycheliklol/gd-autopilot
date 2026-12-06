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

void testCubeJumpsOverStereoMadnessSpikes() {
    std::vector<WorldObject> objs;
    // GD floor is at Y = 90.0! Place Stereo Madness-style spikes (6x12 inner hazard hitbox).
    objs.push_back(WorldObject{ 1, ObjectKind::Hazard, { 252.f, kGroundFloorY + 6.f, 258.f, kGroundFloorY + 18.f } });
    // Double spike at x = 450..480
    objs.push_back(WorldObject{ 2, ObjectKind::Hazard, { 452.f, kGroundFloorY + 6.f, 458.f, kGroundFloorY + 18.f } });
    objs.push_back(WorldObject{ 3, ObjectKind::Hazard, { 482.f, kGroundFloorY + 6.f, 488.f, kGroundFloorY + 18.f } });

    SimState state{};
    state.x = 0.f;
    state.y = kGroundFloorY + 15.f;
    state.mode = PlayerMode::Cube;
    state.floorY = kGroundFloorY;
    state.onGround = true;

    LivePlanner planner;
    BotConfig cfg{};
    cfg.lookaheadSeconds = 1.35f;
    cfg.beamWidth = 28;

    ActivatedSet act{};
    constexpr float dt = 1.f / 60.f;
    for (int step = 0; step < 180; ++step) {
        auto plan = planner.plan(state, objs, {}, cfg);
        // Verify anti-pogo discipline: stay calmly grounded well before the first spike!
        if (state.x < 120.f) {
            assert(!plan.holdButton && "Cube AI should NOT pogo-jump needlessly on safe flat ground!");
        }
        PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
        assert(state.alive && "Cube AI should clear Stereo Madness ground spikes!");
    }
    assert(state.x > 650.f);
    std::cout << "[PASS] testCubeJumpsOverStereoMadnessSpikes (reached x=" << state.x << ")\n";
}

void testCubeClearsStereoMadnessTripleSpike() {
    std::vector<WorldObject> objs;
    // Exact Stereo Madness triple spike (3 consecutive 30u tiles -> 6x12 inner hazard hitboxes at x+12..x+18).
    objs.push_back(WorldObject{ 10, ObjectKind::Hazard, { 312.f, kGroundFloorY + 6.f, 318.f, kGroundFloorY + 18.f } });
    objs.push_back(WorldObject{ 11, ObjectKind::Hazard, { 342.f, kGroundFloorY + 6.f, 348.f, kGroundFloorY + 18.f } });
    objs.push_back(WorldObject{ 12, ObjectKind::Hazard, { 372.f, kGroundFloorY + 6.f, 378.f, kGroundFloorY + 18.f } });

    // Followed by a 2-block tall platform (60u tall) to verify real 2.2 jump height (~65u)!
    objs.push_back(WorldObject{ 13, ObjectKind::Solid, { 540.f, kGroundFloorY, 630.f, kGroundFloorY + 60.f } });

    SimState state{};
    state.x = 0.f;
    state.y = kGroundFloorY + 15.f;
    state.mode = PlayerMode::Cube;
    state.floorY = kGroundFloorY;
    state.onGround = true;

    LivePlanner planner;
    BotConfig cfg{};
    cfg.lookaheadSeconds = 1.35f;
    cfg.beamWidth = 28;

    ActivatedSet act{};
    constexpr float dt = 1.f / 60.f;
    bool landedOnHighPlatform = false;
    for (int step = 0; step < 190; ++step) {
        auto plan = planner.plan(state, objs, {}, cfg);
        PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
        assert(state.alive && "Cube AI must cleanly clear Stereo Madness triple spike and 2-block wall!");
        if (state.onGround && state.y > kGroundFloorY + 60.f) {
            landedOnHighPlatform = true;
        }
    }
    assert(state.x > 650.f);
    assert(landedOnHighPlatform && "Cube AI should jump onto the 2-block high platform!");
    std::cout << "[PASS] testCubeClearsStereoMadnessTripleSpike (reached x=" << state.x << ")\n";
}

void testShipFliesThroughCorridor() {
    std::vector<WorldObject> objs;
    int id = 10;
    for (float x = 150.f; x < 750.f; x += 30.f) {
        objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, kGroundFloorY, x + 30.f, kGroundFloorY + 100.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, kGroundFloorY + 210.f, x + 30.f, kGroundFloorY + 300.f } });
    }

    SimState state{};
    state.x = 0.f;
    state.y = kGroundFloorY + 155.f;
    state.mode = PlayerMode::Ship;
    state.hasCeiling = true;
    state.floorY = kGroundFloorY;
    state.ceilingY = kGroundFloorY + 300.f;

    LivePlanner planner;
    BotConfig cfg{};
    cfg.lookaheadSeconds = 1.2f;
    cfg.beamWidth = 24;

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
    int id = 100;
    for (int i = 0; i < 16; ++i) {
        float x = 120.f + i * 30.f;
        float center = kGroundFloorY + ((i < 8) ? (100.f + i * 16.f) : (228.f - (i - 8) * 16.f));
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, center - 42.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, center + 42.f, x + 30.f, kGroundFloorY + 300.f } });
    }

    SimState state{};
    state.x = 0.f;
    state.y = kGroundFloorY + 100.f;
    state.mode = PlayerMode::Wave;
    state.hasCeiling = true;
    state.floorY = kGroundFloorY;
    state.ceilingY = kGroundFloorY + 300.f;

    LivePlanner planner;
    BotConfig cfg{};
    cfg.lookaheadSeconds = 1.0f;
    cfg.beamWidth = 28;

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

    assert(!solver.shouldPlaceCheckpoint(300, 300.f, PlayerMode::Cube, true, true, cfg));
    assert(solver.shouldPlaceCheckpoint(300, 300.f, PlayerMode::Cube, true, false, cfg));
    solver.onCheckpointPlaced(300, 300.f, kGroundFloorY + 15.f, false);
    assert(solver.activeCheckpointTick() == 300);

    SolverAction lastAct = SolverAction::None;
    for (int i = 0; i < 6; ++i) {
        solver.onRespawnAtCheckpoint(300);
        solver.observeAppliedInput(310, i % 2 == 0);
        lastAct = solver.onPlayerDeath(320, 320.f, kGroundFloorY + 15.f, PlayerMode::Cube, cfg);
        if (lastAct == SolverAction::BacktrackPopCheckpoint) break;
    }
    assert(lastAct == SolverAction::BacktrackPopCheckpoint);
    assert(solver.activeCheckpointTick() == 0);
    assert(solver.stats().backtracks == 1);
    std::cout << "[PASS] testPracticeSolverBacktracks\n";
}

void testMacroCheckpointReleaseSync() {
    MacroManager mm;
    mm.startRecording(1, "Stereo Madness");
    mm.recordInput(100, true, 1, false, true, 64.89f, 105.0f, 0.0);
    mm.recordInput(250, false, 1, false, true, 162.25f, 152.4f, 4.125);

    // Reload checkpoint at progress=200 while button was held at tick 100!
    mm.truncateAtOrAfterTick(200);
    mm.syncCheckpointRelease(202, 1, false, true, 131.08f, 148.2f, 6.5);
    assert(!mm.isHoldingAtTick(202, 1, false));
    assert(mm.data().events.size() == 2);
    assert(mm.data().events[1].tick == 202 && !mm.data().events[1].down && mm.data().events[1].hasState);

    mm.recordStateAnchor(240, false, 155.79f, 118.0f, -5.25);
    mm.recordInput(260, true, 1, false, true, 168.77f, 105.0f, 0.0);
    mm.recordInput(300, false, 1, false, true, 194.73f, 141.5f, 7.875);
    mm.markCompleted(400);

    std::string json = mm.serializeJson();
    MacroData decoded{};
    assert(MacroManager::deserializeJson(json, decoded));
    assert(decoded.tps == 480);
    assert(decoded.events.size() == 5);
    assert(decoded.events[0].hasState && std::abs(decoded.events[0].x - 64.89f) < 0.001f);
    assert(decoded.events[2].button == 0 && decoded.events[2].hasState);
    std::cout << "[PASS] testMacroCheckpointReleaseSync\n";
}

} // namespace

int main() {
    testCubeJumpsOverStereoMadnessSpikes();
    testCubeClearsStereoMadnessTripleSpike();
    testShipFliesThroughCorridor();
    testWaveNavigatesTunnel();
    testPracticeSolverBacktracks();
    testMacroCheckpointReleaseSync();
    std::cout << "All GD AutoPilot v1.4.0 core tests passed!\n";
    return 0;
}
