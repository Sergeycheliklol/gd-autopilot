#include "core/LevelMemory.hpp"
#include "core/LivePlanner.hpp"
#include "core/MacroManager.hpp"
#include "core/PhysicsSim.hpp"
#include "core/PracticeSolver.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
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

void testCubeUsesOrbsPadsAndDash() {
    // 1. Back On Track Yellow Pad over a wide 5-spike pit + Polargeist Yellow Orb over a second pit!
    {
        std::vector<WorldObject> objs;
        // Yellow Pad at x=150..178 on floor (triggers at x=135, lands at x=332)
        objs.push_back(WorldObject{ 201, ObjectKind::YellowPad, { 150.f, kGroundFloorY, 178.f, kGroundFloorY + 6.f } });
        // 4 spikes right after the pad (x=192..288) — requires riding the Yellow Pad!
        for (int i = 0; i < 4; ++i) {
            float sx = 192.f + i * 30.f;
            objs.push_back(WorldObject{ 210 + i, ObjectKind::Hazard, { sx, kGroundFloorY + 6.f, sx + 6.f, kGroundFloorY + 18.f } });
        }
        // 6-spike pit (x=472..628) with a Polargeist-style Yellow Orb suspended mid-air at (540, 160)!
        for (int i = 0; i < 6; ++i) {
            float sx = 472.f + i * 30.f;
            objs.push_back(WorldObject{ 230 + i, ObjectKind::Hazard, { sx, kGroundFloorY + 6.f, sx + 6.f, kGroundFloorY + 18.f } });
        }
        objs.push_back(WorldObject{ 250, ObjectKind::YellowOrb, { 522.f, kGroundFloorY + 52.f, 558.f, kGroundFloorY + 88.f } });

        SimState state{};
        state.x = 0.f;
        state.y = kGroundFloorY + 15.f;
        state.mode = PlayerMode::Cube;
        state.floorY = kGroundFloorY;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 170; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Cube AI must ride Yellow Pad and click Yellow Orb cleanly!");
        }
        assert(act.contains(201) && "Yellow Pad should have activated!");
        assert(act.contains(250) && "Yellow Orb should have been clicked by AI!");
        assert(state.x > 740.f);
    }

    // 2. Verify Blue Gravity Orb & Gravity Pad launch UPWARD when flipping from normal -> upside-down!
    {
        std::vector<WorldObject> objs;
        objs.push_back(WorldObject{ 301, ObjectKind::BlueOrb, { 90.f, kGroundFloorY + 30.f, 126.f, kGroundFloorY + 66.f } });
        SimState st{};
        st.x = 100.f;
        st.y = kGroundFloorY + 48.f;
        st.vy = -50.f;
        st.onGround = false;
        st.holding = false;
        st.upsideDown = false;
        ActivatedSet act{};
        PhysicsSim::step(st, true, 1.f / 60.f, objs, act, 0.f);
        assert(act.contains(301) && st.upsideDown && st.vy > 190.f && st.vy < 300.f
            && "Blue Orb must launch UPWARD into inverted gravity with exact GD 0.4x (0.8 * 0.5) flipGravity velocity!");

        std::vector<WorldObject> padObjs;
        WorldObject gpad{ 302, ObjectKind::GravityPad, { 90.f, kGroundFloorY, 120.f, kGroundFloorY + 8.f } };
        gpad.facingDown = false;
        padObjs.push_back(gpad);
        SimState st2{};
        st2.x = 100.f;
        st2.y = kGroundFloorY + 15.f;
        st2.vy = 0.f;
        st2.onGround = true;
        st2.upsideDown = false;
        ActivatedSet act2{};
        PhysicsSim::step(st2, false, 1.f / 60.f, padObjs, act2, 0.f);
        assert(act2.contains(302) && st2.upsideDown && st2.vy > 280.f && st2.vy < 400.f
            && "Gravity Pad must launch UPWARD into inverted gravity with exact GD 0.4x (0.8 * 0.5) flipGravity velocity!");
    }

    // 3. Fingerdash Dash Orb glide across a 10-spike pit!
    {
        std::vector<WorldObject> objs;
        objs.push_back(WorldObject{ 401, ObjectKind::DashOrb, { 160.f, kGroundFloorY + 38.f, 196.f, kGroundFloorY + 74.f } });
        for (int i = 0; i < 10; ++i) {
            float sx = 182.f + i * 30.f;
            objs.push_back(WorldObject{ 410 + i, ObjectKind::Hazard, { sx, kGroundFloorY + 6.f, sx + 6.f, kGroundFloorY + 18.f } });
        }
        SimState state{};
        state.x = 0.f;
        state.y = kGroundFloorY + 15.f;
        state.mode = PlayerMode::Cube;
        state.floorY = kGroundFloorY;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 120; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Cube AI must hold Dash Orb across huge spike pit!");
        }
        assert(act.contains(401) && "Dash Orb should have been triggered!");
        assert(state.x > 520.f);
    }

    std::cout << "[PASS] testCubeUsesOrbsPadsAndDash\n";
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

void testDeadlocked3xWaveAndMiniWave() {
    // 1. Exact right-triangle Slope collision (all orientations), D-block Wave slide, & circular sawblade.
    {
        // Floor / (dir = 0) at [100..130] x [100..130]: solid below (100,100)->(130,130).
        WorldObject floorSlash{ 500, ObjectKind::Slope, { 100.f, 100.f, 130.f, 130.f } };
        floorSlash.slopeDirection = 0;

        SimState safeWave{};
        safeWave.mode = PlayerMode::Wave;
        safeWave.x = 104.f;
        safeWave.y = 122.f;
        safeWave.playerSpeed = 1.3f;
        safeWave.floorY = 0.f;
        safeWave.ceilingY = 500.f;
        safeWave.hasCeiling = true;
        ActivatedSet act{};
        std::vector<WorldObject> s1{ floorSlash };
        PhysicsSim::step(safeWave, true, 1.f / 120.f, s1, act, 0.f);
        assert(safeWave.alive && "Wave flying on empty-air side of Floor / slope must survive!");

        SimState hitWave = safeWave;
        hitWave.x = 118.f;
        hitWave.y = 106.f;
        PhysicsSim::step(hitWave, false, 1.f / 120.f, s1, act, 0.f);
        assert(!hitWave.alive && "Wave flying into solid side of Floor / slope MUST die!");

        // Same impact WITH a D-block covering the slope: Wave must survive (slide)!
        WorldObject dBlock{ 501, ObjectKind::BlockD, { 95.f, 95.f, 135.f, 135.f } };
        SimState dSlideWave = safeWave;
        dSlideWave.x = 115.f;
        dSlideWave.y = 120.f;
        std::vector<WorldObject> s1d{ floorSlash, dBlock };
        PhysicsSim::step(dSlideWave, false, 1.f / 120.f, s1d, act, 0.f);
        assert(dSlideWave.alive && "Wave inside a D-block must slide safely on slopes!");

        // Ceiling \ (dir = 1) at [100..130] x [100..130]: solid ABOVE (100,130)->(130,100).
        WorldObject ceilBackslash{ 502, ObjectKind::Slope, { 100.f, 100.f, 130.f, 130.f } };
        ceilBackslash.slopeDirection = 1;
        std::vector<WorldObject> s2{ ceilBackslash };
        SimState ceilSafe = safeWave;
        ceilSafe.x = 104.f;
        ceilSafe.y = 108.f;
        PhysicsSim::step(ceilSafe, false, 1.f / 120.f, s2, act, 0.f);
        assert(ceilSafe.alive && "Wave on empty-air bottom-left side of Ceiling \\ slope must survive!");

        SimState ceilHit = safeWave;
        ceilHit.x = 120.f;
        ceilHit.y = 122.f;
        PhysicsSim::step(ceilHit, true, 1.f / 120.f, s2, act, 0.f);
        assert(!ceilHit.alive && "Wave hitting solid top-right side of Ceiling \\ slope MUST die!");

        // Circular sawblade: corner outside radius must survive even inside AABB square!
        WorldObject saw{ 503, ObjectKind::Hazard, { 70.f, 70.f, 130.f, 130.f } };
        saw.isCircle = true;
        std::vector<WorldObject> s3{ saw };
        SimState sawCorner = safeWave;
        sawCorner.x = 124.f;
        sawCorner.y = 124.f;
        PhysicsSim::step(sawCorner, true, 1.f / 120.f, s3, act, 0.f);
        assert(sawCorner.alive && "Wave flying past circular sawblade corner outside radius must survive!");
    }

    // 2. Deadlocked 13% 3x Speed Wave: 45-deg Slope Climb -> Tight 48u Spam Tunnel -> 45-deg Slope Drop!
    {
        std::vector<WorldObject> objs;
        int id = 600;
        // Segment A (x = 120..300): 45-deg UP-RIGHT diagonal Slope tunnel (gap = 60u vertical = 42.4u perp)
        for (int i = 0; i < 6; ++i) {
            float x = 120.f + i * 30.f;
            float fy = 110.f + i * 30.f;
            float cy = 170.f + i * 30.f;
            WorldObject fs{ id++, ObjectKind::Slope, { x, fy, x + 30.f, fy + 30.f } };
            fs.slopeDirection = 0; // Floor /
            objs.push_back(fs);
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, fy } });

            WorldObject cs{ id++, ObjectKind::Slope, { x, cy, x + 30.f, cy + 30.f } };
            cs.slopeDirection = 3; // Ceiling /
            objs.push_back(cs);
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, cy + 30.f, x + 30.f, kGroundFloorY + 420.f } });
        }
        // Segment B (x = 300..540): Tight 48u horizontal 3x spam corridor!
        for (int i = 0; i < 8; ++i) {
            float x = 300.f + i * 30.f;
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, 296.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 344.f, x + 30.f, kGroundFloorY + 420.f } });
        }
        // Segment C (x = 540..720): 45-deg DOWN-RIGHT diagonal Slope tunnel!
        for (int j = 0; j < 6; ++j) {
            float x = 540.f + j * 30.f;
            float fy = 266.f - j * 30.f;
            float cy = 326.f - j * 30.f;
            WorldObject fs{ id++, ObjectKind::Slope, { x, fy, x + 30.f, fy + 30.f } };
            fs.slopeDirection = 2; // Floor \ (dir 2)
            objs.push_back(fs);
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, fy } });

            WorldObject cs{ id++, ObjectKind::Slope, { x, cy, x + 30.f, cy + 30.f } };
            cs.slopeDirection = 1; // Ceiling \ (dir 1)
            objs.push_back(cs);
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, cy + 30.f, x + 30.f, kGroundFloorY + 420.f } });
        }

        SimState state{};
        state.x = 60.f;
        state.y = 140.f;
        state.playerSpeed = 1.3f; // 3x speed (468 u/s)!
        state.mode = PlayerMode::Wave;
        state.hasCeiling = true;
        state.floorY = kGroundFloorY;
        state.ceilingY = kGroundFloorY + 420.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 120.f;
        for (int step = 0; step < 210; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            assert((plan.stepProgressUnits == 4 || plan.stepProgressUnits == 2)
                && "Wave planner must run at 120Hz or 240Hz precision (<= 4 progress units/step)!");
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "3x Wave AI must clear Deadlocked-style 45-deg Slope + 48u Spam corridor!");
        }
        assert(state.x > 800.f);
        std::cout << "[PASS] Deadlocked 13% 3x Slope+Spam Wave (reached x=" << state.x << ")\n";
    }

    // 3. Deadlocked 73% 3x Dual Mini Wave (1-player Dual Mode, +/-936 u/s vertical speed)!
    {
        std::vector<WorldObject> objs;
        int id = 800;
        // Mirror corridors around yMid = 240: when P1 holds, P1 goes UP & P2 (upsideDown) goes DOWN!
        float const offsets[] = {
            0.f, 0.f, 0.f, 0.f,
            15.f, 30.f, 30.f, 15.f,
            0.f, 0.f, -15.f, -15.f,
            0.f, 0.f
        };
        for (int i = 0; i < 14; ++i) {
            float x = 120.f + i * 30.f;
            float p1c = 165.f + offsets[i];
            float p2c = 315.f - offsets[i];
            float halfGap = 28.f; // 56u tall corridor at 3x Mini Wave (936 u/s vertical!)
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, p1c - halfGap } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, p1c + halfGap, x + 30.f, p2c - halfGap } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, p2c + halfGap, x + 30.f, kGroundFloorY + 330.f } });
        }

        SimState p1{};
        p1.x = 60.f;
        p1.y = 165.f;
        p1.playerSpeed = 1.3f;
        p1.mode = PlayerMode::Wave;
        p1.mini = true;
        p1.upsideDown = false;
        p1.hasCeiling = true;
        p1.floorY = kGroundFloorY;
        p1.ceilingY = kGroundFloorY + 330.f;

        SimState p2 = p1;
        p2.y = 315.f;
        p2.upsideDown = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act1{}, act2{};
        constexpr float dt = 1.f / 120.f;
        for (int step = 0; step < 155; ++step) {
            auto plan = planner.plan(p1, objs, {}, cfg, &p2);
            PhysicsSim::step(p1, plan.holdButton, dt, objs, act1, 0.f);
            PhysicsSim::step(p2, plan.holdButton, dt, objs, act2, 0.f);
            assert(p1.alive && p2.alive && "Dual 3x Mini Wave AI must keep BOTH P1 and P2 alive!");
        }
        assert(p1.x > 600.f);
        std::cout << "[PASS] Deadlocked 73% 3x Dual Mini Wave (reached x=" << p1.x << ")\n";
    }
}

void testDeadlockedRobotMechanics() {
    // 1. Verify exact GD 2.2 Robot physics:
    //    - Holding across landing without releasing MUST NOT auto-jump.
    //    - Short tap produces a crisp micro-hop (~18..28u).
    //    - Full 0.28s hold climbs ~100u (3.3+ blocks, far higher than Cube's 65u!).
    {
        std::vector<WorldObject> empty;
        ActivatedSet act{};

        SimState stuckHold{};
        stuckHold.mode = PlayerMode::Robot;
        stuckHold.y = kGroundFloorY + 15.f;
        stuckHold.onGround = true;
        stuckHold.holding = true;
        stuckHold.jumpBuffered = false; // m_stateRingJump == false!
        PhysicsSim::step(stuckHold, true, 1.f / 60.f, empty, act, 0.f);
        assert(stuckHold.onGround && stuckHold.vy == 0.f && "Robot must NOT auto-jump without releasing first!");

        SimState shortHop{};
        shortHop.mode = PlayerMode::Robot;
        shortHop.y = kGroundFloorY + 15.f;
        shortHop.onGround = true;
        float maxShortY = shortHop.y;
        for (int i = 0; i < 40; ++i) {
            PhysicsSim::step(shortHop, i == 0, 1.f / 60.f, empty, act, 0.f);
            maxShortY = std::max(maxShortY, shortHop.y);
        }
        float shortGain = maxShortY - (kGroundFloorY + 15.f);
        assert(shortGain > 15.f && shortGain < 35.f && "1-frame Robot tap should produce a ~20u micro-hop!");

        SimState fullBoost{};
        fullBoost.mode = PlayerMode::Robot;
        fullBoost.y = kGroundFloorY + 15.f;
        fullBoost.onGround = true;
        float maxFullY = fullBoost.y;
        for (int i = 0; i < 60; ++i) {
            PhysicsSim::step(fullBoost, i < 18, 1.f / 60.f, empty, act, 0.f);
            maxFullY = std::max(maxFullY, fullBoost.y);
        }
        float fullGain = maxFullY - (kGroundFloorY + 15.f);
        assert(fullGain > 92.f && fullGain < 118.f && "Full Robot hold must reach ~102u (3.4 blocks)!");
    }

    // 2. Deadlocked-style Robot gauntlet:
    //    Starts grounded WHILE HOLDING (must release-and-repress!), clears a low-ceiling micro-hop,
    //    then full-boosts onto a 3-block (90u) tall pillar impossible for a regular Cube!
    {
        std::vector<WorldObject> objs;
        // Single spike under a low ceiling hazard (y = 165..195 -> 75u above floor: full boost hits ceiling!)
        objs.push_back(WorldObject{ 901, ObjectKind::Hazard, { 212.f, kGroundFloorY + 6.f, 218.f, kGroundFloorY + 18.f } });
        objs.push_back(WorldObject{ 902, ObjectKind::Hazard, { 180.f, kGroundFloorY + 75.f, 270.f, kGroundFloorY + 105.f } });

        // Tall 3-block (90u) pillar at x = 470..640 — requires holding Robot boost!
        objs.push_back(WorldObject{ 903, ObjectKind::Solid, { 470.f, kGroundFloorY, 640.f, kGroundFloorY + 90.f } });

        SimState state{};
        state.x = 0.f;
        state.y = kGroundFloorY + 15.f;
        state.mode = PlayerMode::Robot;
        state.floorY = kGroundFloorY;
        state.onGround = true;
        state.holding = true;       // Simulates exiting Ship portal while still holding button!
        state.jumpBuffered = false; // m_stateRingJump == false!

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        bool landedOn3BlockPillar = false;
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 150; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Robot AI must release-repress, micro-hop under ceiling, and boost onto 3-block pillar!");
            if (state.onGround && state.y >= kGroundFloorY + 100.f) {
                landedOn3BlockPillar = true;
            }
        }
        assert(landedOn3BlockPillar && "Robot AI must full-boost onto the 90u (3-block) pillar!");
        assert(state.x > 640.f);
        std::cout << "[PASS] testDeadlockedRobotMechanics (reached x=" << state.x << ")\n";
    }
}

void testTightShipAndMiniShipCorridor() {
    // 1. Verify exact GD 2.2 asymmetric Ship acceleration (strong dive recovery + strong release braking).
    {
        std::vector<WorldObject> empty;
        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;

        SimState diveRec{};
        diveRec.mode = PlayerMode::Ship;
        diveRec.y = 200.f;
        diveRec.vy = -100.f; // fallingBugged == true
        PhysicsSim::step(diveRec, true, dt, empty, act, 0.f);
        float accelDiveRec = (diveRec.vy - (-100.f)) / dt;

        SimState climbMore{};
        climbMore.mode = PlayerMode::Ship;
        climbMore.y = 200.f;
        climbMore.vy = 180.f; // fallingBugged == false
        PhysicsSim::step(climbMore, true, dt, empty, act, 0.f);
        float accelClimbMore = (climbMore.vy - 180.f) / dt;
        assert(accelDiveRec > accelClimbMore + 200.f && "Ship dive recovery thrust must exceed rising thrust!");

        SimState brakeTop{};
        brakeTop.mode = PlayerMode::Ship;
        brakeTop.y = 200.f;
        brakeTop.vy = 200.f; // fallingBugged == false
        PhysicsSim::step(brakeTop, false, dt, empty, act, 0.f);
        float brakeDecel = (200.f - brakeTop.vy) / dt;
        assert(brakeDecel > 1250.f && "Ship release braking while rising must be ~1341 u/s^2!");
    }

    // 2. Off-center high straight-fly -> S-dive -> Mini Ship Portal -> Inverted Gravity tight corridor!
    {
        std::vector<WorldObject> objs;
        int id = 1000;
        // High off-center narrow tunnel (x = 120..390, center y = 300, gap = 82u)
        for (int i = 0; i < 9; ++i) {
            float x = 120.f + i * 30.f;
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, 259.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 341.f, x + 30.f, kGroundFloorY + 300.f } });
        }
        // Mini portal at x = 450
        objs.push_back(WorldObject{ id++, ObjectKind::PortalMini, { 445.f, kGroundFloorY, 475.f, kGroundFloorY + 300.f } });
        // Low off-center narrow Mini Ship tunnel (x = 540..840, center y = 175, gap = 74u)
        for (int i = 0; i < 10; ++i) {
            float x = 540.f + i * 30.f;
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, kGroundFloorY, x + 30.f, 138.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, 212.f, x + 30.f, kGroundFloorY + 300.f } });
        }

        SimState state{};
        state.x = 0.f;
        state.y = 295.f;
        state.mode = PlayerMode::Ship;
        state.playerSpeed = 1.1f; // 2x speed (Deadlocked Ship speed!)
        state.hasCeiling = true;
        state.floorY = kGroundFloorY;
        state.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 155; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Ship AI must straight-fly off-center high corridor, dive, and clear Mini Ship tunnel!");
        }
        assert(state.mini && "Mini Ship portal should have activated!");
        assert(state.x > 900.f);
        std::cout << "[PASS] testTightShipAndMiniShipCorridor (reached x=" << state.x << ")\n";
    }
}

void testDeadlocked69TransitionsAndPerf() {
    // 1. Exact GD 2.2091 Ball flip velocity (0.5 flipGravity * 0.6 updateJump = 0.30*yJump ~181.1 u/s + g*dt).
    {
        std::vector<WorldObject> empty;
        ActivatedSet act{};
        SimState ball{};
        ball.mode = PlayerMode::Ball;
        ball.y = kGroundFloorY + 15.f;
        ball.onGround = true;
        PhysicsSim::step(ball, true, 1.f / 60.f, empty, act, 0.f);
        assert(ball.upsideDown && ball.vy > 195.f && ball.vy < 225.f
            && "Ball flip must launch upward at exact GD 2.2091 0.30*yJump (~181.1 u/s) + g/60!");
    }

    // 2. Teleport Portal shifts bounded Ship ceilingY/floorY so player never snaps back down!
    {
        WorldObject tp{ 1100, ObjectKind::PortalTeleport, { 100.f, 150.f, 130.f, 250.f } };
        tp.hasTeleportTarget = true;
        tp.teleportIgnoreX = true;
        tp.teleportY = 680.f;
        std::vector<WorldObject> objs{ tp };

        SimState ship{};
        ship.mode = PlayerMode::Ship;
        ship.x = 105.f;
        ship.y = 200.f;
        ship.hasCeiling = true;
        ship.floorY = kGroundFloorY;
        ship.ceilingY = kGroundFloorY + 300.f;
        ActivatedSet act{};
        PhysicsSim::step(ship, false, 1.f / 60.f, objs, act, 0.f);
        assert(act.contains(1100) && ship.y > 660.f && "Teleport portal should move Ship to y=680!");
        PhysicsSim::step(ship, false, 1.f / 60.f, objs, act, 0.f);
        assert(ship.alive && ship.y > 650.f && "Bounded Ship must NOT snap back to old ceiling after teleport!");
    }

    // 3. Mini Wave -> Ship Portal velocity halving + moving boss hazard anticipation!
    {
        std::vector<WorldObject> objs;
        // Moving boss laser rising upward at +320 u/s into Ship's flight line!
        WorldObject laser{ 1110, ObjectKind::Hazard, { 230.f, 120.f, 265.f, 160.f } };
        laser.vy = 320.f;
        objs.push_back(laser);

        SimState ship{};
        ship.mode = PlayerMode::Ship;
        ship.x = 60.f;
        ship.y = 240.f;
        ship.playerSpeed = 1.1f;
        ship.hasCeiling = true;
        ship.floorY = kGroundFloorY;
        ship.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.4f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 50; ++step) {
            auto plan = planner.plan(ship, objs, {}, cfg);
            // Advance real laser position alongside Ship physics!
            objs[0].hitbox.minY += objs[0].vy * dt;
            objs[0].hitbox.maxY += objs[0].vy * dt;
            PhysicsSim::step(ship, plan.holdButton, dt, objs, act, 0.f);
            assert(ship.alive && "Ship AI must dodge rising moving boss laser via velocity extrapolation!");
        }
        assert(ship.x > 340.f);
    }

    // 4. Dense 300-object Deadlocked performance benchmark (verify zero-alloc spatial-sliced planner speed!).
    {
        std::vector<WorldObject> dense;
        dense.reserve(300);
        int id = 1200;
        for (int i = 0; i < 150; ++i) {
            float x = 90.f + i * 12.f;
            dense.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, kGroundFloorY + 75.f } });
            dense.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY + 215.f, x + 30.f, kGroundFloorY + 300.f } });
        }

        SimState ship{};
        ship.mode = PlayerMode::Ship;
        ship.x = 0.f;
        ship.y = kGroundFloorY + 145.f;
        ship.playerSpeed = 1.3f;
        ship.hasCeiling = true;
        ship.floorY = kGroundFloorY;
        ship.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        auto t0 = std::chrono::steady_clock::now();
        constexpr int kRuns = 40;
        for (int r = 0; r < kRuns; ++r) {
            auto plan = planner.plan(ship, dense, {}, cfg);
            assert(plan.survivedHorizon);
            ship.x += 8.f;
        }
        auto t1 = std::chrono::steady_clock::now();
        double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / kRuns;
        assert(avgMs < 8.0 && "Optimized spatial-sliced planner must run well under 8ms even on 300-obj CI VM!");
        std::cout << "[PASS] testDeadlocked69TransitionsAndPerf (300-obj avg=" << avgMs << " ms/replan)\n";
    }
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

void testMemoryBrainAndMechanicsV2() {
    // 1. Persistent Memory Fork Backpropagation + JSON Roundtrip:
    //    Upper corridor looks wider & closer inside the 1.0s lookahead, but has a hidden dead-end
    //    wall far ahead at x = 840. Without memory AI takes Upper; after recordDoomedPath + JSON
    //    roundtrip, AI immediately steers into Lower and clears x = 900!
    {
        std::vector<WorldObject> objs;
        int id = 2000;
        // Upper ceiling wall (y = 340..390) & lower floor wall (y = 90..110)
        // Divider wall (y = 200..230) from x = 180..900 -> Upper = [230..340] (110u), Lower = [110..200] (90u)
        for (float x = 180.f; x < 900.f; x += 30.f) {
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 340.f, x + 30.f, 390.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 200.f, x + 30.f, 230.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 90.f,  x + 30.f, 110.f } });
        }
        // Hidden dead-end wall closing Upper corridor well past 1.0s lookahead (~311u)!
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 840.f, 230.f, 870.f, 340.f } });

        SimState initShip{};
        initShip.x = 0.f;
        initShip.y = 245.f;
        initShip.mode = PlayerMode::Ship;
        initShip.playerSpeed = 0.9f;
        initShip.hasCeiling = true;
        initShip.floorY = kGroundFloorY;
        initShip.ceilingY = kGroundFloorY + 300.f;

        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.0f;
        cfg.beamWidth = 28;
        constexpr float dt = 1.f / 60.f;

        // Pass A: Without LevelMemory -> Ship enters the wider Upper dead-end corridor!
        {
            SimState st = initShip;
            LivePlanner planner;
            ActivatedSet act{};
            for (int step = 0; step < 55; ++step) {
                auto plan = planner.plan(st, objs, {}, cfg);
                PhysicsSim::step(st, plan.holdButton, dt, objs, act, 0.f);
                assert(st.alive);
            }
            assert(st.x > 250.f && st.y > 230.f && "Without memory, Ship should enter the wider Upper corridor!");
        }

        // Record backtracked Upper dead-end corridor & verified Lower safe route, then serialize/deserialize JSON!
        LevelMemory mem;
        std::vector<Vec2> doomedUpper = {
            { 40.f, 248.f }, { 100.f, 265.f }, { 160.f, 280.f },
            { 220.f, 285.f }, { 300.f, 285.f }, { 400.f, 285.f },
            { 500.f, 285.f }, { 600.f, 285.f }
        };
        mem.recordDoomedPath(doomedUpper, 30.f, 600.f, 285.f);
        std::vector<Vec2> safeLower = {
            { 140.f, 165.f }, { 220.f, 155.f }, { 320.f, 155.f }, { 450.f, 155.f }
        };
        mem.recordSafePath(safeLower);

        std::string json = mem.serializeJson();
        LevelMemory loaded;
        assert(loaded.deserializeJson(json) && "LevelMemory JSON roundtrip must succeed!");
        assert(loaded.dangerZoneCount() >= 4 && loaded.safeWaypointCount() >= 3);

        // Pass B: With persisted LevelMemory -> Ship immediately dives into Lower corridor and beats the fork!
        {
            SimState st = initShip;
            LivePlanner planner;
            ActivatedSet act{};
            MemorySlice slice;
            for (int step = 0; step < 185; ++step) {
                loaded.queryWindow(st.x - 100.f, st.x + 420.f, slice);
                auto plan = planner.plan(st, objs, {}, cfg, nullptr, &slice);
                PhysicsSim::step(st, plan.holdButton, dt, objs, act, 0.f);
                assert(st.alive && "With LevelMemory, Ship must avoid doomed Upper fork and survive!");
            }
            assert(st.x > 900.f && st.y < 200.f && "Ship must take memorized Lower corridor cleanly past x=900!");
        }
    }

    // 2. Fake / Trap Orb Learning & Self-Healing Exoneration:
    {
        std::vector<WorldObject> objs;
        objs.push_back(WorldObject{ 2050, ObjectKind::YellowOrb, { 135.f, kGroundFloorY + 27.f, 171.f, kGroundFloorY + 63.f } });
        // Elevated platform rewards clicking the orb when not marked as a trap.
        objs.push_back(WorldObject{ 2051, ObjectKind::Solid, { 230.f, kGroundFloorY + 60.f, 600.f, kGroundFloorY + 90.f } });

        SimState initSt{};
        initSt.x = 125.f;
        initSt.y = kGroundFloorY + 45.f;
        initSt.vy = 60.f;
        initSt.mode = PlayerMode::Cube;
        initSt.floorY = kGroundFloorY;
        initSt.onGround = false;
        initSt.holding = false;

        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.2f;
        cfg.beamWidth = 28;
        constexpr float dt = 1.f / 60.f;

        // Without trap memory: AI clicks Yellow Orb 2050 during the pass to ride the elevated platform!
        {
            SimState st = initSt;
            LivePlanner planner;
            ActivatedSet act{};
            for (int step = 0; step < 18; ++step) {
                auto plan = planner.plan(st, objs, {}, cfg);
                PhysicsSim::step(st, plan.holdButton, dt, objs, act, 0.f);
                assert(st.alive);
            }
            assert(act.contains(2050) && "Without trap memory, AI should click Yellow Orb to ride elevated platform!");
        }

        LevelMemory mem;
        mem.recordOrbLedToDeath(2050, 150.f, kGroundFloorY + 45.f);
        mem.recordOrbLedToDeath(2050, 150.f, kGroundFloorY + 45.f);
        MemorySlice slice;
        mem.queryWindow(0.f, 700.f, slice);
        assert(slice.trapOrbIds.empty() && "2 fails should not yet falsely flag a required orb as trap!");

        mem.recordOrbLedToDeath(2050, 150.f, kGroundFloorY + 45.f);
        mem.queryWindow(0.f, 700.f, slice);
        assert(slice.trapOrbIds.size() == 1 && slice.trapOrbIds[0] == 2050);

        // With trap memory: AI MUST deliberately skip fake Yellow Orb 2050 across the entire pass!
        {
            SimState st = initSt;
            LivePlanner planner;
            ActivatedSet act{};
            for (int step = 0; step < 18; ++step) {
                auto plan = planner.plan(st, objs, {}, cfg, nullptr, &slice);
                PhysicsSim::step(st, plan.holdButton, dt, objs, act, 0.f);
                assert(st.alive);
            }
            assert(!act.contains(2050) && "With trap orb memory, AI MUST skip the fake orb!");
        }

        mem.recordOrbSucceeded(2050);
        assert(mem.trapOrbCount() == 0 && "Surviving past an orb must exonerate it from trap memory!");
    }

    // 3. Deadlocked 88% & GD 2.2 Mechanics: One-Way Passable Platform, J-Block, F-Block, Force, Dual/Solo, Spider!
    {
        constexpr float dt = 1.f / 60.f;

        // 3a. One-way Passable platform: jump UP through underside, then land cleanly on top!
        WorldObject passPlat{ 2100, ObjectKind::Solid, { 110.f, kGroundFloorY + 42.f, 360.f, kGroundFloorY + 54.f } };
        passPlat.passable = true;
        std::vector<WorldObject> passObjs{ passPlat };
        SimState cube{};
        cube.x = 135.f;
        cube.y = kGroundFloorY + 15.f;
        cube.mode = PlayerMode::Cube;
        cube.floorY = kGroundFloorY;
        cube.onGround = true;
        ActivatedSet act{};
        bool landedOnPassable = false;
        for (int s = 0; s < 35; ++s) {
            PhysicsSim::step(cube, s == 0, dt, passObjs, act, 0.f);
            assert(cube.alive && "Cube jumping UP through a one-way Passable platform must survive!");
            if (cube.onGround && cube.y > kGroundFloorY + 60.f) {
                landedOnPassable = true;
            }
        }
        assert(landedOnPassable && "Cube must land cleanly on top of a one-way Passable platform!");

        // 3b. J-Block disables Cube auto-jump while holding!
        std::vector<WorldObject> jObjs{
            WorldObject{ 2101, ObjectKind::BlockJ, { 80.f, kGroundFloorY, 200.f, kGroundFloorY + 60.f } }
        };
        SimState jCube{};
        jCube.x = 110.f;
        jCube.y = kGroundFloorY + 18.f;
        jCube.vy = -240.f;
        jCube.mode = PlayerMode::Cube;
        jCube.floorY = kGroundFloorY;
        jCube.onGround = false;
        jCube.holding = true;
        ActivatedSet jAct{};
        PhysicsSim::step(jCube, true, dt, jObjs, jAct, 0.f); // touches floor + J-block
        PhysicsSim::step(jCube, true, dt, jObjs, jAct, 0.f); // continues holding
        assert(jCube.alive && jCube.noAutoJump && jCube.onGround && jCube.vy == 0.f
            && "J-Block must prevent Cube auto-jump while holding!");

        // 3c. F-Block survives ceiling headbonk & flips gravity!
        std::vector<WorldObject> fObjs{
            WorldObject{ 2102, ObjectKind::BlockF, { 80.f, kGroundFloorY, 200.f, kGroundFloorY + 90.f } },
            WorldObject{ 2103, ObjectKind::Solid,  { 80.f, kGroundFloorY + 60.f, 200.f, kGroundFloorY + 90.f } }
        };
        SimState fCube{};
        fCube.x = 110.f;
        fCube.y = kGroundFloorY + 42.f;
        fCube.vy = 360.f;
        fCube.mode = PlayerMode::Cube;
        fCube.floorY = kGroundFloorY;
        fCube.onGround = false;
        ActivatedSet fAct{};
        PhysicsSim::step(fCube, false, dt, fObjs, fAct, 0.f);
        assert(fCube.alive && fCube.upsideDown && "F-Block must let Cube flip gravity on ceiling impact!");

        // 3d. Force Block modifies vertical acceleration!
        std::vector<WorldObject> empty;
        ActivatedSet forceAct{};
        SimState baseSt{};
        baseSt.mode = PlayerMode::Cube;
        baseSt.y = 200.f;
        baseSt.onGround = false;
        SimState forcedSt = baseSt;
        forcedSt.forceAccelY = 1800.f;
        PhysicsSim::step(baseSt, false, dt, empty, forceAct, 0.f);
        PhysicsSim::step(forcedSt, false, dt, empty, forceAct, 0.f);
        assert(forcedSt.vy > baseSt.vy + 20.f && "Force Block vertical acceleration must accelerate player!");

        // 3e. Dual / Solo Portal metrics & Spider teleport onto Passable ceiling!
        std::vector<WorldObject> portalObjs{
            WorldObject{ 2104, ObjectKind::PortalDual, { 100.f, 90.f, 130.f, 240.f } },
            WorldObject{ 2105, ObjectKind::PortalSolo, { 160.f, 90.f, 190.f, 240.f } }
        };
        SimState pSt{};
        pSt.x = 110.f;
        pSt.y = 120.f;
        pSt.onGround = true;
        ActivatedSet pAct{};
        StepMetrics dm = PhysicsSim::step(pSt, false, dt, portalObjs, pAct, 0.f);
        assert(dm.enteredDualPortal && "PortalDual must signal enteredDualPortal!");
        pSt.x = 170.f;
        StepMetrics sm = PhysicsSim::step(pSt, false, dt, portalObjs, pAct, 0.f);
        assert(sm.exitedDualPortal && "PortalSolo must signal exitedDualPortal!");

        WorldObject spiderCeil{ 2106, ObjectKind::Solid, { 90.f, kGroundFloorY + 150.f, 240.f, kGroundFloorY + 162.f } };
        spiderCeil.passable = true;
        std::vector<WorldObject> spiderObjs{ spiderCeil };
        SimState spider{};
        spider.x = 140.f;
        spider.y = kGroundFloorY + 13.5f;
        spider.mode = PlayerMode::Spider;
        spider.floorY = kGroundFloorY;
        spider.ceilingY = kGroundFloorY + 300.f;
        spider.onGround = true;
        ActivatedSet spAct{};
        PhysicsSim::step(spider, true, dt, spiderObjs, spAct, 0.f);
        assert(spider.alive && spider.upsideDown && spider.onGround
            && std::abs(spider.y - (kGroundFloorY + 136.5f)) < 1.f
            && "Spider (exact GD 27x27 hitbox, half=13.5) must teleport and land cleanly on a Passable ceiling platform!");
    }

    // 4. Deadlocked 89%-95% 3x Speed UFO Gauntlet (rapid alternating high/low barriers with double-tap)!
    {
        std::vector<WorldObject> objs;
        int id = 2200;
        auto addGate = [&](float x, float gapLo, float gapHi) {
            if (gapLo > kGroundFloorY + 2.f) {
                objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 36.f, gapLo } });
            }
            if (gapHi < kGroundFloorY + 298.f) {
                objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, gapHi, x + 36.f, kGroundFloorY + 300.f } });
            }
        };
        addGate(220.f, 125.f, 230.f); // Low gate
        addGate(420.f, 235.f, 340.f); // High gate (requires rapid climb!)
        addGate(630.f, 125.f, 230.f); // Low gate (drop & catch!)
        addGate(820.f, 230.f, 335.f); // Second high gate!

        SimState ufo{};
        ufo.x = 0.f;
        ufo.y = 180.f;
        ufo.mode = PlayerMode::UFO;
        ufo.playerSpeed = 1.3f; // 3x Deadlocked UFO speed (468 u/s)!
        ufo.hasCeiling = true;
        ufo.floorY = kGroundFloorY;
        ufo.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 120; ++step) {
            auto plan = planner.plan(ufo, objs, {}, cfg);
            PhysicsSim::step(ufo, plan.holdButton, dt, objs, act, 0.f);
            assert(ufo.alive && "3x UFO AI must clear rapid alternating high/low barriers!");
        }
        assert(ufo.x > 880.f);
    }

    std::cout << "[PASS] testMemoryBrainAndMechanicsV2\n";
}

void testDeadlockedMiniWaveCubePortalAndSmartSolverV21() {
    // 1. Exact Wave-exit vy damping: Mini Wave (+936 u/s) entering PortalCube must damp to ~206 u/s!
    {
        WorldObject cp{ 3001, ObjectKind::PortalCube, { 100.f, 150.f, 128.f, 240.f } };
        std::vector<WorldObject> objs{ cp };
        SimState mw{};
        mw.x = 104.f;
        mw.y = 195.f;
        mw.mode = PlayerMode::Wave;
        mw.mini = true;
        mw.playerSpeed = 1.3f;
        mw.hasCeiling = true;
        mw.floorY = kGroundFloorY;
        mw.ceilingY = kGroundFloorY + 300.f;
        ActivatedSet act{};
        StepMetrics m = PhysicsSim::step(mw, true, 1.f / 120.f, objs, act, 0.f);
        assert(m.hitGamemodePortal && mw.mode == PlayerMode::Cube);
        assert(mw.vy > 150.f && mw.vy < 280.f
            && "Mini Wave exiting into Cube Portal must damp vy to ~206 u/s (never +936 u/s)!");
    }

    // 2. Deadlocked 19% First 3x Mini Wave -> Cube Portal (Anti-Frame-Perfect Portal-Skip Test!):
    //    Leaves a real 30u mini-wave gap ABOVE the Cube Portal where a 6u Mini Wave could squeeze
    //    past and skip becoming Cube; AI MUST cleanly enter the Cube Portal and become a Cube!
    {
        std::vector<WorldObject> objs;
        int id = 3010;
        // Mini-wave approach corridor (x = 90..240, y = 125..275)
        for (int i = 0; i < 5; ++i) {
            float x = 90.f + i * 30.f;
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, 125.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 275.f, x + 30.f, kGroundFloorY + 300.f } });
        }
        // Cube Portal + Regular Size + 1x Speed at x = 270..298, y = 160..245
        // Deliberate 30u Mini-Wave skip gap exists at y = 245..275 right above the portal!
        int const cubePortalId = id++;
        objs.push_back(WorldObject{ cubePortalId, ObjectKind::PortalCube, { 270.f, 160.f, 298.f, 245.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::PortalRegular,      { 270.f, 160.f, 298.f, 245.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::PortalSpeedNormal,  { 270.f, 160.f, 298.f, 245.f } });
        // Low ceiling above the transition (y = 275..390) + post-transition Cube spike at x = 490!
        objs.push_back(WorldObject{ id++, ObjectKind::Solid,  { 255.f, 275.f, 360.f, kGroundFloorY + 300.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { 490.f, kGroundFloorY + 6.f, 496.f, kGroundFloorY + 18.f } });

        SimState state{};
        state.x = 50.f;
        state.y = 235.f; // Starts high — right near the temptation of the top skip gap!
        state.mode = PlayerMode::Wave;
        state.mini = true;
        state.playerSpeed = 1.3f;
        state.hasCeiling = true;
        state.floorY = kGroundFloorY;
        state.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        for (int step = 0; step < 170; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            float dt = (plan.stepProgressUnits == 2)
                ? (1.f / 240.f)
                : ((plan.stepProgressUnits == 4) ? (1.f / 120.f) : (1.f / 60.f));
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Mini Wave -> Cube Portal transition must stay alive!");
            if (state.x > 620.f) break;
        }
        assert(act.contains(cubePortalId) && "Mini Wave AI MUST enter the Cube Portal, not frame-perfect skip it!");
        assert(state.mode == PlayerMode::Cube && !state.mini && "Player must become regular Cube after portal!");
        assert(state.x > 580.f);
    }

    // 3. Hybrid Live-AI Self-Correction BEFORE Solver Fallback + Smart Mode-Specific Solver Strategies:
    {
        PracticeSolver solver;
        BotConfig cfg{};
        cfg.mode = BotMode::Hybrid;
        cfg.checkpointIntervalSec = 0.5f;
        cfg.maxAttemptsPerCheckpoint = 16;

        solver.onCheckpointPlaced(300, 300.f, kGroundFloorY + 15.f, false);

        // Death #1 (far past CP): Live AI should stay in charge for self-correction retry #1!
        solver.onRespawnAtCheckpoint(300);
        solver.observeAppliedInput(420, true);
        solver.observeAppliedInput(444, false);
        assert(solver.onPlayerDeath(520, 520.f, kGroundFloorY + 15.f, PlayerMode::Cube, cfg) == SolverAction::None);
        assert(!solver.decideInput(400).has_value() && "Hybrid mode should let Live AI self-correct on retry #1!");

        // Death #2 at same obstacle: Live AI gets retry #2 armed with DeathZone weight 2 / trap orb!
        solver.onRespawnAtCheckpoint(300);
        solver.observeAppliedInput(420, true);
        solver.observeAppliedInput(444, false);
        assert(solver.onPlayerDeath(520, 520.f, kGroundFloorY + 15.f, PlayerMode::Cube, cfg) == SolverAction::None);
        assert(!solver.decideInput(400).has_value() && "Hybrid mode should let Live AI self-correct on retry #2!");

        // Death #3 at same obstacle: NOW Smart Solver engages with mode-specific strategy!
        solver.onRespawnAtCheckpoint(300);
        solver.observeAppliedInput(420, true);
        solver.observeAppliedInput(444, false);
        assert(solver.onPlayerDeath(520, 520.f, kGroundFloorY + 15.f, PlayerMode::UFO, cfg) == SolverAction::None);
        assert(solver.decideInput(400).has_value() && "Solver must engage after Live AI fails twice at same spot!");
        assert(std::string(solver.activeStrategyName()) == "UFO 240Hz");

        // Verify directional 240Hz gradient follow on Cube timing improvement!
        PracticeSolver gradSolver;
        BotConfig pureCfg{};
        pureCfg.mode = BotMode::PracticeSolver;
        pureCfg.maxAttemptsPerCheckpoint = 18;
        gradSolver.onCheckpointPlaced(300, 300.f, kGroundFloorY + 15.f, false);

        // Initial death with jump at [420..444] -> case 0 shifts -2 (1 exact 240Hz tick!) to [418..442]!
        gradSolver.onRespawnAtCheckpoint(300);
        gradSolver.observeAppliedInput(420, true);
        gradSolver.observeAppliedInput(444, false);
        gradSolver.onPlayerDeath(500, 500.f, kGroundFloorY + 15.f, PlayerMode::Cube, pureCfg);
        assert(gradSolver.decideInput(418).value_or(false) && !gradSolver.decideInput(416).value_or(true)
            && "Case 0 should shift jump earlier by exact 1 240Hz tick (-2) to 418!");

        // That earlier shift improved survival by +8 ticks (500 -> 508) ->
        // Solver must detect winning negative gradient and step further earlier ("FP 240Hz grad")!
        gradSolver.onRespawnAtCheckpoint(300);
        gradSolver.observeAppliedInput(418, true);
        gradSolver.observeAppliedInput(442, false);
        gradSolver.onPlayerDeath(508, 508.f, kGroundFloorY + 15.f, PlayerMode::Cube, pureCfg);
        assert(std::string(gradSolver.activeStrategyName()) == "FP 240Hz grad"
            && "Solver must follow winning 240Hz timing gradient instead of blindly flipping sign!");
        assert(gradSolver.decideInput(416).value_or(false)
            && "240Hz gradient follow should step by exact -2 to 416!");
    }

    std::cout << "[PASS] testDeadlockedMiniWaveCubePortalAndSmartSolverV21\n";
}

void testAntiPortalSkipAndRobotGauntletV22() {
    // 1. Open-Sky Portal-Skip Temptation Test:
    //    3x Mini Wave approaches PortalCube with 100% OPEN SKY above the portal (zero ceiling!)
    //    and 2 Cube spikes on the floor right after the portal. Even though flying over the portal
    //    in open sky has zero hazard exposure, AI MUST fly dead-center into PortalCube and clear
    //    the spikes as a regular Cube!
    {
        std::vector<WorldObject> objs;
        int id = 3400;
        int const cubePortalId = id++;
        objs.push_back(WorldObject{ cubePortalId, ObjectKind::PortalCube, { 240.f, 130.f, 268.f, 215.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::PortalRegular,      { 240.f, 130.f, 268.f, 215.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::PortalSpeedNormal,  { 240.f, 130.f, 268.f, 215.f } });
        // Floor spikes right after becoming Cube (makes entering the portal harder than flying over it!).
        objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { 420.f, kGroundFloorY + 6.f, 426.f, kGroundFloorY + 18.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { 540.f, kGroundFloorY + 6.f, 546.f, kGroundFloorY + 18.f } });

        SimState state{};
        state.x = 40.f;
        state.y = 250.f; // Starts ABOVE the portal in wide-open sky!
        state.mode = PlayerMode::Wave;
        state.mini = true;
        state.playerSpeed = 1.3f;
        state.hasCeiling = true;
        state.floorY = kGroundFloorY;
        state.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        for (int step = 0; step < 175; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            float dt = (plan.stepProgressUnits == 2)
                ? (1.f / 240.f)
                : ((plan.stepProgressUnits == 4) ? (1.f / 120.f) : (1.f / 60.f));
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Open-sky Mini Wave -> Cube Portal + spikes must stay alive!");
            if (state.x > 660.f) break;
        }
        assert(act.contains(cubePortalId) && "AI MUST dive into Cube Portal even with open sky above it!");
        assert(state.mode == PlayerMode::Cube && !state.mini && state.x > 620.f);
    }

    // 2. Deadlocked Robot Gauntlet: Boost Jump -> Release Mid-Air -> Click Yellow Orb -> 4-Block Platform!
    {
        std::vector<WorldObject> objs;
        int id = 3500;
        // 6-spike pit (x = 180..360) + Yellow Orb at (250..286, 175..211) -> 120u (4-block!) platform at x=375..560!
        for (int i = 0; i < 6; ++i) {
            float sx = 182.f + i * 30.f;
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { sx, kGroundFloorY + 6.f, sx + 6.f, kGroundFloorY + 18.f } });
        }
        int const orbId = 3550;
        objs.push_back(WorldObject{ orbId, ObjectKind::YellowOrb, { 248.f, kGroundFloorY + 80.f, 284.f, kGroundFloorY + 116.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 375.f, kGroundFloorY, 580.f, kGroundFloorY + 120.f } });

        SimState robot{};
        robot.x = 0.f;
        robot.y = kGroundFloorY + 15.f;
        robot.mode = PlayerMode::Robot;
        robot.floorY = kGroundFloorY;
        robot.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        bool landedOn4Block = false;
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 125; ++step) {
            auto plan = planner.plan(robot, objs, {}, cfg);
            PhysicsSim::step(robot, plan.holdButton, dt, objs, act, 0.f);
            assert(robot.alive && "Robot AI must boost, release mid-air, click Yellow Orb, and land on 4-block platform!");
            if (robot.onGround && robot.y >= kGroundFloorY + 130.f) {
                landedOn4Block = true;
            }
        }
        assert(act.contains(orbId) && "Robot must release mid-air to click Yellow Orb!");
        assert(landedOn4Block && "Robot must reach the 120u (4-block) platform via Yellow Orb!");
    }

    // 3. Fast Rising Moving Platform Landing (Deadlocked Robot moving platforms!):
    {
        WorldObject plat{ 3600, ObjectKind::Solid, { 80.f, 140.f, 360.f, 170.f } };
        plat.vy = 240.f; // Rising at +240 u/s!
        std::vector<WorldObject> objs{ plat };

        SimState robot{};
        robot.x = 120.f;
        robot.y = 185.f;
        robot.mode = PlayerMode::Robot;
        robot.floorY = kGroundFloorY;
        robot.onGround = true;

        ActivatedSet act{};
        constexpr float dt = 1.f / 30.f; // Large step (33ms -> +8u rise/step) stress test!
        for (int s = 0; s < 10; ++s) {
            objs[0].hitbox.minY += objs[0].vy * dt;
            objs[0].hitbox.maxY += objs[0].vy * dt;
            PhysicsSim::step(robot, false, dt, objs, act, 0.f);
            assert(robot.alive && robot.onGround && "Robot riding fast rising moving platform must never side-crush!");
        }
        assert(robot.y > 250.f);
    }

    // 4. LevelMemory v2 Self-Healing, Trap-Orb Skip-Death Exoneration, and Legacy v1 Rejection:
    {
        LevelMemory mem;
        std::vector<Vec2> doomed = { { 180.f, 200.f }, { 260.f, 200.f }, { 340.f, 200.f } };
        mem.recordDoomedPath(doomed, 100.f, 360.f, 200.f);
        assert(mem.dangerZoneCount() >= 3);

        // Conquering cleanly >= 180u past the zone auto-heals the stale backtrack danger zones!
        std::vector<Vec2> conquered = {
            { 120.f, 200.f }, { 200.f, 200.f }, { 280.f, 200.f },
            { 360.f, 200.f }, { 480.f, 200.f }, { 620.f, 200.f }
        };
        mem.recordSafePath(conquered);
        assert(mem.dangerZoneCount() == 0 && "Conquered safe path must auto-heal false backtrack danger zones!");

        // Suspected trap orb auto-exonerates when skipping it kills the player nearby!
        mem.recordOrbLedToDeath(5262, 400.f, 150.f);
        mem.recordOrbLedToDeath(5262, 400.f, 150.f);
        mem.recordOrbLedToDeath(5262, 400.f, 150.f);
        assert(mem.trapOrbCount() == 1);
        mem.exonerateTrapOrbsNear(480.f, 120.f);
        assert(mem.trapOrbCount() == 0 && "Dying right past a skipped trap orb must auto-exonerate it!");

        // Legacy poisoned v1/v2 memory files must be rejected cleanly on load!
        LevelMemory legacyCheck;
        assert(!legacyCheck.deserializeJson("{\"format\":\"gd-autopilot-mem-v1\",\"danger\":[[6336,331,48,11,1]]}"));
        assert(!legacyCheck.deserializeJson("{\"format\":\"gd-autopilot-mem-v2\",\"danger\":[[1211,150,42,4,1]]}"));
    }

    std::cout << "[PASS] testAntiPortalSkipAndRobotGauntletV22\n";
}

void testDeadlocked3OrbChainAnd95LowerRouteV23() {
    // 1. Exact Deadlocked 3% Mini-Cube Orb Chain (starting from the exact edge checkpoint X=1211.3):
    //    Short platform 1140..1240 -> YellowOrb (1291, 183) -> SKIP FAKE BlueOrb (1321, 259) ->
    //    REAL BlueOrb (1395, 225) -> upside-down ceiling platform 1403..1473 ->
    //    REAL BlueOrb (1569, 317) -> landing platform 1559..1630!
    //    Previously failed 100% of the time because PhysicsSim expanded orb hitboxes by +4u!
    {
        std::vector<WorldObject> objs;
        objs.push_back(WorldObject{ 4001, ObjectKind::Solid,     { 1140.f, 120.f, 1240.f, 141.f } });
        objs.push_back(WorldObject{ 4002, ObjectKind::Hazard,    { 1245.f, 90.f,  1350.f, 114.f } });
        int const yellowOrbId = 4101;
        int const fakeBlueId  = 4102;
        int const realBlue1Id = 4103;
        int const realBlue2Id = 4104;
        objs.push_back(WorldObject{ yellowOrbId, ObjectKind::YellowOrb, { 1291.f - 18.f, 183.f - 18.f, 1291.f + 18.f, 183.f + 18.f } });
        objs.push_back(WorldObject{ fakeBlueId,  ObjectKind::BlueOrb,   { 1321.f - 18.f, 259.f - 18.f, 1321.f + 18.f, 259.f + 18.f } });
        objs.push_back(WorldObject{ realBlue1Id, ObjectKind::BlueOrb,   { 1395.f - 18.f, 225.f - 18.f, 1395.f + 18.f, 225.f + 18.f } });
        objs.push_back(WorldObject{ realBlue2Id, ObjectKind::BlueOrb,   { 1569.f - 18.f, 317.f - 18.f, 1569.f + 18.f, 317.f + 18.f } });

        WorldObject ceilSaw1{ 4201, ObjectKind::Hazard, { 1294.8f - 18.f, 335.8f - 18.f, 1294.8f + 18.f, 335.8f + 18.f } };
        ceilSaw1.isCircle = true;
        objs.push_back(ceilSaw1);
        objs.push_back(WorldObject{ 4202, ObjectKind::Solid, { 1306.f, 316.f, 1358.f, 415.f } });
        WorldObject ceilSaw2{ 4203, ObjectKind::Hazard, { 1369.f - 18.f, 353.4f - 18.f, 1369.f + 18.f, 353.4f + 18.f } };
        ceilSaw2.isCircle = true;
        objs.push_back(ceilSaw2);

        objs.push_back(WorldObject{ 4204, ObjectKind::Solid,  { 1350.f, 90.f,  1380.f, 120.f } });
        objs.push_back(WorldObject{ 4205, ObjectKind::Hazard, { 1358.f, 120.f, 1372.f, 148.f } });
        objs.push_back(WorldObject{ 4206, ObjectKind::Solid,  { 1380.f, 120.f, 1440.f, 150.f } });
        objs.push_back(WorldObject{ 4207, ObjectKind::Hazard, { 1388.f, 150.f, 1432.f, 178.f } });
        objs.push_back(WorldObject{ 4208, ObjectKind::Solid,  { 1440.f, 90.f,  1470.f, 120.f } });
        objs.push_back(WorldObject{ 4209, ObjectKind::Solid,  { 1403.f, 350.f, 1473.f, 366.f } });
        objs.push_back(WorldObject{ 4210, ObjectKind::Solid,  { 1465.f, 448.f, 1476.f, 540.f } });
        WorldObject highSaw{ 4211, ObjectKind::Hazard, { 1517.f - 26.f, 407.f - 26.f, 1517.f + 26.f, 407.f + 26.f } };
        highSaw.isCircle = true;
        objs.push_back(highSaw);
        objs.push_back(WorldObject{ 4212, ObjectKind::Solid,  { 1538.f, 378.f, 1636.f, 410.f } });
        WorldObject roofSaw{ 4213, ObjectKind::Hazard, { 1597.7f - 18.f, 403.5f - 18.f, 1597.7f + 18.f, 403.5f + 18.f } };
        roofSaw.isCircle = true;
        objs.push_back(roofSaw);
        objs.push_back(WorldObject{ 4214, ObjectKind::Hazard, { 1614.f, 345.f, 1628.f, 375.f } });
        objs.push_back(WorldObject{ 4215, ObjectKind::Solid,  { 1500.f, 180.f, 1560.f, 240.f } });
        objs.push_back(WorldObject{ 4216, ObjectKind::Hazard, { 1475.f, 185.f, 1555.f, 265.f } });
        objs.push_back(WorldObject{ 4217, ObjectKind::Solid,  { 1559.f, 225.f, 1630.f, 246.f } });
        objs.push_back(WorldObject{ 4218, ObjectKind::Hazard, { 1630.f, 90.f,  1750.f, 175.f } });

        SimState state{};
        state.x = 1211.3f;
        state.y = 150.0f;
        state.mode = PlayerMode::Cube;
        state.mini = true;
        state.floorY = kGroundFloorY;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 90; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Deadlocked 3% Mini-Cube orb chain must survive without missing YellowOrb!");
            if (state.x >= 1625.f) break;
        }
        assert(act.contains(yellowOrbId) && "Must click YellowOrb (1291, 183)!");
        assert(!act.contains(fakeBlueId) && "Must SKIP fake BlueOrb (1321, 259)!");
        assert(act.contains(realBlue1Id) && "Must click real BlueOrb (1395, 225)!");
        assert(act.contains(realBlue2Id) && "Must click final BlueOrb (1569, 317)!");
        assert(state.x >= 1620.f);
    }

    // 2. PracticeSolver Orb-Tap Insertion (Phase A):
    //    Verify Solver inserts a second crisp orb-tap click (with a real release gap!) after a jump
    //    instead of only shifting a single hold interval until backtracking!
    {
        PracticeSolver solver;
        BotConfig cfg{};
        cfg.mode = BotMode::PracticeSolver;
        cfg.maxAttemptsPerCheckpoint = 18;
        solver.onCheckpointPlaced(300, 1211.f, 150.f, false);

        // Attempt 0: jumped at [320..368] (missed orb), died at tick 530.
        solver.onRespawnAtCheckpoint(300);
        solver.observeAppliedInput(320, true);
        solver.observeAppliedInput(368, false);
        solver.onPlayerDeath(530, 1365.f, 142.f, PlayerMode::Cube, cfg);

        // Advance through sk=0, sk=1 to sk=2 ("Orb tap")!
        for (int a = 0; a < 2; ++a) {
            solver.onRespawnAtCheckpoint(300);
            solver.observeAppliedInput(320, true);
            solver.observeAppliedInput(368, false);
            solver.onPlayerDeath(530, 1365.f, 142.f, PlayerMode::Cube, cfg);
        }
        assert(std::string(solver.activeStrategyName()) == "Orb tap");
        // Verify the trial contains a jump click, a release gap (false), AND a 2nd orb click (true)!
        bool sawJump = false, sawGapAfterJump = false, sawOrbClick = false;
        for (int t = 300; t <= 530; t += 2) {
            auto h = solver.decideInput(t);
            if (!h.has_value()) break;
            if (*h && !sawJump) sawJump = true;
            else if (!*h && sawJump && !sawGapAfterJump) sawGapAfterJump = true;
            else if (*h && sawGapAfterJump) { sawOrbClick = true; break; }
        }
        assert(sawJump && sawGapAfterJump && sawOrbClick
            && "PracticeSolver Phase A MUST insert a released 2nd orb-tap click after the jump!");
    }

    // 3. Exact Deadlocked 95% Upper-Roof Trap vs Lower-Tunnel Sawblade Route (X = 33495..34365):
    //    Previously, 32 upper-roof clones on the thin 2u ceiling slab (wy=300.8) monopolized the
    //    entire Cube beam and evicted the lower tunnel, causing the bot to go UP into the sawblades!
    //    With unified corridor-stratified pruning, AI MUST take the lower tunnel cleanly to 34360!
    {
        std::vector<WorldObject> objs;
        int id = 4500;
        auto addSlab468 = [&](float x, float wy, int rot = 0) {
            constexpr float h = 2.0f;
            if (rot == -90) {
                objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x - 1.f, wy - 15.f, x + 1.f, wy + 15.f } });
            } else if (rot == -180) {
                float bot = wy - 0.8f;
                objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x - 15.f, bot, x + 15.f, bot + h } });
            } else {
                float top = wy + 0.8f;
                objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x - 15.f, top - h, x + 15.f, top } });
            }
        };
        auto addSaw = [&](float x, float wy, float r) {
            WorldObject s{ id++, ObjectKind::Hazard, { x - r, wy - r, x + r, wy + r } };
            s.isCircle = true;
            objs.push_back(s);
        };

        addSlab468(33495.f, 179.2f);
        addSlab468(33525.f, 179.2f);
        addSlab468(33645.f, 209.2f);
        addSlab468(33765.f, 239.2f);
        addSlab468(33795.f, 239.2f);
        addSlab468(33870.8f, 105.f, -90);
        addSlab468(33870.8f, 135.f, -90);
        addSlab468(33870.8f, 165.f, -90);
        for (float x = 33885.f; x <= 34035.f; x += 30.f) {
            addSlab468(x, 179.2f, 0);
            addSlab468(x, 300.8f, -180); // Upper trap roof!
        }
        addSlab468(34155.f, 209.2f, 0);
        for (float x = 34185.f; x <= 34245.f; x += 30.f) {
            addSlab468(x, 284.8f, -180);
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x - 3.f, 272.f, x + 3.f, 284.f } });
        }
        addSlab468(34245.f, 179.2f, 0);
        addSlab468(34335.f, 239.2f, 0);
        addSlab468(34365.f, 239.2f, 0);

        float const floorSpikes[] = {
            33465.f, 33551.5f, 33583.5f, 33616.5f, 33671.5f, 33703.5f, 33736.5f, 33823.5f, 33856.5f,
            34063.5f, 34093.5f, 34126.5f, 34183.5f, 34213.5f, 34273.5f, 34303.5f, 34393.5f
        };
        for (float sx : floorSpikes) {
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { sx - 15.f, 90.f, sx + 15.f, 103.f } });
        }
        addSaw(33585.0f, 142.8f, 33.0f);
        addSaw(33705.0f, 163.0f, 19.0f);
        addSaw(33961.2f, 177.0f, 33.0f); // Sawblade inside lower tunnel!
        addSaw(34105.2f, 375.0f, 33.0f); // Killer upper-roof sawblade #1!
        addSaw(34131.2f, 305.0f, 19.0f); // Killer upper-roof sawblade #2!
        addSaw(34321.2f, 361.4f, 33.0f);

        SimState state{};
        state.x = 33495.f;
        state.y = 195.f;
        state.mode = PlayerMode::Cube;
        state.floorY = kGroundFloorY;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        float maxTunnelY = 0.f;
        for (int step = 0; step < 180; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Deadlocked 95% Cube AI MUST take the lower tunnel and survive!");
            if (state.x >= 33880.f && state.x <= 34050.f) {
                maxTunnelY = std::max(maxTunnelY, state.y);
            }
            if (state.x >= 34360.f) break;
        }
        assert(maxTunnelY > 0.f && maxTunnelY < 280.f
            && "Deadlocked 95% AI must stay in the LOWER tunnel and never jump onto the wy=300.8 trap roof!");
        assert(state.x >= 34355.f);
    }

    std::cout << "[PASS] testDeadlocked3OrbChainAnd95LowerRouteV23\n";
}

void testToE277AndCustomLevelMechanicsV24() {
    // 1. Exact Theory of Everything 2 (77%) Upside-Down 0.5x Mini-Cube BlueOrb Sky-Escape Test:
    //    At 0.5x speed, skipping BlueOrb (22185, 345) sends the upside-down Mini Cube floating into
    //    open sky for >3.1s (well past the 1.55s lookahead!) before dying at Y=2794.8.
    //    With Sky-Escape Doom Detection, AI MUST click BlueOrb (22185, 345), land on 22229..22289,
    //    hit YellowPad (22289, 182), and clear sawblade (22356.6, 175.2)!
    {
        std::vector<WorldObject> objs;
        int id = 5000;
        // Platform 22035 with Blue GravityPad (22035, 213)
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 22015.f, 180.f, 22050.f, 210.f } });
        WorldObject gPad{ 5101, ObjectKind::GravityPad, { 22020.f, 210.f, 22050.f, 218.f } };
        gPad.facingDown = false;
        objs.push_back(gPad);
        // Upside-down ceiling blocks 22065 (y=300..330) & 22125 (y=330..360)
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 22050.f, 300.f, 22080.f, 330.f } });
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 22110.f, 330.f, 22140.f, 360.f } });
        // Required BlueOrb #4 at (22185, 345) -> flips back to normal gravity!
        int const blueOrbId = 5102;
        objs.push_back(WorldObject{ blueOrbId, ObjectKind::BlueOrb, { 22185.f - 18.f, 345.f - 18.f, 22185.f + 18.f, 345.f + 18.f } });
        // Landing platform 22215..22304 (top 180) + YellowPad (22289, 182)
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 22215.f, 90.f, 22304.f, 180.f } });
        int const yellowPadId = 5103;
        objs.push_back(WorldObject{ yellowPadId, ObjectKind::YellowPad, { 22274.f, 180.f, 22304.f, 188.f } });
        // Sawblade (22356.6, 175.2, r=19) + floor hazards below
        WorldObject saw{ id++, ObjectKind::Hazard, { 22356.6f - 19.f, 175.2f - 19.f, 22356.6f + 19.f, 175.2f + 19.f } };
        saw.isCircle = true;
        objs.push_back(saw);
        objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { 22310.f, 90.f, 22430.f, 110.f } });
        // Safe continuation floor past the saw
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 22435.f, 90.f, 22700.f, 180.f } });

        SimState state{};
        state.x = 22020.f;
        state.y = 219.f;
        state.mode = PlayerMode::Cube;
        state.mini = true;
        state.playerSpeed = 0.7f; // 0.5x slow speed (251.16 u/s)!
        state.floorY = kGroundFloorY;
        state.ceilingY = 2795.f;  // Exact ToE2 sky-kill height!
        state.hasCeiling = false;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        float maxY = 0.f;
        for (int step = 0; step < 125; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "ToE2 77% Mini Cube must click BlueOrb and clear sawblade!");
            maxY = std::max(maxY, state.y);
            if (state.x >= 22470.f) break;
        }
        assert(act.contains(blueOrbId) && "ToE2 77% AI MUST click BlueOrb (22185, 345) instead of floating into sky!");
        assert(act.contains(yellowPadId) && "ToE2 77% AI should land on YellowPad (22289, 182)!");
        assert(!state.upsideDown && maxY < 480.f && state.x >= 22460.f);
    }

    // 2. Custom Level 45-Degree Rotated OBB Laser Beam Corridor (exact 4-axis SAT!):
    //    Two parallel 160x10 tilted laser beams separated by 80u perp (their outer AABBs completely
    //    overlap in X and Y, so an AABB-only AI sees an impossible wall!).
    {
        auto makeBeam45 = [](int uid, float cx, float cy) {
            WorldObject b{};
            b.uniqueId = uid;
            b.kind = ObjectKind::Hazard;
            b.isOBB = true;
            b.obbHalfW = 80.f;
            b.obbHalfH = 5.f;
            b.obbCos = 0.70710678f;
            b.obbSin = 0.70710678f;
            float ext = b.obbHalfW * b.obbCos + b.obbHalfH * b.obbSin;
            b.hitbox = { cx - ext, cy - ext, cx + ext, cy + ext };
            return b;
        };

        std::vector<WorldObject> objs;
        objs.push_back(makeBeam45(5201, 220.f, 165.f)); // Lower diagonal laser
        objs.push_back(makeBeam45(5202, 220.f, 295.f)); // Upper diagonal laser (130u vertical = 92u perp!)

        // Verify exact SAT passes through the center between the overlapping AABBs
        SimState ship{};
        ship.x = 60.f;
        ship.y = 140.f;
        ship.mode = PlayerMode::Ship;
        ship.hasCeiling = true;
        ship.floorY = kGroundFloorY;
        ship.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.4f;
        cfg.beamWidth = 28;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 65; ++step) {
            auto plan = planner.plan(ship, objs, {}, cfg);
            PhysicsSim::step(ship, plan.holdButton, dt, objs, act, 0.f);
            assert(ship.alive && "Ship AI must thread 45-deg OBB laser beam corridor using exact SAT!");
        }
        assert(ship.x > 360.f);
    }

    // 3. Custom 2.2 Mechanics: TimeWarp + Gravity Trigger + Free-Mode Ship + Slope Launch + Asymmetric Dual!
    {
        constexpr float dt = 1.f / 60.f;

        // 3a. TimeWarp (0.5x) & Gravity Trigger (0.5x) inside lookahead:
        WorldObject tw{ 5301, ObjectKind::TriggerTimeWarp, { 100.f, 0.f, 130.f, 1000.f } };
        tw.triggerValue = 0.5f;
        WorldObject gr{ 5302, ObjectKind::TriggerGravity, { 100.f, 0.f, 130.f, 1000.f } };
        gr.triggerValue = 0.5f;
        std::vector<WorldObject> trigObjs{ tw, gr };
        SimState st{};
        st.x = 105.f;
        st.y = 150.f;
        st.onGround = false;
        ActivatedSet act{};
        PhysicsSim::step(st, false, dt, trigObjs, act, 0.f);
        assert(std::abs(st.timeWarp - 0.5f) < 0.01f && "TriggerTimeWarp must update SimState::timeWarp!");
        assert(std::abs(st.gravityMod - 0.5f) < 0.01f && "TriggerGravity must update SimState::gravityMod!");
        assert(PhysicsSim::horizontalSpeed(st) < 170.f && "0.5x TimeWarp must halve horizontal speed!");

        // 3b. 2.2 Free-Mode Ship portal keeps hasCeiling == false!
        WorldObject shipPortal{ 5303, ObjectKind::PortalShip, { 100.f, 150.f, 130.f, 240.f } };
        std::vector<WorldObject> fmObjs{ shipPortal };
        SimState fm{};
        fm.x = 105.f;
        fm.y = 195.f;
        fm.freeMode = true;
        fm.hasCeiling = false;
        fm.ceilingY = 1200.f;
        ActivatedSet fmAct{};
        PhysicsSim::step(fm, true, dt, fmObjs, fmAct, 0.f);
        assert(fm.mode == PlayerMode::Ship && !fm.hasCeiling
            && "2.2 Free-Mode Ship portal must NOT invent fake 300u ceiling/floor bounds!");

        // 3c. Uphill 45-degree Slope Launch boosts Cube upward off ramp!
        std::vector<WorldObject> rampObjs;
        for (int i = 0; i < 3; ++i) {
            WorldObject sl{ 5310 + i, ObjectKind::Slope, { 100.f + i * 30.f, 90.f + i * 30.f, 130.f + i * 30.f, 120.f + i * 30.f } };
            sl.slopeDirection = 0; // Floor /
            rampObjs.push_back(sl);
        }
        SimState rampCube{};
        rampCube.x = 102.f;
        rampCube.y = 115.f;
        rampCube.mode = PlayerMode::Cube;
        rampCube.onGround = true;
        ActivatedSet rampAct{};
        float peakY = 0.f;
        for (int s = 0; s < 35; ++s) {
            PhysicsSim::step(rampCube, false, dt, rampObjs, rampAct, 0.f);
            assert(rampCube.alive);
            peakY = std::max(peakY, rampCube.y);
        }
        assert(peakY > 215.f && "Leaving an ascending 45-deg slope without jumping must launch Cube upward!");

        // 3d. Asymmetric Custom Dual (Cube P1 on floor + Ship P2 in upper tunnel!):
        std::vector<WorldObject> dualObjs;
        int did = 5400;
        // Ground spikes for Cube P1 at x=250 and x=430
        dualObjs.push_back(WorldObject{ did++, ObjectKind::Hazard, { 252.f, kGroundFloorY + 6.f, 258.f, kGroundFloorY + 18.f } });
        dualObjs.push_back(WorldObject{ did++, ObjectKind::Hazard, { 432.f, kGroundFloorY + 6.f, 438.f, kGroundFloorY + 18.f } });
        // Upper ceiling barrier for Ship P2 (must stay in y=240..365 while P1 jumps!)
        for (float x = 180.f; x < 540.f; x += 30.f) {
            dualObjs.push_back(WorldObject{ did++, ObjectKind::Solid, { x, 375.f, x + 30.f, 410.f } });
        }
        SimState p1{};
        p1.x = 60.f;
        p1.y = kGroundFloorY + 15.f;
        p1.mode = PlayerMode::Cube;
        p1.floorY = kGroundFloorY;
        p1.onGround = true;

        SimState p2{};
        p2.x = 60.f;
        p2.y = 290.f;
        p2.mode = PlayerMode::Ship;
        p2.hasCeiling = true;
        p2.floorY = kGroundFloorY;
        p2.ceilingY = kGroundFloorY + 320.f;

        LivePlanner dualPlanner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.4f;
        cfg.beamWidth = 32;
        ActivatedSet da1{}, da2{};
        for (int step = 0; step < 95; ++step) {
            auto plan = dualPlanner.plan(p1, dualObjs, {}, cfg, &p2);
            PhysicsSim::step(p1, plan.holdButton, dt, dualObjs, da1, 0.f);
            PhysicsSim::step(p2, plan.holdButton, dt, dualObjs, da2, 0.f);
            assert(p1.alive && p2.alive && "Asymmetric Cube+Ship Dual AI must keep BOTH players alive!");
        }
        assert(p1.x > 520.f);
    }

    std::cout << "[PASS] testToE277AndCustomLevelMechanicsV24\n";
}

void testFramePerfect240HzAndFallVisionV25() {
    // 1. True 240 FPS Single-Tick Frame-Perfect Extended Quad-Spike Cube Jump (exact 240Hz dt = 1/240s!):
    //    Under exact GD 2.2091 symplectic-Euler physics, spike span [240.0..323.5] has LITERALLY ONLY
    //    1 VALID SINGLE-JUMP 240Hz TICK (tick 166 at x=215.51, 4.167ms window, 0.34u clearance!),
    //    completely impossible on a 60Hz/120Hz grid or with 0.5u safety padding!
    //    Adaptive 240Hz Zero-Padding Precision Pass MUST engage and clear it cleanly on Attempt 1!
    {
        std::vector<WorldObject> objs;
        objs.push_back(WorldObject{ 6001, ObjectKind::Hazard, { 240.f, kGroundFloorY + 6.f, 323.5f, kGroundFloorY + 18.f } });

        SimState state{};
        state.x = 0.f;
        state.y = kGroundFloorY + 15.f;
        state.mode = PlayerMode::Cube;
        state.playerSpeed = 0.9f;
        state.floorY = kGroundFloorY;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.4f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt240 = 1.f / 240.f;
        bool usedPrecision240 = false;
        for (int tick = 0; tick < 320; ++tick) {
            auto plan = planner.plan(state, objs, {}, cfg);
            if (plan.precision240Hz && plan.stepProgressUnits == 2) {
                usedPrecision240 = true;
            }
            PhysicsSim::step(state, plan.holdButton, dt240, objs, act, 0.f);
            assert(state.alive && "Cube AI MUST clear true 200/240 FPS frame-perfect extended spike!");
            if (state.x > 380.f) break;
        }
        assert(usedPrecision240 && "200/240 FPS frame-perfect must trigger 240Hz Precision Pass!");
        assert(state.x > 380.f);
    }

    // 2. True 240 FPS Robot Micro-Hop (Nullscapes-style, exact 240Hz dt = 1/240s!):
    //    Low floor half-spike [240..246, y=94..101] under an overhead ceiling spike [210..290, y=140.8..165].
    //    ANY 60Hz Robot jump (>= 4 ticks = 16.7ms) reaches top >= 141.8u and DIES to the ceiling!
    //    ONLY a 1..3 tick (4.2ms..12.5ms) 240 FPS Robot micro-hop survives!
    {
        std::vector<WorldObject> objs;
        objs.push_back(WorldObject{ 6101, ObjectKind::Hazard, { 240.f, kGroundFloorY + 4.f, 246.f, kGroundFloorY + 11.f } });
        objs.push_back(WorldObject{ 6102, ObjectKind::Hazard, { 210.f, 140.8f, 290.f, 165.f } });

        SimState state{};
        state.x = 60.f;
        state.y = kGroundFloorY + 15.f;
        state.mode = PlayerMode::Robot;
        state.playerSpeed = 0.9f;
        state.floorY = kGroundFloorY;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.3f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt240 = 1.f / 240.f;
        bool usedPrecision240 = false;
        for (int tick = 0; tick < 260; ++tick) {
            auto plan = planner.plan(state, objs, {}, cfg);
            if (plan.precision240Hz && plan.stepProgressUnits == 2) {
                usedPrecision240 = true;
            }
            PhysicsSim::step(state, plan.holdButton, dt240, objs, act, 0.f);
            assert(state.alive && "Robot AI MUST perform a 1-3 tick 240 FPS micro-hop under low ceiling!");
            if (state.x > 330.f) break;
        }
        assert(usedPrecision240 && "240 FPS Robot micro-hop must trigger 240Hz Precision Pass!");
        assert(state.x > 330.f);
    }

    // 3. True 240 FPS PracticeSolver Single-Tick (±2) & Binary-Bisection Convergence:
    //    Synthetic exact-240Hz gate where ONLY jump startTick == 324 (±0 ticks!) survives past 530;
    //    previous attempt started at 320 (off by +4 ticks). Old ±6 sweep skipped right over 324!
    //    Verify new PracticeSolver hits exact 324 within <= 6 attempts!
    {
        PracticeSolver solver;
        BotConfig cfg{};
        cfg.mode = BotMode::PracticeSolver;
        cfg.maxAttemptsPerCheckpoint = 18;
        solver.onCheckpointPlaced(300, 100.f, 105.f, false);

        // Initial baseline attempt: jumped at [320..336], died at 500.
        solver.onRespawnAtCheckpoint(300);
        solver.observeAppliedInput(320, true);
        solver.observeAppliedInput(336, false);
        solver.onPlayerDeath(500, 220.f, 105.f, PlayerMode::Cube, cfg);

        bool nailedExact240HzFrame = false;
        for (int attempt = 0; attempt < 8; ++attempt) {
            solver.onRespawnAtCheckpoint(300);
            int firstPress = -1;
            int releaseTick = -1;
            for (int t = 300; t <= 560; t += 2) {
                auto h = solver.decideInput(t);
                bool down = h.has_value() ? *h : false;
                solver.observeAppliedInput(t, down);
                if (down && firstPress < 0) firstPress = t;
                if (!down && firstPress >= 0 && releaseTick < 0) releaseTick = t;
            }
            if (firstPress == 324) {
                nailedExact240HzFrame = true;
                break;
            }
            // Distance-shaped survival feedback (closer to 324 survives slightly longer, +4 ticks at 322)
            int dist = std::abs(firstPress - 324);
            int deathTick = (firstPress < 0) ? 460 : std::max(460, 512 - dist * 4);
            solver.onPlayerDeath(deathTick, 220.f + (deathTick - 460) * 0.6f, 105.f, PlayerMode::Cube, cfg);
        }
        assert(nailedExact240HzFrame
            && "PracticeSolver MUST converge onto exact single 240Hz frame (+4 ticks) via ±2 micro-sweep/gradient!");
    }

    // 4a. ToE2 50% Style 2x1 Ascending Slope Gap Over Floor Spikes:
    //     Two 2x1 slopes (60x30) separated by a 60u gap above a bed of floor spikes (Y=90..108).
    //     Verify PhysicsSim no longer falsely snaps up through Slope 2 from underneath, and AI
    //     jumps cleanly from Slope 1 onto Slope 2 instead of falling into floor spikes!
    {
        std::vector<WorldObject> objs;
        int id = 6200;
        // Entry flat platform (x=0..120, top=240)
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 0.f, 210.f, 120.f, 240.f } });
        // Slope 1: 2x1 ascending [120..180] x [240..270]
        WorldObject sl1{ id++, ObjectKind::Slope, { 120.f, 240.f, 180.f, 270.f } };
        sl1.slopeDirection = 0; // Floor /
        objs.push_back(sl1);
        // 60u GAP [180..240] over floor spikes!
        // Slope 2: 2x1 ascending [240..300] x [270..300] + exit platform [300..520, top=300]
        WorldObject sl2{ id++, ObjectKind::Slope, { 240.f, 270.f, 300.f, 300.f } };
        sl2.slopeDirection = 0;
        objs.push_back(sl2);
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 300.f, 270.f, 520.f, 300.f } });
        // Floor spikes covering the entire pit below (x=150..500, y=90..108)
        for (float sx = 150.f; sx < 500.f; sx += 30.f) {
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { sx + 4.f, kGroundFloorY, sx + 26.f, kGroundFloorY + 18.f } });
        }

        SimState state{};
        state.x = 30.f;
        state.y = 255.f;
        state.mode = PlayerMode::Cube;
        state.playerSpeed = 0.9f;
        state.floorY = kGroundFloorY;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 95; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "Cube AI MUST jump across 2x1 slope gap onto Slope 2 instead of falling into spikes!");
            if (state.x > 460.f) break;
        }
        assert(state.x > 460.f && state.y > 280.f
            && "Cube AI must stay on upper slope/platform route and NOT fall into pit!");
    }

    // 4b. High-Altitude Pit-Fall Ballistic Vision (Y = 1350 platform above Y = 90 floor spikes!):
    //     Falling off the Y=1350 platform takes 1.67s to hit the Y=90 floor spikes — PAST the 1.55s
    //     lookahead horizon! Without downward fall vision + ballistic fall probe, falling into empty air
    //     looks alive with zero jump penalty and beats jumping! With v2.5.0 Fall Vision, AI MUST see
    //     the pit below and jump cleanly onto the next Y=1350 platform!
    {
        std::vector<WorldObject> objs;
        int id = 6300;
        // High platform 1: [0..210, top=1350]
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 0.f, 1320.f, 210.f, 1350.f } });
        // 90u jumpable gap [210..300] -> High platform 2: [300..700, top=1350]
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 300.f, 1320.f, 700.f, 1350.f } });
        // Bed of lethal floor spikes way down at Y=90..115 (1240u below -> 1.67s free-fall!)
        for (float sx = 180.f; sx < 900.f; sx += 30.f) {
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { sx + 2.f, kGroundFloorY, sx + 28.f, kGroundFloorY + 25.f } });
        }

        SimState state{};
        state.x = 60.f;
        state.y = 1365.f;
        state.mode = PlayerMode::Cube;
        state.playerSpeed = 0.9f;
        state.floorY = kGroundFloorY;
        state.ceilingY = 2500.f;
        state.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 110; ++step) {
            auto plan = planner.plan(state, objs, {}, cfg);
            PhysicsSim::step(state, plan.holdButton, dt, objs, act, 0.f);
            assert(state.alive && "High-platform Cube AI must NOT fall off into distant Y=90 floor spikes!");
            if (state.x > 550.f) break;
        }
        assert(state.x > 550.f && state.y > 1300.f
            && "Cube AI MUST see the 1.67s fall into Y=90 spikes and jump to the next Y=1350 platform!");
    }

    std::cout << "[PASS] testFramePerfect240HzAndFallVisionV25\n";
}

void testExtremeDemonsV26() {
    // 1. Bloodbath / Cataclysm / Acheron: Exact GD flipGravity (vy *= 0.5f) + 3x Ship 1.25-Block
    //    Straight-Fly with Dual Gravity-Portal Flips (simulated at exact 240Hz)!
    {
        // 1a. Verify exact GD 2.2 PlayerObject::flipGravity halves vy and clears onGround!
        std::vector<WorldObject> gpObjs;
        gpObjs.push_back(WorldObject{ 7001, ObjectKind::PortalGravityInverse, { 100.f, 150.f, 130.f, 250.f } });
        SimState gp{};
        gp.x = 110.f;
        gp.y = 200.f;
        gp.vy = 400.f;
        gp.mode = PlayerMode::Ship;
        gp.upsideDown = false;
        gp.onGround = true;
        ActivatedSet gpAct{};
        StepMetrics gm = PhysicsSim::step(gp, false, 1.f / 240.f, gpObjs, gpAct, 0.f);
        assert(gm.flippedGravity && gp.upsideDown && !gp.onGround
            && gp.vy > 170.f && gp.vy < 225.f
            && "Gravity Portal MUST halve vertical velocity (exact GD flipGravity)!");

        // 1b. Bloodbath / Slaughterhouse 3x Ship ultra-tight 38u straight-fly + 2 gravity flips!
        std::vector<WorldObject> objs;
        int id = 7100;
        for (float x = 140.f; x < 760.f; x += 30.f) {
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, kGroundFloorY, x + 30.f, 206.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, 244.f, x + 30.f, kGroundFloorY + 300.f } });
        }
        int const invId = id++;
        int const normId = id++;
        objs.push_back(WorldObject{ invId, ObjectKind::PortalGravityInverse, { 340.f, 190.f, 368.f, 260.f } });
        objs.push_back(WorldObject{ normId, ObjectKind::PortalGravityNormal, { 550.f, 190.f, 578.f, 260.f } });

        SimState ship{};
        ship.x = 40.f;
        ship.y = 225.f;
        ship.mode = PlayerMode::Ship;
        ship.playerSpeed = 1.3f; // 3x Bloodbath speed (468 u/s)!
        ship.hasCeiling = true;
        ship.floorY = kGroundFloorY;
        ship.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.25f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt240 = 1.f / 240.f;
        for (int tick = 0; tick < 420; ++tick) {
            auto plan = planner.plan(ship, objs, {}, cfg);
            PhysicsSim::step(ship, plan.holdButton, dt240, objs, act, 0.f);
            assert(ship.alive && "3x Ship AI must laser straight-fly Bloodbath-tight 38u gap through gravity portals!");
            if (ship.x > 760.f) break;
        }
        assert(act.contains(invId) && act.contains(normId) && !ship.upsideDown && ship.x > 755.f);
    }

    // 2. Slaughterhouse / GRIEF / Tidal Wave / Sonic Wave:
    //    4x Ultra-Tight Mini-Wave (24u spam gap at +-1152 u/s!) -> Size Portal (Regular Wave)!
    {
        std::vector<WorldObject> objs;
        int id = 7200;
        for (float x = 140.f; x < 440.f; x += 30.f) {
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, 213.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 237.f, x + 30.f, kGroundFloorY + 300.f } });
        }
        int const regPortalId = id++;
        objs.push_back(WorldObject{ regPortalId, ObjectKind::PortalRegular, { 445.f, 185.f, 475.f, 265.f } });
        // Post-size-portal wider 54u 4x Regular Wave corridor
        for (float x = 480.f; x < 720.f; x += 30.f) {
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, kGroundFloorY, x + 30.f, 198.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 252.f, x + 30.f, kGroundFloorY + 300.f } });
        }

        SimState wave{};
        wave.x = 60.f;
        wave.y = 225.f;
        wave.mode = PlayerMode::Wave;
        wave.mini = true;
        wave.playerSpeed = 1.6f; // 4x Tidal Wave / GRIEF speed (576 u/s, +-1152 u/s vertical)!
        wave.hasCeiling = true;
        wave.floorY = kGroundFloorY;
        wave.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 0.85f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt240 = 1.f / 240.f;
        for (int tick = 0; tick < 320; ++tick) {
            auto plan = planner.plan(wave, objs, {}, cfg);
            PhysicsSim::step(wave, plan.holdButton, dt240, objs, act, 0.f);
            assert(wave.alive && "4x Mini-Wave AI MUST thread 24u Slaughterhouse/Tidal Wave spam corridor!");
            if (wave.x > 720.f) break;
        }
        assert(act.contains(regPortalId) && !wave.mini && wave.x > 715.f);
    }

    // 3. Acu / Zodiac / Acheron: 3x High-Speed Rapid Orb Chain (Yellow -> Blue -> Green -> Dash)!
    {
        std::vector<WorldObject> objs;
        int id = 7300;
        // Entry platform [0..140, top=120]
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 0.f, kGroundFloorY, 140.f, 120.f } });
        // Huge floor spike pit [140..790]
        for (float sx = 140.f; sx < 790.f; sx += 30.f) {
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { sx + 2.f, kGroundFloorY, sx + 28.f, kGroundFloorY + 20.f } });
        }
        int const yOrbId = id++;
        int const gOrbId = id++;
        int const dOrbId = id++;
        objs.push_back(WorldObject{ yOrbId, ObjectKind::YellowOrb, { 205.f - 20.f, 165.f - 20.f, 205.f + 20.f, 165.f + 20.f } });
        objs.push_back(WorldObject{ gOrbId, ObjectKind::PinkOrb,   { 395.f - 20.f, 175.f - 20.f, 395.f + 20.f, 175.f + 20.f } });
        objs.push_back(WorldObject{ dOrbId, ObjectKind::DashOrb,   { 545.f - 22.f, 215.f - 22.f, 545.f + 22.f, 215.f + 22.f } });
        // Safe exit landing platform [795..1050, top=180]
        objs.push_back(WorldObject{ id++, ObjectKind::Solid, { 795.f, kGroundFloorY, 1050.f, 180.f } });

        SimState cube{};
        cube.x = 30.f;
        cube.y = 135.f;
        cube.mode = PlayerMode::Cube;
        cube.playerSpeed = 1.3f; // 3x Acu / Zodiac flow speed (468 u/s)!
        cube.floorY = kGroundFloorY;
        cube.onGround = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;

        ActivatedSet act{};
        constexpr float dt = 1.f / 60.f;
        for (int step = 0; step < 140; ++step) {
            auto plan = planner.plan(cube, objs, {}, cfg);
            PhysicsSim::step(cube, plan.holdButton, dt, objs, act, 0.f);
            assert(cube.alive && "3x Cube AI must cleanly execute Acu/Zodiac-style rapid orb+dash chain!");
            if (cube.x > 880.f) break;
        }
        assert(act.contains(yOrbId) && act.contains(gOrbId) && act.contains(dOrbId) && cube.x > 870.f);
    }

    // 4. LIMBO 3-Way Memory Fork + Bloodbath Single-Corridor Anti-Wall-Hugging:
    {
        // 4a. LIMBO 3-Way Memory Fork: Upper & Middle are memorized dead-ends -> AI takes Lower!
        std::vector<WorldObject> forkObjs;
        int id = 7400;
        for (float x = 180.f; x < 780.f; x += 30.f) {
            forkObjs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 370.f, x + 30.f, 390.f } });
            forkObjs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 275.f, x + 30.f, 295.f } });
            forkObjs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 180.f, x + 30.f, 200.f } });
            forkObjs.push_back(WorldObject{ id++, ObjectKind::Solid, { x, 90.f,  x + 30.f, 105.f } });
        }
        forkObjs.push_back(WorldObject{ id++, ObjectKind::Solid, { 750.f, 295.f, 780.f, 370.f } });
        forkObjs.push_back(WorldObject{ id++, ObjectKind::Solid, { 750.f, 200.f, 780.f, 275.f } });

        LevelMemory limboMem;
        std::vector<Vec2> upperDead = { { 120.f, 330.f }, { 220.f, 330.f }, { 340.f, 330.f }, { 460.f, 330.f } };
        std::vector<Vec2> midDead = { { 120.f, 238.f }, { 220.f, 238.f }, { 340.f, 238.f }, { 460.f, 238.f } };
        limboMem.recordDoomedPath(upperDead, 30.f, 520.f, 330.f);
        limboMem.recordDoomedPath(midDead, 30.f, 520.f, 238.f);

        SimState ship{};
        ship.x = 0.f;
        ship.y = 240.f;
        ship.mode = PlayerMode::Ship;
        ship.hasCeiling = true;
        ship.floorY = kGroundFloorY;
        ship.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.0f;
        cfg.beamWidth = 32;
        ActivatedSet act{};
        MemorySlice slice;
        for (int step = 0; step < 165; ++step) {
            limboMem.queryWindow(ship.x - 100.f, ship.x + 420.f, slice);
            auto plan = planner.plan(ship, forkObjs, {}, cfg, nullptr, &slice);
            PhysicsSim::step(ship, plan.holdButton, 1.f / 60.f, forkObjs, act, 0.f);
            assert(ship.alive && "LIMBO 3-way memory Ship must dive into the 3rd unblocked corridor!");
            if (ship.x > 790.f) break;
        }
        assert(ship.x > 785.f && ship.y < 185.f && "LIMBO AI must take the 3rd secret corridor!");

        // 4b. Bloodbath Single-Corridor Anti-Poisoning:
        //     Tight 44u single corridor poisoned down its centerline by backtrack breadcrumbs!
        //     Flat non-stacking backtrack penalty must keep Ship centered instead of hugging wall spikes!
        std::vector<WorldObject> bbObjs;
        for (float x = 120.f; x < 720.f; x += 30.f) {
            bbObjs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, kGroundFloorY, x + 30.f, 203.f } });
            bbObjs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, 247.f, x + 30.f, kGroundFloorY + 300.f } });
        }
        LevelMemory bbMem;
        std::vector<Vec2> bbCrumbs;
        for (float cx = 180.f; cx <= 640.f; cx += 65.f) bbCrumbs.push_back({ cx, 225.f });
        bbMem.recordDoomedPath(bbCrumbs, 100.f, 650.f, 225.f);

        SimState bbShip{};
        bbShip.x = 40.f;
        bbShip.y = 225.f;
        bbShip.mode = PlayerMode::Ship;
        bbShip.playerSpeed = 1.3f;
        bbShip.hasCeiling = true;
        bbShip.floorY = kGroundFloorY;
        bbShip.ceilingY = kGroundFloorY + 300.f;

        LivePlanner bbPlanner;
        ActivatedSet bbAct{};
        for (int tick = 0; tick < 360; ++tick) {
            bbMem.queryWindow(bbShip.x - 100.f, bbShip.x + 500.f, slice);
            auto plan = bbPlanner.plan(bbShip, bbObjs, {}, cfg, nullptr, &slice);
            PhysicsSim::step(bbShip, plan.holdButton, 1.f / 240.f, bbObjs, bbAct, 0.f);
            assert(bbShip.alive && "Bloodbath single-corridor Ship must NOT swerve into walls due to backtrack memory!");
            if (bbShip.x > 720.f) break;
        }
        assert(bbShip.x > 715.f);
    }

    // 5. Cataclysm / Zodiac / Tidal Wave: Symmetric Dual Ship Gravity-Portal Coupling!
    {
        std::vector<WorldObject> objs;
        int id = 7500;
        for (float x = 150.f; x < 600.f; x += 30.f) {
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, kGroundFloorY, x + 30.f, 130.f } });
            objs.push_back(WorldObject{ id++, ObjectKind::Hazard, { x, 350.f, x + 30.f, kGroundFloorY + 300.f } });
        }
        // P1 hits Inverse Gravity Portal at (240, 190) -> exact GD coupling mirrors P2 to Normal Gravity!
        objs.push_back(WorldObject{ id++, ObjectKind::PortalGravityInverse, { 240.f, 160.f, 268.f, 220.f } });

        SimState p1{};
        p1.x = 60.f; p1.y = 190.f; p1.mode = PlayerMode::Ship; p1.upsideDown = false;
        p1.hasCeiling = true; p1.floorY = kGroundFloorY; p1.ceilingY = kGroundFloorY + 300.f;

        SimState p2{};
        p2.x = 60.f; p2.y = 290.f; p2.mode = PlayerMode::Ship; p2.upsideDown = true;
        p2.hasCeiling = true; p2.floorY = kGroundFloorY; p2.ceilingY = kGroundFloorY + 300.f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.2f;
        cfg.beamWidth = 32;
        ActivatedSet a1{}, a2{};
        for (int step = 0; step < 105; ++step) {
            auto plan = planner.plan(p1, objs, {}, cfg, &p2);
            StepMetrics m1 = PhysicsSim::step(p1, plan.holdButton, 1.f / 60.f, objs, a1, 0.f);
            StepMetrics m2 = PhysicsSim::step(p2, plan.holdButton, 1.f / 60.f, objs, a2, 0.f);
            if (m1.flippedGravity && !m2.flippedGravity && p2.upsideDown == p1.upsideDown) {
                p2.upsideDown = !p1.upsideDown;
                p2.vy *= 0.5f;
            }
            assert(p1.alive && p2.alive && "Symmetric Dual Ship AI must stay alive through coupled gravity flip!");
            if (p1.x > 580.f) break;
        }
        assert(p1.upsideDown && !p2.upsideDown && p1.x > 575.f);
    }

    std::cout << "[PASS] testExtremeDemonsV26\n";
}

void testSilentClubstepAndExactGD22091PhysicsV27() {
    // 1. Exact GD 2.2091 Cube/Robot ceiling headbonk uses pInner (0.3x = +-4.5u), NOT pOuter (+-15u):
    //    - Jumping under a 3-block ceiling (wy=180..210): pOuter reaches 183.97 > 180, pInner reaches 173.47 < 180 -> SURVIVES!
    //    - Jumping under a 2-block ceiling (wy=150..180): pInner reaches 150 -> DIES (unless H-block or Breakable)!
    {
        std::vector<WorldObject> ceil3{ WorldObject{ 8001, ObjectKind::Solid, { 0.f, 180.f, 400.f, 210.f } } };
        SimState st{};
        st.x = 50.f; st.y = 105.f; st.mode = PlayerMode::Cube; st.onGround = true;
        ActivatedSet act{};
        float peakY = 105.f;
        for (int t = 0; t < 120; ++t) {
            PhysicsSim::step(st, t == 0, 1.f / 240.f, ceil3, act, 0.f);
            assert(st.alive && "Cube MUST survive jumping under a 3-block solid ceiling (pInner < 180)!");
            if (st.y > peakY) peakY = st.y;
        }
        assert(peakY > 168.f && peakY < 171.f);

        std::vector<WorldObject> ceil2{ WorldObject{ 8002, ObjectKind::Solid, { 0.f, 150.f, 400.f, 180.f } } };
        SimState stLow{};
        stLow.x = 50.f; stLow.y = 105.f; stLow.mode = PlayerMode::Cube; stLow.onGround = true;
        ActivatedSet actLow{};
        for (int t = 0; t < 60 && stLow.alive; ++t) {
            PhysicsSim::step(stLow, t == 0, 1.f / 240.f, ceil2, actLow, 0.f);
        }
        assert(!stLow.alive && "Cube MUST die when pInner hits a 2-block ceiling (wy=150) without H-block!");

        // Exact GD Ship snap tolerance (6.0f, NOT 11.5f): colliding 11u below block top (pInner hits 120) kills Ship!
        std::vector<WorldObject> wall{ WorldObject{ 8003, ObjectKind::Solid, { 120.f, 90.f, 150.f, 120.f } } };
        SimState ship{};
        ship.x = 100.f; ship.y = 124.f; // bottom=109 -> 11u below block top 120 (> 6.0f Ship snapTol!), pInner.minY=119.5
        ship.mode = PlayerMode::Ship; ship.vy = 0.f; ship.hasCeiling = true; ship.floorY = 90.f; ship.ceilingY = 390.f;
        ActivatedSet actShip{};
        for (int t = 0; t < 30 && ship.alive; ++t) {
            PhysicsSim::step(ship, false, 1.f / 240.f, wall, actShip, 0.f);
            ship.vy = 0.f;
        }
        assert(!ship.alive && "Ship colliding 11u below block top must die (exact GD flyM snapTol = 6.0f)!");
    }

    // 2. Exact GD 2.2091 per-tier horizontalSpeed() — ZERO +3.6%..+4.0% double-multiplication desync!
    {
        auto checkSpd = [](float pSpd, float mult, float expected) {
            SimState s{};
            s.playerSpeed = pSpd;
            s.speedMultiplier = mult;
            float got = PhysicsSim::horizontalSpeed(s);
            assert(std::abs(got - expected) < 0.05f && "Per-tier horizontalSpeed must match GD 2.2091 exactly!");
        };
        checkSpd(0.7f, 5.980002f, 251.16f);
        checkSpd(0.9f, 5.77000189f, 311.58f);
        checkSpd(1.1f, 5.870002f, 387.42f);
        checkSpd(1.3f, 6.000002f, 468.00f);
        checkSpd(1.6f, 6.000002f, 576.00f);
    }

    // 3. Exact GD 2.2091 single-regular-orb-per-click: stacked overlapping Blue Orbs NEVER double-flip on one press!
    {
        std::vector<WorldObject> stackedOrbs{
            WorldObject{ 8101, ObjectKind::BlueOrb, { 90.f, 237.f, 126.f, 273.f } },
            WorldObject{ 8102, ObjectKind::BlueOrb, { 90.f, 267.f, 126.f, 303.f } },
        };
        SimState st{};
        st.x = 105.f; st.y = 270.f; st.mode = PlayerMode::Cube; st.onGround = false; st.upsideDown = false;
        ActivatedSet act{};
        PhysicsSim::step(st, true, 1.f / 240.f, stackedOrbs, act, 0.f);
        assert(st.upsideDown && act.contains(8101) && !act.contains(8102)
            && "Single button press must only fire ONE overlapping regular orb (exact GD ringJump)!");
    }

    // 4. LevelMemory rejects stale pre-v2.7 v3 memory, loads legacy v4, and round-trips v5 cleanly.
    {
        LevelMemory mem;
        assert(!mem.deserializeJson("{\"format\":\"gd-autopilot-mem-v3\",\"danger\":[[428,124,40,12,1]]}"));
        assert(mem.deserializeJson("{\"format\":\"gd-autopilot-mem-v4\",\"danger\":[[350,120,22,1,0]],\"safe\":[],\"traps\":[]}")
            && mem.dangerZoneCount() == 1);
        std::string v6 = mem.serializeJson();
        assert(v6.find("gd-autopilot-mem-v6") != std::string::npos);
        LevelMemory loaded;
        assert(loaded.deserializeJson(v6) && loaded.dangerZoneCount() == 1);
    }

    // 5. FULL REAL SILENT CLUBSTEP OPENING (X = 0..1150 at 240Hz):
    //    4 floor spikes under wy=180..210 solid ceiling -> 0.5x Speed Portal -> ceiling spike ->
    //    0.5x 3-tick frame-perfect spike-block tower -> 1x Speed Portal + Blue Gravity Pad ->
    //    stacked Blue-Orb thorn corridor -> Normal Gravity & Dual portal exit!
    {
        std::vector<WorldObject> objs;
        int uid = 8200;
        auto addSolid = [&](float cx, float cy) {
            objs.push_back(WorldObject{ uid++, ObjectKind::Solid, { cx - 15.f, cy - 15.f, cx + 15.f, cy + 15.f } });
        };
        auto addSpike8 = [&](float cx, float cy, bool inv) {
            objs.push_back(WorldObject{
                uid++, ObjectKind::Hazard,
                inv ? Rect{ cx - 3.f, cy - 3.f, cx + 3.f, cy + 9.f }
                    : Rect{ cx - 3.f, cy - 9.f, cx + 3.f, cy + 3.f }
            });
        };
        auto addSpike39 = [&](float cx, float cy, int rot) {
            Rect hb = (rot == 0) ? Rect{ cx - 3.f, cy - 3.f, cx + 3.f, cy + 2.f }
                : ((rot == -90) ? Rect{ cx - 2.f, cy - 3.f, cx + 3.f, cy + 3.f }
                    : Rect{ cx - 3.f, cy - 3.f, cx + 2.f, cy + 3.f });
            objs.push_back(WorldObject{ uid++, ObjectKind::Hazard, hb });
        };

        for (float cx : { 301.f, 331.f, 361.f, 391.f, 421.f, 451.f }) {
            addSolid(cx, 195.f);
            addSolid(cx, 225.f);
        }
        for (float sx : { 341.5f, 365.5f, 388.5f, 412.5f }) {
            addSpike8(sx, 105.f, false);
        }
        objs.push_back(WorldObject{ uid++, ObjectKind::PortalSpeedSlow, { 450.f, 45.f, 540.f, 110.f } });
        addSpike8(511.f, 165.f, true);
        addSolid(511.f, 195.f);
        addSpike39(540.f, 96.f, 0);
        addSpike39(548.f, 105.f, -90);
        addSolid(569.f, 105.f);
        addSpike39(569.f, 126.f, 0);
        addSpike8(569.f, 135.f, false);
        addSpike39(590.f, 105.f, 90);
        addSpike39(598.f, 96.f, 0);
        objs.push_back(WorldObject{ uid++, ObjectKind::PortalSpeedNormal, { 586.f, 71.f, 676.f, 116.f } });
        {
            WorldObject pad{ uid++, ObjectKind::GravityPad, { 617.f, 90.f, 645.f, 98.f } };
            pad.facingDown = false;
            objs.push_back(pad);
        }
        for (float sy : { 105.f, 135.f, 165.f, 195.f }) {
            objs.push_back(WorldObject{ uid++, ObjectKind::Hazard, { 712.f, sy - 10.f, 720.f, sy + 10.f } });
        }
        for (float cx = 705.f; cx <= 975.f; cx += 30.f) {
            if (cx >= 735.f) {
                objs.push_back(WorldObject{ uid++, ObjectKind::Hazard, { cx - 12.f, 208.f, cx + 12.f, 220.f } });
            }
            objs.push_back(WorldObject{ uid++, ObjectKind::Hazard, { cx - 12.f, 350.f, cx + 12.f, 362.f } });
            addSolid(cx, 375.f);
            for (float oy : { 255.f, 285.f, 315.f }) {
                objs.push_back(WorldObject{ uid++, ObjectKind::BlueOrb, { cx - 18.f, oy - 18.f, cx + 18.f, oy + 18.f } });
            }
        }
        addSolid(1005.f, 211.f);
        addSolid(1005.f, 359.f);
        objs.push_back(WorldObject{ uid++, ObjectKind::PortalGravityNormal, { 1004.f, 245.f, 1034.f, 325.f } });
        for (float cx = 1035.f; cx <= 1350.f; cx += 30.f) {
            addSolid(cx, 165.f);
            addSolid(cx, 405.f);
        }

        LivePlanner planner;
        BotConfig cfg{};
        SimState st{};
        st.x = 0.f; st.y = 105.f; st.mode = PlayerMode::Cube;
        st.playerSpeed = 0.9f; st.speedMultiplier = 5.77000189f;
        st.onGround = true; st.alive = true;
        ActivatedSet act{};

        PlanResult lastPlan{};
        int planStartProgress = 0;
        int ticksSinceReplan = 0;
        bool prevOnGround = true;
        bool prevUp = false;
        constexpr float dt240 = 1.f / 240.f;

        for (int tick = 0; tick < 1100 && st.alive && st.x < 1130.f; ++tick) {
            int frame = tick * 2;
            bool stateTransition = (st.onGround != prevOnGround) || (st.upsideDown != prevUp);
            bool fpUrgent = !lastPlan.survivedHorizon || lastPlan.fallDoomed || (lastPlan.minClearance < 4.5f);
            bool fpCrisp = (lastPlan.precision240Hz || lastPlan.minClearance < 8.f) && (ticksSinceReplan >= 2);
            bool forceReplan = (ticksSinceReplan == 0) || stateTransition || fpUrgent || fpCrisp;
            int effInt = fpUrgent ? 1 : cfg.replanIntervalTicks;
            if (!fpUrgent && !lastPlan.precision240Hz && lastPlan.survivedHorizon && !lastPlan.fallDoomed
                && lastPlan.minClearance > 24.f && st.playerSpeed <= 1.0f) {
                effInt = std::max(cfg.replanIntervalTicks, 4);
            }
            if (forceReplan || ticksSinceReplan >= effInt) {
                float lookDist = std::max(320.f, PhysicsSim::horizontalSpeed(st) * (cfg.lookaheadSeconds + 0.18f));
                std::vector<WorldObject> nearby;
                for (auto const& o : objs) {
                    if (o.hitbox.maxX >= st.x - 150.f && o.hitbox.minX <= st.x + lookDist) {
                        WorldObject c = o;
                        c.alreadyActivated = act.contains(o.uniqueId);
                        nearby.push_back(c);
                    }
                }
                lastPlan = planner.plan(st, nearby, {}, cfg, nullptr, nullptr);
                planStartProgress = frame;
                ticksSinceReplan = 0;
            }
            int stepUnits = std::max(1, lastPlan.stepProgressUnits);
            size_t idx = static_cast<size_t>(std::max(0, (frame - planStartProgress) / stepUnits));
            bool desired = (idx < lastPlan.actionSchedule.size()) ? lastPlan.actionSchedule[idx] : lastPlan.holdButton;
            if (idx + 1 < lastPlan.actionSchedule.size() && lastPlan.actionSchedule[idx + 1] != desired) {
                ticksSinceReplan = std::max(ticksSinceReplan, effInt - 1);
            }
            ++ticksSinceReplan;
            prevOnGround = st.onGround;
            prevUp = st.upsideDown;
            PhysicsSim::step(st, desired, dt240, objs, act, 0.f);
        }
        assert(st.alive && st.x >= 1125.f && "AI must clear Silent Clubstep's 4 spikes + 0.5x FP + Blue Pad + Blue Orb corridor at 240Hz!");
    }

    std::cout << "[PASS] testSilentClubstepAndExactGD22091PhysicsV27\n";
}

void testRealDemonsAuditV28() {
    auto makeBox = [](int id, ObjectKind kind, float cx, float cy, float w, float h, bool facingDown = false) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = kind;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        o.facingDown = facingDown;
        return o;
    };
    auto makeSpikeGD = [&](int id, float cx, float cy, float scale = 1.f, bool ud = false, bool halfH = false) {
        float w = 6.f * scale;
        float h = (halfH ? 6.f : 12.f) * scale;
        float yOff = (halfH ? 1.5f : 3.f) * scale * (ud ? 1.f : -1.f);
        return makeBox(id, ObjectKind::Hazard, cx, cy + yOff, w, h);
    };
    auto makeSolid = [&](int id, float cx, float cy, float scale = 1.f) {
        return makeBox(id, ObjectKind::Solid, cx, cy, 30.f * scale, 30.f * scale);
    };
    auto makeOrb = [&](int id, ObjectKind kind, float cx, float cy, float scale = 1.f) {
        return makeBox(id, kind, cx, cy, 36.f * scale, 36.f * scale);
    };
    auto makePad = [&](int id, ObjectKind kind, float cx, float cy, bool facingDown = false) {
        return makeBox(id, kind, cx, cy, 28.f, 7.f, facingDown);
    };
    auto makePortal = [&](int id, ObjectKind kind, float cx, float cy, float scale = 1.f) {
        return makeBox(id, kind, cx, cy, 30.f * scale, 90.f * scale);
    };

    // 1. Exact GD 2.2091 Spider 27x27, Mini Inner 9x9, PortalBall/Spider vy preservation, & Phase A->B ordering
    {
        SimState spNorm{}; spNorm.mode = PlayerMode::Spider; spNorm.mini = false;
        SimState spMini{}; spMini.mode = PlayerMode::Spider; spMini.mini = true;
        SimState cubeMini{}; cubeMini.mode = PlayerMode::Cube; cubeMini.mini = true;
        assert(std::abs(PhysicsSim::outerHalfSize(spNorm) - 13.5f) < 0.01f);
        assert(std::abs(PhysicsSim::outerHalfSize(spMini) - 8.1f) < 0.01f);
        assert(std::abs(PhysicsSim::innerHalfSize(spMini) - 4.05f) < 0.01f);
        assert(std::abs(PhysicsSim::innerHalfSize(cubeMini) - 4.5f) < 0.01f
            && "GD 2.2091 mini inner kill box must be 9x9 (half=4.5), NOT 5.4x5.4 (half=2.7)!");

        // Entering Ball or Spider portal must NOT halve vertical velocity (only Ship/UFO/Wave/Swing halve vy!)
        SimState bSt{};
        bSt.x = 100.f; bSt.y = 200.f; bSt.vy = 400.f; bSt.mode = PlayerMode::Cube;
        std::vector<WorldObject> ballP{ makePortal(9101, ObjectKind::PortalBall, 102.f, 200.f) };
        ActivatedSet bAct{};
        PhysicsSim::step(bSt, false, 1.f / 240.f, ballP, bAct, 0.f);
        assert(bSt.mode == PlayerMode::Ball && bSt.vy > 360.f
            && "PortalBall must preserve Cube vertical velocity without halving!");

        // Stacked PinkOrb BEFORE PortalUFO in object list: Phase A PortalUFO must execute BEFORE Phase B PinkOrb!
        SimState uSt{};
        uSt.x = 298.f; uSt.y = 225.f; uSt.vy = -80.f; uSt.mode = PlayerMode::Spider; uSt.onGround = false;
        std::vector<WorldObject> stacked{
            makeOrb(9102, ObjectKind::PinkOrb, 299.f, 225.f, 0.75f),
            makePortal(9103, ObjectKind::PortalUFO, 299.f, 225.f, 0.75f)
        };
        ActivatedSet uAct{};
        PhysicsSim::step(uSt, true, 1.f / 240.f, stacked, uAct, 0.f);
        // Expected UFO PinkOrb vy = 603.72 * 0.42 = 253.56 u/s (NOT Spider 289 * 0.5 = 144 u/s!)
        assert(uSt.mode == PlayerMode::UFO && uSt.vy > 235.f && uSt.vy < 275.f
            && "Stacked PortalUFO + PinkOrb must apply PortalUFO before PinkOrb!");
    }

    auto runClosedLoop240 = [](SimState st, std::vector<WorldObject> const& objs, float goalX, int& outSurvZero) {
        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.35f;
        cfg.beamWidth = 32;
        cfg.replanIntervalTicks = 2;
        ActivatedSet act{};
        PlanResult lp{};
        int tsr = 0, psf = 0;
        bool prevG = st.onGround, prevUD = st.upsideDown, prevMini = st.mini;
        PlayerMode prevM = st.mode;
        outSurvZero = 0;
        constexpr float dt = 1.f / 240.f;
        for (int tick = 0; tick < 240 * 8 && st.alive && st.x < goalX; ++tick) {
            int frame = tick * 2;
            float lookDist = std::max(320.f, PhysicsSim::horizontalSpeed(st) * (cfg.lookaheadSeconds + 0.18f));
            std::vector<WorldObject> nb;
            bool touchingOrb = false;
            Rect pOuter = PhysicsSim::outerRect(st);
            for (auto o : objs) {
                if (o.hitbox.maxX < st.x - 150.f || o.hitbox.minX > st.x + lookDist) continue;
                if (act.contains(o.uniqueId)) o.alreadyActivated = true;
                if (!o.alreadyActivated && pOuter.intersects(o.hitbox) && (
                    o.kind == ObjectKind::YellowOrb || o.kind == ObjectKind::PinkOrb ||
                    o.kind == ObjectKind::RedOrb || o.kind == ObjectKind::BlueOrb ||
                    o.kind == ObjectKind::GreenOrb || o.kind == ObjectKind::BlackOrb)) {
                    touchingOrb = true;
                }
                nb.push_back(o);
            }
            bool trans = (st.onGround != prevG) || (st.mode != prevM) || (st.upsideDown != prevUD) || (st.mini != prevMini);
            bool fpU = !lp.survivedHorizon || lp.fallDoomed || (lp.minClearance < 4.5f);
            bool fpC = (lp.precision240Hz || lp.minClearance < 8.f) && (tsr >= 2);
            int eff = fpU ? 1 : cfg.replanIntervalTicks;
            if (tsr == 0 || trans || touchingOrb || fpU || fpC || tsr >= eff) {
                lp = planner.plan(st, nb, {}, cfg);
                psf = frame; tsr = 0;
                if (!lp.survivedHorizon) ++outSurvZero;
            }
            int su = std::max(1, lp.stepProgressUnits);
            size_t idx = static_cast<size_t>(std::max(0, (frame - psf) / su));
            bool desired = (idx < lp.actionSchedule.size()) ? lp.actionSchedule[idx] : lp.holdButton;
            if (idx + 1 < lp.actionSchedule.size() && lp.actionSchedule[idx + 1] != desired) {
                tsr = std::max(tsr, eff - 1);
            }
            ++tsr;
            prevG = st.onGround; prevUD = st.upsideDown; prevMini = st.mini; prevM = st.mode;
            PhysicsSim::step(st, desired, dt, objs, act, 0.f);
        }
        return st;
    };

    // 2. Tidal Wave #1 (4x Mini Cube RedPad -> GravInv -> GravNorm -> PinkOrb 465 tight tunnel)
    {
        int id = 9200;
        std::vector<WorldObject> w;
        w.push_back(makePad(id++, ObjectKind::RedPad, 45.f, 92.5f));
        for (float x = 95.f; x <= 530.f; x += 25.f) w.push_back(makeBox(id++, ObjectKind::Hazard, x, 115.f, 20.f, 40.f));
        w.push_back(makePortal(id++, ObjectKind::PortalGravityInverse, 183.f, 243.f));
        w.push_back(makeSolid(id++, 285.f, 165.f));
        w.push_back(makeSolid(id++, 285.f, 195.f));
        w.push_back(makeSpikeGD(id++, 285.f, 218.9f, 0.6f));
        w.push_back(makePortal(id++, ObjectKind::PortalGravityNormal, 299.f, 301.f));
        w.push_back(makeSolid(id++, 315.f, 195.f));
        w.push_back(makeSpikeGD(id++, 315.f, 225.f));
        w.push_back(makeSolid(id++, 405.f, 195.f));
        w.push_back(makeSpikeGD(id++, 405.f, 225.f));
        w.push_back(makeSolid(id++, 435.f, 195.f));
        w.push_back(makeSpikeGD(id++, 435.f, 218.9f, 0.6f));
        w.push_back(makeOrb(id++, ObjectKind::PinkOrb, 465.f, 255.f));
        float dy51 = -30.f;
        w.push_back(makeSpikeGD(id++, 435.f, 351.1f + dy51, 0.6f, true));
        w.push_back(makeSolid(id++, 435.f, 375.f + dy51));
        w.push_back(makeSpikeGD(id++, 465.f, 321.1f + dy51, 0.6f, true));
        w.push_back(makeSolid(id++, 465.f, 345.f + dy51));
        w.push_back(makeSolid(id++, 495.f, 203.f));
        w.push_back(makeSpikeGD(id++, 495.f, 226.4f, 0.6f));
        w.push_back(makeSpikeGD(id++, 495.f, 315.f + dy51, 1.f, true));
        w.push_back(makeSolid(id++, 495.f, 345.f + dy51));
        w.push_back(makeSpikeGD(id++, 525.f, 315.f + dy51, 1.f, true));
        w.push_back(makeSolid(id++, 525.f, 345.f + dy51));
        WorldObject saw1 = makeBox(id++, ObjectKind::Hazard, 558.5f, 210.f, 40.f, 40.f); saw1.isCircle = true;
        WorldObject saw2 = makeBox(id++, ObjectKind::Hazard, 570.5f, 311.f, 34.f, 34.f); saw2.isCircle = true;
        w.push_back(saw1); w.push_back(saw2);

        SimState s{}; s.x = 0.f; s.y = 99.f; s.mode = PlayerMode::Cube; s.mini = true; s.onGround = true;
        s.playerSpeed = 1.6f; s.speedMultiplier = 6.000002f;
        int survZero = 0;
        SimState end = runClosedLoop240(s, w, 580.f, survZero);
        assert(end.alive && end.x >= 580.f && survZero == 0
            && "AI must clear Tidal Wave 4x Mini Cube PinkOrb corridor cleanly at 240Hz!");
    }

    // 3. Amethyst Opening (27x27 Spider -> RedPad -> stacked PinkOrb+PortalUFO+0.5x -> spike keyhole)
    {
        int id = 9300;
        std::vector<WorldObject> w;
        for (float x : {15.f, 45.f, 75.f, 105.f}) w.push_back(makeSolid(id++, x, 135.f));
        w.push_back(makePad(id++, ObjectKind::RedPad, 165.f, 92.5f));
        w.push_back(makeOrb(id++, ObjectKind::PinkOrb, 299.f, 225.f, 0.75f));
        w.push_back(makePortal(id++, ObjectKind::PortalUFO, 299.f, 225.f, 0.75f));
        w.push_back(makePortal(id++, ObjectKind::PortalSpeedSlow, 299.f, 225.f, 1.f));
        w.push_back(makeSpikeGD(id++, 316.5f, 283.5f, 1.f, true, true));
        w.push_back(makeSolid(id++, 330.f, 322.5f, 2.f));
        w.push_back(makeSpikeGD(id++, 345.f, 200.f, 1.f, false));
        w.push_back(makeSpikeGD(id++, 345.f, 247.5f, 1.f, true));
        w.push_back(makeSolid(id++, 360.f, 155.f, 2.f));
        w.push_back(makeSolid(id++, 360.f, 292.5f, 2.f));
        w.push_back(makeSpikeGD(id++, 373.5f, 194.f, 1.f, false, true));
        w.push_back(makeSpikeGD(id++, 375.f, 247.5f, 1.f, true));
        w.push_back(makeSolid(id++, 390.f, 125.f, 2.f));
        w.push_back(makeOrb(id++, ObjectKind::PinkOrb, 391.f, 217.f, 0.5f));
        w.push_back(makeSpikeGD(id++, 403.5f, 164.f, 1.f, false, true));
        WorldObject saw = makeBox(id++, ObjectKind::Hazard, 419.f, 285.f, 26.f, 26.f); saw.isCircle = true;
        w.push_back(saw);
        w.push_back(makePortal(id++, ObjectKind::PortalMini, 431.f, 229.f, 0.25f));
        w.push_back(makePortal(id++, ObjectKind::PortalSpeedNormal, 435.f, 223.f, 0.5f));
        w.push_back(makePortal(id++, ObjectKind::PortalGravityInverse, 435.f, 229.f, 0.5f));

        SimState s{}; s.x = 0.f; s.y = 103.5f; s.mode = PlayerMode::Spider; s.onGround = true;
        s.hasCeiling = true; s.floorY = 90.f; s.ceilingY = 360.f;
        s.playerSpeed = 0.9f; s.speedMultiplier = 5.77000189f;
        int survZero = 0;
        SimState end = runClosedLoop240(s, w, 445.f, survZero);
        assert(end.alive && end.x >= 445.f && "AI must clear Amethyst Spider -> UFO PinkOrb spike keyhole!");
    }

    // 4. Silent Clubstep X=4605..5060 (3x upside-down Cube -> 4845 GravNorm+1x -> 4935.5..5006.5 4-spike)
    {
        int id = 9400;
        std::vector<WorldObject> w;
        for (float x = 4575.f; x <= 5115.f; x += 30.f) {
            w.push_back(makeSolid(id++, x, 405.f));
            w.push_back(makeSolid(id++, x, 555.f));
        }
        w.push_back(makeSpikeGD(id++, 4575.f, 525.f, 1.f, true));
        for (float x : {4695.f, 4725.f, 4755.f, 4785.f, 4815.f}) w.push_back(makeSpikeGD(id++, x, 525.f, 1.f, true));
        w.push_back(makePortal(id++, ObjectKind::PortalGravityNormal, 4845.f, 481.f));
        w.push_back(makePortal(id++, ObjectKind::PortalSpeedNormal, 4845.f, 481.f));
        for (float x : {4935.5f, 4959.5f, 4982.5f, 5006.5f}) w.push_back(makeSpikeGD(id++, x, 435.f, 1.f, false));

        SimState s{}; s.x = 4605.f; s.y = 525.f; s.mode = PlayerMode::Cube; s.upsideDown = true; s.onGround = true;
        s.playerSpeed = 1.3f; s.speedMultiplier = 6.000002f;
        int survZero = 0;
        SimState end = runClosedLoop240(s, w, 5060.f, survZero);
        assert(end.alive && end.x >= 5060.f && survZero == 0
            && "AI must clear Silent Clubstep X=4605..5060 with zero step-2 blind-spot flickers!");
    }

    // 5. Every End X=9705..10700 (pure 1x Cube coyote-edge +30u climbs + headbonk spike)
    {
        int id = 9500;
        std::vector<WorldObject> w;
        for (float x = 9705.f; x <= 10785.f; x += 30.f) w.push_back(makeSolid(id++, x, 405.f));
        w.push_back(makeSolid(id++, 9705.f, 495.f));
        w.push_back(makeSolid(id++, 9735.f, 495.f));
        w.push_back(makeSpikeGD(id++, 9735.f, 525.f));
        w.push_back(makeSolid(id++, 9765.f, 495.f));
        w.push_back(makeSolid(id++, 9765.f, 525.f));
        w.push_back(makeSpikeGD(id++, 9765.f, 555.f));
        w.push_back(makeSolid(id++, 9795.f, 525.f));
        w.push_back(makeSolid(id++, 9825.f, 525.f));
        for (float x : {9825.f, 9855.f, 9885.f, 9915.f, 10005.f, 10035.f, 10065.f, 10095.f, 10125.f, 10215.f, 10245.f, 10335.f, 10425.f, 10455.f, 10485.f, 10575.f, 10605.f, 10695.f, 10725.f})
            w.push_back(makeSpikeGD(id++, x, 435.f));
        w.push_back(makeSolid(id++, 9975.f, 555.f));
        w.push_back(makeSolid(id++, 10005.f, 555.f));
        w.push_back(makeSolid(id++, 10125.f, 585.f));
        w.push_back(makeSpikeGD(id++, 10125.f, 675.f, 1.f, true));
        w.push_back(makeSolid(id++, 10125.f, 705.f));
        w.push_back(makeSolid(id++, 10155.f, 585.f));
        w.push_back(makeSpikeGD(id++, 10155.f, 615.f));
        w.push_back(makeSolid(id++, 10245.f, 615.f));
        w.push_back(makeSolid(id++, 10365.f, 645.f));
        w.push_back(makeSolid(id++, 10515.f, 675.f));
        w.push_back(makeSolid(id++, 10545.f, 675.f));
        w.push_back(makeSolid(id++, 10635.f, 675.f));
        w.push_back(makeSolid(id++, 10635.f, 705.f));
        w.push_back(makeSolid(id++, 10635.f, 765.f));
        w.push_back(makeSpikeGD(id++, 10635.f, 795.f));
        w.push_back(makeSolid(id++, 10725.f, 735.f));
        w.push_back(makeSpikeGD(id++, 10725.f, 765.f));

        SimState s{}; s.x = 9705.f; s.y = 525.f; s.mode = PlayerMode::Cube; s.onGround = true;
        s.playerSpeed = 0.9f; s.speedMultiplier = 5.77000189f;
        int survZero = 0;
        SimState end = runClosedLoop240(s, w, 10700.f, survZero);
        assert(end.alive && end.x >= 10700.f && survZero == 0
            && "AI must clear Every End X=9705..10700 elevated coyote-edge jumps without wall-snap errors!");
    }

    // 6. Capped Moving-Object Velocity Extrapolation (Deadlocked fast Move trigger vy = -517 u/s!)
    {
        WorldObject fastCeil = makeSolid(9601, 200.f, 260.f);
        fastCeil.vy = -517.f; // Drops 60u in 0.116s in Deadlocked: must NOT extrapolate -284u into floor!
        std::vector<WorldObject> objs{ fastCeil };
        SimState s{}; s.x = 0.f; s.y = kGroundFloorY + 15.f; s.mode = PlayerMode::Cube; s.onGround = true;
        LivePlanner planner;
        BotConfig cfg{}; cfg.lookaheadSeconds = 1.2f; cfg.beamWidth = 24;
        auto plan = planner.plan(s, objs, {}, cfg);
        assert(plan.survivedHorizon && !plan.holdButton
            && "Capped moving-object extrapolation must not hallucinate a ceiling block crushing the ground!");
    }

    std::cout << "[PASS] testRealDemonsAuditV28\n";
}

void testSilentClubstepDualAndExact240IntegralV29() {
    auto makeBox = [](int uid, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = uid;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };
    auto makeSolid = [&](int uid, float cx, float cy) { return makeBox(uid, ObjectKind::Solid, cx, cy, 30.f, 30.f); };
    auto makeSpike = [&](int uid, float cx, float cy) { return makeBox(uid, ObjectKind::Hazard, cx, cy, 6.f, 12.f); };
    auto makeFlatSpike = [&](int uid, float cx, float cy, bool sideways = false) {
        return sideways ? makeBox(uid, ObjectKind::Hazard, cx, cy, 6.f, 12.f)
                        : makeBox(uid, ObjectKind::Hazard, cx, cy, 12.f, 6.f);
    };

    // 1. Exact 240Hz symplectic-Euler integral equivalence:
    //    60Hz (4 ticks/step) and 120Hz (2 ticks/step) Cube jump arcs must match exact 240Hz to < 0.01u!
    {
        std::vector<WorldObject> empty;
        SimState s240{}, s120{}, s60{};
        s240.y = s120.y = s60.y = kGroundFloorY + 15.f;
        s240.onGround = s120.onGround = s60.onGround = true;
        ActivatedSet a240{}, a120{}, a60{};
        for (int i = 0; i < 60; ++i) PhysicsSim::step(s240, i == 0, 1.f / 240.f, empty, a240, 0.f);
        for (int i = 0; i < 30; ++i) PhysicsSim::step(s120, i == 0, 1.f / 120.f, empty, a120, 0.f);
        for (int i = 0; i < 15; ++i) PhysicsSim::step(s60,  i == 0, 1.f / 60.f,  empty, a60,  0.f);
        assert(std::abs(s120.y - s240.y) < 0.01f
            && "120Hz Cube jump integral must match exact 240Hz symplectic Euler!");
        assert(std::abs(s60.y - s240.y) < 0.01f
            && "60Hz Cube jump integral must match exact 240Hz symplectic Euler!");
    }

    // 2. Exact intermediate-240Hz hazard sweep at 120Hz:
    //    A spike corner clipped strictly on the midpoint 240Hz tick between two 120Hz endpoints MUST kill!
    {
        std::vector<WorldObject> haz{ makeSpike(9701, 1215.f, 345.f) };
        SimState st{};
        st.x = 1196.12f;
        st.y = 326.23f;
        st.vy = -522.2f;
        st.upsideDown = true;
        st.onGround = false;
        st.mode = PlayerMode::Cube;
        st.hasCeiling = true;
        st.floorY = 135.f;
        st.ceilingY = 435.f;
        ActivatedSet act{};
        PhysicsSim::step(st, false, 1.f / 120.f, haz, act, 0.f);
        assert(!st.alive && "120Hz subtick hazard sweep must catch exact intermediate-240Hz spike corner hits!");
    }

    // 3. PortalDual sets bounded 300u Dual ceiling/floor; PortalSolo restores unbounded Cube!
    {
        std::vector<WorldObject> portals{
            makeBox(9702, ObjectKind::PortalDual, 120.f, 285.f, 30.f, 90.f),
            makeBox(9703, ObjectKind::PortalSolo, 240.f, 285.f, 30.f, 90.f)
        };
        SimState st{};
        st.x = 115.f; st.y = 285.f; st.mode = PlayerMode::Cube; st.onGround = false;
        ActivatedSet act{};
        auto mDual = PhysicsSim::step(st, false, 1.f / 240.f, portals, act, 0.f);
        assert(mDual.enteredDualPortal && st.hasCeiling && std::abs(st.floorY - 135.f) < 1.f
            && std::abs(st.ceilingY - 435.f) < 1.f
            && "PortalDual must enforce exact 300u Dual floor/ceiling bounds!");
        st.x = 235.f; st.y = 285.f;
        auto mSolo = PhysicsSim::step(st, false, 1.f / 240.f, portals, act, 0.f);
        assert(mSolo.exitedDualPortal && !st.hasCeiling
            && "PortalSolo must release Dual ceiling bounds for Cube/Robot!");
    }

    // 4. Silent Clubstep 3%-5% Blue Orb corridor + Dual Cube Mode (Obstacles #1, #2, #3 -> Ship/Solo):
    //    Tests BOTH starting inside Dual (x=1065) and entering Dual from the 40-Blue-Orb corridor (x=900)!
    {
        int id = 9800;
        std::vector<WorldObject> world;
        for (float x = 1035.f; x <= 1635.f; x += 30.f) {
            world.push_back(makeSolid(id++, x, 165.f));
            world.push_back(makeSolid(id++, x, 405.f));
        }
        for (float x = 765.f; x <= 975.f; x += 30.f) {
            world.push_back(makeBox(id++, ObjectKind::BlueOrb, x, 255.f, 36.f, 36.f));
            world.push_back(makeBox(id++, ObjectKind::BlueOrb, x, 285.f, 36.f, 36.f));
            world.push_back(makeBox(id++, ObjectKind::BlueOrb, x, 315.f, 36.f, 36.f));
            world.push_back(makeSpike(id++, x, 214.f));
            world.push_back(makeSpike(id++, x, 356.f));
        }
        world.push_back(makeSolid(id++, 1005.f, 211.f));
        world.push_back(makeSolid(id++, 1005.f, 241.f));
        world.push_back(makeSolid(id++, 1005.f, 329.f));
        world.push_back(makeSolid(id++, 1005.f, 359.f));
        world.push_back(makeBox(id++, ObjectKind::PortalGravityNormal, 1019.f, 285.f, 30.f, 90.f));
        world.push_back(makeBox(id++, ObjectKind::PortalDual, 1021.f, 285.f, 30.f, 90.f));
        world.push_back(makeSolid(id++, 1035.f, 195.f));
        world.push_back(makeSolid(id++, 1035.f, 211.f));
        world.push_back(makeSolid(id++, 1035.f, 241.f));
        world.push_back(makeSolid(id++, 1035.f, 329.f));
        world.push_back(makeSolid(id++, 1035.f, 359.f));
        world.push_back(makeSolid(id++, 1035.f, 375.f));

        // Dual Obstacle #1 (Upper Cube 2.5u lip FP): 1185..1275
        world.push_back(makeFlatSpike(id++, 1185.f, 384.f));
        world.push_back(makeFlatSpike(id++, 1194.f, 375.f, true));
        world.push_back(makeSpike(id++, 1215.f, 345.f));
        world.push_back(makeFlatSpike(id++, 1215.f, 354.f));
        world.push_back(makeSolid(id++, 1215.f, 375.f));
        world.push_back(makeFlatSpike(id++, 1245.f, 354.f));
        world.push_back(makeSolid(id++, 1245.f, 375.f));
        world.push_back(makeFlatSpike(id++, 1266.f, 375.f, true));
        world.push_back(makeFlatSpike(id++, 1275.f, 384.f));

        // Dual Obstacle #2 (Lower Cube): 1335..1395
        world.push_back(makeFlatSpike(id++, 1335.f, 186.f));
        world.push_back(makeSpike(id++, 1335.f, 195.f));
        world.push_back(makeFlatSpike(id++, 1365.f, 186.f));
        world.push_back(makeSpike(id++, 1365.f, 195.f));
        world.push_back(makeFlatSpike(id++, 1395.f, 186.f));

        // Dual Obstacle #3 (Upper Cube): 1485..1545
        world.push_back(makeSpike(id++, 1485.f, 375.f));
        world.push_back(makeFlatSpike(id++, 1485.f, 384.f));
        world.push_back(makeSpike(id++, 1515.f, 375.f));
        world.push_back(makeFlatSpike(id++, 1515.f, 384.f));
        world.push_back(makeSpike(id++, 1545.f, 375.f));
        world.push_back(makeFlatSpike(id++, 1545.f, 384.f));

        // Exit Pads & Portals
        world.push_back(makeBox(id++, ObjectKind::YellowPad, 1575.f, 182.f, 28.f, 7.f));
        world.push_back(makeBox(id++, ObjectKind::YellowPad, 1575.f, 388.f, 28.f, 7.f));
        world.push_back(makeBox(id++, ObjectKind::YellowPad, 1605.f, 182.f, 28.f, 7.f));
        world.push_back(makeBox(id++, ObjectKind::YellowPad, 1605.f, 388.f, 28.f, 7.f));
        world.push_back(makeBox(id++, ObjectKind::PortalShip, 1635.f, 285.f, 30.f, 90.f));
        world.push_back(makeBox(id++, ObjectKind::PortalSolo, 1635.f, 285.f, 30.f, 90.f));

        for (int tc = 0; tc < 2; ++tc) {
            LivePlanner planner;
            BotConfig cfg{};
            cfg.lookaheadSeconds = 1.35f;
            cfg.beamWidth = 32;
            cfg.replanIntervalTicks = 2;

            SimState p1{}, p2{};
            bool isDual = (tc == 0);
            if (isDual) {
                p1.x = 1065.f; p1.y = 195.f; p1.mode = PlayerMode::Cube; p1.onGround = true;
                p1.hasCeiling = true; p1.floorY = 135.f; p1.ceilingY = 435.f;
                p2.x = 1065.f; p2.y = 375.f; p2.mode = PlayerMode::Cube; p2.upsideDown = true; p2.onGround = true;
                p2.hasCeiling = true; p2.floorY = 135.f; p2.ceilingY = 435.f;
            } else {
                p1.x = 900.f; p1.y = 285.f; p1.vy = 50.f; p1.mode = PlayerMode::Cube; p1.onGround = false;
            }

            ActivatedSet act1{}, act2{};
            PlanResult lp{};
            int tsr = 0, psf = 0;
            bool hold = false;
            bool prevG = p1.onGround, prevG2 = p2.onGround, prevUD = p1.upsideDown, prevDual = isDual;
            int prevOrbCount = 0;

            for (int tick = 0; tick < 240 * 4 && p1.alive && (!isDual || p2.alive) && p1.x < 1625.f; ++tick) {
                int frame = tick * 2;
                float lookDist = std::max(320.f, PhysicsSim::horizontalSpeed(p1) * (cfg.lookaheadSeconds + 0.18f));
                std::vector<WorldObject> nb;
                int orbCount = 0;
                Rect r1 = PhysicsSim::outerRect(p1);
                for (auto o : world) {
                    if (o.hitbox.maxX < p1.x - 150.f || o.hitbox.minX > p1.x + lookDist) continue;
                    if (act1.contains(o.uniqueId)) o.alreadyActivated = true;
                    if (act2.contains(o.uniqueId)) o.alreadyActivatedP2 = true;
                    if (!o.alreadyActivated && o.kind == ObjectKind::BlueOrb && r1.intersects(o.hitbox)) ++orbCount;
                    nb.push_back(o);
                }
                bool enteredNewOrb = (orbCount > 0 && orbCount != prevOrbCount);
                prevOrbCount = orbCount;
                bool st = (p1.onGround != prevG) || (isDual && p2.onGround != prevG2)
                    || (p1.upsideDown != prevUD) || (isDual != prevDual);
                bool fpU = !lp.survivedHorizon || lp.fallDoomed || (lp.minClearance < 4.5f);
                bool fpC = (lp.precision240Hz || lp.minClearance < 8.f) && (tsr >= 2);
                int eff = fpU ? 1 : cfg.replanIntervalTicks;
                if (tsr == 0 || st || enteredNewOrb || fpU || fpC || tsr >= eff) {
                    lp = planner.plan(p1, nb, {}, cfg, isDual ? &p2 : nullptr, nullptr);
                    psf = frame;
                    tsr = 0;
                }
                int su = std::max(1, lp.stepProgressUnits);
                size_t idx = static_cast<size_t>(std::max(0, (frame - psf) / su));
                hold = (idx < lp.actionSchedule.size()) ? lp.actionSchedule[idx] : lp.holdButton;
                if (idx + 1 < lp.actionSchedule.size() && lp.actionSchedule[idx + 1] != hold) {
                    tsr = std::max(tsr, eff - 1);
                }
                ++tsr;
                prevG = p1.onGround; prevG2 = p2.onGround; prevUD = p1.upsideDown; prevDual = isDual;

                StepMetrics m1 = PhysicsSim::step(p1, hold, 1.f / 240.f, world, act1, 0.f, false);
                if (isDual) {
                    StepMetrics m2 = PhysicsSim::step(p2, hold, 1.f / 240.f, world, act2, 0.f, true);
                    if (m1.exitedDualPortal || m2.exitedDualPortal) isDual = false;
                } else if (m1.enteredDualPortal && p1.alive) {
                    isDual = true;
                    p2 = p1; p2.upsideDown = !p1.upsideDown; p2.vy = 0.f; p2.onGround = false;
                    act2 = act1;
                }
            }
            assert(p1.alive && (!isDual || p2.alive) && p1.x >= 1620.f
                && "Silent Clubstep 3%-5% Blue Orb corridor + Dual Mode MUST clear all 3 Dual obstacles!");
        }
    }

    std::cout << "[PASS] testSilentClubstepDualAndExact240IntegralV29\n";
}

void testCrazy3AsymmetricDualDashAndStopBlockV210() {
    auto makeBox = [](int id, ObjectKind k, float cx, float cy, float w, float h, float rot = 0.f) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = k;
        o.rotationDeg = rot;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };

    // 1. Exact GD 2.2091 Classic DashOrb & BlockS physics:
    //    - Angle normalization (rot=308 deg == rot=-52 deg == +52 deg up-right, dy = vx * tan(+52 deg) * dt)
    //    - Classic DashOrb keeps state.vy == 0.0 during dash AND after stopDashing() (BlockS or release!)
    //    - Cannot trigger another orb while already dashing (PlayerObject::ringJump !m_isDashing)
    {
        for (float rotDeg : { -52.f, 308.f }) {
            SimState st{};
            st.x = 100.f; st.y = 200.f; st.vy = -120.f; st.onGround = false;
            st.playerSpeed = 0.7f; st.speedMultiplier = 5.77000189f;
            std::vector<WorldObject> objs{
                makeBox(9701, ObjectKind::DashOrb, 102.f, 200.f, 36.f, 36.f, rotDeg),
                makeBox(9702, ObjectKind::YellowOrb, 118.f, 220.f, 36.f, 36.f, 0.f),
                makeBox(9703, ObjectKind::BlockS, 165.f, 280.f, 60.f, 60.f, 22.f)
            };
            ActivatedSet act{};
            // Tick 1: press to enter DashOrb -> vy zeroed immediately!
            PhysicsSim::step(st, true, 1.f / 240.f, objs, act, 0.f);
            assert(st.isDashing && std::abs(st.vy) < 1e-3f
                && "Entering Classic DashOrb must zero vy!");
            float yBefore = st.y;
            // Dash up-right across YellowOrb (must NOT activate while dashing!) until BlockS stops dash!
            bool stoppedByBlockS = false;
            for (int t = 0; t < 80 && st.alive; ++t) {
                PhysicsSim::step(st, true, 1.f / 240.f, objs, act, 0.f);
                if (!st.isDashing) {
                    stoppedByBlockS = true;
                    break;
                }
                assert(std::abs(st.vy) < 1e-3f && "Classic DashOrb must keep vy == 0 during dash!");
            }
            assert(stoppedByBlockS && st.y > yBefore + 15.f && std::abs(st.vy) < 1e-3f
                && "BlockS must stop +52 deg DashOrb cleanly with vy == 0 (no phantom upward launch!)");
            assert(!act.contains(9702) && "Player must not trigger another orb while already dashing!");
        }

        // Manual dash release must also keep vy == 0.0 (not dashVy!)
        SimState rel{};
        rel.x = 100.f; rel.y = 200.f; rel.onGround = false;
        rel.isDashing = true; rel.dashAngleRad = 52.f * (3.14159265f / 180.f);
        rel.dashSpeed = 251.16f; rel.vy = 0.f;
        ActivatedSet act{};
        PhysicsSim::step(rel, false, 1.f / 240.f, {}, act, 0.f);
        assert(!rel.isDashing && rel.vy < 0.f && rel.vy > -30.f
            && "Releasing angled DashOrb must start falling from vy=0 (no +321 u/s phantom jump!)");
    }

    // 2. Separate Dual P1 / P2 activation flags (alreadyActivated vs alreadyActivatedP2):
    //    P1 activating an orb must NEVER lock out P2 from activating the same orb!
    {
        WorldObject orb = makeBox(9710, ObjectKind::YellowOrb, 105.f, 200.f, 36.f, 36.f);
        orb.alreadyActivated = true;
        orb.alreadyActivatedP2 = false;
        std::vector<WorldObject> objs{ orb };

        SimState p1{}; p1.x = 100.f; p1.y = 200.f; p1.onGround = false; p1.vy = -100.f;
        SimState p2{}; p2.x = 100.f; p2.y = 200.f; p2.onGround = false; p2.vy = -100.f;
        ActivatedSet a1{}, a2{};
        StepMetrics m1 = PhysicsSim::step(p1, true, 1.f / 240.f, objs, a1, 0.f, false);
        StepMetrics m2 = PhysicsSim::step(p2, true, 1.f / 240.f, objs, a2, 0.f, true);
        assert(!m1.hitOrbOrPad && m2.hitOrbOrPad && p2.vy > 400.f
            && "Dual P2 must read alreadyActivatedP2 independently of P1's alreadyActivated!");
    }

    // 3. Interior wall-seam occlusion guard:
    //    A player hitting the front vertical seam between two stacked 30x30 solids must NOT falsely
    //    snap/land (onGround=true) onto the occluded interior face!
    {
        std::vector<WorldObject> wall{
            makeBox(9720, ObjectKind::Solid, 235.f, 200.f, 30.f, 30.f), // minY=185, maxY=215
            makeBox(9721, ObjectKind::Solid, 235.f, 230.f, 30.f, 30.f)  // minY=215, maxY=245
        };
        SimState st{};
        st.x = 205.5f; st.y = 200.f; st.vy = 0.f; st.upsideDown = true; st.onGround = false;
        ActivatedSet act{};
        PhysicsSim::step(st, false, 1.f / 240.f, wall, act, 0.f);
        assert(!st.onGround && "Player hitting stacked wall seam must NOT snap/land on occluded interior face!");
    }

    // 4. Full CraZy III (id=73725400) 17%-21% Asymmetric Dual Cube (Big P1 + Mini P2, 0.5x speed):
    //    DashOrb (-52 deg) + YellowOrb + 2x2 BlockS (rot=22) + 2-tall floating island with top/underside
    //    spikes + hanging mini spike + YellowOrb + GravInv + BlueOrbs -> PortalSolo at 240Hz!
    {
        int uid = 9800;
        std::vector<WorldObject> w;
        auto addSolid = [&](float cx, float cy) {
            w.push_back(makeBox(uid++, ObjectKind::Solid, cx, cy, 30.f, 30.f));
        };
        auto addSpike = [&](float cx, float cy, bool inv) {
            w.push_back(makeBox(uid++, ObjectKind::Hazard, cx, cy + (inv ? 3.f : -3.f), 6.f, 12.f, inv ? 180.f : 0.f));
        };
        auto addMini = [&](float cx, float cy, bool inv) {
            w.push_back(makeBox(uid++, ObjectKind::Hazard, cx, cy + (inv ? 5.f : -5.f), 4.f, 6.f, inv ? 180.f : 0.f));
        };
        auto addOrb = [&](ObjectKind k, float cx, float cy, float rot = 0.f) {
            w.push_back(makeBox(uid++, k, cx, cy, 36.f, 36.f, rot));
        };

        // Entry platform (X=6825..6945, worldY = rawY + 90)
        for (float x : { 6825.f, 6855.f, 6885.f, 6915.f }) {
            addSolid(x, 1365.f);
            addSolid(x, 1545.f);
        }
        addSolid(6945.f, 1545.f);
        addMini(6893.f, 1521.f, true);
        addMini(6894.5f, 1389.f, false);
        addSpike(6915.f, 1395.f, false);
        addMini(6917.f, 1521.f, true);
        addSpike(6945.f, 1515.f, true);

        // Pit floor spikes (X=6946..7209.5)
        for (float x : { 6946.f, 6988.5f, 7122.f, 7152.f, 7180.5f }) addMini(x, 1329.f, false);
        for (float x : { 7017.5f, 7209.5f }) addSpike(x, 1335.f, false);

        // Core CraZy III 18%-19% gimmick: stacked DashOrb (-52 deg) + YellowOrb -> 2x2 BlockS + floating island
        addOrb(ObjectKind::DashOrb, 6945.f, 1417.f, -52.f);
        addOrb(ObjectKind::YellowOrb, 6947.f, 1463.f);
        w.push_back(makeBox(uid++, ObjectKind::BlockS, 7033.f, 1549.f, 60.f, 60.f, 22.f));

        for (float x : { 7035.f, 7065.f, 7095.f, 7125.f }) {
            addSolid(x, 1455.f);
            addSolid(x, 1485.f);
        }
        addSpike(7052.5f, 1425.f, true);
        addSpike(7082.5f, 1425.f, true);
        addSpike(7057.f, 1515.f, false);
        addSolid(7142.5f, 1552.f);
        addMini(7147.f, 1528.f, true);
        addOrb(ObjectKind::YellowOrb, 7197.f, 1461.f);
        w.push_back(makeBox(uid++, ObjectKind::PortalGravityInverse, 7245.f, 1505.f, 15.f, 45.f));

        // 19%-21% Asymmetric Dual corridor through BlueOrbs -> PortalSolo (X=7245..7845)
        for (float x = 7245.f; x <= 7755.f; x += 30.f) {
            addSolid(x, 1365.f);
            addSolid(x, 1545.f);
        }
        addMini(7267.5f, 1452.f, true);
        addSolid(7272.5f, 1476.f);
        addMini(7277.f, 1500.f, false);
        addSpike(7335.f, 1395.f, false);
        addSpike(7335.f, 1515.f, true);
        addOrb(ObjectKind::BlueOrb, 7361.f, 1497.f);
        addSpike(7365.f, 1395.f, false);
        addSolid(7435.f, 1441.f);
        addSpike(7435.f, 1411.f, true);
        addSpike(7485.f, 1515.f, true);
        addSpike(7489.f, 1395.f, false);
        addSpike(7511.f, 1515.f, true);
        addSpike(7577.f, 1395.f, false);
        addMini(7579.f, 1521.f, true);
        addMini(7616.f, 1521.f, true);
        addOrb(ObjectKind::BlueOrb, 7619.f, 1397.f);
        addSolid(7687.f, 1468.f);
        addSpike(7687.f, 1497.5f, false);
        addMini(7692.5f, 1444.5f, true);
        addSpike(7742.5f, 1395.f, false);
        addSpike(7748.5f, 1515.f, true);
        w.push_back(makeBox(uid++, ObjectKind::PortalGravityNormal, 7845.f, 1455.f, 30.f, 90.f));
        w.push_back(makeBox(uid++, ObjectKind::PortalSolo, 7845.f, 1455.f, 30.f, 90.f));

        SimState p1{}, p2{};
        p1.mode = PlayerMode::Cube; p2.mode = PlayerMode::Cube;
        p1.playerSpeed = 0.7f; p2.playerSpeed = 0.7f;
        p1.speedMultiplier = 5.77000189f; p2.speedMultiplier = 5.77000189f;
        p1.hasCeiling = true; p2.hasCeiling = true;
        p1.floorY = 1305.f; p1.ceilingY = 1605.f;
        p2.floorY = 1305.f; p2.ceilingY = 1605.f;
        p1.x = 6845.f; p1.y = 1515.f; p1.onGround = true; p1.upsideDown = true; p1.mini = false;
        p2.x = 6845.f; p2.y = 1389.f; p2.onGround = true; p2.upsideDown = false; p2.mini = true;
        bool hasDual = true;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;
        cfg.replanIntervalTicks = 2;

        ActivatedSet act1{}, act2{};
        PlanResult lp{};
        int tsr = 0, psf = 0;
        bool p1G = p1.onGround, p1UD = p1.upsideDown, p1D = p1.isDashing;
        bool p2G = p2.onGround, p2D = p2.isDashing;

        for (int tick = 0; tick < 240 * 6 && p1.alive && (!hasDual || p2.alive) && p1.x < 7850.f; ++tick) {
            int frame = tick * 2;
            std::vector<WorldObject> nb;
            float loX = hasDual ? std::min(p1.x, p2.x) : p1.x;
            float hiX = hasDual ? std::max(p1.x, p2.x) : p1.x;
            for (auto o : w) {
                if (o.hitbox.maxX < loX - 150.f || o.hitbox.minX > hiX + 500.f) continue;
                if (act1.contains(o.uniqueId)) o.alreadyActivated = true;
                if (act2.contains(o.uniqueId)) o.alreadyActivatedP2 = true;
                nb.push_back(o);
            }
            bool st = (p1.onGround != p1G) || (p1.upsideDown != p1UD) || (p1.isDashing != p1D)
                || (hasDual && ((p2.onGround != p2G) || (p2.isDashing != p2D)));
            bool fpU = !lp.survivedHorizon || lp.fallDoomed || (lp.minClearance < 4.5f);
            bool fpC = (lp.precision240Hz || lp.minClearance < 8.f) && (tsr >= 2);
            int eff = fpU ? 1 : cfg.replanIntervalTicks;
            if (tsr == 0 || st || fpU || fpC || tsr >= eff) {
                lp = planner.plan(p1, nb, {}, cfg, hasDual ? &p2 : nullptr, nullptr);
                psf = frame;
                tsr = 0;
            }
            int su = std::max(1, lp.stepProgressUnits);
            size_t idx = static_cast<size_t>(std::max(0, (frame - psf) / su));
            bool hold = (idx < lp.actionSchedule.size()) ? lp.actionSchedule[idx] : lp.holdButton;
            if (idx + 1 < lp.actionSchedule.size() && lp.actionSchedule[idx + 1] != hold) {
                tsr = std::max(tsr, eff - 1);
            }
            ++tsr;
            p1G = p1.onGround; p1UD = p1.upsideDown; p1D = p1.isDashing;
            p2G = p2.onGround; p2D = p2.isDashing;

            StepMetrics m1 = PhysicsSim::step(p1, hold, 1.f / 240.f, w, act1, 0.f, false);
            if (hasDual) {
                StepMetrics m2 = PhysicsSim::step(p2, hold, 1.f / 240.f, w, act2, 0.f, true);
                if (p1.alive && p2.alive && p1.mode == p2.mode) {
                    if (m1.flippedGravity && !m2.flippedGravity && p2.upsideDown == p1.upsideDown) {
                        p2.upsideDown = !p2.upsideDown;
                        p2.vy *= 0.5f;
                        p2.onGround = false;
                    } else if (m2.flippedGravity && !m1.flippedGravity && p1.upsideDown == p2.upsideDown) {
                        p1.upsideDown = !p1.upsideDown;
                        p1.vy *= 0.5f;
                        p1.onGround = false;
                    }
                }
                if (m1.exitedDualPortal || m2.exitedDualPortal) hasDual = false;
            }
        }
        assert(p1.alive && (!hasDual || p2.alive) && p1.x >= 7845.f
            && "AI must clear CraZy III 17%-21% Asymmetric Dual Cube + DashOrb(-52) + BlockS at 240Hz!");
    }

    std::cout << "[PASS] testCrazy3AsymmetricDualDashAndStopBlockV210\n";
}

void testPreMoveDashOrbAndCrazy3EntryV211() {
    auto makeBox = [](int id, ObjectKind k, float cx, float cy, float w, float h, float rot = 0.f) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = k;
        o.rotationDeg = rot;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };

    // 1. Exact GD 2.2091 pushButton -> ringJump pre-update activation on a grounded DashOrb:
    //    Clicking a horizontal DashOrb while grounded must NOT pre-jump +9.55u at 60Hz first!
    {
        SimState st{};
        st.x = 100.f; st.y = 105.f; st.onGround = true; st.mode = PlayerMode::Cube;
        st.playerSpeed = 0.7f; st.speedMultiplier = 5.77000189f;
        std::vector<WorldObject> objs{
            makeBox(9901, ObjectKind::DashOrb, 100.f, 105.f, 24.f, 24.f, 0.f)
        };
        ActivatedSet act{};
        PhysicsSim::step(st, true, 1.f / 60.f, objs, act, 0.5f);
        assert(st.isDashing && std::abs(st.y - 105.f) < 0.05f && std::abs(st.vy) < 1e-3f
            && "Grounded DashOrb click at 60Hz must fire pre-update with ZERO +9.55u pre-jump shift!");
    }

    // 2. CraZy III X=6025..6390 Dual +-8 deg 0.61x/0.63x DashOrb entry -> 6275 double-spike gap
    //    -> 6350 horizontal middle spike -> split to ceiling/floor at 240Hz!
    {
        int uid = 9910;
        std::vector<WorldObject> w;
        for (float x : { 6015.f, 6045.f, 6075.f, 6275.f, 6305.f, 6335.f }) {
            w.push_back(makeBox(uid++, ObjectKind::Solid, x, 1395.f, 30.f, 30.f));
            w.push_back(makeBox(uid++, ObjectKind::Solid, x, 1515.f, 30.f, 30.f));
        }
        w.push_back(makeBox(uid++, ObjectKind::Solid, 6380.f, 1455.f, 30.f, 30.f));
        for (float x : { 6405.f, 6435.f, 6465.f }) {
            w.push_back(makeBox(uid++, ObjectKind::Solid, x, 1365.f, 30.f, 30.f));
            w.push_back(makeBox(uid++, ObjectKind::Solid, x, 1545.f, 30.f, 30.f));
        }
        w.push_back(makeBox(uid++, ObjectKind::DashOrb, 6075.f, 1419.f, 36.f * 0.63f, 36.f * 0.63f, -8.f));
        w.push_back(makeBox(uid++, ObjectKind::DashOrb, 6075.f, 1491.f, 36.f * 0.61f, 36.f * 0.61f, 8.f));
        for (auto [x, y] : std::vector<std::pair<float, float>>{
            {6113.9f, 1396.6f}, {6143.5f, 1401.8f}, {6173.0f, 1407.0f}, {6202.5f, 1412.2f}, {6232.1f, 1417.4f}
        }) {
            w.push_back(makeBox(uid++, ObjectKind::Hazard, x, y - 3.f, 6.f, 12.f, -10.f));
        }
        w.push_back(makeBox(uid++, ObjectKind::Hazard, 6275.f, 1422.f, 6.f, 12.f, 0.f));
        w.push_back(makeBox(uid++, ObjectKind::Hazard, 6275.f, 1488.f, 6.f, 12.f, 180.f));
        w.push_back(makeBox(uid++, ObjectKind::Hazard, 6353.f, 1455.f, 12.f, 6.f, 270.f));
        w.push_back(makeBox(uid++, ObjectKind::PortalMini, 6405.f, 1505.f, 15.f, 45.f, 0.f));

        SimState p1{}, p2{};
        p1.mode = PlayerMode::Cube; p2.mode = PlayerMode::Cube;
        p1.playerSpeed = 0.7f; p2.playerSpeed = 0.7f;
        p1.speedMultiplier = 5.77000189f; p2.speedMultiplier = 5.77000189f;
        p1.hasCeiling = true; p2.hasCeiling = true;
        p1.floorY = 1305.f; p1.ceilingY = 1605.f;
        p2.floorY = 1305.f; p2.ceilingY = 1605.f;
        p1.x = 6025.f; p1.y = 1485.f; p1.onGround = true; p1.upsideDown = true;
        p2.x = 6025.f; p2.y = 1425.f; p2.onGround = true; p2.upsideDown = false;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f; cfg.beamWidth = 32; cfg.replanIntervalTicks = 2;
        ActivatedSet act1{}, act2{};
        PlanResult lp{};
        int tsr = 0, psf = 0;
        bool p1G = p1.onGround, p1D = p1.isDashing, p2G = p2.onGround, p2D = p2.isDashing;

        for (int tick = 0; tick < 240 * 3 && p1.alive && p2.alive && p1.x < 6390.f; ++tick) {
            int frame = tick * 2;
            std::vector<WorldObject> nb;
            for (auto o : w) {
                if (o.hitbox.maxX < p1.x - 150.f || o.hitbox.minX > p1.x + 500.f) continue;
                if (act1.contains(o.uniqueId)) o.alreadyActivated = true;
                if (act2.contains(o.uniqueId)) o.alreadyActivatedP2 = true;
                nb.push_back(o);
            }
            bool st = (p1.onGround != p1G) || (p1.isDashing != p1D)
                || (p2.onGround != p2G) || (p2.isDashing != p2D);
            bool fpU = !lp.survivedHorizon || lp.fallDoomed || lp.minClearance < 4.5f;
            bool fpC = (lp.precision240Hz || lp.minClearance < 8.f) && (tsr >= 2);
            int eff = fpU ? 1 : cfg.replanIntervalTicks;
            if (tsr == 0 || st || fpU || fpC || tsr >= eff) {
                lp = planner.plan(p1, nb, {}, cfg, &p2);
                psf = frame; tsr = 0;
            }
            int su = std::max(1, lp.stepProgressUnits);
            size_t idx = static_cast<size_t>(std::max(0, (frame - psf) / su));
            bool hold = (idx < lp.actionSchedule.size()) ? lp.actionSchedule[idx] : lp.holdButton;
            if (idx + 1 < lp.actionSchedule.size() && lp.actionSchedule[idx + 1] != hold) {
                tsr = std::max(tsr, eff - 1);
            }
            ++tsr; p1G = p1.onGround; p1D = p1.isDashing; p2G = p2.onGround; p2D = p2.isDashing;
            PhysicsSim::step(p1, hold, 1.f / 240.f, w, act1, 0.f, false);
            PhysicsSim::step(p2, hold, 1.f / 240.f, w, act2, 0.f, true);
        }
        assert(p1.alive && p2.alive && p1.x >= 6385.f
            && "AI must clear CraZy III X=6025..6390 Dual +-8 deg DashOrbs + 6275 gap + 6350 spike!");
    }

    std::cout << "[PASS] testPreMoveDashOrbAndCrazy3EntryV211\n";
}

void testAmethystOpeningAndUfoOrbPhysicsV212() {
    auto makeBox = [](int id, ObjectKind k, float cx, float cy, float w, float h, float rot = 0.f) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = k;
        o.rotationDeg = rot;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };

    // 1. Exact GD 2.2091 pushButton -> ringJump for UFO on PinkOrb at 60Hz AND 240Hz:
    //    Clicking while overlapping PinkOrb must fire PinkOrb (+240.9 u/s at 0.5x) immediately
    //    WITHOUT firing a phantom +378 u/s UFO hop first!
    {
        std::vector<WorldObject> objs{
            makeBox(9950, ObjectKind::PinkOrb, 299.f, 225.f, 27.f, 27.f)
        };
        SimState s60{};
        s60.x = 304.f; s60.y = 212.f; s60.vy = -170.f;
        s60.mode = PlayerMode::UFO; s60.playerSpeed = 0.7f; s60.speedMultiplier = 5.980002f;
        s60.hasCeiling = true; s60.floorY = 90.f; s60.ceilingY = 360.f;
        ActivatedSet a60{};
        PhysicsSim::step(s60, true, 1.f / 60.f, objs, a60, 0.f);
        assert(a60.contains(9950) && s60.y < 216.2f && s60.y > 215.2f && s60.vy < 220.f && s60.vy > 205.f
            && "UFO PinkOrb click at 60Hz must integrate +240.9 u/s (NOT phantom +378 u/s UFO hop)!");

        // 4x 240Hz ticks must match 1x 60Hz step tightly!
        SimState s240{};
        s240.x = 304.f; s240.y = 212.f; s240.vy = -170.f;
        s240.mode = PlayerMode::UFO; s240.playerSpeed = 0.7f; s240.speedMultiplier = 5.980002f;
        s240.hasCeiling = true; s240.floorY = 90.f; s240.ceilingY = 360.f;
        ActivatedSet a240{};
        for (int i = 0; i < 4; ++i) {
            PhysicsSim::step(s240, i == 0, 1.f / 240.f, objs, a240, 0.f);
        }
        assert(a240.contains(9950) && std::abs(s60.y - s240.y) < 0.15f && std::abs(s60.vy - s240.vy) < 1.0f
            && "60Hz and 240Hz UFO PinkOrb arcs must match within 0.15u!");
    }

    // 2. Exact GD 2.2091 playerTouchedRing (0x31f5a0): UFO/Ship/Wave/Swing NEVER buffer orbs on hold!
    //    Holding before touching PinkOrb must NOT trigger it when drifting into its hitbox.
    {
        std::vector<WorldObject> objs{
            makeBox(9951, ObjectKind::PinkOrb, 320.f, 225.f, 27.f, 27.f)
        };
        SimState st{};
        st.x = 290.f; st.y = 225.f; st.vy = 0.f; st.holding = true; st.jumpBuffered = true;
        st.mode = PlayerMode::UFO; st.playerSpeed = 0.7f; st.speedMultiplier = 5.980002f;
        st.hasCeiling = true; st.floorY = 90.f; st.ceilingY = 360.f;
        ActivatedSet act{};
        for (int i = 0; i < 30; ++i) {
            PhysicsSim::step(st, true, 1.f / 240.f, objs, act, 0.f);
        }
        assert(!act.contains(9951)
            && "UFO must NOT activate PinkOrb via buffered pre-hold (must press risingEdge inside orb)!");
    }

    // 3. Swing clicking YellowOrb must fire YellowOrb WITHOUT flipping Swing gravity!
    {
        std::vector<WorldObject> objs{
            makeBox(9952, ObjectKind::YellowOrb, 200.f, 220.f, 36.f, 36.f)
        };
        SimState st{};
        st.x = 200.f; st.y = 220.f; st.vy = -120.f; st.upsideDown = false;
        st.mode = PlayerMode::Swing; st.playerSpeed = 0.9f; st.speedMultiplier = 5.77000189f;
        st.hasCeiling = true; st.floorY = 90.f; st.ceilingY = 390.f;
        ActivatedSet act{};
        PhysicsSim::step(st, true, 1.f / 240.f, objs, act, 0.f);
        assert(act.contains(9952) && !st.upsideDown && st.vy > 300.f
            && "Swing clicking YellowOrb must NOT flip gravity before firing the orb!");
    }

    // 4. Full Amethyst (id=119550490) 0%-4% opening (Spider -> RedPad -> PortalUFO+PinkOrb+0.5x
    //    -> tight 345/375 spike tunnel -> PinkOrb 391 -> Mini/InvGrav -> GreenOrb 615 -> X=820):
    //    Must pass cleanly at 240Hz BOTH with clean memory AND with poisoned blind-sweep memory!
    {
        auto addSolid = [&](std::vector<WorldObject>& w, int& uid, float cx, float cy, float s = 1.f) {
            w.push_back(makeBox(uid++, ObjectKind::Solid, cx, cy, 30.f * s, 30.f * s));
        };
        auto addOrb = [&](std::vector<WorldObject>& w, int id, ObjectKind k, float cx, float cy, float s = 1.f) {
            w.push_back(makeBox(id, k, cx, cy, 36.f * s, 36.f * s));
        };
        auto addPortal = [&](std::vector<WorldObject>& w, int& uid, ObjectKind k, float cx, float cy, float bw, float bh, float sx = 1.f, float sy = 1.f) {
            w.push_back(makeBox(uid++, k, cx, cy, bw * sx, bh * sy));
        };
        auto addSpike8 = [&](std::vector<WorldObject>& w, int& uid, float cx, float cy, bool flipY = false, float s = 1.f) {
            w.push_back(makeBox(uid++, ObjectKind::Hazard, cx, cy + (flipY ? 3.f * s : -3.f * s), 6.f * s, 12.f * s));
        };
        auto addSpike103 = [&](std::vector<WorldObject>& w, int& uid, float cx, float cy, bool flipY = false, float s = 1.f) {
            w.push_back(makeBox(uid++, ObjectKind::Hazard, cx, cy + (flipY ? 1.5f * s : -1.5f * s), 6.f * s, 6.f * s));
        };
        auto addSaw = [&](std::vector<WorldObject>& w, int& uid, float cx, float cy, float r) {
            WorldObject o = makeBox(uid++, ObjectKind::Hazard, cx, cy, r * 2.f, r * 2.f);
            o.isCircle = true;
            w.push_back(o);
        };

        int uid = 9960;
        std::vector<WorldObject> w;
        for (float x : { 15.f, 45.f, 75.f, 105.f }) addSolid(w, uid, x, 135.f);
        w.push_back(makeBox(uid++, ObjectKind::RedPad, 165.f, 89.5f, 28.f, 6.f));
        addPortal(w, uid, ObjectKind::PortalUFO, 299.f, 225.f, 30.f, 90.f, 0.75f, 0.75f);
        addOrb(w, 192, ObjectKind::PinkOrb, 299.f, 225.f, 0.75f);
        addPortal(w, uid, ObjectKind::PortalSpeedSlow, 299.f, 225.f, 30.f, 85.f, 1.f, 1.f);
        addSpike103(w, uid, 316.5f, 283.5f, true);
        addSolid(w, uid, 330.f, 322.5f, 2.f);
        addSpike8(w, uid, 345.f, 200.f, false);
        addSpike8(w, uid, 345.f, 247.5f, true);
        addSolid(w, uid, 360.f, 155.f, 2.f);
        addSolid(w, uid, 360.f, 292.5f, 2.f);
        addSpike103(w, uid, 373.5f, 194.f, false);
        addSpike8(w, uid, 375.f, 247.5f, true);
        addSolid(w, uid, 390.f, 125.f, 2.f);
        addOrb(w, uid++, ObjectKind::PinkOrb, 391.f, 217.f, 0.5f);
        addSpike103(w, uid, 403.5f, 164.f, false);
        addSaw(w, uid, 419.f, 285.f, 13.f);
        addPortal(w, uid, ObjectKind::PortalMini, 431.f, 229.f, 30.f, 90.f, 0.25f, 0.25f);
        addPortal(w, uid, ObjectKind::PortalSpeedNormal, 435.f, 223.f, 40.f, 85.f, 0.5f, 0.5f);
        addPortal(w, uid, ObjectKind::PortalGravityInverse, 435.f, 229.f, 30.f, 90.f, 0.5f, 0.5f);
        addSpike8(w, uid, 465.f, 165.f, false);
        addSaw(w, uid, 465.f, 315.f, 23.f);
        addSolid(w, uid, 480.f, 120.f, 2.f);
        addPortal(w, uid, ObjectKind::PortalRegular, 491.f, 201.f, 30.f, 90.f, 0.25f, 0.25f);
        addPortal(w, uid, ObjectKind::PortalGravityNormal, 493.9f, 201.f, 30.f, 90.f, 0.5f, 0.5f);
        addSpike8(w, uid, 495.f, 165.f, false);
        addSpike8(w, uid, 525.f, 261.f, true);
        addSolid(w, uid, 540.f, 306.f, 2.f);
        addSpike103(w, uid, 555.f, 267.f, true);
        addSpike8(w, uid, 567.f, 209.f, false);
        addSaw(w, uid, 573.f, 151.f, 36.f);
        addSpike8(w, uid, 593.f, 199.f, false);
        addPortal(w, uid, ObjectKind::PortalSpeedSlow, 615.f, 225.f, 40.f, 85.f, 1.f, 1.f);
        addOrb(w, uid++, ObjectKind::GreenOrb, 615.f, 225.f, 1.f);
        addSpike103(w, uid, 616.5f, 267.f, true);
        addSolid(w, uid, 630.f, 306.f, 2.f);
        addSpike8(w, uid, 645.f, 229.f, true);
        addPortal(w, uid, ObjectKind::PortalMini, 653.f, 181.f, 30.f, 90.f, 0.5f, 0.5f);
        addSolid(w, uid, 658.f, 274.f, 2.f);
        addPortal(w, uid, ObjectKind::PortalSpeedNormal, 661.f, 179.f, 40.f, 85.f, 1.f, 1.f);
        addPortal(w, uid, ObjectKind::PortalGravityNormal, 661.f, 181.f, 30.f, 90.f, 0.75f, 0.75f);
        addSpike103(w, uid, 675.f, 231.f, true);
        addPortal(w, uid, ObjectKind::PortalRegular, 701.f, 211.f, 30.f, 90.f, 0.3f, 0.3f);
        addSpike8(w, uid, 705.f, 179.f, false);
        addPortal(w, uid, ObjectKind::PortalGravityInverse, 705.f, 211.f, 30.f, 90.f, 0.5f, 0.5f);
        addSolid(w, uid, 720.f, 134.f, 2.f);
        addSpike103(w, uid, 735.f, 171.f, false);
        w.push_back(makeBox(uid++, ObjectKind::Hazard, 735.f, 253.f, 14.4f, 7.2f));
        addSaw(w, uid, 735.f, 285.f, 33.f);
        addSpike8(w, uid, 779.f, 213.f, true, 1.2f);
        addSolid(w, uid, 810.f, 122.f, 2.f);
        addSpike8(w, uid, 825.f, 223.f, true);
        addSpike103(w, uid, 828.f, 164.f, false, 1.3f);
        addSpike8(w, uid, 855.f, 223.f, true);
        addSolid(w, uid, 855.f, 283.f, 3.f);

        for (bool poisonedMem : { false, true }) {
            LevelMemory mem;
            if (poisonedMem) {
                bool ok = mem.deserializeJson(
                    R"({"format":"gd-autopilot-mem-v4","danger":[[337.887,236.238,22,12,0],[357.018,103.5,22,10,0],[307.538,271.621,22,12,0],[296.001,346.5,22,2,0],[327.342,200.712,22,12,0],[352.458,226.883,22,2,0]],"safe":[],"traps":[[192,3,299.0,225.0]]})"
                );
                assert(ok && "LevelMemory must deserialize Amethyst v4 danger+trap snapshot!");
            }

            SimState s{};
            s.x = 0.f; s.y = 103.5f; s.mode = PlayerMode::Spider; s.onGround = true;
            s.hasCeiling = true; s.floorY = 90.f; s.ceilingY = 360.f;
            s.playerSpeed = 0.9f; s.speedMultiplier = 5.77000189f;

            LivePlanner planner;
            BotConfig cfg{};
            cfg.lookaheadSeconds = 1.55f;
            cfg.beamWidth = 32;
            cfg.replanIntervalTicks = 2;

            ActivatedSet act{};
            PlanResult lp{};
            int tsr = 0, psf = 0;
            bool prevG = s.onGround, prevUD = s.upsideDown, prevMini = s.mini;
            PlayerMode prevM = s.mode;

            for (int tick = 0; tick < 240 * 5 && s.alive && s.x < 820.f; ++tick) {
                int frame = tick * 2;
                bool st = (s.onGround != prevG) || (s.mode != prevM)
                    || (s.upsideDown != prevUD) || (s.mini != prevMini);
                bool fpU = !lp.survivedHorizon || lp.fallDoomed || lp.minClearance < 4.5f;
                bool fpC = (lp.precision240Hz || lp.minClearance < 8.f) && (tsr >= 2);
                int eff = fpU ? 1 : cfg.replanIntervalTicks;
                if (tsr == 0 || st || fpU || fpC || tsr >= eff) {
                    std::vector<WorldObject> nb;
                    float dist = std::max(320.f, PhysicsSim::horizontalSpeed(s) * (cfg.lookaheadSeconds + 0.18f));
                    for (auto o : w) {
                        if (o.hitbox.maxX < s.x - 150.f || o.hitbox.minX > s.x + dist) continue;
                        if (act.contains(o.uniqueId)) o.alreadyActivated = true;
                        nb.push_back(o);
                    }
                    MemorySlice ms{};
                    mem.queryWindow(s.x - 120.f, s.x + dist + 120.f, ms);
                    lp = planner.plan(s, nb, {}, cfg, nullptr, ms.empty() ? nullptr : &ms);
                    psf = frame;
                    tsr = 0;
                }
                int su = std::max(1, lp.stepProgressUnits);
                size_t idx = static_cast<size_t>(std::max(0, (frame - psf) / su));
                bool hold = (idx < lp.actionSchedule.size()) ? lp.actionSchedule[idx] : lp.holdButton;
                if (idx + 1 < lp.actionSchedule.size() && lp.actionSchedule[idx + 1] != hold) {
                    tsr = std::max(tsr, eff - 1);
                }
                ++tsr;
                prevG = s.onGround; prevUD = s.upsideDown; prevMini = s.mini; prevM = s.mode;
                if (s.mode == PlayerMode::Spider) {
                    assert(!s.upsideDown && !hold
                        && "Amethyst opening Spider must NEVER flip upside-down before entering PortalUFO!");
                }
                PhysicsSim::step(s, hold, 1.f / 240.f, w, act, 0.f);
            }

            assert(s.alive && s.x >= 820.f && act.contains(192)
                && "AI must clear Amethyst 0%-4% opening (RedPad -> PortalUFO+PinkOrb -> 345/375 tunnel -> GreenOrb -> X=820)!");
        }
    }

    std::cout << "[PASS] testAmethystOpeningAndUfoOrbPhysicsV212\n";
}

void testAmethystSpiderNoFlipUnderCeilingV213() {
    auto makeBox = [](int id, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };

    // 1. Grounded Spider walking under harmless 1-block ceiling (Amethyst X=15..105, Y=135):
    //    PhysicsSim must NOT emit fake non-overlapping overhead solid danger (< 18u) that causes
    //    LivePlanner to flip the Spider upside-down on tick 0!
    {
        std::vector<WorldObject> ceiling{
            makeBox(9980, ObjectKind::Solid, 15.f, 135.f, 30.f, 30.f),
            makeBox(9981, ObjectKind::Solid, 45.f, 135.f, 30.f, 30.f)
        };
        SimState st{};
        st.x = 15.f; st.y = 103.5f; st.mode = PlayerMode::Spider; st.onGround = true;
        st.hasCeiling = true; st.floorY = 90.f; st.ceilingY = 360.f;
        st.playerSpeed = 0.9f; st.speedMultiplier = 5.77000189f;
        ActivatedSet act{};
        StepMetrics m = PhysicsSim::step(st, false, 1.f / 240.f, ceiling, act, 0.f);
        assert(st.alive && !st.upsideDown && m.nearestHazardDist > 50.f
            && "Grounded Spider under a 1-block ceiling must NOT accumulate fake overhead danger!");
    }

    // 2. Exact real-GD Amethyst opening with RedPad (y=92.5, h=7 -> padHits=TRUE!) across BOTH
    //    narrow 30x90 AND real-GD 40x90 PortalUFO hitboxes: Spider must NEVER click or flip
    //    upside-down on any tick, enter PortalUFO upright, fire PinkOrb 192, and clear X=345..420!
    for (float ufoBaseW : { 30.f, 40.f }) {
        auto addSolid = [&](std::vector<WorldObject>& w, int& uid, float cx, float cy, float s = 1.f) {
            w.push_back(makeBox(uid++, ObjectKind::Solid, cx, cy, 30.f * s, 30.f * s));
        };
        auto addOrb = [&](std::vector<WorldObject>& w, int id, ObjectKind k, float cx, float cy, float s = 1.f) {
            w.push_back(makeBox(id, k, cx, cy, 36.f * s, 36.f * s));
        };
        auto addPortal = [&](std::vector<WorldObject>& w, int& uid, ObjectKind k, float cx, float cy, float bw, float bh, float sx = 1.f, float sy = 1.f) {
            w.push_back(makeBox(uid++, k, cx, cy, bw * sx, bh * sy));
        };
        auto addSpike8 = [&](std::vector<WorldObject>& w, int& uid, float cx, float cy, bool flipY = false, float s = 1.f) {
            w.push_back(makeBox(uid++, ObjectKind::Hazard, cx, cy + (flipY ? 3.f * s : -3.f * s), 6.f * s, 12.f * s));
        };
        auto addSpike103 = [&](std::vector<WorldObject>& w, int& uid, float cx, float cy, bool flipY = false, float s = 1.f) {
            w.push_back(makeBox(uid++, ObjectKind::Hazard, cx, cy + (flipY ? 1.5f * s : -1.5f * s), 6.f * s, 6.f * s));
        };
        auto addSaw = [&](std::vector<WorldObject>& w, int& uid, float cx, float cy, float r) {
            WorldObject o = makeBox(uid++, ObjectKind::Hazard, cx, cy, r * 2.f, r * 2.f);
            o.isCircle = true;
            w.push_back(o);
        };

        int uid = 9990;
        std::vector<WorldObject> w;
        for (float x : { 15.f, 45.f, 75.f, 105.f }) addSolid(w, uid, x, 135.f);
        w.push_back(makeBox(uid++, ObjectKind::RedPad, 165.f, 92.5f, 28.f, 7.f));
        addPortal(w, uid, ObjectKind::PortalUFO, 299.f, 225.f, ufoBaseW, 90.f, 0.75f, 0.75f);
        addOrb(w, 192, ObjectKind::PinkOrb, 299.f, 225.f, 0.75f);
        addPortal(w, uid, ObjectKind::PortalSpeedSlow, 299.f, 225.f, 30.f, 85.f, 1.f, 1.f);
        addSpike103(w, uid, 316.5f, 283.5f, true);
        addSolid(w, uid, 330.f, 322.5f, 2.f);
        addSpike8(w, uid, 345.f, 200.f, false);
        addSpike8(w, uid, 345.f, 247.5f, true);
        addSolid(w, uid, 360.f, 155.f, 2.f);
        addSolid(w, uid, 360.f, 292.5f, 2.f);
        addSpike103(w, uid, 373.5f, 194.f, false);
        addSpike8(w, uid, 375.f, 247.5f, true);
        addSolid(w, uid, 390.f, 125.f, 2.f);
        addOrb(w, uid++, ObjectKind::PinkOrb, 391.f, 217.f, 0.5f);
        addSpike103(w, uid, 403.5f, 164.f, false);
        addSaw(w, uid, 419.f, 285.f, 13.f);
        addPortal(w, uid, ObjectKind::PortalMini, 431.f, 229.f, 30.f, 90.f, 0.25f, 0.25f);
        addPortal(w, uid, ObjectKind::PortalSpeedNormal, 435.f, 223.f, 40.f, 85.f, 0.5f, 0.5f);
        addPortal(w, uid, ObjectKind::PortalGravityInverse, 435.f, 229.f, 30.f, 90.f, 0.5f, 0.5f);
        addSpike8(w, uid, 465.f, 165.f, false);
        addSaw(w, uid, 465.f, 315.f, 23.f);
        addSolid(w, uid, 480.f, 120.f, 2.f);

        SimState s{};
        s.x = 0.f; s.y = 103.5f; s.mode = PlayerMode::Spider; s.onGround = true;
        s.hasCeiling = true; s.floorY = 90.f; s.ceilingY = 360.f;
        s.playerSpeed = 0.9f; s.speedMultiplier = 5.77000189f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;
        cfg.replanIntervalTicks = 2;

        ActivatedSet act{};
        PlanResult lp{};
        int tsr = 0, psf = 0;
        bool prevG = s.onGround, prevUD = s.upsideDown, prevMini = s.mini;
        PlayerMode prevM = s.mode;
        bool enteredUfoUpright = false;

        for (int tick = 0; tick < 360 && s.alive && s.x < 420.f; ++tick) {
            int frame = tick * 2;
            bool st = (s.onGround != prevG) || (s.mode != prevM)
                || (s.upsideDown != prevUD) || (s.mini != prevMini);
            bool fpU = !lp.survivedHorizon || lp.fallDoomed || lp.minClearance < 4.5f;
            bool fpC = (lp.precision240Hz || lp.minClearance < 8.f) && (tsr >= 2);
            int eff = fpU ? 1 : cfg.replanIntervalTicks;
            if (tsr == 0 || st || fpU || fpC || tsr >= eff) {
                std::vector<WorldObject> nb;
                float dist = std::max(320.f, PhysicsSim::horizontalSpeed(s) * (cfg.lookaheadSeconds + 0.18f));
                for (auto o : w) {
                    if (o.hitbox.maxX < s.x - 150.f || o.hitbox.minX > s.x + dist) continue;
                    if (act.contains(o.uniqueId)) o.alreadyActivated = true;
                    nb.push_back(o);
                }
                lp = planner.plan(s, nb, {}, cfg);
                psf = frame;
                tsr = 0;
            }
            int su = std::max(1, lp.stepProgressUnits);
            size_t idx = static_cast<size_t>(std::max(0, (frame - psf) / su));
            bool hold = (idx < lp.actionSchedule.size()) ? lp.actionSchedule[idx] : lp.holdButton;
            if (idx + 1 < lp.actionSchedule.size() && lp.actionSchedule[idx + 1] != hold) {
                tsr = std::max(tsr, eff - 1);
            }
            ++tsr;
            prevG = s.onGround; prevUD = s.upsideDown; prevMini = s.mini; prevM = s.mode;
            if (s.mode == PlayerMode::Spider) {
                assert(!s.upsideDown && !hold
                    && "Real-GD Amethyst Spider must NEVER flip upside-down (zero Spider clicks before PortalUFO)!");
            }
            if (s.mode == PlayerMode::UFO && !enteredUfoUpright) {
                assert(!s.upsideDown && "Player must enter Amethyst PortalUFO right-side-up!");
                enteredUfoUpright = true;
            }
            PhysicsSim::step(s, hold, 1.f / 240.f, w, act, 0.f);
        }

        assert(s.alive && enteredUfoUpright && act.contains(192) && s.x >= 400.f
            && "Real-GD Amethyst opening must keep Spider upright, enter UFO upright, fire PinkOrb 192, and pass X=400!");
    }

    std::cout << "[PASS] testAmethystSpiderNoFlipUnderCeilingV213\n";
}

void testAdaptiveGameFpsAndDeathLearningV214() {
    auto makeBox = [](int id, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };

    // 1. Dynamic Game-FPS Adaptation (60Hz, 120Hz, 144Hz — NO forced 240Hz!):
    //    Verify LivePlanner matches the player's actual refresh rate in both Pass 1 & Pass 2,
    //    with exact float stepProgressUnitsF (zero phase drift on 144Hz = 3.333 progress units/frame!),
    //    and PracticeSolver quantizes fine sweeps to the matching frame step!
    {
        std::vector<WorldObject> spikes;
        int uid = 10100;
        // Tight spike gap that triggers Pass 2 precision planning
        spikes.push_back(makeBox(uid++, ObjectKind::Hazard, 240.f, kGroundFloorY + 12.f, 6.f, 12.f));
        spikes.push_back(makeBox(uid++, ObjectKind::Hazard, 270.f, kGroundFloorY + 12.f, 6.f, 12.f));

        SimState st{};
        st.x = 120.f; st.y = kGroundFloorY + 15.f; st.mode = PlayerMode::Cube; st.onGround = true;

        for (float targetFps : { 60.f, 120.f, 144.f }) {
            LivePlanner planner;
            BotConfig cfg{};
            cfg.matchGameFps = true;
            cfg.detectedGameFps = targetFps;
            cfg.lookaheadSeconds = 1.2f;
            cfg.beamWidth = 24;

            PlanResult plan = planner.plan(st, spikes, {}, cfg);
            assert(plan.survivedHorizon && "AI must survive spikes at native 60/120/144Hz!");
            assert(plan.plannedFps <= targetFps + 1.5f
                && "AI must NEVER force 240Hz above the player's game FPS when matchGameFps=true!");
            if (plan.precision240Hz) {
                assert(std::abs(plan.plannedFps - targetFps) < 1.5f
                    && "Precision pass must run at exact detected game FPS!");
                float expectedUnits = 480.0f / targetFps;
                assert(std::abs(plan.stepProgressUnitsF - expectedUnits) < 0.05f
                    && "stepProgressUnitsF must match exact 480/FPS for zero drift on 144Hz!");
            }

            // Full closed-loop run at native targetFps (1 decision per render frame, 240Hz physics!)
            SimState run = st;
            ActivatedSet act{};
            float const frameDur = 1.0f / targetFps;
            float accum = 0.f;
            bool hold = false;
            for (int tick = 0; tick < 240 * 2 && run.alive && run.x < 420.f; ++tick) {
                if (tick == 0 || accum >= frameDur - 1e-5f) {
                    accum = std::max(0.f, accum - frameDur);
                    PlanResult p = planner.plan(run, spikes, {}, cfg);
                    hold = p.holdButton;
                }
                PhysicsSim::step(run, hold, 1.f / 240.f, spikes, act, 0.f);
                accum += 1.f / 240.f;
            }
            assert(run.alive && run.x >= 400.f && "Closed-loop native-FPS AI must clear spikes at 60/120/144Hz!");
        }

        // Verify PracticeSolver quantizes shifts to 60Hz (step=8) and 144Hz (step=3) instead of 240Hz (step=2)!
        {
            PracticeSolver solver60;
            BotConfig cfg60{};
            cfg60.mode = BotMode::PracticeSolver;
            cfg60.matchGameFps = true;
            cfg60.detectedGameFps = 60.f;
            solver60.onRespawnAtCheckpoint(0);
            solver60.observeAppliedInput(200, true);
            solver60.observeAppliedInput(224, false);
            solver60.onPlayerDeath(300, 300.f, kGroundFloorY + 15.f, PlayerMode::Cube, cfg60);
            assert(std::string(solver60.activeStrategyName()) == "Cube fine"
                && "PracticeSolver at 60Hz must use native-FPS strategy name (not forced 240Hz)!");
            // First shift at 60Hz should be -8 (192..216), NOT -2 (198..222)!
            assert(solver60.decideInput(192).value_or(false) && !solver60.decideInput(190).value_or(true)
                && "PracticeSolver at 60Hz must shift jump by exact 1 native 60Hz frame (-8 progress units)!");
        }
    }

    // 2. Live AI & Hybrid Causal Death Learning (DeathLesson + approach credit assignment + auto-conquer):
    //    Simulate a 2-corridor Ship fork where BOTH upper (Y~285) and lower (Y~155) lanes look safe to
    //    the static scanner, then teach LevelMemory that the AI's first chosen lane killed it (e.g.
    //    hidden/invisible trigger hazard at X=420). On the VERY NEXT attempt, pure Live AI must steer
    //    into the alternate safe lane, survive past X=600, and automatically memorize safeWaypoints!
    {
        int uid = 10200;
        std::vector<WorldObject> world;
        // Realistic 2-corridor Ship fork (X=340..500, sealed floor & roof so ONLY 2 lanes exist):
        //   Lower lane: Y=135..195 (center ~165, 60u tall)
        //   Upper lane: Y=245..305 (center ~275, 60u tall)
        for (float x = 355.f; x <= 495.f; x += 30.f) {
            world.push_back(makeBox(uid++, ObjectKind::Solid, x, 105.f, 30.f, 30.f)); // seal below lower lane
            world.push_back(makeBox(uid++, ObjectKind::Solid, x, 120.f, 30.f, 30.f)); // lower floor (top=135)
            world.push_back(makeBox(uid++, ObjectKind::Solid, x, 210.f, 30.f, 30.f)); // divider bottom (bot=195)
            world.push_back(makeBox(uid++, ObjectKind::Solid, x, 230.f, 30.f, 30.f)); // divider top (top=245)
            world.push_back(makeBox(uid++, ObjectKind::Solid, x, 320.f, 30.f, 30.f)); // upper ceiling (bot=305)
            world.push_back(makeBox(uid++, ObjectKind::Solid, x, 350.f, 30.f, 30.f)); // seal above upper lane
            world.push_back(makeBox(uid++, ObjectKind::Solid, x, 380.f, 30.f, 30.f)); // seal to roof (Y=390)
        }

        SimState start{};
        start.x = 100.f; start.y = 220.f; start.vy = 0.f;
        start.mode = PlayerMode::Ship; start.onGround = false;
        start.hasCeiling = true; start.floorY = 90.f; start.ceilingY = 390.f;
        start.playerSpeed = 0.9f; start.speedMultiplier = 5.77000189f;

        BotConfig cfg{};
        cfg.mode = BotMode::LiveAI;
        cfg.matchGameFps = true;
        cfg.detectedGameFps = 120.f;
        cfg.lookaheadSeconds = 1.45f;
        cfg.beamWidth = 28;

        auto runAttempt = [&](LevelMemory const& mem, std::vector<TraceSample>& outTrace, float& outMidY) {
            LivePlanner planner;
            SimState s = start;
            ActivatedSet act{};
            outTrace.clear();
            outMidY = start.y;
            bool hold = false;
            for (int tick = 0; tick < 240 * 2 && s.alive && s.x < 620.f; ++tick) {
                if ((tick % 2) == 0) {
                    MemorySlice slice{};
                    mem.queryWindow(s.x - 120.f, s.x + 600.f, slice);
                    PlanResult p = planner.plan(s, world, {}, cfg, nullptr, slice.empty() ? nullptr : &slice);
                    hold = p.holdButton;
                }
                if ((tick % 6) == 0) {
                    outTrace.push_back(TraceSample{ s.x, s.y, tick * 2, hold, s.mode, s.upsideDown });
                }
                if (std::abs(s.x - 425.f) < 3.f) {
                    outMidY = s.y;
                }
                PhysicsSim::step(s, hold, 1.f / 240.f, world, act, 0.f);
            }
            return s.alive && s.x >= 600.f;
        };

        LevelMemory mem;
        std::vector<TraceSample> trace1;
        float lane1Y = 220.f;
        bool ok1 = runAttempt(mem, trace1, lane1Y);
        assert(ok1 && "Baseline Ship run must clear one of the two corridors!");
        bool const lane1WasUpper = (lane1Y > 220.f);

        // Teach Live AI that its chosen lane had an unexpected fatal obstacle at X=425, Y=lane1Y!
        std::vector<TraceSample> preDeathTrace;
        bool holdAt425 = false;
        for (auto const& ts : trace1) {
            if (ts.x <= 428.f) {
                preDeathTrace.push_back(ts);
                holdAt425 = ts.holding;
            }
        }
        mem.recordDeathWithTrace(425.f, lane1Y, PlayerMode::Ship, false, holdAt425, preDeathTrace);
        mem.recordDeathWithTrace(425.f, lane1Y, PlayerMode::Ship, false, holdAt425, preDeathTrace);
        assert(mem.deathLessonCount() == 1 && "Repeated deaths at same spot must reinforce a single DeathLesson!");

        // Verify v6 JSON serialization & deserialization preserves DeathLesson + approach trace!
        std::string savedJson = mem.serializeJson();
        assert(savedJson.find("gd-autopilot-mem-v6") != std::string::npos);
        LevelMemory reloaded;
        assert(reloaded.deserializeJson(savedJson) && reloaded.deathLessonCount() == 1);

        // Attempt 2: Pure Live AI armed with the reloaded DeathLesson MUST switch to the OTHER lane!
        std::vector<TraceSample> trace2;
        float lane2Y = 220.f;
        bool ok2 = runAttempt(reloaded, trace2, lane2Y);
        assert(ok2 && "Learned Ship run must still survive cleanly!");
        bool const lane2WasUpper = (lane2Y > 220.f);
        assert(lane2WasUpper != lane1WasUpper
            && "Live AI MUST learn from past DeathLesson and switch to the opposite safe corridor!");

        // Positive reinforcement: conquering past X=600 automatically memorizes safe waypoints!
        reloaded.recordConqueredRegion(trace2, 600.f, false);
        assert(reloaded.safeWaypointCount() > 0
            && "Conquering past a DeathLesson must automatically record safe bypass waypoints!");

        // Reverse-direction recordDoomedPath audit fix check (doomedX < forkX)
        std::vector<Vec2> revCrumbs{ { 600.f, 150.f }, { 500.f, 150.f }, { 400.f, 150.f }, { 300.f, 150.f } };
        LevelMemory revMem;
        revMem.recordDoomedPath(revCrumbs, 600.f, 300.f, 150.f);
        assert(revMem.dangerZoneCount() >= 3
            && "recordDoomedPath must backpropagate correctly in 2.2 Reverse (goingLeft) sections!");
    }

    std::cout << "[PASS] testAdaptiveGameFpsAndDeathLearningV214\n";
}

void testTriggerTouchDoorAndGeometricalDominatorV215() {
    auto makeBox = [](int id, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };

    // 1. Geometrical Dominator 84%-85% Moving Wall Door:
    //    UFO exits under a sawblade, MUST dip down toward a floor spike to touch the green switch
    //    (2 Touch-Triggered Move triggers sliding upper half +90u up & lower half -90u down over 0.40s),
    //    then fly cleanly through the opened gap in the vertical brick wall on Attempt #1!
    {
        int uid = 10400;
        std::vector<WorldObject> world;

        // Overhead sawblade at X=27480, Y=455 (forces UFO downward slightly after portal)
        WorldObject saw = makeBox(uid++, ObjectKind::Hazard, 27480.f, 455.f, 46.f, 46.f);
        saw.isCircle = true;
        world.push_back(saw);

        // Floor spike right beneath the green switch (X=27585, Y=216)
        world.push_back(makeBox(uid++, ObjectKind::Hazard, 27585.f, 216.f, 10.f, 16.f));

        // Green diamond switch at X=27585, Y=275: two Touch-Triggered Move triggers (ID 901)
        WorldObject swUp = makeBox(uid++, ObjectKind::TriggerTouch, 27585.f, 275.f, 32.f, 32.f);
        swUp.triggerActions[0] = TriggerAction{ 10, 0, +95, 350, 0, 0 };
        swUp.triggerActionCount = 1;
        world.push_back(swUp);

        WorldObject swDown = makeBox(uid++, ObjectKind::TriggerTouch, 27585.f, 275.f, 32.f, 32.f);
        swDown.triggerActions[0] = TriggerAction{ 11, 0, -95, 350, 0, 0 };
        swDown.triggerActionCount = 1;
        world.push_back(swDown);

        // Solid vertical brick barrier at X=27700 spanning floor Y=210 to ceiling Y=510 (NO gap unless opened!)
        for (float cy = 225.f; cy <= 345.f; cy += 30.f) {
            WorldObject b = makeBox(uid++, ObjectKind::Solid, 27700.f, cy, 30.f, 30.f);
            b.targetGroups[0] = 11;
            b.groupCount = 1;
            world.push_back(b);
        }
        for (float cy = 375.f; cy <= 495.f; cy += 30.f) {
            WorldObject b = makeBox(uid++, ObjectKind::Solid, 27700.f, cy, 30.f, 30.f);
            b.targetGroups[0] = 10;
            b.groupCount = 1;
            world.push_back(b);
        }

        SimState s{};
        s.x = 27420.f; s.y = 390.f; s.vy = 0.f;
        s.mode = PlayerMode::UFO; s.onGround = false;
        s.hasCeiling = true; s.floorY = 210.f; s.ceilingY = 510.f;
        s.playerSpeed = 0.9f; s.speedMultiplier = 5.77000189f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.mode = BotMode::LiveAI;
        cfg.matchGameFps = true;
        cfg.detectedGameFps = 240.f;
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;
        cfg.replanIntervalTicks = 2;

        ActivatedSet act{};
        PlanResult lp{};
        int tsr = 0, psf = 0;
        bool hold = false;

        // Track live world simulation (mirroring GD's real Move triggers once touched!)
        std::vector<WorldObject> liveWorld = world;
        bool sw1Hit = false, sw2Hit = false;
        float sw1Elapsed = 0.f, sw2Elapsed = 0.f;

        for (int tick = 0; tick < 240 * 2 && s.alive && s.x < 27810.f; ++tick) {
            int frame = tick * 2;

            // Update real world barrier positions once the switch has been touched (just like GD!)
            if (sw1Hit) sw1Elapsed += 1.f / 240.f;
            if (sw2Hit) sw2Elapsed += 1.f / 240.f;
            for (size_t i = 0; i < world.size(); ++i) {
                liveWorld[i] = world[i];
                if (act.contains(world[i].uniqueId)) liveWorld[i].alreadyActivated = true;
                if (world[i].groupCount > 0) {
                    if (world[i].targetGroups[0] == 10 && sw1Hit) {
                        float p = std::min(1.f, sw1Elapsed / 0.35f);
                        liveWorld[i].hitbox.minY += 95.f * p;
                        liveWorld[i].hitbox.maxY += 95.f * p;
                        liveWorld[i].vy = (sw1Elapsed < 0.35f) ? (95.f / 0.35f) : 0.f;
                    } else if (world[i].targetGroups[0] == 11 && sw2Hit) {
                        float p = std::min(1.f, sw2Elapsed / 0.35f);
                        liveWorld[i].hitbox.minY -= 95.f * p;
                        liveWorld[i].hitbox.maxY -= 95.f * p;
                        liveWorld[i].vy = (sw2Elapsed < 0.35f) ? (-95.f / 0.35f) : 0.f;
                    }
                }
            }

            if (tsr == 0 || tsr >= 2 || !lp.survivedHorizon) {
                // Pass live state with empty groupEffects (liveWorld already has real updated coords!)
                SimState planSt = s;
                planSt.groupEffectCount = 0;
                lp = planner.plan(planSt, liveWorld, {}, cfg);
                psf = frame;
                tsr = 0;
            }
            float stepUnitsF = std::max(1.f, lp.stepProgressUnitsF);
            size_t idx = static_cast<size_t>(std::max(0.f, static_cast<float>(frame - psf) / stepUnitsF));
            hold = (idx < lp.actionSchedule.size()) ? lp.actionSchedule[idx] : lp.holdButton;
            ++tsr;

            SimState stepSt = s;
            stepSt.groupEffectCount = 0;
            PhysicsSim::step(stepSt, hold, 1.f / 240.f, liveWorld, act, 0.f);
            s = stepSt;
            if (!sw1Hit && act.contains(swUp.uniqueId)) sw1Hit = true;
            if (!sw2Hit && act.contains(swDown.uniqueId)) sw2Hit = true;
        }

        assert(sw1Hit && sw2Hit
            && "AI MUST deliberately dip down to hit Geometrical Dominator 84% green Move-trigger switch!");
        assert(s.alive && s.x >= 27800.f
            && "AI MUST fly cleanly through the opened moving-wall barrier on Attempt #1!");
    }

    // 2. Touch Toggle Door (disable solid barrier) AND CustomRing TriggerOrb (click to disable barrier):
    {
        int uid = 10500;
        std::vector<WorldObject> world;
        WorldObject orb = makeBox(uid++, ObjectKind::TriggerOrb, 220.f, 145.f, 36.f, 36.f);
        orb.triggerActions[0] = TriggerAction{ 25, 0, 0, 0, 1, 0 };
        orb.triggerActionCount = 1;
        world.push_back(orb);

        // Tall unjumpable wall (Y=90..390) in group 25 — can ONLY be passed by clicking TriggerOrb!
        for (float cy = 105.f; cy <= 375.f; cy += 30.f) {
            WorldObject b = makeBox(uid++, ObjectKind::Solid, 340.f, cy, 30.f, 30.f);
            b.targetGroups[0] = 25;
            b.groupCount = 1;
            world.push_back(b);
        }

        SimState st{};
        st.x = 120.f; st.y = 145.f; st.vy = 0.f;
        st.mode = PlayerMode::Ship; st.onGround = false;
        st.hasCeiling = true; st.floorY = 90.f; st.ceilingY = 390.f;
        st.playerSpeed = 0.9f; st.speedMultiplier = 5.77000189f;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.4f;
        cfg.beamWidth = 28;
        PlanResult plan = planner.plan(st, world, {}, cfg);
        assert(plan.survivedHorizon
            && "LivePlanner MUST click CustomRing TriggerOrb (ID 1594) to disable a blocking Toggle barrier!");
    }

    std::cout << "[PASS] testTriggerTouchDoorAndGeometricalDominatorV215\n";
}

void testAll22MainLevelsGauntletV216() {
    // Comprehensive internal pre-release trial suite covering signature sections of ALL 22
    // official RobTop main levels (Stereo Madness -> Dash), executed with the EXACT v2.16.0
    // configured-Hz throttled replan cadence (15..40Hz) across 60Hz, 120Hz, 144Hz, and 240Hz,
    // while measuring real wall-clock replan time & CPU% @ 240Hz!
    struct TrialResult {
        int index = 0;
        std::string name;
        float targetHz = 240.f;
        bool passed = false;
        float reachedX = 0.f;
        float goalX = 0.f;
        float simSec = 0.f;
        int replans = 0;
        double planMs = 0.0;
    };

    auto mkBox = [](int id, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };
    auto mkSpike = [&](int id, float cx, float baseY, bool upsideDown = false) {
        // Exact GD spike inner hazard hitbox (6x12 centered 12u from base)
        float cy = upsideDown ? (baseY - 12.f) : (baseY + 12.f);
        return mkBox(id, ObjectKind::Hazard, cx, cy, 6.f, 12.f);
    };
    auto mkBlock = [&](int id, float cx, float cy) {
        return mkBox(id, ObjectKind::Solid, cx, cy, 30.f, 30.f);
    };
    auto mkSlope = [&](int id, float x0, float y0, float w, float h, int dir) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = ObjectKind::Slope;
        o.hitbox = Rect{ x0, y0, x0 + w, y0 + h };
        o.slopeDirection = dir;
        return o;
    };

    // Mirrors AutoPilotEngine::computeReplanIntervalTicks verbatim so the trial suite tests
    // the exact real-time throttled cadence shipped in the mod!
    auto trialReplanInterval = [](SimState const& st, PlanResult const& plan, bool hasValid, float activeFps) -> int {
        auto msToTicks = [activeFps](float ms) -> int {
            return std::max(1, static_cast<int>(std::lround((ms * 0.001f) * activeFps)));
        };
        bool const isWave = (st.mode == PlayerMode::Wave);
        bool const isShip = (st.mode == PlayerMode::Ship);
        bool const isUfoOrSwing = (st.mode == PlayerMode::UFO || st.mode == PlayerMode::Swing);
        bool const isRobotBoost = (st.mode == PlayerMode::Robot) && st.robotBoosting;
        bool const needsCrisp = !hasValid
            || !plan.survivedHorizon
            || plan.fallDoomed
            || plan.hasMovingObjects
            || plan.precision240Hz
            || (plan.minClearance < 8.f)
            || isWave
            || isRobotBoost
            || ((isShip || isUfoOrSwing) && plan.minClearance < 14.f);
        if (needsCrisp) return msToTicks(25.f);
        if (plan.minClearance > 20.f && st.playerSpeed <= 1.15f) return msToTicks(66.f);
        return msToTicks(40.f);
    };

    auto runTrial = [&](
        int levelNum,
        char const* levelName,
        float configuredHz,
        SimState startState,
        std::vector<WorldObject> const& baseWorld,
        float goalX,
        float maxSec,
        bool hasInteractiveDoors = false
    ) -> TrialResult {
        TrialResult tr{};
        tr.index = levelNum;
        tr.name = levelName;
        tr.targetHz = configuredHz;
        tr.goalX = goalX;

        LivePlanner planner;
        BotConfig cfg{};
        cfg.mode = BotMode::LiveAI;
        cfg.matchGameFps = true;
        cfg.detectedGameFps = configuredHz;
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;
        cfg.replanIntervalTicks = 2;

        SimState s = startState;
        SimState dual{};
        bool hasDual = false;
        ActivatedSet act{};
        ActivatedSet actDual{};

        // Optional real-world Move trigger tracker (for Geometrical Dominator moving doors)
        struct LiveDoorEff {
            int16_t groupId = 0;
            float moveX = 0.f;
            float moveY = 0.f;
            float durSec = 0.f;
            float elapsed = 0.f;
            bool disabled = false;
        };
        std::vector<LiveDoorEff> liveEffects;
        std::vector<WorldObject> liveWorld = baseWorld;
        std::vector<WorldObject> window;
        window.reserve(baseWorld.size());

        // Sort baseWorld by X once (just like LevelScanner!) so zero-copy spatial slicing is exercised!
        std::vector<WorldObject> sortedBase = baseWorld;
        std::sort(
            sortedBase.begin(), sortedBase.end(),
            [](WorldObject const& a, WorldObject const& b) { return a.hitbox.minX < b.hitbox.minX; }
        );

        float const simDt = 1.0f / configuredHz;
        float const progStepF = 480.0f / configuredHz;
        int const maxTicks = static_cast<int>(std::ceil(maxSec * configuredHz));

        PlanResult lp{};
        int tsr = 0;
        float planStartProg = 0.f;
        bool hold = false;
        bool prevGround = s.onGround;
        bool prevUp = s.upsideDown;
        bool prevMini = s.mini;
        bool prevDash = s.isDashing;
        PlayerMode prevMode = s.mode;
        bool prevDual = false;
        bool prevDualGround = true;
        int prevOrbId = 0;

        for (int tick = 0; tick < maxTicks && s.alive && s.x < goalX; ++tick) {
            float const prog = static_cast<float>(tick) * progStepF;

            // Update interactive world doors if present
            if (hasInteractiveDoors) {
                for (auto& ef : liveEffects) ef.elapsed += simDt;
                liveWorld.clear();
                for (auto const& bo : sortedBase) {
                    WorldObject o = bo;
                    if (act.contains(o.uniqueId)) o.alreadyActivated = true;
                    bool disabled = false;
                    if (o.groupCount > 0 && !liveEffects.empty()) {
                        for (auto const& ef : liveEffects) {
                            bool m = false;
                            for (uint8_t gi = 0; gi < o.groupCount; ++gi) {
                                if (o.targetGroups[gi] == ef.groupId) { m = true; break; }
                            }
                            if (!m) continue;
                            if (ef.disabled) { disabled = true; break; }
                            float p = (ef.durSec > 0.01f) ? std::min(1.f, ef.elapsed / ef.durSec) : 1.f;
                            o.hitbox.minX += ef.moveX * p;
                            o.hitbox.maxX += ef.moveX * p;
                            o.hitbox.minY += ef.moveY * p;
                            o.hitbox.maxY += ef.moveY * p;
                            if (ef.elapsed < ef.durSec && ef.durSec > 0.01f) {
                                o.vx += ef.moveX / ef.durSec;
                                o.vy += ef.moveY / ef.durSec;
                            }
                        }
                    }
                    if (!disabled) liveWorld.push_back(o);
                }
            }

            std::vector<WorldObject> const& activeWorld = hasInteractiveDoors ? liveWorld : sortedBase;

            // Detect orb entry edge (mirrors PlayLayer m_touchingRings)
            int curOrbId = 0;
            Rect const pBox = PhysicsSim::outerRect(s);
            for (auto const& o : activeWorld) {
                if (o.kind >= ObjectKind::YellowOrb && o.kind <= ObjectKind::TriggerOrb
                    && !o.alreadyActivated && !act.contains(o.uniqueId)
                    && pBox.intersects(o.hitbox)) {
                    curOrbId = o.uniqueId;
                    break;
                }
            }
            bool const enteredOrb = (curOrbId != 0 && curOrbId != prevOrbId);

            bool const stateTrans = (s.onGround != prevGround)
                || (s.mode != prevMode)
                || (s.upsideDown != prevUp)
                || (s.mini != prevMini)
                || (s.isDashing != prevDash)
                || (hasDual != prevDual)
                || (hasDual && (dual.onGround != prevDualGround));

            float const curStepF = std::max(1.f, lp.stepProgressUnitsF);
            size_t const curIdx = static_cast<size_t>(std::max(0.f, (prog - planStartProg) / curStepF));
            bool const hasValid = lp.survivedHorizon && !lp.fallDoomed
                && !lp.actionSchedule.empty() && (curIdx < lp.actionSchedule.size());
            bool const schedLow = lp.actionSchedule.empty() || (curIdx + 4 >= lp.actionSchedule.size());
            int const effInterval = trialReplanInterval(s, lp, hasValid, configuredHz);

            if (tsr == 0 || stateTrans || enteredOrb || schedLow || tsr >= effInterval) {
                float const lookDist = std::max(340.f, PhysicsSim::horizontalSpeed(s) * (cfg.lookaheadSeconds + 0.25f));
                float const minX = s.x - 120.f;
                float const maxX = s.x + lookDist;
                window.clear();
                for (auto const& o : activeWorld) {
                    if (o.hitbox.maxX < minX || o.hitbox.minX > maxX) continue;
                    WorldObject wo = o;
                    if (!wo.isMultiActivate && act.contains(wo.uniqueId)) wo.alreadyActivated = true;
                    if (hasDual && !wo.isMultiActivate && actDual.contains(wo.uniqueId)) wo.alreadyActivatedP2 = true;
                    window.push_back(wo);
                }
                SimState planSt = s;
                if (hasInteractiveDoors) planSt.groupEffectCount = 0;

                auto const t0 = std::chrono::steady_clock::now();
                lp = planner.plan(planSt, window, {}, cfg, hasDual ? &dual : nullptr);
                auto const t1 = std::chrono::steady_clock::now();
                tr.planMs += std::chrono::duration<double, std::milli>(t1 - t0).count();
                ++tr.replans;
                planStartProg = prog;
                tsr = 0;
            }

            float const stepF = std::max(1.f, lp.stepProgressUnitsF);
            size_t const idx = static_cast<size_t>(std::max(0.f, (prog - planStartProg) / stepF));
            if (idx < lp.actionSchedule.size()) {
                hold = lp.actionSchedule[idx];
                bool const contFlight = (s.mode == PlayerMode::Ship
                    || s.mode == PlayerMode::Wave
                    || s.mode == PlayerMode::Swing);
                int const minEdge = std::max(1, static_cast<int>(std::lround(0.020f * configuredHz)));
                if (!contFlight && tsr >= minEdge && idx + 1 < lp.actionSchedule.size()
                    && lp.actionSchedule[idx + 1] != hold) {
                    tsr = std::max(tsr, effInterval - 1);
                }
            } else {
                hold = lp.holdButton;
            }
            ++tsr;

            prevGround = s.onGround;
            prevUp = s.upsideDown;
            prevMini = s.mini;
            prevDash = s.isDashing;
            prevMode = s.mode;
            prevDual = hasDual;
            prevDualGround = hasDual ? dual.onGround : true;
            prevOrbId = curOrbId;

            SimState stepSt = s;
            if (hasInteractiveDoors) stepSt.groupEffectCount = 0;
            StepMetrics m1 = PhysicsSim::step(stepSt, hold, simDt, activeWorld, act, 0.f, false);
            if (hasInteractiveDoors && stepSt.groupEffectCount > 0) {
                for (uint8_t gi = 0; gi < stepSt.groupEffectCount; ++gi) {
                    auto const& ge = stepSt.groupEffects[gi];
                    liveEffects.push_back(LiveDoorEff{
                        ge.groupId,
                        static_cast<float>(ge.moveX),
                        static_cast<float>(ge.moveY),
                        static_cast<float>(ge.durationMs) * 0.001f,
                        0.f,
                        ge.disabled != 0
                    });
                }
                stepSt.groupEffectCount = 0;
            }
            s = stepSt;

            if (hasDual) {
                StepMetrics m2 = PhysicsSim::step(dual, hold, simDt, activeWorld, actDual, 0.f, true);
                if (!dual.alive) s.alive = false;
                if (s.alive && s.mode == dual.mode) {
                    if (m1.flippedGravity && !m2.flippedGravity && dual.upsideDown == s.upsideDown) {
                        dual.upsideDown = !dual.upsideDown;
                        dual.vy *= 0.5f;
                        dual.onGround = false;
                    } else if (m2.flippedGravity && !m1.flippedGravity && s.upsideDown == dual.upsideDown) {
                        s.upsideDown = !s.upsideDown;
                        s.vy *= 0.5f;
                        s.onGround = false;
                    }
                }
                if (m1.exitedDualPortal || m2.exitedDualPortal) hasDual = false;
            } else if (m1.enteredDualPortal && s.alive) {
                hasDual = true;
                dual = s;
                dual.upsideDown = !s.upsideDown;
                dual.vy = 0.f;
                dual.onGround = false;
                actDual = act;
            }

            tr.simSec += simDt;
        }

        tr.reachedX = s.x;
        tr.passed = s.alive && (s.x >= goalX);
        return tr;
    };

    auto makeStart = [](PlayerMode mode = PlayerMode::Cube, float speed = 0.9f, float mult = 5.77000189f) {
        SimState st{};
        st.x = 0.f;
        st.y = kGroundFloorY + 15.f;
        st.mode = mode;
        st.floorY = kGroundFloorY;
        st.onGround = (mode == PlayerMode::Cube || mode == PlayerMode::Robot
            || mode == PlayerMode::Ball || mode == PlayerMode::Spider);
        st.playerSpeed = speed;
        st.speedMultiplier = mult;
        if (mode == PlayerMode::Ship || mode == PlayerMode::Wave
            || mode == PlayerMode::UFO || mode == PlayerMode::Swing) {
            st.y = kGroundFloorY + 150.f;
            st.hasCeiling = true;
            st.ceilingY = kGroundFloorY + 300.f;
            st.onGround = false;
        }
        return st;
    };

    std::vector<TrialResult> results;
    results.reserve(22);

    // 01. Stereo Madness (240Hz): Triple spike -> stair blocks -> Ship tunnel -> final triple spike
    {
        int id = 20100;
        std::vector<WorldObject> w;
        // Triple spike
        w.push_back(mkSpike(id++, 255.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 285.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 315.f, kGroundFloorY));
        // Classic 3-step block stairs over spikes
        w.push_back(mkBlock(id++, 475.f, kGroundFloorY + 15.f));
        w.push_back(mkBlock(id++, 615.f, kGroundFloorY + 45.f));
        w.push_back(mkSpike(id++, 545.f, kGroundFloorY));
        w.push_back(mkBlock(id++, 765.f, kGroundFloorY + 75.f));
        w.push_back(mkSpike(id++, 695.f, kGroundFloorY));
        // Ship portal + Ship pillars
        w.push_back(mkBox(id++, ObjectKind::PortalShip, 960.f, kGroundFloorY + 95.f, 36.f, 160.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1180.f, kGroundFloorY + 245.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1360.f, kGroundFloorY + 55.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1540.f, kGroundFloorY + 240.f, 40.f, 120.f));
        // Back to Cube + final triple spike
        w.push_back(mkBox(id++, ObjectKind::PortalCube, 1710.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkSpike(id++, 2050.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 2080.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 2110.f, kGroundFloorY));
        results.push_back(runTrial(1, "Stereo Madness", 240.f, makeStart(), w, 2260.f, 9.5f));
    }

    // 02. Back On Track (60Hz): Yellow/Pink Pads staircase over spikes -> Ship corridor
    {
        int id = 20200;
        std::vector<WorldObject> w;
        w.push_back(mkBox(id++, ObjectKind::YellowPad, 220.f, kGroundFloorY + 4.f, 28.f, 8.f));
        for (float x = 270.f; x <= 390.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::Solid, 470.f, kGroundFloorY + 45.f, 120.f, 30.f));
        w.push_back(mkBox(id++, ObjectKind::PinkPad, 515.f, kGroundFloorY + 64.f, 28.f, 8.f));
        for (float x = 550.f; x <= 595.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::Solid, 675.f, kGroundFloorY + 75.f, 120.f, 30.f));
        w.push_back(mkBox(id++, ObjectKind::PortalShip, 880.f, kGroundFloorY + 120.f, 36.f, 190.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1110.f, kGroundFloorY + 150.f, 40.f, 70.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1340.f, kGroundFloorY + 245.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1550.f, kGroundFloorY + 55.f, 40.f, 110.f));
        results.push_back(runTrial(2, "Back On Track", 60.f, makeStart(), w, 1740.f, 7.5f));
    }

    // 03. Polargeist (144Hz): Signature Yellow Orb chain over spike pit -> elevated platform
    {
        int id = 20300;
        std::vector<WorldObject> w;
        w.push_back(mkSpike(id++, 210.f, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::Solid, 330.f, kGroundFloorY + 15.f, 90.f, 30.f));
        for (float x = 395.f; x <= 685.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::YellowOrb, 470.f, kGroundFloorY + 95.f, 36.f, 36.f));
        w.push_back(mkBox(id++, ObjectKind::YellowOrb, 595.f, kGroundFloorY + 125.f, 36.f, 36.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 785.f, kGroundFloorY + 105.f, 160.f, 30.f));
        w.push_back(mkSpike(id++, 800.f, kGroundFloorY + 120.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1020.f, kGroundFloorY + 45.f, 120.f, 30.f));
        w.push_back(mkSpike(id++, 1230.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 1260.f, kGroundFloorY));
        results.push_back(runTrial(3, "Polargeist", 144.f, makeStart(), w, 1420.f, 6.5f));
    }

    // 04. Dry Out (240Hz): Upside-down gravity flip Cube onto ceiling + inverted spike jumps -> flip back
    {
        int id = 20400;
        std::vector<WorldObject> w;
        w.push_back(mkBox(id++, ObjectKind::YellowPad, 200.f, kGroundFloorY + 4.f, 28.f, 8.f));
        w.push_back(mkBox(id++, ObjectKind::PortalGravityInverse, 290.f, kGroundFloorY + 115.f, 36.f, 120.f));
        // Ceiling runway at Y=330..360
        w.push_back(mkBox(id++, ObjectKind::Solid, 680.f, kGroundFloorY + 255.f, 720.f, 30.f));
        w.push_back(mkSpike(id++, 530.f, kGroundFloorY + 240.f, true));
        w.push_back(mkSpike(id++, 760.f, kGroundFloorY + 240.f, true));
        w.push_back(mkSpike(id++, 790.f, kGroundFloorY + 240.f, true));
        // Restore normal gravity
        w.push_back(mkBox(id++, ObjectKind::PortalGravityNormal, 1010.f, kGroundFloorY + 195.f, 36.f, 130.f));
        w.push_back(mkSpike(id++, 1260.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 1290.f, kGroundFloorY));
        results.push_back(runTrial(4, "Dry Out", 240.f, makeStart(), w, 1460.f, 6.5f));
    }

    // 05. Base After Base (60Hz): Elevated block drops over floor spikes (fall-vision!) -> Ship weave
    {
        int id = 20500;
        std::vector<WorldObject> w;
        w.push_back(mkBox(id++, ObjectKind::YellowPad, 190.f, kGroundFloorY + 4.f, 28.f, 8.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 340.f, kGroundFloorY + 75.f, 120.f, 30.f));
        for (float x = 250.f; x <= 790.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::Solid, 530.f, kGroundFloorY + 105.f, 120.f, 30.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 720.f, kGroundFloorY + 45.f, 120.f, 30.f));
        w.push_back(mkBox(id++, ObjectKind::PortalShip, 930.f, kGroundFloorY + 120.f, 36.f, 190.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1140.f, kGroundFloorY + 245.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1340.f, kGroundFloorY + 55.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1540.f, kGroundFloorY + 235.f, 40.f, 130.f));
        results.push_back(runTrial(5, "Base After Base", 60.f, makeStart(), w, 1740.f, 7.5f));
    }

    // 06. Can't Let Go (120Hz): Signature upside-down stepped block jumps with ceiling spikes
    {
        int id = 20600;
        std::vector<WorldObject> w;
        w.push_back(mkBox(id++, ObjectKind::PortalGravityInverse, 160.f, kGroundFloorY + 60.f, 36.f, 120.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 380.f, kGroundFloorY + 255.f, 300.f, 30.f));
        w.push_back(mkSpike(id++, 410.f, kGroundFloorY + 240.f, true));
        w.push_back(mkBox(id++, ObjectKind::Solid, 670.f, kGroundFloorY + 225.f, 180.f, 30.f));
        w.push_back(mkSpike(id++, 685.f, kGroundFloorY + 210.f, true));
        w.push_back(mkBox(id++, ObjectKind::Solid, 920.f, kGroundFloorY + 255.f, 220.f, 30.f));
        w.push_back(mkBox(id++, ObjectKind::PortalGravityNormal, 1020.f, kGroundFloorY + 195.f, 36.f, 130.f));
        w.push_back(mkSpike(id++, 1270.f, kGroundFloorY));
        results.push_back(runTrial(6, "Can't Let Go", 120.f, makeStart(), w, 1460.f, 6.5f));
    }

    // 07. Jumper (240Hz): Signature Upside-Down Ship tunnel -> Normal Ship -> Cube spikes
    {
        int id = 20700;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Ship);
        w.push_back(mkBox(id++, ObjectKind::PortalGravityInverse, 140.f, kGroundFloorY + 150.f, 36.f, 220.f));
        // Upside-down Ship tunnel pillars
        w.push_back(mkBox(id++, ObjectKind::Solid, 380.f, kGroundFloorY + 55.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 590.f, kGroundFloorY + 245.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 810.f, kGroundFloorY + 60.f, 40.f, 120.f));
        w.push_back(mkBox(id++, ObjectKind::PortalGravityNormal, 990.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1220.f, kGroundFloorY + 245.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::PortalCube, 1400.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkSpike(id++, 1740.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 1770.f, kGroundFloorY));
        results.push_back(runTrial(7, "Jumper", 240.f, st, w, 1950.f, 8.0f));
    }

    // 08. Time Machine (144Hz): Triple-spike gauntlet -> Gravity-flip Ship
    {
        int id = 20800;
        std::vector<WorldObject> w;
        // Three signature triple spikes in a row!
        for (float base : { 250.f, 540.f, 830.f }) {
            w.push_back(mkSpike(id++, base, kGroundFloorY));
            w.push_back(mkSpike(id++, base + 30.f, kGroundFloorY));
            w.push_back(mkSpike(id++, base + 60.f, kGroundFloorY));
        }
        w.push_back(mkBox(id++, ObjectKind::PortalShip, 1080.f, kGroundFloorY + 120.f, 36.f, 180.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1300.f, kGroundFloorY + 245.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::PortalGravityInverse, 1460.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1690.f, kGroundFloorY + 60.f, 40.f, 120.f));
        results.push_back(runTrial(8, "Time Machine", 144.f, makeStart(), w, 1880.f, 7.8f));
    }

    // 09. Cycles (240Hz): Signature Ball corridor with rhythmic floor/ceiling spikes
    {
        int id = 20900;
        std::vector<WorldObject> w;
        // Opening triple spike into Ball portal
        w.push_back(mkSpike(id++, 240.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 270.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 300.f, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::PortalBall, 460.f, kGroundFloorY + 120.f, 36.f, 180.f));
        // Ball corridor ceiling at Y=300 (floor Y=90)
        w.push_back(mkBox(id++, ObjectKind::Solid, 1180.f, kGroundFloorY + 225.f, 1400.f, 30.f));
        // Floor spikes -> must flip to ceiling
        for (float x = 670.f; x <= 790.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        // Ceiling spikes -> must flip back to floor
        for (float x = 980.f; x <= 1100.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 210.f, true));
        // Floor spikes again -> flip to ceiling
        for (float x = 1310.f; x <= 1430.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        results.push_back(runTrial(9, "Cycles", 240.f, makeStart(), w, 1640.f, 7.0f));
    }

    // 10. xStep (120Hz): Blue Gravity Orb + Yellow Orb chain -> Ship -> Ball
    {
        int id = 21000;
        std::vector<WorldObject> w;
        // Floor spikes with Blue Orb -> ceiling platform -> Yellow Orb -> normal landing
        for (float x = 230.f; x <= 440.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::BlueOrb, 285.f, kGroundFloorY + 75.f, 36.f, 36.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 520.f, kGroundFloorY + 225.f, 300.f, 30.f));
        w.push_back(mkSpike(id++, 530.f, kGroundFloorY + 210.f, true));
        w.push_back(mkBox(id++, ObjectKind::PortalGravityNormal, 740.f, kGroundFloorY + 150.f, 36.f, 180.f));
        w.push_back(mkBox(id++, ObjectKind::PortalShip, 920.f, kGroundFloorY + 120.f, 36.f, 180.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1140.f, kGroundFloorY + 235.f, 40.f, 130.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1360.f, kGroundFloorY + 65.f, 40.f, 130.f));
        results.push_back(runTrial(10, "xStep", 120.f, makeStart(), w, 1560.f, 6.8f));
    }

    // 11. Clutterfunk (240Hz): Mini Cube hops -> Mini Ship tight pillars -> Mini Ball
    {
        int id = 21100;
        std::vector<WorldObject> w;
        w.push_back(mkBox(id++, ObjectKind::PortalMini, 140.f, kGroundFloorY + 60.f, 36.f, 120.f));
        w.push_back(mkSpike(id++, 290.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 320.f, kGroundFloorY));
        w.push_back(mkBlock(id++, 470.f, kGroundFloorY + 15.f));
        w.push_back(mkSpike(id++, 590.f, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::PortalShip, 730.f, kGroundFloorY + 120.f, 36.f, 180.f));
        // Tight Mini Ship alternating gates (90u openings)
        w.push_back(mkBox(id++, ObjectKind::Solid, 960.f, kGroundFloorY + 245.f, 36.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 960.f, kGroundFloorY + 45.f, 36.f, 90.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1200.f, kGroundFloorY + 260.f, 36.f, 80.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1200.f, kGroundFloorY + 65.f, 36.f, 130.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1440.f, kGroundFloorY + 225.f, 36.f, 150.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1440.f, kGroundFloorY + 35.f, 36.f, 70.f));
        results.push_back(runTrial(11, "Clutterfunk", 240.f, makeStart(), w, 1650.f, 7.2f));
    }

    // 12. Theory of Everything (60Hz): First UFO pillars -> Mini UFO tight gates
    {
        int id = 21200;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::UFO);
        // Classic stepped UFO pipes
        w.push_back(mkBox(id++, ObjectKind::Solid, 310.f, kGroundFloorY + 55.f, 36.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 310.f, kGroundFloorY + 255.f, 36.f, 90.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 540.f, kGroundFloorY + 35.f, 36.f, 70.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 540.f, kGroundFloorY + 235.f, 36.f, 130.f));
        w.push_back(mkBox(id++, ObjectKind::PortalMini, 740.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 960.f, kGroundFloorY + 65.f, 36.f, 130.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 960.f, kGroundFloorY + 260.f, 36.f, 80.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1200.f, kGroundFloorY + 40.f, 36.f, 80.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1200.f, kGroundFloorY + 235.f, 36.f, 130.f));
        results.push_back(runTrial(12, "Theory of Everything", 60.f, st, w, 1420.f, 6.5f));
    }

    // 13. Electroman Adventures (144Hz): Breakable blocks + Mini Ship + UFO gates
    {
        int id = 21300;
        std::vector<WorldObject> w;
        // Breakable stair blocks over spikes
        w.push_back(mkBox(id++, ObjectKind::Breakable, 240.f, kGroundFloorY + 15.f, 30.f, 30.f));
        w.push_back(mkSpike(id++, 320.f, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::Breakable, 420.f, kGroundFloorY + 45.f, 60.f, 30.f));
        w.push_back(mkBox(id++, ObjectKind::PortalMini, 560.f, kGroundFloorY + 90.f, 36.f, 140.f));
        w.push_back(mkBox(id++, ObjectKind::PortalShip, 630.f, kGroundFloorY + 120.f, 36.f, 180.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 870.f, kGroundFloorY + 240.f, 36.f, 120.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1080.f, kGroundFloorY + 60.f, 36.f, 120.f));
        w.push_back(mkBox(id++, ObjectKind::PortalUFO, 1250.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1480.f, kGroundFloorY + 55.f, 36.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1480.f, kGroundFloorY + 255.f, 36.f, 90.f));
        results.push_back(runTrial(13, "Electroman Adventures", 144.f, makeStart(), w, 1680.f, 7.2f));
    }

    // 14. Clubstep (240Hz): Demon Ship spike tunnel -> Upside-down Mini Ship -> UFO
    {
        int id = 21400;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Ship);
        // Narrow spiked Demon Ship corridor (78u vertical clear gap)
        for (float x = 220.f; x <= 680.f; x += 60.f) {
            w.push_back(mkBox(id++, ObjectKind::Solid, x, kGroundFloorY + 45.f, 30.f, 90.f));
            w.push_back(mkSpike(id++, x, kGroundFloorY + 90.f));
            w.push_back(mkBox(id++, ObjectKind::Solid, x, kGroundFloorY + 255.f, 30.f, 90.f));
            w.push_back(mkSpike(id++, x, kGroundFloorY + 210.f, true));
        }
        w.push_back(mkBox(id++, ObjectKind::PortalMini, 820.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::PortalGravityInverse, 890.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1120.f, kGroundFloorY + 60.f, 36.f, 120.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1120.f, kGroundFloorY + 255.f, 36.f, 90.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1340.f, kGroundFloorY + 40.f, 36.f, 80.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1340.f, kGroundFloorY + 235.f, 36.f, 130.f));
        results.push_back(runTrial(14, "Clubstep", 240.f, st, w, 1540.f, 6.8f));
    }

    // 15. Electrodynamix (240Hz): 2x -> 3x Fast Mini Ship razor corridor (signature 70%!)
    {
        int id = 21500;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Ship, 1.1f, 5.87f); // 2x speed
        w.push_back(mkBox(id++, ObjectKind::PortalMini, 160.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::PortalSpeedFaster, 230.f, kGroundFloorY + 150.f, 36.f, 220.f)); // 3x speed!
        // Alternating 3x Mini Ship tight gates (84u gaps)
        w.push_back(mkBox(id++, ObjectKind::Solid, 540.f, kGroundFloorY + 50.f, 36.f, 100.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 540.f, kGroundFloorY + 242.f, 36.f, 116.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 860.f, kGroundFloorY + 75.f, 36.f, 150.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 860.f, kGroundFloorY + 267.f, 36.f, 66.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1180.f, kGroundFloorY + 40.f, 36.f, 80.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1180.f, kGroundFloorY + 232.f, 36.f, 136.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1500.f, kGroundFloorY + 65.f, 36.f, 130.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1500.f, kGroundFloorY + 257.f, 36.f, 86.f));
        results.push_back(runTrial(15, "Electrodynamix", 240.f, st, w, 1760.f, 5.8f));
    }

    // 16. Hexagon Force (144Hz): Slopes over spikes -> Symmetric/Asymmetric Dual Cube -> Solo
    {
        int id = 21600;
        std::vector<WorldObject> w;
        // Uphill 45-deg slope over spikes
        w.push_back(mkSlope(id++, 200.f, kGroundFloorY, 60.f, 60.f, 0));
        w.push_back(mkBox(id++, ObjectKind::Solid, 290.f, kGroundFloorY + 45.f, 60.f, 30.f));
        w.push_back(mkSpike(id++, 370.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 400.f, kGroundFloorY));
        // Dual Portal with ceiling at Y=300
        w.push_back(mkBox(id++, ObjectKind::PortalDual, 560.f, kGroundFloorY + 120.f, 36.f, 180.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1080.f, kGroundFloorY + 225.f, 1000.f, 30.f));
        // Paired floor + ceiling spikes in Dual Cube
        w.push_back(mkSpike(id++, 820.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 820.f, kGroundFloorY + 210.f, true));
        w.push_back(mkSpike(id++, 1100.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 1100.f, kGroundFloorY + 210.f, true));
        w.push_back(mkBox(id++, ObjectKind::PortalSolo, 1340.f, kGroundFloorY + 120.f, 36.f, 180.f));
        results.push_back(runTrial(16, "Hexagon Force", 144.f, makeStart(), w, 1520.f, 6.8f));
    }

    // 17. Blast Processing (240Hz): Signature 1x Wave -> 2x Wave corridor -> Dual Wave
    {
        int id = 21700;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Wave);
        // Classic Blast Processing diagonal Wave zig-zag (clean 100u vertical corridor)
        w.push_back(mkBox(id++, ObjectKind::Solid, 300.f, kGroundFloorY + 250.f, 40.f, 100.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 500.f, kGroundFloorY + 55.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 700.f, kGroundFloorY + 245.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::PortalSpeedFast, 860.f, kGroundFloorY + 150.f, 36.f, 220.f)); // 2x
        w.push_back(mkBox(id++, ObjectKind::Solid, 1100.f, kGroundFloorY + 55.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1340.f, kGroundFloorY + 245.f, 40.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::PortalDual, 1520.f, kGroundFloorY + 150.f, 36.f, 220.f));
        // Symmetric center diamond for Dual Wave (both waves split around center)
        w.push_back(mkBox(id++, ObjectKind::Solid, 1760.f, kGroundFloorY + 150.f, 50.f, 70.f));
        results.push_back(runTrial(17, "Blast Processing", 240.f, st, w, 1980.f, 7.2f));
    }

    // 18. Theory of Everything 2 (240Hz): 0.5x Upside-Down BlueOrb (77%!) -> Tight 80% Ship squeeze
    {
        int id = 21800;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Cube, 0.7f, 5.98f); // 0.5x slow speed
        st.upsideDown = true;
        st.y = kGroundFloorY + 225.f;
        st.onGround = true;
        // Ceiling start runway (upside down) -> drop off into BlueOrb to flip down onto safe floor!
        w.push_back(mkBox(id++, ObjectKind::Solid, 90.f, kGroundFloorY + 255.f, 220.f, 30.f));
        w.push_back(mkBox(id++, ObjectKind::BlueOrb, 255.f, kGroundFloorY + 245.f, 36.f, 36.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 480.f, kGroundFloorY + 15.f, 260.f, 30.f));
        // Speed up to 1x + Ship portal -> ToE2 80% narrow diagonal Ship pillars!
        w.push_back(mkBox(id++, ObjectKind::PortalSpeedNormal, 560.f, kGroundFloorY + 105.f, 36.f, 160.f));
        w.push_back(mkBox(id++, ObjectKind::PortalShip, 630.f, kGroundFloorY + 120.f, 36.f, 180.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 870.f, kGroundFloorY + 45.f, 36.f, 90.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 870.f, kGroundFloorY + 235.f, 36.f, 130.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1110.f, kGroundFloorY + 70.f, 36.f, 140.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1110.f, kGroundFloorY + 260.f, 36.f, 80.f));
        results.push_back(runTrial(18, "Theory of Everything 2", 240.f, st, w, 1340.f, 7.5f));
    }

    // 19. Geometrical Dominator (240Hz): Robot jumps -> UFO -> 2 consecutive Touch-Move Doors (84-85%!)
    {
        int id = 21900;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Robot);
        // Robot high-boost jump over tall pillar + 2 spikes
        w.push_back(mkSpike(id++, 230.f, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::Solid, 330.f, kGroundFloorY + 30.f, 60.f, 60.f));
        w.push_back(mkSpike(id++, 410.f, kGroundFloorY));
        // UFO portal into Geometrical Dominator 84-85% TWO consecutive moving-wall switch doors!
        w.push_back(mkBox(id++, ObjectKind::PortalUFO, 540.f, kGroundFloorY + 150.f, 36.f, 220.f));
        // Door #1: low green switch over floor spike -> opens vertical brick barrier at X=880
        w.push_back(mkSpike(id++, 760.f, kGroundFloorY));
        WorldObject sw1a = mkBox(id++, ObjectKind::TriggerTouch, 760.f, kGroundFloorY + 65.f, 34.f, 34.f);
        sw1a.triggerActions[0] = TriggerAction{ 10, 0, +95, 320, 0, 0 };
        sw1a.triggerActionCount = 1;
        w.push_back(sw1a);
        WorldObject sw1b = mkBox(id++, ObjectKind::TriggerTouch, 760.f, kGroundFloorY + 65.f, 34.f, 34.f);
        sw1b.triggerActions[0] = TriggerAction{ 11, 0, -95, 320, 0, 0 };
        sw1b.triggerActionCount = 1;
        w.push_back(sw1b);
        for (float cy = kGroundFloorY + 15.f; cy <= kGroundFloorY + 135.f; cy += 30.f) {
            WorldObject b = mkBlock(id++, 880.f, cy);
            b.targetGroups[0] = 11; b.groupCount = 1;
            w.push_back(b);
        }
        for (float cy = kGroundFloorY + 165.f; cy <= kGroundFloorY + 285.f; cy += 30.f) {
            WorldObject b = mkBlock(id++, 880.f, cy);
            b.targetGroups[0] = 10; b.groupCount = 1;
            w.push_back(b);
        }
        // Door #2: high green switch under ceiling spike -> opens vertical brick barrier at X=1280
        w.push_back(mkSpike(id++, 1150.f, kGroundFloorY + 300.f, true));
        WorldObject sw2a = mkBox(id++, ObjectKind::TriggerTouch, 1150.f, kGroundFloorY + 235.f, 34.f, 34.f);
        sw2a.triggerActions[0] = TriggerAction{ 12, 0, +95, 320, 0, 0 };
        sw2a.triggerActionCount = 1;
        w.push_back(sw2a);
        WorldObject sw2b = mkBox(id++, ObjectKind::TriggerTouch, 1150.f, kGroundFloorY + 235.f, 34.f, 34.f);
        sw2b.triggerActions[0] = TriggerAction{ 13, 0, -95, 320, 0, 0 };
        sw2b.triggerActionCount = 1;
        w.push_back(sw2b);
        for (float cy = kGroundFloorY + 15.f; cy <= kGroundFloorY + 135.f; cy += 30.f) {
            WorldObject b = mkBlock(id++, 1280.f, cy);
            b.targetGroups[0] = 13; b.groupCount = 1;
            w.push_back(b);
        }
        for (float cy = kGroundFloorY + 165.f; cy <= kGroundFloorY + 285.f; cy += 30.f) {
            WorldObject b = mkBlock(id++, 1280.f, cy);
            b.targetGroups[0] = 12; b.groupCount = 1;
            w.push_back(b);
        }
        results.push_back(runTrial(19, "Geometrical Dominator", 240.f, st, w, 1460.f, 7.0f, true));
    }

    // 20. Deadlocked (240Hz): 3x Wave -> Mini Wave -> Cube Portal (no skip!) -> Robot jump
    {
        int id = 22000;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Wave, 1.3f, 6.0f); // 3x speed Wave
        // 3x Wave zig-zag pillars
        w.push_back(mkBox(id++, ObjectKind::Solid, 340.f, kGroundFloorY + 55.f, 36.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 600.f, kGroundFloorY + 245.f, 36.f, 110.f));
        w.push_back(mkBox(id++, ObjectKind::PortalMini, 790.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1020.f, kGroundFloorY + 55.f, 36.f, 110.f));
        // Cube + Regular + 1x portals -> Robot portal + 3-spike Robot boost jump!
        w.push_back(mkBox(id++, ObjectKind::PortalSpeedNormal, 1220.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::PortalRegular, 1260.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkBox(id++, ObjectKind::PortalRobot, 1300.f, kGroundFloorY + 150.f, 36.f, 220.f));
        w.push_back(mkSpike(id++, 1640.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 1670.f, kGroundFloorY));
        w.push_back(mkSpike(id++, 1700.f, kGroundFloorY));
        results.push_back(runTrial(20, "Deadlocked", 240.f, st, w, 1880.f, 6.5f));
    }

    // 21. Fingerdash (144Hz): Spider flips -> Green Dash Orb + S-Block stop -> Mini Wave
    {
        int id = 22100;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Spider);
        st.y = kGroundFloorY + 13.5f;
        // Ceiling for Spider teleports
        w.push_back(mkBox(id++, ObjectKind::Solid, 480.f, kGroundFloorY + 225.f, 760.f, 30.f));
        for (float x = 230.f; x <= 350.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        for (float x = 490.f; x <= 610.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 210.f, true));
        // Cube + Dash Orb over wide spike pit + S-Block stopping cleanly onto safe floor!
        w.push_back(mkBox(id++, ObjectKind::PortalCube, 760.f, kGroundFloorY + 110.f, 36.f, 180.f));
        for (float x = 900.f; x <= 1260.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::DashOrb, 890.f, kGroundFloorY + 75.f, 36.f, 36.f));
        w.push_back(mkBox(id++, ObjectKind::BlockS, 1320.f, kGroundFloorY + 75.f, 36.f, 90.f));
        w.push_back(mkSpike(id++, 1500.f, kGroundFloorY));
        results.push_back(runTrial(21, "Fingerdash", 144.f, st, w, 1680.f, 7.2f));
    }

    // 22. Dash (240Hz): 2.2 Swing Copter pillars -> Spider Orb snap -> TimeWarp + Dash finale
    {
        int id = 22200;
        std::vector<WorldObject> w;
        SimState st = makeStart(PlayerMode::Swing);
        // 2.2 Swing Copter corridor
        w.push_back(mkBox(id++, ObjectKind::Solid, 330.f, kGroundFloorY + 250.f, 36.f, 100.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 330.f, kGroundFloorY + 45.f, 36.f, 90.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 590.f, kGroundFloorY + 260.f, 36.f, 80.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 590.f, kGroundFloorY + 60.f, 36.f, 120.f));
        // Cube + Spider Orb snapping up onto ceiling runway!
        w.push_back(mkBox(id++, ObjectKind::PortalCube, 790.f, kGroundFloorY + 150.f, 36.f, 220.f));
        for (float x = 960.f; x <= 1230.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::SpiderOrb, 980.f, kGroundFloorY + 70.f, 36.f, 36.f));
        w.push_back(mkBox(id++, ObjectKind::Solid, 1140.f, kGroundFloorY + 225.f, 340.f, 30.f));
        // TimeWarp 0.85x + restore gravity -> final spike jump
        WorldObject tw = mkBox(id++, ObjectKind::TriggerTimeWarp, 1270.f, kGroundFloorY + 150.f, 20.f, 300.f);
        tw.triggerValue = 0.85f;
        w.push_back(tw);
        w.push_back(mkBox(id++, ObjectKind::PortalGravityNormal, 1300.f, kGroundFloorY + 160.f, 36.f, 180.f));
        w.push_back(mkSpike(id++, 1560.f, kGroundFloorY));
        results.push_back(runTrial(22, "Dash", 240.f, st, w, 1740.f, 7.8f));
    }

    int passedCount = 0;
    double totalPlanMs = 0.0;
    double totalSimSec = 0.0;
    int totalReplans = 0;
    double maxCpuPct240 = 0.0;

    std::cout << "\n=== GD AutoPilot v2.16.0 All-22 Official Main Levels Internal Trial Suite ===\n";
    for (auto const& r : results) {
        if (r.passed) ++passedCount;
        totalPlanMs += r.planMs;
        totalSimSec += static_cast<double>(r.simSec);
        totalReplans += r.replans;
        double const avgMs = (r.replans > 0) ? (r.planMs / static_cast<double>(r.replans)) : 0.0;
        double const rps = (r.simSec > 0.01f) ? (static_cast<double>(r.replans) / static_cast<double>(r.simSec)) : 0.0;
        double const cpuPct = (r.simSec > 0.01f) ? (r.planMs / (static_cast<double>(r.simSec) * 10.0)) : 0.0;
        if (r.targetHz >= 235.f && cpuPct > maxCpuPct240) maxCpuPct240 = cpuPct;

        std::cout << "  [" << (r.passed ? "PASS" : "FAIL") << "] "
                  << std::setw(2) << r.index << ". "
                  << std::left << std::setw(23) << r.name << std::right
                  << " | " << std::setw(3) << static_cast<int>(r.targetHz) << "Hz"
                  << " | X=" << std::setw(4) << static_cast<int>(r.reachedX) << "/" << static_cast<int>(r.goalX)
                  << " | " << std::fixed << std::setprecision(1) << std::setw(4) << rps << " repl/s"
                  << " | " << std::setprecision(2) << avgMs << " ms/repl"
                  << " | CPU " << std::setprecision(1) << cpuPct << "%\n";
    }
    double const overallAvgMs = (totalReplans > 0) ? (totalPlanMs / static_cast<double>(totalReplans)) : 0.0;
    double const overallRps = (totalSimSec > 0.01) ? (static_cast<double>(totalReplans) / totalSimSec) : 0.0;
    double const overallCpuPct = (totalSimSec > 0.01) ? (totalPlanMs / (totalSimSec * 10.0)) : 0.0;
    std::cout << "=== Summary: " << passedCount << "/22 Main Levels PASSED | Avg "
              << std::fixed << std::setprecision(1) << overallRps << " repl/s, "
              << std::setprecision(2) << overallAvgMs << " ms/repl, "
              << std::setprecision(1) << overallCpuPct << "% CPU (max 240Hz: " << maxCpuPct240 << "%) ===\n\n"
              << std::flush;

    assert(passedCount == 22 && "ALL 22 official main levels MUST pass the internal trial suite before release!");
    assert(overallCpuPct < 20.0 && "Average AI CPU utilization MUST stay below 20% of 1 core to prevent FPS drops!");

    // Extra 240Hz Heavy-Scene CPU Stress Benchmark (300 objects in lookahead, Ship + Wave + Cube):
    // Verifies that even on dense decorated levels at 240Hz, v2.16.0 stays well under 15% of 1 CPU core!
    {
        int id = 29000;
        std::vector<WorldObject> dense;
        for (int i = 0; i < 65; ++i) {
            float x = 200.f + static_cast<float>(i) * 30.f;
            dense.push_back(mkBlock(id++, x, kGroundFloorY + 285.f));
            dense.push_back(mkBlock(id++, x, kGroundFloorY + 315.f));
            dense.push_back(mkBlock(id++, x, kGroundFloorY - 15.f));
        }
        for (float x : { 350.f, 710.f, 1070.f, 1430.f }) {
            dense.push_back(mkBox(id++, ObjectKind::Solid, x, kGroundFloorY + 50.f, 36.f, 100.f));
            dense.push_back(mkBox(id++, ObjectKind::Solid, x + 180.f, kGroundFloorY + 230.f, 36.f, 100.f));
        }
        TrialResult stress = runTrial(99, "Dense-240Hz-Stress", 240.f, makeStart(PlayerMode::Ship), dense, 1850.f, 7.5f);
        double const stressCpu = stress.planMs / (static_cast<double>(stress.simSec) * 10.0);
        double const stressRps = static_cast<double>(stress.replans) / static_cast<double>(stress.simSec);
        double const stressMs = stress.planMs / static_cast<double>(std::max(1, stress.replans));
        std::cout << "  [BENCH] Dense 240Hz Ship (" << dense.size() << " objs): "
                  << (stress.passed ? "PASS" : "FAIL")
                  << " | " << std::fixed << std::setprecision(1) << stressRps << " repl/s"
                  << " | " << std::setprecision(2) << stressMs << " ms/repl"
                  << " | CPU " << std::setprecision(1) << stressCpu << "%\n" << std::flush;
        assert(stress.passed && "Dense 240Hz Ship stress test MUST pass!");
        assert(stressCpu < 18.0 && "Dense 240Hz CPU utilization MUST stay below 18% of 1 core!");
    }

    std::cout << "[PASS] testAll22MainLevelsGauntletV216\n";
}

void testBloodbathAndCataclysmBallV217() {
    auto mkBox = [](int id, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };
    auto mkSpike = [&](int id, float cx, float baseY, bool upsideDown = false) {
        float cy = upsideDown ? (baseY - 12.f) : (baseY + 12.f);
        return mkBox(id, ObjectKind::Hazard, cx, cy, 6.f, 12.f);
    };
    auto mkSlope = [&](int id, float x0, float y0, float w, float h, int dir) {
        WorldObject o{};
        o.uniqueId = id;
        o.kind = ObjectKind::Slope;
        o.hitbox = Rect{ x0, y0, x0 + w, y0 + h };
        o.slopeDirection = dir;
        return o;
    };

    // 1. Exact GD 2.2091 Ball Physics Verification (from PlayerObject::updateJump 0x4EA0DE + flipGravity 0x4F8563):
    {
        // 1a. Normal Ball fresh flip velocity == 0.30 * 603.72 = 181.116 u/s (+ 1 tick gravity = 188.10 u/s)
        SimState st{};
        st.x = 0.f; st.y = kGroundFloorY + 15.f; st.vy = 0.f;
        st.mode = PlayerMode::Ball; st.onGround = true;
        st.hasCeiling = true; st.floorY = kGroundFloorY; st.ceilingY = kGroundFloorY + 240.f;
        st.playerSpeed = 0.9f; st.speedMultiplier = 5.77000189f;
        ActivatedSet act{};
        StepMetrics m = PhysicsSim::step(st, true, 1.f / 240.f, {}, act, 0.f);
        assert(m.jumped && st.upsideDown && !st.onGround);
        float const expectedVy = 603.72f * 0.30f + 1676.46f / 240.f;
        assert(std::abs(st.vy - expectedVy) < 0.25f
            && "Normal Ball initial flip vy MUST equal exact GD 2.2091 0.30*yJump (181.1 u/s) + g*dt!");

        // Measure exact crossing time/distance across 210u vertical Ball corridor (floor Y=105 -> ceil Y=315):
        int crossTicks = 1;
        while (!st.onGround && crossTicks < 240) {
            PhysicsSim::step(st, true, 1.f / 240.f, {}, act, 0.f); // keep holding: MUST NOT auto-flip on ceiling!
            ++crossTicks;
        }
        assert(st.onGround && st.upsideDown && "Holding across Ball flip MUST NOT auto-flip upon ceiling landing!");
        // Exact analytical crossing: 181.12*t + 0.5*1676.46*t^2 = 210 -> t = 0.404s (~97 ticks @ 240Hz, X ~ 126u)
        assert(crossTicks >= 90 && crossTicks <= 104
            && "Ball 240u corridor crossing time MUST match real GD (~0.40s, NOT old buggy ~0.32s)!");

        // 1b. Mini Ball flip velocity == 0.30 * 482.976 = 144.89 u/s (+ g*dt)
        SimState mini{};
        mini.x = 0.f; mini.y = kGroundFloorY + 9.f; mini.vy = 0.f;
        mini.mode = PlayerMode::Ball; mini.mini = true; mini.onGround = true;
        mini.hasCeiling = true; mini.floorY = kGroundFloorY; mini.ceilingY = kGroundFloorY + 240.f;
        mini.playerSpeed = 0.9f; mini.speedMultiplier = 5.77000189f;
        ActivatedSet actM{};
        PhysicsSim::step(mini, true, 1.f / 240.f, {}, actM, 0.f);
        float const expMiniVy = 603.72f * 0.8f * 0.30f + 1676.46f / 240.f;
        assert(std::abs(mini.vy - expMiniVy) < 0.25f
            && "Mini Ball flip vy MUST equal exact GD 2.2091 0.30*0.8*yJump!");

        // 1c. Mid-air buffered press flips IMMEDIATELY on first landing tick (and skips tick-0 gravity!)
        SimState buf{};
        buf.x = 0.f; buf.y = kGroundFloorY + 22.f; buf.vy = -240.f;
        buf.mode = PlayerMode::Ball; buf.onGround = false; buf.holding = false;
        buf.hasCeiling = true; buf.floorY = kGroundFloorY; buf.ceilingY = kGroundFloorY + 240.f;
        ActivatedSet actB{};
        // Press while mid-air -> arms jumpBuffered
        PhysicsSim::step(buf, true, 1.f / 240.f, {}, actB, 0.f);
        assert(!buf.upsideDown && buf.jumpBuffered);
        bool flippedOnLand = false;
        for (int t = 0; t < 40; ++t) {
            StepMetrics mb = PhysicsSim::step(buf, true, 1.f / 240.f, {}, actB, 0.f);
            if (mb.jumped) {
                flippedOnLand = true;
                assert(buf.upsideDown && std::abs(buf.vy - 603.72f * 0.30f) < 0.25f
                    && "Buffered Ball landing flip must apply exact 0.30*yJump with zero tick-0 gravity!");
                break;
            }
        }
        assert(flippedOnLand && "Mid-air buffered press MUST trigger Ball flip immediately upon landing!");
    }

    // Shared real-time simulation runner mirroring AutoPilotEngine v2.17.0 cadence!
    auto runBallCourse = [&](
        char const* label,
        float configuredHz,
        SimState startSt,
        std::vector<WorldObject> const& baseWorld,
        float goalX,
        float maxSec
    ) {
        LivePlanner planner;
        BotConfig cfg{};
        cfg.mode = BotMode::LiveAI;
        cfg.matchGameFps = true;
        cfg.detectedGameFps = configuredHz;
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;
        cfg.replanIntervalTicks = 2;

        std::vector<WorldObject> sortedWorld = baseWorld;
        std::sort(
            sortedWorld.begin(), sortedWorld.end(),
            [](WorldObject const& a, WorldObject const& b) { return a.hitbox.minX < b.hitbox.minX; }
        );

        SimState s = startSt;
        ActivatedSet act{};
        std::vector<WorldObject> win;
        win.reserve(sortedWorld.size());

        float const simDt = 1.f / configuredHz;
        float const progStepF = 480.f / configuredHz;
        int const maxTicks = static_cast<int>(std::ceil(maxSec * configuredHz));

        PlanResult lp{};
        int tsr = 0;
        float planStartProg = 0.f;
        bool hold = false;
        bool prevGround = s.onGround;
        bool prevUp = s.upsideDown;
        bool prevMini = s.mini;
        PlayerMode prevMode = s.mode;
        int prevOrbId = 0;
        int replans = 0;
        double planMs = 0.0;

        for (int tick = 0; tick < maxTicks && s.alive && s.x < goalX; ++tick) {
            float const prog = static_cast<float>(tick) * progStepF;

            int curOrbId = 0;
            Rect const pBox = PhysicsSim::outerRect(s);
            for (auto const& o : sortedWorld) {
                if (o.kind >= ObjectKind::YellowOrb && o.kind <= ObjectKind::TriggerOrb
                    && !act.contains(o.uniqueId) && pBox.intersects(o.hitbox)) {
                    curOrbId = o.uniqueId;
                    break;
                }
            }
            bool const enteredOrb = (curOrbId != 0 && curOrbId != prevOrbId);
            bool const stateTrans = (s.onGround != prevGround)
                || (s.mode != prevMode)
                || (s.upsideDown != prevUp)
                || (s.mini != prevMini);

            float const curStepF = std::max(1.f, lp.stepProgressUnitsF);
            size_t const curIdx = static_cast<size_t>(std::max(0.f, (prog - planStartProg) / curStepF));
            bool const hasValid = lp.survivedHorizon && !lp.fallDoomed
                && !lp.actionSchedule.empty() && (curIdx < lp.actionSchedule.size());
            bool const schedLow = lp.actionSchedule.empty() || (curIdx + 4 >= lp.actionSchedule.size());

            int const crispTicks = std::max(1, static_cast<int>(std::lround(0.025f * configuredHz)));
            int const normTicks = std::max(1, static_cast<int>(std::lround(0.040f * configuredHz)));
            int const effInterval = (!hasValid || lp.precision240Hz || lp.minClearance < 12.f)
                ? crispTicks
                : normTicks;

            if (tsr == 0 || stateTrans || enteredOrb || schedLow || tsr >= effInterval) {
                float const lookDist = std::max(360.f, PhysicsSim::horizontalSpeed(s) * (cfg.lookaheadSeconds + 0.25f));
                win.clear();
                for (auto const& o : sortedWorld) {
                    if (o.hitbox.maxX < s.x - 120.f || o.hitbox.minX > s.x + lookDist) continue;
                    WorldObject wo = o;
                    if (!wo.isMultiActivate && act.contains(wo.uniqueId)) wo.alreadyActivated = true;
                    win.push_back(wo);
                }
                auto const t0 = std::chrono::steady_clock::now();
                lp = planner.plan(s, win, {}, cfg);
                auto const t1 = std::chrono::steady_clock::now();
                planMs += std::chrono::duration<double, std::milli>(t1 - t0).count();
                ++replans;
                planStartProg = prog;
                tsr = 0;
            }

            float const stepF = std::max(1.f, lp.stepProgressUnitsF);
            size_t const idx = static_cast<size_t>(std::max(0.f, (prog - planStartProg) / stepF));
            if (idx < lp.actionSchedule.size()) {
                hold = lp.actionSchedule[idx];
                int const minEdge = std::max(1, static_cast<int>(std::lround(0.020f * configuredHz)));
                if (tsr >= minEdge && idx + 1 < lp.actionSchedule.size()
                    && lp.actionSchedule[idx + 1] != hold) {
                    tsr = std::max(tsr, effInterval - 1);
                }
            } else {
                hold = lp.holdButton;
            }
            ++tsr;

            prevGround = s.onGround;
            prevUp = s.upsideDown;
            prevMini = s.mini;
            prevMode = s.mode;
            prevOrbId = curOrbId;

            PhysicsSim::step(s, hold, simDt, sortedWorld, act, 0.f);
        }

        double const simSec = std::max(0.01, static_cast<double>(s.x - startSt.x) / std::max(100.0, static_cast<double>(PhysicsSim::horizontalSpeed(startSt))));
        double const cpuPct = planMs / (simSec * 10.0);
        std::cout << "  [BALL] " << std::left << std::setw(34) << label << std::right
                  << " | " << std::setw(3) << static_cast<int>(configuredHz) << "Hz"
                  << " | X=" << std::setw(4) << static_cast<int>(s.x) << "/" << static_cast<int>(goalX)
                  << " | " << (s.alive && s.x >= goalX ? "PASS" : "FAIL")
                  << " | " << replans << " repl"
                  << " | CPU " << std::fixed << std::setprecision(1) << cpuPct << "%\n" << std::flush;
        assert(s.alive && s.x >= goalX && "Ball extreme-demon course MUST pass cleanly!");
    };

    // 2. Bloodbath 42%-52% (Michigun / Evasium) 2x Ball + Mini Ball + Blue/Yellow Orb chains (240Hz):
    {
        int id = 31000;
        std::vector<WorldObject> w;
        // Bounded Ball ceiling at Y=330 (floor Y=90)
        w.push_back(mkBox(id++, ObjectKind::Solid, 1300.f, kGroundFloorY + 255.f, 2600.f, 30.f));
        // Floor spikes forcing flip onto ceiling, then ceiling spikes forcing flip onto 2-block mid island!
        for (float x = 230.f; x <= 440.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        for (float x = 500.f; x <= 680.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 240.f, true));
        // Mid-corridor elevated landing island at X=530..650, Y=180 -> quick buffered flip back to ceiling!
        w.push_back(mkBox(id++, ObjectKind::Solid, 590.f, kGroundFloorY + 75.f, 120.f, 30.f));
        for (float x = 510.f; x <= 930.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        // Ceiling spike + Blue Orb mid-drop into Yellow Orb back onto ceiling!
        w.push_back(mkSpike(id++, 810.f, kGroundFloorY + 240.f, true));
        w.push_back(mkSpike(id++, 840.f, kGroundFloorY + 240.f, true));
        w.push_back(mkBox(id++, ObjectKind::BlueOrb, 825.f, kGroundFloorY + 135.f, 36.f, 36.f));
        // Mini Ball portal + tight rapid Mini Ball floor/ceiling alternating spikes!
        w.push_back(mkBox(id++, ObjectKind::PortalMini, 1020.f, kGroundFloorY + 120.f, 36.f, 220.f));
        for (float x = 1130.f; x <= 1250.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 240.f, true));
        for (float x = 1360.f; x <= 1480.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        for (float x = 1590.f; x <= 1710.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 240.f, true));
        for (float x = 1820.f; x <= 1940.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));

        SimState st{};
        st.x = 0.f; st.y = kGroundFloorY + 15.f; st.mode = PlayerMode::Ball; st.onGround = true;
        st.hasCeiling = true; st.floorY = kGroundFloorY; st.ceilingY = kGroundFloorY + 240.f;
        st.playerSpeed = 1.1f; st.speedMultiplier = 5.870002f; // 2x speed!
        runBallCourse("Bloodbath 42% 2x+Mini Ball", 240.f, st, w, 2080.f, 6.5f);
    }

    // 3. Bloodbath 80%-87% (Etzer / Gboy) 2x->3x Fast Ball with Pads, Blue Orbs & 1-block islands (144Hz & 240Hz):
    {
        int id = 32000;
        std::vector<WorldObject> w;
        w.push_back(mkBox(id++, ObjectKind::Solid, 1300.f, kGroundFloorY + 255.f, 2600.f, 30.f));
        // 3x speed portal right at entry
        w.push_back(mkBox(id++, ObjectKind::PortalSpeedFaster, 120.f, kGroundFloorY + 120.f, 36.f, 220.f));
        // Yellow Pad launching over floor spikes + Blue Orb flip to ceiling!
        w.push_back(mkBox(id++, ObjectKind::YellowPad, 270.f, kGroundFloorY + 4.f, 28.f, 8.f));
        for (float x = 310.f; x <= 640.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::BlueOrb, 470.f, kGroundFloorY + 125.f, 36.f, 36.f));
        // Ceiling spikes -> drop onto elevated safe platform at X=850..970 -> flip back up!
        for (float x = 760.f; x <= 970.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 240.f, true));
        w.push_back(mkBox(id++, ObjectKind::Solid, 910.f, kGroundFloorY + 60.f, 120.f, 30.f));
        for (float x = 760.f; x <= 1300.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        // Ceiling spikes -> flip down past spikes onto clean floor!
        for (float x = 1230.f; x <= 1440.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 240.f, true));
        for (float x = 1580.f; x <= 1760.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));

        SimState st{};
        st.x = 0.f; st.y = kGroundFloorY + 15.f; st.mode = PlayerMode::Ball; st.onGround = true;
        st.hasCeiling = true; st.floorY = kGroundFloorY; st.ceilingY = kGroundFloorY + 240.f;
        st.playerSpeed = 1.1f; st.speedMultiplier = 5.870002f;
        runBallCourse("Bloodbath 80% 3x Fast Ball (144Hz)", 144.f, st, w, 1920.f, 5.2f);
        runBallCourse("Bloodbath 80% 3x Fast Ball (240Hz)", 240.f, st, w, 1920.f, 5.2f);
    }

    // 4. Cataclysm 25%-39% Signature Ball: Slopes + Blue/Yellow/Pink Orbs + Mini Ball tight flips (60/144/240Hz):
    {
        int id = 33000;
        std::vector<WorldObject> w;
        w.push_back(mkBox(id++, ObjectKind::Solid, 1300.f, kGroundFloorY + 255.f, 2600.f, 30.f));
        // Signature Cataclysm Ball uphill slope into spike pit -> flip off slope onto ceiling!
        w.push_back(mkSlope(id++, 190.f, kGroundFloorY, 60.f, 60.f, 0));
        w.push_back(mkBox(id++, ObjectKind::Solid, 265.f, kGroundFloorY + 45.f, 30.f, 30.f));
        for (float x = 300.f; x <= 570.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        // Ceiling spikes -> drop into mid-air Yellow Orb + Pink Orb chain over floor spikes (upsideDown=false)!
        for (float x = 510.f; x <= 750.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 240.f, true));
        for (float x = 570.f; x <= 840.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        w.push_back(mkBox(id++, ObjectKind::YellowOrb, 585.f, kGroundFloorY + 70.f, 36.f, 36.f));
        w.push_back(mkBox(id++, ObjectKind::PinkOrb, 745.f, kGroundFloorY + 70.f, 36.f, 36.f));
        // Mini Ball portal -> rapid tight alternating spikes (Cataclysm 33-39%!)
        w.push_back(mkBox(id++, ObjectKind::PortalMini, 1020.f, kGroundFloorY + 120.f, 36.f, 220.f));
        for (float x = 1160.f; x <= 1280.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));
        for (float x = 1410.f; x <= 1530.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY + 240.f, true));
        for (float x = 1660.f; x <= 1780.f; x += 30.f) w.push_back(mkSpike(id++, x, kGroundFloorY));

        SimState st{};
        st.x = 0.f; st.y = kGroundFloorY + 15.f; st.mode = PlayerMode::Ball; st.onGround = true;
        st.hasCeiling = true; st.floorY = kGroundFloorY; st.ceilingY = kGroundFloorY + 240.f;
        st.playerSpeed = 0.9f; st.speedMultiplier = 5.77000189f;
        runBallCourse("Cataclysm 25% Ball+Slopes (60Hz)", 60.f, st, w, 1940.f, 7.5f);
        runBallCourse("Cataclysm 25% Ball+Slopes (144Hz)", 144.f, st, w, 1940.f, 7.5f);
        runBallCourse("Cataclysm 25% Ball+Slopes (240Hz)", 240.f, st, w, 1940.f, 7.5f);
    }

    std::cout << "[PASS] testBloodbathAndCataclysmBallV217\n";
}

void testBloodbathTransitionAndSolverV218() {
    auto addBox = [](std::vector<WorldObject>& objs, int& id, ObjectKind k,
                     float x0, float y0, float x1, float y1, bool facingDown = false) {
        WorldObject o{};
        o.uniqueId = id++;
        o.kind = k;
        o.hitbox = Rect{ x0, y0, x1, y1 };
        o.facingDown = facingDown;
        objs.push_back(o);
    };

    // 1. Exact Bloodbath 6.5%-8.1% (x=2560..3300):
    //    3x Mini Ship -> 3 rotated Blue Gravity Pads -> PortalRegular + SpeedSlow (2745)
    //    -> tight Slow Ship funnel -> PortalBall + PortalMini + GravNorm + Speed3x (2835..2851)
    //    -> floor flip (2882) -> upside-down Blue Gravity Pad (2955) -> ceiling spike (2989)
    //    -> floor flip (3007) -> dual spikes (3075) -> ceiling/floor flips -> x=3300!
    std::vector<WorldObject> bb;
    int id = 34000;
    // 3x Mini Ship corridor + 3 rotated Gravity Pads (x=2550..2700)
    for (float x = 2550.f; x <= 2640.f; x += 30.f) {
        addBox(bb, id, ObjectKind::Solid, x, 90.f, x + 30.f, 166.f);
        addBox(bb, id, ObjectKind::Solid, x, 284.f, x + 30.f, 390.f);
    }
    addBox(bb, id, ObjectKind::GravityPad, 2583.f, 189.f, 2607.f, 213.f, false);
    addBox(bb, id, ObjectKind::GravityPad, 2613.f, 237.f, 2637.f, 261.f, true);
    addBox(bb, id, ObjectKind::GravityPad, 2643.f, 189.f, 2667.f, 213.f, false);
    addBox(bb, id, ObjectKind::Solid, 2670.f, 90.f, 2700.f, 180.f);
    addBox(bb, id, ObjectKind::Solid, 2670.f, 330.f, 2700.f, 390.f);
    addBox(bb, id, ObjectKind::Hazard, 2682.f, 291.75f, 2688.f, 296.25f);

    // Slow Regular Ship transition & funnel (x=2700..2835)
    addBox(bb, id, ObjectKind::Solid, 2700.f, 90.f, 2730.f, 150.f);
    addBox(bb, id, ObjectKind::Solid, 2745.f, 90.f, 2775.f, 150.f);
    addBox(bb, id, ObjectKind::Solid, 2745.f, 330.f, 2775.f, 390.f);
    addBox(bb, id, ObjectKind::Hazard, 2712.f, 183.75f, 2718.f, 188.25f);
    addBox(bb, id, ObjectKind::Hazard, 2712.f, 312.f, 2718.f, 324.f);
    addBox(bb, id, ObjectKind::PortalSpeedSlow, 2721.f, 210.f, 2769.f, 300.f);
    addBox(bb, id, ObjectKind::PortalRegular, 2732.f, 210.f, 2758.f, 300.f);
    addBox(bb, id, ObjectKind::Hazard, 2742.f, 216.f, 2748.f, 228.f);
    addBox(bb, id, ObjectKind::Hazard, 2742.f, 291.75f, 2748.f, 296.25f);
    addBox(bb, id, ObjectKind::Hazard, 2772.f, 186.f, 2778.f, 198.f);
    addBox(bb, id, ObjectKind::Hazard, 2772.f, 282.f, 2778.f, 294.f);
    addBox(bb, id, ObjectKind::Hazard, 2802.f, 183.75f, 2808.f, 188.25f);
    addBox(bb, id, ObjectKind::Hazard, 2802.f, 261.75f, 2808.f, 266.25f);

    // Stacked PortalBall + PortalMini + PortalGravityNormal + Speed3x (x=2835..2851)
    addBox(bb, id, ObjectKind::PortalBall, 2822.f, 180.f, 2848.f, 270.f);
    addBox(bb, id, ObjectKind::PortalMini, 2822.f, 180.f, 2848.f, 270.f);
    addBox(bb, id, ObjectKind::PortalGravityNormal, 2822.f, 180.f, 2848.f, 270.f);
    addBox(bb, id, ObjectKind::PortalSpeedFaster, 2827.f, 180.f, 2875.f, 270.f);
    addBox(bb, id, ObjectKind::Solid, 2835.f, 90.f, 2865.f, 150.f);
    addBox(bb, id, ObjectKind::Solid, 2835.f, 300.f, 2865.f, 360.f);
    addBox(bb, id, ObjectKind::Hazard, 2832.f, 157.75f, 2838.f, 162.25f);
    addBox(bb, id, ObjectKind::Hazard, 2854.f, 267.25f, 2860.f, 271.75f);

    // 3x Mini Ball corridor: floor 2880..3090 (top=180), ceiling 2910..3000 (bot=240) + Blue Pad (2955)
    for (float x = 2880.f; x <= 3060.f; x += 30.f) {
        addBox(bb, id, ObjectKind::Solid, x, 90.f, x + 30.f, 180.f);
    }
    addBox(bb, id, ObjectKind::Solid, 2880.f, 270.f, 2910.f, 360.f);
    for (float x = 2910.f; x <= 2970.f; x += 30.f) {
        addBox(bb, id, ObjectKind::Solid, x, 240.f, x + 30.f, 360.f);
    }
    addBox(bb, id, ObjectKind::Hazard, 2916.f, 231.75f, 2922.f, 236.25f);
    addBox(bb, id, ObjectKind::Hazard, 2952.f, 183.75f, 2958.f, 188.25f);
    addBox(bb, id, ObjectKind::GravityPad, 2941.f, 233.f, 2969.f, 241.f, true);
    addBox(bb, id, ObjectKind::Hazard, 2986.f, 231.75f, 2992.f, 236.25f);

    // Dual spikes at 3075 + ceiling landing 3090..3300 + elevated island 3120..3210
    addBox(bb, id, ObjectKind::Hazard, 3072.f, 252.f, 3078.f, 264.f);
    addBox(bb, id, ObjectKind::Hazard, 3073.f, 186.f, 3079.f, 198.f);
    addBox(bb, id, ObjectKind::Solid, 3060.f, 270.f, 3330.f, 360.f);
    addBox(bb, id, ObjectKind::Solid, 3120.f, 90.f, 3210.f, 210.f);
    addBox(bb, id, ObjectKind::Hazard, 3128.f, 213.75f, 3134.f, 218.25f);
    addBox(bb, id, ObjectKind::Hazard, 3196.f, 261.75f, 3202.f, 266.25f);
    addBox(bb, id, ObjectKind::Solid, 3330.f, 90.f, 3390.f, 180.f);

    std::sort(bb.begin(), bb.end(), [](WorldObject const& a, WorldObject const& b) {
        return a.hitbox.minX < b.hitbox.minX;
    });

    auto runBloodbathTransition = [&](char const* label, float configuredHz, LevelMemory* mem) {
        LivePlanner planner;
        BotConfig cfg{};
        cfg.mode = BotMode::LiveAI;
        cfg.matchGameFps = true;
        cfg.detectedGameFps = configuredHz;
        cfg.lookaheadSeconds = 1.55f;
        cfg.beamWidth = 32;
        cfg.replanIntervalTicks = 2;

        SimState s{};
        s.x = 2560.f;
        s.y = 215.f;
        s.vy = 0.f;
        s.mode = PlayerMode::Ship;
        s.mini = true;
        s.upsideDown = false;
        s.playerSpeed = 1.3f;
        s.speedMultiplier = kDefaultSpeedMultiplier;
        s.hasCeiling = true;
        s.floorY = 90.f;
        s.ceilingY = 390.f;
        s.alive = true;

        ActivatedSet act{};
        PlanResult lp{};
        int tsr = 0;
        float planStartProg = 0.f;
        bool hold = false;
        bool prevGround = s.onGround;
        bool prevUp = s.upsideDown;
        bool prevMini = s.mini;
        PlayerMode prevMode = s.mode;
        float const dt = 1.f / configuredHz;
        float const progStepF = 480.f * dt;
        int const maxTicks = static_cast<int>(std::ceil(5.5f * configuredHz));
        std::vector<TraceSample> trace;
        int lastConquerProg = -999;

        for (int t = 0; t < maxTicks && s.alive && s.x < 3280.f; ++t) {
            float const prog = static_cast<float>(t) * progStepF;
            int const progI = static_cast<int>(std::lround(prog));
            if (trace.empty() || progI - trace.back().progress >= 12) {
                if (trace.size() >= 64) trace.erase(trace.begin());
                trace.push_back(TraceSample{ s.x, s.y, progI, hold, s.mode, s.upsideDown });
            }
            if (mem && (mem->deathLessonCount() > 0 || mem->dangerZoneCount() > 0) && progI - lastConquerProg >= 48) {
                mem->recordConqueredRegion(trace, s.x, s.goingLeft);
                lastConquerProg = progI;
            }

            bool const stateTrans = (s.onGround != prevGround) || (s.mode != prevMode)
                || (s.upsideDown != prevUp) || (s.mini != prevMini);
            float const curStepF = std::max(1.f, lp.stepProgressUnitsF);
            size_t const curIdx = static_cast<size_t>(std::max(0.f, (prog - planStartProg) / curStepF));
            bool const hasValid = lp.survivedHorizon && !lp.fallDoomed
                && !lp.actionSchedule.empty() && (curIdx < lp.actionSchedule.size());
            bool const schedLow = lp.actionSchedule.empty() || (curIdx + 4 >= lp.actionSchedule.size());

            int const ultraTicks = std::max(1, static_cast<int>(std::lround(0.016f * configuredHz)));
            int const crispTicks = std::max(1, static_cast<int>(std::lround(0.025f * configuredHz)));
            int const normTicks  = std::max(1, static_cast<int>(std::lround(0.040f * configuredHz)));
            int const effInt = (!hasValid || lp.minClearance < 4.5f)
                ? ultraTicks
                : ((lp.precision240Hz || lp.minClearance < 14.f) ? crispTicks : normTicks);

            if (tsr == 0 || stateTrans || schedLow || tsr >= effInt) {
                float const scanSpeed = std::max(PhysicsSim::horizontalSpeed(s), 420.f);
                float const lookDist = std::max(420.f, scanSpeed * (cfg.lookaheadSeconds + 0.18f));
                std::vector<WorldObject> win;
                for (auto const& o : bb) {
                    if (o.hitbox.maxX < s.x - 120.f || o.hitbox.minX > s.x + lookDist) continue;
                    WorldObject wo = o;
                    if (act.contains(wo.uniqueId)) wo.alreadyActivated = true;
                    win.push_back(wo);
                }
                MemorySlice slice{};
                MemorySlice const* mp = nullptr;
                if (mem) {
                    mem->queryWindow(s.x - 120.f, s.x + lookDist + 120.f, slice);
                    if (!slice.empty()) mp = &slice;
                }
                lp = planner.plan(s, win, {}, cfg, nullptr, mp);
                planStartProg = prog;
                tsr = 0;
            }

            float const stepF = std::max(1.f, lp.stepProgressUnitsF);
            size_t const idx = static_cast<size_t>(std::max(0.f, (prog - planStartProg) / stepF));
            hold = (idx < lp.actionSchedule.size()) ? lp.actionSchedule[idx] : lp.holdButton;
            if (s.mode != PlayerMode::Ship) {
                int const minEdge = std::max(1, static_cast<int>(std::lround(0.020f * configuredHz)));
                if (tsr >= minEdge && idx + 1 < lp.actionSchedule.size()
                    && lp.actionSchedule[idx + 1] != hold) {
                    tsr = std::max(tsr, effInt - 1);
                }
            }
            ++tsr;

            prevGround = s.onGround;
            prevUp = s.upsideDown;
            prevMini = s.mini;
            prevMode = s.mode;

            int const sub = std::max(1, static_cast<int>(std::lround(240.0f / configuredHz)));
            float const subDt = 1.0f / (configuredHz * sub);
            for (int k = 0; k < sub && s.alive; ++k) {
                PhysicsSim::step(s, hold, subDt, bb, act, 0.f);
            }
        }

        std::cout << "  [BB218] " << std::left << std::setw(34) << label << std::right
                  << " | " << std::setw(3) << static_cast<int>(configuredHz) << "Hz"
                  << " | X=" << static_cast<int>(s.x) << "/3280"
                  << " | " << (s.alive && s.x >= 3280.f ? "PASS" : "FAIL") << "\n";
        assert(s.alive && s.x >= 3280.f
            && "AI must clear Bloodbath 6.5%-8.1% Ship->Slow->3x Mini Ball+BluePad cleanly!");
    };

    runBloodbathTransition("Bloodbath 7% Ship->Ball (240Hz)", 240.f, nullptr);
    runBloodbathTransition("Bloodbath 7% Ship->Ball (144Hz)", 144.f, nullptr);
    runBloodbathTransition("Bloodbath 7% Ship->Ball (60Hz)",  60.f,  nullptr);

    // 2. Poisoned fromBacktrack memory self-healing vs genuine dead-end fork preservation!
    {
        LevelMemory mem;
        // Exact poisoned corridor wall captured from user's real Bloodbath save!
        std::string const poisonedJson =
            "{\"format\":\"gd-autopilot-mem-v5\","
            "\"danger\":[[2776.05,247.171,30,12,1],[2950,360,30,8,1]],"
            "\"safe\":[],\"traps\":[],\"lessons\":[]}";
        assert(mem.deserializeJson(poisonedJson) && mem.dangerZoneCount() == 2);

        runBloodbathTransition("Bloodbath 7% w/ Poisoned Mem", 240.f, &mem);

        // False corridor wall at (2776.05, 247.171) MUST self-heal (erased once traversed + >=200u past!),
        // while the untouched upper dead-end fork at (2950, 360) MUST remain intact!
        MemorySlice sTunnel{}, sUpperFork{};
        mem.queryWindow(2750.f, 2810.f, sTunnel);
        mem.queryWindow(2920.f, 2980.f, sUpperFork);
        assert(sTunnel.dangerZones.empty()
            && "Traversed false fromBacktrack tunnel poison must self-heal completely!");
        assert(sUpperFork.dangerZones.size() == 1 && sUpperFork.dangerZones[0].fromBacktrack
            && "Untouched genuine dead-end fork must NOT be erased by self-healing!");
    }

    // 3. PracticeSolver: ZERO non-Cube fall-through into Cube sweep/Ledge+orb tap,
    //    surgical trialStartTick in Hybrid mode, prefix retry, and crossModeOrDistant tagging!
    {
        auto isCubeOnlyStrategy = [](std::string_view name) {
            return name == "Cube 240Hz" || name == "Cube fine" || name == "Cube sweep"
                || name == "Orb tap" || name == "Double-orb chain" || name == "Ledge+orb tap"
                || name == "Jump probe" || name == "Jump+orb probe";
        };

        PlayerMode const nonCubeModes[] = {
            PlayerMode::Ship, PlayerMode::Ball, PlayerMode::UFO,
            PlayerMode::Wave, PlayerMode::Robot, PlayerMode::Spider, PlayerMode::Swing
        };
        for (PlayerMode m : nonCubeModes) {
            PracticeSolver solver;
            BotConfig cfg{};
            cfg.mode = BotMode::Hybrid;
            cfg.maxAttemptsPerCheckpoint = 40;
            solver.onCheckpointPlaced(1000, 2150.f, 225.f, false, PlayerMode::Ship);

            for (int att = 0; att < 30; ++att) {
                solver.onRespawnAtCheckpoint(1000);
                // Simulate Ship prefix holds (1080..1760) + optional short tap near death.
                solver.observeAppliedInput(1080, true);
                solver.observeAppliedInput(1240, false);
                solver.observeAppliedInput(1400, true);
                solver.observeAppliedInput(1740, false);
                solver.onPlayerDeath(1950, 2979.f, 222.f, m, cfg);
                std::string_view strat = solver.activeStrategyName();
                assert(!isCubeOnlyStrategy(strat)
                    && "Non-Cube modes must NEVER fall through into Cube sweep / Ledge+orb tap!");
            }
        }

        // Verify surgical trialStartTick & prefix-trip recovery & crossModeOrDistant backtrack flag!
        PracticeSolver solver;
        BotConfig cfg{};
        cfg.mode = BotMode::Hybrid;
        cfg.maxAttemptsPerCheckpoint = 8;
        solver.onCheckpointPlaced(1000, 2150.f, 225.f, false, PlayerMode::Ship);

        // First 2 Hybrid deaths let Live AI self-correct; 3rd engages surgical Ball trial!
        for (int i = 0; i < 3; ++i) {
            solver.onRespawnAtCheckpoint(1000);
            solver.observeAppliedInput(1080, true);
            solver.observeAppliedInput(1700, false);
            solver.onPlayerDeath(1950, 2979.f, 222.f, PlayerMode::Ball, cfg);
        }
        assert(solver.stats().usingMutatedTrial);
        assert(!solver.decideInput(1150).has_value()
            && "Surgical Hybrid trial must leave earlier Ship prefix to Live AI (std::nullopt)!");
        assert(solver.decideInput(1920).has_value()
            && "Surgical Hybrid trial must override inputs inside the Ball death window!");

        // Simulate Live AI tripping early in Ship before reaching trialStartTick -> AI prefix retry!
        solver.onRespawnAtCheckpoint(1000);
        solver.observeAppliedInput(1080, true);
        solver.observeAppliedInput(1300, false);
        solver.onPlayerDeath(1350, 2500.f, 210.f, PlayerMode::Ship, cfg);
        assert(std::string_view(solver.activeStrategyName()) == "AI prefix retry"
            && "Early prefix death before surgical trial must grant Live AI a clean prefix retry!");

        // Force backtrack on Ship CP -> Ball death 829u ahead: MUST flag crossModeOrDistant = true!
        SolverAction btAct = SolverAction::None;
        for (int i = 0; i < 30 && btAct != SolverAction::BacktrackPopCheckpoint; ++i) {
            solver.onRespawnAtCheckpoint(1000);
            btAct = solver.onPlayerDeath(1950, 2979.f, 222.f, PlayerMode::Ball, cfg);
        }
        assert(btAct == SolverAction::BacktrackPopCheckpoint);
        assert(solver.lastBacktrackInfo().crossModeOrDistant
            && "Cross-mode/distant Ship->Ball backtrack must set crossModeOrDistant = true!");

        // Contrast: same-mode nearby dead-end fork (Cube CP -> Cube death 140u ahead) MUST be false!
        PracticeSolver forkSolver;
        forkSolver.onCheckpointPlaced(500, 1000.f, 300.f, false, PlayerMode::Cube);
        SolverAction forkBt = SolverAction::None;
        for (int i = 0; i < 20 && forkBt != SolverAction::BacktrackPopCheckpoint; ++i) {
            forkSolver.onRespawnAtCheckpoint(500);
            forkBt = forkSolver.onPlayerDeath(620, 1140.f, 300.f, PlayerMode::Cube, cfg);
        }
        assert(forkBt == SolverAction::BacktrackPopCheckpoint);
        assert(!forkSolver.lastBacktrackInfo().crossModeOrDistant
            && "Same-mode nearby dead-end backtrack must keep crossModeOrDistant = false!");
    }

    std::cout << "[PASS] testBloodbathTransitionAndSolverV218\n";
}

void testDeathLearningSpiderDashAndDueloMaestroV219() {
    auto mkBox = [](int& id, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = id++;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };
    auto mkSpike = [&](int& id, float x, float baseY, bool ceil = false) {
        return ceil
            ? mkBox(id, ObjectKind::Hazard, x, baseY - 11.f, 6.f, 12.f)
            : mkBox(id, ObjectKind::Hazard, x, baseY + 11.f, 6.f, 12.f);
    };

    // 1. Live AI & Hybrid Single-Death Learning (v6 6-point causal trace + segment check + beam protection):
    {
        // High-speed 3x Cube corridor with TWO surviving routes:
        // - Lower route: cruise on floor y=105 underneath platform (45u headroom, 0 jumps -> chosen on Attempt 1)
        // - Upper route: jump -> Yellow Orb at (295, 155) -> upper platform x=370..590, top=185 (Cube y=200!)
        int id = 35000;
        std::vector<WorldObject> w;
        w.push_back(mkBox(id, ObjectKind::YellowOrb, 295.f, kGroundFloorY + 65.f, 36.f, 36.f));
        w.push_back(mkBox(id, ObjectKind::Solid, 480.f, kGroundFloorY + 85.f, 220.f, 20.f)); // [165..185] -> 45u under, y=200 on top!
        std::sort(w.begin(), w.end(), [](WorldObject const& a, WorldObject const& b) {
            return a.hitbox.minX < b.hitbox.minX;
        });

        SimState s{};
        s.x = 180.f; s.y = kGroundFloorY + 15.f; s.mode = PlayerMode::Cube; s.onGround = true;
        s.playerSpeed = 1.3f; s.speedMultiplier = 6.000002f; // 3x speed (468 u/s!)

        BotConfig cfg{};
        cfg.mode = BotMode::LiveAI;
        cfg.matchGameFps = true;
        cfg.detectedGameFps = 240.f;
        cfg.lookaheadSeconds = 1.25f;
        cfg.beamWidth = 32;

        // Attempt 1 (no memory): stays on ground (no jump needed).
        LivePlanner p1;
        auto plan1 = p1.plan(s, w, {}, cfg, nullptr, nullptr);
        assert(plan1.survivedHorizon && !plan1.appliedMemoryLesson);
        float maxY1 = 0.f;
        for (auto const& pt : plan1.bestPath) maxY1 = std::max(maxY1, pt.y);
        assert(maxY1 < kGroundFloorY + 40.f && "Without death memory, Cube should cruise on floor!");

        // Simulate a SINGLE real death on the lower route at x=420, y=105 with 6 upstream samples up to 0.88s prior!
        LevelMemory mem;
        std::vector<TraceSample> trace;
        for (int prog = 0; prog <= 480; prog += 12) {
            float const tx = 420.f - (480 - prog) * (468.f / 480.f);
            trace.push_back(TraceSample{ tx, kGroundFloorY + 15.f, prog, false, PlayerMode::Cube, false });
        }
        mem.recordDeathWithTrace(420.f, kGroundFloorY + 15.f, PlayerMode::Cube, false, false, trace);
        assert(mem.deathLessonCount() == 1);

        // Verify v6 JSON serialization & v5 backward-compatible deserialization!
        std::string const v6Json = mem.serializeJson();
        assert(v6Json.find("gd-autopilot-mem-v6") != std::string::npos);
        LevelMemory memLoaded;
        assert(memLoaded.deserializeJson(v6Json) && memLoaded.deathLessonCount() == 1);

        MemorySlice slice{};
        memLoaded.queryWindow(0.f, 1000.f, slice);
        assert(slice.deathLessons.size() == 1 && slice.deathLessons[0].approachCount >= 4);

        // Attempt 2 (AFTER JUST 1 DEATH!): Live AI MUST immediately pivot onto the upper platform
        // and report appliedMemoryLesson == true!
        LivePlanner p2;
        auto plan2 = p2.plan(s, w, {}, cfg, nullptr, &slice);
        assert(plan2.survivedHorizon && plan2.appliedMemoryLesson
            && "Live AI must immediately learn from a single past death and flag appliedMemoryLesson!");
        float maxY2 = 0.f;
        for (auto const& pt : plan2.bestPath) maxY2 = std::max(maxY2, pt.y);
        assert(maxY2 >= kGroundFloorY + 75.f
            && "Learned DeathLesson must steer Attempt #2 onto the alternate upper platform!");
    }

    // 2. Spider Mechanics Exact Physics & High-Speed Spider Gauntlet (60/144/240Hz):
    {
        // 2a. Open-sky Spider teleport with NO ceiling bound & NO overhead solid MUST die (not fake +300u floor!).
        SimState skySp{};
        skySp.x = 100.f; skySp.y = kGroundFloorY + 13.5f; skySp.mode = PlayerMode::Spider;
        skySp.onGround = true; skySp.hasCeiling = false; skySp.upsideDown = false;
        std::vector<WorldObject> empty;
        ActivatedSet act{};
        PhysicsSim::step(skySp, true, 1.f / 240.f, empty, act, 0.f);
        assert(!skySp.alive && "Spider teleporting into open sky with no ceiling MUST die!");

        // 2b. Toggle-disabled ceiling block is passed through (groupEffectCount!), while active
        //     Solid/Passable platforms catch Spider cleanly in both directions (exact GD 2.2091)!
        int id = 35100;
        WorldObject toggledPlat = mkBox(id, ObjectKind::Solid, 120.f, 195.f, 90.f, 30.f); // [180..210]
        toggledPlat.targetGroups[0] = 7;
        toggledPlat.groupCount = 1;
        WorldObject realCeil = mkBox(id, ObjectKind::Solid, 120.f, 315.f, 90.f, 30.f); // [300..330]
        std::vector<WorldObject> passObjs{ toggledPlat, realCeil };
        SimState spUp{};
        spUp.x = 110.f; spUp.y = kGroundFloorY + 13.5f; spUp.mode = PlayerMode::Spider;
        spUp.onGround = true; spUp.hasCeiling = true; spUp.floorY = kGroundFloorY; spUp.ceilingY = 390.f;
        spUp.groupEffects[0] = ActiveGroupEffect{ 7, 0, 0, 0, 0.f, 1 }; // group 7 toggled OFF!
        spUp.groupEffectCount = 1;
        ActivatedSet actP{};
        PhysicsSim::step(spUp, true, 1.f / 240.f, passObjs, actP, 0.f);
        assert(spUp.alive && spUp.upsideDown && std::abs(spUp.y - (300.f - 13.5f)) < 1.f
            && "Spider teleporting UP must pass right through Toggle-disabled blocks!");
        // Re-enable group 7: downward teleport must now land on top of toggledPlat!
        spUp.groupEffects[0].disabled = 0;
        spUp.holding = false;
        PhysicsSim::step(spUp, true, 1.f / 240.f, passObjs, actP, 0.f);
        assert(spUp.alive && !spUp.upsideDown && std::abs(spUp.y - (210.f + 13.5f)) < 1.f
            && "Spider teleporting DOWN must land cleanly once group is re-enabled!");

        // 2c. Circular sawblade corner at Spider landing: AABB overlaps Spider's [87.8..114.8]x[273..300]
        //     after 1 tick dx=+1.3u, but exact circle radius r=20 misses corner (dist=20.34 > 20) -> MUST survive!
        WorldObject saw = mkBox(id, ObjectKind::Hazard, 133.5f, 265.f, 40.f, 40.f); // center (133.5, 265), r=20
        saw.isCircle = true;
        WorldObject ceilB = mkBox(id, ObjectKind::Solid, 100.f, 315.f, 90.f, 30.f); // bot=300 -> Spider y=286.5
        std::vector<WorldObject> sawObjs{ saw, ceilB };
        SimState spSaw{};
        spSaw.x = 100.f; spSaw.y = kGroundFloorY + 13.5f; spSaw.mode = PlayerMode::Spider;
        spSaw.onGround = true; spSaw.hasCeiling = true; spSaw.floorY = kGroundFloorY; spSaw.ceilingY = 390.f;
        ActivatedSet actS{};
        PhysicsSim::step(spSaw, true, 1.f / 240.f, sawObjs, actS, 0.f);
        assert(spSaw.alive && "Spider teleport landing outside circular sawblade radius must survive!");

        // 2d. Spider Orb -> Ceiling Yellow Pad immediate activation!
        WorldObject spOrb = mkBox(id, ObjectKind::SpiderOrb, 110.f, 150.f, 36.f, 36.f);
        spOrb.facingDown = false; // teleports UP!
        WorldObject ceilPad = mkBox(id, ObjectKind::YellowPad, 110.f, 296.f, 28.f, 8.f);
        ceilPad.facingDown = true;
        WorldObject ceilTop = mkBox(id, ObjectKind::Solid, 110.f, 315.f, 90.f, 30.f);
        std::vector<WorldObject> orbPadObjs{ spOrb, ceilPad, ceilTop };
        SimState spO{};
        spO.x = 108.f; spO.y = 150.f; spO.mode = PlayerMode::Cube; spO.onGround = false;
        spO.hasCeiling = true; spO.floorY = kGroundFloorY; spO.ceilingY = 390.f;
        ActivatedSet actO{};
        PhysicsSim::step(spO, true, 1.f / 240.f, orbPadObjs, actO, 0.f);
        assert(spO.alive && spO.upsideDown && spO.vy < -500.f
            && "Spider Orb teleporting onto a ceiling Yellow Pad must trigger the pad immediately!");

        // 2e. Fast 2x/3x Spider Gauntlet (rapid double-teleports + elevated islands + Spider Pads/Orbs) at 60/144/240Hz!
        int gid = 35200;
        std::vector<WorldObject> sg;
        sg.push_back(mkBox(gid, ObjectKind::Solid, 1000.f, kGroundFloorY + 255.f, 2200.f, 30.f)); // ceiling bot=330
        for (float x = 220.f; x <= 340.f; x += 30.f) sg.push_back(mkSpike(gid, x, kGroundFloorY, false));
        for (float x = 400.f; x <= 520.f; x += 30.f) sg.push_back(mkSpike(gid, x, kGroundFloorY + 240.f, true));
        // Mid-island [380..540] forcing rapid double-teleport: ceiling -> mid-island -> ceiling!
        sg.push_back(mkBox(gid, ObjectKind::Solid, 460.f, kGroundFloorY + 95.f, 160.f, 30.f));
        for (float x = 400.f; x <= 680.f; x += 30.f) sg.push_back(mkSpike(gid, x, kGroundFloorY, false));
        sg.push_back(mkBox(gid, ObjectKind::PortalSpeedFaster, 620.f, kGroundFloorY + 120.f, 36.f, 220.f)); // 3x!
        for (float x = 760.f; x <= 910.f; x += 30.f) sg.push_back(mkSpike(gid, x, kGroundFloorY + 240.f, true));
        sg.push_back(mkBox(gid, ObjectKind::SpiderPad, 960.f, kGroundFloorY + 4.f, 28.f, 8.f));
        for (float x = 990.f; x <= 1140.f; x += 30.f) sg.push_back(mkSpike(gid, x, kGroundFloorY, false));
        for (float x = 1230.f; x <= 1380.f; x += 30.f) sg.push_back(mkSpike(gid, x, kGroundFloorY + 240.f, true));
        std::sort(sg.begin(), sg.end(), [](WorldObject const& a, WorldObject const& b) {
            return a.hitbox.minX < b.hitbox.minX;
        });

        for (float hz : { 60.f, 144.f, 240.f }) {
            LivePlanner planner;
            BotConfig cfg{};
            cfg.mode = BotMode::LiveAI; cfg.matchGameFps = true; cfg.detectedGameFps = hz;
            cfg.lookaheadSeconds = 1.55f; cfg.beamWidth = 32;
            SimState st{};
            st.x = 0.f; st.y = kGroundFloorY + 13.5f; st.mode = PlayerMode::Spider; st.onGround = true;
            st.hasCeiling = true; st.floorY = kGroundFloorY; st.ceilingY = kGroundFloorY + 240.f;
            st.playerSpeed = 1.1f; st.speedMultiplier = 5.870002f;
            ActivatedSet actG{};
            float const dt = 1.f / hz;
            int const maxSteps = static_cast<int>(5.0f * hz);
            for (int step = 0; step < maxSteps && st.alive && st.x < 1500.f; ++step) {
                auto pl = planner.plan(st, sg, {}, cfg);
                PhysicsSim::step(st, pl.holdButton, dt, sg, actG, 0.f);
            }
            assert(st.alive && st.x >= 1500.f && "Spider AI must clear 2x->3x rapid Spider gauntlet at 60/144/240Hz!");
        }
    }

    // 3. Dash Orb Exact Physics (Reverse Mode angle, mid-dash Speed Portal, dashMaxDuration/EndBoost) & Course:
    {
        // 3a. Reverse Mode angled Dash Orb: rot=-135 (up-left) must move UP & LEFT!
        int id = 35300;
        WorldObject revDash = mkBox(id, ObjectKind::DashOrb, 500.f, 150.f, 36.f, 36.f);
        revDash.rotationDeg = -135.f;
        std::vector<WorldObject> rObjs{ revDash };
        SimState rs{};
        rs.x = 500.f; rs.y = 150.f; rs.goingLeft = true; rs.onGround = false; rs.mode = PlayerMode::Cube;
        ActivatedSet rAct{};
        PhysicsSim::step(rs, true, 1.f / 60.f, rObjs, rAct, 0.f);
        assert(rs.alive && rs.isDashing && rs.x < 498.f && rs.y > 152.f
            && "Reverse-mode Dash Orb at rot=-135 must dash UP-LEFT!");

        // 3b. Mid-dash Speed Portal immediately accelerates live dash velocity!
        WorldObject d0 = mkBox(id, ObjectKind::DashOrb, 100.f, 150.f, 36.f, 36.f);
        WorldObject sp3x = mkBox(id, ObjectKind::PortalSpeedFaster, 120.f, 150.f, 36.f, 120.f);
        std::vector<WorldObject> spDashObjs{ d0, sp3x };
        SimState ds{};
        ds.x = 100.f; ds.y = 150.f; ds.playerSpeed = 0.7f; ds.speedMultiplier = 5.980002f; ds.onGround = false;
        ActivatedSet dAct{};
        PhysicsSim::step(ds, true, 1.f / 60.f, spDashObjs, dAct, 0.f);
        float const xBefore = ds.x;
        for (int i = 0; i < 6; ++i) PhysicsSim::step(ds, true, 1.f / 60.f, spDashObjs, dAct, 0.f);
        float const xMid = ds.x;
        PhysicsSim::step(ds, true, 1.f / 60.f, spDashObjs, dAct, 0.f);
        float const stepDx = ds.x - xMid;
        assert(ds.isDashing && ds.playerSpeed > 1.2f && stepDx > 7.2f && xMid > xBefore
            && "Mid-dash Speed Portal must immediately accelerate active dash velocity!");

        // 3c. GD 2.2 dashMaxDuration auto-stop + dashEndBoost!
        WorldObject limDash = mkBox(id, ObjectKind::DashOrb, 100.f, 150.f, 36.f, 36.f);
        limDash.dashMaxDuration = 0.10f;
        limDash.dashEndBoost = 8.0f;
        std::vector<WorldObject> limObjs{ limDash };
        SimState ls{};
        ls.x = 100.f; ls.y = 150.f; ls.onGround = false;
        ActivatedSet lAct{};
        for (int i = 0; i < 10; ++i) PhysicsSim::step(ls, true, 1.f / 60.f, limObjs, lAct, 0.f);
        assert(!ls.isDashing && ls.vy > 200.f
            && "GD 2.2 DashRingObject maxDuration must auto-stop dash and apply endBoost!");

        // 3d. Multi-Dash-Orb Release & Gravity-Dash Precision Gauntlet (60/144/240Hz):
        //     Green angled Dash Orb (-30 deg up) -> release cleanly BEFORE ceiling wall to drop onto platform
        //     -> Pink GravityDashOrb (0 deg, flips gravity!) -> hold through floor spikes -> S-Block stop -> land!
        int did = 35400;
        std::vector<WorldObject> dg;
        for (float x = 130.f; x <= 1150.f; x += 30.f) dg.push_back(mkSpike(did, x, kGroundFloorY, false));
        WorldObject gDash = mkBox(did, ObjectKind::DashOrb, 145.f, kGroundFloorY + 42.f, 36.f, 36.f);
        gDash.rotationDeg = -25.f; // climb up-right
        dg.push_back(gDash);
        // Ceiling hazard wall at x=430..490, y=260..350 forces releasing gDash around x=310..370!
        dg.push_back(mkBox(did, ObjectKind::Solid, 460.f, 305.f, 60.f, 90.f));
        // Safe landing platform at x=390..570, top=165!
        dg.push_back(mkBox(did, ObjectKind::Solid, 480.f, 150.f, 180.f, 30.f));
        // GravityDashOrb at x=605, y=195 -> flips gravity upside-down & dashes straight across into S-Block at x=870!
        WorldObject pDash = mkBox(did, ObjectKind::GravityDashOrb, 605.f, 195.f, 36.f, 36.f);
        dg.push_back(pDash);
        dg.push_back(mkBox(did, ObjectKind::BlockS, 870.f, 195.f, 30.f, 90.f));
        // Ceiling safe landing runway at x=850..1260, bot=285!
        dg.push_back(mkBox(did, ObjectKind::Solid, 1055.f, 300.f, 410.f, 30.f));
        std::sort(dg.begin(), dg.end(), [](WorldObject const& a, WorldObject const& b) {
            return a.hitbox.minX < b.hitbox.minX;
        });

        for (float hz : { 60.f, 144.f, 240.f }) {
            LivePlanner planner;
            BotConfig cfg{};
            cfg.mode = BotMode::LiveAI; cfg.matchGameFps = true; cfg.detectedGameFps = hz;
            cfg.lookaheadSeconds = 1.55f; cfg.beamWidth = 32;
            SimState st{};
            st.x = 0.f; st.y = kGroundFloorY + 15.f; st.mode = PlayerMode::Cube; st.onGround = true;
            ActivatedSet actD{};
            float const dt = 1.f / hz;
            int const maxSteps = static_cast<int>(5.0f * hz);
            for (int step = 0; step < maxSteps && st.alive && st.x < 1180.f; ++step) {
                auto pl = planner.plan(st, dg, {}, cfg);
                PhysicsSim::step(st, pl.holdButton, dt, dg, actD, 0.f);
            }
            assert(st.alive && st.x >= 1180.f && st.upsideDown
                && "AI must clear angled Dash Orb release + GravityDashOrb + S-Block gauntlet at 60/144/240Hz!");
        }
    }

    // 4. Duelo Maestro 2-Player Asymmetric Dual (independent P1/P2 planners, partner speed-portal
    //    projection, AND independent per-player PracticeSolver P1/P2 death attribution!):
    {
        int id = 35600;
        std::vector<WorldObject> dm;
        // Divider wall separating Bottom Lane (P1: y=90..240) and Top Lane (P2: y=270..420)
        dm.push_back(mkBox(id, ObjectKind::Solid, 1000.f, 255.f, 2200.f, 30.f)); // [240..270]
        dm.push_back(mkBox(id, ObjectKind::Solid, 1000.f, 435.f, 2200.f, 30.f)); // top ceiling [420..450]

        // Bottom Lane (P1): Cube jumps -> Speed 2x portal (ONLY in P1's lane!) -> Ship tunnel!
        dm.push_back(mkSpike(id, 240.f, 90.f, false));
        dm.push_back(mkSpike(id, 440.f, 90.f, false));
        dm.push_back(mkBox(id, ObjectKind::PortalSpeedFast, 560.f, 165.f, 36.f, 110.f)); // 2x ONLY in P1 lane!
        dm.push_back(mkBox(id, ObjectKind::PortalShip, 660.f, 165.f, 36.f, 110.f));
        for (float x = 780.f; x <= 1440.f; x += 120.f) {
            dm.push_back(mkSpike(id, x, 90.f, false));
            dm.push_back(mkSpike(id, x + 60.f, 240.f, true));
        }

        // Top Lane (P2): Asymmetric Ball -> UFO -> Spider with COMPLETELY different timings from P1!
        for (float x = 260.f; x <= 380.f; x += 30.f) dm.push_back(mkSpike(id, x, 270.f, false));
        for (float x = 470.f; x <= 560.f; x += 30.f) dm.push_back(mkSpike(id, x, 420.f, true));
        dm.push_back(mkBox(id, ObjectKind::PortalUFO, 660.f, 345.f, 36.f, 110.f));
        dm.push_back(mkBox(id, ObjectKind::Solid, 860.f, 305.f, 30.f, 70.f));  // bottom pillar
        dm.push_back(mkBox(id, ObjectKind::Solid, 1080.f, 385.f, 30.f, 70.f)); // top pillar
        dm.push_back(mkBox(id, ObjectKind::PortalSpider, 1200.f, 345.f, 36.f, 110.f));
        for (float x = 1310.f; x <= 1430.f; x += 30.f) dm.push_back(mkSpike(id, x, 270.f, false));

        std::sort(dm.begin(), dm.end(), [](WorldObject const& a, WorldObject const& b) {
            return a.hitbox.minX < b.hitbox.minX;
        });

        for (float hz : { 144.f, 240.f }) {
            LivePlanner planner1, planner2;
            BotConfig cfg{};
            cfg.mode = BotMode::LiveAI; cfg.matchGameFps = true; cfg.detectedGameFps = hz;
            cfg.lookaheadSeconds = 1.55f; cfg.beamWidth = 32;

            SimState p1{}, p2{};
            p1.x = 0.f; p1.y = 105.f; p1.mode = PlayerMode::Cube; p1.onGround = true;
            p1.hasCeiling = true; p1.floorY = 90.f; p1.ceilingY = 420.f;
            p2.x = 0.f; p2.y = 285.f; p2.mode = PlayerMode::Ball; p2.onGround = true;
            p2.hasCeiling = true; p2.floorY = 90.f; p2.ceilingY = 420.f;

            ActivatedSet act1{}, act2{};
            float const dt = 1.f / hz;
            int const maxSteps = static_cast<int>(5.5f * hz);
            for (int step = 0; step < maxSteps && p1.alive && p2.alive && p1.x < 1520.f; ++step) {
                auto plan1 = planner1.plan(p1, dm, {}, cfg);
                // Project any Speed Portal P1's plan hits onto P2's view (mirrors AutoPilotEngine 2P Dual!).
                std::vector<WorldObject> dmP2 = dm;
                for (auto& obj : dmP2) {
                    if (obj.kind >= ObjectKind::PortalSpeedSlow && obj.kind <= ObjectKind::PortalSpeedFastest
                        && !act2.contains(obj.uniqueId)) {
                        for (auto const& pt : plan1.bestPath) {
                            if (pt.x + 15.f >= obj.hitbox.minX && pt.x - 15.f <= obj.hitbox.maxX
                                && pt.y + 15.f >= obj.hitbox.minY && pt.y - 15.f <= obj.hitbox.maxY) {
                                obj.hitbox.minY = 90.f;
                                obj.hitbox.maxY = 450.f;
                                break;
                            }
                        }
                    }
                }
                auto plan2 = planner2.plan(p2, dmP2, {}, cfg);

                float const prevSpeed1 = p1.playerSpeed;
                PhysicsSim::step(p1, plan1.holdButton, dt, dm, act1, 0.f, false);
                if (std::abs(p1.playerSpeed - prevSpeed1) > 0.02f) {
                    // Global GD Speed Portal propagation to P2!
                    p2.playerSpeed = p1.playerSpeed;
                    p2.speedMultiplier = p1.speedMultiplier;
                }
                PhysicsSim::step(p2, plan2.holdButton, dt, dm, act2, 0.f, true);
            }
            assert(p1.alive && p2.alive && p1.x >= 1520.f && p2.x >= 1520.f
                && "Duelo Maestro 2-Player Asymmetric Dual (Cube/Ship + Ball/UFO/Spider + shared speed portal) must pass!");
        }

        // Verify independent P1/P2 PracticeSolver isolation: P2 death mutates ONLY solverP2!
        PracticeSolver solver1, solver2;
        BotConfig hcfg{};
        hcfg.mode = BotMode::Hybrid;
        hcfg.maxAttemptsPerCheckpoint = 12;
        solver1.onCheckpointPlaced(400, 800.f, 165.f, false, PlayerMode::Ship);
        solver2.onCheckpointPlaced(400, 800.f, 345.f, false, PlayerMode::UFO);
        for (int i = 0; i < 3; ++i) {
            solver1.onRespawnAtCheckpoint(400);
            solver2.onRespawnAtCheckpoint(400);
            solver2.observeAppliedInput(450, true);
            solver2.observeAppliedInput(470, false);
            solver2.onPlayerDeath(620, 1020.f, 345.f, PlayerMode::UFO, hcfg);
        }
        assert(!solver1.decideInput(500).has_value()
            && "P2 death must NEVER mutate P1's PracticeSolver in 2-Player Dual!");
        assert(solver2.decideInput(500).has_value()
            && "P2 death must engage solverP2 on P2's independent controls!");
    }

    std::cout << "[PASS] testDeathLearningSpiderDashAndDueloMaestroV219\n";
}

void testDueloMaestroCoopKeysAndDualSyncV220() {
    auto mkBox = [](int& id, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = id++;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };
    auto mkKey = [&](int& id, float cx, float cy, int16_t targetGroup, float sz = 34.5f) {
        WorldObject k = mkBox(id, ObjectKind::TriggerTouch, cx, cy, sz, sz);
        k.triggerActions[0] = TriggerAction{ targetGroup, 0, 0, 0, 1, 0 }; // Toggle OFF targetGroup!
        k.triggerActionCount = 1;
        return k;
    };
    auto addFullWall = [&](std::vector<WorldObject>& vec, int& id, float x, int16_t grp) {
        // Exact Duelo Maestro stacked 60x60 barriers spanning the entire Ship corridor Y=90..390!
        for (float cy = 120.f; cy <= 360.f; cy += 60.f) {
            WorldObject b = mkBox(id, ObjectKind::Solid, x, cy, 34.f, 60.f);
            b.targetGroups[0] = grp;
            b.groupCount = 1;
            vec.push_back(b);
        }
    };

    // 1. EXACT Duelo Maestro 61.3%-62.8% "Drop asimétrico" (X=44380..45760) with 3 consecutive
    //    co-op key pairs (149/150 -> 156/155 -> 149/150 re-enabled at X=45225), Mini/Gravity/3x
    //    split portals at X=44595, AND poisoned DeathLessons at X=44817.1!
    for (bool withPoisonedMem : { false, true }) {
        for (float hz : { 60.f, 144.f, 240.f }) {
            int id = 36000;
            std::vector<WorldObject> world;
            // X=44595: Mini + Normal Gravity + 3x bottom; Regular + Inverse Gravity + 3x top!
            world.push_back(mkBox(id, ObjectKind::PortalMini, 44595.f, 135.f, 36.f, 90.f));
            world.push_back(mkBox(id, ObjectKind::PortalGravityNormal, 44595.f, 135.f, 36.f, 90.f));
            world.push_back(mkBox(id, ObjectKind::PortalSpeedFaster, 44595.f, 135.f, 36.f, 90.f));
            world.push_back(mkBox(id, ObjectKind::PortalRegular, 44595.f, 345.f, 36.f, 90.f));
            world.push_back(mkBox(id, ObjectKind::PortalGravityInverse, 44595.f, 345.f, 36.f, 90.f));
            world.push_back(mkBox(id, ObjectKind::PortalSpeedFaster, 44595.f, 345.f, 36.f, 90.f));

            // Gate 1 (X=44834.5): Key 149 (44715, 135) + Key 150 (44715, 352.5)
            world.push_back(mkKey(id, 44715.f, 135.f, 149));
            world.push_back(mkKey(id, 44715.f, 352.5f, 150));
            addFullWall(world, id, 44834.5f, 149);
            addFullWall(world, id, 44834.5f, 150);

            // Gate 2 (X=45404.5): Key 156 (45277.5, 180) + Key 155 (45285, 322.5)
            world.push_back(mkKey(id, 45277.5f, 180.f, 156, 36.f));
            world.push_back(mkKey(id, 45285.f, 322.5f, 155, 36.f));
            addFullWall(world, id, 45404.5f, 156);
            addFullWall(world, id, 45404.5f, 155);

            // Gate 3 (X=45614.5): Key 149 (45487.5, 172.5) + Key 150 (45495, 345)
            // (Groups 149 & 150 are re-enabled live at X=45225 just like Duelo Maestro's Toggle triggers!)
            world.push_back(mkKey(id, 45487.5f, 172.5f, 149, 36.f));
            world.push_back(mkKey(id, 45495.f, 345.f, 150, 36.f));
            addFullWall(world, id, 45614.5f, 149);
            addFullWall(world, id, 45614.5f, 150);

            std::sort(world.begin(), world.end(), [](WorldObject const& a, WorldObject const& b) {
                return a.hitbox.minX < b.hitbox.minX;
            });

            LevelMemory mem;
            if (withPoisonedMem) {
                std::vector<TraceSample> t;
                t.push_back(TraceSample{ 44740.f, 200.f, 100, false, PlayerMode::Ship, false });
                mem.recordDeathWithTrace(44817.1f, 197.5f, PlayerMode::Ship, false, false, t);
                mem.recordDeathWithTrace(44817.1f, 305.8f, PlayerMode::Ship, true, false, t);
            }

            LivePlanner planner1, planner2;
            BotConfig cfg{};
            cfg.mode = BotMode::LiveAI;
            cfg.matchGameFps = true;
            cfg.detectedGameFps = hz;
            cfg.lookaheadSeconds = 1.55f;
            cfg.beamWidth = 32;

            SimState p1{}, p2{};
            p1.x = 44380.f; p1.y = 200.f; p1.mode = PlayerMode::Ship; p1.onGround = false;
            p1.hasCeiling = true; p1.floorY = 90.f; p1.ceilingY = 390.f;
            p1.playerSpeed = 0.7f; p1.speedMultiplier = 5.980002f; // Slow speed into 3x Drop!
            p2 = p1; p2.y = 290.f; p2.upsideDown = true;

            // Live world disabled-group state (mirrors PlayLayer live m_isGroupDisabled!)
            std::array<bool, 200> disabledGrp{};
            bool reenabled149150 = false;
            ActivatedSet act1{}, act2{};
            PlanResult lastP1{}, lastP2{};
            int planStart1 = 0, planStart2 = 0;
            bool sawBothSurvivingBeforeGate1 = false;
            int keysCollected = 0;

            float const dt = 1.f / hz;
            int const maxSteps = static_cast<int>(6.0f * hz);
            int const replanStride = std::max(1, static_cast<int>(std::lround(hz / 30.f)));
            for (int step = 0; step < maxSteps && p1.alive && p2.alive && p1.x < 45720.f; ++step) {
                int const prog = static_cast<int>(std::lround(static_cast<float>(step) * (480.f / hz)));
                if (!reenabled149150 && p1.x >= 45225.f) {
                    disabledGrp[149] = false;
                    disabledGrp[150] = false;
                    reenabled149150 = true;
                }

                // Build live visible object view (excluding currently disabled groups & already-collected keys!)
                auto buildLiveView = [&](bool isP2) {
                    std::vector<WorldObject> view;
                    view.reserve(world.size());
                    for (auto o : world) {
                        if (o.groupCount > 0 && disabledGrp[static_cast<size_t>(o.targetGroups[0])]) {
                            continue;
                        }
                        if (o.kind == ObjectKind::TriggerTouch && (act1.contains(o.uniqueId) || act2.contains(o.uniqueId))) {
                            continue;
                        }
                        if (act1.contains(o.uniqueId)) o.alreadyActivated = true;
                        if (act2.contains(o.uniqueId)) o.alreadyActivatedP2 = true;
                        if (isP2) o.alreadyActivated = o.alreadyActivatedP2;
                        view.push_back(o);
                    }
                    return view;
                };

                if (step == 0 || (step % replanStride) == 0 || !lastP1.survivedHorizon || !lastP2.survivedHorizon) {
                    MemorySlice ms{};
                    if (withPoisonedMem) mem.queryWindow(p1.x - 120.f, p1.x + 800.f, ms);
                    MemorySlice const* mp = ms.empty() ? nullptr : &ms;

                    auto view1 = buildLiveView(false);
                    LivePlanner::projectTwoPlayerCoopObjects(p1, p2, lastP2, false, view1);
                    lastP1 = planner1.plan(p1, view1, {}, cfg, nullptr, mp);
                    planStart1 = prog;

                    auto view2 = buildLiveView(true);
                    LivePlanner::projectTwoPlayerCoopObjects(p2, p1, lastP1, true, view2);
                    lastP2 = planner2.plan(p2, view2, {}, cfg, nullptr, mp);
                    planStart2 = prog;

                    if (p1.x >= 44580.f && p1.x <= 44700.f && lastP1.survivedHorizon && lastP2.survivedHorizon) {
                        sawBothSurvivingBeforeGate1 = true;
                    }
                }

                auto readHold = [&](PlanResult const& pl, int startProg) {
                    float const su = std::max(1.f, pl.stepProgressUnitsF);
                    size_t const idx = static_cast<size_t>(std::max(0.f, static_cast<float>(prog - startProg) / su));
                    return (idx < pl.actionSchedule.size()) ? pl.actionSchedule[idx] : pl.holdButton;
                };
                bool const h1 = readHold(lastP1, planStart1);
                bool const h2 = readHold(lastP2, planStart2);

                // Step BOTH players against the REAL live world (NO projected keys in physics!)
                auto liveWorld1 = buildLiveView(false);
                auto liveWorld2 = buildLiveView(true);
                float const prevSp1 = p1.playerSpeed;
                float const prevSp2 = p2.playerSpeed;

                SimState prev1 = p1, prev2 = p2;
                PhysicsSim::step(p1, h1, dt, liveWorld1, act1, 0.f, false);
                PhysicsSim::step(p2, h2, dt, liveWorld2, act2, 0.f, true);

                // Mirror global GD speed portal propagation + global Collectible Key group toggling!
                if (std::abs(p1.playerSpeed - prevSp1) > 0.02f) {
                    p2.playerSpeed = p1.playerSpeed;
                    p2.speedMultiplier = p1.speedMultiplier;
                } else if (std::abs(p2.playerSpeed - prevSp2) > 0.02f) {
                    p1.playerSpeed = p2.playerSpeed;
                    p1.speedMultiplier = p2.speedMultiplier;
                }
                for (auto const& o : world) {
                    if (o.kind != ObjectKind::TriggerTouch || o.triggerActionCount == 0) continue;
                    bool const p1Got = act1.contains(o.uniqueId) && !disabledGrp[static_cast<size_t>(o.triggerActions[0].groupId)];
                    bool const p2Got = act2.contains(o.uniqueId) && !disabledGrp[static_cast<size_t>(o.triggerActions[0].groupId)];
                    if ((p1Got || p2Got) && (prev1.x <= o.hitbox.maxX + 20.f || prev2.x <= o.hitbox.maxX + 20.f)) {
                        disabledGrp[static_cast<size_t>(o.triggerActions[0].groupId)] = true;
                        ++keysCollected;
                    }
                }
                // Clear local SimState::groupEffects since live GD disabledGrp tracks them globally!
                p1.groupEffectCount = 0;
                p2.groupEffectCount = 0;
            }
            assert(p1.alive && p2.alive && p1.x >= 45720.f && p2.x >= 45720.f
                && keysCollected >= 6 && sawBothSurvivingBeforeGate1
                && "Duelo Maestro 61%-63% Drop Asimetrico (3 consecutive co-op key gates + poisoned mem) must clear 100%!");
        }
    }

    // 2. Staggered Co-op Key Pair (Duelo Maestro 76.4% dx=330u!): shared-gate wall pairing!
    {
        int id = 36500;
        std::vector<WorldObject> objs;
        objs.push_back(mkKey(id, 1000.f, 165.f, 155));
        objs.push_back(mkKey(id, 1330.f, 345.f, 156)); // 330u staggered X!
        addFullWall(objs, id, 1480.f, 155);
        addFullWall(objs, id, 1480.f, 156);
        std::sort(objs.begin(), objs.end(), [](WorldObject const& a, WorldObject const& b) {
            return a.hitbox.minX < b.hitbox.minX;
        });

        SimState p1{}, p2{};
        p1.x = 800.f; p1.y = 180.f; p1.mode = PlayerMode::Ship; p1.hasCeiling = true; p1.floorY = 90.f; p1.ceilingY = 390.f;
        p2 = p1; p2.y = 320.f; p2.upsideDown = true;

        std::vector<WorldObject> p1Objs = objs;
        LivePlanner::projectTwoPlayerCoopObjects(p1, p2, PlanResult{}, false, p1Objs);
        // Key 155 (lower, owned by P1) keeps exact hitbox; Key 156 (upper, owned by P2) is vertically expanded!
        assert(p1Objs[0].hitbox.height() < 50.f && p1Objs[1].hitbox.height() > 500.f
            && "Staggered dx=330u shared-gate co-op keys must still pair and project partner key!");
    }

    // 3. 1-Player Dual Shared Group Effects (P1 & P2 collect separate keys in 1P Dual!):
    {
        int id = 36600;
        std::vector<WorldObject> objs;
        objs.push_back(mkKey(id, 220.f, 140.f, 149, 44.f));
        objs.push_back(mkKey(id, 220.f, 340.f, 150, 44.f));
        addFullWall(objs, id, 360.f, 149);
        addFullWall(objs, id, 360.f, 150);
        std::sort(objs.begin(), objs.end(), [](WorldObject const& a, WorldObject const& b) {
            return a.hitbox.minX < b.hitbox.minX;
        });

        SimState p1{}, p2{};
        p1.x = 120.f; p1.y = 140.f; p1.mode = PlayerMode::Ship; p1.hasCeiling = true; p1.floorY = 90.f; p1.ceilingY = 390.f;
        p2 = p1; p2.y = 340.f; p2.upsideDown = true;

        LivePlanner lp;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.4f;
        cfg.beamWidth = 32;
        auto pl = lp.plan(p1, objs, {}, cfg, &p2, nullptr);
        assert(pl.survivedHorizon
            && "1P Dual LivePlanner must merge groupEffects across P1 & P2 so dual keys disable stacked walls!");
    }

    // 4. 2-Player Dual Combined Backtrack Cap & 1-to-1 Checkpoint Stack Lockstep:
    {
        PracticeSolver s1, s2;
        BotConfig cfg{};
        cfg.mode = BotMode::Hybrid;
        cfg.maxAttemptsPerCheckpoint = 10;
        s1.onCheckpointPlaced(200, 400.f, 165.f, false, PlayerMode::Ship);
        s2.onCheckpointPlaced(200, 400.f, 345.f, false, PlayerMode::Ship);
        s1.onCheckpointPlaced(500, 900.f, 165.f, false, PlayerMode::Ship);
        s2.onCheckpointPlaced(500, 900.f, 345.f, false, PlayerMode::Ship);
        assert(s1.stats().activeCheckpoints == 2 && s2.stats().activeCheckpoints == 2);

        // Alternate P1 & P2 deaths at exact same spot: 5 P1 + 5 P2 = 10 combined stagnant attempts!
        bool backtracked = false;
        for (int i = 0; i < 14; ++i) {
            s1.onRespawnAtCheckpoint(500);
            s2.onRespawnAtCheckpoint(500);
            bool const p2Died = (i % 2 == 1);
            PracticeSolver& tgt = p2Died ? s2 : s1;
            PracticeSolver& oth = p2Died ? s1 : s2;
            SolverAction act = tgt.onPlayerDeath(660, 1200.f, p2Died ? 345.f : 165.f, PlayerMode::Ship, cfg);
            if (act != SolverAction::BacktrackPopCheckpoint && tgt.canBacktrack()) {
                int const comb = s1.currentStagnantAttempts() + s2.currentStagnantAttempts();
                if (comb >= cfg.maxAttemptsPerCheckpoint) {
                    act = tgt.forceBacktrackPop(660, 1200.f, p2Died ? 345.f : 165.f, PlayerMode::Ship, cfg);
                }
            }
            if (act == SolverAction::BacktrackPopCheckpoint) {
                oth.popCheckpointForSync(true);
                backtracked = true;
                assert(i < 12 && "Alternating P1/P2 deaths must backtrack at combined cap (NOT 2x cap)!");
                break;
            }
        }
        assert(backtracked && s1.stats().activeCheckpoints == 1 && s2.stats().activeCheckpoints == 1
            && "2P Dual backtrack must pop BOTH P1 & P2 checkpoint stacks in 1-to-1 lockstep!");
    }

    std::cout << "[PASS] testDueloMaestroCoopKeysAndDualSyncV220\n";
}

void testProjectAuditFixesAndOptimizationsV221() {
    auto mkBox = [](int& id, ObjectKind k, float cx, float cy, float w, float h) {
        WorldObject o{};
        o.uniqueId = id++;
        o.kind = k;
        o.hitbox = Rect{ cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f };
        return o;
    };

    // 1. SpiderOrb Pre-Update Exact Single-Action Semantics:
    //    Clicking an already-overlapped SpiderOrb in Spider / Ball / Cube / Robot mode MUST land
    //    cleanly on the target ceiling without double-teleporting back or firing a phantom jump/flip!
    {
        int id = 42000;
        WorldObject spOrb = mkBox(id, ObjectKind::SpiderOrb, 110.f, 150.f, 36.f, 36.f);
        spOrb.facingDown = false; // teleports UP to ceiling!
        WorldObject ceilSolid = mkBox(id, ObjectKind::Solid, 110.f, 315.f, 120.f, 30.f); // minY = 300
        std::vector<WorldObject> objs{ spOrb, ceilSolid };

        for (PlayerMode m : { PlayerMode::Spider, PlayerMode::Ball, PlayerMode::Cube, PlayerMode::Robot }) {
            SimState st{};
            st.x = 108.f;
            st.y = 150.f;
            st.mode = m;
            st.onGround = false;
            st.hasCeiling = true;
            st.floorY = kGroundFloorY;
            st.ceilingY = 390.f;
            ActivatedSet act{};
            PhysicsSim::step(st, true, 1.f / 240.f, objs, act, 0.f);
            float const expectedY = 300.f - PhysicsSim::outerHalfSize(st);
            assert(st.alive && st.upsideDown && st.onGround
                && std::abs(st.y - expectedY) < 1.5f
                && std::abs(st.vy) < 1.0f
                && "Pre-update SpiderOrb click must land cleanly on ceiling without phantom jump/flip/double-teleport!");
        }
    }

    // 2. Toggle-Disabled Door Face-Occlusion Fix + 4-Group Multi-Switch Door Support:
    //    A Toggle-disabled barrier sitting flush on top of a floor step block must NEVER
    //    occlude landing/walking on that step block, and a single TriggerTouch key can open 4 groups!
    {
        int id = 42100;
        WorldObject stepBlock1 = mkBox(id, ObjectKind::Solid, 162.5f, 105.f, 85.f, 30.f);  // [120..205] x [90..120]
        WorldObject stepBlock2 = mkBox(id, ObjectKind::Solid, 272.5f, 105.f, 135.f, 30.f); // [205..340] x [90..120]
        WorldObject doorA = mkBox(id, ObjectKind::Solid, 220.f, 135.f, 30.f, 30.f);        // [205..235] x [120..150] flush on stepBlock2!
        doorA.targetGroups[0] = 41; doorA.groupCount = 1;
        WorldObject doorB = mkBox(id, ObjectKind::Solid, 220.f, 165.f, 30.f, 30.f);
        doorB.targetGroups[0] = 42; doorB.groupCount = 1;
        WorldObject spikeC = mkBox(id, ObjectKind::Hazard, 255.f, 126.f, 12.f, 12.f);
        spikeC.targetGroups[0] = 43; spikeC.groupCount = 1;
        WorldObject spikeD = mkBox(id, ObjectKind::Hazard, 285.f, 126.f, 12.f, 12.f);
        spikeD.targetGroups[0] = 44; spikeD.groupCount = 1;

        WorldObject quadKey = mkBox(id, ObjectKind::TriggerTouch, 165.f, 138.f, 30.f, 30.f);
        quadKey.triggerActionCount = 4;
        quadKey.triggerActions[0] = TriggerAction{ 41, 0, 0, 0, 1, 0 };
        quadKey.triggerActions[1] = TriggerAction{ 42, 0, 0, 0, 1, 0 };
        quadKey.triggerActions[2] = TriggerAction{ 43, 0, 0, 0, 1, 0 };
        quadKey.triggerActions[3] = TriggerAction{ 44, 0, 0, 0, 1, 0 };

        std::vector<WorldObject> objs{ stepBlock1, quadKey, stepBlock2, doorA, doorB, spikeC, spikeD };
        SimState cube{};
        cube.x = 140.f;
        cube.y = 142.f; // lands onto stepBlock1 (y=135), collects quadKey, and crosses onto stepBlock2 under disabled doorA!
        cube.vy = -20.f;
        cube.mode = PlayerMode::Cube;
        cube.onGround = false;
        ActivatedSet act{};
        for (int t = 0; t < 130; ++t) {
            PhysicsSim::step(cube, false, 1.f / 240.f, objs, act, 0.f);
            assert(cube.alive && "Cube must open all 4 trigger groups and cross onto stepBlock2 without false door occlusion!");
        }
        assert(cube.x > 295.f && std::abs(cube.y - 135.f) < 1.5f && cube.onGround);
    }

    // 3. 1-Player Dual P2 Memory Corridor Avoidance + bestDualPath Export:
    //    When P1's lower lane [90..220] is open and P2's upper section has two forks ([234..306] vs
    //    [318..390]) where the upper-most P2 fork was marked as a backpropagated dead-end in LevelMemory,
    //    LivePlanner must steer Dual P2 into the safe mid-upper corridor AND export bestDualPath!
    {
        int id = 42200;
        std::vector<WorldObject> objs;
        for (float x = 220.f; x < 790.f; x += 30.f) {
            objs.push_back(mkBox(id, ObjectKind::Solid, x + 15.f, 227.f, 30.f, 14.f)); // P1/P2 divider [220..234]
            objs.push_back(mkBox(id, ObjectKind::Solid, x + 15.f, 312.f, 30.f, 12.f)); // P2 fork divider [306..318]
        }
        std::sort(objs.begin(), objs.end(), [](WorldObject const& a, WorldObject const& b) {
            return a.hitbox.minX < b.hitbox.minX;
        });

        SimState p1{};
        p1.x = 40.f; p1.y = 115.f; p1.mode = PlayerMode::Ship;
        p1.onGround = false; p1.hasCeiling = true; p1.floorY = 90.f; p1.ceilingY = 390.f;

        SimState p2 = p1;
        p2.y = 345.f; // naturally cruises into upper P2 fork [318..390] unless memory steers it down!
        p2.upsideDown = true;

        LevelMemory mem;
        std::vector<Vec2> p2Doomed{ { 250.f, 354.f }, { 330.f, 354.f }, { 410.f, 354.f }, { 490.f, 354.f } };
        mem.recordDoomedPath(p2Doomed, 120.f, 510.f, 354.f);
        MemorySlice slice{};
        mem.queryWindow(0.f, 820.f, slice);

        LivePlanner planner;
        BotConfig cfg{};
        cfg.lookaheadSeconds = 1.35f;
        cfg.beamWidth = 32;
        auto plan = planner.plan(p1, objs, {}, cfg, &p2, &slice);
        assert(plan.survivedHorizon && !plan.bestDualPath.empty()
            && "1-Player Dual plan must survive and export bestDualPath for P2 HUD visualization!");
        assert(plan.appliedMemoryLesson
            && "1-Player Dual planner must evaluate LevelMemory along P2's dualPath and steer P2 away from dead-end fork!");
        assert(plan.bestDualPath.back().y < 306.f
            && "P2 must steer into the safe [234..306] lower-P2 fork away from the memorized [318..390] dead-end!");
    }

    // 4. 2-Player Dual Continuous Segment Projection (Sparse 4x Diagonal Path Straddling Portal/Switch):
    {
        int id = 42400;
        SimState selfSt{};
        selfSt.x = 60.f; selfSt.y = 120.f; selfSt.floorY = 90.f; selfSt.ceilingY = 390.f;
        SimState partnerSt = selfSt;
        partnerSt.y = 260.f;

        PlanResult partnerPlan{};
        // Two sparse vertices 48u apart diagonally straddling X=124, Y=264 (neither vertex within +-15u of box!):
        partnerPlan.bestPath = { { 100.f, 240.f }, { 148.f, 288.f } };

        WorldObject fastPortal = mkBox(id, ObjectKind::PortalSpeedFastest, 124.f, 264.f, 16.f, 16.f);
        WorldObject doorSwitch = mkBox(id, ObjectKind::TriggerTouch, 124.f, 264.f, 16.f, 16.f);
        doorSwitch.triggerActionCount = 1;
        doorSwitch.triggerActions[0] = TriggerAction{ 88, 0, 120, 0, 0, 0 };
        std::vector<WorldObject> projObjs{ fastPortal, doorSwitch };

        LivePlanner::projectTwoPlayerCoopObjects(selfSt, partnerSt, partnerPlan, false, projObjs);
        assert(projObjs[0].hitbox.minY < 0.f && projObjs[0].hitbox.maxY > 500.f
            && "Continuous segment intersection must project partner Speed Portal even between sparse 4x path points!");
        assert(projObjs[1].hitbox.minY < 0.f && projObjs[1].hitbox.maxY > 500.f
            && "Continuous segment intersection must project unpaired partner TriggerTouch switch!");
    }

    // 5. MacroManager Same-Tick 2P Dual Interleaving + Escaped-Quote JSON Roundtrip:
    {
        MacroManager mm;
        mm.startRecording(999, "Crazy \"events\": [1,2,3] \\ \"completed\": false");
        mm.recordStateAnchor(120, false, 77.5f, 105.f, 0.0);
        mm.recordStateAnchor(120, true, 77.5f, 285.f, 0.0);
        // Upgrade P1's state anchor at tick 120 EVEN THOUGH events.back() belongs to P2!
        mm.recordInput(120, true, 1, false, true, 77.5f, 105.f, 1.25);
        mm.recordInput(120, true, 1, true, true, 77.5f, 285.f, -1.25);
        assert(mm.data().events.size() == 2
            && "Same-tick interleaved P1 & P2 inputs must update each player's own tick-120 entry in-place!");
        assert(mm.isHoldingAtTick(120, 1, false) && mm.isHoldingAtTick(120, 1, true));

        mm.recordInput(200, false, 1, false, true, 129.f, 140.f, 3.5);
        mm.recordInput(220, false, 1, true, true, 142.f, 250.f, -2.5);
        mm.markCompleted(300);

        std::string const rawJson = mm.serializeJson();
        MacroData parsed{};
        assert(MacroManager::deserializeJson(rawJson, parsed)
            && "JSON deserializer must ignore escaped schema keywords inside levelName!");
        assert(parsed.completed && parsed.totalTicks == 300 && parsed.events.size() == 4);
        assert(parsed.levelName == "Crazy \"events\": [1,2,3] \\ \"completed\": false");
    }

    // 6. LevelMemory Trap-Orb Exoneration Threshold, Window Filtering, & 2.2 Reverse Self-Healing:
    {
        LevelMemory mem;
        mem.recordOrbLedToDeath(8801, 500.f, 160.f);
        mem.recordOrbLedToDeath(8801, 500.f, 160.f);
        // At failCount == 2, planner has NOT skipped orb 8801 yet — dying earlier at x=480 MUST NOT wipe it!
        mem.exonerateTrapOrbsNear(480.f, 150.f, false);
        assert(mem.trapOrbCount() == 1 && "Unconfirmed 2-fail trap orb must not be prematurely wiped!");

        // 3rd click-death confirms trap orb 8801; queryWindow must expose it locally but NOT 2000u away!
        mem.recordOrbLedToDeath(8801, 500.f, 160.f);
        MemorySlice nearSlice{}, farSlice{};
        mem.queryWindow(350.f, 700.f, nearSlice);
        mem.queryWindow(1800.f, 2400.f, farSlice);
        assert(nearSlice.trapOrbIds.size() == 1 && nearSlice.trapOrbIds[0] == 8801);
        assert(farSlice.empty() && "Positioned trap orbs must not leak into distant MemorySlices!");

        // Reverse-mode (-X) trap orb at x=900: dying after skipping it at x=820 (goingLeft=true) MUST exonerate!
        mem.recordOrbLedToDeath(8802, 900.f, 180.f);
        mem.recordOrbLedToDeath(8802, 900.f, 180.f);
        mem.recordOrbLedToDeath(8802, 900.f, 180.f);
        assert(mem.trapOrbCount() == 2);
        mem.exonerateTrapOrbsNear(820.f, 175.f, true);
        assert(mem.trapOrbCount() == 1 && "Skipping a trap orb and dying downstream in Reverse (-X) mode must exonerate it!");

        // Reverse-mode (-X) safe path self-healing:
        std::vector<Vec2> revDoomed{ { 1420.f, 220.f }, { 1340.f, 220.f }, { 1260.f, 220.f } };
        mem.recordDoomedPath(revDoomed, 1520.f, 1240.f, 220.f);
        assert(mem.dangerZoneCount() >= 3);
        std::vector<Vec2> revSafe{
            { 1500.f, 220.f }, { 1410.f, 220.f }, { 1330.f, 220.f },
            { 1240.f, 220.f }, { 1120.f, 220.f }, { 980.f, 220.f }
        };
        mem.recordSafePath(revSafe);
        assert(mem.dangerZoneCount() == 0 && "Reverse (-X) conquered safe path must self-heal stale backtrack danger zones!");
    }

    // 7. ActivatedSet 24-Slot O(1) Ring Wrap & PracticeSolver Checkpoint Sync Invariants:
    {
        ActivatedSet ring{};
        for (int i = 1; i <= 30; ++i) {
            ring.insert(i * 10);
        }
        assert(ring.count == ActivatedSet::Capacity);
        for (int i = 1; i <= 6; ++i) {
            assert(!ring.contains(i * 10) && "Oldest 6 IDs must be evicted cleanly after 30 inserts into 24-slot ring!");
        }
        for (int i = 7; i <= 30; ++i) {
            assert(ring.contains(i * 10) && "Newest 24 IDs must remain present in ActivatedSet!");
        }

        PracticeSolver ps;
        ps.onCheckpointPlaced(240, 180.f, 105.f, false);
        ps.onCheckpointPlaced(480, 360.f, 105.f, false);
        ps.onCheckpointPlaced(720, 540.f, 105.f, false);
        assert(ps.stats().activeCheckpoints == 3);
        ps.dropOldestCheckpoint(); // Evicts tick 240, keeps 480 & 720
        assert(ps.stats().activeCheckpoints == 2 && ps.activeCheckpointTick() == 720);
        ps.popCheckpointForSync(true); // Pops tick 720, active becomes 480
        assert(ps.stats().activeCheckpoints == 1 && ps.activeCheckpointTick() == 480);
        ps.clearAllCheckpointsKeepMemory();
        assert(ps.stats().activeCheckpoints == 0 && ps.activeCheckpointTick() == 0);
    }

    std::cout << "[PASS] testProjectAuditFixesAndOptimizationsV221\n";
}

} // namespace

int main() {
    std::cout << std::unitbuf;
    testCubeJumpsOverStereoMadnessSpikes();
    testCubeClearsStereoMadnessTripleSpike();
    testCubeUsesOrbsPadsAndDash();
    testShipFliesThroughCorridor();
    testWaveNavigatesTunnel();
    testDeadlocked3xWaveAndMiniWave();
    testDeadlockedRobotMechanics();
    testTightShipAndMiniShipCorridor();
    testDeadlocked69TransitionsAndPerf();
    testPracticeSolverBacktracks();
    testMacroCheckpointReleaseSync();
    testMemoryBrainAndMechanicsV2();
    testDeadlockedMiniWaveCubePortalAndSmartSolverV21();
    testAntiPortalSkipAndRobotGauntletV22();
    testDeadlocked3OrbChainAnd95LowerRouteV23();
    testToE277AndCustomLevelMechanicsV24();
    testFramePerfect240HzAndFallVisionV25();
    testExtremeDemonsV26();
    testSilentClubstepAndExactGD22091PhysicsV27();
    testRealDemonsAuditV28();
    testSilentClubstepDualAndExact240IntegralV29();
    testCrazy3AsymmetricDualDashAndStopBlockV210();
    testPreMoveDashOrbAndCrazy3EntryV211();
    testAmethystOpeningAndUfoOrbPhysicsV212();
    testAmethystSpiderNoFlipUnderCeilingV213();
    testAdaptiveGameFpsAndDeathLearningV214();
    testTriggerTouchDoorAndGeometricalDominatorV215();
    testAll22MainLevelsGauntletV216();
    testBloodbathAndCataclysmBallV217();
    testBloodbathTransitionAndSolverV218();
    testDeathLearningSpiderDashAndDueloMaestroV219();
    testDueloMaestroCoopKeysAndDualSyncV220();
    testProjectAuditFixesAndOptimizationsV221();
    std::cout << "All GD AutoPilot v2.21.0 core tests passed!\n";
    return 0;
}
