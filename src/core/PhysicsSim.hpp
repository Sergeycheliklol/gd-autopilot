#pragma once

#include "core/Types.hpp"

#include <array>
#include <cstddef>
#include <span>

namespace autopilot {

// Tracks a small set of already-triggered object IDs within a single simulated trajectory
// so pads/orbs/portals do not trigger repeatedly across consecutive substeps.
struct ActivatedSet {
    static constexpr size_t Capacity = 16;
    std::array<int, Capacity> ids{};
    size_t count = 0;

    [[nodiscard]] bool contains(int id) const noexcept {
        if (id == 0) return false;
        for (size_t i = 0; i < count; ++i) {
            if (ids[i] == id) return true;
        }
        return false;
    }

    void insert(int id) noexcept {
        if (id == 0 || contains(id)) return;
        if (count < Capacity) {
            ids[count++] = id;
        } else {
            // Shift oldest entry out (ring behavior)
            for (size_t i = 1; i < Capacity; ++i) {
                ids[i - 1] = ids[i];
            }
            ids[Capacity - 1] = id;
        }
    }
};

struct StepMetrics {
    float nearestHazardDist = 999.f;
    bool hitPortal = false;
    bool hitGamemodePortal = false;
    bool hitSizeOrSpeedPortal = false;
    float portalCenterError = 0.f;
    bool hitOrbOrPad = false;
    bool landed = false;
    bool jumped = false;
    bool flippedGravity = false;
    bool enteredDualPortal = false;
    bool exitedDualPortal = false;
    bool hitTriggerSwitch = false;
};

class PhysicsSim {
public:
    // Horizontal speed in GD world units/second for a given playerSpeed & modifiers.
    [[nodiscard]] static float horizontalSpeed(SimState const& state) noexcept;

    // Outer collision half-extent of the player hitbox.
    [[nodiscard]] static float outerHalfSize(SimState const& state) noexcept;

    // Inner solid-crush collision half-extent (GD uses ~0.3x inner box for block deaths).
    [[nodiscard]] static float innerHalfSize(SimState const& state) noexcept;

    // Outer hitbox rect centered at (state.x, state.y).
    [[nodiscard]] static Rect outerRect(SimState const& state) noexcept;

    // Inner solid-crush hitbox rect centered at (state.x, state.y).
    [[nodiscard]] static Rect innerRect(SimState const& state) noexcept;

    // Advance physics by `dt` seconds with desired button input `holdButton`.
    // `hazardPadding` inflates hazards slightly during AI planning to prefer safe margins.
    static StepMetrics step(
        SimState& state,
        bool holdButton,
        float dt,
        std::span<WorldObject const> objects,
        ActivatedSet& activated,
        float hazardPadding = 1.5f,
        bool isPlayer2 = false
    ) noexcept;

private:
    static void performSpiderTeleport(
        SimState& state,
        std::span<WorldObject const> objects,
        float hazardPadding
    ) noexcept;

    static float evalSlopeSurfaceY(WorldObject const& slope, float x) noexcept;
    static float slopeAirDistance(WorldObject const& slope, float cx, float cy) noexcept;
    static float obbRectSeparation(Rect const& box, WorldObject const& obb) noexcept;
    static float circleRectDistance(Rect const& box, Rect const& circleBounds) noexcept;
    static float rectDistance(Rect const& a, Rect const& b) noexcept;
};

} // namespace autopilot
