#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace autopilot {

struct MacroEvent {
    int tick = 0; // GD 2.2 m_gameState.m_currentProgress (480 units/sec)
    bool down = false;
    int button = 1; // PlayerButton::Jump = 1; 0 = state-anchor keyframe only
    bool player2 = false;
    bool hasState = false;
    float x = 0.f;
    float y = 0.f;
    double yVel = 0.0;
};

struct MacroData {
    int levelId = 0;
    std::string levelName;
    int tps = 480; // m_currentProgress units per second (2 per 240Hz tick)
    int totalTicks = 0;
    bool completed = false;
    std::vector<MacroEvent> events;
};

class MacroManager {
public:
    MacroManager() = default;

    void startRecording(int levelId, std::string levelName);
    void recordInput(
        int tick,
        bool down,
        int button = 1,
        bool player2 = false,
        bool hasState = false,
        float x = 0.f,
        float y = 0.f,
        double yVel = 0.0
    );
    void recordStateAnchor(int tick, bool player2, float x, float y, double yVel);

    // Removes all events with e.tick >= tick (used when reloading a checkpoint at `tick`).
    void truncateAtOrAfterTick(int tick);
    // Removes all events with e.tick > tick.
    void truncateAfterTick(int tick);
    // Ensures the button state at `tick` is explicitly released if it was held before `tick`
    // (matches GD's Practice Mode checkpoint button release so Normal Replay never desyncs).
    void syncCheckpointRelease(
        int tick,
        int button = 1,
        bool player2 = false,
        bool hasState = false,
        float x = 0.f,
        float y = 0.f,
        double yVel = 0.0
    );

    void markCompleted(int finalTick);

    void loadMacro(MacroData data);
    void clear();

    // Replay helpers
    void resetReplayCursor(int startTick = 0);
    void consumeEventsUpTo(int tick, std::vector<MacroEvent>& outEvents);
    [[nodiscard]] bool isHoldingAtTick(int tick, int button = 1, bool player2 = false) const noexcept;

    [[nodiscard]] bool hasCompletedMacro() const noexcept {
        return m_data.completed && !m_data.events.empty();
    }
    [[nodiscard]] bool hasAnyEvents() const noexcept {
        return !m_data.events.empty();
    }
    [[nodiscard]] MacroData const& data() const noexcept { return m_data; }

    [[nodiscard]] std::string serializeJson() const;
    [[nodiscard]] static bool deserializeJson(std::string const& jsonStr, MacroData& outData);

private:
    bool hasButtonEventBeforeOrAt(int maxTick, int button, bool player2) const noexcept;

    MacroData m_data{};
    size_t m_replayCursor = 0;
    bool m_lastRecordedP1 = false;
    bool m_lastRecordedP2 = false;
    bool m_hasRecordedP1 = false;
    bool m_hasRecordedP2 = false;
};

} // namespace autopilot
