#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace autopilot {

struct MacroEvent {
    int tick = 0;
    bool down = false;
    int button = 1; // PlayerButton::Jump = 1
    bool player2 = false;
};

struct MacroData {
    int levelId = 0;
    std::string levelName;
    int tps = 240;
    int totalTicks = 0;
    bool completed = false;
    std::vector<MacroEvent> events;
};

class MacroManager {
public:
    MacroManager() = default;

    void startRecording(int levelId, std::string levelName);
    void recordInput(int tick, bool down, int button = 1, bool player2 = false);
    void truncateAfterTick(int tick);
    void markCompleted(int finalTick);

    void loadMacro(MacroData data);
    void clear();

    // Replay helpers
    void resetReplayCursor(int startTick = 0);
    // Returns all macro events scheduled at or before `tick` that have not yet been consumed.
    void consumeEventsUpTo(int tick, std::vector<MacroEvent>& outEvents);
    [[nodiscard]] bool isHoldingAtTick(int tick, int button = 1, bool player2 = false) const noexcept;

    [[nodiscard]] bool hasCompletedMacro() const noexcept {
        return m_data.completed && !m_data.events.empty();
    }
    [[nodiscard]] bool hasAnyEvents() const noexcept {
        return !m_data.events.empty();
    }
    [[nodiscard]] MacroData const& data() const noexcept { return m_data; }

    // Self-contained JSON serialization (no external JSON dependency in core/).
    [[nodiscard]] std::string serializeJson() const;
    [[nodiscard]] static bool deserializeJson(std::string const& jsonStr, MacroData& outData);

private:
    MacroData m_data{};
    size_t m_replayCursor = 0;
    bool m_lastRecordedP1 = false;
    bool m_lastRecordedP2 = false;
};

} // namespace autopilot
