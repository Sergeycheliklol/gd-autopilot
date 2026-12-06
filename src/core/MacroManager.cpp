#include "core/MacroManager.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <iomanip>
#include <sstream>

namespace autopilot {

namespace {

std::string escapeJson(std::string const& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) >= 0x20) {
                    out.push_back(c);
                }
                break;
        }
    }
    return out;
}

void skipWs(std::string const& s, size_t& i) {
    while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) {
        ++i;
    }
}

bool parseIntField(std::string const& s, size_t& i, int& out) {
    skipWs(s, i);
    if (i >= s.size()) return false;
    bool neg = false;
    if (s[i] == '-') {
        neg = true;
        ++i;
    }
    if (i >= s.size() || !std::isdigit(static_cast<unsigned char>(s[i]))) return false;
    int64_t val = 0;
    while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {
        val = val * 10 + (s[i] - '0');
        ++i;
    }
    out = static_cast<int>(neg ? -val : val);
    return true;
}

bool parseDoubleField(std::string const& s, size_t& i, double& out) {
    skipWs(s, i);
    if (i >= s.size()) return false;
    char const* begin = s.c_str() + i;
    char* end = nullptr;
    double val = std::strtod(begin, &end);
    if (end == begin) return false;
    i = static_cast<size_t>(end - s.c_str());
    out = val;
    return true;
}

bool parseBoolField(std::string const& s, size_t& i, bool& out) {
    skipWs(s, i);
    if (s.compare(i, 4, "true") == 0) {
        i += 4;
        out = true;
        return true;
    }
    if (s.compare(i, 5, "false") == 0) {
        i += 5;
        out = false;
        return true;
    }
    return false;
}

bool parseStringField(std::string const& s, size_t& i, std::string& out) {
    skipWs(s, i);
    if (i >= s.size() || s[i] != '"') return false;
    ++i;
    out.clear();
    while (i < s.size()) {
        char c = s[i++];
        if (c == '\\' && i < s.size()) {
            char esc = s[i++];
            switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                default: out.push_back(esc); break;
            }
        } else if (c == '"') {
            return true;
        } else {
            out.push_back(c);
        }
    }
    return false;
}

bool findKey(std::string const& s, std::string const& key, size_t& valuePos) {
    std::string needle = "\"" + key + "\"";
    size_t pos = s.find(needle);
    if (pos == std::string::npos) return false;
    size_t colon = s.find(':', pos + needle.size());
    if (colon == std::string::npos) return false;
    valuePos = colon + 1;
    return true;
}

} // namespace

void MacroManager::startRecording(int levelId, std::string levelName) {
    m_data = MacroData{};
    m_data.levelId = levelId;
    m_data.levelName = std::move(levelName);
    m_data.tps = 480;
    m_data.completed = false;
    m_replayCursor = 0;
    m_lastRecordedP1 = false;
    m_lastRecordedP2 = false;
}

void MacroManager::recordInput(
    int tick,
    bool down,
    int button,
    bool player2,
    bool hasState,
    float x,
    float y,
    double yVel
) {
    if (button == 1) {
        bool& lastState = player2 ? m_lastRecordedP2 : m_lastRecordedP1;
        bool hasPriorButtonEvent = false;
        for (auto it = m_data.events.rbegin(); it != m_data.events.rend(); ++it) {
            if (it->button == 1 && it->player2 == player2) {
                hasPriorButtonEvent = true;
                break;
            }
        }
        if (lastState == down && hasPriorButtonEvent) {
            return;
        }
        lastState = down;
    }

    // If an event or state anchor already exists at the exact same tick for the same player, update it.
    if (!m_data.events.empty()) {
        auto& back = m_data.events.back();
        if (back.tick == tick && back.player2 == player2 && (back.button == button || back.button == 0)) {
            back.down = down;
            back.button = button;
            if (hasState) {
                back.hasState = true;
                back.x = x;
                back.y = y;
                back.yVel = yVel;
            }
            return;
        }
    }

    m_data.events.push_back(MacroEvent{ tick, down, button, player2, hasState, x, y, yVel });
    if (tick > m_data.totalTicks) {
        m_data.totalTicks = tick;
    }
}

void MacroManager::recordStateAnchor(int tick, bool player2, float x, float y, double yVel) {
    if (!m_data.events.empty()) {
        auto const& back = m_data.events.back();
        if (back.tick == tick && back.player2 == player2) {
            return;
        }
    }
    m_data.events.push_back(MacroEvent{ tick, false, 0, player2, true, x, y, yVel });
    if (tick > m_data.totalTicks) {
        m_data.totalTicks = tick;
    }
}

void MacroManager::truncateAtOrAfterTick(int tick) {
    auto it = std::remove_if(
        m_data.events.begin(), m_data.events.end(),
        [tick](MacroEvent const& e) { return e.tick >= tick; }
    );
    m_data.events.erase(it, m_data.events.end());
    m_data.totalTicks = tick;
    m_lastRecordedP1 = isHoldingAtTick(tick - 1, 1, false);
    m_lastRecordedP2 = isHoldingAtTick(tick - 1, 1, true);
}

void MacroManager::truncateAfterTick(int tick) {
    auto it = std::remove_if(
        m_data.events.begin(), m_data.events.end(),
        [tick](MacroEvent const& e) { return e.tick > tick; }
    );
    m_data.events.erase(it, m_data.events.end());
    m_data.totalTicks = tick;
    m_lastRecordedP1 = isHoldingAtTick(tick, 1, false);
    m_lastRecordedP2 = isHoldingAtTick(tick, 1, true);
}

void MacroManager::syncCheckpointRelease(
    int tick,
    int button,
    bool player2,
    bool hasState,
    float x,
    float y,
    double yVel
) {
    bool wasHeld = isHoldingAtTick(tick - 1, button, player2);
    if (wasHeld) {
        recordInput(tick, false, button, player2, hasState, x, y, yVel);
    } else {
        if (button == 1) {
            if (player2) m_lastRecordedP2 = false;
            else m_lastRecordedP1 = false;
        }
        if (hasState) {
            recordStateAnchor(tick, player2, x, y, yVel);
        }
    }
}

void MacroManager::markCompleted(int finalTick) {
    m_data.completed = true;
    m_data.totalTicks = std::max(m_data.totalTicks, finalTick);
}

void MacroManager::loadMacro(MacroData data) {
    std::stable_sort(
        data.events.begin(), data.events.end(),
        [](MacroEvent const& a, MacroEvent const& b) { return a.tick < b.tick; }
    );
    m_data = std::move(data);
    m_replayCursor = 0;
    m_lastRecordedP1 = false;
    m_lastRecordedP2 = false;
}

void MacroManager::clear() {
    m_data = MacroData{};
    m_replayCursor = 0;
    m_lastRecordedP1 = false;
    m_lastRecordedP2 = false;
}

void MacroManager::resetReplayCursor(int startTick) {
    m_replayCursor = 0;
    while (m_replayCursor < m_data.events.size() && m_data.events[m_replayCursor].tick < startTick) {
        ++m_replayCursor;
    }
}

void MacroManager::consumeEventsUpTo(int tick, std::vector<MacroEvent>& outEvents) {
    outEvents.clear();
    while (m_replayCursor < m_data.events.size() && m_data.events[m_replayCursor].tick <= tick) {
        outEvents.push_back(m_data.events[m_replayCursor]);
        ++m_replayCursor;
    }
}

bool MacroManager::isHoldingAtTick(int tick, int button, bool player2) const noexcept {
    bool holding = false;
    for (auto const& e : m_data.events) {
        if (e.tick > tick) break;
        if (e.button == button && e.player2 == player2) {
            holding = e.down;
        }
    }
    return holding;
}

std::string MacroManager::serializeJson() const {
    std::ostringstream oss;
    oss << std::setprecision(8);
    oss << "{\n";
    oss << "  \"format\": \"gd-autopilot-v2\",\n";
    oss << "  \"levelId\": " << m_data.levelId << ",\n";
    oss << "  \"levelName\": \"" << escapeJson(m_data.levelName) << "\",\n";
    oss << "  \"tps\": " << m_data.tps << ",\n";
    oss << "  \"totalTicks\": " << m_data.totalTicks << ",\n";
    oss << "  \"completed\": " << (m_data.completed ? "true" : "false") << ",\n";
    oss << "  \"events\": [\n";
    for (size_t i = 0; i < m_data.events.size(); ++i) {
        auto const& e = m_data.events[i];
        oss << "    [" << e.tick << "," << (e.down ? 1 : 0) << "," << e.button << "," << (e.player2 ? 1 : 0);
        if (e.hasState) {
            oss << "," << e.x << "," << e.y << "," << e.yVel;
        }
        oss << "]";
        if (i + 1 < m_data.events.size()) oss << ",";
        oss << "\n";
    }
    oss << "  ]\n";
    oss << "}\n";
    return oss.str();
}

bool MacroManager::deserializeJson(std::string const& jsonStr, MacroData& outData) {
    MacroData parsed{};
    size_t pos = 0;

    if (findKey(jsonStr, "levelId", pos)) {
        parseIntField(jsonStr, pos, parsed.levelId);
    }
    if (findKey(jsonStr, "levelName", pos)) {
        parseStringField(jsonStr, pos, parsed.levelName);
    }
    if (findKey(jsonStr, "tps", pos)) {
        parseIntField(jsonStr, pos, parsed.tps);
    }
    if (findKey(jsonStr, "totalTicks", pos)) {
        parseIntField(jsonStr, pos, parsed.totalTicks);
    }
    if (findKey(jsonStr, "completed", pos)) {
        parseBoolField(jsonStr, pos, parsed.completed);
    }

    if (!findKey(jsonStr, "events", pos)) {
        return false;
    }

    skipWs(jsonStr, pos);
    if (pos >= jsonStr.size() || jsonStr[pos] != '[') return false;
    ++pos; // enter outer array

    while (pos < jsonStr.size()) {
        skipWs(jsonStr, pos);
        if (pos >= jsonStr.size()) return false;
        if (jsonStr[pos] == ']') {
            ++pos;
            break;
        }
        if (jsonStr[pos] == ',') {
            ++pos;
            continue;
        }
        if (jsonStr[pos] != '[') return false;
        ++pos; // enter [tick, down, button, player2]

        int tick = 0, downInt = 0, button = 1, p2Int = 0;
        if (!parseIntField(jsonStr, pos, tick)) return false;
        skipWs(jsonStr, pos);
        if (pos >= jsonStr.size() || jsonStr[pos] != ',') return false;
        ++pos;
        if (!parseIntField(jsonStr, pos, downInt)) return false;
        skipWs(jsonStr, pos);
        if (pos >= jsonStr.size() || jsonStr[pos] != ',') return false;
        ++pos;
        if (!parseIntField(jsonStr, pos, button)) return false;
        skipWs(jsonStr, pos);
        if (pos >= jsonStr.size() || jsonStr[pos] != ',') return false;
        ++pos;
        if (!parseIntField(jsonStr, pos, p2Int)) return false;
        skipWs(jsonStr, pos);

        bool hasState = false;
        double xVal = 0.0, yVal = 0.0, yVelVal = 0.0;
        if (pos < jsonStr.size() && jsonStr[pos] == ',') {
            ++pos;
            if (!parseDoubleField(jsonStr, pos, xVal)) return false;
            skipWs(jsonStr, pos);
            if (pos >= jsonStr.size() || jsonStr[pos] != ',') return false;
            ++pos;
            if (!parseDoubleField(jsonStr, pos, yVal)) return false;
            skipWs(jsonStr, pos);
            if (pos >= jsonStr.size() || jsonStr[pos] != ',') return false;
            ++pos;
            if (!parseDoubleField(jsonStr, pos, yVelVal)) return false;
            skipWs(jsonStr, pos);
            hasState = true;
        }

        if (pos >= jsonStr.size() || jsonStr[pos] != ']') return false;
        ++pos;

        parsed.events.push_back(MacroEvent{
            tick,
            downInt != 0,
            button,
            p2Int != 0,
            hasState,
            static_cast<float>(xVal),
            static_cast<float>(yVal),
            yVelVal
        });
    }

    outData = std::move(parsed);
    return true;
}

} // namespace autopilot
