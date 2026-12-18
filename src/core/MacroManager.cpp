#include "core/MacroManager.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <locale>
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
    size_t const start = i;
    bool neg = false;
    if (s[i] == '-' || s[i] == '+') {
        neg = (s[i] == '-');
        ++i;
    }
    double intPart = 0.0;
    bool anyDigit = false;
    while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {
        intPart = intPart * 10.0 + static_cast<double>(s[i] - '0');
        anyDigit = true;
        ++i;
    }
    double fracPart = 0.0;
    double fracScale = 1.0;
    if (i < s.size() && s[i] == '.') {
        ++i;
        while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {
            fracPart = fracPart * 10.0 + static_cast<double>(s[i] - '0');
            fracScale *= 10.0;
            anyDigit = true;
            ++i;
        }
    }
    if (!anyDigit) {
        i = start;
        return false;
    }
    double val = intPart + (fracPart / fracScale);
    if (i < s.size() && (s[i] == 'e' || s[i] == 'E')) {
        ++i;
        bool expNeg = false;
        if (i < s.size() && (s[i] == '-' || s[i] == '+')) {
            expNeg = (s[i] == '-');
            ++i;
        }
        int expVal = 0;
        bool expDigits = false;
        while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {
            expVal = std::min(400, expVal * 10 + (s[i] - '0'));
            expDigits = true;
            ++i;
        }
        if (!expDigits) {
            i = start;
            return false;
        }
        val *= std::pow(10.0, expNeg ? -expVal : expVal);
    }
    out = neg ? -val : val;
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

// String-literal-safe top-level JSON key lookup so escaped quotes inside "levelName"
// (e.g. a level named `My "events": test`) can never shadow real schema fields!
bool findKey(std::string const& s, std::string const& key, size_t& valuePos) {
    size_t i = 0;
    while (i < s.size()) {
        if (s[i] != '"') {
            ++i;
            continue;
        }
        size_t const strStart = i + 1;
        ++i;
        bool hasEscape = false;
        while (i < s.size()) {
            char c = s[i++];
            if (c == '\\') {
                hasEscape = true;
                if (i < s.size()) ++i;
            } else if (c == '"') {
                break;
            }
        }
        size_t const strEnd = (i > 0 && s[i - 1] == '"') ? (i - 1) : i;
        size_t afterQuote = i;
        skipWs(s, afterQuote);
        if (afterQuote < s.size() && s[afterQuote] == ':') {
            if (!hasEscape && (strEnd - strStart) == key.size()
                && s.compare(strStart, key.size(), key) == 0) {
                valuePos = afterQuote + 1;
                return true;
            }
            // If this key's value is a string literal, skip past the value string cleanly.
            size_t valIdx = afterQuote + 1;
            skipWs(s, valIdx);
            if (valIdx < s.size() && s[valIdx] == '"') {
                ++valIdx;
                while (valIdx < s.size()) {
                    char vc = s[valIdx++];
                    if (vc == '\\') {
                        if (valIdx < s.size()) ++valIdx;
                    } else if (vc == '"') {
                        break;
                    }
                }
                i = valIdx;
                continue;
            }
        }
    }
    return false;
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
    m_hasRecordedP1 = false;
    m_hasRecordedP2 = false;
}

bool MacroManager::hasButtonEventBeforeOrAt(int maxTick, int button, bool player2) const noexcept {
    auto it = std::upper_bound(
        m_data.events.begin(), m_data.events.end(),
        maxTick,
        [](int t, MacroEvent const& e) { return t < e.tick; }
    );
    while (it != m_data.events.begin()) {
        --it;
        if (it->button == button && it->player2 == player2) {
            return true;
        }
    }
    return false;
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
    // Check all events at `tick` (not just `events.back()`) so interleaved 2-Player Dual P1 & P2
    // anchors or transitions at the exact same tick never create duplicate per-player entries!
    for (size_t idx = m_data.events.size(); idx > 0; --idx) {
        auto& existing = m_data.events[idx - 1];
        if (existing.tick < tick) break;
        if (existing.tick != tick || existing.player2 != player2) continue;
        if (existing.button == button || existing.button == 0) {
            if (button == 1) {
                bool const stateBefore = isHoldingAtTick(tick - 1, 1, player2);
                bool const hasPrior = hasButtonEventBeforeOrAt(tick - 1, 1, player2);
                bool& lastState = player2 ? m_lastRecordedP2 : m_lastRecordedP1;
                bool& hasRec = player2 ? m_hasRecordedP2 : m_hasRecordedP1;
                lastState = down;
                hasRec = true;
                if (hasPrior && existing.button == button && down == stateBefore) {
                    if (hasState || existing.hasState) {
                        existing.down = false;
                        existing.button = 0;
                        if (hasState) {
                            existing.hasState = true;
                            existing.x = x;
                            existing.y = y;
                            existing.yVel = yVel;
                        }
                    } else {
                        m_data.events.erase(m_data.events.begin() + static_cast<std::ptrdiff_t>(idx - 1));
                    }
                    return;
                }
            }
            existing.down = down;
            existing.button = button;
            if (hasState) {
                existing.hasState = true;
                existing.x = x;
                existing.y = y;
                existing.yVel = yVel;
            }
            return;
        }
    }

    if (button == 1) {
        bool& lastState = player2 ? m_lastRecordedP2 : m_lastRecordedP1;
        bool& hasRec = player2 ? m_hasRecordedP2 : m_hasRecordedP1;
        if (hasRec && lastState == down) {
            return;
        }
        lastState = down;
        hasRec = true;
    }

    m_data.events.push_back(MacroEvent{ tick, down, button, player2, hasState, x, y, yVel });
    if (tick > m_data.totalTicks) {
        m_data.totalTicks = tick;
    }
}

void MacroManager::recordStateAnchor(int tick, bool player2, float x, float y, double yVel) {
    for (size_t idx = m_data.events.size(); idx > 0; --idx) {
        auto const& existing = m_data.events[idx - 1];
        if (existing.tick < tick) break;
        if (existing.tick == tick && existing.player2 == player2) {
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
    m_data.totalTicks = m_data.events.empty() ? 0 : std::max(tick, m_data.events.back().tick);
    m_lastRecordedP1 = isHoldingAtTick(tick - 1, 1, false);
    m_lastRecordedP2 = isHoldingAtTick(tick - 1, 1, true);
    m_hasRecordedP1 = hasButtonEventBeforeOrAt(tick - 1, 1, false);
    m_hasRecordedP2 = hasButtonEventBeforeOrAt(tick - 1, 1, true);
}

void MacroManager::truncateAfterTick(int tick) {
    auto it = std::remove_if(
        m_data.events.begin(), m_data.events.end(),
        [tick](MacroEvent const& e) { return e.tick > tick; }
    );
    m_data.events.erase(it, m_data.events.end());
    m_data.totalTicks = m_data.events.empty() ? 0 : std::max(tick, m_data.events.back().tick);
    m_lastRecordedP1 = isHoldingAtTick(tick, 1, false);
    m_lastRecordedP2 = isHoldingAtTick(tick, 1, true);
    m_hasRecordedP1 = hasButtonEventBeforeOrAt(tick, 1, false);
    m_hasRecordedP2 = hasButtonEventBeforeOrAt(tick, 1, true);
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
            if (player2) {
                m_lastRecordedP2 = false;
                m_hasRecordedP2 = true;
            } else {
                m_lastRecordedP1 = false;
                m_hasRecordedP1 = true;
            }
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
    m_hasRecordedP1 = false;
    m_hasRecordedP2 = false;
}

void MacroManager::clear() {
    m_data = MacroData{};
    m_replayCursor = 0;
    m_lastRecordedP1 = false;
    m_lastRecordedP2 = false;
    m_hasRecordedP1 = false;
    m_hasRecordedP2 = false;
}

void MacroManager::resetReplayCursor(int startTick) {
    auto it = std::lower_bound(
        m_data.events.begin(), m_data.events.end(),
        startTick,
        [](MacroEvent const& e, int t) { return e.tick < t; }
    );
    m_replayCursor = static_cast<size_t>(it - m_data.events.begin());
}

void MacroManager::consumeEventsUpTo(int tick, std::vector<MacroEvent>& outEvents) {
    outEvents.clear();
    while (m_replayCursor < m_data.events.size() && m_data.events[m_replayCursor].tick <= tick) {
        outEvents.push_back(m_data.events[m_replayCursor]);
        ++m_replayCursor;
    }
}

bool MacroManager::isHoldingAtTick(int tick, int button, bool player2) const noexcept {
    auto it = std::upper_bound(
        m_data.events.begin(), m_data.events.end(),
        tick,
        [](int t, MacroEvent const& e) { return t < e.tick; }
    );
    while (it != m_data.events.begin()) {
        --it;
        if (it->button == button && it->player2 == player2) {
            return it->down;
        }
    }
    return false;
}

std::string MacroManager::serializeJson() const {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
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
