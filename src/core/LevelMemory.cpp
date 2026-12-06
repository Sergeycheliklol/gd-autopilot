#include "core/LevelMemory.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace autopilot {

void LevelMemory::clear() noexcept {
    m_dangerZones.clear();
    m_safeWaypoints.clear();
    m_trapOrbs.clear();
    m_dirty = false;
}

void LevelMemory::upsertDangerZone(float x, float y, float radius, int addWeight, bool fromBacktrack) {
    float const mergeDist = fromBacktrack ? 42.f : 28.f;
    float const mergeDist2 = mergeDist * mergeDist;

    for (auto& dz : m_dangerZones) {
        float dx = dz.x - x;
        float dy = dz.y - y;
        if (dx * dx + dy * dy <= mergeDist2) {
            dz.weight = std::min(dz.weight + addWeight, 12);
            dz.radius = std::max(dz.radius, radius);
            dz.fromBacktrack = dz.fromBacktrack || fromBacktrack;
            // Smoothly pull center slightly toward newer observation.
            dz.x = dz.x * 0.7f + x * 0.3f;
            dz.y = dz.y * 0.7f + y * 0.3f;
            m_dirty = true;
            return;
        }
    }

    if (m_dangerZones.size() >= kMaxDangerZones) {
        // Evict weakest non-backtrack zone first so memorized dead-end corridors persist.
        auto evictIt = std::min_element(
            m_dangerZones.begin(), m_dangerZones.end(),
            [](MemoryDangerZone const& a, MemoryDangerZone const& b) {
                int sa = a.weight + (a.fromBacktrack ? 20 : 0);
                int sb = b.weight + (b.fromBacktrack ? 20 : 0);
                return sa < sb;
            }
        );
        if (evictIt != m_dangerZones.end()) {
            m_dangerZones.erase(evictIt);
        }
    }

    m_dangerZones.push_back(MemoryDangerZone{ x, y, radius, std::min(addWeight, 12), fromBacktrack });
    m_dirty = true;
}

void LevelMemory::upsertSafeWaypoint(float x, float y) {
    // Do not reinforce a waypoint sitting right inside a proven-doomed backtrack corridor!
    for (auto const& dz : m_dangerZones) {
        if (!dz.fromBacktrack) continue;
        float dx = dz.x - x;
        float dy = dz.y - y;
        if (dx * dx + dy * dy < (dz.radius * 0.75f) * (dz.radius * 0.75f)) {
            return;
        }
    }

    for (auto& wp : m_safeWaypoints) {
        if (std::abs(wp.x - x) < 55.f && std::abs(wp.y - y) < 42.f) {
            wp.confidence = std::min(wp.confidence + 1, 8);
            wp.x = wp.x * 0.7f + x * 0.3f;
            wp.y = wp.y * 0.7f + y * 0.3f;
            m_dirty = true;
            return;
        }
    }

    if (m_safeWaypoints.size() >= kMaxSafeWaypoints) {
        auto evictIt = std::min_element(
            m_safeWaypoints.begin(), m_safeWaypoints.end(),
            [](SafeMemoryWaypoint const& a, SafeMemoryWaypoint const& b) {
                return a.confidence < b.confidence;
            }
        );
        if (evictIt != m_safeWaypoints.end()) {
            m_safeWaypoints.erase(evictIt);
        }
    }

    m_safeWaypoints.push_back(SafeMemoryWaypoint{ x, y, 1 });
    m_dirty = true;
}

void LevelMemory::recordDeath(float x, float y) {
    upsertDangerZone(x, y, 22.f, 1, false);
}

void LevelMemory::recordDoomedPath(
    std::span<Vec2 const> breadcrumbs,
    float forkX,
    float doomedX,
    float doomedY
) {
    // Always stamp the doomed checkpoint itself with strong radius & weight.
    upsertDangerZone(doomedX, doomedY, 48.f, 6, true);

    // Backpropagate along the breadcrumbs leading from the parent fork into the dead-end!
    // Leave a tiny 45u buffer past forkX so the player can still spawn safely at forkX and turn away.
    float const startMarkX = forkX + 45.f;
    float lastMarkedX = -1e9f;
    for (auto const& pt : breadcrumbs) {
        if (pt.x < startMarkX || pt.x > doomedX + 40.f) continue;
        if (pt.x - lastMarkedX < 55.f) continue;
        upsertDangerZone(pt.x, pt.y, 44.f, 5, true);
        lastMarkedX = pt.x;
    }

    // Remove any stale safe waypoints that turned out to lie inside this doomed corridor.
    std::erase_if(m_safeWaypoints, [&](SafeMemoryWaypoint const& wp) {
        if (wp.x < startMarkX || wp.x > doomedX + 50.f) return false;
        for (auto const& dz : m_dangerZones) {
            if (!dz.fromBacktrack) continue;
            float dx = wp.x - dz.x;
            float dy = wp.y - dz.y;
            if (dx * dx + dy * dy < 34.f * 34.f) return true;
        }
        return false;
    });
}

void LevelMemory::recordSafePath(std::span<Vec2 const> breadcrumbs) {
    if (breadcrumbs.empty()) return;
    float lastSavedX = -1e9f;
    for (auto const& pt : breadcrumbs) {
        if (pt.x - lastSavedX < 75.f) continue;
        upsertSafeWaypoint(pt.x, pt.y);
        lastSavedX = pt.x;
    }
}

void LevelMemory::recordOrbLedToDeath(int orbUniqueId) {
    if (orbUniqueId == 0) return;
    for (auto& t : m_trapOrbs) {
        if (t.uniqueId == orbUniqueId) {
            t.failCount = std::min(t.failCount + 1, 10);
            m_dirty = true;
            return;
        }
    }
    if (m_trapOrbs.size() >= kMaxTrapOrbs) {
        m_trapOrbs.erase(m_trapOrbs.begin());
    }
    m_trapOrbs.push_back(TrapOrbRecord{ orbUniqueId, 1 });
    m_dirty = true;
}

void LevelMemory::recordOrbSucceeded(int orbUniqueId) {
    if (orbUniqueId == 0) return;
    for (auto it = m_trapOrbs.begin(); it != m_trapOrbs.end(); ++it) {
        if (it->uniqueId == orbUniqueId) {
            it->failCount -= 2;
            if (it->failCount <= 0) {
                m_trapOrbs.erase(it);
            }
            m_dirty = true;
            return;
        }
    }
}

void LevelMemory::queryWindow(float minX, float maxX, MemorySlice& outSlice) const {
    outSlice.clear();

    for (auto const& dz : m_dangerZones) {
        if (dz.x + dz.radius >= minX && dz.x - dz.radius <= maxX) {
            outSlice.dangerZones.push_back(dz);
        }
    }
    for (auto const& wp : m_safeWaypoints) {
        if (wp.x >= minX && wp.x <= maxX) {
            outSlice.safeWaypoints.push_back(wp);
        }
    }
    for (auto const& t : m_trapOrbs) {
        if (t.failCount >= 2) {
            outSlice.trapOrbIds.push_back(t.uniqueId);
        }
    }
}

std::string LevelMemory::serializeJson() const {
    std::ostringstream oss;
    oss << "{\"format\":\"gd-autopilot-mem-v1\",\"danger\":[";
    for (size_t i = 0; i < m_dangerZones.size(); ++i) {
        auto const& d = m_dangerZones[i];
        if (i > 0) oss << ',';
        oss << '[' << d.x << ',' << d.y << ',' << d.radius << ',' << d.weight << ','
            << (d.fromBacktrack ? 1 : 0) << ']';
    }
    oss << "],\"safe\":[";
    for (size_t i = 0; i < m_safeWaypoints.size(); ++i) {
        auto const& w = m_safeWaypoints[i];
        if (i > 0) oss << ',';
        oss << '[' << w.x << ',' << w.y << ',' << w.confidence << ']';
    }
    oss << "],\"traps\":[";
    for (size_t i = 0; i < m_trapOrbs.size(); ++i) {
        auto const& t = m_trapOrbs[i];
        if (i > 0) oss << ',';
        oss << '[' << t.uniqueId << ',' << t.failCount << ']';
    }
    oss << "]}";
    return oss.str();
}

namespace {

void parseNestedTuples(
    std::string const& json,
    std::string const& key,
    auto&& onTuple
) {
    size_t kPos = json.find(key);
    if (kPos == std::string::npos) return;
    size_t arrStart = json.find('[', kPos + key.size());
    if (arrStart == std::string::npos) return;

    size_t i = arrStart + 1;
    while (i < json.size()) {
        while (i < json.size() && (json[i] == ' ' || json[i] == ',' || json[i] == '\n' || json[i] == '\r')) ++i;
        if (i >= json.size() || json[i] == ']') break;
        if (json[i] != '[') { ++i; continue; }
        size_t close = json.find(']', i + 1);
        if (close == std::string::npos) break;

        double vals[6]{};
        int count = 0;
        size_t cur = i + 1;
        while (cur < close && count < 6) {
            char* endPtr = nullptr;
            vals[count] = std::strtod(json.c_str() + cur, &endPtr);
            if (!endPtr || endPtr == json.c_str() + cur) break;
            ++count;
            cur = static_cast<size_t>(endPtr - json.c_str());
            while (cur < close && (json[cur] == ',' || json[cur] == ' ')) ++cur;
        }
        onTuple(vals, count);
        i = close + 1;
    }
}

} // namespace

bool LevelMemory::deserializeJson(std::string const& json) {
    if (json.find("gd-autopilot-mem-v1") == std::string::npos) {
        return false;
    }
    clear();

    parseNestedTuples(json, "\"danger\"", [&](double const* v, int n) {
        if (n >= 5 && m_dangerZones.size() < kMaxDangerZones) {
            m_dangerZones.push_back(MemoryDangerZone{
                static_cast<float>(v[0]),
                static_cast<float>(v[1]),
                static_cast<float>(v[2]),
                static_cast<int>(v[3]),
                v[4] > 0.5
            });
        }
    });

    parseNestedTuples(json, "\"safe\"", [&](double const* v, int n) {
        if (n >= 3 && m_safeWaypoints.size() < kMaxSafeWaypoints) {
            m_safeWaypoints.push_back(SafeMemoryWaypoint{
                static_cast<float>(v[0]),
                static_cast<float>(v[1]),
                static_cast<int>(v[2])
            });
        }
    });

    parseNestedTuples(json, "\"traps\"", [&](double const* v, int n) {
        if (n >= 2 && m_trapOrbs.size() < kMaxTrapOrbs) {
            m_trapOrbs.push_back(TrapOrbRecord{
                static_cast<int>(v[0]),
                static_cast<int>(v[1])
            });
        }
    });

    m_dirty = false;
    return true;
}

} // namespace autopilot
