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
    // Stamp the doomed checkpoint with lane-accurate radius (28-30u covers the bad fork without
    // poisoning adjacent tight corridors in Extreme Demons like Bloodbath / Slaughterhouse!).
    upsertDangerZone(doomedX, doomedY, 30.f, 4, true);

    // Backpropagate up to 520u before doomedX (still reaches the fork in LIMBO/Deadlocked without
    // poisoning 1000u+ of an earlier single-corridor straight-fly tunnel!).
    float const startMarkX = std::max(forkX + 60.f, doomedX - 520.f);
    float lastMarkedX = -1e9f;
    for (auto const& pt : breadcrumbs) {
        if (pt.x < startMarkX || pt.x > doomedX + 30.f) continue;
        if (pt.x - lastMarkedX < 65.f) continue;
        upsertDangerZone(pt.x, pt.y, 28.f, 4, true);
        lastMarkedX = pt.x;
    }

    // Remove any stale safe waypoints that turned out to lie inside this doomed corridor.
    std::erase_if(m_safeWaypoints, [&](SafeMemoryWaypoint const& wp) {
        if (wp.x < startMarkX || wp.x > doomedX + 40.f) return false;
        for (auto const& dz : m_dangerZones) {
            if (!dz.fromBacktrack) continue;
            float dx = wp.x - dz.x;
            float dy = wp.y - dz.y;
            if (dx * dx + dy * dy < 28.f * 28.f) return true;
        }
        return false;
    });
}

void LevelMemory::recordSafePath(std::span<Vec2 const> breadcrumbs) {
    if (breadcrumbs.empty()) return;

    // Self-healing: if a verified safe path advances >= 180u past a previously marked
    // backtrack zone along this same trajectory, that region was NOT a true dead end!
    float maxSafeX = breadcrumbs.front().x;
    for (auto const& pt : breadcrumbs) {
        if (pt.x > maxSafeX) maxSafeX = pt.x;
    }
    size_t const beforeDanger = m_dangerZones.size();
    std::erase_if(m_dangerZones, [&](MemoryDangerZone const& dz) {
        if (dz.x > maxSafeX - 180.f) return false;
        for (auto const& pt : breadcrumbs) {
            float dx = pt.x - dz.x;
            float dy = pt.y - dz.y;
            if (dx * dx + dy * dy < 58.f * 58.f) {
                return true; // Conquered cleanly past this zone — heal it!
            }
        }
        return false;
    });
    if (m_dangerZones.size() != beforeDanger) {
        m_dirty = true;
    }

    float lastSavedX = -1e9f;
    for (auto const& pt : breadcrumbs) {
        if (pt.x - lastSavedX < 75.f) continue;
        upsertSafeWaypoint(pt.x, pt.y);
        lastSavedX = pt.x;
    }
}

void LevelMemory::recordOrbLedToDeath(int orbUniqueId, float orbX, float orbY) {
    if (orbUniqueId == 0) return;
    for (auto& t : m_trapOrbs) {
        if (t.uniqueId == orbUniqueId) {
            t.failCount = std::min(t.failCount + 1, 10);
            if (orbX != 0.f || orbY != 0.f) {
                t.x = orbX;
                t.y = orbY;
            }
            m_dirty = true;
            return;
        }
    }
    if (m_trapOrbs.size() >= kMaxTrapOrbs) {
        m_trapOrbs.erase(m_trapOrbs.begin());
    }
    m_trapOrbs.push_back(TrapOrbRecord{ orbUniqueId, orbX, orbY, 1 });
    m_dirty = true;
}

void LevelMemory::recordOrbSucceeded(int orbUniqueId) {
    if (orbUniqueId == 0) return;
    for (auto it = m_trapOrbs.begin(); it != m_trapOrbs.end(); ++it) {
        if (it->uniqueId == orbUniqueId) {
            m_trapOrbs.erase(it);
            m_dirty = true;
            return;
        }
    }
}

void LevelMemory::exonerateTrapOrbsNear(float deathX, float deathY) {
    size_t const before = m_trapOrbs.size();
    std::erase_if(m_trapOrbs, [&](TrapOrbRecord const& t) {
        if (t.failCount < 2) return false;
        if (t.x == 0.f && t.y == 0.f) return false;
        float dx = deathX - t.x;
        float dy = std::abs(deathY - t.y);
        // Died shortly AFTER passing a suspected trap orb without clicking it -> orb was required!
        return (dx >= -35.f && dx <= 240.f && dy <= 190.f);
    });
    if (m_trapOrbs.size() != before) {
        m_dirty = true;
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
        // Require >= 3 immediate deaths after clicking before flagging as a confirmed trap orb!
        if (t.failCount >= 3) {
            outSlice.trapOrbIds.push_back(t.uniqueId);
        }
    }
}

std::string LevelMemory::serializeJson() const {
    std::ostringstream oss;
    oss << "{\"format\":\"gd-autopilot-mem-v4\",\"danger\":[";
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
        oss << '[' << t.uniqueId << ',' << t.failCount << ',' << t.x << ',' << t.y << ']';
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
    // Only load v4 memory format (auto-clears pre-v2.7 stale memory learned before exact GD 2.2091
    // pInner ceiling-headbonk & per-tier horizontal speed fixes; keeps all saved 100% macros untouched!).
    if (json.find("gd-autopilot-mem-v4") == std::string::npos) {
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
                n >= 4 ? static_cast<float>(v[2]) : 0.f,
                n >= 4 ? static_cast<float>(v[3]) : 0.f,
                static_cast<int>(v[1])
            });
        }
    });

    m_dirty = false;
    return true;
}

} // namespace autopilot
