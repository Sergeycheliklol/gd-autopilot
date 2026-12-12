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
    m_deathLessons.clear();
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

void LevelMemory::recordDeathWithTrace(
    float deathX,
    float deathY,
    PlayerMode mode,
    bool upsideDown,
    bool wasHolding,
    std::span<TraceSample const> recentTrace
) {
    upsertDangerZone(deathX, deathY, 22.f, 1, false);

    // Extract up to 6 upstream approach points (~0.08s..~0.88s before death) in the same gamemode
    // so LivePlanner fixes causal jump/orb/altitude mistakes nearly a full second before impact,
    // without ever leaking penalties backward into a different earlier mode!
    std::array<ApproachPoint, DeathLesson::kMaxApproach> extracted{};
    uint8_t extractedCount = 0;
    if (!recentTrace.empty()) {
        int const endProg = recentTrace.back().progress;
        static constexpr int kLeadProg[DeathLesson::kMaxApproach] = {
            38, 77, 134, 211, 307, 422 // 0.08s, 0.16s, 0.28s, 0.44s, 0.64s, 0.88s @ 480/s
        };
        for (size_t k = 0; k < DeathLesson::kMaxApproach; ++k) {
            int const targetProg = endProg - kLeadProg[k];
            int bestIdx = -1;
            int bestDiff = 36; // within +-0.075s
            for (int i = static_cast<int>(recentTrace.size()) - 1; i >= 0; --i) {
                auto const& s = recentTrace[static_cast<size_t>(i)];
                if (s.mode != mode) continue;
                float const distToDeath2 = (s.x - deathX) * (s.x - deathX) + (s.y - deathY) * (s.y - deathY);
                if (distToDeath2 < 20.f * 20.f) continue;
                int diff = std::abs(s.progress - targetProg);
                if (diff < bestDiff) {
                    bestDiff = diff;
                    bestIdx = i;
                }
            }
            if (bestIdx >= 0) {
                auto const& s = recentTrace[static_cast<size_t>(bestIdx)];
                bool dup = false;
                for (uint8_t e = 0; e < extractedCount; ++e) {
                    float dx = extracted[e].x - s.x;
                    float dy = extracted[e].y - s.y;
                    if (dx * dx + dy * dy < 24.f * 24.f) {
                        dup = true;
                        break;
                    }
                }
                if (!dup) {
                    extracted[extractedCount++] = ApproachPoint{ s.x, s.y, s.holding };
                }
            }
        }
    }

    // Merge with an existing DeathLesson at the same obstacle/state (same mode, gravity, and action).
    constexpr float kMergeDist2 = 24.f * 24.f;
    for (auto& lesson : m_deathLessons) {
        if (lesson.mode != mode || lesson.upsideDown != upsideDown || lesson.wasHolding != wasHolding) {
            continue;
        }
        float dx = lesson.deathX - deathX;
        float dy = lesson.deathY - deathY;
        if (dx * dx + dy * dy <= kMergeDist2) {
            lesson.failCount = std::min(lesson.failCount + 1, 8);
            lesson.deathX = lesson.deathX * 0.7f + deathX * 0.3f;
            lesson.deathY = lesson.deathY * 0.7f + deathY * 0.3f;
            if (extractedCount > 0) {
                lesson.approachCount = extractedCount;
                lesson.approach = extracted;
            }
            m_dirty = true;
            return;
        }
    }

    if (m_deathLessons.size() >= kMaxDeathLessons) {
        auto evictIt = std::min_element(
            m_deathLessons.begin(), m_deathLessons.end(),
            [](DeathLesson const& a, DeathLesson const& b) { return a.failCount < b.failCount; }
        );
        if (evictIt != m_deathLessons.end()) {
            m_deathLessons.erase(evictIt);
        }
    }

    DeathLesson created{};
    created.deathX = deathX;
    created.deathY = deathY;
    created.mode = mode;
    created.upsideDown = upsideDown;
    created.wasHolding = wasHolding;
    created.failCount = 1;
    created.approachCount = extractedCount;
    created.approach = extracted;
    m_deathLessons.push_back(created);
    m_dirty = true;
}

void LevelMemory::recordConqueredRegion(
    std::span<TraceSample const> recentTrace,
    float currentX,
    bool goingLeft
) {
    if (recentTrace.empty() || (m_deathLessons.empty() && m_dangerZones.empty())) return;

    bool changed = false;
    for (size_t i = 0; i < m_deathLessons.size(); ) {
        auto& lesson = m_deathLessons[i];
        float const advance = goingLeft ? (lesson.deathX - currentX) : (currentX - lesson.deathX);
        if (advance < 130.f || advance > 420.f) {
            ++i;
            continue;
        }

        // Verify recentTrace actually traversed past lesson.deathX cleanly on this attempt.
        bool passedLessonX = false;
        bool passedThroughExactSpot = false;
        float lastSavedX = -1e9f;
        for (auto const& s : recentTrace) {
            float const dxSigned = goingLeft ? (lesson.deathX - s.x) : (s.x - lesson.deathX);
            if (dxSigned >= -180.f && dxSigned <= 90.f) {
                if (std::abs(s.x - lastSavedX) >= 65.f) {
                    upsertSafeWaypoint(s.x, s.y);
                    lastSavedX = s.x;
                    changed = true;
                }
            }
            if (std::abs(s.x - lesson.deathX) <= 24.f) {
                passedLessonX = true;
                float const dy = std::abs(s.y - lesson.deathY);
                if (dy <= 12.f && s.holding == lesson.wasHolding
                    && s.mode == lesson.mode && s.upsideDown == lesson.upsideDown) {
                    passedThroughExactSpot = true;
                }
            }
        }

        if (passedLessonX && passedThroughExactSpot) {
            // Self-healing: the AI cleanly survived right through a previous one-off failure spot.
            --lesson.failCount;
            changed = true;
            if (lesson.failCount <= 0) {
                m_deathLessons.erase(m_deathLessons.begin() + static_cast<std::ptrdiff_t>(i));
                continue;
            }
        }
        ++i;
    }

    // Self-healing for danger zones (including stale/false fromBacktrack corridor walls!):
    // If the player passed cleanly through a marked danger zone and survived >= 200u past it
    // (>= 160u for normal death zones), that region is demonstrably traversable, NOT a dead end!
    for (size_t i = 0; i < m_dangerZones.size(); ) {
        auto& dz = m_dangerZones[i];
        float const advance = goingLeft ? (dz.x - currentX) : (currentX - dz.x);
        float const requiredAdvance = dz.fromBacktrack ? 200.f : 160.f;
        if (advance < requiredAdvance || advance > 520.f) {
            ++i;
            continue;
        }

        float const hitRad = std::max(dz.radius + 18.f, 48.f);
        float const hitRad2 = hitRad * hitRad;
        bool traversedZone = false;
        for (auto const& s : recentTrace) {
            float const dx = s.x - dz.x;
            float const dy = s.y - dz.y;
            if (dx * dx + dy * dy <= hitRad2) {
                traversedZone = true;
                break;
            }
        }

        if (traversedZone) {
            dz.weight -= dz.fromBacktrack ? 4 : 1;
            changed = true;
            if (dz.weight <= 0) {
                m_dangerZones.erase(m_dangerZones.begin() + static_cast<std::ptrdiff_t>(i));
                continue;
            }
        }
        ++i;
    }

    if (changed) {
        m_dirty = true;
    }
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

    // Backpropagate up to 520u before doomedX (supports BOTH forward and Reverse 2.2 sections!).
    bool const reverseSeg = (doomedX < forkX - 20.f);
    float const loX = reverseSeg
        ? (doomedX - 30.f)
        : std::max(forkX + 60.f, doomedX - 520.f);
    float const hiX = reverseSeg
        ? std::min(forkX - 60.f, doomedX + 520.f)
        : (doomedX + 30.f);

    float lastMarkedX = -1e9f;
    for (auto const& pt : breadcrumbs) {
        if (pt.x < loX || pt.x > hiX) continue;
        if (std::abs(pt.x - lastMarkedX) < 65.f) continue;
        upsertDangerZone(pt.x, pt.y, 28.f, 4, true);
        lastMarkedX = pt.x;
    }

    // Remove any stale safe waypoints that turned out to lie inside this doomed corridor.
    std::erase_if(m_safeWaypoints, [&](SafeMemoryWaypoint const& wp) {
        if (wp.x < loX - 10.f || wp.x > hiX + 10.f) return false;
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
        if (std::abs(pt.x - lastSavedX) < 75.f) continue;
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
    for (auto const& l : m_deathLessons) {
        bool inWindow = (l.deathX + 40.f >= minX && l.deathX - 40.f <= maxX);
        if (!inWindow) {
            for (uint8_t k = 0; k < l.approachCount; ++k) {
                if (l.approach[k].x + 30.f >= minX && l.approach[k].x - 30.f <= maxX) {
                    inWindow = true;
                    break;
                }
            }
        }
        if (inWindow) {
            outSlice.deathLessons.push_back(l);
        }
    }
}

std::string LevelMemory::serializeJson() const {
    std::ostringstream oss;
    oss << "{\"format\":\"gd-autopilot-mem-v6\",\"danger\":[";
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
    oss << "],\"lessons\":[";
    for (size_t i = 0; i < m_deathLessons.size(); ++i) {
        auto const& l = m_deathLessons[i];
        if (i > 0) oss << ',';
        oss << '[' << l.deathX << ',' << l.deathY << ',' << static_cast<int>(l.mode) << ','
            << (l.upsideDown ? 1 : 0) << ',' << (l.wasHolding ? 1 : 0) << ','
            << l.failCount << ',' << static_cast<int>(l.approachCount);
        for (uint8_t k = 0; k < l.approachCount && k < DeathLesson::kMaxApproach; ++k) {
            oss << ',' << l.approach[k].x << ',' << l.approach[k].y << ','
                << (l.approach[k].holding ? 1 : 0);
        }
        oss << ']';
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

        double vals[32]{};
        int count = 0;
        size_t cur = i + 1;
        while (cur < close && count < 32) {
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
    // Accept v4, v5 (4 approach pts), and v6 (6 approach pts, 0.88s causal horizon).
    bool const isV4 = (json.find("gd-autopilot-mem-v4") != std::string::npos);
    bool const isV5 = (json.find("gd-autopilot-mem-v5") != std::string::npos);
    bool const isV6 = (json.find("gd-autopilot-mem-v6") != std::string::npos);
    if (!isV4 && !isV5 && !isV6) {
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

    if (isV5 || isV6) {
        parseNestedTuples(json, "\"lessons\"", [&](double const* v, int n) {
            if (n >= 7 && m_deathLessons.size() < kMaxDeathLessons) {
                DeathLesson l{};
                l.deathX = static_cast<float>(v[0]);
                l.deathY = static_cast<float>(v[1]);
                int mInt = std::clamp(static_cast<int>(v[2]), 0, 7);
                l.mode = static_cast<PlayerMode>(mInt);
                l.upsideDown = (v[3] > 0.5);
                l.wasHolding = (v[4] > 0.5);
                l.failCount = std::clamp(static_cast<int>(v[5]), 1, 8);
                int cnt = std::clamp(static_cast<int>(v[6]), 0, static_cast<int>(DeathLesson::kMaxApproach));
                uint8_t loaded = 0;
                for (int k = 0; k < cnt; ++k) {
                    int base = 7 + k * 3;
                    if (base + 2 >= n) break;
                    l.approach[loaded++] = ApproachPoint{
                        static_cast<float>(v[base]),
                        static_cast<float>(v[base + 1]),
                        v[base + 2] > 0.5
                    };
                }
                l.approachCount = loaded;
                m_deathLessons.push_back(l);
            }
        });
    }

    m_dirty = false;
    return true;
}

} // namespace autopilot
