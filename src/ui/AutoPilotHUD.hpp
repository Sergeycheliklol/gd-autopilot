#pragma once

#include <Geode/Geode.hpp>
#include <Geode/ui/Label.hpp>
#include <cstdint>
#include <string>

namespace autopilot {

// Renders the live corner telemetry badge and optional world-space AI trajectory preview.
class AutoPilotHUD : public cocos2d::CCNode {
public:
    static AutoPilotHUD* create(PlayLayer* playLayer);

    void refresh(PlayLayer* playLayer);
    void cleanupWorldOverlay();

protected:
    bool init(PlayLayer* playLayer);

private:
    cocos2d::CCLayerColor* m_bg = nullptr;
    geode::Label* m_titleLabel = nullptr;
    geode::Label* m_detailLabel = nullptr;
    geode::Label* m_noteLabel = nullptr;
    cocos2d::CCDrawNode* m_worldDrawNode = nullptr;

    // Dirty-checking avoids rebuilding BMFont quads and OpenGL buffers on unchanged frames.
    std::string m_lastTitle;
    std::string m_lastDetail;
    std::string m_lastNote;
    uint64_t m_lastPlanVersion = ~uint64_t{ 0 };
    bool m_lastTrajVisible = false;
};

} // namespace autopilot
