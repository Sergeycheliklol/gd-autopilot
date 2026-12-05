#pragma once

#include <Geode/Geode.hpp>
#include <Geode/ui/Label.hpp>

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
};

} // namespace autopilot
