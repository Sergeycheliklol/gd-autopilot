#pragma once

#include <Geode/Geode.hpp>
#include <Geode/ui/Button.hpp>
#include <Geode/ui/Label.hpp>
#include <Geode/ui/Popup.hpp>
#include <Geode/ui/Toggler.hpp>

namespace autopilot {

// In-game control popup accessible from PauseLayer (Windows & Android friendly).
class AutoPilotPopup : public geode::Popup {
public:
    static AutoPilotPopup* create();

protected:
    bool init();

private:
    void refreshStateLabels();

    geode::Label* m_modeValueLabel = nullptr;
    geode::Label* m_macroStatusLabel = nullptr;
    geode::Toggler* m_enabledToggler = nullptr;
    geode::Toggler* m_safeModeToggler = nullptr;
    geode::Toggler* m_autoPracticeToggler = nullptr;
    geode::Toggler* m_drawPathToggler = nullptr;
    geode::Toggler* m_showHudToggler = nullptr;
    geode::Toggler* m_hideHudReplayToggler = nullptr;
    geode::Toggler* m_matchFpsToggler = nullptr;
};

} // namespace autopilot
