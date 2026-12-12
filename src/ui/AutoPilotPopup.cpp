#include "ui/AutoPilotPopup.hpp"
#include "bridge/AutoPilotEngine.hpp"

#include <Geode/ui/GeodeUI.hpp>
#include <Geode/ui/Notification.hpp>

using namespace geode::prelude;

namespace autopilot {

AutoPilotPopup* AutoPilotPopup::create() {
    auto* ret = new AutoPilotPopup();
    if (ret && ret->init()) {
        ret->autorelease();
        return ret;
    }
    CC_SAFE_DELETE(ret);
    return nullptr;
}

bool AutoPilotPopup::init() {
    if (!Popup::init(380.f, 334.f)) return false;

    this->setTitle("GD AutoPilot");
    auto size = m_mainLayer->getContentSize();
    auto& engine = AutoPilotEngine::get();
    auto const& cfg = engine.config();

    auto addToggleRow = [&](float y, std::string const& caption, bool initialValue,
                            Toggler::ToggleCallback cb) -> Toggler* {
        auto* lbl = Label::create(caption, "bigFont.fnt");
        lbl->setAnchorPoint({ 0.f, 0.5f });
        lbl->setScale(0.42f);
        lbl->setPosition({ 28.f, y });
        m_mainLayer->addChild(lbl);

        auto* toggler = Toggler::createWithStandardSprites(0.72f, std::move(cb));
        toggler->setToggled(initialValue, false);
        toggler->setPosition({ size.width - 42.f, y });
        m_mainLayer->addChild(toggler);
        return toggler;
    };

    m_enabledToggler = addToggleRow(276.f, "Enable AutoPilot (F6)", cfg.enabled,
        [this](Toggler*, bool toggled) {
            AutoPilotEngine::get().setEnabled(toggled, true);
            this->refreshStateLabels();
        }
    );

    m_safeModeToggler = addToggleRow(250.f, "Safe Mode (Protect Account)", cfg.safeMode,
        [](Toggler*, bool toggled) {
            AutoPilotEngine::get().setSafeMode(toggled);
        }
    );

    m_autoPracticeToggler = addToggleRow(224.f, "Auto-Enter Practice Mode", cfg.autoPractice,
        [](Toggler*, bool toggled) {
            AutoPilotEngine::get().setAutoPractice(toggled);
        }
    );

    m_matchFpsToggler = addToggleRow(198.f, "Match Configured Hz / FPS", cfg.matchGameFps,
        [](Toggler*, bool toggled) {
            AutoPilotEngine::get().setMatchGameFps(toggled);
        }
    );

    m_drawPathToggler = addToggleRow(172.f, "Draw AI Predicted Path (F8)", cfg.drawTrajectory,
        [](Toggler*, bool toggled) {
            AutoPilotEngine::get().setDrawTrajectory(toggled);
        }
    );

    m_showHudToggler = addToggleRow(146.f, "Show Top-Left HUD (F9)", cfg.showHud,
        [](Toggler*, bool toggled) {
            AutoPilotEngine::get().setShowHud(toggled);
        }
    );

    m_hideHudReplayToggler = addToggleRow(120.f, "Hide HUD During Replay", cfg.hideHudInReplay,
        [](Toggler*, bool toggled) {
            AutoPilotEngine::get().setHideHudInReplay(toggled);
        }
    );

    // Mode selector row
    auto* modeCaption = Label::create("Mode (F7):", "bigFont.fnt");
    modeCaption->setAnchorPoint({ 0.f, 0.5f });
    modeCaption->setScale(0.42f);
    modeCaption->setPosition({ 28.f, 94.f });
    m_mainLayer->addChild(modeCaption);

    m_modeValueLabel = Label::create("", "goldFont.fnt");
    m_modeValueLabel->setScale(0.55f);
    m_modeValueLabel->setPosition({ size.width * 0.53f, 94.f });
    m_mainLayer->addChild(m_modeValueLabel);

    auto* cycleBtnSpr = ButtonSprite::create("Next", 55, true, "goldFont.fnt", "GJ_button_04.png", 26.f, 0.65f);
    auto* cycleBtn = Button::createWithNode(cycleBtnSpr, [this](Button*) {
        AutoPilotEngine::get().cycleMode();
        this->refreshStateLabels();
    });
    cycleBtn->setPosition({ size.width - 54.f, 94.f });
    m_mainLayer->addChild(cycleBtn);

    // Macro status line
    m_macroStatusLabel = Label::create("", "chatFont.fnt");
    m_macroStatusLabel->setScale(0.65f);
    m_macroStatusLabel->setPosition({ size.width * 0.5f, 66.f });
    m_mainLayer->addChild(m_macroStatusLabel);

    // Bottom action buttons row
    auto* solveSpr = ButtonSprite::create("Solve Now", 88, true, "goldFont.fnt", "GJ_button_01.png", 28.f, 0.6f);
    auto* solveBtn = Button::createWithNode(solveSpr, [this](Button*) {
        AutoPilotEngine::get().startPracticeSolveNow();
        this->onClose(nullptr);
    });
    solveBtn->setPosition({ 64.f, 32.f });
    m_mainLayer->addChild(solveBtn);

    auto* replaySpr = ButtonSprite::create("Replay 100%", 96, true, "goldFont.fnt", "GJ_button_02.png", 28.f, 0.58f);
    auto* replayBtn = Button::createWithNode(replaySpr, [this](Button*) {
        AutoPilotEngine::get().startNormalReplayNow();
        this->onClose(nullptr);
    });
    replayBtn->setPosition({ 166.f, 32.f });
    m_mainLayer->addChild(replayBtn);

    auto* clearSpr = ButtonSprite::create("Clear", 56, true, "goldFont.fnt", "GJ_button_06.png", 28.f, 0.58f);
    auto* clearBtn = Button::createWithNode(clearSpr, [this](Button*) {
        AutoPilotEngine::get().clearMacroForCurrentLevel();
        Notification::create("Saved macro & level memory cleared", NotificationIcon::Info, 1.5f)->show();
        this->refreshStateLabels();
    });
    clearBtn->setPosition({ 254.f, 32.f });
    m_mainLayer->addChild(clearBtn);

    auto* settingsSpr = ButtonSprite::create("Config", 66, true, "goldFont.fnt", "GJ_button_04.png", 28.f, 0.58f);
    auto* settingsBtn = Button::createWithNode(settingsSpr, [](Button*) {
        geode::openSettingsPopup(Mod::get());
    });
    settingsBtn->setPosition({ 324.f, 32.f });
    m_mainLayer->addChild(settingsBtn);

    refreshStateLabels();
    return true;
}

void AutoPilotPopup::refreshStateLabels() {
    auto& engine = AutoPilotEngine::get();
    auto const& cfg = engine.config();

    if (m_enabledToggler) m_enabledToggler->setToggled(cfg.enabled, false);
    if (m_safeModeToggler) m_safeModeToggler->setToggled(cfg.safeMode, false);
    if (m_autoPracticeToggler) m_autoPracticeToggler->setToggled(cfg.autoPractice, false);
    if (m_matchFpsToggler) m_matchFpsToggler->setToggled(cfg.matchGameFps, false);
    if (m_drawPathToggler) m_drawPathToggler->setToggled(cfg.drawTrajectory, false);
    if (m_showHudToggler) m_showHudToggler->setToggled(cfg.showHud, false);
    if (m_hideHudReplayToggler) m_hideHudReplayToggler->setToggled(cfg.hideHudInReplay, false);

    if (m_modeValueLabel) {
        m_modeValueLabel->setText(botModeToDisplayName(cfg.mode));
    }

    if (m_macroStatusLabel) {
        size_t memCount = engine.memoryEntryCount();
        if (engine.hasSavedMacroForCurrentLevel()) {
            m_macroStatusLabel->setText(
                memCount > 0
                    ? fmt::format("Saved 100% macro + {} memory entries!", memCount)
                    : "Saved 100% macro available for this level!"
            );
            m_macroStatusLabel->setColor(ccc3(105, 255, 150));
        } else if (memCount > 0) {
            m_macroStatusLabel->setText(
                fmt::format("Level memory active ({} learned nodes) - no 100% macro yet", memCount)
            );
            m_macroStatusLabel->setColor(ccc3(145, 215, 255));
        } else {
            m_macroStatusLabel->setText("No 100% macro saved yet - run Solve Now or Hybrid Mode");
            m_macroStatusLabel->setColor(ccc3(210, 220, 235));
        }
    }
}

} // namespace autopilot
