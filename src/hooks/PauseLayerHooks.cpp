#include "ui/AutoPilotPopup.hpp"

#include <Geode/Geode.hpp>
#include <Geode/modify/PauseLayer.hpp>
#include <Geode/ui/BasedButtonSprite.hpp>
#include <Geode/ui/Label.hpp>

using namespace geode::prelude;
using namespace autopilot;

class $modify(AutoPilotPauseLayer, PauseLayer) {
    void customSetup() {
        PauseLayer::customSetup();

        auto* iconLabel = Label::create("AI", "bigFont.fnt");
        iconLabel->setScale(0.55f);

        auto* spr = CircleButtonSprite::create(
            iconLabel,
            CircleBaseColor::DarkAqua,
            CircleBaseSize::Small
        );

        auto* btn = CCMenuItemSpriteExtra::create(
            spr,
            this,
            menu_selector(AutoPilotPauseLayer::onAutoPilotButton)
        );
        btn->setID("autopilot-button"_spr);

        if (auto* menu = this->getChildByID("right-button-menu")) {
            menu->addChild(btn);
            menu->updateLayout();
        } else if (auto* leftMenu = this->getChildByID("left-button-menu")) {
            leftMenu->addChild(btn);
            leftMenu->updateLayout();
        } else {
            auto winSize = CCDirector::sharedDirector()->getWinSize();
            auto* fallbackMenu = CCMenu::create();
            fallbackMenu->setPosition({ winSize.width - 36.f, winSize.height - 36.f });
            fallbackMenu->addChild(btn);
            this->addChild(fallbackMenu, 10);
        }
    }

    void onAutoPilotButton(CCObject*) {
        if (auto* popup = AutoPilotPopup::create()) {
            popup->show();
        }
    }
};
