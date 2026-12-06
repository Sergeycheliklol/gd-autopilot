#include "ui/AutoPilotHUD.hpp"
#include "bridge/AutoPilotEngine.hpp"

using namespace geode::prelude;

namespace autopilot {

AutoPilotHUD* AutoPilotHUD::create(PlayLayer* playLayer) {
    auto* ret = new AutoPilotHUD();
    if (ret && ret->init(playLayer)) {
        ret->autorelease();
        return ret;
    }
    CC_SAFE_DELETE(ret);
    return nullptr;
}

bool AutoPilotHUD::init(PlayLayer* playLayer) {
    if (!CCNode::init()) return false;

    this->setID("autopilot-hud"_spr);
    auto winSize = CCDirector::sharedDirector()->getWinSize();

    constexpr float kPanelW = 206.f;
    constexpr float kPanelH = 48.f;

    m_bg = CCLayerColor::create(ccc4(10, 14, 24, 175), kPanelW, kPanelH);
    m_bg->setPosition({ 8.f, winSize.height - kPanelH - 8.f });
    this->addChild(m_bg);

    m_titleLabel = Label::create("AUTOPILOT: OFF", "bigFont.fnt");
    m_titleLabel->setAnchorPoint({ 0.f, 1.f });
    m_titleLabel->setScale(0.32f);
    m_titleLabel->setPosition({ 6.f, kPanelH - 4.f });
    m_bg->addChild(m_titleLabel);

    m_detailLabel = Label::create("", "chatFont.fnt");
    m_detailLabel->setAnchorPoint({ 0.f, 1.f });
    m_detailLabel->setScale(0.56f);
    m_detailLabel->setPosition({ 6.f, kPanelH - 18.f });
    m_detailLabel->setColor(ccc3(210, 228, 255));
    m_bg->addChild(m_detailLabel);

    m_noteLabel = Label::create("", "chatFont.fnt");
    m_noteLabel->setAnchorPoint({ 0.f, 1.f });
    m_noteLabel->setScale(0.50f);
    m_noteLabel->setPosition({ 6.f, kPanelH - 32.f });
    m_noteLabel->setColor(ccc3(170, 200, 220));
    m_bg->addChild(m_noteLabel);

    // Attach world-space trajectory drawer directly inside PlayLayer's object layer.
    if (playLayer && playLayer->m_objectLayer) {
        m_worldDrawNode = CCDrawNode::create();
        m_worldDrawNode->setID("autopilot-trajectory-overlay"_spr);
        playLayer->m_objectLayer->addChild(m_worldDrawNode, 999);
    }

    return true;
}

void AutoPilotHUD::cleanupWorldOverlay() {
    if (m_worldDrawNode) {
        m_worldDrawNode->removeFromParent();
        m_worldDrawNode = nullptr;
    }
}

void AutoPilotHUD::refresh(PlayLayer* /*playLayer*/) {
    auto& engine = AutoPilotEngine::get();
    auto const& cfg = engine.config();
    auto snap = engine.hudSnapshot();

    // Update corner HUD badge (can be toggled live with F9 or auto-hidden in Replay).
    bool showBadge = cfg.showHud
        && !(cfg.hideHudInReplay && snap.mode == BotMode::Replay)
        && (snap.enabled || snap.hasSavedMacro);
    if (m_bg) {
        m_bg->setVisible(showBadge);
    }

    if (showBadge) {
        std::string safeTag = snap.safeMode ? " [SAFE]" : " [UNSAFE]";
        if (!snap.enabled) {
            m_titleLabel->setText(fmt::format("AUTOPILOT OFF{}", safeTag));
            m_titleLabel->setColor(ccc3(175, 185, 200));
        } else if (snap.isPlatformer) {
            m_titleLabel->setText("AUTOPILOT (CLASSIC ONLY)");
            m_titleLabel->setColor(ccc3(255, 195, 70));
        } else {
            m_titleLabel->setText(fmt::format("{} {}{}",
                botModeToDisplayName(snap.mode),
                snap.holdingP1 ? "[HOLD]" : "[----]",
                safeTag
            ));
            m_titleLabel->setColor(
                snap.survivedHorizon ? ccc3(95, 255, 145) : ccc3(255, 185, 75)
            );
        }

        if (snap.mode == BotMode::Hybrid || snap.mode == BotMode::PracticeSolver) {
            m_detailLabel->setText(fmt::format(
                "{} | CP:{} Try:{} BT:{} | {:.1f}%",
                playerModeToString(snap.playerMode),
                snap.solverStats.activeCheckpoints,
                snap.solverStats.totalAttempts,
                snap.solverStats.backtracks,
                snap.currentPercent
            ));
        } else {
            m_detailLabel->setText(fmt::format(
                "{} | Tick:{} | {:.1f}%{}",
                playerModeToString(snap.playerMode),
                snap.currentTick,
                snap.currentPercent,
                snap.hasSavedMacro ? " | Macro OK" : ""
            ));
        }

        m_noteLabel->setText(snap.statusNote.empty() ? "F6:Bot | F7:Mode | F8:Path | F9:HUD" : snap.statusNote);
    }

    // Update world-space predicted trajectory drawing.
    if (!m_worldDrawNode) return;
    m_worldDrawNode->clear();

    if (!cfg.drawTrajectory || !snap.enabled || snap.isPlatformer || snap.mode == BotMode::Replay) {
        return;
    }

    auto const& plan = engine.lastPlan();

    // Draw rejected lethal branches in translucent red.
    ccColor4F redLine = ccc4f(1.0f, 0.22f, 0.22f, 0.35f);
    for (auto const& badPath : plan.rejectedPaths) {
        for (size_t i = 1; i < badPath.size(); ++i) {
            m_worldDrawNode->drawSegment(
                CCPoint{ badPath[i - 1].x, badPath[i - 1].y },
                CCPoint{ badPath[i].x, badPath[i].y },
                0.9f,
                redLine
            );
        }
    }

    // Draw selected optimal path in bright green (or amber if evading tight obstacle).
    ccColor4F bestColor = plan.survivedHorizon
        ? ccc4f(0.15f, 1.0f, 0.42f, 0.90f)
        : ccc4f(1.0f, 0.72f, 0.15f, 0.90f);

    for (size_t i = 1; i < plan.bestPath.size(); ++i) {
        m_worldDrawNode->drawSegment(
            CCPoint{ plan.bestPath[i - 1].x, plan.bestPath[i - 1].y },
            CCPoint{ plan.bestPath[i].x, plan.bestPath[i].y },
            1.7f,
            bestColor
        );
    }
    if (!plan.bestPath.empty()) {
        auto const& endPt = plan.bestPath.back();
        m_worldDrawNode->drawDot(CCPoint{ endPt.x, endPt.y }, 3.2f, bestColor);
    }
}

} // namespace autopilot
