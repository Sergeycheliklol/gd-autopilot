#include "ui/AutoPilotHUD.hpp"
#include "bridge/AutoPilotEngine.hpp"

#include <cmath>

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

    constexpr float kPanelW = 242.f;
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

    uint64_t const pv = engine.planVersion();
    int const fpsInt = static_cast<int>(std::lround(snap.activeFps > 1.f ? snap.activeFps : 60.f));
    ++m_framesSinceTextUpdate;
    ++m_framesSinceTrajDraw;

    if (showBadge) {
        int const textStride = std::max(1, fpsInt / 15);
        bool const needTextUpdate = (m_framesSinceTextUpdate >= textStride)
            || (pv != m_lastTextPlanVersion)
            || (snap.enabled != m_lastBadgeEnabled)
            || (snap.holdingP1 != m_lastBadgeHolding)
            || (snap.holdingP2 != m_lastBadgeHoldingP2);
        if (needTextUpdate) {
            m_framesSinceTextUpdate = 0;
            m_lastTextPlanVersion = pv;
            m_lastBadgeEnabled = snap.enabled;
            m_lastBadgeHolding = snap.holdingP1;
            m_lastBadgeHoldingP2 = snap.holdingP2;

            std::string safeTag = snap.safeMode ? " [SAFE]" : " [UNSAFE]";
            std::string titleText;
            ccColor3B titleColor = ccc3(175, 185, 200);
            if (!snap.enabled) {
                titleText = fmt::format("AUTOPILOT OFF{}", safeTag);
            } else if (snap.isPlatformer) {
                titleText = "AUTOPILOT (CLASSIC ONLY)";
                titleColor = ccc3(255, 195, 70);
            } else if (snap.isTwoPlayerDual) {
                titleText = fmt::format("{} 2P[{}{}]",
                    botModeToDisplayName(snap.mode),
                    snap.holdingP1 ? "1" : "-",
                    snap.holdingP2 ? "2" : "-"
                );
                titleColor = snap.survivedHorizon ? ccc3(95, 255, 145) : ccc3(255, 185, 75);
            } else {
                titleText = fmt::format("{} {}{}",
                    botModeToDisplayName(snap.mode),
                    snap.holdingP1 ? "[HOLD]" : "[----]",
                    safeTag
                );
                titleColor = snap.survivedHorizon ? ccc3(95, 255, 145) : ccc3(255, 185, 75);
            }

            if (titleText != m_lastTitle) {
                m_titleLabel->setText(titleText);
                m_lastTitle = std::move(titleText);
            }
            m_titleLabel->setColor(titleColor);

            std::string detailText;
            std::string memTag;
            if (snap.deathLessons > 0) {
                memTag = fmt::format(" L:{} M:{}", snap.deathLessons, snap.memoryNodes);
            } else if (snap.memoryNodes > 0) {
                memTag = fmt::format(" M:{}", snap.memoryNodes);
            }
            if (snap.mode == BotMode::Hybrid || snap.mode == BotMode::PracticeSolver) {
                detailText = fmt::format(
                    "{} {}Hz | CP:{} Try:{} BT:{}{} | {:.1f}%",
                    playerModeToString(snap.playerMode),
                    fpsInt,
                    snap.solverStats.activeCheckpoints,
                    snap.solverStats.totalAttempts,
                    snap.solverStats.backtracks,
                    memTag,
                    snap.currentPercent
                );
            } else {
                detailText = fmt::format(
                    "{} {}Hz | Tick:{}{} | {:.1f}%{}",
                    playerModeToString(snap.playerMode),
                    fpsInt,
                    snap.currentTick,
                    memTag,
                    snap.currentPercent,
                    snap.hasSavedMacro ? " | Macro" : ""
                );
            }
            if (detailText != m_lastDetail) {
                m_detailLabel->setText(detailText);
                m_lastDetail = std::move(detailText);
            }

            std::string noteText = snap.statusNote.empty()
                ? std::string("F6:Bot | F7:Mode | F8:Path | F9:HUD")
                : snap.statusNote;
            if (noteText != m_lastNote) {
                m_noteLabel->setText(noteText);
                m_lastNote = std::move(noteText);
            }
        }
    }

    // Update world-space predicted trajectory drawing ONLY when a new plan was produced,
    // capped at ~30 Hz so OpenGL vertex buffer uploads never drag down 144Hz/240Hz FPS!
    if (!m_worldDrawNode) return;

    bool shouldDrawTraj = cfg.drawTrajectory && snap.enabled && !snap.isPlatformer && snap.mode != BotMode::Replay;
    if (!shouldDrawTraj) {
        if (m_lastTrajVisible) {
            m_worldDrawNode->clear();
            m_lastTrajVisible = false;
        }
        return;
    }

    auto const& plan = engine.lastPlan();
    int const trajStride = std::max(1, fpsInt / 30);
    bool const statusFlipped = (plan.survivedHorizon != m_lastTrajSurvived);
    if (m_lastTrajVisible && (pv == m_lastPlanVersion || (!statusFlipped && m_framesSinceTrajDraw < trajStride))) {
        return;
    }
    m_lastTrajVisible = true;
    m_lastPlanVersion = pv;
    m_lastTrajSurvived = plan.survivedHorizon;
    m_framesSinceTrajDraw = 0;

    m_worldDrawNode->clear();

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

    // Render P2's trajectory in cyan for BOTH 2-Player Asymmetric Dual (Duelo Maestro)
    // AND 1-Player Symmetric/Asymmetric Dual Mode (Hexagon Force, Deadlocked, Bloodbath, CraZy III)!
    if (snap.isTwoPlayerDual) {
        auto const& plan2 = engine.lastPlanP2();
        ccColor4F p2Color = plan2.survivedHorizon
            ? ccc4f(0.15f, 0.85f, 1.0f, 0.88f)
            : ccc4f(1.0f, 0.45f, 0.15f, 0.88f);
        for (size_t i = 1; i < plan2.bestPath.size(); ++i) {
            m_worldDrawNode->drawSegment(
                CCPoint{ plan2.bestPath[i - 1].x, plan2.bestPath[i - 1].y },
                CCPoint{ plan2.bestPath[i].x, plan2.bestPath[i].y },
                1.6f,
                p2Color
            );
        }
        if (!plan2.bestPath.empty()) {
            auto const& end2 = plan2.bestPath.back();
            m_worldDrawNode->drawDot(CCPoint{ end2.x, end2.y }, 3.0f, p2Color);
        }
    } else if (!plan.bestDualPath.empty()) {
        ccColor4F dualColor = plan.survivedHorizon
            ? ccc4f(0.15f, 0.85f, 1.0f, 0.84f)
            : ccc4f(1.0f, 0.45f, 0.15f, 0.84f);
        for (size_t i = 1; i < plan.bestDualPath.size(); ++i) {
            m_worldDrawNode->drawSegment(
                CCPoint{ plan.bestDualPath[i - 1].x, plan.bestDualPath[i - 1].y },
                CCPoint{ plan.bestDualPath[i].x, plan.bestDualPath[i].y },
                1.5f,
                dualColor
            );
        }
        auto const& endDual = plan.bestDualPath.back();
        m_worldDrawNode->drawDot(CCPoint{ endDual.x, endDual.y }, 2.8f, dualColor);
    }
}

} // namespace autopilot
