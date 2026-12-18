#include "bridge/AutoPilotEngine.hpp"
#include "ui/AutoPilotHUD.hpp"

#include <Geode/Geode.hpp>
#include <Geode/modify/GJBaseGameLayer.hpp>
#include <Geode/modify/GJGameLevel.hpp>
#include <Geode/modify/PlayLayer.hpp>

using namespace geode::prelude;
using namespace autopilot;

class $modify(AutoPilotBaseGameLayer, GJBaseGameLayer) {
    void processCommands(float dt, bool isHalfTick, bool isLastTick) {
        // Let GD advance m_gameState.m_currentProgress first so Record and Replay
        // inject inputs on the exact same physics step right before PlayerObject::update.
        GJBaseGameLayer::processCommands(dt, isHalfTick, isLastTick);
        if (!m_isEditor) {
            if (auto* pl = typeinfo_cast<PlayLayer*>(this)) {
                AutoPilotEngine::get().onPhysicsTick(pl, dt, isHalfTick);
            }
        }
    }

    void handleButton(bool down, int button, bool isPlayer1) {
        auto& engine = AutoPilotEngine::get();
        if (!m_isEditor
            && !engine.isInjectingInput()
            && engine.shouldBlockManualInput()
            && button == static_cast<int>(PlayerButton::Jump)) {
            // Prevent stray manual clicks from fighting AutoPilot while it is driving.
            return;
        }
        GJBaseGameLayer::handleButton(down, button, isPlayer1);
    }
};

class $modify(AutoPilotPlayLayer, PlayLayer) {
    struct Fields {
        AutoPilotHUD* m_hud = nullptr;
    };

    bool init(GJGameLevel* level, bool dontCreateObjects) {
        // Initialize engine state BEFORE PlayLayer::init, because PlayLayer::init
        // invokes setupHasCompleted() internally before returning!
        AutoPilotEngine::get().onLevelEntering(level);

        if (!PlayLayer::init(level, dontCreateObjects)) {
            AutoPilotEngine::get().onLevelQuit();
            return false;
        }

        AutoPilotEngine::get().onLevelInitialized(this);

        auto* hud = AutoPilotHUD::create(this);
        if (hud) {
            this->addChild(hud, 100);
            m_fields->m_hud = hud;
        }

        return true;
    }

    void setupHasCompleted() {
        PlayLayer::setupHasCompleted();
        AutoPilotEngine::get().onLevelReady(this);
    }

    void postUpdate(float dt) {
        PlayLayer::postUpdate(dt);
        AutoPilotEngine::get().onPostUpdate(this, dt);
        if (m_fields->m_hud) {
            m_fields->m_hud->refresh(this);
        }
    }

    void destroyPlayer(PlayerObject* player, GameObject* object) {
        bool wasDead = player && player->m_isDead;
        PlayLayer::destroyPlayer(player, object);
        // Only notify solver when the player actually died (ignore anti-cheat dummy or noclip).
        if (player && !wasDead && player->m_isDead && object != m_anticheatSpike) {
            AutoPilotEngine::get().onPlayerDestroyed(this, player);
        }
    }

    CheckpointObject* createCheckpoint() {
        auto* cp = PlayLayer::createCheckpoint();
        if (cp) {
            AutoPilotEngine::get().onCheckpointStored(this, cp);
        }
        return cp;
    }

    void storeCheckpoint(CheckpointObject* checkpoint) {
        PlayLayer::storeCheckpoint(checkpoint);
        AutoPilotEngine::get().onCheckpointStored(this, checkpoint);
    }

    void removeCheckpoint(bool first) {
        if (m_checkpointArray && m_checkpointArray->count() > 0) {
            auto* cp = static_cast<CheckpointObject*>(
                first ? m_checkpointArray->objectAtIndex(0) : m_checkpointArray->lastObject()
            );
            AutoPilotEngine::get().onCheckpointRemoved(cp, first);
        }
        PlayLayer::removeCheckpoint(first);
    }

    void removeAllCheckpoints() {
        AutoPilotEngine::get().onAllCheckpointsRemoved();
        PlayLayer::removeAllCheckpoints();
    }

    void loadFromCheckpoint(CheckpointObject* checkpoint) {
        PlayLayer::loadFromCheckpoint(checkpoint);
        AutoPilotEngine::get().onCheckpointLoaded(this, checkpoint);
    }

    void resetLevel() {
        auto& engine = AutoPilotEngine::get();
        engine.onBeforeLevelReset(this);
        PlayLayer::resetLevel();
        engine.onAfterLevelReset(this);
    }

    void levelComplete() {
        auto& engine = AutoPilotEngine::get();
        engine.onLevelComplete(this);

        if (engine.shouldBlockProgressSave()) {
            // Safe Mode: temporarily enable m_isTestMode so GD shows the completion
            // animation without awarding stars/orbs or submitting progress to servers.
            bool prevTestMode = m_isTestMode;
            m_isTestMode = true;
            PlayLayer::levelComplete();
            m_isTestMode = prevTestMode;
            return;
        }

        PlayLayer::levelComplete();
    }

    void onQuit() {
        if (m_fields->m_hud) {
            m_fields->m_hud->cleanupWorldOverlay();
            m_fields->m_hud = nullptr;
        }
        AutoPilotEngine::get().onLevelQuit();
        PlayLayer::onQuit();
    }
};

class $modify(AutoPilotGameLevel, GJGameLevel) {
    void savePercentage(int percent, bool isPracticeMode, int clicks, int attempts, bool isChkValid) {
        if (AutoPilotEngine::get().shouldBlockProgressSave()) {
            return;
        }
        GJGameLevel::savePercentage(percent, isPracticeMode, clicks, attempts, isChkValid);
    }

    void saveNewScore(int value, int type, int ticks, int clicks, int coins, std::string inputs, bool save) {
        if (AutoPilotEngine::get().shouldBlockProgressSave()) {
            return;
        }
        GJGameLevel::saveNewScore(value, type, ticks, clicks, coins, std::move(inputs), save);
    }
};
