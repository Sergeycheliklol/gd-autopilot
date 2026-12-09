#include "bridge/AutoPilotEngine.hpp"

#include <Geode/Geode.hpp>
#include <Geode/loader/SettingV3.hpp>
#include <Geode/ui/Notification.hpp>

using namespace geode::prelude;
using namespace autopilot;

$on_mod(Loaded) {
    AutoPilotEngine::get().syncConfigFromSettings();

    listenForAllSettingChanges([](std::string_view, std::shared_ptr<SettingV3>) {
        AutoPilotEngine::get().syncConfigFromSettings();
    });

    listenForKeybindSettingPresses("toggle-bot-key", [](Keybind const&, bool down, bool repeat, double) {
        if (!down || repeat) return;
        if (!PlayLayer::get()) return;
        auto& engine = AutoPilotEngine::get();
        engine.setEnabled(!engine.config().enabled, true);
    });

    listenForKeybindSettingPresses("cycle-mode-key", [](Keybind const&, bool down, bool repeat, double) {
        if (!down || repeat) return;
        if (!PlayLayer::get()) return;
        AutoPilotEngine::get().cycleMode();
    });

    listenForKeybindSettingPresses("toggle-trajectory-key", [](Keybind const&, bool down, bool repeat, double) {
        if (!down || repeat) return;
        if (!PlayLayer::get()) return;
        auto& engine = AutoPilotEngine::get();
        bool next = !engine.config().drawTrajectory;
        engine.setDrawTrajectory(next);
        Notification::create(
            next ? "AI Trajectory Overlay: ON" : "AI Trajectory Overlay: OFF",
            NotificationIcon::Info,
            1.2f
        )->show();
    });

    listenForKeybindSettingPresses("toggle-hud-key", [](Keybind const&, bool down, bool repeat, double) {
        if (!down || repeat) return;
        if (!PlayLayer::get()) return;
        auto& engine = AutoPilotEngine::get();
        auto const& cfg = engine.config();
        bool currentlyHiddenByReplay = (cfg.mode == BotMode::Replay && cfg.hideHudInReplay);
        if (currentlyHiddenByReplay) {
            engine.setHideHudInReplay(false);
            engine.setShowHud(true);
            return;
        }
        bool next = !cfg.showHud;
        engine.setShowHud(next);
        if (cfg.mode != BotMode::Replay) {
            Notification::create(
                next ? "AutoPilot HUD: ON" : "AutoPilot HUD: OFF",
                NotificationIcon::Info,
                1.0f
            )->show();
        }
    });

    log::info("GD AutoPilot v2.10.0 loaded (Geode v6 / GD 2.2091)");
}
