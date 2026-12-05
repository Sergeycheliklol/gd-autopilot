# GD AutoPilot

Autonomous level-completion mod for **Geometry Dash 2.2091 (Geode v6)**.

## Features

- **Hybrid Mode (Recommended)**: Combines a real-time multi-gamemode lookahead AI pilot with an automatic Practice Mode exact-physics backtrack solver. When the Live AI encounters moving objects, custom triggers, or tight timings, the Practice Solver automatically explores timing variations from checkpoints until it reaches 100%, saves the winning macro, and can replay it cleanly in Normal Mode.
- **Real-Time Lookahead AI**: Reads live hitboxes directly from `PlayLayer` (solids, hazards, slopes, orbs, pads, portals) and runs receding-horizon beam search across Cube, Ship, Ball, UFO, Wave, Robot, Spider, and Swing.
- **Exact-Physics Practice Solver + Backtracking**: Uses Geometry Dash's native 240Hz physics engine and checkpoints, automatically deleting doomed checkpoints and mutating click/hold intervals to climb through difficult timings.
- **Macro Persistence & Replay**: Saves winning 100% input sequences per level ID in JSON and replays them with tick accuracy.
- **Safe Mode (Enabled by Default)**: Protects your account from accidental leaderboard bans by blocking score/percentage submission when AutoPilot is used.
- **In-Game UI & Visualizer**: Quick toggle button in the Pause menu (Windows & Android friendly), real-time HUD badge, native Geode keybinds (`F6`/`F7`/`F8`), and live world-space trajectory rendering.
