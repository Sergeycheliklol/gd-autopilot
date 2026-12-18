# GD AutoPilot

Autonomous level-completion mod for **Geometry Dash 2.2091 (Geode v6)**.

## Features

- **Hybrid Mode (Recommended)**: Combines a real-time multi-gamemode lookahead AI pilot with an automatic Practice Mode exact-physics backtrack solver and persistent per-level memory. When the Live AI encounters moving objects, custom triggers, memory forks, or tight timings, the Practice Solver explores timing variations from checkpoints until it reaches 100%, saves the winning Frame-Fix macro, and can replay it cleanly in Normal Mode.
- **Real-Time Lookahead AI**: Reads live hitboxes directly from `PlayLayer` (solids, hazards, rotated OBBs, sawblades, slopes, D/H/S/J/F/Force blocks, orbs, pads, portals, and interactive Touch/Orb door switches) and runs zero-allocation beam search across Cube, Ship, Ball, UFO, Wave, Robot, Spider, and Swing — including 1-Player and 2-Player Asymmetric Dual Mode.
- **Exact-Physics Practice Solver + Persistent Level Memory**: Uses Geometry Dash's native 240Hz physics engine and checkpoints, automatically deleting doomed checkpoints, backpropagating dead-end memory corridors, learning causal pre-death lessons, and detecting fake trap orbs.
- **Frame-Fix Macro Persistence & Replay**: Saves winning 100% state-anchored input sequences per level ID in JSON and replays them without drift across refresh rates.
- **Safe Mode (Enabled by Default)**: Protects your account from accidental leaderboard bans by blocking score/percentage submission when AutoPilot is used.
- **In-Game UI & Visualizer**: Quick toggle button in the Pause menu (Windows & Android friendly), real-time HUD badge, native Geode keybinds (`F6`/`F7`/`F8`/`F9`), and live world-space trajectory rendering for both Solo and Dual players.
