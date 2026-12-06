# GD AutoPilot (Geode v6 / Geometry Dash 2.2091)

**[English](#english)** | **[Русский](#русский)**

---

## English

A hybrid autonomous level-completion mod for **Geometry Dash 2.2091** powered by **Geode SDK v6** (Windows / Android / macOS) that plays and beats classic levels on its own.

### How It Works (Hybrid Architecture)

GD AutoPilot combines two AI/solving engines with a state-anchored macro system:

1. **Brain 1 — Real-Time Lookahead AI (`LivePlanner` + `PhysicsSim`)**
   - Reads live object hitboxes directly from `PlayLayer` (blocks, spikes, right-triangle slopes, circular sawblades, one-way passable platforms, D/H/S/J/F/Force blocks, orbs & trigger orbs, jump pads, speed/gravity/teleport/dual/solo portals, and moving/toggleable groups with live velocity extrapolation).
   - Runs zero-allocation spatially-sliced beam search using Geometry Dash 2.2091-calibrated physics (`54²` gravity scaling, asymmetric 4-regime Ship/UFO flight, variable-hold Robot boost, 120Hz Wave/Dual Wave, 4-action 3x UFO & Swing control) across all 8 gamemodes: **Cube, Ship, Ball, UFO, Wave, Robot, Spider, and Swing** — including mini mode, 1P/2P Dual Mode, inverted gravity, dash orbs, and speed portals (`0.5x–4x`).
   - Chooses clean, high-clearance trajectories, clears triple spikes, 3-block Robot pillars, 3x Wave slope/spam corridors, and 3x UFO gauntlets reliably.

2. **Brain 2 — Exact-Physics Practice Mode Solver (`PracticeSolver`) & Persistent Memory Brain (`LevelMemory`)**
   - Whenever the real-time AI dies on tricky 2.2 triggers, moving boss attacks, memory forks, fake orbs, or tight timings, the Practice Solver takes over using **Geometry Dash's native 240Hz physics engine**.
   - Automatically places substep-exact checkpoints while advancing, then systematically sweeps fine-to-coarse timing shifts (`±8..56` progress units), hold extensions, short taps, click suppressions, and evolutionary mutations around the death window.
   - **Persistent Memory Brain (`LevelMemory`)**: Whenever a checkpoint proves doomed and backtracks, the entire dead-end memory corridor is backpropagated back to the fork so the AI immediately takes the real path on the next try — even across long memory sections beyond the lookahead horizon. Also learns verified safe waypoints and detects/skips fake trap orbs, persisted per level in `<GeodeSaveDir>/autopilot.gd-autopilot/memory/level_<id>.json`.

3. **Frame-Fix State-Anchored Macro Recording & Replay (`MacroManager`)**
   - Upon reaching 100%, the winning input sequence is saved as a JSON macro (`<GeodeSaveDir>/autopilot.gd-autopilot/macros/level_<id>.json`) in `gd-autopilot-v2` format.
   - Every input transition, checkpoint respawn, and periodic `0.25s` keyframe records the exact pre-step `(x, y, yVelocity)` physics state so **Normal Mode Replay** stays locked to the solved trajectory without FPS or floating-point drift.
   - Can automatically switch from Practice Mode to Normal Mode after solving to showcase a clean 0%–100% replay.

4. **Safe Mode (Enabled by Default)**
   - Blocks saving stars, percentages, and leaderboard scores (`GJGameLevel::savePercentage`, `saveNewScore`, `m_isTestMode` on `levelComplete`) while AutoPilot is used, keeping your account safe.

### Bot Modes

- **`HYBRID AI+SOLVE` (Recommended)**: Live AI drives the level while Practice Solver places checkpoints, retries difficult sections, backtracks if stuck, and saves a 100% Frame-Fix macro.
- **`LIVE AI`**: Pure real-time lookahead AI without checkpoints or Practice Mode.
- **`PRACTICE SOLVER`**: Pure Practice Mode checkpoint exploration and evolutionary timing search.
- **`MACRO REPLAY`**: Plays back the saved 100% macro in Normal Mode with Frame-Fix accuracy anchoring.

### In-Game Controls

- **Pause Menu (Windows & Android)**: Click the round **AI** button on the right side of the Pause menu to open the `GD AutoPilot` control panel (enable toggle, Safe Mode, Auto-Practice, Trajectory Overlay, mode selector, **Solve Now**, **Replay 100%**, **Clear**, and **Config**).
- **PC Keybinds (customizable in GD Keybinds)**:
  - `F6` — Enable / disable AutoPilot
  - `F7` — Cycle bot mode (`HYBRID AI+SOLVE` → `LIVE AI` → `PRACTICE SOLVER` → `MACRO REPLAY`)
  - `F8` — Toggle predicted AI trajectory overlay (green = chosen path, red = rejected lethal branches)
  - `F9` — Show / hide the top-left AutoPilot HUD badge live at any time (works during Replay; can also auto-hide in Replay via **Hide HUD During Replay**)

### Download & Installation

1. Install **Geode v6+** from [geode-sdk.org](https://geode-sdk.org/) (Windows, Android, or macOS).
2. Download the latest `autopilot.gd-autopilot.geode` from the [**GitHub Releases**](https://github.com/Sergeycheliklol/gd-autopilot/releases) page.
3. Install the dependency **Node IDs** (`geode.node-ids >= v1.24.1`) in the Geode in-game menu (Geode usually offers to install it automatically).
4. Place `autopilot.gd-autopilot.geode` into:
   - **Windows**: `<Geometry Dash folder>\geode\mods\`
   - **Android**: Use **Install from File** in the Geode Launcher (or copy into `geode/mods`).
   - **macOS**: `<Geometry Dash app data>/geode/mods/`
5. Restart Geometry Dash, open any classic level, pause, and click the **AI** button (or press `F6`).

### Building from Source

#### Option 1: GitHub Actions (No Local Toolchain Needed)
1. Fork or push this repository to GitHub.
2. Open **Actions** → **Build Geode Mod** → **Run workflow** (or push a commit).
3. Download the combined multi-platform artifact **`gd-autopilot-geode`** (Windows + Android32 + Android64 + macOS).

#### Option 2: Local Build (Windows)
Requirements:
- [Visual Studio 2022](https://visualstudio.microsoft.com/) with **Desktop development with C++**
- [CMake 3.21+](https://cmake.org/) and Ninja
- [Geode CLI v4+](https://docs.geode-sdk.org/getting-started/geode-cli) and Geode SDK v6 (`geode sdk install`)

```powershell
# Verify Geode CLI and SDK
geode --version

# Build the mod (creates .geode and installs to GD mods folder if detected)
geode build
```

Run standalone C++23 core AI & macro unit tests (no Geode dependency required):
```powershell
cl /std:c++23 /EHsc /I src tests\test_core.cpp src\core\PhysicsSim.cpp src\core\LivePlanner.cpp src\core\PracticeSolver.cpp src\core\MacroManager.cpp src\core\LevelMemory.cpp /Fe:test_core.exe
.\test_core.exe
```

> **Note:** Designed for classic auto-scrolling levels (Platformer levels are not yet supported). Keep **Safe Mode** enabled on online levels to avoid leaderboard bans.

---

## Русский

Гибридный автономный мод для **Geometry Dash 2.2091** на базе **Geode SDK v6** (Windows / Android / macOS), который самостоятельно проходит классические уровни.

### Как это работает (гибридная архитектура)

Мод объединяет два движка и менеджер макросов с коррекцией траектории:

1. **Мозг 1 — Реал-тайм ИИ-пилот (`LivePlanner` + `PhysicsSim`)**
   - Считывает живые хитбоксы объектов из `PlayLayer` (блоки, шипы, треугольные склоны, круглые пилы, односторонние passable-платформы, D/H/S/J/F/Force-блоки, орбы и триггер-орбы, батуты, порталы скорости/гравитации/телепорта/дуала, а также движущиеся объекты с экстраполяцией скорости).
   - Запускает высокопроизводительный поиск траекторий вперёд (zero-allocation beam search с пространственным отсечением) с откалиброванной под GD 2.2091 физикой (`54²`, 4-режимная физика Ship/UFO, переменный буст Robot, 120Hz Wave/Dual Wave, 4-действенный контроль 3x UFO и Swing) для всех 8 режимов: **Cube, Ship, Ball, UFO, Wave, Robot, Spider, Swing**, включая mini-режим, 1P/2P Dual Mode, перевёрнутую гравитацию, dash-орбы и порталы скорости (`0.5x–4x`).
   - Уверенно проходит тройные шипы, 3-блочные прыжки робота, 3x-волну по склонам и 3x-НЛО коридоры.

2. **Мозг 2 — Авто-солвер в Practice Mode (`PracticeSolver`) и Память мемори (`LevelMemory`)**
   - Если ИИ-пилот погибает на сложных 2.2-триггерах, движущихся препятствиях, мемори-развилках, фейковых орбах или узких таймингах, авто-солвер работает на **точной 240Hz физике самого движка GD**.
   - Автоматически расставляет чекпоинты по мере продвижения, подбирает тайминги перед точкой гибели и удаляет тупиковые чекпоинты (`removeCheckpoint`).
   - **Память уровней (`LevelMemory`)**: при откате из тупикового чекпоинта помечает весь тупиковый мемори-коридор вплоть до развилки, чтобы ИИ сразу выбирал правильный путь — даже если тупик находится далеко за горизонтом планирования. Также запоминает проверенные безопасные точки маршрута и учится пропускать фейковые (ловушечные) орбы, сохраняя память между попытками и сессиями (`<GeodeSaveDir>/autopilot.gd-autopilot/memory/level_<id>.json`).

3. **Запись и воспроизведение макросов с Frame-Fix (`MacroManager`)**
   - При достижении 100% выигрышная последовательность нажатий сохраняется в JSON (`<GeodeSaveDir>/autopilot.gd-autopilot/macros/level_<id>.json`) в формате `gd-autopilot-v2`.
   - Каждое нажатие, респавн на чекпоинте и периодические опорные кадры (`0.25` сек) сохраняют точное состояние `(x, y, yVelocity)`, благодаря чему **Normal Mode Replay** идёт строго по записанной траектории без рассинхрона от FPS.
   - После решения мод может автоматически переключиться в **Normal Mode** и чисто переиграть уровень от 0% до 100%.

4. **Safe Mode (включён по умолчанию)**
   - Блокирует сохранение процентов/звёзд/рекордов (`GJGameLevel::savePercentage`, `saveNewScore`, `m_isTestMode` на `levelComplete`), чтобы ваш аккаунт не получил бан в лидербордах.

### Режимы бота

- **`HYBRID AI+SOLVE` (рекомендуется)**: Live AI ведёт игрока, а Practice Solver страхует чекпоинтами, подбирает тайминги на сложных местах, откатывается из тупиков и сохраняет 100% макрос.
- **`LIVE AI`**: чистый реал-тайм ИИ без чекпоинтов и Practice Mode.
- **`PRACTICE SOLVER`**: чистый перебор таймингов через чекпоинты Practice Mode.
- **`MACRO REPLAY`**: воспроизведение сохранённого 100% макроса в обычном режиме с Frame-Fix синхронизацией.

### Управление в игре

- **Меню паузы (Windows и Android)**: нажмите круглую кнопку **AI** в правом меню паузы — откроется панель `GD AutoPilot` с переключателями, выбором режима, кнопками **Solve Now**, **Replay 100%**, **Clear** и **Config**.
- **Горячие клавиши (ПК, настраиваются в Keybinds GD)**:
  - `F6` — Включить / выключить AutoPilot
  - `F7` — Переключить режим (`HYBRID AI+SOLVE` → `LIVE AI` → `PRACTICE SOLVER` → `MACRO REPLAY`)
  - `F8` — Показать / скрыть отрисовку предсказанной траектории ИИ (зелёная — выбранный путь, красные — отброшенные смертельные ветки)
  - `F9` — Показать / скрыть верхнюю левую плашку HUD в любой момент, включая **Replay** (также доступна опция **Hide HUD During Replay**)

### Скачивание и установка

1. Установите загрузчик **Geode v6+** с [geode-sdk.org](https://geode-sdk.org/) (для Windows, Android или macOS).
2. Скачайте актуальный файл `autopilot.gd-autopilot.geode` из раздела [**Releases на GitHub**](https://github.com/Sergeycheliklol/gd-autopilot/releases).
3. В меню Geode внутри игры установите зависимость **Node IDs** (`geode.node-ids >= v1.24.1`) — обычно Geode предложит скачать её автоматически.
4. Поместите `autopilot.gd-autopilot.geode` в папку:
   - **Windows**: `<Папка Geometry Dash>\geode\mods\`
   - **Android**: через кнопку **Install from File** в Geode Launcher (или в папку `geode/mods`).
   - **macOS**: `<Папка данных Geometry Dash>/geode/mods/`
5. Перезапустите Geometry Dash, откройте любой классический уровень, поставьте паузу и нажмите кнопку **AI** (или нажмите `F6`).

### Сборка из исходников

#### Способ 1: Через GitHub Actions (без установки Visual Studio и SDK) — самый простой
1. Сделайте форк или загрузите этот проект в репозиторий на GitHub.
2. Откройте вкладку **Actions** → **Build Geode Mod** → **Run workflow** (или просто сделайте push).
3. Через ~2–3 минуты скачайте готовый объединённый артефакт **`gd-autopilot-geode`** (`.geode` для Windows + Android32 + Android64 + macOS).

#### Способ 2: Локальная сборка (Windows)
Требования:
- [Visual Studio 2022](https://visualstudio.microsoft.com/) с компонентом **Desktop development with C++**
- [CMake 3.21+](https://cmake.org/) и Ninja
- [Geode CLI v4+](https://docs.geode-sdk.org/getting-started/geode-cli) и Geode SDK v6 (`geode sdk install`)

```powershell
# Проверка, что SDK и CLI установлены
geode --version

# Сборка мода (создаст .geode и при наличии GD автоматически установит в папку mods)
geode build
```

Для запуска автономных модульных тестов ядра (C++23, без зависимостей от Geode):
```powershell
cl /std:c++23 /EHsc /I src tests\test_core.cpp src\core\PhysicsSim.cpp src\core\LivePlanner.cpp src\core\PracticeSolver.cpp src\core\MacroManager.cpp src\core\LevelMemory.cpp /Fe:test_core.exe
.\test_core.exe
```

> **Примечание:** Мод рассчитан на классические уровни с автопрокруткой (Platformer-уровни временно не поддерживаются). Не отключайте **Safe Mode** на онлайн-уровнях, если не хотите рисковать лидерборд-баном.
