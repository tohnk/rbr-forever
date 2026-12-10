# RBR Forever

A native, cross-platform Rust + `wgpu` reimplementation of offline **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting **macOS (Apple Silicon / Metal)**, **Linux (Vulkan)**, and **Windows (DirectX 12 / Vulkan)**.

> **Bring Your Own Game Files:** This repository contains **no copyrighted game assets, binaries, stages, cars, or audio**. You must supply your own local Richard Burns Rally / RallySimFans installation folder.  
> **Offline Scope Only:** Covers offline RBR 1.02 SSE, NGP 7.5 rev 779, BTB/RX stages, and offline RSF plugins. RSF online servers, anti-cheat, and encrypted stages are intentionally out of scope.

---

## Highlights

- **Physics & Damage (`rbr-physics`):** Deterministic 300 Hz rigid-body vehicle dynamics, MacPherson/strut suspension, all 7 NGP 7.5 rev 779 tyre compounds, two-chamber adiabatic turbo/wastegate/BOV & thermostat/coolant ODEs, mechanical/viscous/active differentials, retail 64-zone body damage graph, 1-DOF hinged/detaching body panels, `RBRControls` synchro & dogbox clutch-bite physics, and dynamic tearing `.fnc` fence cloth.
- **Faithful Direct-LDR Renderer (`rbr-render`):** Hardware MSAA (`1×` / `4×`) `wgpu` renderer for classic `.lbs` and BTB `.x`/`.rbr_rx` stages, retail `SkyDome`/`Clouds`/Hoffman-Preetham scattering, foliage wind sway, ground-conforming under-car drop shadow, sun flares, windscreen droplets/wipers/cracks, progressive car mud/scrape/env-cubemap/hot brake discs/whip antennas, `LocoMotion` 2-bone driver IK, `filter.rbz` post-process filters, `RBRHUD` 3D cockpit gauges & 2D overlays, `RBRCountdown`, `openRBRTriples`, `GaugerPlugin`, and `openRBRVR` (stereo/horizon-lock + zero-C-SDK `VrRuntimeBackend` trait).
- **Real-Time Audio (`rbr-audio`):** Zero-allocation real-time mixer (`cpal`), 57-bank FMOD Studio synthesizer with pure-Rust UPOLS FFT convolution reverb, legacy `.eng` engine synth, 10-band car EQ, 7-locale co-driver pacenotes & Rally School voiceovers, wall reflections, and ambient/incident SFX.
- **Modes, Garage, Replays & Telemetry (`rbr-gameplay`, `rbr-viewer`):** Single Stage, Championship Season (with Service Park `NRepair` & RSF AI Theme Packs), Hotseat (2–4 players), Rally School (17 lessons + `.arp` demos), full 6-page retail + NGP Garage (127 setup slots), Replay Theater (`.rbrrpl`, retail v8 `.rpl`, `.gho`/`.ghc`, `.arp`, clean-room Replay Director), Split-Wings Pacenote Editor, PaceNote per-car Camera Editor, Instant Sector Practice & Quick Rewind, 8-language UI localization, multi-USB HID + Force Feedback (DirectInput8 / Linux `evdev` / macOS IOKit) + TrackIR/OpenTrack head tracking, and live 664-byte NGP UDP, 190-column TSV, and MoTeC i2 Pro `.ld`/`.ldx` telemetry export.

---

## Building from Source

### Prerequisites

- **Rust toolchain** (Edition 2024; verified with `rustc 1.99.1`) and Cargo.
- **macOS:** Metal is built in (Apple Silicon / arm64 supported natively).
- **Linux:** Vulkan driver (`vulkan-loader` / `libvulkan1`), udev (`systemd-devel` / `libudev-dev`), ALSA (`alsa-lib-devel` / `libasound2-dev`), and PipeWire (`pipewire-devel` + `clang-devel` on Fedora; `libpipewire-0.3-dev` + `libclang-dev` on Debian/Ubuntu) for the default **`PipeWire → PulseAudio → ALSA`** audio stack. *(To build without native `libpipewire` C headers, pass `--no-default-features` to keep the pure-Rust `PulseAudio → ALSA` stack.)* Optional: `zenity` or `kdialog` for the native folder browser and `wl-clipboard`/`xclip` for `Ctrl+V` path paste.
- **Windows:** DirectX 12 or Vulkan GPU driver (DirectInput8 FFB and TrackIR `NPClient64.dll` are loaded natively on Windows).

### Build

```bash
# Release build of the main desktop application
cargo build --release -p rbr-viewer

# Optional CLI asset inspector (formats, archives, BTB stages, full game-root sweep)
cargo build --release -p rbr-inspect
```

---

## Supplying Game Assets & Running

### 1. Point to an Existing RBR / RallySimFans Folder

Launch with no arguments to open the built-in **GUI Game-Folder Setup** (native OS Browse dialog, drag-and-drop onto the window, or `Cmd/Ctrl+V` path paste), or pass the folder directly:

```bash
# Zero-arg launch (uses saved app_config.ini or opens GUI Game-Folder Setup)
./target/release/rbr-viewer

# Explicit game folder (opens the Launcher menu)
./target/release/rbr-viewer /path/to/RallySimFans --menu

# Re-open the folder picker anytime
./target/release/rbr-viewer --choose-folder
```

Game-folder resolution order:
1. Positional `[game_root]` CLI argument (unless `--choose-folder` is passed)
2. `RBR_GAME_ROOT` environment variable
3. Persisted `app_config.ini` (`[Paths] game_root = ...`)
4. Adjacent folder (`rbr_game/`, `RallySimFans/`, `RBR/`, or `./out/rbr_game`)
5. Interactive GUI Game-Folder Setup

> **Optional archive unpacker:** If you have offline RallySimFans installer archives placed under `rsf_installer_files/`, you can unpack them reproducibly into `out/rbr_game/` with `python3 scripts/unpack_rsf.py`.

### 2. Common CLI Examples

```bash
# Jump straight into driving a classic stage (e.g. Harwood Forest) or BTB stage (e.g. Bareyo)
./target/release/rbr-viewer /path/to/rbr_game --stage Maps/track-41_O --car Cars/XSARA/XSARA.sgc --drive
./target/release/rbr-viewer /path/to/rbr_game --stage Bareyo --condition damp --weather cloudy --drive

# Watch a retail .rpl, ghost .gho, or native .rbrrpl replay
./target/release/rbr-viewer /path/to/rbr_game --replay /path/to/run.rbrrpl

# Inspect a game directory or single archive/asset
./target/release/rbr-inspect --sweep /path/to/rbr_game
./target/release/rbr-inspect /path/to/rbr_game/Maps/track-41_O.dls

# List all CLI options
./target/release/rbr-viewer --help
```

### 3. Desktop App Bundles & Portable Packaging

See [packaging/README.md](packaging/README.md) for platform packaging scripts, portable mode (`portable.txt`), and reproducible icon generation:

- **macOS:** `packaging/macos/package_macos.sh --dmg --zip` (`RSF-RBR.app`, `.dmg`, `.zip`)
- **Linux:** `packaging/linux/package_linux.sh` (portable `.tar.gz` + `.desktop`)
- **Windows:** `.\packaging\windows\package_windows.ps1` (portable `.zip` with `--features gui-subsystem`)

---

## Default Controls & Hotkeys

All driving controls, wheel/pedal/H-shifter USB HID axes, and Joy-to-Key bindings can be customized in **`[5] CONTROLS`** (`keybindings.ini` & `controls.ini`).

| Action | Default Key | Notes |
| --- | --- | --- |
| Throttle / Brake / Steer | `W` / `S` / `A` / `D` | Rebindable; full multi-USB HID wheel/pedal calibration in `[5] CONTROLS` |
| Handbrake / Clutch | `Space` / `Left Shift` | Supports synchro & dogbox clutch-bite windows |
| Shift Down / Shift Up | `Q` / `E` | Supports Auto, Sequential, and H-Pattern shifters |
| Ignition / Spare Tyre / Call for Help | `X` / `P` / `F` | Call-for-Help enforces retail speed, timing & `.col` rules |
| Wipers / Headlights / Cycle Camera | `V` / `L` / `C` | Retail + extended camera modes |
| Pause / Launcher Menu | `Esc` / `Tab` | Pause menu preserves stage state |
| Quick Rewind / Custom Checkpoint | `Z` / `[` (drop) / `]` (recall) | Practice mode; monotonically isolates PBs & campaign records |
| Pacenote Editor / Camera Editor | `O` / `F6` | Split-Wings pacenote editor & PaceNote per-car seat/FOV editor |
| HUD Telemetry Graph / Dash / Minimal | `G` / `H` / `I` | Replay Clean-Video toggle: `U` |
| RBRHUD Overlay / 3D Gauge Mode | `F4` / `End` | `Shift+F4` cycles `filter.rbz` post-process filters (when enabled) |
| Gauger / Triples / VR / VR Recenter | `F7` / `F8` / `F10` / `F12` | Companion RSF display plugins (configured in `[5] CONTROLS` Page 6) |
| Screenshot | `F11` | Saves sequential BMP/PNG screenshots in `saves/` |

---

## Fidelity Modes (Stage A, Stage B & Experimental)

RBR Forever keeps the default simulation **1:1 faithful** to offline RBR 1.02 SSE + NGP 7.5 rev 779, while offering explicit opt-in toggles for original-game bugs:

| Toggle | Location | Default | HUD / Results Badge | What It Changes |
| --- | --- | --- | --- | --- |
| **Rules Fidelity Mode** | `[5] CONTROLS` Page 1 Row `15` | `AUTHENTIC (NGP 7.5)` | `STAGE B` (when `StageBEnhanced`) | Opt-in fixes for unambiguous original-game bugs (double outside-assistance `f32` charge, `f64` stage clock, rear-wheel gyro steer-rate guard, 64-zone deform neighbor short-circuit, Service Park `NRepair` & `pid 90/91` diff-slot bugs, AI damage/injury/Pass-3 bugs, co-driver shake & `CPassenger` gravity sign, symmetric static-scrub relaxation, closest-point chase sphere push, Imperial HUD distance factor, Season weather ramp & snow temp, midnight clock wrap, 3D particle wind Z-drag, `map_id 94` Tarmac fallback). |
| **ALS Exhaust Enthalpy `[EXPERIMENTAL]`** | `[5] CONTROLS` Page 5 Row `22` | `OFF (RETAIL)` | `EXP ALS` (when `ON`) | Separate opt-in toggle **independent of `FidelityMode`** (`false` in both modes by default) that injects bounded off-throttle ALS exhaust enthalpy into the pre-turbine chamber on turbo + ALS cars. Kept separate because NGP 7.5 cars were balanced around retail's acoustic-only ALS pops. |

Both settings persist under `[FIDELITY]` in `controls.ini`, latch monotonically on `StageSession` / `StageResult` so toggling off mid-stage cannot launder run provenance, and reset to defaults via `[R]`.

---

## Workspace Architecture

```text
crates/
├── rbr-formats/   # Parsers & codecs (.rbz, .lbs, .col, .trk, .dls, .sgc, .sgs, .sga, .fnc,
│                  #   .x, .mat, .lsp, .ini, .dat, .eng, .bank, .rpl/.gho/.arp, .rbr, RBRHUD,
│                  #   openRBRTriples, GaugerPlugin, openRBRVR, Lua 4.0 VM)
├── rbr-physics/   # 300 Hz vehicle dynamics, NGP 7.5 tyres, adiabatic turbo/thermostat ODEs,
│                  #   diffs, 64-zone damage graph, hinged panels, collision & TOI rollback
├── rbr-gameplay/  # Stage loop, driveline, pacenotes, Rally Championship, Service Park,
│                  #   Hotseat, Rally School, Trophy Room, weather daemon, replays, telemetry
├── rbr-audio/     # Zero-RT-alloc cpal mixer, FMOD Studio synth, UPOLS FFT convolution reverb,
│                  #   .eng synth, 10-band car EQ, co-driver & ambient/incident audio
├── rbr-render/    # Direct-LDR wgpu renderer, classic/BTB loaders, shaders, sky/clouds,
│                  #   particles/windscreen/cloth, driver IK, HUD, RBRHUD, Triples, Gauger, VR
├── rbr-viewer/    # Native winit desktop app, menus, input/HID/FFB, head tracking, CLI
└── rbr-inspect/   # Standalone CLI asset inspector & full game-root corpus sweeper

packaging/         # macOS (.app/.dmg/.zip), Linux (.tar.gz/.desktop), Windows (.zip) scripts & icons
scripts/           # Cross-OS Clippy check (clippy-all-os.sh) and RSF archive unpacker (unpack_rsf.py)
analysis/          # Clean-room reverse-engineering knowledge base & inventory verification scripts
```

---

## Development & Verification

```bash
# Full workspace release test suite (includes shipped-asset tests when out/rbr_game/ is present)
cargo test --workspace --release

# Cross-OS Clippy check across macOS, Linux, and Windows targets (0 warnings required)
./scripts/clippy-all-os.sh

# Release viewer build
cargo build --release -p rbr-viewer
```

### Project Documentation

- [plan.md](plan.md) — Roadmap, completed milestones, and Stage A / Stage B policy
- [parity-roadmap.md](parity-roadmap.md) — Bottom-up binary recovery & parity coverage ledger
- [stage-b-backlog.md](stage-b-backlog.md) — Catalog of original-game bugs & Stage B / Experimental toggles
- [workflow.md](workflow.md) — Clean-room reverse-engineering & verification workflow
- [audit-archive.md](audit-archive.md) — Completed audit history and test/oracle records
- [packaging/README.md](packaging/README.md) — Desktop packaging, portable mode, and icon generation

---

## License

Licensed under **GPL-3.0-or-later** (see `Cargo.toml`).
