# RBR Forever

A native, cross-platform Rust + `wgpu` reimplementation of offline **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting **macOS (Apple Silicon / Metal)**, **Linux (Vulkan)**, and **Windows (DirectX 12 / Vulkan)**.

> **Bring Your Own Game Files:** This repository contains **no copyrighted game assets, binaries, stages, cars, or audio**. You must supply your own local Richard Burns Rally / RallySimFans installation folder.  
> **Offline Scope Only:** Covers offline RBR 1.02 SSE, NGP 7.5 rev 779, BTB/RX stages, and offline RSF plugins. RSF online servers, anti-cheat, and encrypted stages are intentionally out of scope.

---

## Highlights

- **Physics & Damage (`rbr-physics`):** Deterministic 300 Hz rigid-body vehicle dynamics, MacPherson/strut suspension, all 7 NGP 7.5 rev 779 tyre compounds, two-chamber adiabatic turbo/wastegate/BOV & thermostat/coolant ODEs, mechanical/viscous/active differentials, retail 64-zone body damage graph, 1-DOF hinged/detaching body panels, `RBRControls` synchro & dogbox clutch-bite physics, and dynamic tearing `.fnc` fence cloth.
- **Faithful Direct-LDR Renderer (`rbr-render`):** Hardware MSAA (`1×` / `4×`) `wgpu` renderer for classic `.lbs` and BTB `.x`/`.rbr_rx` stages, retail `SkyDome`/`Clouds`/Hoffman-Preetham scattering, foliage wind sway, ground-conforming under-car drop shadow, sun flares, windscreen droplets/wipers/cracks, progressive car mud/scrape/env-cubemap/hot brake discs/whip antennas, `LocoMotion` 2-bone driver IK, `filter.rbz` post-process filters, retail `PC_Generic_*.bnk` Digidash/Minidash DDS sprites & bitmap HUD fonts, `RBRHUD` 3D cockpit gauges & 2D overlays, `RBRCountdown`, `openRBRTriples`, `GaugerPlugin`, and `openRBRVR` (stereo/horizon-lock + zero-C-SDK `VrRuntimeBackend` trait).
- **Real-Time Audio (`rbr-audio`):** Zero-allocation real-time mixer (pure-Rust PipeWire-Pulse/PulseAudio Unix socket + runtime `dlopen` ALSA fallback on Linux; `cpal` CoreAudio/WASAPI on macOS/Windows), 57-bank FMOD Studio synthesizer with stereo Freeverb `SfxReverb`, `ChannelMix` matrix routing, and pure-Rust UPOLS FFT convolution reverb, legacy `.eng` engine synth, 10-band car EQ, 7-locale co-driver pacenotes & Rally School voiceovers, wall reflections, and ambient/incident SFX.
- **Modes, Garage, Replays & Telemetry (`rbr-gameplay`, `rbr-viewer`):** Single Stage, Championship Season (with Service Park `NRepair` & RSF AI Theme Packs), Hotseat (2–4 players), Rally School (17 lessons + `.arp` demos), full 10-page retail + NGP Garage (127 setup slots), retail `Textures/splash.dat` loading screens, rotating 3D `CPC_MenuMap3D` stock stage previews (`Misc/maps.rmb`), `Misc/credz_E.txt` Credits, Replay Theater (`.rbrrpl`, retail v8 `.rpl`, `.gho`/`.ghc`, `.arp`, clean-room Replay Director), Split-Wings Pacenote Editor, PaceNote per-car Camera Editor, 8-language UI localization, multi-USB HID + Force Feedback (DirectInput8 / Linux `evdev` / macOS IOKit) + TrackIR/OpenTrack head tracking, and live 664-byte NGP UDP, 190-column TSV, and MoTeC i2 Pro `.ld`/`.ldx` telemetry export.

---

## Building from Source

### Prerequisites

- **Rust toolchain** (Edition 2024; verified with `rustc 1.99.1`) and Cargo.
- **macOS:** Metal is built in (Apple Silicon / arm64 supported natively).
- **Linux:** Zero C/`-devel` or `pkg-config` build dependencies — only Rust + Cargo are required to compile. Runtime: Vulkan driver (`vulkan-loader` / `libvulkan1`), PipeWire (`pipewire-pulse`) or PulseAudio socket (automatic runtime `dlopen` `libasound.so.2` ALSA fallback), and Linux `evdev` (`/dev/input/event*`) for wheels, pedals, shifters, handbrakes, gamepads, and FFB/rumble. Optional: `zenity` or `kdialog` for the native folder browser and `wl-clipboard`/`xclip` for `Ctrl+V` path paste.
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
| Pacenote Editor / Camera Editor | `O` / `F6` | Split-Wings pacenote editor & PaceNote per-car seat/FOV editor |
| HUD Dash / Minimal | `H` / `I` | Replay Clean-Video toggle: `U` |
| RBRHUD Overlay / 3D Gauge Mode | `F4` / `End` | `Shift+F4` cycles `filter.rbz` post-process filters (when enabled) |
| Gauger / Triples / VR / VR Recenter | `F7` / `F8` / `F10` / `F12` | Companion RSF display plugins (configured in `[5] CONTROLS` Page 6) |
| Screenshot | `F11` | Saves sequential BMP/PNG screenshots in `saves/` |

---

## Strict 1:1 Offline Fidelity

`main` targets strict **1:1 behavioral and visual fidelity** to offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF offline plugins and BTB/RX stages (direct-LDR hardware MSAA `1×`/`4×`, retail shaders/post-process filters, and retail physics/gameplay rules, with original-game quirks cataloged in [stage-b-backlog.md](stage-b-backlog.md)).

---

## Workspace Architecture

```text
crates/
├── rbr-formats/   # Parsers & codecs (.rbz, .lbs, .col, .trk, .dls, .sgc, .sgs, .sga, .fnc,
│                  #   .x, .mat, .lsp, .ini, .dat/splash.dat, .bnk/PC_Generic_*.bnk, .rmb/.m2b, credz_E.txt,
│                  #   .eng, .bank, .rpl/.gho/.arp, .rbr, RBRHUD, openRBRTriples, GaugerPlugin, openRBRVR, Lua 4.0 VM)
├── rbr-physics/   # 300 Hz vehicle dynamics, NGP 7.5 tyres, adiabatic turbo/thermostat ODEs,
│                  #   diffs, 64-zone damage graph, hinged panels, collision & TOI rollback
├── rbr-gameplay/  # Stage loop, driveline, pacenotes, Rally Championship, Service Park,
│                  #   Hotseat, Rally School, Trophy Room, weather daemon, replays, telemetry
├── rbr-audio/     # Zero-RT-alloc mixer (Linux PipeWire-Pulse/ALSA-dlopen, macOS/Windows cpal),
│                  #   FMOD Studio synth, UPOLS FFT convolution reverb, .eng synth, 10-band EQ, co-driver & SFX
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

- [plan.md](plan.md) — Roadmap, current snapshot, and restore points
- [parity-roadmap.md](parity-roadmap.md) — Visual/behavioral parity tiers (Tiers 1–4) & bottom-up static binary coverage ledger
- [parity-audit.md](parity-audit.md) — Ghidra-first parity audit workflow (`tiered`, `broad`, `broad-cautious`) and Stage A / Stage B bug categories
- [stage-b-backlog.md](stage-b-backlog.md) — Catalog of original-game quirks preserved 1:1 on `main`
- [workflow.md](workflow.md) — Clean-room reverse-engineering, SQLite recovery map, and CodeQL workflow
- [audit-archive.md](audit-archive.md) — Completed audit history and test/oracle records
- [packaging/README.md](packaging/README.md) — Desktop packaging, portable mode, and icon generation

---

## License

Licensed under **GPL-3.0-or-later** (see `Cargo.toml`).
