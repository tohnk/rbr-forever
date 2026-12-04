# RSF RBR Reconstruction — Plan & Roadmap

Updated: 2026-12-04  
Engineering & RE Workflow: [workflow.md](workflow.md) · Swarm Workflow: [swarm-workflow.md](swarm-workflow.md) · Deferred-to-Audit Queue: [deferred-to-audit.md](deferred-to-audit.md) · Completed Phases 1–4 Archive: [plan-archive.md](plan-archive.md) · Audit Archive: [audit-archive.md](audit-archive.md) · Stage B Retail-Bug Backlog: [stage-b-backlog.md](stage-b-backlog.md)

---

## Goal & Boundaries

Build a native, from-scratch Rust + `wgpu` reimplementation of **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting macOS (Apple Silicon / Metal), Linux (Vulkan), and Windows, driven directly by user-supplied game files under `out/rbr_game/`.

- **Out of scope:** RSF online servers/anti-cheat and RSF-encrypted stages.
- **Held-out oracle:** `out/ref/rerbr/` remains strictly quarantined (no fixed unlock point) unless explicitly unlocked by the user.

---

## Operating Model

- **Branching & commits:** One active branch off `main` at a time; group commits by type (`docs`, `feat`, `fix`), pass the merge gate in [GEMINI.md](GEMINI.md), merge `--no-ff`, and delete the branch.
- **Execution:** Run naturally sequential work in the main session; use `/swarm` only for parallelizable discovery (read-only `inherit` investigators → main-session synthesis, implementation, and bug fixes). See [swarm-workflow.md](swarm-workflow.md).
- **In-scope bug policy:** Fix High & Medium bugs ASAP in the main session (clearing incoming High/Medium handoffs at branch start before `/swarm` discovery, and never editing while `inherit` investigators are active); batch Low-severity findings into an end-of-round sweep before merging. Reserve [deferred-to-audit.md](deferred-to-audit.md) strictly for cross-branch handoffs or explicitly user-deferred items.
- **Verification toolset:** `clippy`, `rust-analyzer`, `Miri`, `Kani`, `proptest`, `cargo-fuzz` (`out/fuzz_*`), `CodeQL` (`analysis/tools/build_codeql_map.py`), `Unicorn` (`out/unicorn_*`), `REA / Ghidra` (`rea` MCP + `analysis/recovery/index.sqlite`), `clangd`, `ASan/UBSan`, and `lldb` (user-requested only).

---

## Phase 5 Roadmap — Post–Phase 4 Correctness & Binary-Fidelity Verification

Verify and polish the remaining crates against the original game binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5 rev 779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`) and move directly into feature/polish work:

| Section | Target Crates / Scope | Primary Oracles | Status |
| --- | --- | --- | --- |
| **0. Baseline & 2-Way CodeQL Refresh** | Phase 4 Pillar 4 verified, committed & tagged `phase-4-complete` (`c5df23f`) on `main`; refresh 2-way CodeQL map (`ours.sqlite` ↔ `index.sqlite`). | Full workspace release tests (`125/125`), Clippy (`0` warnings), `build_map.py` (`426` symbols, `0` unresolved), `build_codeql_map.py` | done |
| **1. `rbr-formats`** | All 27 format/parser modules (30 `.rs` files; high priority: `fmod_studio.rs`, `btb.rs`, `col.rs`, `lbs.rs`, `ini.rs`, `sgc.rs`, `sgs.rs`, `sga.rs`, `bnk.rs`, `xfile.rs`, `replay.rs`, `profile.rs`). | Corpus-seeded `cargo-fuzz` from `out/rbr_game/` (10/10 targets clean, ~2.93M execs) + Miri (`39/39`) + sign-off (`f2039ba`, `142/142` workspace tests, `0` Clippy warnings, `GAP-RPL-V8-DAMAGE-TREE` tracked) | done |
| **2a. `rbr-physics` (Tyres, Surfaces, Suspension)** | `tyre.rs`, `surface.rs`, `car_config.rs`, `rbr-formats/src/setup.rs`, `vehicle.rs` strut/wheel contact integration | Live-crate Unicorn x86-32 differential (`0/3,008` `RBR!0x005334d0`, `0/784` `NGP!0x10059fe0+RBR!0x0052e090`, `0/64` `NGP!0x100599d0`) + `proptest` symmetry/finiteness/bounds (`734d09a`, `159/159` workspace tests, `0` Clippy warnings) | done |
| **2b. `rbr-physics` (Drivetrain, Thermal, Damage)** | `drivetrain.rs`, turbo/ALS, active diffs, brakes, thermal ODEs, wear/hydrolock/punctures, Service Park damage channels, setup validation/parity, and `rbr-viewer` Garage live-apply/load/save/surface-gating parity | Unicorn x86-32 differential (`504/504`, `0` mismatches across 5 suites) + Kani (`2/2`) + Miri + `proptest` (`e06a6d3`, merged `b0f16bd`, `192/192` workspace tests, `0` Clippy warnings) | done |
| **2c. `rbr-physics` (Collision, Props, Vehicle Tick)** | `collision.rs`, `body_collision.rs`, `vehicle.rs`, `car_config.rs`, KSH breakable props, replay/render/viewer caller wiring | Unicorn x86-32 differential (`480/480`, `0` mismatches across 6 suites) + `proptest` (`685cd7e`, merged `fee59a2`, `240/240` workspace tests, `0` Clippy warnings, `build_map.py` `426` symbols / `0` unresolved) | done |
| **3. `rbr-audio`** | `decoder.rs`, `dsp.rs`, `engine_synth.rs`, `fmod_synth.rs`, `mixer.rs`, `lib.rs` (+ `rbr-formats`/`rbr-gameplay`/`rbr-viewer` audio wiring) | 57-bank / 342-discrete-graph census, `NgpFmodDaemon.exe` `0x14000a4f0` camera-pause parity, `rt_zero_alloc` (`7/7`), Kani (`6/6`), Miri (`6/6`), `section3_audit_invariants` (`32/32`) (`7aabc70`, merged `bfde04f`, `291/291` workspace tests, `0` Clippy warnings) | done |
| **4. `rbr-gameplay`** | `stage_loop.rs`, `rally.rs`, `school.rs`, `pacenotes.rs`, `deterministic_replay.rs`, `replay_session.rs`, `telemetry.rs`, `driveline.rs`, `tv_camera.rs` (+ `rbr-formats`/`rbr-physics`/`rbr-viewer` wiring) | Outer Rounds 1 & 2 (`G1-1`–`G1-8`, `G2-1`–`G2-4`) + Outer Round 3 0-ticket sweep (`2d27326`, merged `b55cc3f`, `307/307` workspace release tests across 26 suites, `0` Clippy warnings, `build_map.py` `426` symbols / `0` unresolved) | done |
| **5. `rbr-render` & `rbr-viewer`** | **5a (`rbr-viewer`):** `input.rs`, `menu.rs`, `main.rs` (+ seams in `rbr-formats`/`rbr-gameplay`/`rbr-render`). **5b (`rbr-render`):** `renderer.rs`, `scene.rs`, `car_loader.rs`, `stage_loader.rs`, `btb_loader.rs`, `effects.rs`, `particle_atlas.rs`, `windscreen.rs`, `mirror.rs`, `live_world.rs`, `hud.rs`, `camera.rs`, `.wgsl` shaders | **5a done** (merged `006b1fd` + cleanup `0a421ef`, `FAST-S5-1`/`FAST-S5V-1..3` closed, `344/344`); **5b done** (`s5/rbr-render`: `FAST-S5R-1` [`8d0aa46`], High `H1`–`H12` [`d526cfa`], Medium `M1`–`M20` [`e845ec1`], 3 verifier Mediums [`629881d`], Batch 3 Low sweep [`0da666c`]; `382/382` workspace release tests across 25 suites, `0` Clippy warnings, `rbr-viewer` release build) | done |
| **6. Cross-Cutting Integration Pass** | Workspace-wide contracts, multi-stage lifecycle soak, `unsafe`/Miri audit, and `rbr-inspect` CLI coverage (`2,106/2,106` shipped corpus sweep) | `FAST-S6-1` 4-UV `TEXCOORD0..3` (`6a644a6`), 3 parallel read-only `/swarm` investigators → High/Medium contracts/telemetry/lifecycle fixes (`53a8863`), `rbr-inspect` CLI & tests (`c7c8d87`), Low sweep + 5 cross-crate soak tests (`c10b30e`); `395/395` workspace release tests, `0` Clippy warnings, Miri (`90/90` baseline + `18/18` post-edit, `0` UB/leaks), `build_map.py` (`426` symbols / `0` unresolved), `0` open items in `deferred-to-audit.md` | done |

---

## Phase 6 Roadmap — Post–Stage A Feature & Polish Development

Once Phase 5 Section 6 merges and the Stage A baseline is tagged, development shifts directly to **feature-driven implementation** (no standalone audit phases or parallel review loops — fix bugs as they surface during implementation, and keep the merge gate green on every branch):

| Track | Scope & Priorities | Notes |
| --- | --- | --- |
| **Track 1 — Playtest & Visual / HUD / UX Leap** | **Done:** 4× MSAA + `Rgba16Float` HDR + GT-Filmic tone mapping + 5-mip dual-filter bloom (`82c211b`), crisp SDF `DejaVuSans.ttf` HUD/menu typography + shipped/procedural graphical pacenote corner icons, modifier pills & `INTO`/`ONTO`/`AND` links (`5bc1006`), async stage/car/replay loading with GPU progress screen, cooperative `Esc` cancellation & safe rollback (`28c0ada`), Launcher 2D stage minimap & elevation profile preview (`9e9d81d`), and isolated 4× MSAA live 3D car turntable showroom in Launcher & Garage (`ebe85f9`; `418/418` release tests across 26 suites, `0` Clippy warnings). **Remaining:** playtest-driven fixes across gravel/tarmac/snow + BTB + dusk/night/rain. | All non-playtest Track 1 UX features complete |
| **Track 2 — Offline Retail Completeness** | **Done:** Interactive Replay Theater bottom HUD scrub bar (Split 1/2 & pose-reset markers, `0.25x..4x` speed & 8 camera pills, active `.dls` TV zone badge, `[,]`/`[.]` frame-stepping, FreeFly drag isolation, and `[U]` Clean-Video `0`-quad mode; `3d89c51`), 8-language `Strings/bstrings.*` UI localization with CP1250/1252 C1 normalization, 347-glyph Cyrillic/Unicode `1024×1024` SDF atlas, `[5] CONTROLS` Row 14 language selector + `controls.ini` persistence, and live propagation across all UI surfaces (`8976f34`), full retail v8 `.rpl` 1,996-byte `HGMD`/`GMDC` damage-tree + `NMrReplay` trailer + `CCRC32` index-reflection CRC-32 (`0x00490c40`/`0x00567930`/`0x00619e20`, closing `GAP-RPL-V8-DAMAGE-TREE` with exact 1,996/1,996-byte & `0x297bdcbb` parity on shipped `Ghosts/demo1.rpl`, `VehicleDamageState` ↔ `RplDamageSnapshot` mapping, deterministic damaged replay sim, `rbr-inspect` & viewer export; `7c761bd`, `build_map.py` `451` symbols / `0` unresolved), and Split-Wings in-game Pacenote Editor (`[O]` / Pause Menu, `PaceNote.dll` 13-category catalog & 2-level style INI loader, non-destructive `saves_dir/pacenotes/` BTB-compatible overrides, 90/90 `.dls` `patch_pacenote_triggers`, UI-bus paused audition `AudioEngine::audition_codriver_clips`, 0-diff center 3D road corridor & Virtual Mirror suppression; `4e033a7`; `440/440` release tests across 28 suites, `0` Clippy warnings). | All Track 2 offline retail completeness items complete |
| **Track 3 — Performance, Packaging & Stage B QoL** | **Done (Bundle A — Stage B Rally Driver Suite):** Instant Sector Practice (`7`/`8`/`9` + Pause Menu `4/5/6` Start/Split 1/Split 2 jumps, `[` / `]` repeatable custom checkpoint) & Quick Rewind (`[Z]` `-4.0 s`, 75-slot 5 Hz ring buffer) with clean audio/pacenote/GPU-deform resync and strict PB/ghost/Campaign/Hotseat/School `practice_tainted` isolation + opt-in `FidelityMode` (`AuthenticNgp75` default, `StageBEnhanced` fixing `STAGE-B-S4-1` via one-shot latch, persisted under `[FIDELITY]` in `controls.ini`, `[5] CONTROLS` Row `15`; `62ec40e`, merged `ce23992`), plus Live HUD Telemetry Graphs (`TelemetryHistory` 180-sample @ 30 Hz ring buffer, 3-lane GPU strip-chart with ping-pong `[Arc<TelemetryGraphOverlay>; 2]`, `[G]` live toggle, `truncate_after` on Quick Rewind) and Customizable HUD Widgets & Scale (`HudCustomization` 6 toggles + `0.75..=1.35x` scale + 5 presets, `[HUD]` persistence in `controls.ini`, `[5] CONTROLS` Rows `16..=23`, top-row collision guard, `I`/`H`/`G` hotkey sync; `b939ae5`, merged `031b83c`; `458` release tests across 34 unfiltered suites, `0` Clippy warnings). **Remaining:** Heavy-BTB frame-time optimization (GPU instancing/batching, draw sorting, pipeline/asset caching); macOS `.app` / Linux / Windows packaging with zero-arg GUI game-folder picker. | Ranked by leverage below (Stage B toggles keep `AuthenticNgp75` default) |

### Next Options — Ranked by Leverage (`payoff / total wall-clock time`)

| Rank | Option | Scope & Payoff | Recommended Mode & Split |
| --- | --- | --- | --- |
| **1** | **Track 3 Bundle B — Heavy-BTB & Stage-Load Performance** | High universal payoff on heavy BTB/RX stages & hot-reloads: GPU instancing for static `.xform` clones, draw sorting by `(layer, tex_set_idx)` + zero per-frame scratch allocs, `wgpu::PipelineCache` & cross-reload texture/asset caching, and repeatable Bareyo/Harwood frame-time benchmark suite. | **`/swarm` (4 read-only `inherit` investigators):** (1) `btb-instancing` (`btb_loader`/`scene`/`shader.wgsl`), (2) `draw-pass-sort` (`renderer.rs` culling, batching & state-change reduction), (3) `pipeline-asset-cache` (`renderer`/`stage_loader`/`car_loader` disk/memory caches), (4) `perf-harness` (headless GPU/CPU benchmark + regression gates). |
| **2** | **Track 3 Item C — Desktop Packaging & GUI Game-Folder Picker** | Turns `rbr-viewer` into a double-click standalone app: zero-arg startup (instead of CLI usage exit), persisted user config for `game_root`/`saves_dir`, native OS folder picker + asset validation screen, and macOS `.app` bundle + Linux/Windows portable packaging scripts. | **`/swarm` (2 read-only `inherit` investigators)** — or **sequential** for macOS-first minimal slice: (1) `config-picker` (`rbr-viewer` zero-arg boot, config persistence & picker UI), (2) `app-packaging` (macOS `.app`/`Info.plist`/icon + cross-platform bundle scripts). |
| **3** | **Track 1 Remaining — Live Playtest Polish Sweep** | Seat-time fixes across gravel/tarmac/snow + BTB + dusk/night/rain (driving feel, camera/FOV/mirror sightlines, audio mix, FFB tuning, UI ergonomics) driven directly by live playtesting. | **Sequential (main session):** tightly coupled feel/visual tweaks iterate fastest directly in the main session without `/swarm` overhead. |

---

## Policy for Original-Game Bugs vs. Faithful Quirks (Stage A vs. Stage B)

Keep **Stage A (1:1 faithful baseline)** cleanly separated from **Stage B (post-baseline improvements)** so fidelity remains measurable:

| Category | Scope | Stage A (1:1 Faithful Baseline) | Stage B (Post-Baseline) |
| --- | --- | --- | --- |
| **Cat. 1 — Our Implementation Bugs & Fidelity Gaps** | Bugs, state leaks, crashes, or behavioral/numerical mismatches introduced by our Rust code relative to the shipped binaries/assets. | **Fix in the same round before merge (High/Medium ASAP; Low batched at end).** | — |
| **Cat. 2 — Original-Game Gameplay/Physics Bugs & Quirks (Tier 2/3)** | Retail RBR/NGP 7.5 physics approximations, constants, format quirks, or unintended retail bugs that affect driving, setups, timing, or rules. | **Keep faithful 1:1** (log notable quirks in [stage-b-backlog.md](stage-b-backlog.md)). | Optional fixes gated behind an explicit `FidelityMode` flag (`AuthenticNgp75` stays default). |
| **Cat. 3a — Original-Game Crashes / UB / OOM / `NaN` (Tier 1 Boundary Safety)** | Inputs where the original C++ binary segfaults, hits UB, OOMs, or divides by zero into `NaN`/`Inf`. | **Guard safely at the boundary** while keeping 1:1 parity on valid inputs. | Revisit if richer UX/recovery is desired. |
| **Cat. 3b — Original-Game Non-Gameplay Glitches** | Non-crashing retail menu, UI, string, or cosmetic glitches without changing driving/physics/stage rules. | **Defer — keep faithful (or untouched) and log in [stage-b-backlog.md](stage-b-backlog.md)** with `(artifact_id, va)` and impact. | Fix freely on top of Stage A. |

- **Zero undocumented divergences:** Any intentional Stage A deviation from valid retail behavior should be tracked in `analysis/knowledge/divergences.jsonl` (none exist yet).
