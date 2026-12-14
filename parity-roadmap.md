# RSF RBR — Visual, Behavioral & Static Binary Parity Roadmap

Updated: 2026-12-14  
Related docs: [plan.md](plan.md) · [parity-audit.md](parity-audit.md) · [stage-b-backlog.md](stage-b-backlog.md) · [workflow.md](workflow.md) · [audit-archive.md](audit-archive.md) · [plan-archive.md](plan-archive.md)

---

## Purpose

Tracks **both** (1) visual, UI/HUD, audio, plugin, and non-driving **1:1 parity tiers** (`Tier 1`–`Tier 4`) and (2) the completed **bottom-up static binary recovery & consequential coverage ledger** (`Stages 1A–1D`) between `rbr-forever` (`main`) and shipped offline **RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB**.

`main` aims to be strictly **1:1 visually and behaviorally faithful** to shipped offline RSF RBR — all opt-in Stage B toggles (`FidelityMode::StageBEnhanced`, `experimental_als_enthalpy`), `practice.rs`, and non-retail visual/HUD overlays were archived off `main` in **Tier 1** (`9d95f2f` / `271b1a3`).

---

## 1. Intentional Safety/Format Boundaries vs. Architectural Gaps

Following Tier 1 (Branches A & B), all non-safety cosmetic/speech/filter/non-driving retail quirks are reproduced 1:1 on `main` (**Verified** in [stage-b-backlog.md](stage-b-backlog.md)). The only remaining intentional divergences on `main` are:

| Classification | Items (**Verified**) | Rationale & Handling |
| --- | --- | --- |
| **Intentional safety / format / non-destructive preservation** | `skill_check_modifiers` OOB bounds check (`STAGE-B-S4-6`); Hotseat standings clean `0x005d2a20` sorter (`STAGE-B-S4-4`); `NMrReplay` v8 5-float `SWheelDamage` wire round-trip & single replay tyre-particle emit (`STAGE-B-S6-10..11`); opt-in PC-gutted Attract Mode, Trophy Room, Top-Down & Driveline Fly-In helpers (`STAGE-B-S6-9`); shipped RSF plugins (`RBRHUD`, `PaceNote`, `RBRCountdown`, `RBRControls`, `openRBRTriples`, `GaugerPlugin`, `openRBRVR`, `DirectorsCut`). | Preserves memory safety (Cat. 3a), lossless `.rpl` wire compatibility, and shipped RSF plugins without altering retail driving/physics/stage rules. |
| **Genuine architectural boundary** | Clean-room `LuaScriptRuntime` Lua 4.0 subset ([scripts.rs](crates/rbr-formats/src/scripts.rs#L1324-L1370)) vs. Warthog's embedded C Lua 4.0 VM. | Handles shipped `Scripts.rbz` triggers/characters without C build dependencies; arbitrary modded Lua 4.0 scripts outside the supported subset remain **Unknown** unless C Lua 4.0 is embedded (**Tier 4**). |

---

## 2. Audio / FMOD Studio Corpus Verification Note

**Verified** by scanning all `BEFB` chunks across all `57/57` shipped `out/rbr_game/AudioFMOD/*.bank` files:

- Only `16` FMOD DSP type IDs appear in the entire RSF corpus:
  - **Implemented (`14/14` audio-processing & channel-routing DSPs in [fmod_studio.rs](crates/rbr-formats/src/fmod_studio.rs#L874-L958) & [dsp.rs](crates/rbr-audio/src/dsp.rs)):** `3` Lowpass (`100`), `5` Highpass (`7`), `6` Echo (`97`), `7` Fader (`58`), `9` Distortion (`9`), `11` Limiter (`2`), `12` ParamEq (`6`), `18` Compressor (`113`), `19` SfxReverb (`252`, stereo 8-comb + 4-allpass Freeverb with 23-sample L/R decorrelation), `20` LowpassSimple (`396`), `26` HighpassSimple (`21`), `28` ThreeEq (`674`), `32` ConvolutionReverb (`77`, partitioned FFT on shipped IR blobs), and `33` ChannelMix (`84`, stereo 2×2 gain/routing matrix).
  - **`FmodDspEffectKind::Other` (`2` non-inline spatial/send IDs only):** `27` Spatial Pan (`1,439` — handled by our 3D stereo panner) and `30` Send (`19` — routed separately via `SEFX`).
- **Takeaway:** Zero filter, EQ, distortion, dynamics, channel-mix, or convolution DSP effects are missing across the 57 RSF banks. The only remaining audio delta is proprietary FMOD `SFXREVERB` / DirectSound3D / Dolby ProLogic closed-source internals (**Tier 4**).

---

## 3. Visual, UI & Behavioral Parity Tiers

### Tier 1 — Strict 1:1 Retail Cleanup & Archive Split (**DONE on `main`**)

Completed via two sequential branches off `main`, keeping `main` strictly 1:1 with zero non-retail visual overlays or Stage B toggles while archiving all removed enhancements in git history:

| Item | Resolution on `main` (**Verified**) | Archive Restore SHA |
| --- | --- | --- |
| **Branch A — Strip non-retail visuals & HUD overlays (`9d95f2f`, merged `d4fa3fe`)** | Removed rearview mirror RTT & virtual mirror bezel (`mirror.rs`), 3D car turntable studio (`turntable.{rs,wgsl}`), 3-cascade world+car `ShadowMode::FullCsm` (both classic `.lbs` and BTB/RX stages now use car-only retail shadows + under-car contact decal), custom HUD status bar, and live HUD telemetry strip-chart. | **`a7a274a`** (`git revert 9d95f2f`) |
| **Branch B — Strip Stage B toggles & `practice.rs`, restore retail 1:1 quirks (`271b1a3`)** | Removed `FidelityMode::StageBEnhanced` (`fidelity.rs`), `experimental_als_enthalpy` (`EXP ALS`), and Sector Practice / Quick Rewind (`practice.rs`); restored all remaining non-safety retail 1:1 quirks (`STAGE-B-S6-1..2`, `STAGE-B-S6-6..7`, `STAGE-B-S6-12` `15/10 m` precip boxes, `STAGE-B-S2-4` double-`R_x` static tilt, `STAGE-B-S4-5` hidden school diploma award, `STAGE-B-S4-7` unclamped rain drift, `STAGE-B-S4-8` Season fog-override, `CAINewsBulletin` rank-1 dup, `LuaRandom` `i = 1` re-scan). | **`d4fa3fe`** (`git revert 271b1a3`) |

### Tier 2 — Authentic In-Game Driving HUD & Shipped Asset Parity (**DONE on `main`**)

Brings the **on-stage driving screen and transitions** close to visually 1:1 with retail RBR/RSF using assets already shipped in `out/rbr_game/`:

| Item | Current State (**Verified**) | Target 1:1 Behavior | Status |
| --- | --- | --- | --- |
| **Tier 2A — Retail loading splash screens (`Textures/splash.dat`), Credits (`Misc/credz_E.txt`) & Rotating 3D stage-preview map (`CPC_MenuMap3D` `maps.rmb`/`maps.m2b`)** | Implemented on `main` (`3a9b232`): [splash.rs](crates/rbr-formats/src/splash.rs) (`CHELALIC` `Textures/splash.dat`, all `70/70` `1024×1024` DXT1 DDS entries, exact `0x0059acf0`/`0x005b35c0`/`0x004a1560` tables, `0.5 s` centered 4:3 fade-in backdrop via `hud.wgsl` binding 5 with `0` extra pipelines); [credits.rs](crates/rbr-formats/src/credits.rs) (`Misc/credz_E.txt` CP1252, `28/28` pages, `@`/`£`/`*`/`#`/`$` tags, `4.0 s` auto-advance wired as `ControlsSubPage::Credits` Page 7 of `[5] CONTROLS`); [menumap.rs](crates/rbr-formats/src/menumap.rs) (`MMBK`/`MMAP` v2 `25/25` stock 3D ribbons + `BANK` v2 `7/7` Q5 Bezier maps, Start/Finish reversal `0x005834c0`, rotating 3D ribbon in [hud.rs](crates/rbr-render/src/hud.rs) with `.dls` 2D fallback for BTB/RSF stages). | Complete (`18` `rbr_sse_non4gb` symbols promoted to `L4` in `symbols.jsonl`). | **DONE (`3a9b232`)** |
| **Tier 2B — Retail `PC_Generic_*.bnk` Digidash / Minidash & bitmap HUD fonts** | Implemented on `main` (`78432da`): [generic_bnk.rs](crates/rbr-formats/src/generic_bnk.rs) (`PC_Generic_{1280,1024,800,640}.bnk` 1,357-sprite parser `0x004c1100`, exact Digidash/Minidash/stopwatch sprite IDs `216..=280` & `1260`, and binary-extracted `RetailBitmapFont` Fonts 0/1/3 Latin-1 + `>0xFF` Cyrillic/CEE lookup tables `0x004bcbb0`/`0x004bed90`/`0x004bedb0`); [hud_generic.rs](crates/rbr-render/src/hud_generic.rs) (`GenericHudAtlas` packing the 4 active `512×512` DDS sheets into a `1024×1024` GPU atlas at `hud.wgsl` binding `6` / `mode == 6.0` with `0` extra GPU pipelines, ink cap-height metrics, and seamless per-glyph SDF fallback); [hud.rs](crates/rbr-render/src/hud.rs) (`draw_digidash_cluster_sprites`, `draw_minidash_cluster_sprites`, stopwatch `1260` + tabular Font 3 stage clock, and Font 0/1 driving HUD text with `0x0055c05b` `'1'..='7'` RPM labels and pixel-snapped `0xd8`/`0xd9` corners). | Complete (`10` new `rbr_sse_non4gb` symbols promoted to `L4` + `5` existing Digidash/CHUD symbols upgraded `L3 -> L4` in `symbols.jsonl`). | **DONE (`78432da`)** |

### Tier 3 — Retail Menu Chrome, Quantized Dirt Stepping, Gauger Font Fidelity & Audio Polish (**DONE on `main`**)

Closes the remaining visual, HUD, and perceptual audio polish outside driving (`9681a93`):

| Item | Resolution on `main` (**Verified**) | Status |
| --- | --- | --- |
| **Retail frontend menu visual skin & `[NGP] centerMenu`** | Implemented on `main` (`9681a93`): [ini.rs](crates/rbr-formats/src/ini.rs) parses `[NGP] centerMenu` (`NGP.dll!0x10073190`, `0x1009c29f`, default `true` per `ReadMe.NGP.txt`); [menu.rs](crates/rbr-viewer/src/menu.rs) propagates `center_menu_4_3` into `MenuOverlayState`; [hud.rs](crates/rbr-render/src/hud.rs) centers widescreen menus inside an authentic 4:3 frame via `LauncherLayout::compute_for_mode` (shared 1:1 with `menu_hit_test` and `stage_minimap_rect`) and skins Launcher/Pause headers, tabs, and column headers in Warthog charcoal/amber framing with `0xd9` corner accents and `PC_Generic_*.bnk` bitmap fonts (`LargeFont1` / `SmallFont0` with automatic SDF fallback). `ngp_dll:0x10073190` promoted `L1 -> L4`. *(Full retail `CFrontEndDaemon` menu tree moves to **Tier 4A** below.)* | **DONE (`9681a93`)** |
| **Quantized `CHH_TextureEffectDirt` / `TireDirt` rebake stepping** | Implemented on `main` (`9681a93`): [scene.rs](crates/rbr-render/src/scene.rs) adds `CAR_WEAR_FLAG_TIRE_DIRT` (`1 << 14`) tagged on tire meshes in [car_loader.rs](crates/rbr-render/src/car_loader.rs); [renderer.rs](crates/rbr-render/src/renderer.rs) (`Renderer::quantize_hh3d_dirt_rebake`) quantizes continuous mud accumulation using `HedgeHog3D.dll`'s exact rebake thresholds (`0x10043a70` / `0x101b42f8 = 0.01` body dirt, `0x10046820` / `0x101b42f0 = 0.015` tire dirt, cap `0x101b42d4 = 0.90`, instant clean wash reset) and passes quantized tire dirt in `FrameUniform.headlight_params.w` with `0` extra GPU pipelines or VRAM overhead ([shader.wgsl](crates/rbr-render/src/shader.wgsl)). | **DONE (`9681a93`)** |
| **`GaugerPlugin` font fidelity** | Implemented on `main` (`9681a93`): [hud.rs](crates/rbr-render/src/hud.rs) adds fixed-pitch monospace cell rendering (`text_mono_width` / `text_mono_shadow` / `text_mono_centered`) and bold centering (`text_centered_bold`); [gauger_hud.rs](crates/rbr-render/src/gauger_hud.rs) classifies `Gauger.cfg` `FontName` into proportional vs monospace (`Courier New`, `Consolas`, `Lucida Console`, `MS Gothic`, etc.) and bold styles matching `D3DXCreateFont` metrics (`0` extra GPU pipelines). | **DONE (`9681a93`)** |
| **Perceptual audio polish (stereo Freeverb + `ChannelMix` `33`)** | Implemented on `main` (`9681a93`): [fmod_studio.rs](crates/rbr-formats/src/fmod_studio.rs) parses `FMOD_DSP_TYPE_CHANNELMIX` (`33`, all `84/84` RSF instances across 57 banks: `output_grouping`, `gain_db[0..8]`, `output_ch[0..2]`); [dsp.rs](crates/rbr-audio/src/dsp.rs) upgrades `SimpleReverb` to a zero-RT-alloc 8-comb + 4-allpass Schroeder/Freeverb honoring `hf_ref_hz`, `hf_decay_pct`, `diffusion_pct`, `density_pct`, and `high_cut_hz` with 23-sample L/R stereo decorrelation, plus `StereoDspSegment::ChannelMix` stereo 2×2 gain/routing matrix (`13/13` `rt_zero_alloc` + `38/38` `section3_audit_invariants` passing). | **DONE (`9681a93`)** |

### Tier 4 — Remaining Pure-Rust 1:1 Fidelity Tiers (**DONE on `main`**)

All three Tier 4 pure-Rust sub-tiers (`4A`, `4B`, `4C`) are now **DONE on `main`** with zero external C/codec dependencies, each converged `CLEAN` through a focused `checkpoint` parity audit ([parity-audit.md](parity-audit.md)). Ready for the final multi-round full-convergence audit (`broad` / `tiered` to `o_O == 0`):

| Sub-Tier | Scope & Current State (**Verified**) | Target 1:1 Pure-Rust Behavior | Status |
| --- | --- | --- | --- |
| **Tier 4A — In-Game Retail `CFrontEndDaemon` & `CGameMenuDaemon` Menus** | Implemented on `main` (`c51ac36`..`2c3f987`): [generic_bnk.rs](crates/rbr-formats/src/generic_bnk.rs) (`Colors.ini` `[Color]` palette `0x00411950`, `TEAM_LOGOS` `0x005bdee2`, menu sprite constants `0x4c0..=0x541`), [hud_generic.rs](crates/rbr-render/src/hud_generic.rs) (`2560×2560` `GenericHudAtlas` packing all 25 classic stage screenshots `0x520..=0x538` + `ScaleX` bitmap letter spacing `0x00470090`), [retail_menu.rs](crates/rbr-render/src/retail_menu.rs) (`640×480` Warthog widget/modal/OSK/pause/results renderer with `0x004a2fd0` feathered drop-shadow border, `0x004a8520` `CClipAnimUI` matte cutout, exact `0x00724a90`/`0x0057cffc` 45-key `14×5` OSK, bitmap-metric hit-testing), and [retail_frontend.rs](crates/rbr-viewer/src/retail_frontend.rs) + [menu.rs](crates/rbr-viewer/src/menu.rs) + [main.rs](crates/rbr-viewer/src/main.rs) (full `CFrontEndDaemon` page stack, 19 DLS camera cuts, mouse hover/click alongside keyboard, `CGameMenuDaemon` mode-specific `GM[1/2/25/26/43/46]` pause, live Pause Options `GM[5..9,56]`, `FE[57]` `MultiplayerHub`, `FE[86..88]` `ServiceParkTyres`, RBC fixed weather + `rb_{stage_id}.gho` benchmark ghost); converged **CLEAN** through 3-worker `checkpoint` audit (`28` discovery + `17` R1 + `4` R2 -> R3 `CLEAN`, `inner_history = [19, 3, 0]`). | Complete (`+11` curated symbols promoted/reconciled -> `3,138` total, `114/114` Rust files classified 1:1). | **DONE (`2c3f987`)** |
| **Tier 4B — Stencil Shadow Volumes (`HedgeHog3D.dll` `0x10040df0` / `0x10041810`)** | Implemented on `main` (`59dfd28`..`dfe5cd7`): [sgc.rs](crates/rbr-formats/src/sgc.rs) decodes SGC `(17, 0)` `ShadowVolume` chunks; [stencil_shadow.rs](crates/rbr-render/src/stencil_shadow.rs) + [stencil_shadow.wgsl](crates/rbr-render/src/stencil_shadow.wgsl) perform exact `HedgeHog3D.dll` half-edge silhouette extraction (`0x10040df0`), `20.0 m` CPU prism extrusion (`0x10041810`), and 2-pass `Depth24PlusStencil8` (`1×`/`4×` MSAA) `DecrementClamp`/`IncrementClamp` z-pass stencil volumes + `(0,0,0,0.4)` fullscreen shadow-quad composite (`0x1006ada0`/`0x10068a40`), completely replacing depth shadow maps on classic `.lbs` & BTB stages; [car_loader.rs](crates/rbr-render/src/car_loader.rs), [effects.rs](crates/rbr-render/src/effects.rs), [live_world.rs](crates/rbr-render/src/live_world.rs), [renderer.rs](crates/rbr-render/src/renderer.rs), and [main.rs](crates/rbr-viewer/src/main.rs) match exact retail `0x1001fb30`/`0x1001e090`/`0x1001e430`/`0x10015820`/`0x10015616`/`0x10015772`/`0x10076550..0x10076c30` pass order (opaque & transparent `CarRim`/`CarTire` pre-shadow wheel receivers, post-shadow `.sgs` cabin crew & roof antennas, hidden detached-panel chassis shadow fallback, and Bumper-cam shadow skip); converged **CLEAN** through 2-worker `checkpoint` audit (`8` discovery + `1` R1 -> R2 `CLEAN`, `inner_history = [1, 0]`). | Complete (`11/11` `CHH_ShadowGeometry` symbols promoted to `L4` -> `3,143` total, `116/116` Rust files classified 1:1; `STAGE-B-S6-14` & `STAGE-B-S6-15` logged). | **DONE (`dfe5cd7`)** |
| **Tier 4C — 1:1 `DirectorsCut.dll` Replay Director Port** | Implemented on `main` (`5f2b9ad`..`f9c4676`): [directorscut.rs](crates/rbr-formats/src/directorscut.rs) (`config.dc.ini` `1.0.4` `1`/`0` + `atoi != 0` / restore-default / 3-part semver, `hotkeys.dc.toml` `1.0.9` decimal `vkCode` + `1.0.8->1.0.9` migration + 170/170 `0x101076b4` `vk_display_name`, `eng.toml`, FlatBuffers `data/cache/views`, `Cars.ini` Y↔Z anchors), [director.rs](crates/rbr-gameplay/src/director.rs) (all 9 cameras + Global Freecam Legacy/ESDF/XBOX + exact `AnglePID`/`LinearPID`/`MovAvg` + AutoFOV/Framing/Shake + 20 Hz Recorder/FPV Drone + Easter Egg Lady stage 424 + Stage 1090 Helmet + RIP Richard 5-scene memorial + `replay_dt` pause freeze), [director_ui.rs](crates/rbr-gameplay/src/director_ui.rs) (3-group KeyUp `HotkeyManager` + exact `(shift,ctrl,alt)` + `500 ms`/`50 ms` repeat + focus-loss release + Driving `F1`/`F2`/`F3`/`TAB` gates, all 23 submenus + 9 camera root menus, 10-page Tutorial, Help/Shortcuts), [hud_directorscut.rs](crates/rbr-render/src/hud_directorscut.rs) (`2560×1024` shipped DDS atlas at `hud.wgsl` `@binding(7)`, `0` extra pipelines, rotated Car Compass + `"m"` unit, `"RECORDING"` badge, 16 verbatim `Debug Data` rows, `DT_WORDBREAK` Tutorial + Page 3 illustration layout), [camera.rs](crates/rbr-render/src/camera.rs) (`0.01` explicit-basis near floor), zero-RT-alloc ambient WAV loops (`heli1/heli2/crowd1.wav` in `rbr-audio`), and full `rbr-viewer` Replay/Driving/FrontEnd `Plugins -> Directors Cut` integration; converged **CLEAN** through 2-worker `checkpoint` audit (`26` discovery + `10` R1 + `3` R2 + `2` R3 -> R4 **`2/2` `CLEAN`**, `inner_history = [10, 3, 2, 0]`). | Complete (`directorscut_dll` registered -> `23` artifacts, `119/119` production Rust files classified 1:1; `STAGE-B-S6-16..18` logged). | **DONE (`f9c4676`)** |

#### Deferred / Excluded Outside Tier 4 (Do Not Block 1:1 Baseline or Final Convergence Audit)

| Item | Current State (**Verified**) | Rationale |
| --- | --- | --- |
| **macOS Raw IOKit USB HID PID FFB** *(Higher-Priority Deferred)* | Windows DirectInput8 ([ffb.rs](crates/rbr-viewer/src/ffb.rs#L917)), Linux `evdev` ([ffb.rs](crates/rbr-viewer/src/ffb.rs#L1773)), macOS `ForceFeedback.framework` ([ffb.rs](crates/rbr-viewer/src/ffb.rs#L1335-L1444)). | Deferred outside Tier 4, but **higher priority** among deferred items because the user plans to test direct-drive FFB on macOS (pure Rust / system IOKit, zero external deps). |
| **Native Rust + Slint RSF Launcher** | Not started. | Left out for now while prioritizing authentic in-game `CFrontEndDaemon` menus. |
| **Live `openRBRVR` OpenXR HMD Backend** | Stereo projection, horizon lock, floating HUD quads, desktop mirror crop, and `VrRuntimeBackend` trait implemented ([vr.rs](crates/rbr-render/src/vr.rs#L182-L250)); only `SimulatedHeadTrackerVrBackend` wired. | Deferred (low priority; user does not drive in VR). |
| **Full Pure-Rust Lua 4.0 VM beyond `Scripts.rbz` subset** | `LuaScriptRuntime` ([scripts.rs](crates/rbr-formats/src/scripts.rs#L1336-L1927)) parses & runs **`719 / 719` (`100%`)** valid shipped scripts in `Scripts.rbz` (`30` remaining are Warthog's own syntax-error/`"blah blah blah"` placeholders; `0` extra RSF `.lua` mods exist in `out/rbr_game/`). | Deferred / excluded — 100% of shipped scripts already run in zero-dep pure Rust; only arbitrary third-party Lua 4.0 mods outside the shipped subset would ever need more. |
| **`Video/RBR.wmv` Intro Playback** | `out/rbr_game/Video/RBR.wmv` (`15.7 MB`, WMV9/WMA2) unreferenced. | Deferred / excluded — skippable 2004 intro video requiring either an external codec dep (violates zero-dep goal) or a multi-week pure-Rust WMV9/WMA2 decoder. |
| **Bit-exact proprietary FMOD `SFXREVERB` / DirectSound3D / Dolby ProLogic** | Clean-room Rust stereo Freeverb + `ChannelMix` + FFT convolution in `rbr-audio`. | Closed-source proprietary DSP ceiling (cannot match bit-exact without shipping proprietary DLLs). |

---

## 4. Bottom-Up Static Binary Recovery & Consequential Coverage Ledger (Stage 1A–1D — Complete)

### 4.1 Non-Circular Semantic Disposition Taxonomy & Metric

Every uncovered substantive function/cluster in the 6 Ghidra-indexed core binaries (`rbr_sse_non4gb`, `ngp_dll`, `hedgehog3d_dll`, `rbr_rx_dll`, `locomotion_dll`, `ngpfmod_daemon_x64`) receives one explicit, evidence-backed disposition in `analysis/knowledge/triage_dispositions.jsonl` (never inferred blindly from names, and never deleting raw SQLite rows):

| Verdict | Meaning | Counts in Consequential Denominator? |
| --- | --- | --- |
| `ported_verified` | Decompiled/verified and mapped to Rust (`symbols.jsonl` L3/L4 + verified non-empty `impl_refs`). | Yes (numerator + denominator) |
| `ported_unlogged` | Retail behavior already ported in Rust, pending promotion into `symbols.jsonl` (`L4`, or `L2` if partial). | Yes (numerator + denominator) |
| `plumbing_irrelevant` | Win32/D3D8/DirectSound/DirectInput COM & HAL glue, C++ STL/iostream/allocator/logging boilerplate, dead/uninstantiated classes, or superseded Win32 window/device scaffolding (verified via `map_query.py audit-plumbing`). | No (excluded with rationale + VA pointer) |
| `missing_consequential` | Genuine unported offline RSF RBR behavior, visual/audio effect, game-mode rule, or UI capability. | Yes (denominator only) |
| `out_of_scope` | RSF online servers, anti-cheat, RSF-encrypted stages, CD/DRM checks, Win32 installer/launcher updater, `TrainingDay/*.srp`. | No (out of project scope) |

$$\text{Consequential Coverage} = \frac{\text{ported\_verified} + \text{ported\_unlogged}}{\text{ported\_verified} + \text{ported\_unlogged} + \text{missing\_consequential}}$$

**Guardrails:** (1) Always report `undecided` bytes/functions alongside `Consequential Coverage` until `undecided = 0`; (2) preserve partial-match honesty (mark partially ported functions `L2` + record missing branches as `missing_consequential`); (3) separate `native_rust` plumbing (`wgpu` glue, `AssetCache`, OS dialogs) from `retail_behavior` / `mixed` Rust files in `rust_module_classifications.jsonl`.

### 4.2 Final Completed Stage 1A–1D Static Coverage Record (**Verified**)

Detailed per-wave commit and audit breakdowns are archived in [plan-archive.md](plan-archive.md) and [audit-archive.md](audit-archive.md):

| Milestone | Scope & Result |
| --- | --- |
| **Stage 1A — Disposition Ledger & Tooling** | Built `triage_dispositions.jsonl`, SQLite `v_consequential_coverage*` views, `rust_module_classifications.jsonl`, `rust_inventory.py`, and hardened analysis tools through a 5-lane convergence audit (`66` defects fixed, `5/5` clean). |
| **Stage 1B — Rust → Ghidra ("Ours → Binary") Verification (`1B-1..1B-4`)** | Audited all `81/81` `retail_behavior`/`mixed` Rust files across all 6 runtime crates directly against Ghidra/disassembly (`88` verified Cat. 1 parity fixes with discriminating tests, `0` stale `impl_refs`, `0` zero-anchor retail files). |
| **Stage 1C — Ghidra → Rust ("Binary → Ours") Triage (`Waves 0–4` + Vtable Seeding)** | Cleared `2,410.5 KB → 0.0 KB` undecided across all 6 core binaries (`100.0%` decided), built `SeedVtables.java`, and established the exact `69.0%` baseline consequential coverage (`390.9 KB` missing) feeding Stage 1D. |
| **Stage 1D — Consequential Gap Closure (`Bundles 1–4` + Unified Audits + Final Re-Export)** | Closed `70/71` gaps (`1` deferred, **`0` open gaps workspace-wide**), ran `.reloc`-filtered + seeded Ghidra 12.2 re-exports with `DisableDiscoveredNoReturn.java`, `SeedVtables.java` (`90` inline `.text` switch tables / `981` targets), and `ModelSignatures.java` (`43,653` signatures / `521` x87 `ST0` fixes across all 5 32-bit binaries; reusable project at `out/ghidra_projects/rbr_core.gpr`), and closed all `236/236` residual `missing_consequential` functions to **`100.0%` exact non-circular Consequential Coverage**. |
| **Companion Display Plugins + Tiers 1–4** | Registered all `7` companion display/camera plugin DLLs (`23` total artifacts), ported & converged `openRBRTriples`, `GaugerPlugin`, and `openRBRVR` (`52/52` audit fixes, `2/2` clean), stripped non-retail visuals & Stage B toggles off `main` (Tier 1), shipped Tiers 2A, 2B, and 3 (`+28` promoted/upgraded `L4` symbols), rebuilt the in-game retail `CFrontEndDaemon` & `CGameMenuDaemon` menus (Tier 4A, `49` checkpoint audit fixes converged `CLEAN` in R3, `+11` promoted/reconciled symbols), replaced depth shadow maps with pure-Rust/WGPU retail `HedgeHog3D.dll` car stencil shadow volumes (Tier 4B, `9` checkpoint audit fixes converged `CLEAN` in R2, `11/11` `CHH_ShadowGeometry` symbols promoted to `L4`), and replaced clean-room replay director with a 1:1 pure-Rust `DirectorsCut.dll` v1.0.0 port (Tier 4C, `41` checkpoint audit fixes + `3` adjacent binary fixes converged **`2/2` `CLEAN`** in R4, `inner_history = [10, 3, 2, 0]`, `119/119` production Rust files classified 1:1). |

- **Current Verified Totals:** `45,070` RAM functions (`5,919.5 KB`, `10,561` vtable slots, `105,738` call edges), **`3,143` curated symbols**, **`1,301.1 / 1,301.1 KB` verified (`100.0%` decided, `100.0%` exact Consequential Coverage, `0.0 KB` missing, `0.0 KB` undecided)** across all `6/6` core binaries and `9/9` active subsystems, `116/116` Rust files classified 1:1, `0` stale `impl_refs`, `0` unresolved `claim_support` links, and **`958` unfiltered workspace release tests green** (`dfe5cd7`).
