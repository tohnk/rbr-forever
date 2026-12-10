# RSF RBR — Visual, UI & Behavioral 1:1 Parity Tiers

Updated: 2026-12-10  
Related docs: [plan.md](plan.md) · [parity-roadmap.md](parity-roadmap.md) · [stage-b-backlog.md](stage-b-backlog.md) · [deferred-to-audit.md](deferred-to-audit.md)

---

## Purpose

Catalogs the remaining visual, UI/HUD, audio, plugin, and non-driving behavioral divergences between the current `rbr-forever` reconstruction and shipped offline **RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB**, organized into four effort/ROI tiers.

- **Status labels:** Code/asset state citations are **Verified** against the workspace and read-only `out/rbr_game/` installation; time estimates are **Deduced** engineering estimates based on existing parsers and module sizes.
- **Boundary:** `main` is strictly **1:1 faithful offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB** — all opt-in Stage B toggles (`FidelityMode::StageBEnhanced`, `experimental_als_enthalpy`), `practice.rs`, and non-retail visual/HUD overlays have been cleanly archived off `main` in **Tier 1** (Branch A **`9d95f2f`** / merge **`d4fa3fe`**, restore parent **`a7a274a`**; Branch B **`271b1a3`**, restore parent **`d4fa3fe`**). This document tracks both the completed Tier 1 cleanup and the remaining visual/UI/audio/plugin parity tiers (`Tier 2`–`Tier 4`).

---

## 1. Intentional Safety/Format Boundaries vs. Architectural Gaps

Following Tier 1 (Branches A & B), all non-safety cosmetic/speech/filter/non-driving retail quirks are reproduced 1:1 on `main` (**Verified** in [stage-b-backlog.md](stage-b-backlog.md#L18-L55)). The only remaining intentional divergences on `main` are:

| Classification | Items (**Verified**) | Rationale & Handling |
| --- | --- | --- |
| **Intentional safety / format / non-destructive preservation** | `skill_check_modifiers` OOB bounds check (`STAGE-B-S4-6`); Hotseat standings clean `0x005d2a20` sorter (`STAGE-B-S4-4`); `NMrReplay` v8 5-float `SWheelDamage` wire round-trip & single replay tyre-particle emit (`STAGE-B-S6-10..11`); opt-in PC-gutted Attract Mode, Trophy Room, Top-Down & Driveline Fly-In helpers (`STAGE-B-S6-9`); clean-room Replay Director ([director.rs](crates/rbr-gameplay/src/director.rs)); shipped RSF plugins (`RBRHUD`, `PaceNote`, `RBRCountdown`, `RBRControls`, `openRBRTriples`, `GaugerPlugin`, `openRBRVR`). | Preserves memory safety (Cat. 3a), lossless `.rpl` wire compatibility, and shipped RSF plugins without altering retail driving/physics/stage rules. |
| **Genuine architectural boundary** | Clean-room `LuaScriptRuntime` Lua 4.0 subset ([scripts.rs](crates/rbr-formats/src/scripts.rs#L1324-L1370)) vs. Warthog's embedded C Lua 4.0 VM. | Handles shipped `Scripts.rbz` triggers/characters without C build dependencies; arbitrary modded Lua 4.0 scripts outside the supported subset remain **Unknown** unless C Lua 4.0 is embedded (**Tier 4**). |

---

## 2. Audio / FMOD Studio Corpus Verification Note

**Verified** by scanning all `BEFB` chunks across all `57/57` shipped `out/rbr_game/AudioFMOD/*.bank` files:

- Only `16` FMOD DSP type IDs appear in the entire RSF corpus:
  - **Implemented (`14/14` audio-processing & channel-routing DSPs in [fmod_studio.rs](crates/rbr-formats/src/fmod_studio.rs#L874-L958) & [dsp.rs](crates/rbr-audio/src/dsp.rs)):** `3` Lowpass (`100`), `5` Highpass (`7`), `6` Echo (`97`), `7` Fader (`58`), `9` Distortion (`9`), `11` Limiter (`2`), `12` ParamEq (`6`), `18` Compressor (`113`), `19` SfxReverb (`252`, stereo 8-comb + 4-allpass Freeverb with 23-sample L/R decorrelation), `20` LowpassSimple (`396`), `26` HighpassSimple (`21`), `28` ThreeEq (`674`), `32` ConvolutionReverb (`77`, partitioned FFT on shipped IR blobs), and `33` ChannelMix (`84`, stereo 2×2 gain/routing matrix).
  - **`FmodDspEffectKind::Other` (`2` non-inline spatial/send IDs only):** `27` Spatial Pan (`1,439` — handled by our 3D stereo panner) and `30` Send (`19` — routed separately via `SEFX`).
- **Takeaway:** Zero filter, EQ, distortion, dynamics, channel-mix, or convolution DSP effects are missing across the 57 RSF banks. The only remaining audio delta is proprietary FMOD `SFXREVERB` / DirectSound3D / Dolby ProLogic closed-source internals (**Tier 4**).

---

## 3. Parity Tiers

### Tier 1 — Strict 1:1 Retail Cleanup & Archive Split (**DONE on `main`**)

Completed via two sequential branches off `main`, keeping `main` strictly 1:1 with zero non-retail visual overlays or Stage B toggles while archiving all removed enhancements in git history:

| Item | Resolution on `main` (**Verified**) | Archive Restore SHA |
| --- | --- | --- |
| **Branch A — Strip non-retail visuals & HUD overlays (`9d95f2f`, merged `d4fa3fe`)** | Removed rearview mirror RTT & virtual mirror bezel (`mirror.rs`), 3D car turntable studio (`turntable.{rs,wgsl}`), 3-cascade world+car `ShadowMode::FullCsm` (both classic `.lbs` and BTB/RX stages now use car-only retail shadows + under-car contact decal), custom HUD status bar, and live HUD telemetry strip-chart. | **`a7a274a`** (`git revert 9d95f2f`) |
| **Branch B — Strip Stage B toggles & `practice.rs`, restore retail 1:1 quirks (`271b1a3`)** | Removed `FidelityMode::StageBEnhanced` (`fidelity.rs`), `experimental_als_enthalpy` (`EXP ALS`), and Sector Practice / Quick Rewind (`practice.rs`); restored all remaining non-safety retail 1:1 quirks (`STAGE-B-S6-1..2`, `STAGE-B-S6-6..7`, `STAGE-B-S6-12` `15/10 m` precip boxes, `STAGE-B-S2-4` double-`R_x` static tilt, `STAGE-B-S4-5` hidden school diploma award, `STAGE-B-S4-7` unclamped rain drift, `STAGE-B-S4-8` Season fog-override, `CAINewsBulletin` rank-1 dup, `LuaRandom` `i = 1` re-scan). | **`d4fa3fe`** (`git revert 271b1a3`) |

---

### Tier 2 — Authentic In-Game Driving HUD & Shipped Asset Parity (**DONE on `main`**)

Brings the **on-stage driving screen and transitions** close to visually 1:1 with retail RBR/RSF using assets already shipped in `out/rbr_game/`.

| Item | Current State (**Verified**) | Target 1:1 Behavior | Status / Effort |
| --- | --- | --- | --- |
| **Tier 2A — Retail loading splash screens (`Textures/splash.dat`), Credits (`Misc/credz_E.txt`) & Rotating 3D stage-preview map (`CPC_MenuMap3D` `maps.rmb`/`maps.m2b`)** | Implemented on `main` (`3a9b232`): [splash.rs](crates/rbr-formats/src/splash.rs) (`CHELALIC` `Textures/splash.dat`, all `70/70` `1024×1024` DXT1 DDS entries, exact `0x0059acf0`/`0x005b35c0`/`0x004a1560` tables, `0.5 s` centered 4:3 fade-in backdrop via `hud.wgsl` binding 5 with `0` extra pipelines); [credits.rs](crates/rbr-formats/src/credits.rs) (`Misc/credz_E.txt` CP1252, `28/28` pages, `@`/`£`/`*`/`#`/`$` tags, `4.0 s` auto-advance wired as `ControlsSubPage::Credits` Page 7 of `[5] CONTROLS`); [menumap.rs](crates/rbr-formats/src/menumap.rs) (`MMBK`/`MMAP` v2 `25/25` stock 3D ribbons + `BANK` v2 `7/7` Q5 Bezier maps, Start/Finish reversal `0x005834c0`, rotating 3D ribbon in [hud.rs](crates/rbr-render/src/hud.rs) with `.dls` 2D fallback for BTB/RSF stages). | Complete (`18` `rbr_sse_non4gb` symbols promoted to `L4` in `symbols.jsonl`). | **DONE (`3a9b232`)** |
| **Tier 2B — Retail `PC_Generic_*.bnk` Digidash / Minidash & bitmap HUD fonts** | Implemented on `main` (`78432da`): [generic_bnk.rs](crates/rbr-formats/src/generic_bnk.rs) (`PC_Generic_{1280,1024,800,640}.bnk` 1,357-sprite parser `0x004c1100`, exact Digidash/Minidash/stopwatch sprite IDs `216..=280` & `1260`, and binary-extracted `RetailBitmapFont` Fonts 0/1/3 Latin-1 + `>0xFF` Cyrillic/CEE lookup tables `0x004bcbb0`/`0x004bed90`/`0x004bedb0`); [hud_generic.rs](crates/rbr-render/src/hud_generic.rs) (`GenericHudAtlas` packing the 4 active `512×512` DDS sheets into a `1024×1024` GPU atlas at `hud.wgsl` binding `6` / `mode == 6.0` with `0` extra GPU pipelines, ink cap-height metrics, and seamless per-glyph SDF fallback); [hud.rs](crates/rbr-render/src/hud.rs) (`draw_digidash_cluster_sprites`, `draw_minidash_cluster_sprites`, stopwatch `1260` + tabular Font 3 stage clock, and Font 0/1 driving HUD text with `0x0055c05b` `'1'..='7'` RPM labels and pixel-snapped `0xd8`/`0xd9` corners). | Complete (`10` new `rbr_sse_non4gb` symbols promoted to `L4` + `5` existing Digidash/CHUD symbols upgraded `L3 -> L4` in `symbols.jsonl`). | **DONE (`78432da`)** |

---

### Tier 3 — Retail Menu Chrome, Quantized Dirt Stepping, Gauger Font Fidelity & Audio Polish (**DONE on `main`**)

Closes the remaining visual, HUD, and perceptual audio polish outside driving (`9681a93`):

| Item | Resolution on `main` (**Verified**) | Status |
| --- | --- | --- |
| **Retail frontend menu visual skin & `[NGP] centerMenu`** | Implemented on `main` (`9681a93`): [ini.rs](crates/rbr-formats/src/ini.rs) parses `[NGP] centerMenu` (`NGP.dll!0x10073190`, `0x1009c29f`, default `true` per `ReadMe.NGP.txt`); [menu.rs](crates/rbr-viewer/src/menu.rs) propagates `center_menu_4_3` into `MenuOverlayState`; [hud.rs](crates/rbr-render/src/hud.rs) centers widescreen menus inside an authentic 4:3 frame via `LauncherLayout::compute_for_mode` (shared 1:1 with `menu_hit_test` and `stage_minimap_rect`) and skins Launcher/Pause headers, tabs, and column headers in Warthog charcoal/amber framing with `0xd9` corner accents and `PC_Generic_*.bnk` bitmap fonts (`LargeFont1` / `SmallFont0` with automatic SDF fallback). `ngp_dll:0x10073190` promoted `L1 -> L4`. *(Full 8-car `CFrontEndDaemon` page-by-page rebuild stays skipped in favor of a dedicated Rust + Slint RSF Launcher.)* | **DONE (`9681a93`)** |
| **Quantized `CHH_TextureEffectDirt` / `TireDirt` rebake stepping** | Implemented on `main` (`9681a93`): [scene.rs](crates/rbr-render/src/scene.rs) adds `CAR_WEAR_FLAG_TIRE_DIRT` (`1 << 14`) tagged on tire meshes in [car_loader.rs](crates/rbr-render/src/car_loader.rs); [renderer.rs](crates/rbr-render/src/renderer.rs) (`Renderer::quantize_hh3d_dirt_rebake`) quantizes continuous mud accumulation using `HedgeHog3D.dll`'s exact rebake thresholds (`0x10043a70` / `0x101b42f8 = 0.01` body dirt, `0x10046820` / `0x101b42f0 = 0.015` tire dirt, cap `0x101b42d4 = 0.90`, instant clean wash reset) and passes quantized tire dirt in `FrameUniform.headlight_params.w` with `0` extra GPU pipelines or VRAM overhead ([shader.wgsl](crates/rbr-render/src/shader.wgsl)). | **DONE (`9681a93`)** |
| **`GaugerPlugin` font fidelity** | Implemented on `main` (`9681a93`): [hud.rs](crates/rbr-render/src/hud.rs) adds fixed-pitch monospace cell rendering (`text_mono_width` / `text_mono_shadow` / `text_mono_centered`) and bold centering (`text_centered_bold`); [gauger_hud.rs](crates/rbr-render/src/gauger_hud.rs) classifies `Gauger.cfg` `FontName` into proportional vs monospace (`Courier New`, `Consolas`, `Lucida Console`, `MS Gothic`, etc.) and bold styles matching `D3DXCreateFont` metrics (`0` extra GPU pipelines). | **DONE (`9681a93`)** |
| **Perceptual audio polish (stereo Freeverb + `ChannelMix` `33`)** | Implemented on `main` (`9681a93`): [fmod_studio.rs](crates/rbr-formats/src/fmod_studio.rs) parses `FMOD_DSP_TYPE_CHANNELMIX` (`33`, all `84/84` RSF instances across 57 banks: `output_grouping`, `gain_db[0..8]`, `output_ch[0..2]`); [dsp.rs](crates/rbr-audio/src/dsp.rs) upgrades `SimpleReverb` to a zero-RT-alloc 8-comb + 4-allpass Schroeder/Freeverb honoring `hf_ref_hz`, `hf_decay_pct`, `diffusion_pct`, `density_pct`, and `high_cut_hz` with 23-sample L/R stereo decorrelation, plus `StereoDspSegment::ChannelMix` stereo 2×2 gain/routing matrix (`13/13` `rt_zero_alloc` + `38/38` `section3_audit_invariants` passing). | **DONE (`9681a93`)** |

---

### Tier 4 — Heavy / Disproportionate or Proprietary Ceilings (Weeks Each, Low ROI)

Items where strict 1:1 parity costs weeks of implementation, adds heavy external C/codec dependencies, or hits closed-source proprietary algorithms:

| Item | Current State (**Verified**) | Why Heavy / Diminishing Returns | Effort (**Deduced**) |
| --- | --- | --- | --- |
| **Stencil shadow volumes (`HedgeHog3D.dll` `0x10040df0`/`0x10041810`)** | [sgc.rs](crates/rbr-formats/src/sgc.rs#L44-L64) tags `(17,0)` `ShadowVolume` chunks; classic `.lbs` uses `ShadowMode::RetailClassic` car-only cascade-0 PCF map + `car_dpshad2.tga` ([stage_loader.rs](crates/rbr-render/src/stage_loader.rs#L240)). | Requires `s_*` mesh parsing, silhouette edge extrusion (z-pass/z-fail), stencil buffer pass, and shadow-quad composite. Retail stencil shadows are harder-edged and prone to silhouette glitches on modded RSF cars. | ~4–6 days |
| **Live `openRBRVR` HMD compositor (OpenXR / OpenVR)** | Stereo projection, horizon lock, floating HUD quads, desktop mirror crop, and `VrRuntimeBackend` trait exist ([vr.rs](crates/rbr-render/src/vr.rs#L182-L250)); only `SimulatedHeadTrackerVrBackend` is wired. | Clean `#[cfg(feature = "openxr")]` backend boundary already prepared, but requires real HMD + OpenXR/Vulkan/DX12 swapchain testing. High value only if driving in VR. | ~3–5 days |
| **1:1 `DirectorsCut.dll` port** | Clean-room Catmull-Rom/Squad/PCHIP spline camera engine in [director.rs](crates/rbr-gameplay/src/director.rs#L1-L15). | Requires full Ghidra RE of unindexed `DirectorsCut.dll` (`1.1 MB`) to replace a working clean-room camera system. | ~1–2 weeks |
| **Embedded original C Lua 4.0 VM** | Pure-Rust `LuaScriptRuntime` subset ([scripts.rs](crates/rbr-formats/src/scripts.rs#L1324-L1370)). | Re-introduces a C build dependency + FFI bridge solely for hypothetical modded Lua 4.0 stage scripts beyond shipped `Scripts.rbz`. | ~2–4 days |
| **`Video/RBR.wmv` intro playback** | `out/rbr_game/Video/RBR.wmv` (`15.7 MB`) unreferenced (`0` matches in `crates/`). | Requires WMV9/WMA2 decoder (FFmpeg/external codec dependency) for a skippable 2004 intro video. | ~2–3 days + external codec dep |
| **Bit-exact proprietary FMOD `SFXREVERB` / DirectSound3D / Dolby ProLogic** | Clean-room Rust synthesis in `rbr-audio`. | Closed-source proprietary DSP algorithms; bit-exact output cannot be matched without shipping proprietary binaries (see Tier 3 for perceptual upgrade). | Unbounded |
| **macOS raw IOKit USB HID PID FFB** | Windows DirectInput8 ([ffb.rs](crates/rbr-viewer/src/ffb.rs#L917)), Linux `evdev` ([ffb.rs](crates/rbr-viewer/src/ffb.rs#L1773)), macOS `ForceFeedback.framework` ([ffb.rs](crates/rbr-viewer/src/ffb.rs#L1335-L1444)). | Only needed for direct-drive wheels on macOS lacking a `ForceFeedback.framework` plugin; Linux `evdev` and Windows DI8 already work. | ~3–5 days |

---

## 4. Recommended Execution Order (By Leverage = Payoff / Wall-Clock Time)

- **Tier 1 — Strict 1:1 Retail Cleanup & Archive Split:** **DONE** (`9d95f2f` / `d4fa3fe`, restore parent `a7a274a`; `271b1a3`, restore parent `d4fa3fe`).
- **Self-Contained Zero-`-devel` Linux Audio & Input:** **DONE** (`cce7c42` / `cb208b0`).
- **Tier 2A — `Textures/splash.dat` Loading Screens, `Misc/credz_E.txt` Credits & Rotating 3D `CPC_MenuMap3D`:** **DONE** (`3a9b232`).
- **Tier 2B — Retail `PC_Generic_*.bnk` Digidash/Minidash Sprites & Bitmap HUD Font:** **DONE** (`78432da`).
- **Tier 3 — Retail Menu Skin / `[NGP] centerMenu`, Quantized `HedgeHog3D` Dirt Steps, `GaugerPlugin` Fonts & Stereo Freeverb / `ChannelMix` (`33`):** **DONE** (`9681a93`).
1. **Ghidra-First Broad-Axis Parity Audit (`1` subagent per axis)** (`/swarm` with `6` read-only `inherit` investigators — one per crate/subsystem axis, explicitly grounding every finding in `analysis/recovery/index.sqlite` + `objdump` / `out/ghidra_exports/`): Tight, quota-friendly parity sweep across the entire Tier 1–3 surface before starting the full multi-tier audit once quota resets.
2. **Standalone Rust + Slint RSF Launcher** (*Sequential* design & prototype): Matches the real RSF RBR workflow without sinking 1.5–2+ weeks into vanilla's 8-car 2004 menu tree.
3. **Live Fedora Linux Playtesting & Triage** (*Manual playtesting* + targeted fixes): Push `main` and exercise Tiers 2–3 on physical Fedora hardware (Vulkan, PipeWire, `evdev` wheel + FFB).
