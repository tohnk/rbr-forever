# RSF RBR — Visual, UI & Behavioral 1:1 Parity Tiers

Updated: 2026-12-10  
Related docs: [plan.md](plan.md) · [parity-roadmap.md](parity-roadmap.md) · [stage-b-backlog.md](stage-b-backlog.md) · [deferred-to-audit.md](deferred-to-audit.md)

---

## Purpose

Catalogs the remaining visual, UI/HUD, audio, plugin, and non-driving behavioral divergences between the current `rbr-forever` reconstruction and shipped offline **RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB**, organized into four effort/ROI tiers.

- **Status labels:** Code/asset state citations are **Verified** against the workspace and read-only `out/rbr_game/` installation; time estimates are **Deduced** engineering estimates based on existing parsers and module sizes.
- **Boundary:** Physics/stage-rules fidelity under the default `FidelityMode::AuthenticNgp75` ([fidelity.rs](crates/rbr-formats/src/fidelity.rs)) is already 1:1 with retail quirks gated behind opt-in `StageBEnhanced` / `EXP ALS` ([stage-b-backlog.md](stage-b-backlog.md)). This document covers everything *outside* core driving physics: defaults, HUD/UI presentation, visual rendering techniques, clean-room audio/plugin boundaries, and unconditional non-driving retail bug fixes.

---

## 1. Intentional Non-Driving Defaults vs. Architectural Gaps

Several non-driving retail bugs and gutted PC features currently run unconditionally even under `FidelityMode::AuthenticNgp75` (**Verified** in [stage-b-backlog.md](stage-b-backlog.md#L18-L53)):

| Classification | Items (**Verified**) | Rationale & Handling |
| --- | --- | --- |
| **Intentional safety / non-driving defaults** | `skill_check_modifiers` bounds check (`STAGE-B-S4-6`); Hotseat standings sort (`STAGE-B-S4-4`); Season fog-filter preservation & `CAINewsBulletin` 1st-place dedup & `LuaRandom` `drawn[0]` check (`STAGE-B-S4-8`); `DynamicWeatherDaemon` rain `[0, 100]` clamp (`STAGE-B-S4-7`); Garage `solve_static_geometry` `R_x * R_y` (`STAGE-B-S2-4`); Rally School earned Bronze/Silver/Gold diploma display (`STAGE-B-S4-5`); `NMrReplay` v8 5-float `SWheelDamage` preservation & single replay tyre-particle emit (`STAGE-B-S6-10..11`); restored PC-gutted Attract Mode, Trophy Room, Top-Down & Driveline Fly-In cameras (`STAGE-B-S6-9`); Practice/Rewind mode ([practice.rs](crates/rbr-gameplay/src/practice.rs)); `SuspensionBroke`/`EngineFire` speech swap fix & `snd_chopper.wav` enqueue fix (`STAGE-B-S6-1..2`, [rbr-audio/src/lib.rs](crates/rbr-audio/src/lib.rs#L3625-L3659)). | Deliberately enabled by default because they fix memory safety, broken copy-paste bugs with zero driving-physics impact, or expose opt-in modes. All non-safety items can be gated behind `FidelityMode::StageBEnhanced` in **Tier 1** if strict bug-for-bug `AuthenticNgp75` is desired. |
| **Genuine architectural boundary** | Clean-room `LuaScriptRuntime` Lua 4.0 subset ([scripts.rs](crates/rbr-formats/src/scripts.rs#L1324-L1370)) vs. Warthog's embedded C Lua 4.0 VM. | Handles shipped `Scripts.rbz` triggers/characters without C build dependencies; arbitrary modded Lua 4.0 scripts outside the supported subset remain **Unknown** unless C Lua 4.0 is embedded (**Tier 4**). |

---

## 2. Audio / FMOD Studio Corpus Verification Note

**Verified** by scanning all `BEFB` chunks across all `57/57` shipped `out/rbr_game/AudioFMOD/*.bank` files:

- Only `16` FMOD DSP type IDs appear in the entire RSF corpus:
  - **Implemented (`13/13` audio-processing DSPs in [fmod_studio.rs](crates/rbr-formats/src/fmod_studio.rs#L874-L948) & [dsp.rs](crates/rbr-audio/src/dsp.rs)):** `3` Lowpass (`100`), `5` Highpass (`7`), `6` Echo (`97`), `7` Fader (`58`), `9` Distortion (`9`), `11` Limiter (`2`), `12` ParamEq (`6`), `18` Compressor (`113`), `19` SfxReverb (`252`), `20` LowpassSimple (`396`), `26` HighpassSimple (`21`), `28` ThreeEq (`674`), `32` ConvolutionReverb (`77`, partitioned FFT on shipped IR blobs).
  - **`FmodDspEffectKind::Other` (`3` routing/spatial IDs only):** `27` Spatial Pan (`1,439` — handled by our 3D stereo panner), `30` Send (`19` — routed separately via `SEFX`), and `33` ChannelMix (`84` — bypassed matrix mix).
- **Takeaway:** Zero filter, EQ, distortion, dynamics, or convolution DSP effects are missing across the 57 RSF banks. The remaining audio delta is solely: (1) `SimpleReverb` 4-comb Schroeder ([dsp.rs](crates/rbr-audio/src/dsp.rs#L595-L665)) vs. proprietary FMOD `SFXREVERB`, (2) `ChannelMix` (`33`) routing, and (3) stereo constant-power panning + wall-reflection taps vs. DirectSound3D / Dolby ProLogic.

---

## 3. Parity Tiers

### Tier 1 — Strict-Authentic Defaults & `StageBEnhanced` Gating (~0.5–1 day)

Highest visual and behavioral payoff per hour: flips non-retail defaults off (keeping them as opt-in toggles) and gates cosmetic/post-process/speech/Category-4 fixes cleanly behind `FidelityMode::StageBEnhanced`.

| Item | Current State (**Verified**) | Target 1:1 Behavior | Effort (**Deduced**) |
| --- | --- | --- | --- |
| **Virtual & 3D rearview mirror default** | `show_virtual_mirror: true` ([hud.rs](crates/rbr-render/src/hud.rs#L1336), [main.rs](crates/rbr-viewer/src/main.rs#L2742)); retail RBR/RSF has no rearview mirror RTT pass ([mirror.rs](crates/rbr-render/src/mirror.rs#L8)). [shader.wgsl](crates/rbr-render/src/shader.wgsl#L744-L752) already draws neutral dark glass when off. | Default `show_virtual_mirror = false` (keep toggleable in HUD/Controls). | Trivial (~30 min) |
| **Custom status bar & `RBRHUD` default** | `show_status_bar: true` ([hud.rs](crates/rbr-render/src/hud.rs#L1335)); `rbrhud_overlay_pack: RbrHudOverlayPack::Off` ([hud.rs](crates/rbr-render/src/hud.rs#L1338)). | Default `show_status_bar = false`; optionally auto-select `RbrHudOverlayPack::Default` (or keep retail Digidash) cleanly when RSF `Plugins/RBRHUD/` is installed. | Trivial (~30 min) |
| **BTB/RX shadow mode default** | [btb_loader.rs](crates/rbr-render/src/btb_loader.rs#L268) inherits `ShadowMode::FullCsm` ([scene.rs](crates/rbr-render/src/scene.rs#L1928)), casting 3-cascade world+car CSM out to ~240 m ([shader.wgsl](crates/rbr-render/src/shader.wgsl#L526-L541)); retail `rbr_rx.dll`'s `GenerateShadowMesh` (`0x1001b020`) and `shadowvolume.fx` loader are dead ([triage_dispositions.jsonl](analysis/knowledge/triage_dispositions.jsonl#L603-L668)). | Set `ShadowMode::RetailClassic` (car-only) on BTB stages by default, with an opt-in option for `FullCsm`. | Trivial (~30 min) |
| **3D car turntable default** | Non-retail studio turntable ([turntable.wgsl](crates/rbr-render/src/turntable.wgsl#L1-L88)) runs on Single Stage & Garage even when retail 3D Frontend/Service Park `.lbs`+`.arp` backdrops are active ([main.rs](crates/rbr-viewer/src/main.rs#L7856-L7919)). | Add toggle and default off in Authentic UI mode. | Trivial (~1 hr) |
| **Gate retail cosmetic/audio/filter/Category-4 quirks under `StageBEnhanced`** | Unconditional fixes active in default `AuthenticNgp75`: rain/snow wrap box `20/22 m` vs retail `15/10 m` ([effects.rs](crates/rbr-render/src/effects.rs#L2738)); `CarPaint1` vanilla single-`exp2` vs RSF `RBRHUD` `vs_3_0` squared-`exp2` ([shader.wgsl](crates/rbr-render/src/shader.wgsl#L927)); `CGaussianFilter` V+H blur & `CRobertsFilter` dual diagonal ([post_process.wgsl](crates/rbr-render/src/post_process.wgsl#L99-L157)); `COcclusionGeometry` on Medium/Custom; `SuspensionBroke`/`EngineFire` & `snd_chopper.wav` ([rbr-audio/src/lib.rs](crates/rbr-audio/src/lib.rs#L3625-L3659)); Category 4 non-driving bugs ([stage-b-backlog.md](stage-b-backlog.md#L22-L53)). | Gate behind `FidelityMode::StageBEnhanced` (keeping OOB bounds safety on `skill_check_modifiers` unconditional and Practice/Rewind as a separate opt-in mode) + update unit tests. | ~0.5 day |

---

### Tier 2 — Authentic In-Game Driving HUD & Shipped Asset Parity (~2–4 days)

Brings the **on-stage driving screen and transitions** close to visually 1:1 with retail RBR/RSF using assets already shipped in `out/rbr_game/`.

| Item | Current State (**Verified**) | Target 1:1 Behavior | Effort (**Deduced**) |
| --- | --- | --- | --- |
| **Retail `PC_Generic_*.bnk` Digidash / Minidash & bitmap HUD fonts** | `Generic/PC_Generic_1280.bnk` ships **`22` `.dds` sheets (`1,357` sprites)** + `Generic/dumpmetrics.cpp` glyph mapping. [hud_icons.rs](crates/rbr-render/src/hud_icons.rs#L361-L405) already parses `PC_Generic_*.bnk` (currently extracting only `16` pacenote/finish sprites), and [hud.rs](crates/rbr-render/src/hud.rs#L3819-L4263) already parses `Misc/digidash_*.ini` / `minidash_*.ini`, while drawing widgets/digits via `DejaVuSans.ttf` SDF ([hud_font.rs](crates/rbr-render/src/hud_font.rs#L32)). *(Note: `RBRHUD` overlays/gauges already render from shipped `RBRHUD` DDS/font atlases in [rbrhud.rs](crates/rbr-render/src/rbrhud.rs#L1430-L1475).)* | Map `rbr_sse_non4gb` sprite indices (`0x0055acb0`, `0x00577840`, `0x00575ea0`) and blit authentic `PC_Generic_*.bnk` DDS sprites for Digidash/Minidash chrome, warning lamps, gear/speed/timer digits, and retail bitmap HUD font (keeping SDF as fallback). | ~1.5–2.5 days |
| **Retail loading splash screens (`Textures/splash.dat`) + Credits (`Misc/credz_E.txt`)** | `out/rbr_game/Textures/splash.dat` (`36.7 MB`, `CHELALIC` archive) and `misc.rbz:Misc/credz_E.txt` (`3.9 KB`) have `0` references in `crates/`. `CHELALIC` `DatArchive` decoding already exists ([particle_atlas.rs](crates/rbr-render/src/particle_atlas.rs#L1-L99)). | Decode & display authentic `splash.dat` stage/mode loading screens and wire `credz_E.txt` into an Options/Credits view. | ~0.5–1 day |
| **Rotating 3D stage-preview map (`CPC_MenuMap3D`)** | `misc.rbz` ships `Misc/maps.rmb` (`267 KB`, `MMBK`/`MMAP` v2) + `Misc/maps.m2b` (`126 KB`, `BANK`); `17` retail functions (`0x004c0080`, `0x005827c0..0x00584310`) are already indexed ([triage_dispositions.jsonl](analysis/knowledge/triage_dispositions.jsonl#L518), [L964](analysis/knowledge/triage_dispositions.jsonl#L964)). Currently uses 2D `.dls` minimap for all stages. | Decode `maps.rmb`/`maps.m2b` and render rotating 3D preview for stock stages (keeping `.dls` minimap fallback for BTB/RSF stages). | ~1–1.5 days |

---

### Tier 3 — Retail Menu Chrome, Baked Dirt RT & Minor HUD Polish (~1–2 weeks)

Closes the remaining visual polish outside driving. Note that real RSF RBR bypasses most vanilla 2004 menus via the external **RSF Launcher**, so rebuilding vanilla's 8-car-slot menu tree page-for-page has much lower practical payoff than pairing a visual skin with a dedicated Rust + Slint RSF Launcher.

| Item | Current State (**Verified**) | Target 1:1 Behavior | Effort (**Deduced**) |
| --- | --- | --- | --- |
| **Retail frontend menu visual skin** | Custom responsive GPU UI ([hud.rs](crates/rbr-render/src/hud.rs) `12,968` lines + [menu.rs](crates/rbr-viewer/src/menu.rs) `16,095` lines) rendered over retail 3D `.lbs`+`.arp` Frontend/Service Park/Podium scenes ([main.rs](crates/rbr-viewer/src/main.rs#L7856-L7919)). | Optional 4:3 centered mode (`[NGP] centerMenu`), Warthog amber/charcoal `PC_Generic_*.bnk` framing, and bitmap font styling over existing menu state. | ~3–5 days (skin) / ~1.5–2+ weeks (full `0x85`-page `CFrontEndDaemon` tree, [triage_dispositions.jsonl](analysis/knowledge/triage_dispositions.jsonl#L513-L523)) |
| **Baked `CHH_TextureEffectDirt` / `TireDirt` RT caching** | Continuous per-pixel mud/scrape/glass-crack blending in [shader.wgsl](crates/rbr-render/src/shader.wgsl#L826-L831), [L990](crates/rbr-render/src/shader.wgsl#L990), [L1064-L1081](crates/rbr-render/src/shader.wgsl#L1064-L1081) instead of `HedgeHog3D.dll` (`0x100499b0`, `0x10046820`) dirty-RT rebakes at `0.01`/`0.015` thresholds. | Offscreen RT rebake pipeline matching retail quantization steps. Visually nearly identical to continuous shader evaluation. | ~1–2 days |
| **`GaugerPlugin` font fidelity** | [gauger_hud.rs](crates/rbr-render/src/gauger_hud.rs#L361-L416) matches bar/LED layout accurately but uses `DejaVuSans.ttf` SDF instead of `ID3DXFont`. | Configurable/bitmap monospace font matching `GaugerPlugin.ini` typeface & metrics. | ~0.5–1 day |
| **Perceptual audio polish (reverb + `ChannelMix`)** | `SimpleReverb` 4-comb Schroeder ([dsp.rs](crates/rbr-audio/src/dsp.rs#L595-L665)); `ChannelMix` (`33`, `84` instances across RSF banks) falls into `Other`. | Upgrade `SimpleReverb` to stereo 8-comb + 4-allpass Freeverb/FDN and implement `ChannelMix` (`33`) matrix stage. | ~1–2 days |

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

1. **Tier 1 — Strict-Authentic Defaults & `StageBEnhanced` Gating** (*Sequential in main session*, ~0.5–1 day): Eliminates the most visible non-retail defaults (mirror, status bar, BTB CSM, turntable) and completes strict `AuthenticNgp75` vs. `StageBEnhanced` gating.
2. **Tier 2 — Retail `PC_Generic_*.bnk` Driving HUD + `Textures/splash.dat` Loading Screens** (*`/swarm` with `2` parallel read-only `inherit` investigators* — Inv 1: `PC_Generic_*.bnk` sprite indices & `dumpmetrics.cpp` font metrics; Inv 2: `splash.dat` / `maps.rmb` / `credz_E.txt` wiring — followed by main-session implementation, ~2–3 days): Brings the driving HUD and loading screens very close to 1:1 visually.
3. **Standalone Rust + Slint RSF Launcher** (and/or Linux pure-Rust zero-`-devel` audio + input): Matches the real RSF RBR workflow without sinking 1.5–2+ weeks into vanilla's 8-car 2004 menu tree.
4. **Tier 3 Perceptual Audio Polish** (*Sequential*, ~1–2 days): Upgrade `SimpleReverb` + implement `ChannelMix` (`33`) if playtesting highlights cockpit/tunnel reverb differences.
