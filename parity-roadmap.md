# RSF RBR Reconstruction — Two-Stage Parity Verification Roadmap

Updated: 2026-12-07  
Active plan: [plan.md](plan.md) · Engineering & RE Workflow: [workflow.md](workflow.md) · Swarm Workflow: [swarm-workflow.md](swarm-workflow.md) · Deferred-to-Audit Queue: [deferred-to-audit.md](deferred-to-audit.md) · Stage B Backlog: [stage-b-backlog.md](stage-b-backlog.md) · Audit Archive: [audit-archive.md](audit-archive.md)

---

## Purpose & Boundaries

Replace educated estimates of *"how much of offline RSF RBR is ported and how close is it in look and behavior?"* with a **two-stage, deterministic measurement and closure plan** — running **Stage 1 (Bottom-Up Semantic Triage)** first to establish an exhaustive static accounting of consequential code and close remaining faithful gaps, followed by **Stage 2 (Top-Down Runtime Oracle & Playtest Verification)** to prove end-to-end look, sound, driving feel, and hardware parity against live Windows RSF RBR.

- **Strictly faithful offline RSF RBR scope:** Applies to `main` (offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB content and shipped offline RSF plugins, direct-LDR hardware MSAA `1×`/`4×`). Modern visual remaster features (HDR, modern bloom, volumetric clouds, SSR, GI, TAA) remain out of scope for `main` and deferred to a future `enhanced` branch.
- **Anti-circularity & non-destructive invariant:** All binary triage verdicts flow strictly one-way from shipped binaries and assets (`out/rbr_game/`, `out/rbr_binaries/`). Never delete raw rows in `analysis/recovery/index.sqlite`, and never discard code heuristically without recording an auditable semantic disposition.
- **Holdout quarantine:** `out/ref/` (`out/ref/rerbr/` and archived cross-oracle notes) remains strictly quarantined unless explicitly unlocked by the user.

---

## 1. Why Raw Binary Byte % Alone Isn't Enough (Verified Baseline — 2026-12-07)

Read-only snapshot of `analysis/recovery/index.sqlite` across the 6 Ghidra-indexed binaries (`rbr_sse_non4gb`, `ngp_dll`, `hedgehog3d_dll`, `rbr_rx_dll`, `locomotion_dll`, `ngpfmod_daemon_x64`; `39,656` RAM functions, `5,357 KB` total):

- `analysis/tools/graph_triage.py` already excludes **`54.6%` (`2,923 KB`)** into non-game buckets (`third_party_lib` `1,827.8 KB`, `unclassified_app` `430.3 KB`, `plugin_infra_or_patcher` `190.5 KB`, `compiler_eh_thunk` `169.1 KB`, `trivial_or_signal_glue` `85.4 KB`, `ui_menu_widget` `79.8 KB`, `cross_binary_duplicate` `66.5 KB`, `platform_hal` `57.6 KB`, `replaced_by_ngp` `8.9 KB`, `out_of_scope` `7.4 KB`), leaving **`2,433.8 KB` (`45.4%`, `10,474` functions)** in `in_scope_game`.
- Curated L3/L4 coverage stands at **`602.2 / 2,433.8 KB` (`24.74%`, `693` functions; `795` curated symbols total, `0` unresolved)**. That is a **strict lower bound**, not the true consequential coverage percentage, for four concrete reasons:
  1. **Unseparated plumbing still inside `in_scope_game`:** Of the remaining `1,831.6 KB` (`9,781` uncovered functions), **`1,444.2 KB` (`78.8%`)** sits in `in_scope_game` solely by call-graph reachability (`callee_of_in_scope` `851.5 KB` + `caller_of_in_scope` `592.7 KB`). Mixed inside are `314.1 KB` of `<= 128 B` wrappers (`5,688` fns), `273.2 KB` of direct `MSVCP*` C++ STL callers (`756` fns), `129.3 KB` of `::ctor_dtor` routines (`898` fns), `99.7 KB` of direct Win32/D3D/DSound/DInput/WinMM callers (`248` fns), plus indirect D3D8/DirectSound/DirectInput COM vtable plumbing that static DLL-import filters cannot see.
  2. **Ported-but-unlogged behavior:** Features implemented cleanly in Rust without adding every supporting retail function to `analysis/knowledge/symbols.jsonl` stay at `L0` in `index.sqlite`.
  3. **Unindexed RSF plugins:** Shipped offline plugins (`RBRHUD.dll`, `RBRControls.dll`, `PaceNote.dll`, `RBRCountdown.dll`, `DirectorsCut.dll`, `openRBRTriples.dll`, `openRBRVR.dll`, `GaugerPlugin.dll`) have `0` rows in `function_triage`.
  4. **Bytes ≠ consequence and static ≠ behavioral:** A `150 B` physics equation or lighting constant matters far more than a `4 KB` one-time parser, and per-function mapping does not by itself prove end-to-end composed look/feel equivalence.

| Subsystem (`v_subsystem_coverage`) | Core Total | L3/L4 Covered | Uncovered | L3/L4 % |
| --- | ---: | ---: | ---: | ---: |
| `race_loop_ui` | `471.2 KB` | `77.1 KB` | `394.1 KB` | `16.4%` |
| `(unassigned)` *(mainly `ngp_dll` `229.5 KB` + `rbr_sse` `177.9 KB`)* | `407.4 KB` | `0.0 KB` | `407.4 KB` | `0.0%` |
| `physics_ngp` | `555.5 KB` | `215.5 KB` | `340.0 KB` | `38.8%` |
| `rendering` | `398.4 KB` | `122.4 KB` | `276.0 KB` | `30.7%` |
| `btb_rx_stages` | `123.8 KB` | `26.3 KB` | `97.5 KB` | `21.2%` |
| `audio_fmod` | `121.9 KB` | `41.7 KB` | `80.2 KB` | `34.2%` |
| `animation_locomotion` | `103.8 KB` | `28.7 KB` | `75.1 KB` | `27.6%` |
| `input_ffb_plugins` | `100.6 KB` | `40.9 KB` | `59.7 KB` | `40.7%` |
| `assets_vfs` | `80.5 KB` | `28.4 KB` | `52.1 KB` | `35.3%` |
| `collision_stage` | `70.8 KB` | `21.3 KB` | `49.5 KB` | `30.0%` |

*(Plus `unclassified_app`: `3,837` functions / `430.3 KB` outside `in_scope_game` to be audited for false exclusions.)*

---

## 2. Stage 1 (Do First) — Bottom-Up Exhaustive Semantic Triage & Consequential-Gap Closure

### 2.1 Semantic Disposition Taxonomy

Every uncovered substantive cluster/function in the 6 Ghidra-indexed binaries (starting with the `4,093` uncovered `>128 B` `in_scope_game` functions = `1,517.5 KB`, plus `unclassified_app` `430.3 KB`) receives one explicit, evidence-backed disposition — never inferred solely from heuristics or uninspected names:

| Verdict | Meaning | Counts in Consequential Denominator? |
| --- | --- | --- |
| `ported_verified` | Decompiled/verified and mapped to Rust (`symbols.jsonl` L3/L4 + `impl_refs`). | Yes (numerator + denominator) |
| `ported_unlogged` | Retail behavior is already faithfully implemented in Rust; log/upgrade into `symbols.jsonl` with `impl_refs` once verified. | Yes (numerator + denominator) |
| `plumbing_irrelevant` | Win32/D3D8/DirectSound/DirectInput COM & HAL glue, C++ STL/iostream/allocator/logging boilerplate, or legacy 4:3 bitmap menu widget plumbing superseded by our native Rust architecture. | No (explicitly excluded with rationale + VA pointer) |
| `missing_consequential` | Genuine unported offline RSF RBR behavior, visual/audio effect, game-mode rule, or UI capability. | Yes (denominator only → feeds closure queue) |
| `out_of_scope` | RSF online servers, anti-cheat, RSF-encrypted stages, CD/DRM checks, Win32 installer/launcher updater. | No (out of project scope) |

### 2.2 Non-Circular Consequential Static Coverage Metric

$$\text{Consequential Coverage} = \frac{\text{ported\_verified} + \text{ported\_unlogged}}{\text{ported\_verified} + \text{ported\_unlogged} + \text{missing\_consequential}}$$

- **Mandatory honesty rule:** Always report **`undecided`** bytes and function counts right alongside `Consequential Coverage` until `undecided = 0`. Never hide uninspected code inside `plumbing_irrelevant`.
- **Two grain views:** Report both **byte-weighted** and **cluster/feature-weighted** totals (so a `4 KB` file parser cannot drown out a `150 B` physics equation).

### 2.3 Execution Sequence

1. **Step 1A — Disposition Ledger & `build_map.py` View *(Sequential, main session)*:**
   - Add a non-destructive knowledge ledger (e.g. `analysis/knowledge/triage_dispositions.jsonl`) validated by `analysis/tools/build_map.py` against `(artifact_id, entry_va)` in `functions`/`function_triage`, with a summary view (`v_consequential_coverage`) reporting `ported_verified`, `ported_unlogged`, `plumbing_irrelevant`, `missing_consequential`, `out_of_scope`, and `undecided` by binary and subsystem.
   - Support cluster-level attribution (RTTI class / `call_islands` ID + evidence note) so every excluded plumbing cluster is auditable in one query.
2. **Step 1B — Parallel Cluster-First Semantic Triage *(`/swarm` — 5 read-only `inherit` investigators)*:**
   - Triage by **RTTI class, `call_islands`, `v_l34_frontier`, `v_unmapped_ngp_targets`, and `v_ngp_core_uncovered`** rather than one-by-one across ~10k loose functions:
     1. **`race_loop_ui` (`394.1 KB` uncov):** `rbr_sse_non4gb` + `ngp_dll` menus, Options/Audio/Video screens, profiles, season/school/career rules.
     2. **`rendering` + `btb_rx_stages` + `animation_locomotion` (`448.6 KB` uncov):** `hedgehog3d_dll`, `rbr_sse_non4gb` rendering & `CPC_ImageFilter` (`filter.rbz`), `rbr_rx_dll`, `locomotion_dll`.
     3. **`physics_ngp` + `collision_stage` (`389.5 KB` uncov):** `rbr_sse_non4gb` + `ngp_dll` remaining physics, damage (`CCarDamageHandler`), and world-contact helpers.
     4. **`audio_fmod` + `assets_vfs` + `input_ffb_plugins` (`192.0 KB` uncov):** `ngpfmod_daemon_x64`, `rbr_sse_non4gb`, `ngp_dll` sound/VFS/input/FFB helpers.
     5. **`(unassigned)` (`407.4 KB`) + `unclassified_app` (`430.3 KB`) gray-zone sweep:** verify no consequential engine island is misfiled outside assigned subsystems.
   - Reconcile in the main session: upgrade `ported_unlogged` entries into `analysis/knowledge/symbols.jsonl`, log `plumbing_irrelevant`/`out_of_scope` clusters into `triage_dispositions.jsonl`, and consolidate every verified `missing_consequential` item into a ranked implementation queue.
   - *(Optional accelerator if a Windows RSF RBR install is available during Stage 1:* capture a dynamic function-execution trace across driving, crashes, replays, menus, Service Park, and Rally School to tag executed "hot" functions first and prioritize them ahead of cold/startup code.)*
3. **Step 1C — Shipped Asset & Unindexed RSF Plugin Accounting + Consequential Gap Closure:**
   - Complete the companion inventory for unindexed offline RSF plugins (`openRBRTriples.dll`, `openRBRVR.dll`, `GaugerPlugin.dll`, plus any remaining `RBRHUD`/`RBRControls`/`PaceNote`/`RBRCountdown`/`NGPCarMenu` edges) and every unwired `out/rbr_game/` asset folder.
   - Implement prioritized `missing_consequential` gaps (grouped by crate/subsystem on clean feature branches, passing the full `GEMINI.md` merge gate) so Stage 2 runs against a feature-complete faithful baseline.

---

## 3. Known Faithful-Parity Gap Baseline (2026-12-07 Verified Inventory)

Before Stage 1B finishes scanning the remaining Ghidra clusters, our asset and codebase audit against `out/rbr_game/` and `crates/*/src/` already identifies these concrete offline RSF RBR gaps (strictly zero modern remaster enhancements):

| Priority / Crate | Verified Missing Offline RSF RBR Items | Evidence / Asset Source |
| --- | --- | --- |
| **1. `rbr-viewer`** | In-game Video/Graphics & Audio Mixer Options UI (resolution, fullscreen, MSAA, VSync, shadows, detail, per-bus volume sliders); Windows DirectInput constant-force FFB backend (`ffb.rs:274-277` returns `None`); macOS raw IOKit USB HID PID 1.01 transport for DD wheels lacking a `ForceFeedback.framework` plugin; retail `SavedGames/pf*.rbr` binary writer; `Misc/credz_E.txt` Credits & `Video/RBR.wmv` intro (low priority). | `rbr_sse_non4gb` `SOptionsPageSettings` / `SSoundSettings`, `crates/rbr-viewer/src/{menu,ffb}.rs`, `crates/rbr-formats/src/profile.rs` |
| **2. `rbr-render`** | Shipped offline RSF display plugins: `openRBRTriples.dll` (multi-viewport triple-screen + bezel), `openRBRVR.dll` (OpenXR/OpenVR), `GaugerPlugin.dll` (legacy 2D analog gauges); retail Replay post-processing filters (`filter.rbz` `23` shaders: `CPC_ImageFilter`, `CTrailFilter`, `CRadialFilter` `"Fake motion blur"`, `CSepiaFilter`, `CNegativeFilter`, `CPaintingFilter`/`kuwahara`, `CRobertsFilter`, `CGaussianFilter`); roadside crashed AI car set-piece (`Scripts.rbz` `load_crashcar_site0..2.lua` / `load_crashdriver*` / `load_crashcodriver*`); `VertexShaders/fog/IO{Single,Double}Texture.vso`, `Misc/Part2D.ini` (`[Effect Break]`/`[Effect Bug Splash]`/`[Effect Rain]`) + `WS_Rain_Blur*.dds`, remaining `LocoMotion.dll` TCB tracks. | `out/rbr_game/Plugins/`, `filter.rbz`, `Scripts.rbz`, `VertexShaders/fog/`, `misc.rbz`, `index.sqlite` |
| **3. `rbr-audio`** | `Audio/RS/<lang>/*.ogg` (`2,255` Rally School instructor voiceover clips, `33.1 MB` across 7 languages, ~38% of `audio.dat`); `Audio/Ambient/Prize/01..05.wav` (`1.6 MB` podium applause); `Audio/Season/{up,down}.wav`; per-bus mixer gain APIs (`master`/`engine`/`sfx`/`speech`/`music`); vanilla non-English `audio.dat` pacenotes (`Audio/Speech/{Czh..Spa}`, `Num*`, `CoOther.ini`/`Numother.ini`, mitigated when RSF `Plugins/Pacenote/` voice packs are present). | `out/rbr_game/audio.dat`, `rbr_sse_non4gb` `VCRallySchoolSnd`, `crates/rbr-audio/src/lib.rs` |
| **4. `rbr-gameplay`** | Retail Season AI accident & weather probability tables (`Misc/ai/acci*.ini`, `weat*.ini`, `bad_w.ini`, `nice_w.ini`, `CAICarDmgPenaltyTable` `0x005caa70`); Rally School `Audio/RS` cue trigger wiring in `school.rs`; `Misc/maps.m2b` / `maps.rmb` 2D rally maps. | `out/rbr_game/misc.rbz`, `crates/rbr-gameplay/src/{rally,school}.rs` |
| **5. `rbr-physics` & `rbr-formats`** | Core offline NGP 7.5 rev 779 physics and asset parsing are effectively feature-complete; Stage 1B will confirm whether any long-tail helpers (`CCarDamageHandler` `0x004ed370`, world-contact helpers `0x004e1370`/`0x004e1eb0`) contain unported edge-case mechanics, plus minor ancillary parsers supporting the items above. | `index.sqlite`, `crates/rbr-physics/`, `crates/rbr-formats/` |

---

## 4. Stage 2 (After Bottom-Up) — Top-Down Side-by-Side Runtime Oracle & Player-Facing Fidelity Scorecard

Once Stage 1 drives `undecided → 0` and closes high-value `missing_consequential` gaps, run top-down behavioral and perceptual verification against **live Windows RSF RBR** and **real sim-rig hardware** to measure how indistinguishable the composed game is to a player.

### 4.1 Weighted Player-Facing Scorecard

$$\text{Overall Closeness} = \sum_{i=1}^{5} w_i \cdot (\text{Breadth}_i \times \text{Fidelity}_i)$$

**Reporting rule:** Always publish **Breadth** (completeness of modes/assets/features) and **Verified Fidelity** (measured accuracy vs. live retail RSF RBR) separately — marking any unrun live comparison explicitly `Unverified` so unmeasured pillars never inflate a headline score.

| Pillar | Weight | Objective Stage 2 Verification Protocol |
| --- | ---: | --- |
| **1. Driving & Physics Feel** | `30%` | **Closed-loop replay & telemetry differential:** feed identical steering/throttle/brake/gear traces (`.rpl` across tarmac, gravel, snow, wet, jumps, crashes, and multiple car classes) into live Windows RSF RBR and our engine; measure per-step slip/force/RPM/temp/damage error, setup-change sensitivity (springs, dampers, diffs, camber, tyres), and full-stage trajectory/time drift. |
| **2. Visual Look & Motion** | `25%` | **Matched-camera A/B capture matrix:** render identical `(stage, car, weather, time-of-day, camera pose, damage/mud/wiper state)` across classic `.lbs` + BTB `.x`, clear/overcast/rain/dusk/night, cockpit/chase/TV cams, and 3D Frontend/Service/Podium; evaluate perceptual similarity (SSIM/LPIPS + luminance/fog/shadow histograms) plus blind side-by-side review of shaders, sky/clouds, `RBRHUD`, particles, skidmarks, reflections, and animations. |
| **3. Audio & Immersion** | `15%` | **Matched-replay audio & trigger diff:** capture stereo audio from identical runs in both engines; compare spectral/loudness/pitch curves on `AudioFMOD` + `.eng` + UPOLS IR reverb, surface/skid/off-road transitions, pacenote timing, impacts, `Audio/RS` school speech, podium/stage ambience, and music. |
| **4. Content, Modes & RSF Ecosystem** | `15%` | **Weighted corpus & workflow pass rate:** verify end-to-end loading and execution across shipped cars (`110/110`), classic + BTB stages, setups, weather presets, `RBRHUD` overlays/gauges, pacenote packs, `.rpl`/`.gho`/`.arp` replays, all offline modes (Single Stage, Rally Season + Service Park, Rally School, Richard Burns Challenge, Hotseat, Full Garage, Pacenote Editor, Replay Theater/Director, Options, Profiles), and shipped offline RSF plugins. |
| **5. Real-Rig Playability** | `15%` | **Hands-on hardware playtest scorecard:** drive multi-stage sessions on physical wheel/pedals/H-shifter/handbrake across macOS (`RSF-RBR.app`), Linux, and Windows (DirectInput FFB); verify FFB feel/latency, input linearity/deadzone, `p99` frame pacing, stage-load responsiveness, and zero immersion-breaking regressions. |

---

## 5. Stage Exit Criteria

- **Stage 1 Complete (Bottom-Up):**
  1. `undecided = 0` across all substantive `>128 B` `in_scope_game` functions (`4,093` fns / `1,517.5 KB`), `unclassified_app` (`430.3 KB`), unindexed offline RSF plugins, and `out/rbr_game/` asset categories.
  2. `build_map.py` validates every disposition with `0` unresolved links and publishes an exact, non-circular `Consequential Coverage` percentage.
  3. All agreed high/medium `missing_consequential` gaps (Options/Audio UI, Windows FFB, `Audio/RS` Rally School voiceovers, podium ambience, `filter.rbz`, roadside crash set-piece, `acci*/weat*.ini`, plus any newly surfaced binary-frontier gaps and chosen display plugins) are closed and verified under the `GEMINI.md` merge gate.
- **Stage 2 Complete (Top-Down):**
  1. Live Windows RSF RBR side-by-side capture suites (physics telemetry, matched-camera frames, matched-replay audio) executed and archived with measured error bounds and resolved regressions.
  2. Real-rig human playtest scorecard signed off across gravel/tarmac/snow + BTB + dusk/night/rain + 3D Frontend/Service/Podium scenes.
