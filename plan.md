# RSF RBR Reconstruction — Plan & Roadmap

Updated: 2026-11-23  
Procedures, RE Methodology & Verification Gates: [workflow.md](workflow.md) · Completed Phases 1–2 Archive: [plan-archive.md](plan-archive.md)

---

## Long-Term Goal

Build a native, from-scratch Rust + `wgpu` reimplementation of **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting macOS (Apple Silicon / Metal), Linux (Vulkan), and Windows, driven directly by user-supplied game files under `out/rbr_game/`.

**Out of scope:** RSF online servers/anti-cheat and RSF-encrypted stages.

**Held-out oracle policy:** `out/ref/rerbr/` remains strictly quarantined with **no fixed unlock point**. We continue deriving every system cleanly from our shipped binaries and game data, using our own **2-way** CodeQL → SQLite self-audit (`index.sqlite` ↔ `ours.sqlite`) to drive completeness, and will re-evaluate at the end of Phase 3 whether to unlock `rerbr` for a 3-way comparison or keep postponing it if large gaps remain.

---

## Phase 3 Roadmap (Complete Offline Rally Game & Binary Hook Closure)

Close the remaining binary hook gaps, bring the rally world and audio/weather atmosphere to full life, and build out the complete offline rally game loop, setup garage, replays, and performance polish — all cleanly derived from our binaries and assets without consulting `out/ref/rerbr/`.

| Pillar | Focus | Status | Core Crates |
| --- | --- | --- | --- |
| **1. Binary Hook Audit & NGP 7.5 Closure (`2-way` CodeQL `index.sqlite` ↔ `ours.sqlite`)** | Automated reverse-direction CodeQL → SQLite extractor (`analysis/codeql/` + `analysis/tools/build_codeql_map.py`, zero `rerbr` access), complete binary decompilation & triage of all 91 `NGP.dll`/`rbr_rx.dll` handlers (including the 8 `CBase::Parse` vtable swaps, 23 async signal wrappers, and `GAP-NGP-DYNAMIC-HOOKS` VTableCloner initializers), 153/153 shipped `*_NGP` `.lsp` keys parsed, `PC_InputFilter.ini`/`input.ini` steering filter (`RBR!0x0048b310`/`0x0048af90`/`0x0048a4e0`), per-axle NGP bumpstop setup overrides & mass-scaled damper impact fade (`NGP!0x100599d0`/`RBR!0x0052e090`), engine oil gallery hydraulic network & high-temp/starvation friction (`RBR!0x0050d410`/`0x0050e9f0`/`0x00518b20`/`0x0050e660`/`0x0050ecf0`), wheel top-mount/axial/hub damage (`RBR!0x0053dd30`/`0x0053ab90`/`0x0053ab00`/`0x0053ac50`), and shift/clutch-help tuning. | **done** | `analysis/codeql/`, `analysis/tools/`, `rbr-formats`, `rbr-physics`, `rbr-viewer` |
| **2. Live Rally World: Deformable Cars, Moving Props & `.sga`/`.sgs` Animations** | Cockpit steering wheel rotation (`e_steeringwheel`/`i_steeringwheel` ±270°), authentic vehicle lighting (`<car>.ini` `SwitchBox` `_lit` meshes `HedgeHog3D!0x10068e30` + `<car>_settings.ini` `[Light0..N]` / `[Point_light_*]` additive flares `0x10016fd0`, `L`-key & wet-stage auto-headlights), live `.sgc` sub==3 morph + 64-zone car body mesh deformation (`HedgeHog3D!0x1000acf0`/`0x1000bdd0`/`0x10003b80`, `RBR!0x004edee0`), 7 detachable car panels (`RBR!0x0046b160`/`0x0051fd00`) & 6-DOF tumbling breakable `.fnc`/`.trk`/BTB trackside props, and pure-Rust `.sga`/`.sgs` skeletal animation & 4-bone LBS skinning (`LocoMotion!0x10018130`/`0x10014660`, `HedgeHog3D!0x100072a0`/`0x1000bb50`/`0x1007f4c0`, 137/137 `.sga` & 153/153 `.sgs`, closing `GAP-ASSET-BINARY-SCHEMAS`) rendering animated stage-start marshals & spectators on GPU. | **done** | `rbr-formats`, `rbr-physics`, `rbr-render`, `rbr-viewer` |
| **3. Complete Audio, Weather & Atmospheric Polish** | DFS tree-path `audio.dat` spatial SFX (tiered Heavy/Medium/Soft/Branch/Offroad/PanelDetach impacts with stereo panning, continuous wall scrapes, water wading/splashes, stochastic `IMPACT::GRUS` wheelhouse stone pings `RBR!0x004d7330`, procedural rain with 300 Hz cabin muffling `RBR!0x004d17e0`/`0x004b7b90`, wind/crowd ambience, `CAR::WIPER` direction-flip SFX `RBR!0x004ad490`), FMOD Studio `event:/wheel` + real-time `LIST[BEFX]` DSP chain (`BEFB`+`PMEF`, 3,354 effects across 57/57 banks), full 34-key `TrackSettings*.ini` lighting/fog/wetness presets (`HedgeHog3D!0x100526f0`/`0x10067930`, `--weather` CLI & live `B`-key cycle), wet-road puddle Fresnel sheen, camera-relative 3D rain streaks & snowflakes (`RBR!0x005e2850`), and animated L/R windshield wipers (`e_wiper_l`/`e_wiper_r`/`i_wiper_l`/`i_wiper_r`, slots 20/21, `V`-key toggle & rain/snow auto-enable). | **done** | `rbr-formats`, `rbr-audio`, `rbr-physics`, `rbr-render`, `rbr-viewer` |
| **4. Full Offline Rally Loop, Setup Garage, Replays & Native UI (`race_loop_ui`)** | Car setup & tuning garage reading/writing authentic RBR `.lsp` setups; `season.dat`/`trackinfo.dat`/`strings.rbz`/`Scripts.rbz` multi-stage rallies, Championship, and Rally School with persistent cross-stage damage and timed Service Park repairs; `.rpl`/`.gho` compatibility + `.dls` trackside TV replay cameras; in-game controller/wheel/FFB/filter calibration menu. | **next** | `rbr-formats`, `rbr-gameplay`, `rbr-render`, `rbr-viewer` |
| **5. Rendering Scale, Performance & Determinism** | Multi-cascade directional shadow maps (CSM), frustum/LOD culling and instanced foliage for heavy BTB stages (e.g., Bareyo), and deterministic input-replay re-simulation verification. | pending | `rbr-physics`, `rbr-render`, `rbr-viewer` |
| **Deferred Checkpoint — Held-Out `rerbr` Oracle & 3-Way CodeQL Audit** | **Postponed (no fixed unlock point).** Re-evaluate at the end of Phase 3 whether our clean-room reconstruction is mature enough to unlock `out/ref/rerbr/` for the 3-way CodeQL → SQLite audit (`index.sqlite` ↔ `ours.sqlite` ↔ `rerbr.sqlite`), or continue postponing if significant clean-room gaps remain. | deferred | `analysis/tools/`, all crates |

---

## Next Pillar 4 — Detailed Objectives

1. **Authentic Car Setup Garage (`.lsp` Read/Write) & Controller/FFB Calibration UI (`rbr-formats`, `rbr-physics`, `rbr-viewer`):**
   - Load, edit, validate, and save car setup `.lsp` files (suspension springs/dampers/ARBs, alignment, gear ratios, differential maps, brake bias/pressure, tyre selection) plus live steering filter / FFB gain calibration in native UI.
2. **Offline Multi-Stage Rally, Championship, Rally School & Service Park (`rbr-formats`, `rbr-gameplay`, `rbr-viewer`):**
   - Parse `season.dat`, `trackinfo.dat`, `strings.rbz`, and `Scripts.rbz` to drive multi-stage rallies with persistent cross-stage mechanical/body damage, timed Service Park repairs, and Rally School lessons.
3. **`.rpl`/`.gho` Replay Compatibility & `.dls` Trackside TV Cameras (`rbr-formats`, `rbr-gameplay`, `rbr-render`, `rbr-viewer`):**
   - Support native `.rpl`/`.gho` interoperability and trackside `.dls` TV replay cameras alongside our existing `.rbrrpl` recorder/ghost player.
