# RSF RBR Reconstruction — Completed Phases Archive

Archived: 2026-11-23  
Active plan: [plan.md](plan.md) · Workflow & Verification Gates: [workflow.md](workflow.md)

---

## Phase 2 Archive (Simulation, Audio & Driving Fidelity — Completed)

Phase 2 closed the fidelity gap between the playable Phase 1 prototype and authentic RBR 1.02 + NGP 7.5 rev 779 across tyres, suspension, powertrain, thermal/damage models, rigid-body collision, native FMOD Studio `.bank` audio, authentic `<car>.ini` cameras, NGP FFB shaping, directional shadow maps, BTB secondary FX shaders, and dynamic skidmarks/particles. Starting after Pillar #3, strict `rerbr` oracle quarantine was enabled (Pillars #4 and #5 are 100% independently derived with `rerbr` held out indefinitely).

| Pillar | Delivered | Verification Summary |
| --- | --- | --- |
| **1. True NGP 7.5 Tyre, Surface & Suspension/Steering Kinematics** | Runtime extraction of all 144 NGP 7.5 rev 779 surface materials from `Plugins/NGP.dll` (`FUN_1004e3d0`), exact RBR/NGP combined-slip carcass-relaxation tyre forces, loose-soil sinkage & plowing, inclination grip & camber thrust, 3D McPherson strut/Ackermann kinematics, C0 helper+main springs, ARBs, self-aligning torque ($M_z$), custom `setups/` loading, and speed-sensitive keyboard steering. | Verified across all 144 rev-779 materials, 110 car packs, surface braking/lateral-G ordering, and 3D strut symmetry. |
| **2. Full NGP 7.5 Drivetrain, Engine/Turbo, Active Diff Maps, Thermal & Damage** | Decompiled & ported `NGP.dll` + `RichardBurnsRally_SSE.exe` ISA atmosphere, turbocharger/ALS spool ODE, 11-knot active Center/LFCenter/Front/Rear VCU diff maps + `TorqueSplit_NGP` + handbrake release, dog-box shift actuator + 50 ms `TorqueCut_NGP`, 25-RPM two-stage rev-limiter cut, auto-clutch & physical lock/slip clutch, two-layer brake thermal fade/wear (`v^0.78`, `1.7011119e-8` radiation, Spool transfer), engine block/coolant/thermostat/radiator cooling, 4-cylinder/over-rev/wing/damper damage, 8-sector wet/hot tyre thermal & ideal-gas pressure ODE, and live 664-byte `TelemetryData` wiring. | Discriminating powertrain, turbo/ALS, diff map, brake thermal fade/wear, cooling, damage, and 664-byte telemetry tests passed. |
| **3. Real Rigid-Body Chassis Collision & Trackside Objects** | Decompiled & ported `RichardBurnsRally_SSE.exe` + `NGP.dll` + `rbr_rx.dll` multi-contact rigid-body impulse & coupled Coulomb friction (`0x004fc1a0`), `0.6`-scaled angular impulse (`0x0052a0e0`), `0.03 m` clamped depenetration (`0x004fb890`), resting/wall-scraping & `+BENDABLE` foliage compliance (`0x0052b9f0`), soft snowbank/spectator damping volumes (`0x0052c220`), `.col` 2D brake-wall BVH + ribbon `wall_friction` (`0x004e3a10`/`0x004e7ad0`) + outer stop, `.col` water hydrodynamic splash drag & radiator cooling (`0x004fb110`), aero drag `(0,0,0.05)` lever arm & `>5 rad/s` spin damping (`0x004e7dc0`), `.trk` shapes + `.fnc` breakable fences + BTB `CollisionModel 1/2` `colBox` props (`0x1001dee0`), 20-probe hull + 4 bumper-edge sweeps, and `500 N·s` zone-routed impact damage (`0x004f12a0`/`0x004ef680`). | Real-stage collision & zone-damage tests passed across Loch Ard, Kaihuavaara, track-20_N, and Bareyo. |
| **4. Native RSF FMOD Studio Bank Audio (`AudioFMOD/*.bank`)** | Clean-room decompilation of `NgpFmodDaemon.exe` (`0x1400085a0`–`0x14000b430`), dynamic extraction of all 161 CRC32-verified Vorbis codebook setup packets from `fmod.dll` (`x64`/`arm64`/`x86`), 2,782/2,782 FSB5 Vorbis + PCM16 sample decoding across all 57 RSF banks, full `.strings.bank` `STDT` radix trees + `RIFF/FEV` `FMT=125` Studio graphs (`EVNT`/`PMLO`/`WAIT`/`MUIT`/`CTRL`/`CURV`/`MAP `/`SEFX -> RBSS` + `IBUS -> bus:/`), and lock-free multi-layer synthesis (`engine_int`/`ext`, `turbo`, `transmission`, `wind`, shift `fluctuation`, 3D `Distance`/`Event Cone Angle`, bank-native gear/backfire/BOV one-shots, stock `.eng` fallback). | `57/57` RSF banks (`2,782/2,782` samples) decoded and synthesized cleanly; `rerbr` quarantined. |
| **5. Visual, Camera, Particle & Input/FFB Driving Polish** | Clean-room `<car>.ini` cameras (`[Cam_external]`, `[Cam_bonnet2]`, `[Cam_bonnet]`, `[Cam_internal]`, `[Cam_backseat]`, `RBR!0x00469210`) + Hor+ widescreen FOV & `[Point_dirtspray_*]`, RBR 1.02 + NGP 7.5 steering FFB pipeline (`RBR!0x0053dd30`/`0x004e6660`/`0x004e7ff0`/`0x004e76c0`/`0x004c5f90`/`0x004c6b40` + `NGP!0x10042490`/`0x1003f640`/`0x100646b0`, HUD FFB bar, `gilrs::ff`), `2048×2048` texel-snapped directional sunlight shadow map with opaque + alpha-cutout casters and 3×3 hardware PCF, all 10 `BTB_Diffuse*.fx` shader passes (`Diffuse`, `Bump`, `Specular`, `BumpSpecular`, `MultiplyAdd` + 5 `*VertLerp`), and persistent tyre skidmarks/ruts + surface-aware gravel/snow/water/smoke particles. | `67/67` workspace tests passed (including headless Metal GPU shadow/BTB/particle tests & 110-pack FFB tests), `173` curated symbols, `0` Clippy warnings; `rerbr` quarantined. |

---

## Phase 1 Archive (Foundation & Vertical Prototype — Completed)

Phase 1 established the reverse-engineering methodology, built the schema-normalized SQLite recovery map, and delivered a playable end-to-end native Rust + `wgpu` vertical prototype across all 5 initial slices (plus the real-time audio seam-pop & lock-free `cpal` fix).

---

## Completed Stages & Slices

| Stage / Slice | Delivered | Verification Summary |
| --- | --- | --- |
| **Stage 0 — Environment & Baseline** | Wired REA + Ghidra 12.2; unpacked RSF archives & 102 custom NGP 7 car physics packs into `out/rbr_game/`; preserved exe/physics variants in `out/rbr_binaries/`; recorded SHA-256 manifest (`out/rbr_game_manifest.json`). | Verified healthy Ghidra 12.2 / REA + read-only `out/ref/rerbr` oracle clone. |
| **Stage 1 — Bounded SQLite Recovery Map** | Built `analysis/recovery/index.sqlite` (`13.62 MB`, `40,913` functions across 5 core PE binaries, `1,493` `binary_hooks`, `100` `asset_formats`, FTS5 `knowledge_fts`, `0` unresolved `claim_support` links). Proved `Non4GB`/`4GB`/`4GB_SM3` exe diff (`0x0040b225` `D3D_SDK_VERSION` 31→32), `NGP.dll` v7.5 rev 779 `MemoryPatch` architecture (286 decoded patches / 78 handlers), and `rbr_rx.dll` Detours + inline patch map. | `analysis/tools/build_map.py` clean rebuild; cross-checked against `rerbr` `ports.csv` and `notes/ngp.md`. |
| **Stage 2, Slice 1 — VFS & Core Binary Asset Parsers** | Built `crates/rbr-formats` & `crates/rbr-inspect`: `.rbz` ZIP VFS, INI/S-expression `.lsp` parsers, `.mat` (including community `CMAP`), `.trk`, `.col` (`OC7R` BVH), `.dls` (`MINAATAD` v18), `.fnc`, `.lbs`/`.lb2`, `.sgc` (`HedgeHog3D`). | Corpus sweeps passed across all 100 `.rbz`, all non-encrypted stages, and all 108 RSF cars. |
| **Stage 2, Slice 2 — Native `wgpu` Stage & Car Renderer** | Decoded `.lbs` `GeomBlocks` (all 9 D3D9 vertex strides + 112-byte `RenderChunk` + LOD list 1/2/3), `ObjectBlocks`, `VisibleObjects`, `InteractiveObjects`, `StartLocation`, `.sgc` car meshes/3×4 `NodeTM` hierarchy, and `.dds` (DXT1/3/5/BGRA8/RGBA8/A8). Built `crates/rbr-render` (Metal/Vulkan, reversed-Z, CW front-face, `RLDoubleTexture`) & `crates/rbr-viewer`. | Verified across all 92 `.lbs` stages, 110 `.sgc` cars, 5,965 `.dds` files, and inspected renders (`Kaihuavaara`, `Loch Ard`, `Bergheim`, `Xsara WRC`, `124 Abarth RGT`). |
| **Stage 2, Slice 3 — NGP 7.5 Physics Core & Stage Collision** | Built `crates/rbr-physics`: `.col` BVH segment raycast + NGP 2D `mat.ini`/`.mat` sampler (`0x1004dfb0`), NGP 7.5 `.lsp` loader across all 102 custom packs (`1,020` `.lsp` files) + 8 stock cars (`330` configs), initial engine/brake/Torsen/active diff/4-way damper/downforce/tyre vehicle model, and 6-slot dynamic body + wheel rendering. | Verified real-stage driving on `Loch Ard` (gravel) and `Kaihuavaara` (snow) and all `330/330` car configs. |
| **Stage 2, Slice 4 — Stage Loop, Audio, Pacenotes, HUD & Telemetry** | Built `crates/rbr-gameplay` (countdown, false-start, splits, Call-for-Help, real `.dls` pacenotes with `E25_BitId` flag bitmasks, 664-byte NGP `TelemetryData` UDP), `crates/rbr-audio` (native `cpal` + pure-Rust WAV/OGG/ENGI mixer, 8 stock `.eng` banks, 57 `AudioFMOD/*.bank` index, 459 co-driver `.ogg` clips), 2D batched GPU HUD (`rbr-render`), and `gilrs` gamepad/wheel input (`rbr-viewer`). | Headless audio/gameplay/telemetry tests + live keyboard/pad driving verified. |
| **Stage 2, Slice 5 — BTB/RX Stages, Replays, Ghost Car & Launcher UI** | Decompiled `rbr_rx.dll` BTB pipeline; implemented DirectX binary `.x` (`DeclData`/`FVFData`), `.xform`, `BtbStage`, `GameCatalog` (`90` stages, `108` cars), `RBRRPL01` binary replays + `records.ini`, BTB static `.col` BVH & `wgpu` rendering (`BTB_DiffuseVertLerp`, `VShaderUp`, `.dds`/`.jpg`/`.png`), 11-slot translucent cyan ghost car, and interactive two-column GPU Stage & Car Launcher with live hot-reload. | `37/37` tests passed; visually verified `Bareyo`, `Bareyo II`, replay, ghost, and launcher PNGs; cross-checked against `rerbr` `rbr-btb`. |
| **Phase 1 Post-Fix — Real-Time Audio Pop Elimination** | Diagnosed and fixed inverted `.eng` loop crossfade (`35.19×` single-sample cliff every ~0.5 s → `1.04×` using `grain_cycles` pre-loop raised-cosine crossfade) and moved `MixerState` exclusively onto the `cpal` audio thread with lock-free `AtomicVehicleParams` + zero-dropout command draining. | `38/38` tests passed (including `engine_loops_have_no_seam_pop_discontinuities`); confirmed clean live audio on macOS. |

---

## Target Binaries Manifest (Verified in `out/rbr_game_manifest.json`)

| Binary | Source Archive | Size | SHA-256 (prefix) | Status |
| --- | --- | --- | --- | --- |
| `RichardBurnsRally_SSE.exe` (Non4GB / vanilla 1.02) | `rbr_install.7z.*`, `RichardBurnsRally_SSE_Non4GB.7z` | 4.38 MB (4,378,624 B) | `cd20966ed5654f98` | Indexed (`16,576` funcs) |
| `RichardBurnsRally_SSE.exe` (4GB / 4GB SM3) | `RichardBurnsRally_SSE_4gb*.7z` | 4.38 MB (4,378,630 B) | `2c1f28035d112050` / `5bb1b0c8f6719fae` | Diffed (`0x0040b225`) |
| `HedgeHog3D.dll` | `rbr_install.7z.*` | 2.01 MB (2,007,040 B) | `0edc1a2ab1b94af5` | Indexed (`6,370` funcs) |
| `LocoMotion.dll` | `rbr_install.7z.*` | 467 KB (466,944 B) | `eba4089003708811` | Indexed (`2,189` funcs) |
| `Plugins/NGP.dll` (Version 7.5 rev 779) | `RBR_NGP_v4.1.7z` | 1.68 MB (1,684,480 B) | `cf351cdf99f88063` | Indexed (`13,528` funcs) |
| `Plugins/rbr_rx.dll` | `rsf_plugin_v4.1.7z` | 418 KB (417,792 B) | `1584c616e8e4772a` | Indexed (`2,250` funcs) |
| `Plugins/RSFstub.dll` | `rsf_plugin_v4.1.7z` | 426 KB (425,984 B) | `9b9e5ae0e2d3b419` | Scanned (online out of scope) |
| `Plugins/PaceNote.dll` | `RBR_PacenotePlugin_v4.1.7z` | 2.67 MB (2,668,544 B) | `2f8fa00b09c711b6` | Assets & trigger IDs verified |
| `Plugins/RBRHUD.dll` | `RBRHUD_v4.1.7z` | 7.52 MB (7.52 MB) | `27ce60d28e85e2d3` | Replaced natively in `rbr-render` |
| `Plugins/RBRControls.dll` | `RBRControls_v4.1.7z` | 1.75 MB (1.75 MB) | `5301866479458614` | Reference (input/FFB curves) |
| `rsf_launcher/RSF_Launcher.dll` | `rsf_launcher_v4.1.7z` | 868 KB (868,352 B) | `8d31ac1ae4fc7de3` | Reference (catalog conventions) |
