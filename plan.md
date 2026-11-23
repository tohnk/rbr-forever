# RSF RBR Reconstruction — Plan & Roadmap

Updated: 2026-11-23  
Procedures, RE Methodology & Verification Gates: [workflow.md](workflow.md) · Completed Phases 1–3 Archive: [plan-archive.md](plan-archive.md)

---

## Long-Term Goal

Build a native, from-scratch Rust + `wgpu` reimplementation of **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting macOS (Apple Silicon / Metal), Linux (Vulkan), and Windows, driven directly by user-supplied game files under `out/rbr_game/`.

**Out of scope:** RSF online servers/anti-cheat and RSF-encrypted stages.

**Held-out oracle policy:** `out/ref/rerbr/` remains strictly quarantined with **no fixed unlock point**. We continue deriving every system cleanly from our shipped binaries and game data, using our own **2-way** CodeQL → SQLite self-audit (`index.sqlite` ↔ `ours.sqlite`) to drive completeness, and will only unlock `rerbr` later once our independent coverage reaches comparable maturity.

---

## Phase 4 Roadmap (Retail Immersion, Living World, Mechanical Depth & Controls UX)

Push overall offline retail + NGP 7.5 + BTB coverage from ~60–65% toward ~85%+ across dynamic lighting & windscreen realism, cockpit immersion & `.dls`/Lua living stages, mechanical wear/puncture/KSH depth, and full controls/pause/school/profile UX — all cleanly derived from our binaries and shipped game assets without consulting `out/ref/rerbr/`.

| Pillar | Focus | Status | Core Crates |
| --- | --- | --- | --- |
| **1. Dynamic Lighting, Reflections & Windscreen Realism** | Dual world-space car headlight spotlight cones (`RBR!0x00469210`, `<car>.ini` `[Point_light_lf/rf]`, per-lamp damage + front bumper detach + wet-road specular streaks + `HedgeHog3D.dll!0x10018670` vertical reflected flares + `--dusk`/`--night` & `T`-key cycle), material-tiered Schlick Fresnel car clearcoat & glass environment reflections, 2D interior windscreen `NParticleSystem2D` raindrops/streaking/wiper-clear arc/smear trails & impact-driven cracked `Textures/WS_Broken.dds` (`RBR!0x00451770`, `0x005f23f0`, `0x005f3960`, `0x005f5960`, `0x005f5ff0`, `0x005f7d40`), and `11/11` authentic `Textures/particles.dat` (`RBR!0x00465760`) + `WS_Broken.dds` GPU sprite atlases for dust, smoke, snow, water splash, snowflakes, and 8-strip treaded skidmarks. | **done** | `rbr-formats`, `rbr-physics`, `rbr-render`, `rbr-viewer` |
| **2. Cockpit Immersion & Living `.dls`/Lua Stage World** | Animated cockpit analog dashboard gauge needles (RPM/speed/boost/temp) + `Misc/{digidash,minidash}*.ini` digital gear/shift LEDs (`RBR!0x00594820` `"DIGIDASH \| MINIMAL \| DIGIDASH_SZ"`), stage-start digital countdown clock (`Textures/start_clock_digits.dds`), interior driver & co-driver `.sgs`/`.sga` models (`LocoMotion.dll` `CLM_CharacterCar`, `CLM_CharacterDriver`, `CLM_CharacterIncarPeople`, `CLM_CharacterHuman`, TCB/Bezier anim tracks), rearview mirror render-to-texture pass, and `.dls` + `Scripts.rbz` animated trackside spectators, photographers, marshals, wildlife, and crashed-car hazards (`RBR!0x005f96f0` `CAnimatedReplayBody`, `0x00466f10`). | **in progress** | `rbr-formats`, `rbr-gameplay`, `rbr-render`, `rbr-viewer` |
| **3. Physics Completeness & Mechanical Depth** | Tyre punctures, pressure loss & rim-driving handling (`CWheelChangeUI` `0x0074a6b8`), clutch & gearbox thermal wear/slip damage, deep-water engine hydrolock/stall, NGP road-wetness/weather modifier (`NGP.dll!0x10088370`/`0x10089ee0` `TrackWeatherParser`, `0x100d27d0`), NGP diff/damper/setup frontier helpers (`0x1005d0d0`, `0x100daf30`, `0x10006610`, `RBR!0x0050d7a0`), BTB `CollisionModel 1/2` dynamic KSH moveable props, and full hardware H-shifter (`RPL_FLAG_DIRECT_GEAR`) + manual clutch & ignition starter button gameplay. | pending | `rbr-formats`, `rbr-physics`, `rbr-viewer` |
| **4. Retail Game Loop, Controls UX & RSF Pacenote Integration** | Interactive keyboard/gamepad/wheel/pedal/H-shifter rebinding UI (`RBR!0x0055d220`) & mouse menu navigation, false-start jump-start detection & penalty (`RBR!0x004783b0`), in-stage pause menu & post-stage sector split/rally leaderboard + AI accident bulletins (`CAICarDmgPenaltyTable`, `CAIBulletinEvent{Shaken,Accident,Dead}`), scripted Rally School triggers & progress (`0x005a43a0`), `SavedGames/*.pro` career profiles & RBC/Hotseat modes, surface-specific tyre audio / wall reflections / Service Park music (`CCarSound::vfn_01` `0x004b1bc0`, `0x004d69a0`, `CDXRain::vfn_01` `0x004d1cb0`, `0x004b4760`) + TV cam Doppler & UI SFX, and RSF `Plugins/PaceNote/` overrides + voice-pack selector. | pending | `rbr-formats`, `rbr-audio`, `rbr-gameplay`, `rbr-render`, `rbr-viewer` |
| **Deferred Checkpoint — Held-Out `rerbr` Oracle & 3-Way CodeQL Audit** | **Postponed (no fixed unlock point).** Keep `out/ref/rerbr/` quarantined until Phase 4+ brings independent clean-room coverage to a comparable state, then decide whether to run the 3-way CodeQL → SQLite comparison (`index.sqlite` ↔ `ours.sqlite` ↔ `rerbr.sqlite`). | deferred | `analysis/tools/`, all crates |

---

## Active Pillar 2 — Detailed Objectives

1. **Animated Cockpit Dashboard Gauges, Digidash & Stage-Start Clock (`rbr-formats`, `rbr-render`, `rbr-viewer`):**
   - Decompile `RBR!0x00594820` (`DIGIDASH | MINIMAL | DIGIDASH_SZ`) and inspect `Misc/{digidash,minidash}*.ini`, `<car>.ini` gauge sections, and `Textures/start_clock_digits.dds`.
   - Animate cockpit `.sgc` tachometer/speedometer/boost/water-temp gauge needles, render authentic `digidash`/`minidash` HUD/cockpit gear & RPM shift LEDs, and render the 3D stage-start digital countdown clock (`Textures/start_clock_digits.dds`) synced to `StageSession` countdown state.
2. **Interior Driver/Co-Driver Crew & `LocoMotion.dll` TCB/Bezier Tracks (`rbr-formats`, `rbr-render`, `rbr-viewer`):**
   - Decompile `LocoMotion.dll` `CLM_CharacterCar` (`0x100595c8`), `CLM_CharacterDriver` (`0x10059b88`), `CLM_CharacterIncarPeople` (`0x10059bd4`), `CLM_CharacterHuman` (`0x10059370`), and TCB/Bezier track evaluators (`CLM_AnimTrack{Float,Position,Rotation}TCB`, `CLM_AnimTrackPositionBezier`).
   - Load and rig interior driver & co-driver `.sgs`/`.sga` crew models inside the car cabin with live steering-wheel & sequential gear-shift animation (hidden cleanly in driver-eye cockpit camera so driver geometry doesn't clip the lens, visible in exterior/chase/hero/TV/backseat cameras!).
3. **Rearview Mirror Render-to-Texture Pass (`rbr-render`):**
   - Render a lightweight offscreen rear-facing `wgpu` pass into cockpit rearview mirror geometry (or top-center virtual interior mirror when the active car lacks a mirror mesh) in interior camera modes, complete with proper horizontal mirror flip.
4. **Living `.dls` Animated Trackside Spectators, Marshals & Hazards (`rbr-formats`, `rbr-gameplay`, `rbr-render`):**
   - Decode `.dls` `DLS_ANIMATED_ITEMS` / `DLS_TRIGGER_DATA` / `DLS_ANIMATION_SETS` and `RBR!0x00466f10` / `0x005f96f0` to spawn stage-authored animated spectators, photographers, waving marshals, wildlife, and crashed-car hazards along the stage driveline.
