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
| **2. Cockpit Immersion & Living `.dls`/Lua Stage World** | Authentic curved 28-LED WRC Digidash + compact Minidash (`Misc/{digidash,minidash}_*.ini`, `RBR!0x00577840`, `0x00575ea0`, `0x00594820`, `[H]` cycle, live NGP 7.5 turbo/coolant/6 warning lamps), 3D stage-start digital countdown clock (`HedgeHog3D.dll!0x100706c0`/`0x10070b20`, `Textures/start_clock_digits.dds` 8-quad MM:SS:CC + red/green launch flares), interior driver (`SGS/richard.sgs` + `SGA/richard.sga`) & co-driver (`SGS/robert.sgs` + `SGA/robert.sga`) rigged to `.sgc` `D_driver_use`/`D_codriver_use`/`D_hand L/R` (`RBR!0x00466710`, `HedgeHog3D.dll!0x10007620`/`0x10066260`, `LocoMotion.dll!0x1001d630`/`0x1001ea00`, Kochanek-Bartels TCB `0x10032360` + cubic Bezier `0x10032760`, live steering/gearshift/handbrake + cockpit driver hide), offscreen `384×112` `wgpu` rearview mirror RTT (`i_mirror_intglass` + horizontally flipped top-center virtual mirror `[I]`), and byte-exact `.lbs` `(2, 0x0e)`/`(2, 0x0f)` (`7,041` placements, `1,525` groups across 88 stages, `HedgeHog3D.dll!0x10059230`/`0x10059690`) + `.dls` sections 5 & 9 (`RBR!0x00479020`/`0x005fe890`) + `Scripts.rbz` two-tier regional Lua (`749` scripts, `RBR!0x0043cdd0`) spawning distance-culled (`125m`) car-proximity-reactive trackside marshals, photographers, spectators, and wildlife hazards. | **done** | `rbr-formats`, `rbr-gameplay`, `rbr-render`, `rbr-viewer` |
| **3. Physics Completeness & Mechanical Depth** | Tyre punctures, pressure loss & rim-driving handling (`CWheelChangeUI` `0x0074a6b8`), clutch & gearbox thermal wear/slip damage, deep-water engine hydrolock/stall, NGP road-wetness/weather modifier (`NGP.dll!0x10088370`/`0x10089ee0` `TrackWeatherParser`, `0x100d27d0`), NGP diff/damper/setup frontier helpers (`0x1005d0d0`, `0x100daf30`, `0x10006610`, `RBR!0x0050d7a0`), BTB `CollisionModel 1/2` dynamic KSH moveable props, and full hardware H-shifter (`RPL_FLAG_DIRECT_GEAR`) + manual clutch & ignition starter button gameplay. | **next** | `rbr-formats`, `rbr-physics`, `rbr-viewer` |
| **4. Retail Game Loop, Controls UX & RSF Pacenote Integration** | Interactive keyboard/gamepad/wheel/pedal/H-shifter rebinding UI (`RBR!0x0055d220`) & mouse menu navigation, false-start jump-start detection & penalty (`RBR!0x004783b0`), in-stage pause menu & post-stage sector split/rally leaderboard + AI accident bulletins (`CAICarDmgPenaltyTable`, `CAIBulletinEvent{Shaken,Accident,Dead}`), scripted Rally School triggers & progress (`0x005a43a0`), `SavedGames/*.pro` career profiles & RBC/Hotseat modes, surface-specific tyre audio / wall reflections / Service Park music (`CCarSound::vfn_01` `0x004b1bc0`, `0x004d69a0`, `CDXRain::vfn_01` `0x004d1cb0`, `0x004b4760`) + TV cam Doppler & UI SFX, and RSF `Plugins/PaceNote/` overrides + voice-pack selector. | pending | `rbr-formats`, `rbr-audio`, `rbr-gameplay`, `rbr-render`, `rbr-viewer` |
| **Deferred Checkpoint — Held-Out `rerbr` Oracle & 3-Way CodeQL Audit** | **Postponed (no fixed unlock point).** Keep `out/ref/rerbr/` quarantined until Phase 4+ brings independent clean-room coverage to a comparable state, then decide whether to run the 3-way CodeQL → SQLite comparison (`index.sqlite` ↔ `ours.sqlite` ↔ `rerbr.sqlite`). | deferred | `analysis/tools/`, all crates |

---

## Next Pillar 3 — Detailed Objectives

1. **Tyre Punctures, Pressure Loss & Spare-Wheel Change (`rbr-physics`, `rbr-gameplay`, `rbr-viewer`):**
   - Decompile `CWheelChangeUI` (`0x0074a6b8`) and NGP tyre puncture/pressure/rim-driving thresholds; model slow/fast punctures from heavy rock/curb impacts, rim-driving grip/drag/pull asymmetry, and mid-stage spare tyre change with authentic time penalty.
2. **Clutch/Gearbox Thermal Wear, Deep-Water Hydrolock & NGP Weather/Setup Frontier (`rbr-formats`, `rbr-physics`):**
   - Decompile `NGP.dll!0x10088370` / `0x10089ee0` (`TrackWeatherParser`), `0x100d27d0`, and the Schema v2 surfaced NGP/RBR physics frontier (`0x1005d0d0`, `0x100daf30`, `0x10006610`, `RBR!0x0050d7a0`).
   - Add clutch thermal slip/wear, missed-shift gearbox wear, deep-water intake hydrolock/stall, and weather-driven road wetness/grip modifiers.
3. **BTB Dynamic KSH Moveable Props & Hardware H-Shifter / Manual Clutch / Ignition (`rbr-physics`, `rbr-render`, `rbr-viewer`):**
   - Wire BTB `CollisionModel 1/2` dynamic KSH props into live rigid-body impacts and add full hardware H-shifter (`RPL_FLAG_DIRECT_GEAR`), manual clutch engagement, and ignition starter gameplay.
