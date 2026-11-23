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
| **2. Cockpit Immersion & Living `.dls`/Lua Stage World** | Animated cockpit analog dashboard gauge needles (RPM/speed/boost/temp) + `Misc/{digidash,minidash}*.ini` digital gear/shift LEDs, stage-start digital countdown clock (`Textures/start_clock_digits.dds`), interior driver & co-driver `.sgs` models with steering/shift animation, rearview mirror render-to-texture pass, and `.dls` + `Scripts.rbz` Lua-driven trackside spectators, photographers, marshals, wildlife, and crashed-car hazards. | **next** | `rbr-formats`, `rbr-gameplay`, `rbr-render`, `rbr-viewer` |
| **3. Physics Completeness & Mechanical Depth** | Tyre punctures, pressure loss & rim-driving handling, clutch & gearbox thermal wear/slip damage, deep-water engine hydrolock/stall, BTB `CollisionModel 1/2` dynamic KSH moveable props, and full hardware H-shifter (`RPL_FLAG_DIRECT_GEAR`) + manual clutch & ignition starter button gameplay. | pending | `rbr-formats`, `rbr-physics`, `rbr-viewer` |
| **4. Retail Game Loop, Controls UX & RSF Pacenote Integration** | Interactive keyboard/gamepad/wheel/pedal/H-shifter rebinding UI & mouse menu navigation, in-stage pause menu & post-stage sector split/rally leaderboard screen, scripted Rally School cone/gate/speed triggers & instructor audio, `SavedGames/*.pro` career profiles & Richard Burns Challenge / Hotseat modes, TV camera Doppler pitch shift + UI/menu SFX, and RSF `Plugins/PaceNote/` stage pacenote overrides + in-UI voice-pack selector. | pending | `rbr-formats`, `rbr-audio`, `rbr-gameplay`, `rbr-render`, `rbr-viewer` |
| **Deferred Checkpoint — Held-Out `rerbr` Oracle & 3-Way CodeQL Audit** | **Postponed (no fixed unlock point).** Keep `out/ref/rerbr/` quarantined until Phase 4+ brings independent clean-room coverage to a comparable state, then decide whether to run the 3-way CodeQL → SQLite comparison (`index.sqlite` ↔ `ours.sqlite` ↔ `rerbr.sqlite`). | deferred | `analysis/tools/`, all crates |

---

## Next Up — Pillar 2 Detailed Objectives

1. **Animated Cockpit Dashboard Gauges & Digital Dash (`rbr-formats`, `rbr-render`, `rbr-viewer`):**
   - Decompile RBR's cockpit dial needle rotation & `Misc/{digidash,minidash}*.ini` digital gear/RPM LED bar layout (`Textures/start_clock_digits.dds` / dash displays).
   - Animate cockpit `.sgc` tachometer/speedometer/boost/water-temp needles and digital gear/shift lights directly from live `VehicleState`.
2. **Stage-Start Countdown Clock & Interior Driver/Co-Driver Crew (`rbr-render`, `rbr-viewer`):**
   - Render the authentic 3D stage-start digital countdown clock (`Textures/start_clock_digits.dds`) synced to `StageSession` countdown state.
   - Bind interior driver & co-driver `.sgs`/`.sga` models with live steering-wheel & sequential gear-shift arm animation.
3. **Rearview Mirror Render-to-Texture Pass (`rbr-render`):**
   - Render an offscreen rear-facing view into cockpit mirror surfaces when driving in interior camera modes.
4. **Living `.dls` + `Scripts.rbz` Lua Stage World (`rbr-formats`, `rbr-gameplay`, `rbr-render`):**
   - Decode `.dls` animated object/trigger blocks and `Scripts.rbz` stage event triggers to populate live trackside spectators, photographers, waving marshals, wildlife crossings, and crashed-car stage hazards.
