# RSF RBR Reconstruction — Stage B Retail-Bug Backlog

Updated: 2026-12-09  
Active plan: [plan.md](plan.md) · Swarm workflow: [swarm-workflow.md](swarm-workflow.md) · Deferred-to-audit queue: [deferred-to-audit.md](deferred-to-audit.md) · Audit archive: [audit-archive.md](audit-archive.md)

---

## Purpose

Tracks **original-game bugs and non-gameplay glitches** observed in the shipped retail binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll`, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`) that are intentionally **deferred past Stage A (the 1:1 faithful baseline)** so Phase 5 correctness and fidelity remain cleanly measurable.

- **Do NOT log our own Rust implementation bugs here** — those are Category 1 Must-Fix defects fixed during Stage A.
- **Do NOT log synthetic out-of-domain hardening items here** — those remain in the `Deferred` column of [audit-archive.md](audit-archive.md).
- Once Stage A finishes and the 1:1 baseline commit is tagged, **Stage B** addresses Category 3b entries freely and optionally gates Category 2/3 retail gameplay fixes behind `FidelityMode` (keeping `AuthenticNgp75` as default).

---

## Category 3b — Original-Game Non-Gameplay Glitches (Menu / UI / Cosmetic)

| ID | Binary `(artifact_id, va)` | Observed Retail Glitch | Gameplay Impact | Proposed Stage B Fix |
| --- | --- | --- | --- | --- |
| `STAGE-B-S6-1` | `rbr_sse_non4gb:0x004ae3a0`, `rbr_sse_non4gb:0x004ae260` | `CCarDamageSpeech` enum-swap bug: `CCarSound::OnEngineFire` (`0x004ae3a0`) emits `id = 6` (`"sus_broke"`) instead of `"weve_got_fire"`, while `CCarSound::OnDamper` (`0x004ae260`) emits `id = 7` (`"weve_got_fire"`) instead of `"sus_broke"`. | None (cosmetic co-driver callout mismatch). | **Fixed in Phase 6 (`bb5e39e`):** `rbr-gameplay` / `rbr-audio` map `DamageSpeechKind::SuspensionBroke` → `sus_broke.ogg` and `DamageSpeechKind::EngineFire` → `weve_got_fire.ogg`. |
| `STAGE-B-S6-2` | `rbr_sse_non4gb:0x004b7d10` | `CRallyIncidentSnd` clears/stops `CDXSpeech` and formats `"audio\\speech\\RallyIncident\\%s\\snd_chopper.wav"` into a stack buffer, then returns without ever calling `CDXSpeech::Enqueue`, leaving `snd_chopper.wav` silent in retail 1.02 SSE. | None (missing spectator-incident callout). | **Fixed in Phase 6 (`bb5e39e`):** `StageEvent::IncidentSpeech(SpectatorChopper)` purges stale pacenotes and plays localized `snd_chopper.wav` on spectator-zone hits (suppressed in Replay mode). |
| `STAGE-B-S6-3` | `RBRHUD.dll:0x102cae1b`, `0x103409fb` | RSF `RBRHUD` ships one extensionless fix file (`car_fixes/Opel_Ascona_400/Opel_Ascona_400`) skipped by `RBRHUD.dll`'s strict `.ini` check, two malformed `texture_migrations.ini` rects (`Audi_Sport_Quattro_internal.dds` #3 zero-height; `205-t16_e1_internal.dds` #2 inverted) skipped by D3D9 `StretchRect`, and `BeamNG.element` `damagecalcmode = 84` falling through `1..=5` to default white. | None (kept faithful to retail `RBRHUD.dll` in `rbr-formats`/`rbr-render`). | Optional Stage B enhancements: apply extensionless `Opel_Ascona_400` glass fix, add birdstrike windscreen feather/smudge decal, or render a 3D flyover helicopter during TV Replay Helicopter cams. |

---

## Category 2/3 (Optional Stage B `FidelityMode`) — Original-Game Gameplay Bugs Kept Faithful in Stage A

| ID | Binary `(artifact_id, va)` | Observed Retail Gameplay Bug | Kept Faithful in Stage A? | Proposed `FidelityMode` Option |
| --- | --- | --- | --- | --- |
| `STAGE-B-S4-1` | `rbr_sse_non4gb:0x00576710` | `addss`/`subss` `f32` rounding (`f32(1.0 + dt) - dt = 0.99999994 < 1.0`) can trigger consecutive-frame double outside-assistance penalty on NGP 11/12/12/13-step frame batches. | Yes (`crates/rbr-gameplay/src/stage_loop.rs` mirrors retail `f32` `outside_assistance_age_s` arithmetic under `FidelityMode::AuthenticNgp75`, default). | **Implemented (`62ec40e`, merged `ce23992`):** opt-in `FidelityMode::StageBEnhanced` enables strict one-shot outside-assistance debounce latch (`[5] CONTROLS` Row `15`, persisted under `[FIDELITY]` in `controls.ini`). |
| `STAGE-B-S2-1` | `rbr_sse_non4gb:0x0053aef0` | `CWheel::UpdateKnuckleAngVelLocal` omits an `is_steered` guard when adding `rack_vel * (inv_arm / inv_rack)` along `strut_axis_vf`, causing unsteered rear toe links (`\|inv_rack\| > 0.001`) to inject phantom steering-rate wheel gyroscopic precession torque during active steering (nearly doubling front steer gyro kick on rear-steer cars like `c_xsara` and canceling ~85% on front-steer cars like `m_lancer`). | Yes (`crates/rbr-physics/src/vehicle.rs` matches retail `0x0053aef0` + `0x0053afb0` unconditionally under `FidelityMode::AuthenticNgp75`, default). | **Implemented (`171bf6b`):** opt-in `FidelityMode::StageBEnhanced` (`fixes_rear_wheel_gyro_steer_rate()`) gates steering-rate wheel gyro coupling strictly to `wcfg.is_steered`. |
| `STAGE-B-S4-2` | `rbr_sse_non4gb:0x00573d90` | Retail `CHUD+0x140` accumulates elapsed driving time and penalties in a single `f32` (`addss`), drifting vs. exact wall-clock time on long stages (e.g. `-29 ms` at 5 min, up to `+2.45 s` at 30 min @ 60 Hz / `-5.92 s` @ 300 Hz). | Yes (`crates/rbr-gameplay/src/stage_loop.rs` matches single-`f32` `CHUD+0x140` bit-for-bit at 0 ULP under `FidelityMode::AuthenticNgp75`, default). | **Implemented (`171bf6b`):** opt-in `FidelityMode::StageBEnhanced` (`uses_f64_stage_clock()`) accumulates stage driving time in `f64` (`<0.1 ms` drift across 30 min). |
| `STAGE-B-S2-2` | `rbr_sse_non4gb:0x004edee0` (`0x004edf66`) | `CCarDamageHandler::AccumulateDeformZone` evaluates its neighbor-propagation loop as `changed = changed || UpdateZone(nb, ...)` with C++ short-circuit `||`: whenever the primary zone (or an earlier neighbor) exceeds its previous `deform_raw`, remaining deform neighbors are skipped on that hit. | Yes (`crates/rbr-physics/src/damage_graph.rs::accumulate_deform_zone` mirrors the exact retail short-circuit `||` at `0x004edf66` by default when `VehicleDamageState::stage_b_deform_propagate_all == false`). | **Hook implemented (`57920ba`):** setting `VehicleDamageState::stage_b_deform_propagate_all = true` propagates deformation impulses to all outgoing deform neighbors without short-circuiting (wire to `FidelityMode::StageBEnhanced` when desired). |
| `STAGE-B-S2-3` | `rbr_sse_non4gb:0x0050e470`, `rbr_sse_non4gb:0x0051845e` | Retail turbo Anti-Lag System (ALS) computes backfire pops (`0x0050e520`) and audible exhaust bangs only, without injecting thermal/enthalpy energy into the pre-turbine `exhaust_chamber` (`0x0051845e`) to keep the turbocharger spooled off-throttle. | Yes (`crates/rbr-physics/src/drivetrain.rs` keeps retail ALS purely acoustic/visual backfire pops without synthetic off-throttle `exhaust_chamber` enthalpy injection). | Optional `FidelityMode` enhancement: inject configurable off-throttle ALS enthalpy into `exhaust_chamber` when `als_active` fires. |
