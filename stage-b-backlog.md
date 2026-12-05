# RSF RBR Reconstruction — Stage B Retail-Bug Backlog

Updated: 2026-12-05  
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

---

## Category 2/3 (Optional Stage B `FidelityMode`) — Original-Game Gameplay Bugs Kept Faithful in Stage A

| ID | Binary `(artifact_id, va)` | Observed Retail Gameplay Bug | Kept Faithful in Stage A? | Proposed `FidelityMode` Option |
| --- | --- | --- | --- | --- |
| `STAGE-B-S4-1` | `rbr_sse_non4gb:0x00576710` | `addss`/`subss` `f32` rounding (`f32(1.0 + dt) - dt = 0.99999994 < 1.0`) can trigger consecutive-frame double outside-assistance penalty on NGP 11/12/12/13-step frame batches. | Yes (`crates/rbr-gameplay/src/stage_loop.rs` mirrors retail `f32` `outside_assistance_age_s` arithmetic under `FidelityMode::AuthenticNgp75`, default). | **Implemented (`62ec40e`, merged `ce23992`):** opt-in `FidelityMode::StageBEnhanced` enables strict one-shot outside-assistance debounce latch (`[5] CONTROLS` Row `15`, persisted under `[FIDELITY]` in `controls.ini`). |
