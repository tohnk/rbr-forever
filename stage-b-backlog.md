# RSF RBR Reconstruction — Stage B Retail-Bug Backlog

Updated: 2026-12-04  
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
| *(none recorded yet)* | — | — | — | — |

---

## Category 2/3 (Optional Stage B `FidelityMode`) — Original-Game Gameplay Bugs Kept Faithful in Stage A

| ID | Binary `(artifact_id, va)` | Observed Retail Gameplay Bug | Kept Faithful in Stage A? | Proposed `FidelityMode` Option |
| --- | --- | --- | --- | --- |
| `STAGE-B-S4-1` | `rbr_sse_non4gb:0x00576710` | `addss`/`subss` `f32` rounding (`f32(1.0 + dt) - dt = 0.99999994 < 1.0`) can trigger consecutive-frame double outside-assistance penalty on NGP 11/12/12/13-step frame batches. | Yes (`crates/rbr-gameplay/src/stage_loop.rs` mirrors retail `f32` `outside_assistance_age_s` arithmetic under `FidelityMode::AuthenticNgp75`, default). | **Implemented (`62ec40e`, merged `ce23992`):** opt-in `FidelityMode::StageBEnhanced` enables strict one-shot outside-assistance debounce latch (`[5] CONTROLS` Row `15`, persisted under `[FIDELITY]` in `controls.ini`). |
