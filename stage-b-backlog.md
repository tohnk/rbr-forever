# RSF RBR Reconstruction — Stage B Retail-Bug Backlog

Updated: 2026-12-01  
Active plan: [plan.md](plan.md) · Auditor workflow: [reviewer-workflow.md](reviewer-workflow.md) · Audit archive: [audit-archive.md](audit-archive.md)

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
| *(none recorded yet)* | — | — | — | — |
