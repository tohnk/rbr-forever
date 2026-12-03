# RSF RBR Reconstruction — Deferred-to-Audit Queue (`rbr fast`)

Updated: 2026-12-03  
Active plan: [plan.md](plan.md) · Swarm workflow: [swarm-workflow.md](swarm-workflow.md) · Audit archive: [audit-archive.md](audit-archive.md) · Stage B backlog: [stage-b-backlog.md](stage-b-backlog.md)

---

## Purpose

Lightweight parking lot for shortcuts, unverified edge cases, temporary simplifications, or non-blocking rough spots intentionally skipped during fast `/swarm` development so we keep momentum and revisit them in dedicated audit passes later.

- **This file (`deferred-to-audit.md`):** Open rough edges and shortcuts deferred during active fast development. Resolve or close entries during later audit passes (or graduate durable out-of-domain items to `DEF-*` in [audit-archive.md](audit-archive.md)).
- **[audit-archive.md](audit-archive.md):** Completed audit passes and durable post-audit `DEF-*` items.
- **[stage-b-backlog.md](stage-b-backlog.md):** Original-game retail quirks/glitches intentionally preserved in Stage A (1:1 baseline) and deferred to Stage B.

---

## Open Items

| ID | Date / Branch | Crate / Location | Deferred Item & Rationale | Target Audit / Pass | Status |
| --- | --- | --- | --- | --- | --- |
| `FAST-S5-1` | 2026-12-03 / `b55cc3f` | `crates/rbr-viewer/src/main.rs:82`, `crates/rbr-render/src/hud.rs:1305`, `crates/rbr-render/tests/headless_render.rs:1762` | Update stale pre-`G2-2` `"CALL FOR HELP (+5S)"` UI copy to reflect dynamic `OutsideAssistanceRule` (`+10S`/`+20S`/`+35S`); carried forward from Section 4 (`DEF-S4-3`). | Section 5 (`rbr-render` & `rbr-viewer`) | open |
