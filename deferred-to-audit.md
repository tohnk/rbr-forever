# RSF RBR Reconstruction — Deferred-to-Audit Queue (`rbr fast`)

Updated: 2026-12-03  
Active plan: [plan.md](plan.md) · Swarm workflow: [swarm-workflow.md](swarm-workflow.md) · Audit archive: [audit-archive.md](audit-archive.md) · Stage B backlog: [stage-b-backlog.md](stage-b-backlog.md)

---

## Purpose

Strictly scoped handoff ledger for **cross-branch items belonging to a different upcoming crate/branch** (or explicitly user-deferred items).

- **Do NOT queue in-scope bugs here:** All real bugs surfaced during regular work in the active crate/slice (High, Medium, and Low — whether spotted during discovery, implementation, or verification) are **fixed at the end of that same round before merging to `main`**.
- **This file (`deferred-to-audit.md`):** Cross-branch handoffs targeting another upcoming branch (plus legacy Trial 1 items `FAST-S5V-1..3` queued prior to the fix-in-round policy).
- **[audit-archive.md](audit-archive.md):** Completed audit passes and durable synthetic/out-of-domain `DEF-*` items.
- **[stage-b-backlog.md](stage-b-backlog.md):** Original-game retail quirks/glitches intentionally preserved in Stage A (1:1 baseline) and deferred to Stage B.

---

## Open Items

| ID | Date / Branch | Crate / Location | Deferred Item & Rationale | Target Audit / Pass | Status |
| --- | --- | --- | --- | --- | --- |
| `FAST-S5-1` | 2026-12-03 / `b55cc3f` | `crates/rbr-viewer/src/main.rs:82`, `crates/rbr-render/src/hud.rs:1305`, `crates/rbr-render/tests/headless_render.rs:1762` | Update stale pre-`G2-2` `"CALL FOR HELP (+5S)"` UI copy to reflect dynamic `OutsideAssistanceRule` (`+10S`/`+20S`/`+35S`); carried forward from Section 4 (`DEF-S4-3`). | Section 5 (`rbr-render` & `rbr-viewer`) | closed (`006b1fd`, `s5/rbr-viewer`) |
| `FAST-S5R-1` | 2026-12-03 / `006b1fd` | `crates/rbr-render/src/{camera,hud,live_world}.rs` | `rbr-render` internals deferred from Section 5a (`#8 D-1..D-4`): horizon-locked `Camera` ignoring car roll (`CarCameraDef::up`) and `<car>.ini` `Near` (`0.08..0.11` vs `NEAR_PLANE = 0.15`), `draw_minidash_cluster` ignoring `hud.minidash_layout`, `LiveWorldRenderer::update_light_flares` not attenuating flares by `headlight_damage[0/1]`, and `HudRenderer` hardcoding `MAX_HUD_QUADS = 4096` / drawing `hud` when `menu.is_some()`. | `s5/rbr-render` | open |
| `FAST-S5V-1` | 2026-12-03 / `006b1fd` | `crates/rbr-viewer/src/{menu,main}.rs` | Deferred menu/garage polish from Section 5a (`#6`): setup name/compound overwrite on `ApplyLiveSetup`, Garage row 13 / voice-pack / status truncation, uninstalled voice-pack fallback on profile switch, `CONDITIONS` indexing bounds, empty car catalog status messages, `replay_path_for_stage` slug collisions, `ApplyLiveControls` unnecessary `PaceNoteCatalog` reload, and `resolve_stage_base` path normalization. | Later `rbr-viewer` polish/audit | closed (`0a421ef`, `fix/rbr-viewer-cleanup`) |
| `FAST-S5V-2` | 2026-12-03 / `006b1fd` | `crates/rbr-viewer/src/{input,menu,main}.rs` | Deferred input/UX polish from Section 5a (`#7`): `MouseWheel` scrolling, Retina FreeFly mouse drag scaling, unused `input.ini` clutch/handbrake/combined invert flags, residual steer state across `trigger_full_restart`, hardcoded replay `KeyC`/mechanical-alert labels, UI SFX during `awaiting_rebind`, `mouse_dragging`/`last_cursor` reset, and silent CFH `>1.5 m/s` rejection notice. | Later `rbr-viewer` polish/audit | closed (`0a421ef`, `fix/rbr-viewer-cleanup`) |
| `FAST-S5V-3` | 2026-12-03 / `006b1fd` | `crates/rbr-viewer/src/main.rs` | Deferred CLI/replay polish from Section 5a (`#9` & `#16`): `--drive-test NaN` check, `rbr-viewer --menu` without `game_root`, replay window title update, car-only preview start marshals, `SpareTyre` banner overwrite during `Countdown`/`Finished`, `--drive-test` 13 ms step-0 offset, multi-panel single-frame detach SFX, empty interactive replay freeze & unused headless `AudioEngine` on `--replay --screenshot`, `resimulate_rpl_to_recording` raw `cli.car` bare-folder normalization (`main.rs:1175-1178`), and uncataloged `stage-<id>` `_M` fallback (`main.rs:1425`). | Later `rbr-viewer` polish/audit | closed (`0a421ef`, `fix/rbr-viewer-cleanup`) |
