# RSF RBR Reconstruction — Audit Archive

Updated: 2026-11-25  
Active plan: [plan.md](plan.md) · Implementation archive (Phases 1–4): [plan-archive.md](plan-archive.md) · Core RE workflow: [workflow.md](workflow.md) · Auditor workflow: [reviewer-workflow.md](reviewer-workflow.md)

---

Lightweight ledger of completed audit passes (which crates/modules were audited, at which merge commit, with which verification oracles, and any deferred gap/divergence IDs). Individual bug fixes and regression tests live in git history and the workspace test suites rather than here.

## Phase 5 — Post–Phase 4 Correctness & Binary-Fidelity Audits

| Pass / Section | Scope (Crates / Modules) | Closed At | Auditor & Oracles Run | Deferred / Divergences |
| --- | --- | --- | --- | --- |
| **Section 0 — Baseline & 2-Way CodeQL Refresh** | Workspace Phase 4 baseline + 2-way CodeQL map (`ours.sqlite` ↔ `index.sqlite`) | `c5df23f` / `b79a5f4` (2026-11-24) | `cargo test --workspace --release` (`125/125`), `clippy` (`0`), `build_map.py` (`426` symbols, `0` unresolved), `build_codeql_map.py` | — |
| **Section 1 — `rbr-formats`** | All 27 format/parser modules (30 `.rs` files in `crates/rbr-formats/`) + `.rpl`/replay/ghost viewer wiring (`crates/rbr-viewer/src/{main,menu}.rs`) | `f2039ba` (2026-11-25) | `openai/gpt-6.2-sol#max` (initial audit + 2 rounds + 4-round sign-off, 0 filter errors); `cargo-fuzz` (10/10 targets clean, ~2.93M execs, corpus-seeded from `out/rbr_game/`), `Miri` (`39/39` unit tests), `cargo test --workspace --release` (`142/142`), `clippy` (`0`), `build_map.py` (`0` unresolved) | `GAP-RPL-V8-DAMAGE-TREE` |
| **Section 2a — `rbr-physics` (Tyres, Surfaces, Suspension, Car Config)** | `crates/rbr-physics/src/{tyre,surface,car_config}.rs` + `crates/rbr-formats/src/setup.rs` + `vehicle.rs` strut/wheel contact integration (`section2a_audit_invariants.rs`) | `734d09a` (2026-11-25) | `openai/gpt-6.2-sol#max` (initial audit + 4 verification rounds, 350+ tool calls; R4 stress probe + 64-case `NGP!0x100599d0` native oracle: `0/64` mismatches); live-crate Unicorn (`0/3,008` `RBR!0x005334d0`, `0/784` `NGP!0x10059fe0+RBR!0x0052e090`), `proptest` symmetry/finiteness/bounds, `cargo test --workspace --release` (`159/159`), `clippy` (`0`), `build_map.py` (`0` unresolved) | — |
| **Section 2b — `rbr-physics` (Drivetrain, Thermal, Damage) & Garage/Surface Gating** | `crates/rbr-physics/src/{drivetrain,car_config,vehicle,collision,body_collision,surface,tyre,lib}.rs` + `crates/rbr-formats/src/{setup,btb,vfs}.rs` + `crates/rbr-gameplay/src/rally.rs` + `crates/rbr-viewer/src/{menu,main}.rs` (`section2b_audit_invariants.rs`) | `b0f16bd` (2026-11-25) | `openai/gpt-6.2-sol#max` (signed off at `e06a6d3`, session `ses_debbdd23effenXrD18LLAiDHlE`); Unicorn x86-32 differential (`504/504`, `0` mismatches across 5 suites), Kani (`2/2` standalone proofs), Miri (4 CoreFoundation allocation-failure paths), simulated non-Unix `-D warnings` check (`0`), atomic Garage redraw check (`0` VFS opens), `proptest` (`29/29` in `section2b_audit_invariants.rs`), `cargo test --workspace --release` (`192/192`), `clippy` (`0`), `build_map.py` (`426` symbols, `0` unresolved) | — |
