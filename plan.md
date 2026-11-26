# RSF RBR Reconstruction — Plan & Roadmap

Updated: 2026-11-26  
Procedures, RE Methodology & Verification Gates: [workflow.md](workflow.md) · Auditor Workflow: [reviewer-workflow.md](reviewer-workflow.md) · Completed Phases 1–4 Archive: [plan-archive.md](plan-archive.md) · Audit Archive: [audit-archive.md](audit-archive.md)

---

## Long-Term Goal

Build a native, from-scratch Rust + `wgpu` reimplementation of **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting macOS (Apple Silicon / Metal), Linux (Vulkan), and Windows, driven directly by user-supplied game files under `out/rbr_game/`.

**Out of scope:** RSF online servers/anti-cheat and RSF-encrypted stages.

**Held-out oracle policy:** `out/ref/rerbr/` remains strictly quarantined with **no fixed unlock point**. Neither Neon nor the sandboxed GPT-6.2 Sol auditor may read, list, grep, inspect, or run CodeQL against `out/ref/rerbr/` (enforced at both policy and macOS Seatbelt kernel levels for the auditor).

---

## Phase 5 Roadmap — Post–Phase 4 Adversarial Verification & Bug-Hunting

Systematically audit every crate bottom-up for bugs, crashes/OOMs/UB, state leaks, and behavioral/numerical fidelity against the original game binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5 rev 779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`) — pairing **Neon** (driver, triager, implementer) with **GPT-6.2 Sol** inside the isolated `scripts/opencode-sandbox` (adversarial correctness verifier and bug hunter), grounded strictly in verifiable evidence and deterministic oracles.

### Operating Model & Epistemic Standard
- **Roles:** Neon drives the sandboxed GPT-6.2 Sol session, runs harnesses, triages findings, owns all code/test/doc/harness changes and git branches, and interacts directly with the user. GPT-6.2 Sol audits read-only (`crates/`, `analysis/recovery/index.sqlite`, shipped binaries via `rea` MCP, `cargo test --locked`) with temporary scratch restricted to `out/opencode-sandbox/scratch/`.
- **Evidence grounds truth:** Neither blind trust nor performative skepticism — every claim requires checkable evidence (file/line, binary VA, test, fuzzer crash, Unicorn differential trace, CodeQL query, or Miri output). Unsupported claims are not accepted; unchecked evidence is verified directly; conflicting claims are resolved by the smallest deterministic check.
- **Verification tools are mandatory where applicable:** Whenever an installed tool can decide or stress-test a claim, using it is **mandatory** instead of hand-reasoning (do not settle for `Inferred` when a tool can verify or falsify it). Always report coverage (what was exercised, bounded, or skipped). Full workspace verification toolset: `clippy` (`cargo clippy --workspace --all-targets -- -D warnings`), `rust-analyzer` (`rust-analyzer diagnostics .`), `Miri` (`cargo +nightly miri test <filter>`), `Kani` (`cargo kani`), `proptest` (`cargo test` crate `dev-dependency`), `cargo-fuzz` (`cargo +nightly fuzz run <target>` in `fuzz/` crates), `CodeQL` (`analysis/tools/build_codeql_map.py` + `analysis/codeql/`), `Unicorn` (x86-32 leaf differential fuzzing), `REA / Ghidra` (`rea` MCP + `index.sqlite`), `clangd` (`clangd --check=<file>`), `ASan/UBSan`, and `lldb` (`lldb ./out/<name>`).
- **Seed with 2-way CodeQL:** Refresh `analysis/tools/build_codeql_map.py` and `analysis/tools/graph_triage.py` (`analysis/recovery/index.sqlite` ↔ `out/codeql/ours.sqlite`) before starting Section 1 so audits hunt from binary ground truth.

### Bottom-Up Audit Sections & Oracles

| Section | Target Crates / Scope | Primary Oracles | Status |
| --- | --- | --- | --- |
| **0. Baseline & 2-Way CodeQL Refresh** | Phase 4 Pillar 4 verified, committed & tagged `phase-4-complete` (`c5df23f`) on `main`; refresh 2-way CodeQL map (`ours.sqlite` ↔ `index.sqlite`). | Full workspace release tests (`125/125`), Clippy (`0` warnings), `build_map.py` (`426` symbols, `0` unresolved), `build_codeql_map.py` | done |
| **1. `rbr-formats`** | All 27 format/parser modules (30 `.rs` files; high priority: `fmod_studio.rs`, `btb.rs`, `col.rs`, `lbs.rs`, `ini.rs`, `sgc.rs`, `sgs.rs`, `sga.rs`, `bnk.rs`, `xfile.rs`, `replay.rs`, `profile.rs`). | Corpus-seeded `cargo-fuzz` from `out/rbr_game/` (10/10 targets clean, ~2.93M execs) + Miri (`39/39`) + GPT-6.2 Sol audit & clean sign-off (`f2039ba`, 4 sign-off rounds / 0 filter errors, `142/142` workspace tests, `0` Clippy warnings, `GAP-RPL-V8-DAMAGE-TREE` tracked) | done |
| **2a. `rbr-physics` (Tyres, Surfaces, Suspension)** | `tyre.rs`, `surface.rs`, `car_config.rs`, `rbr-formats/src/setup.rs`, `vehicle.rs` strut/wheel contact integration | Live-crate Unicorn x86-32 differential (`0/3,008` `RBR!0x005334d0`, `0/784` `NGP!0x10059fe0+RBR!0x0052e090`, `0/64` `NGP!0x100599d0`) + `proptest` left/right symmetry, finiteness, bounds + GPT-6.2 Sol 4-round audit (`734d09a`, `159/159` workspace tests, `0` Clippy warnings) | done |
| **2b. `rbr-physics` (Drivetrain, Thermal, Damage)** | `drivetrain.rs`, turbo/ALS, active diffs, brakes, thermal ODEs, wear/hydrolock/punctures, Service Park damage channels, setup validation/parity, and `rbr-viewer` Garage live-apply/load/save/surface-gating parity | Unicorn x86-32 differential (`504/504`, `0` mismatches across 5 suites) + Kani (`2/2`) + Miri (CoreFoundation alloc-failure paths) + `proptest` (`section2b_audit_invariants.rs`) + GPT-6.2 Sol sign-off (`e06a6d3`, merged `b0f16bd`, `192/192` workspace tests, `0` Clippy warnings, `0` simulated non-Unix warnings, `0` VFS opens on redraw) | done |
| **2c. `rbr-physics` (Collision, Props, Vehicle Tick)** | `collision.rs`, `body_collision.rs`, `vehicle.rs`, `car_config.rs`, KSH breakable props, replay/render/viewer caller wiring | Unicorn x86-32 differential (`480/480`, `0` mismatches across 6 suites) + `proptest` (`section2c_audit_invariants.rs`) + GPT-6.2 Sol 25-round audit & sign-off (`685cd7e`, merged `fee59a2`, `240/240` workspace tests, `0` Clippy warnings, `build_map.py` `426` symbols / `0` unresolved) | done |
| **3. `rbr-audio`** | `decoder.rs`, `engine_synth.rs`, `fmod_synth.rs`, `mixer.rs`, `lib.rs` | Parameter-sweep DSP fuzzing (`rpm`, `load`, `turbo`, `distance`, `cone_angle`, rapid shifts, corrupt buffers), finite bounds, RT callback allocation audit, FMOD/reflection/Doppler verification | pending |
| **4. `rbr-gameplay`** | `stage_loop.rs`, `rally.rs`, `school.rs`, `pacenotes.rs`, `deterministic_replay.rs`, `replay_session.rs`, `telemetry.rs`, `driveline.rs`, `tv_camera.rs` | State-machine & restart-leak audit, replay determinism tests, jump-start/penalty/leaderboard/AI-bulletin/Rally School edge cases | pending |
| **5. `rbr-render` & `rbr-viewer`** | `renderer.rs`, `scene.rs`, `car_loader.rs`, `stage_loader.rs`, `btb_loader.rs`, `effects.rs`, `windscreen.rs`, `mirror.rs`, `live_world.rs`, `hud.rs`, `camera.rs`, `input.rs`, `menu.rs`, `main.rs` | Cross-crate coordinate/handedness/unit checks, GPU resource lifecycle, input/rebinding/pause/restart wiring, headless Metal render verification | pending |
| **6. Cross-Cutting Integration Pass** | Workspace-wide contracts & cleanup | Cross-crate units/handedness/telemetry/audio contract audit, multi-stage restart soak tests, Miri on `unsafe`/low-level byte paths, deferred item closure | pending |

### Per-Section Loop & Merge Gate
1. **Investigate read-only on `main`:** Run section tools/harnesses first (`build_codeql_map.py` slice, `cargo-fuzz`, `proptest`, Unicorn), then brief GPT-6.2 Sol with target files, relevant VAs from `index.sqlite`, tool outputs, and the `out/ref/rerbr/` quarantine rule.
2. **Triage (explicit falsifiable dispositions):**
   - **Must-Fix (blocks close):** Wrong physics/format/audio/gameplay fidelity, panic/OOM/UB, `NaN`/`Inf`, regression, broken invariant, restart state leak.
   - **Defer / Won't-Fix:** Pure style, speculative abstractions, unprofiled micro-optimizations.
   - Every finding is recorded as **Fixed** (with a discriminating test that fails without the fix), **Disproven** (code trace, binary VA, or tool output), or **Deferred** (tracked in `analysis/knowledge/gaps.jsonl`).
3. **Branch & Implement (Neon):** Branch off `main` (e.g., `audit/rbr-formats`, `audit/physics-tyre-surface`), keeping bugfixes separate from structural refactors and fuzz/Unicorn harnesses outside production crate dependencies (`fuzz/` or `tools/`).
4. **Bounded Review Loop (cap 2–3 rounds):** Send GPT `git diff main...HEAD`, prior dispositions, and tool outputs to verify Must-Fix closures, **blast radius / caller regressions**, and that each new test fails without the fix.
5. **Merge Gate (mandatory before merging each branch to `main`):**
   - `cargo test --workspace --release` (`0` failures)
   - `cargo build --release -p rbr-viewer`
   - `python3 analysis/tools/build_map.py` (`0` unresolved `claim_support` links; FK & integrity checks pass)
   - `cargo clippy --workspace --all-targets -- -D warnings` (`0` warnings)

### Policy for Original-Game Bugs vs. Faithful Quirks
Keep **Stage A (faithful baseline)** cleanly separated from **Stage B (post-baseline improvements)**:
- **Tier 1 (Always fix — engine/safety bugs):** Panics, OOMs, UB, div-by-zero/`NaN`/`Inf` blowups, resource leaks, stage-restart state leaks. Keep matching the binary on valid domain inputs; document only the degenerate-input guard.
- **Tier 2 (Keep faithful by default):** NGP 7.5 physics approximations/constants and format quirks that setups, lap times, handling feel, or community RSF/BTB mods depend on.
- **Tier 3 (Gray zone — surface to user first):** Unintended original bugs affecting gameplay; either keep faithful or gate behind an explicit `FidelityMode` flag (`AuthenticNgp75` default) so Unicorn parity stays intact.
- **Zero undocumented divergences:** Track every intentional deviation in `analysis/knowledge/divergences.jsonl` with original `(artifact_id, va)`, category, `AuthenticNgp75` applicability, and any Unicorn domain filter.

### Deferred Checkpoint — Held-Out `rerbr` Oracle & 3-Way CodeQL Audit
**Postponed (no fixed unlock point).** Keep `out/ref/rerbr/` quarantined throughout Phase 5 unless explicitly unlocked by the user at a future milestone.
