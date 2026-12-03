# RSF RBR Reconstruction — Plan & Roadmap (`rbr fast`)

Updated: 2026-12-03  
Engineering & RE Workflow: [workflow.md](workflow.md) · Fast `/swarm` Workflow: [swarm-workflow.md](swarm-workflow.md) · Deferred-to-Audit Queue: [deferred-to-audit.md](deferred-to-audit.md) · Completed Phases 1–4 Archive: [plan-archive.md](plan-archive.md) · Audit Archive: [audit-archive.md](audit-archive.md) · Stage B Retail-Bug Backlog: [stage-b-backlog.md](stage-b-backlog.md)

---

## Long-Term Goal

Build a native, from-scratch Rust + `wgpu` reimplementation of **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting macOS (Apple Silicon / Metal), Linux (Vulkan), and Windows, driven directly by user-supplied game files under `out/rbr_game/`.

**Out of scope:** RSF online servers/anti-cheat and RSF-encrypted stages.

**Held-out oracle policy:** `out/ref/rerbr/` remains strictly quarantined with **no fixed unlock point** unless explicitly unlocked by the user. Do not read, list, grep, inspect, or run CodeQL against `out/ref/rerbr/`.

---

## Operating Model (`rbr fast`)

This copy prioritizes **high-velocity development with Antigravity `/swarm`** over multi-round cross-model GPT review loops (separate audit passes can be run later):

- **Single active branch at a time:** Branch off `main` for the current slice, merge back with `--no-ff` once green, and delete the branch.
- **`/swarm` execution patterns:** See [swarm-workflow.md](swarm-workflow.md) for **Pattern B** (scaled read-only `inherit` investigators → single implementer) and **Pattern C** (hybrid parallel discovery → frozen contracts → disjoint `share` implementation + coordinator glue), plus the trial comparison log.
- **Fix all in-scope bugs at end of round (no queueing):** Every real bug surfaced in the active slice during discovery, implementation, or verification (High, Medium, and Low) is fixed before merging the round to `main`. Reserve [deferred-to-audit.md](deferred-to-audit.md) strictly for cross-branch handoffs belonging to another upcoming crate/branch or explicitly user-deferred items.
- **Lightweight Merge Gate (before merging each branch into `main`):**
  - `cargo test --workspace --release` (`0` failures)
  - `cargo clippy --workspace --all-targets -- -D warnings` (`0` warnings)
  - `cargo build --release -p rbr-viewer`
  - `python3 -B analysis/tools/build_map.py` (whenever `analysis/knowledge/` changes)
- **Full verification toolset (available on demand / for later audit passes):** `clippy`, `rust-analyzer`, `Miri`, `Kani`, `proptest`, `cargo-fuzz` (`out/fuzz_*`), `CodeQL` (`analysis/tools/build_codeql_map.py`), `Unicorn` (`out/unicorn_*`), `REA / Ghidra` (`rea` MCP + `analysis/recovery/index.sqlite`), `clangd`, `ASan/UBSan`, and `lldb` (user-requested only).

---

## Phase 5 Roadmap — Post–Phase 4 Correctness & Binary-Fidelity Verification

Verify and polish the remaining crates against the original game binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5 rev 779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`) and move directly into feature/polish work:

| Section | Target Crates / Scope | Primary Oracles | Status |
| --- | --- | --- | --- |
| **0. Baseline & 2-Way CodeQL Refresh** | Phase 4 Pillar 4 verified, committed & tagged `phase-4-complete` (`c5df23f`) on `main`; refresh 2-way CodeQL map (`ours.sqlite` ↔ `index.sqlite`). | Full workspace release tests (`125/125`), Clippy (`0` warnings), `build_map.py` (`426` symbols, `0` unresolved), `build_codeql_map.py` | done |
| **1. `rbr-formats`** | All 27 format/parser modules (30 `.rs` files; high priority: `fmod_studio.rs`, `btb.rs`, `col.rs`, `lbs.rs`, `ini.rs`, `sgc.rs`, `sgs.rs`, `sga.rs`, `bnk.rs`, `xfile.rs`, `replay.rs`, `profile.rs`). | Corpus-seeded `cargo-fuzz` from `out/rbr_game/` (10/10 targets clean, ~2.93M execs) + Miri (`39/39`) + sign-off (`f2039ba`, `142/142` workspace tests, `0` Clippy warnings, `GAP-RPL-V8-DAMAGE-TREE` tracked) | done |
| **2a. `rbr-physics` (Tyres, Surfaces, Suspension)** | `tyre.rs`, `surface.rs`, `car_config.rs`, `rbr-formats/src/setup.rs`, `vehicle.rs` strut/wheel contact integration | Live-crate Unicorn x86-32 differential (`0/3,008` `RBR!0x005334d0`, `0/784` `NGP!0x10059fe0+RBR!0x0052e090`, `0/64` `NGP!0x100599d0`) + `proptest` symmetry/finiteness/bounds (`734d09a`, `159/159` workspace tests, `0` Clippy warnings) | done |
| **2b. `rbr-physics` (Drivetrain, Thermal, Damage)** | `drivetrain.rs`, turbo/ALS, active diffs, brakes, thermal ODEs, wear/hydrolock/punctures, Service Park damage channels, setup validation/parity, and `rbr-viewer` Garage live-apply/load/save/surface-gating parity | Unicorn x86-32 differential (`504/504`, `0` mismatches across 5 suites) + Kani (`2/2`) + Miri + `proptest` (`e06a6d3`, merged `b0f16bd`, `192/192` workspace tests, `0` Clippy warnings) | done |
| **2c. `rbr-physics` (Collision, Props, Vehicle Tick)** | `collision.rs`, `body_collision.rs`, `vehicle.rs`, `car_config.rs`, KSH breakable props, replay/render/viewer caller wiring | Unicorn x86-32 differential (`480/480`, `0` mismatches across 6 suites) + `proptest` (`685cd7e`, merged `fee59a2`, `240/240` workspace tests, `0` Clippy warnings, `build_map.py` `426` symbols / `0` unresolved) | done |
| **3. `rbr-audio`** | `decoder.rs`, `dsp.rs`, `engine_synth.rs`, `fmod_synth.rs`, `mixer.rs`, `lib.rs` (+ `rbr-formats`/`rbr-gameplay`/`rbr-viewer` audio wiring) | 57-bank / 342-discrete-graph census, `NgpFmodDaemon.exe` `0x14000a4f0` camera-pause parity, `rt_zero_alloc` (`7/7`), Kani (`6/6`), Miri (`6/6`), `section3_audit_invariants` (`32/32`) (`7aabc70`, merged `bfde04f`, `291/291` workspace tests, `0` Clippy warnings) | done |
| **4. `rbr-gameplay`** | `stage_loop.rs`, `rally.rs`, `school.rs`, `pacenotes.rs`, `deterministic_replay.rs`, `replay_session.rs`, `telemetry.rs`, `driveline.rs`, `tv_camera.rs` (+ `rbr-formats`/`rbr-physics`/`rbr-viewer` wiring) | Outer Rounds 1 & 2 (`G1-1`–`G1-8`, `G2-1`–`G2-4`) + Outer Round 3 0-ticket sweep (`2d27326`, merged `b55cc3f`, `307/307` workspace release tests across 26 suites, `0` Clippy warnings, `build_map.py` `426` symbols / `0` unresolved) | done |
| **5. `rbr-render` & `rbr-viewer`** | **5a (`rbr-viewer`):** `input.rs`, `menu.rs`, `main.rs` (+ seams in `rbr-formats`/`rbr-gameplay`/`rbr-render`). **5b (`rbr-render`):** `renderer.rs`, `scene.rs`, `car_loader.rs`, `stage_loader.rs`, `btb_loader.rs`, `effects.rs`, `particle_atlas.rs`, `windscreen.rs`, `mirror.rs`, `live_world.rs`, `hud.rs`, `camera.rs`, `.wgsl` shaders | **5a done** (merged `006b1fd` from `s5/rbr-viewer` [32 fixes across `3292a00` + `a8fd103`, `FAST-S5-1` closed] + cleanup merge `0a421ef` from `fix/rbr-viewer-cleanup` [`9f5c785` + `a140ae7`, `FAST-S5V-1..3` closed, `344/344` workspace release tests, `0` Clippy warnings]); **5b (`rbr-render`) pending** (next branch, Pattern C trial) | 5a done / 5b pending |
| **6. Cross-Cutting Integration Pass** | Workspace-wide contracts & cleanup (including `rbr-inspect` CLI coverage) | Cross-crate units/handedness/telemetry/audio contract checks, multi-stage restart soak tests, Miri on `unsafe`/low-level byte paths, deferred item closure | pending |

---

## Policy for Original-Game Bugs vs. Faithful Quirks (Stage A vs. Stage B)

Keep **Stage A (1:1 faithful baseline)** cleanly separated from **Stage B (post-baseline improvements)** so fidelity remains measurable:

| Category | Scope | Stage A (1:1 Faithful Baseline) | Stage B (Post-Baseline) |
| --- | --- | --- | --- |
| **Cat. 1 — Our Implementation Bugs & Fidelity Gaps** | Bugs, state leaks, crashes, or behavioral/numerical mismatches introduced by our Rust code relative to the shipped binaries/assets. | **Fix in the same round (end-of-round sweep before merge; do not queue in-scope bugs).** | — |
| **Cat. 2 — Original-Game Gameplay/Physics Bugs & Quirks (Tier 2/3)** | Retail RBR/NGP 7.5 physics approximations, constants, format quirks, or unintended retail bugs that affect driving, setups, timing, or rules. | **Keep faithful 1:1** (log notable quirks in [stage-b-backlog.md](stage-b-backlog.md)). | Optional fixes gated behind an explicit `FidelityMode` flag (`AuthenticNgp75` stays default). |
| **Cat. 3a — Original-Game Crashes / UB / OOM / `NaN` (Tier 1 Boundary Safety)** | Inputs where the original C++ binary segfaults, hits UB, OOMs, or divides by zero into `NaN`/`Inf`. | **Guard safely at the boundary** while keeping 1:1 parity on valid inputs. | Revisit if richer UX/recovery is desired. |
| **Cat. 3b — Original-Game Non-Gameplay Glitches** | Non-crashing retail menu, UI, string, or cosmetic glitches without changing driving/physics/stage rules. | **Defer — keep faithful (or untouched) and log in [stage-b-backlog.md](stage-b-backlog.md)** with `(artifact_id, va)` and impact. | Fix freely on top of Stage A. |

- **Zero undocumented divergences:** Any intentional Stage A deviation from valid retail behavior should be tracked in `analysis/knowledge/divergences.jsonl` (none exist yet).

### Deferred Checkpoint — Held-Out `rerbr` Oracle & 3-Way CodeQL Audit
**Postponed (no fixed unlock point).** Keep `out/ref/rerbr/` quarantined unless explicitly unlocked by the user at a future milestone.
