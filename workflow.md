# RSF RBR Reconstruction — Engineering & Reverse-Engineering Workflow

Updated: 2026-12-03  
Goals & Roadmap: [plan.md](plan.md) · Swarm Workflow: [swarm-workflow.md](swarm-workflow.md) · Deferred-to-Audit Queue: [deferred-to-audit.md](deferred-to-audit.md) · Implementation Archive (Phases 1–4): [plan-archive.md](plan-archive.md) · Audit Archive: [audit-archive.md](audit-archive.md)

This document defines the repeatable procedures, provenance conventions, SQLite map workflows, and verification gates followed across every phase and pillar of the reconstruction.

---

## 1. Core Reverse-Engineering Methodology

1. **Clean-room independent derivation first (strict `rerbr` quarantine):**
   - Query `analysis/recovery/index.sqlite` to enumerate target procedures, call graphs, and `NGP.dll` / `rbr_rx.dll` hooks for the active pillar.
   - Decompile the exact functions directly from our shipped binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5.779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`) via REA/Ghidra and inspect real RSF data (`physics.rbz`, `Physics/`, `AudioFMOD/`, stages) directly.
   - Export REA evidence bundles into `out/rea_bundles/<descriptive_name>.json` and always call `close_binary` when leaving a binary session.
   - **Do NOT read, grep, or inspect `out/ref/rerbr/` during active development pillars.** Never record forward-looking `rerbr` hints into `plan.md` or `analysis/knowledge/gaps.jsonl`.
2. **Implement and verify independently:**
   - Build clean, idiomatic Rust implementations in `crates/` backed by discriminating tests that verify real physical/structural/audio behavior against authentic RSF assets and would **fail** under the prior simplified model.
   - In `analysis/knowledge/claims.jsonl`, mark `rerbr_comparison` as `"deferred (holdout oracle)"` for clean-room pillars while `out/ref/rerbr/` remains quarantined.
   - Use the **2-way** CodeQL → SQLite self-audit (`analysis/recovery/index.sqlite` ↔ `out/codeql/ours.sqlite`) during active phases to uncover unmapped binary hooks, unparsed `.lsp`/`.ini` keys, and unanchored heuristics without ever consulting `out/ref/rerbr/`.
3. **Held-out `rerbr` oracle audit (postponed — no fixed unlock point):**
   - `out/ref/rerbr/` stays strictly quarantined across active phases with **no fixed unlock point**. At major milestone boundaries, evaluate with the user whether the clean-room reconstruction is mature enough to unlock `rerbr` for a 3-way comparison or whether quarantine should continue.
   - Only when explicitly authorized by the user, unlock read-only `out/ref/rerbr/` to run the 3-way CodeQL → SQLite diff (`index.sqlite` ↔ `ours.sqlite` ↔ `rerbr.sqlite`) plus targeted behavioral verification against our shipped binaries.

---

## 2. Workspace Hygiene & Read-Only Boundaries

- **Strictly read-only inputs (never modify):**
  - `rsf_installer_files/`
  - `out/rbr_game/`
  - `out/rbr_binaries/`
  - `out/ref/rerbr/` (**quarantined holdout oracle — no fixed unlock point** — do not read, list, grep, or run CodeQL against it during active development; only inspect or extract from it once the user explicitly authorizes unlocking the oracle at a future milestone, always passing an external `CARGO_TARGET_DIR` under `out/codeql/`)
  - Prior reference repositories (`/Volumes/Extreme/opencode/nba 2k14`, `/Volumes/Extreme/opencode/ATS`)
- **Generated / temporary outputs stay under ignored paths:**
  - `out/` (evidence bundles, CodeQL databases/targets, headless renders, temporary replays/logs)
  - `target/`, `analysis/ghidra/`, `analysis/cache/`
- **Scope boundary:** Offline driving, hotlaps, classic + BTB/RX stages, NGP 7.5 physics, audio, pacenotes, HUD, replays/ghosts, and launcher UI only. RSF online servers/anti-cheat and RSF-encrypted stages remain out of scope.

---

## 3. Maintaining the Binary SQLite Recovery Map

The canonical binary knowledge graph lives in `analysis/recovery/index.sqlite`, built deterministically from REA bundles, static probes, and git-tracked JSONL files under `analysis/knowledge/` via:

```bash
python3 analysis/tools/build_map.py
```

For every completed pillar, update the curated knowledge files before rebuilding:

1. **`analysis/knowledge/symbols.jsonl` (Binary Function Enrichment):**
   - One JSON object per recovered/decompiled binary procedure:
     ```json
     {"artifact_id": "ngp_dll", "va": "0x1004e3d0", "name": "ngp_init_144_surface_materials", "subsystem_id": "physics_ngp", "decompile_status": "ok", "coverage_level": "L4", "impl_refs": ["crates/rbr-physics/src/surface.rs::extract_ngp_dll_materials"], "notes": "Overwrites 144 rev-779 surface materials at stage init."}
     ```
   - `build_map.py` applies `symbols.jsonl` onto `functions` (updating `name`, `subsystem_id`, `decompile_status`, `coverage_level`, and `notes`), validates that every `(artifact_id, va)` exists in `functions` (failing loudly on stale/typo VAs), records `impl_refs` in notes/FTS, and indexes named symbols in `knowledge_fts`.
   - Coverage scale: `L0` raw discovery → `L1` identified role → `L2` partially decompiled → `L3` fully decompiled/modeled → `L4` verified by supported claim & tests (`G` = tracked open/narrowed gap).
2. **`analysis/knowledge/claims.jsonl`:**
   - Append a curated claim summarizing verified mechanics, predictions, `rerbr_comparison` (`"deferred (holdout oracle)"` while `out/ref/rerbr/` remains quarantined; only populated if the user unlocks the oracle at a future milestone), limitations, `subjects`, and `rests_on` links (every referenced `function`, `binary_hook`, `pe_import`, `pe_export`, `asset_format`, or `file` must resolve).
3. **`analysis/knowledge/gaps.jsonl`:**
   - Narrow or close resolved gaps and add any newly uncovered unknowns with concrete `next_check` actions. Never place forward-looking `rerbr` implementation hints into open/narrowed gaps.
4. **Rebuild invariants:** `build_map.py` must pass `PRAGMA foreign_key_check`, `PRAGMA integrity_check`, ontology completeness checks, and report **`Unresolved claim_support links: 0`**.

---

## 4. Rust Source Provenance Convention

To keep our idiomatic Rust architecture cleanly joinable to the binary map (where one Rust function often consolidates multiple x86 routines), annotate implementing modules/functions with machine-readable doc-comment tags:

```rust
/// Provenance: rbr_sse_non4gb:0x00535310, rbr_sse_non4gb:0x005334d0, ngp_dll:0x1005b520
```

- Use canonical `artifact_id` names from `analysis/recovery/index.sqlite` (`rbr_sse_non4gb`, `ngp_dll`, `hedgehog3d_dll`, `locomotion_dll`, `rbr_rx_dll`, `ngpfmod_daemon_x64`, `fmod_dll_x64`, `pacenote_dll`, `rbrhud_dll`, `rbrcontrols_dll`) and lowercase hex VAs (`0x00535310`, `0x1005b520`, `0x1400085a0`).
- Where a routine is an intentional temporary simplification rather than a binary port, tag it explicitly (`/// Provenance: heuristic — deferred to <pillar>`).

---

## 5. Automated Reverse-Direction CodeQL → SQLite Audit (2-Way Self-Audit & Future 3-Way Diff)

Use the locally installed CodeQL Rust toolchain (`codeql` + `codeql/rust-all`) in two cleanly separated modes:

- **2-Way Self-Audit (Active Development — Zero `rerbr` Access):** extract `out/codeql/ours.sqlite` from `crates/` only and diff it against `analysis/recovery/index.sqlite` to find unmapped binary hooks, unparsed `.lsp`/`.ini` keys, and unanchored heuristics.
- **One-Way Anti-Circularity Invariant:** truth flows strictly one-way (`shipped binaries & game assets → index.sqlite` and `shipped binaries → Rust implementation → ours.sqlite`). Never edit `index.sqlite` (`symbols.jsonl`, `claims.jsonl`, `gaps.jsonl`) to mirror `ours.sqlite`, never add `Provenance:` tags without first decompiling and verifying the exact binary routine, and document Win32/D3D9/DirectSound-only hooks honestly as non-native dispositions rather than fabricating Rust anchors. Run CodeQL at pillar boundaries (gap discovery at start, closure verification at end), not as a score to game.
- **3-Way Oracle Audit (Deferred — Only When User Authorizes Unlocking `rerbr`):** extract `out/codeql/rerbr.sqlite` from read-only `out/ref/rerbr/` using identical `.ql` queries and run the full 3-way comparison (`index.sqlite` ↔ `ours.sqlite` ↔ `rerbr.sqlite`).

1. **Extract CodeQL Databases (read-only on sources):**
   - **Active (2-way):** build `out/codeql/ours-db` from `crates/` (with `CARGO_TARGET_DIR=out/codeql/ours-target`).
   - **Deferred (only when unlocked):** build `out/codeql/rerbr-db` from `out/ref/rerbr/` (with `CARGO_TARGET_DIR=out/codeql/rerbr-target`, leaving `out/ref/rerbr/` completely untouched).
2. **Export Equivalent SQLite Schemas (`out/codeql/ours.sqlite`, and later `out/codeql/rerbr.sqlite`):**
   - Run identical `.ql` export queries against the extracted database(s) to materialize:
     - `crates`, `modules`, `types` (structs/enums/fields), `functions` (symbol, file, line span, visibility),
     - `call_edges` (caller → callee),
     - `string_keys` (`.lsp` / `.ini` / FMOD / format string literals per function),
     - `numeric_constants` (non-trivial float/int domain constants per function),
     - `va_anchors` (`Provenance:` tags extracted from our Rust comments/docs; `ports.csv` + hex VA doc comments when auditing `rerbr`).
3. **Run SQLite Diff Queries:**
   - **2-Way (`index.sqlite` ↔ `ours.sqlite` — always allowed):**
     - **Binary → Ours (hook/procedure coverage):** every `binary_hooks` handler (`NGP.dll`, `rbr_rx.dll`) and patched `RichardBurnsRally_SSE.exe` target without an implementing `va_anchor` in `ours.sqlite` or explicit non-native disposition in `symbols.jsonl`.
     - **Ours → Binary (provenance audit):** every physics/format/audio function in `ours.sqlite` lacking a `va_anchor` (separating verified binary ports from heuristics).
   - **3-Way (`ours.sqlite` ↔ `rerbr.sqlite` — deferred until oracle unlock):**
     - Set differences on `.lsp` / `.ini` `string_keys`, domain `numeric_constants`, and anchored `(artifact_id, entry_va)` coverage per subsystem.
   - Note: static CodeQL diffs establish **structural coverage and provenance**; **behavioral fidelity** (signs, formulas, numerical stability) is established by our discriminating test suites.

---

## 6. Per-Pillar & Per-Section Verification Gate

A pillar or Phase 5 audit section is complete only when all of the following pass:

1. **Discriminating Tests & Mandatory Tooling:** New tests exercise the real mechanics against authentic RSF assets / binaries and fail without the fix. Use installed verification tools (`clippy`, `rust-analyzer`, `Miri`, `Kani`, `proptest`, `cargo-fuzz` under `out/fuzz_*`, `Unicorn` under `out/unicorn_*`, `CodeQL`, `REA / Ghidra`) whenever they can decide or stress-test a claim; never invoke `lldb` or interactive process-control debuggers autonomously unless explicitly requested by the user.
2. **Full Test Suite:** `cargo test --workspace --release` passes with `0` failures across all workspace crates.
3. **Release Build:** `cargo build --release -p rbr-viewer` compiles cleanly.
4. **SQLite Recovery Map:** When binary knowledge changes, update `symbols.jsonl`, `claims.jsonl`, and `gaps.jsonl` and verify `python3 analysis/tools/build_map.py` succeeds with `0` unresolved `claim_support` links.
5. **Mandatory Rust Clippy:** `cargo clippy --workspace --all-targets -- -D warnings` passes with **zero warnings** across all workspace crates.
6. **Clean Archive Separation:** Record completed implementation milestones in [plan-archive.md](plan-archive.md), completed Phase 5 audit passes in [audit-archive.md](audit-archive.md) (never mix audit logs into `plan-archive.md`), and strictly cross-branch/explicitly user-deferred handoffs in [deferred-to-audit.md](deferred-to-audit.md). Fix all in-scope bugs surfaced during a round before merging; see [swarm-workflow.md](swarm-workflow.md).
