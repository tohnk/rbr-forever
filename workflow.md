# RSF RBR Reconstruction — Engineering & Reverse-Engineering Workflow

Updated: 2026-12-09  
Goals & Roadmap: [plan.md](plan.md) · Parity Roadmap: [parity-roadmap.md](parity-roadmap.md) · Swarm Workflow: [swarm-workflow.md](swarm-workflow.md) · Deferred-to-Audit Queue: [deferred-to-audit.md](deferred-to-audit.md) · Implementation Archive (Phases 1–4): [plan-archive.md](plan-archive.md) · Audit Archive: [audit-archive.md](audit-archive.md)

---

## 1. Core Reverse-Engineering Methodology

1. **Clean-room derivation & Binary-as-Ground-Truth loop (`out/ref/` — including `out/ref/rerbr/` and archived cross-oracle notes — strictly quarantined unless unlocked by the user):**
   - Treat `analysis/recovery/index.sqlite` as a **navigational atlas**, never as a substitute for the binaries: query it to enumerate target procedures, call graphs, RTTI vtables, `NGP.dll` / `rbr_rx.dll` hooks, and prior `claims.jsonl` / `gaps.jsonl` context.
   - Verify every load-bearing equation, constant, polarity, branch, and struct layout directly against the **shipped binaries** (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5.779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`) via `objdump -d -M intel` / raw PE bytes and REA/Ghidra decompilation, alongside real RSF assets (`physics.rbz`, `Physics/`, `AudioFMOD/`, stages).
   - **Map reconciliation on every slice:** Whenever binary inspection contradicts any entry in `analysis/knowledge/{symbols,claims,gaps,triage_dispositions}.jsonl` (wrong symbol name, wrong constant/polarity, misclassified `plumbing_irrelevant` helper, missing hook/caller, or Ghidra-unindexed pointer-table callback), settle the conflict strictly from the binary, implement against binary ground truth, and correct `analysis/knowledge/*.jsonl` + rebuild `index.sqlite` in the same slice so the recovery map grows strictly more accurate alongside the Rust codebase.
   - Export REA evidence bundles into `out/rea_bundles/<descriptive_name>.json` and always call `close_binary` when leaving a binary session.
2. **Independent implementation & verification:**
   - Implement clean Rust in `crates/` backed by discriminating tests against authentic RSF assets that **fail** without the fix.
   - In `analysis/knowledge/claims.jsonl`, set `rerbr_comparison` to `"deferred (holdout oracle)"` while `out/ref/rerbr/` is quarantined.
   - Run the 2-way CodeQL → SQLite self-audit (`analysis/recovery/index.sqlite` ↔ `out/codeql/ours.sqlite`) to catch unmapped binary hooks, unparsed `.lsp`/`.ini` keys, and unanchored heuristics.
3. **Held-out `rerbr` oracle (only when explicitly unlocked by the user):**
   - Run read-only 3-way CodeQL → SQLite diff (`index.sqlite` ↔ `ours.sqlite` ↔ `rerbr.sqlite`) using an external `CARGO_TARGET_DIR` under `out/codeql/`, plus targeted behavioral verification against our shipped binaries.

---

## 2. Workspace Hygiene & Read-Only Boundaries

- **Read-only inputs (never modify):** `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, `out/ref/rerbr/` (`out/ref/` quarantined), and prior reference repos (`/Volumes/Extreme/opencode/nba 2k14`, `/Volumes/Extreme/opencode/ATS`).
- **Generated / temporary outputs stay ignored:** `out/` (evidence bundles, CodeQL DBs/targets, headless renders, temporary replays/logs), `target/`, `analysis/ghidra/`, `analysis/cache/`.
- **Scope:** Offline driving, hotlaps, classic + BTB/RX stages, NGP 7.5 physics, audio, pacenotes, HUD, replays/ghosts, and launcher UI only. RSF online servers/anti-cheat and RSF-encrypted stages are out of scope.

---

## 3. Binary SQLite Recovery Map

`analysis/recovery/index.sqlite` is rebuilt deterministically from REA bundles, static probes, and `analysis/knowledge/*.jsonl`:

```bash
python3 -B analysis/tools/build_map.py
```

Update curated knowledge files whenever binary knowledge changes:

1. **`analysis/knowledge/symbols.jsonl`:** One JSON object per recovered/decompiled procedure:
   ```json
   {"artifact_id": "ngp_dll", "va": "0x1004e3d0", "name": "ngp_init_144_surface_materials", "subsystem_id": "physics_ngp", "decompile_status": "ok", "coverage_level": "L4", "impl_refs": ["crates/rbr-physics/src/surface.rs::extract_ngp_dll_materials"], "notes": "Overwrites 144 rev-779 surface materials at stage init."}
   ```
   `build_map.py` validates every `(artifact_id, va)` against `functions` (including vtable-seeded functions backfilled via `SeedVtables.java` + `graph_triage.backfill_ghidra_functions`) and indexes `impl_refs` in FTS. Coverage scale: `L0` raw discovery → `L1` role → `L2` partial decompile / recovered spec → `L3` full decompile/model → `L4` verified ported against disassembly/Ghidra with non-empty `impl_refs` + discriminating tests (`G` = tracked gap). Active-pool (`in_scope_game`/`unclassified_app`) `L3`/`L4` symbols MUST carry verified non-empty `impl_refs` (enforced by `rust_inventory.py stale-refs`); non-active buckets (`plugin_infra_or_patcher`, `replaced_by_ngp`) may omit `impl_refs`.
2. **`analysis/knowledge/claims.jsonl`:** Append curated mechanism-level claims (for vertical slices, multi-function invariants, and recovered Stage 1D specs — stored in SQLite `claims`, `claim_subjects`, and `claim_support`) with verified mechanics, predictions, `rerbr_comparison`, limitations, `subjects`, and resolvable `rests_on` links (`function`, `binary_hook`, `pe_import`, `pe_export`, `asset_format`, or `file`). Every `subjects` VA of an unported `L2` spec MUST already exist in `symbols.jsonl` so `apply_claim_subject_coverage` never auto-promotes unported `L0` functions to `L4`.
3. **`analysis/knowledge/gaps.jsonl`:** Narrow/close resolved gaps and record new unknowns with concrete `next_check` actions.
4. **`analysis/knowledge/triage_dispositions.jsonl`:** Stage 1 semantic dispositions (`ported_unlogged`, `plumbing_irrelevant`, `missing_consequential`, `out_of_scope`) by `function`, `function_group` (explicit `vas` + `cluster_ref`), `rtti_class` (optional `roles: ["vtable"|"ctor_dtor"|"private_helper"]` and `exclude_vas`), or `island` (optional `exclude_vas`), surfaced via `python3 -B analysis/tools/map_query.py frontier --kind consequential|l34|decided-1hop|ngp|rtti|rtti-partial|islands|gray`. Never record uninspected code as `plumbing_irrelevant`; before closing any wave, run `python3 -B analysis/tools/map_query.py audit-plumbing` to scan `<3 KB` `plumbing_irrelevant` `in_scope_game` functions for SSE/x87 float arithmetic, writable `.data` global writes, non-`exe_ref` hooks, and mixed catch-all clusters. Remove `function`, `function_group`, and `exclude_vas` entries when promoted to `L3`/`L4` in `symbols.jsonl`.
5. **`analysis/knowledge/rust_module_classifications.jsonl` & `analysis/tools/rust_inventory.py`:** Strict 1:1 classification of every `crates/*/src/**/*.{rs,wgsl}` file (`retail_behavior`, `mixed`, `native_rust`, `stage_b`) validated via `python3 -B analysis/tools/rust_inventory.py check` (plus `summary`, `slice`, `unlogged`, and `stale-refs`, which enforces both `0` stale `impl_refs` and `0` active-pool `L3`/`L4` symbols missing `impl_refs`).
6. **Rebuild invariants:** `build_map.py` must pass `PRAGMA foreign_key_check`, `PRAGMA integrity_check`, ontology checks, and report `Unresolved claim_support links: 0`. Run `python3 -B -m unittest analysis/tools/test_analysis_tools.py` whenever `analysis/tools/` or `analysis/recovery/schema.sql` changes. When re-exporting core binaries (`rbr_sse_non4gb`, `hedgehog3d_dll`, `locomotion_dll`, `ngp_dll`, `rbr_rx_dll`, `ngpfmod_daemon_x64`) in Ghidra 12.2 headless (saving the reusable seeded project to `out/ghidra_projects/rbr_core.gpr`), generate per-binary union seed files with `python3 -B analysis/tools/generate_reloc_seeds.py --out-dir out/tmp/complete_seeds` (combining existing Ghidra RAM entries, `vtable_slots`, curated `analysis/knowledge/ghidra_seed_vas.txt` excluding `jtab`/`internal`, anti-noise-filtered PE `.reloc` pointers, and filtered NGP `binary_hooks` targets) and run `-preScript DisableDiscoveredNoReturn.java` (keeping `Non-Returning Functions - Known` enabled while preventing heuristic `Non-Returning Functions - Discovered` from falsely flagging `MSVCR71.DLL::operator_delete` or returning Warthog log wrappers) followed by `-postScript SeedVtables.java` (preserving known CRT `NoReturn`s via `isKnownNoReturnName`, resolving inline `.text` `.reloc`-verified switch jump tables via `JumpTable.writeOverride`, and transitively seeding newly revealed callees), `-postScript ModelSignatures.java` on all 5 32-bit x86 binaries (bottom-up calling-convention and parameter/return storage modeling with the x87 `ST0` 10-byte float fix; omit on 64-bit `ngpfmod_daemon_x64`), and `-postScript ExportGraph.java`.

---

## 4. Rust Source Provenance Convention

Annotate implementing modules/functions with machine-readable doc-comment tags so Rust code joins cleanly to `index.sqlite`:

```rust
/// Provenance: rbr_sse_non4gb:0x00535310, rbr_sse_non4gb:0x005334d0, ngp_dll:0x1005b520
```

- Canonical `artifact_id` values: `rbr_sse_non4gb`, `ngp_dll`, `hedgehog3d_dll`, `locomotion_dll`, `rbr_rx_dll`, `ngpfmod_daemon_x64`, `fmod_dll_x64`, `pacenote_dll`, `rbrhud_dll`, `rbrcontrols_dll` with lowercase hex VAs.
- Tag temporary simplifications explicitly: `/// Provenance: heuristic — deferred to <pillar>`.

---

## 5. Reverse-Direction CodeQL → SQLite Audit

Use `codeql` + `codeql/rust-all` (`analysis/tools/build_codeql_map.py`):

- **One-way anti-circularity invariant:** Truth flows strictly `shipped binaries & assets → index.sqlite` and `shipped binaries → Rust implementation → ours.sqlite`. Never edit `analysis/knowledge/` to mirror `ours.sqlite`, never add `Provenance:` tags without decompiling and verifying the exact routine, and document Win32/D3D9/DirectSound-only hooks as non-native dispositions rather than fabricating anchors.
- **2-Way Self-Audit (active):** Build `out/codeql/ours-db` from `crates/` (`CARGO_TARGET_DIR=out/codeql/ours-target`), export `out/codeql/ours.sqlite` (`crates`, `modules`, `types`, `functions`, `call_edges`, `string_keys`, `numeric_constants`, `va_anchors`), and diff against `index.sqlite`:
  - **Binary → Ours:** `binary_hooks` handlers (`NGP.dll`, `rbr_rx.dll`) and patched `RichardBurnsRally_SSE.exe` targets lacking a `va_anchor` or non-native disposition.
  - **Ours → Binary:** Physics/format/audio functions lacking a `va_anchor`.
- **3-Way Oracle Audit (only when `rerbr` is unlocked):** Build `out/codeql/rerbr-db` with `CARGO_TARGET_DIR=out/codeql/rerbr-target`, export `out/codeql/rerbr.sqlite` with identical `.ql` queries, and diff `string_keys`, `numeric_constants`, and `(artifact_id, entry_va)` coverage. Static CodeQL diffs check coverage/provenance; behavioral fidelity is verified by discriminating tests.

---

## 6. Per-Slice Verification Gate

A slice is complete when all of the following pass:

1. **Discriminating Tests & Tooling:** New tests exercise real mechanics against authentic RSF assets/binaries and fail without the fix. Use installed verifiers (`clippy`, `rust-analyzer`, `Miri`, `Kani`, `proptest`, `cargo-fuzz` under `out/fuzz_*`, `Unicorn` under `out/unicorn_*`, `CodeQL`, `REA / Ghidra`) whenever they can settle a claim; never invoke `lldb` autonomously unless requested by the user.
2. **Tests:** `cargo test --workspace --release` (`0` failures).
3. **Clippy (all 3 OSes):** `./scripts/clippy-all-os.sh` (`0` warnings across macOS, Linux, and Windows).
4. **Release Build:** `cargo build --release -p rbr-viewer` compiles cleanly.
5. **SQLite Recovery Map:** When `analysis/knowledge/` changes, `python3 -B analysis/tools/build_map.py` passes with `0` unresolved `claim_support` links.
6. **Clean Archive Separation:** Log completed implementation milestones in [plan-archive.md](plan-archive.md), completed Phase 5 passes in [audit-archive.md](audit-archive.md), cross-branch/user-deferred handoffs in [deferred-to-audit.md](deferred-to-audit.md), and Stage B retail quirks in [stage-b-backlog.md](stage-b-backlog.md). Fix all in-scope bugs before merging ([swarm-workflow.md](swarm-workflow.md)).
