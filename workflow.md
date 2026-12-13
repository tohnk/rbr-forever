# RSF RBR Reconstruction — Reverse-Engineering & Knowledge-Map Workflow

Updated: 2026-12-12  
Follows `~/.gemini/GEMINI.md` and [GEMINI.md](GEMINI.md) hard boundaries, verification discipline, and Merge Gate.  
Related docs: [plan.md](plan.md) · [parity-roadmap.md](parity-roadmap.md) · [parity-audit.md](parity-audit.md) · [swarm-workflow.md](swarm-workflow.md)

---

## 1. Core Reverse-Engineering Methodology

1. **Clean-room derivation & Binary-as-Ground-Truth loop:**
   - Treat `analysis/recovery/index.sqlite` as a **navigational atlas**, never as a substitute for the binaries: query it to enumerate target procedures, call graphs, RTTI vtables, `NGP.dll` / `rbr_rx.dll` hooks, and prior `claims.jsonl` / `gaps.jsonl` context.
   - Verify every load-bearing equation, constant, polarity, branch, and struct layout directly against the **shipped binaries** (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5.779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`, offline RSF plugins) via `objdump -d -M intel` / raw PE bytes and REA/Ghidra decompilation, alongside real RSF assets (`physics.rbz`, `Physics/`, `AudioFMOD/`, stages).
   - **Map reconciliation on every slice:** Whenever binary inspection contradicts any entry in `analysis/knowledge/{symbols,claims,gaps,triage_dispositions}.jsonl` (wrong symbol name, wrong constant/polarity, misclassified `plumbing_irrelevant` helper, missing hook/caller, or Ghidra-unindexed pointer-table callback), settle the conflict strictly from the binary, implement against binary ground truth, and correct `analysis/knowledge/*.jsonl` + rebuild `index.sqlite` in the same slice so the recovery map grows strictly more accurate alongside the Rust codebase.
   - Export REA evidence bundles into `out/rea_bundles/<descriptive_name>.json` and always call `close_binary` when leaving a binary session.
2. **Independent implementation & verification:**
   - Implement clean Rust in `crates/` backed by discriminating tests against authentic RSF assets that **fail** without the fix.
   - Run the 2-way CodeQL → SQLite self-audit (`analysis/recovery/index.sqlite` ↔ `out/codeql/ours.sqlite`) when checking for unmapped binary hooks, unparsed `.lsp`/`.ini` keys, or unanchored heuristics.
   - Keep temporary harnesses (`out/fuzz_*`, `out/unicorn_*`, `out/codeql/`, `out/tmp/`), REA bundles, and Ghidra projects (`out/ghidra_projects/`, `analysis/ghidra/`, `analysis/cache/`) under git-ignored directories.

---

## 2. Binary SQLite Recovery Map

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
2. **`analysis/knowledge/claims.jsonl`:** Append curated mechanism-level claims (for vertical slices, multi-function invariants, and recovered specs — stored in SQLite `claims`, `claim_subjects`, and `claim_support`) with verified mechanics, predictions, limitations, `subjects`, and resolvable `rests_on` links (`function`, `binary_hook`, `pe_import`, `pe_export`, `asset_format`, or `file`). Every `subjects` VA of an unported `L2` spec MUST already exist in `symbols.jsonl` so `apply_claim_subject_coverage` never auto-promotes unported `L0` functions to `L4`.
3. **`analysis/knowledge/gaps.jsonl`:** Narrow/close resolved gaps and record new unknowns with concrete `next_check` actions.
4. **`analysis/knowledge/triage_dispositions.jsonl`:** Semantic dispositions (`ported_unlogged`, `plumbing_irrelevant`, `missing_consequential`, `out_of_scope`) by `function`, `function_group` (explicit `vas` + `cluster_ref`), `rtti_class` (optional `roles: ["vtable"|"ctor_dtor"|"private_helper"]` and `exclude_vas`), or `island` (optional `exclude_vas`), surfaced via `python3 -B analysis/tools/map_query.py frontier --kind consequential|l34|decided-1hop|ngp|rtti|rtti-partial|islands|gray`. Never record uninspected code as `plumbing_irrelevant`; run `python3 -B analysis/tools/map_query.py audit-plumbing` to scan `<3 KB` `plumbing_irrelevant` `in_scope_game` functions for SSE/x87 float arithmetic, writable `.data` global writes, non-`exe_ref` hooks, and mixed catch-all clusters. Remove `function`, `function_group`, and `exclude_vas` entries when promoted to `L3`/`L4` in `symbols.jsonl`.
5. **`analysis/knowledge/rust_module_classifications.jsonl` & `analysis/tools/rust_inventory.py`:** Strict 1:1 classification of every `crates/*/src/**/*.{rs,wgsl}` file (`retail_behavior`, `mixed`, `native_rust`, `stage_b`) validated via `python3 -B analysis/tools/rust_inventory.py check` (plus `summary`, `slice`, `unlogged`, and `stale-refs`, which enforces both `0` stale `impl_refs` and `0` active-pool `L3`/`L4` symbols missing `impl_refs`).
6. **Rebuild & Ghidra Headless Re-Export Invariants:**
   - `build_map.py` must pass `PRAGMA foreign_key_check`, `PRAGMA integrity_check`, ontology checks, and report `Unresolved claim_support links: 0`. Run `python3 -B -m unittest analysis/tools/test_analysis_tools.py` whenever `analysis/tools/` or `analysis/recovery/schema.sql` changes.
   - When re-exporting core binaries (`rbr_sse_non4gb`, `hedgehog3d_dll`, `locomotion_dll`, `ngp_dll`, `rbr_rx_dll`, `ngpfmod_daemon_x64`) in Ghidra 12.2 headless (saving the reusable seeded project to `out/ghidra_projects/rbr_core.gpr`), generate per-binary union seed files with `python3 -B analysis/tools/generate_reloc_seeds.py --out-dir out/tmp/complete_seeds` and run `-preScript DisableDiscoveredNoReturn.java`, `-postScript SeedVtables.java` (preserving known CRT `NoReturn`s via `isKnownNoReturnName`, resolving inline `.text` `.reloc`-verified switch jump tables via `JumpTable.writeOverride`, and transitively seeding newly revealed callees), `-postScript ModelSignatures.java` on all 5 32-bit x86 binaries (with the x87 `ST0` 10-byte float fix; omit on 64-bit `ngpfmod_daemon_x64`), and `-postScript ExportGraph.java`.

---

## 3. Rust Source Provenance Convention

Annotate implementing modules/functions with machine-readable doc-comment tags so Rust code joins cleanly to `index.sqlite`:

```rust
/// Provenance: rbr_sse_non4gb:0x00535310, rbr_sse_non4gb:0x005334d0, ngp_dll:0x1005b520
```

- Canonical `artifact_id` values: `rbr_sse_non4gb`, `ngp_dll`, `hedgehog3d_dll`, `locomotion_dll`, `rbr_rx_dll`, `ngpfmod_daemon_x64`, `fmod_dll_x64`, `pacenote_dll`, `rbrhud_dll`, `rbrcontrols_dll` with lowercase hex VAs.
- Tag temporary simplifications explicitly: `/// Provenance: heuristic — deferred to <pillar>`.

---

## 4. Reverse-Direction 2-Way CodeQL → SQLite Audit

Use `codeql` + `codeql/rust-all` (`analysis/tools/build_codeql_map.py`):

- **One-way anti-circularity invariant:** Truth flows strictly `shipped binaries & assets → index.sqlite` and `shipped binaries → Rust implementation → ours.sqlite`. Never edit `analysis/knowledge/` to mirror `ours.sqlite`, never add `Provenance:` tags without decompiling and verifying the exact routine, and document Win32/D3D9/DirectSound-only hooks as non-native dispositions rather than fabricating anchors.
- **2-Way Self-Audit:** Build `out/codeql/ours-db` from `crates/` (`CARGO_TARGET_DIR=out/codeql/ours-target`), export `out/codeql/ours.sqlite` (`crates`, `modules`, `types`, `functions`, `call_edges`, `string_keys`, `numeric_constants`, `va_anchors`), and diff against `index.sqlite`:
  - **Binary → Ours:** `binary_hooks` handlers (`NGP.dll`, `rbr_rx.dll`) and patched `RichardBurnsRally_SSE.exe` targets lacking a `va_anchor` or non-native disposition.
  - **Ours → Binary:** Physics/format/audio functions lacking a `va_anchor`.
