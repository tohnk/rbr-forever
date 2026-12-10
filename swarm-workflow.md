# Development & `/swarm` Workflow

Active plan: [plan.md](plan.md) · RE & map procedures: [workflow.md](workflow.md) · Cross-branch queue: [deferred-to-audit.md](deferred-to-audit.md) · Audit archive: [audit-archive.md](audit-archive.md)

---

## When to Use `/swarm` vs. Main Session

Use `/swarm` only for **parallelizable read-only discovery** (independent subsystems or modules). Run **naturally sequential work directly in the main session**.

| Stage | Parallel? | Default | Exceptions for a fresh-context worker |
| --- | --- | --- | --- |
| **Discovery / RE / audit** | Yes (2+ slices) | Parallel read-only `inherit` investigators | Skip `/swarm` for small, already-scoped tasks (1–2 file lookups). |
| **Synthesis & reconciliation** | No | Main session | Main session has heavy prior history, or 5+ dense/conflicting reports need an unbiased reconciler. |
| **Implementation** | No | Main session | Context hygiene only on very large sweeps (alternatively run in main + `/compact`). |
| **Verification / bug finding** | Optional | Optional fresh-context read-only `inherit` verifier | Strongly favors fresh context: breaks author confirmation bias when auditing diffs/invariants. |
| **Bug fixing** | No | Main session | Stuck/anchored on a root cause, or bloated main context (if not `/compact`ing). |

**Board hygiene:** Keep `/swarm` posts evidence-backed (`file:line`, binary VAs verified directly via `objdump` / raw PE / REA / Ghidra alongside `analysis/recovery/index.sqlite`, concrete signatures). Resolve seam contradictions via `@mention` before editing code.

---

## Standard `/swarm` Workflow

All `/swarm` workers run read-only in `workspace: "inherit"` (zero git worktree overhead, zero duplicate Cargo builds, zero merge conflicts):

1. **Start-of-Round Incoming Handoffs (Main Session, before `/swarm`):**
   - Clear any incoming deferred handoffs (High, Medium, or Low) for this crate from [deferred-to-audit.md](deferred-to-audit.md) and commit them before launching investigators so discovery runs against clean, current contracts.
2. **Parallel Read-Only Discovery (`workspace: "inherit"`, 2–6 investigators):**
   - Partition investigators by subsystem/module with light overlap at cross-module seams (or deliberate overlap on tricky binary-RE questions).
   - **Mandatory binary-ground-truth & map-discrepancy check (every investigator brief):** Instruct investigators to use `analysis/recovery/index.sqlite` to get the lay of the land (target VAs, call graph, RTTI vtables, hooks, existing `symbols`/`claims`/`gaps`), **ground their implementation spec directly in the shipped binaries** (`objdump -d -M intel` / raw PE bytes / REA / Ghidra) and shipped `out/rbr_game/` assets, and include a dedicated **`Map & Claim Discrepancies`** section listing every mismatch between `index.sqlite` / `analysis/knowledge/*.jsonl` and the binary (wrong symbol names, wrong claim constants/polarities, misclassified `plumbing_irrelevant` functions, missing hooks/callers, or Ghidra-unindexed pointer-table entry VAs) settled from the binary.
   - Do not edit files in the working copy while `inherit` investigators are actively reading.
3. **Synthesis, Binary Verification, Implementation & Map Reconciliation (Main Session):**
   - Reconcile investigator findings and seam contradictions (using `@mention` on the board if investigators need to re-check evidence), and independently verify every reported **`Map & Claim Discrepancies`** item (and any tricky equation/edge case) directly against the shipped binary before implementing.
   - Fix **all verified objective bugs (High, Medium, and Low) ASAP** (foundational/contract bugs first) and implement new features directly against binary ground truth with discriminating tests, keeping separate commits by type (`fix` vs. `feat`).
   - Reconcile all confirmed map corrections, promoted `L3`/`L4` symbols, updated/new `claims.jsonl` entries, pruned `triage_dispositions.jsonl` rules, closed `gaps.jsonl` items, and any discovered unindexed pointer-table VAs back into `analysis/knowledge/` and rebuild `index.sqlite` via `python3 -B analysis/tools/build_map.py`.
4. **Verification & Merge Gate (Main Session):**
   - Optionally run a fresh-context read-only `inherit` verifier over the diff, invariants, and tests.
   - Fix **all** verified verifier objective findings (High, Medium, and Low) immediately in `fix` commit(s), update docs in a separate `docs` commit, run the merge gate (`cargo test --workspace --release`, `./scripts/clippy-all-os.sh`, `cargo build --release -p rbr-viewer`, plus `build_map.py` if `analysis/knowledge/` changed), and merge `--no-ff` into `main`.
   - For dedicated audits, repeat this single-tier round until investigators stop finding new issues (or pause for manual review if findings fail to converge naturally); only run two-level (outer/inner) convergence or cross-model review loops when explicitly authorized by the user (see [plan.md](plan.md)).

---

## Bug-Fix Ordering & Commit Grouping

Every verified objective in-scope bug across all three severity tiers (**High, Medium, and Low**) is resolved ASAP by the main session before merging the branch to `main`:

1. **All objective bugs (High, Medium, and Low) → ASAP (main session):**
   - Incoming cross-branch handoffs for the active crate are fixed at the start of the target branch before spawning `/swarm` investigators.
   - Every objective bug (High, Medium, or Low) surfaced by discovery, implementation, or verification is fixed as soon as active read-only investigators finish (foundational/shared-contract bugs before dependent work). Never defer verified objective Low bugs.
2. **Group commits by type:**
   - Keep `docs`, `feat` (new implementation), and `fix` (each bug-fix batch or standalone fix) in separate commits so history stays bisectable and easy to review.
3. **Deferrals (non-objective / out-of-scope only):** Defer **only** ambiguous / non-objective items, cross-branch handoffs, or explicitly user-deferred items in [deferred-to-audit.md](deferred-to-audit.md), and retail quirks kept faithful in Stage A in [stage-b-backlog.md](stage-b-backlog.md).

---

## Crate Layout Map (Verified 2026-12-03)

Reference for sizing read-only investigators across subsystem boundaries:

| Crate | Src files | LOC | Notes |
| --- | ---: | ---: | --- |
| `rbr-formats` | 30 | 25,789 | Modular per format |
| `rbr-physics` | 8 | 21,183 | Large files: `collision.rs` (5.6k), `car_config.rs` (4.1k), `body_collision.rs` (4.1k) |
| `rbr-viewer` | 3 | 16,669 | Large files: `main.rs` (11.2k), `menu.rs` (4.8k) |
| `rbr-render` | 17 | 13,621 | Modular across loaders, renderer/shaders (`renderer.rs` 2.6k), effects/live world, HUD |
| `rbr-audio` | 6 | 12,385 | Lock-free RT audio + FMOD synth |
| `rbr-gameplay` | 10 | 6,501 | Clean module split |
| `rbr-inspect` | 1 | 222 | CLI utility |
