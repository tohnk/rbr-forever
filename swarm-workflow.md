# Development & `/swarm` Workflow

Active plan: [plan.md](plan.md) · RE & map procedures: [workflow.md](workflow.md) · Cross-branch queue: [deferred-to-audit.md](deferred-to-audit.md) · Audit archive: [audit-archive.md](audit-archive.md)

---

## When to Use `/swarm` vs. Main Session

Use `/swarm` for **parallelizable work** (independent subsystems or cleanly disjoint files). Run **naturally sequential work directly in the main session**.

| Stage | Parallel? | Default | Exceptions for a fresh-context worker |
| --- | --- | --- | --- |
| **Discovery / RE / audit** | Yes (2+ slices) | Parallel `inherit` investigators | Skip `/swarm` for small, already-scoped tasks (1–2 file lookups). |
| **Synthesis & reconciliation** | No | Main session | Main session has heavy prior history, or 5+ dense/conflicting reports need an unbiased reconciler. |
| **Implementation (hot file / coupled)** | No | Main session | Context hygiene only on very large single-file sweeps (alternatively run in main + `/compact`). |
| **Implementation (modular, disjoint files)** | Yes | Main session (Pattern B default) or 2–4 `share` workers (Pattern C) | Use Pattern C only when file ownership is cleanly disjoint and build/merge overhead pays off. |
| **Verification / bug finding** | Optional | Optional fresh-context read-only `inherit` verifier | Strongly favors fresh context: breaks author confirmation bias when auditing diffs/invariants. |
| **Bug fixing** | Usually no | Main session | Stuck/anchored on a root cause, bloated main context (if not `/compact`ing), or many independent bugs across disjoint files. |

**Board hygiene:** Keep `/swarm` posts evidence-backed (`file:line`, binary VAs from `analysis/recovery/index.sqlite` / `rea`, concrete signatures). Resolve seam contradictions via `@mention` before editing code.

---

## Implementation vs. Bug-Fix Ordering

Every real in-scope bug (High, Medium, Low) is resolved before merging the branch to `main`:

1. **Foundational / overlapping pre-existing bugs → fix before or during implementation.** If new code builds on a broken invariant, convention, or state machine (or refactors the same function), fix it in place so new code does not layer workarounds on broken assumptions.
2. **Independent pre-existing bugs + newly surfaced / verifier bugs → end-of-round fix sweep.** Batch them after main implementation and verification, then run the merge gate once.
3. **Out-of-scope items:** Log cross-branch handoffs or user-deferred items in [deferred-to-audit.md](deferred-to-audit.md), and retail quirks kept faithful in Stage A in [stage-b-backlog.md](stage-b-backlog.md).

---

## Codebase Contention Map (Verified 2026-12-03)

Use this to size investigators and decide whether parallel `share` edits are safe:

| Crate | Src files | LOC | Edit Contention | Notes |
| --- | ---: | ---: | --- | --- |
| `rbr-formats` | 30 | 25,789 | Low | Modular per format |
| `rbr-physics` | 8 | 21,183 | Medium | Hot files: `collision.rs` (5.6k), `car_config.rs` (4.1k), `body_collision.rs` (4.1k) |
| **`rbr-viewer`** | **3** | **16,669** | **Extreme** | **`main.rs` = 11,211 LOC, `menu.rs` = 4,830 LOC** — never edit concurrently across `share` workers |
| `rbr-render` | 17 | 13,621 | Low–Medium | Modular across loaders/effects/HUD/shaders (`renderer.rs` = 2.6k) |
| `rbr-audio` | 6 | 12,385 | Medium | Lock-free RT audio + FMOD synth |
| `rbr-gameplay` | 10 | 6,501 | Low | Clean module split |
| `rbr-inspect` | 1 | 222 | Low | CLI utility |

---

## Default Workflow — Pattern B (Parallel Discovery → Sequential Execution)

Default for RE-heavy slices, cross-cutting audits, coupled features, and hot-file crates (`rbr-viewer`, `rbr-physics` hot files).

1. **Parallel Read-Only Discovery (`workspace: "inherit"`, 2–6 workers):**
   - Partition investigators by subsystem/module with light overlap at cross-module seams (or deliberate overlap on tricky binary-RE questions).
   - Zero git worktree overhead and zero duplicate Cargo builds.
2. **Synthesis & Reconciliation (Main Session):**
   - Reconcile investigator findings and seam contradictions (using `@mention` on the board if investigators need to re-check evidence) and lock the ordered change list (foundational fixes, implementation, and end-of-round in-scope bugs).
3. **Implementation (Main Session):**
   - Implement the feature and any foundational/overlapping fixes in one working copy (zero merge conflicts), backed by discriminating tests.
4. **Verification & End-of-Round Bug-Fix Sweep:**
   - Optionally run a fresh-context read-only `inherit` verifier over the diff, invariants, and tests.
   - Fix all remaining in-scope bugs (unrelated pre-existing + newly surfaced) in the main session, run the merge gate (`cargo test --workspace --release`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo build --release -p rbr-viewer`, plus `build_map.py` if `analysis/knowledge/` changed), and merge `--no-ff` into `main`.

---

## Opt-In Alternative — Pattern C (Parallel Discovery → Disjoint `share` Implementation)

Use when a large slice spans cleanly file-disjoint modules (`rbr-render`, `rbr-formats`, `rbr-gameplay`, or `rbr-viewer` once `main.rs` is split) and single-threaded implementation would dominate wall-clock time.

1. **Parallel Read-Only Discovery (`workspace: "inherit"`, 2–4 workers):** Same evidence-backed discovery and seam reconciliation as Pattern B, plus proposed cross-module signatures.
2. **Contract Freeze & File Partitioning (Main Session):** Lock shared types/interfaces and assign **strictly file-disjoint** ownership (no two `share` workers may edit the same file or `Cargo.lock`). Keep shared integration hotspots (`main.rs`, `menu.rs`, `renderer.rs`, shared `lib.rs` exports) in the main session or on a single integration worker.
3. **Disjoint Implementation (`workspace: "share"`, 2–4 workers) + Main-Session Glue:**
   - Each worker builds and unit-tests its owned files, then reports changed files, new symbols, tests run, and any newly spotted bugs.
   - Main session merges each `share` branch sequentially into the active feature branch, completes shared wiring, kills finished workers only *after* landing their branches, runs optional fresh-context verification, executes the end-of-round bug-fix sweep in the main session, passes the merge gate, and merges `--no-ff` into `main`.

---

## Trial Comparison Log

| Trial | Pattern | Task / Scope | Investigators (`inherit`) | Implementers (`share` + coord) | Wall-Clock Time | Merge Conflicts / Friction | Outcome & Takeaway |
| --- | --- | --- | ---: | ---: | --- | --- | --- |
| Trial 1 | Pattern B | Section 5a (`s5/rbr-viewer`, 16.7k LOC + seams) | 4 | 0 + 1 *(single `inherit` implementer in 2 batches + 1 fast `verifier`)* | ~80m total (13m 54s discovery + 58m 55s impl [28m 27s B1 + 30m 28s B2] + 4m 26s verify) | 0 conflicts; 1 monitor nudge at end of B2 | 32 verified bugs fixed across 11 files (+5,353/-967, +32 tests: 307→339, 0 Clippy warnings); parallel discovery was fast (~14m) with high-value seam catches, while single-threaded impl took ~74% of wall-clock time. |
| *(pending)* | Pattern C | — | — | — | — | — | Compare end-to-end throughput vs. Pattern B on a modular crate |
