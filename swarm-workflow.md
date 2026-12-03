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

**Board hygiene:** Keep `/swarm` posts evidence-backed (`file:line`, binary VAs from `analysis/recovery/index.sqlite` / `rea`, concrete signatures). Resolve seam contradictions via `@mention` before editing code.

---

## Standard `/swarm` Workflow

All `/swarm` workers run read-only in `workspace: "inherit"` (zero git worktree overhead, zero duplicate Cargo builds, zero merge conflicts):

1. **Parallel Read-Only Discovery (`workspace: "inherit"`, 2–6 investigators):**
   - Partition investigators by subsystem/module with light overlap at cross-module seams (or deliberate overlap on tricky binary-RE questions).
2. **Synthesis & Reconciliation (Main Session):**
   - Reconcile investigator findings and seam contradictions (using `@mention` on the board if investigators need to re-check evidence) and lock the ordered change list.
3. **Implementation (Main Session):**
   - Implement the feature and any foundational/overlapping fixes in one working copy, backed by discriminating tests.
4. **Verification & End-of-Round Bug-Fix Sweep:**
   - Optionally run a fresh-context read-only `inherit` verifier over the diff, invariants, and tests.
   - Fix all remaining in-scope bugs in the main session, run the merge gate (`cargo test --workspace --release`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo build --release -p rbr-viewer`, plus `build_map.py` if `analysis/knowledge/` changed), and merge `--no-ff` into `main`.

---

## Implementation vs. Bug-Fix Ordering

Every real in-scope bug (High, Medium, Low) is resolved before merging the branch to `main`:

1. **Foundational / overlapping pre-existing bugs → fix before or during implementation.** If new code builds on a broken invariant, convention, or state machine (or refactors the same function), fix it in place so new code does not layer workarounds on broken assumptions.
2. **Independent pre-existing bugs + newly surfaced / verifier bugs → end-of-round fix sweep.** Batch them after main implementation and verification, then run the merge gate once.
3. **Out-of-scope items:** Log cross-branch handoffs or user-deferred items in [deferred-to-audit.md](deferred-to-audit.md), and retail quirks kept faithful in Stage A in [stage-b-backlog.md](stage-b-backlog.md).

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
