# RSF RBR — Project Rules

Docs: [plan.md](plan.md) · [parity-roadmap.md](parity-roadmap.md) · [swarm-workflow.md](swarm-workflow.md) · [workflow.md](workflow.md) · [deferred-to-audit.md](deferred-to-audit.md) · [stage-b-backlog.md](stage-b-backlog.md)

## Hard Boundaries

- **Holdout quarantine:** Never read, list, grep, inspect, or run CodeQL against `out/ref/` (`out/ref/rerbr/` and archived cross-oracle notes such as `out/ref/heldout-rerbr-audit-notes.md`) unless explicitly unlocked by the user.
- **Read-only inputs:** Never modify `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, or `out/ref/rerbr/`.
- **Scope:** Offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB content only (no RSF online/anti-cheat or encrypted stages).

## Branching, Commits & Bug Policy

- **One branch at a time:** Branch off `main` for the active slice, merge with `--no-ff` once green, and delete the branch.
- **Group commits by type:** Keep separate commits for documentation changes (`docs`), new implementation (`feat`), and bug-fix passes (`fix`, whether a batch or a standalone High/Medium fix) — never mix types in one commit.
- **Fix all in-scope bugs before merging (main session only; `/swarm` workers are read-only):**
  - **High & Medium bugs — ASAP:** Fix incoming deferred High/Medium handoffs at the start of the target branch (before `/swarm` discovery), and fix newly discovered High/Medium bugs as soon as active read-only investigators finish (foundational/contract bugs first). Never edit files while `inherit` investigators are actively reading.
  - **Low bugs — batch at end:** Group Low-severity findings (deferred, discovered, and verifier polish) into an end-of-round fix sweep before merging.
- **Backlog separation:** Use [deferred-to-audit.md](deferred-to-audit.md) only for cross-branch handoffs or explicitly user-deferred items, and [stage-b-backlog.md](stage-b-backlog.md) for retail Stage B quirks kept faithful in Stage A.

## Execution, Prioritization & `/swarm` Sizing

- **Sequential tasks run in the main session:** Do not suggest or spawn `/swarm` for tasks that are naturally sequential.
- **Recommend `/swarm` only for parallelizable work:** Before starting a task with independent subsystems or modules, recommend the exact number of read-only `inherit` investigators and their split strictly along genuine subsystem boundaries (see [swarm-workflow.md](swarm-workflow.md)).
- **Standard multi-agent workflow:** Parallel read-only `inherit` investigators → sequential synthesis/reconciliation, implementation, and end-of-round bug fixes in the main session (with an optional fresh-context read-only verifier before the bug-fix sweep).
- **End-of-turn next-step recommendations (highest leverage):** At the end of an implementation turn, recommend next steps ranked by **leverage (`payoff / total wall-clock time`)**, stating for each whether to run **sequentially** in the main session or with **`/swarm`** (with exact investigator count and subsystem split). Factor genuine parallelizability into the time denominator: large multi-subsystem features or cleanly disjoint bundles that naturally utilize 4+ parallel read-only investigators compress discovery wall-clock time and raise leverage, without forcing `/swarm` or extra subagents onto sequential or tightly coupled work.

## Merge Gate

Before merging any branch to `main`:
1. `cargo test --workspace --release` (`0` failures)
2. `./scripts/clippy-all-os.sh` (`0` warnings across macOS, Linux, and Windows; all targets, all features, and `unused-crate-dependencies`)
3. `cargo build --release -p rbr-viewer`
4. `python3 -B analysis/tools/build_map.py` (when `analysis/knowledge/` changes)
