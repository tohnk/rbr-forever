# RSF RBR — Project Rules

Docs: [plan.md](plan.md) · [swarm-workflow.md](swarm-workflow.md) · [workflow.md](workflow.md) · [deferred-to-audit.md](deferred-to-audit.md) · [stage-b-backlog.md](stage-b-backlog.md)

## Hard Boundaries

- **Holdout quarantine:** Never read, list, grep, inspect, or run CodeQL against `out/ref/rerbr/` unless explicitly unlocked by the user.
- **Read-only inputs:** Never modify `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, or `out/ref/rerbr/`.
- **Scope:** Offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB content only (no RSF online/anti-cheat or encrypted stages).

## Branching & Bug Policy

- **One branch at a time:** Branch off `main` for the active slice, merge with `--no-ff` once green, and delete the branch.
- **Fix all in-scope bugs before merging:** Every real bug (High, Medium, Low) in the active slice is resolved in the same round.
  - Fix pre-existing bugs in foundational or overlapping code **before or during** implementation.
  - Batch unrelated pre-existing in-scope bugs and newly surfaced bugs into an **end-of-round fix sweep** before merging.
- **Backlog separation:** Use [deferred-to-audit.md](deferred-to-audit.md) only for cross-branch handoffs or explicitly user-deferred items, and [stage-b-backlog.md](stage-b-backlog.md) for retail Stage B quirks kept faithful in Stage A.

## Execution & `/swarm` Sizing

- **Sequential tasks run in the main session:** Do not suggest or spawn `/swarm` for tasks that are naturally sequential.
- **Recommend `/swarm` only for parallelizable work:** Before starting a task with independent subsystems or file-disjoint work, recommend the exact worker count, roles (`inherit` vs. `share`), and rationale based on subsystem boundaries and file contention (see [swarm-workflow.md](swarm-workflow.md)).
- **Default multi-agent workflow (Pattern B):** Parallel read-only `inherit` investigators → sequential synthesis/reconciliation, implementation, and end-of-round bug fixes in the main session (with an optional fresh-context read-only verifier before the bug-fix sweep). Use disjoint `share` implementers (Pattern C) only when modular files justify parallel edits.

## Merge Gate

Before merging any branch to `main`:
1. `cargo test --workspace --release` (`0` failures)
2. `cargo clippy --workspace --all-targets -- -D warnings` (`0` warnings)
3. `cargo build --release -p rbr-viewer`
4. `python3 -B analysis/tools/build_map.py` (when `analysis/knowledge/` changes)
