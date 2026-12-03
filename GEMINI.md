# RSF RBR Fast (`rbr fast`) — Project Guidelines

## Operating Philosophy

- **Move fast with `/swarm`:** Use Antigravity's native `/swarm` board for parallel discovery, implementation, and verification — see [swarm-workflow.md](swarm-workflow.md) and [plan.md](plan.md).
- **One branch open at a time:** Branch off `main` for the active slice/feature, merge with `--no-ff` once green, and delete the branch immediately.
- **Fix all in-scope bugs at the end of each round (do not queue):** Every real bug surfaced in the active crate/slice during discovery, implementation, or verification (High, Medium, and Low) must be fixed before merging to `main`. Reserve [deferred-to-audit.md](deferred-to-audit.md) strictly for cross-branch handoffs belonging to another upcoming crate/branch (or explicitly user-deferred items), and keep retail Stage B quirks in [stage-b-backlog.md](stage-b-backlog.md).
- **Strict holdout quarantine:** NEVER read, list, grep, inspect, or run CodeQL against `out/ref/rerbr/` unless explicitly unlocked by the user.

## Recommending Swarm Size Before Every Round

Before starting any new `/swarm` round (or when proposing the next slice/feature), **explicitly recommend how many subagents/workers to run** — and briefly explain why — based on:

1. **Number of distinct subsystems / disjoint file groups:** Size read-only `inherit` investigators to match the natural subsystem boundaries (typically 2–6, with light overlap only at cross-module seams or tricky binary RE — avoid redundant workers on tiny slices).
2. **File contention / hotspot layout:** Check the crate contention map in [swarm-workflow.md](swarm-workflow.md):
   - **High contention (1–2 giant hot files, e.g., `rbr-viewer/src/main.rs`):** Recommend **Pattern B** — N parallel read-only `inherit` investigators → **1** `inherit` implementer + **1** fast read-only `verifier` (0 merge conflicts).
   - **Low/medium contention (modular files/crates, e.g., `rbr-render`'s 17 files or `rbr-formats`'s 30 files):** Recommend **Pattern C** — N parallel read-only `inherit` investigators → freeze contracts → **2–4** file-disjoint `workspace: "share"` implementers + coordinator glue + **1** fast read-only `verifier`.
   - **Already-scoped cleanup / narrow hot-file fix:** Skip discovery workers and recommend **1** implementer + **1** fast verifier.
3. **Always state the concrete split** (exact worker roles, `inherit` vs `share`, and why that count maximizes wall-clock speed without merge/build contention) so the user can adjust the count before or as the round runs.

## Merge Gate (Before Merging Any Branch to `main`)

1. `cargo test --workspace --release` (`0` failures)
2. `cargo clippy --workspace --all-targets -- -D warnings` (`0` warnings)
3. `cargo build --release -p rbr-viewer`
4. `python3 -B analysis/tools/build_map.py` (whenever `analysis/knowledge/` changes)
