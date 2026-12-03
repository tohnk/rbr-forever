# Fast `/swarm` Development Workflow (`rbr fast`)

Updated: 2026-12-03  
Active plan: [plan.md](plan.md) · Engineering & RE workflow: [workflow.md](workflow.md) · Deferred-to-audit queue: [deferred-to-audit.md](deferred-to-audit.md) · Audit archive: [audit-archive.md](audit-archive.md)

---

## Goal & Operating Philosophy

Move fast and build/polish the Rust RBR port using Antigravity's native `/swarm` multi-agent board without heavy cross-model GPT review loops. Prioritize forward progress and wall-clock throughput; keep one lightweight local safety gate before merging each slice (`cargo test --workspace --release` + `cargo clippy --workspace --all-targets -- -D warnings`), and **fix all in-scope bugs surfaced during a round (High, Medium, and Low) at the end of that round before merging** instead of queueing them into a backlog.

- **One active feature branch at a time** off `main`, merged cleanly (`--no-ff`) and deleted once done.
- **Fix-in-round bug policy (no in-scope queueing):** Every real bug discovered in the current round's scope — whether spotted by investigators, implementers, or the verifier — gets resolved in that same round (including an end-of-round cleanup pass if minor bugs surface during implementation/verification) before merging to `main`. Reserve [deferred-to-audit.md](deferred-to-audit.md) strictly for cross-branch handoffs belonging to a different upcoming crate/branch (e.g., `FAST-S5R-1` for `s5/rbr-render`) or explicitly user-deferred items, and keep retail Stage B quirks in [stage-b-backlog.md](stage-b-backlog.md).
- **Keep `/swarm` board traffic high-signal:** briefs and posts are public to every worker, and `@mention` wakes a `waiting` worker. Use the board for concrete evidence (`file:line`, binary VAs from `analysis/recovery/index.sqlite` / `rea`, proposed signatures) and fast contradiction resolution — not open-ended negotiation over shared files.

---

## Codebase Contention Map (Verified 2026-12-03)

Use this layout when deciding whether workers can safely edit in parallel (`workspace: "share"`) or should stay read-only (`workspace: "inherit"`):

| Crate | Src files | LOC | Edit Contention | Notes |
| --- | ---: | ---: | --- | --- |
| `rbr-formats` | 30 | 25,789 | Low | Modular per format |
| `rbr-physics` | 8 | 21,183 | Medium | Hot files: `collision.rs` (5.6k), `car_config.rs` (4.1k), `body_collision.rs` (4.1k) |
| **`rbr-viewer`** | **3** | **16,669** | **Extreme** | **`main.rs` = 11,211 LOC, `menu.rs` = 4,830 LOC** — never let two `share` workers edit `main.rs` concurrently |
| `rbr-render` | 17 | 13,621 | Low–Medium | Modular across loaders/effects/HUD/shaders (`renderer.rs` = 2.6k) |
| `rbr-audio` | 6 | 12,385 | Medium | Lock-free RT audio + FMOD synth |
| `rbr-gameplay` | 10 | 6,501 | Low | Clean module split |
| `rbr-inspect` | 1 | 222 | Low | CLI utility |

---

## Pattern B — Scaled Read-Only Investigators → Single Main Implementer *(Trial 1)*

**Best for:** RE-heavy work, cross-cutting bug hunts, or tightly coupled edits centered on hot files like `crates/rbr-viewer/src/main.rs` (11.2k LOC) or `crates/rbr-render/src/renderer.rs`.

1. **Parallel Read-Only Discovery (`workspace: "inherit"`, 3–6+ workers):**
   - Fan out investigators across slices of the target subsystem/feature with **light deliberate overlap at the seams** (or full overlap specifically on tricky binary-RE questions where two independent reads of `RichardBurnsRally_SSE.exe` / `HedgeHog3D.dll` / `NGP.dll` reduce misreads).
   - Because all workers use `workspace: "inherit"`, there is zero git worktree overhead and zero duplicate Cargo target builds.
2. **Board Synthesis & Contradiction Reconciliation:**
   - Investigators post compact evidence-backed findings (`file:line`, binary VA, invariants, exact proposed changes) to the board.
   - Where two investigators disagree, they `@mention` each other on the board to resolve the contradiction with concrete source/binary evidence before implementation begins.
3. **Single-Pass Implementation + End-of-Round Bug Sweep:**
   - The main coordinator (or sole `inherit` implementer) implements all approved findings (including Low-severity bugs in scope) coherently in one working copy (zero merge conflicts), closes any additional in-scope bugs surfaced during implementation or verification at the end of the round, runs `cargo test --workspace --release` + `cargo clippy --workspace --all-targets -- -D warnings`, and merges the branch. Only out-of-scope cross-branch handoffs go to [deferred-to-audit.md](deferred-to-audit.md).

**What to watch in Trial 1:** Measure how much wall-clock time drops as investigator count increases (e.g., 3 vs 5–6), where diminishing returns kick in, and whether the coordinator's single-threaded implementation/context window becomes the bottleneck.

---

## Pattern C — Hybrid Parallel Discovery → Frozen Contracts → Disjoint Implementation *(Trial 2)*

**Best for:** Larger multi-module features, broad sweeps across modular crates (`rbr-render`, `rbr-formats`, `rbr-gameplay`, `rbr-inspect`), or `rbr-viewer` once `main.rs` is split into submodules.

### Phase 1 — Parallel Read-Only Discovery (`workspace: "inherit"`, 3–4 workers)
- Spawn read-only investigators across slices with **overlap only at cross-module seams or tricky binary RE**.
- Each worker posts:
  1. Exact scope findings (`file:line` + binary VAs if applicable) covering High, Medium, and Low in-scope bugs to fix this round,
  2. Proposed public types/signatures/contracts touching neighboring slices,
  3. Any out-of-scope findings belonging to a different upcoming branch (for [deferred-to-audit.md](deferred-to-audit.md)) or Stage B retail quirks (for [stage-b-backlog.md](stage-b-backlog.md)).
- Any seam contradictions are resolved directly on the board via `@mention` before anyone edits code.

### Phase 2 — Coordinator Freezes Contracts & File Ownership (short sync)
- Coordinator reconciles any remaining disagreements, locks the shared interfaces/types, and partitions implementation into **strictly file-disjoint ownership** (no two `share` workers may edit the same file or `Cargo.lock`).
- Anything touching a shared integration hotspot (`rbr-viewer/src/main.rs`, `menu.rs`, `rbr-render/src/renderer.rs`, shared `lib.rs` exports) is assigned to **either** the coordinator itself **or** a single designated integration worker — never split across multiple concurrent authors.

### Phase 3 — Disjoint Parallel Implementation (`workspace: "share"`, 2–3 workers) + Coordinator Glue
- Each implementer runs in its own `workspace: "share"` working copy, builds its owned files + focused unit tests, and posts a short completion summary (changed files, new symbols, tests run, and any newly spotted bugs).
- Meanwhile, the coordinator prepares the thin shared glue/wiring (or waits for the leaf branches if the glue depends on their types).
- Coordinator merges each `share` worker's branch into the active feature branch sequentially (conflict-free by construction), finishes any shared wiring, runs an end-of-round fix sweep for any in-scope bugs surfaced during implementation or verification (no queueing in-scope bugs), kills finished workers only *after* landing their branches, runs one final verification pass (`cargo test --workspace --release` + `cargo clippy --workspace --all-targets -- -D warnings`), and merges to `main`.

### Force Multiplier for Pattern C in `rbr-viewer`
- Before running heavy Pattern C work in `rbr-viewer`, consider a single quick structural refactor splitting `crates/rbr-viewer/src/main.rs` (11,211 LOC) into focused submodules (e.g., drive loop, menu/launcher wiring, replay/ghost, school, garage, camera/HUD). Once split, `rbr-viewer` supports conflict-free parallel `share` workers just like `rbr-render`.

---

## Trial Comparison Log (Pattern B vs Pattern C)

Record trials here as we compare scaled Pattern B against Pattern C:

| Trial | Pattern | Task / Scope | Investigators (`inherit`) | Implementers (`share` + coord) | Wall-Clock Time | Merge Conflicts / Friction | Outcome & Takeaway |
| --- | --- | --- | ---: | ---: | --- | --- | --- |
| Trial 1 | Pattern B | Section 5a (`s5/rbr-viewer`, 16.7k LOC + seams) | 4 | 0 + 1 *(single `inherit` implementer in 2 batches + 1 fast `verifier`)* | ~80m total (13m 54s discovery + 58m 55s impl [28m 27s B1 + 30m 28s B2] + 4m 26s verify) | 0 conflicts; 1 monitor nudge at end of B2 | 32 verified bugs fixed across 11 files (+5,353/-967, +32 tests: 307→339, 0 Clippy warnings); parallel discovery was very fast (~14m) with high-value seam catches, while single-threaded impl took ~74% of wall-clock time. |
| *(pending)* | Pattern C | — | — | — | — | — | Compare end-to-end throughput vs Pattern B |
