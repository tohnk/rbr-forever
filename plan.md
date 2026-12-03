# RSF RBR Reconstruction — Plan & Roadmap

Updated: 2026-12-01  
Procedures, RE Methodology & Verification Gates: [workflow.md](workflow.md) · Auditor Workflow: [reviewer-workflow.md](reviewer-workflow.md) · Completed Phases 1–4 Archive: [plan-archive.md](plan-archive.md) · Audit Archive: [audit-archive.md](audit-archive.md) · Stage B Retail-Bug Backlog: [stage-b-backlog.md](stage-b-backlog.md)

---

## Long-Term Goal

Build a native, from-scratch Rust + `wgpu` reimplementation of **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting macOS (Apple Silicon / Metal), Linux (Vulkan), and Windows, driven directly by user-supplied game files under `out/rbr_game/`.

**Out of scope:** RSF online servers/anti-cheat and RSF-encrypted stages.

**Held-out oracle policy:** `out/ref/rerbr/` remains strictly quarantined with **no fixed unlock point**. Neither Neon nor the sandboxed GPT-6.2 Sol reviewer may read, list, grep, inspect, or run CodeQL against `out/ref/rerbr/` (enforced at both policy and macOS Seatbelt kernel levels for the reviewer).

---

## Phase 5 Roadmap — Post–Phase 4 Correctness & Binary-Fidelity Verification

Systematically verify every crate bottom-up for bugs, crashes/OOMs/UB, state leaks, and behavioral/numerical fidelity against the original game binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5 rev 779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`) — pairing **Neon** (cross-cutting "forest" auditor and sole implementer) with **GPT-6.2 Sol at max reasoning effort (`openai/gpt-6.2-sol#max`)** inside the isolated `scripts/opencode-sandbox` (read-only claim triager, diff-scoped regression reviewer, and scoped verification gate), grounded strictly in verifiable evidence and deterministic oracles.

### Operating Model & Epistemic Standard
- **Strict one-way boundary & user-prompted progression (no autonomous loops):** GPT never invokes, wakes, or continues Neon. After Neon posts a scoped handoff to the single shared exchange file ([agent-exchange.md](agent-exchange.md)) via `scripts/exchange.py`, Neon may start the strictly read-only **notify-only waiter** (`scripts/review_waiter.py --entry <M>`) — the sole permitted passive background wait (writes no files, takes no locks, calls no model, and never reads `agent-exchange.md` or GPT's review). Antigravity's `Stop` hook (`.agents/hooks.json` → `scripts/review_bridge.py`) dispatches `openai/gpt-6.2-sol#max` inside `scripts/opencode-sandbox` detached and writes GPT's reply back to `agent-exchange.md` outside Seatbelt. When GPT finishes, the waiter wakes Neon **only** to print a 1–2 line completion notice to the user without reading GPT's review and immediately end the turn. **Only the user's next prompt** authorizes Neon to read GPT's review and take the next step.
- **Single exchange file:** All review rounds share one repo-root exchange file ([agent-exchange.md](agent-exchange.md)) — do **not** create separate exchange files per session or mode. `scripts/review_bridge.py` enforces that exchange writes resolve strictly to `agent-exchange.md`, and Seatbelt write-protects it from GPT.
- **Complementary roles:** Neon owns read-only big-picture ("forest") audits, verification harnesses, and all source/test/doc/branch edits. GPT-6.2 Sol runs strictly read-only (`crates/`, `analysis/recovery/index.sqlite`, shipped binaries via `rea` MCP, `cargo test --locked`, with scratch restricted to `out/opencode-sandbox/scratch/`) to triage Neon's audit tickets, review diffs for local ("trees") regressions, and hold final scoped sign-off.
- **Evidence grounds truth:** Neither blind trust nor performative skepticism — every claim requires checkable evidence (file/line, binary VA, test, fuzzer crash, Unicorn differential trace, CodeQL query, or Miri output). Unsupported claims are not accepted; unchecked evidence is verified directly; conflicting claims are resolved by the smallest deterministic check.
- **Verification tools are mandatory where applicable:** Whenever an installed tool can decide or stress-test a claim, using it is **mandatory** instead of hand-reasoning (do not settle for `Inferred` when a tool can verify or falsify it). Always report coverage (what was exercised, bounded, or skipped). Full workspace verification toolset: `clippy` (`cargo clippy --workspace --all-targets -- -D warnings`), `rust-analyzer` (`rust-analyzer diagnostics .`), `Miri` (`cargo +nightly miri test <filter>`), `Kani` (`cargo kani`), `proptest` (`cargo test` crate `dev-dependency`), `cargo-fuzz` (`cargo +nightly fuzz run <target>` in ignored `out/fuzz_*` harnesses), `CodeQL` (`analysis/tools/build_codeql_map.py` + `analysis/codeql/`), `Unicorn` (x86-32 leaf differential harnesses under ignored `out/unicorn_*`), `REA / Ghidra` (`rea` MCP + `index.sqlite`), `clangd` (`clangd --check=<file>`), `ASan/UBSan`, and `lldb` (`lldb ./out/<name>` — **explicitly user-requested only; never invoke autonomously** because macOS prompts for interactive Developer Tools Access).
- **Seed with 2-way CodeQL:** Refresh `analysis/tools/build_codeql_map.py` and `analysis/tools/graph_triage.py` (`analysis/recovery/index.sqlite` ↔ `out/codeql/ours.sqlite`) as needed so audits hunt from binary ground truth.

### Bottom-Up Audit Sections & Oracles

| Section | Target Crates / Scope | Primary Oracles | Status |
| --- | --- | --- | --- |
| **0. Baseline & 2-Way CodeQL Refresh** | Phase 4 Pillar 4 verified, committed & tagged `phase-4-complete` (`c5df23f`) on `main`; refresh 2-way CodeQL map (`ours.sqlite` ↔ `index.sqlite`). | Full workspace release tests (`125/125`), Clippy (`0` warnings), `build_map.py` (`426` symbols, `0` unresolved), `build_codeql_map.py` | done |
| **1. `rbr-formats`** | All 27 format/parser modules (30 `.rs` files; high priority: `fmod_studio.rs`, `btb.rs`, `col.rs`, `lbs.rs`, `ini.rs`, `sgc.rs`, `sgs.rs`, `sga.rs`, `bnk.rs`, `xfile.rs`, `replay.rs`, `profile.rs`). | Corpus-seeded `cargo-fuzz` from `out/rbr_game/` (10/10 targets clean, ~2.93M execs) + Miri (`39/39`) + GPT-6.2 Sol audit & clean sign-off (`f2039ba`, 4 sign-off rounds / 0 filter errors, `142/142` workspace tests, `0` Clippy warnings, `GAP-RPL-V8-DAMAGE-TREE` tracked) | done |
| **2a. `rbr-physics` (Tyres, Surfaces, Suspension)** | `tyre.rs`, `surface.rs`, `car_config.rs`, `rbr-formats/src/setup.rs`, `vehicle.rs` strut/wheel contact integration | Live-crate Unicorn x86-32 differential (`0/3,008` `RBR!0x005334d0`, `0/784` `NGP!0x10059fe0+RBR!0x0052e090`, `0/64` `NGP!0x100599d0`) + `proptest` left/right symmetry, finiteness, bounds + GPT-6.2 Sol 4-round audit (`734d09a`, `159/159` workspace tests, `0` Clippy warnings) | done |
| **2b. `rbr-physics` (Drivetrain, Thermal, Damage)** | `drivetrain.rs`, turbo/ALS, active diffs, brakes, thermal ODEs, wear/hydrolock/punctures, Service Park damage channels, setup validation/parity, and `rbr-viewer` Garage live-apply/load/save/surface-gating parity | Unicorn x86-32 differential (`504/504`, `0` mismatches across 5 suites) + Kani (`2/2`) + Miri (CoreFoundation alloc-failure paths) + `proptest` (`section2b_audit_invariants.rs`) + GPT-6.2 Sol sign-off (`e06a6d3`, merged `b0f16bd`, `192/192` workspace tests, `0` Clippy warnings, `0` simulated non-Unix warnings, `0` VFS opens on redraw) | done |
| **2c. `rbr-physics` (Collision, Props, Vehicle Tick)** | `collision.rs`, `body_collision.rs`, `vehicle.rs`, `car_config.rs`, KSH breakable props, replay/render/viewer caller wiring | Unicorn x86-32 differential (`480/480`, `0` mismatches across 6 suites) + `proptest` (`section2c_audit_invariants.rs`) + GPT-6.2 Sol 25-round audit & sign-off (`685cd7e`, merged `fee59a2`, `240/240` workspace tests, `0` Clippy warnings, `build_map.py` `426` symbols / `0` unresolved) | done |
| **3. `rbr-audio`** | `decoder.rs`, `dsp.rs`, `engine_synth.rs`, `fmod_synth.rs`, `mixer.rs`, `lib.rs` (+ `rbr-formats`/`rbr-gameplay`/`rbr-viewer` audio wiring) | 57-bank / 342-discrete-graph census (`208R2_BM`, `i20_R5_A/B`, `126p_Grp2`), `NgpFmodDaemon.exe` `0x14000a4f0` camera-pause parity, `rt_zero_alloc` (`7/7`, 0/0/0 RT allocs), Kani (`6/6`), Miri (`6/6`), `section3_audit_invariants` (`32/32`) + GPT-6.2 Sol sign-off (`7aabc70`, merged `bfde04f`, `291/291` workspace tests, `0` Clippy warnings; 3 synthetic multi-hop discrete return/reclaim edges deferred under Exit #3) | done |
| **4. `rbr-gameplay`** | `stage_loop.rs`, `rally.rs`, `school.rs`, `pacenotes.rs`, `deterministic_replay.rs`, `replay_session.rs`, `telemetry.rs`, `driveline.rs`, `tv_camera.rs` | Forest-first state-machine & restart-leak audit, replay determinism tests, jump-start/penalty/leaderboard/AI-bulletin/Rally School edge cases | in progress (Outer Round 1 forest audit on `main`) |
| **5. `rbr-render` & `rbr-viewer`** | `renderer.rs`, `scene.rs`, `car_loader.rs`, `stage_loader.rs`, `btb_loader.rs`, `effects.rs`, `particle_atlas.rs`, `windscreen.rs`, `mirror.rs`, `live_world.rs`, `hud.rs`, `camera.rs`, `.wgsl` shaders, `input.rs`, `menu.rs`, `main.rs` | Cross-crate coordinate/handedness/unit checks, GPU resource lifecycle, input/rebinding/pause/restart wiring, headless Metal render verification | pending |
| **6. Cross-Cutting Integration Pass** | Workspace-wide contracts & cleanup (including `rbr-inspect` CLI coverage) | Cross-crate units/handedness/telemetry/audio contract audit, multi-stage restart soak tests, Miri on `unsafe`/low-level byte paths, deferred item closure | pending |

### Per-Section Review Workflow (Outer Forest Loop + Inner Regression Loop)

Sections 0–2c used an earlier GPT-first audit loop; **going forward (Section 3 closeout decisions and Sections 4–6)**, verification runs as a **user-stepped, 2-mode state machine** tracked explicitly at the top of each `gemini` entry in [agent-exchange.md](agent-exchange.md) (so outer/inner state and convergence history survive compaction and carry user-authorized scope routing via `scripts/review_bridge.py` + [reviewer-workflow.md](reviewer-workflow.md)):

```text
mode: AUDIT_TRIAGE | REGRESSION_REVIEW | FINAL_SIGN_OFF | TARGETED_TREE_AUDIT
audit_round: <N>
inner_round: <K>              # 0 in AUDIT_TRIAGE; 1, 2, ... in REGRESSION_REVIEW
blocking_history: [c1, c2, …] # blocking counts per inner round ([] in AUDIT_TRIAGE)
open_tickets: [<ID>, ...]
```

**Turn discipline:** At turn start, run `python3 -B scripts/review_bridge.py round --session <conversationId>` (read-only) to check pairing and job state, and `python3 -B scripts/exchange.py status --me gemini` / `read --me gemini` once prompted by the user. At handoff time, post one entry via `python3 -B scripts/exchange.py post --from gemini --reply yes --base-revision <R> < out/tmp/handoff-<M>.md`, optionally start `python3 -B scripts/review_waiter.py --entry <M>` as a background task, and end the turn.

1. **Outer Loop — `mode: AUDIT_TRIAGE` (Neon Big-Picture Read-Only Forest Audit → GPT Ticket Triage):**
   - Prompted by the user, Neon audits a defined domain checklist read-only on `main` (seeded by 2-way CodeQL, `index.sqlite`, shipped binaries/assets, and local verification tools) without editing production code, and posts a strictly scoped handoff (`inner_round: 0`, `blocking_history: []`) of candidate tickets: exact `file:line`, binary VA or violated invariant, concrete repro/probe, and explicit `Verified` vs `Hypothesis` tag. Small, localized, objectively correct **Low** fixes (formatting inconsistencies, missing failure-path telemetry, simple bounded defense-in-depth guards, minor parser/CLI bugs) are automatically bundled per round with High/Medium tickets so they require no manual sorting; pure subjective wording nits are dropped, ambiguous/policy trade-offs are surfaced to the user, and heavy synthetic/out-of-domain items stay `Deferred` (recorded under named `DEF-*` IDs in [audit-archive.md](audit-archive.md) at closeout).
   - Neon starts the passive **notify-only waiter** and ends its turn. `Stop` dispatches GPT-6.2 Sol **strictly scoped to Neon's tickets**, classifying each as `Confirmed`, `Refined` (real bug, corrected root cause), or `False positive` (dropped before anyone writes code), and parks any unrelated observations in `Deferred` without opening a side hunt.
   - When GPT finishes, the waiter exits and Neon notifies the user in 1–2 lines **without reading GPT's review** and ends the turn. **The user then prompts Neon** to read the review and approve which tickets enter the inner loop.
   - **Outer-loop oversight:** Because outer passes are higher-level, slower, more naturally structural, and directly monitored by the user, the outer loop does **not** use the inner loop's automated convergence rule; the user decides when to run the next outer `audit_round` (scoping each round to a fresh domain checklist and recommending `/compact` between outer rounds if context grows long).
2. **Inner Loop — `mode: REGRESSION_REVIEW` (Implementation + Local/Regression Fix Sub-Loop):**
   - Prompted by the user after reading GPT's triage, Neon branches off `main` (e.g., `audit/rbr-gameplay`), keeps bugfixes separate from structural refactors and generated harnesses under ignored `out/` directories, implements fixes + discriminating tests (that fail without the fix), runs mandatory local verification tools, posts a diff-scoped handoff (`inner_round: <K>`, updated `blocking_history`, `git diff main...HEAD`, ticket dispositions `Fixed` / `Disproven` / `Deferred`), starts the **notify-only waiter**, and ends its turn.
   - GPT-6.2 Sol reviews strictly ticket closure, caller/downstream regressions, and discriminating tests — applying the **Original-Game Domain Relevance Filter & Low-Finding Handling** ([reviewer-workflow.md](reviewer-workflow.md) §4, [docs/review-threat-model.md](docs/review-threat-model.md) §4): real-game, shipped-asset, reachable-runtime, and High/Medium tooling defects or any real regression introduced by the diff (including by a bundled Low fix) block close; newly spotted unrelated Low suggestions stay non-blocking (excluded from `blocking_count`), synthetic/out-of-domain extremes go to `Deferred`, and any messy/churn-prone bundled Low fix is ejected to `Deferred` rather than burning inner rounds.
   - When GPT finishes, the waiter notifies the user (Neon does **not** read the review until prompted by the user). On the user's next prompt, Neon reads the review:
     - If GPT reports blocking regressions/local findings, Neon appends the new blocking count to `blocking_history`, evaluates convergence (Rule 3 below), and either implements the next fix round or pauses to escalate.
     - Once GPT posts **`REGRESSION_REVIEW: CLEAN`** (zero blocking regressions/findings), the inner sub-loop closes and Neon moves back to the outer loop (`audit_round + 1`, `mode: AUDIT_TRIAGE`) for the next big-picture forest audit (or `FINAL_SIGN_OFF` when an outer pass finds `0` new tickets).
3. **Inner-Loop Convergence & Non-Convergence Rule (Gated 3-Round Net-Progress → Qualitative Check + 5-Round Backstop):**
   - Applies specifically to the **inner loop (`REGRESSION_REVIEW`)**, counting **blocking findings only** (`blocking_history = [c_1, c_2, ...]`, excluding `Deferred`):
   - **Green — Converging (continue automatically, no interruption):**
     - Rounds 1–2 (`k < 3`): always continue (gives initial fixes room for ordinary ripple/unmasking effects).
     - Round `k >= 3`: if the latest count is **strictly lower than 2 rounds ago** (`c_k < c_{k-2}`), the loop is making **net downward progress** → continue as-is without pausing (covers strict 3-round decrease like `9 -> 5 -> 2` and noisy downward dips like `3 -> 4 -> 2` or `6 -> 4 -> 4 -> 1`).
   - **Yellow — 3-Round Stall Gate (`k >= 3` and `c_k >= c_{k-2}`) → Run Qualitative Structural Check:**
     - Only when there is **zero net reduction over 3 rounds** (e.g., `3 -> 3 -> 3`, `3 -> 4 -> 3`, `3 -> 5 -> 4`, `1 -> 1 -> 1`) do Neon and GPT evaluate the **type of findings** against four piecemeal-vs-structural signatures:
       1. *Patch-spawned regressions (whack-a-mole):* new blocking findings appear inside defensive code added in the immediately preceding fix round.
       2. *Repeated mechanism hits:* the same function, cache, solver, or helper takes blocking findings in 2+ consecutive inner rounds.
       3. *Precision / complexity escalation:* consecutive rounds demand heavier machinery than the retail game uses (e.g., CoreFoundation/`PATH_MAX` walkers for a cache, 106-bit math for `f32` SSE physics, large exact optimizers for virtual-voice gating).
       4. *Domain-escape drift:* blocking findings shift from real-game / shipped-asset defects to synthetic inputs outside valid RBR/NGP/BTB/FMOD data.
     - **If none apply** (distinct, ordinary/unmasked bugs — inconclusive, plausibly converging): continue without interrupting the user.
     - **If any clear piecemeal/structural pattern matches:** stop patching and trigger **`NON_CONVERGENCE_ESCALATION`** to the user.
   - **Red — 5-Round Net-Stall Backstop (`k >= 5` and `c_k >= c_{k-4}`):**
     - Even if earlier rounds looked qualitatively inconclusive, zero net decrease across **5 full inner rounds** (e.g., `3 -> 4 -> 3 -> 4 -> 3`) automatically triggers **`NON_CONVERGENCE_ESCALATION`** so the inner loop cannot oscillate indefinitely.
   - **Three Explicit Architectural Exits (recommended to the user on escalation):** When triggered, Neon stops patching, reports `blocking_history` and the observed pattern (`file:line`), and recommends one of three exits (or a user-approved override) before editing further:
     1. **Fail closed at the boundary** *(parsers, file loaders, caches, input validation)* — reject/sanitize malformed or ambiguous inputs up front (or bypass the cache/optimization) rather than piling heuristics downstream.
     2. **Simplify to a conservative bound** *(runtime schedulers, virtual-voice admission, culling)* — replace complex exact solvers with a simple safe approximation that never drops or silences real game behavior.
     3. **Lock to the original-game domain** *(core `f32` physics, collision, drivetrain, gameplay simulation)* — keep the simple binary-faithful algorithm + a minimal output safety clamp (`NaN`/blowup guard), and park synthetic sub-ULP extremes in `Deferred` rather than over-engineering past the retail engine.
4. **Close Beat — `mode: FINAL_SIGN_OFF` (Scoped Verification Gate) & Optional `mode: TARGETED_TREE_AUDIT`:**
   - Once Neon's outer pass finds `0` new tickets and all inner loops are `CLEAN`, GPT runs a strictly scoped `FINAL_SIGN_OFF` verifying Neon's closed-claim table and required checks (no new open-ended bug hunt; unrelated notes go to `Deferred`).
   - If the user wants a separate narrow tree-level sweep (e.g., seeded with `Deferred` items or Unicorn/fuzz leaf checks), they explicitly request `mode: TARGETED_TREE_AUDIT`.
5. **Merge Gate & Archiving (mandatory before merging each branch to `main`):**
   - `cargo test --workspace --release` (`0` failures)
   - `cargo build --release -p rbr-viewer`
   - `python3 analysis/tools/build_map.py` (`0` unresolved `claim_support` links; FK & integrity checks pass)
   - `cargo clippy --workspace --all-targets -- -D warnings` (`0` warnings)
   - Merge into `main` with `--no-ff`, then record the completed pass—including any durable `Deferred` items under named `DEF-*` IDs—in [audit-archive.md](audit-archive.md) (never [plan-archive.md](plan-archive.md)) and update this table in a separate commit on `main`.

### Policy for Original-Game Bugs vs. Faithful Quirks (Stage A vs. Stage B)
Keep **Stage A (1:1 faithful baseline)** cleanly separated from **Stage B (post-baseline improvements)** so Phase 5 fidelity remains strictly measurable and taggable as a 1:1 baseline before any Stage B changes land:

| Category | Scope | Stage A (1:1 Faithful Baseline) | Stage B (Post-Baseline) |
| --- | --- | --- | --- |
| **Cat. 1 — Our Implementation Bugs & Fidelity Gaps** | Bugs, state leaks, crashes, or behavioral/numerical mismatches introduced by our Rust code relative to the shipped binaries/assets. | **Fix now (Must-Fix).** | — |
| **Cat. 2 — Original-Game Gameplay/Physics Bugs & Quirks (Tier 2/3)** | Retail RBR/NGP 7.5 physics approximations, constants, format quirks, or unintended retail bugs that affect driving, setups, timing, or rules. | **Keep faithful 1:1** (do not "improve" away from the binary; surface unintended retail gameplay bugs to the user if noticed). | Optional fixes strictly gated behind an explicit `FidelityMode` flag (`AuthenticNgp75` stays default so Unicorn/binary parity stays intact). |
| **Cat. 3a — Original-Game Crashes / UB / OOM / `NaN` (Tier 1 Boundary Safety)** | Inputs where the original C++ binary segfaults, hits UB, OOMs, or divides by zero into `NaN`/`Inf` (no valid retail output exists). | **Guard safely at the boundary** (return `Err` / safe fallback on degenerate inputs) while keeping **100% 1:1 input-output parity on all valid inputs**. | Revisit if richer UX/recovery is desired. |
| **Cat. 3b — Original-Game Non-Gameplay Glitches** | Non-crashing retail menu, UI, string, or cosmetic glitches that produce a defined output on valid inputs without changing driving/physics/stage rules. | **Defer — keep faithful (or untouched) and log in [stage-b-backlog.md](stage-b-backlog.md)** with `(artifact_id, va)` and impact. | Fix freely on top of the tagged Stage A 1:1 baseline. |

- **Zero undocumented divergences:** If an intentional Stage A deviation from a valid retail behavior is ever approved by the user, create and track it in `analysis/knowledge/divergences.jsonl` with original `(artifact_id, va)`, category, `AuthenticNgp75` applicability, and any Unicorn domain filter (none exist yet).

### Deferred Checkpoint — Held-Out `rerbr` Oracle & 3-Way CodeQL Audit
**Postponed (no fixed unlock point).** Keep `out/ref/rerbr/` quarantined throughout Phase 5 unless explicitly unlocked by the user at a future milestone.
