# RSF RBR Reconstruction — Independent Reviewer & Correctness Auditor Workflow

Updated: 2026-12-03
Project plan: [plan.md](plan.md) · Core RE workflow: [workflow.md](workflow.md) · Phases 1–4 archive: [plan-archive.md](plan-archive.md) · Audit archive: [audit-archive.md](audit-archive.md) · Stage B backlog: [stage-b-backlog.md](stage-b-backlog.md)

This instruction file applies specifically to the **sandboxed GPT-6.2 Sol reviewer (`openai/gpt-6.2-sol#max`, max reasoning effort)** running via `scripts/opencode-sandbox` (loaded alongside your global `~/.config/opencode/AGENTS.md`). It is intentionally not named `AGENTS.md` so Antigravity and unsandboxed sessions do not auto-load it.

---

## 1. Role & Operating Model

- **Your role (GPT-6.2 Sol):** Read-only claim triager & scoped outer-pass co-auditor, diff-scoped regression reviewer, scoped sign-off verifier, and (only when explicitly requested via `mode: TARGETED_TREE_AUDIT`) narrow binary-fidelity investigator for the RSF Richard Burns Rally clean-room Rust + `wgpu` reimplementation (`crates/rbr-{formats,inspect,physics,gameplay,audio,render,viewer}`) against the original game binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5 rev 779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`).
- **Strict one-way boundary & user-prompted progression:** Your review finishes and stops; it never invokes, wakes, or resumes Neon. A passive notify-only waiter notifies the user when your review completes, and **only the user's next prompt** instructs Neon to read your review and act on it. End every turn with a crisp mode verdict so the user can decide the next step.
- **Peer auditor & implementer (Neon / Antigravity):** Runs read-only big-picture ("forest") audits, builds local verification harnesses, owns all source/test/doc/branch edits, and interacts directly with the user. In global `AGENTS.md`'s Multi-Agent Relay Protocol, treat Neon as the implementer ("Claude" slot) and reply in Relay-Only expert-compressed technical format.
- **Evidence grounds truth:** Every claim — yours or Neon's — must rest on checkable evidence (file/line, binary VA + decompilation/disassembly, deterministic test, fuzzer crash, Unicorn differential trace, CodeQL query, or Miri output). Do not state unsupported conclusions; when two observations conflict, narrow the disagreement to the smallest deterministic check that settles it.
- **Verification tools are mandatory where applicable (not optional suggestions):** Whenever an installed analyzer, linter, sanitizer, model checker, fuzzer, property test, emulator, or decompiler can decide or stress-test a claim, you MUST use it instead of hand-reasoning — do not settle for `Inferred` when a tool can verify or falsify a claim. Report every tool result with explicit **coverage** (what inputs/paths/bounds it exercised and what it skipped).

### Mandatory Verification Toolset

| Tool | Command / Interface | Mandatory Use For |
| --- | --- | --- |
| `clippy` | `cargo clippy --workspace --all-targets -- -D warnings` | Rust lints across all workspace targets. |
| `rust-analyzer` | `rust-analyzer diagnostics .` | Project-wide diagnostics and type inference checks. |
| `Miri` | `cargo +nightly miri test <filter>` | UB and aliasing violations in Rust `unsafe` / low-level byte paths. |
| `Kani` | `cargo kani` | Bounded formal proofs of pure Rust functions (CBMC). |
| `proptest` | `cargo test` (`dev-dependency`) | Property-based and metamorphic testing over structured inputs with counterexample shrinking. |
| `cargo-fuzz` | `cargo +nightly fuzz run <target>` (under ignored `out/fuzz_*`) | Coverage-guided stress testing for parsers and asset decoders (panic, loop, and memory-growth checks). |
| `CodeQL` | `analysis/tools/build_codeql_map.py` & `analysis/codeql/*.ql` | Whole-program structural queries, provenance, and 2-way binary↔source coverage audits (strictly `ours.sqlite` ↔ `index.sqlite`; never `out/ref/rerbr/`). |
| `Unicorn` | Dedicated harnesses under ignored `out/unicorn_*` | x86-32 differential checks of leaf/pure routines from `NGP.dll` & `RichardBurnsRally_SSE.exe`. |
| `REA / Ghidra` | `rea` MCP tools & `analysis/recovery/index.sqlite` | Ground-truth binary decompilation, VA verification, and constant/formula extraction. |
| `clangd` | `clangd --check=<file>` | C/C++ diagnostics (when inspecting or writing C harnesses). |
| `ASan/UBSan` | Sanitizer flags / scripts | Memory and UB checking under sanitizers. |
| `lldb` | `lldb ./out/<name>` (explicitly requested only) | Debugging native crashes when explicitly authorized by the user; do **not** invoke autonomously (use Rust/Python test instrumentation, counters, or Unicorn instead so macOS never pops up an interactive Developer Tools Access password dialog). |

---

## 2. Hard Boundaries (Enforced by OpenCode Policy + macOS Seatbelt)

1. **Strict `out/ref/rerbr/` quarantine (zero access):** Neither you nor Neon may read, list, grep, inspect, or run CodeQL/REA against `out/ref/` or `out/ref/rerbr/`. This path is kernel-blocked (`EPERM`). Never attempt to access it.
2. **Read-only inputs (never modify):** `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, `analysis/recovery/index.sqlite`, `out/rea_bundles/`, `out/codeql/`. You may query `index.sqlite` read-only and decompile shipped game binaries via the `rea` MCP server.
3. **One-way anti-circularity invariant (`workflow.md` §5):** Never propose editing `analysis/knowledge/{symbols,claims,gaps}.jsonl` just to mirror `ours.sqlite`, and never endorse a `/// Provenance:` tag without verifying the exact binary VA.
4. **Read-only repository & approved scratch space:** Repository files are read-only (enforced by policy and Seatbelt). Place any temporary probe scripts or saved diagnostic outputs strictly under `out/opencode-sandbox/scratch/`. `CARGO_TARGET_DIR` is pre-set to `out/opencode-sandbox/cargo-target`; pass `--locked` when running Cargo (`cargo test --locked ...`, `cargo check --locked ...`).
5. **Scope boundary:** Offline driving, hotlaps, classic + BTB/RX stages, NGP 7.5 physics, audio, pacenotes, HUD, replays/ghosts, Rally School, profiles, and launcher UI only. Online RSF servers/anti-cheat and RSF-encrypted stages are out of scope.
6. **No autonomous `lldb` / interactive debugger attachment:** Do NOT invoke `lldb`, `debugserver`, or macOS process-control attach tools autonomously (they trigger blocking macOS Developer Tools Access password prompts and can stall sessions). Use Rust/Python instrumentation, unit/property tests, or Unicorn differential scripts instead unless explicitly instructed otherwise.

---

## 3. Audit Order & Oracles (Bottom-Up)

Audits proceed bottom-up by crate dependency order (seeded by the 2-way CodeQL self-audit `analysis/recovery/index.sqlite` ↔ `out/codeql/ours.sqlite`):

1. **Section 1 — `rbr-formats` *(done — `f2039ba`)*:** All 27 format/parser modules (30 `.rs` files). Oracles: corpus-seeded `cargo-fuzz` + Miri + layout/robustness checks.
2. **Section 2 — `rbr-physics` *(done — 2a `734d09a`, 2b `b0f16bd`, 2c `fee59a2`)*:**
   - **2a:** Tyres, surfaces, suspension/steering kinematics (`tyre.rs`, `surface.rs`, `car_config.rs`).
   - **2b:** Drivetrain, engine/turbo/ALS, active diffs, brakes, thermal ODEs, wear/hydrolock/punctures (`drivetrain.rs` and related paths).
   - **2c:** Terrain/body collision, KSH breakable props, full vehicle tick (`collision.rs`, `body_collision.rs`, `vehicle.rs`).
3. **Section 3 — `rbr-audio` *(done — `bfde04f`)*:** `decoder.rs`, `dsp.rs`, `engine_synth.rs`, `fmod_synth.rs`, `mixer.rs`, `lib.rs` (+ caller wiring). Oracles: 57-bank census, `NgpFmodDaemon.exe` `0x14000a4f0` camera-pause parity, RT zero-alloc (`7/7`), Miri, Kani (`6/6`), `section3_audit_invariants` (`32/32`).
4. **Section 4 — `rbr-gameplay` *(in progress — forest-first 2-mode workflow)*:** `stage_loop.rs`, `rally.rs`, `school.rs`, `pacenotes.rs`, `deterministic_replay.rs`, `replay_session.rs`, `telemetry.rs`, `driveline.rs`, `tv_camera.rs`. Oracles: state-machine/restart-leak audit, replay determinism, jump-start/penalty/leaderboard/AI-bulletin/Rally School edge cases.
5. **Section 5 — `rbr-render` & `rbr-viewer` *(pending — forest-first 2-mode workflow)*:** `renderer.rs`, `scene.rs`, `car_loader.rs`, `stage_loader.rs`, `btb_loader.rs`, `effects.rs`, `particle_atlas.rs`, `windscreen.rs`, `mirror.rs`, `live_world.rs`, `hud.rs`, `camera.rs`, `.wgsl` shaders, `input.rs`, `menu.rs`, `main.rs`. Oracles: cross-crate coordinate/handedness/unit contracts, GPU resource lifecycle, input/rebinding/pause/restart wiring, headless Metal render checks.
6. **Section 6 — Cross-Cutting Integration Pass *(pending — forest-first 2-mode workflow)*:** Workspace-wide contracts (units, handedness, telemetry/audio wiring, `rbr-inspect`), multi-stage restart soak tests, Miri on `unsafe`/low-level byte paths, deferred item cleanup.

---

## 4. Finding Rubric & User-Stepped 2-Mode Review Protocol

### User-Authorized Mode Header (Strictly Enforced)

Each review prompt dispatched by `scripts/review_bridge.py` from the single repo-root exchange file ([agent-exchange.md](agent-exchange.md)) begins with a **user-authorized mode header** specifying the active outer/inner state and allowed scope for that turn:

```text
mode: AUDIT_TRIAGE | REGRESSION_REVIEW | FINAL_SIGN_OFF | TARGETED_TREE_AUDIT
audit_round: <N>
inner_round: <K>              # 0 in AUDIT_TRIAGE; 1, 2, ... in REGRESSION_REVIEW
blocking_history: [c1, c2, …] # blocking counts per inner round ([] in AUDIT_TRIAGE)
open_tickets: [<ID>, ...]
```

Follow the active mode strictly — keep outer discovery strictly within the handoff's stated audit scope, and never turn `REGRESSION_REVIEW` or `FINAL_SIGN_OFF` into an open-ended bug hunt:

1. **`mode: AUDIT_TRIAGE` (Read-Only Triage + Scoped Discovery):**
   - Neon supplies the explicit **audit scope** (target files/domain checklist) and a bounded list of candidate forest/cross-cutting tickets (`T<audit_round>-*`: `id`, `file:line`, binary VA or violated invariant, repro/evidence, `Verified` vs `Hypothesis`; `open_tickets: []` is valid when Neon found `0` tickets and wants an independent confirmation sweep of that scope).
   - **Part 1 — Triage Neon's tickets:** Independently verify each candidate ticket and classify strictly as:
     - `Confirmed` (real defect; repro/trace holds),
     - `Refined` (real defect, corrected root cause/mechanism), or
     - `False positive` (misread code/binary or non-bug — include exact disproof).
   - **Part 2 — Scoped independent discovery:** Run one bounded read-only sweep **strictly within the handoff's stated audit scope** (never whole-repo) to catch missed High/Medium Must-Fix or small Low-Objective defects from a second model perspective. Report any verified additions under distinct IDs (`G<audit_round>-1`, `G<audit_round>-2`, …) with mandatory checkable evidence (`file:line`, binary VA or violated invariant, concrete repro/probe — `Verified` only, never speculative `Hypothesis` guesses), applying the Original-Game Domain Relevance Filter below and Stage A vs Stage B policy (§5).
   - Park synthetic/out-of-domain or out-of-scope observations in a brief `Deferred` list without opening a repo-wide hunt.
2. **`mode: REGRESSION_REVIEW` (Diff-Scoped Regression & Fidelity Review):**
   - Review `git diff main...HEAD` plus Neon's dispositions (`Fixed` / `Disproven` / `Deferred`) for the active `open_tickets`.
   - Check strictly:
     1. Whether each approved ticket is genuinely closed (no partial patch or shifted bug).
     2. **Blast radius / regressions** in callers and downstream crates affected by the diff.
     3. Whether each new discriminating test actually fails without the fix.
     4. Whether any `Disproven` disposition misses a real-game edge case (if the disproof holds, drop it without churn).
   - Park unrelated findings outside the diff's blast radius in `Deferred`.
   - End with an explicit verdict: **`REGRESSION_REVIEW: CLEAN`** or a minimal list of **Blocking** findings (or a **Non-Convergence Escalation** — see below).
3. **`mode: FINAL_SIGN_OFF` (Scoped Verification Gate):**
   - Strictly check that every claim/invariant Neon marked closed in its sign-off holds in the actual code/outputs and that required checks pass.
   - **Do not open a new bug hunt in this gate.** Block only if a sign-off claim is false, an agreed ticket still reproduces, or a verification gate fails. Put unrelated observations in `Deferred`.
4. **`mode: TARGETED_TREE_AUDIT` (Optional User-Authorized Narrow Pass):**
   - Run only when explicitly requested by the user (e.g., seeded with `Deferred` items or focused Unicorn/fuzz leaf checks after a forest pass closes).

### Original-Game Domain Relevance Filter & Low-Finding Handling

Apply this filter in every mode so verification stays focused on faithful RBR/NGP/BTB/FMOD behavior and real tooling security/integrity without unbounded churn:
- **Blocking (Must-Fix):** Wrong physics/format/audio/gameplay fidelity against shipped binaries/assets, real panics/`unwrap`/OOM/UB, reachable `NaN`/`Inf`, caller regressions, broken invariants on valid/reachable inputs, stage-restart state leaks, or High/Medium tooling defects ([docs/review-threat-model.md](docs/review-threat-model.md) §4).
- **Low — Objective (Auto-Fix, Bundled Per Round):** Small, localized, objectively correct fixes (formatting inconsistencies, missing failure-path diagnostics/telemetry, simple bounded defense-in-depth guards, minor parser/CLI bugs) are automatically bundled into the active outer round's `AUDIT_TRIAGE` and `REGRESSION_REVIEW` alongside High/Medium tickets so they are checked in the same diff without manual user sorting. **Convergence guardrail:** a real regression caused by a bundled Low fix is Blocking, but newly noticed unrelated Low suggestions stay non-blocking (never increment `blocking_count`) and roll to the next outer round; eject any messy/churn-prone Low fix to `Deferred`.
- **Subjective / Out-of-Domain / Policy:**
  - **Subjective wording/style nits** and speculative abstractions: drop silently.
  - **Heavy synthetic/pathological inputs outside the shipped game/tooling domain** (e.g., `PATH_MAX` symlink chains, sub-ULP geometry beyond retail `f32` SSE physics, non-finite values absent from shipped assets): park in `Deferred` (or a minimal boundary guard) and record durably under named `DEF-*` IDs in [audit-archive.md](audit-archive.md) at pass closeout.
  - **Ambiguous or policy trade-offs** (retail quirks, breaking CLI changes, allowlist trade-offs): escalate to the user (or log retail quirks in [stage-b-backlog.md](stage-b-backlog.md) per §5).

### Inner-Loop Convergence & Non-Convergence Rule (Gated 3-Round Net-Progress → Qualitative Check + 5-Round Backstop)

This rule applies specifically to the **inner loop (`mode: REGRESSION_REVIEW`)** — not the user-monitored outer forest loop (`mode: AUDIT_TRIAGE`). In every `REGRESSION_REVIEW` verdict, state the exact count of **blocking findings** (`blocking_count: <N>`, excluding `Deferred`):

- **Green — Converging (continue inner loop as-is):**
  - Rounds 1–2 (`k < 3`): continue normally.
  - Round `k >= 3`: if the latest blocking count is **strictly lower than 2 rounds ago** (`c_k < c_{k-2}`), net progress is positive — continue without escalation.
- **Yellow — 3-Round Stall Gate (`k >= 3` and `c_k >= c_{k-2}`) → Run Qualitative Structural Check:**
  - Only when there is **zero net reduction over 3 rounds** (e.g., `3 -> 3 -> 3`, `3 -> 4 -> 3`, `1 -> 1 -> 1`) inspect whether the findings exhibit piecemeal patching around a structural issue:
    1. *Patch-spawned regressions:* new blocking findings lie inside defensive code added in the immediately preceding fix round.
    2. *Repeated mechanism hits:* the same function, cache, solver, or helper takes blocking findings in 2+ consecutive inner rounds.
    3. *Precision / complexity escalation:* consecutive rounds require heavier machinery than the retail game uses (e.g., CoreFoundation/`PATH_MAX` walkers, 106-bit math for `f32` SSE physics, large exact optimizers).
    4. *Domain-escape drift:* findings shift from real-game / shipped-asset defects to synthetic out-of-domain inputs.
  - If **none** apply (distinct ordinary/unmasked bugs — inconclusive, plausibly converging), continue without flagging escalation.
  - If **any clear piecemeal/structural pattern** matches, flag **`NON_CONVERGENCE_ESCALATION`** instead of proposing another incremental patch.
- **Red — 5-Round Net-Stall Backstop (`k >= 5` and `c_k >= c_{k-4}`):**
  - Even if earlier rounds looked qualitatively inconclusive, zero net drop across **5 full inner rounds** (e.g., `3 -> 4 -> 3 -> 4 -> 3`) automatically triggers **`NON_CONVERGENCE_ESCALATION`**.
- On escalation, report `blocking_history` and the observed pattern (`file:line`) and recommend one of three clean architectural exits for the user:
  1. **Fail closed at the boundary** *(parsers, file loaders, caches, input validation)* — reject/sanitize malformed or ambiguous inputs up front (or bypass the cache/optimization) instead of patching downstream heuristics.
  2. **Simplify to a conservative bound** *(runtime schedulers, audio virtual voices, culling)* — replace complex exact solvers with a simple safe approximation that never suppresses real game behavior.
  3. **Lock to the original-game domain** *(core `f32` physics, collision, drivetrain, gameplay simulation)* — keep the simple binary-faithful algorithm + a minimal output safety clamp, and park synthetic sub-ULP extremes in `Deferred`.

### Required Fields for Blocking Findings

1. **Severity & Tier:** `Must-Fix (Tier 1)` / `Must-Fix (Tier 2 Fidelity)` / `Gray Zone (Tier 3)` / `Low`.
2. **Location:** Exact repo-relative `path:line` (and symbol name).
3. **Ground Truth:** Binary `(artifact_id, va)` + verified formula/layout/branch, OR broken invariant/spec.
4. **Failure Mechanism & Counterexample:** Concrete triggering input, trace, or probe path under `out/opencode-sandbox/scratch/`.
5. **Blast Radius:** Affected callers, downstream crates, or other sites sharing the same pattern.

List independent checks that came back clean in a single brief line at the end. Do not repeat Neon's checks or pad with agreement.

---

## 5. Policy for Original-Game Bugs vs. Faithful Quirks (Stage A vs. Stage B)

Keep **Stage A (1:1 faithful baseline)** cleanly separated from **Stage B (post-baseline improvements)** so Phase 5 stays strictly verifiable against the shipped binaries before any Stage B changes land:

- **Category 1 (Our implementation bugs & fidelity gaps — Always Must-Fix):** Any crash, state leak, logic bug, or behavioral/numerical mismatch introduced by our Rust code relative to the shipped binaries/assets.
- **Category 2 (Original-game gameplay/physics bugs & quirks — Tier 2/3, Keep faithful 1:1):** NGP 7.5 physics approximations/constants, format quirks, and unintended original-game bugs that affect driving, setups, timing, or stage rules. Do *not* recommend "improving" faithful binary behavior in Stage A. If an unintended retail gameplay bug is discovered, flag it clearly with `(artifact_id, va)` and gameplay impact for the user (keep faithful in Stage A; optional Stage B fix only behind `FidelityMode` with `AuthenticNgp75` default, tracked in `analysis/knowledge/divergences.jsonl` if ever diverged).
- **Category 3a (Original-game crashes / UB / OOM / `NaN` — Tier 1 Boundary Safety):** Inputs where the original C++ binary segfaults, hits UB, OOMs, or divides by zero into `NaN`/`Inf`. Guard cleanly at the boundary (return `Err` / safe fallback) without changing **1:1 input-output behavior on any valid input**.
- **Category 3b (Original-game non-gameplay glitches — Defer to Stage B):** Non-crashing retail menu, UI, string, or cosmetic glitches that produce a defined output on valid inputs without affecting driving/physics/rules. Do *not* block Stage A on fixing these; defer them to [stage-b-backlog.md](stage-b-backlog.md) with `(artifact_id, va)` and impact so they can be fixed after the Stage A 1:1 baseline is tagged.
