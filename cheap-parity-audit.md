# RSF RBR — Quota-Gated Ghidra-First Broad-Axis Parity Audit (`cheap-parity-audit.md`)

Updated: 2026-12-10  
Base methodology: `/Volumes/Extreme/antigravity/audit-methodology.md`  
Outer-gated autonomous-inner-loop variant: [medium-parity-audit.md](medium-parity-audit.md)  
Project rules: [GEMINI.md](GEMINI.md) · [plan.md](plan.md) · [workflow.md](workflow.md) · [swarm-workflow.md](swarm-workflow.md) · [stage-b-backlog.md](stage-b-backlog.md) · [deferred-to-audit.md](deferred-to-audit.md)

---

## 1. Purpose & Design Trade-Off

This document defines a **quota-friendly, manually gated adaptation** of the nested outer/inner audit loop from `/Volumes/Extreme/antigravity/audit-methodology.md`, tailored specifically for a **Ghidra-first 1:1 binary parity audit** of `rbr-forever` (offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF offline plugins + BTB/RX stages) while model usage quota is tight.

Three deliberate adaptations distinguish this workflow from the full sub-tiered audit:

1. **Broad 6-Axis Sharding (Full Outer Fan-Out, Shrinking Inner Fan-Out) on Hydrogen Investigators:**
   - **Outer Discovery (`DISCOVERY`):** Always spawns **all 6 read-only investigators** (`A1..A6`, `1` per workspace axis, no further sub-slice splitting) on **every** outer round — even for axes that came back clean in an earlier outer round — so the outer-loop passing condition is that **all 6 axes report `0` verified objective bugs (High, Medium, or Low) together** in the same fresh round.
   - **Inner Regression (`REGRESSION_REVIEW`):** Shrinks strictly to axes that were not clean last time and were changed in the preceding fix pass (plus any cross-crate consumer axis impacted by a changed interface or shared state). Previously `CLEAN`, untouched axes are skipped (for example, `6` → `4` → `2` → `0`) until all active axes return `REGRESSION_REVIEW: CLEAN`.
   - Investigators are pinned to a **Hydrogen** model (default: `gemini-4-hydrogen-xhigh` / max reasoning effort; adjustable to `gemini-4-hydrogen-high` or `gemini-4-hydrogen-medium` per batch).
   - **Independent Main-Session Verification Gate:** Because lighter investigator models can hallucinate offsets or misread x86-32 / Rust semantics, **zero investigator claims are trusted on faith**. Before editing any file or dismissing a finding, the main session (`gemini-4-neon-xhigh`) independently verifies every candidate claim directly against the source code, `analysis/recovery/index.sqlite`, `out/ghidra_exports/`, `objdump`, and shipped `out/rbr_game/` assets per the Evidence Standard.
2. **Manual Go-Ahead Gate Before Every Subagent Batch (`[MANUAL GATE 1]` & `[MANUAL GATE 2]`):**
   - Parallel subagent batches are the largest single quota spend. Therefore, **the coordinator NEVER spawns two subagent batches back-to-back autonomously**.
   - Every cycle stops cleanly right before spawning the next batch of subagents, prints the current ledger state + exact scope/size of the next proposed batch, and **waits for explicit user approval** so the user can inspect remaining quota between turns.
3. **Automatic Close & Merge on Clean Outer Pass:**
   - Once a fresh 6-axis Outer Discovery batch returns **`0` verified objective bugs (High, Medium, or Low) across all 6 axes together** (`T_O` empty), automatically run the full `GEMINI.md` Merge Gate (`cargo test --workspace --release`, `./scripts/clippy-all-os.sh`, `cargo build --release -p rbr-viewer`, plus `build_map.py` / `rust_inventory.py` when `analysis/knowledge/` changes), archive results in [audit-archive.md](audit-archive.md) and [plan.md](plan.md) in a separate `docs:` commit, merge `audit/ghidra-broad-axis-parity` into `main` with `git merge --no-ff`, and delete the audit branch — no extra merge confirmation gate needed as long as everything is clean and passes all checks.

---

## 2. Hard Boundaries & Ground-Truth Oracles

Every investigator and main-session verification step MUST enforce:

- **Holdout quarantine:** NEVER read, list, grep, inspect, or run CodeQL against `out/ref/` (`out/ref/rerbr/` or `out/ref/heldout-rerbr-audit-notes.md`).
- **Read-only inputs:** NEVER modify `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, or `out/ref/rerbr/`.
- **Strict 1:1 offline scope:** `main` is strictly faithful offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB content (no RSF online/anti-cheat or encrypted stages). Intentional Stage A retail quirks cataloged in [stage-b-backlog.md](stage-b-backlog.md) MUST NOT be reported as bugs.
- **Ghidra-first grounding:** Every behavioral/numerical parity claim MUST cite concrete binary/asset ground truth (`artifact_id:0xVA`, `analysis/recovery/index.sqlite`, `out/ghidra_exports/`, `objdump` on `out/rbr_binaries/` or `out/rbr_game/Plugins/`, or shipped `out/rbr_game/` files). Purely speculative claims without binary or asset evidence are flagged `Hypothesis` and verified or disproven in the main session.
- **Read-only investigator hygiene:** Investigators NEVER edit workspace files and NEVER run `cargo` builds/tests (preventing target-lock contention across 6 parallel workers); they inspect source, SQLite, Ghidra exports, `objdump`, and shipped assets read-only. Never kill the swarm `monitor` worker.
- **Commit discipline:** Group commits cleanly by type (`fix:`, `test:`, `docs:`). Never mix docs and code fixes in one commit.

---

## 3. The 6 Broad Parity Axes (1 Subagent per Axis)

| Axis ID | Worker Name | Owned Scope | Primary Binary / Asset Oracles |
| --- | --- | --- | --- |
| **A1** | `parity-formats` | `crates/rbr-formats/`, `crates/rbr-inspect/` | `RichardBurnsRally_SSE.exe`, `NGP.dll`, `HedgeHog3D.dll`, `LocoMotion.dll`, `rbr_rx.dll`, `RBRHUD.dll`, `PaceNote.dll`, `RBRControls.dll`, `openRBRTriples.dll`, `GaugerPlugin.dll`, `openRBRVR.dll`, shipped `out/rbr_game/` assets |
| **A2** | `parity-physics` | `crates/rbr-physics/` | `RichardBurnsRally_SSE.exe` (`0x0050xxxx..0x0054xxxx`), `NGP.dll` (v7.5 rev 779 physics/tyres/turbo/thermo/damage/diffs/collision), `RBRControls.dll` (clutch-bite), shipped `physics.rbz` |
| **A3** | `parity-audio` | `crates/rbr-audio/` | `RichardBurnsRally_SSE.exe` (`0x004bxxxx..0x004exxxx` speech/ambient/rain/EQ/LP/tyre skid), `NgpFmodDaemon.exe`, `fmod.dll` IR/DSP layout, `57` shipped `AudioFMOD/*.bank` + `.eng` + `Speech/` |
| **A4** | `parity-gameplay` | `crates/rbr-gameplay/` | `RichardBurnsRally_SSE.exe` (stage loop, driveline, timing, CFH, Rally Season, Service Park `NRepair`, AI themes, Hotseat, Rally School, Replay `.rpl`/`.gho`, Weather daemon), `NGP.dll` hooks, `PaceNote.dll`, `Scripts.rbz` |
| **A5** | `parity-render` | `crates/rbr-render/` | `HedgeHog3D.dll` (shaders, sky/clouds, Hoffman-Preetham, drop shadow, dirt rebake steps, env cubemap, flares, splashes, cloth, post-process), `LocoMotion.dll` (driver IK), `rbr_rx.dll` (BTB shaders/LOD), `RichardBurnsRally_SSE.exe` (`PC_Generic_*.bnk` HUD/Digidash/Minidash/fonts, `splash.dat`, `CPC_MenuMap3D`), `RBRHUD.dll`, `RBRCountdown`, `openRBRTriples.dll`, `GaugerPlugin.dll`, `openRBRVR.dll` |
| **A6** | `parity-viewer` | `crates/rbr-viewer/` (+ cross-crate seams in `main.rs`, `menu.rs`, `input.rs`, `ffb.rs`, `head_tracking.rs`) | `RichardBurnsRally_SSE.exe` (input filter, FFB scaling, TrackIR, cameras, Garage/Service/School/Replay/Options orchestration), `NGP.dll` (`centerMenu`, `fixVSync`, shift lights, UDP fan-out, car slots), `RBRControls.dll`, `PaceNote.dll`, `RBRHUD.dll`, plus Boundary Notes from A1–A5 |

---

## 4. Nested Outer / Inner Loop with Manual Batch Gates

```text
Branch: `audit/ghidra-broad-axis-parity` off `main`
On-disk ledger: `out/tmp/cheap-parity-audit-ledger.md` (git-ignored)

OUTER LOOP (Fresh Ghidra-First Parity Discovery — Round O = 1, 2, ...):
  [MANUAL GATE 1] User approves launching Outer Discovery Batch O (ALL 6 Hydrogen workers)
    ├─ Spawn ALL 6 read-only Hydrogen investigators (A1..A6, fresh context, `DISCOVERY` charter)
    │    • Always dispatch all 6 axes on every Outer Round, even axes that were clean last round
    │    • Round O >= 2 receives compact `Previously Disproven` + `DEF-*` exclusions
    │      and shifts focus lens (e.g. state resets, boundary conditions, cross-crate seams)
    ├─ Collect structured Ticket Packets + Boundary Notes → kill Outer Batch O workers
    ├─ Main session (Neon XHigh): independently verify EVERY candidate claim against
    │    Ghidra / objdump / code / assets → freeze Active Ticket Ledger `T_O`
    │    • Every Outer Round admits ALL verified objective bugs (High, Medium, and Low)
    │    • Only ambiguous / non-objective items, faithful Stage A quirks, or out-of-domain
    │      items are deferred (`DEF-*`) or escalated
    │    • Outer-Loop Stall Valve: if the same axis keeps generating verified objective
    │      tickets in Outer Round 3+, flag for architectural boundary redesign or
    │      deterministic oracle
    │
    ├─ IF `T_O` is EMPTY (all 6 axes reported 0 verified objective bugs together):
    │    └─ EXIT OUTER LOOP → Automatically run Full Merge Gate → Archive (`docs:`)
    │       → Merge `--no-ff` to `main` → Delete audit branch!
    │
    └─ IF `T_O` is NON-EMPTY:
         ├─ Main session implements ALL verified fixes in `T_O` with discriminating
         │    regression tests (proven to fail without the fix), runs targeted tests +
         │    `./scripts/clippy-all-os.sh`, commits `fix:` pass(es), and updates ledger.
         │
         └─ INNER LOOP (Scoped Regression Verification — Round I = 1, 2, ...):
              [MANUAL GATE 2] User approves launching Inner Regression Batch (O, I)
                ├─ Coordinator selects ONLY axes that were not clean last round and were
                │    modified in the preceding fix pass (plus any cross-crate consumer axis
                │    impacted by an interface or shared-state change); previously `CLEAN`,
                │    untouched axes are skipped (e.g. 6 → 4 → 2 → 0)
                ├─ Spawn read-only Hydrogen investigators (`REGRESSION_REVIEW` charter)
                │    for those active axes only, scoped strictly to `git diff`, frozen
                │    tickets + dispositions, caller blast radius, discriminating tests,
                │    and `Disproven` checks
                ├─ Collect results → kill Inner Batch (O, I) workers
                ├─ Main session independently verifies any reported in-scope regressions (`c_I`)
                │    (Hard Scope Fence: unrelated spots go to `Next Outer Round`, never `c_I`;
                │     every verified in-scope High, Medium, or Low objective bug counts in `c_I`)
                │
                ├─ IF `c_I > 0`:
                │    ├─ Evaluate Inner-Loop Convergence Gate (Section 4.1):
                │    │    • Green (`I < 3` or `c_I < c_{I-2}`): net downward progress
                │    │    • Yellow (`I >= 3 && c_I >= c_{I-2}`): quantitative trigger gates
                │    │      qualitative investigation of 4 piecemeal-vs-structural signatures;
                │    │      continue if ordinary unmasked bugs, escalate if structural
                │    │    • Red (`I >= 5 && c_I >= c_{I-4}`): automatic escalation backstop
                │    ├─ Main session fixes ALL verified in-scope bugs (High, Medium, Low) ASAP
                │    │    with discriminating tests, runs targeted tests + `./scripts/clippy-all-os.sh`,
                │    │    commits `fix:`
                │    └─ STOP at [MANUAL GATE 2] for Inner Round `I + 1` (modified axes only)
                │
                └─ IF `c_I == 0` (`REGRESSION_REVIEW: CLEAN` on all active axes):
                     └─ Pop UP to Outer Loop Round `O + 1` → STOP at [MANUAL GATE 1]
                        for fresh 6-axis Outer Discovery (all `A1..A6`)!
```

### 4.1 Full Convergence Policy, Stall Gates & Escalation (from `audit-methodology.md`)

Count **all verified in-scope objective bugs/regressions across all three severity tiers (High, Medium, and Low)** across active regression subagents for each inner round (`c_I`) and persist the per-outer-round trajectory as `blocking_history = [c_1, c_2, ...]`. Attempt to fix **everything verified as an objective bug in the round regardless of severity (High, Medium, or Low)** — never defer or eject objective Low bugs to `Deferred`. Only ambiguous / non-objective items, faithful Stage A retail quirks ([stage-b-backlog.md](stage-b-backlog.md)), or out-of-domain items may be deferred.

- **Green (`I < 3` or `c_I < c_{I-2}`):** Net downward progress. Main session fixes all verified in-scope bugs (High, Medium, and Low) ASAP with discriminating tests, runs targeted tests + `./scripts/clippy-all-os.sh`, commits `fix:`, and stops at `[MANUAL GATE 2]` for Inner Round `I + 1` scoped **only** to the new delta, remaining open/regressed tickets, and newly impacted callers/axes.
- **Yellow — 3-Round Stall Gate (`I >= 3` and `c_I >= c_{I-2}`):** Quantitative trigger gating a **qualitative investigation** of the findings for four piecemeal-vs-structural non-convergence signatures:
  1. *Patch-spawned regressions:* new bugs inside defensive code added in the prior round.
  2. *Repeated mechanism hits:* the same function, cache, solver, or helper fails in 2+ consecutive rounds.
  3. *Complexity escalation:* consecutive rounds require heavier machinery than the target domain warrants.
  4. *Domain-escape drift:* findings drift from real reachable inputs into synthetic extremes.
  - **If none apply** (distinct ordinary unmasked bugs, with good reason to expect convergence): **continue** fixing and proceed to `[MANUAL GATE 2]` for Inner Round `I + 1`.
  - **If any structural pattern matches** (good reason to think piecemeal patching won't converge): **stop patching and trigger `NON_CONVERGENCE_ESCALATION`**.
- **Red — 5-Round Backstop (`I >= 5` and `c_I >= c_{I-4}`):** Automatic **`NON_CONVERGENCE_ESCALATION`** to prevent indefinite oscillation regardless of qualitative judgment.
- **Three Architectural Exits (on `NON_CONVERGENCE_ESCALATION`):** Stop piecemeal patching and recommend one concrete architectural exit to the user:
  1. **Fail closed at the boundary** (reject/sanitize malformed/ambiguous inputs up front or bypass fragile caches).
  2. **Simplify to a conservative bound** (replace brittle exact solvers/schedulers with a simple safe approximation).
  3. **Lock to the target domain** (keep the simple spec-faithful algorithm + minimal output safety clamp; park synthetic extremes in `DEF-*`).
- **Outer-Loop Stall Valve:** If the *same axis* keeps generating new verified objective tickets in **Outer Round 3+**, stop looping LLM reads—flag it at `[MANUAL GATE 1]` as a structural/specification flaw and recommend either redesigning the axis's invariant boundary or building a deterministic oracle (fuzzer, property test, model checker) to flush remaining defects systematically.
- **Other Mandatory Pause Triggers:**
  - **Policy / Spec Ambiguity:** Unclear intended behavior or major non-retail mechanic removals → pause and escalate to the user for an explicit decision before editing.
  - **Hard Blocker:** Missing ground-truth binary/asset oracle or unresolvable test/Clippy failure.

### Turn Rhythm (One Expensive Batch per User Go-Ahead, Automatic Close on Clean Pass)

| Turn Type | What Runs | Ends By |
| --- | --- | --- |
| **Discovery + Fix Turn** *(after user approves Outer Batch `O`)* | Launch all 6 Hydrogen `DISCOVERY` investigators (`A1..A6`) → wait for all 6 → kill workers → main session independently verifies all claims against Ghidra/code → if `T_O` is non-empty, implements fixes + discriminating tests + targeted tests + `./scripts/clippy-all-os.sh` + `fix:` commit(s) → updates ledger. **If `T_O` is empty across all 6 axes together, runs Automatic Close & Merge immediately in the same turn.** | Either **stops** with concise verified triage/fix summary asking go-ahead for Inner Regression Batch `(O, 1)` (if `T_O` non-empty), **or completes Merge Gate + `docs:` archive + `--no-ff` merge to `main` + branch deletion automatically** (if `T_O` empty and all checks pass). |
| **Regression (+ Fix) Turn** *(after user approves Inner Batch `(O, I)`)* | Launch Hydrogen `REGRESSION_REVIEW` investigators strictly for axes modified in the preceding fix pass (+ impacted cross-crate consumers; skipping previously `CLEAN`, untouched axes) → wait → kill workers → main session verifies any blocking regressions → evaluates Convergence Gate (Section 4.1) → if `c_I > 0` (and not escalated), fixes + discriminating tests + targeted tests + `./scripts/clippy-all-os.sh` + `fix:` commit(s) → updates ledger. | **Stops** and asks user go-ahead for either Inner Regression Batch `(O, I + 1)` covering only newly modified/impacted axes (if `c_I > 0`) or fresh 6-axis Outer Discovery Batch `O + 1` covering all `A1..A6` (if `c_I == 0`). |
| **Automatic Close & Merge** *(runs automatically once fresh 6-axis Outer Batch returns `0` verified objective bugs across all 6 axes together)* | Runs full `GEMINI.md` Merge Gate (`cargo test --workspace --release`, `./scripts/clippy-all-os.sh`, `cargo build --release -p rbr-viewer`, plus `build_map.py` + `rust_inventory.py` when `analysis/knowledge/` changes) → updates `audit-archive.md` + `plan.md` in a separate `docs:` commit → `git merge --no-ff` into `main` → deletes audit branch. | Done — report final verification summary to user (pauses only if any Merge Gate check fails). |

---

## 5. Severity & Parity Rubric

| Class | Scope | Handling |
| --- | --- | --- |
| **Objective Bug (High, Medium, & Low — Must-Fix)** | Every verified objective parity or correctness bug across all three tiers (High, Medium, and Low): mismatch vs shipped binaries/assets (`RichardBurnsRally_SSE.exe`, `NGP.dll`, `HedgeHog3D.dll`, `LocoMotion.dll`, `rbr_rx.dll`, `NgpFmodDaemon.exe`, offline RSF plugins), broken invariants, crashes/panics/UB/OOM, state leaks, caller regressions, reachable `NaN`/`Inf`, RT-audio heap allocations, and localized objective edge-case/polish bugs. | **Fix ASAP in the same round** with a discriminating regression test (or formally disprove in main session). Counts toward `T_O` / `c_I` and blocks closure in **every** outer and inner round — never deferred. |
| **Cat. 2 / Cat. 3b Retail Quirks** | Intentional faithful Stage A original-game quirks tracked in [stage-b-backlog.md](stage-b-backlog.md). | **Not a bug on `main`** — keep faithful 1:1 (log only if newly discovered and undocumented). |
| **Deferred (`DEF-*`)** | **Strictly non-objective / ambiguous or out-of-scope items:** out-of-scope Tier 4 ceilings, hyper-synthetic extremes, or explicitly user-deferred cross-branch handoffs (never verified objective bugs). | Log with stable ID in [deferred-to-audit.md](deferred-to-audit.md) / [audit-archive.md](audit-archive.md) and pass in Round 2+ Exclusions. |
| **Subjective / Style** | Naming preferences, speculative refactors, style nits (not objectively bugs). | Drop silently. |
| **Policy / Spec Ambiguity** | Ambiguous/unclear intended behavior or major non-retail mechanic removals (not unambiguously a bug). | Pause and escalate to user for explicit decision before editing; defer only if the user decides to defer. |

---

## 6. Subagent Mode Charters & Output Schema

Every Hydrogen investigator receives:

1. **Structured Ticket Packet Format:**
   ```text
   ID: A<1-6>-O<outer>-<n> | Severity: Blocking | Low-Objective | Cat2-Quirk | Deferred
   Location: <path:line> (<symbol>)
   Oracle: <artifact_id:0xVA or shipped asset path + exact observed constant/formula>
   Evidence: Verified (<objdump/sqlite/file read>) | Hypothesis (<needs main-session check>)
   Mechanism & Counterexample: <exact input / call path / discrepancy>
   Blast Radius: <callers, downstream crates, or sibling sites>
   Boundary Notes (optional): <assumed cross-crate contract for A6 / other axes>
   ```
2. **Mode Charter (`DISCOVERY` vs `REGRESSION_REVIEW`):**
   - **`DISCOVERY`:** Read-only. Audit *only* your assigned axis against Ghidra/SQLite/`objdump`/shipped assets. Focus on high-impact behavioral, numerical, physics, audio, rendering, format, and lifecycle parity discrepancies (especially Tier 1–3 recent changes and core gameplay loops). Emit compact Ticket Packets + Boundary Notes, or `CLEAN (0 findings)`. Respect `exclusions` unless providing a new concrete counterexample. Never read `out/ref/`. Never edit files. Never run `cargo`.
   - **`REGRESSION_REVIEW`:** Read-only. Scope *strictly* to the provided `git diff`, frozen tickets + dispositions, immediate callers/callees, discriminating tests, and `Disproven` claims. Verify: (1) each fix truly closes the root cause + sibling sites, (2) zero regressions in callers/shared state, (3) every new test actually fails without the fix, and (4) `Disproven` claims hold. **Hard Scope Fence:** do not start an unrelated bug hunt; park unrelated spots under `Deferred (Next Outer Round)` with `blocking_count` unchanged. End with `blocking_count: <N>` and `REGRESSION_REVIEW: CLEAN | BLOCKED`.

---

## 7. Convergence & Merge Gate Criteria

The audit branch `audit/ghidra-broad-axis-parity` merges `--no-ff` into `main` **only when ALL of the following hold**:

1. Every verified objective defect (High, Medium, and Low) from every Outer Round has been fixed ASAP in the main session with a discriminating regression test and cleared by an Inner `REGRESSION_REVIEW: CLEAN` (`blocking_count == 0` across all active axes).
2. A **subsequent fresh 6-axis Outer Discovery batch (all `A1..A6` run together)** returns **`0` verified new objective bugs (High, Medium, or Low) across all 6 axes**.
3. The full `GEMINI.md` **Merge Gate** passes cleanly:
   - `cargo test --workspace --release` (`0` failures)
   - `./scripts/clippy-all-os.sh` (`0` warnings across macOS, Linux, Windows)
   - `cargo build --release -p rbr-viewer`
   - `python3 -B analysis/tools/build_map.py && python3 -B analysis/tools/rust_inventory.py check && python3 -B analysis/tools/rust_inventory.py stale-refs` (when `analysis/knowledge/` changes)
4. Findings and verification coverage are archived in [audit-archive.md](audit-archive.md) and [plan.md](plan.md) in a separate `docs:` commit, and the audit branch is deleted automatically after `--no-ff` merge to `main`.
