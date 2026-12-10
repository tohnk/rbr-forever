# RSF RBR — Outer-Gated Ghidra-First Broad-Axis Parity Audit (`medium-parity-audit.md`)

Updated: 2026-12-10  
Base methodology: `/Volumes/Extreme/antigravity/audit-methodology.md`  
Low-quota variant: [cheap-parity-audit.md](cheap-parity-audit.md)  
Project rules: [GEMINI.md](GEMINI.md) · [plan.md](plan.md) · [workflow.md](workflow.md) · [swarm-workflow.md](swarm-workflow.md) · [stage-b-backlog.md](stage-b-backlog.md) · [deferred-to-audit.md](deferred-to-audit.md)

---

## 1. Purpose & Design Trade-Off

This document defines an **outer-gated, autonomous-inner-loop adaptation** of `/Volumes/Extreme/antigravity/audit-methodology.md`, tailored for a **Ghidra-first 1:1 binary parity audit** of `rbr-forever` (offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF offline plugins + BTB/RX stages) in OpenCode when quota allows autonomous inner-loop convergence without gating every inner batch.

Three deliberate rules define this workflow:

1. **Broad 6-Axis Sharding on Hydrogen XHigh Investigators (Full Outer Fan-Out, Shrinking Inner Fan-Out):**
   - **Outer Discovery (`DISCOVERY`):** Always spawns **all 6 read-only investigators** (`A1..A6`, `1` per workspace axis, no further sub-slice splitting) on **every** outer round — regardless of which axes were clean in prior outer rounds — so the outer-loop passing condition is that **all 6 axes report `0` verified objective bugs (High, Medium, or Low) together** in the same fresh round.
   - **Inner Regression (`REGRESSION_REVIEW`):** Shrinks strictly to axes where changes were made (plus any cross-crate consumer axis impacted by a changed interface or shared state). For example, if 6 regression reviewers run and 1 comes back `CLEAN` while 5 have verified blocking findings, after fixing those 5 axes the next inner batch sends only **5** reviewers (covering only the modified axes); if only 2 of those 5 then come back with findings, after fixing those 2 axes the following batch sends only **2** reviewers, and so on until all active axes return `REGRESSION_REVIEW: CLEAN`.
   - **OpenCode Model & Tool Pinning:**
     - Subagents use the OpenCode `subagent` tool with `agent: "general"`, read-only charter (never edit files, never run `cargo`), and `model: "google-ai-plan/gemini-4-hydrogen#xhigh"` (max reasoning effort; adjustable to `#high` or `#medium` if explicitly requested).
     - Launch independent parallel axis subagents in one turn, then end the turn cleanly to receive `<background-result>` completions (never poll or sleep).
   - **Independent Main-Session Verification Gate:** Because lighter investigator models can hallucinate offsets or misread x86-32 / Rust semantics, **zero investigator claims are trusted on faith**. Before editing any file or dismissing a finding, the main session (`google-ai-plan/gemini-4-neon`) independently verifies every candidate claim directly against Rust source, `analysis/recovery/index.sqlite`, `out/ghidra_exports/`, `objdump`, and shipped `out/rbr_game/` assets per the Evidence Standard.
2. **Outer-Gate Only (Manual Approval Only Before Fresh Outer Discovery):**
   - **Manual Gate 1 (Outer Discovery):** Always stop, print the converged ledger + exclusions + next round's scope, and wait for explicit user approval before launching any fresh 6-axis `DISCOVERY` batch (`Outer Round O`).
   - **Autonomous Fix + Inner Regression Loop (No Manual Gate 2):** Once the user authorizes an Outer Discovery batch (or starting an Inner Regression batch directly from a handoff), the main session runs the entire verification, implementation, discriminating test, `./scripts/clippy-all-os.sh`, `fix:` commit, and shrinking impacted-axis `REGRESSION_REVIEW` inner loop **autonomously** through `REGRESSION_REVIEW: CLEAN` (`c_I == 0`), pausing early **only** on an explicit escalation trigger (Section 4.1).
3. **Automatic Close & Merge on Clean Outer Pass:**
   - Once a fresh 6-axis Outer Discovery batch returns **`0` verified objective bugs (High, Medium, or Low) across all 6 axes together** (`T_O` empty), automatically run the full `GEMINI.md` Merge Gate, archive results in `audit-archive.md` and `plan.md` in a separate `docs:` commit, merge `audit/ghidra-broad-axis-parity` into `main` with `git merge --no-ff`, and delete the audit branch.

---

## 2. Hard Boundaries & Ground-Truth Oracles

Every investigator and main-session verification step MUST enforce:

- **Holdout quarantine:** NEVER read, list, grep, inspect, or run CodeQL against `out/ref/` (`out/ref/rerbr/` or `out/ref/heldout-rerbr-audit-notes.md`).
- **Read-only inputs:** NEVER modify `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, or `out/ref/rerbr/`.
- **Strict 1:1 offline scope:** `main` is strictly faithful offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB content (no RSF online/anti-cheat or encrypted stages). Intentional Stage A retail quirks cataloged in [stage-b-backlog.md](stage-b-backlog.md) MUST NOT be reported as bugs.
- **Ghidra-first grounding:** Every behavioral/numerical parity claim MUST cite concrete binary/asset ground truth (`artifact_id:0xVA`, `analysis/recovery/index.sqlite`, `out/ghidra_exports/`, `objdump` on `out/rbr_binaries/` or `out/rbr_game/Plugins/`, or shipped `out/rbr_game/` files). Purely speculative claims without binary or asset evidence are flagged `Hypothesis` and verified or disproven in the main session.
- **Read-only investigator hygiene:** Investigators NEVER edit workspace files and NEVER run `cargo` builds/tests (preventing `target/` lock contention across parallel subagents); they inspect source, SQLite, Ghidra exports, `objdump`, and shipped assets read-only. Main session runs all edits, tests, Clippy, and commits sequentially after subagents finish.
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

## 4. Nested Outer / Inner Loop (Outer-Gated, Autonomous Inner Convergence)

```text
Branch: `audit/ghidra-broad-axis-parity` off `main`
On-disk ledger: `out/tmp/cheap-parity-audit-ledger.md` (git-ignored)

OUTER LOOP (Fresh Ghidra-First Parity Discovery — Round O = 1, 2, ...):
  [MANUAL GATE 1] Stop & notify user; wait for approval before launching Outer Discovery Batch O
    ├─ Spawn ALL 6 read-only Hydrogen XHigh investigators (`A1..A6`, fresh context, `DISCOVERY` charter)
    │    • Always dispatch all 6 axes on every Outer Round, even axes that were clean last round
    │    • Round O >= 2 receives compact `Previously Disproven` + `DEF-*` exclusions
    │      and shifts focus lens (e.g. state resets, boundary conditions, cross-crate seams)
    ├─ Collect structured Ticket Packets + Boundary Notes from all 6 subagents
    ├─ Main session (`google-ai-plan/gemini-4-neon`): independently verify EVERY candidate claim
    │    against Ghidra / objdump / code / assets → freeze Active Ticket Ledger `T_O`
    │    • Every Outer Round admits ALL verified objective bugs (High, Medium, and Low)
    │    • Only ambiguous / non-objective items, faithful Stage A quirks, or out-of-domain
    │      items are deferred (`DEF-*`) or escalated
    │    • Outer-Loop Stall Valve: if the same axis keeps generating verified objective
    │      tickets in Outer Round 3+, flag for architectural boundary redesign or
    │      deterministic oracle
    │
    ├─ IF `T_O` is EMPTY (all 6 axes reported 0 verified objective bugs together):
    │    └─ EXIT OUTER LOOP → Run Full Merge Gate → Archive (`docs:`) → Merge `--no-ff` to `main`
    │       → Delete audit branch (automatic once clean outer pass + Merge Gate pass)
    │
    └─ IF `T_O` is NON-EMPTY:
         ├─ Main session implements ALL verified fixes in `T_O` with discriminating
         │    regression tests (proven to fail without the fix), runs targeted tests +
         │    `./scripts/clippy-all-os.sh`, commits `fix:` pass(es), and updates the ledger.
         │
         └─ INNER LOOP (Autonomous Scoped Regression Verification — Round I = 1, 2, ...):
              ├─ Determine active axes for Batch (O, I):
              │    • Only axes modified in the immediately preceding fix pass (plus any
              │      cross-crate consumer axis impacted by an interface/shared-state change).
              │    • Previously `CLEAN`, untouched axes are skipped (e.g. 6 → 5 → 2 → 0).
              ├─ Spawn read-only Hydrogen XHigh investigators (`REGRESSION_REVIEW` charter)
              │    for active axes ONLY, scoped strictly to the relevant `git diff`, frozen
              │    tickets + dispositions, caller blast radius, discriminating tests, and
              │    `Disproven` checks.
              ├─ Main session independently verifies any reported in-scope regressions (`c_I`)
              │    (Hard Scope Fence: unrelated spots go to `Next Outer Round`, never `c_I`;
              │     every verified in-scope High, Medium, or Low objective bug counts in `c_I`).
              │
              ├─ IF `c_I > 0`:
              │    ├─ Evaluate Inner-Loop Convergence Gate (Section 4.1):
              │    │    • Green (`I < 3` or `c_I < c_{I-2}`): continue autonomously
              │    │    • Yellow (`I >= 3 && c_I >= c_{I-2}`): quantitative trigger gates
              │    │      qualitative investigation of the 4 non-convergence signatures;
              │    │      continue if ordinary unmasked bugs, pause & escalate if structural
              │    │    • Red (`I >= 5 && c_I >= c_{I-4}`): automatic `NON_CONVERGENCE_ESCALATION`
              │    ├─ Fix ALL verified in-scope bugs (High, Medium, Low) ASAP + discriminating
              │    │    tests, run targeted tests + `./scripts/clippy-all-os.sh`, commit `fix:`,
              │    │    update ledger.
              │    └─ Loop directly to Inner Round `I + 1` (scoped only to axes changed in this
              │         fix pass + any impacted cross-crate consumers).
              │
              └─ IF `c_I == 0` (`REGRESSION_REVIEW: CLEAN` on all active axes):
                   └─ Pop UP to Outer Loop Round `O + 1` → STOP & notify user at [MANUAL GATE 1]
                      before launching fresh 6-axis Outer Discovery!
```

### 4.1 Inner-Loop Convergence Gate & Autonomous Safety Pause Triggers

Track aggregated verified in-scope objective bug counts (High, Medium, and Low) across inner rounds as `blocking_history = [c_1, c_2, ...]` (per Outer Round `O`). Attempt to fix **all verified objective bugs in the round regardless of severity (High, Medium, or Low)** — never defer or eject objective Low bugs to `Deferred`; defer only ambiguous / non-objective items, faithful Stage A retail quirks, or out-of-domain extremes.

- **Green (`I < 3` or `c_I < c_{I-2}`):** Net downward progress. Fix all verified in-scope bugs (High, Medium, Low) ASAP, commit, and proceed autonomously to Inner Round `I + 1` covering only newly modified/impacted axes.
- **Yellow — 3-Round Stall Gate (`I >= 3` and `c_I >= c_{I-2}`):** Quantitative trigger gating a **qualitative investigation** of the findings for four piecemeal-vs-structural non-convergence signatures:
  1. *Patch-spawned regressions:* new bugs inside defensive code added in the prior round.
  2. *Repeated mechanism hits:* the same function, cache, solver, or helper fails in 2+ consecutive rounds.
  3. *Complexity escalation:* consecutive rounds require heavier machinery than the target domain warrants.
  4. *Domain-escape drift:* findings drift from real reachable inputs into synthetic extremes.
  - **If none apply** (distinct ordinary unmasked bugs, good reason to expect convergence): **continue** the autonomous inner loop.
  - **If any structural pattern matches** (good reason to think piecemeal patching won't converge): **pause and trigger `NON_CONVERGENCE_ESCALATION`**.
- **Red — 5-Round Backstop (`I >= 5` and `c_I >= c_{I-4}`):** Automatic **`NON_CONVERGENCE_ESCALATION`** pause to prevent indefinite oscillation.
- **Three Architectural Exits (on `NON_CONVERGENCE_ESCALATION`):** Stop patching and recommend one concrete exit to the user:
  1. **Fail closed at the boundary** (reject/sanitize malformed/ambiguous inputs up front or bypass fragile caches).
  2. **Simplify to a conservative bound** (replace brittle exact solvers/schedulers with a simple safe approximation).
  3. **Lock to the target domain** (keep the simple spec-faithful algorithm + minimal output safety clamp; park synthetic extremes in `DEF-*`).
- **Outer-Loop Stall Valve:** If the *same axis* keeps generating new verified objective tickets in **Outer Round 3+**, highlight this at `[MANUAL GATE 1]` and recommend either redesigning the axis's invariant boundary or adding a deterministic oracle (fuzzer, proptest, verifier) instead of repeating LLM reads.
- **Other Mandatory Pause Triggers Inside the Autonomous Loop:**
  - **Policy / Spec Ambiguity:** Non-obvious retail vs Stage B calls or major behavior/feature removals (e.g. removing non-retail mechanics) → pause and ask the user before editing.
  - **Hard Blocker:** Missing ground-truth binary/asset oracle or unresolvable test/Clippy failure.

### 4.2 Turn Rhythm

| Phase | Autonomous or Gated? | What Runs | Ends By |
| --- | --- | --- | --- |
| **Outer Discovery Batch `O` + Autonomous Inner Convergence `(O, 1..k)`** | **Gated at start** (`[MANUAL GATE 1]`), then **autonomous through inner convergence** | Launch all 6 Hydrogen XHigh `DISCOVERY` investigators (`A1..A6`) → independently verify all claims → if `T_O` non-empty, implement fixes + discriminating tests + targeted tests + `./scripts/clippy-all-os.sh` + `fix:` commit(s) → run shrinking impacted-axis `REGRESSION_REVIEW` inner rounds autonomously until `c_I == 0` (or an escalation trigger fires) → update ledger. | **Stops & notifies user** at `[MANUAL GATE 1]` with the converged ledger and asks approval for fresh 6-axis Outer Discovery Batch `O + 1` (unless `T_O` was empty!). |
| **Close & Merge** *(triggered automatically once fresh 6-axis Outer Batch returns `0` verified objective bugs across all 6 axes together)* | **Automatic** | Run full `GEMINI.md` Merge Gate (`cargo test --workspace --release`, `./scripts/clippy-all-os.sh`, `cargo build --release -p rbr-viewer`, plus `build_map.py` / `rust_inventory.py` when `analysis/knowledge/` changes) → archive in `audit-archive.md` + `plan.md` (`docs:` commit) → `git merge --no-ff` into `main` → delete audit branch. | Done — report final verification summary to user. |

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

Every Hydrogen XHigh investigator (`agent: "general"`, `model: "google-ai-plan/gemini-4-hydrogen#xhigh"`) receives:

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
4. Findings and verification coverage are archived in [audit-archive.md](audit-archive.md) and [plan.md](plan.md) in a separate `docs:` commit, and the audit branch is deleted after `--no-ff` merge to `main`.
