# RSF RBR — Quota-Gated Ghidra-First Broad-Axis Parity Audit (`cheap-parity-audit.md`)

Updated: 2026-12-10  
Base methodology: `/Volumes/Extreme/antigravity/audit-methodology.md`  
Project rules: [GEMINI.md](GEMINI.md) · [plan.md](plan.md) · [workflow.md](workflow.md) · [swarm-workflow.md](swarm-workflow.md) · [stage-b-backlog.md](stage-b-backlog.md) · [deferred-to-audit.md](deferred-to-audit.md)

---

## 1. Purpose & Design Trade-Off

This document defines a **quota-friendly, manually gated adaptation** of the nested outer/inner audit loop from `/Volumes/Extreme/antigravity/audit-methodology.md`, tailored specifically for a **Ghidra-first 1:1 binary parity audit** of `rbr-forever` (offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF offline plugins + BTB/RX stages) while model usage quota is tight.

Two deliberate adaptations distinguish this workflow from the full sub-tiered audit:

1. **Broad 6-Axis Sharding (No Sub-Splitting) on Hydrogen Investigators:**
   - Each discovery/regression wave spawns **at most 6 read-only `inherit` investigators** (`1` per workspace axis, no further sub-slice splitting), pinned to a **Hydrogen** model (default: `gemini-4-hydrogen-high`; adjustable to `gemini-4-hydrogen-medium` or `gemini-4-hydrogen-xhigh` per batch).
   - **Independent Main-Session Verification Gate:** Because lighter investigator models can hallucinate offsets or misread x86-32 / Rust semantics, **zero investigator claims are trusted on faith**. Before editing any file or dismissing a finding, the main session (`gemini-4-neon-xhigh`) independently verifies every candidate claim directly against the source code, `analysis/recovery/index.sqlite`, `out/ghidra_exports/`, `objdump`, and shipped `out/rbr_game/` assets per the Evidence Standard.
2. **Manual Go-Ahead Gate Before Every Subagent Batch:**
   - Parallel subagent batches are the largest single quota spend. Therefore, **the coordinator NEVER spawns two subagent batches back-to-back autonomously**.
   - Every cycle stops cleanly right before spawning the next batch of subagents, prints the current ledger state + exact scope/size of the next proposed batch, and **waits for explicit user approval** so the user can inspect remaining quota between turns.

---

## 2. Hard Boundaries & Ground-Truth Oracles

Every investigator and main-session verification step MUST enforce:

- **Holdout quarantine:** NEVER read, list, grep, inspect, or run CodeQL against `out/ref/` (`out/ref/rerbr/` or `out/ref/heldout-rerbr-audit-notes.md`).
- **Read-only inputs:** NEVER modify `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, or `out/ref/rerbr/`.
- **Strict 1:1 offline scope:** `main` is strictly faithful offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB content (no RSF online/anti-cheat or encrypted stages). Intentional Stage A retail quirks cataloged in [stage-b-backlog.md](stage-b-backlog.md) MUST NOT be reported as bugs.
- **Ghidra-first grounding:** Every behavioral/numerical parity claim MUST cite concrete binary/asset ground truth (`artifact_id:0xVA`, `analysis/recovery/index.sqlite`, `out/ghidra_exports/`, `objdump` on `out/rbr_binaries/` or `out/rbr_game/Plugins/`, or shipped `out/rbr_game/` files). Purely speculative claims without binary or asset evidence are flagged `Hypothesis` and verified or disproven in the main session.
- **Read-only investigator hygiene:** Investigators NEVER edit workspace files and NEVER run `cargo` builds/tests (preventing target-lock contention across 6 parallel workers); they inspect source, SQLite, Ghidra exports, `objdump`, and shipped assets read-only. Never kill the swarm `monitor` worker.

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
  [MANUAL GATE 1] User approves launching Outer Discovery Batch O (6 Hydrogen workers)
    ├─ Spawn 6 read-only Hydrogen investigators (A1..A6, fresh context, `DISCOVERY` charter)
    │    • Round O >= 2 receives compact `Previously Disproven` + `DEF-*` exclusions
    │      and shifts focus lens (e.g. state resets, boundary conditions, cross-crate seams)
    ├─ Collect structured Ticket Packets + Boundary Notes → kill Outer Batch O workers
    ├─ Main session (Neon XHigh): independently verify EVERY candidate claim against
    │    Ghidra / objdump / code / assets → freeze Active Ticket Ledger `T_O`
    │    • Round 1 admits: Blocking + bundled Low-Objective
    │    • Round 2+ admits: Blocking only (new minor Lows logged to `Deferred`)
    │
    ├─ IF `T_O` is EMPTY (0 verified Blocking findings across all 6 axes):
    │    └─ EXIT OUTER LOOP → Run Full Merge Gate → Archive → Merge `--no-ff` to `main`!
    │
    └─ IF `T_O` is NON-EMPTY:
         ├─ Main session implements ALL verified fixes in `T_O` with discriminating
         │    regression tests (proven to fail without the fix), runs targeted tests +
         │    Clippy, commits `fix:` pass(es), and updates the on-disk ledger.
         │
         └─ INNER LOOP (Scoped Regression Verification — Round I = 1, 2, ...):
              [MANUAL GATE 2] User approves launching Inner Regression Batch (O, I)
                ├─ Coordinator reports which axes were modified/impacted so user can approve
                │    either all 6 Hydrogen workers or impacted axes only (quota-saver)
                ├─ Spawn read-only Hydrogen investigators (`REGRESSION_REVIEW` charter)
                │    scoped strictly to `git diff`, frozen tickets + dispositions, caller
                │    blast radius, discriminating tests, and `Disproven` checks
                ├─ Collect results → kill Inner Batch (O, I) workers
                ├─ Main session independently verifies any reported regressions (`c_I`)
                │    (Hard Scope Fence: unrelated spots go to `Next Outer Round`, never `c_I`)
                │
                ├─ IF `c_I > 0`:
                │    ├─ Check 3-round stall gate (`I >= 3 && c_I >= c_{I-2}`) &
                │    │    5-round backstop (`I >= 5 && c_I >= c_{I-4}`) → escalate if stalled
                │    ├─ Main session fixes verified blocking regressions + discriminating tests
                │    └─ STOP at [MANUAL GATE 2] for Inner Round `I + 1`
                │
                └─ IF `c_I == 0` (`REGRESSION_REVIEW: CLEAN`):
                     └─ Pop UP to Outer Loop Round `O + 1` → STOP at [MANUAL GATE 1]
                        for fresh 6-axis Outer Discovery!
```

### Turn Rhythm (One Expensive Step per User Go-Ahead)

| Turn Type | What Runs | Ends By |
| --- | --- | --- |
| **Discovery + Fix Turn** *(after user approves Outer Batch `O`)* | Launch 6 Hydrogen `DISCOVERY` investigators → wait for all 6 → kill workers → main session independently verifies all claims against Ghidra/code → if `T_O` non-empty, implements fixes + discriminating tests + targeted tests + `fix:` commit(s) → updates ledger. | **Stops** with concise verified triage/fix summary and asks user go-ahead for Inner Regression Batch `(O, 1)` (or runs final Merge Gate if `T_O` was empty!). |
| **Regression (+ Fix) Turn** *(after user approves Inner Batch `(O, I)`)* | Launch Hydrogen `REGRESSION_REVIEW` investigators (6 axes, or impacted axes only if user chooses) → wait → kill workers → main session verifies any blocking regressions → if `c_I > 0`, fixes + discriminating tests + `fix:` commit(s) → updates ledger. | **Stops** and asks user go-ahead for either Inner Regression Batch `(O, I + 1)` (if `c_I > 0`) or fresh Outer Discovery Batch `O + 1` (if `c_I == 0`). |
| **Close & Merge Turn** *(once fresh Outer Batch returns 0 verified findings across all 6 axes)* | Runs full `GEMINI.md` Merge Gate (`cargo test --workspace --release`, `./scripts/clippy-all-os.sh`, `cargo build --release -p rbr-viewer`, `build_map.py` + `rust_inventory.py`), updates `audit-archive.md` + `plan.md`, commits `docs:`, merges `--no-ff` to `main`, deletes audit branch. | Done! |

---

## 5. Severity & Parity Rubric

| Class | Scope | Handling |
| --- | --- | --- |
| **Blocking (Cat. 1 Parity / Correctness)** | Verified mismatch vs shipped binaries/assets (`RichardBurnsRally_SSE.exe`, `NGP.dll`, `HedgeHog3D.dll`, `LocoMotion.dll`, `rbr_rx.dll`, `NgpFmodDaemon.exe`, offline RSF plugins), broken invariants, crashes/panics/UB/OOM, state leaks, caller regressions, reachable `NaN`/`Inf`, or RT-audio heap allocations. | Must be fixed with a discriminating regression test (or formally disproven in main session). Blocks closure. |
| **Low — Objective (Bundled R1 Only)** | Small, localized, unambiguously correct polish or minor edge-case guards. | **Outer Round 1:** bundled with Blocking fixes. **Inner Round 2+ / Outer Round 2+:** never reopens Inner Loop or increments `blocking_count`; logged to `Deferred`. |
| **Cat. 2 / Cat. 3b Retail Quirks** | Intentional faithful Stage A original-game quirks tracked in [stage-b-backlog.md](stage-b-backlog.md). | **Not a bug on `main`** — keep faithful 1:1 (log only if newly discovered and undocumented). |
| **Deferred (`DEF-*`)** | Out-of-scope Tier 4 ceilings, hyper-synthetic extremes, or cross-branch handoffs. | Log with stable ID in [deferred-to-audit.md](deferred-to-audit.md) / [audit-archive.md](audit-archive.md) and pass in Round 2+ Exclusions. |
| **Subjective / Style** | Naming preferences, speculative refactors, style nits. | Drop silently. |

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
   - **`DISCOVERY`:** Read-only. Audit *only* your assigned axis against Ghidra/SQLite/`objdump`/shipped assets. Focus on high-impact behavioral, numerical, physics, audio, rendering, format, and lifecycle parity discrepancies (especially Tier 1–3 recent changes and core gameplay loops). Emit compact Ticket Packets + Boundary Notes, or `CLEAN (0 findings)`. Respect `exclusions` unless providing a new concrete counterexample. Never read `out/ref/`. Never run `cargo`.
   - **`REGRESSION_REVIEW`:** Read-only. Scope *strictly* to the provided `git diff`, frozen tickets + dispositions, immediate callers/callees, discriminating tests, and `Disproven` claims. Verify: (1) each fix truly closes the root cause + sibling sites, (2) zero regressions in callers/shared state, (3) every new test actually fails without the fix, and (4) `Disproven` claims hold. **Hard Scope Fence:** do not start an unrelated bug hunt; park unrelated spots under `Deferred (Next Outer Round)` with `blocking_count` unchanged. End with `blocking_count: <N>` and `REGRESSION_REVIEW: CLEAN | BLOCKED`.

---

## 7. Convergence & Merge Gate Criteria

The audit branch `audit/ghidra-broad-axis-parity` merges `--no-ff` into `main` **only when ALL of the following hold**:

1. Every verified Blocking defect from every Outer Round has been fixed in the main session with a discriminating regression test and cleared by an Inner `REGRESSION_REVIEW: CLEAN` (`blocking_count == 0`).
2. A **subsequent fresh 6-axis Outer Discovery batch** returns **`0` verified new Blocking findings across all 6 axes**.
3. The full `GEMINI.md` **Merge Gate** passes cleanly:
   - `cargo test --workspace --release` (`0` failures)
   - `./scripts/clippy-all-os.sh` (`0` warnings across macOS, Linux, Windows)
   - `cargo build --release -p rbr-viewer`
   - `python3 -B analysis/tools/build_map.py && python3 -B analysis/tools/rust_inventory.py check && python3 -B analysis/tools/rust_inventory.py stale-refs` (when `analysis/knowledge/` changes)
4. Findings and verification coverage are archived in [audit-archive.md](audit-archive.md) and [plan.md](plan.md), and the branch is deleted after merge.
