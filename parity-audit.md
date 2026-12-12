# RSF RBR — Ghidra-First Parity Audit Workflow (`parity-audit.md`)

Instantiates [/Volumes/Extreme/antigravity/audit-methodology.md](/Volumes/Extreme/antigravity/audit-methodology.md) for `rbr-forever`. Follows `~/.gemini/GEMINI.md` and [GEMINI.md](GEMINI.md) hard boundaries, High/Medium/Low ASAP bug policy, commit grouping, and Merge Gate.

---

## 1. Core Principle: Bug Audit = Parity Audit

For `rbr-forever`, **a bug audit and a binary parity audit are the same thing**: any divergence between our Rust implementation and shipped offline **RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB** binaries/assets is a **Category 1 bug** unless explicitly classified as:
- a faithful **Category 2 / 3b** original-game quirk preserved 1:1 on `main` ([stage-b-backlog.md](stage-b-backlog.md)), or
- a **Category 3a** boundary safety guard preventing UB/crash/OOM/`NaN` on invalid inputs while preserving 1:1 valid-input behavior ([plan.md](plan.md)).

Every audit pass MUST ground behavioral, numerical, layout, audio, rendering, and lifecycle claims directly in our ground-truth oracles — never Rust-only reading alone:
- `analysis/recovery/index.sqlite` (navigational atlas: symbols, call graph, RTTI vtables, hooks, claims, gaps)
- `out/ghidra_exports/` & `objdump -d -M intel` on `out/rbr_game/` / `out/rbr_binaries/` binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5 rev 779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`, offline RSF plugins)
- Shipped game assets under `out/rbr_game/` (`physics.rbz`, `AudioFMOD/*.bank`, `.dls`, `.lbs`, `.sgc`, `Strings/`, `Plugins/`, etc.)

Speculative claims lacking binary/asset verification must be marked `Hypothesis` and independently verified or disproven in the main session before any edit.

---

## 2. Runtime & Gating Profiles (Model-Agnostic, Always `xhigh`)

Profiles are strictly **model-agnostic** (do not hard-code specific model names). **Always use `xhigh` / maximum reasoning effort** regardless of which model runs as coordinator or investigator, and independently verify every investigator claim in the main session before editing or dismissing it.

| Profile | Discovery Sharding | Inner Regression Fan-Out | Manual Approval Gates |
| --- | --- | --- | --- |
| **`tiered`** *(Sub-Sliced)* | Each axis below is further split into cohesive owner slices `S1..Sk` + thin seam slice `F` (`1` read-only investigator per slice). | **Shrinking per slice:** re-reviews only slices modified/impacted in the prior fix pass; skips clean untouched slices. | **Outer-gated by default** (loops inner regression automatically until clean or escalation; stops for manual approval before each fresh Outer Discovery round). *(Optional cautious mode gates inner batches too.)* |
| **`broad`** *(Default)* | `1` read-only investigator per broad axis (`A1..A6`); **all 6 axes** run together on every Outer Discovery round. | **Shrinking per axis:** re-reviews only axes modified/impacted in the prior fix pass (e.g., `6 -> 4 -> 2 -> 0`); skips clean untouched axes. | **Outer-gated:** stops for manual approval before each fresh 6-axis Outer Discovery round (`[MANUAL GATE 1]`); runs verification, fixes, and shrinking inner regression rounds **autonomously** through convergence or escalation. |
| **`broad-cautious`** *(Quota-Cautious)* | `1` read-only investigator per broad axis (`A1..A6`); **all 6 axes** run together on every Outer Discovery round. | **Shrinking per axis:** re-reviews only modified/impacted axes; skips clean untouched axes. | **Batch-gated:** stops for manual approval before **every** subagent batch — both Outer Discovery (`[MANUAL GATE 1]`) and every Inner Regression batch (`[MANUAL GATE 2]`). |

---

## 3. Current RBR Axis Partition (`A1..A6`)

Active partition for `audit/ghidra-broad-axis-parity` (future audits may define fresh alternate axes/slices to vary framing):

| Axis ID | Worker Name | Owned Scope | Primary Binary / Asset Oracles |
| --- | --- | --- | --- |
| **A1** | `parity-formats` | `crates/rbr-formats/`, `crates/rbr-inspect/` | `RichardBurnsRally_SSE.exe`, `NGP.dll`, `HedgeHog3D.dll`, `LocoMotion.dll`, `rbr_rx.dll`, `RBRHUD.dll`, `PaceNote.dll`, `RBRControls.dll`, `openRBRTriples.dll`, `GaugerPlugin.dll`, `openRBRVR.dll`, shipped `out/rbr_game/` assets |
| **A2** | `parity-physics` | `crates/rbr-physics/` | `RichardBurnsRally_SSE.exe` (`0x0050xxxx..0x0054xxxx`), `NGP.dll` (v7.5 rev 779 physics/tyres/turbo/thermo/damage/diffs/collision), `RBRControls.dll` (clutch-bite), shipped `physics.rbz` |
| **A3** | `parity-audio` | `crates/rbr-audio/` | `RichardBurnsRally_SSE.exe` (`0x004bxxxx..0x004exxxx` speech/ambient/rain/EQ/LP/tyre skid), `NgpFmodDaemon.exe`, `fmod.dll` IR/DSP layout, `57` shipped `AudioFMOD/*.bank` + `.eng` + `Speech/` |
| **A4** | `parity-gameplay` | `crates/rbr-gameplay/` | `RichardBurnsRally_SSE.exe` (stage loop, driveline, timing, CFH, Rally Season, Service Park `NRepair`, AI themes, Hotseat, Rally School, Replay `.rpl`/`.gho`, Weather daemon), `NGP.dll` hooks, `PaceNote.dll`, `Scripts.rbz` |
| **A5** | `parity-render` | `crates/rbr-render/` | `HedgeHog3D.dll` (shaders, sky/clouds, Hoffman-Preetham, drop shadow, dirt rebake steps, env cubemap, flares, splashes, cloth, post-process), `LocoMotion.dll` (driver IK), `rbr_rx.dll` (BTB shaders/LOD), `RichardBurnsRally_SSE.exe` (`PC_Generic_*.bnk` HUD/Digidash/Minidash/fonts, `splash.dat`, `CPC_MenuMap3D`), `RBRHUD.dll`, `RBRCountdown`, `openRBRTriples.dll`, `GaugerPlugin.dll`, `openRBRVR.dll` |
| **A6** | `parity-viewer` | `crates/rbr-viewer/` (+ cross-crate seams in `main.rs`, `menu.rs`, `input.rs`, `ffb.rs`, `head_tracking.rs`) | `RichardBurnsRally_SSE.exe` (input filter, FFB scaling, TrackIR, cameras, Garage/Service/School/Replay/Options orchestration), `NGP.dll` (`centerMenu`, `fixVSync`, shift lights, UDP fan-out, car slots), `RBRControls.dll`, `PaceNote.dll`, `RBRHUD.dll`, plus Boundary Notes from `A1..A5` |

---

## 4. RBR-Specific Loop & Convergence Rules

Follows the full nested loop and dual-window convergence policy in [/Volumes/Extreme/antigravity/audit-methodology.md](/Volumes/Extreme/antigravity/audit-methodology.md) (§4):

- **On-disk ledger:** `out/tmp/cheap-parity-audit-ledger.md` on the active `audit/ghidra-broad-axis-parity` branch (`out/tmp/parity-audit-ledger.md` for future audit branches; always under git-ignored `out/tmp/`).
- **Dual convergence windows:**
  - `inner_history = [c_1, c_2, ...]` starts fresh (`[]`) on every new inner regression loop and resets (`[]`) after an inner escalation lands an architectural exit.
  - `outer_history = [o_1, o_2, ...]` persists across inner regression loops (picking back up on Outer Round `O + 1`) and resets (`[]`) after an outer escalation lands an architectural exit.
  - Both windows use the exact same **Green** (`k < 3` or `h_k < h_{k-2}`), **Yellow** (`k >= 3 && h_k >= h_{k-2}` → qualitative check of the 4 structural signatures), and **Red** (`k >= 5 && h_k >= h_{k-4}` → automatic `NON_CONVERGENCE_ESCALATION`) gates, counting **all verified objective bugs across High, Medium, and Low** (never deferring objective Lows).
- **Read-only investigator hygiene:** Investigators NEVER edit files and NEVER run `cargo` builds/tests (avoiding `target/` lock contention). Main session is the sole writer and test/Clippy runner.
- **Retail quirk exclusion:** Intentional Stage A quirks in [stage-b-backlog.md](stage-b-backlog.md) are **not** Cat. 1 bugs — keep faithful 1:1 and only log newly discovered undocumented retail quirks there.
- **Automatic Close & Merge on Clean Outer Pass:** Once a fresh full-scope Outer Discovery round returns `o_O == 0` (**`0` verified objective bugs across all active axes/slices together**), automatically run the `GEMINI.md` Merge Gate (plus `python3 -B analysis/tools/rust_inventory.py check && python3 -B analysis/tools/rust_inventory.py stale-refs` when `analysis/knowledge/` changes), archive results in [audit-archive.md](audit-archive.md) and [plan.md](plan.md) in a separate `docs:` commit, merge `--no-ff` into `main`, and delete the audit branch.

---

## 5. Ticket Packet Schema & Mode Charters

1. **Ticket Packet:**
   ```text
   ID: A<1-6>-O<outer>-<n> | Severity: Blocking | Low-Objective | Cat2-Quirk | Deferred | Policy
   Location: <path:line> (<symbol>)
   Oracle: <artifact_id:0xVA or shipped asset path + exact observed constant/formula>
   Evidence: Verified (<objdump/sqlite/file read>) | Hypothesis (<needs main-session check>)
   Mechanism & Counterexample: <exact input / call path / discrepancy>
   Blast Radius: <callers, downstream crates, or sibling sites>
   Boundary Notes (optional): <assumed cross-crate contract for A6 / other axes>
   ```
2. **Mode Charters (include in every read-only `xhigh` investigator prompt):**
   - **`DISCOVERY`:** Read-only. Audit *only* your assigned axis/slice against `index.sqlite`, `out/ghidra_exports/`, `objdump`, and shipped `out/rbr_game/` assets. Emit compact Ticket Packets + Boundary Notes, or `CLEAN (0 findings)`. Respect `exclusions` (`Previously Disproven`, `DEF-*`, `stage-b-backlog.md`) unless providing a new concrete counterexample. Never edit files. Never run `cargo`.
   - **`REGRESSION_REVIEW`:** Read-only. Scope *strictly* to the provided `git diff`, frozen tickets + dispositions, immediate callers/callees, discriminating tests, and `Disproven` claims. Verify root-cause + sibling closure, zero caller/shared-state regressions, discriminating test validity, and `Disproven` disproofs. **Hard Scope Fence:** park unrelated spots under `Next Outer Round` without changing `blocking_count`. End with `blocking_count: <N>` and `REGRESSION_REVIEW: CLEAN | BLOCKED`.
