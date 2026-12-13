# RSF RBR — Ghidra-First Parity Audit Workflow (`parity-audit.md`)

Instantiates [/Volumes/Extreme/antigravity/parity-audit-methodology.md](/Volumes/Extreme/antigravity/parity-audit-methodology.md) for `rbr-forever`. Follows `~/.gemini/GEMINI.md` and [GEMINI.md](GEMINI.md) hard boundaries, High/Medium/Low ASAP bug policy, commit grouping, and Merge Gate.

---

## 1. Ground-Truth Oracles & Stage A vs. Stage B Categorization

Per [/Volumes/Extreme/antigravity/parity-audit-methodology.md](/Volumes/Extreme/antigravity/parity-audit-methodology.md) (§1 & §3), **a bug audit and a binary parity audit are the same thing** on `rbr-forever`: every behavioral, numerical, layout, audio, rendering, and lifecycle claim MUST be grounded directly in our retail oracles (never Rust-only reading alone):
- `analysis/recovery/index.sqlite` (navigational atlas: symbols, call graph, RTTI vtables, hooks, claims, gaps)
- `out/ghidra_exports/` & `objdump -d -M intel` on `out/rbr_game/` / `out/rbr_binaries/` (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5 rev 779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`, offline RSF plugins)
- Shipped game assets under `out/rbr_game/` (`physics.rbz`, `AudioFMOD/*.bank`, `.dls`, `.lbs`, `.sgc`, `Strings/`, `Plugins/`, etc.)

Speculative claims lacking binary/asset verification must be marked `Hypothesis` and independently verified or disproven in the main session before any edit.

### RBR Stage A (`main`) vs. Stage B Bug Categorization

| Category | RBR Scope | Stage A (`main` — 1:1 Faithful Baseline) | Stage B (Post-Baseline) |
| --- | --- | --- | --- |
| **Cat. 1 — Our Implementation Bugs & Parity Gaps** | Any verified objective mismatch (High, Medium, Low) in `crates/` relative to shipped offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB binaries/assets, crashes/panics/UB/OOM, state leaks, caller regressions, reachable `NaN`/`Inf`, or RT-audio heap allocations. | **Fix ASAP in the same round** with a discriminating test (counts toward `o_O` and `c_I`; never defer verified objective Low bugs). | — |
| **Cat. 2 — Original-Game Gameplay/Physics Bugs & Quirks** | Retail RBR/NGP 7.5 physics approximations, constants, format quirks, or unintended retail bugs affecting driving, setups, timing, or rules. | **Keep faithful 1:1**; log newly discovered quirks with `(artifact_id, va)` and impact in [stage-b-backlog.md](stage-b-backlog.md). | Optional fixes gated behind a fidelity flag (`AuthenticNgp75` default) or downstream branch. |
| **Cat. 3a — Original-Game Crashes / UB / OOM / `NaN`** | Inputs where the original C++ binary segfaults, hits UB, OOMs, or divides by zero into `NaN`/`Inf`. | **Guard safely at the boundary** while keeping 100% 1:1 parity on valid inputs. | Revisit if richer UX/recovery is desired. |
| **Cat. 3b — Original-Game Non-Gameplay Glitches** | Non-crashing retail menu, UI, string, shader, or cosmetic glitches that do not alter driving/physics/stage rules. | **Keep faithful 1:1** (not a Cat. 1 bug); log newly discovered quirks in [stage-b-backlog.md](stage-b-backlog.md). | Fix freely on top of Stage A. |

- **Zero undocumented divergences:** Any user-approved Stage A deviation from valid retail behavior must be recorded in `analysis/knowledge/divergences.jsonl` (none exist yet).

---

## 2. Runtime & Gating Profiles (Model-Agnostic, Always `xhigh`)

Profiles are strictly **model-agnostic** (always run at **`xhigh` / maximum reasoning effort** regardless of model) and share independent main-session verification, universal shrinking inner regression fan-out, dual-window convergence (`outer_history` + `inner_history` with reset after architectural escalation), and automatic Merge Gate + close on a clean fresh outer pass:

| Profile | Discovery Sharding | Inner Regression Fan-Out | Manual Approval Gates |
| --- | --- | --- | --- |
| **`checkpoint`** *(Inter-Tier 1-Pass)* | **Single** fresh discovery pass across the active `7`-axis partition below (`A1, A2, A3a, A3b, A4, A5, A6`; or touched + seam axes for narrow feature tiers). Fixes all verified Cat. 1 findings, runs shrinking inner regression to `CLEAN`, then merges to `main` without requiring a second `o_O == 0` outer discovery pass. | **Shrinking per axis:** re-reviews only axes modified/impacted in the prior fix pass; skips clean untouched axes until all active axes report `CLEAN`. | **Outer-gated:** runs the single discovery pass → verification/fixes → shrinking inner regression loop autonomously through `CLEAN`, then runs the Merge Gate and merges `--no-ff` to `main`. |
| **`tiered`** *(Sub-Sliced Full Convergence)* | Each axis below is split into cohesive owner slices `S1..Sk` + thin seam slice `F` (`1` read-only investigator per slice). Loops outer discovery rounds until `o_O == 0`. | **Shrinking per slice:** re-reviews only slices modified/impacted in the prior fix pass; skips clean untouched slices. | **Outer-gated by default** (loops inner regression automatically until clean or escalation; stops for manual approval before each fresh Outer Discovery round). *(Optional cautious mode gates inner batches too.)* |
| **`broad`** *(Full Convergence)* | `1` read-only investigator per active axis (`A1..A6` or 7-way `A1, A2, A3a, A3b, A4, A5, A6`); **all axes** run together on every Outer Discovery round until `o_O == 0`. | **Shrinking per axis:** re-reviews only axes modified/impacted in the prior fix pass (e.g., `7 -> 4 -> 2 -> 0`); skips clean untouched axes. | **Outer-gated:** stops for manual approval before each fresh Outer Discovery round (`[MANUAL GATE 1]`); runs verification, fixes, and shrinking inner regression rounds **autonomously** through convergence or escalation. |
| **`broad-cautious`** *(Quota-Cautious Full Convergence)* | Same sharding as `broad`; **all axes** run together on every Outer Discovery round until `o_O == 0`. | **Shrinking per axis:** re-reviews only modified/impacted axes; skips clean untouched axes. | **Batch-gated:** stops for manual approval before **every** subagent batch — both Outer Discovery (`[MANUAL GATE 1]`) and every Inner Regression batch (`[MANUAL GATE 2]`). |

---

## 3. Current RBR Axis Partition (`7`-Way: `A1, A2, A3a, A3b, A4, A5, A6`)

Default partition for `checkpoint` and `broad` audits (splitting audio into `A3a` and `A3b` avoids single-worker context thrashing across 4 binaries + 57 `.bank` files; future final audits may define alternate axes/slices to vary framing):

| Axis ID | Worker Name | Owned Scope | Primary Binary / Asset Oracles |
| --- | --- | --- | --- |
| **A1** | `parity-formats` | `crates/rbr-formats/`, `crates/rbr-inspect/` | `RichardBurnsRally_SSE.exe`, `NGP.dll`, `HedgeHog3D.dll`, `LocoMotion.dll`, `rbr_rx.dll`, `RBRHUD.dll`, `PaceNote.dll`, `RBRControls.dll`, `openRBRTriples.dll`, `GaugerPlugin.dll`, `openRBRVR.dll`, shipped `out/rbr_game/` assets |
| **A2** | `parity-physics` | `crates/rbr-physics/` | `RichardBurnsRally_SSE.exe` (`0x0050xxxx..0x0054xxxx`), `NGP.dll` (v7.5 rev 779 physics/tyres/turbo/thermo/damage/diffs/collision), `RBRControls.dll` (clutch-bite), shipped `physics.rbz` |
| **A3a** | `parity-audio-core` | `crates/rbr-audio/src/{lib,mixer,engine_synth,decoder,linux_audio}.rs` | `RichardBurnsRally_SSE.exe` (`0x004bxxxx..0x004exxxx` speech/ambient/rain/EQ/LP/tyre skid/replay gates), `NGP.dll` audio hooks, `.eng` + `Audio/` + `Speech/` |
| **A3b** | `parity-audio-fmod` | `crates/rbr-audio/src/{fmod_synth,dsp,convolution}.rs` (+ `crates/rbr-formats/src/fmod_studio.rs` audio-side semantics) | `NgpFmodDaemon.exe`, `fmod.dll` / `fmodstudio.dll` DSP/IR/modulator layout, `57` shipped `AudioFMOD/*.bank` |
| **A4** | `parity-gameplay` | `crates/rbr-gameplay/` | `RichardBurnsRally_SSE.exe` (stage loop, driveline, timing, CFH, Rally Season, Service Park `NRepair`, AI themes, Hotseat, Rally School, Replay `.rpl`/`.gho`, Weather daemon), `NGP.dll` hooks, `PaceNote.dll`, `Scripts.rbz` |
| **A5** | `parity-render` | `crates/rbr-render/` | `HedgeHog3D.dll` (shaders, sky/clouds, Hoffman-Preetham, drop shadow, stencil shadows, dirt rebake steps, env cubemap, flares, splashes, cloth, post-process), `LocoMotion.dll` (driver IK), `rbr_rx.dll` (BTB shaders/LOD), `RichardBurnsRally_SSE.exe` (`PC_Generic_*.bnk` HUD/Digidash/Minidash/fonts, `splash.dat`, `CPC_MenuMap3D`), `RBRHUD.dll`, `RBRCountdown`, `openRBRTriples.dll`, `GaugerPlugin.dll`, `openRBRVR.dll` |
| **A6** | `parity-viewer` | `crates/rbr-viewer/` (+ cross-crate seams in `main.rs`, `menu.rs`, `input.rs`, `ffb.rs`, `head_tracking.rs`) | `RichardBurnsRally_SSE.exe` (input filter, FFB scaling, TrackIR, cameras, `CFrontEndDaemon`/Garage/Service/School/Replay/Options orchestration), `NGP.dll` (`centerMenu`, `fixVSync`, shift lights, UDP fan-out, car slots), `RBRControls.dll`, `PaceNote.dll`, `RBRHUD.dll`, plus Boundary Notes from `A1..A5` |

---

## 4. RBR Ledger, Hygiene & Auto-Close Rules

- **On-disk ledger:** `out/tmp/parity-audit-ledger.md` on active audit branches (always under git-ignored `out/tmp/`).
- **Read-only investigator hygiene:** Investigators NEVER edit files and NEVER run `cargo` builds/tests (preventing `target/` lock contention). Main session is the sole writer and test/Clippy runner.
- **Context & disassembly hygiene:** Keep `objdump` calls targeted to focused `30–80`-instruction windows (avoid dumping multi-kilobyte raw disassemblies into context), scan the 57-bank corpus at most once per pass with a compact summary script, and wrap up and post verified tickets once the assigned file pass finishes rather than spiraling across compactions.
- **Close & Merge Rules:**
  - **`checkpoint` profile:** Once the single discovery pass's verified Cat. 1 fixes converge `CLEAN` across shrinking inner regression, run the `GEMINI.md` Merge Gate, archive in [audit-archive.md](audit-archive.md) and [plan.md](plan.md) in a separate `docs:` commit, merge `--no-ff` into `main`, and delete the branch.
  - **Full convergence profiles (`broad`, `broad-cautious`, `tiered`):** Automatically run the Merge Gate, archive, merge `--no-ff`, and delete the branch once a fresh full-scope Outer Discovery round returns `o_O == 0` (**`0` verified Cat. 1 bugs across all active axes/slices together**). Run `python3 -B analysis/tools/rust_inventory.py check && python3 -B analysis/tools/rust_inventory.py stale-refs` whenever `analysis/knowledge/` changes.
- **Ticket Packet & Mode Charters:** Use the Ticket Packet schema and `DISCOVERY` / `SEAM` / `REGRESSION_REVIEW` / `FINAL_SIGN_OFF` charters in [/Volumes/Extreme/antigravity/parity-audit-methodology.md](/Volumes/Extreme/antigravity/parity-audit-methodology.md) (§6), passing `stage-b-backlog.md`, `Previously Disproven`, and `DEF-*` exclusions on Outer Round 2+.
