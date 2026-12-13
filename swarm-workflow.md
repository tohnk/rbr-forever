# Development & `/swarm` Workflow

Follows `~/.gemini/GEMINI.md` and [GEMINI.md](GEMINI.md) rules (branching, separate commit types, High/Medium/Low ASAP bug policy, sequential vs. `/swarm` sizing, and Merge Gate).  
Related docs: [plan.md](plan.md) · [parity-audit.md](parity-audit.md) · [workflow.md](workflow.md) · [deferred-to-audit.md](deferred-to-audit.md)

---

## When to Use `/swarm` vs. Main Session

Use `/swarm` strictly for **parallelizable read-only discovery** (2+ genuinely independent subsystems or modules). Run naturally sequential work directly in the main session.

| Stage | Parallel? | Default | Exceptions for a fresh-context worker |
| --- | --- | --- | --- |
| **Discovery / RE / audit** | Yes (2+ slices) | Parallel read-only `inherit` investigators | Skip `/swarm` for small, already-scoped tasks (1–2 file lookups). |
| **Synthesis & reconciliation** | No | Main session | Main session has heavy prior history, or 5+ dense/conflicting reports need an unbiased reconciler. |
| **Implementation** | No | Main session | Context hygiene only on very large sweeps (alternatively run in main + `/compact`). |
| **Verification / bug finding** | Optional | Optional fresh-context read-only `inherit` verifier | Strongly favors fresh context: breaks author confirmation bias when auditing diffs/invariants. |
| **Bug fixing** | No | Main session | Stuck/anchored on a root cause, or bloated main context (if not `/compact`ing). |

**Board hygiene:** Keep `/swarm` posts evidence-backed (`file:line`, binary VAs verified directly via `objdump` / raw PE / REA / Ghidra alongside `analysis/recovery/index.sqlite`, concrete signatures). Resolve seam contradictions via `@mention` before editing code.

---

## Standard `/swarm` Procedure

All `/swarm` workers run read-only in `workspace: "inherit"` (zero git worktree overhead, zero duplicate Cargo builds, zero merge conflicts) and never edit workspace files or run shared `cargo` builds while active:

1. **Start-of-Round Incoming Handoffs (Main Session, before `/swarm`):**
   - Clear any incoming cross-branch handoffs for the active crate from [deferred-to-audit.md](deferred-to-audit.md) and commit them before launching investigators so discovery runs against clean contracts.
2. **Parallel Read-Only Discovery (`workspace: "inherit"`, 2–6 investigators):**
   - Partition investigators strictly along genuine subsystem boundaries with light overlap at cross-module seams.
   - **Mandatory binary-ground-truth & map-discrepancy check (every investigator brief):** Use `analysis/recovery/index.sqlite` as a navigational atlas (target VAs, call graph, RTTI vtables, hooks, existing `symbols`/`claims`/`gaps`), **ground every spec directly in the shipped binaries** (`objdump -d -M intel` / raw PE bytes / REA / Ghidra) and `out/rbr_game/` assets, and include a **`Map & Claim Discrepancies`** section listing every mismatch between `index.sqlite` / `analysis/knowledge/*.jsonl` and the binary settled from the binary.
   - Never edit working-copy files while `inherit` investigators are actively reading.
3. **Synthesis, Binary Verification, Implementation & Map Reconciliation (Main Session):**
   - Reconcile investigator findings and seam contradictions (`@mention` on the board when evidence needs re-checking) and independently verify every reported **`Map & Claim Discrepancies`** item directly against the binary before implementing.
   - Implement features and fix **all verified objective bugs (High, Medium, Low) ASAP** with discriminating tests, keeping separate commits by type (`fix:` vs. `feat:`).
   - Reconcile confirmed map updates (`symbols.jsonl`, `claims.jsonl`, `triage_dispositions.jsonl`, `gaps.jsonl`, `ghidra_seed_vas.txt`) back into `analysis/knowledge/` and rebuild `index.sqlite` via `python3 -B analysis/tools/build_map.py`.
4. **Verification & Close (Main Session):**
   - Optionally run a fresh-context read-only `inherit` verifier over the diff, invariants, and tests (for full outer/inner parity audits, follow [parity-audit.md](parity-audit.md)).
   - Fix any verified verifier findings ASAP, update docs in a separate `docs:` commit, pass the `GEMINI.md` Merge Gate, merge `--no-ff` into `main`, and delete the branch.

---

## Workspace Crate Boundaries (For Investigator Sizing)

| Crate | Responsibility |
| --- | --- |
| `rbr-formats` | VFS/`.rbz`/`.dat`, stage/car/BTB/animation/audio/HUD/INI/plugin binary & text parsers and serializers |
| `rbr-physics` | NGP 7.5 rev 779 tyres, surfaces, suspension, drivetrain/turbo/diffs/thermal/damage, terrain & rigid-body collision |
| `rbr-audio` | Lock-free RT mixer, FMOD Studio `.bank` synth/DSP/convolution reverb, `.eng`/SFX/speech/ambient/rain audio |
| `rbr-gameplay` | Stage loop, driveline, pacenotes, Rally Season, Service Park, AI themes, Hotseat, Rally School, replays, TV cameras, weather, telemetry |
| `rbr-render` | `wgpu` direct-LDR renderer, WGSL shaders, classic/BTB/car loaders, FX/windscreen/cloth/IK, `PC_Generic` HUD, `RBRHUD`, `Gauger`, `Triples`, `VR` |
| `rbr-viewer` | Desktop runtime, event loop, multi-USB input & FFB (`evdev`/DirectInput/`ForceFeedback.framework`), menus, cameras, cross-crate orchestration |
| `rbr-inspect` | CLI format/corpus inspector and asset sweep utility |
