# RSF RBR Reconstruction — Plan & Roadmap

Updated: 2026-12-17  
Follows `~/.gemini/GEMINI.md` and [GEMINI.md](GEMINI.md) rules.  
Parity Roadmap & Tiers: [parity-roadmap.md](parity-roadmap.md) · Parity Audit: [parity-audit.md](parity-audit.md) · RE Workflow: [workflow.md](workflow.md) · Swarm Workflow: [swarm-workflow.md](swarm-workflow.md) · Stage B Backlog: [stage-b-backlog.md](stage-b-backlog.md) · Deferred Queue: [deferred-to-audit.md](deferred-to-audit.md) · Archives: [plan-archive.md](plan-archive.md) · [audit-archive.md](audit-archive.md) · [rerbr-oracle-audit-archive.md](rerbr-oracle-audit-archive.md)

---

## Goal & `main` Branch Policy

Build a native, from-scratch Rust + `wgpu` reimplementation of **RallySimFans Richard Burns Rally** (RBR 1.02 SSE + **NGP 7.5 rev 779** + RSF offline content and BTB/RX stages) targeting macOS (Apple Silicon / Metal), Linux (Vulkan), and Windows, driven directly by user-supplied game files under `out/rbr_game/`.

- **Strict 1:1 offline fidelity on `main`:** `main` aims to be as close to 1:1 visually and behaviorally with shipped offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB content as possible (direct-LDR hardware MSAA `1×`/`4×`, retail shaders/assets/HUD chrome, faithful 1:1 retail quirks, zero opt-in Stage B toggles, and self-contained zero-`-devel` Linux audio/input).
- **Archived restore points in git history** (for any optional future non-retail/Stage B branch if ever requested):
  - **HDR / Bloom / GT-Filmic / DoF:** removed in `e2b17d5` (`refactor/faithful-ldr-renderer`); pre-removal commit **`1e6103a`** (`git revert e2b17d5`).
  - **Non-Retail Visuals & HUD Overlays (Tier 1 Branch A):** rearview mirror RTT/bezel (`mirror.rs`), 3D turntable studio (`turntable.{rs,wgsl}`), `ShadowMode::FullCsm`, custom HUD status bar, and live HUD telemetry strip-chart removed in `9d95f2f` (merged `d4fa3fe`); pre-removal commit **`a7a274a`** (`git revert 9d95f2f`).
  - **Stage B Toggles, `practice.rs` & Non-Retail Fixes (Tier 1 Branch B):** `FidelityMode::StageBEnhanced` (`fidelity.rs`), `experimental_als_enthalpy` (`EXP ALS`), Sector Practice / Quick Rewind (`practice.rs`), and opt-in Stage B bug fixes removed in `271b1a3`; pre-removal commit **`d4fa3fe`** (`git revert 271b1a3`).

---

## Current Status Snapshot

Phases 1–6 (archived in [plan-archive.md](plan-archive.md)), all Stage 1A–1D binary recovery & gap-closure waves, offline RSF display plugins (`openRBRTriples`, `GaugerPlugin`, `openRBRVR`), Pre-Playtest Fedora Linux hardening, self-contained zero-`-devel` Linux audio/input (`cce7c42`), Visual/UI/Behavioral Parity **Tiers 1–3** ([parity-roadmap.md](parity-roadmap.md)), **Ghidra-First Broad-Axis Parity Audit Rounds 1–4 + Pre-R5 Parked-Leads Sweep** (`audit/ghidra-broad-axis-parity`, `150+` verified Cat. 1 fixes, `6 / 6` inner-regression `CLEAN`), **Tier 4A — In-Game Retail `CFrontEndDaemon` & `CGameMenuDaemon` Menus + 3-Worker `checkpoint` Parity Audit** (`c51ac36..2c3f987`, `49` verified audit fixes, `inner_history = [19, 3, 0]`), **Tier 4B — Pure-Rust/WGPU Retail Car Stencil Shadow Volumes (`HedgeHog3D.dll`) + 2-Worker `checkpoint` Parity Audit** (`59dfd28..dfe5cd7`, `9` verified audit fixes, `inner_history = [1, 0]`), **Tier 4C — Pure-Rust 1:1 `DirectorsCut.dll` v1.0.0 Replay Director Port + 2-Worker `checkpoint` Parity Audit** (`5f2b9ad..f9c4676`, `41` verified audit fixes + `3` adjacent binary fixes, `inner_history = [10, 3, 2, 0]`), **Full-Game 7-Axis `broad` Parity Audit — Outer Rounds 1–7** (`e2d3931..0e23dec`, `456` total verified Cat. 1 fixes across Rounds 1–7: `285` discovery [`outer_history = [52, 41, 43, 35, 41, 26, 47]`] + `171` inner regressions with all 7 inner loops converged `CLEAN`, plus the post-R6 **Playtest UI/Pause/Auto-Gear 1:1 Parity Sweep** `4821f07..521facb` adding retail `FE[*]`/`GM[*]` 1:1 menu tree, zero option leaks, Neutral stage spawn, stock/NGP auto-gear parity, and `25` inner regression fixes converging `CLEAN` `[12, 8, 3, 2, 0]`) are **100% complete on `main`**:

- **Static Binary Coverage:** `100.0%` decided & `100.0%` exact non-circular Consequential Coverage (`1,301.1 / 1,301.1 KB`, `0.0 KB` missing, `0.0 KB` undecided) across all `6/6` core binaries (`45,070` RAM fns) & `9/9` active subsystems; `3,145` curated symbols; `23` tracked binary artifacts; `119/119` production Rust files classified 1:1; `0` stale `impl_refs`; `0` open gaps workspace-wide.
- **Verification Baseline (`main`):** **`1,054`** unfiltered workspace release tests green (`0` failures, `0` ignored across `29` non-empty / `34` total suites), `0` cross-OS Clippy warnings (macOS, Linux, Windows), clean `rbr-viewer` release build, `0` open items in [deferred-to-audit.md](deferred-to-audit.md).

---

## Next Options — Ranked by Leverage (`payoff / total wall-clock time`)

**Current Phase:** Outer Round 7 (`97a4887..0e23dec`, `80` verified fixes: `47` discovery + `33` inner regressions converging `CLEAN` `[19, 9, 5, 0]`) is merged to `main` as a clean playtest checkpoint. Ready to run **Outer Discovery Round 8** on a fresh branch (resetting `outer_history = []` post-playtest-expansion, with `9` parked lead groups queued in `out/tmp/parity-audit-ledger.md`, per [parity-audit.md](parity-audit.md)).

| Rank | Option | Scope & Payoff | Recommended Mode & Split |
| --- | --- | --- | --- |
| **1 (Final Parity Freeze)** | **Full-Game 7-Axis `broad` Parity Audit — Outer Round 8+ to Convergence (`o_O == 0`)** | Resume Ghidra-first convergence audit on a fresh branch (`audit/full-game-7axis-broad-parity-r8`, fresh `outer_history = []`) across all `7` axes (`A1`–`A6` with `A3a`/`A3b` audio split, settling the `9` parked O7 lead groups + fresh deep-tail binary parity) until a fresh full-scope Outer Discovery round returns `o_O == 0`. | **`/swarm`** (`7` read-only `xhigh` investigators: `A1` `rbr-formats`/`rbr-inspect`, `A2` `rbr-physics`, `A3a` `rbr-audio` core, `A3b` `rbr-audio` FMOD DSP, `A4` `rbr-gameplay`, `A5` `rbr-render`, `A6` `rbr-viewer`) → main-session verification/fixes + autonomous shrinking inner regression. |
| **2 (Higher-Priority Deferred)** | **macOS Raw IOKit USB HID PID FFB** | Pure-Rust / system IOKit USB HID PID constant-force backend for DD wheels on macOS lacking a `ForceFeedback.framework` plugin (user plans to test on macOS). | **Sequential** in main session when requested. |
| **3 (Alternate Deep Audit)** | **Freshly Conceived `tiered` Sub-Sliced Convergence Audit** | Re-partition the engine along alternate axes/slices (`S1..Sk` + seam `F`) to break single-framing blind spots after or instead of `broad`. | **`/swarm`** (sub-sliced `tiered` profile per [parity-audit.md](parity-audit.md)). |
| **Lower-Priority Deferred** | **Slint RSF Launcher · Live OpenXR Backend · Full Lua 4.0 VM / `RBR.wmv`** | Standalone Rust + Slint RSF Launcher; `#[cfg(feature = "openxr")]` VR backend; non-shipped Lua 4.0 / `RBR.wmv` (deferred to keep pure-Rust zero-external-dep builds). | **Sequential** when explicitly requested. |

---

## Original-Game Bug Policy (Stage A vs. Stage B)

Authoritative Stage A (`main` 1:1 faithful baseline) vs. Stage B (`Cat. 1 / 2 / 3a / 3b`) categorization rules live in [parity-audit.md](parity-audit.md) (with faithful retail quirks cataloged in [stage-b-backlog.md](stage-b-backlog.md)).
