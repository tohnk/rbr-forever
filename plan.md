# RSF RBR Reconstruction — Plan & Roadmap

Updated: 2026-12-13  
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

Phases 1–6 (archived in [plan-archive.md](plan-archive.md)), all Stage 1A–1D binary recovery & gap-closure waves, offline RSF display plugins (`openRBRTriples`, `GaugerPlugin`, `openRBRVR`), Pre-Playtest Fedora Linux hardening, self-contained zero-`-devel` Linux audio/input (`cce7c42`), Visual/UI/Behavioral Parity **Tiers 1–3** ([parity-roadmap.md](parity-roadmap.md)), and **Ghidra-First Broad-Axis Parity Audit Rounds 1–4 + Pre-R5 Parked-Leads Sweep** (`audit/ghidra-broad-axis-parity`, `150+` verified Cat. 1 fixes, `6 / 6` inner-regression `CLEAN`) are complete on `main`:

- **Static Binary Coverage:** `100.0%` decided & `100.0%` exact non-circular Consequential Coverage (`1,283.0 / 1,283.0 KB`, `0.0 KB` missing, `0.0 KB` undecided) across all `6/6` core binaries (`45,070` RAM fns) & `9/9` active subsystems; `3,127` curated symbols; `22` tracked binary artifacts; `112/112` Rust files classified 1:1; `0` stale `impl_refs`; `0` open gaps workspace-wide.
- **Verification Baseline (`main`):** **`941`** workspace release tests green (`0` failures, `0` ignored across `36` suites), `0` cross-OS Clippy warnings (macOS, Linux, Windows), clean `rbr-viewer` release build, `0` open items in [deferred-to-audit.md](deferred-to-audit.md).

---

## Next Options — Ranked by Leverage (`payoff / total wall-clock time`)

**Inter-Tier Cadence:** Build each remaining pure-Rust **Tier 4** sub-tier (`4A` → `4B` → `4C`) cleanly in `main` / feature branches, running a single **1-pass 7-worker `checkpoint` parity audit** (`A1, A2, A3a, A3b, A4, A5, A6` + shrinking inner regression to `CLEAN`, per [parity-audit.md](parity-audit.md)) between tiers. Once Tier 4 completes ("fully 1:1 in theory"), run the full multi-round `o_O == 0` parity audit (`broad` / `tiered`).

| Rank | Option | Scope & Payoff | Recommended Mode & Split |
| --- | --- | --- | --- |
| **1 (Next Tier — Tier 4A)** | **In-Game Retail `CFrontEndDaemon` Menus** | Replace our custom 2-column tabbed `LauncherMenu` with authentic Warthog in-game `CFrontEndDaemon` menus, page flow, and `PC_Generic_*.bnk` chrome/fonts inside `rbr-viewer` (keeping RSF stages/cars/plugins accessible). | **Phase 1 `/swarm`** (`3` read-only Ghidra investigators over `CFrontEndDaemon` / menu widgets / `PC_Generic` menu sprites) → **Sequential** implementation → **`checkpoint` audit**. |
| **2 (Tier 4B)** | **Pure-Rust/WGPU Stencil Shadow Volumes (`HedgeHog3D.dll`)** | Implement retail `s_*` car silhouette edge extrusion (`0x10040df0`/`0x10041810`), stencil pass, and shadow-quad composite on classic `.lbs` stages in pure Rust/WGPU. | **Sequential** (or `2`-worker Ghidra read-only prep + sequential implementation) → **`checkpoint` audit**. |
| **3 (Tier 4C)** | **1:1 `DirectorsCut.dll` Replay Director Port** | Ghidra RE of shipped `DirectorsCut.dll` (`1.1 MB`) and pure-Rust 1:1 replacement of clean-room [director.rs](crates/rbr-gameplay/src/director.rs). | **Phase 1 `/swarm`** (`2` read-only Ghidra investigators on `DirectorsCut.dll`) → **Sequential** implementation → **`checkpoint` audit**. |
| **4 (Final Parity Freeze)** | **Full Multi-Round Convergence Parity Audit (`broad` / `tiered` to `o_O == 0`)** | Run full fresh-axis / sub-sliced convergence audit across the completed 1:1 engine once Tier 4 lands. | **`/swarm`** (`7`-axis `broad` or freshly conceived `tiered` slices) → main-session verification & fixes. |
| **Higher-Priority Deferred** | **macOS Raw IOKit USB HID PID FFB** | Pure-Rust / system IOKit USB HID PID constant-force backend for DD wheels on macOS lacking a `ForceFeedback.framework` plugin (user plans to test on macOS). | Sequential in main session when requested. |
| **Lower-Priority Deferred** | **Slint RSF Launcher · Live OpenXR Backend · Full Lua 4.0 VM / `RBR.wmv`** | Standalone Rust + Slint RSF Launcher; `#[cfg(feature = "openxr")]` VR backend; non-shipped Lua 4.0 / `RBR.wmv` (deferred to keep pure-Rust zero-external-dep builds). | Sequential when explicitly requested. |

---

## Original-Game Bug Policy (Stage A vs. Stage B)

Authoritative Stage A (`main` 1:1 faithful baseline) vs. Stage B (`Cat. 1 / 2 / 3a / 3b`) categorization rules live in [parity-audit.md](parity-audit.md) (with faithful retail quirks cataloged in [stage-b-backlog.md](stage-b-backlog.md)).
