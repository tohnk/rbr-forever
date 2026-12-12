# RSF RBR Reconstruction — Plan & Roadmap

Updated: 2026-12-12  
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

Phases 1–6 (archived in [plan-archive.md](plan-archive.md)), all Stage 1A–1D binary recovery & gap-closure waves, offline RSF display plugins (`openRBRTriples`, `GaugerPlugin`, `openRBRVR`), Pre-Playtest Fedora Linux hardening, self-contained zero-`-devel` Linux audio/input (`cce7c42`), and Visual/UI/Behavioral Parity **Tiers 1–3** ([parity-roadmap.md](parity-roadmap.md)) are complete:

- **Static Binary Coverage:** `100.0%` decided & `100.0%` exact non-circular Consequential Coverage (`1,283.0 / 1,283.0 KB`, `0.0 KB` missing, `0.0 KB` undecided) across all `6/6` core binaries (`45,070` RAM fns) & `9/9` active subsystems; `3,127` curated symbols; `22` tracked binary artifacts; `112/112` Rust files classified 1:1; `0` stale `impl_refs`; `0` open gaps workspace-wide.
- **Verification Baseline (active `audit/ghidra-broad-axis-parity` branch, `0e2139c`):** `919` workspace release tests green (`0` failures), `0` cross-OS Clippy warnings (macOS, Linux, Windows), clean `rbr-viewer` release build, `0` open items in [deferred-to-audit.md](deferred-to-audit.md).

---

## Next Options — Ranked by Leverage (`payoff / total wall-clock time`)

| Rank | Option | Scope & Payoff | Recommended Mode & Split |
| --- | --- | --- | --- |
| **1 (In Progress — Ghidra-First Parity Audit)** | **Finish `audit/ghidra-broad-axis-parity` (Outer Round 3 Discovery)** | Fresh 6-axis Ghidra-first parity sweep across `A1..A6` on `0e2139c` per [parity-audit.md](parity-audit.md); auto-merges `--no-ff` into `main` on a clean pass. | **`/swarm`** (`6` read-only `xhigh` investigators, `A1..A6`, `broad` or `broad-cautious` profile) → main-session verification & fixes. |
| **2 (Live Fedora Playtesting)** | **Push `main` & Live Fedora Linux Playtesting** | Playtest `rbr-viewer` on physical Fedora hardware (Vulkan/Wayland/X11, PipeWire/ALSA, pure-Rust `evdev` wheel/pedals/shifter + `FF_CONSTANT`, plus Tiers 2–3 splashes, 3D maps, `PC_Generic` dashes/fonts, 4:3 menu skin, and stereo Freeverb/`ChannelMix`). | **Manual playtesting**, followed by sequential or targeted `/swarm` fixes. |
| **3 (Upcoming — Native Rust/Slint Launcher)** | **Native Rust + Slint RSF Launcher** | Dedicated desktop Rust + Slint frontend matching the real RSF RBR workflow without rebuilding vanilla's 8-car 2004 menu tree. | **Sequential** design & prototype in main session. |
| **4 (Alternate-Framing Tiered Audit)** | **Fresh-Axis Tiered Parity Audit (`tiered` profile)** | Re-audit along freshly conceived axes and cohesive sub-slices per [parity-audit.md](parity-audit.md) (`tiered` profile) to break single-framing blind spots after launcher/playtest integration settles. | **`/swarm`** sized to the newly conceived axis/slice boundaries. |
| **5 (Optional — Native OpenXR Backend)** | **Optional `#[cfg(feature = "openxr")]` Headset Backend for `VrRuntimeBackend`** | Plugs a feature-gated native OpenXR runtime behind the existing zero-C-SDK `VrRuntimeBackend` trait for live VR headset submission. | **Sequential** in main session. |

---

## Policy for Original-Game Bugs vs. Faithful Quirks (Stage A vs. Stage B)

Keep **Stage A (1:1 faithful baseline on `main`)** cleanly separated from **Stage B (post-baseline improvements)** so fidelity remains measurable:

| Category | Scope | Stage A (1:1 Faithful Baseline on `main`) | Stage B (Post-Baseline) |
| --- | --- | --- | --- |
| **Cat. 1 — Our Implementation Bugs & Fidelity Gaps** | Bugs, state leaks, crashes, or behavioral/numerical mismatches introduced by our Rust code relative to the shipped binaries/assets. | **Fix all verified objective bugs (High, Medium, and Low) ASAP in the same round before merge; defer only ambiguous / non-objective items.** | — |
| **Cat. 2 — Original-Game Gameplay/Physics Bugs & Quirks** | Retail RBR/NGP 7.5 physics approximations, constants, format quirks, or unintended retail bugs that affect driving, setups, timing, or rules. | **Keep faithful 1:1** (log notable quirks in [stage-b-backlog.md](stage-b-backlog.md)). | Optional fixes gated behind an explicit `FidelityMode` flag (`AuthenticNgp75` stays default). |
| **Cat. 3a — Original-Game Crashes / UB / OOM / `NaN`** | Inputs where the original C++ binary segfaults, hits UB, OOMs, or divides by zero into `NaN`/`Inf`. | **Guard safely at the boundary** while keeping 1:1 parity on valid inputs. | Revisit if richer UX/recovery is desired. |
| **Cat. 3b — Original-Game Non-Gameplay Glitches** | Non-crashing retail menu, UI, string, or cosmetic glitches without changing driving/physics/stage rules. | **Keep faithful (or untouched) and log in [stage-b-backlog.md](stage-b-backlog.md)** with `(artifact_id, va)` and impact. | Fix freely on top of Stage A. |

- **Zero undocumented divergences:** Any intentional Stage A deviation from valid retail behavior must be tracked in `analysis/knowledge/divergences.jsonl` (none exist yet).
