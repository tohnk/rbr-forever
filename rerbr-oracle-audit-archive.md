# RSF RBR — Historical Cross-Oracle Parity Audit Archive (`rerbr`)

Historical archive of the one-time read-only **Held-Out Cross-Oracle Parity Audit** (`audit/heldout-rerbr`, merged `29162c1`, 2026-12-05). `out/ref/rerbr/` and its local cross-oracle workspace files were subsequently removed from disk; this file preserves the audit record and itemized closed findings independently of [audit-archive.md](audit-archive.md).

---

## Audit Summary (`audit/heldout-rerbr`, merged `29162c1`, 2026-12-05)

- **Scope:** All 7 workspace crates (`rbr-formats`, `rbr-inspect`, `rbr-physics`, `rbr-audio`, `rbr-gameplay`, `rbr-render`, `rbr-viewer`) audited against the temporary read-only cross-oracle reference, with every finding independently verified against shipped retail binaries (`RichardBurnsRally_SSE.exe`, `HedgeHog3D.dll`, `Plugins/NGP.dll` rev 779, `fmod.dll`, `NgpFmodDaemon.exe`) and `out/rbr_game/` assets (`DirectorsCut.dll` untouched; zero code copied verbatim).
- **Investigators:** 5 parallel read-only `/swarm` investigators (`rerbr-formats`, `rerbr-physics`, `rerbr-audio`, `rerbr-gameplay`, `rerbr-render-ui`).
- **Resolution:** **95/95** verified Cat. 1 findings closed (`75` Round 1 across `fbe823a`, `cf32f34`, `5778ecb`, `0d80874`, `4992910`, `0ad044e` + `20` Round 2 across `d8ab71f`, `3f71f45`, `e87828e` + union-tail Miri polish `4c057ba`). Converged cleanly on Round 3 when all **5/5** investigators returned `CLEAN (0 new issues)`.
- **Verification Gate at Merge (`29162c1`):** `cargo test --workspace --release` (`566/566` unfiltered across `31` test suites, `0` failures), `cargo clippy --workspace --all-targets -- -D warnings` (`0` warnings), `cargo build --release -p rbr-viewer`, `python3 -B analysis/tools/build_map.py` (`486` curated symbols, `0` unresolved).

---

## Itemized Summary of Closed Cat. 1 Findings

- **Formats & Render/Viewer (`RF-*`, `RR-*`, `RF2-*`, `RR2-*`):**
  - FSB5 chunk-14 quad channel override (`fmod.dll!0x1800167ab..0x1800167b6`, 28 samples in `Impreza_GC8_555.bank`).
  - `.lbs` Water `(1, 8)` D3D9 FVF normal/color/specular + `ObjectBlocks` sway + `GeomBlocks` `uv_spec` & raw linear `(u32 w, u32 h) + L8` `shadow_*.dat` across all 56 shipped files.
  - `pf*.rbr` `CFileEncryptor` + `E69Profile` (`0x007d12c8`, `0x00490c40`).
  - `.sgc` `T * R1 * R2 * S * R2^T` node transform parity.
  - `.fnc` 15-style retail fence table (`0x007d81a0`).
  - `CarShaderSettings` ranges & `[Chrome]` material handling.
  - `i20_WRC_20` swapped-corner wheel hubs & `ground_offset_y`.
  - `StageWear` CLI/menu plumbing.
  - Linux `ff_effect` 48-byte / offset-16 ABI + zeroed union tail (`4c057ba`) and macOS `FFERR_EFFECTPLAYING` (`0x80040208`) retry.
- **Physics (`RP-*`, `RP2-*`):**
  - Newton-Euler `-F_long * eff_r - 0.7 * alpha_w` tyre/axle pitch reaction (`0x0053e837`).
  - NGP starter past-stall fade (`0.75..1.0 * idle_omega`).
  - Per-layer surface bump summation.
  - Active center-diff `>=` handbrake release.
  - Tyre wear, heat, soil, and VCU parity verified against `Plugins/NGP.dll` rev 779.
- **Audio (`RA-*`, `RA2-*`):**
  - FMOD `Event Cone Angle` 180° orientation (`NGP.dll!0x100b435b..0x100b43f5`, `0°` behind exhaust / `180°` ahead of nose).
  - Head-relative siren (`5..20 m`, `0x004d5bf0`) & helicopter camera (`0x004d591a`).
  - Full uncropped `MUIT` playlists.
  - Stock `.eng`/`turbo.wav`/`trans.wav` `[AMP::SOUNDS]`, turbo 3:1 interior gain, and NA replay gating.
  - Exterior + interior wall-reflection RPM ramp + detached-door leak.
  - Additive 200 Hz LP low-shelf & `[IMPACT::RANGED]` `01..20` range; wiper interior-only gating & rain interior/exterior gain ratio.
- **Gameplay (`RG-*`, `RG2-*`):**
  - `DISTANCE_CALL (13)` exit-relative pacenotes & 33-byte skip LUT (`0x00476bf0`, `0x00476bc4`).
  - Separate retail player (`[10, 15, 30, 600]` at `0x5d0849`) vs. AI (`[10, 60, 180, 600]` at `0x5c95e2`) false-start tables.
  - Uniform `1.30` Rookie AI par multiplier across all stages including `Map20` (raw `.data` bytes at `0x007d60d0`: `14 1e ff 1e` = `(20, +30), (-1, +30)`, catching an oracle transcription bug on `Map20`).
  - `StopControl` Finish-pose replay capture & sector-jump guard.

---

## Follow-Up Candidates Recorded During Audit (Subsequently Implemented in Phase 6)

- BTB `colBox` comma-decimal edge-case quirks.
- `Plugins/RBRHUD/` working cockpit gauges, `car_fixes/`, and overlays.
- Dynamic tearing `.fnc` cloth physics.
- Wheel gyroscopic precession (`~10 N·m`).
- Menu `.rbrrpl` `StageWear::Normal` default.
