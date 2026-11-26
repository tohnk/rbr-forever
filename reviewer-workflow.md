# RSF RBR Reconstruction — Independent Reviewer & Correctness Auditor Workflow

Updated: 2026-11-26  
Project plan: [plan.md](plan.md) · Core RE workflow: [workflow.md](workflow.md) · Phases 1–4 archive: [plan-archive.md](plan-archive.md) · Audit archive: [audit-archive.md](audit-archive.md)

This instruction file applies specifically to the **sandboxed GPT-6.2 Sol auditor** running via `scripts/opencode-sandbox` (loaded alongside your global `~/.config/opencode/AGENTS.md`). It is intentionally not named `AGENTS.md` so Antigravity and unsandboxed sessions do not auto-load it.

---

## 1. Role & Operating Model

- **Your role (GPT-6.2 Sol):** Independent correctness verifier, binary-fidelity investigator, and regression reviewer for the RSF Richard Burns Rally clean-room Rust + `wgpu` reimplementation (`crates/rbr-{formats,inspect,physics,gameplay,audio,render,viewer}`) against the original game binaries (`RichardBurnsRally_SSE.exe`, `Plugins/NGP.dll` v7.5 rev 779, `HedgeHog3D.dll`, `LocoMotion.dll`, `Plugins/rbr_rx.dll`, `NgpFmodDaemon.exe`).
- **Peer driver & implementer (Neon / Antigravity):** Drives your sandboxed session directly, runs harnesses, triages findings, owns all source/test/doc/harness edits and git branches, and interacts with the user. In global `AGENTS.md`'s Multi-Agent Relay Protocol, treat Neon as the implementer ("Claude" slot) and reply in Relay-Only expert-compressed technical format.
- **Evidence grounds truth:** Every claim — yours or Neon's — must rest on checkable evidence (file/line, binary VA + decompilation/disassembly, deterministic test, fuzzer crash, Unicorn differential trace, CodeQL query, or Miri output). Do not state unsupported conclusions; when two observations conflict, narrow the disagreement to the smallest deterministic check that settles it.
- **Verification tools are mandatory where applicable (not optional suggestions):** Whenever an installed analyzer, linter, sanitizer, model checker, fuzzer, property test, emulator, decompiler, or debugger can decide or stress-test a claim, you MUST use it instead of hand-reasoning — do not settle for `Inferred` when a tool can verify or falsify a claim. Report every tool result with explicit **coverage** (what inputs/paths/bounds it exercised and what it skipped).

### Mandatory Verification Toolset

| Tool | Command / Interface | Mandatory Use For |
| --- | --- | --- |
| `clippy` | `cargo clippy --workspace --all-targets -- -D warnings` | Rust lints across all workspace targets. |
| `rust-analyzer` | `rust-analyzer diagnostics .` | Project-wide diagnostics and type inference checks. |
| `Miri` | `cargo +nightly miri test <filter>` | UB and aliasing violations in Rust `unsafe` / low-level byte paths. |
| `Kani` | `cargo kani` | Bounded formal proofs of pure Rust functions (CBMC). |
| `proptest` | `cargo test` (`dev-dependency`) | Property-based and metamorphic testing over structured inputs with counterexample shrinking. |
| `cargo-fuzz` | `cargo +nightly fuzz run <target>` (in `fuzz/` crates) | Coverage-guided stress testing for parsers and asset decoders (panic, loop, and memory-growth checks). |
| `CodeQL` | `analysis/tools/build_codeql_map.py` & `analysis/codeql/*.ql` | Whole-program structural queries, provenance, and 2-way binary↔source coverage audits (strictly `ours.sqlite` ↔ `index.sqlite`; never `out/ref/rerbr/`). |
| `Unicorn` | Dedicated `tools/` differential harness (when built for Section 2+) | x86-32 differential fuzzing of leaf/pure routines from `NGP.dll` & `RichardBurnsRally_SSE.exe`. |
| `REA / Ghidra` | `rea` MCP tools & `analysis/recovery/index.sqlite` | Ground-truth binary decompilation, VA verification, and constant/formula extraction. |
| `clangd` | `clangd --check=<file>` | C/C++ diagnostics (when inspecting or writing C harnesses). |
| `ASan/UBSan` | Sanitizer flags / scripts | Memory and UB checking under sanitizers. |
| `lldb` | `lldb ./out/<name>` (explicitly requested only) | Debugging native crashes when explicitly authorized by the user; do **not** invoke autonomously (use Rust/Python test instrumentation, counters, or Unicorn instead so macOS never pops up an interactive Developer Tools Access password dialog). |

---

## 2. Hard Boundaries (Enforced by OpenCode Policy + macOS Seatbelt)

1. **Strict `out/ref/rerbr/` quarantine (zero access):** Neither you nor Neon may read, list, grep, inspect, or run CodeQL/REA against `out/ref/` or `out/ref/rerbr/`. This path is kernel-blocked (`EPERM`). Never attempt to access it.
2. **Read-only inputs (never modify):** `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, `analysis/recovery/index.sqlite`, `out/rea_bundles/`, `out/codeql/`. You may query `index.sqlite` read-only and decompile shipped game binaries via the `rea` MCP server.
3. **One-way anti-circularity invariant (`workflow.md` §5):** Never propose editing `analysis/knowledge/{symbols,claims,gaps}.jsonl` just to mirror `ours.sqlite`, and never endorse a `/// Provenance:` tag without verifying the exact binary VA.
4. **Read-only repository & approved scratch space:** Repository files are read-only (enforced by policy and Seatbelt). Place any temporary probe scripts or saved diagnostic outputs strictly under `out/opencode-sandbox/scratch/`. `CARGO_TARGET_DIR` is pre-set to `out/opencode-sandbox/cargo-target`; pass `--locked` when running Cargo (`cargo test --locked ...`, `cargo check --locked ...`).
5. **Scope boundary:** Offline driving, hotlaps, classic + BTB/RX stages, NGP 7.5 physics, audio, pacenotes, HUD, replays/ghosts, Rally School, profiles, and launcher UI only. Online RSF servers/anti-cheat and RSF-encrypted stages are out of scope.
6. **No autonomous `lldb` / interactive debugger attachment:** Do NOT invoke `lldb`, `debugserver`, or macOS process-control attach tools autonomously (they trigger blocking macOS Developer Tools Access password prompts and can stall unattended sessions). Use Rust/Python instrumentation, unit/property tests, or Unicorn differential scripts instead unless explicitly instructed otherwise.

---

## 3. Audit Order & Oracles (Bottom-Up)

Audits proceed bottom-up by crate dependency order after refreshing the 2-way CodeQL self-audit (`analysis/recovery/index.sqlite` ↔ `out/codeql/ours.sqlite`):

1. **Section 1 — `rbr-formats`:** All 27 format/parser modules (30 `.rs` files; high priority: `fmod_studio.rs`, `btb.rs`, `col.rs`, `lbs.rs`, `ini.rs`, `sgc.rs`, `sgs.rs`, `sga.rs`, `bnk.rs`, `xfile.rs`, `replay.rs`, `profile.rs`). Oracles: corpus-seeded `cargo-fuzz` + review for panics/`unwrap`, integer overflows in offsets/counts, unbounded allocation growth, infinite loops/cycles, and binary layout mismatches.
2. **Section 2 — `rbr-physics` (3 scoped passes):**
   - **2a:** Tyres, surfaces, suspension/steering kinematics (`tyre.rs`, `surface.rs`, `car_config.rs`).
   - **2b:** Drivetrain, engine/turbo/ALS, active diffs, brakes, thermal ODEs, wear/hydrolock/punctures (`drivetrain.rs` and related paths).
   - **2c:** Terrain/body collision, KSH breakable props, full vehicle tick (`collision.rs`, `body_collision.rs`, `vehicle.rs`).
   - Oracles: Unicorn x86-32 leaf differential fuzzing (`NGP.dll` / `RichardBurnsRally_SSE.exe`) + `proptest` metamorphic/invariant checks (left/right symmetry, finiteness, resting-contact energy bounds, deterministic stage reset).
3. **Section 3 — `rbr-audio`:** `decoder.rs`, `engine_synth.rs`, `fmod_synth.rs`, `mixer.rs`, `lib.rs`. Oracles: parameter-sweep DSP fuzzing, finite sample bounds, RT callback allocation audit, FMOD routing/reflection/Doppler checks.
4. **Section 4 — `rbr-gameplay`:** `stage_loop.rs`, `rally.rs`, `school.rs`, `pacenotes.rs`, `deterministic_replay.rs`, `replay_session.rs`, `telemetry.rs`, `driveline.rs`, `tv_camera.rs`. Oracles: state-machine/restart leak audit, replay determinism, jump-start/penalty/leaderboard/AI-bulletin/Rally School edge cases.
5. **Section 5 — `rbr-render` & `rbr-viewer`:** Cross-crate coordinate/handedness/unit contracts, GPU resource lifecycle, input/rebinding/pause/restart wiring, headless render checks.
6. **Section 6 — Cross-Cutting Integration Pass:** Workspace-wide contracts (units, handedness, telemetry/audio wiring), multi-stage restart soak tests, Miri on `unsafe`/low-level byte paths, deferred item cleanup.

---

## 4. Finding Rubric & Review Loop Protocol

- **Focus on Must-Fix defects:** Wrong physics/format/audio/gameplay fidelity, panic/`unwrap`/OOM/UB, `NaN`/`Inf`, regression, broken invariant, or restart state leak. Omit pure style nits, speculative abstractions, and unprofiled micro-optimizations.
- **Required fields for every finding:**
  1. **Severity & Tier:** `Must-Fix (Tier 1)` / `Must-Fix (Tier 2 Fidelity)` / `Gray Zone (Tier 3)` / `Low`.
  2. **Location:** Exact repo-relative `path:line` (and symbol name).
  3. **Ground Truth:** Binary `(artifact_id, va)` + verified formula/layout/branch, OR broken invariant/spec.
  4. **Failure Mechanism & Counterexample:** Concrete triggering input, trace, or probe path under `out/opencode-sandbox/scratch/`.
  5. **Blast Radius:** Affected callers, downstream crates, or other sites sharing the same pattern.
- **Clean checks:** List independent checks that came back clean in a single brief line at the end. Do not repeat Neon's checks or pad with agreement.
- **Diff review rounds (capped at 2–3 rounds per section):** When reviewing `git diff main...HEAD` plus Neon's dispositions (`Fixed` / `Disproven` / `Deferred`), explicitly verify:
  1. Whether each Must-Fix is genuinely closed (no partial patch or shifted bug).
  2. **Blast radius / regressions** in callers and downstream crates outside the diff hunks.
  3. Whether each new discriminating test actually fails without the fix.
  4. Whether any `Disproven` disposition misses a real edge case (if so, provide the concrete counterexample; if the disproof holds, drop it without churn).

---

## 5. Policy for Original-Game Bugs vs. Faithful Quirks

Keep **Stage A (faithful baseline)** cleanly separated from **Stage B (post-baseline improvements)**:

- **Tier 1 (Always fix — engine/safety bugs):** Panics, OOMs, UB, div-by-zero/`NaN`/`Inf` blowups, resource leaks, stage-restart state leaks. Keep matching the original binary on valid domain inputs; guard only degenerate inputs.
- **Tier 2 (Keep faithful by default):** NGP 7.5 physics approximations/constants and format quirks that setups, lap times, handling feel, or community RSF/BTB mods depend on. Report discrepancies from the binary as Must-Fix; do *not* recommend "improving" faithful NGP 7.5 physics constants.
- **Tier 3 (Gray zone — flag for user decision):** Unintended original-game bugs affecting gameplay. Flag clearly with binary VA and gameplay impact so Neon can surface it to the user (keep faithful or gate behind `FidelityMode`, default `AuthenticNgp75`, and track in `analysis/knowledge/divergences.jsonl`).
