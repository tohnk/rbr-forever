# RSF RBR Reconstruction — Two-Stage Parity Verification Roadmap

Updated: 2026-12-08  
Active plan: [plan.md](plan.md) · Engineering & RE Workflow: [workflow.md](workflow.md) · Swarm Workflow: [swarm-workflow.md](swarm-workflow.md) · Deferred-to-Audit Queue: [deferred-to-audit.md](deferred-to-audit.md) · Stage B Backlog: [stage-b-backlog.md](stage-b-backlog.md) · Audit Archive: [audit-archive.md](audit-archive.md)

---

## Purpose & Boundaries

Replace educated estimates of *"how much of offline RSF RBR is ported and how close is it in look and behavior?"* with a **bottom-up deterministic measurement and closure plan** — running **Stage 1 (Bottom-Up)** end-to-end (**1A** schema & inventory tooling → **1B** Rust → Ghidra accounting & parity audit of our existing codebase → **1C** Ghidra → Rust residual frontier inventory & semantic recovery → **1D** close prioritized missing gaps). Once Stage 1B finishes auditing our Rust codebase against Ghidra, we move directly into **Stage 1C (bottom-up Ghidra inventory and semantic recovery)** rather than top-down testing. **Stage 2 (Top-Down Side-by-Side Live Windows RSF RBR Oracle & Physical Playtesting)** is explicitly **deferred until requested by the user**.

- **Strictly faithful offline RSF RBR scope:** Applies to `main` (offline RBR 1.02 SSE + NGP 7.5 rev 779 + RSF/BTB content and shipped offline RSF plugins, direct-LDR hardware MSAA `1×`/`4×`). Modern visual remaster features (HDR, modern bloom, volumetric clouds, SSR, GI, TAA) remain out of scope for `main` and deferred to a future `enhanced` branch.
- **Anti-circularity & non-destructive invariant:** All binary triage verdicts flow strictly one-way from shipped binaries and assets (`out/rbr_game/`, `out/rbr_binaries/`). Never delete raw rows in `analysis/recovery/index.sqlite`, and never discard code heuristically without recording an auditable semantic disposition.
- **Holdout quarantine:** `out/ref/` (`out/ref/rerbr/` and archived cross-oracle notes) remains strictly quarantined unless explicitly unlocked by the user.

---

## 1. Why Raw Binary Byte % Alone Isn't Enough (Verified Baseline — 2026-12-07)

Read-only snapshot of `analysis/recovery/index.sqlite` across the 6 Ghidra-indexed binaries (`rbr_sse_non4gb`, `ngp_dll`, `hedgehog3d_dll`, `rbr_rx_dll`, `locomotion_dll`, `ngpfmod_daemon_x64`; `39,656` RAM functions, `5,357 KB` total):

- `analysis/tools/graph_triage.py` already excludes **`54.6%` (`2,923 KB`)** into non-game buckets (`third_party_lib` `1,827.8 KB`, `unclassified_app` `430.3 KB`, `plugin_infra_or_patcher` `190.5 KB`, `compiler_eh_thunk` `169.1 KB`, `trivial_or_signal_glue` `85.4 KB`, `ui_menu_widget` `79.8 KB`, `cross_binary_duplicate` `66.5 KB`, `platform_hal` `57.6 KB`, `replaced_by_ngp` `8.9 KB`, `out_of_scope` `7.4 KB`), leaving **`2,433.8 KB` (`45.4%`, `10,474` functions)** in `in_scope_game`.
- Curated L3/L4 coverage stands at **`602.2 / 2,433.8 KB` (`24.74%`, `693` functions; `795` curated symbols total, `0` unresolved)**. That is a **strict lower bound**, not the true consequential coverage percentage, for four concrete reasons:
  1. **Unseparated plumbing still inside `in_scope_game`:** Of the remaining `1,831.6 KB` (`9,781` uncovered functions), **`1,444.2 KB` (`78.8%`)** sits in `in_scope_game` solely by call-graph reachability (`callee_of_in_scope` `851.5 KB` + `caller_of_in_scope` `592.7 KB`). Mixed inside are `314.1 KB` of `<= 128 B` wrappers (`5,688` fns), `273.2 KB` of direct `MSVCP*` C++ STL callers (`756` fns), `129.3 KB` of `::ctor_dtor` routines (`898` fns), `99.7 KB` of direct Win32/D3D/DSound/DInput/WinMM callers (`248` fns), plus indirect D3D8/DirectSound/DirectInput COM vtable plumbing that static DLL-import filters cannot see.
  2. **Ported-but-unlogged behavior:** Features implemented cleanly in Rust without adding every supporting retail function to `analysis/knowledge/symbols.jsonl` stay at `L0` in `index.sqlite`.
  3. **Unindexed RSF plugins:** Shipped offline plugins (`RBRHUD.dll`, `RBRControls.dll`, `PaceNote.dll`, `RBRCountdown.dll`, `DirectorsCut.dll`, `openRBRTriples.dll`, `openRBRVR.dll`, `GaugerPlugin.dll`) have `0` rows in `function_triage`.
  4. **Bytes ≠ consequence and static ≠ behavioral:** A `150 B` physics equation or lighting constant matters far more than a `4 KB` one-time parser, and per-function mapping does not by itself prove end-to-end composed look/feel equivalence.

| Subsystem (`v_subsystem_coverage`) | Core Total | L3/L4 Covered | Uncovered | L3/L4 % |
| --- | ---: | ---: | ---: | ---: |
| `race_loop_ui` | `471.2 KB` | `77.1 KB` | `394.1 KB` | `16.4%` |
| `(unassigned)` *(mainly `ngp_dll` `229.5 KB` + `rbr_sse` `177.9 KB`)* | `407.4 KB` | `0.0 KB` | `407.4 KB` | `0.0%` |
| `physics_ngp` | `555.5 KB` | `215.5 KB` | `340.0 KB` | `38.8%` |
| `rendering` | `398.4 KB` | `122.4 KB` | `276.0 KB` | `30.7%` |
| `btb_rx_stages` | `123.8 KB` | `26.3 KB` | `97.5 KB` | `21.2%` |
| `audio_fmod` | `121.9 KB` | `41.7 KB` | `80.2 KB` | `34.2%` |
| `animation_locomotion` | `103.8 KB` | `28.7 KB` | `75.1 KB` | `27.6%` |
| `input_ffb_plugins` | `100.6 KB` | `40.9 KB` | `59.7 KB` | `40.7%` |
| `assets_vfs` | `80.5 KB` | `28.4 KB` | `52.1 KB` | `35.3%` |
| `collision_stage` | `70.8 KB` | `21.3 KB` | `49.5 KB` | `30.0%` |

*(Plus `unclassified_app`: `3,837` functions / `430.3 KB` outside `in_scope_game` to be audited for false exclusions.)*

---

## 2. Stage 1 (Do First) — Bottom-Up Verification, Semantic Triage & Consequential-Gap Closure

Stage 1 intentionally verifies **Ours → Binary (Stage 1B) BEFORE Binary → Ours (Stage 1C)**:

- **Why this order:** Across `crates/*/src/`, our code already cites hundreds of retail binary VAs (`rbr-physics` `467`, `rbr-formats` `378`, `rbr-render` `309`, `rbr-gameplay` `164`, `rbr-audio` `101`, `rbr-viewer` `70`) with far fewer `impl_refs` logged in `symbols.jsonl` (`795` symbols total; `rbr-gameplay` `56`, `rbr-audio` `54`, `rbr-viewer` `77`). Walking our well-structured `98` Rust source files first drains `ported_unlogged` in modular order and shakes out unanchored heuristics/bugs in our own code, so when Stage 1C flips to Ghidra → Rust, everything left unmapped in Ghidra is almost purely either `plumbing_irrelevant` or genuinely `missing_consequential` — eliminating repeated cross-repo searches across `210k` LOC.
- **Two mandatory guardrails:**
  1. **Separate native/Stage-B Rust from retail-behavior Rust up front:** Tag `wgpu` buffer/pipeline glue, `AssetCache`, OS folder picker, Stage B QoL (Practice/Rewind, HUD customization, telemetry graphs), and clean-room `DirectorsCut` explicitly as `native_rust` / `stage_b` so Ghidra matching focuses strictly on retail-behavior code.
  2. **Preserve anti-circularity & partial-match honesty:** Never promote a comment VA to `L4` without checking the actual Ghidra decompilation; if a Rust function implements only part of a Ghidra routine (e.g. 2 of 4 branches), mark the binary function `L2` and record the missing branches as `missing_consequential` so Stage 1C does not treat them as closed.

### 2.1 Semantic Disposition Taxonomy

Every uncovered substantive cluster/function in the 6 Ghidra-indexed binaries (starting with the `4,093` uncovered `>128 B` `in_scope_game` functions = `1,517.5 KB`, plus `unclassified_app` `430.3 KB`) receives one explicit, evidence-backed disposition — never inferred solely from heuristics or uninspected names:

| Verdict | Meaning | Counts in Consequential Denominator? |
| --- | --- | --- |
| `ported_verified` | Decompiled/verified and mapped to Rust (`symbols.jsonl` L3/L4 + `impl_refs`). | Yes (numerator + denominator) |
| `ported_unlogged` | Retail behavior is already faithfully implemented in Rust; verify against Ghidra and promote into `symbols.jsonl` (`L4`, or `L2` if partial) during Stage 1B. | Yes (numerator + denominator) |
| `plumbing_irrelevant` | Win32/D3D8/DirectSound/DirectInput COM & HAL glue, C++ STL/iostream/allocator/logging boilerplate, or legacy 4:3 bitmap menu widget plumbing superseded by our native Rust architecture. | No (explicitly excluded with rationale + VA pointer) |
| `missing_consequential` | Genuine unported offline RSF RBR behavior, visual/audio effect, game-mode rule, or UI capability. | Yes (denominator only → feeds Stage 1D closure queue) |
| `out_of_scope` | RSF online servers, anti-cheat, RSF-encrypted stages, CD/DRM checks, Win32 installer/launcher updater. | No (out of project scope) |

### 2.2 Non-Circular Consequential Static Coverage Metric

$$\text{Consequential Coverage} = \frac{\text{ported\_verified} + \text{ported\_unlogged}}{\text{ported\_verified} + \text{ported\_unlogged} + \text{missing\_consequential}}$$

- **Mandatory honesty rule:** Always report **`undecided`** bytes and function counts right alongside `Consequential Coverage` until `undecided = 0`. Never hide uninspected code inside `plumbing_irrelevant`.
- **Two grain views:** Report both **byte-weighted** and **cluster/feature-weighted** totals (so a `4 KB` file parser cannot drown out a `150 B` physics equation).

### 2.3 Execution Sequence

1. **Step 1A — Disposition Ledger, `build_map.py` View & Rust Inventory Tooling *(Done)*:**
   - Added `analysis/knowledge/triage_dispositions.jsonl` (`scope: function|rtti_class|island`, strict validation against stale L3/L4 entries, conflicting cluster verdicts, and non-active buckets) + `triage_dispositions` table and `v_function_effective_verdict` / `v_consequential_coverage` / `v_consequential_coverage_by_subsystem` views (including `[min_consequential_pct_kb..consequential_pct_kb]` bounds) in `analysis/recovery/schema.sql`, `analysis/tools/build_map.py`, `analysis/knowledge/ontology.jsonl`, and `analysis/tools/map_query.py` (`frontier --kind consequential`, `show`, `fts --type disposition`).
   - Added `analysis/knowledge/rust_module_classifications.jsonl` (`98/98` production source files classified 1:1: `82` `retail_behavior`/`mixed` across Slices `1B-1..1B-4`, `16` `native_rust`/`stage_b`) and `analysis/tools/rust_inventory.py` (`check`, `summary`, `slice`, `unlogged`, `stale-refs`).
   - **Live Stage 1A + 1B (Complete — `81/81` verified) baseline:** `in_scope_game + unclassified_app = 2,868.8 KB` (`1,021` curated symbols, `72` curated `triage_dispositions` [`45` `missing_consequential`, `27` `plumbing_irrelevant`], `0` unresolved `claim_support` links; `verified = 590.9 KB`, `unlogged = 0.0 KB`, `missing = 25.7 KB`, `plumbing = 8.3 KB`, `oos = 0.0 KB`, `undecided = 2,243.9 KB` [`>128 B`: `4,813` fns / `1,774.7 KB`], `decided = 21.8%`, `conseq_bounds = [20.7%..95.8%]`). `rust_inventory.py` classifies `98/98` production source files (`81/81` `retail_behavior`/`mixed` files verified across `1B-1` [`17/17`] + `1B-2` [`38/38`] + `1B-3` [`22/22`, with `mirror.rs` reclassified to `stage_b`] + `1B-4` [`4/4`]; `0` zero-anchor retail files across all slices; **`0` stale `impl_refs` workspace-wide across all `1,021` curated symbols**).
2. **Step 1B — Rust → Ghidra ("Ours → Binary") Verification & Bug-Fix Sweep *(Done — `81/81` verified across all 4 slices)*:**
   - Systematically walked every `retail_behavior`/`mixed` module across all 6 runtime crates in scoped slice branches (per [GEMINI.md](GEMINI.md)), verifying equations, constants, clamps, state transitions, and asset loaders directly against Ghidra decompilation:
     - **Slice 1B-1 *(Done — `audit/stage1b-1-audio-gameplay`)*:** `rbr-audio` + `rbr-gameplay` (`17/17` files verified; `2` High + `12` Medium + `7` Low parity fixes with discriminating tests; `+76` curated symbols, `14` updated, `6` `triage_dispositions`, `0` stale refs in `rbr-audio`/`rbr-gameplay`, `0` unlogged `L0` in-scope citations).
     - **Slice 1B-2 *(Done — `audit/stage1b-2-formats-physics`)*:** `rbr-formats` + `rbr-physics` (`38/38` files verified; `0` High + `4` Medium + `20` Low parity fixes with discriminating tests + `build_map.py` curated-downgrade preservation fix; `+83` curated symbols, `85` updated [`62` honest `L3`/`L4 → L1`/`L2` downgrades], `+22` `triage_dispositions` [`28` total], `0` zero-anchor retail files, `0` stale refs in `rbr-formats`/`rbr-physics`, `0` unexplained `L0` in-scope citations).
     - **Slice 1B-3 *(Done — `audit/stage1b-3-render`)*:** `rbr-render` (`22/22` retail/mixed files verified, plus `mirror.rs` reclassified to `stage_b` after proving `hedgehog3d_dll:0x1006a2b0` is 6-face env-cubemap priming; `3` High + `14` Medium + `15` Low = `32` parity fixes with discriminating tests + `rust_inventory.py` `RBRCountdown.dll` VA-alias support; `+56` curated symbols, `42` updated [`20` honest `L3`/`L4 → L1`/`L2` downgrades, `3` promotions], `+27` `triage_dispositions` [`+23` `missing_consequential`, `+4` `plumbing_irrelevant`, `55` total], `0` zero-anchor retail files, `0` stale refs in `rbr-render`, `0` unexplained `L0` in-scope citations).
     - **Slice 1B-4 *(Done — `audit/stage1b-4-viewer`)*:** `rbr-viewer` (`4/4` retail/mixed files verified: `ffb.rs`, `input.rs`, `menu.rs`, `main.rs`; `2` High + `6` Medium + `3` Low = `11` parity fixes with discriminating tests + canonical `//! Provenance:` headers & misattributed VA comment cleanups; `+11` curated symbols, `52` updated [`11` phantom/misattributed/unported `L3`/`L4 → L1`/`L2` downgrades, `13` precision `L4 → L3` behavioral downgrades, `3/3` remaining stale `impl_refs` resolved], `+17` `triage_dispositions` [`+9` `missing_consequential`, `+8` `plumbing_irrelevant`, `72` total]; `0` zero-anchor retail files, **`0` stale `impl_refs` workspace-wide**, **`81/81` Stage 1B complete**).
   - For each slice: fixed all in-scope parity bugs with discriminating tests, added canonical `//!`/`/// Provenance:` tags, promoted verified binary routines to `symbols.jsonl` (`L4`, or `L2` + `missing_consequential` for partial branches), and passed the full merge gate.
3. **Step 1C — Ghidra → Rust ("Binary → Ours") Residual Frontier Semantic Mapping & Triage *(Next — Pre-1C Tooling Done; Wave 0 next via `/swarm` 4 read-only `inherit` investigators, then Waves 1..N via `/swarm` 5 investigators)*:**
   - Once Stage 1B has mapped and verified all our existing Rust code into `analysis/recovery/index.sqlite`, flip direction and map ONLY what remains uncovered in `index.sqlite` (`in_scope_game` + `unclassified_app`) using a **wave-based vertical-slice Explain + Classify compounding loop** (adapted from NBA 2K14's Phase B methodology, omitting its GPT-era formal `triage_gates.py` ceremony while keeping its anti-shortcut discipline):
     - **Why Explain + Classify compounds non-linearly:** Reverse-engineering effort is strongly super-linear with surrounding context. Explaining one accessible dispatcher, manager, vtable hierarchy, or shared struct immediately names dozens of callers, callees, and field offsets; structurally classifying its RTTI class methods, `binary_hooks` clusters, and `call_islands` then clears coherent batches in one pass, making every subsequent wave cheaper.
     - **Unit of work = bounded vertical slice (~10–50 KB), not an entire coarse subsystem:** Coarse subsystems (`51.1–410.5 KB` undecided each across assigned subsystems, plus `401.5 KB` `(unassigned)` and `311.3 KB` `(unclassified_app)`) rarely explain cleanly end-to-end in a single shot. Target discrete mechanisms, dispatchers, RTTI hierarchies, `binary_hooks` clusters, or disconnected island families (starting with 1-hop `v_l34_frontier` and string-rich clusters).
     - **Explain (easiest high-leverage first, never brute-force blockers):** Trace each assigned vertical slice end-to-end while context makes it cheap. **When an Explain slice hits a hard/opaque blocker** (undocumented struct, tangled indirect dispatch, or missing cross-subsystem context), **stop immediately instead of brute-forcing it at maximum missing context**: record what is already proven (`L2` partial coverage in `symbols.jsonl` + exact blocking VA/question in `gaps.jsonl`), pivot to a backup easy slice in the same lane if budget remains, and revisit the blocker on a later wave once neighboring dispatchers, structs, and RTTI families are named.
     - **Classify (always-on per wave — never gate on 100% end-to-end completion, no tiny `<128 B` shape scripts):** Batch uncovered functions using structural handles already in SQLite (`rtti_classes`, `vtable_slots`, `class_ctors`, `call_islands`, `binary_hooks`, `func_imports`) into `triage_dispositions.jsonl` (`plumbing_irrelevant`, `missing_consequential`, or `out_of_scope`) as soon as their owning class, dispatcher, or sub-cluster is proven — **even when the parent Explain slice only reached `L2` partial coverage** (using `exclude_vas` on cluster rules in `build_map.py` to leave specific blocked methods `undecided` while keeping `triage_dispositions` strictly final verdicts).
     - **Anti-shortcut safety rule (retained without heavy Triage scripts):** *"Looking like platform, DirectX, or UI code is not evidence by itself"* — before marking any cluster `plumbing_irrelevant`, verify representative functions do not mutate physics/rendering/gameplay/settings state (e.g., FPU state, fog/lighting defaults, or settings/audio/camera/render hooks). In particular, **never blindly apply `scope: "rtti_class"` across `ctor_dtor` or `private_helper` rows of container, exception, or D3D-wrapper classes**: `graph_triage.py` stamps inlined constructors (`ctor_dtor`, `207.3 KB`) and 1-hop `private_helper`s (`94.7 KB`) onto `rtti_class` (e.g. `CLB_IBVector<G>` captures `1.5–2.2 KB` `.lbs` stage/shader loaders, and `rbr_rx_dll`'s `MyDirect3DDevice9` `in_scope_game` rows include its `rx_track_render` / `OnPresent` hooks).
   - **Pre-Stage-1C tooling *(Done — `tooling/pre-stage1c-extensions`, `596978c`, `18/18` unit tests)*:** Across all 6 binaries combined, `~75%` of the undecided frontier (`2,243.9 KB`, `4,813` `>128 B` fns) has **no** `rtti_class` and sits inside each binary's single giant connected component (`call_islands`, `>=200` fns) — not just `ngp_dll` (`0` RTTI), but also `rbr_sse_non4gb` (`81.5%` non-RTTI), `hedgehog3d_dll`, `rbr_rx_dll`, and `locomotion_dll`. Implemented and tested in `analysis/tools/build_map.py` (`v0.4.0`), `analysis/recovery/schema.sql`, and `analysis/tools/map_query.py`:
     1. **`scope: "function_group"`** (Pass-2 explicit non-empty `vas` list with required `cluster_ref`, strict per-VA uniqueness across `function` + `function_group`, active-bucket & stale-L3/L4 rejection, overriding Pass-1 dynamic clusters) as the primary cross-binary batching mechanism (skipping `hook_module`, which would touch `<10%` of `ngp_dll` and `0%` of `rbr_sse_non4gb`);
     2. **`exclude_vas`** on Pass-1 cluster rules (`rtti_class`, `island`) — validated against eligible non-L3/L4 members of the filtered cluster with order-independent conflict rejection against other Pass-1 clusters — so blocked methods remain `undecided` without weakening `triage_dispositions`'s final-verdict invariant;
     3. **Optional `roles` filter** (`["vtable"|"ctor_dtor"|"private_helper"]`, where `"vtable"` matches `rtti_role LIKE 'vfn_%'`) on `scope: "rtti_class"` so vtable boilerplate can be classified without sweeping in heuristic `ctor_dtor` / `private_helper` callers;
     4. **Disposed-aware frontier views & Wave 0 CLI (`schema.sql`, `map_query.py`):** filtered already-disposed `triage_dispositions` rows out of all 5 frontier views (`v_l34_frontier` `679 → 666`, `v_unmapped_ngp_targets(core)` `351 → 334`, `v_ngp_core_uncovered`, `v_gray_zone_audit`, `v_uncovered_rtti_classes`), exposed `rtti_role` on `v_function_effective_verdict`, enriched `map_query.py outline` (inline `disp=<verdict>`) and `class --methods` (`ctor`/`vfn`/`priv` coverage, verdict, size, bucket, `rtti_role`), and added `map_query.py frontier --kind rtti-partial` & `--kind islands`.
   - **Wave Execution Cadence:**
     - **Wave 0 — Already-Unlocked Structural Pre-Classify *(right after Stage 1B finishes, before Wave 1 Explain)*:** Because Stage 1B already anchors our entire `210k`-LOC Rust codebase into `index.sqlite`, run a fast hygiene pass clearing low-hanging structural clusters that are already illuminated: verified undecided methods on RTTI classes that already carry `L3`/`L4` symbols (`~58.9 KB` pre-1B-3/4), individually verified pure-plumbing vtable classes (e.g. `basic_stringbuf<_traits>`, `CDiskWriter` exporter methods — **never** `MyDirect3DDevice9` or `CLB_IBVector<G>` as whole classes), and verified disconnected `unclassified_app` small islands (`<200` fns, `~270.4 KB`), always with the anti-shortcut spot-check. Rebuild `index.sqlite` so Wave 1 starts from a clean `v_l34_frontier` (expecting the bulk of `undecided` — `~1.7 MB` of non-RTTI giant-island code — to be cleared in Waves 1..N via `function_group` vertical slices).
     - **Waves 1..N — Parallel 5-Lane Vertical-Slice Explain → Mandatory Wave Close-Out Classify → Rebuild & Re-Rank:**
       1. Assign 1–2 easiest high-leverage vertical slices per wave (plus a backup slice if blocked early) to each of the 5 disjoint `/swarm` read-only `inherit` lanes:
          1. **`race_loop_ui`:** remaining `rbr_sse_non4gb` + `ngp_dll` menus, Options/Audio/Video screens, profiles, season/school/career rules.
          2. **`rendering` + `btb_rx_stages` + `animation_locomotion`:** remaining `hedgehog3d_dll`, `rbr_sse_non4gb` rendering & `CPC_ImageFilter` (`filter.rbz`), `rbr_rx_dll`, `locomotion_dll`.
          3. **`physics_ngp` + `collision_stage`:** remaining `rbr_sse_non4gb` + `ngp_dll` physics, damage (`CCarDamageHandler`), and world-contact helpers.
          4. **`audio_fmod` + `assets_vfs` + `input_ffb_plugins`:** remaining `ngpfmod_daemon_x64`, `rbr_sse_non4gb`, `ngp_dll` sound/VFS/input/FFB helpers.
          5. **`(unassigned)` + `unclassified_app` gray-zone sweep:** verify no consequential engine island is misfiled outside assigned subsystems.
       2. Investigators return both their Explain findings (`L2`/`L3`/`L4` symbols, claims, exact `gaps.jsonl` blockers) **and** verified Classify candidates unlocked by their slice (including partial `L2` slices).
       3. **Main-session Wave Close-Out (runs after *every* wave, even if `0/5` slices hit 100% end-to-end):** Reconcile cross-lane seams (`~25%` of active call edges cross subsystems, so one lane's newly named struct/function often immediately unblocks another lane's `L2` blocker), commit symbols/claims/gaps/dispositions, run `python3 -B analysis/tools/build_map.py`, and re-query `v_consequential_coverage_by_subsystem` + `v_l34_frontier` + open `gaps.jsonl` to pull newly unblocked `L2` gaps and the next easiest high-leverage slices into the following wave.
     - **End-Game Tail Sweep:** Once substantive `>128 B` vertical slices and reopened blockers clear, run a final structural Classify sweep over the remaining `<=128 B` wrappers and `ctor_dtor`s (whose owning classes and callers are now almost all named) to drive `undecided → 0`.
   - Complete the companion inventory for unindexed offline RSF plugins (`openRBRTriples.dll`, `openRBRVR.dll`, `GaugerPlugin.dll`, plus residual `RBRHUD`/`RBRControls`/`PaceNote`/`RBRCountdown`/`NGPCarMenu` edges) and unwired `out/rbr_game/` assets.
   - *(Optional accelerator if a Windows RSF RBR install is available during Stage 1C:* capture a dynamic function-execution trace across driving, crashes, replays, menus, Service Park, and Rally School to prioritize executed "hot" functions ahead of cold/startup code.)*
4. **Step 1D — Close Prioritized `missing_consequential` Gaps *(Feature branches)*:**
   - Implement the finalized offline RSF RBR `missing_consequential` backlog from Stage 1B/1C (Options/Audio UI, Windows DirectInput FFB, `Audio/RS` Rally School voiceovers, podium ambience, `filter.rbz`, roadside crash set-piece, `acci*/weat*.ini`, plus any newly surfaced consequential clusters and chosen display plugins) on clean feature branches passing the `GEMINI.md` merge gate, so Stage 2 runs against a complete faithful baseline.

---

## 3. Known Faithful-Parity Gap Baseline (2026-12-07 Verified Inventory)

Before Stage 1B/1C finish auditing our codebase and the remaining Ghidra clusters, our asset and codebase audit against `out/rbr_game/` and `crates/*/src/` already identifies these concrete offline RSF RBR gaps (strictly zero modern remaster enhancements):

| Priority / Crate | Verified Missing Offline RSF RBR Items | Evidence / Asset Source |
| --- | --- | --- |
| **1. `rbr-viewer`** | In-game Video/Graphics & Audio Mixer Options UI (resolution, fullscreen, MSAA, VSync, shadows, detail, per-bus volume sliders); Windows DirectInput constant-force FFB backend (`ffb.rs:274-277` returns `None`); macOS raw IOKit USB HID PID 1.01 transport for DD wheels lacking a `ForceFeedback.framework` plugin; retail `SavedGames/pf*.rbr` binary writer; `Misc/credz_E.txt` Credits & `Video/RBR.wmv` intro (low priority). | `rbr_sse_non4gb` `SOptionsPageSettings` / `SSoundSettings`, `crates/rbr-viewer/src/{menu,ffb}.rs`, `crates/rbr-formats/src/profile.rs` |
| **2. `rbr-render`** | Shipped offline RSF display plugins: `openRBRTriples.dll` (multi-viewport triple-screen + bezel), `openRBRVR.dll` (OpenXR/OpenVR), `GaugerPlugin.dll` (legacy 2D analog gauges); retail Replay post-processing filters (`filter.rbz` `23` shaders: `CPC_ImageFilter`, `CTrailFilter`, `CRadialFilter` `"Fake motion blur"`, `CSepiaFilter`, `CNegativeFilter`, `CPaintingFilter`/`kuwahara`, `CRobertsFilter`, `CGaussianFilter`); roadside crashed AI car set-piece (`Scripts.rbz` `load_crashcar_site0..2.lua` / `load_crashdriver*` / `load_crashcodriver*`); `VertexShaders/fog/IO{Single,Double}Texture.vso`, `Misc/Part2D.ini` (`[Effect Break]`/`[Effect Bug Splash]`/`[Effect Rain]`) + `WS_Rain_Blur*.dds`, remaining `LocoMotion.dll` TCB tracks. | `out/rbr_game/Plugins/`, `filter.rbz`, `Scripts.rbz`, `VertexShaders/fog/`, `misc.rbz`, `index.sqlite` |
| **3. `rbr-audio`** | `Audio/RS/<lang>/*.ogg` (`2,255` Rally School instructor voiceover clips, `33.1 MB` across 7 languages, ~38% of `audio.dat`); `Audio/Ambient/Prize/01..05.wav` (`1.6 MB` podium applause); `Audio/Season/{up,down}.wav`; per-bus mixer gain APIs (`master`/`engine`/`sfx`/`speech`/`music`); vanilla non-English `audio.dat` pacenotes (`Audio/Speech/{Czh..Spa}`, `Num*`, `CoOther.ini`/`Numother.ini`, mitigated when RSF `Plugins/Pacenote/` voice packs are present). | `out/rbr_game/audio.dat`, `rbr_sse_non4gb` `VCRallySchoolSnd`, `crates/rbr-audio/src/lib.rs` |
| **4. `rbr-gameplay`** | Retail Season AI accident & weather probability tables (`Misc/ai/acci*.ini`, `weat*.ini`, `bad_w.ini`, `nice_w.ini`, `CAICarDmgPenaltyTable` `0x005caa70`); Rally School `Audio/RS` cue trigger wiring in `school.rs`; `Misc/maps.m2b` / `maps.rmb` 2D rally maps. | `out/rbr_game/misc.rbz`, `crates/rbr-gameplay/src/{rally,school}.rs` |
| **5. `rbr-physics` & `rbr-formats`** | Core offline NGP 7.5 rev 779 physics and asset parsing are effectively feature-complete; Stage 1B/1C will confirm whether any unanchored Phase 1–4 helpers or long-tail binary routines (`CCarDamageHandler` `0x004ed370`, world-contact helpers `0x004e1370`/`0x004e1eb0`) contain unported edge-case mechanics, plus minor ancillary parsers supporting the items above. | `index.sqlite`, `crates/rbr-physics/`, `crates/rbr-formats/` |

---

## 4. Stage 2 *(Deferred Until Explicitly Requested by User)* — Top-Down Side-by-Side Runtime Oracle & Player-Facing Fidelity Scorecard

> **Status: Deferred until explicitly requested by the user.** Do not schedule or start Stage 2 automatically after Stage 1B or Stage 1C; after Stage 1B completes our Rust → Ghidra accounting and parity audit, proceed directly to **Stage 1C (bottom-up Ghidra inventory & semantic recovery)** and **Stage 1D (gap closure)**.

If and when explicitly requested by the user after Stage 1 establishes the faithful static baseline, run top-down behavioral and perceptual verification against **live Windows RSF RBR** and **real sim-rig hardware** to measure how indistinguishable the composed game is to a player.

### 4.1 Weighted Player-Facing Scorecard

$$\text{Overall Closeness} = \sum_{i=1}^{5} w_i \cdot (\text{Breadth}_i \times \text{Fidelity}_i)$$

**Reporting rule:** Always publish **Breadth** (completeness of modes/assets/features) and **Verified Fidelity** (measured accuracy vs. live retail RSF RBR) separately — marking any unrun live comparison explicitly `Unverified` so unmeasured pillars never inflate a headline score.

| Pillar | Weight | Objective Stage 2 Verification Protocol |
| --- | ---: | --- |
| **1. Driving & Physics Feel** | `30%` | **Closed-loop replay & telemetry differential:** feed identical steering/throttle/brake/gear traces (`.rpl` across tarmac, gravel, snow, wet, jumps, crashes, and multiple car classes) into live Windows RSF RBR and our engine; measure per-step slip/force/RPM/temp/damage error, setup-change sensitivity (springs, dampers, diffs, camber, tyres), and full-stage trajectory/time drift. |
| **2. Visual Look & Motion** | `25%` | **Matched-camera A/B capture matrix:** render identical `(stage, car, weather, time-of-day, camera pose, damage/mud/wiper state)` across classic `.lbs` + BTB `.x`, clear/overcast/rain/dusk/night, cockpit/chase/TV cams, and 3D Frontend/Service/Podium; evaluate perceptual similarity (SSIM/LPIPS + luminance/fog/shadow histograms) plus blind side-by-side review of shaders, sky/clouds, `RBRHUD`, particles, skidmarks, reflections, and animations. |
| **3. Audio & Immersion** | `15%` | **Matched-replay audio & trigger diff:** capture stereo audio from identical runs in both engines; compare spectral/loudness/pitch curves on `AudioFMOD` + `.eng` + UPOLS IR reverb, surface/skid/off-road transitions, pacenote timing, impacts, `Audio/RS` school speech, podium/stage ambience, and music. |
| **4. Content, Modes & RSF Ecosystem** | `15%` | **Weighted corpus & workflow pass rate:** verify end-to-end loading and execution across shipped cars (`110/110`), classic + BTB stages, setups, weather presets, `RBRHUD` overlays/gauges, pacenote packs, `.rpl`/`.gho`/`.arp` replays, all offline modes (Single Stage, Rally Season + Service Park, Rally School, Richard Burns Challenge, Hotseat, Full Garage, Pacenote Editor, Replay Theater/Director, Options, Profiles), and shipped offline RSF plugins. |
| **5. Real-Rig Playability** | `15%` | **Hands-on hardware playtest scorecard:** drive multi-stage sessions on physical wheel/pedals/H-shifter/handbrake across macOS (`RSF-RBR.app`), Linux, and Windows (DirectInput FFB); verify FFB feel/latency, input linearity/deadzone, `p99` frame pacing, stage-load responsiveness, and zero immersion-breaking regressions. |

---

## 5. Stage Exit Criteria

- **Stage 1 Complete (Bottom-Up):**
  1. **1A + 1B (Ours → Binary):** Every `crates/*/src/` file is classified (`retail_behavior` vs `native_rust`/`stage_b`), every retail-behavior module is verified against Ghidra with discovered parity bugs fixed and discriminating tests merged, and verified routines are logged in `symbols.jsonl` (`L4`, or `L2` + `missing_consequential` for partial branches).
  2. **1C (Binary → Ours):** `undecided = 0` in `v_consequential_coverage` across all `in_scope_game` and `unclassified_app` functions (starting with all substantive `>128 B` functions and finishing with the `<=128 B` end-game tail sweep), plus unindexed offline RSF plugins and `out/rbr_game/` asset categories; `build_map.py` validates every disposition with `0` unresolved links and publishes an exact, non-circular `Consequential Coverage` percentage.
  3. **1D (Gap Closure):** All agreed high/medium `missing_consequential` gaps (Options/Audio UI, Windows FFB, `Audio/RS` Rally School voiceovers, podium ambience, `filter.rbz`, roadside crash set-piece, `acci*/weat*.ini`, plus any newly surfaced binary-frontier gaps and chosen display plugins) are closed and verified under the `GEMINI.md` merge gate.
- **Stage 2 Complete (Top-Down — *Deferred Until Explicitly Requested by User*):**
  1. Live Windows RSF RBR side-by-side capture suites (physics telemetry, matched-camera frames, matched-replay audio) executed and archived with measured error bounds and resolved regressions.
  2. Real-rig human playtest scorecard signed off across gravel/tarmac/snow + BTB + dusk/night/rain + 3D Frontend/Service/Podium scenes.
