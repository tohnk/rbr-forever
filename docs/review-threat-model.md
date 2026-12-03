# Review & Analysis Tooling — Threat Model and Severity Rubric

Plan: [plan.md](../plan.md) · Engineering Workflow: [workflow.md](../workflow.md) · Reviewer Workflow: [reviewer-workflow.md](../reviewer-workflow.md)

This document rates defects in RBR's review and analysis tooling by the worst concrete harm they can reach, so tooling reviews stay grounded in real security/integrity outcomes rather than low-impact churn.

---

## 1. Scope

Covers the transport, sandboxing, and recovery-map tooling:
- `.agents/hooks.json`
- `scripts/exchange.py`
- `scripts/review_bridge.py`
- `scripts/review_waiter.py`
- `scripts/opencode-sandbox`
- `scripts/sandbox_proxy.py`
- `analysis/tools/{build_map.py,graph_triage.py,build_codeql_map.py,map_query.py,ExportGraph.java,ModelSignatures.java}`
- Their unit test suites (`scripts/test_*.py`, `analysis/tools/test_*.py`).

---

## 2. Assets & Invariants Protected

1. **Held-out clean-room oracle (`out/ref/rerbr/`):** Zero read, write, list, grep, CodeQL, or REA access by Neon or the sandboxed reviewer while quarantine is active (enforced at both OpenCode policy and macOS Seatbelt kernel levels). Working-tree `analysis/knowledge/{subsystems,claims,gaps}.jsonl` (which carry `rerbr_*` comparison fields) and mutable `analysis/recovery/index.sqlite` are likewise denied inside Seatbelt (sandboxed runs read only a host-staged, verified `rerbr`-redacted snapshot via `RBR_RECOVERY_DB`). **Explicit documented exception:** `.git` / `git_common_dir` remains readable inside Seatbelt so the reviewer can run `git diff`/`git log`/`git rev-parse`; historical committed blobs are not scrubbed from git history.
2. **Host credentials & sibling workspaces:** `~/.ssh`, `~/.config/opencode/` (including main OpenCode DB/state/cache/service credentials), `~/.config/nba2k14-review/`, `~/.cargo/credentials*`, sibling repositories under the parent workspace directory, and host environment variables must not leak into the sandboxed reviewer.
3. **Repository & bridge integrity:** Source crates (`crates/`), tracked docs/plans (`stage-b-backlog.md`, `plan.md`, `workflow.md`, `reviewer-workflow.md`), `.git/`, `.agents/`, `scripts/`, `analysis/`, `agent-exchange.md`, `out/review-bridge/`, and sandbox policy/prompt/reply records must remain read-only to the sandboxed reviewer.
4. **Read-only shipped inputs & one-way recovery truth:** `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, and `analysis/recovery/index.sqlite` remain read-only to review/query tools; binary truth flows strictly one-way (`binaries → index.sqlite`, never `ours.sqlite → index.sqlite`).
5. **Strict one-way, user-prompted control boundary:** The reviewer finishes and stops; nothing in `review_bridge.py`, `review_waiter.py`, or `opencode-sandbox` ever wakes, prompts, or loops Neon autonomously, and `review_waiter.py` writes zero files, takes zero locks, and never reads `agent-exchange.md` or GPT replies.
6. **No autonomous `lldb` / interactive debugger attachment:** Tooling never invokes `lldb` or macOS process-control attachers autonomously.

---

## 3. Threat Actors & Failure Modes

- **A misbehaving or prompt-injected reviewer inside `opencode-sandbox`:** Can execute arbitrary shell, Python, Cargo, or REA commands within the Seatbelt sandbox. Seatbelt enforces default-deny writes (allowlisted solely to `out/opencode-sandbox/{data,state,cache,tmp,scratch,cargo-target,home,cargo-home}` and `/dev/`), default-deny reads of `$HOME`/sibling workspaces/`/private/tmp`/`/private/var/folders` (with explicit read allowlists for repo + Rust/Ghidra toolchains), final hard quarantine on `out/ref`, `out/opencode-sandbox/{auth,proxy-logs}`, host OpenCode/Cargo secrets, and `~/.config/rbr-review`, blocked host escape binaries (`open`, `osascript`, `launchctl`, `security`, `pbcopy`, `pbpaste`, `ssh`, etc.), blocked Mach IPC (`launchservicesd`, `appleevents`, `pasteboard.1`, `SecurityServer`, `securityd.xpc`), same-sandbox-only signals, and default-deny network (zero DNS, zero external internet, zero arbitrary localhost ports — allowing ONLY the pinned `server_port` and external `proxy_port` during a run).
- **Out-of-sandbox credential proxy (`scripts/sandbox_proxy.py`, Step 4b):** Real OpenAI OAuth (`chatgpt-token-sharing` stored in quarantined `out/opencode-sandbox/auth/`) or optional `chmod 600` API key files are held strictly in memory outside Seatbelt; the sandboxed OpenCode server receives only a placeholder key and `baseURL=http://127.0.0.1:<proxy_port>/v1`. The proxy enforces an exact endpoint/model allowlist (`POST /v1/responses`, requested model + `gpt-6-luna`), 3 runaway caps (`2000` requests, `200M` tokens, `3h` deadline), `NoRedirect` (3xx → `502`), zero upstream error-body passthrough, `Accept-Encoding: identity` + `ReplyMask` streaming secret scrubbing across headers and body chunks, and refuses to start if Seatbelt-readable `out/opencode-sandbox/data/` still contains stored credentials. Residual limit: the upstream provider itself is trusted not to echo credentials in encoded/split token deltas.
- **Bridge, hook, and concurrency faults:** Lost/clobbered `job.json` state, wedged `round-busy` locks after worker crashes, mis-admitted non-idle/replayed Antigravity `Stop` events (mitigated by Step 4a transcript + `scripts/exchange.py post` receipt binding), corrupted `agent-exchange.md`, or silent drops in `build_map.py` / `graph_triage.py`.

Out of scope: another local OS user, kernel exploits, or pre-existing host malware on this single-user macOS workstation.

---

## 4. Severity Rubric

Rate every tooling finding by the **worst concrete path** (source → sink, with reproduction or deterministic test):

| Severity | Concrete Outcomes |
| --- | --- |
| **High (Blocking)** | Any read/write path to quarantined `out/ref/rerbr/`. Any leak of host credentials (`~/.ssh`, host OpenCode DB/auth, `~/.cargo/credentials*`, sibling-repo keys, host env secrets) into the sandbox. Any write escaping the sandbox allowlist into repo files (including root files like `stage-b-backlog.md`), `$HOME`, `agent-exchange.md`, `out/review-bridge/`, or sandbox policy/config. Any escape via blocked host binaries, Mach IPC, or cross-sandbox signals. Any autonomous wakeup/loop violating the one-way boundary, or `review_waiter.py` reading `agent-exchange.md`/replies or writing files. Any corruption/loss of `agent-exchange.md`, `job.json` state, or `index.sqlite` one-way integrity. |
| **Medium (Blocking on active diff)** | Faults that waste a review round or require manual recovery: `Stop` silently skipping a valid handoff or admitting early on active background work, `review_waiter.py` returning the wrong exit code on pairing disable/dead worker, wedged `round-busy` state without `release`/`retry`, or broken `selftest`/`cargo`/`rea` controls inside Seatbelt. |
| **Low — Objective (Auto-Fix, Bundled)** | Small, localized, objectively correct fixes with no policy ambiguity: formatting inconsistencies, missing diagnostics/telemetry on rare failure paths, simple bounded defense-in-depth hardening, or minor parser/CLI bugs. Automatically bundled per round into `AUDIT_TRIAGE` and `REGRESSION_REVIEW` alongside High/Medium tickets so they are verified in the same diff. **Guardrails:** a real regression caused by a Low fix is Blocking, but newly discovered unrelated Low suggestions stay non-blocking (excluded from `blocking_count`) and roll to the next outer round; any Low fix that proves messy or churn-prone in Inner Round 2+ is immediately ejected to `Deferred`. |
| **Low — Subjective / Deferred / Policy** | **Subjective wording/style nits:** drop silently without backlog churn. **Heavy synthetic / out-of-domain hardening:** defer rather than over-engineer, and record durably under named `DEF-*` IDs in [audit-archive.md](../audit-archive.md) at pass closeout. **Ambiguous / policy decisions** (e.g., breaking CLI/config changes or Seatbelt allowlist trade-offs): surface to the user for explicit decision. |

---

## 5. Verification Discipline

- **Fix returned findings as a property, not a single path:** State the invariant, add a discriminating test (fault injection or negative `EPERM` probe) that **fails without the fix**, and verify it passes with the fix.
- **Never widen Seatbelt allowlists silently:** Any new read/write/Mach allowance in `scripts/opencode-sandbox` must be justified by a concrete positive control in `selftest` and paired with negative probes proving quarantined paths remain `EPERM`.
