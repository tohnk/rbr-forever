#!/usr/bin/env python3
"""One-way Antigravity review bridge wrapping Seatbelt-isolated `scripts/opencode-sandbox`.

Enforces the strict one-way, user-prompted 2-mode workflow in `plan.md` & `reviewer-workflow.md`:
- Single repo-root exchange file (`agent-exchange.md`), write-protected from GPT inside Seatbelt.
- `PreToolUse` (run_command): strictly read-only on normal commands; arms a one-shot
  `out/review-bridge/notify-waiter.json` token ONLY for canonical
  `python3 -B scripts/review_waiter.py --entry <N>` matching the paired conversation and latest
  un-admitted `gemini` handoff with zero other running background tasks. Always prints
  `{"decision": "allow"}`.
- `Stop`: validates normal Antigravity completion (`NO_TOOL_CALL`, `continuationActive=false`,
  paired `conversationId`, `fullyIdle=true` or exact one-shot notify-waiter token), parses the
  required 2-mode state header (`mode`, `audit_round`, `inner_round`, `blocking_history`,
  `open_tickets`), writes a mode-scoped prompt under `out/review-bridge/jobs/<id>/prompt.md`,
  spawns a detached `worker` subprocess, and ALWAYS prints `{"decision": "allow"}`.
- `worker`: runs `./scripts/opencode-sandbox ask --new ...` (preserving macOS Seatbelt quarantine
  of `out/ref/rerbr/`), posts GPT's reply to `agent-exchange.md` *outside* Seatbelt via
  `scripts/exchange.py post --from gpt --reply no`, and marks `job.json` terminal (`reviewed`,
  `auth_expired`, or `failed`). Never wakes or prompts Neon.
"""

from __future__ import annotations

import argparse
import datetime
import errno
import fcntl
import hashlib
import json
import math
import os
import re
import secrets
import shlex
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import exchange  # noqa: E402

ROOT = SCRIPTS_DIR.parent
DEFAULT_STATE_DIR = ROOT / "out" / "review-bridge"
DEFAULT_EXCHANGE_FILE = ROOT / "agent-exchange.md"
DEFAULT_SANDBOX_BIN = SCRIPTS_DIR / "opencode-sandbox"
DEFAULT_MODEL = "openai/gpt-6.2-sol#max"

CONFIG_FILE = "config.json"
NOTIFY_WAITER_FILE = "notify-waiter.json"
NOTIFY_WAITER_LOCK = "notify-waiter.lock"
BRIDGE_LOCK = "bridge.lock"
EVENTS_FILE = "events.jsonl"
LAST_EVENT_FILE = "last-event.json"

ALLOWED_MODES = frozenset({
    "AUDIT_TRIAGE",
    "REGRESSION_REVIEW",
    "FINAL_SIGN_OFF",
    "TARGETED_TREE_AUDIT",
})

QUALITATIVE_SIGNALS = frozenset({
    "patch_spawned_regression",
    "repeated_mechanism_hit",
    "precision_complexity_escalation",
    "domain_escape_drift",
})

_SHELL_META_CHARS = frozenset(";|&$`><\n\r\0()")
_WAITER_FLAG_BOUNDS: dict[str, tuple[float, float]] = {
    "--poll": (1.0, 300.0),
    "--timeout": (1.0, 86400.0),
    "--wait-job-grace": (0.0, 3600.0),
    "--dead-grace": (0.0, 3600.0),
}
_ALLOWED_WAITER_FLAGS = frozenset({"--entry", *_WAITER_FLAG_BOUNDS})

_TASK_ID_RE = re.compile(r"^Tool is running as a background task with task id:\s*(\S+)\s*$", re.M)
_SYSTEM_MSG_PREAMBLE = (
    r"(?:The following is a <SYSTEM_MESSAGE> not actually sent by the user\. "
    r"It is provided by the system as important information to pay attention to\.\r?\n\r?\n"
    r"<SYSTEM_MESSAGE>\r?\n)?"
)
_COMPLETED_TASK_RE = re.compile(
    r"^" + _SYSTEM_MSG_PREAMBLE
    + r'\[Message\](?:\s+timestamp=\S+)?\s+sender=(\S+)(?:\s+priority=\S+)?\s+'
    + r'content=Task id "([^"]+)" (?:finished|was canceled|was cancelled) with result:\s*(?:\r?\n|\Z)'
)
_ONE_SHOT_TIMER_DESC_RE = re.compile(
    r"^Task Description:\s*Timer:\s*[^,\r\n]+,\s*Prompt:\s*(.+?)\r?$", re.M
)
_TIMER_FIRED_RE = re.compile(
    r"^" + _SYSTEM_MSG_PREAMBLE
    + r"\[Message\](?:\s+timestamp=\S+)?\s+sender=(\S+)(?:\s+priority=\S+)?\s+content=(.*)\Z",
    re.S,
)
_BLOCKING_COUNT_RE = re.compile(r"(?im)^\s*(?:[-*]\s*)?\*{0,2}blocking_count\*{0,2}\s*:\s*(\d+)\b")
_SESSION_ID_RE = re.compile(r"^session_id:\s*(\S+)\s*$", re.M)
_REPLY_FILE_RE = re.compile(r"^reply_file:\s*(.+?)\s*$", re.M)
_AUTH_ERROR_RE = re.compile(r"provider\.auth|sign-in has expired|revoked|Connect again", re.I)


class BridgeError(Exception):
    pass


def utc_now_iso() -> str:
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def read_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def atomic_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.{secrets.token_hex(4)}.tmp")
    text = json.dumps(data, indent=2, sort_keys=True) + "\n"
    with open(tmp, "w", encoding="utf-8") as fh:
        fh.write(text)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


class FileLock:
    def __init__(self, path: Path, timeout: float = 15.0) -> None:
        self.path = path
        self.timeout = timeout
        self.fd: int | None = None

    def __enter__(self) -> FileLock:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.fd = os.open(str(self.path), os.O_CREAT | os.O_RDWR, 0o600)
        deadline = time.monotonic() + self.timeout
        while True:
            try:
                fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return self
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    os.close(self.fd)
                    self.fd = None
                    raise BridgeError(f"lock busy: {self.path}") from None
                time.sleep(0.05)

    def __exit__(self, *_exc: Any) -> None:
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


def evaluate_inner_convergence(
    blocking_history: list[int],
    qualitative_signals: list[str] | tuple[str, ...] | set[str] = (),
) -> dict[str, Any]:
    """Evaluate the gated inner-loop convergence rule (plan.md & reviewer-workflow.md).

    - Green (`converging`): rounds 1-2 (k < 3), OR k >= 3 with net 3-round drop (`c_k < c_{k-2}`).
      Also returns `clean` immediately if the latest count is 0.
    - Yellow (`check_qualitative` / `inconclusive_continue`): k >= 3 with `c_k >= c_{k-2}`
      (zero net drop over 3 rounds). Runs the qualitative piecemeal-vs-structural check:
      - If any valid qualitative signal is present -> `escalate` (non-convergence).
      - If none present -> `inconclusive_continue` (unless the 5-round backstop fires).
    - Red (`escalate`, 5-round net-stall backstop): k >= 5 and `c_k >= c_{k-4}`.
    """
    if not isinstance(blocking_history, list) or not all(
        isinstance(x, int) and not isinstance(x, bool) and x >= 0 for x in blocking_history
    ):
        raise BridgeError("blocking_history must be a list of non-negative integers")
    sigs = sorted(s for s in set(qualitative_signals) if s in QUALITATIVE_SIGNALS)
    unknown_sigs = sorted(set(qualitative_signals) - QUALITATIVE_SIGNALS)
    if unknown_sigs:
        raise BridgeError(f"unknown qualitative signal(s): {', '.join(unknown_sigs)}")

    k = len(blocking_history)
    if k == 0:
        return {"status": "converging", "zone": "green", "round": 0, "reason": "no inner rounds recorded yet"}
    latest = blocking_history[-1]
    if latest == 0:
        return {"status": "clean", "zone": "green", "round": k, "reason": "zero blocking findings"}
    if k < 3:
        return {
            "status": "converging",
            "zone": "green",
            "round": k,
            "reason": f"round {k} (< 3): giving initial fix rounds room for ripple effects",
        }

    # Red 5-round net-stall backstop takes priority over inconclusive qualitative passes.
    if k >= 5 and blocking_history[-1] >= blocking_history[-5]:
        return {
            "status": "escalate",
            "zone": "red",
            "round": k,
            "signals": sigs,
            "reason": (
                f"5-round net-stall backstop: c_{k}={blocking_history[-1]} >= "
                f"c_{k - 4}={blocking_history[-5]} (history={blocking_history})"
            ),
        }

    # Green 3-round net progress check: strict net drop over 3 rounds.
    if blocking_history[-1] < blocking_history[-3]:
        return {
            "status": "converging",
            "zone": "green",
            "round": k,
            "reason": (
                f"3-round net drop: c_{k}={blocking_history[-1]} < "
                f"c_{k - 2}={blocking_history[-3]}"
            ),
        }

    # Yellow 3-round stall gate -> qualitative structural diagnosis decides.
    if sigs:
        return {
            "status": "escalate",
            "zone": "yellow_escalate",
            "round": k,
            "signals": sigs,
            "reason": (
                f"3-round stall (c_{k}={blocking_history[-1]} >= c_{k - 2}={blocking_history[-3]}) "
                f"with qualitative piecemeal/structural signal(s): {', '.join(sigs)}"
            ),
        }
    return {
        "status": "inconclusive_continue",
        "zone": "yellow_continue",
        "round": k,
        "signals": [],
        "reason": (
            f"3-round stall (c_{k}={blocking_history[-1]} >= c_{k - 2}={blocking_history[-3]}), "
            "but no piecemeal/structural signature matched; continuing"
        ),
    }


def _parse_int_list(raw: str, field: str) -> list[int]:
    s = raw.strip()
    if not (s.startswith("[") and s.endswith("]")):
        raise BridgeError(f"{field} must be a bracketed list of integers (got {raw!r})")
    inner = s[1:-1].strip()
    if not inner:
        return []
    out: list[int] = []
    for part in inner.split(","):
        tok = part.strip()
        if not tok.isdigit():
            raise BridgeError(f"{field} contains non-integer element {tok!r}")
        out.append(int(tok))
    return out


def _parse_ticket_list(raw: str) -> list[str]:
    s = raw.strip()
    if not (s.startswith("[") and s.endswith("]")):
        raise BridgeError(f"open_tickets must be a bracketed list (got {raw!r})")
    inner = s[1:-1].strip()
    if not inner:
        return []
    return [tok.strip().strip("\"'") for tok in inner.split(",") if tok.strip()]


def parse_mode_header(body: str) -> dict[str, Any]:
    """Parse the leading 2-mode state-machine header from a `gemini` handoff entry.

    Expected leading lines (stopping at the first blank line or non-`key: value` line):
      mode: AUDIT_TRIAGE | REGRESSION_REVIEW | FINAL_SIGN_OFF | TARGETED_TREE_AUDIT
      audit_round: <int>
      inner_round: <int>              # optional (defaults 0)
      blocking_history: [c1, c2, ...] # optional (defaults [])
      open_tickets: [ID1, ID2]        # optional (defaults [])
    """
    kv: dict[str, str] = {}
    lines = body.splitlines()
    idx = 0
    # Skip leading blank lines or optional single fenced ```text header wrapper if present
    while idx < len(lines) and not lines[idx].strip():
        idx += 1
    while idx < len(lines):
        line = lines[idx].strip()
        if not line:
            break
        m = re.match(r"^([a-z_]+)\s*:\s*(.*)$", line)
        if not m:
            break
        key, val = m.group(1), m.group(2).strip()
        if key in kv:
            raise BridgeError(f"duplicate mode header key: {key}")
        kv[key] = val
        idx += 1

    mode = kv.get("mode")
    if mode not in ALLOWED_MODES:
        raise BridgeError(
            f"handoff missing valid leading 'mode:' header (expected one of {sorted(ALLOWED_MODES)}, got {mode!r})"
        )
    raw_audit_round = kv.get("audit_round")
    if raw_audit_round is None or not raw_audit_round.isdigit() or int(raw_audit_round) < 1:
        raise BridgeError(f"handoff missing positive integer 'audit_round:' (got {raw_audit_round!r})")
    audit_round = int(raw_audit_round)

    raw_inner = kv.get("inner_round", "0")
    if not raw_inner.isdigit():
        raise BridgeError(f"'inner_round:' must be a non-negative integer (got {raw_inner!r})")
    inner_round = int(raw_inner)

    blocking_history = _parse_int_list(kv.get("blocking_history", "[]"), "blocking_history")
    open_tickets = _parse_ticket_list(kv.get("open_tickets", "[]"))

    if mode == "AUDIT_TRIAGE" and inner_round != 0:
        raise BridgeError("AUDIT_TRIAGE handoffs must use inner_round: 0")
    if mode == "REGRESSION_REVIEW" and inner_round < 1:
        raise BridgeError("REGRESSION_REVIEW handoffs must use inner_round >= 1")

    return {
        "mode": mode,
        "audit_round": audit_round,
        "inner_round": inner_round,
        "blocking_history": blocking_history,
        "open_tickets": open_tickets,
    }


def parse_notify_waiter_command(
    command: str | None, *, root: Path, cwd: Path | None = None
) -> tuple[int, str] | None:
    """Parse canonical `python3 -B scripts/review_waiter.py --entry N [...]` (fail-closed)."""
    if not isinstance(command, str) or not command.strip():
        return None
    if any(ch in _SHELL_META_CHARS for ch in command):
        return None
    try:
        tokens = shlex.split(command)
    except ValueError:
        return None
    if len(tokens) < 5:
        return None
    exe_name = Path(tokens[0]).name
    if not (exe_name == "python3" or re.fullmatch(r"python3\.\d+", exe_name)):
        return None
    if tokens[1] != "-B":
        return None
    root_resolved = root.resolve()
    try:
        base_dir = cwd.resolve() if cwd is not None else root_resolved
    except OSError:
        return None
    if not base_dir.is_relative_to(root_resolved):
        return None
    if tokens[2].startswith("-"):
        return None
    try:
        script_path = (base_dir / tokens[2]).resolve()
    except OSError:
        return None
    expected_script = (root_resolved / "scripts" / "review_waiter.py").resolve()
    if script_path != expected_script:
        return None
    entry_id: int | None = None
    i = 3
    while i < len(tokens):
        flag = tokens[i]
        if flag not in _ALLOWED_WAITER_FLAGS or i + 1 >= len(tokens):
            return None
        val = tokens[i + 1]
        if flag == "--entry":
            if entry_id is not None or not val.isdigit() or int(val) <= 0:
                return None
            entry_id = int(val)
        else:
            try:
                num = float(val)
            except ValueError:
                return None
            lo, hi = _WAITER_FLAG_BOUNDS[flag]
            if not math.isfinite(num) or not (lo <= num <= hi):
                return None
        i += 2
    if entry_id is None:
        return None
    return entry_id, command.strip()


def _parse_jsonl_lf(path: Path) -> list[dict[str, Any]]:
    try:
        raw = path.read_bytes()
    except OSError as error:
        raise BridgeError(f"cannot read transcript {path}: {error}") from error
    records: list[dict[str, Any]] = []
    for lineno, chunk in enumerate(raw.split(b"\n"), 1):
        if chunk.endswith(b"\r"):
            chunk = chunk[:-1]
        if not chunk or not chunk.strip():
            continue
        try:
            obj = json.loads(chunk.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as error:
            raise BridgeError(f"malformed JSON in transcript {path} line {lineno}") from error
        if not isinstance(obj, dict):
            raise BridgeError(f"non-object JSON in transcript {path} line {lineno}")
        records.append(obj)
    return records


def pid_alive(pid: Any) -> bool:
    if not isinstance(pid, int) or isinstance(pid, bool) or pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except OSError as err:
        return err.errno == errno.EPERM


def _unwrap_tool_arg_str(val: Any) -> str | None:
    """Unwrap Antigravity transcript tool_calls arg strings (which may be JSON-quoted)."""
    if not isinstance(val, str):
        return None
    if len(val) >= 2 and val[0] == '"' and val[-1] == '"':
        try:
            decoded = json.loads(val)
            if isinstance(decoded, str):
                return decoded
        except ValueError:
            pass
    return val


def _active_running_steps_indexed(records: list[dict[str, Any]]) -> list[tuple[int, dict[str, Any]]]:
    """Return `(pos, step)` for all RUNNING transcript steps whose background task ID has not completed."""
    active: list[tuple[int, dict[str, Any]]] = []
    for idx, rec in enumerate(records):
        if rec.get("status") != "RUNNING":
            continue
        content = str(rec.get("content") or "")
        tm = _TASK_ID_RE.search(content)
        if tm:
            tid = tm.group(1)
            timer_m = _ONE_SHOT_TIMER_DESC_RE.search(content)
            timer_prompt = timer_m.group(1).strip() if timer_m else None
            done = False
            for later in records[idx + 1 :]:
                if later.get("type") == "SYSTEM_MESSAGE":
                    later_content = str(later.get("content") or "")
                    m = _COMPLETED_TASK_RE.match(later_content)
                    if m and m.group(1) == m.group(2) == tid:
                        done = True
                        break
                    if timer_prompt is not None:
                        tm_f = _TIMER_FIRED_RE.match(later_content)
                        if tm_f and tm_f.group(1) == tid:
                            body = tm_f.group(2).strip()
                            if body.endswith("</SYSTEM_MESSAGE>"):
                                body = body[: -len("</SYSTEM_MESSAGE>")].strip()
                            if body == timer_prompt:
                                done = True
                                break
            if done:
                continue
        active.append((idx, rec))
    return active


def _active_running_steps(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Return all RUNNING transcript steps whose background task ID has not completed."""
    return [rec for _idx, rec in _active_running_steps_indexed(records)]


def _originating_waiter_command_match(
    records: list[dict[str, Any]],
    step_pos: int,
    expected_cmd: str,
    pre_step_idx: int,
) -> bool:
    """Return True if the originating completed MODEL PLANNER_RESPONSE for `records[step_pos]`
    invoked a `run_command` whose stripped CommandLine equals `expected_cmd` with
    `planner_step <= pre_step_idx <= running_step`."""
    if not expected_cmd or type(pre_step_idx) is not int or pre_step_idx < 0:
        return False
    run_step = records[step_pos].get("step_index")
    if type(run_step) is not int:
        return False
    for p in range(step_pos - 1, -1, -1):
        prev = records[p]
        ptype = prev.get("type")
        if ptype == "USER_INPUT":
            return False
        if ptype in ("SYSTEM_MESSAGE", "CHECKPOINT", "GENERIC"):
            continue
        if ptype == "PLANNER_RESPONSE" and prev.get("source") == "MODEL" and prev.get("status") == "DONE":
            p_step = prev.get("step_index")
            if type(p_step) is not int or not (p_step <= pre_step_idx <= run_step):
                return False
            tcs = prev.get("tool_calls")
            if isinstance(tcs, list):
                for tc in tcs:
                    if (
                        isinstance(tc, dict)
                        and tc.get("name") == "run_command"
                        and isinstance(tc.get("args"), dict)
                    ):
                        cmd = _unwrap_tool_arg_str(tc["args"].get("CommandLine"))
                        if isinstance(cmd, str) and cmd.strip() == expected_cmd:
                            return True
            return False
        return False
    return False


def _mode_instructions(meta: dict[str, Any]) -> str:
    mode = meta["mode"]
    if mode == "AUDIT_TRIAGE":
        return (
            "USER-AUTHORIZED MODE: `AUDIT_TRIAGE` (Ticket-Scoped Read-Only Triage)\n"
            "- Independently verify ONLY the candidate tickets in Neon's handoff below.\n"
            "- Classify each ticket strictly as `Confirmed`, `Refined` (real defect, corrected root cause), "
            "or `False positive` (include concrete disproof).\n"
            "- Park any unrelated observations in a short `Deferred` list without opening a side hunt."
        )
    if mode == "REGRESSION_REVIEW":
        hist = meta["blocking_history"]
        return (
            "USER-AUTHORIZED MODE: `REGRESSION_REVIEW` (Diff-Scoped Regression & Fidelity Review)\n"
            f"- Audit round: {meta['audit_round']}, inner round: {meta['inner_round']}, "
            f"prior blocking_history: {hist}.\n"
            "- Check strictly: (1) each approved ticket is genuinely closed, (2) callers/downstream crates "
            "affected by `git diff main...HEAD` have no regressions, and (3) each new discriminating test "
            "fails without the fix.\n"
            "- Apply the Original-Game Domain Relevance Filter (`reviewer-workflow.md` §4): real-game, "
            "shipped-asset, and reachable-runtime defects or true regressions block; synthetic/out-of-domain "
            "extremes go to `Deferred` or a minimal boundary guard.\n"
            "- End with explicit lines:\n"
            "  - `blocking_count: <N>` (exact integer count of blocking findings, excluding `Deferred`)\n"
            "  - Either `REGRESSION_REVIEW: CLEAN` (when `blocking_count: 0`) OR blocking findings "
            "(plus `NON_CONVERGENCE_ESCALATION` with one of the 3 architectural exits if the gated "
            "3-round stall + qualitative check or 5-round backstop fires)."
        )
    if mode == "FINAL_SIGN_OFF":
        return (
            "USER-AUTHORIZED MODE: `FINAL_SIGN_OFF` (Scoped Verification Gate)\n"
            "- Verify strictly that every claim/invariant Neon marked closed actually holds in the code/outputs "
            "and required verification checks pass.\n"
            "- Do NOT open a new bug hunt. Block only if a sign-off claim is false, an agreed ticket still "
            "reproduces, or a required gate fails. Put unrelated notes in `Deferred`.\n"
            "- End with `FINAL_SIGN_OFF: READY_TO_MERGE` or `FINAL_SIGN_OFF: BLOCKED`."
        )
    return (
        "USER-AUTHORIZED MODE: `TARGETED_TREE_AUDIT` (Explicit User-Requested Narrow Pass)\n"
        "- Perform the focused narrow verification requested in the handoff below, staying grounded in "
        "original RBR/NGP/BTB/FMOD binary & asset fidelity (`reviewer-workflow.md` §4-5)."
    )


def _git_context(root: Path, include_diff_stat: bool) -> str:
    def _git(*args: str) -> str:
        try:
            res = subprocess.run(
                ["git", *args],
                cwd=str(root),
                capture_output=True,
                text=True,
                timeout=10,
            )
            return res.stdout.strip() if res.returncode == 0 else ""
        except Exception:
            return ""

    branch = _git("rev-parse", "--abbrev-ref", "HEAD") or "<unknown>"
    head = _git("rev-parse", "--short", "HEAD") or "<unknown>"
    lines = [f"- Branch: `{branch}` @ `{head}`"]
    if include_diff_stat and branch != "main":
        stat = _git("diff", "--stat", "main...HEAD")
        if stat:
            lines.append("- `git diff --stat main...HEAD`:\n```text\n" + stat + "\n```")
    return "\n".join(lines)


def build_prompt_markdown(
    *,
    root: Path,
    entry_id: int,
    meta: dict[str, Any],
    handoff_body: str,
) -> str:
    scratch_dir = f"out/opencode-sandbox/scratch/entry-{entry_id}/"
    include_diff = meta["mode"] in ("REGRESSION_REVIEW", "FINAL_SIGN_OFF")
    git_ctx = _git_context(root, include_diff_stat=include_diff)
    return (
        f"# Phase 5 Review — Exchange Entry #{entry_id} (`{meta['mode']}`)\n\n"
        "## Mode Scope (User-Authorized via `scripts/review_bridge.py`)\n\n"
        f"{_mode_instructions(meta)}\n\n"
        "## Mandatory Ground Rules (Strict)\n\n"
        "1. **Strict `out/ref/rerbr/` quarantine (zero access):** Never read, list, glob, grep, inspect, or "
        "query `out/ref/` or `out/ref/rerbr/`, nor query `claims.rerbr_comparison` or `gaps.rerbr_notes` in "
        "`analysis/recovery/index.sqlite`.\n"
        "2. **Read-only inputs (never modify):** `rsf_installer_files/`, `out/rbr_game/`, `out/rbr_binaries/`, "
        "`out/ref/rerbr/`, and all tracked repository files (including `agent-exchange.md`).\n"
        "3. **One-way provenance invariant (`workflow.md` §5):** Never propose editing "
        "`analysis/knowledge/{symbols,claims,gaps}.jsonl` just to mirror `ours.sqlite`, and never endorse a "
        "`/// Provenance:` tag without verifying the exact binary VA.\n"
        "4. **No autonomous `lldb` / interactive debuggers (`reviewer-workflow.md` §2 Rule 6):** Never invoke "
        "`lldb`, `debugserver`, or macOS process-control attachers.\n"
        f"5. **Approved scratch space:** Put any temporary probe scripts or logs strictly under `{scratch_dir}`.\n"
        "6. **Scope boundary:** Offline driving, hotlaps, classic + BTB/RX stages, NGP 7.5 rev 779 physics, "
        "audio, pacenotes, HUD, replays/ghosts, Rally School, profiles, launcher UI only.\n\n"
        "## Repository Context\n\n"
        f"{git_ctx}\n\n"
        f"## Neon Handoff (`agent-exchange.md` Entry #{entry_id})\n\n"
        f"{handoff_body}\n"
    )


def _extract_sandbox_reply(stdout: str) -> tuple[str | None, str | None, str]:
    """Parse `scripts/opencode-sandbox ask` output -> (session_id, reply_file, reply_body)."""
    session_m = _SESSION_ID_RE.search(stdout)
    reply_file_m = _REPLY_FILE_RE.search(stdout)
    marker = "--- reply ---\n"
    if marker in stdout:
        body = stdout.split(marker, 1)[1].strip()
    elif "--- reply ---" in stdout:
        body = stdout.split("--- reply ---", 1)[1].strip()
    else:
        body = ""
    return (
        session_m.group(1) if session_m else None,
        reply_file_m.group(1) if reply_file_m else None,
        body,
    )


def _sanitize_reply_for_exchange(reply_body: str, reply_file: str | None) -> str:
    """Neutralize accidental raw exchange markers and keep posted body within exchange.MAX_ENTRY_BYTES."""
    safe = exchange.MARKER.sub(lambda m: " " + m.group(0), reply_body.strip())
    encoded = safe.encode("utf-8")
    if len(encoded) <= exchange.MAX_ENTRY_BYTES:
        return safe
    suffix = (
        "\n\n[Truncated for agent-exchange.md byte budget; full reply preserved at "
        + (reply_file or "out/opencode-sandbox/replies/")
        + "]"
    )
    budget = exchange.MAX_ENTRY_BYTES - len(suffix.encode("utf-8"))
    trimmed = encoded[: max(budget, 0)].decode("utf-8", errors="ignore").rstrip()
    return trimmed + suffix


def _extract_blocking_count(reply_body: str, mode: str) -> int | None:
    if mode != "REGRESSION_REVIEW":
        return None
    if re.search(r"(?m)^\s*REGRESSION_REVIEW\s*:\s*CLEAN\b", reply_body):
        return 0
    m = _BLOCKING_COUNT_RE.search(reply_body)
    return int(m.group(1)) if m else None


class ReviewBridge:
    def __init__(
        self,
        *,
        root: Path = ROOT,
        state_dir: Path | None = None,
        exchange_file: Path | None = None,
        sandbox_bin: Path | None = None,
        worker_launcher: Callable[[str], int | None] | None = None,
        sandbox_runner: Callable[[list[str]], subprocess.CompletedProcess[str]] | None = None,
        alive_checker: Callable[[Any], bool] | None = None,
    ) -> None:
        self.root = root.resolve()
        self.state = (state_dir or (self.root / "out" / "review-bridge")).resolve()
        expected_exchange = (self.root / "agent-exchange.md").resolve()
        resolved_exchange = (exchange_file or expected_exchange).resolve()
        if resolved_exchange != expected_exchange:
            raise BridgeError(
                f"exchange file must resolve strictly to {expected_exchange} (got {resolved_exchange})"
            )
        self.exchange_file = resolved_exchange
        self.history_file = self.state / "exchange-history.jsonl"
        self.sandbox_bin = (sandbox_bin or (self.root / "scripts" / "opencode-sandbox")).resolve()
        self.worker_launcher = worker_launcher
        self.sandbox_runner = sandbox_runner
        self.alive_checker = alive_checker or pid_alive

    def config_path(self) -> Path:
        return self.state / CONFIG_FILE

    def notify_waiter_path(self) -> Path:
        return self.state / NOTIFY_WAITER_FILE

    def jobs_dir(self) -> Path:
        return self.state / "jobs"

    def job_dir(self, job_id: str) -> Path:
        return self.jobs_dir() / job_id

    def job_path(self, job_id: str) -> Path:
        return self.job_dir(job_id) / "job.json"

    def job_lock_path(self, job_id: str) -> Path:
        return self.job_dir(job_id) / "job.lock"

    def _record_spawned_pid(self, job_id: str, pid: int | None, expected_attempt: int) -> dict[str, Any] | None:
        """Record spawned worker PID under per-job lock ONLY if the job is still queued on the same attempt."""
        with FileLock(self.job_lock_path(job_id)):
            cur = read_json(self.job_path(job_id))
            if not isinstance(cur, dict):
                return None
            if (
                cur.get("state") == "queued"
                and cur.get("worker_pid") is None
                and int(cur.get("attempt") or 1) == expected_attempt
            ):
                cur["worker_pid"] = pid
                atomic_json(self.job_path(job_id), cur)
            return cur

    def load_config(self) -> dict[str, Any] | None:
        cfg = read_json(self.config_path())
        return cfg if isinstance(cfg, dict) else None

    def note(self, event: str, **fields: Any) -> None:
        self.state.mkdir(parents=True, exist_ok=True)
        record = {"ts": utc_now_iso(), "event": event, **fields}
        atomic_json(self.state / LAST_EVENT_FILE, record)
        with open(self.state / EVENTS_FILE, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(record, sort_keys=True) + "\n")

    def latest_gemini_entry(self) -> dict[str, Any] | None:
        try:
            cur = exchange.Exchange(self.exchange_file)
            return cur.entries[exchange.IMPLEMENTER]
        except Exception:
            return None

    def make_job_id(self, conversation_id: str, entry_id: int) -> str:
        raw = f"{self.root}\0{conversation_id}\0{entry_id}".encode("utf-8")
        return hashlib.sha256(raw).hexdigest()[:24]

    def all_jobs(self) -> list[dict[str, Any]]:
        if not self.jobs_dir().is_dir():
            return []
        jobs: list[dict[str, Any]] = []
        for p in sorted(self.jobs_dir().glob("*/job.json")):
            data = read_json(p)
            if isinstance(data, dict):
                jobs.append(data)
        return jobs

    def active_job(self) -> dict[str, Any] | None:
        for job in self.all_jobs():
            if job.get("state") in ("queued", "running"):
                return job
        return None

    def release(self, job_id: str | None = None, *, force: bool = False) -> dict[str, Any]:
        """Release a wedged queued/running job whose worker PID has exited (or with force=True)."""
        with FileLock(self.state / BRIDGE_LOCK):
            if job_id:
                target = read_json(self.job_path(job_id))
                if not isinstance(target, dict):
                    raise BridgeError(f"job not found: {job_id}")
            else:
                target = self.active_job()
                if target is None:
                    raise BridgeError("no active queued/running job to release")
            tid = str(target.get("job_id") or "")
            if not tid:
                raise BridgeError("target job missing job_id")
            with FileLock(self.job_lock_path(tid)):
                cur = read_json(self.job_path(tid))
                if not isinstance(cur, dict):
                    raise BridgeError(f"job disappeared: {tid}")
                if cur.get("state") not in ("queued", "running"):
                    return cur
                wpid = cur.get("worker_pid")
                alive = bool(wpid) and self.alive_checker(wpid)
                if alive and not force:
                    raise BridgeError(
                        f"worker PID {wpid} for job {tid} is still alive; wait for it or pass --force"
                    )
                cur["state"] = "failed"
                cur["error"] = (
                    f"released: forced while worker PID {wpid} was alive"
                    if alive
                    else f"released: worker PID {wpid} exited before marking job terminal"
                )
                now_iso = utc_now_iso()
                cur["finished_at"] = now_iso
                cur["released_at"] = now_iso
                atomic_json(self.job_path(tid), cur)
            self.note("released", job_id=tid, entry_id=cur.get("entry_id"), worker_pid=wpid, forced=force)
            return cur

    def retry(self, job_id: str) -> dict[str, Any]:
        """Re-dispatch a failed or auth_expired job without requiring a new exchange handoff."""
        with FileLock(self.state / BRIDGE_LOCK):
            running = self.active_job()
            if running is not None:
                raise BridgeError(
                    f"active job {running.get('job_id')} is still in progress (state={running.get('state')}); "
                    "wait for it or run `release` if its worker exited"
                )
            with FileLock(self.job_lock_path(job_id)):
                cur = read_json(self.job_path(job_id))
                if not isinstance(cur, dict):
                    raise BridgeError(f"job not found: {job_id}")
                state = cur.get("state")
                if state not in ("failed", "auth_expired"):
                    raise BridgeError(f"job {job_id} is in state={state!r}; only failed/auth_expired jobs can be retried")
                prompt_file = Path(str(cur.get("prompt_file") or ""))
                if not prompt_file.is_file():
                    raise BridgeError(f"prompt file missing for job {job_id}: {prompt_file}")
                new_attempt = int(cur.get("attempt") or 1) + 1
                cur["state"] = "queued"
                cur["attempt"] = new_attempt
                cur["worker_pid"] = None
                cur["error"] = None
                cur["returncode"] = None
                cur["started_at"] = None
                cur["finished_at"] = None
                cur["retried_at"] = utc_now_iso()
                atomic_json(self.job_path(job_id), cur)
            pid = self._spawn_worker(job_id)
            latest = self._record_spawned_pid(job_id, pid, new_attempt) or cur
            self.note(
                "retried",
                job_id=job_id,
                entry_id=latest.get("entry_id"),
                attempt=new_attempt,
                worker_pid=latest.get("worker_pid"),
            )
            return latest

    def arm(self, conversation_id: str, model: str = DEFAULT_MODEL) -> dict[str, Any]:
        if not conversation_id or not conversation_id.strip():
            raise BridgeError("conversation_id is required")
        if "/" not in model:
            raise BridgeError("model must be in provider/model[#variant] format")
        if not self.exchange_file.is_file():
            exchange.init_exchange(self.exchange_file)
        cur = exchange.Exchange(self.exchange_file)
        floor = cur.entries[exchange.IMPLEMENTER]["id"]
        with FileLock(self.state / BRIDGE_LOCK):
            cfg = {
                "version": 1,
                "enabled": True,
                "root": str(self.root),
                "conversation_id": conversation_id.strip(),
                "model": model.strip(),
                "floor_entry_id": floor,
                "armed_at": utc_now_iso(),
            }
            atomic_json(self.config_path(), cfg)
            self.note("armed", conversation_id=cfg["conversation_id"], floor_entry_id=floor, model=cfg["model"])
            return cfg

    def off(self) -> dict[str, Any]:
        with FileLock(self.state / BRIDGE_LOCK):
            cfg = self.load_config() or {"version": 1, "root": str(self.root)}
            cfg["enabled"] = False
            cfg["disabled_at"] = utc_now_iso()
            atomic_json(self.config_path(), cfg)
            self.note("disabled")
            return cfg

    def status(self) -> dict[str, Any]:
        cfg = self.load_config()
        jobs = self.all_jobs()
        events_tail: list[Any] = []
        ev_file = self.state / EVENTS_FILE
        if ev_file.is_file():
            for line in ev_file.read_text(encoding="utf-8").splitlines()[-10:]:
                try:
                    events_tail.append(json.loads(line))
                except ValueError:
                    pass
        ex_status: str | None = None
        if self.exchange_file.is_file():
            try:
                ex_status = exchange.status_line(exchange.Exchange(self.exchange_file), exchange.IMPLEMENTER)
            except Exception as err:
                ex_status = f"error: {err}"
        active = self.active_job()
        active_alive: bool | None = None
        if active is not None:
            wpid = active.get("worker_pid")
            active_alive = self.alive_checker(wpid) if wpid else False
        return {
            "config": cfg,
            "exchange": ex_status,
            "active_job": active,
            "active_worker_alive": active_alive,
            "jobs": jobs[-10:],
            "recent_events": events_tail,
        }

    def round_report(self, session_id: str | None = None) -> list[str]:
        """Read-only turn-start report (takes no locks, writes no files)."""
        lines: list[str] = []
        cfg = self.load_config()
        if not cfg:
            lines.append("bridge: unarmed (run `python3 -B scripts/review_bridge.py arm --session <conversationId>`)")
        else:
            paired = cfg.get("conversation_id")
            match = (session_id == paired) if session_id else True
            lines.append(
                f"bridge: enabled={cfg.get('enabled')} paired_session={paired} "
                f"session_match={match} model={cfg.get('model')} floor_entry_id={cfg.get('floor_entry_id')}"
            )
        if self.exchange_file.is_file():
            try:
                lines.append("exchange: " + exchange.status_line(exchange.Exchange(self.exchange_file), exchange.IMPLEMENTER))
            except Exception as err:
                lines.append(f"exchange: error ({err})")
        else:
            lines.append("exchange: missing agent-exchange.md")
        jobs = self.all_jobs()
        if jobs:
            latest = max(jobs, key=lambda j: (int(j.get("entry_id") or 0), str(j.get("created_at") or "")))
            extra = ""
            if latest.get("state") in ("queued", "running"):
                wpid = latest.get("worker_pid")
                alive = bool(wpid) and self.alive_checker(wpid)
                extra = f" worker_alive={alive}" + ("" if alive else " (wedged: run `release`)")
            lines.append(
                f"latest_job: id={latest.get('job_id')} entry={latest.get('entry_id')} "
                f"mode={latest.get('mode')} state={latest.get('state')} "
                f"gpt_entry_id={latest.get('gpt_entry_id')} blocking_count={latest.get('blocking_count')}{extra}"
            )
        else:
            lines.append("latest_job: none")
        return lines

    def pre_tool(self, payload: dict[str, Any]) -> str:
        """Antigravity PreToolUse hook: arm one-shot notify-waiter token only on canonical waiter command."""
        if not isinstance(payload, dict) or payload.get("hookEventName") != "PreToolUse":
            return "ignored"
        if payload.get("agentId") or payload.get("agent_id"):
            return "other-session"
        tool_call = payload.get("toolCall")
        if not isinstance(tool_call, dict) or tool_call.get("name") != "run_command":
            return "ignored"
        cwd = payload.get("cwd")
        if not isinstance(cwd, str) or not cwd:
            return "other-project"
        try:
            cwd_resolved = Path(cwd).resolve()
        except OSError:
            return "other-project"
        if not cwd_resolved.is_relative_to(self.root):
            return "other-project"
        args = tool_call.get("args")
        cmd = args.get("CommandLine") if isinstance(args, dict) else None
        parsed = parse_notify_waiter_command(cmd, root=self.root, cwd=cwd_resolved)
        if parsed is None:
            return "ignored"
        entry_id, canonical_cmd = parsed
        cfg = self.load_config()
        if not cfg or not cfg.get("enabled"):
            return "unarmed"
        if payload.get("conversationId") != cfg.get("conversation_id"):
            self.note("notify-waiter-skipped", reason="other-session", entry_id=entry_id)
            return "other-session"
        latest = self.latest_gemini_entry()
        if latest is None or entry_id != latest["id"] or entry_id <= int(cfg.get("floor_entry_id") or 0):
            self.note("notify-waiter-skipped", reason="entry-mismatch", entry_id=entry_id)
            return "entry-mismatch"
        job_id = self.make_job_id(cfg["conversation_id"], entry_id)
        existing = read_json(self.job_path(job_id))
        if isinstance(existing, dict) and existing.get("state") in ("queued", "running", "reviewed"):
            self.note("notify-waiter-skipped", reason="already-admitted", entry_id=entry_id)
            return "already-admitted"
        pre_step_idx = payload.get("stepIdx")
        if type(pre_step_idx) is not int or pre_step_idx < 0:
            self.note("notify-waiter-skipped", reason="bad-step", entry_id=entry_id)
            return "bad-step"
        tpath = payload.get("transcriptPath")
        if not isinstance(tpath, str) or not tpath or not Path(tpath).is_file():
            self.note("notify-waiter-skipped", reason="no-transcript", entry_id=entry_id)
            return "no-transcript"
        try:
            records = _parse_jsonl_lf(Path(tpath))
        except BridgeError:
            self.note("notify-waiter-skipped", reason="bad-transcript", entry_id=entry_id)
            return "bad-transcript"
        active_steps = _active_running_steps(records)
        if active_steps:
            self.note(
                "notify-waiter-skipped",
                reason="other-running-tasks",
                entry_id=entry_id,
                active_steps=[s.get("step_index") for s in active_steps[:5]],
            )
            return "other-running-tasks"
        token = {
            "version": 1,
            "token_id": secrets.token_hex(16),
            "conversation_id": cfg["conversation_id"],
            "entry_id": entry_id,
            "command": canonical_cmd,
            "cwd": str(cwd_resolved),
            "pre_step_idx": pre_step_idx,
            "armed_at": utc_now_iso(),
        }
        with FileLock(self.state / NOTIFY_WAITER_LOCK):
            atomic_json(self.notify_waiter_path(), token)
        self.note("notify-waiter-armed", entry_id=entry_id, conversation_id=cfg["conversation_id"])
        return "armed"

    def _verify_notify_waiter(
        self, cfg: dict[str, Any], payload: dict[str, Any], entry_id: int
    ) -> dict[str, Any] | None:
        token = read_json(self.notify_waiter_path())
        if not isinstance(token, dict):
            return None
        if token.get("conversation_id") != cfg.get("conversation_id"):
            return None
        if token.get("entry_id") != entry_id:
            return None
        pre_idx = token.get("pre_step_idx")
        expected_cmd = str(token.get("command") or "").strip()
        if type(pre_idx) is not int or pre_idx < 0 or not expected_cmd:
            return None
        tpath = payload.get("transcriptPath")
        if not isinstance(tpath, str) or not tpath or not Path(tpath).is_file():
            return None
        try:
            records = _parse_jsonl_lf(Path(tpath))
        except BridgeError:
            return None
        active = _active_running_steps_indexed(records)
        if len(active) != 1:
            return None
        step_pos, step = active[0]
        raw_cmd = step.get("command")
        direct_cmd_ok = False
        if isinstance(raw_cmd, str) and raw_cmd.strip():
            direct_cmd_ok = raw_cmd.strip() == expected_cmd
        else:
            step_lines = [ln.strip() for ln in str(step.get("content") or "").splitlines()]
            direct_cmd_ok = expected_cmd in step_lines
        direct_match = step.get("step_index") == pre_idx and direct_cmd_ok
        planner_match = _originating_waiter_command_match(records, step_pos, expected_cmd, pre_idx)
        if not (direct_match or planner_match):
            return None
        return token

    def _consume_notify_waiter(self, token_id: str) -> None:
        with FileLock(self.state / NOTIFY_WAITER_LOCK):
            cur = read_json(self.notify_waiter_path())
            if isinstance(cur, dict) and cur.get("token_id") == token_id:
                try:
                    self.notify_waiter_path().unlink()
                except FileNotFoundError:
                    pass

    def _spawn_worker(self, job_id: str) -> int | None:
        if self.worker_launcher is not None:
            return self.worker_launcher(job_id)
        log_path = self.job_dir(job_id) / "worker.log"
        log_path.parent.mkdir(parents=True, exist_ok=True)
        cmd = [
            sys.executable,
            "-B",
            str(Path(__file__).resolve()),
            "--root",
            str(self.root),
            "--state-dir",
            str(self.state),
            "worker",
            "--job",
            job_id,
        ]
        worker_env = dict(os.environ)
        worker_env["PWD"] = str(self.root)
        with open(log_path, "ab") as log_fh:
            proc = subprocess.Popen(
                cmd,
                cwd=str(self.root),
                env=worker_env,
                stdin=subprocess.DEVNULL,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                close_fds=True,
            )
            return proc.pid

    def hook(self, payload: dict[str, Any]) -> str:
        """Antigravity Stop hook: validate completion, create job, launch detached sandbox worker."""
        if not isinstance(payload, dict):
            return "bad-payload"
        cfg = self.load_config()
        if not cfg:
            return "unarmed"
        if not cfg.get("enabled"):
            self.note("skipped", reason="disabled")
            return "disabled"
        if cfg.get("root") != str(self.root):
            self.note("skipped", reason="root-mismatch")
            return "root-mismatch"
        if payload.get("agentId") or payload.get("agent_id"):
            return "subagent"
        if payload.get("conversationId") != cfg.get("conversation_id"):
            return "other-session"
        if payload.get("hookEventName") != "Stop" or payload.get("continuationActive") is not False:
            return "not-final-stop"
        if payload.get("terminationReason") != "NO_TOOL_CALL":
            return "abnormal-termination"
        cwd = payload.get("cwd")
        if not isinstance(cwd, str) or not cwd:
            return "other-project"
        try:
            cwd_resolved = Path(cwd).resolve()
        except OSError:
            return "other-project"
        if not cwd_resolved.is_relative_to(self.root):
            return "other-project"

        latest = self.latest_gemini_entry()
        if latest is None:
            self.note("skipped", reason="unreadable-exchange")
            return "unreadable-exchange"
        entry_id = int(latest["id"])
        if entry_id <= int(cfg.get("floor_entry_id") or 0):
            return "no-new-handoff"
        if latest.get("reply") != "yes":
            return "reply-not-requested"
        entry_sha256 = hashlib.sha256(latest["body"].encode("utf-8")).hexdigest()

        idle = payload.get("fullyIdle")
        if type(idle) is not bool:
            self.note("skipped", reason="missing-fully-idle")
            return "missing-fully-idle"
        waiter_token: dict[str, Any] | None = None
        if not idle:
            waiter_token = self._verify_notify_waiter(cfg, payload, entry_id)
            if waiter_token is None:
                self.note("deferred", reason="background-work", entry_id=entry_id)
                return "background-work"
        elif "transcriptPath" in payload:
            tpath = payload.get("transcriptPath")
            if not isinstance(tpath, str) or not tpath or not Path(tpath).is_file():
                self.note("deferred", reason="bad-transcript", entry_id=entry_id)
                return "bad-transcript"
            try:
                records = _parse_jsonl_lf(Path(tpath))
            except BridgeError:
                self.note("deferred", reason="bad-transcript", entry_id=entry_id)
                return "bad-transcript"
            active_steps = _active_running_steps(records)
            if active_steps:
                self.note(
                    "deferred",
                    reason="background-work",
                    entry_id=entry_id,
                    active_steps=[s.get("step_index") for s in active_steps[:5]],
                )
                return "background-work"

        job_id = self.make_job_id(cfg["conversation_id"], entry_id)
        with FileLock(self.state / BRIDGE_LOCK):
            latest_locked = self.latest_gemini_entry()
            if (
                latest_locked is None
                or int(latest_locked["id"]) != entry_id
                or latest_locked.get("reply") != "yes"
                or hashlib.sha256(latest_locked["body"].encode("utf-8")).hexdigest() != entry_sha256
            ):
                self.note("skipped", reason="exchange-changed", entry_id=entry_id)
                return "exchange-changed"

            existing = read_json(self.job_path(job_id))
            if isinstance(existing, dict) and existing.get("state") in (
                "queued",
                "running",
                "reviewed",
                "rejected",
            ):
                return "already-admitted"
            running = self.active_job()
            if running is not None:
                self.note("deferred", reason="active-round-in-progress", active_job=running.get("job_id"), entry_id=entry_id)
                return "round-busy"

            try:
                meta = parse_mode_header(latest_locked["body"])
            except BridgeError as err:
                jdir = self.job_dir(job_id)
                jdir.mkdir(parents=True, exist_ok=True)
                rejected_job = {
                    "job_id": job_id,
                    "conversation_id": cfg["conversation_id"],
                    "entry_id": entry_id,
                    "entry_sha256": entry_sha256,
                    "state": "rejected",
                    "error": str(err),
                    "created_at": utc_now_iso(),
                    "finished_at": utc_now_iso(),
                }
                with FileLock(self.job_lock_path(job_id)):
                    atomic_json(self.job_path(job_id), rejected_job)
                if waiter_token is not None:
                    self._consume_notify_waiter(waiter_token["token_id"])
                self.note("rejected", job_id=job_id, entry_id=entry_id, reason=str(err))
                return "rejected"

            jdir = self.job_dir(job_id)
            jdir.mkdir(parents=True, exist_ok=True)
            prompt_path = jdir / "prompt.md"
            prompt_md = build_prompt_markdown(
                root=self.root,
                entry_id=entry_id,
                meta=meta,
                handoff_body=latest_locked["body"],
            )
            prompt_path.write_text(prompt_md, encoding="utf-8")

            attempt = int(existing.get("attempt") or 0) + 1 if isinstance(existing, dict) else 1
            job = {
                "job_id": job_id,
                "conversation_id": cfg["conversation_id"],
                "entry_id": entry_id,
                "entry_sha256": entry_sha256,
                "attempt": attempt,
                "mode": meta["mode"],
                "audit_round": meta["audit_round"],
                "inner_round": meta["inner_round"],
                "blocking_history": meta["blocking_history"],
                "open_tickets": meta["open_tickets"],
                "model": cfg.get("model", DEFAULT_MODEL),
                "prompt_file": str(prompt_path),
                "state": "queued",
                "worker_pid": None,
                "gpt_entry_id": None,
                "blocking_count": None,
                "session_id": None,
                "reply_file": None,
                "created_at": utc_now_iso(),
            }
            with FileLock(self.job_lock_path(job_id)):
                atomic_json(self.job_path(job_id), job)
            if waiter_token is not None:
                self._consume_notify_waiter(waiter_token["token_id"])
            pid = self._spawn_worker(job_id)
            latest_job = self._record_spawned_pid(job_id, pid, attempt) or job
            self.note(
                "queued",
                job_id=job_id,
                entry_id=entry_id,
                mode=meta["mode"],
                attempt=attempt,
                worker_pid=latest_job.get("worker_pid"),
                notify_waiter=waiter_token is not None,
            )
            return "queued"

    def run_worker(self, job_id: str) -> dict[str, Any]:
        """Run Seatbelt-isolated GPT review and publish reply to `agent-exchange.md` outside Seatbelt."""
        jpath = self.job_path(job_id)
        with FileLock(self.job_lock_path(job_id)):
            job = read_json(jpath)
            if not isinstance(job, dict):
                raise BridgeError(f"job not found: {job_id}")
            if job.get("state") not in ("queued", "running"):
                raise BridgeError(f"job {job_id} is not runnable (state={job.get('state')!r})")
            attempt = int(job.get("attempt") or 1)
            job["state"] = "running"
            job["worker_pid"] = os.getpid()
            job["started_at"] = utc_now_iso()
            atomic_json(jpath, job)

        def _commit_terminal(updates: dict[str, Any]) -> dict[str, Any]:
            with FileLock(self.job_lock_path(job_id)):
                cur_job = read_json(jpath)
                if not isinstance(cur_job, dict):
                    return {**job, **updates}
                if int(cur_job.get("attempt") or 1) != attempt:
                    return cur_job
                cur_job.update(updates)
                atomic_json(jpath, cur_job)
                return cur_job

        entry_id = int(job["entry_id"])
        mode = str(job["mode"])
        model = str(job.get("model") or DEFAULT_MODEL)
        prompt_file = str(job["prompt_file"])
        title = f"RBR Review #{entry_id} ({mode})"
        cmd = [
            str(self.sandbox_bin),
            "ask",
            "--new",
            "--title",
            title,
            "-m",
            model,
            prompt_file,
        ]

        try:
            if self.sandbox_runner is not None:
                proc = self.sandbox_runner(cmd)
            else:
                run_env = dict(os.environ)
                run_env["PWD"] = str(self.root)
                proc = subprocess.run(
                    cmd,
                    cwd=str(self.root),
                    env=run_env,
                    capture_output=True,
                    text=True,
                )
        except Exception as err:
            final = _commit_terminal(
                {
                    "state": "failed",
                    "error": f"sandbox launch error: {err}",
                    "finished_at": utc_now_iso(),
                }
            )
            self.note("worker-failed", job_id=job_id, entry_id=entry_id, error=final.get("error"))
            return final

        session_id, reply_file, reply_body = _extract_sandbox_reply(proc.stdout or "")
        stderr_text = (proc.stderr or "").strip()
        common = {
            "session_id": session_id,
            "reply_file": reply_file,
            "returncode": proc.returncode,
        }

        if _AUTH_ERROR_RE.search(stderr_text) or _AUTH_ERROR_RE.search(proc.stdout or ""):
            final = _commit_terminal(
                {
                    **common,
                    "state": "auth_expired",
                    "error": "ChatGPT/OpenAI sign-in expired or revoked; run `./scripts/opencode-sandbox auth login`.",
                    "finished_at": utc_now_iso(),
                }
            )
            self.note("auth-expired", job_id=job_id, entry_id=entry_id, session_id=session_id)
            return final

        if proc.returncode != 0 or not reply_body:
            final = _commit_terminal(
                {
                    **common,
                    "state": "failed",
                    "error": (
                        f"sandbox exited with code {proc.returncode}"
                        + ("" if reply_body else " (empty reply)")
                    ),
                    "finished_at": utc_now_iso(),
                }
            )
            self.note("worker-failed", job_id=job_id, entry_id=entry_id, returncode=proc.returncode)
            return final

        # Post GPT's reply outside Seatbelt via locked exchange.py (retry once on receipt-only revision bump).
        safe_body = _sanitize_reply_for_exchange(reply_body, reply_file)
        posted: dict[str, int] | None = None
        last_err: str | None = None
        for _attempt in range(2):
            try:
                cur = exchange.Exchange(self.exchange_file)
                posted = exchange.post(
                    self.exchange_file,
                    self.history_file,
                    exchange.REVIEWER,
                    "no",
                    cur.revision,
                    safe_body,
                )
                break
            except exchange.Changed as err:
                last_err = str(err)
                continue
            except exchange.Rejected as err:
                last_err = str(err)
                break

        if posted is None:
            final = _commit_terminal(
                {
                    **common,
                    "state": "failed",
                    "error": f"could not post reply to agent-exchange.md: {last_err}",
                    "finished_at": utc_now_iso(),
                }
            )
            self.note("worker-post-failed", job_id=job_id, entry_id=entry_id, error=final.get("error"))
            return final

        blocking_count = _extract_blocking_count(reply_body, mode)
        final = _commit_terminal(
            {
                **common,
                "state": "reviewed",
                "gpt_entry_id": posted["id"],
                "blocking_count": blocking_count,
                "finished_at": utc_now_iso(),
            }
        )
        self.note(
            "reviewed",
            job_id=job_id,
            entry_id=entry_id,
            mode=mode,
            gpt_entry_id=posted["id"],
            blocking_count=blocking_count,
        )
        return final


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="One-way Antigravity review bridge for rbr")
    parser.add_argument("--root", default=str(ROOT))
    parser.add_argument("--state-dir", default=None)
    sub = parser.add_subparsers(dest="command", required=True)

    p_arm = sub.add_parser("arm")
    p_arm.add_argument("--session", required=True)
    p_arm.add_argument("--model", default=DEFAULT_MODEL)

    sub.add_parser("off")
    sub.add_parser("status")

    p_round = sub.add_parser("round")
    p_round.add_argument("--session", default=None)

    sub.add_parser("pre-tool")
    sub.add_parser("hook")

    p_worker = sub.add_parser("worker")
    p_worker.add_argument("--job", required=True)

    p_release = sub.add_parser("release")
    p_release.add_argument("--job", default=None)
    p_release.add_argument("--force", action="store_true")

    p_retry = sub.add_parser("retry")
    p_retry.add_argument("--job", required=True)

    args = parser.parse_args(argv)
    bridge = ReviewBridge(
        root=Path(args.root),
        state_dir=Path(args.state_dir) if args.state_dir else None,
    )

    try:
        if args.command == "pre-tool":
            raw = sys.stdin.read()
            payload = json.loads(raw) if raw.strip() else {}
            bridge.pre_tool(payload)
            print(json.dumps({"decision": "allow"}))
            return 0
        if args.command == "hook":
            raw = sys.stdin.read()
            payload = json.loads(raw) if raw.strip() else {}
            bridge.hook(payload)
            print(json.dumps({"decision": "allow"}))
            return 0
        if args.command == "arm":
            print(json.dumps(bridge.arm(args.session, model=args.model), indent=2))
            return 0
        if args.command == "off":
            print(json.dumps(bridge.off(), indent=2))
            return 0
        if args.command == "status":
            print(json.dumps(bridge.status(), indent=2))
            return 0
        if args.command == "round":
            print("\n".join(bridge.round_report(session_id=args.session)))
            return 0
        if args.command == "release":
            print(json.dumps(bridge.release(args.job, force=args.force), indent=2))
            return 0
        if args.command == "retry":
            print(json.dumps(bridge.retry(args.job), indent=2))
            return 0
        if args.command == "worker":
            res = bridge.run_worker(args.job)
            print(json.dumps(res, indent=2))
            return 0 if res.get("state") == "reviewed" else 1
    except Exception as err:
        if args.command in ("pre-tool", "hook"):
            try:
                bridge.note(f"{args.command}-error", error=str(err))
            except OSError:
                pass
            print(f"review-bridge: {err}", file=sys.stderr)
            print(json.dumps({"decision": "allow"}))
            return 0
        print(f"review-bridge: {err}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
