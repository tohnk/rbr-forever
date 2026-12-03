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
  paired `conversationId`, non-mixed camelCase schema, `fullyIdle=true` or exact one-shot
  notify-waiter token), binds the Stop strictly to the Antigravity transcript (`USER_INPUT` +
  `lastUserInput` or post-compaction `SYSTEM` `CHECKPOINT` + live waiter, `transcript_full.jsonl`
  cross-verification when truncated, standalone current-turn `scripts/exchange.py post` receipt
  matching locked revision/`seen_peer_id`/causal timestamps, and monotonic freshness across jobs),
  parses the required 2-mode state header (`mode`, `audit_round`, `inner_round`,
  `blocking_history`, `open_tickets`), writes a mode-scoped prompt under
  `out/review-bridge/jobs/<id>/prompt.md`, spawns a detached `worker` subprocess, and ALWAYS
  prints `{"decision": "allow"}`.
- `worker`: runs `./scripts/opencode-sandbox ask --new ...` (preserving macOS Seatbelt quarantine
  of `out/ref/rerbr/`), posts GPT's reply to `agent-exchange.md` *outside* Seatbelt via
  `scripts/exchange.py post --from gpt --reply no`, and marks `job.json` terminal (`reviewed`,
  `auth_expired`, or `failed`). Never wakes or prompts Neon.
"""

from __future__ import annotations

import argparse
import contextlib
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
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Iterator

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

_LEGACY_STOP_KEYS = frozenset({
    "session_id",
    "hook_event_name",
    "stop_hook_active",
    "background_tasks",
    "session_crons",
    "last_assistant_message",
    "agent_id",
})
_ADMITTED_JOB_STATES = frozenset({
    "queued",
    "running",
    "reviewed",
    "rejected",
    "failed",
    "auth_expired",
})
_SHELL_META_CHARS = frozenset(";|&$`><\n\r\0()")
_EXCHANGE_FORBIDDEN_META = frozenset(";|&$`>\n\r\0()")
_WAITER_FLAG_BOUNDS: dict[str, tuple[float, float]] = {
    "--poll": (1.0, 300.0),
    "--timeout": (1.0, 86400.0),
    "--wait-job-grace": (0.0, 3600.0),
    "--dead-grace": (0.0, 3600.0),
}
_ALLOWED_WAITER_FLAGS = frozenset({"--entry", *_WAITER_FLAG_BOUNDS})

_TRUNC_MARKER_RE = re.compile(r"\n<truncated (\d+) bytes>\n")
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
_CMD_EXIT_ZERO_RE = re.compile(r"^Command exited with code 0\.\r?$", re.M)
_CMD_COMPLETED_AT_RE = re.compile(r"^Completed At:\s*(\S+)\r?$", re.M)
_EXCHANGE_POST_RECEIPT_RE = re.compile(r"^posted id=(\d+) revision=(\d+) seen_peer_id=(\d+)$")
_BLOCKING_COUNT_RE = re.compile(r"(?im)^\s*(?:[-*]\s*)?\*{0,2}blocking_count\*{0,2}\s*:\s*(\d+)\b")
_CLEAN_VERDICT_RE = re.compile(
    r"(?im)^\s*(?:[-*]\s*)?(?:\*{1,2}|`)?REGRESSION_REVIEW\s*:\s*CLEAN(?:\*{1,2}|`)?(?:\s|$)"
)
_SESSION_ID_RE = re.compile(r"^session_id:\s*(\S+)\s*$", re.M)
_REPLY_FILE_RE = re.compile(r"^reply_file:\s*(.+?)\s*$", re.M)
_AUTH_ERROR_RE = re.compile(r"provider\.auth|sign-in has expired|revoked|Connect again", re.I)
_SCRUB_SECRET_RE = re.compile(
    r"(?i)\b(?:bearer|basic|token)\s+[A-Za-z0-9._~+/=-]{8,}"
    r"|\b(?:sk|pk|rk|ak|tr|or|key|tok|sess)[-_][A-Za-z0-9._~+/=-]{8,}"
    r"|[A-Za-z0-9_+=-]{32,}"
)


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
    # Skip leading blank lines and optional single fenced ```[text] header wrapper if present
    while idx < len(lines) and not lines[idx].strip():
        idx += 1
    in_fence = False
    if idx < len(lines) and re.fullmatch(r"```[A-Za-z0-9_-]*", lines[idx].strip()):
        in_fence = True
        idx += 1
    while idx < len(lines):
        line = lines[idx].strip()
        if not line:
            break
        if in_fence and line == "```":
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


def _parse_iso_seconds(text: str) -> float:
    dt = datetime.datetime.fromisoformat(text)
    if dt.tzinfo is None:
        raise ValueError(f"timestamp missing timezone: {text!r}")
    return dt.timestamp()


def _notify_waiter_identity(token: Any) -> tuple[Any, ...] | None:
    if not isinstance(token, dict):
        return None
    return (
        token.get("token_id"),
        token.get("conversation_id"),
        token.get("entry_id"),
        token.get("command"),
        token.get("cwd"),
        token.get("pre_step_idx"),
        token.get("last_user_turns"),
        token.get("last_user_step_index"),
        token.get("armed_at"),
    )


def parse_exchange_post_command(
    command: str | None, *, root: Path, cwd: Path | None = None
) -> dict[str, Any] | None:
    """Parse a standalone implementer handoff post command:
      `python3 [-B] scripts/exchange.py [--file agent-exchange.md] [--history ...] post --from gemini --reply yes|no --base-revision R [< <in-root-file>]`

    Fail-closed rules:
    - Rejects shell chaining/substitution/output-redirection metacharacters and heredocs (`<<`),
      permitting at most one `< <path>` stdin redirection resolving strictly inside `root`.
    - Requires a python3 executable, optional `-B`, `<root>/scripts/exchange.py`, optional `--file`
      resolving strictly to `<root>/agent-exchange.md`, optional `--history` inside `root`,
      subcommand `post`, `--from gemini`, `--reply yes|no`, and non-negative integer `--base-revision`.
    """
    if not isinstance(command, str) or not command.strip():
        return None
    if any(ch in _EXCHANGE_FORBIDDEN_META for ch in command):
        return None
    if "<<" in command or command.count("<") > 1:
        return None
    root_path = root.resolve()
    try:
        base_dir = cwd.resolve() if cwd is not None else root_path
    except OSError:
        return None
    if not base_dir.is_relative_to(root_path):
        return None
    if "<" in command:
        cmd_part, redir_part = command.split("<", 1)
        try:
            redir_tokens = shlex.split(redir_part)
        except ValueError:
            return None
        if len(redir_tokens) != 1 or redir_tokens[0].startswith("-"):
            return None
        try:
            if not (base_dir / redir_tokens[0]).resolve().is_relative_to(root_path):
                return None
        except OSError:
            return None
    else:
        cmd_part = command
    try:
        tokens = shlex.split(cmd_part)
    except ValueError:
        return None
    if len(tokens) < 4:
        return None
    exe_name = Path(tokens[0]).name
    if not (exe_name == "python3" or re.fullmatch(r"python3\.\d+", exe_name)):
        return None
    idx = 1
    if idx < len(tokens) and tokens[idx] == "-B":
        idx += 1
    if idx >= len(tokens) or tokens[idx].startswith("-"):
        return None
    try:
        script_path = (base_dir / tokens[idx]).resolve()
    except OSError:
        return None
    if script_path != (root_path / "scripts" / "exchange.py").resolve():
        return None
    idx += 1

    def consume_opt(allowed: set[str], seen: set[str]) -> tuple[str, str] | None:
        nonlocal idx
        tok = tokens[idx]
        if "=" in tok:
            flag, val = tok.split("=", 1)
            step = 1
        else:
            flag = tok
            if idx + 1 >= len(tokens):
                return None
            val = tokens[idx + 1]
            step = 2
        if flag not in allowed or flag in seen:
            return None
        seen.add(flag)
        idx += step
        return flag, val

    global_seen: set[str] = set()
    while idx < len(tokens) and tokens[idx].startswith("-"):
        parsed_opt = consume_opt({"--file", "--history"}, global_seen)
        if parsed_opt is None:
            return None
        flag, val = parsed_opt
        if not val:
            return None
        try:
            target = (base_dir / val).resolve()
        except OSError:
            return None
        if flag == "--file" and target != (root_path / "agent-exchange.md").resolve():
            return None
        if flag == "--history" and not target.is_relative_to(root_path):
            return None

    if idx >= len(tokens) or tokens[idx] != "post":
        return None
    idx += 1

    post_seen: set[str] = set()
    author: str | None = None
    reply: str | None = None
    base_rev: int | None = None
    while idx < len(tokens):
        if not tokens[idx].startswith("-"):
            return None
        parsed_opt = consume_opt({"--from", "--reply", "--base-revision"}, post_seen)
        if parsed_opt is None:
            return None
        flag, val = parsed_opt
        if flag == "--from":
            if val != exchange.IMPLEMENTER:
                return None
            author = val
        elif flag == "--reply":
            if val not in ("yes", "no"):
                return None
            reply = val
        elif flag == "--base-revision":
            if not val.isdigit():
                return None
            base_rev = int(val)
    if author is None or reply is None or base_rev is None:
        return None
    return {"author": author, "reply": reply, "base_revision": base_rev, "command": command.strip()}


def _is_user_turn_boundary(entry: dict[str, Any]) -> bool:
    return entry.get("type") == "USER_INPUT" or entry.get("source") in ("USER", "USER_EXPLICIT")


def _is_final_planner_response(entry: dict[str, Any]) -> bool:
    if entry.get("source") != "MODEL" or entry.get("type") != "PLANNER_RESPONSE":
        return False
    if entry.get("status") != "DONE":
        return False
    if entry.get("tool_calls"):
        return False
    return isinstance(entry.get("content"), str)


def _content_truncated(entry: dict[str, Any]) -> bool:
    trunc = entry.get("truncated_fields")
    return isinstance(trunc, list) and "content" in trunc


def _truncated_matches_full(compact_text: Any, full_text: Any) -> bool:
    """Strict content + exact UTF-8 omission-size correlation between compact and full transcript records."""
    if not isinstance(compact_text, str) or not isinstance(full_text, str) or not compact_text or not full_text:
        return False
    m = _TRUNC_MARKER_RE.search(compact_text)
    if not m:
        return False
    declared_bytes = int(m.group(1))
    if declared_bytes <= 0:
        return False
    prefix = compact_text[: m.start()]
    suffix = compact_text[m.end() :]
    if not prefix and not suffix:
        return False
    if not (full_text.startswith(prefix) and full_text.endswith(suffix)):
        return False
    if len(full_text) < len(prefix) + len(suffix):
        return False
    end_idx = len(full_text) - len(suffix) if suffix else len(full_text)
    mid = full_text[len(prefix) : end_idx]
    return len(mid.encode("utf-8")) == declared_bytes


def _load_raw_full_transcript(
    compact_path: Path | str, full_cache: dict[str, Any] | None = None
) -> tuple[str, list[dict[str, Any]] | None, BridgeError | None]:
    """Read sibling `transcript_full.jsonl` at most once per Stop into `full_cache`."""
    if full_cache is not None and "status" in full_cache:
        return full_cache["status"], full_cache.get("raw_records"), full_cache.get("error")
    path = Path(compact_path)
    full = path.with_name("transcript_full.jsonl")
    if full == path or not full.is_file():
        status, records, err = "missing", None, None
    else:
        try:
            records = _parse_jsonl_lf(full)
            status, err = "ok", None
        except BridgeError as parse_err:
            status, records, err = "error", None, parse_err
    if full_cache is not None:
        full_cache["status"] = status
        full_cache["raw_records"] = records
        full_cache["error"] = err
    return status, records, err


def _load_paired_full_transcript(
    compact_path: Path | str,
    compact: list[dict[str, Any]],
    full_cache: dict[str, Any] | None = None,
) -> list[dict[str, Any]] | None:
    """Load sibling `transcript_full.jsonl` when present, distinct, and length-matched to `compact`."""
    status, records, err = _load_raw_full_transcript(compact_path, full_cache)
    if status == "error":
        assert err is not None
        raise err
    if status != "ok" or records is None or len(records) != len(compact):
        return None
    return records


def _resolve_antigravity_step_content(
    compact_path: Path | str,
    compact: list[dict[str, Any]],
    step_pos: int,
    rec: dict[str, Any],
    full_cache: dict[str, Any] | None = None,
) -> str | None:
    """Return verified untruncated `content` for a compact transcript step, resolving truncated content
    strictly against the paired sibling `transcript_full.jsonl` record at `step_pos`."""
    content = rec.get("content")
    if not isinstance(content, str):
        return None
    if not _content_truncated(rec):
        return content
    full_records = _load_paired_full_transcript(compact_path, compact, full_cache)
    if full_records is None or step_pos >= len(full_records):
        return None
    full_rec = full_records[step_pos]
    if (
        full_rec.get("step_index") != rec.get("step_index")
        or full_rec.get("type") != rec.get("type")
        or full_rec.get("status") != rec.get("status")
        or not isinstance(rec.get("created_at"), str)
        or not rec.get("created_at")
        or full_rec.get("created_at") != rec.get("created_at")
        or _content_truncated(full_rec)
        or not _truncated_matches_full(content, full_rec.get("content", ""))
    ):
        return None
    return full_rec["content"]


def _background_task_header(content: Any) -> str:
    """Return the header portion of a GENERIC step strictly before any `Command output:` section."""
    if not isinstance(content, str):
        return ""
    return content.split("\nCommand output:", 1)[0].split("\r\nCommand output:", 1)[0]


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


def _parse_entry_id(val: Any) -> int | None:
    """Parse a positive integer exchange entry ID; invalid/corrupt values return None (unorderable)."""
    if isinstance(val, int) and not isinstance(val, bool):
        return val if val > 0 else None
    if isinstance(val, str):
        s = val.strip()
        if s.isascii() and s.isdigit() and len(s) <= 18:
            n = int(s)
            return n if n > 0 else None
    return None


_SANDBOX_STOP_GRACE_SECONDS = 25.0
_SANDBOX_KILL_WAIT_SECONDS = 5.0
_HANDLED_LAUNCHER_SIGNALS = frozenset({signal.SIGTERM, signal.SIGHUP, signal.SIGINT, signal.SIGQUIT})


def _is_graceful_launcher_exit(returncode: int | None) -> bool:
    """Return True iff the sandbox launcher exited normally or via a signal handled by its teardown."""
    if returncode is None:
        return False
    if returncode >= 0:
        return True
    return (-returncode) in _HANDLED_LAUNCHER_SIGNALS


def _sandbox_teardown_unverified(job: dict[str, Any]) -> bool:
    """Return True when a running job may have started a sandbox whose graceful teardown was not confirmed.

    Once a worker begins launching `opencode-sandbox` (or in legacy `running` job records lacking
    `sandbox_launch_started`), an abrupt worker crash leaves no proof that the sandbox launcher exited
    gracefully instead of crashing and stranding separately-grouped `serve`/`run` sessions holding
    `HOST_STATE_DIR/.migrate.lock`.
    """
    if job.get("state") != "running":
        return False
    if job.get("sandbox_pid") is not None:
        return True
    return job.get("sandbox_launch_started") is not False


class _WorkerSignalTermination(BaseException):
    """Raised on SIGTERM/SIGHUP/SIGQUIT so worker teardown stops `opencode-sandbox` and commits `job.json`."""

    def __init__(self, signum: int) -> None:
        super().__init__(f"worker terminated by signal {signum}")
        self.signum = signum


_TERM_SIG_STATE: dict[str, Any] = {
    "defer_depth": 0,
    "pending_sig": None,
    "pending_int": False,
    "unwinding": False,
}


@contextlib.contextmanager
def _defer_termination_signals() -> Iterator[None]:
    """Defer termination/interrupt signals across critical spawn, teardown, and job-commit sections."""
    if threading.current_thread() is not threading.main_thread():
        yield
        return
    _TERM_SIG_STATE["defer_depth"] += 1
    try:
        yield
    finally:
        _TERM_SIG_STATE["defer_depth"] -= 1
    if _TERM_SIG_STATE["defer_depth"] == 0 and not _TERM_SIG_STATE["unwinding"]:
        if _TERM_SIG_STATE["pending_sig"] is not None:
            _TERM_SIG_STATE["unwinding"] = True
            raise _WorkerSignalTermination(_TERM_SIG_STATE["pending_sig"])
        if _TERM_SIG_STATE["pending_int"]:
            _TERM_SIG_STATE["pending_int"] = False
            _TERM_SIG_STATE["unwinding"] = True
            raise KeyboardInterrupt


@contextlib.contextmanager
def _handle_termination_signals() -> Iterator[None]:
    """Ensure SIGTERM/SIGHUP/SIGINT/SIGQUIT unwind worker child-teardown and terminal job commit."""
    if threading.current_thread() is not threading.main_thread():
        yield
        return
    prev_handlers: dict[int, Any] = {}

    def _on_signal(signum: int, _frame: Any) -> None:
        if signum == signal.SIGINT:
            if _TERM_SIG_STATE["defer_depth"] > 0 or _TERM_SIG_STATE["unwinding"]:
                _TERM_SIG_STATE["pending_int"] = True
                return
            _TERM_SIG_STATE["unwinding"] = True
            prev_int = prev_handlers.get(signal.SIGINT, signal.default_int_handler)
            if callable(prev_int):
                prev_int(signum, _frame)
            raise KeyboardInterrupt
        if _TERM_SIG_STATE["pending_sig"] is None:
            _TERM_SIG_STATE["pending_sig"] = signum
        if _TERM_SIG_STATE["defer_depth"] > 0 or _TERM_SIG_STATE["unwinding"]:
            return
        _TERM_SIG_STATE["unwinding"] = True
        raise _WorkerSignalTermination(signum)

    setattr(_on_signal, "_rbr_worker_sig_handler", True)
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT, signal.SIGQUIT):
        prev = signal.getsignal(sig)
        if prev == signal.SIG_IGN or getattr(prev, "_rbr_worker_sig_handler", False):
            continue
        prev_handlers[sig] = prev
        signal.signal(sig, _on_signal)
    if not prev_handlers:
        yield
        return
    _TERM_SIG_STATE["defer_depth"] = 0
    _TERM_SIG_STATE["pending_sig"] = None
    _TERM_SIG_STATE["pending_int"] = False
    _TERM_SIG_STATE["unwinding"] = False
    caught_sig: int | None = None
    pending_int_at_exit = False
    try:
        yield
    except _WorkerSignalTermination as exc:
        caught_sig = exc.signum
    finally:
        if caught_sig is None and _TERM_SIG_STATE["pending_sig"] is not None:
            caught_sig = _TERM_SIG_STATE["pending_sig"]
        if caught_sig is None and _TERM_SIG_STATE["pending_int"]:
            pending_int_at_exit = True
        _TERM_SIG_STATE["defer_depth"] = 0
        _TERM_SIG_STATE["pending_sig"] = None
        _TERM_SIG_STATE["pending_int"] = False
        _TERM_SIG_STATE["unwinding"] = False
        for sig, prev in prev_handlers.items():
            signal.signal(sig, prev)
    if caught_sig is not None:
        prev_disp = prev_handlers.get(caught_sig, signal.SIG_DFL)
        if prev_disp in (signal.SIG_DFL, None):
            signal.signal(caught_sig, signal.SIG_DFL)
            os.kill(os.getpid(), caught_sig)
        elif callable(prev_disp):
            prev_disp(caught_sig, None)
        raise SystemExit(128 + caught_sig)
    if pending_int_at_exit:
        raise KeyboardInterrupt


def _pgid_alive(pgid: int) -> bool:
    if not isinstance(pgid, int) or isinstance(pgid, bool) or pgid <= 0 or pgid == os.getpgrp():
        return False
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except OSError:
        return False


def _stop_sandbox_process_group(
    proc: subprocess.Popen[Any],
    *,
    grace_seconds: float | None = None,
    kill_wait_seconds: float | None = None,
) -> bool:
    """Stop `opencode-sandbox ask` gracefully via SIGTERM+SIGCONT first so it tears down its
    separately-grouped `opencode serve` and `opencode run` children and releases LOCK_SH.

    Returns True ONLY if the launcher and its process group exited without needing a SIGKILL
    fallback (and without exiting via SIGKILL). Returns False if SIGKILL escalation was needed
    or processes remained, because separately-grouped child sessions may still be running.
    """
    grace = _SANDBOX_STOP_GRACE_SECONDS if grace_seconds is None else max(0.0, float(grace_seconds))
    kill_wait = _SANDBOX_KILL_WAIT_SECONDS if kill_wait_seconds is None else max(0.0, float(kill_wait_seconds))
    pgid = getattr(proc, "pid", 0) or 0
    can_killpg = isinstance(pgid, int) and not isinstance(pgid, bool) and pgid > 0 and pgid != os.getpgrp()

    if proc.poll() is not None and not (can_killpg and _pgid_alive(pgid)):
        return _is_graceful_launcher_exit(proc.returncode)

    if can_killpg:
        try:
            os.killpg(pgid, signal.SIGTERM)
            try:
                os.killpg(pgid, signal.SIGCONT)
            except OSError:
                pass
        except OSError:
            if proc.poll() is None:
                try:
                    proc.terminate()
                except OSError:
                    pass
    elif proc.poll() is None:
        try:
            proc.terminate()
        except OSError:
            pass

    deadline = time.monotonic() + grace
    if proc.poll() is None:
        try:
            proc.wait(timeout=max(0.0, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            pass
    while proc.poll() is not None and can_killpg and _pgid_alive(pgid) and time.monotonic() < deadline:
        time.sleep(0.02)

    if proc.poll() is not None and not (can_killpg and _pgid_alive(pgid)):
        return _is_graceful_launcher_exit(proc.returncode)

    if can_killpg:
        try:
            os.killpg(pgid, signal.SIGKILL)
        except OSError:
            if proc.poll() is None:
                try:
                    proc.kill()
                except OSError:
                    pass
    elif proc.poll() is None:
        try:
            proc.kill()
        except OSError:
            pass

    kill_deadline = time.monotonic() + kill_wait
    if proc.poll() is None:
        try:
            proc.wait(timeout=max(0.0, kill_deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            pass
    while can_killpg and _pgid_alive(pgid) and time.monotonic() < kill_deadline:
        time.sleep(0.02)
    return False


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


def _step_text_with_full_fallback(
    records: list[dict[str, Any]],
    pos: int,
    rec: dict[str, Any],
    *,
    compact_path: Path | str | None = None,
    full_cache: dict[str, Any] | None = None,
) -> str:
    if compact_path is not None and _content_truncated(rec):
        try:
            resolved = _resolve_antigravity_step_content(compact_path, records, pos, rec, full_cache)
            if isinstance(resolved, str):
                return resolved
        except BridgeError:
            pass
    return str(rec.get("content") or "")


def _active_running_steps_indexed(
    records: list[dict[str, Any]],
    *,
    compact_path: Path | str | None = None,
    full_cache: dict[str, Any] | None = None,
) -> list[tuple[int, dict[str, Any]]]:
    """Return `(pos, step)` for all RUNNING transcript steps whose background task ID has not completed."""
    active: list[tuple[int, dict[str, Any]]] = []
    for idx, rec in enumerate(records):
        if rec.get("status") != "RUNNING":
            continue
        content = _step_text_with_full_fallback(
            records, idx, rec, compact_path=compact_path, full_cache=full_cache
        )
        tm = _TASK_ID_RE.search(content)
        if tm:
            tid = tm.group(1)
            timer_m = _ONE_SHOT_TIMER_DESC_RE.search(content)
            timer_prompt = timer_m.group(1).strip() if timer_m else None
            done = False
            for later_pos in range(idx + 1, len(records)):
                later = records[later_pos]
                if later.get("type") == "SYSTEM_MESSAGE":
                    later_content = _step_text_with_full_fallback(
                        records, later_pos, later, compact_path=compact_path, full_cache=full_cache
                    )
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


def _active_running_steps(
    records: list[dict[str, Any]],
    *,
    compact_path: Path | str | None = None,
    full_cache: dict[str, Any] | None = None,
) -> list[dict[str, Any]]:
    """Return all RUNNING transcript steps whose background task ID has not completed."""
    return [
        rec
        for _idx, rec in _active_running_steps_indexed(
            records, compact_path=compact_path, full_cache=full_cache
        )
    ]


def _originating_waiter_command_match(
    records: list[dict[str, Any]],
    step_pos: int,
    last_u_idx: int,
    expected_cmd: str,
    pre_step_idx: int | None = None,
) -> bool:
    """Return True if the originating completed MODEL PLANNER_RESPONSE for `records[step_pos]`
    invoked a `run_command` whose stripped CommandLine equals `expected_cmd` (and, when
    `pre_step_idx` is supplied, satisfies `planner_step <= pre_step_idx <= running_step`)."""
    if not expected_cmd:
        return False
    run_step = records[step_pos].get("step_index")
    for p in range(step_pos - 1, last_u_idx, -1):
        prev = records[p]
        ptype = prev.get("type")
        if ptype in ("SYSTEM_MESSAGE", "CHECKPOINT", "GENERIC"):
            continue
        if ptype == "PLANNER_RESPONSE" and prev.get("source") == "MODEL" and prev.get("status") == "DONE":
            if pre_step_idx is not None:
                p_step = prev.get("step_index")
                if (
                    type(pre_step_idx) is not int
                    or type(p_step) is not int
                    or type(run_step) is not int
                    or not (p_step <= pre_step_idx <= run_step)
                ):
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


def _originating_exchange_post_call(
    compact: list[dict[str, Any]],
    step_pos: int,
    last_u_idx: int,
    root: Path | None,
    cwd: Path | None = None,
) -> tuple[Any, str, dict[str, Any]] | None:
    """Correlate a current-turn `GENERIC` tool-result step at `step_pos` to its sole originating
    completed standalone `PLANNER_RESPONSE` `run_command` invoking `scripts/exchange.py post --from gemini ...`."""
    if root is None or step_pos <= last_u_idx:
        return None
    for nxt in range(step_pos + 1, len(compact)):
        ntype = compact[nxt].get("type")
        if ntype in ("SYSTEM_MESSAGE", "CHECKPOINT"):
            continue
        if ntype == "GENERIC":
            return None
        break
    for p in range(step_pos - 1, last_u_idx, -1):
        rec = compact[p]
        rtype = rec.get("type")
        if rtype in ("SYSTEM_MESSAGE", "CHECKPOINT"):
            continue
        if rtype == "GENERIC":
            return None
        if rtype == "PLANNER_RESPONSE" and rec.get("source") == "MODEL":
            if rec.get("status") != "DONE":
                return None
            p_created = rec.get("created_at")
            if not isinstance(p_created, str) or not p_created.strip():
                return None
            tcs = rec.get("tool_calls")
            if not isinstance(tcs, list) or len(tcs) != 1:
                return None
            tc = tcs[0]
            if not isinstance(tc, dict) or tc.get("name") != "run_command":
                return None
            args = tc.get("args")
            if not isinstance(args, dict):
                return None
            cmd = _unwrap_tool_arg_str(args.get("CommandLine"))
            parsed = parse_exchange_post_command(cmd, root=root, cwd=cwd) if cmd else None
            if parsed is None:
                return None
            return rec.get("step_index"), p_created, parsed
        return None
    return None


def _extract_antigravity_post_receipt(
    compact_path: Path | str,
    compact: list[dict[str, Any]],
    step_pos: int,
    rec: dict[str, Any],
    full_cache: dict[str, Any] | None = None,
    allow_full_fallback: bool = True,
) -> dict[str, Any] | None:
    """Extract a verified standalone `exchange.py post` receipt from a completed `GENERIC` step."""
    if rec.get("type") != "GENERIC" or rec.get("status") != "DONE":
        return None
    created_at = rec.get("created_at")
    if not isinstance(created_at, str) or not created_at.strip():
        return None
    if not allow_full_fallback and _content_truncated(rec):
        return None
    content = _resolve_antigravity_step_content(compact_path, compact, step_pos, rec, full_cache)
    if not isinstance(content, str):
        return None
    if not _CMD_EXIT_ZERO_RE.search(content):
        return None
    if "\nCommand output:\n" in content:
        out_body = content.split("\nCommand output:\n", 1)[1].strip()
    elif "\r\nCommand output:\r\n" in content:
        out_body = content.split("\r\nCommand output:\r\n", 1)[1].strip()
    else:
        return None
    rm = _EXCHANGE_POST_RECEIPT_RE.fullmatch(out_body)
    if not rm:
        return None
    comp_matches = _CMD_COMPLETED_AT_RE.findall(content)
    if not comp_matches:
        return None
    completed_at = comp_matches[-1].strip()
    if not completed_at:
        return None
    return {
        "id": int(rm.group(1)),
        "revision": int(rm.group(2)),
        "seen_peer_id": int(rm.group(3)),
        "step_index": rec.get("step_index"),
        "pos": step_pos,
        "created_at": created_at,
        "completed_at": completed_at,
    }


def _is_waiter_command_for_entry(
    cmd: Any,
    entry_id: int,
    root: Path | None,
    *,
    cwd: Path | None = None,
    planner_step: Any = None,
    step_index: Any = None,
    trusted_launches: tuple[dict[str, Any], ...] = (),
) -> str | None:
    if root is None or not isinstance(cmd, str) or not cmd.strip():
        return None
    stripped = cmd.strip()
    parsed = parse_notify_waiter_command(stripped, root=root, cwd=cwd)
    if parsed is not None and parsed[0] == entry_id:
        return parsed[1]
    for tl in trusted_launches:
        if tl.get("entry_id") != entry_id or tl.get("command") != stripped:
            continue
        pre_step = tl.get("pre_step_idx")
        if (
            type(pre_step) is not int
            or type(planner_step) is not int
            or type(step_index) is not int
            or not (planner_step <= pre_step <= step_index)
        ):
            continue
        parsed_t = parse_notify_waiter_command(stripped, root=root, cwd=tl.get("cwd"))
        if parsed_t is not None and parsed_t[0] == entry_id:
            return parsed_t[1]
    return None


def _has_completed_notify_waiter_for_entry(
    compact_path: Path | str,
    compact: list[dict[str, Any]],
    post_pos: int,
    tail_idx: int,
    entry_id: int,
    *,
    root: Path | None,
    cwd: Path | None = None,
    full_cache: dict[str, Any] | None = None,
    trusted_launches: tuple[dict[str, Any], ...] = (),
) -> bool:
    """Return True if a canonical `review_waiter.py --entry <entry_id>` launched in `(post_pos, tail_idx)`
    already completed before `tail_idx` (prevents post-waiter wakeup turns from performing first capture)."""
    if root is None:
        return False
    pos = post_pos + 1
    while pos < tail_idx:
        rec = compact[pos]
        if (
            rec.get("type") != "PLANNER_RESPONSE"
            or rec.get("source") != "MODEL"
            or rec.get("status") != "DONE"
        ):
            pos += 1
            continue
        tcs = rec.get("tool_calls")
        if not isinstance(tcs, list) or not tcs:
            pos += 1
            continue
        run_cmds: list[str] = []
        for tc in tcs:
            if isinstance(tc, dict) and tc.get("name") == "run_command" and isinstance(tc.get("args"), dict):
                cmd = _unwrap_tool_arg_str(tc["args"].get("CommandLine"))
                if isinstance(cmd, str) and cmd.strip():
                    run_cmds.append(cmd.strip())
        batch_generics: list[tuple[int, dict[str, Any]]] = []
        scan = pos + 1
        while scan < tail_idx:
            srec = compact[scan]
            stype = srec.get("type")
            if stype in ("SYSTEM_MESSAGE", "CHECKPOINT"):
                scan += 1
                continue
            if stype == "GENERIC":
                batch_generics.append((scan, srec))
                scan += 1
                continue
            break
        if run_cmds and batch_generics:
            all_done = len(batch_generics) == len(tcs) and all(g.get("status") == "DONE" for _, g in batch_generics)
            p_step = rec.get("step_index")
            for g_pos, g_rec in batch_generics:
                g_step = g_rec.get("step_index")
                waiter_cmds: list[str] = []
                for cmd in run_cmds:
                    matched = _is_waiter_command_for_entry(
                        cmd,
                        entry_id,
                        root,
                        cwd=cwd,
                        planner_step=p_step,
                        step_index=g_step,
                        trusted_launches=trusted_launches,
                    )
                    if matched is not None:
                        waiter_cmds.append(matched)
                if not waiter_cmds:
                    continue
                if all_done:
                    return True
                if g_rec.get("status") == "RUNNING":
                    resolved = _resolve_antigravity_step_content(compact_path, compact, g_pos, g_rec, full_cache)
                    if isinstance(resolved, str):
                        content = resolved
                        resolved_from_full = True
                    else:
                        content = g_rec.get("content") if isinstance(g_rec.get("content"), str) else ""
                        resolved_from_full = False
                    header = _background_task_header(content)
                    tm = _TASK_ID_RE.search(header)
                    if not tm:
                        continue
                    desc_lines = [
                        line.split(":", 1)[1].strip()
                        for line in header.splitlines()
                        if line.startswith("Task Description:")
                    ]
                    standalone_batch = len(tcs) == 1 and len(batch_generics) == 1
                    if desc_lines:
                        if not any(d in waiter_cmds for d in desc_lines):
                            continue
                    elif not (standalone_batch and _content_truncated(g_rec) and not resolved_from_full):
                        continue
                    tid = tm.group(1)
                    for later_pos in range(g_pos + 1, tail_idx):
                        later = compact[later_pos]
                        if later.get("type") != "SYSTEM_MESSAGE":
                            continue
                        ltext = _resolve_antigravity_step_content(compact_path, compact, later_pos, later, full_cache)
                        if not isinstance(ltext, str):
                            ltext = str(later.get("content") or "")
                        m = _COMPLETED_TASK_RE.match(ltext)
                        if m and m.group(1) == m.group(2) == tid:
                            return True
        pos = scan
    return False


def _scan_antigravity_post_receipts(
    compact_path: Path | str,
    compact: list[dict[str, Any]],
    last_u_idx: int,
    tail_idx: int,
    *,
    root: Path | None = None,
    full_cache: dict[str, Any] | None = None,
    cwd: Path | None = None,
    trusted_waiter_launches: tuple[dict[str, Any], ...] = (),
) -> list[dict[str, Any]]:
    """Scan an Antigravity transcript for verified standalone `scripts/exchange.py post` receipts."""
    receipts: list[dict[str, Any]] = []
    if root is not None:
        for pos in range(last_u_idx + 1, tail_idx):
            rec = compact[pos]
            if rec.get("type") != "GENERIC" or rec.get("status") != "DONE":
                continue
            origin = _originating_exchange_post_call(compact, pos, last_u_idx, root, cwd=cwd)
            if origin is None:
                continue
            planner_step, planner_created_at, parsed = origin
            r = _extract_antigravity_post_receipt(compact_path, compact, pos, rec, full_cache, allow_full_fallback=True)
            if r is None:
                continue
            if parsed["base_revision"] + 1 != r["revision"]:
                continue
            r["in_current_turn"] = True
            r["planner_step_index"] = planner_step
            r["planner_created_at"] = planner_created_at
            r["base_revision"] = parsed["base_revision"]
            r["reply"] = parsed["reply"]
            r["completed_waiter_before_tail"] = _has_completed_notify_waiter_for_entry(
                compact_path,
                compact,
                pos,
                tail_idx,
                r["id"],
                root=root,
                cwd=cwd,
                full_cache=full_cache,
                trusted_launches=trusted_waiter_launches,
            )
            receipts.append(r)
    for pos in range(0, last_u_idx):
        rec = compact[pos]
        if rec.get("type") != "GENERIC" or rec.get("status") != "DONE":
            continue
        r = _extract_antigravity_post_receipt(compact_path, compact, pos, rec, full_cache=None, allow_full_fallback=False)
        if r is not None:
            r["in_current_turn"] = False
            receipts.append(r)
    return receipts


def _antigravity_user_input_matches(
    transcript_content: Any, expected_user_input: Any, *, truncated: bool = False
) -> bool:
    """Verify Stop `lastUserInput` matches the transcript's last USER_INPUT content."""
    if not isinstance(transcript_content, str) or not isinstance(expected_user_input, str) or not expected_user_input:
        return False
    if not truncated:
        if transcript_content == expected_user_input:
            return True
        wrapped = f"<USER_REQUEST>\n{expected_user_input}\n</USER_REQUEST>"
        return transcript_content == wrapped or transcript_content.startswith(wrapped + "\n<")
    if _truncated_matches_full(transcript_content, expected_user_input):
        return True
    if not transcript_content.startswith("<USER_REQUEST>\n"):
        return False
    match = _TRUNC_MARKER_RE.search(transcript_content)
    if not match:
        return False
    declared_bytes = int(match.group(1))
    if declared_bytes <= 0:
        return False
    pre = transcript_content[len("<USER_REQUEST>\n") : match.start()]
    suf = transcript_content[match.end() :]
    if not pre or not expected_user_input.startswith(pre):
        return False
    end_tag = "\n</USER_REQUEST>"
    if end_tag not in suf:
        return False
    inner_suf = suf.split(end_tag, 1)[0]
    if inner_suf and not expected_user_input.endswith(inner_suf):
        return False
    if len(expected_user_input) < len(pre) + len(inner_suf):
        return False
    end_idx = len(expected_user_input) - len(inner_suf) if inner_suf else len(expected_user_input)
    mid = expected_user_input[len(pre) : end_idx]
    return len(mid.encode("utf-8")) == declared_bytes


def _verify_antigravity_user_input(
    compact_path: Path | str,
    compact: list[dict[str, Any]],
    last_u_idx: int,
    user_turns: int,
    expected_user_input: str,
    *,
    label: str = "Stop",
    full_cache: dict[str, Any] | None = None,
) -> None:
    """Verify `last_user` matches `expected_user_input`, resolving truncated prompts strictly via `transcript_full.jsonl`."""
    last_user = compact[last_u_idx]
    u_content = last_user.get("content")
    if not isinstance(u_content, str):
        raise BridgeError(f"Antigravity transcript last USER_INPUT has no content to match {label} lastUserInput")
    truncated = _content_truncated(last_user)
    if _antigravity_user_input_matches(u_content, expected_user_input, truncated=truncated):
        return
    if truncated:
        full_records = _load_paired_full_transcript(compact_path, compact, full_cache)
        if full_records is not None:
            full_user_indices = [i for i, r in enumerate(full_records) if _is_user_turn_boundary(r)]
            full_last_user = full_records[last_u_idx]
            if (
                len(full_user_indices) == user_turns
                and full_user_indices
                and full_user_indices[-1] == last_u_idx
                and not _content_truncated(full_last_user)
                and last_user.get("step_index") == full_last_user.get("step_index")
                and isinstance(last_user.get("created_at"), str)
                and bool(last_user.get("created_at"))
                and last_user.get("created_at") == full_last_user.get("created_at")
                and _truncated_matches_full(u_content, full_last_user.get("content", ""))
                and _antigravity_user_input_matches(full_last_user["content"], expected_user_input, truncated=False)
            ):
                return
    raise BridgeError(f"Antigravity transcript last USER_INPUT does not match {label} lastUserInput")


def _find_verified_compaction_checkpoint(
    compact: list[dict[str, Any]], last_u_idx: int, tail_idx: int
) -> tuple[int, dict[str, Any]] | None:
    """Locate the latest verified SYSTEM compaction CHECKPOINT strictly inside `(last_u_idx, tail_idx)`."""
    if not (0 <= last_u_idx < tail_idx < len(compact)):
        return None
    last_user = compact[last_u_idx]
    tail = compact[tail_idx]
    u_content = last_user.get("content")
    if not isinstance(u_content, str) or not u_content.strip():
        return None
    u_ts = last_user.get("created_at")
    t_ts = tail.get("created_at")
    if not (isinstance(u_ts, str) and u_ts.strip() and isinstance(t_ts, str) and t_ts.strip()):
        return None
    try:
        u_sec = _parse_iso_seconds(u_ts)
        t_sec = _parse_iso_seconds(t_ts)
    except ValueError:
        return None
    if u_sec > t_sec:
        return None
    u_step = last_user.get("step_index")
    t_step = tail.get("step_index")
    if type(u_step) is not int or type(t_step) is not int or not (u_step < t_step):
        return None
    for idx in range(tail_idx - 1, last_u_idx, -1):
        rec = compact[idx]
        if rec.get("type") != "CHECKPOINT" or rec.get("source") != "SYSTEM":
            continue
        if rec.get("status") != "DONE":
            return None
        content = rec.get("content")
        if not isinstance(content, str) or not content.strip():
            return None
        cp_step = rec.get("step_index")
        if type(cp_step) is not int or not (u_step < cp_step < t_step):
            return None
        cp_ts = rec.get("created_at")
        if not isinstance(cp_ts, str) or not cp_ts.strip():
            return None
        try:
            cp_sec = _parse_iso_seconds(cp_ts)
        except ValueError:
            return None
        if not (u_sec <= cp_sec <= t_sec):
            return None
        return idx, rec
    return None


def _extract_antigravity_response_with_meta(
    transcript_path: str | Path,
    *,
    expected_user_input: Any = None,
    require_user_input: bool = True,
    allow_compaction_fallback: bool = True,
    root: Path | None = None,
    cwd: Path | None = None,
    preloaded_compact: list[dict[str, Any]] | None = None,
    full_cache: dict[str, Any] | None = None,
    trusted_waiter_launches: tuple[dict[str, Any], ...] = (),
) -> tuple[str, dict[str, Any]]:
    """Read and cross-verify the final assistant PLANNER_RESPONSE and turn-binding metadata."""
    if not isinstance(transcript_path, (str, Path)) or not str(transcript_path):
        raise BridgeError("Antigravity completion event has no transcriptPath")
    path = Path(transcript_path)
    if preloaded_compact is not None:
        compact = preloaded_compact
    else:
        if not path.is_file():
            raise BridgeError(f"Antigravity transcript file not found: {path}")
        compact = _parse_jsonl_lf(path)
    if not compact:
        raise BridgeError(f"Antigravity transcript is empty: {path}")
    user_indices = [i for i, r in enumerate(compact) if _is_user_turn_boundary(r)]
    if not user_indices or user_indices[-1] >= len(compact) - 1:
        raise BridgeError("Antigravity transcript has no USER_INPUT turn boundary before the final response")
    last_u_idx = user_indices[-1]
    last_user = compact[last_u_idx]
    tail_idx = len(compact) - 1
    tail = compact[tail_idx]
    if not _is_final_planner_response(tail):
        raise BridgeError("Antigravity transcript tail is not a completed final PLANNER_RESPONSE without tool calls")

    compact_turns = len(user_indices)
    if full_cache is None:
        full_cache = {}
    compaction_cp: tuple[int, dict[str, Any]] | None = None
    turn_binding = "none"
    if expected_user_input is not None and not isinstance(expected_user_input, str):
        raise BridgeError("Antigravity Stop event has invalid lastUserInput to bind the final turn")
    if isinstance(expected_user_input, str) and expected_user_input:
        _verify_antigravity_user_input(
            path, compact, last_u_idx, compact_turns, expected_user_input, label="Stop", full_cache=full_cache
        )
        turn_binding = "lastUserInput"
    elif require_user_input:
        if allow_compaction_fallback:
            compaction_cp = _find_verified_compaction_checkpoint(compact, last_u_idx, tail_idx)
        if compaction_cp is None:
            raise BridgeError("Antigravity Stop event has no lastUserInput to bind the final turn")
        turn_binding = "post-compaction-checkpoint"

    tail_truncated = _content_truncated(tail)
    content = tail["content"]

    if tail_truncated:
        full_status, full_records, full_err = _load_raw_full_transcript(path, full_cache)
        if full_status == "missing":
            raise BridgeError(
                "Antigravity transcript final response is truncated and no matching transcript_full.jsonl is available"
            )
        if full_status == "error":
            assert full_err is not None
            raise full_err
        assert full_records is not None
        full_user_indices = [i for i, r in enumerate(full_records) if _is_user_turn_boundary(r)]
        full_tail = full_records[-1] if full_records else None
        full_last_user = full_records[full_user_indices[-1]] if full_user_indices else None

        same_meta = (
            full_tail is not None
            and full_last_user is not None
            and len(full_records) == len(compact)
            and len(full_user_indices) == compact_turns
            and full_user_indices[-1] == last_u_idx
            and _is_final_planner_response(full_tail)
            and not _content_truncated(full_tail)
            and not _content_truncated(full_last_user)
            and tail.get("step_index") == full_tail.get("step_index")
            and last_user.get("step_index") == full_last_user.get("step_index")
            and isinstance(tail.get("created_at"), str)
            and bool(tail.get("created_at"))
            and tail.get("created_at") == full_tail.get("created_at")
            and last_user.get("created_at") == full_last_user.get("created_at")
        )
        user_text_ok = False
        if same_meta and isinstance(last_user.get("content"), str) and isinstance(full_last_user.get("content"), str):
            if _content_truncated(last_user):
                user_text_ok = _truncated_matches_full(last_user["content"], full_last_user["content"])
            else:
                user_text_ok = last_user["content"] == full_last_user["content"]
            if user_text_ok and isinstance(expected_user_input, str) and expected_user_input:
                user_text_ok = _antigravity_user_input_matches(
                    full_last_user["content"], expected_user_input, truncated=False
                )
        cp_ok = True
        if compaction_cp is not None:
            cp_idx, cp_rec = compaction_cp
            full_cp_match = (
                _find_verified_compaction_checkpoint(full_records, last_u_idx, tail_idx) if same_meta else None
            )
            full_cp = (
                full_cp_match[1] if full_cp_match is not None and full_cp_match[0] == cp_idx else None
            )
            cp_ok = (
                full_cp is not None
                and not _content_truncated(full_cp)
                and cp_rec.get("step_index") == full_cp.get("step_index")
                and cp_rec.get("created_at") == full_cp.get("created_at")
                and (
                    _truncated_matches_full(cp_rec["content"], full_cp["content"])
                    if _content_truncated(cp_rec)
                    else cp_rec["content"] == full_cp["content"]
                )
            )
        resp_text_ok = same_meta and _truncated_matches_full(tail["content"], full_tail["content"])
        if not (same_meta and user_text_ok and resp_text_ok and cp_ok):
            raise BridgeError(
                "Antigravity compact transcript response is truncated and transcript_full.jsonl does not match the current final turn"
            )
        content = full_tail["content"]

    post_receipts = _scan_antigravity_post_receipts(
        path,
        compact,
        last_u_idx,
        tail_idx,
        root=root,
        full_cache=full_cache,
        cwd=cwd,
        trusted_waiter_launches=trusted_waiter_launches,
    )
    meta: dict[str, Any] = {
        "step_index": tail.get("step_index"),
        "created_at": tail.get("created_at"),
        "user_turns": compact_turns,
        "last_user_step_index": last_user.get("step_index"),
        "last_user_created_at": last_user.get("created_at"),
        "transcript_len": len(compact),
        "tail_pos": tail_idx,
        "post_receipts": post_receipts,
        "response_sha256": hashlib.sha256(content.encode("utf-8")).hexdigest(),
        "turn_binding": turn_binding,
    }
    if compaction_cp is not None:
        meta["checkpoint_step_index"] = compaction_cp[1].get("step_index")
        meta["checkpoint_created_at"] = compaction_cp[1].get("created_at")
    return content, meta


def _mode_instructions(meta: dict[str, Any]) -> str:
    mode = meta["mode"]
    if mode == "AUDIT_TRIAGE":
        return (
            "USER-AUTHORIZED MODE: `AUDIT_TRIAGE` (Read-Only Triage + Scoped Discovery)\n"
            f"- Audit round: {meta['audit_round']} (open_tickets: {meta['open_tickets']}).\n"
            "- Part 1 (Triage): Independently verify each candidate ticket in Neon's handoff below and "
            "classify it strictly as `Confirmed`, `Refined` (real defect, corrected root cause), "
            "or `False positive` (include concrete disproof).\n"
            "- Part 2 (Scoped Discovery): Run a single bounded read-only sweep STRICTLY within the "
            "handoff's stated audit scope (files/domain checklist — never whole-repo) for missed "
            "High/Medium or small Low-Objective defects. Report any verified additions under distinct "
            "IDs (`G<round>-1`, `G<round>-2`, ...) with exact `file:line`, binary VA or violated "
            "invariant, and concrete repro/probe (no speculative hypotheses).\n"
            "- Apply the Original-Game Domain Relevance Filter and Stage A/B policy (`reviewer-workflow.md` §4-5): "
            "park synthetic/out-of-domain or out-of-scope notes in a brief `Deferred` list."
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


def _scrub_diagnostic(text: str, max_chars: int = 400) -> str:
    cleaned = _SCRUB_SECRET_RE.sub("[redacted]", text.strip())
    if len(cleaned) > max_chars:
        return cleaned[-max_chars:]
    return cleaned


def _extract_sandbox_reply(stdout: str) -> tuple[str | None, str | None, str]:
    """Parse `scripts/opencode-sandbox ask` output -> (session_id, reply_file, reply_body).

    Matches `session_id:` and `reply_file:` strictly in the header before the delimiter.
    """
    marker_re = re.compile(r"^--- reply ---\r?$", re.M)
    matches = list(marker_re.finditer(stdout))
    if matches:
        # Use the header preceding the first standalone delimiter line, or if multiple delimiters appear
        # (e.g., from an uncleaned tool_summary), locate the delimiter that immediately follows the header block.
        m = matches[0]
        header = stdout[: m.start()]
        body = stdout[m.end() :].strip()
    else:
        header = stdout
        body = ""
    session_m = _SESSION_ID_RE.search(header)
    reply_file_m = _REPLY_FILE_RE.search(header)
    return (
        session_m.group(1) if session_m else None,
        reply_file_m.group(1) if reply_file_m else None,
        body,
    )


def _sanitize_reply_for_exchange(reply_body: str, reply_file: str | None) -> str:
    """Normalize line endings, neutralize raw exchange markers (including line 1), and enforce byte budget."""
    normalized = reply_body.replace("\r\n", "\n").replace("\r", "\n").strip()
    # Use non-whitespace Markdown quote prefix `> ` so exchange.post()'s `body.strip()` never un-neutralizes line 1.
    safe = exchange.MARKER.sub(lambda m: "> " + m.group(0), normalized)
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
    best_pos = -1
    best_val: int | None = None
    for m in _BLOCKING_COUNT_RE.finditer(reply_body):
        if m.start() >= best_pos:
            best_pos = m.start()
            best_val = int(m.group(1))
    for m in _CLEAN_VERDICT_RE.finditer(reply_body):
        if m.start() >= best_pos:
            best_pos = m.start()
            best_val = 0
    return best_val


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

    def _read_exchange(self) -> exchange.Exchange | None:
        try:
            return exchange.Exchange(self.exchange_file)
        except Exception:
            return None

    def latest_gemini_entry(self) -> dict[str, Any] | None:
        cur = self._read_exchange()
        return cur.entries[exchange.IMPLEMENTER] if cur is not None else None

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

    def incomplete_teardown_job(self) -> dict[str, Any] | None:
        for job in self.all_jobs():
            if job.get("teardown_incomplete") is True:
                return job
        return None

    def release(self, job_id: str | None = None, *, force: bool = False) -> dict[str, Any]:
        """Release a wedged queued/running job when no unverified sandbox teardown remains, or
        force-release / clear an incomplete-teardown latch with force=True."""
        with FileLock(self.state / BRIDGE_LOCK):
            if job_id:
                target = read_json(self.job_path(job_id))
                if not isinstance(target, dict):
                    raise BridgeError(f"job not found: {job_id}")
            else:
                target = self.active_job() or self.incomplete_teardown_job()
                if target is None:
                    raise BridgeError("no active queued/running job to release")
            tid = str(target.get("job_id") or "")
            if not tid:
                raise BridgeError("target job missing job_id")
            with FileLock(self.job_lock_path(tid)):
                cur = read_json(self.job_path(tid))
                if not isinstance(cur, dict):
                    raise BridgeError(f"job disappeared: {tid}")
                wpid = cur.get("worker_pid")
                spid = cur.get("sandbox_pid")
                if cur.get("state") not in ("queued", "running"):
                    if cur.get("teardown_incomplete") is True:
                        if not force:
                            raise BridgeError(
                                f"job {tid} ended with incomplete sandbox teardown (child serve/run sessions "
                                "may still be running); verify processes exited and pass --force to clear"
                            )
                        cur["teardown_incomplete"] = False
                        cur["released_at"] = utc_now_iso()
                        atomic_json(self.job_path(tid), cur)
                        self.note(
                            "released",
                            job_id=tid,
                            entry_id=cur.get("entry_id"),
                            worker_pid=wpid,
                            sandbox_pid=spid,
                            forced=force,
                            cleared_teardown_incomplete=True,
                        )
                    return cur
                worker_alive = bool(wpid) and self.alive_checker(wpid)
                sandbox_alive = bool(spid) and self.alive_checker(spid)
                teardown_unverified = _sandbox_teardown_unverified(cur)
                if (worker_alive or sandbox_alive or teardown_unverified) and not force:
                    if worker_alive:
                        raise BridgeError(
                            f"worker PID {wpid} for job {tid} is still alive; wait for it or pass --force"
                        )
                    if sandbox_alive:
                        raise BridgeError(
                            f"sandbox launcher PID {spid} for job {tid} is still alive after worker exit; "
                            "wait for it or pass --force"
                        )
                    launcher_desc = f"sandbox launcher PID {spid}" if spid else "a sandbox launch"
                    raise BridgeError(
                        f"worker PID {wpid} for job {tid} exited while {launcher_desc} was active; "
                        "graceful teardown of child serve/run sessions could not be verified — "
                        "verify processes exited and pass --force to release"
                    )
                cur["state"] = "failed"
                if worker_alive:
                    cur["error"] = f"released: forced while worker PID {wpid} was alive"
                elif sandbox_alive:
                    cur["error"] = f"released: forced while sandbox launcher PID {spid} was alive"
                elif teardown_unverified:
                    launcher_desc = f"sandbox launcher PID {spid}" if spid else "sandbox launch"
                    cur["error"] = (
                        f"released: forced after unverified sandbox teardown "
                        f"(worker PID {wpid} exited while {launcher_desc} was active)"
                    )
                else:
                    cur["error"] = f"released: worker PID {wpid} exited before marking job terminal"
                cur["sandbox_pid"] = None
                cur["sandbox_launch_started"] = False
                cur.pop("teardown_incomplete", None)
                now_iso = utc_now_iso()
                cur["finished_at"] = now_iso
                cur["released_at"] = now_iso
                atomic_json(self.job_path(tid), cur)
            self.note(
                "released",
                job_id=tid,
                entry_id=cur.get("entry_id"),
                worker_pid=wpid,
                sandbox_pid=spid,
                forced=force,
                teardown_unverified=teardown_unverified,
            )
            return cur

    def _mark_spawn_failed(self, job_id: str, expected_attempt: int, err: Exception) -> None:
        with FileLock(self.job_lock_path(job_id)):
            cur = read_json(self.job_path(job_id))
            if not isinstance(cur, dict):
                return
            if cur.get("state") == "queued" and int(cur.get("attempt") or 1) == expected_attempt:
                cur["state"] = "failed"
                cur["worker_pid"] = None
                cur["sandbox_pid"] = None
                cur["sandbox_launch_started"] = False
                cur["error"] = f"failed to spawn worker: {err}"
                cur["finished_at"] = utc_now_iso()
                atomic_json(self.job_path(job_id), cur)

    def retry(self, job_id: str, *, force: bool = False) -> dict[str, Any]:
        """Re-dispatch a failed or auth_expired job without requiring a new exchange handoff."""
        with FileLock(self.state / BRIDGE_LOCK):
            running = self.active_job()
            if running is not None:
                raise BridgeError(
                    f"active job {running.get('job_id')} is still in progress (state={running.get('state')}); "
                    "wait for it or run `release` if its worker exited"
                )
            other_incomplete = [
                j
                for j in self.all_jobs()
                if j.get("teardown_incomplete") is True and j.get("job_id") != job_id
            ]
            if other_incomplete:
                inc_id = other_incomplete[0].get("job_id")
                raise BridgeError(
                    f"job {inc_id} ended with incomplete sandbox teardown (child serve/run sessions "
                    "may still be running); verify processes exited and run `release --force` before retrying"
                )
            with FileLock(self.job_lock_path(job_id)):
                cur = read_json(self.job_path(job_id))
                if not isinstance(cur, dict):
                    raise BridgeError(f"job not found: {job_id}")
                state = cur.get("state")
                if state not in ("failed", "auth_expired"):
                    raise BridgeError(f"job {job_id} is in state={state!r}; only failed/auth_expired jobs can be retried")
                if cur.get("teardown_incomplete") is True and not force:
                    raise BridgeError(
                        f"job {job_id} ended with incomplete sandbox teardown (child serve/run sessions "
                        "may still be running); verify processes exited and pass --force to retry"
                    )
                prompt_file = Path(str(cur.get("prompt_file") or ""))
                if not prompt_file.is_file():
                    raise BridgeError(f"prompt file missing for job {job_id}: {prompt_file}")
                new_attempt = int(cur.get("attempt") or 1) + 1
                cur["state"] = "queued"
                cur["attempt"] = new_attempt
                cur["worker_pid"] = None
                cur["sandbox_pid"] = None
                cur["sandbox_launch_started"] = False
                cur["error"] = None
                cur.pop("error_kind", None)
                cur.pop("stderr_tail", None)
                cur.pop("teardown_incomplete", None)
                cur["returncode"] = None
                cur["started_at"] = None
                cur["finished_at"] = None
                cur["retried_at"] = utc_now_iso()
                atomic_json(self.job_path(job_id), cur)
            try:
                pid = self._spawn_worker(job_id, attempt=new_attempt)
            except Exception as err:
                self._mark_spawn_failed(job_id, new_attempt, err)
                self.note(
                    "worker-spawn-failed",
                    job_id=job_id,
                    entry_id=cur.get("entry_id"),
                    attempt=new_attempt,
                    error=str(err),
                )
                raise BridgeError(f"failed to spawn worker for job {job_id}: {err}") from err
            latest = self._record_spawned_pid(job_id, pid, new_attempt) or cur
            self.note(
                "retried",
                job_id=job_id,
                entry_id=latest.get("entry_id"),
                attempt=new_attempt,
                worker_pid=latest.get("worker_pid"),
                forced=force,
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
        active_sandbox_alive: bool | None = None
        active_teardown_unverified: bool | None = None
        if active is not None:
            wpid = active.get("worker_pid")
            spid = active.get("sandbox_pid")
            active_alive = self.alive_checker(wpid) if wpid else False
            active_sandbox_alive = self.alive_checker(spid) if spid else False
            active_teardown_unverified = _sandbox_teardown_unverified(active)
        return {
            "config": cfg,
            "exchange": ex_status,
            "active_job": active,
            "active_worker_alive": active_alive,
            "active_sandbox_alive": active_sandbox_alive,
            "active_teardown_unverified": active_teardown_unverified,
            "incomplete_teardown_job": self.incomplete_teardown_job(),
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
        ordered_jobs = [(eid, j) for j in jobs if (eid := _parse_entry_id(j.get("entry_id"))) is not None]
        latest: dict[str, Any] | None = None
        if ordered_jobs:
            _, latest = max(ordered_jobs, key=lambda pair: (pair[0], str(pair[1].get("created_at") or "")))
        else:
            latest = self.active_job()
        if latest is not None:
            extra = ""
            if latest.get("state") in ("queued", "running"):
                wpid = latest.get("worker_pid")
                spid = latest.get("sandbox_pid")
                alive = bool(wpid) and self.alive_checker(wpid)
                sb_alive = bool(spid) and self.alive_checker(spid)
                if alive:
                    extra = " worker_alive=True"
                elif sb_alive:
                    extra = f" worker_alive=False sandbox_alive=True (sandbox launcher PID {spid} still running)"
                elif _sandbox_teardown_unverified(latest):
                    extra = (
                        " worker_alive=False sandbox_alive=False teardown_unverified=True "
                        "(verify serve/run exited; run `release --force`)"
                    )
                else:
                    extra = " worker_alive=False (wedged: run `release`)"
            elif latest.get("teardown_incomplete") is True:
                extra = " teardown_incomplete=True (verify processes exited; run `release --force` or `retry --force`)"
            lines.append(
                f"latest_job: id={latest.get('job_id')} entry={latest.get('entry_id')} "
                f"mode={latest.get('mode')} state={latest.get('state')} "
                f"gpt_entry_id={latest.get('gpt_entry_id')} blocking_count={latest.get('blocking_count')}{extra}"
            )
        else:
            lines.append("latest_job: none")
        inc_job = self.incomplete_teardown_job()
        if inc_job is not None and (latest is None or inc_job.get("job_id") != latest.get("job_id")):
            lines.append(
                f"incomplete_teardown_job: id={inc_job.get('job_id')} entry={inc_job.get('entry_id')} "
                "(verify processes exited; run `release --force`)"
            )
        return lines

    def pre_tool(self, payload: dict[str, Any]) -> str:
        """Antigravity PreToolUse hook: arm one-shot notify-waiter token only on canonical waiter command."""
        if not isinstance(payload, dict):
            return "ignored"
        mixed = _LEGACY_STOP_KEYS & set(payload)
        if mixed:
            raise BridgeError(
                f"ambiguous mixed Antigravity and legacy PreToolUse payload fields: {', '.join(sorted(mixed))}"
            )
        if payload.get("hookEventName") != "PreToolUse":
            return "ignored"
        if payload.get("agentId"):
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
        if isinstance(existing, dict) and existing.get("state") in _ADMITTED_JOB_STATES:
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
        user_indices = [i for i, r in enumerate(records) if _is_user_turn_boundary(r)]
        if not user_indices or type(records[user_indices[-1]].get("step_index")) is not int:
            self.note("notify-waiter-skipped", reason="no-user-turn", entry_id=entry_id)
            return "no-user-turn"
        last_user = records[user_indices[-1]]
        full_cache: dict[str, Any] = {}
        active_steps = _active_running_steps(records, compact_path=Path(tpath), full_cache=full_cache)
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
            "last_user_turns": len(user_indices),
            "last_user_step_index": last_user["step_index"],
            "armed_at": utc_now_iso(),
        }
        with FileLock(self.state / NOTIFY_WAITER_LOCK):
            atomic_json(self.notify_waiter_path(), token)
        self.note(
            "notify-waiter-armed",
            entry_id=entry_id,
            conversation_id=cfg["conversation_id"],
            pre_step_idx=pre_step_idx,
            command=canonical_cmd,
            cwd=str(cwd_resolved),
        )
        return "armed"

    def _trusted_waiter_launches(self, cfg: dict[str, Any]) -> tuple[dict[str, Any], ...]:
        """Collect validated PreToolUse waiter launches for this pairing (supports relative child-dir launches)."""
        conv_id = cfg.get("conversation_id")
        candidates: list[dict[str, Any]] = []
        armed = read_json(self.notify_waiter_path())
        if isinstance(armed, dict):
            candidates.append(armed)
        ev_file = self.state / EVENTS_FILE
        if ev_file.is_file():
            try:
                for line in ev_file.read_text(encoding="utf-8").splitlines()[-200:]:
                    try:
                        rec = json.loads(line)
                    except ValueError:
                        continue
                    if isinstance(rec, dict) and rec.get("event") == "notify-waiter-armed":
                        candidates.append(rec)
            except OSError:
                pass
        launches: list[dict[str, Any]] = []
        seen: set[tuple[Any, ...]] = set()
        for cand in candidates:
            if cand.get("conversation_id") != conv_id:
                continue
            eid = cand.get("entry_id")
            pre_step = cand.get("pre_step_idx")
            cmd = cand.get("command")
            raw_cwd = cand.get("cwd")
            if type(eid) is not int or type(pre_step) is not int or pre_step < 0 or not isinstance(cmd, str):
                continue
            if not isinstance(raw_cwd, str) or not raw_cwd:
                continue
            try:
                cwd_resolved = Path(raw_cwd).resolve()
            except OSError:
                continue
            if not cwd_resolved.is_relative_to(self.root):
                continue
            parsed = parse_notify_waiter_command(cmd, root=self.root, cwd=cwd_resolved)
            if parsed is None or parsed[0] != eid:
                continue
            key_tuple = (eid, pre_step, parsed[1], str(cwd_resolved))
            if key_tuple in seen:
                continue
            seen.add(key_tuple)
            launches.append(
                {
                    "entry_id": eid,
                    "pre_step_idx": pre_step,
                    "command": parsed[1],
                    "cwd": cwd_resolved,
                }
            )
        return tuple(launches)

    def _matches_notify_waiter(self, token: dict[str, Any]) -> bool:
        expected = _notify_waiter_identity(token)
        if expected is None:
            return False
        cur = read_json(self.notify_waiter_path())
        return _notify_waiter_identity(cur) == expected

    def _verify_notify_waiter(
        self,
        cfg: dict[str, Any],
        payload: dict[str, Any],
        entry_id: int,
        *,
        compact: list[dict[str, Any]],
        full_cache: dict[str, Any] | None = None,
    ) -> tuple[dict[str, Any], tuple[int, int, int, int, int, int]] | None:
        """Fail-closed verification at Stop (fullyIdle=False) that the ONLY active background task
        is the exact one-shot notify-waiter armed by PreToolUse in the current user turn."""
        token = read_json(self.notify_waiter_path())
        if not isinstance(token, dict):
            return None
        if token.get("conversation_id") != cfg.get("conversation_id"):
            return None
        if token.get("entry_id") != entry_id or entry_id <= int(cfg.get("floor_entry_id") or 0):
            return None
        armed_cwd = token.get("cwd")
        if not isinstance(armed_cwd, str) or not armed_cwd:
            return None
        try:
            armed_cwd_resolved = Path(armed_cwd).resolve()
        except OSError:
            return None
        if not armed_cwd_resolved.is_relative_to(self.root):
            return None
        parsed = parse_notify_waiter_command(token.get("command"), root=self.root, cwd=armed_cwd_resolved)
        if parsed is None or parsed[0] != entry_id:
            return None
        expected_cmd = parsed[1]

        user_indices = [i for i, r in enumerate(compact) if _is_user_turn_boundary(r)]
        if not user_indices:
            return None
        last_u_idx = user_indices[-1]
        user_turns = len(user_indices)
        last_user = compact[last_u_idx]
        if (
            type(token.get("last_user_turns")) is not int
            or type(token.get("last_user_step_index")) is not int
            or type(last_user.get("step_index")) is not int
            or user_turns != token["last_user_turns"]
            or last_user["step_index"] != token["last_user_step_index"]
        ):
            return None
        tpath = payload.get("transcriptPath")
        if not isinstance(tpath, str) or not tpath:
            return None
        active = _active_running_steps_indexed(compact, compact_path=Path(tpath), full_cache=full_cache)
        if len(active) != 1:
            return None
        step_pos, running = active[0]
        if step_pos <= last_u_idx or step_pos >= len(compact) - 1:
            return None
        if running.get("type") != "GENERIC":
            return None
        pre_idx = token.get("pre_step_idx")
        run_idx = running.get("step_index")
        if type(pre_idx) is not int or pre_idx < 0 or type(run_idx) is not int or run_idx < pre_idx:
            return None
        tail_step = compact[-1].get("step_index")
        if type(tail_step) is not int or tail_step <= run_idx:
            return None
        if not _originating_waiter_command_match(compact, step_pos, last_u_idx, expected_cmd, pre_step_idx=pre_idx):
            return None
        try:
            content = _resolve_antigravity_step_content(tpath, compact, step_pos, running, full_cache)
        except BridgeError:
            return None
        if not isinstance(content, str):
            return None
        header = _background_task_header(content)
        expected_line = f"Task Description: {expected_cmd}"
        if not _TASK_ID_RE.search(header) or expected_line not in header.splitlines():
            return None
        turn_tuple = (user_turns, last_user["step_index"], pre_idx, run_idx, len(compact), tail_step)
        return token, turn_tuple

    def _consume_notify_waiter(self, expected_identity: tuple[Any, ...] | None) -> bool:
        if expected_identity is None:
            return False
        with FileLock(self.state / NOTIFY_WAITER_LOCK):
            cur = read_json(self.notify_waiter_path())
            if _notify_waiter_identity(cur) != expected_identity:
                return False
            try:
                self.notify_waiter_path().unlink()
            except FileNotFoundError:
                return False
            return True

    def _check_turn_entry_binding(
        self,
        entry: dict[str, Any],
        meta: dict[str, Any],
        *,
        current_revision: int | None = None,
    ) -> None:
        """Bind an Antigravity Stop turn to the selected exchange entry by BOTH wall-clock window
        `[last_user_created_at, created_at]` AND a verified current-turn standalone `scripts/exchange.py post`
        invocation+receipt pair matching locked publication identity and monotonic timestamps."""
        if not isinstance(meta, dict):
            raise BridgeError("Antigravity capture is missing turn metadata")
        updated_str = entry.get("updated")
        resp_str = meta.get("created_at")
        user_str = meta.get("last_user_created_at")
        if not (
            isinstance(updated_str, str)
            and updated_str
            and isinstance(resp_str, str)
            and resp_str
            and isinstance(user_str, str)
            and user_str
        ):
            raise BridgeError(
                "Antigravity turn-entry binding requires valid entry updated, user created_at, and response created_at timestamps"
            )
        try:
            u_floor = _parse_iso_seconds(updated_str)
            resp_sec = _parse_iso_seconds(resp_str)
            user_sec = _parse_iso_seconds(user_str)
        except ValueError as err:
            raise BridgeError(f"unparseable timestamp during Antigravity turn-entry binding: {err}") from err
        has_seconds = bool(re.search(r"T\d\d:\d\d:\d\d", updated_str))
        u_ceil = u_floor + (1.0 if has_seconds else 60.0)
        if resp_sec < u_floor:
            raise BridgeError(
                f"Antigravity transcript response ({resp_str}) predates handoff #{entry['id']} ({updated_str}); "
                "refusing to attach an earlier response to a newer handoff"
            )
        if u_ceil < user_sec:
            raise BridgeError(
                f"Handoff #{entry['id']} ({updated_str}) predates the current Antigravity turn ({user_str}); "
                "refusing to attach an unrelated later-turn response"
            )
        receipts = meta.get("post_receipts")
        if not isinstance(receipts, list):
            raise BridgeError("Antigravity capture is missing verified exchange.py post receipt inventory")
        cur_matches = [
            r for r in receipts if isinstance(r, dict) and r.get("id") == entry["id"] and r.get("in_current_turn")
        ]
        if not cur_matches:
            prior_matches = [
                r
                for r in receipts
                if isinstance(r, dict) and r.get("id") == entry["id"] and not r.get("in_current_turn")
            ]
            if prior_matches:
                raise BridgeError(
                    f"Handoff #{entry['id']} was posted in an earlier Antigravity turn "
                    f"(step {prior_matches[-1].get('step_index')}); refusing to attach a later turn's response"
                )
            raise BridgeError(
                f"Current Antigravity turn has no verified exit-0 exchange.py post receipt for handoff #{entry['id']}; "
                "refusing to attach a pre-post or unrelated turn response"
            )
        rec = cur_matches[-1]
        if rec.get("completed_waiter_before_tail"):
            raise BridgeError(
                f"Refusing first capture of handoff #{entry['id']} from a post-waiter wakeup turn; "
                "the original handoff Stop was not captured"
            )
        if current_revision is not None and rec.get("revision") != current_revision:
            raise BridgeError(
                f"Exchange post receipt revision ({rec.get('revision')}) for handoff #{entry['id']} disagrees with "
                f"locked exchange revision ({current_revision})"
            )
        if rec.get("seen_peer_id") != entry.get("seen"):
            raise BridgeError(
                f"Exchange post receipt seen_peer_id ({rec.get('seen_peer_id')}) for handoff #{entry['id']} disagrees with "
                f"locked entry seen_peer_id ({entry.get('seen')})"
            )
        if rec.get("reply") != entry.get("reply"):
            raise BridgeError(
                f"Exchange post receipt reply ({rec.get('reply')!r}) for handoff #{entry['id']} disagrees with "
                f"locked entry reply ({entry.get('reply')!r})"
            )
        r_created_s = rec.get("created_at")
        r_completed_s = rec.get("completed_at")
        if not (
            isinstance(r_created_s, str)
            and r_created_s.strip()
            and isinstance(r_completed_s, str)
            and r_completed_s.strip()
        ):
            raise BridgeError(
                f"Verified exchange.py post receipt for handoff #{entry['id']} lacks explicit created_at/completed_at timestamps"
            )
        try:
            r_created_sec = _parse_iso_seconds(r_created_s)
            r_completed_sec = _parse_iso_seconds(r_completed_s)
        except ValueError as err:
            raise BridgeError(f"unparseable receipt timestamp during Antigravity turn-entry binding: {err}") from err
        p_created_s = rec.get("planner_created_at")
        if not (isinstance(p_created_s, str) and p_created_s.strip()):
            raise BridgeError(
                f"Verified exchange.py post invocation for handoff #{entry['id']} lacks planner created_at timestamp"
            )
        try:
            p_created_sec = _parse_iso_seconds(p_created_s)
        except ValueError as err:
            raise BridgeError(f"unparseable planner timestamp during Antigravity turn-entry binding: {err}") from err
        if p_created_sec < user_sec or p_created_sec > r_created_sec or p_created_sec > resp_sec:
            raise BridgeError(
                f"Exchange post planner timestamp ({p_created_s}) for handoff #{entry['id']} violates causal order "
                f"[{user_str} <= planner <= {r_created_s} <= {resp_str}]"
            )
        if r_created_sec > r_completed_sec:
            raise BridgeError(
                f"Exchange post receipt for handoff #{entry['id']} has reversed timestamps "
                f"(created_at={r_created_s} > completed_at={r_completed_s})"
            )
        if r_completed_sec < u_floor or r_created_sec > u_ceil:
            raise BridgeError(
                f"Exchange post receipt for handoff #{entry['id']} ({r_created_s}..{r_completed_s}) does not match "
                f"entry publication minute ({updated_str})"
            )
        if r_created_sec < user_sec or r_completed_sec < user_sec:
            raise BridgeError(
                f"Exchange post receipt for handoff #{entry['id']} ({r_created_s}..{r_completed_s}) predates current turn ({user_str})"
            )
        if r_completed_sec > resp_sec:
            raise BridgeError(
                f"Antigravity transcript response ({resp_str}) predates handoff #{entry['id']} post completion ({r_completed_s}); "
                "refusing to attach a pre-post response"
            )
        meta["entry_updated"] = updated_str
        meta["post_step_index"] = rec.get("step_index")

    def _check_transcript_freshness(
        self, conversation_id: str, entry_id: int, meta: dict[str, Any]
    ) -> None:
        """Reject replaying a stale Antigravity transcript from an earlier captured handoff."""
        step_idx = meta.get("step_index")
        t_len = meta.get("transcript_len")
        created_at = meta.get("created_at")
        resp_sha = meta.get("response_sha256")
        for prior in self.all_jobs():
            if prior.get("conversation_id") != conversation_id:
                continue
            prior_entry_id = _parse_entry_id(prior.get("entry_id"))
            if prior_entry_id is None or prior_entry_id >= entry_id:
                continue
            pmeta = prior.get("antigravity_transcript")
            if not isinstance(pmeta, dict):
                continue
            p_step = pmeta.get("step_index")
            p_len = pmeta.get("transcript_len")
            p_created = pmeta.get("created_at")
            if type(step_idx) is int and type(p_step) is int and step_idx <= p_step:
                raise BridgeError(
                    f"Antigravity transcript step_index {step_idx} did not advance past handoff #{prior_entry_id}'s {p_step}"
                )
            if (
                not (type(step_idx) is int and type(p_step) is int)
                and type(t_len) is int
                and type(p_len) is int
                and t_len <= p_len
                and (not created_at or not p_created or created_at <= p_created)
            ):
                raise BridgeError(
                    f"Antigravity transcript did not advance past handoff #{prior_entry_id} (stale transcript replay refused)"
                )
            if (
                created_at
                and p_created
                and created_at == p_created
                and resp_sha
                and pmeta.get("response_sha256") == resp_sha
            ):
                raise BridgeError(
                    f"Antigravity transcript repeats handoff #{prior_entry_id}'s response timestamp and digest"
                )

    def _spawn_worker(self, job_id: str, *, attempt: int | None = None) -> int | None:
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
        if attempt is not None:
            cmd.extend(["--attempt", str(attempt)])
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
        """Antigravity Stop hook: validate completion, transcript & post receipt binding, create job, launch worker."""
        if not isinstance(payload, dict):
            return "bad-payload"
        mixed = _LEGACY_STOP_KEYS & set(payload)
        if mixed:
            raise BridgeError(
                f"ambiguous mixed Antigravity and legacy Stop payload fields: {', '.join(sorted(mixed))}"
            )
        cfg = self.load_config()
        if not cfg:
            return "unarmed"
        if not cfg.get("enabled"):
            self.note("skipped", reason="disabled")
            return "disabled"
        if cfg.get("root") != str(self.root):
            self.note("skipped", reason="root-mismatch")
            return "root-mismatch"
        if payload.get("agentId"):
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

        job_id = self.make_job_id(cfg["conversation_id"], entry_id)
        pre_existing = read_json(self.job_path(job_id))
        if isinstance(pre_existing, dict):
            if pre_existing.get("entry_sha256") and pre_existing.get("entry_sha256") != entry_sha256:
                raise BridgeError(f"published entry #{entry_id} was reused with different contents")
            if pre_existing.get("state") in _ADMITTED_JOB_STATES:
                return "already-admitted"

        idle = payload.get("fullyIdle")
        if type(idle) is not bool:
            self.note("skipped", reason="missing-fully-idle")
            return "missing-fully-idle"

        tpath = payload.get("transcriptPath")
        if not isinstance(tpath, str) or not tpath or not Path(tpath).is_file():
            raise BridgeError("Antigravity Stop event has no readable transcriptPath")
        compact = _parse_jsonl_lf(Path(tpath))
        full_cache: dict[str, Any] = {}

        waiter_token: dict[str, Any] | None = None
        waiter_turn: tuple[int, int, int, int, int, int] | None = None
        if not idle:
            verified = self._verify_notify_waiter(
                cfg, payload, entry_id, compact=compact, full_cache=full_cache
            )
            if verified is None:
                self.note("deferred", reason="background-work", entry_id=entry_id)
                return "background-work"
            waiter_token, waiter_turn = verified
        else:
            active_steps = _active_running_steps(compact, compact_path=Path(tpath), full_cache=full_cache)
            if active_steps:
                self.note(
                    "deferred",
                    reason="background-work",
                    entry_id=entry_id,
                    active_steps=[s.get("step_index") for s in active_steps[:5]],
                )
                return "background-work"

        trusted_launches = self._trusted_waiter_launches(cfg)
        _response_text, tmeta = _extract_antigravity_response_with_meta(
            tpath,
            expected_user_input=payload.get("lastUserInput"),
            require_user_input=True,
            allow_compaction_fallback=True,
            root=self.root,
            cwd=cwd_resolved,
            preloaded_compact=compact,
            full_cache=full_cache,
            trusted_waiter_launches=trusted_launches,
        )
        if waiter_turn is not None:
            nw_turns, nw_u_step, nw_pre_step, nw_run_step, nw_len, nw_tail_step = waiter_turn
            if (
                tmeta.get("user_turns") != nw_turns
                or tmeta.get("last_user_step_index") != nw_u_step
                or tmeta.get("transcript_len") != nw_len
                or type(tmeta.get("step_index")) is not int
                or tmeta["step_index"] != nw_tail_step
                or tmeta["step_index"] <= nw_run_step
                or tmeta["step_index"] <= nw_pre_step
            ):
                raise BridgeError(
                    "Antigravity transcript turn changed between notify-waiter verification and response extraction"
                )
        elif tmeta.get("turn_binding") == "post-compaction-checkpoint":
            tmeta["compaction_skip_only"] = True

        waiter_identity = _notify_waiter_identity(waiter_token) if waiter_token is not None else None

        with FileLock(self.state / BRIDGE_LOCK):
            locked_ex = self._read_exchange()
            latest_locked = locked_ex.entries[exchange.IMPLEMENTER] if locked_ex is not None else None
            if (
                locked_ex is None
                or latest_locked is None
                or int(latest_locked["id"]) != entry_id
                or latest_locked.get("reply") != "yes"
                or hashlib.sha256(latest_locked["body"].encode("utf-8")).hexdigest() != entry_sha256
            ):
                self.note("skipped", reason="exchange-changed", entry_id=entry_id)
                return "exchange-changed"

            if waiter_token is not None and not self._matches_notify_waiter(waiter_token):
                self.note("deferred", reason="notify-waiter-mismatch", entry_id=entry_id)
                return "background-work"

            existing = read_json(self.job_path(job_id))
            if isinstance(existing, dict):
                if existing.get("entry_sha256") and existing.get("entry_sha256") != entry_sha256:
                    raise BridgeError(f"published entry #{entry_id} was reused with different contents")
                if existing.get("state") in _ADMITTED_JOB_STATES:
                    return "already-admitted"

            if tmeta.get("compaction_skip_only"):
                raise BridgeError(
                    "Antigravity Stop event has no lastUserInput or verified notify-waiter token to capture a new handoff"
                )
            self._check_turn_entry_binding(latest_locked, tmeta, current_revision=locked_ex.revision)
            self._check_transcript_freshness(cfg["conversation_id"], entry_id, tmeta)

            running = self.active_job()
            if running is not None:
                self.note("deferred", reason="active-round-in-progress", active_job=running.get("job_id"), entry_id=entry_id)
                return "round-busy"
            incomplete = self.incomplete_teardown_job()
            if incomplete is not None:
                self.note(
                    "deferred",
                    reason="incomplete-sandbox-teardown",
                    active_job=incomplete.get("job_id"),
                    entry_id=entry_id,
                )
                return "round-busy"

            transcript_record = {
                k: v
                for k, v in tmeta.items()
                if k not in ("post_receipts", "compaction_skip_only")
            }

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
                    "antigravity_transcript": transcript_record,
                    "state": "rejected",
                    "error": str(err),
                    "created_at": utc_now_iso(),
                    "finished_at": utc_now_iso(),
                }
                with FileLock(self.job_lock_path(job_id)):
                    atomic_json(self.job_path(job_id), rejected_job)
                if waiter_identity is not None:
                    self._consume_notify_waiter(waiter_identity)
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
                "antigravity_transcript": transcript_record,
                "state": "queued",
                "worker_pid": None,
                "sandbox_pid": None,
                "sandbox_launch_started": False,
                "gpt_entry_id": None,
                "blocking_count": None,
                "session_id": None,
                "reply_file": None,
                "created_at": utc_now_iso(),
            }
            with FileLock(self.job_lock_path(job_id)):
                atomic_json(self.job_path(job_id), job)
            if waiter_identity is not None:
                self._consume_notify_waiter(waiter_identity)
            try:
                pid = self._spawn_worker(job_id, attempt=attempt)
            except Exception as err:
                self._mark_spawn_failed(job_id, attempt, err)
                self.note(
                    "worker-spawn-failed",
                    job_id=job_id,
                    entry_id=entry_id,
                    attempt=attempt,
                    error=str(err),
                )
                raise BridgeError(f"failed to spawn worker for job {job_id}: {err}") from err
            latest_job = self._record_spawned_pid(job_id, pid, attempt) or job
            self.note(
                "queued",
                job_id=job_id,
                entry_id=entry_id,
                mode=meta["mode"],
                attempt=attempt,
                worker_pid=latest_job.get("worker_pid"),
                notify_waiter=waiter_token is not None,
                turn_binding=tmeta.get("turn_binding"),
            )
            return "queued"

    def run_worker(self, job_id: str, *, expected_attempt: int | None = None) -> dict[str, Any]:
        """Run Seatbelt-isolated GPT review and publish reply to `agent-exchange.md` outside Seatbelt."""
        jpath = self.job_path(job_id)
        my_pid = os.getpid()
        job: dict[str, Any] = {}
        attempt = 1
        entry_id = 0
        claimed_running = False
        sandbox_proc: subprocess.Popen[str] | None = None
        teardown_complete = True
        sandbox_rc: int | None = None
        cleanup_done = False

        def _owns_running_job(cur_job: Any) -> bool:
            return (
                isinstance(cur_job, dict)
                and cur_job.get("state") == "running"
                and int(cur_job.get("attempt") or 1) == attempt
                and cur_job.get("worker_pid") == my_pid
            )

        def _mark_sandbox_launch_started() -> tuple[dict[str, Any] | None, bool]:
            with FileLock(self.job_lock_path(job_id)):
                cur_job = read_json(jpath)
                if not _owns_running_job(cur_job):
                    return (cur_job if isinstance(cur_job, dict) else None), False
                cur_job["sandbox_launch_started"] = True
                atomic_json(jpath, cur_job)
                return cur_job, True

        def _record_sandbox_pid(spid: int | None) -> tuple[dict[str, Any] | None, bool]:
            with FileLock(self.job_lock_path(job_id)):
                cur_job = read_json(jpath)
                if not _owns_running_job(cur_job):
                    return (cur_job if isinstance(cur_job, dict) else None), False
                cur_job["sandbox_launch_started"] = True
                cur_job["sandbox_pid"] = spid
                atomic_json(jpath, cur_job)
                return cur_job, True

        def _clear_sandbox_launch_state() -> None:
            with FileLock(self.job_lock_path(job_id)):
                cur_job = read_json(jpath)
                if not _owns_running_job(cur_job):
                    return
                cur_job["sandbox_pid"] = None
                cur_job["sandbox_launch_started"] = False
                atomic_json(jpath, cur_job)

        def _commit_terminal(updates: dict[str, Any]) -> tuple[dict[str, Any], bool]:
            with FileLock(self.job_lock_path(job_id)):
                cur_job = read_json(jpath)
                if not _owns_running_job(cur_job):
                    return (cur_job if isinstance(cur_job, dict) else {**job, **updates}), False
                cur_job.update(updates)
                cur_job["sandbox_launch_started"] = False
                if updates.get("teardown_incomplete") is not True:
                    cur_job.pop("teardown_incomplete", None)
                atomic_json(jpath, cur_job)
                return cur_job, True

        def _cleanup_sandbox_proc() -> None:
            nonlocal sandbox_proc, teardown_complete, sandbox_rc, cleanup_done
            with _defer_termination_signals():
                sp = sandbox_proc
                if sp is not None:
                    try:
                        teardown_complete = _stop_sandbox_process_group(sp)
                        sandbox_rc = sp.returncode
                    finally:
                        for stream in (sp.stdin, sp.stdout, sp.stderr):
                            if stream is not None:
                                try:
                                    stream.close()
                                except OSError:
                                    pass
                        sandbox_proc = None
                cleanup_done = True

        with _handle_termination_signals():
            try:
                try:
                    with _defer_termination_signals():
                        with FileLock(self.job_lock_path(job_id)):
                            loaded = read_json(jpath)
                            if not isinstance(loaded, dict):
                                raise BridgeError(f"job not found: {job_id}")
                            if loaded.get("state") != "queued":
                                raise BridgeError(f"job {job_id} is not queued (state={loaded.get('state')!r})")
                            attempt = int(loaded.get("attempt") or 1)
                            if expected_attempt is not None and attempt != expected_attempt:
                                raise BridgeError(
                                    f"job {job_id} attempt mismatch (expected {expected_attempt}, found {attempt})"
                                )
                            parsed_eid = _parse_entry_id(loaded.get("entry_id"))
                            if parsed_eid is None:
                                raise BridgeError(f"job {job_id} has invalid entry_id: {loaded.get('entry_id')!r}")
                            entry_id = parsed_eid
                            loaded["state"] = "running"
                            loaded["worker_pid"] = my_pid
                            loaded["sandbox_pid"] = None
                            loaded["sandbox_launch_started"] = False
                            loaded["started_at"] = utc_now_iso()
                            atomic_json(jpath, loaded)
                            job = loaded
                            claimed_running = True

                    expected_entry_sha = job.get("entry_sha256") if isinstance(job.get("entry_sha256"), str) else None
                    mode = str(job["mode"])
                    model = str(job.get("model") or DEFAULT_MODEL)
                    prompt_file = str(job["prompt_file"])
                    title = f"RBR Review #{entry_id} ({mode})"
                    result_json_path = self.job_dir(job_id) / f"sandbox-result-a{attempt}.json"
                    try:
                        if result_json_path.exists() or result_json_path.is_symlink():
                            result_json_path.unlink()
                    except OSError:
                        pass
                    cmd = [
                        str(self.sandbox_bin),
                        "ask",
                        "--new",
                        "--title",
                        title,
                        "-m",
                        model,
                        "--result-json",
                        str(result_json_path),
                        prompt_file,
                    ]

                    try:
                        if self.sandbox_runner is not None:
                            stale_job, still_owned = _mark_sandbox_launch_started()
                            if not still_owned:
                                self.note(
                                    "worker-aborted-stale",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    attempt=attempt,
                                    worker_pid=my_pid,
                                )
                                return stale_job if isinstance(stale_job, dict) else job
                            proc = self.sandbox_runner(cmd)
                            teardown_complete = _is_graceful_launcher_exit(proc.returncode)
                            if teardown_complete:
                                _clear_sandbox_launch_state()
                        else:
                            run_env = dict(os.environ)
                            run_env["PWD"] = str(self.root)
                            still_owned = True
                            stale_job: dict[str, Any] | None = None
                            with _defer_termination_signals():
                                stale_job, still_owned = _mark_sandbox_launch_started()
                                if still_owned:
                                    sandbox_proc = subprocess.Popen(
                                        cmd,
                                        cwd=str(self.root),
                                        env=run_env,
                                        stdin=subprocess.DEVNULL,
                                        stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE,
                                        text=True,
                                        start_new_session=True,
                                    )
                                    stale_job, still_owned = _record_sandbox_pid(sandbox_proc.pid)
                            if not still_owned:
                                _cleanup_sandbox_proc()
                                self.note(
                                    "worker-aborted-stale",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    attempt=attempt,
                                    worker_pid=my_pid,
                                )
                                return stale_job if isinstance(stale_job, dict) else job
                            stdout_val, stderr_val = sandbox_proc.communicate()
                            with _defer_termination_signals():
                                sp = sandbox_proc
                                sandbox_rc = sp.returncode
                                if _pgid_alive(getattr(sp, "pid", 0) or 0):
                                    teardown_complete = _stop_sandbox_process_group(sp)
                                else:
                                    teardown_complete = _is_graceful_launcher_exit(sandbox_rc)
                                for stream in (sp.stdin, sp.stdout, sp.stderr):
                                    if stream is not None:
                                        try:
                                            stream.close()
                                        except OSError:
                                            pass
                                sandbox_proc = None
                                if teardown_complete:
                                    _clear_sandbox_launch_state()
                            proc = subprocess.CompletedProcess(
                                cmd,
                                sandbox_rc if sandbox_rc is not None else 1,
                                stdout=stdout_val,
                                stderr=stderr_val,
                            )
                    except Exception as err:
                        with _defer_termination_signals():
                            _cleanup_sandbox_proc()
                            err_updates: dict[str, Any] = {
                                "state": "failed",
                                "sandbox_pid": None,
                                "finished_at": utc_now_iso(),
                            }
                            if teardown_complete:
                                err_updates["error"] = f"sandbox launch error: {err}"
                            else:
                                err_updates["error_kind"] = "teardown_incomplete"
                                err_updates["teardown_incomplete"] = True
                                err_updates["returncode"] = sandbox_rc
                                err_updates["error"] = (
                                    f"sandbox launch error ({err}); sandbox launcher did not complete "
                                    "graceful teardown (child serve/run sessions may still be running)"
                                )
                            final, committed = _commit_terminal(err_updates)
                            if committed:
                                self.note(
                                    "worker-teardown-incomplete" if not teardown_complete else "worker-failed",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    error=final.get("error"),
                                )
                            else:
                                self.note(
                                    "worker-aborted-stale",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    attempt=attempt,
                                    worker_pid=my_pid,
                                )
                        return final

                    if not teardown_complete:
                        with _defer_termination_signals():
                            final, committed = _commit_terminal(
                                {
                                    "state": "failed",
                                    "sandbox_pid": None,
                                    "returncode": proc.returncode,
                                    "error_kind": "teardown_incomplete",
                                    "teardown_incomplete": True,
                                    "error": (
                                        "sandbox launcher terminated without graceful teardown "
                                        "(child serve/run sessions may still be running)"
                                    ),
                                    "finished_at": utc_now_iso(),
                                }
                            )
                            if committed:
                                self.note(
                                    "worker-teardown-incomplete",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    returncode=proc.returncode,
                                )
                            else:
                                self.note(
                                    "worker-aborted-stale",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    attempt=attempt,
                                    worker_pid=my_pid,
                                )
                        return final

                    stdout_raw = proc.stdout or ""
                    stderr_text = (proc.stderr or "").strip()
                    stderr_tail = _scrub_diagnostic(stderr_text) if stderr_text else None

                    result_json: dict[str, Any] | None = None
                    if result_json_path.is_file() and not result_json_path.is_symlink():
                        parsed_rj = read_json(result_json_path)
                        if isinstance(parsed_rj, dict):
                            result_json = parsed_rj

                    result_error_kind: str | None = None
                    result_error_detail: str | None = None
                    if result_json is not None:
                        session_id = result_json.get("session_id") if isinstance(result_json.get("session_id"), str) else None
                        reply_file = result_json.get("reply_file") if isinstance(result_json.get("reply_file"), str) else None
                        if isinstance(result_json.get("error_kind"), str) and result_json["error_kind"].strip():
                            result_error_kind = result_json["error_kind"].strip()
                        raw_errs = result_json.get("errors")
                        if isinstance(raw_errs, list):
                            first_err = next((str(e).strip() for e in raw_errs if isinstance(e, str) and e.strip()), None)
                            if first_err:
                                result_error_detail = _scrub_diagnostic(first_err)
                        reply_body = ""
                        if reply_file:
                            replies_root = (self.root / "out" / "opencode-sandbox" / "replies").resolve()
                            cand = Path(reply_file) if Path(reply_file).is_absolute() else (self.root / reply_file)
                            if cand.exists() and not cand.is_symlink():
                                try:
                                    resolved_cand = cand.resolve()
                                    if resolved_cand.is_relative_to(replies_root) and resolved_cand.is_file():
                                        reply_body = resolved_cand.read_text(encoding="utf-8", errors="replace").strip()
                                except OSError:
                                    reply_body = ""
                        # Structured boolean `auth_expired` from `--result-json` is authoritative (never overridden by stderr prose).
                        raw_auth_flag = result_json.get("auth_expired")
                        if isinstance(raw_auth_flag, bool):
                            is_auth_expired = raw_auth_flag
                        else:
                            is_auth_expired = (proc.returncode != 0 or not reply_body) and bool(_AUTH_ERROR_RE.search(stderr_text))
                    else:
                        session_id, reply_file, reply_body = _extract_sandbox_reply(stdout_raw)
                        stdout_header = stdout_raw.split("--- reply ---", 1)[0]
                        header_non_tool = "\n".join(
                            ln for ln in stdout_header.splitlines() if not ln.startswith("tool_summary:")
                        )
                        is_auth_expired = (proc.returncode != 0 or not reply_body) and bool(
                            _AUTH_ERROR_RE.search(stderr_text) or _AUTH_ERROR_RE.search(header_non_tool)
                        )

                    common: dict[str, Any] = {
                        "session_id": session_id,
                        "reply_file": reply_file,
                        "returncode": proc.returncode,
                        "sandbox_pid": None,
                        "sandbox_launch_started": False,
                    }
                    if result_error_kind is not None:
                        common["error_kind"] = result_error_kind

                    if is_auth_expired:
                        if stderr_tail:
                            print(f"review-bridge worker auth_expired (rc={proc.returncode}): {stderr_tail}", file=sys.stderr)
                        updates: dict[str, Any] = {
                            **common,
                            "state": "auth_expired",
                            "error": "ChatGPT/OpenAI sign-in expired or revoked; run `./scripts/opencode-sandbox auth login`.",
                            "finished_at": utc_now_iso(),
                        }
                        if stderr_tail:
                            updates["stderr_tail"] = stderr_tail
                        with _defer_termination_signals():
                            final, committed = _commit_terminal(updates)
                            if committed:
                                self.note(
                                    "auth-expired",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    session_id=session_id,
                                    stderr_tail=stderr_tail,
                                )
                            else:
                                self.note("worker-aborted-stale", job_id=job_id, entry_id=entry_id, attempt=attempt, worker_pid=my_pid)
                        return final

                    if proc.returncode != 0 or not reply_body:
                        if stderr_tail:
                            print(f"review-bridge worker failed (rc={proc.returncode}): {stderr_tail}", file=sys.stderr)
                        if result_error_detail:
                            fail_err = (
                                f"{result_error_kind}: {result_error_detail}"
                                if result_error_kind
                                else result_error_detail
                            )
                        else:
                            fail_err = f"sandbox exited with code {proc.returncode}" + ("" if reply_body else " (empty reply)")
                        updates = {
                            **common,
                            "state": "failed",
                            "error": fail_err,
                            "finished_at": utc_now_iso(),
                        }
                        if stderr_tail:
                            updates["stderr_tail"] = stderr_tail
                        with _defer_termination_signals():
                            final, committed = _commit_terminal(updates)
                            if committed:
                                self.note(
                                    "worker-failed",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    returncode=proc.returncode,
                                    error_kind=result_error_kind,
                                    stderr_tail=stderr_tail,
                                )
                            else:
                                self.note("worker-aborted-stale", job_id=job_id, entry_id=entry_id, attempt=attempt, worker_pid=my_pid)
                        return final

                    # Post GPT's reply outside Seatbelt under job.lock -> exchange.lock after re-verifying ownership
                    # and that this job's gemini entry_id has not been superseded by a newer handoff.
                    safe_body = _sanitize_reply_for_exchange(reply_body, reply_file)
                    blocking_count = _extract_blocking_count(reply_body, mode)
                    with _defer_termination_signals():
                        with FileLock(self.job_lock_path(job_id)):
                            cur_job = read_json(jpath)
                            if not _owns_running_job(cur_job):
                                self.note(
                                    "worker-aborted-stale",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    attempt=attempt,
                                    worker_pid=my_pid,
                                    observed_state=cur_job.get("state") if isinstance(cur_job, dict) else None,
                                )
                                return cur_job if isinstance(cur_job, dict) else job

                            posted: dict[str, int] | None = None
                            last_err: str | None = None
                            superseded_msg: str | None = None
                            for _attempt in range(2):
                                try:
                                    cur_ex = exchange.Exchange(self.exchange_file)
                                    cur_impl = cur_ex.entries[exchange.IMPLEMENTER]
                                    cur_impl_id = int(cur_impl["id"])
                                    cur_impl_sha = hashlib.sha256(cur_impl["body"].encode("utf-8")).hexdigest()
                                    if cur_impl_id != entry_id or (expected_entry_sha and cur_impl_sha != expected_entry_sha):
                                        superseded_msg = (
                                            f"handoff #{entry_id} superseded before publish "
                                            f"(current gemini entry is #{cur_impl_id})"
                                        )
                                        break
                                    posted = exchange.post(
                                        self.exchange_file,
                                        self.history_file,
                                        exchange.REVIEWER,
                                        "no",
                                        cur_ex.revision,
                                        safe_body,
                                    )
                                    break
                                except exchange.Changed as err:
                                    last_err = str(err)
                                    continue
                                except exchange.Rejected as err:
                                    last_err = str(err)
                                    break

                            if superseded_msg is not None:
                                cur_job.update(
                                    {
                                        **common,
                                        "state": "failed",
                                        "error": superseded_msg,
                                        "finished_at": utc_now_iso(),
                                    }
                                )
                                cur_job.pop("teardown_incomplete", None)
                                atomic_json(jpath, cur_job)
                                self.note("worker-superseded", job_id=job_id, entry_id=entry_id, error=superseded_msg)
                                return cur_job

                            if posted is None:
                                cur_job.update(
                                    {
                                        **common,
                                        "state": "failed",
                                        "error": f"could not post reply to agent-exchange.md: {last_err}",
                                        "finished_at": utc_now_iso(),
                                    }
                                )
                                cur_job.pop("teardown_incomplete", None)
                                atomic_json(jpath, cur_job)
                                self.note("worker-post-failed", job_id=job_id, entry_id=entry_id, error=cur_job.get("error"))
                                return cur_job

                            cur_job.update(
                                {
                                    **common,
                                    "state": "reviewed",
                                    "error": None,
                                    "gpt_entry_id": posted["id"],
                                    "blocking_count": blocking_count,
                                    "finished_at": utc_now_iso(),
                                }
                            )
                            cur_job.pop("error_kind", None)
                            cur_job.pop("stderr_tail", None)
                            cur_job.pop("teardown_incomplete", None)
                            atomic_json(jpath, cur_job)

                        self.note(
                            "reviewed",
                            job_id=job_id,
                            entry_id=entry_id,
                            mode=mode,
                            gpt_entry_id=posted["id"],
                            blocking_count=blocking_count,
                        )
                    return cur_job
                except (_WorkerSignalTermination, KeyboardInterrupt) as sig_exc:
                    with _defer_termination_signals():
                        _cleanup_sandbox_proc()
                        if claimed_running:
                            signum = sig_exc.signum if isinstance(sig_exc, _WorkerSignalTermination) else signal.SIGINT
                            try:
                                sig_name = signal.Signals(signum).name
                            except ValueError:
                                sig_name = f"signal {signum}"
                            if teardown_complete:
                                term_updates: dict[str, Any] = {
                                    "state": "failed",
                                    "error_kind": "worker_terminated",
                                    "sandbox_pid": None,
                                    "returncode": sandbox_rc,
                                    "error": f"worker terminated by {sig_name}",
                                    "finished_at": utc_now_iso(),
                                }
                            else:
                                term_updates = {
                                    "state": "failed",
                                    "error_kind": "teardown_incomplete",
                                    "teardown_incomplete": True,
                                    "sandbox_pid": None,
                                    "returncode": sandbox_rc,
                                    "error": (
                                        f"worker terminated by {sig_name}; sandbox launcher did not complete "
                                        "graceful teardown (child serve/run sessions may still be running)"
                                    ),
                                    "finished_at": utc_now_iso(),
                                }
                            _final, committed = _commit_terminal(term_updates)
                            if committed:
                                self.note(
                                    "worker-terminated",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    signal=sig_name,
                                    teardown_complete=teardown_complete,
                                    returncode=sandbox_rc,
                                )
                            else:
                                self.note(
                                    "worker-aborted-stale",
                                    job_id=job_id,
                                    entry_id=entry_id,
                                    attempt=attempt,
                                    worker_pid=my_pid,
                                )
                    raise
                finally:
                    _cleanup_sandbox_proc()
            finally:
                if not cleanup_done:
                    _cleanup_sandbox_proc()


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
    p_worker.add_argument("--attempt", type=int, default=None)

    p_release = sub.add_parser("release")
    p_release.add_argument("--job", default=None)
    p_release.add_argument("--force", action="store_true")

    p_retry = sub.add_parser("retry")
    p_retry.add_argument("--job", required=True)
    p_retry.add_argument("--force", action="store_true")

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
            print(json.dumps(bridge.retry(args.job, force=args.force), indent=2))
            return 0
        if args.command == "worker":
            res = bridge.run_worker(args.job, expected_attempt=args.attempt)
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
