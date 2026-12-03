#!/usr/bin/env python3
"""Read-only, notify-only single-round waiter for an in-progress rbr GPT review.

Strictly read-only and notify-only:
- Writes ZERO files and takes ZERO locks.
- Calls ZERO models and sends ZERO prompts.
- NEVER opens or reads `agent-exchange.md`, `prompt.md`, or `out/opencode-sandbox/replies/*`;
  completion is determined strictly from `out/review-bridge/config.json`,
  `out/review-bridge/jobs/*/job.json`, and read-only PID liveness checks (`os.kill(pid, 0)`).
- Exits on the first terminal or attention-needed state with one `NOTIFY:` line so Neon can
  notify the user without reading the review and immediately end its turn.

Exit codes:
  0  Review finished (`state == "reviewed"`)
  2  Review failed, rejected, auth_expired, or worker exited without reaching terminal state
  4  Pairing missing/disabled/changed, invalid args, or no job found past wait-job-grace
  5  Timed out while review is still in progress
"""

from __future__ import annotations

import argparse
import datetime
import errno
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any, Callable

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_STATE_DIR = ROOT / "out" / "review-bridge"

ATTENTION_STATES = frozenset({"failed", "auth_expired", "rejected"})

DEFAULT_POLL = 10.0
DEFAULT_TIMEOUT = 3600.0
DEFAULT_WAIT_JOB_GRACE = 180.0
DEFAULT_DEAD_GRACE = 15.0


def utc_now() -> datetime.datetime:
    return datetime.datetime.now(datetime.timezone.utc)


def read_json(path: Path) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def pid_alive(pid: int) -> bool:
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


def _safe_entry_id(val: Any) -> int:
    if isinstance(val, int) and not isinstance(val, bool):
        return val
    if isinstance(val, str):
        s = val.strip()
        if s.isascii() and s.isdigit() and len(s) <= 18:
            return int(s)
    return 0


def find_job(
    state_dir: Path,
    conversation_id: str,
    *,
    entry: int | None = None,
    job_id: str | None = None,
) -> dict[str, Any] | None:
    jobs_dir = state_dir / "jobs"
    if not jobs_dir.is_dir():
        return None
    matches: list[dict[str, Any]] = []
    for path in jobs_dir.glob("*/job.json"):
        job = read_json(path)
        if not isinstance(job, dict):
            continue
        if job.get("conversation_id") != conversation_id:
            continue
        if job_id is not None and job.get("job_id") != job_id:
            continue
        if entry is not None and job.get("entry_id") != entry:
            continue
        matches.append(job)
    if not matches:
        return None
    if entry is None and job_id is None:
        active = [j for j in matches if j.get("state") in ("queued", "running")]
        if active:
            matches = active
    return max(matches, key=lambda j: (_safe_entry_id(j.get("entry_id")), str(j.get("created_at") or "")))


def _classify_terminal(job: dict[str, Any] | None, bound_entry: int, short_id: str) -> tuple[int, str] | None:
    if job is None:
        return 4, (
            f"NOTIFY: job {short_id} for handoff #{bound_entry} disappeared; "
            "notify the user and end the turn."
        )
    state = str(job.get("state") or "unknown")
    mode = str(job.get("mode") or "unknown")
    if state == "reviewed":
        gpt_id = job.get("gpt_entry_id")
        return 0, (
            f"NOTIFY: GPT review finished for handoff #{bound_entry} (mode={mode}, "
            f"job={short_id}, gpt_entry_id={gpt_id}). Do not read the review; "
            "notify the user and end the turn."
        )
    if state in ATTENTION_STATES:
        return 2, (
            f"NOTIFY: review for handoff #{bound_entry} (mode={mode}, job={short_id}) "
            f"needs attention (state={state}). Do not read the review; notify the user and end the turn."
        )
    return None


def wait_for_review(
    *,
    entry: int | None = None,
    job_id: str | None = None,
    state_dir: Path | None = None,
    poll: float = DEFAULT_POLL,
    timeout: float = DEFAULT_TIMEOUT,
    wait_job_grace: float = DEFAULT_WAIT_JOB_GRACE,
    dead_grace: float = DEFAULT_DEAD_GRACE,
    clock: Callable[[], datetime.datetime] = utc_now,
    sleep: Callable[[float], None] = time.sleep,
    alive_checker: Callable[[int], bool] = pid_alive,
) -> tuple[int, str]:
    sdir = Path(state_dir or DEFAULT_STATE_DIR)
    started = clock()

    cfg = read_json(sdir / "config.json")
    conv_id = cfg.get("conversation_id") if isinstance(cfg, dict) else None
    if not isinstance(cfg, dict) or cfg.get("enabled") is not True or not isinstance(conv_id, str) or not conv_id:
        return 4, (
            "NOTIFY: no active review pairing found in out/review-bridge/config.json; "
            "notify the user and end the turn."
        )

    initial_job = find_job(sdir, conv_id, entry=entry, job_id=job_id)
    initial_limit = min(wait_job_grace, timeout)
    while initial_job is None:
        elapsed = (clock() - started).total_seconds()
        if elapsed >= initial_limit:
            break
        remaining = initial_limit - elapsed
        sleep(min(poll, 2.0, remaining))
        cfg = read_json(sdir / "config.json")
        if not isinstance(cfg, dict) or cfg.get("enabled") is not True or cfg.get("conversation_id") != conv_id:
            return 4, (
                "NOTIFY: review pairing changed or turned off before review job appeared; "
                "notify the user and end the turn."
            )
        initial_job = find_job(sdir, conv_id, entry=entry, job_id=job_id)

    if initial_job is None:
        target = f"handoff #{entry}" if entry is not None else "any active handoff"
        if timeout < wait_job_grace and (clock() - started).total_seconds() >= timeout:
            return 5, (
                f"NOTIFY: waiter timed out after {int(timeout)}s waiting for {target}; "
                "notify the user and end the turn."
            )
        return 4, f"NOTIFY: no review job found for {target}; notify the user and end the turn."

    bound_id = str(initial_job.get("job_id") or "")
    bound_entry = _safe_entry_id(initial_job.get("entry_id"))
    short_id = bound_id[:12]
    first_dead_at: datetime.datetime | None = None
    first_no_pid_at: datetime.datetime | None = None
    last_attempt: Any = initial_job.get("attempt")

    def _valid_pid(val: Any) -> int | None:
        return val if isinstance(val, int) and not isinstance(val, bool) and val > 0 else None

    def _pair_disabled_exit() -> tuple[int, str] | None:
        cur_cfg = read_json(sdir / "config.json")
        if not isinstance(cur_cfg, dict) or cur_cfg.get("enabled") is not True or cur_cfg.get("conversation_id") != conv_id:
            return 4, (
                f"NOTIFY: review pairing changed or turned off while watching handoff #{bound_entry} "
                f"(job={short_id}); notify the user and end the turn."
            )
        return None

    while True:
        now = clock()
        pair_gone = _pair_disabled_exit()
        if pair_gone is not None:
            return pair_gone

        job = find_job(sdir, conv_id, entry=bound_entry, job_id=bound_id)
        term = _classify_terminal(job, bound_entry, short_id)
        if term is not None:
            return term

        assert job is not None
        cur_attempt = job.get("attempt")
        if cur_attempt != last_attempt:
            first_dead_at = None
            first_no_pid_at = None
            last_attempt = cur_attempt

        worker_pid = _valid_pid(job.get("worker_pid"))
        if worker_pid is not None:
            first_no_pid_at = None
            if not alive_checker(worker_pid):
                if first_dead_at is None:
                    first_dead_at = now
                if (now - first_dead_at).total_seconds() >= dead_grace:
                    pair_gone = _pair_disabled_exit()
                    if pair_gone is not None:
                        return pair_gone
                    latest = find_job(sdir, conv_id, entry=bound_entry, job_id=bound_id)
                    latest_term = _classify_terminal(latest, bound_entry, short_id)
                    if latest_term is not None:
                        return latest_term
                    assert latest is not None
                    latest_attempt = latest.get("attempt")
                    latest_pid = _valid_pid(latest.get("worker_pid"))
                    if latest_attempt != last_attempt:
                        first_dead_at = None
                        first_no_pid_at = None
                        last_attempt = latest_attempt
                    elif latest_pid is not None and alive_checker(latest_pid):
                        first_dead_at = None
                        first_no_pid_at = None
                    elif latest_pid is None:
                        first_dead_at = None
                        first_no_pid_at = now
                    else:
                        return 2, (
                            f"NOTIFY: review worker for handoff #{bound_entry} (job={short_id}) exited "
                            "before marking the job terminal; notify the user and end the turn."
                        )
            else:
                first_dead_at = None
        else:
            first_dead_at = None
            if first_no_pid_at is None:
                first_no_pid_at = now
            if (now - first_no_pid_at).total_seconds() >= dead_grace:
                pair_gone = _pair_disabled_exit()
                if pair_gone is not None:
                    return pair_gone
                latest = find_job(sdir, conv_id, entry=bound_entry, job_id=bound_id)
                latest_term = _classify_terminal(latest, bound_entry, short_id)
                if latest_term is not None:
                    return latest_term
                assert latest is not None
                latest_attempt = latest.get("attempt")
                latest_pid = _valid_pid(latest.get("worker_pid"))
                if latest_attempt != last_attempt:
                    first_dead_at = None
                    first_no_pid_at = None
                    last_attempt = latest_attempt
                elif latest_pid is not None:
                    first_no_pid_at = None
                    first_dead_at = None if alive_checker(latest_pid) else now
                else:
                    return 2, (
                        f"NOTIFY: review worker for handoff #{bound_entry} (job={short_id}) never recorded a worker PID "
                        "(possible spawn failure); notify the user and end the turn."
                    )

        if (now - started).total_seconds() >= timeout:
            pair_gone = _pair_disabled_exit()
            if pair_gone is not None:
                return pair_gone
            latest = find_job(sdir, conv_id, entry=bound_entry, job_id=bound_id)
            latest_term = _classify_terminal(latest, bound_entry, short_id)
            if latest_term is not None:
                return latest_term
            latest_state = str((latest or {}).get("state") or "unknown")
            return 5, (
                f"NOTIFY: waiter timed out after {int(timeout)}s while handoff #{bound_entry} "
                f"(job={short_id}) is still state={latest_state}. Notify the user and end the turn."
            )

        sleep(poll)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Read-only, notify-only single-round waiter for an in-progress rbr review."
    )
    parser.add_argument("--entry", type=int, help="Handoff entry ID to watch")
    parser.add_argument("--job", help="Specific job ID to watch")
    parser.add_argument("--state-dir", default=None, help="Override out/review-bridge directory")
    parser.add_argument("--poll", type=float, default=DEFAULT_POLL)
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    parser.add_argument("--wait-job-grace", type=float, default=DEFAULT_WAIT_JOB_GRACE)
    parser.add_argument("--dead-grace", type=float, default=DEFAULT_DEAD_GRACE)
    args = parser.parse_args(argv)

    bounds = (
        ("poll", args.poll, 1.0, 300.0),
        ("timeout", args.timeout, 1.0, 86400.0),
        ("wait_job_grace", args.wait_job_grace, 0.0, 3600.0),
        ("dead_grace", args.dead_grace, 0.0, 3600.0),
    )
    for name, val, lo, hi in bounds:
        if not isinstance(val, (int, float)) or not math.isfinite(val) or not (lo <= val <= hi):
            print(
                f"NOTIFY: invalid --{name.replace('_', '-')} value ({val!r}); must be finite in [{lo:g}, {hi:g}].",
                flush=True,
            )
            return 4

    code, line = wait_for_review(
        entry=args.entry,
        job_id=args.job,
        state_dir=Path(args.state_dir) if args.state_dir else None,
        poll=args.poll,
        timeout=args.timeout,
        wait_job_grace=args.wait_job_grace,
        dead_grace=args.dead_grace,
    )
    print(line, flush=True)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
