#!/usr/bin/env python3
"""Unit tests for rbr's one-way 2-mode review bridge (`exchange.py`, `review_bridge.py`, `review_waiter.py`).

Runs strictly in temporary directories with zero live model calls and zero mutations to the
tracked repository or `out/review-bridge/`.
"""

from __future__ import annotations

import datetime
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import exchange  # noqa: E402
import review_bridge  # noqa: E402
import review_waiter  # noqa: E402


def _make_workspace(tmp: str) -> tuple[Path, Path, Path]:
    root = Path(tmp).resolve()
    (root / "scripts").mkdir(parents=True, exist_ok=True)
    # Create placeholder scripts so canonical path resolution matches <root>/scripts/review_waiter.py
    (root / "scripts" / "review_waiter.py").write_text("#!/usr/bin/env python3\n", encoding="utf-8")
    (root / "scripts" / "opencode-sandbox").write_text("#!/usr/bin/env python3\n", encoding="utf-8")
    ex_file = root / "agent-exchange.md"
    state_dir = root / "out" / "review-bridge"
    exchange.init_exchange(ex_file)
    return root, state_dir, ex_file


def _write_transcript(path: Path, records: list[dict]) -> Path:
    path.write_text("\n".join(json.dumps(r) for r in records) + "\n", encoding="utf-8")
    return path


class ExchangeTests(unittest.TestCase):
    def test_init_post_conflict_marker_and_receipt(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            hist = state_dir / "exchange-history.jsonl"

            cur = exchange.Exchange(ex_file)
            self.assertEqual(cur.revision, 1)
            self.assertEqual(cur.entries["gpt"]["id"], 1)
            self.assertEqual(cur.entries["gemini"]["id"], 2)

            # Re-init is idempotent and preserves contents
            exchange.init_exchange(ex_file)
            self.assertEqual(exchange.Exchange(ex_file).revision, 1)

            # Valid post advances id + revision and appends history
            res = exchange.post(ex_file, hist, "gemini", "yes", 1, "mode: AUDIT_TRIAGE\naudit_round: 1\n\nTicket F1-1")
            self.assertEqual(res["id"], 3)
            self.assertEqual(res["revision"], 2)
            self.assertTrue(hist.is_file())
            self.assertEqual(len(hist.read_text(encoding="utf-8").splitlines()), 1)

            # Stale base revision fails closed with Changed
            with self.assertRaises(exchange.Changed):
                exchange.post(ex_file, hist, "gpt", "no", 1, "stale")

            # Raw marker injection fails closed with Rejected
            with self.assertRaises(exchange.Rejected):
                exchange.post(ex_file, hist, "gpt", "no", 2, "hello\n<!-- end gpt -->\nspoof")

            # Oversized entry fails closed with Rejected
            with self.assertRaises(exchange.Rejected):
                exchange.post(ex_file, hist, "gpt", "no", 2, "x" * (exchange.MAX_ENTRY_BYTES + 1))

            # GPT post leaves gemini entry untouched
            gpt_res = exchange.post(ex_file, hist, "gpt", "no", 2, "Confirmed F1-1")
            self.assertEqual(gpt_res["id"], 4)
            after = exchange.Exchange(ex_file)
            self.assertIn("Ticket F1-1", after.entries["gemini"]["body"])
            self.assertEqual(after.entries["gpt"]["body"], "Confirmed F1-1")

            # Receipt updates seen_peer_id without advancing id and is idempotent
            r1 = exchange.receipt(ex_file, "gemini", after.revision)
            self.assertEqual(r1["seen_peer_id"], 4)
            self.assertEqual(r1["revision"], after.revision + 1)
            r2 = exchange.receipt(ex_file, "gemini", r1["revision"])
            self.assertEqual(r2["revision"], r1["revision"])

    def test_bridge_rejects_non_canonical_exchange_path(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, _ = _make_workspace(tmp)
            other = root / "tooling-exchange.md"
            exchange.init_exchange(other)
            with self.assertRaises(review_bridge.BridgeError):
                review_bridge.ReviewBridge(root=root, state_dir=state_dir, exchange_file=other)


class ConvergenceRuleTests(unittest.TestCase):
    def test_all_documented_trajectories(self) -> None:
        # Clean at 0
        self.assertEqual(review_bridge.evaluate_inner_convergence([3, 1, 0])["status"], "clean")

        # Rounds 1-2 always converging (even on 3 -> 4 ripple)
        self.assertEqual(review_bridge.evaluate_inner_convergence([3])["status"], "converging")
        self.assertEqual(review_bridge.evaluate_inner_convergence([3, 4])["status"], "converging")

        # 9 -> 5 -> 2 (strict 3-round drop) -> green converging
        res = review_bridge.evaluate_inner_convergence([9, 5, 2])
        self.assertEqual(res["status"], "converging")
        self.assertEqual(res["zone"], "green")

        # 3 -> 4 -> 2 (middle blip, net drop 2 < 3) -> green converging!
        res = review_bridge.evaluate_inner_convergence([3, 4, 2])
        self.assertEqual(res["status"], "converging")
        self.assertEqual(res["zone"], "green")

        # 6 -> 4 -> 4 (net drop 4 < 6) -> green; then 6 -> 4 -> 4 -> 1 -> green
        self.assertEqual(review_bridge.evaluate_inner_convergence([6, 4, 4])["status"], "converging")
        self.assertEqual(review_bridge.evaluate_inner_convergence([6, 4, 4, 1])["status"], "converging")

        # Slow steady drop 8 -> 7 -> 6 -> 5 -> 4 -> 3 -> green
        self.assertEqual(review_bridge.evaluate_inner_convergence([8, 7, 6, 5, 4, 3])["status"], "converging")

        # 3 -> 4 -> 3 with distinct ordinary bugs (no qualitative signal) -> yellow inconclusive continue
        res_inc = review_bridge.evaluate_inner_convergence([3, 4, 3], [])
        self.assertEqual(res_inc["status"], "inconclusive_continue")
        self.assertEqual(res_inc["zone"], "yellow_continue")

        # 3 -> 4 -> 3 with piecemeal structural signal -> yellow escalate
        res_esc = review_bridge.evaluate_inner_convergence([3, 4, 3], ["patch_spawned_regression"])
        self.assertEqual(res_esc["status"], "escalate")
        self.assertEqual(res_esc["zone"], "yellow_escalate")

        # 3 -> 3 -> 3 and 1 -> 1 -> 1 with repeated hits -> escalate at R3
        self.assertEqual(
            review_bridge.evaluate_inner_convergence([3, 3, 3], ["repeated_mechanism_hit"])["status"],
            "escalate",
        )
        self.assertEqual(
            review_bridge.evaluate_inner_convergence([1, 1, 1], ["domain_escape_drift"])["status"],
            "escalate",
        )

        # 5-round net-stall backstop: 3 -> 4 -> 3 -> 4 -> 3 escalates even with zero qualitative signals
        res_red = review_bridge.evaluate_inner_convergence([3, 4, 3, 4, 3], [])
        self.assertEqual(res_red["status"], "escalate")
        self.assertEqual(res_red["zone"], "red")

    def test_invalid_signals_rejected(self) -> None:
        with self.assertRaises(review_bridge.BridgeError):
            review_bridge.evaluate_inner_convergence([3, 3, 3], ["made_up_signal"])


class ModeHeaderAndCommandParsingTests(unittest.TestCase):
    def test_valid_and_invalid_mode_headers(self) -> None:
        meta = review_bridge.parse_mode_header(
            "mode: AUDIT_TRIAGE\n"
            "audit_round: 2\n"
            "inner_round: 0\n"
            "blocking_history: []\n"
            "open_tickets: [F2-1, F2-2]\n\n"
            "Body text here."
        )
        self.assertEqual(meta["mode"], "AUDIT_TRIAGE")
        self.assertEqual(meta["audit_round"], 2)
        self.assertEqual(meta["inner_round"], 0)
        self.assertEqual(meta["blocking_history"], [])
        self.assertEqual(meta["open_tickets"], ["F2-1", "F2-2"])

        reg = review_bridge.parse_mode_header(
            "mode: REGRESSION_REVIEW\n"
            "audit_round: 1\n"
            "inner_round: 3\n"
            "blocking_history: [3, 4, 2]\n"
            "open_tickets: [F1-1]\n"
        )
        self.assertEqual(reg["blocking_history"], [3, 4, 2])
        self.assertEqual(reg["inner_round"], 3)

        # Missing mode fails closed
        with self.assertRaises(review_bridge.BridgeError):
            review_bridge.parse_mode_header("audit_round: 1\n\nNo mode")

        # AUDIT_TRIAGE with inner_round > 0 fails closed
        with self.assertRaises(review_bridge.BridgeError):
            review_bridge.parse_mode_header("mode: AUDIT_TRIAGE\naudit_round: 1\ninner_round: 1\n")

        # REGRESSION_REVIEW with inner_round == 0 fails closed
        with self.assertRaises(review_bridge.BridgeError):
            review_bridge.parse_mode_header("mode: REGRESSION_REVIEW\naudit_round: 1\ninner_round: 0\n")

    def test_parse_notify_waiter_command_strict(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, _, _ = _make_workspace(tmp)
            ok = review_bridge.parse_notify_waiter_command(
                "python3 -B scripts/review_waiter.py --entry 5 --poll 10 --timeout 600",
                root=root,
                cwd=root,
            )
            self.assertIsNotNone(ok)
            assert ok is not None
            self.assertEqual(ok[0], 5)

            # Shell chaining rejected
            self.assertIsNone(
                review_bridge.parse_notify_waiter_command(
                    "python3 -B scripts/review_waiter.py --entry 5 && echo hi",
                    root=root,
                    cwd=root,
                )
            )
            # Wrong script rejected
            self.assertIsNone(
                review_bridge.parse_notify_waiter_command(
                    "python3 -B scripts/exchange.py --entry 5",
                    root=root,
                    cwd=root,
                )
            )
            # NaN poll rejected
            self.assertIsNone(
                review_bridge.parse_notify_waiter_command(
                    "python3 -B scripts/review_waiter.py --entry 5 --poll nan",
                    root=root,
                    cwd=root,
                )
            )


class BridgeHookAndWorkerTests(unittest.TestCase):
    def test_pretool_stop_waiter_handshake_and_worker(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            launched: list[str] = []

            def fake_launcher(job_id: str) -> int:
                launched.append(job_id)
                return os.getpid()

            def fake_sandbox_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
                self.assertIn("ask", cmd)
                prompt_text = Path(cmd[-1]).read_text(encoding="utf-8")
                self.assertIn("USER-AUTHORIZED MODE: `REGRESSION_REVIEW`", prompt_text)
                self.assertIn("out/ref/rerbr/", prompt_text)
                stdout = (
                    "session_id: ses_test_123\n"
                    "reply_file: out/opencode-sandbox/replies/test.md\n"
                    "--- reply ---\n"
                    "blocking_count: 0\n"
                    "REGRESSION_REVIEW: CLEAN\n"
                    "All tickets verified.\n"
                )
                return subprocess.CompletedProcess(cmd, 0, stdout=stdout, stderr="")

            bridge = review_bridge.ReviewBridge(
                root=root,
                state_dir=state_dir,
                worker_launcher=fake_launcher,
                sandbox_runner=fake_sandbox_runner,
            )
            conv_id = "conv-rbr-001"
            bridge.arm(conv_id, model="openai/gpt-6.2-sol#max")

            # Post valid REGRESSION_REVIEW handoff (#3)
            posted = exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "mode: REGRESSION_REVIEW\naudit_round: 1\ninner_round: 1\nblocking_history: []\nopen_tickets: [F1-1]\n\nFixed F1-1.",
            )
            entry_id = posted["id"]
            self.assertEqual(entry_id, 3)

            waiter_cmd = f"python3 -B scripts/review_waiter.py --entry {entry_id} --poll 5"
            transcript = _write_transcript(
                Path(tmp) / "transcript.jsonl",
                [{"type": "USER_INPUT", "content": "run review"}],
            )

            # PreToolUse arms one-shot waiter token
            pre_outcome = bridge.pre_tool(
                {
                    "hookEventName": "PreToolUse",
                    "conversationId": conv_id,
                    "cwd": str(root),
                    "stepIdx": 12,
                    "transcriptPath": str(transcript),
                    "toolCall": {"name": "run_command", "args": {"CommandLine": waiter_cmd}},
                }
            )
            self.assertEqual(pre_outcome, "armed")
            self.assertTrue(bridge.notify_waiter_path().is_file())

            # Stop with an unrelated running task MUST defer (fail closed!)
            bad_transcript = _write_transcript(
                Path(tmp) / "bad_transcript.jsonl",
                [
                    {"type": "USER_INPUT", "content": "run review"},
                    {
                        "step_index": 99,
                        "status": "RUNNING",
                        "command": "cargo test --workspace",
                        "content": "Tool is running as a background task with task id: conv/task-99",
                    },
                ],
            )
            bad_stop = bridge.hook(
                {
                    "hookEventName": "Stop",
                    "conversationId": conv_id,
                    "cwd": str(root),
                    "terminationReason": "NO_TOOL_CALL",
                    "continuationActive": False,
                    "fullyIdle": False,
                    "transcriptPath": str(bad_transcript),
                }
            )
            self.assertEqual(bad_stop, "background-work")
            self.assertEqual(launched, [])
            # Valid token preserved when unrelated task blocked Stop
            self.assertTrue(bridge.notify_waiter_path().is_file())

            # Stop with the exact armed notify-waiter task running -> queues job & consumes token!
            good_transcript = _write_transcript(
                Path(tmp) / "good_transcript.jsonl",
                [
                    {"type": "USER_INPUT", "content": "run review"},
                    {
                        "step_index": 12,
                        "status": "RUNNING",
                        "command": waiter_cmd,
                        "content": f"Tool is running as a background task with task id: conv/task-12\n{waiter_cmd}",
                    },
                ],
            )
            stop_outcome = bridge.hook(
                {
                    "hookEventName": "Stop",
                    "conversationId": conv_id,
                    "cwd": str(root),
                    "terminationReason": "NO_TOOL_CALL",
                    "continuationActive": False,
                    "fullyIdle": False,
                    "transcriptPath": str(good_transcript),
                }
            )
            self.assertEqual(stop_outcome, "queued")
            self.assertEqual(len(launched), 1)
            self.assertFalse(bridge.notify_waiter_path().is_file())

            # Duplicate Stop for same entry is ignored
            dup = bridge.hook(
                {
                    "hookEventName": "Stop",
                    "conversationId": conv_id,
                    "cwd": str(root),
                    "terminationReason": "NO_TOOL_CALL",
                    "continuationActive": False,
                    "fullyIdle": True,
                }
            )
            self.assertEqual(dup, "already-admitted")

            # Run worker -> writes GPT reply to agent-exchange.md and sets job state=reviewed
            job_id = launched[0]
            res_job = bridge.run_worker(job_id)
            self.assertEqual(res_job["state"], "reviewed")
            self.assertEqual(res_job["gpt_entry_id"], 4)
            self.assertEqual(res_job["blocking_count"], 0)
            self.assertEqual(res_job["session_id"], "ses_test_123")

            cur = exchange.Exchange(ex_file)
            self.assertEqual(cur.entries["gpt"]["id"], 4)
            self.assertIn("REGRESSION_REVIEW: CLEAN", cur.entries["gpt"]["body"])
            self.assertIn("Fixed F1-1.", cur.entries["gemini"]["body"])

            # Waiter sees terminal state immediately without opening agent-exchange.md or prompt.md
            opened_paths: list[str] = []
            real_read_text = Path.read_text

            def tracked_read_text(self_path: Path, *args, **kwargs):
                opened_paths.append(str(self_path))
                return real_read_text(self_path, *args, **kwargs)

            with mock.patch.object(Path, "read_text", tracked_read_text):
                code, line = review_waiter.wait_for_review(
                    entry=entry_id,
                    state_dir=state_dir,
                    poll=1.0,
                    timeout=10.0,
                )
            self.assertEqual(code, 0)
            self.assertIn("NOTIFY: GPT review finished", line)
            self.assertIn("Do not read the review", line)
            self.assertTrue(opened_paths)
            for opened_path in opened_paths:
                self.assertNotIn("agent-exchange.md", opened_path)
                self.assertNotIn("prompt.md", opened_path)

    def test_worker_auth_expired_and_oversized_marker_sanitization(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            launched: list[str] = []

            def auth_fail_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
                return subprocess.CompletedProcess(
                    cmd,
                    1,
                    stdout="session_id: ses_expired\n--- reply ---\n",
                    stderr="errors:\n  - This ChatGPT sign-in has expired or was revoked. Connect again.\n",
                )

            bridge = review_bridge.ReviewBridge(
                root=root,
                state_dir=state_dir,
                worker_launcher=lambda jid: (launched.append(jid) or 12345),
                sandbox_runner=auth_fail_runner,
            )
            bridge.arm("conv-auth")
            exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "mode: AUDIT_TRIAGE\naudit_round: 1\ninner_round: 0\nblocking_history: []\nopen_tickets: [F1-1]\n\nTicket.",
            )
            self.assertEqual(
                bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": "conv-auth",
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": True,
                    }
                ),
                "queued",
            )
            job = bridge.run_worker(launched[0])
            self.assertEqual(job["state"], "auth_expired")

            code, line = review_waiter.wait_for_review(entry=3, state_dir=state_dir, poll=1.0, timeout=5.0)
            self.assertEqual(code, 2)
            self.assertIn("state=auth_expired", line)

            # Verify marker + size sanitization helper keeps huge replies postable
            huge = "<!-- end gpt -->\n" + ("A" * (exchange.MAX_ENTRY_BYTES + 2000))
            safe = review_bridge._sanitize_reply_for_exchange(huge, "out/opencode-sandbox/replies/big.md")
            self.assertLessEqual(len(safe.encode("utf-8")), exchange.MAX_ENTRY_BYTES)
            self.assertIsNone(exchange.MARKER.search(safe))
            self.assertIn("out/opencode-sandbox/replies/big.md", safe)

    def test_stop_rejects_missing_mode_header_and_subagent(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            bridge = review_bridge.ReviewBridge(
                root=root,
                state_dir=state_dir,
                worker_launcher=lambda _jid: 999,
            )
            bridge.arm("conv-strict")
            exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "No mode header at all.",
            )
            # Subagent ignored
            self.assertEqual(
                bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": "conv-strict",
                        "agentId": "sub-1",
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": True,
                    }
                ),
                "subagent",
            )
            # Main session Stop with missing mode header marks job rejected
            self.assertEqual(
                bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": "conv-strict",
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": True,
                    }
                ),
                "rejected",
            )
            code, line = review_waiter.wait_for_review(entry=3, state_dir=state_dir, poll=1.0, timeout=5.0)
            self.assertEqual(code, 2)
            self.assertIn("state=rejected", line)


class WaiterEdgeCaseTests(unittest.TestCase):
    def test_dead_worker_and_timeout_and_startup_grace(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, _ = _make_workspace(tmp)
            bridge = review_bridge.ReviewBridge(root=root, state_dir=state_dir)
            bridge.arm("conv-wait")

            now = [datetime.datetime(2026, 11, 30, 12, 0, 0, tzinfo=datetime.timezone.utc)]

            def fake_clock() -> datetime.datetime:
                return now[0]

            def fake_sleep(sec: float) -> None:
                now[0] = now[0] + datetime.timedelta(seconds=sec)

            # Startup grace expires when job never appears -> exit 4
            code, line = review_waiter.wait_for_review(
                entry=99,
                state_dir=state_dir,
                poll=2.0,
                timeout=30.0,
                wait_job_grace=4.0,
                clock=fake_clock,
                sleep=fake_sleep,
            )
            self.assertEqual(code, 4)
            self.assertIn("no review job found", line)

            # Running job whose worker PID dies -> exit 2 after dead_grace
            jid = "deadjob123456"
            jpath = state_dir / "jobs" / jid / "job.json"
            review_bridge.atomic_json(
                jpath,
                {
                    "job_id": jid,
                    "conversation_id": "conv-wait",
                    "entry_id": 5,
                    "mode": "AUDIT_TRIAGE",
                    "state": "running",
                    "worker_pid": 424242,
                    "created_at": fake_clock().isoformat(),
                },
            )
            code, line = review_waiter.wait_for_review(
                entry=5,
                state_dir=state_dir,
                poll=5.0,
                timeout=60.0,
                dead_grace=10.0,
                clock=fake_clock,
                sleep=fake_sleep,
                alive_checker=lambda _pid: False,
            )
            self.assertEqual(code, 2)
            self.assertIn("exited before marking", line)

            # Live worker hitting timeout -> exit 5
            code, line = review_waiter.wait_for_review(
                entry=5,
                state_dir=state_dir,
                poll=5.0,
                timeout=15.0,
                clock=fake_clock,
                sleep=fake_sleep,
                alive_checker=lambda _pid: True,
            )
            self.assertEqual(code, 5)
            self.assertIn("timed out", line)

    def test_cli_rejects_nonfinite_flags(self) -> None:
        self.assertEqual(review_waiter.main(["--poll", "nan"]), 4)
        self.assertEqual(review_waiter.main(["--timeout", "inf"]), 4)
        self.assertEqual(review_waiter.main(["--poll", "0.1"]), 4)

    def test_oneshot_timer_completion_and_waiter_skip_logging(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            bridge = review_bridge.ReviewBridge(root=root, state_dir=state_dir)
            conv_id = "conv-timer-001"
            bridge.arm(conv_id)
            exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "mode: REGRESSION_REVIEW\naudit_round: 1\ninner_round: 1\nblocking_history: []\nopen_tickets: [T-1]\n\nFixed.",
            )

            # A fired one-shot Timer emits sender=<tid> content=<Prompt>, not 'Task id ... finished'
            fired_timer_transcript = _write_transcript(
                Path(tmp) / "fired_timer.jsonl",
                [
                    {
                        "step_index": 10,
                        "type": "GENERIC",
                        "status": "RUNNING",
                        "content": (
                            "Created At: 2026-11-30T10:00:00Z\n"
                            "Tool is running as a background task with task id: conv-timer-001/task-10\n"
                            "Task Description: Timer: 6m, Prompt: Check status\n"
                        ),
                    },
                    {
                        "step_index": 11,
                        "type": "SYSTEM_MESSAGE",
                        "status": "DONE",
                        "content": (
                            "The following is a <SYSTEM_MESSAGE> not actually sent by the user. "
                            "It is provided by the system as important information to pay attention to.\n\n"
                            "<SYSTEM_MESSAGE>\n"
                            "[Message] timestamp=2026-11-30T10:06:00Z sender=conv-timer-001/task-10 "
                            "priority=MESSAGE_PRIORITY_HIGH content=Check status\n"
                            "</SYSTEM_MESSAGE>"
                        ),
                    },
                ],
            )
            self.assertEqual(review_bridge._active_running_steps(review_bridge._parse_jsonl_lf(fired_timer_transcript)), [])

            waiter_cmd = "python3 -B scripts/review_waiter.py --entry 3 --poll 5"
            self.assertEqual(
                bridge.pre_tool(
                    {
                        "hookEventName": "PreToolUse",
                        "conversationId": conv_id,
                        "cwd": str(root),
                        "stepIdx": 20,
                        "transcriptPath": str(fired_timer_transcript),
                        "toolCall": {"name": "run_command", "args": {"CommandLine": waiter_cmd}},
                    }
                ),
                "armed",
            )

            # An unfired timer still blocks pre_tool and logs notify-waiter-skipped
            unfired_transcript = _write_transcript(
                Path(tmp) / "unfired_timer.jsonl",
                [
                    {
                        "step_index": 12,
                        "type": "GENERIC",
                        "status": "RUNNING",
                        "content": (
                            "Created At: 2026-11-30T10:10:00Z\n"
                            "Tool is running as a background task with task id: conv-timer-001/task-12\n"
                            "Task Description: Timer: 6m, Prompt: Pending\n"
                        ),
                    },
                ],
            )
            self.assertEqual(
                bridge.pre_tool(
                    {
                        "hookEventName": "PreToolUse",
                        "conversationId": conv_id,
                        "cwd": str(root),
                        "stepIdx": 21,
                        "transcriptPath": str(unfired_transcript),
                        "toolCall": {"name": "run_command", "args": {"CommandLine": waiter_cmd}},
                    }
                ),
                "other-running-tasks",
            )
            events = [json.loads(l) for l in (state_dir / "events.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertEqual(events[-1]["event"], "notify-waiter-skipped")
            self.assertEqual(events[-1]["reason"], "other-running-tasks")
            self.assertEqual(events[-1]["active_steps"], [12])

    def test_oneshot_timer_requires_exact_prompt_match(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            wrong_prompt_transcript = _write_transcript(
                Path(tmp) / "wrong_timer_prompt.jsonl",
                [
                    {
                        "step_index": 10,
                        "type": "GENERIC",
                        "status": "RUNNING",
                        "content": (
                            "Tool is running as a background task with task id: conv-t/task-10\n"
                            "Task Description: Timer: 30s, Prompt: Exact prompt text\n"
                        ),
                    },
                    {
                        "step_index": 11,
                        "type": "SYSTEM_MESSAGE",
                        "status": "DONE",
                        "content": (
                            "<SYSTEM_MESSAGE>\n"
                            "[Message] timestamp=2026-12-01T10:00:30Z sender=conv-t/task-10 "
                            "priority=MESSAGE_PRIORITY_HIGH content=Some other message\n"
                            "</SYSTEM_MESSAGE>"
                        ),
                    },
                ],
            )
            active = review_bridge._active_running_steps(review_bridge._parse_jsonl_lf(wrong_prompt_transcript))
            self.assertEqual(len(active), 1)
            self.assertEqual(active[0]["step_index"], 10)

    def test_fast_worker_state_not_clobbered_by_hook_spawn(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            bridge_holder: list[review_bridge.ReviewBridge] = []

            def fast_runner(cmd: list[str]) -> subprocess.CompletedProcess[str]:
                return subprocess.CompletedProcess(
                    cmd,
                    0,
                    stdout="session_id: ses_fast\nreply_file: out/opencode-sandbox/replies/fast.md\n--- reply ---\nConfirmed.\n",
                    stderr="",
                )

            def sync_launcher(job_id: str) -> int:
                # Simulates a worker that finishes completely BEFORE hook() records worker_pid.
                res = bridge_holder[0].run_worker(job_id)
                self.assertEqual(res["state"], "reviewed")
                return 77777

            bridge = review_bridge.ReviewBridge(
                root=root,
                state_dir=state_dir,
                worker_launcher=sync_launcher,
                sandbox_runner=fast_runner,
            )
            bridge_holder.append(bridge)
            bridge.arm("conv-fast")
            exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "mode: AUDIT_TRIAGE\naudit_round: 1\ninner_round: 0\nblocking_history: []\nopen_tickets: [T-1]\n\nCheck.",
            )
            outcome = bridge.hook(
                {
                    "hookEventName": "Stop",
                    "conversationId": "conv-fast",
                    "cwd": str(root),
                    "terminationReason": "NO_TOOL_CALL",
                    "continuationActive": False,
                    "fullyIdle": True,
                }
            )
            self.assertEqual(outcome, "queued")
            job_id = bridge.make_job_id("conv-fast", 3)
            saved = review_bridge.read_json(bridge.job_path(job_id))
            self.assertEqual(saved["state"], "reviewed")
            self.assertEqual(saved["gpt_entry_id"], 4)
            self.assertEqual(saved["worker_pid"], os.getpid())

    def test_pretool_fails_closed_on_missing_transcript_and_bad_step(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            bridge = review_bridge.ReviewBridge(root=root, state_dir=state_dir)
            bridge.arm("conv-pre")
            exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "mode: AUDIT_TRIAGE\naudit_round: 1\ninner_round: 0\nblocking_history: []\nopen_tickets: [T-1]\n\nCheck.",
            )
            cmd = "python3 -B scripts/review_waiter.py --entry 3 --poll 5"
            # Missing transcriptPath must fail closed (never arm token)
            res_missing = bridge.pre_tool(
                {
                    "hookEventName": "PreToolUse",
                    "conversationId": "conv-pre",
                    "cwd": str(root),
                    "stepIdx": 5,
                    "toolCall": {"name": "run_command", "args": {"CommandLine": cmd}},
                }
            )
            self.assertEqual(res_missing, "no-transcript")
            self.assertFalse(bridge.notify_waiter_path().is_file())

            # Non-int / negative stepIdx must fail closed
            transcript = _write_transcript(Path(tmp) / "ok.jsonl", [{"type": "USER_INPUT", "content": "hi"}])
            res_bad_step = bridge.pre_tool(
                {
                    "hookEventName": "PreToolUse",
                    "conversationId": "conv-pre",
                    "cwd": str(root),
                    "stepIdx": -1,
                    "transcriptPath": str(transcript),
                    "toolCall": {"name": "run_command", "args": {"CommandLine": cmd}},
                }
            )
            self.assertEqual(res_bad_step, "bad-step")
            self.assertFalse(bridge.notify_waiter_path().is_file())

    def test_strict_waiter_matching_and_fully_idle_transcript_guard(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            launched: list[str] = []
            bridge = review_bridge.ReviewBridge(
                root=root,
                state_dir=state_dir,
                worker_launcher=lambda jid: (launched.append(jid) or os.getpid()),
            )
            conv_id = "conv-strict-waiter"
            bridge.arm(conv_id)
            exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "mode: AUDIT_TRIAGE\naudit_round: 1\ninner_round: 0\nblocking_history: []\nopen_tickets: [T-1]\n\nCheck.",
            )
            waiter_cmd = "python3 -B scripts/review_waiter.py --entry 3 --poll 5"
            clean_tr = _write_transcript(Path(tmp) / "clean.jsonl", [{"type": "USER_INPUT", "content": "go"}])
            self.assertEqual(
                bridge.pre_tool(
                    {
                        "hookEventName": "PreToolUse",
                        "conversationId": conv_id,
                        "cwd": str(root),
                        "stepIdx": 15,
                        "transcriptPath": str(clean_tr),
                        "toolCall": {"name": "run_command", "args": {"CommandLine": waiter_cmd}},
                    }
                ),
                "armed",
            )

            # 1) Same step_index but DIFFERENT command must NOT pass (closes old `or idx_matches` hole)
            wrong_cmd_tr = _write_transcript(
                Path(tmp) / "wrong_cmd.jsonl",
                [
                    {"type": "USER_INPUT", "content": "go"},
                    {
                        "step_index": 15,
                        "status": "RUNNING",
                        "command": "cargo test --workspace",
                        "content": "Tool is running as a background task with task id: conv/t15",
                    },
                ],
            )
            self.assertEqual(
                bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": conv_id,
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": False,
                        "transcriptPath": str(wrong_cmd_tr),
                    }
                ),
                "background-work",
            )

            # 2) Substring mention inside another line must NOT pass (closes old `in step_content` hole)
            substr_tr = _write_transcript(
                Path(tmp) / "substr.jsonl",
                [
                    {"type": "USER_INPUT", "content": "go"},
                    {
                        "step_index": 15,
                        "status": "RUNNING",
                        "content": f"Tool is running as a background task with task id: conv/t15\necho {waiter_cmd} && cargo test",
                    },
                ],
            )
            self.assertEqual(
                bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": conv_id,
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": False,
                        "transcriptPath": str(substr_tr),
                    }
                ),
                "background-work",
            )

            # 3) fullyIdle=True with an active RUNNING task in transcriptPath MUST defer
            self.assertEqual(
                bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": conv_id,
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": True,
                        "transcriptPath": str(wrong_cmd_tr),
                    }
                ),
                "background-work",
            )

            # 4) Real Antigravity transcript shape: CommandLine on preceding MODEL PLANNER_RESPONSE tool_calls
            planner_tr = _write_transcript(
                Path(tmp) / "planner_tc.jsonl",
                [
                    {"step_index": 13, "type": "USER_INPUT", "content": "go"},
                    {
                        "step_index": 14,
                        "type": "PLANNER_RESPONSE",
                        "source": "MODEL",
                        "status": "DONE",
                        "tool_calls": [
                            {
                                "name": "run_command",
                                "args": {"CommandLine": json.dumps(waiter_cmd)},
                            }
                        ],
                    },
                    {
                        "step_index": 15,
                        "type": "GENERIC",
                        "status": "RUNNING",
                        "content": "Tool is running as a background task with task id: conv/t15",
                    },
                ],
            )
            self.assertEqual(
                bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": conv_id,
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": False,
                        "transcriptPath": str(planner_tr),
                    }
                ),
                "queued",
            )
            self.assertEqual(len(launched), 1)

    def test_release_wedged_worker_and_retry_failed_job(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            launched: list[str] = []
            alive = [True]

            bridge = review_bridge.ReviewBridge(
                root=root,
                state_dir=state_dir,
                worker_launcher=lambda jid: (launched.append(jid) or 54321),
                alive_checker=lambda _pid: alive[0],
            )
            bridge.arm("conv-rel")
            exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "mode: AUDIT_TRIAGE\naudit_round: 1\ninner_round: 0\nblocking_history: []\nopen_tickets: [T-1]\n\nCheck.",
            )
            self.assertEqual(
                bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": "conv-rel",
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": True,
                    }
                ),
                "queued",
            )
            job_id = launched[0]

            # Cannot release while worker PID is alive without force=True
            with self.assertRaises(review_bridge.BridgeError):
                bridge.release(job_id)

            # Simulate worker crash (SIGKILL): round_report flags wedged, release transitions to failed
            alive[0] = False
            report = "\n".join(bridge.round_report("conv-rel"))
            self.assertIn("worker_alive=False", report)
            self.assertIn("wedged", report)

            released = bridge.release()
            self.assertEqual(released["state"], "failed")
            self.assertIn("exited before marking job terminal", released["error"])
            self.assertIsNone(bridge.active_job())

            # Retry re-dispatches failed job with attempt=2
            retried = bridge.retry(job_id)
            self.assertEqual(retried["state"], "queued")
            self.assertEqual(retried["attempt"], 2)
            self.assertEqual(len(launched), 2)

            # Cannot retry while active
            with self.assertRaises(review_bridge.BridgeError):
                bridge.retry(job_id)

    def test_waiter_rechecks_pairing_before_exit_and_prefers_active_job(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, _ = _make_workspace(tmp)
            bridge = review_bridge.ReviewBridge(root=root, state_dir=state_dir)
            bridge.arm("conv-w")

            # Active older job (#4) vs terminal newer job (#5): unscoped find_job prefers active
            review_bridge.atomic_json(
                state_dir / "jobs" / "job4" / "job.json",
                {
                    "job_id": "job4",
                    "conversation_id": "conv-w",
                    "entry_id": 4,
                    "mode": "AUDIT_TRIAGE",
                    "state": "running",
                    "worker_pid": 99999,
                    "created_at": "2026-12-01T10:00:00+00:00",
                },
            )
            review_bridge.atomic_json(
                state_dir / "jobs" / "job5" / "job.json",
                {
                    "job_id": "job5",
                    "conversation_id": "conv-w",
                    "entry_id": 5,
                    "mode": "AUDIT_TRIAGE",
                    "state": "reviewed",
                    "gpt_entry_id": 6,
                    "created_at": "2026-12-01T11:00:00+00:00",
                },
            )
            picked = review_waiter.find_job(state_dir, "conv-w")
            self.assertIsNotNone(picked)
            assert picked is not None
            self.assertEqual(picked["job_id"], "job4")

            # Disabling pairing right as dead_grace triggers must return exit 4, NOT exit 2
            now = [datetime.datetime(2026, 12, 1, 12, 0, 0, tzinfo=datetime.timezone.utc)]

            def fake_clock() -> datetime.datetime:
                return now[0]

            def fake_sleep(sec: float) -> None:
                now[0] = now[0] + datetime.timedelta(seconds=sec)

            checks = [0]

            def dead_and_turn_off(_pid: int) -> bool:
                checks[0] += 1
                if checks[0] >= 2:
                    bridge.off()
                return False

            code, line = review_waiter.wait_for_review(
                entry=4,
                state_dir=state_dir,
                poll=5.0,
                timeout=60.0,
                dead_grace=5.0,
                clock=fake_clock,
                sleep=fake_sleep,
                alive_checker=dead_and_turn_off,
            )
            self.assertEqual(code, 4)
            self.assertIn("turned off", line)

            # Same check at timeout: disabling pairing right as timeout hits returns exit 4, NOT exit 5
            bridge.arm("conv-w")
            t_checks = [0]

            def live_then_turn_off(_pid: int) -> bool:
                t_checks[0] += 1
                if t_checks[0] >= 2:
                    bridge.off()
                return True

            code2, line2 = review_waiter.wait_for_review(
                entry=4,
                state_dir=state_dir,
                poll=5.0,
                timeout=5.0,
                clock=fake_clock,
                sleep=fake_sleep,
                alive_checker=live_then_turn_off,
            )
            self.assertEqual(code2, 4)
            self.assertIn("turned off", line2)

    def test_hook_detects_midflight_exchange_change_under_lock(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root, state_dir, ex_file = _make_workspace(tmp)
            bridge = review_bridge.ReviewBridge(root=root, state_dir=state_dir, worker_launcher=lambda _j: 11111)
            bridge.arm("conv-race")
            exchange.post(
                ex_file,
                state_dir / "exchange-history.jsonl",
                "gemini",
                "yes",
                1,
                "mode: AUDIT_TRIAGE\naudit_round: 1\ninner_round: 0\nblocking_history: []\nopen_tickets: [T-1]\n\nV1.",
            )
            real_latest = bridge.latest_gemini_entry
            calls = [0]

            def mutated_on_second_read():
                calls[0] += 1
                if calls[0] == 2:
                    exchange.post(
                        ex_file,
                        state_dir / "exchange-history.jsonl",
                        "gemini",
                        "yes",
                        2,
                        "mode: AUDIT_TRIAGE\naudit_round: 1\ninner_round: 0\nblocking_history: []\nopen_tickets: [T-2]\n\nV2.",
                    )
                return real_latest()

            with mock.patch.object(bridge, "latest_gemini_entry", side_effect=mutated_on_second_read):
                outcome = bridge.hook(
                    {
                        "hookEventName": "Stop",
                        "conversationId": "conv-race",
                        "cwd": str(root),
                        "terminationReason": "NO_TOOL_CALL",
                        "continuationActive": False,
                        "fullyIdle": True,
                    }
                )
            self.assertEqual(outcome, "exchange-changed")
            self.assertIsNone(bridge.active_job())


if __name__ == "__main__":
    unittest.main()
