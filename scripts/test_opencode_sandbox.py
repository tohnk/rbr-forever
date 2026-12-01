#!/usr/bin/env python3
"""Unit tests for `scripts/opencode-sandbox` policy generation, JSONC stripping, and clean-room env."""

from __future__ import annotations

import importlib.machinery
import importlib.util
import os
import unittest
from pathlib import Path
from unittest import mock

SCRIPTS_DIR = Path(__file__).resolve().parent
SANDBOX_SCRIPT = SCRIPTS_DIR / "opencode-sandbox"


def _load_sandbox_module():
    loader = importlib.machinery.SourceFileLoader("opencode_sandbox_testmod", str(SANDBOX_SCRIPT))
    spec = importlib.util.spec_from_loader("opencode_sandbox_testmod", loader)
    assert spec is not None
    mod = importlib.util.module_from_spec(spec)
    loader.exec_module(mod)
    return mod


class OpencodeSandboxTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.mod = _load_sandbox_module()

    def test_strip_jsonc_preserves_strings_and_removes_comments_and_trailing_commas(self) -> None:
        raw = """
        {
          // line comment
          "url": "https://example.com//not-a-comment",
          /* block comment */
          "items": [1, 2,],
        }
        """
        cleaned = self.mod.strip_jsonc(raw)
        import json

        parsed = json.loads(cleaned)
        self.assertEqual(parsed["url"], "https://example.com//not-a-comment")
        self.assertEqual(parsed["items"], [1, 2])

    def test_seatbelt_profile_is_default_deny_and_quarantines_rerbr_last(self) -> None:
        prof = self.mod.build_seatbelt_profile()
        # Default-deny writes appear BEFORE write allowlist
        idx_deny_write = prof.index("(deny file-write*)")
        idx_allow_write = prof.index("(allow file-write*")
        self.assertLess(idx_deny_write, idx_allow_write)

        # Repo root and root files (e.g., stage-b-backlog.md) must NOT appear in write allowlist
        allow_write_block = prof[idx_allow_write : prof.index("\n)\n", idx_allow_write) + 3]
        self.assertNotIn("stage-b-backlog.md", allow_write_block)
        self.assertNotIn(f'(subpath "{self.mod.REPO_ROOT}")', allow_write_block)
        self.assertIn(f'(subpath "{self.mod.SCRATCH_DIR}")', allow_write_block)
        self.assertIn(f'(subpath "{self.mod.SANDBOX_CARGO_HOME}")', allow_write_block)

        # Final hard quarantine overrides earlier allow-reads (must include specific file-read-data/xattr ops!)
        idx_allow_read = prof.index("(allow file-read-data file-read-xattr")
        idx_quarantine = prof.index("(deny file-read* file-read-data file-read-xattr file-write*")
        self.assertLess(idx_allow_read, idx_quarantine)
        quarantine_block = prof[idx_quarantine : prof.index("\n)\n", idx_quarantine) + 3]
        self.assertIn(str(self.mod.REPO_ROOT / "out" / "ref"), quarantine_block)
        self.assertIn(str(self.mod.AUTH_HOME), quarantine_block)
        self.assertIn(str(self.mod.PROXY_LOGS_DIR), quarantine_block)
        self.assertIn(str(self.mod.GLOBAL_CONFIG_DIR), quarantine_block)
        self.assertIn("credentials.toml", quarantine_block)

        # Escape binaries, Mach services, signal isolation, and zero-network default present
        for prog in ("/usr/bin/open", "/usr/bin/osascript", "/usr/bin/pbpaste", "/usr/bin/security"):
            self.assertIn(prog, prof)
        for svc in ("com.apple.SecurityServer", "com.apple.pasteboard.1", "com.apple.coreservices.appleevents"):
            self.assertIn(svc, prof)
        self.assertIn("(deny signal)", prof)
        self.assertIn("(allow signal (target same-sandbox))", prof)
        self.assertIn("(deny network-outbound network-bind network-inbound)", prof)
        self.assertNotIn("localhost:*", prof)
        self.assertNotIn("(allow network-outbound", prof)

        # Port-pinned profile allows ONLY the two exact localhost ports (no wildcard!)
        pinned = self.mod.build_seatbelt_profile(server_port=41234, proxy_port=41235)
        self.assertIn('(allow network-outbound (remote ip "localhost:41235") (remote ip "localhost:41234"))', pinned)
        self.assertIn('(allow network-bind network-inbound (local ip "localhost:41234"))', pinned)
        self.assertNotIn("localhost:*", pinned)

    def test_runtime_config_injects_proxy_placeholder_and_parse_model_spec(self) -> None:
        base = {"instructions": ["reviewer-workflow.md"]}
        rt = self.mod.build_runtime_config(base, proxy_port=45678)
        self.assertEqual(rt["providers"]["openai"]["settings"]["baseURL"], "http://127.0.0.1:45678/v1")
        self.assertEqual(rt["providers"]["openai"]["settings"]["apiKey"], self.mod.sandbox_proxy.PLACEHOLDER_KEY)
        self.assertEqual(rt["providers"]["openai"]["settings"]["transport"], "http")
        self.assertNotIn("providers", base)  # must not mutate caller dict

        self.assertEqual(self.mod.parse_model_spec("openai/gpt-6.2-sol#max"), ("openai", "gpt-6.2-sol", "max"))
        self.assertEqual(self.mod.parse_model_spec("openai/gpt-6-luna"), ("openai", "gpt-6-luna", None))
        with self.assertRaises(ValueError):
            self.mod.parse_model_spec("gpt-6.2-sol")

    def test_sandbox_env_is_clean_room_allowlist(self) -> None:
        poison = {
            **os.environ,
            "OPENAI_API_KEY": "sk-secret-test",
            "ANTHROPIC_API_KEY": "sk-ant-test",
            "GITHUB_TOKEN": "ghp_secret",
            "OPENCODE_SERVER_PASSWORD": "pw",
            "OPENCODE_SESSION_ID": "ses_leak",
        }
        with mock.patch.dict(os.environ, poison, clear=True):
            env = self.mod.sandbox_env()
        for forbidden in (
            "OPENAI_API_KEY",
            "ANTHROPIC_API_KEY",
            "GITHUB_TOKEN",
            "OPENCODE_SERVER_PASSWORD",
            "OPENCODE_SESSION_ID",
        ):
            self.assertNotIn(forbidden, env)
        self.assertEqual(env["HOME"], str(self.mod.SANDBOX_HOME))
        self.assertEqual(env["CARGO_HOME"], str(self.mod.SANDBOX_CARGO_HOME))
        self.assertEqual(env["CARGO_TARGET_DIR"], str(self.mod.CARGO_TARGET))
        self.assertEqual(env["OPENCODE_CONFIG_DIR"], str(self.mod.CONFIG_DIR))
        self.assertEqual(env["PYTHONDONTWRITEBYTECODE"], "1")

    def test_scrub_credentials_db_zeroes_raw_db_and_wal_pages(self) -> None:
        """T1-2: _scrub_credentials_db must remove credential rows AND leave zero canary bytes in .db / .db-wal."""
        import sqlite3
        import tempfile

        canary = b"eyJ_CANARY_OAUTH_SECRET_TOKEN_9876543210_MUST_BE_WIPED"
        for mode in ("DELETE", "WAL"):
            with self.subTest(journal_mode=mode), tempfile.TemporaryDirectory() as tmp:
                db = Path(tmp) / "opencode.db"
                con = sqlite3.connect(str(db))
                con.execute(f"PRAGMA journal_mode = {mode};")
                con.execute(
                    "CREATE TABLE credential (id TEXT PRIMARY KEY, integration_id TEXT, value TEXT NOT NULL)"
                )
                con.execute(
                    "INSERT INTO credential VALUES ('c1', 'openai', ?)",
                    (canary.decode("ascii"),),
                )
                con.commit()
                con.close()

                # Sanity check: canary exists in raw DB/WAL bytes before scrubbing
                before_bytes = b"".join(
                    p.read_bytes() for p in (db, Path(f"{db}-wal")) if p.is_file()
                )
                self.assertIn(canary, before_bytes)

                deleted = self.mod._scrub_credentials_db(db)
                self.assertEqual(deleted, 1)

                con2 = sqlite3.connect(str(db))
                self.assertEqual(con2.execute("SELECT COUNT(*) FROM credential").fetchone()[0], 0)
                con2.close()

                for p in (db, Path(f"{db}-wal"), Path(f"{db}-shm")):
                    if p.is_file():
                        self.assertNotIn(canary, p.read_bytes(), f"canary survived in {p.name}")


if __name__ == "__main__":
    unittest.main()
