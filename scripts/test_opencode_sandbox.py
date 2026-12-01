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

        # Final hard quarantine overrides earlier allow-reads
        idx_allow_read = prof.index("(allow file-read-data file-read-xattr")
        idx_quarantine = prof.index("(deny file-read* file-write*")
        self.assertLess(idx_allow_read, idx_quarantine)
        quarantine_block = prof[idx_quarantine : prof.index("\n)\n", idx_quarantine) + 3]
        self.assertIn(str(self.mod.REPO_ROOT / "out" / "ref"), quarantine_block)
        self.assertIn(str(self.mod.GLOBAL_CONFIG_DIR), quarantine_block)
        self.assertIn("credentials.toml", quarantine_block)

        # Escape binaries, Mach services, and signal isolation present
        for prog in ("/usr/bin/open", "/usr/bin/osascript", "/usr/bin/pbpaste", "/usr/bin/security"):
            self.assertIn(prog, prof)
        for svc in ("com.apple.SecurityServer", "com.apple.pasteboard.1", "com.apple.coreservices.appleevents"):
            self.assertIn(svc, prof)
        self.assertIn("(deny signal)", prof)
        self.assertIn("(allow signal (target same-sandbox))", prof)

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


if __name__ == "__main__":
    unittest.main()
