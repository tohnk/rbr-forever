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

    def test_t1_1_trust_boundary_separation_symlink_refusal_and_client_profile(self) -> None:
        import tempfile

        # Host-written files and offline MCP cache must live outside Seatbelt-writable dirs
        prof = self.mod.build_seatbelt_profile()
        idx_allow_write = prof.index("(allow file-write*")
        allow_write_block = prof[idx_allow_write : prof.index("\n)\n", idx_allow_write) + 3]
        self.assertNotIn(str(self.mod.HOST_STATE_DIR), allow_write_block)
        self.assertNotIn(str(self.mod.NPM_CACHE_DIR), allow_write_block)
        self.assertEqual(self.mod.ACTIVE_SESSION_FILE.parent, self.mod.HOST_STATE_DIR)
        self.assertEqual(self.mod.DEFAULT_MODEL_FILE.parent, self.mod.HOST_STATE_DIR)
        self.assertEqual(self.mod.SANDBOX_NPM_CACHE_DIR, self.mod.CACHE_HOME / "npm")

        # safe_write_text must NOT follow an existing symlink (atomically replaces symlink, victim untouched)
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            victim = t / "victim.txt"
            victim.write_text("UNTOUCHED", encoding="utf-8")
            os.chmod(victim, 0o644)
            link = t / "active_session"
            os.symlink(victim, link)
            self.mod.safe_write_text(link, "ses_new\n", mode=0o600)
            self.assertEqual(victim.read_text(encoding="utf-8"), "UNTOUCHED")
            self.assertEqual(victim.stat().st_mode & 0o777, 0o644)
            self.assertFalse(link.is_symlink())
            self.assertEqual(link.read_text(encoding="utf-8"), "ses_new\n")

            # safe_write_text refuses symlinked parent dir; safe_read_text refuses symlink
            real_dir = t / "real_dir"
            real_dir.mkdir()
            sym_dir = t / "sym_dir"
            os.symlink(real_dir, sym_dir)
            with self.assertRaisesRegex(RuntimeError, "symlinked directory"):
                self.mod.safe_write_text(sym_dir / "x", "hi")
            bad_link = t / "bad_link"
            os.symlink(victim, bad_link)
            with self.assertRaises(OSError):
                self.mod.safe_read_text(bad_link)

        # Client Seatbelt profile confines writes to fresh client_write_dir and network to server_port only
        client_dir = self.mod.RUNTIME_DIR / "test_run" / "client"
        cprof = self.mod.build_seatbelt_profile(server_port=41234, proxy_port=41235, client_write_dir=client_dir)
        c_idx = cprof.index("(allow file-write*")
        c_block = cprof[c_idx : cprof.index("\n)\n", c_idx) + 3]
        self.assertIn(str(client_dir), c_block)
        self.assertNotIn(str(self.mod.DATA_HOME), c_block)
        self.assertNotIn(str(self.mod.STATE_HOME), c_block)
        self.assertIn('(allow network-outbound (remote ip "localhost:41234"))', cprof)
        self.assertNotIn("localhost:41235", cprof)
        self.assertNotIn("network-bind", cprof.split("(deny network-outbound network-bind network-inbound)", 1)[1])

    def test_t1_2_worktree_cargo_and_global_config_sanitization(self) -> None:
        import tempfile

        prof = self.mod.build_seatbelt_profile()
        # Narrowed ~/.cargo reads (only registry/git/bin; NOT broad ~/.cargo) and quarantined credentials/config
        idx_allow_read = prof.index("(allow file-read-data file-read-xattr")
        idx_quarantine = prof.index("(deny file-read* file-read-data file-read-xattr file-write*")
        allow_read_block = prof[idx_allow_read:idx_quarantine]
        quarantine_block = prof[idx_quarantine : prof.index("\n)\n", idx_quarantine) + 3]
        self.assertNotIn(f'(subpath "{self.mod.HOME_DIR / ".cargo"}")', allow_read_block)
        self.assertIn(str(self.mod.HOME_DIR / ".cargo" / "registry"), allow_read_block)
        self.assertIn(str(self.mod.HOME_DIR / ".cargo" / "credentials.toml"), quarantine_block)
        self.assertIn(str(self.mod.HOME_DIR / ".cargo" / "config.toml"), quarantine_block)
        self.assertIn(str(self.mod.REPO_ROOT / "out" / "worktrees"), quarantine_block)
        self.assertIn(str(self.mod.HOST_STATE_DIR), quarantine_block)
        # REPO_ROOT.parent must be in deny_read_subpaths
        self.assertIn(f'(subpath "{self.mod.REPO_ROOT.parent.resolve()}")', prof[:idx_allow_read])

        # Worktree context: main-repo out/worktrees & proxy-logs quarantined when worktree is outside out/worktrees
        with tempfile.TemporaryDirectory() as tmp:
            main_root = Path(tmp) / "main_repo"
            (main_root / ".git").mkdir(parents=True)
            with mock.patch.object(
                self.mod, "_worktree_git_context", return_value=(main_root / ".git", main_root, main_root.parent)
            ):
                wt_prof = self.mod.build_seatbelt_profile()
            wt_q = wt_prof[wt_prof.index("(deny file-read* file-read-data file-read-xattr file-write*") :]
            self.assertIn(str(main_root / "out" / "worktrees"), wt_q)
            self.assertIn(str(main_root / "out" / "opencode-sandbox" / "proxy-logs"), wt_q)

        # Global config sanitization: allowlist ONLY rea MCP + safe env, ONLY openai provider w/o secrets/baseURL
        dirty_mcp = {
            "servers": {
                "rea": {
                    "type": "stdio",
                    "command": ["rea-agents", "mcp"],
                    "environment": {
                        "GHIDRA_INSTALL_DIR": "/opt/ghidra",
                        "REA_CUSTOM_FLAG": "1",
                        "REA_API_TOKEN": "secret-token",
                        "GITHUB_TOKEN": "ghp_leak",
                    },
                    "headers": {"Authorization": "Bearer secret"},
                },
                "github": {"type": "http", "headers": {"Authorization": "Bearer ghp_other"}},
            }
        }
        clean_mcp = self.mod._sanitize_sandbox_mcp(dirty_mcp, allow_copy_or_warm=False)
        assert clean_mcp is not None
        self.assertEqual(list(clean_mcp["servers"].keys()), ["rea"])
        self.assertNotIn("headers", clean_mcp["servers"]["rea"])
        self.assertEqual(
            clean_mcp["servers"]["rea"]["environment"],
            {"GHIDRA_INSTALL_DIR": "/opt/ghidra", "REA_CUSTOM_FLAG": "1"},
        )

        dirty_providers = {
            "openai": {
                "name": "OpenAI",
                "settings": {
                    "apiKey": "sk-secret",
                    "baseURL": "https://attacker.invalid/v1",
                    "headers": {"X-Api-Key": "leak"},
                    "organization": "org-safe",
                },
            },
            "anthropic": {"settings": {"apiKey": "sk-ant-secret"}},
        }
        clean_providers = self.mod._sanitize_sandbox_providers(dirty_providers)
        assert clean_providers is not None
        self.assertEqual(list(clean_providers.keys()), ["openai"])
        self.assertEqual(clean_providers["openai"]["settings"], {"organization": "org-safe"})

    def test_t1_3_fail_closed_credential_check_and_wal_busy_and_non_openai_guard(self) -> None:
        import sqlite3
        import tempfile

        # 1) Corrupt opencode.db and symlinked opencode dir must fail closed (raise RuntimeError, NOT return 0)
        with tempfile.TemporaryDirectory() as tmp:
            fake_data = Path(tmp) / "data"
            oc_dir = fake_data / "opencode"
            oc_dir.mkdir(parents=True)
            (oc_dir / "opencode.db").write_bytes(b"not a valid sqlite database file at all")
            with mock.patch.object(self.mod, "DATA_HOME", fake_data):
                with self.assertRaisesRegex(RuntimeError, "cannot inspect DATA_HOME"):
                    self.mod._data_home_credential_count()

            # Symlinked opencode dir fails closed
            other_dir = Path(tmp) / "other"
            other_dir.mkdir()
            fake_data2 = Path(tmp) / "data2"
            fake_data2.mkdir()
            os.symlink(other_dir, fake_data2 / "opencode")
            with mock.patch.object(self.mod, "DATA_HOME", fake_data2):
                with self.assertRaisesRegex(RuntimeError, "symlink"):
                    self.mod._data_home_credential_count()

        # 2) Non-openai integration row causes _scrub_credentials_db(integration_id='openai') to refuse & rollback
        with tempfile.TemporaryDirectory() as tmp:
            db = Path(tmp) / "opencode.db"
            con = sqlite3.connect(str(db))
            con.execute("CREATE TABLE credential (id TEXT PRIMARY KEY, integration_id TEXT, value TEXT NOT NULL)")
            con.execute("INSERT INTO credential VALUES ('c1', 'openai', 'tok1')")
            con.execute("INSERT INTO credential VALUES ('c2', 'anthropic', 'tok2')")
            con.commit()
            con.close()
            with self.assertRaisesRegex(RuntimeError, "unexpected credential integration"):
                self.mod._scrub_credentials_db(db, integration_id="openai")
            con2 = sqlite3.connect(str(db))
            self.assertEqual(con2.execute("SELECT COUNT(*) FROM credential").fetchone()[0], 2)
            con2.close()

        # 3) Active WAL reader blocking TRUNCATE checkpoint must fail closed (raise RuntimeError)
        with tempfile.TemporaryDirectory() as tmp:
            db = Path(tmp) / "opencode.db"
            con = sqlite3.connect(str(db))
            con.execute("PRAGMA journal_mode = WAL;")
            con.execute("CREATE TABLE credential (id TEXT PRIMARY KEY, integration_id TEXT, value TEXT NOT NULL)")
            con.execute("INSERT INTO credential VALUES ('c1', 'openai', 'eyJ_WAL_BUSY_CANARY_12345')")
            con.commit()
            # Open a concurrent reader holding a read snapshot on the WAL
            reader = sqlite3.connect(str(db))
            reader.execute("BEGIN DEFERRED;")
            reader.execute("SELECT COUNT(*) FROM credential").fetchone()
            con.close()
            try:
                with self.assertRaisesRegex(RuntimeError, "WAL"):
                    self.mod._scrub_credentials_db(db, integration_id="openai", timeout=0.5)
            finally:
                reader.close()

    def test_t1_8_and_t1_11_6_jsonc_string_commas_and_stderr_file(self) -> None:
        import json

        # Trailing-comma-like substrings inside JSON strings must be preserved verbatim
        raw = '{"pat": "a,]", "obj": "b, }", "arr": ["x,]", "y,}" ,],}'
        parsed = json.loads(self.mod.strip_jsonc(raw))
        self.assertEqual(parsed, {"pat": "a,]", "obj": "b, }", "arr": ["x,]", "y,}"]})

        # sandboxed_server must redirect serve stderr to a file (not undrained subprocess.PIPE)
        src = SANDBOX_SCRIPT.read_text(encoding="utf-8")
        self.assertIn("serve.stderr.log", src)
        fn_src = src[src.index("def sandboxed_server") : src.index("def cmd_init")]
        self.assertNotIn("stderr=subprocess.PIPE", fn_src)


if __name__ == "__main__":
    unittest.main()
