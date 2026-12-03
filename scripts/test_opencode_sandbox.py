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
        self.assertEqual(self.mod.SANDBOX_NPM_CACHE_DIR, self.mod.TMP_DIR / "npm-cache")
        self.assertNotEqual(self.mod.sandbox_env()["npm_config_cache"], str(self.mod.CACHE_HOME / "npm"))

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

    def test_r2_finding1_stale_config_rebuilt_on_normal_prepare_and_validated(self) -> None:
        import json
        import tempfile

        # Dirty variants must fail _sandbox_config_is_clean()
        with mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()):
            clean_base = self.mod.build_sandbox_config(allow_copy_or_warm=False)
        self.assertTrue(self.mod._sandbox_config_is_clean(clean_base))
        bad_provider = {**clean_base, "providers": {"openai": {"settings": {"headers": {"X-Auth": "secret"}}}}}
        self.assertFalse(self.mod._sandbox_config_is_clean(bad_provider))
        bad_mcp = {**clean_base, "mcp": {"servers": {"rea": {"command": ["rea-agents", "mcp"]}, "github": {"type": "http"}}}}
        self.assertFalse(self.mod._sandbox_config_is_clean(bad_mcp))
        bad_writable_rea = {
            **clean_base,
            "mcp": {"servers": {"rea": {"command": [str(self.mod.CACHE_HOME / "npm" / "_npx" / "x" / "rea-agents"), "mcp"]}}},
        }
        self.assertFalse(self.mod._sandbox_config_is_clean(bad_writable_rea))

        # prepare_sandbox(rebuild_config=False) must detect and rebuild a stale pre-patch config file
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            fake_cfg_dir = t / "config" / "opencode"
            fake_cfg_dir.mkdir(parents=True)
            fake_cfg_file = fake_cfg_dir / "opencode.jsonc"
            fake_cfg_file.write_text(json.dumps(bad_provider), encoding="utf-8")
            fake_profile = t / "sandbox.sb"
            with (
                mock.patch.object(self.mod, "SANDBOX_CONFIG_JSONC", fake_cfg_file),
                mock.patch.object(self.mod, "CONFIG_DIR", fake_cfg_dir),
                mock.patch.object(self.mod, "SANDBOX_PROFILE", fake_profile),
                mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()),
                mock.patch.object(self.mod, "ensure_dirs"),
                mock.patch.object(self.mod, "prepare_cargo_home"),
                mock.patch.object(self.mod, "sync_agents_md"),
            ):
                self.mod.prepare_sandbox(rebuild_config=False)
            rebuilt = json.loads(fake_cfg_file.read_text(encoding="utf-8"))
            self.assertTrue(self.mod._sandbox_config_is_clean(rebuilt))
            self.assertNotIn("providers", rebuilt)

    def test_r2_finding2_wal_busy_preserves_rows_sets_pending_marker_and_gates_sessions_models_exec(self) -> None:
        import argparse
        import sqlite3
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            fake_data = t / "data"
            fake_host_state = t / "host-state"
            fake_host_state.mkdir()
            oc_dir = fake_data / "opencode"
            oc_dir.mkdir(parents=True)
            db = oc_dir / "opencode.db"
            pending = fake_host_state / ".legacy_scrub_pending"
            verified = fake_host_state / ".data_home_verified_clean"

            con = sqlite3.connect(str(db))
            con.execute("PRAGMA journal_mode = WAL;")
            con.execute("CREATE TABLE credential (id TEXT PRIMARY KEY, integration_id TEXT, value TEXT NOT NULL)")
            con.execute("INSERT INTO credential VALUES ('c1', 'openai', 'eyJ_BUSY_WAL_SECRET')")
            con.commit()
            reader = sqlite3.connect(str(db))
            reader.execute("BEGIN DEFERRED;")
            reader.execute("SELECT COUNT(*) FROM credential").fetchone()
            con.close()

            with (
                mock.patch.object(self.mod, "DATA_HOME", fake_data),
                mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host_state),
                mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", pending),
                mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", verified),
            ):
                try:
                    with self.assertRaisesRegex(RuntimeError, "WAL"):
                        self.mod._scrub_credentials_db(db, integration_id="openai", timeout=0.5)
                    # Row count MUST remain 1 (failed BEFORE delete!) AND pending marker must be present
                    self.assertEqual(self.mod._data_home_credential_count(), 1)
                    self.assertTrue(pending.is_file())
                    self.assertFalse(verified.exists())
                    with self.assertRaisesRegex(RuntimeError, "pending cleanup marker"):
                        self.mod._ensure_no_data_home_credentials()

                    # cmd_sessions, cmd_models, cmd_exec must ALL fail closed (rc=2) without starting a server
                    with (
                        mock.patch.object(self.mod, "prepare_sandbox"),
                        mock.patch.object(self.mod, "run_in_seatbelt") as mock_run,
                    ):
                        self.assertEqual(self.mod.cmd_sessions(argparse.Namespace(rest=[])), 2)
                        self.assertEqual(self.mod.cmd_models(argparse.Namespace(rest=[])), 2)
                        self.assertEqual(self.mod.cmd_exec(argparse.Namespace(rest=["debug", "paths"])), 2)
                        mock_run.assert_not_called()
                finally:
                    reader.close()

                # After closing reader, retry scrub succeeds, clears pending marker, writes verified marker, and allows gate
                deleted = self.mod._scrub_credentials_db(db, integration_id="openai", timeout=2.0)
                self.assertEqual(deleted, 1)
                self.assertFalse(pending.exists())
                self.assertTrue(verified.is_file())
                self.mod._ensure_no_data_home_credentials()

    def test_r2_finding3_unredacted_recovery_index_quarantined_in_seatbelt(self) -> None:
        import sqlite3
        import tempfile

        schema = (self.mod.REPO_ROOT / "analysis" / "recovery" / "schema.sql").read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as tmp:
            db = Path(tmp) / "index.sqlite"
            esc = self.mod.sb_regex_literal(db)
            con = sqlite3.connect(str(db))
            con.executescript(schema)
            con.execute("INSERT INTO subsystems(id, title, slice_order, rerbr_reference, description) VALUES ('s', 'S', 1, 'LEAK', 'd')")
            con.commit()
            con.close()

            with mock.patch.object(self.mod, "RECOVERY_INDEX_DB", db):
                self.assertFalse(self.mod._recovery_index_is_verified_redacted(db))
                prof_dirty = self.mod.build_seatbelt_profile()
                q_block = prof_dirty[prof_dirty.index("(deny file-read* file-read-data file-read-xattr file-write*") :]
                self.assertIn(f'(regex #"^{esc}($|[-.])")', q_block)

            # Even when canonical DB is verified redacted, the mutable canonical pathname stays quarantined in Seatbelt;
            # sandboxed runs receive a verified, host-owned per-run snapshot via RBR_RECOVERY_DB.
            con2 = sqlite3.connect(str(db))
            con2.execute("UPDATE subsystems SET rerbr_reference = ''")
            con2.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
            con2.commit()
            con2.close()
            with mock.patch.object(self.mod, "RECOVERY_INDEX_DB", db):
                self.assertTrue(self.mod._recovery_index_is_verified_redacted(db))
                prof_clean = self.mod.build_seatbelt_profile()
                q_block2 = prof_clean[prof_clean.index("(deny file-read* file-read-data file-read-xattr file-write*") :]
                self.assertIn(f'(regex #"^{esc}($|[-.])")', q_block2)

    def test_r2_finding4_and_finding8_legacy_state_refusal_and_structured_early_errors(self) -> None:
        import argparse
        import json
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            fake_state = t / "state"
            fake_host = t / "host-state"
            fake_data = t / "data"
            fake_state.mkdir()
            fake_host.mkdir()
            fake_data.mkdir()
            (fake_state / "active_session").write_text("ses_legacy_1\n", encoding="utf-8")
            (fake_state / "default_model").write_text("openai/gpt-6-luna\n", encoding="utf-8")
            prompt = t / "prompt.md"
            prompt.write_text("review this\n", encoding="utf-8")
            rj = t / "result.json"

            with (
                mock.patch.object(self.mod, "STATE_HOME", fake_state),
                mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host),
                mock.patch.object(self.mod, "DATA_HOME", fake_data),
                mock.patch.object(self.mod, "ACTIVE_SESSION_FILE", fake_host / "active_session"),
                mock.patch.object(self.mod, "DEFAULT_MODEL_FILE", fake_host / "default_model"),
                mock.patch.object(self.mod, "LEGACY_ACTIVE_SESSION_FILE", fake_state / "active_session"),
                mock.patch.object(self.mod, "LEGACY_DEFAULT_MODEL_FILE", fake_state / "default_model"),
                mock.patch.object(self.mod, "HOST_STATE_MIGRATED_MARKER", fake_host / ".state_v2_ready"),
                mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", fake_host / ".legacy_scrub_pending"),
                mock.patch.object(self.mod, "prepare_sandbox"),
            ):
                # 1) Missing prompt emits structured --result-json (Finding 8)
                rc_miss = self.mod.cmd_ask(
                    argparse.Namespace(
                        prompt_file=str(t / "missing.md"),
                        session=None,
                        new=False,
                        model=None,
                        title=None,
                        thinking=False,
                        max_requests=10,
                        max_tokens=1000,
                        max_hours=1.0,
                        result_json=str(rj),
                    )
                )
                self.assertEqual(rc_miss, 2)
                d_miss = json.loads(rj.read_text(encoding="utf-8"))
                self.assertEqual(d_miss["auth_expired"], False)
                self.assertEqual(d_miss["error_kind"], "config_error")

                # 2) Plain ask on upgraded sandbox refuses legacy session selection explicitly (Finding 4)
                rc_leg = self.mod.cmd_ask(
                    argparse.Namespace(
                        prompt_file=str(prompt),
                        session=None,
                        new=False,
                        model=None,
                        title=None,
                        thinking=False,
                        max_requests=10,
                        max_tokens=1000,
                        max_hours=1.0,
                        result_json=str(rj),
                    )
                )
                self.assertEqual(rc_leg, 2)
                d_leg = json.loads(rj.read_text(encoding="utf-8"))
                self.assertEqual(d_leg["error_kind"], "upgrade_required")
                self.assertEqual(d_leg["auth_expired"], False)

                # 3) Missing explicit key file emits auth_expired=False, error_kind=config_error (Finding 8)
                with mock.patch.dict(os.environ, {"RBR_SANDBOX_OPENAI_KEY_FILE": str(t / "no_such.key")}):
                    rc_kf = self.mod.cmd_ask(
                        argparse.Namespace(
                            prompt_file=str(prompt),
                            session=None,
                            new=True,
                            model="openai/gpt-6.2-sol#max",
                            title=None,
                            thinking=False,
                            max_requests=10,
                            max_tokens=1000,
                            max_hours=1.0,
                            result_json=str(rj),
                        )
                    )
                self.assertEqual(rc_kf, 1)
                d_kf = json.loads(rj.read_text(encoding="utf-8"))
                self.assertEqual(d_kf["auth_expired"], False)
                self.assertEqual(d_kf["error_kind"], "config_error")

    def test_r2_finding6_selftest_resolves_path_rea_cmd_and_rejects_npx_or_writable(self) -> None:
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            bindir = Path(tmp) / "bin"
            bindir.mkdir()
            exe = bindir / "rea-agents"
            exe.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            os.chmod(exe, 0o755)

            # PATH-resolvable direct executable MUST succeed
            resolved, err = self.mod._resolve_rea_selftest_cmd(["rea-agents", "mcp"], str(bindir))
            self.assertEqual(err, "")
            self.assertEqual(resolved, [str(exe), "mcp"])

            # Unrewritten npx wrapper MUST be rejected
            npx_res, npx_err = self.mod._resolve_rea_selftest_cmd(["npx", "-y", "rea-agents@1.0.0", "mcp"], str(bindir))
            self.assertIsNone(npx_res)
            self.assertIn("npx", npx_err)

            # Missing bare command MUST be rejected
            miss_res, miss_err = self.mod._resolve_rea_selftest_cmd(["no-such-rea-bin", "mcp"], str(bindir))
            self.assertIsNone(miss_res)
            self.assertIn("not found", miss_err)

    def test_r3_finding1_pre_marker_dirty_wal_and_paths_selftest_gated(self) -> None:
        import argparse
        import sqlite3
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            fake_data = t / "data"
            fake_host = t / "host-state"
            fake_host.mkdir()
            oc_dir = fake_data / "opencode"
            oc_dir.mkdir(parents=True)
            db = oc_dir / "opencode.db"
            pending = fake_host / ".legacy_scrub_pending"
            verified = fake_host / ".data_home_verified_clean"

            # Reproduce interrupted pre-marker scrub: 0 visible rows, non-empty WAL holding legacy token, NO pending marker!
            con = sqlite3.connect(str(db))
            con.execute("PRAGMA journal_mode = WAL;")
            con.execute("CREATE TABLE credential (id TEXT PRIMARY KEY, integration_id TEXT, value TEXT NOT NULL)")
            con.execute("INSERT INTO credential VALUES ('c1', 'openai', 'eyJ_OLD_PREMARKER_WAL_SECRET')")
            con.commit()
            reader = sqlite3.connect(str(db))
            reader.execute("BEGIN DEFERRED;")
            reader.execute("SELECT COUNT(*) FROM credential").fetchone()
            con.execute("DELETE FROM credential")
            con.commit()
            con.close()
            self.assertGreater(Path(f"{db}-wal").stat().st_size, 0)

            with (
                mock.patch.object(self.mod, "DATA_HOME", fake_data),
                mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host),
                mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", pending),
                mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", verified),
            ):
                try:
                    # Visible row count is 0, no pending marker, yet gate MUST fail closed!
                    self.assertEqual(self.mod._data_home_credential_count(), 0)
                    with self.assertRaisesRegex(RuntimeError, "not been verified scrubbed"):
                        self.mod._ensure_no_data_home_credentials()

                    # cmd_paths AND cmd_selftest MUST refuse before launching ANY Seatbelt child!
                    with (
                        mock.patch.object(self.mod, "prepare_sandbox"),
                        mock.patch.object(self.mod.subprocess, "run") as mock_subrun,
                    ):
                        self.assertEqual(self.mod.cmd_paths(argparse.Namespace()), 2)
                        self.assertEqual(self.mod.cmd_selftest(argparse.Namespace()), 1)
                        mock_subrun.assert_not_called()
                finally:
                    reader.close()

                # Verified scrub clears WAL, writes verified-clean attestation, and re-enables gate
                self.mod._scrub_credentials_db(db, integration_id="openai", timeout=2.0)
                self.assertTrue(verified.is_file())
                self.mod._ensure_no_data_home_credentials()

    def test_r3_finding2_recovery_staging_and_absent_canonical_quarantined(self) -> None:
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            missing_idx = Path(tmp) / "index.sqlite"
            esc = self.mod.sb_regex_literal(missing_idx)
            with mock.patch.object(self.mod, "RECOVERY_INDEX_DB", missing_idx):
                # Absent index.sqlite must NOT be verified; entire prefix (index.sqlite + .tmp + sidecars) denied!
                self.assertFalse(self.mod._recovery_index_is_verified_redacted(missing_idx))
                prof = self.mod.build_seatbelt_profile()
                q_block = prof[prof.index("(deny file-read* file-read-data file-read-xattr file-write*") :]
                self.assertIn(f'(regex #"^{esc}($|[-.])")', q_block)

    def test_r3_finding3_npx_repair_rejected_at_launch_and_non_legacy_npm_cache(self) -> None:
        import json
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            global_cfg = t / "global.jsonc"
            global_cfg.write_text(
                json.dumps(
                    {
                        "mcp": {"servers": {"rea": {"type": "stdio", "command": ["npx", "-y", "rea-agents@9.9.9", "mcp"]}}},
                        "providers": {"openai": {"settings": {"headers": {"X-Secret": "leak"}}}},
                    }
                ),
                encoding="utf-8",
            )
            fake_cfg_dir = t / "config" / "opencode"
            fake_cfg_dir.mkdir(parents=True)
            fake_cfg_file = fake_cfg_dir / "opencode.jsonc"
            fake_cfg_file.write_text('{"providers":{"openai":{"settings":{"apiKey":"sk-old"}}}}', encoding="utf-8")
            empty_npm = t / "empty-npm"
            empty_npm.mkdir()
            empty_home = t / "empty-home"
            empty_home.mkdir()

            with (
                mock.patch.object(self.mod, "SANDBOX_CONFIG_JSONC", fake_cfg_file),
                mock.patch.object(self.mod, "CONFIG_DIR", fake_cfg_dir),
                mock.patch.object(self.mod, "HOST_STATE_DIR", t / "host-state"),
                mock.patch.object(self.mod, "SANDBOX_PROFILE", t / "sandbox.sb"),
                mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", (global_cfg,)),
                mock.patch.object(self.mod, "NPM_CACHE_DIR", empty_npm),
                mock.patch.object(self.mod, "HOME_DIR", empty_home),
                mock.patch.object(self.mod, "ensure_dirs"),
                mock.patch.object(self.mod, "prepare_cargo_home"),
                mock.patch.object(self.mod, "sync_agents_md"),
                mock.patch.object(self.mod, "_ensure_no_data_home_credentials"),
            ):
                self.mod.prepare_sandbox(rebuild_config=False)
                rebuilt = json.loads(fake_cfg_file.read_text(encoding="utf-8"))
                # Secrets stripped, yet unresolved npx MUST fail _sandbox_config_is_clean() AND sandboxed_server()
                self.assertNotIn("providers", rebuilt)
                self.assertFalse(self.mod._sandbox_config_is_clean(rebuilt))
                with self.assertRaisesRegex(RuntimeError, "REA MCP requires initialization"):
                    with self.mod.sandboxed_server():
                        pass

    def test_r3_finding4_undecodable_keyfile_and_proxy_bind_failure_write_result_json(self) -> None:
        import argparse
        import json
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            fake_state = t / "state"
            fake_host = t / "host-state"
            fake_data = t / "data"
            fake_state.mkdir()
            fake_host.mkdir()
            fake_data.mkdir()
            (fake_host / ".state_v2_ready").write_text("1\n", encoding="utf-8")
            prompt = t / "prompt.md"
            prompt.write_text("review\n", encoding="utf-8")
            rj = t / "result.json"

            # 1) Undecodable binary key file -> rc=1, auth_expired=False, error_kind="config_error"
            bad_kf = t / "bad.key"
            bad_kf.write_bytes(b"\xff\xfe\xfd\n")
            os.chmod(bad_kf, 0o600)

            common_patches = [
                mock.patch.object(self.mod, "STATE_HOME", fake_state),
                mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host),
                mock.patch.object(self.mod, "DATA_HOME", fake_data),
                mock.patch.object(self.mod, "HOST_STATE_MIGRATED_MARKER", fake_host / ".state_v2_ready"),
                mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", fake_host / ".legacy_scrub_pending"),
                mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", fake_host / ".data_home_verified_clean"),
                mock.patch.object(self.mod, "PROXY_LOGS_DIR", t / "logs"),
                mock.patch.object(self.mod, "prepare_sandbox"),
            ]
            ns = argparse.Namespace(
                prompt_file=str(prompt),
                session=None,
                new=True,
                model="openai/gpt-6.2-sol#max",
                title=None,
                thinking=False,
                max_requests=10,
                max_tokens=1000,
                max_hours=1.0,
                result_json=str(rj),
            )
            with common_patches[0], common_patches[1], common_patches[2], common_patches[3], common_patches[4], common_patches[5], common_patches[6], common_patches[7]:
                with mock.patch.dict(os.environ, {"RBR_SANDBOX_OPENAI_KEY_FILE": str(bad_kf)}):
                    rc_bad = self.mod.cmd_ask(ns)
                self.assertEqual(rc_bad, 1)
                d_bad = json.loads(rj.read_text(encoding="utf-8"))
                self.assertEqual(d_bad["auth_expired"], False)
                self.assertEqual(d_bad["error_kind"], "config_error")

                # 2) Proxy bind PermissionError -> rc=1, auth_expired=False, error_kind="startup_error"
                good_kf = t / "good.key"
                good_kf.write_text("sk-test-valid-key-123456\n", encoding="utf-8")
                os.chmod(good_kf, 0o600)
                rj.unlink()
                with (
                    mock.patch.dict(os.environ, {"RBR_SANDBOX_OPENAI_KEY_FILE": str(good_kf)}),
                    mock.patch.object(self.mod.sandbox_proxy, "OpenAIProxy", side_effect=PermissionError("bind EPERM")),
                ):
                    rc_bind = self.mod.cmd_ask(ns)
                self.assertEqual(rc_bind, 1)
                d_bind = json.loads(rj.read_text(encoding="utf-8"))
                self.assertEqual(d_bind["auth_expired"], False)
                self.assertEqual(d_bind["error_kind"], "startup_error")
                self.assertIn("EPERM", d_bind["errors"][0])

    def test_r4_finding1_recovery_snapshot_isolated_from_atomic_replace_and_inplace_write(self) -> None:
        import sqlite3
        import tempfile

        schema = (self.mod.REPO_ROOT / "analysis" / "recovery" / "schema.sql").read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            canonical = t / "index.sqlite"
            snap_dir = t / "run_1" / "recovery-map"
            fake_host = t / "host-state"
            fake_host.mkdir()

            with mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host):
                # 1) Unredacted source DB MUST NOT produce a staged snapshot (and must clean up any temp file)
                con = sqlite3.connect(str(canonical))
                con.executescript(schema)
                con.execute("INSERT INTO subsystems(id, title, slice_order, rerbr_reference, description) VALUES ('s', 'S', 1, 'SECRET_ORACLE', 'd')")
                con.commit()
                con.close()
                self.assertIsNone(self.mod._stage_verified_recovery_snapshot(snap_dir, canonical))
                self.assertFalse((snap_dir / "index.sqlite").exists())

                # 2) Verified redacted source DB stages a host-owned snapshot that survives BOTH in-place write & os.replace!
                con2 = sqlite3.connect(str(canonical))
                con2.execute("UPDATE subsystems SET rerbr_reference = ''")
                con2.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
                con2.commit()
                con2.close()
                snap = self.mod._stage_verified_recovery_snapshot(snap_dir, canonical)
                self.assertIsNotNone(snap)
                assert snap is not None
                self.assertTrue(snap.is_file())
                self.assertEqual(snap.stat().st_mode & 0o777, 0o400)

                # In-place mutation of canonical MUST NOT affect staged snapshot!
                con_mut = sqlite3.connect(str(canonical))
                con_mut.execute("UPDATE subsystems SET rerbr_reference = 'INPLACE_MUTATION_LEAK'")
                con_mut.commit()
                con_mut.close()
                self.assertTrue(self.mod._recovery_index_is_verified_redacted(snap))
                scon_mut = sqlite3.connect(f"file:{snap}?mode=ro", uri=True)
                self.assertEqual(scon_mut.execute("SELECT rerbr_reference FROM subsystems WHERE id='s'").fetchone()[0], "")
                scon_mut.close()

                # Atomically replace canonical with an UNREDACTED DB (simulating build_map.py --unlock-rerbr mid-run)
                replacement = t / "index.sqlite.tmp"
                con3 = sqlite3.connect(str(replacement))
                con3.executescript(schema)
                con3.execute("INSERT INTO subsystems(id, title, slice_order, rerbr_reference, description) VALUES ('s', 'S', 1, 'POST_REPLACE_LEAK', 'd')")
                con3.commit()
                con3.close()
                os.replace(replacement, canonical)

                # Staged snapshot MUST remain verified redacted with ZERO leaked data!
                self.assertTrue(self.mod._recovery_index_is_verified_redacted(snap))
                scon = sqlite3.connect(f"file:{snap}?mode=ro", uri=True)
                val = scon.execute("SELECT rerbr_reference FROM subsystems WHERE id='s'").fetchone()[0]
                scon.close()
                self.assertEqual(val, "")

                # 3) WAL-header redacted DB (checkpointed empty -wal) converts snapshot to DELETE mode so
                #    ?mode=ro works inside a read-only directory (no -shm creation needed under Seatbelt)
                wal_src = t / "wal_index.sqlite"
                wcon = sqlite3.connect(str(wal_src))
                wcon.execute("PRAGMA journal_mode = WAL;")
                wcon.executescript(schema)
                wcon.execute("INSERT INTO subsystems(id, title, slice_order, rerbr_reference, description) VALUES ('w', 'W', 1, '', 'd')")
                wcon.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
                wcon.commit()
                wcon.execute("PRAGMA wal_checkpoint(TRUNCATE);")
                wcon.close()
                wal_snap_dir = t / "run_wal" / "recovery-map"
                wal_snap = self.mod._stage_verified_recovery_snapshot(wal_snap_dir, wal_src)
                self.assertIsNotNone(wal_snap)
                assert wal_snap is not None
                os.chmod(wal_snap_dir, 0o500)
                try:
                    ro_wal = sqlite3.connect(f"file:{wal_snap}?mode=ro", uri=True)
                    self.assertEqual(ro_wal.execute("SELECT id FROM subsystems").fetchone()[0], "w")
                    ro_wal.close()
                finally:
                    os.chmod(wal_snap_dir, 0o700)

                # 4) Symlinked source DB fails closed (returns None)
                sym_src = t / "sym_index.sqlite"
                sym_src.symlink_to(wal_src)
                self.assertIsNone(self.mod._stage_verified_recovery_snapshot(t / "run_sym" / "recovery-map", sym_src))

                # sandbox_env exposes the verified snapshot path via RBR_RECOVERY_DB
                env = self.mod.sandbox_env(recovery_snapshot=snap)
                self.assertEqual(env.get("RBR_RECOVERY_DB"), str(snap))

    def test_r4_finding2_proxy_thread_start_failure_does_not_hang_cleanup(self) -> None:
        import argparse
        import json
        import tempfile
        import threading

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            fake_state = t / "state"
            fake_host = t / "host-state"
            fake_data = t / "data"
            fake_state.mkdir()
            fake_host.mkdir()
            fake_data.mkdir()
            (fake_host / ".state_v2_ready").write_text("1\n", encoding="utf-8")
            prompt = t / "prompt.md"
            prompt.write_text("review\n", encoding="utf-8")
            good_kf = t / "good.key"
            good_kf.write_text("sk-test-valid-key-123456\n", encoding="utf-8")
            os.chmod(good_kf, 0o600)
            rj = t / "result.json"

            # Fake proxy whose shutdown() WOULD hang if called when serve_forever never started!
            shutdown_called = [0]
            closed_called = [0]

            class HangingIfShutdownProxy:
                def __init__(self, **_kwargs):
                    self.port = 45678

                def serve_forever(self):
                    pass

                def shutdown(self):
                    shutdown_called[0] += 1
                    raise AssertionError("shutdown() MUST NOT be called when proxy_thread.start() failed")

                def server_close(self):
                    closed_called[0] += 1

            ns = argparse.Namespace(
                prompt_file=str(prompt),
                session=None,
                new=True,
                model="openai/gpt-6.2-sol#max",
                title=None,
                thinking=False,
                max_requests=10,
                max_tokens=1000,
                max_hours=1.0,
                result_json=str(rj),
            )
            result_box: list[int] = []
            done = threading.Event()

            def run_ask():
                try:
                    with (
                        mock.patch.object(self.mod, "STATE_HOME", fake_state),
                        mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host),
                        mock.patch.object(self.mod, "DATA_HOME", fake_data),
                        mock.patch.object(self.mod, "HOST_STATE_MIGRATED_MARKER", fake_host / ".state_v2_ready"),
                        mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", fake_host / ".legacy_scrub_pending"),
                        mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", fake_host / ".data_home_verified_clean"),
                        mock.patch.object(self.mod, "PROXY_LOGS_DIR", t / "logs"),
                        mock.patch.object(self.mod, "prepare_sandbox"),
                        mock.patch.object(self.mod.sandbox_proxy, "OpenAIProxy", HangingIfShutdownProxy),
                        mock.patch.object(self.mod.threading.Thread, "start", side_effect=RuntimeError("cannot start thread")),
                        mock.patch.dict(os.environ, {"RBR_SANDBOX_OPENAI_KEY_FILE": str(good_kf)}),
                    ):
                        result_box.append(self.mod.cmd_ask(ns))
                finally:
                    done.set()

            # Run on current thread (since Thread.start is mocked inside run_ask)
            run_ask()
            self.assertEqual(result_box, [1])
            self.assertEqual(shutdown_called[0], 0)
            self.assertEqual(closed_called[0], 1)
            d = json.loads(rj.read_text(encoding="utf-8"))
            self.assertEqual(d["auth_expired"], False)
            self.assertEqual(d["error_kind"], "startup_error")
            self.assertIn("cannot start thread", d["errors"][0])

    def test_r4_finding3_disabled_rea_does_not_block_server_or_config_validation(self) -> None:
        import json
        import tempfile

        # 1) _sanitize_sandbox_mcp omits disabled REA cleanly
        disabled_mcp = {
            "servers": {
                "rea": {
                    "type": "stdio",
                    "enabled": False,
                    "command": ["/nonexistent/path/rea-agents", "mcp"],
                }
            }
        }
        self.assertIsNone(self.mod._sanitize_sandbox_mcp(disabled_mcp, allow_copy_or_warm=False))

        # 2) Persisted config with disabled REA + missing exe passes _sandbox_config_is_clean(),
        #    is stripped by build_runtime_config(), and does NOT block sandboxed_server() before free_port()!
        with mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()):
            base = self.mod.build_sandbox_config(allow_copy_or_warm=False)
        cfg_disabled_rea = {**base, "mcp": disabled_mcp}
        self.assertTrue(self.mod._sandbox_config_is_clean(cfg_disabled_rea))
        rt = self.mod.build_runtime_config(cfg_disabled_rea, proxy_port=45678)
        self.assertNotIn("mcp", rt)

        # Enabled REA with missing exe MUST still fail validation and launch
        cfg_enabled_rea = {
            **base,
            "mcp": {"servers": {"rea": {"type": "stdio", "enabled": True, "command": ["/nonexistent/path/rea-agents", "mcp"]}}},
        }
        self.assertFalse(self.mod._sandbox_config_is_clean(cfg_enabled_rea))

        with tempfile.TemporaryDirectory() as tmp:
            cfg_file = Path(tmp) / "opencode.jsonc"
            cfg_file.write_text(json.dumps(cfg_disabled_rea), encoding="utf-8")

            class ReachedFreePort(Exception):
                pass

            with (
                mock.patch.object(self.mod, "HOST_STATE_DIR", Path(tmp) / "host-state"),
                mock.patch.object(self.mod, "SANDBOX_CONFIG_JSONC", cfg_file),
                mock.patch.object(self.mod, "_ensure_no_data_home_credentials"),
                mock.patch.object(self.mod, "free_port", side_effect=ReachedFreePort()),
            ):
                with self.assertRaises(ReachedFreePort):
                    with self.mod.sandboxed_server():
                        pass

    def test_r5_finding1_unverified_snapshot_never_readable_before_verification(self) -> None:
        import json
        import sqlite3
        import subprocess
        import sys
        import tempfile

        schema = (self.mod.REPO_ROOT / "analysis" / "recovery" / "schema.sql").read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as tmp:
            # Resolve realpath (/private/var/folders/...) so Seatbelt vnode rules match fake_root & fake_host exactly
            t = Path(os.path.realpath(tmp))
            fake_root = t / "sandbox-root"
            fake_host = fake_root / "host-state"
            fake_runtime = fake_root / "runtime"
            fake_host.mkdir(parents=True)
            fake_runtime.mkdir(parents=True)
            dest_unred = fake_runtime / "run_unred" / "recovery-map"
            dest_red = fake_runtime / "run_red" / "recovery-map"

            # Unredacted (legacy) candidate DB
            legacy_db = t / "legacy_index.sqlite"
            con = sqlite3.connect(str(legacy_db))
            con.executescript(schema)
            con.execute(
                "INSERT INTO subsystems(id, title, slice_order, rerbr_reference, description) "
                "VALUES ('s', 'S', 1, 'LEGACY_RERBR_LEAK', 'd')"
            )
            con.commit()
            con.close()

            # Valid redacted candidate DB
            good_db = t / "good_index.sqlite"
            con2 = sqlite3.connect(str(good_db))
            con2.executescript(schema)
            con2.execute(
                "INSERT INTO subsystems(id, title, slice_order, rerbr_reference, description) "
                "VALUES ('s', 'S', 1, '', 'd')"
            )
            con2.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
            con2.commit()
            con2.close()

            # Check whether nested /usr/bin/sandbox-exec can run in this environment (True on host, False inside Seatbelt)
            can_run_seatbelt = False
            if Path(self.mod.SANDBOX_EXEC_BIN).is_file():
                probe_nest = subprocess.run(
                    [self.mod.SANDBOX_EXEC_BIN, "-p", "(version 1)(allow default)", "/usr/bin/true"],
                    capture_output=True,
                )
                can_run_seatbelt = probe_nest.returncode == 0

            with (
                mock.patch.object(self.mod, "SANDBOX_ROOT", fake_root),
                mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host),
                mock.patch.object(self.mod, "RUNTIME_DIR", fake_runtime),
            ):
                # Pre-issue all 3 Seatbelt profile kinds BEFORE staging starts (simulating overlapping sandboxes)
                client_dir = fake_runtime / "existing_client"
                client_dir.mkdir()
                issued_profiles = {
                    "default": self.mod.build_seatbelt_profile(),
                    "server": self.mod.build_seatbelt_profile(server_port=45001, proxy_port=45002),
                    "client": self.mod.build_seatbelt_profile(server_port=45001, client_write_dir=client_dir),
                }
                host_deny_line = f"  (subpath {self.mod.sb_escape(fake_host)})"
                for kind, prof_text in issued_profiles.items():
                    rule3 = prof_text.split(";; 3. Final hard quarantine", 1)[1].split(";; 4.", 1)[0]
                    self.assertIn(host_deny_line, rule3, f"{kind} profile Rule 3 must deny HOST_STATE_DIR")

                orig_verify = self.mod._recovery_index_is_verified_redacted
                observed: list[dict[str, object]] = []

                def spy_verify(candidate: Path) -> bool:
                    # At the exact moment verification runs:
                    # 1) candidate MUST live strictly inside quarantined HOST_STATE_DIR/recovery-staging
                    c_res = candidate.resolve()
                    h_res = (fake_host / "recovery-staging").resolve()
                    r_res = fake_runtime.resolve()
                    self.assertTrue(c_res.is_relative_to(h_res), f"candidate not under HOST_STATE_DIR: {c_res}")
                    self.assertFalse(c_res.is_relative_to(r_res), f"candidate leaked into runtime/ before verify: {c_res}")
                    # 2) Neither dest_dir/index.sqlite may exist before verification completes
                    self.assertFalse((dest_unred / "index.sqlite").exists())
                    self.assertFalse((dest_red / "index.sqlite").exists())
                    # 3) On unsandboxed host, prove ALL 3 pre-issued Seatbelt profiles get EPERM reading staged candidate!
                    seatbelt_eperm: bool | None = None
                    if can_run_seatbelt:
                        for kind, prof_text in issued_profiles.items():
                            sb_file = t / f"issued_{kind}.sb"
                            sb_file.write_text(prof_text, encoding="utf-8")
                            chk = subprocess.run(
                                [
                                    self.mod.SANDBOX_EXEC_BIN,
                                    "-f",
                                    str(sb_file),
                                    sys.executable,
                                    "-c",
                                    "import errno, sys\ntry:\n open(sys.argv[1], 'rb').read(16)\n sys.exit(9)\nexcept PermissionError as e:\n sys.exit(0 if e.errno == errno.EPERM else 8)\n",
                                    str(candidate),
                                ],
                                capture_output=True,
                            )
                            self.assertEqual(
                                chk.returncode,
                                0,
                                f"pre-issued {kind} Seatbelt profile read staged file! rc={chk.returncode}",
                            )
                        seatbelt_eperm = True
                    res = orig_verify(candidate)
                    observed.append({"path": c_res, "verified": res, "seatbelt_eperm": seatbelt_eperm})
                    return res

                with mock.patch.object(self.mod, "_recovery_index_is_verified_redacted", side_effect=spy_verify):
                    # Case A: Unredacted DB -> rejected, NEVER appears in runtime/, staging dir cleaned up
                    self.assertIsNone(self.mod._stage_verified_recovery_snapshot(dest_unred, legacy_db))
                    self.assertFalse(dest_unred.exists())
                    self.assertEqual(list((fake_host / "recovery-staging").iterdir()), [])

                    # Case B: Verified redacted DB -> verified in HOST_STATE_DIR, then atomically published to dest_red
                    pub = self.mod._stage_verified_recovery_snapshot(dest_red, good_db)
                    self.assertEqual(pub, dest_red / "index.sqlite")
                    assert pub is not None
                    self.assertTrue(pub.is_file())
                    self.assertEqual(pub.stat().st_mode & 0o777, 0o400)
                    self.assertEqual(list((fake_host / "recovery-staging").iterdir()), [])

                # Positive control on unsandboxed host: the SAME pre-issued profile CAN read `pub` AFTER publish
                # (proving mid-verification EPERM came strictly from HOST_STATE_DIR Rule 3 quarantine).
                if can_run_seatbelt:
                    sb_def = t / "issued_default.sb"
                    pos = subprocess.run(
                        [
                            self.mod.SANDBOX_EXEC_BIN,
                            "-f",
                            str(sb_def),
                            sys.executable,
                            "-c",
                            "import sys; hdr = open(sys.argv[1], 'rb').read(16); assert hdr == b'SQLite format 3\\x00', hdr",
                            str(pub),
                        ],
                        capture_output=True,
                    )
                    self.assertEqual(pos.returncode, 0, f"positive control read of published snapshot failed: {pos.stderr}")

                self.assertEqual(len(observed), 2)
                self.assertFalse(observed[0]["verified"])
                self.assertTrue(observed[1]["verified"])
                if can_run_seatbelt:
                    self.assertTrue(observed[0]["seatbelt_eperm"])
                    self.assertTrue(observed[1]["seatbelt_eperm"])

                # Also confirm sandboxed_server() cleans up run_dir if subprocess.Popen fails (T2-4.6: pin free_port)
                with mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()):
                    clean_cfg = self.mod.build_sandbox_config(allow_copy_or_warm=False)
                cfg_file = t / "opencode.jsonc"
                cfg_file.write_text(json.dumps(clean_cfg), encoding="utf-8")
                before_runs = set(fake_runtime.iterdir())
                with (
                    mock.patch.object(self.mod, "SANDBOX_CONFIG_JSONC", cfg_file),
                    mock.patch.object(self.mod, "RECOVERY_INDEX_DB", t / "absent.sqlite"),
                    mock.patch.object(self.mod, "_ensure_no_data_home_credentials"),
                    mock.patch.object(self.mod, "free_port", return_value=45678),
                    mock.patch.object(self.mod.subprocess, "Popen", side_effect=OSError("spawn fail")) as mock_popen,
                ):
                    with self.assertRaises(OSError):
                        with self.mod.sandboxed_server():
                            pass
                    mock_popen.assert_called_once()
                self.assertEqual(set(fake_runtime.iterdir()), before_runs)

    def test_t2_1_t2_5_quarantined_knowledge_and_headless_tool_denies(self) -> None:
        import copy
        import subprocess
        import sys
        import tempfile

        with mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()):
            cfg = self.mod.build_sandbox_config(allow_copy_or_warm=False)
        self.assertTrue(self.mod._sandbox_config_is_clean(cfg))

        # 1) Removing any quarantined knowledge JSONL read deny fails _sandbox_config_is_clean()
        for rel in self.mod.QUARANTINED_KNOWLEDGE_FILES:
            stale = copy.deepcopy(cfg)
            stale["permissions"] = [
                p for p in stale["permissions"] if not (p.get("action") == "read" and p.get("resource") == rel.as_posix())
            ]
            self.assertFalse(self.mod._sandbox_config_is_clean(stale), f"missing read deny for {rel} must fail validation")

        # 2) Removing any headless tool deny (websearch/webfetch/question) fails _sandbox_config_is_clean()
        for action in ("websearch", "webfetch", "question"):
            stale = copy.deepcopy(cfg)
            stale["permissions"] = [
                p for p in stale["permissions"] if not (p.get("action") == action and p.get("effect") == "deny")
            ]
            self.assertFalse(self.mod._sandbox_config_is_clean(stale), f"missing {action} deny must fail validation")

        # 2b) Later overriding rules, agent-level permission overrides, [q]uestion literal brackets,
        #     and removed `out/ref/*` subtree deny MUST fail validation and OpenCode wildcard checks
        for bad_tail in (
            {"action": "question", "resource": "*", "effect": "ask"},
            {"action": "question", "resource": "*", "effect": "allow"},
            {"action": "question", "resource": "confirm*", "effect": "allow"},
            {"action": "websearch", "resource": "*", "effect": "ask"},
            {"action": "webfetch", "resource": "https://*", "effect": "allow"},
            {"action": "*", "resource": "*", "effect": "allow"},
            {"action": "read", "resource": "out/ref/rerbr/foo.rs", "effect": "allow"},
            {"action": "edit", "resource": "Cargo.toml", "effect": "allow"},
        ):
            tampered = copy.deepcopy(cfg)
            tampered["permissions"].append(bad_tail)
            self.assertFalse(
                self.mod._sandbox_config_is_clean(tampered),
                f"trailing override {bad_tail!r} must fail effective permission validation",
            )
        # Agent-level override (`agents.build.permissions`) MUST be rejected by _sandbox_config_is_clean()
        tampered_agents = copy.deepcopy(cfg)
        tampered_agents["agents"] = {"build": {"permissions": [{"action": "question", "resource": "*", "effect": "ask"}]}}
        self.assertFalse(self.mod._sandbox_config_is_clean(tampered_agents))
        # OpenCode wildcard semantics treat `[...]` literally (not character classes like fnmatch!)
        self.assertFalse(self.mod._opencode_wildcard_match("question", "[q]uestion"))
        self.assertFalse(
            self.mod._action_strictly_denied(
                [
                    {"action": "*", "resource": "*", "effect": "allow"},
                    {"action": "[q]uestion", "resource": "*", "effect": "deny"},
                ],
                "question",
            )
        )
        tampered_bracket = copy.deepcopy(cfg)
        tampered_bracket["permissions"] = [
            {**p, "action": "[q]uestion"} if p.get("action") == "question" else p
            for p in tampered_bracket["permissions"]
        ]
        self.assertFalse(self.mod._sandbox_config_is_clean(tampered_bracket))
        # Removing `out/ref/*` subtree deny must fail BOTH _sandbox_config_is_clean AND non-rerbr subtree probe
        no_ref_sub = copy.deepcopy(cfg)
        no_ref_sub["permissions"] = [
            p for p in no_ref_sub["permissions"] if not (p.get("action") == "read" and p.get("resource") == "out/ref/*")
        ]
        self.assertFalse(self.mod._sandbox_config_is_clean(no_ref_sub))
        self.assertNotEqual(
            self.mod._effective_permission(no_ref_sub["permissions"], "read", "out/ref/other/probe"),
            "deny",
        )
        # OpenCode path-action resource matching is case-insensitive and trailing ` *` is optional
        case_override = cfg["permissions"] + [
            {"action": "read", "resource": "OUT/REF/OTHER/PROBE", "effect": "allow"},
        ]
        self.assertEqual(
            self.mod._effective_permission(case_override, "read", "out/ref/other/probe"),
            "allow",
            "case-insensitive read override must match OpenCode's live evaluator",
        )
        self.assertEqual(
            self.mod._effective_permission(
                [{"action": "shell", "resource": "example *", "effect": "deny"}],
                "shell",
                "example",
            ),
            "deny",
            "trailing ` *` must match bare command as in OpenCode's Wildcard.match",
        )

        # 3) All 3 Seatbelt profile kinds deny all 3 knowledge files in Rule 3 for BOTH worktree & main checkout
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(os.path.realpath(tmp))
            fake_main = t / "main_repo"
            client_dir = t / "client"
            client_dir.mkdir()
            with mock.patch.object(
                self.mod,
                "_worktree_git_context",
                return_value=(fake_main / ".git", fake_main, t),
            ):
                profiles = {
                    "default": self.mod.build_seatbelt_profile(),
                    "server": self.mod.build_seatbelt_profile(server_port=45001, proxy_port=45002, cfg=cfg),
                    "client": self.mod.build_seatbelt_profile(server_port=45001, client_write_dir=client_dir, cfg={}),
                }
            for kind, ptext in profiles.items():
                rule3 = ptext.split(";; 3. Final hard quarantine", 1)[1].split(";; 4.", 1)[0]
                for rel in self.mod.QUARANTINED_KNOWLEDGE_FILES:
                    self.assertIn(f"(literal {self.mod.sb_escape(self.mod.REPO_ROOT / rel)})", rule3, f"{kind}: {rel}")
                    self.assertIn(f"(literal {self.mod.sb_escape(fake_main / rel)})", rule3, f"{kind} main: {rel}")

            # Live Seatbelt enforcement on unsandboxed host
            if Path(self.mod.SANDBOX_EXEC_BIN).is_file():
                probe_nest = subprocess.run(
                    [self.mod.SANDBOX_EXEC_BIN, "-p", "(version 1)(allow default)", "/usr/bin/true"],
                    capture_output=True,
                )
                if probe_nest.returncode == 0:
                    sb = t / "t2_1.sb"
                    sb.write_text(self.mod.build_seatbelt_profile(), encoding="utf-8")
                    for rel in self.mod.QUARANTINED_KNOWLEDGE_FILES:
                        target = self.mod.REPO_ROOT / rel
                        if not target.is_file():
                            continue
                        chk = subprocess.run(
                            [
                                self.mod.SANDBOX_EXEC_BIN,
                                "-f",
                                str(sb),
                                sys.executable,
                                "-c",
                                "import errno, sys\ntry:\n open(sys.argv[1], 'rb').read(16)\n sys.exit(9)\nexcept PermissionError as e:\n sys.exit(0 if e.errno == errno.EPERM else 8)\n",
                                str(target),
                            ],
                            capture_output=True,
                        )
                        self.assertEqual(chk.returncode, 0, f"Seatbelt allowed reading {rel}! rc={chk.returncode}")

    def test_t2_2_mcp_extra_read_paths_validates_enabled_rea_only(self) -> None:
        import json
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(os.path.realpath(tmp))
            # Build a fake Ghidra & fake JDK dir and patch _MCP_DENY_TMP_SUBTREES so positive control works anywhere
            good_ghidra = t / "ghidra_12"
            (good_ghidra / "support").mkdir(parents=True)
            (good_ghidra / "support" / "analyzeHeadless").write_text("#!/bin/sh\n", encoding="utf-8")
            good_jdk = t / "jdk21"
            (good_jdk / "bin").mkdir(parents=True)
            (good_jdk / "bin" / "java").write_text("#!/bin/sh\n", encoding="utf-8")
            plain_dir = t / "not_a_tool_dir"
            plain_dir.mkdir()
            reg_file = t / "regular.txt"
            reg_file.write_text("hi\n", encoding="utf-8")

            # 1) Unpatched: broad roots, sensitive $HOME subdirs, /private/tmp, /private/var/folders, regular files all rejected
            for bad in (
                "/",
                str(self.mod.HOME_DIR),
                str(self.mod.HOME_DIR / ".ssh"),
                str(self.mod.HOME_DIR / ".config"),
                str(self.mod.REPO_ROOT),
                str(self.mod.REPO_ROOT.parent),
                "/private/tmp",
                str(reg_file),
                "relative/path",
            ):
                self.assertIsNone(self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", bad, require_exists=False), bad)
                self.assertIsNone(self.mod._validate_mcp_tool_dir("JAVA_HOME", bad, require_exists=False), bad)

            # 2) Existing dir without tool marker rejected; valid Ghidra/JDK dirs accepted (with isolated fake workspace/temp roots)
            fake_home = t / "home"
            fake_ws = t / "ws"
            fake_repo = fake_ws / "repo"
            fake_sb = fake_repo / "out" / "opencode-sandbox"
            fake_home.mkdir()
            fake_sb.mkdir(parents=True)
            with (
                mock.patch.object(self.mod, "_MCP_DENY_TMP_SUBTREES", ()),
                mock.patch.object(self.mod, "HOME_DIR", fake_home),
                mock.patch.object(self.mod, "REPO_ROOT", fake_repo),
                mock.patch.object(self.mod, "SANDBOX_ROOT", fake_sb),
                mock.patch.object(self.mod, "AUTH_HOME", fake_sb / "auth"),
                mock.patch.object(self.mod, "HOST_STATE_DIR", fake_sb / "host-state"),
                mock.patch.object(self.mod, "PROXY_LOGS_DIR", fake_sb / "proxy-logs"),
                mock.patch.object(self.mod, "_worktree_git_context", return_value=(fake_repo / ".git", None, fake_ws)),
            ):
                self.assertIsNone(self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(plain_dir), require_exists=True))
                self.assertIsNone(self.mod._validate_mcp_tool_dir("JAVA_HOME", str(plain_dir), require_exists=True))
                self.assertIsNone(self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(reg_file), require_exists=False))
                self.assertEqual(
                    self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(good_ghidra), require_exists=True),
                    good_ghidra,
                )
                self.assertEqual(
                    self.mod._validate_mcp_tool_dir("JAVA_HOME", str(good_jdk), require_exists=True),
                    good_jdk,
                )

                # Disabled REA server and non-rea servers MUST NOT emit extra read paths
                disabled_cfg = {
                    "mcp": {
                        "servers": {
                            "rea": {"enabled": False, "environment": {"GHIDRA_INSTALL_DIR": str(good_ghidra)}},
                            "other": {"enabled": True, "environment": {"JAVA_HOME": str(good_jdk)}},
                        }
                    }
                }
                self.assertEqual(self.mod._mcp_extra_read_paths(disabled_cfg), [])

                # Enabled REA emits ONLY validated paths
                enabled_cfg = {
                    "mcp": {
                        "servers": {
                            "rea": {
                                "enabled": True,
                                "environment": {
                                    "GHIDRA_INSTALL_DIR": str(good_ghidra),
                                    "JAVA_HOME": str(good_jdk),
                                },
                            }
                        }
                    }
                }
                self.assertEqual(self.mod._mcp_extra_read_paths(enabled_cfg), [good_ghidra, good_jdk])

                # Client profile (client_write_dir set) omits MCP extra read paths; server profile includes them
                client_dir = t / "client"
                client_dir.mkdir()
                srv_prof = self.mod.build_seatbelt_profile(server_port=45001, cfg=enabled_cfg)
                cli_prof = self.mod.build_seatbelt_profile(server_port=45001, client_write_dir=client_dir, cfg=enabled_cfg)
                self.assertIn(f"(subpath {self.mod.sb_escape(good_ghidra)})", srv_prof)
                self.assertNotIn(f"(subpath {self.mod.sb_escape(good_ghidra)})", cli_prof)

                # _sanitize_sandbox_mcp strips unsafe paths while canonicalizing & keeping valid ones (including padded whitespace!)
                san = self.mod._sanitize_sandbox_mcp(
                    {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "environment": {
                                    "GHIDRA_INSTALL_DIR": str(fake_home),
                                    "JAVA_HOME": f" {good_jdk} ",
                                },
                            }
                        }
                    },
                    allow_copy_or_warm=False,
                )
                assert san is not None
                self.assertEqual(san["servers"]["rea"]["environment"], {"JAVA_HOME": str(good_jdk)})

                san_padded_both = self.mod._sanitize_sandbox_mcp(
                    {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "environment": {
                                    "GHIDRA_INSTALL_DIR": f"{good_ghidra} ",
                                    "JAVA_HOME": f"{good_jdk} ",
                                },
                            }
                        }
                    },
                    allow_copy_or_warm=False,
                )
                assert san_padded_both is not None
                self.assertEqual(
                    san_padded_both["servers"]["rea"]["environment"],
                    {"GHIDRA_INSTALL_DIR": str(good_ghidra), "JAVA_HOME": str(good_jdk)},
                )

                # build_runtime_config() MUST write the canonical validated JAVA_HOME & GHIDRA_INSTALL_DIR into
                # runtime MCP config so production OpenCode MCP and selftest receive byte-identical paths!
                padded_runtime_base = {
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                                "environment": {
                                    "GHIDRA_INSTALL_DIR": f"{good_ghidra} ",
                                    "JAVA_HOME": f"{good_jdk} ",
                                },
                            }
                        }
                    }
                }
                rt_padded = self.mod.build_runtime_config(padded_runtime_base, proxy_port=45678)
                rt_rea_env = rt_padded["mcp"]["servers"]["rea"]["environment"]
                self.assertEqual(rt_rea_env["JAVA_HOME"], str(good_jdk))
                self.assertEqual(rt_rea_env["GHIDRA_INSTALL_DIR"], str(good_ghidra))
                self.assertTrue((Path(rt_rea_env["JAVA_HOME"]) / "bin" / "java").is_file())
                self.assertEqual(rt_rea_env["JAVA_HOME"], self.mod.sandbox_env(cfg=padded_runtime_base).get("JAVA_HOME"))

                # Invalid explicit JAVA_HOME (no bin/java) is stripped from runtime config instead of leaving dead override
                bad_explicit_base = {
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                                "environment": {"JAVA_HOME": str(plain_dir)},
                            }
                        }
                    }
                }
                rt_bad = self.mod.build_runtime_config(bad_explicit_base, proxy_port=45678)
                self.assertNotIn("JAVA_HOME", rt_bad["mcp"]["servers"]["rea"]["environment"])

                # Finding #4 (T2-2): Sanitizing an invalid explicit JAVA_HOME (existing dir lacking bin/java,
                # forbidden dir, or empty string) MUST persist `"JAVA_HOME": ""` (leaking zero forbidden path text)
                # so post-sanitization resolution STILL suppresses host `os.environ["JAVA_HOME"]` inheritance!
                for bad_label, raw_bad_mcp in (
                    (
                        "missing_bin_java",
                        {
                            "servers": {
                                "rea": {
                                    "type": "local",
                                    "command": ["/usr/bin/true"],
                                    "enabled": True,
                                    "environment": {"JAVA_HOME": str(plain_dir)},
                                }
                            }
                        },
                    ),
                    (
                        "forbidden_home_ssh",
                        {
                            "servers": {
                                "rea": {
                                    "type": "local",
                                    "command": ["/usr/bin/true"],
                                    "enabled": True,
                                    "environment": {"JAVA_HOME": str(fake_home / ".ssh")},
                                }
                            }
                        },
                    ),
                    (
                        "dual_env_valid_environment_invalid",
                        {
                            "servers": {
                                "rea": {
                                    "type": "local",
                                    "command": ["/usr/bin/true"],
                                    "enabled": True,
                                    "env": {"JAVA_HOME": str(good_jdk)},
                                    "environment": {"JAVA_HOME": str(plain_dir)},
                                }
                            }
                        },
                    ),
                ):
                    san_bad_java = self.mod._sanitize_sandbox_mcp(raw_bad_mcp, allow_copy_or_warm=False)
                    assert san_bad_java is not None, bad_label
                    self.assertEqual(
                        san_bad_java["servers"]["rea"].get("environment"),
                        {"JAVA_HOME": ""},
                        f"{bad_label}: sanitizer must persist empty JAVA_HOME suppression sentinel",
                    )
                    self.assertNotIn(".ssh", json.dumps(san_bad_java))
                    self.assertNotIn("not_a_tool_dir", json.dumps(san_bad_java))
                    san_cfg_obj = {"mcp": san_bad_java}
                    raw_cfg_obj = {"mcp": raw_bad_mcp}
                    with mock.patch.dict(os.environ, {"JAVA_HOME": str(good_jdk)}, clear=False):
                        self.assertEqual(
                            self.mod._resolve_rea_mcp_env(san_cfg_obj),
                            self.mod._resolve_rea_mcp_env(raw_cfg_obj),
                            f"{bad_label}: sanitized config must match raw resolver",
                        )
                        self.assertNotIn("JAVA_HOME", self.mod._resolve_rea_mcp_env(san_cfg_obj))
                        self.assertIsNone(self.mod._effective_rea_java_home(san_cfg_obj))
                        self.assertEqual(self.mod._mcp_extra_read_paths(san_cfg_obj), [])
                        self.assertNotIn("JAVA_HOME", self.mod.sandbox_env(cfg=san_cfg_obj))
                        rt_suppressed = self.mod.build_runtime_config(san_cfg_obj, proxy_port=45678)
                        self.assertNotIn("JAVA_HOME", rt_suppressed["mcp"]["servers"]["rea"]["environment"])
                        prof_suppressed = self.mod.build_seatbelt_profile(server_port=45001, cfg=san_cfg_obj)
                        self.assertNotIn(f"(subpath {self.mod.sb_escape(good_jdk)})", prof_suppressed)
                # Persisted `"JAVA_HOME": ""` passes _sandbox_config_is_clean(), while whitespace `"   "` is rejected
                with mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()):
                    base_supp = self.mod.build_sandbox_config(allow_copy_or_warm=False)
                supp_persisted = {
                    **base_supp,
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                                "environment": {"JAVA_HOME": ""},
                            }
                        }
                    },
                }
                self.assertTrue(self.mod._sandbox_config_is_clean(supp_persisted))
                ws_persisted = {
                    **base_supp,
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                                "environment": {"JAVA_HOME": "   "},
                            }
                        }
                    },
                }
                self.assertFalse(self.mod._sandbox_config_is_clean(ws_persisted))

                # Upgrade path (entry #31 Finding #1): pre-upgrade derived config (from 569ae90, omitting
                # invalid explicit JAVA_HOME yet passing _sandbox_config_is_clean()) MUST be regenerated on
                # normal startup `prepare_sandbox(rebuild_config=False)` so explicit invalid JAVA_HOME suppresses
                # host JDK inheritance while genuinely omitted JAVA_HOME preserves host JDK inheritance!
                pre_upgrade_cfg = {
                    **base_supp,
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                            }
                        }
                    },
                }
                self.assertTrue(self.mod._sandbox_config_is_clean(pre_upgrade_cfg))
                for upg_label, global_env, expect_host_jdk in (
                    ("explicit_invalid_java_home", {"JAVA_HOME": str(plain_dir)}, False),
                    ("genuinely_omitted_java_home", {}, True),
                ):
                    upg_dir = t / f"upg_{upg_label}"
                    upg_cfg_dir = upg_dir / "config" / "opencode"
                    upg_cfg_dir.mkdir(parents=True)
                    upg_cfg_file = upg_cfg_dir / "opencode.jsonc"
                    upg_cfg_file.write_text(json.dumps(pre_upgrade_cfg, indent=2) + "\n", encoding="utf-8")
                    upg_prof_file = upg_dir / "sandbox.sb"
                    upg_global = upg_dir / "global_opencode.jsonc"
                    upg_rea: dict = {"type": "local", "command": ["/usr/bin/true"], "enabled": True}
                    if global_env:
                        upg_rea["environment"] = global_env
                    upg_global.write_text(json.dumps({"mcp": {"servers": {"rea": upg_rea}}}), encoding="utf-8")
                    with (
                        mock.patch.object(self.mod, "CONFIG_DIR", upg_cfg_dir),
                        mock.patch.object(self.mod, "SANDBOX_CONFIG_JSONC", upg_cfg_file),
                        mock.patch.object(self.mod, "SANDBOX_PROFILE", upg_prof_file),
                        mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", (upg_global,)),
                        mock.patch.object(self.mod, "ensure_dirs"),
                        mock.patch.object(self.mod, "prepare_cargo_home"),
                        mock.patch.object(self.mod, "sync_agents_md"),
                        mock.patch.dict(os.environ, {"JAVA_HOME": str(good_jdk)}, clear=False),
                    ):
                        self.mod.prepare_sandbox(rebuild_config=False)
                        reloaded_cfg = json.loads(upg_cfg_file.read_text(encoding="utf-8"))
                        eff_j = self.mod._effective_rea_java_home(reloaded_cfg)
                        srv_e = self.mod.sandbox_env(cfg=reloaded_cfg)
                        rt_u = self.mod.build_runtime_config(reloaded_cfg, proxy_port=45678, effective_java_home=eff_j)
                        prof_u = upg_prof_file.read_text(encoding="utf-8")
                    if expect_host_jdk:
                        self.assertNotIn("JAVA_HOME", reloaded_cfg["mcp"]["servers"]["rea"].get("environment", {}), upg_label)
                        self.assertEqual(eff_j, good_jdk, upg_label)
                        self.assertEqual(srv_e.get("JAVA_HOME"), str(good_jdk), upg_label)
                        self.assertEqual(rt_u["mcp"]["servers"]["rea"]["environment"].get("JAVA_HOME"), str(good_jdk), upg_label)
                        self.assertIn(f"(subpath {self.mod.sb_escape(good_jdk)})", prof_u, upg_label)
                    else:
                        self.assertEqual(reloaded_cfg["mcp"]["servers"]["rea"].get("environment"), {"JAVA_HOME": ""}, upg_label)
                        self.assertIsNone(eff_j, upg_label)
                        self.assertNotIn("JAVA_HOME", srv_e, upg_label)
                        self.assertNotIn("JAVA_HOME", rt_u["mcp"]["servers"]["rea"]["environment"], upg_label)
                        self.assertNotIn(f"(subpath {self.mod.sb_escape(good_jdk)})", prof_u, upg_label)

                # Dual `env` + `environment` conflict (valid legacy `env.GHIDRA_INSTALL_DIR`, missing `environment.GHIDRA_INSTALL_DIR`):
                # canonical `environment` wins with NO fallback to `env` across _resolve_rea_mcp_env(), build_runtime_config(),
                # _mcp_extra_read_paths(), and cmd_selftest()!
                missing_ghidra = t / "missing_ghidra_dir"
                dual_conflict_cfg = {
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                                "env": {"GHIDRA_INSTALL_DIR": str(good_ghidra)},
                                "environment": {"GHIDRA_INSTALL_DIR": str(missing_ghidra)},
                            }
                        }
                    }
                }
                with mock.patch.dict(os.environ, {"JAVA_HOME": ""}, clear=False):
                    self.assertNotIn("GHIDRA_INSTALL_DIR", self.mod._resolve_rea_mcp_env(dual_conflict_cfg))
                    self.assertEqual(self.mod._mcp_extra_read_paths(dual_conflict_cfg), [])
                    rt_dual = self.mod.build_runtime_config(dual_conflict_cfg, proxy_port=45678)
                    self.assertNotIn("env", rt_dual["mcp"]["servers"]["rea"])
                    self.assertNotIn("GHIDRA_INSTALL_DIR", rt_dual["mcp"]["servers"]["rea"]["environment"])

                # Legacy-only `env.GHIDRA_INSTALL_DIR` (padded) is folded into canonical `environment` by sanitizer & runtime builder
                legacy_only_mcp = {
                    "servers": {
                        "rea": {
                            "type": "local",
                            "command": ["/usr/bin/true"],
                            "enabled": True,
                            "env": {"GHIDRA_INSTALL_DIR": f"{good_ghidra} "},
                        }
                    }
                }
                san_leg = self.mod._sanitize_sandbox_mcp(legacy_only_mcp, allow_copy_or_warm=False)
                assert san_leg is not None
                self.assertNotIn("env", san_leg["servers"]["rea"])
                self.assertEqual(san_leg["servers"]["rea"]["environment"], {"GHIDRA_INSTALL_DIR": str(good_ghidra)})
                with mock.patch.dict(os.environ, {"JAVA_HOME": ""}, clear=False):
                    leg_cfg = {"mcp": legacy_only_mcp}
                    self.assertEqual(self.mod._resolve_rea_mcp_env(leg_cfg).get("GHIDRA_INSTALL_DIR"), str(good_ghidra))
                    self.assertEqual(self.mod._mcp_extra_read_paths(leg_cfg), [good_ghidra])
                    rt_leg = self.mod.build_runtime_config(leg_cfg, proxy_port=45678)
                    self.assertNotIn("env", rt_leg["mcp"]["servers"]["rea"])
                    self.assertEqual(rt_leg["mcp"]["servers"]["rea"]["environment"]["GHIDRA_INSTALL_DIR"], str(good_ghidra))

                # Split-worktree sibling dir under REPO_ROOT.parent MUST be rejected even when neighbours_dir != REPO_ROOT.parent
                fake_dev = t / "dev"
                fake_main = fake_dev / "rbr"
                fake_wt_parent = t / "worktrees" / "rbr"
                fake_wt_active = fake_wt_parent / "wt_active"
                sibling_wt_ghidra = fake_wt_parent / "wt_sibling" / "ghidra_12"
                (sibling_wt_ghidra / "support").mkdir(parents=True)
                (sibling_wt_ghidra / "support" / "analyzeHeadless").write_text("#!/bin/sh\n", encoding="utf-8")
                fake_wt_sb = fake_wt_active / "out" / "opencode-sandbox"
                fake_wt_sb.mkdir(parents=True)
                fake_main.mkdir(parents=True)
                with (
                    mock.patch.object(self.mod, "REPO_ROOT", fake_wt_active),
                    mock.patch.object(self.mod, "SANDBOX_ROOT", fake_wt_sb),
                    mock.patch.object(self.mod, "_worktree_git_context", return_value=(fake_main / ".git", fake_main, fake_dev)),
                ):
                    self.assertIsNone(
                        self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(sibling_wt_ghidra), require_exists=True),
                        "sibling worktree under REPO_ROOT.parent must be rejected",
                    )
                    sib_cfg = {"mcp": {"servers": {"rea": {"enabled": True, "environment": {"GHIDRA_INSTALL_DIR": str(sibling_wt_ghidra)}}}}}
                    self.assertNotIn(sibling_wt_ghidra, self.mod._mcp_extra_read_paths(sib_cfg))
                    with mock.patch.dict(os.environ, {"JAVA_HOME": ""}, clear=False):
                        self.assertEqual(self.mod._mcp_extra_read_paths(sib_cfg), [])
                    self.assertNotIn(
                        f"(subpath {self.mod.sb_escape(sibling_wt_ghidra)})",
                        self.mod.build_seatbelt_profile(server_port=45001, cfg=sib_cfg),
                    )
                    # Alternate-case spelling of forbidden dir on case-insensitive APFS MUST also be rejected
                    ssh_dir = fake_home / ".ssh" / "ghidra_12"
                    (ssh_dir / "support").mkdir(parents=True)
                    (ssh_dir / "support" / "analyzeHeadless").write_text("#!/bin/sh\n", encoding="utf-8")
                    alt_case_ssh = str(fake_home / ".SSH" / "ghidra_12")
                    self.assertIsNone(
                        self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", alt_case_ssh, require_exists=True),
                        "alternate-case alias of ~/.ssh must be rejected",
                    )
                    alt_case_sib = str(fake_wt_parent).replace("/worktrees/", "/WORKTREES/") + "/wt_sibling/ghidra_12"
                    self.assertIsNone(
                        self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", alt_case_sib, require_exists=True),
                        "alternate-case alias of sibling worktree must be rejected",
                    )
                    self.assertIsNone(
                        self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", "/Volumes/Extreme/opencode/ghidra_12", require_exists=False),
                        "/Volumes/Extreme/opencode must be rejected",
                    )

                # Default-deny `$HOME`: strict child of ~/Applications allowed for GHIDRA, ~/Library/Java/JavaVirtualMachines
                # allowed for JAVA_HOME (not shadowed by Library!), arbitrary ~/other_dir and ~/Library/Keychains rejected
                home_apps_ghidra = fake_home / "Applications" / "ghidra_12"
                (home_apps_ghidra / "support").mkdir(parents=True)
                (home_apps_ghidra / "support" / "analyzeHeadless").write_text("#!/bin/sh\n", encoding="utf-8")
                home_lib_jdk = fake_home / "Library" / "Java" / "JavaVirtualMachines" / "jdk-21.jdk" / "Contents" / "Home"
                (home_lib_jdk / "bin").mkdir(parents=True)
                (home_lib_jdk / "bin" / "java").write_text("#!/bin/sh\n", encoding="utf-8")
                home_lib_other = fake_home / "Library" / "Keychains" / "fake_jdk"
                (home_lib_other / "bin").mkdir(parents=True)
                (home_lib_other / "bin" / "java").write_text("#!/bin/sh\n", encoding="utf-8")
                home_other_ghidra = fake_home / "other_projects" / "ghidra_12"
                (home_other_ghidra / "support").mkdir(parents=True)
                (home_other_ghidra / "support" / "analyzeHeadless").write_text("#!/bin/sh\n", encoding="utf-8")
                self.assertEqual(
                    self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(home_apps_ghidra), require_exists=True),
                    self.mod._canonicalize_path(home_apps_ghidra),
                )
                self.assertEqual(
                    self.mod._validate_mcp_tool_dir("JAVA_HOME", str(home_lib_jdk), require_exists=True),
                    self.mod._canonicalize_path(home_lib_jdk),
                    "~/Library/Java/JavaVirtualMachines/<jdk> must not be shadowed by Library denylist",
                )
                self.assertIsNone(
                    self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(home_lib_jdk), require_exists=True),
                    "GHIDRA_INSTALL_DIR must not accept ~/Library/Java/JavaVirtualMachines",
                )
                self.assertIsNone(
                    self.mod._validate_mcp_tool_dir("JAVA_HOME", str(home_lib_other), require_exists=True),
                    "other ~/Library/* subdirs must remain denied",
                )
                self.assertIsNone(
                    self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(home_other_ghidra), require_exists=True),
                    "non-allowlisted $HOME subdir must be rejected",
                )

                # Inherited environment-only `JAVA_HOME` (even with trailing whitespace!) MUST be resolved ONCE
                # and consistently wired into runtime MCP config, sandbox_env(), AND server/selftest Seatbelt profiles
                # (never client or disabled REA!)
                rea_inherited_java_cfg = {
                    "mcp": {"servers": {"rea": {"enabled": True, "command": ["/usr/bin/true"], "environment": {}}}}
                }
                canon_home_jdk = self.mod._canonicalize_path(home_lib_jdk)
                with mock.patch.dict(os.environ, {"JAVA_HOME": f"{home_lib_jdk} "}, clear=False):
                    self.assertEqual(self.mod._effective_rea_java_home(rea_inherited_java_cfg), canon_home_jdk)
                    rt_inh = self.mod.build_runtime_config(rea_inherited_java_cfg, proxy_port=45001)
                    srv_env_j = self.mod.sandbox_env(cfg=rea_inherited_java_cfg)
                    cli_env_j = self.mod.sandbox_env(client_dir=client_dir, cfg=rea_inherited_java_cfg)
                    dis_env_j = self.mod.sandbox_env(cfg=disabled_cfg)
                    srv_prof_j = self.mod.build_seatbelt_profile(server_port=45001, cfg=rea_inherited_java_cfg)
                    selftest_prof_j = self.mod.build_seatbelt_profile(cfg=rea_inherited_java_cfg)
                    cli_prof_j = self.mod.build_seatbelt_profile(
                        server_port=45001, client_write_dir=client_dir, cfg=rea_inherited_java_cfg
                    )
                    dis_prof_j = self.mod.build_seatbelt_profile(server_port=45001, cfg=disabled_cfg)
                self.assertEqual(rt_inh["mcp"]["servers"]["rea"]["environment"].get("JAVA_HOME"), str(canon_home_jdk))
                self.assertEqual(srv_env_j.get("JAVA_HOME"), str(canon_home_jdk))
                self.assertIn(f"(subpath {self.mod.sb_escape(canon_home_jdk)})", srv_prof_j)
                self.assertIn(f"(subpath {self.mod.sb_escape(canon_home_jdk)})", selftest_prof_j)
                self.assertNotIn("JAVA_HOME", cli_env_j)
                self.assertNotIn(f"(subpath {self.mod.sb_escape(canon_home_jdk)})", cli_prof_j)
                self.assertNotIn("JAVA_HOME", dis_env_j)
                self.assertNotIn(f"(subpath {self.mod.sb_escape(canon_home_jdk)})", dis_prof_j)

                # Checkout directly under $HOME ($HOME/rbr): neighbours_dir == $HOME MUST reject ALL siblings under $HOME!
                home_repo = fake_home / "rbr"
                home_repo_sb = home_repo / "out" / "opencode-sandbox"
                home_repo_sb.mkdir(parents=True)
                with (
                    mock.patch.object(self.mod, "REPO_ROOT", home_repo),
                    mock.patch.object(self.mod, "SANDBOX_ROOT", home_repo_sb),
                    mock.patch.object(self.mod, "_worktree_git_context", return_value=(home_repo / ".git", None, fake_home)),
                ):
                    self.assertIsNone(
                        self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(home_other_ghidra), require_exists=True),
                        "sibling checkout under $HOME/rbr must be rejected",
                    )
                    self.assertIsNone(
                        self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(home_apps_ghidra), require_exists=True),
                        "when $HOME is workspace root, even $HOME/Applications must be rejected",
                    )
                    self.assertIsNone(
                        self.mod._validate_mcp_tool_dir("JAVA_HOME", str(home_lib_jdk), require_exists=True),
                        "when $HOME is workspace root, even ~/Library/Java/JavaVirtualMachines must be rejected",
                    )

                # Symlink located inside Seatbelt-writable scratch/ pointing to read-only binary (direct, 2-hop, AND
                # intermediate symlink before `..` traversing scratch/) MUST be rejected!
                fake_scratch = fake_sb / "scratch"
                fake_scratch.mkdir(parents=True, exist_ok=True)
                scratch_link = fake_scratch / "fake_rea"
                scratch_link.symlink_to("/usr/bin/true")
                ro_hop_dir = t / "ro_hops"
                ro_hop_dir.mkdir(exist_ok=True)
                hop1 = ro_hop_dir / "hop1"
                hop1.symlink_to(scratch_link)
                # POSIX `<symlink>/..` traversal: safe_hop -> scratch/current -> good_ghidra/current, then `/../bin/rea`
                (good_ghidra / "current").mkdir(exist_ok=True)
                (good_ghidra / "bin").mkdir(exist_ok=True)
                good_rea_bin = good_ghidra / "bin" / "rea"
                good_rea_bin.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
                good_rea_bin.chmod(0o755)
                scratch_cur = fake_scratch / "current"
                scratch_cur.symlink_to(good_ghidra / "current")
                safe_hop = ro_hop_dir / "current"
                safe_hop.symlink_to(scratch_cur)
                parent_component_exe = safe_hop / ".." / "bin" / "rea"
                parent_component_dir = safe_hop / ".."
                with mock.patch.object(self.mod, "SCRATCH_DIR", fake_scratch):
                    self.assertTrue(
                        self.mod._path_is_sandbox_writable(str(scratch_link)),
                        "symlink located in scratch/ pointing to /usr/bin/true must be treated as sandbox-writable",
                    )
                    self.assertTrue(
                        self.mod._path_is_sandbox_writable(str(hop1)),
                        "2-hop symlink passing through scratch/ must be treated as sandbox-writable",
                    )
                    self.assertTrue(
                        self.mod._path_is_sandbox_writable(str(parent_component_exe)),
                        "intermediate symlink before `..` traversing scratch/ must be treated as sandbox-writable",
                    )
                    res_cmd, res_err = self.mod._resolve_rea_cmd([str(scratch_link), "mcp"], "/usr/bin:/bin")
                    self.assertIsNone(res_cmd)
                    self.assertIn("Seatbelt-writable", res_err)
                    res_cmd2, _ = self.mod._resolve_rea_cmd([str(parent_component_exe), "mcp"], "/usr/bin:/bin")
                    self.assertIsNone(res_cmd2)
                    self.assertIsNone(
                        self.mod._validate_mcp_tool_dir("GHIDRA_INSTALL_DIR", str(parent_component_dir), require_exists=True),
                        "tool root reached via `<symlink>/..` traversing sandbox/scratch must be rejected",
                    )

                # _sandbox_config_is_clean rejects padded/non-canonical persisted tool paths while accepting canonical ones
                with mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()):
                    base_in = self.mod.build_sandbox_config(allow_copy_or_warm=False)
                padded_persisted = {
                    **base_in,
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                                "environment": {"JAVA_HOME": f"{good_jdk} "},
                            }
                        }
                    },
                }
                self.assertFalse(
                    self.mod._sandbox_config_is_clean(padded_persisted),
                    "persisted JAVA_HOME with trailing space must fail _sandbox_config_is_clean()",
                )
                legacy_env_persisted = {
                    **base_in,
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                                "env": {"GHIDRA_INSTALL_DIR": str(good_ghidra)},
                            }
                        }
                    },
                }
                self.assertFalse(
                    self.mod._sandbox_config_is_clean(legacy_env_persisted),
                    "persisted legacy `env` key on rea must be rejected at config boundary",
                )
                clean_persisted = {
                    **base_in,
                    "mcp": {
                        "servers": {
                            "rea": {
                                "type": "local",
                                "command": ["/usr/bin/true"],
                                "enabled": True,
                                "environment": {"JAVA_HOME": str(good_jdk), "GHIDRA_INSTALL_DIR": str(good_ghidra)},
                            }
                        }
                    },
                }
                self.assertTrue(self.mod._sandbox_config_is_clean(clean_persisted))

            # _sandbox_config_is_clean rejects persisted enabled REA with unsafe GHIDRA_INSTALL_DIR
            with mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()):
                base = self.mod.build_sandbox_config(allow_copy_or_warm=False)
            bad_persisted = {
                **base,
                "mcp": {
                    "servers": {
                        "rea": {
                            "type": "local",
                            "command": ["/usr/bin/true"],
                            "enabled": True,
                            "environment": {"GHIDRA_INSTALL_DIR": str(self.mod.HOME_DIR)},
                        }
                    }
                },
            }
            self.assertFalse(self.mod._sandbox_config_is_clean(bad_persisted))

    def test_t2_3_migrate_legacy_auth_symlink_empty_fastpath_and_confined_export(self) -> None:
        import contextlib
        import json
        import sqlite3
        import subprocess
        import sys
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(os.path.realpath(tmp))
            fake_data = t / "data"
            fake_host = t / "host-state"
            fake_auth = t / "auth"
            fake_data.mkdir()
            fake_host.mkdir()
            fake_auth.mkdir()

            def _patches():
                return (
                    mock.patch.object(self.mod, "DATA_HOME", fake_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host),
                    mock.patch.object(self.mod, "AUTH_HOME", fake_auth),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", fake_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", fake_host / ".data_home_verified_clean"),
                    mock.patch.object(self.mod, "ensure_dirs"),
                )

            # 1) Empty store fast path: ZERO subprocesses launched, verified-clean marker written
            calls: list[list[str]] = []
            with (
                _patches()[0],
                _patches()[1],
                _patches()[2],
                _patches()[3],
                _patches()[4],
                _patches()[5],
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=lambda cmd, **kw: calls.append(cmd)),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=lambda cmd, **kw: calls.append(cmd)),
            ):
                rc_empty = self.mod._migrate_legacy_auth()
            self.assertEqual(rc_empty, 0)
            self.assertEqual(calls, [])
            self.assertEqual((fake_host / ".data_home_verified_clean").read_text(encoding="utf-8").strip(), "empty")

            # 2) Symlinked opencode/ dir, opencode.db, and opencode.db-wal MUST fail closed BEFORE any SQLite open or subprocess
            outside = t / "outside.db"
            c_out = sqlite3.connect(str(outside))
            c_out.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
            c_out.execute("INSERT INTO credential VALUES ('1', 'openai', '{}')")
            c_out.commit()
            c_out.close()

            oc_dir = fake_data / "opencode"
            oc_dir.mkdir()
            db_link = oc_dir / "opencode.db"
            db_link.symlink_to(outside)
            with (
                _patches()[0],
                _patches()[1],
                _patches()[2],
                _patches()[3],
                _patches()[4],
                _patches()[5],
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=AssertionError("must not invoke subprocess on symlink")),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=AssertionError("must not invoke subprocess on symlink")),
            ):
                self.assertEqual(self.mod._migrate_legacy_auth(), 1)
            db_link.unlink()

            # Real DB + symlinked -wal also refused
            real_db = oc_dir / "opencode.db"
            c_real = sqlite3.connect(str(real_db))
            c_real.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
            c_real.execute("INSERT INTO credential VALUES ('c1', 'openai', '{\"type\":\"oauth\"}')")
            c_real.commit()
            c_real.close()
            wal_link = Path(f"{real_db}-wal")
            wal_link.symlink_to(outside)
            with (
                _patches()[0],
                _patches()[1],
                _patches()[2],
                _patches()[3],
                _patches()[4],
                _patches()[5],
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=AssertionError("must not invoke subprocess on symlink WAL")),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=AssertionError("must not invoke subprocess on symlink WAL")),
            ):
                self.assertEqual(self.mod._migrate_legacy_auth(), 1)
            wal_link.unlink()
            # Clear step 1's empty-store marker so step 3 starts as a true pre-marker legacy DB
            (fake_host / ".data_home_verified_clean").unlink(missing_ok=True)

            # 3) Real DB runs exclusively claimed inside HOST_STATE_DIR/migrate-claim/, with preflight (zero-net),
            #    port-pinned serve & export, AND scrub+verify (zero-net) ALL inside sandbox-exec with ZERO direct
            #    sqlite3.connect() calls in the launcher and DATA_HOME hard-quarantined across all 3 steps!
            import shutil

            # Switch real_db to WAL mode (OpenCode's journal mode) so a pre-claim open fd can commit mid-migration
            c_wal_init = sqlite3.connect(str(real_db))
            c_wal_init.execute("PRAGMA journal_mode = WAL;")
            c_wal_init.commit()
            c_wal_init.close()

            real_subproc_run = subprocess.run
            real_subproc_popen = subprocess.Popen
            real_sqlite_connect = sqlite3.connect
            captured_profiles: dict[str, str] = {}

            class _FakeMigProc:
                pid = 424242
                returncode = None

                def poll(self):
                    return None

            class _FakeConn:
                def __enter__(self):
                    return self

                def __exit__(self, *_a):
                    return False

            def _make_harness(
                *,
                on_export=None,
                on_before_scrub=None,
                auth_dest_rows: list[dict] | None = None,
                export_payload: list[dict] | None = None,
            ):
                recorded_runs: list[tuple[list[str], dict[str, str]]] = []
                recorded_popens: list[tuple[list[str], dict[str, str]]] = []
                profiles: dict[str, str] = {}
                auth_store: dict[str, dict] = {}
                if auth_dest_rows is not None:
                    for item in auth_dest_rows:
                        auth_store[item["id"]] = item
                default_export = (
                    export_payload
                    if export_payload is not None
                    else [{"id": "c1", "integrationID": "openai", "active": True, "value": {"type": "oauth"}}]
                )

                def fake_popen(cmd: list[str], **kw):
                    if isinstance(cmd, list) and len(cmd) >= 4 and cmd[0] == self.mod.SANDBOX_EXEC_BIN and cmd[3] == sys.executable:
                        env = dict(kw.get("env") or {})
                        recorded_popens.append((list(cmd), env))
                        profiles["scrub"] = Path(cmd[2]).read_text(encoding="utf-8")
                        if on_before_scrub is not None:
                            on_before_scrub(cmd, env)
                        return real_subproc_popen(
                            cmd[3:],
                            cwd=kw.get("cwd"),
                            env=env,
                            stdin=kw.get("stdin"),
                            stdout=kw.get("stdout"),
                            stderr=kw.get("stderr"),
                            start_new_session=kw.get("start_new_session", False),
                        )
                    if not (isinstance(cmd, list) and len(cmd) >= 4 and cmd[0] == self.mod.SANDBOX_EXEC_BIN and "serve" in cmd):
                        return real_subproc_popen(cmd, **kw)
                    env = dict(kw.get("env") or {})
                    recorded_popens.append((list(cmd), env))
                    profiles["export"] = Path(cmd[2]).read_text(encoding="utf-8")
                    return _FakeMigProc()

                def fake_run(cmd: list[str], **kw):
                    env = dict(kw.get("env") or {})
                    recorded_runs.append((list(cmd), env))
                    if cmd[0] == self.mod.SANDBOX_EXEC_BIN and cmd[3] == sys.executable:
                        prof_path = Path(cmd[2])
                        prof_txt = prof_path.read_text(encoding="utf-8")
                        if "preflight" in prof_path.name:
                            profiles["preflight"] = prof_txt
                        # Execute the REAL preflight_py script directly (stripping sandbox-exec for nested-Seatbelt compatibility)
                        return real_subproc_run(
                            cmd[3:],
                            cwd=kw.get("cwd"),
                            env=env,
                            stdin=subprocess.DEVNULL,
                            capture_output=True,
                            text=True,
                            timeout=kw.get("timeout"),
                        )
                    if cmd[0] == self.mod.SANDBOX_EXEC_BIN and "export" in cmd:
                        self.assertIn("--server", cmd)
                        self.assertIn("http://127.0.0.1:45678", cmd)
                        if on_export is not None:
                            on_export(cmd, env)
                        return subprocess.CompletedProcess(
                            cmd,
                            0,
                            stdout=json.dumps(default_export),
                            stderr="",
                        )
                    if cmd[0] == self.mod.OPENCODE_BIN and "import" in cmd:
                        # Simulate real OpenCode v2.4.2 behavior: skip pre-existing IDs and exit 0!
                        incoming = json.loads(kw.get("input") or "[]")
                        for item in incoming:
                            auth_store.setdefault(item["id"], item)
                        return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")
                    if cmd[0] == self.mod.OPENCODE_BIN and "export" in cmd and "--standalone" in cmd:
                        return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(list(auth_store.values())), stderr="")
                    raise AssertionError(f"unexpected subprocess call: {cmd}")

                return recorded_runs, recorded_popens, profiles, fake_popen, fake_run

            # 3a) Concurrent credential commit to the claimed store AFTER staging/preflight and BEFORE Phase 1 admission
            #     MUST prove DATA_HOME/opencode is absent during migration, fail closed BEFORE export/AUTH_HOME/markers,
            #     and atomically restore DATA_HOME/opencode with BOTH c1 and c2 intact!
            claim_seen_before_admit = [False]

            def _on_before_scrub_concurrent_commit(_cmd, _env):
                self.assertFalse(oc_dir.exists(), "DATA_HOME/opencode must be absent while exclusively claimed!")
                claims_now = list((fake_host / "migrate-claim").iterdir())
                self.assertEqual(len(claims_now), 1)
                claimed_db = claims_now[0] / "opencode" / "opencode.db"
                self.assertTrue(claimed_db.is_file())
                claim_seen_before_admit[0] = True
                # Commit c2 to claimed store after staging and before Phase 1 admission acquires BEGIN EXCLUSIVE
                c_race = real_sqlite_connect(str(claimed_db))
                c_race.execute("INSERT INTO credential VALUES ('c2', 'openai', '{\"type\":\"oauth\",\"new\":true}')")
                c_race.commit()
                c_race.close()

            rec_r_race, rec_p_race, prof_race, fp_race, fr_race = _make_harness(on_before_scrub=_on_before_scrub_concurrent_commit)
            with (
                _patches()[0],
                _patches()[1],
                _patches()[2],
                _patches()[3],
                _patches()[4],
                _patches()[5],
                mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                mock.patch.object(self.mod, "free_port", return_value=45678),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_race),
                mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                mock.patch.object(self.mod, "_stop_process_group"),
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_race),
            ):
                rc_race = self.mod._migrate_legacy_auth()
            self.assertTrue(claim_seen_before_admit[0])
            self.assertEqual(rc_race, 1, "concurrent credential commit after staging must fail closed at Phase 1 admission")
            self.assertEqual(len(rec_p_race), 1, "must abort at Phase 1 admission without starting export server")
            self.assertFalse((fake_host / ".legacy_scrub_pending").exists(), "Phase 1 rejection must not write pending marker")
            self.assertFalse((fake_host / ".data_home_verified_clean").exists())
            self.assertEqual(list((fake_host / "migrate-claim").iterdir()), [], "claimed store must be restored on clean rollback")
            c_chk = sqlite3.connect(str(real_db))
            surviving_ids = sorted(r[0] for r in c_chk.execute("SELECT id FROM credential").fetchall())
            c_chk.close()
            self.assertEqual(surviving_ids, ["c1", "c2"], "both rows must survive when claimed DB changed after staging!")

            # 3a-bis) Retry after same-ID credential rotation where OpenCode `auth import` skips existing ID (exiting 0)
            #         MUST fail closed on AUTH_HOME destination payload mismatch BEFORE scrub and restore claimed store untouched!
            rec_r_skip, rec_p_skip, _prof_skip, fp_skip, fr_skip = _make_harness(
                auth_dest_rows=[
                    {"id": "c1", "integrationID": "openai", "active": True, "value": {"type": "oauth", "token": "OLD"}},
                ],
                export_payload=[
                    {"id": "c1", "integrationID": "openai", "active": True, "value": {"type": "oauth", "token": "NEW"}},
                    {"id": "c2", "integrationID": "openai", "active": True, "value": {"type": "oauth", "new": True}},
                ],
            )
            with (
                _patches()[0],
                _patches()[1],
                _patches()[2],
                _patches()[3],
                _patches()[4],
                _patches()[5],
                mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                mock.patch.object(self.mod, "free_port", return_value=45678),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_skip),
                mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                mock.patch.object(self.mod, "_stop_process_group"),
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_skip),
            ):
                rc_skip = self.mod._migrate_legacy_auth()
            self.assertEqual(rc_skip, 1, "same-ID payload mismatch in AUTH_HOME must fail closed before scrub!")
            self.assertFalse((fake_host / ".data_home_verified_clean").exists())
            self.assertEqual(list((fake_host / "migrate-claim").iterdir()), [])
            c_chk2 = sqlite3.connect(str(real_db))
            self.assertEqual(
                sorted(r[0] for r in c_chk2.execute("SELECT id FROM credential").fetchall()),
                ["c1", "c2"],
                "live DATA_HOME rows must survive when AUTH_HOME payload verification fails!",
            )
            c_chk2.close()

            # 3b-pre) Concurrent recreation of DATA_HOME/opencode (even as an EMPTY directory OR with a replacement DB!)
            #         while migration holds the exclusively claimed store MUST fail closed via atomic RENAME_EXCL at publish,
            #         preserving the claimed store under HOST_STATE_DIR/migrate-claim/ without clobbering or marking clean!
            two_rows_payload = [
                {"id": "c1", "integrationID": "openai", "active": True, "value": {"type": "oauth"}},
                {"id": "c2", "integrationID": "openai", "active": True, "value": {"type": "oauth", "new": True}},
            ]
            # Snapshot original store before testing publish conflict so we can restore cleanly afterward
            orig_store_backup = t / "orig_store_backup"
            shutil.copytree(oc_dir, orig_store_backup)

            def _recreate_empty_oc_dir(_cmd, _env):
                self.assertFalse(oc_dir.exists())
                oc_dir.mkdir()

            _r_emp, _p_emp, _prof_emp, fp_emp, fr_emp = _make_harness(
                on_before_scrub=_recreate_empty_oc_dir,
                export_payload=two_rows_payload,
            )
            with (
                _patches()[0],
                _patches()[1],
                _patches()[2],
                _patches()[3],
                _patches()[4],
                _patches()[5],
                mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                mock.patch.object(self.mod, "free_port", return_value=45678),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_emp),
                mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                mock.patch.object(self.mod, "_stop_process_group"),
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_emp),
            ):
                rc_pub_conflict = self.mod._migrate_legacy_auth()
            self.assertEqual(rc_pub_conflict, 1, "RENAME_EXCL publish must fail closed even over a concurrently created EMPTY dir!")
            self.assertTrue((fake_host / ".legacy_scrub_pending").is_file())
            self.assertFalse((fake_host / ".data_home_verified_clean").exists())
            stranded_claims = list((fake_host / "migrate-claim").iterdir())
            self.assertEqual(len(stranded_claims), 1, "claimed store must be preserved under HOST_STATE_DIR/migrate-claim on publish conflict")
            self.assertTrue((stranded_claims[0] / "opencode" / "opencode.db").is_file())
            # Both launch gate AND re-running migrate-legacy MUST fail closed while a stranded claim exists!
            with _patches()[0], _patches()[1], _patches()[3], _patches()[4]:
                with self.assertRaisesRegex(RuntimeError, "migrate-claim"):
                    self.mod._ensure_no_data_home_credentials()
            with _patches()[0], _patches()[1], _patches()[2], _patches()[3], _patches()[4], _patches()[5]:
                self.assertEqual(self.mod._migrate_legacy_auth(), 1)
            # Clear stranded claim and restore original store backup for remaining subtests
            shutil.rmtree(stranded_claims[0])
            oc_dir.rmdir()
            shutil.copytree(orig_store_backup, oc_dir)

            # 3b-hot) Finding #3: Genuinely hot spilled rollback journal (journal_magic == d9d505f920a163d7,
            #         failing SQLite mode=ro upfront!) MUST recover cleanly inside confined migration for BOTH
            #         1-row and 0-row credential tables, scrub to 0 rows, unlink -journal, and write generation marker!
            for hot_label, has_committed_row in (("hot_with_row", True), ("hot_zero_rows", False)):
                hot_data = t / f"data_{hot_label}"
                hot_host = t / f"host_{hot_label}"
                hot_auth = t / f"auth_{hot_label}"
                hot_oc = hot_data / "opencode"
                hot_oc.mkdir(parents=True)
                hot_host.mkdir()
                hot_auth.mkdir()
                hot_db = hot_oc / "opencode.db"
                c_hot = sqlite3.connect(str(hot_db), isolation_level=None)
                c_hot.execute("PRAGMA page_size = 1024;")
                c_hot.execute("PRAGMA journal_mode = DELETE;")
                c_hot.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
                c_hot.execute("CREATE TABLE pad(id INTEGER PRIMARY KEY, blob TEXT)")
                if has_committed_row:
                    c_hot.execute("INSERT INTO credential VALUES ('c_hot', 'openai', '{\"type\":\"oauth\"}')")
                c_hot.execute("BEGIN;")
                for i in range(40):
                    c_hot.execute("INSERT INTO pad VALUES (?, ?)", (i, "A" * 900))
                c_hot.execute("COMMIT;")
                # Tiny cache forces dirty pages to spill into -journal with real hot-journal magic header!
                c_hot.execute("PRAGMA cache_size = 1;")
                c_hot.execute("BEGIN EXCLUSIVE;")
                c_hot.execute("INSERT INTO credential VALUES ('uncommitted_hot', 'openai', '{\"type\":\"oauth\"}')")
                for i in range(40):
                    c_hot.execute("UPDATE pad SET blob = ? WHERE id = ?", ("B" * 900, i))
                jrn_path = Path(f"{hot_db}-journal")
                self.assertTrue(jrn_path.is_file() and jrn_path.stat().st_size > 0, "hot journal must exist")
                jrn_bytes = jrn_path.read_bytes()
                db_bytes = hot_db.read_bytes()
                c_hot.execute("ROLLBACK;")
                c_hot.close()
                # Re-plant the exact crashed main DB + genuinely hot spilled rollback journal bytes
                hot_db.write_bytes(db_bytes)
                jrn_path.write_bytes(jrn_bytes)
                self.assertEqual(
                    jrn_bytes[:8],
                    bytes.fromhex("d9d505f920a163d7"),
                    f"fixture must produce real SQLite hot-journal magic ({hot_label})",
                )
                # Discriminating precondition: SQLite mode=ro MUST reject this genuinely hot journal!
                ro_chk = sqlite3.connect(f"file:{hot_db}?mode=ro", uri=True)
                try:
                    with self.assertRaisesRegex(sqlite3.OperationalError, "readonly"):
                        ro_chk.execute("SELECT COUNT(*) FROM credential").fetchall()
                finally:
                    ro_chk.close()

                hot_payload = (
                    [{"id": "c_hot", "integrationID": "openai", "active": True, "value": {"type": "oauth"}}]
                    if has_committed_row
                    else []
                )
                _rh, _ph, _profh, fp_hot, fr_hot = _make_harness(export_payload=hot_payload)
                with (
                    mock.patch.object(self.mod, "DATA_HOME", hot_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", hot_host),
                    mock.patch.object(self.mod, "AUTH_HOME", hot_auth),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", hot_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", hot_host / ".data_home_verified_clean"),
                    mock.patch.object(self.mod, "ensure_dirs"),
                    mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                    mock.patch.object(self.mod, "free_port", return_value=45678),
                    mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_hot),
                    mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                    mock.patch.object(self.mod, "_stop_process_group"),
                    mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_hot),
                ):
                    rc_hot = self.mod._migrate_legacy_auth()
                self.assertEqual(rc_hot, 0, f"recoverable hot rollback journal ({hot_label}) must migrate cleanly!")
                self.assertFalse(jrn_path.exists(), f"hot journal must be cleared after recovery ({hot_label})")
                self.assertFalse((hot_host / ".legacy_scrub_pending").exists())
                hot_oc_st = os.lstat(hot_oc)
                hot_db_st = os.lstat(hot_db)
                self.assertEqual(
                    (hot_host / ".data_home_verified_clean").read_text(encoding="utf-8").strip(),
                    f"scrubbed:{hot_oc_st.st_dev}:{hot_oc_st.st_ino}:{hot_db_st.st_dev}:{hot_db_st.st_ino}",
                )
                c_hot_post = sqlite3.connect(str(hot_db))
                self.assertEqual(c_hot_post.execute("SELECT COUNT(*) FROM credential").fetchone()[0], 0)
                self.assertEqual(c_hot_post.execute("PRAGMA freelist_count;").fetchone()[0], 0)
                c_hot_post.close()
                with (
                    mock.patch.object(self.mod, "DATA_HOME", hot_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", hot_host),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", hot_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", hot_host / ".data_home_verified_clean"),
                ):
                    self.mod._ensure_no_data_home_credentials()

            # 3b-enospc) Finding #2: Pre-move staging/claim mkdir ENOSPC MUST leave DATA_HOME, verified marker,
            #            sandbox launch gate, AND subsequent migration retry completely available!
            import errno as _errno

            for fail_prefix in ("mig_", "claim_"):
                en_data = t / f"data_enospc_{fail_prefix}"
                en_host = t / f"host_enospc_{fail_prefix}"
                en_auth = t / f"auth_enospc_{fail_prefix}"
                en_oc = en_data / "opencode"
                en_oc.mkdir(parents=True)
                en_host.mkdir()
                en_auth.mkdir()
                en_db = en_oc / "opencode.db"
                c_en = sqlite3.connect(str(en_db))
                c_en.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
                c_en.commit()
                c_en.close()
                en_oc_st, en_db_st = os.lstat(en_oc), os.lstat(en_db)
                en_marker = f"scrubbed:{en_oc_st.st_dev}:{en_oc_st.st_ino}:{en_db_st.st_dev}:{en_db_st.st_ino}\n"
                (en_host / ".data_home_verified_clean").write_text(en_marker, encoding="utf-8")

                real_os_mkdir = os.mkdir

                def _fail_mkdir_enospc(path, mode=0o777, *, _pfx=fail_prefix):
                    if Path(path).name.startswith(_pfx):
                        raise OSError(_errno.ENOSPC, "No space left on device", str(path))
                    return real_os_mkdir(path, mode)

                _re, _pe, _profe, fp_en, fr_en = _make_harness(export_payload=[])
                with (
                    mock.patch.object(self.mod, "DATA_HOME", en_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", en_host),
                    mock.patch.object(self.mod, "AUTH_HOME", en_auth),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", en_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", en_host / ".data_home_verified_clean"),
                    mock.patch.object(self.mod, "ensure_dirs"),
                    mock.patch.object(self.mod.os, "mkdir", side_effect=_fail_mkdir_enospc),
                ):
                    rc_en = self.mod._migrate_legacy_auth()
                self.assertEqual(rc_en, 1)
                self.assertTrue(en_db.is_file(), "store must remain in place after pre-move ENOSPC")
                self.assertEqual((en_host / ".data_home_verified_clean").read_text(encoding="utf-8"), en_marker)
                with (
                    mock.patch.object(self.mod, "DATA_HOME", en_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", en_host),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", en_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", en_host / ".data_home_verified_clean"),
                ):
                    self.assertFalse(self.mod._has_pending_migration_claims())
                    self.mod._ensure_no_data_home_credentials()
                # Once fault clears, retry MUST succeed cleanly!
                with (
                    mock.patch.object(self.mod, "DATA_HOME", en_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", en_host),
                    mock.patch.object(self.mod, "AUTH_HOME", en_auth),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", en_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", en_host / ".data_home_verified_clean"),
                    mock.patch.object(self.mod, "ensure_dirs"),
                    mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                    mock.patch.object(self.mod, "free_port", return_value=45678),
                    mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_en),
                    mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                    mock.patch.object(self.mod, "_stop_process_group"),
                    mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_en),
                ):
                    self.assertEqual(self.mod._migrate_legacy_auth(), 0)

            # 3b-quiesce) Admission quiescence + busy_after_import rotation + large WAL byte erasure:
            #             a separate process holding even an IDLE open pre-claim WAL connection MUST be rejected
            #             at admission (BEFORE export / AUTH_HOME import!) so a subsequent credential rotation and
            #             retry succeeds cleanly, wipes all 12KB historical bytes, and leaves freelist_count == 0!
            q_data = t / "data_quiesce"
            q_host = t / "host_quiesce"
            q_auth = t / "auth_quiesce"
            q_oc = q_data / "opencode"
            q_oc.mkdir(parents=True)
            q_host.mkdir()
            q_auth.mkdir()
            q_db = q_oc / "opencode.db"
            hist_marker = b"HIST_WAL_SECRET_PLACEHOLDER_"
            big_val = (hist_marker * 450)[:12000].decode("ascii")
            c_q = sqlite3.connect(str(q_db))
            c_q.execute("PRAGMA journal_mode = WAL;")
            c_q.execute("CREATE TABLE credential(id TEXT PRIMARY KEY, integration_id TEXT, value TEXT)")
            c_q.execute("INSERT INTO credential VALUES ('c_big', 'openai', ?)", (big_val,))
            c_q.commit()
            c_q.close()
            holder_py = (
                "import sqlite3, sys\n"
                "c = sqlite3.connect(sys.argv[1], isolation_level=None)\n"
                "print(c.execute('SELECT COUNT(*) FROM credential').fetchone()[0], flush=True)\n"
                "line = sys.stdin.readline().strip()\n"
                "if line:\n"
                "  c.execute('UPDATE credential SET value = ? WHERE id = ?', (line, 'c_big'))\n"
                "c.close()\n"
            )
            holder = real_subproc_popen(
                [sys.executable, "-B", "-c", holder_py, str(q_db)],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                text=True,
            )
            assert holder.stdout is not None and holder.stdin is not None
            self.assertEqual(holder.stdout.readline().strip(), "1")
            q_payload_v1 = [{"id": "c_big", "integrationID": "openai", "active": True, "value": {"type": "oauth", "ver": 1}}]
            q_payload_v2 = [{"id": "c_big", "integrationID": "openai", "active": True, "value": {"type": "oauth", "ver": 2}}]
            shared_auth_store: dict[str, dict] = {}
            rq_calls: list[tuple[list[str], dict[str, str]]] = []
            pq_calls: list[tuple[list[str], dict[str, str]]] = []
            active_q_payload = [q_payload_v1]

            def _fp_q(cmd: list[str], **kw):
                if isinstance(cmd, list) and len(cmd) >= 4 and cmd[0] == self.mod.SANDBOX_EXEC_BIN and cmd[3] == sys.executable:
                    return real_subproc_popen(
                        cmd[3:],
                        cwd=kw.get("cwd"),
                        env=dict(kw.get("env") or {}),
                        stdin=kw.get("stdin"),
                        stdout=kw.get("stdout"),
                        stderr=kw.get("stderr"),
                        start_new_session=kw.get("start_new_session", False),
                    )
                if not (isinstance(cmd, list) and len(cmd) >= 4 and cmd[0] == self.mod.SANDBOX_EXEC_BIN and "serve" in cmd):
                    return real_subproc_popen(cmd, **kw)
                pq_calls.append((list(cmd), dict(kw.get("env") or {})))
                return _FakeMigProc()

            def _fr_q(cmd: list[str], **kw):
                rq_calls.append((list(cmd), dict(kw.get("env") or {})))
                if cmd[0] == self.mod.SANDBOX_EXEC_BIN and cmd[3] == sys.executable:
                    return real_subproc_run(
                        cmd[3:],
                        cwd=kw.get("cwd"),
                        env=dict(kw.get("env") or {}),
                        stdin=subprocess.DEVNULL,
                        capture_output=True,
                        text=True,
                        timeout=kw.get("timeout"),
                    )
                if cmd[0] == self.mod.SANDBOX_EXEC_BIN and "export" in cmd:
                    return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(active_q_payload[0]), stderr="")
                if cmd[0] == self.mod.OPENCODE_BIN and "import" in cmd:
                    for item in json.loads(kw.get("input") or "[]"):
                        shared_auth_store.setdefault(item["id"], item)
                    return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")
                if cmd[0] == self.mod.OPENCODE_BIN and "export" in cmd and "--standalone" in cmd:
                    return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(list(shared_auth_store.values())), stderr="")
                raise AssertionError(f"unexpected subprocess call: {cmd}")

            try:
                with (
                    mock.patch.object(self.mod, "DATA_HOME", q_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", q_host),
                    mock.patch.object(self.mod, "AUTH_HOME", q_auth),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", q_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", q_host / ".data_home_verified_clean"),
                    mock.patch.object(self.mod, "ensure_dirs"),
                    mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                    mock.patch.object(self.mod, "free_port", return_value=45678),
                    mock.patch.object(self.mod.subprocess, "Popen", side_effect=_fp_q),
                    mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                    mock.patch.object(self.mod, "_stop_process_group"),
                    mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=_fr_q),
                ):
                    rc_idle = self.mod._migrate_legacy_auth()
                self.assertEqual(rc_idle, 1, "idle open pre-claim WAL connection must fail closed at admission")
                # CRITICAL: Must have rejected at admission BEFORE starting export server or importing into AUTH_HOME!
                self.assertEqual(len(pq_calls), 0, "must not start export server for non-quiescent store")
                self.assertEqual(shared_auth_store, {}, "must not import stale credential into AUTH_HOME on busy admission")
                self.assertFalse((q_host / ".legacy_scrub_pending").exists())
                # Holder now rotates credential value and exits cleanly
                holder.stdin.write(big_val + "_v2\n")
                holder.stdin.flush()
            finally:
                holder.stdin.close()
                holder.stdout.close()
                holder.wait(timeout=5)
            self.assertEqual(holder.returncode, 0)
            c_q_chk = sqlite3.connect(str(q_db))
            self.assertEqual(c_q_chk.execute("SELECT COUNT(*) FROM credential").fetchone()[0], 1)
            c_q_chk.close()
            # Now quiescent with rotated v2 credential: retry MUST succeed cleanly with v2 in AUTH_HOME!
            active_q_payload[0] = q_payload_v2
            with (
                mock.patch.object(self.mod, "DATA_HOME", q_data),
                mock.patch.object(self.mod, "HOST_STATE_DIR", q_host),
                mock.patch.object(self.mod, "AUTH_HOME", q_auth),
                mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", q_host / ".legacy_scrub_pending"),
                mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", q_host / ".data_home_verified_clean"),
                mock.patch.object(self.mod, "ensure_dirs"),
                mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                mock.patch.object(self.mod, "free_port", return_value=45678),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=_fp_q),
                mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                mock.patch.object(self.mod, "_stop_process_group"),
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=_fr_q),
            ):
                self.assertEqual(self.mod._migrate_legacy_auth(), 0)
            self.assertEqual(shared_auth_store["c_big"]["value"], {"type": "oauth", "ver": 2})
            self.assertNotIn(hist_marker, q_db.read_bytes(), "VACUUM must wipe all historical 12KB secret bytes from WAL DB")
            c_q_post = sqlite3.connect(str(q_db))
            self.assertEqual(c_q_post.execute("SELECT COUNT(*) FROM credential").fetchone()[0], 0)
            self.assertEqual(c_q_post.execute("PRAGMA freelist_count;").fetchone()[0], 0)
            c_q_post.close()

            # 3b-zero-row-residual) Unconditional VACUUM on a 0-row WAL DB with pre-deleted residual bytes (deleted == 0,
            #                       freelist_count == 0) MUST still wipe the historical residual bytes from disk!
            z_data = t / "data_zero_res"
            z_host = t / "host_zero_res"
            z_auth = t / "auth_zero_res"
            z_oc = z_data / "opencode"
            z_oc.mkdir(parents=True)
            z_host.mkdir()
            z_auth.mkdir()
            z_db = z_oc / "opencode.db"
            z_marker = b"PRE_DELETED_WAL_RESIDUAL_TEXT_MARKER"
            c_z = sqlite3.connect(str(z_db))
            c_z.execute("PRAGMA journal_mode = WAL;")
            c_z.execute("PRAGMA secure_delete = OFF;")
            c_z.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
            c_z.execute("INSERT INTO credential VALUES ('c1', 'openai', ?)", (z_marker.decode("ascii"),))
            c_z.commit()
            c_z.execute("DELETE FROM credential")
            c_z.commit()
            self.assertEqual(c_z.execute("PRAGMA freelist_count;").fetchone()[0], 0)
            c_z.close()
            self.assertIn(z_marker, z_db.read_bytes(), "fixture must carry residual pre-deleted bytes on 0-row WAL DB")
            _rz, _pz, _profz, fp_z, fr_z = _make_harness(export_payload=[])
            with (
                mock.patch.object(self.mod, "DATA_HOME", z_data),
                mock.patch.object(self.mod, "HOST_STATE_DIR", z_host),
                mock.patch.object(self.mod, "AUTH_HOME", z_auth),
                mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", z_host / ".legacy_scrub_pending"),
                mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", z_host / ".data_home_verified_clean"),
                mock.patch.object(self.mod, "ensure_dirs"),
                mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                mock.patch.object(self.mod, "free_port", return_value=45678),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_z),
                mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                mock.patch.object(self.mod, "_stop_process_group"),
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_z),
            ):
                self.assertEqual(self.mod._migrate_legacy_auth(), 0)
            self.assertNotIn(z_marker, z_db.read_bytes(), "unconditional VACUUM must wipe 0-row WAL residual bytes")

            # 3b-busy-zero-row) Finding #1: A busy 0-row WAL store that ALREADY has a valid generation-bound clean marker
            #                   MUST fail closed at Phase 1 admission BEFORE touching `.data_home_verified_clean` or
            #                   `.legacy_scrub_pending`, restore the store with the exact same `(st_dev, st_ino)`, and
            #                   leave the launch gate passing once the idle reader exits!
            bz_data = t / "data_busy_zero"
            bz_host = t / "host_busy_zero"
            bz_auth = t / "auth_busy_zero"
            bz_oc = bz_data / "opencode"
            bz_oc.mkdir(parents=True)
            bz_host.mkdir()
            bz_auth.mkdir()
            bz_db = bz_oc / "opencode.db"
            c_bz = sqlite3.connect(str(bz_db))
            c_bz.execute("PRAGMA journal_mode = WAL;")
            c_bz.execute("CREATE TABLE credential(id TEXT PRIMARY KEY, integration_id TEXT, value TEXT)")
            c_bz.commit()
            c_bz.close()
            bz_oc_st0, bz_db_st0 = os.lstat(bz_oc), os.lstat(bz_db)
            bz_marker = f"scrubbed:{bz_oc_st0.st_dev}:{bz_oc_st0.st_ino}:{bz_db_st0.st_dev}:{bz_db_st0.st_ino}\n"
            (bz_host / ".data_home_verified_clean").write_text(bz_marker, encoding="utf-8")
            with (
                mock.patch.object(self.mod, "DATA_HOME", bz_data),
                mock.patch.object(self.mod, "HOST_STATE_DIR", bz_host),
                mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", bz_host / ".legacy_scrub_pending"),
                mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", bz_host / ".data_home_verified_clean"),
            ):
                self.mod._ensure_no_data_home_credentials()
            bz_holder = real_subproc_popen(
                [
                    sys.executable,
                    "-B",
                    "-c",
                    "import sqlite3, sys; c = sqlite3.connect(sys.argv[1], isolation_level=None); "
                    "print(c.execute('SELECT COUNT(*) FROM credential').fetchone()[0], flush=True); "
                    "sys.stdin.readline(); c.close()",
                    str(bz_db),
                ],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                text=True,
            )
            assert bz_holder.stdout is not None and bz_holder.stdin is not None
            self.assertEqual(bz_holder.stdout.readline().strip(), "0")
            _rbz, _pbz, _profbz, fp_bz, fr_bz = _make_harness(export_payload=[])
            try:
                with (
                    mock.patch.object(self.mod, "DATA_HOME", bz_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", bz_host),
                    mock.patch.object(self.mod, "AUTH_HOME", bz_auth),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", bz_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", bz_host / ".data_home_verified_clean"),
                    mock.patch.object(self.mod, "ensure_dirs"),
                    mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                    mock.patch.object(self.mod, "free_port", return_value=45678),
                    mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_bz),
                    mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                    mock.patch.object(self.mod, "_stop_process_group"),
                    mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_bz),
                ):
                    rc_bz = self.mod._migrate_legacy_auth()
                self.assertEqual(rc_bz, 1, "busy 0-row WAL store must fail closed at Phase 1 admission")
                self.assertEqual(
                    (bz_host / ".data_home_verified_clean").read_text(encoding="utf-8"),
                    bz_marker,
                    "busy 0-row WAL store MUST preserve its verified-clean generation marker!",
                )
                self.assertFalse(
                    (bz_host / ".legacy_scrub_pending").exists(),
                    "busy 0-row WAL store MUST NOT write .legacy_scrub_pending before admission succeeds!",
                )
                self.assertEqual((os.lstat(bz_oc).st_dev, os.lstat(bz_oc).st_ino), (bz_oc_st0.st_dev, bz_oc_st0.st_ino))
                self.assertEqual((os.lstat(bz_db).st_dev, os.lstat(bz_db).st_ino), (bz_db_st0.st_dev, bz_db_st0.st_ino))
            finally:
                bz_holder.stdin.write("\n")
                bz_holder.stdin.flush()
                bz_holder.stdin.close()
                bz_holder.stdout.close()
                bz_holder.wait(timeout=5)
            self.assertEqual(bz_holder.returncode, 0)
            with (
                mock.patch.object(self.mod, "DATA_HOME", bz_data),
                mock.patch.object(self.mod, "HOST_STATE_DIR", bz_host),
                mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", bz_host / ".legacy_scrub_pending"),
                mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", bz_host / ".data_home_verified_clean"),
            ):
                self.mod._ensure_no_data_home_credentials()

            # 3b-idle-rollback) Finding #2: An idle pre-claim DELETE (rollback-journal) connection that attempts to
            #                   start a read OR write during Step 2 (export/AUTH_HOME import) MUST be blocked with
            #                   `database is locked` because the unified two-phase scrub child continuously holds
            #                   `BEGIN EXCLUSIVE` from Phase 1 admission through Phase 2 scrub!
            rb_data = t / "data_idle_rb"
            rb_host = t / "host_idle_rb"
            rb_auth = t / "auth_idle_rb"
            rb_oc = rb_data / "opencode"
            rb_oc.mkdir(parents=True)
            rb_host.mkdir()
            rb_auth.mkdir()
            rb_db = rb_oc / "opencode.db"
            c_rb = sqlite3.connect(str(rb_db))
            c_rb.execute("PRAGMA journal_mode = DELETE;")
            c_rb.execute("CREATE TABLE credential(id TEXT PRIMARY KEY, integration_id TEXT, value TEXT)")
            c_rb.execute("INSERT INTO credential VALUES ('c_rb', 'openai', '{\"type\":\"oauth\",\"ver\":1}')")
            c_rb.commit()
            c_rb.close()
            rb_idle_py = (
                "import sqlite3, sys\n"
                "c = sqlite3.connect(sys.argv[1], timeout=0.2, isolation_level=None)\n"
                "print(c.execute('SELECT COUNT(*) FROM credential').fetchone()[0], flush=True)\n"
                "sys.stdin.readline()\n"
                "try:\n"
                "  c.execute('BEGIN DEFERRED;')\n"
                "  print('READ_OK:' + str(c.execute('SELECT COUNT(*) FROM credential').fetchone()[0]), flush=True)\n"
                "  c.execute('ROLLBACK;')\n"
                "except Exception as e:\n"
                "  print('READ_BLOCKED:' + str(e), flush=True)\n"
                "try:\n"
                "  c.execute(\"UPDATE credential SET value = 'v2' WHERE id = 'c_rb'\")\n"
                "  print('WRITE_OK', flush=True)\n"
                "except Exception as e:\n"
                "  print('WRITE_BLOCKED:' + str(e), flush=True)\n"
                "c.close()\n"
            )
            rb_idle = real_subproc_popen(
                [sys.executable, "-B", "-c", rb_idle_py, str(rb_db)],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                text=True,
            )
            assert rb_idle.stdout is not None and rb_idle.stdin is not None
            self.assertEqual(rb_idle.stdout.readline().strip(), "1")
            rb_step2_results: list[str] = []

            def _probe_idle_rollback_during_step2(_cmd, _env):
                rb_idle.stdin.write("probe\n")
                rb_idle.stdin.flush()
                rb_step2_results.append(rb_idle.stdout.readline().strip())
                rb_step2_results.append(rb_idle.stdout.readline().strip())

            rb_payload = [{"id": "c_rb", "integrationID": "openai", "active": True, "value": {"type": "oauth", "ver": 1}}]
            _rrb, _prb, _profrb, fp_rb, fr_rb = _make_harness(
                on_export=_probe_idle_rollback_during_step2,
                export_payload=rb_payload,
            )
            try:
                with (
                    mock.patch.object(self.mod, "DATA_HOME", rb_data),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", rb_host),
                    mock.patch.object(self.mod, "AUTH_HOME", rb_auth),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", rb_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", rb_host / ".data_home_verified_clean"),
                    mock.patch.object(self.mod, "ensure_dirs"),
                    mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                    mock.patch.object(self.mod, "free_port", return_value=45678),
                    mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_rb),
                    mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                    mock.patch.object(self.mod, "_stop_process_group"),
                    mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_rb),
                ):
                    rc_rb = self.mod._migrate_legacy_auth()
            finally:
                rb_idle.stdin.close()
                rb_idle.stdout.close()
                rb_idle.wait(timeout=5)
            self.assertEqual(rb_idle.returncode, 0)
            self.assertEqual(rc_rb, 0, "migration must finish cleanly while blocking idle rollback reader across Step 2")
            self.assertEqual(len(rb_step2_results), 2)
            self.assertTrue(
                rb_step2_results[0].startswith("READ_BLOCKED:") and "locked" in rb_step2_results[0].lower(),
                f"idle rollback reader MUST be blocked during Step 2 (got {rb_step2_results[0]!r})",
            )
            self.assertTrue(
                rb_step2_results[1].startswith("WRITE_BLOCKED:") and "locked" in rb_step2_results[1].lower(),
                f"idle rollback writer MUST be blocked during Step 2 (got {rb_step2_results[1]!r})",
            )
            c_rb_post = sqlite3.connect(str(rb_db))
            self.assertEqual(c_rb_post.execute("SELECT COUNT(*) FROM credential").fetchone()[0], 0)
            self.assertEqual(c_rb_post.execute("PRAGMA freelist_count;").fetchone()[0], 0)
            c_rb_post.close()

            # 3b-shared-lock-lifetime) Finding #3: Both `sandboxed_server()` AND `run_in_seatbelt()` MUST hold
            #                          `LOCK_SH` on `HOST_STATE_DIR/.migrate.lock` continuously from before
            #                          `_ensure_no_data_home_credentials()` through child execution and process-group
            #                          teardown, blocking concurrent `_migrate_legacy_auth()` until exit!
            sl_root = t / "shared_lock_sb"
            sl_host = sl_root / "host-state"
            sl_data = sl_root / "data"
            sl_runtime = sl_root / "runtime"
            sl_host.mkdir(parents=True)
            sl_data.mkdir(parents=True)
            sl_runtime.mkdir(parents=True)
            (sl_host / ".data_home_verified_clean").write_text("fresh\n", encoding="utf-8")
            with mock.patch.object(self.mod, "GLOBAL_CONFIG_CANDIDATES", ()):
                sl_cfg = self.mod.build_sandbox_config(allow_copy_or_warm=False)
            sl_cfg_file = sl_root / "config" / "opencode" / "opencode.jsonc"
            sl_cfg_file.parent.mkdir(parents=True, exist_ok=True)
            sl_cfg_file.write_text(json.dumps(sl_cfg), encoding="utf-8")

            def _try_ex_lock_subprocess(lock_file: Path) -> int:
                p_chk = real_subproc_popen(
                    [
                        sys.executable,
                        "-B",
                        "-c",
                        "import fcntl, os, sys\n"
                        "fd = os.open(sys.argv[1], os.O_CREAT | os.O_RDWR, 0o600)\n"
                        "try:\n"
                        "  fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)\n"
                        "except BlockingIOError:\n"
                        "  sys.exit(42)\n"
                        "finally:\n"
                        "  os.close(fd)\n",
                        str(lock_file),
                    ],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                return p_chk.wait(timeout=10)

            sl_lock_file = sl_host / ".migrate.lock"
            sl_attr_patches = [
                mock.patch.object(self.mod, attr, sl_root / val.relative_to(self.mod.SANDBOX_ROOT))
                for attr, val in vars(self.mod).items()
                if isinstance(val, Path) and val.is_relative_to(self.mod.SANDBOX_ROOT)
            ]
            stop_saw_locked = [False]

            def _check_locked_during_stop(_proc):
                stop_saw_locked[0] = (_try_ex_lock_subprocess(sl_lock_file) == 42)

            with contextlib.ExitStack() as sl_stack:
                for p in sl_attr_patches:
                    sl_stack.enter_context(p)
                sl_stack.enter_context(mock.patch.object(self.mod, "RECOVERY_INDEX_DB", t / "absent_sl.sqlite"))
                sl_stack.enter_context(mock.patch.object(self.mod, "free_port", return_value=45679))
                sl_stack.enter_context(mock.patch.object(self.mod.subprocess, "Popen", return_value=_FakeMigProc()))
                sl_stack.enter_context(mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()))
                sl_stack.enter_context(mock.patch.object(self.mod, "_stop_process_group", side_effect=_check_locked_during_stop))
                with self.mod.sandboxed_server() as (_url, _cenv, _cprof):
                    self.assertTrue(sl_lock_file.is_file(), "sandboxed_server() must create/hold .migrate.lock")
                    self.assertEqual(
                        _try_ex_lock_subprocess(sl_lock_file),
                        42,
                        "LOCK_SH must be held continuously across sandboxed_server() yield!",
                    )
                    # Concurrent _migrate_legacy_auth() MUST fail closed while serve is running!
                    self.assertEqual(self.mod._migrate_legacy_auth(), 1)
                self.assertTrue(
                    stop_saw_locked[0],
                    "LOCK_SH must stay held until AFTER _stop_process_group(proc) completes!",
                )
                self.assertEqual(
                    _try_ex_lock_subprocess(sl_lock_file),
                    0,
                    "LOCK_SH must be released immediately after sandboxed_server() exits!",
                )

                # Also verify run_in_seatbelt() holds LOCK_SH across child execution and passes child_lock_fd
                run_saw_locked = [False]
                run_saw_pass_fds = [False]

                class _FakeRunProc:
                    pid = 424243
                    returncode = 0

                    def poll(self):
                        return self.returncode

                    def communicate(self, input=None, timeout=None):
                        run_saw_locked[0] = (_try_ex_lock_subprocess(sl_lock_file) == 42)
                        return ("", "")

                def _fake_seatbelt_popen(_cmd, **kw):
                    run_saw_pass_fds[0] = bool(kw.get("pass_fds"))
                    return _FakeRunProc()

                sl_stack.enter_context(mock.patch.object(self.mod.subprocess, "Popen", side_effect=_fake_seatbelt_popen))
                res_sl = self.mod.run_in_seatbelt(["/usr/bin/true"])
                self.assertEqual(res_sl.returncode, 0)
                self.assertTrue(run_saw_locked[0], "run_in_seatbelt() must hold LOCK_SH across child execution")
                self.assertTrue(run_saw_pass_fds[0], "run_in_seatbelt() must pass child_lock_fd via pass_fds")
                self.assertEqual(_try_ex_lock_subprocess(sl_lock_file), 0)

                # Reverse direction: while another process holds LOCK_EX, BOTH sandboxed_server() and run_in_seatbelt() fail closed!
                ex_holder = real_subproc_popen(
                    [
                        sys.executable,
                        "-B",
                        "-c",
                        "import fcntl, os, sys; fd=os.open(sys.argv[1], os.O_CREAT|os.O_RDWR, 0o600); "
                        "fcntl.flock(fd, fcntl.LOCK_EX|fcntl.LOCK_NB); print('LOCKED', flush=True); "
                        "sys.stdin.readline(); os.close(fd)",
                        str(sl_lock_file),
                    ],
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    text=True,
                )
                assert ex_holder.stdout is not None and ex_holder.stdin is not None
                try:
                    self.assertEqual(ex_holder.stdout.readline().strip(), "LOCKED")
                    with self.assertRaisesRegex(RuntimeError, r"\.migrate\.lock"):
                        with self.mod.sandboxed_server():
                            pass
                    with self.assertRaisesRegex(RuntimeError, r"\.migrate\.lock"):
                        self.mod.run_in_seatbelt(["/usr/bin/true"])
                finally:
                    ex_holder.stdin.write("\n")
                    ex_holder.stdin.flush()
                    ex_holder.stdin.close()
                    ex_holder.stdout.close()
                    ex_holder.wait(timeout=5)

            # 3b-cancel-lock-lifetime) Entry #31 Finding #2:
            #   (a) Process-group SIGTERM on the launcher MUST tear down detached `start_new_session=True`
            #       store-using child BEFORE releasing `LOCK_SH` (leaving no active child after `LOCK_EX` succeeds!).
            #   (b) Even uncatchable SIGKILL on the launcher MUST keep `LOCK_SH` held via the child-inherited
            #       read-only `child_lock_fd` until the detached child exits, blocking concurrent migration!
            import signal as _signal

            cancel_wrapper_py = (
                "import contextlib, importlib.util, json, os, socket, subprocess, sys, time\n"
                "from pathlib import Path\n"
                "from unittest import mock\n"
                "sb_script = Path(sys.argv[1])\n"
                "sb_root = Path(sys.argv[2])\n"
                "pid_file = Path(sys.argv[3])\n"
                "spec = importlib.util.spec_from_loader('opencode_sandbox_cancel', loader=None)\n"
                "mod = importlib.util.module_from_spec(spec)\n"
                "mod.__file__ = str(sb_script)\n"
                "exec(compile(sb_script.read_text(encoding='utf-8'), mod.__file__, 'exec'), mod.__dict__)\n"
                "real_popen = subprocess.Popen\n"
                "standin_py = (\n"
                "    'import os, pathlib, sys, time\\n'\n"
                "    'pathlib.Path(sys.argv[1]).write_text(str(os.getpid()), encoding=\"utf-8\")\\n'\n"
                "    'time.sleep(60)\\n'\n"
                ")\n"
                "class _FakeConn:\n"
                "    def __enter__(self): return self\n"
                "    def __exit__(self, *_a): return False\n"
                "def _fake_serve_popen(cmd, **kw):\n"
                "    return real_popen(\n"
                "        [sys.executable, '-B', '-c', standin_py, str(pid_file)],\n"
                "        stdin=subprocess.DEVNULL,\n"
                "        stdout=subprocess.DEVNULL,\n"
                "        stderr=kw.get('stderr'),\n"
                "        pass_fds=kw.get('pass_fds', ()),\n"
                "        start_new_session=kw.get('start_new_session', False),\n"
                "    )\n"
                "patches = [\n"
                "    mock.patch.object(mod, attr, sb_root / val.relative_to(mod.SANDBOX_ROOT))\n"
                "    for attr, val in vars(mod).items()\n"
                "    if isinstance(val, Path) and val.is_relative_to(mod.SANDBOX_ROOT)\n"
                "]\n"
                "with contextlib.ExitStack() as st:\n"
                "    for p in patches: st.enter_context(p)\n"
                "    st.enter_context(mock.patch.object(mod, 'RECOVERY_INDEX_DB', sb_root / 'absent.sqlite'))\n"
                "    st.enter_context(mock.patch.object(mod, 'free_port', return_value=45679))\n"
                "    st.enter_context(mock.patch.object(mod.subprocess, 'Popen', side_effect=_fake_serve_popen))\n"
                "    st.enter_context(mock.patch.object(mod.socket, 'create_connection', return_value=_FakeConn()))\n"
                "    with mod.sandboxed_server():\n"
                "        deadline = time.monotonic() + 5.0\n"
                "        while not pid_file.is_file() or not pid_file.read_text().strip():\n"
                "            assert time.monotonic() < deadline\n"
                "            time.sleep(0.02)\n"
                "        print('READY:' + pid_file.read_text().strip(), flush=True)\n"
                "        time.sleep(60)\n"
            )
            for cancel_mode, sig_to_send in (("sigterm_pg", _signal.SIGTERM), ("sigkill_launcher", _signal.SIGKILL)):
                cn_root = t / f"cancel_sb_{cancel_mode}"
                cn_host = cn_root / "host-state"
                cn_data = cn_root / "data"
                cn_runtime = cn_root / "runtime"
                cn_host.mkdir(parents=True)
                cn_data.mkdir(parents=True)
                cn_runtime.mkdir(parents=True)
                (cn_host / ".data_home_verified_clean").write_text("fresh\n", encoding="utf-8")
                cn_cfg_file = cn_root / "config" / "opencode" / "opencode.jsonc"
                cn_cfg_file.parent.mkdir(parents=True, exist_ok=True)
                cn_cfg_file.write_text(json.dumps(sl_cfg), encoding="utf-8")
                cn_lock = cn_host / ".migrate.lock"
                cn_pid_file = t / f"standin_pid_{cancel_mode}.txt"

                wrapper = real_subproc_popen(
                    [sys.executable, "-B", "-c", cancel_wrapper_py, str(SANDBOX_SCRIPT), str(cn_root), str(cn_pid_file)],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    start_new_session=True,
                )
                assert wrapper.stdout is not None and wrapper.stderr is not None
                child_pid: int | None = None
                try:
                    ready_line = wrapper.stdout.readline().strip()
                    if not ready_line.startswith("READY:"):
                        self.fail(f"{cancel_mode} wrapper failed to start: {ready_line!r} stderr={wrapper.stderr.read()!r}")
                    child_pid = int(ready_line.split(":", 1)[1])
                    self.assertEqual(_try_ex_lock_subprocess(cn_lock), 42, f"{cancel_mode}: LOCK_SH must be held while running")
                    if sig_to_send == _signal.SIGTERM:
                        os.killpg(wrapper.pid, _signal.SIGTERM)
                        w_rc = wrapper.wait(timeout=10)
                        self.assertEqual(w_rc, -_signal.SIGTERM, f"SIGTERM wrapper must exit with -SIGTERM (got {w_rc})")
                        # Detached child MUST already be dead before LOCK_SH was released!
                        with self.assertRaises(ProcessLookupError):
                            os.kill(child_pid, 0)
                        child_pid = None
                        self.assertEqual(_try_ex_lock_subprocess(cn_lock), 0, "LOCK_EX must succeed once SIGTERM teardown finished")
                    else:
                        os.kill(wrapper.pid, _signal.SIGKILL)
                        w_rc = wrapper.wait(timeout=10)
                        self.assertEqual(w_rc, -_signal.SIGKILL)
                        # Detached stand-in is STILL alive -> its inherited child_lock_fd MUST keep LOCK_SH held!
                        os.kill(child_pid, 0)
                        self.assertEqual(
                            _try_ex_lock_subprocess(cn_lock),
                            42,
                            "even after launcher SIGKILL, child-inherited LOCK_SH fd MUST block LOCK_EX while child lives!",
                        )
                        with (
                            mock.patch.object(self.mod, "DATA_HOME", cn_data),
                            mock.patch.object(self.mod, "HOST_STATE_DIR", cn_host),
                            mock.patch.object(self.mod, "AUTH_HOME", cn_root / "auth"),
                            mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", cn_host / ".legacy_scrub_pending"),
                            mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", cn_host / ".data_home_verified_clean"),
                            mock.patch.object(self.mod, "ensure_dirs"),
                        ):
                            self.assertEqual(
                                self.mod._migrate_legacy_auth(),
                                1,
                                "migration MUST fail closed after launcher SIGKILL while detached store-user still runs!",
                            )
                        os.kill(child_pid, _signal.SIGKILL)
                        # Wait briefly for kernel to reap child and release its inherited fd
                        import time as _time

                        dl = _time.monotonic() + 5.0
                        while _time.monotonic() < dl:
                            if _try_ex_lock_subprocess(cn_lock) == 0:
                                break
                            _time.sleep(0.05)
                        child_pid = None
                        self.assertEqual(_try_ex_lock_subprocess(cn_lock), 0, "LOCK_EX must succeed once detached child exits")
                finally:
                    if child_pid is not None:
                        try:
                            os.kill(child_pid, _signal.SIGKILL)
                        except OSError:
                            pass
                    if wrapper.poll() is None:
                        try:
                            os.killpg(wrapper.pid, _signal.SIGKILL)
                        except OSError:
                            pass
                        wrapper.wait(timeout=5)
                    wrapper.stdout.close()
                    wrapper.stderr.close()

            # 3b-cancel-spawn-teardown) SIGTERM/SIGINT arriving mid-Popen-spawn, at teardown entry (before
            #                           `_defer_termination_signals()` executes), or mid-finally-teardown in BOTH
            #                           `sandboxed_server()` and `run_in_seatbelt()` MUST still bind/reap the child,
            #                           remove `run_dir`, release `LOCK_SH`, and preserve `-SIGTERM`/`-SIGINT` exit!
            race_cancel_py = (
                "import ast, contextlib, importlib.util, inspect, json, os, signal, subprocess, sys\n"
                "from pathlib import Path\n"
                "from unittest import mock\n"
                "sb_script, sb_root, case = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]\n"
                "src_txt = sb_script.read_text(encoding='utf-8')\n"
                "spec = importlib.util.spec_from_loader('opencode_sandbox_race_cancel', loader=None)\n"
                "mod = importlib.util.module_from_spec(spec)\n"
                "mod.__file__ = str(sb_script)\n"
                "exec(compile(src_txt, mod.__file__, 'exec'), mod.__dict__)\n"
                "real_popen = subprocess.Popen\n"
                "teardown_entry_line = None\n"
                "if case == 'serve_teardown_entry':\n"
                "    srv_ast = next(n for n in ast.parse(src_txt).body if getattr(n, 'name', None) == 'sandboxed_server')\n"
                "    # First line of the inner `finally:` block right after `yield`\n"
                "    for n in ast.walk(srv_ast):\n"
                "        if isinstance(n, ast.Try) and n.finalbody and any(isinstance(c, ast.Yield) for c in ast.walk(n)):\n"
                "            if not any(isinstance(c, ast.Try) and c is not n and any(isinstance(y, ast.Yield) for y in ast.walk(c)) for c in ast.walk(n)):\n"
                "                teardown_entry_line = n.finalbody[0].lineno\n"
                "                break\n"
                "    assert teardown_entry_line is not None\n"
                "class _StandInPopen(real_popen):\n"
                "    def __init__(self, _args, **kw):\n"
                "        if case == 'direct_int_spawn':\n"
                "            # Child ignores SIGINT so ONLY launcher-side spawn deferral + teardown can stop it!\n"
                "            cmd = [sys.executable, '-B', '-c', 'import signal, time; signal.signal(signal.SIGINT, signal.SIG_IGN); time.sleep(15)']\n"
                "        else:\n"
                "            cmd = ['/bin/sleep', '15']\n"
                "        super().__init__(cmd, **kw)\n"
                "        print(f'PID:{self.pid}', flush=True)\n"
                "def _trace(frame, event, _arg):\n"
                "    if case.endswith('_spawn') and event == 'return' and frame.f_code is real_popen.__init__.__code__:\n"
                "        p = frame.f_locals['self']\n"
                "        if p._child_created and p.pid:\n"
                "            print(f'PID:{p.pid}', flush=True)\n"
                "            sys.settrace(None)\n"
                "            os.kill(os.getpid(), signal.SIGINT if case == 'direct_int_spawn' else signal.SIGTERM)\n"
                "    elif case == 'serve_teardown_entry' and event == 'line' and frame.f_code is inspect.unwrap(mod.sandboxed_server).__code__ and frame.f_lineno == teardown_entry_line:\n"
                "        sys.settrace(None)\n"
                "        os.killpg(os.getpgrp(), signal.SIGTERM)\n"
                "    elif case == 'serve_teardown_cleanup_call' and event == 'call' and frame.f_code.co_name == '_cleanup_server':\n"
                "        sys.settrace(None)\n"
                "        os.killpg(os.getpgrp(), signal.SIGTERM)\n"
                "    elif case == 'serve_teardown' and event == 'call' and frame.f_code is mod._stop_process_group.__code__:\n"
                "        sys.settrace(None)\n"
                "        os.killpg(os.getpgrp(), signal.SIGTERM)\n"
                "    elif case == 'direct_active' and event == 'call' and frame.f_code is real_popen.communicate.__code__:\n"
                "        sys.settrace(None)\n"
                "        os.kill(os.getpid(), signal.SIGTERM)\n"
                "    return _trace\n"
                "patches = [\n"
                "    mock.patch.object(mod, a, sb_root / v.relative_to(mod.SANDBOX_ROOT))\n"
                "    for a, v in vars(mod).items()\n"
                "    if isinstance(v, Path) and v.is_relative_to(mod.SANDBOX_ROOT)\n"
                "]\n"
                "with contextlib.ExitStack() as st:\n"
                "    for p in patches: st.enter_context(p)\n"
                "    st.enter_context(mock.patch.object(mod, 'RECOVERY_INDEX_DB', sb_root / 'absent.sqlite'))\n"
                "    st.enter_context(mock.patch.object(mod, 'SANDBOX_EXEC_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'OPENCODE_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'free_port', return_value=45679))\n"
                "    st.enter_context(mock.patch.object(mod.socket, 'create_connection', side_effect=lambda *_a, **_kw: contextlib.nullcontext()))\n"
                "    st.enter_context(mock.patch.object(mod.subprocess, 'Popen', _StandInPopen))\n"
                "    sys.settrace(_trace)\n"
                "    try:\n"
                "        if case.startswith('direct_'):\n"
                "            mod.run_in_seatbelt(['/usr/bin/true'], capture_output=True)\n"
                "        else:\n"
                "            with mod.sandboxed_server():\n"
                "                pass\n"
                "    finally:\n"
                "        sys.settrace(None)\n"
            )
            for race_case, exp_sig in (
                ("serve_spawn", _signal.SIGTERM),
                ("serve_teardown_entry", _signal.SIGTERM),
                ("serve_teardown_cleanup_call", _signal.SIGTERM),
                ("serve_teardown", _signal.SIGTERM),
                ("direct_active", _signal.SIGTERM),
                ("direct_spawn", _signal.SIGTERM),
                ("direct_int_spawn", _signal.SIGINT),
            ):
                rc_root = t / f"race_cancel_{race_case}"
                rc_host = rc_root / "host-state"
                rc_data = rc_root / "data"
                rc_runtime = rc_root / "runtime"
                rc_host.mkdir(parents=True)
                rc_data.mkdir(parents=True)
                rc_runtime.mkdir(parents=True)
                (rc_host / ".data_home_verified_clean").write_text("fresh\n", encoding="utf-8")
                rc_cfg = rc_root / "config" / "opencode" / "opencode.jsonc"
                rc_cfg.parent.mkdir(parents=True, exist_ok=True)
                rc_cfg.write_text(json.dumps(sl_cfg), encoding="utf-8")
                rc_proc = real_subproc_popen(
                    [sys.executable, "-B", "-c", race_cancel_py, str(SANDBOX_SCRIPT), str(rc_root), race_case],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    start_new_session=True,
                )
                rc_child_pid: int | None = None
                try:
                    rc_out, rc_err = rc_proc.communicate(timeout=10)
                    if exp_sig == _signal.SIGINT:
                        self.assertIn("KeyboardInterrupt", rc_err, f"{race_case} expected KeyboardInterrupt: {rc_err!r}")
                    else:
                        self.assertEqual(rc_err, "", f"{race_case} unexpected stderr: {rc_err!r}")
                    self.assertEqual(rc_proc.returncode, -exp_sig, f"{race_case} expected {-exp_sig}, got {rc_proc.returncode}")
                    pid_vals = sorted({ln.split(":", 1)[1] for ln in rc_out.splitlines() if ln.startswith("PID:")})
                    self.assertEqual(len(pid_vals), 1, f"{race_case} expected single child pid, got {pid_vals!r}")
                    rc_child_pid = int(pid_vals[0])
                    with self.assertRaises(ProcessLookupError, msg=f"{race_case} left child pid={rc_child_pid} alive!"):
                        os.kill(rc_child_pid, 0)
                    rc_child_pid = None
                    self.assertEqual(_try_ex_lock_subprocess(rc_host / ".migrate.lock"), 0, f"{race_case} left LOCK_SH held!")
                    self.assertEqual(list(rc_runtime.iterdir()), [], f"{race_case} leaked runtime dir!")
                finally:
                    if rc_child_pid is not None:
                        try:
                            os.kill(rc_child_pid, _signal.SIGKILL)
                        except OSError:
                            pass
                    if rc_proc.poll() is None:
                        try:
                            os.killpg(rc_proc.pid, _signal.SIGKILL)
                        except OSError:
                            pass
                        rc_proc.wait(timeout=5)

            # 3b-direct-pty-resize) Entry #34 Finding #2: Direct `cmd_exec` child launched via `run_in_seatbelt()`
            #                       MUST preserve the foreground PTY process group so the child retains `/dev/tty`,
            #                       `isatty(0) == True`, and kernel `SIGWINCH` terminal resize events!
            import pty as _pty
            import select as _select
            import termios as _termios
            import time as _time

            pty_root = t / "direct_pty_sb"
            pty_host = pty_root / "host-state"
            pty_data = pty_root / "data"
            pty_runtime = pty_root / "runtime"
            pty_host.mkdir(parents=True)
            pty_data.mkdir(parents=True)
            pty_runtime.mkdir(parents=True)
            (pty_host / ".data_home_verified_clean").write_text("fresh\n", encoding="utf-8")
            pty_cfg = pty_root / "config" / "opencode" / "opencode.jsonc"
            pty_cfg.parent.mkdir(parents=True, exist_ok=True)
            pty_cfg.write_text(json.dumps(sl_cfg), encoding="utf-8")
            pty_worker_py = (
                "import contextlib, importlib.util, os, subprocess, sys\n"
                "from pathlib import Path\n"
                "from unittest import mock\n"
                "sb_script, sb_root = Path(sys.argv[1]), Path(sys.argv[2])\n"
                "spec = importlib.util.spec_from_loader('pty_probe', loader=None)\n"
                "mod = importlib.util.module_from_spec(spec); mod.__file__ = str(sb_script)\n"
                "exec(compile(sb_script.read_text(encoding='utf-8'), mod.__file__, 'exec'), mod.__dict__)\n"
                "real_popen = subprocess.Popen\n"
                "leaf_py = (\n"
                "    'import os, signal, sys\\n'\n"
                "    'signal.signal(signal.SIGWINCH, lambda *_: print(\"RESIZE\", flush=True))\\n'\n"
                "    'try:\\n'\n"
                "    '  fd = os.open(\"/dev/tty\", os.O_RDONLY); os.close(fd); tty_st = \"ok\"\\n'\n"
                "    'except OSError as e:\\n'\n"
                "    '  tty_st = str(e.errno)\\n'\n"
                "    'print(f\"READY isatty={os.isatty(0)} dev_tty={tty_st}\", flush=True)\\n'\n"
                "    'sys.stdin.readline()\\n'\n"
                ")\n"
                "def _stand_in(argv, **kw):\n"
                "    if 'serve' in argv:\n"
                "        return real_popen(['/bin/sleep', '20'], **kw)\n"
                "    return real_popen([sys.executable, '-B', '-c', leaf_py], **kw)\n"
                "patches = [mock.patch.object(mod, a, sb_root / v.relative_to(mod.SANDBOX_ROOT)) for a, v in vars(mod).items() if isinstance(v, Path) and v.is_relative_to(mod.SANDBOX_ROOT)]\n"
                "with contextlib.ExitStack() as st:\n"
                "    for p in patches: st.enter_context(p)\n"
                "    st.enter_context(mock.patch.object(mod, 'RECOVERY_INDEX_DB', sb_root / 'absent.sqlite'))\n"
                "    st.enter_context(mock.patch.object(mod, 'SANDBOX_EXEC_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'OPENCODE_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'free_port', return_value=45679))\n"
                "    st.enter_context(mock.patch.object(mod, 'prepare_sandbox', side_effect=lambda **_kw: None))\n"
                "    st.enter_context(mock.patch.object(mod.socket, 'create_connection', side_effect=lambda *_a, **_kw: contextlib.nullcontext()))\n"
                "    st.enter_context(mock.patch.object(mod.subprocess, 'Popen', side_effect=_stand_in))\n"
                "    ns = mod.build_parser().parse_args(['exec', 'mini'])\n"
                "    raise SystemExit(ns.func(ns))\n"
            )
            pty_pid, pty_master = _pty.fork()
            if pty_pid == 0:
                os.execv(sys.executable, [sys.executable, "-B", "-c", pty_worker_py, str(SANDBOX_SCRIPT), str(pty_root)])

            def _pty_read_until(marker: bytes, sec: float) -> bytes:
                buf = bytearray()
                dl = _time.monotonic() + sec
                while marker not in buf and _time.monotonic() < dl:
                    if not _select.select([pty_master], [], [], max(0.0, dl - _time.monotonic()))[0]:
                        break
                    try:
                        chunk = os.read(pty_master, 4096)
                    except OSError as err:
                        if err.errno != _errno.EIO:
                            raise
                        break
                    if not chunk:
                        break
                    buf.extend(chunk)
                return bytes(buf)

            pty_reaped = False
            try:
                pty_ready = _pty_read_until(b"\n", 8.0).strip()
                self.assertEqual(
                    pty_ready,
                    b"READY isatty=True dev_tty=ok",
                    f"direct cmd_exec child must retain foreground PTY and /dev/tty (got {pty_ready!r})",
                )
                _termios.tcsetwinsize(pty_master, (17, 53))
                pty_resize = _pty_read_until(b"RESIZE", 2.0)
                self.assertIn(b"RESIZE", pty_resize, "direct cmd_exec child must receive kernel SIGWINCH resize events")
                os.write(pty_master, b"\n")
                _pty_read_until(b"__EOF__", 4.0)
                wpid, wst = os.waitpid(pty_pid, 0)
                self.assertEqual(wpid, pty_pid)
                pty_reaped = True
                self.assertEqual(os.waitstatus_to_exitcode(wst), 0)
                self.assertEqual(_try_ex_lock_subprocess(pty_host / ".migrate.lock"), 0)
                self.assertEqual(list(pty_runtime.iterdir()), [])
            finally:
                if not pty_reaped:
                    try:
                        os.kill(pty_pid, _signal.SIGKILL)
                    except OSError:
                        pass
                    try:
                        os.waitpid(pty_pid, 0)
                    except OSError:
                        pass
                os.close(pty_master)

            # 3b-captured-pg-cleanup) Entry #36 Finding #1: Captured, piped-stdin, and headless (non-TTY)
            #                         `run_in_seatbelt()` launches MUST use a dedicated process group
            #                         (`start_new_session=True`) and `_stop_process_group()` so launcher `SIGTERM`
            #                         and `TimeoutExpired` stop descendants (e.g. Cargo build scripts) and free
            #                         `LOCK_SH` — even when a captured launch is invoked from an interactive PTY!
            pg_worker_py = (
                "import contextlib, importlib.util, os, resource, subprocess, sys\n"
                "from pathlib import Path\n"
                "from unittest import mock\n"
                "resource.setrlimit(resource.RLIMIT_CORE, (0, 0))\n"
                "sb_script, sb_root, mode = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]\n"
                "spec = importlib.util.spec_from_loader('pg_cleanup_probe', loader=None)\n"
                "mod = importlib.util.module_from_spec(spec); mod.__file__ = str(sb_script)\n"
                "exec(compile(sb_script.read_text(encoding='utf-8'), mod.__file__, 'exec'), mod.__dict__)\n"
                "real_popen = subprocess.Popen\n"
                "gc_py = 'import os, pathlib, sys, time\\npathlib.Path(sys.argv[1]).write_text(str(os.getpid()), encoding=\"utf-8\")\\ntime.sleep(30)\\n'\n"
                "parent_py = (\n"
                "    'import os, pathlib, subprocess, sys, time\\n'\n"
                "    'pathlib.Path(sys.argv[1]).write_text(str(os.getpid()), encoding=\"utf-8\")\\n'\n"
                "    'subprocess.Popen([sys.executable, \"-B\", \"-c\", sys.argv[2], sys.argv[3]], close_fds=False)\\n'\n"
                "    'time.sleep(30)\\n'\n"
                ")\n"
                "def _pg_stand_in(argv, **kw):\n"
                "    if 'serve' in argv:\n"
                "        p = real_popen(['/bin/sleep', '30'], **kw)\n"
                "        (sb_root / 'server.pid').write_text(str(p.pid), encoding='utf-8')\n"
                "        return p\n"
                "    return real_popen(argv[3:], **kw)\n"
                "patches = [mock.patch.object(mod, a, sb_root / v.relative_to(mod.SANDBOX_ROOT)) for a, v in vars(mod).items() if isinstance(v, Path) and v.is_relative_to(mod.SANDBOX_ROOT)]\n"
                "with contextlib.ExitStack() as st:\n"
                "    for p in patches: st.enter_context(p)\n"
                "    st.enter_context(mock.patch.object(mod, 'RECOVERY_INDEX_DB', sb_root / 'absent.sqlite'))\n"
                "    st.enter_context(mock.patch.object(mod, 'SANDBOX_EXEC_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'OPENCODE_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'free_port', return_value=45679))\n"
                "    st.enter_context(mock.patch.object(mod.socket, 'create_connection', side_effect=lambda *_a, **_kw: contextlib.nullcontext()))\n"
                "    st.enter_context(mock.patch.object(mod.subprocess, 'Popen', side_effect=_pg_stand_in))\n"
                "    cmd = [sys.executable, '-B', '-c', parent_py, str(sb_root / 'parent.pid'), gc_py, str(sb_root / 'gc.pid')]\n"
                "    print(f'TTY={mod._has_interactive_tty()}', flush=True)\n"
                "    if mode == 'captured_timeout':\n"
                "        try:\n"
                "            mod.run_in_seatbelt(cmd, capture_output=True, timeout=0.4)\n"
                "        except subprocess.TimeoutExpired:\n"
                "            print('TIMED_OUT', flush=True)\n"
                "    elif mode == 'headless_uncaptured':\n"
                "        mod.run_in_seatbelt(cmd, capture_output=False)\n"
                "    elif mode == 'piped_stdin_in_pty':\n"
                "        mod.run_in_seatbelt(cmd, stdin_data='hi\\n', capture_output=False)\n"
                "    elif mode == 'nested_captured_in_pty_vquit':\n"
                "        with mod.sandboxed_server():\n"
                "            mod.run_in_seatbelt(cmd, capture_output=True)\n"
                "    else:\n"
                "        mod.run_in_seatbelt(cmd, capture_output=True)\n"
            )

            for pg_mode in ("captured_sigterm", "captured_timeout", "headless_uncaptured"):
                pg_root = t / f"pg_{pg_mode}"
                (pg_root / "host-state").mkdir(parents=True)
                (pg_root / "data").mkdir(parents=True)
                (pg_root / "runtime").mkdir(parents=True)
                (pg_root / "host-state" / ".data_home_verified_clean").write_text("fresh\n", encoding="utf-8")
                pg_proc = real_subproc_popen(
                    [sys.executable, "-B", "-c", pg_worker_py, str(SANDBOX_SCRIPT), str(pg_root), pg_mode],
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    start_new_session=True,
                )
                pg_ppid: int | None = None
                pg_gpid: int | None = None
                try:
                    dl = _time.monotonic() + 8.0
                    while (
                        not (pg_root / "gc.pid").is_file()
                        or not (pg_root / "gc.pid").read_text(encoding="utf-8").strip()
                    ) and _time.monotonic() < dl:
                        if pg_proc.poll() is not None:
                            break
                        _time.sleep(0.02)
                    self.assertTrue((pg_root / "parent.pid").is_file(), f"{pg_mode}: direct child did not start")
                    self.assertTrue((pg_root / "gc.pid").is_file(), f"{pg_mode}: grandchild did not start")
                    pg_ppid = int((pg_root / "parent.pid").read_text(encoding="utf-8").strip())
                    pg_gpid = int((pg_root / "gc.pid").read_text(encoding="utf-8").strip())
                    if pg_mode != "captured_timeout":
                        os.kill(pg_gpid, 0)
                        self.assertEqual(_try_ex_lock_subprocess(pg_root / "host-state" / ".migrate.lock"), 42)
                        # Single-PID SIGTERM to launcher (not killpg) MUST stop direct child AND grandchild!
                        os.kill(pg_proc.pid, _signal.SIGTERM)
                    if pg_mode == "captured_timeout":
                        pg_out, pg_err = pg_proc.communicate(timeout=10)
                        self.assertEqual(pg_proc.returncode, 0, f"{pg_mode} stderr={pg_err!r}")
                        self.assertIn("TIMED_OUT", pg_out)
                    else:
                        pg_rc = pg_proc.wait(timeout=10)
                        self.assertEqual(pg_rc, -_signal.SIGTERM, f"{pg_mode} expected -SIGTERM, got {pg_rc}")
                    with self.assertRaises(ProcessLookupError, msg=f"{pg_mode} left direct child {pg_ppid} alive!"):
                        os.kill(pg_ppid, 0)
                    pg_ppid = None
                    with self.assertRaises(ProcessLookupError, msg=f"{pg_mode} left grandchild {pg_gpid} alive!"):
                        os.kill(pg_gpid, 0)
                    pg_gpid = None
                    self.assertEqual(
                        _try_ex_lock_subprocess(pg_root / "host-state" / ".migrate.lock"),
                        0,
                        f"{pg_mode} left LOCK_SH held after teardown!",
                    )
                finally:
                    for stray in (pg_gpid, pg_ppid):
                        if stray is not None:
                            try:
                                os.kill(stray, _signal.SIGKILL)
                            except OSError:
                                pass
                    if pg_proc.poll() is None:
                        try:
                            os.killpg(pg_proc.pid, _signal.SIGKILL)
                        except OSError:
                            pass
                        pg_proc.wait(timeout=5)
                    if pg_proc.stdout is not None:
                        pg_proc.stdout.close()
                    if pg_proc.stderr is not None:
                        pg_proc.stderr.close()

            # Captured and piped-stdin launches invoked FROM A REAL PTY (`TTY=True`) MUST still use a dedicated
            # process group and stop grandchildren (and any enclosing server) on single-PID SIGTERM AND terminal
            # Ctrl-`\` (`VQUIT` / `SIGQUIT`, Entry #38)!
            for pty_pg_mode, pty_sig, via_vquit in (
                ("captured_in_pty", _signal.SIGTERM, False),
                ("piped_stdin_in_pty", _signal.SIGTERM, False),
                ("captured_in_pty_vquit", _signal.SIGQUIT, True),
                ("nested_captured_in_pty_vquit", _signal.SIGQUIT, True),
            ):
                pp_root = t / f"pg_{pty_pg_mode}"
                (pp_root / "host-state").mkdir(parents=True)
                (pp_root / "data").mkdir(parents=True)
                (pp_root / "runtime").mkdir(parents=True)
                (pp_root / "host-state" / ".data_home_verified_clean").write_text("fresh\n", encoding="utf-8")
                pp_cfg = pp_root / "config" / "opencode" / "opencode.jsonc"
                pp_cfg.parent.mkdir(parents=True, exist_ok=True)
                pp_cfg.write_text(json.dumps(sl_cfg), encoding="utf-8")
                pp_pid, pp_mfd = _pty.fork()
                if pp_pid == 0:
                    os.execv(
                        sys.executable,
                        [sys.executable, "-B", "-c", pg_worker_py, str(SANDBOX_SCRIPT), str(pp_root), pty_pg_mode],
                    )
                pp_reaped = False
                pp_srv_pid: int | None = None
                pp_child_pid: int | None = None
                pp_gc_pid: int | None = None
                try:
                    pp_buf = bytearray()
                    dl = _time.monotonic() + 8.0
                    while (
                        b"TTY=" not in pp_buf
                        or not (pp_root / "gc.pid").is_file()
                        or not (pp_root / "gc.pid").read_text(encoding="utf-8").strip()
                    ) and _time.monotonic() < dl:
                        if _select.select([pp_mfd], [], [], 0.05)[0]:
                            try:
                                ch = os.read(pp_mfd, 4096)
                            except OSError as err:
                                if err.errno == _errno.EIO:
                                    break
                                raise
                            if not ch:
                                break
                            pp_buf.extend(ch)
                    self.assertIn(b"TTY=True", pp_buf, f"{pty_pg_mode}: expected interactive PTY (got {bytes(pp_buf)!r})")
                    if (pp_root / "server.pid").is_file():
                        pp_srv_pid = int((pp_root / "server.pid").read_text(encoding="utf-8").strip())
                        os.kill(pp_srv_pid, 0)
                    pp_child_pid = int((pp_root / "parent.pid").read_text(encoding="utf-8").strip())
                    pp_gc_pid = int((pp_root / "gc.pid").read_text(encoding="utf-8").strip())
                    os.kill(pp_gc_pid, 0)
                    self.assertEqual(_try_ex_lock_subprocess(pp_root / "host-state" / ".migrate.lock"), 42)
                    if via_vquit:
                        tty_attrs = _termios.tcgetattr(pp_mfd)
                        self.assertTrue(tty_attrs[3] & _termios.ISIG)
                        os.write(pp_mfd, tty_attrs[6][_termios.VQUIT])
                    else:
                        os.kill(pp_pid, pty_sig)
                    os.set_blocking(pp_mfd, False)
                    wst: int | None = None
                    w_dl = _time.monotonic() + 8.0
                    while _time.monotonic() < w_dl:
                        wpid, st_now = os.waitpid(pp_pid, os.WNOHANG)
                        if wpid == pp_pid:
                            wst = st_now
                            pp_reaped = True
                            break
                        try:
                            os.read(pp_mfd, 4096)
                        except OSError as err:
                            if err.errno not in (_errno.EIO, _errno.EAGAIN):
                                raise
                        _time.sleep(0.01)
                    self.assertIsNotNone(wst, f"{pty_pg_mode}: launcher did not exit after signal {pty_sig}")
                    assert wst is not None
                    self.assertEqual(os.waitstatus_to_exitcode(wst), -pty_sig)
                    if pp_srv_pid is not None:
                        with self.assertRaises(ProcessLookupError, msg=f"{pty_pg_mode} left server {pp_srv_pid} alive!"):
                            os.kill(pp_srv_pid, 0)
                        pp_srv_pid = None
                    with self.assertRaises(ProcessLookupError, msg=f"{pty_pg_mode} left child {pp_child_pid} alive!"):
                        os.kill(pp_child_pid, 0)
                    pp_child_pid = None
                    with self.assertRaises(ProcessLookupError, msg=f"{pty_pg_mode} left grandchild {pp_gc_pid} alive!"):
                        os.kill(pp_gc_pid, 0)
                    pp_gc_pid = None
                    self.assertEqual(
                        _try_ex_lock_subprocess(pp_root / "host-state" / ".migrate.lock"),
                        0,
                        f"{pty_pg_mode} left LOCK_SH held!",
                    )
                    self.assertEqual(list((pp_root / "runtime").iterdir()), [], f"{pty_pg_mode} leaked runtime dir!")
                finally:
                    for stray in (pp_gc_pid, pp_child_pid, pp_srv_pid):
                        if stray is not None:
                            try:
                                os.kill(stray, _signal.SIGKILL)
                            except OSError:
                                pass
                    if not pp_reaped:
                        try:
                            os.kill(pp_pid, _signal.SIGKILL)
                        except OSError:
                            pass
                        try:
                            os.waitpid(pp_pid, 0)
                        except OSError:
                            pass
                    os.close(pp_mfd)

            # 3b-cancel-reentry) Entry #36 Finding #2 & Entry #38: Double-signal reentry at teardown entry
            #                    (`int-int`, `int-term`, `int-quit`, `term-int`, `term-term`, `quit-quit`) AND
            #                    deferred `SIGINT` during spawn followed by `SIGINT`/`SIGTERM` at teardown entry
            #                    MUST latch `unwinding = True` on the first cancellation for BOTH
            #                    `sandboxed_server()` and `run_in_seatbelt()`, completing child/runtime/lock
            #                    cleanup and preserving `-SIGINT`/`-SIGTERM`/`-SIGQUIT` exit!
            reentry_py = (
                "import contextlib, importlib.util, json, os, resource, signal, subprocess, sys\n"
                "from pathlib import Path\n"
                "from unittest import mock\n"
                "resource.setrlimit(resource.RLIMIT_CORE, (0, 0))\n"
                "sb_script, sb_root, target, seq = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3], sys.argv[4]\n"
                "spec = importlib.util.spec_from_loader('cancel_reentry_probe', loader=None)\n"
                "mod = importlib.util.module_from_spec(spec); mod.__file__ = str(sb_script)\n"
                "exec(compile(sb_script.read_text(encoding='utf-8'), mod.__file__, 'exec'), mod.__dict__)\n"
                "real_popen = subprocess.Popen\n"
                "orig_defer = mod._defer_termination_signals\n"
                "stage = [0]\n"
                "def _popen_sleep(_argv, **kw):\n"
                "    p = real_popen(['/bin/sleep', '30'], **kw)\n"
                "    print(f'PID:{p.pid}', flush=True)\n"
                "    return p\n"
                "if seq.startswith('deferred_int-'):\n"
                "    second_sig = getattr(signal, f'SIG{seq.split(\"-\", 1)[1].upper()}')\n"
                "    @contextlib.contextmanager\n"
                "    def _hooked_defer():\n"
                "        stage[0] += 1\n"
                "        if stage[0] == 1:\n"
                "            with orig_defer():\n"
                "                yield\n"
                "                os.kill(os.getpid(), signal.SIGINT)\n"
                "            return\n"
                "        if stage[0] == 2:\n"
                "            os.kill(os.getpid(), second_sig)\n"
                "        with orig_defer():\n"
                "            yield\n"
                "else:\n"
                "    sigs = [getattr(signal, f'SIG{part.upper()}') for part in seq.split('-')]\n"
                "    sent = [0]\n"
                "    @contextlib.contextmanager\n"
                "    def _hooked_defer():\n"
                "        stage[0] += 1\n"
                "        if stage[0] >= 2 and sent[0] < len(sigs):\n"
                "            s = sigs[sent[0]]\n"
                "            sent[0] += 1\n"
                "            os.kill(os.getpid(), s)\n"
                "        with orig_defer():\n"
                "            yield\n"
                "patches = [mock.patch.object(mod, a, sb_root / v.relative_to(mod.SANDBOX_ROOT)) for a, v in vars(mod).items() if isinstance(v, Path) and v.is_relative_to(mod.SANDBOX_ROOT)]\n"
                "with contextlib.ExitStack() as st:\n"
                "    for p in patches: st.enter_context(p)\n"
                "    st.enter_context(mock.patch.object(mod, 'RECOVERY_INDEX_DB', sb_root / 'absent.sqlite'))\n"
                "    st.enter_context(mock.patch.object(mod, 'SANDBOX_EXEC_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'OPENCODE_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'free_port', return_value=45679))\n"
                "    st.enter_context(mock.patch.object(mod, '_defer_termination_signals', _hooked_defer))\n"
                "    st.enter_context(mock.patch.object(mod.socket, 'create_connection', side_effect=lambda *_a, **_kw: contextlib.nullcontext()))\n"
                "    st.enter_context(mock.patch.object(mod.subprocess, 'Popen', side_effect=_popen_sleep))\n"
                "    if target == 'serve':\n"
                "        with mod.sandboxed_server():\n"
                "            pass\n"
                "    else:\n"
                "        if not seq.startswith('deferred_int-'):\n"
                "            st.enter_context(mock.patch.object(real_popen, 'communicate', lambda self, input=None, timeout=None: ('', '')))\n"
                "        mod.run_in_seatbelt(['/usr/bin/true'], capture_output=True)\n"
            )
            reentry_cases = (
                ("serve", "int-int", _signal.SIGINT),
                ("serve", "int-term", _signal.SIGINT),
                ("serve", "int-quit", _signal.SIGINT),
                ("serve", "term-term", _signal.SIGTERM),
                ("serve", "term-int", _signal.SIGTERM),
                ("serve", "quit-quit", _signal.SIGQUIT),
                ("serve", "deferred_int-int", _signal.SIGINT),
                ("serve", "deferred_int-term", _signal.SIGINT),
                ("direct", "int-int", _signal.SIGINT),
                ("direct", "int-term", _signal.SIGINT),
                ("direct", "quit-quit", _signal.SIGQUIT),
                ("direct", "deferred_int-int", _signal.SIGINT),
                ("direct", "deferred_int-term", _signal.SIGINT),
            )
            for re_target, re_seq, re_exp_sig in reentry_cases:
                re_root = t / f"reentry_{re_target}_{re_seq.replace('-', '_')}"
                re_host = re_root / "host-state"
                re_data = re_root / "data"
                re_runtime = re_root / "runtime"
                re_host.mkdir(parents=True)
                re_data.mkdir(parents=True)
                re_runtime.mkdir(parents=True)
                (re_host / ".data_home_verified_clean").write_text("fresh\n", encoding="utf-8")
                re_cfg = re_root / "config" / "opencode" / "opencode.jsonc"
                re_cfg.parent.mkdir(parents=True, exist_ok=True)
                re_cfg.write_text(json.dumps(sl_cfg), encoding="utf-8")
                re_proc = real_subproc_popen(
                    [sys.executable, "-B", "-c", reentry_py, str(SANDBOX_SCRIPT), str(re_root), re_target, re_seq],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    start_new_session=True,
                )
                re_child_pid: int | None = None
                try:
                    re_out, re_err = re_proc.communicate(timeout=10)
                    label = f"{re_target}:{re_seq}"
                    if re_exp_sig == _signal.SIGINT:
                        self.assertIn("KeyboardInterrupt", re_err, f"{label} expected KeyboardInterrupt: {re_err!r}")
                    else:
                        self.assertEqual(re_err, "", f"{label} unexpected stderr: {re_err!r}")
                    self.assertEqual(re_proc.returncode, -re_exp_sig, f"{label} expected {-re_exp_sig}, got {re_proc.returncode}")
                    pids = [ln.split(":", 1)[1] for ln in re_out.splitlines() if ln.startswith("PID:")]
                    self.assertEqual(len(pids), 1, f"{label} expected 1 child pid, got {pids!r}")
                    re_child_pid = int(pids[0])
                    with self.assertRaises(ProcessLookupError, msg=f"{label} left child pid={re_child_pid} alive!"):
                        os.kill(re_child_pid, 0)
                    re_child_pid = None
                    self.assertEqual(_try_ex_lock_subprocess(re_host / ".migrate.lock"), 0, f"{label} left LOCK_SH held!")
                    self.assertEqual(list(re_runtime.iterdir()), [], f"{label} leaked runtime dir!")
                finally:
                    if re_child_pid is not None:
                        try:
                            os.kill(re_child_pid, _signal.SIGKILL)
                        except OSError:
                            pass
                    if re_proc.poll() is None:
                        try:
                            os.killpg(re_proc.pid, _signal.SIGKILL)
                        except OSError:
                            pass
                        re_proc.wait(timeout=5)

            # 3b-migrate-cancel) Entry #40: `auth migrate-legacy` (`_migrate_legacy_auth()`) MUST run under
            #                    `_handle_termination_signals()` with deferral across lock acquisition, claim/publish
            #                    bookkeeping, child spawns (`scrub_proc` & `mig_srv`), and double-`finally` rollback
            #                    under `LOCK_EX`, so `SIGQUIT` (Ctrl-`\`), `SIGINT`, `SIGTERM`, and `SIGHUP` stop
            #                    detached children, restore `DATA_HOME/opencode`, clear staging/claims, and release
            #                    `LOCK_EX` while preserving exact signal exit codes!
            mig_cancel_worker_py = (
                "import contextlib, errno, importlib.util, json, os, resource, signal, subprocess, sys\n"
                "from pathlib import Path\n"
                "from unittest import mock\n"
                "resource.setrlimit(resource.RLIMIT_CORE, (0, 0))\n"
                "sb_script, sb_root, mode = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]\n"
                "spec = importlib.util.spec_from_loader('mig_cancel_probe', loader=None)\n"
                "mod = importlib.util.module_from_spec(spec); mod.__file__ = str(sb_script)\n"
                "exec(compile(sb_script.read_text(encoding='utf-8'), mod.__file__, 'exec'), mod.__dict__)\n"
                "real_popen = subprocess.Popen\n"
                "real_run = subprocess.run\n"
                "real_rename = mod._renameat_excl\n"
                "orig_defer = mod._defer_termination_signals\n"
                "def _patch_paths():\n"
                "    return [mock.patch.object(mod, a, sb_root / v.relative_to(mod.SANDBOX_ROOT)) for a, v in vars(mod).items() if isinstance(v, Path) and v.is_relative_to(mod.SANDBOX_ROOT)]\n"
                "def _mig_run(cmd, **kw):\n"
                "    if cmd[0] == mod.SANDBOX_EXEC_BIN and len(cmd) >= 4 and cmd[3] == sys.executable:\n"
                "        return real_run(cmd[3:], cwd=kw.get('cwd'), env=kw.get('env'), stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=kw.get('timeout'))\n"
                "    if cmd[0] == mod.SANDBOX_EXEC_BIN and 'export' in cmd:\n"
                "        if mode == 'mig_cleanup_reentry_int_quit':\n"
                "            return subprocess.CompletedProcess(cmd, 1, stdout='', stderr='injected export failure')\n"
                "        return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps([{'id': 'c1', 'integrationID': 'openai', 'active': True, 'value': {'type': 'oauth'}}]), stderr='')\n"
                "    if cmd[0] == mod.OPENCODE_BIN and 'import' in cmd:\n"
                "        return subprocess.CompletedProcess(cmd, 0, stdout='', stderr='')\n"
                "    if cmd[0] == mod.OPENCODE_BIN and 'export' in cmd and '--standalone' in cmd:\n"
                "        return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps([{'id': 'c1', 'integrationID': 'openai', 'active': True, 'value': {'type': 'oauth'}}]), stderr='')\n"
                "    raise AssertionError(f'unexpected run: {cmd}')\n"
                "popen_role = [None]\n"
                "preflight_pid = [None]\n"
                "class _TracedPopen(real_popen):\n"
                "    def __init__(self, argv, **kw):\n"
                "        if argv[0] == mod.SANDBOX_EXEC_BIN and len(argv) >= 5 and argv[4] == 'serve':\n"
                "            popen_role[0] = 'serve'\n"
                "            super().__init__(['/bin/sleep', '20'], **kw)\n"
                "            (sb_root / 'serve.pid').write_text(str(self.pid), encoding='utf-8')\n"
                "            return\n"
                "        if argv[0] == mod.SANDBOX_EXEC_BIN and len(argv) >= 4 and argv[3] == sys.executable:\n"
                "            role = 'preflight' if Path(argv[2]).name == 'migrate_preflight.sb' else 'scrub'\n"
                "            popen_role[0] = role\n"
                "            super().__init__(argv[3:], **kw)\n"
                "            (sb_root / f'{role}.pid').write_text(str(self.pid), encoding='utf-8')\n"
                "            return\n"
                "        super().__init__(argv, **kw)\n"
                "def _trace(frame, event, _arg):\n"
                "    if event == 'return' and frame.f_code is real_popen.__init__.__code__:\n"
                "        p = frame.f_locals['self']\n"
                "        if p._child_created and p.pid:\n"
                "            if mode in ('preflight_spawn_return_sigterm', 'preflight_communicate_sigterm') and popen_role[0] == 'preflight':\n"
                "                preflight_pid[0] = p.pid\n"
                "                os.kill(p.pid, signal.SIGSTOP)\n"
                "                (sb_root / 'preflight.pid').write_text(str(p.pid), encoding='utf-8')\n"
                "                if mode == 'preflight_spawn_return_sigterm':\n"
                "                    sys.settrace(None)\n"
                "                    os.kill(os.getpid(), signal.SIGTERM)\n"
                "            elif (mode == 'scrub_spawn_return_sigquit' and popen_role[0] == 'scrub') or (mode == 'mig_srv_spawn_return_sigquit' and popen_role[0] == 'serve'):\n"
                "                (sb_root / f'{popen_role[0]}.pid').write_text(str(p.pid), encoding='utf-8')\n"
                "                sys.settrace(None)\n"
                "                os.kill(os.getpid(), signal.SIGQUIT)\n"
                "    elif mode == 'preflight_communicate_sigterm' and event == 'call' and frame.f_code is real_popen.communicate.__code__:\n"
                "        if preflight_pid[0] is not None and frame.f_locals['self'].pid == preflight_pid[0]:\n"
                "            sys.settrace(None)\n"
                "            os.kill(os.getpid(), signal.SIGTERM)\n"
                "    return _trace\n"
                "rename_count = [0]\n"
                "def _hooked_rename(*args):\n"
                "    res = real_rename(*args)\n"
                "    rename_count[0] += 1\n"
                "    if mode == 'claim_rename_return_sigquit' and rename_count[0] == 1:\n"
                "        os.kill(os.getpid(), signal.SIGQUIT)\n"
                "    elif mode == 'publish_rename_return_sigquit' and rename_count[0] == 2:\n"
                "        os.kill(os.getpid(), signal.SIGQUIT)\n"
                "    return res\n"
                "reentry_armed = [False]\n"
                "reentry_sigs = [signal.SIGINT, signal.SIGQUIT]\n"
                "reentry_sent = [0]\n"
                "@contextlib.contextmanager\n"
                "def _reentry_defer():\n"
                "    if mode == 'mig_cleanup_reentry_int_quit' and reentry_armed[0] and reentry_sent[0] < len(reentry_sigs):\n"
                "        # Trigger right before _cleanup_migration_claim enters deferral (inner finally + outer retry)\n"
                "        caller = sys._getframe(2).f_code.co_name\n"
                "        if caller == '_cleanup_migration_claim':\n"
                "            s = reentry_sigs[reentry_sent[0]]\n"
                "            reentry_sent[0] += 1\n"
                "            os.kill(os.getpid(), s)\n"
                "    with orig_defer():\n"
                "        yield\n"
                "def _connect(*_a, **_kw):\n"
                "    if mode.startswith('pty_') or mode == 'sigterm_mig_srv':\n"
                "        (sb_root / 'waiting-for-server').touch()\n"
                "        raise ConnectionRefusedError(errno.ECONNREFUSED, 'stand-in server starting')\n"
                "    if mode == 'mig_cleanup_reentry_int_quit':\n"
                "        reentry_armed[0] = True\n"
                "    return contextlib.nullcontext()\n"
                "with contextlib.ExitStack() as st:\n"
                "    for p in _patch_paths(): st.enter_context(p)\n"
                "    st.enter_context(mock.patch.object(mod, 'RECOVERY_INDEX_DB', sb_root / 'absent.sqlite'))\n"
                "    st.enter_context(mock.patch.object(mod, 'SANDBOX_EXEC_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'OPENCODE_BIN', '/usr/bin/true'))\n"
                "    st.enter_context(mock.patch.object(mod, 'free_port', return_value=45123))\n"
                "    st.enter_context(mock.patch.object(mod.subprocess, 'Popen', _TracedPopen))\n"
                "    if mode not in ('preflight_spawn_return_sigterm', 'preflight_communicate_sigterm'):\n"
                "        st.enter_context(mock.patch.object(mod, '_run_mig_subprocess', side_effect=_mig_run))\n"
                "    st.enter_context(mock.patch.object(mod.socket, 'create_connection', side_effect=_connect))\n"
                "    if mode in ('claim_rename_return_sigquit', 'publish_rename_return_sigquit'):\n"
                "        st.enter_context(mock.patch.object(mod, '_renameat_excl', side_effect=_hooked_rename))\n"
                "    if mode == 'mig_cleanup_reentry_int_quit':\n"
                "        st.enter_context(mock.patch.object(mod, '_defer_termination_signals', _reentry_defer))\n"
                "    sys.argv = [str(sb_script), 'auth', 'migrate-legacy']\n"
                "    if mode in ('preflight_spawn_return_sigterm', 'preflight_communicate_sigterm', 'scrub_spawn_return_sigquit', 'mig_srv_spawn_return_sigquit'):\n"
                "        sys.settrace(_trace)\n"
                "    try:\n"
                "        raise SystemExit(mod.main())\n"
                "    finally:\n"
                "        sys.settrace(None)\n"
            )

            # Part A: Live PTY VQUIT (Ctrl-`\`), VINTR (Ctrl-C), and SIGTERM while waiting on mig_srv
            for mc_mode, mc_sig, mc_pty_key in (
                ("pty_vquit_mig_srv", _signal.SIGQUIT, _termios.VQUIT),
                ("pty_vintr_mig_srv", _signal.SIGINT, _termios.VINTR),
                ("sigterm_mig_srv", _signal.SIGTERM, None),
            ):
                mc_root = t / f"mig_cancel_{mc_mode}"
                mc_db = mc_root / "data" / "opencode" / "opencode.db"
                mc_db.parent.mkdir(parents=True)
                c_mc = sqlite3.connect(str(mc_db))
                c_mc.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
                c_mc.execute("INSERT INTO credential VALUES ('c1', 'openai', '{\"type\":\"oauth\"}')")
                c_mc.commit()
                c_mc.close()
                mc_inode = mc_db.stat().st_ino
                mc_lock = mc_root / "host-state" / ".migrate.lock"

                mc_pid, mc_mfd = _pty.fork()
                if mc_pid == 0:
                    os.execv(
                        sys.executable,
                        [sys.executable, "-B", "-c", mig_cancel_worker_py, str(SANDBOX_SCRIPT), str(mc_root), mc_mode],
                    )
                mc_reaped = False
                mc_srv_pid: int | None = None
                mc_scrub_pid: int | None = None
                try:
                    os.set_blocking(mc_mfd, False)
                    dl = _time.monotonic() + 8.0
                    while not (mc_root / "waiting-for-server").is_file() and _time.monotonic() < dl:
                        try:
                            os.read(mc_mfd, 4096)
                        except OSError as err:
                            if err.errno not in (_errno.EAGAIN, _errno.EIO):
                                raise
                        _time.sleep(0.01)
                    self.assertTrue((mc_root / "waiting-for-server").is_file(), f"{mc_mode}: did not reach server wait")
                    mc_srv_pid = int((mc_root / "serve.pid").read_text(encoding="utf-8").strip())
                    mc_scrub_pid = int((mc_root / "scrub.pid").read_text(encoding="utf-8").strip())
                    os.kill(mc_srv_pid, 0)
                    os.kill(mc_scrub_pid, 0)
                    self.assertFalse(mc_db.exists(), f"{mc_mode}: DB should be claimed during Step 2")
                    self.assertEqual(_try_ex_lock_subprocess(mc_lock), 42, f"{mc_mode}: LOCK_EX should be held")
                    if mc_pty_key is not None:
                        mc_attrs = _termios.tcgetattr(mc_mfd)
                        self.assertTrue(mc_attrs[3] & _termios.ISIG)
                        os.write(mc_mfd, mc_attrs[6][mc_pty_key])
                    else:
                        os.kill(mc_pid, mc_sig)
                    mc_wst: int | None = None
                    w_dl = _time.monotonic() + 8.0
                    while _time.monotonic() < w_dl:
                        wp, st_now = os.waitpid(mc_pid, os.WNOHANG)
                        if wp == mc_pid:
                            mc_wst = st_now
                            mc_reaped = True
                            break
                        try:
                            os.read(mc_mfd, 4096)
                        except OSError as err:
                            if err.errno not in (_errno.EAGAIN, _errno.EIO):
                                raise
                        _time.sleep(0.01)
                    self.assertIsNotNone(mc_wst, f"{mc_mode}: migration launcher did not exit")
                    assert mc_wst is not None
                    self.assertEqual(os.waitstatus_to_exitcode(mc_wst), -mc_sig)
                    with self.assertRaises(ProcessLookupError, msg=f"{mc_mode} left mig_srv {mc_srv_pid} alive!"):
                        os.kill(mc_srv_pid, 0)
                    mc_srv_pid = None
                    with self.assertRaises(ProcessLookupError, msg=f"{mc_mode} left scrub_proc {mc_scrub_pid} alive!"):
                        os.kill(mc_scrub_pid, 0)
                    mc_scrub_pid = None
                    self.assertTrue(mc_db.is_file(), f"{mc_mode} stranded DB instead of restoring it!")
                    self.assertEqual(mc_db.stat().st_ino, mc_inode)
                    self.assertEqual(list((mc_root / "host-state" / "migrate-claim").iterdir()), [], f"{mc_mode} left claim dir!")
                    self.assertEqual(list((mc_root / "host-state" / "migrate-tmp").iterdir()), [], f"{mc_mode} left staging dir!")
                    self.assertEqual(_try_ex_lock_subprocess(mc_lock), 0, f"{mc_mode} left LOCK_EX held!")
                    c_chk = sqlite3.connect(str(mc_db))
                    self.assertEqual(c_chk.execute("SELECT COUNT(*) FROM credential").fetchone()[0], 1)
                    c_chk.close()
                finally:
                    for stray in (mc_srv_pid, mc_scrub_pid):
                        if stray is not None:
                            try:
                                os.kill(stray, _signal.SIGKILL)
                            except OSError:
                                pass
                    if not mc_reaped:
                        try:
                            os.kill(mc_pid, _signal.SIGKILL)
                        except OSError:
                            pass
                        try:
                            os.waitpid(mc_pid, 0)
                        except OSError:
                            pass
                    os.close(mc_mfd)

            # Part B: Deferred boundary races (claim rename return, preflight/scrub/serve spawn & communicate,
            #         publish rename return, and double-signal rollback reentry) inside `_migrate_legacy_auth()`
            for mr_mode, mr_sig, exp_rows in (
                ("claim_rename_return_sigquit", _signal.SIGQUIT, 1),
                ("preflight_spawn_return_sigterm", _signal.SIGTERM, 1),
                ("preflight_communicate_sigterm", _signal.SIGTERM, 1),
                ("scrub_spawn_return_sigquit", _signal.SIGQUIT, 1),
                ("mig_srv_spawn_return_sigquit", _signal.SIGQUIT, 1),
                ("publish_rename_return_sigquit", _signal.SIGQUIT, 0),
                ("mig_cleanup_reentry_int_quit", _signal.SIGINT, 1),
            ):
                mr_root = t / f"mig_race_{mr_mode}"
                mr_db = mr_root / "data" / "opencode" / "opencode.db"
                mr_db.parent.mkdir(parents=True)
                c_mr = sqlite3.connect(str(mr_db))
                c_mr.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
                c_mr.execute("INSERT INTO credential VALUES ('c1', 'openai', '{\"type\":\"oauth\"}')")
                c_mr.commit()
                c_mr.close()
                mr_inode = mr_db.stat().st_ino
                mr_lock = mr_root / "host-state" / ".migrate.lock"
                mr_proc = real_subproc_popen(
                    [sys.executable, "-B", "-c", mig_cancel_worker_py, str(SANDBOX_SCRIPT), str(mr_root), mr_mode],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    start_new_session=True,
                )
                mr_pids: list[int] = []
                try:
                    _mr_out, mr_err = mr_proc.communicate(timeout=15)
                    self.assertEqual(mr_proc.returncode, -mr_sig, f"{mr_mode} expected {-mr_sig}, got {mr_proc.returncode}; err={mr_err!r}")
                    if mr_sig == _signal.SIGINT:
                        self.assertIn("KeyboardInterrupt", mr_err, f"{mr_mode} expected KeyboardInterrupt: {mr_err!r}")
                    self.assertNotIn("could not restore claimed store", mr_err, f"{mr_mode} unexpected restore warning: {mr_err!r}")
                    if mr_mode.startswith("preflight_"):
                        self.assertTrue((mr_root / "preflight.pid").is_file(), f"{mr_mode} did not record preflight.pid")
                    for pf in (mr_root / "preflight.pid", mr_root / "serve.pid", mr_root / "scrub.pid"):
                        if pf.is_file() and pf.read_text(encoding="utf-8").strip():
                            spid = int(pf.read_text(encoding="utf-8").strip())
                            mr_pids.append(spid)
                            with self.assertRaises(ProcessLookupError, msg=f"{mr_mode} left {pf.name}={spid} alive!"):
                                os.kill(spid, 0)
                    mr_pids.clear()
                    self.assertTrue(mr_db.is_file(), f"{mr_mode} stranded DB instead of restoring/publishing it!")
                    self.assertEqual(mr_db.stat().st_ino, mr_inode)
                    self.assertEqual(list((mr_root / "host-state" / "migrate-claim").iterdir()), [], f"{mr_mode} left claim dir!")
                    self.assertEqual(list((mr_root / "host-state" / "migrate-tmp").iterdir()), [], f"{mr_mode} left staging dir!")
                    self.assertEqual(_try_ex_lock_subprocess(mr_lock), 0, f"{mr_mode} left LOCK_EX held!")
                    c_mr_chk = sqlite3.connect(str(mr_db))
                    self.assertEqual(c_mr_chk.execute("SELECT COUNT(*) FROM credential").fetchone()[0], exp_rows)
                    c_mr_chk.close()
                    if mr_mode == "publish_rename_return_sigquit":
                        self.assertTrue((mr_root / "host-state" / ".legacy_scrub_pending").is_file())
                        self.assertFalse((mr_root / "host-state" / ".data_home_verified_clean").exists())
                finally:
                    for stray in mr_pids:
                        try:
                            os.kill(stray, _signal.SIGKILL)
                        except OSError:
                            pass
                    if mr_proc.poll() is None:
                        try:
                            os.killpg(mr_proc.pid, _signal.SIGKILL)
                        except OSError:
                            pass
                        mr_proc.wait(timeout=5)

            # 3b-lock-race) Finding #5: Discriminating fresh-marker race test — interleave `_renameat_excl` right
            #               BETWEEN `_has_pending_migration_claims()` returning False and `oc_db.exists()` inside
            #               `ensure_dirs()`! Without `ensure_dirs()` holding `LOCK_SH`, this exact interleaving
            #               writes `"fresh\n"` and admits the rolled-back unverified DB; WITH the lock, `ensure_dirs()`
            #               skips `_has_pending_migration_claims()` and leaves the marker absent!
            lr_root = t / "lock_race_sb"
            lr_data = lr_root / "data"
            lr_host = lr_root / "host-state"
            lr_auth = lr_root / "auth"
            lr_oc = lr_data / "opencode"
            lr_oc.mkdir(parents=True)
            lr_host.mkdir(parents=True)
            lr_auth.mkdir(parents=True)
            lr_db = lr_oc / "opencode.db"
            c_lr = sqlite3.connect(str(lr_db))
            c_lr.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
            c_lr.commit()
            c_lr.close()
            real_rename_excl = self.mod._renameat_excl
            real_has_claims = self.mod._has_pending_migration_claims
            rename_called = [False]
            has_claims_called_inside_ensure = [False]
            launch_during_lock_blocked = [False]

            def _interleaved_rename(*args):
                if rename_called[0]:
                    return real_rename_excl(*args)
                rename_called[0] = True
                # Run ensure_dirs() BEFORE executing _renameat_excl, hooking _has_pending_migration_claims()
                # so that IF ensure_dirs() enters the unprotected critical section (without LOCK_SH),
                # _has_pending_migration_claims() returns False (empty claim_dir) and triggers _renameat_excl
                # immediately before ensure_dirs() checks `not oc_db.exists()`!
                moved_in_hook = [False]

                def _racy_has_claims() -> bool:
                    has_claims_called_inside_ensure[0] = True
                    res = real_has_claims()
                    if not res and not moved_in_hook[0]:
                        moved_in_hook[0] = True
                        real_rename_excl(*args)
                    return res

                with mock.patch.object(self.mod, "_has_pending_migration_claims", side_effect=_racy_has_claims):
                    self.mod.ensure_dirs()
                if not moved_in_hook[0]:
                    real_rename_excl(*args)
                self.assertFalse(lr_db.exists())
                # Launch gate MUST ALSO fail closed while .migrate.lock is held LOCK_EX!
                try:
                    self.mod._ensure_no_data_home_credentials()
                except RuntimeError as lock_err:
                    self.assertIn(".migrate.lock", str(lock_err))
                    launch_during_lock_blocked[0] = True

            lr_attr_patches = [
                mock.patch.object(self.mod, attr, lr_root / val.relative_to(self.mod.SANDBOX_ROOT))
                for attr, val in vars(self.mod).items()
                if isinstance(val, Path) and val.is_relative_to(self.mod.SANDBOX_ROOT)
            ]
            with contextlib.ExitStack() as lr_stack:
                for p in lr_attr_patches:
                    lr_stack.enter_context(p)
                lr_stack.enter_context(mock.patch.object(self.mod, "_renameat_excl", side_effect=_interleaved_rename))
                lr_stack.enter_context(
                    mock.patch.object(self.mod, "_copy_regular_nofollow", side_effect=OSError(_errno.ENOSPC, "stage copy ENOSPC"))
                )
                rc_lr = self.mod._migrate_legacy_auth()
                self.assertEqual(rc_lr, 1)
                self.assertFalse(
                    has_claims_called_inside_ensure[0],
                    "ensure_dirs() must skip fresh-marker check entirely when LOCK_SH cannot be acquired",
                )
                self.assertTrue(launch_during_lock_blocked[0], "launch gate must fail closed while .migrate.lock is held")
                self.assertFalse(
                    (lr_host / ".data_home_verified_clean").exists(),
                    "ensure_dirs() must NEVER write fresh marker while migration holds .migrate.lock",
                )
                self.assertTrue(lr_db.is_file(), "unverified store must be restored after stage copy failure")
                with self.assertRaisesRegex(RuntimeError, "not been verified scrubbed"):
                    self.mod._ensure_no_data_home_credentials()

            # 3b) Clean re-run (AUTH_HOME verified matching both c1 & c2) succeeds with ZERO launcher sqlite3.connect!
            rec_r_ok, rec_p_ok, captured_profiles, fp_ok, fr_ok = _make_harness(export_payload=two_rows_payload)
            with (
                _patches()[0],
                _patches()[1],
                _patches()[2],
                _patches()[3],
                _patches()[4],
                _patches()[5],
                mock.patch.object(self.mod.sqlite3, "connect", side_effect=AssertionError("launcher must NEVER open untrusted DB outside Seatbelt")),
                mock.patch.object(self.mod, "free_port", return_value=45678),
                mock.patch.object(self.mod.subprocess, "Popen", side_effect=fp_ok),
                mock.patch.object(self.mod.socket, "create_connection", return_value=_FakeConn()),
                mock.patch.object(self.mod, "_stop_process_group") as mock_stop,
                mock.patch.object(self.mod, "_run_mig_subprocess", side_effect=fr_ok),
            ):
                rc_mig = self.mod._migrate_legacy_auth()
            self.assertEqual(rc_mig, 0)
            # 2 Popen calls in rec_p_ok: unified two-phase scrub_proc + port-pinned mig_srv
            self.assertEqual(len(rec_p_ok), 2)
            # 4 subprocess.run calls in rec_r_ok: preflight, export, auth import, auth export verify
            self.assertEqual(len(rec_r_ok), 4)
            mock_stop.assert_called_once()
            # Preflight, unified scrub_proc, serve, and export MUST all be confined in sandbox-exec with mig_dir env under HOST_STATE_DIR
            for cmd, env in [*rec_p_ok, rec_r_ok[0], rec_r_ok[1]]:
                self.assertEqual(cmd[0], self.mod.SANDBOX_EXEC_BIN)
                self.assertEqual(cmd[1], "-f")
                self.assertTrue(Path(cmd[2]).is_relative_to(fake_host / "migrate-tmp"))
                self.assertTrue(Path(env["HOME"]).is_relative_to(fake_host / "migrate-tmp"))
                self.assertTrue(Path(env["XDG_DATA_HOME"]).is_relative_to(fake_host / "migrate-tmp"))
                self.assertTrue(Path(env["TMPDIR"]).is_relative_to(fake_host / "migrate-tmp"))
                self.assertNotIn(str(self.mod.SANDBOX_HOME), env["HOME"])
                self.assertNotIn(str(fake_data), env["XDG_DATA_HOME"])
            # Preflight & unified scrub profiles allow ZERO network; export profile pins ONLY localhost:45678
            self.assertIn("(deny network-outbound network-bind network-inbound)", captured_profiles["preflight"])
            self.assertNotIn("(allow network-", captured_profiles["preflight"])
            self.assertIn("(deny network-outbound network-bind network-inbound)", captured_profiles["scrub"])
            self.assertNotIn("(allow network-", captured_profiles["scrub"])
            self.assertIn('(allow network-bind network-inbound (local ip "localhost:45678"))', captured_profiles["export"])
            self.assertIn('(allow network-outbound (remote ip "localhost:45678"))', captured_profiles["export"])
            # Unified scrub profile keeps DATA_HOME AND AUTH_HOME hard-quarantined in Rule 3, granting ONLY the claimed store!
            prof_rule3 = captured_profiles["scrub"].split(";; 3. Hard quarantine", 1)[1].split(";; 4.", 1)[0]
            self.assertIn(f"(subpath {self.mod.sb_escape(fake_data)})", prof_rule3)
            self.assertIn(f"(subpath {self.mod.sb_escape(fake_auth)})", prof_rule3)
            self.assertIn("migrate-claim/claim_", captured_profiles["scrub"])
            # Preflight & export profiles hard-quarantine migrate-claim too!
            self.assertIn(f"(subpath {self.mod.sb_escape(fake_host / 'migrate-claim')})", captured_profiles["preflight"])
            self.assertIn(f"(subpath {self.mod.sb_escape(fake_host / 'migrate-claim')})", captured_profiles["export"])
            # Live DB now has 0 credential rows, pending cleared, generation-bound verified_clean set, migrate-tmp & migrate-claim empty
            c_post = sqlite3.connect(str(real_db))
            self.assertEqual(c_post.execute("SELECT COUNT(*) FROM credential").fetchone()[0], 0)
            c_post.close()
            self.assertFalse((fake_host / ".legacy_scrub_pending").exists())
            oc_st_cur = os.lstat(oc_dir)
            db_st_cur = os.lstat(real_db)
            expected_marker = f"scrubbed:{oc_st_cur.st_dev}:{oc_st_cur.st_ino}:{db_st_cur.st_dev}:{db_st_cur.st_ino}"
            self.assertEqual((fake_host / ".data_home_verified_clean").read_text(encoding="utf-8").strip(), expected_marker)
            self.assertEqual(list((fake_host / "migrate-tmp").iterdir()), [])
            self.assertEqual(list((fake_host / "migrate-claim").iterdir()), [])
            # 3b-post) Replacing opencode.db with a different DB inode (or bare unpinned marker) AFTER scrub MUST fail launch gate!
            orig_backup = t / "real_db_orig_backup.db"
            with _patches()[0], _patches()[1], _patches()[3], _patches()[4]:
                self.mod._ensure_no_data_home_credentials()
            real_db.rename(orig_backup)
            c_new_gen = sqlite3.connect(str(real_db))
            c_new_gen.execute("CREATE TABLE credential(id TEXT, integration_id TEXT, value TEXT)")
            c_new_gen.commit()
            c_new_gen.close()
            with _patches()[0], _patches()[1], _patches()[3], _patches()[4]:
                with self.assertRaisesRegex(RuntimeError, "generation changed"):
                    self.mod._ensure_no_data_home_credentials()
            real_db.unlink()
            orig_backup.rename(real_db)
            # Bare unpinned "scrubbed" marker must also be rejected!
            (fake_host / ".data_home_verified_clean").write_text("scrubbed\n", encoding="utf-8")
            with _patches()[0], _patches()[1], _patches()[3], _patches()[4]:
                with self.assertRaisesRegex(RuntimeError, "unpinned or malformed"):
                    self.mod._ensure_no_data_home_credentials()
            (fake_host / ".data_home_verified_clean").write_text(expected_marker + "\n", encoding="utf-8")

            # 3c) build_migration_seatbelt_profile() MUST reject DATA_HOME/opencode, symlinked claimed dirs,
            #     and mismatched inodes (ONLY permitting real HOST_STATE_DIR/migrate-claim/claim_*/opencode!)
            with _patches()[0], _patches()[1], _patches()[2]:
                with self.assertRaises(RuntimeError):
                    self.mod.build_migration_seatbelt_profile(
                        fake_host / "migrate-tmp" / "mig_sample",
                        writable_db_dir=oc_dir,
                    )
            outside_target = t / "outside_dir"
            outside_target.mkdir()
            sample_claim = fake_host / "migrate-claim" / "claim_sample"
            sample_claim.mkdir(parents=True)
            sample_claim_oc = sample_claim / "opencode"
            sample_claim_oc.symlink_to(outside_target)
            with _patches()[0], _patches()[1], _patches()[2]:
                with self.assertRaises(RuntimeError):
                    self.mod.build_migration_seatbelt_profile(
                        fake_host / "migrate-tmp" / "mig_sample",
                        writable_db_dir=sample_claim_oc,
                    )
            sample_claim_oc.unlink()
            sample_claim_oc.mkdir()
            sample_st = os.lstat(sample_claim_oc)
            with _patches()[0], _patches()[1], _patches()[2]:
                with self.assertRaises(RuntimeError):
                    self.mod.build_migration_seatbelt_profile(
                        fake_host / "migrate-tmp" / "mig_sample",
                        writable_db_dir=sample_claim_oc,
                        expected_db_dir_id=(sample_st.st_dev, sample_st.st_ino + 1),
                    )
                good_scrub_prof = self.mod.build_migration_seatbelt_profile(
                    fake_host / "migrate-tmp" / "mig_sample",
                    writable_db_dir=sample_claim_oc,
                    expected_db_dir_id=(sample_st.st_dev, sample_st.st_ino),
                )
                self.assertIn(f"(subpath {self.mod.sb_escape(self.mod._canonicalize_path(sample_claim_oc))})", good_scrub_prof)
                self.assertIn(f"(subpath {self.mod.sb_escape(fake_data)})", good_scrub_prof.split(";; 3. Hard quarantine", 1)[1])
            shutil.rmtree(sample_claim)
            # Default migration Seatbelt profile denies HOME_DIR, REPO_ROOT, DATA_HOME, AUTH_HOME
            mprof = self.mod.build_migration_seatbelt_profile(fake_host / "migrate-tmp" / "mig_sample")
            self.assertIn("(deny network-outbound network-bind network-inbound)", mprof)
            self.assertIn(f"(subpath {self.mod.sb_escape(self.mod.DATA_HOME)})", mprof)
            self.assertIn(f"(subpath {self.mod.sb_escape(self.mod.AUTH_HOME)})", mprof)

    def test_t2_4_4_cmd_ask_bounds_and_validates_session_id(self) -> None:
        import argparse
        import contextlib
        import json
        import subprocess
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(os.path.realpath(tmp))
            fake_state = t / "state"
            fake_host = t / "host-state"
            fake_data = t / "data"
            fake_replies = t / "replies"
            fake_logs = t / "proxy-logs"
            for d in (fake_state, fake_host, fake_data, fake_replies, fake_logs):
                d.mkdir()
            (fake_host / ".state_v2_ready").write_text("1\n", encoding="utf-8")
            prompt = t / "prompt.md"
            prompt.write_text("review\n", encoding="utf-8")
            good_kf = t / "good.key"
            good_kf.write_text("sk-test-valid-key-123456\n", encoding="utf-8")
            os.chmod(good_kf, 0o600)

            class DummyProxy:
                def __init__(self, **_kw):
                    self.port = 45678

                def serve_forever(self):
                    pass

                def shutdown(self):
                    pass

                def server_close(self):
                    pass

                def summary(self):
                    return {
                        "forwarded": 1,
                        "refused": 0,
                        "failed": 0,
                        "masked": 0,
                        "tokens": {},
                        "auth_expired": False,
                    }

            @contextlib.contextmanager
            def dummy_server(**_kw):
                yield "http://127.0.0.1:45679", {}, t / "client.sb"

            # 1) Leading '-' and 255-byte sessionID from stdout MUST be rejected (not written to ACTIVE_SESSION_FILE)
            #    and reply files + result_json MUST succeed without ENAMETOOLONG!
            for bad_sid in ("--evil-flag", "s" * 255):
                rj = t / f"result_{len(bad_sid)}.json"
                stdout_json = (
                    json.dumps({"sessionID": bad_sid, "type": "text", "part": {"text": "ok reply"}}) + "\n"
                )
                ns = argparse.Namespace(
                    prompt_file=str(prompt),
                    session=None,
                    new=True,
                    model="openai/gpt-6.2-sol#max",
                    title=None,
                    thinking=False,
                    max_requests=10,
                    max_tokens=1000,
                    max_hours=1.0,
                    result_json=str(rj),
                )
                with (
                    mock.patch.object(self.mod, "REPO_ROOT", t),
                    mock.patch.object(self.mod, "STATE_HOME", fake_state),
                    mock.patch.object(self.mod, "HOST_STATE_DIR", fake_host),
                    mock.patch.object(self.mod, "DATA_HOME", fake_data),
                    mock.patch.object(self.mod, "REPLIES_DIR", fake_replies),
                    mock.patch.object(self.mod, "PROXY_LOGS_DIR", fake_logs),
                    mock.patch.object(self.mod, "ACTIVE_SESSION_FILE", fake_host / "active_session"),
                    mock.patch.object(self.mod, "HOST_STATE_MIGRATED_MARKER", fake_host / ".state_v2_ready"),
                    mock.patch.object(self.mod, "LEGACY_SCRUB_PENDING_FILE", fake_host / ".legacy_scrub_pending"),
                    mock.patch.object(self.mod, "DATA_HOME_VERIFIED_CLEAN_FILE", fake_host / ".data_home_verified_clean"),
                    mock.patch.object(self.mod, "prepare_sandbox"),
                    mock.patch.object(self.mod.sandbox_proxy, "OpenAIProxy", DummyProxy),
                    mock.patch.object(self.mod, "sandboxed_server", dummy_server),
                    mock.patch.object(
                        self.mod,
                        "run_in_seatbelt",
                        return_value=subprocess.CompletedProcess(["opencode"], 0, stdout=stdout_json, stderr=""),
                    ),
                    mock.patch.dict(os.environ, {"RBR_SANDBOX_OPENAI_KEY_FILE": str(good_kf)}),
                ):
                    rc = self.mod.cmd_ask(ns)
                self.assertEqual(rc, 0)
                self.assertFalse((fake_host / "active_session").exists(), f"bad_sid {bad_sid!r} must not persist")
                res = json.loads(rj.read_text(encoding="utf-8"))
                self.assertEqual(res["session_id"], "unknown")
                self.assertTrue((t / res["reply_file"]).is_file())


if __name__ == "__main__":
    unittest.main()
