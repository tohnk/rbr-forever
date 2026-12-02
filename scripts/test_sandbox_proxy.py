#!/usr/bin/env python3
"""Proxy safety & fault-injection unit tests for `scripts/sandbox_proxy.py`.

Modeled on NBA 2K14's `test_review_sandbox_proxy_safety.py` and adapted to RBR's
`OpenAIProxy`, `OpenAISignIn`, `ReplyMask`, `UsageStream`, and 3 runaway caps.
All upstreams are local fakes on 127.0.0.1; zero external network calls or real tokens.
"""

from __future__ import annotations

import http.client
import io
import json
import os
import socket
import socketserver
import sqlite3
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.parse
import urllib.request
from contextlib import redirect_stderr
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import sandbox_proxy as sp  # noqa: E402

SECRET_KEY = "sk-made-up-test-key-0123456789"
OAUTH_ACCESS_1 = "eyJhbGciOiJSUzI1NiJ9.madeup_access_token_one_9876543210.sig1"
OAUTH_ACCESS_2 = "eyJhbGciOiJSUzI1NiJ9.madeup_access_token_two_1234567890.sig2"
OAUTH_REFRESH_1 = "rt_madeup_refresh_token_one_abcdef123456"
OAUTH_REFRESH_2 = "rt_madeup_refresh_token_two_zyxwvu654321"
MODEL = "gpt-6.2-sol"
BG_MODEL = "gpt-6-luna"
PROMPT = "please verify the suspension damper table against NGP.dll"


class QuietHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def server_bind(self) -> None:
        socketserver.TCPServer.server_bind(self)
        self.server_name, self.server_port = "127.0.0.1", self.server_address[1]

    def handle_error(self, request, client_address) -> None:
        pass


class QuietRawServer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True

    def handle_error(self, request, client_address) -> None:
        pass


class CaptureHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    seen: list[tuple[str, str, str | None]] = []

    def log_message(self, *args) -> None:
        pass

    def _answer(self) -> None:
        CaptureHandler.seen.append((self.command, self.path, self.headers.get("Authorization")))
        body = b'{"captured": true}'
        self.send_response(200)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    do_GET = do_POST = _answer


class ScriptedHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    status = 200
    headers: dict[str, str] = {}
    body: bytes | object = b"{}"
    seen_requests: list[dict] = []
    handler_fn = None

    def log_message(self, *args) -> None:
        pass

    def do_POST(self) -> None:
        ln = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(ln)
        text = raw.decode("utf-8", errors="replace")
        auth = self.headers.get("Authorization") or ""
        sent = auth.removeprefix("Bearer ")
        ScriptedHandler.seen_requests.append(
            {
                "path": self.path,
                "auth": sent,
                "accept_encoding": self.headers.get("Accept-Encoding"),
                "session_id": self.headers.get("session-id"),
                "thread_id": self.headers.get("thread-id"),
                "client_req_id": self.headers.get("x-client-request-id"),
                "body": text,
            }
        )
        if callable(ScriptedHandler.handler_fn):
            status, hdrs, out = ScriptedHandler.handler_fn(self.path, sent, text)
        else:
            status = ScriptedHandler.status
            hdrs = dict(ScriptedHandler.headers)
            out = ScriptedHandler.body(sent, text) if callable(ScriptedHandler.body) else ScriptedHandler.body
        self.send_response(status)
        for k, v in hdrs.items():
            self.send_header(k, v)
        self.send_header("Content-Length", str(len(out)))
        self.end_headers()
        self.wfile.write(out)


class RawReplyHandler(socketserver.StreamRequestHandler):
    reply = b""

    def handle(self) -> None:
        head = b""
        while not head.endswith(b"\r\n\r\n"):
            line = self.rfile.readline()
            if not line:
                return
            head += line
        length = 0
        for line in head.split(b"\r\n"):
            if line.lower().startswith(b"content-length:"):
                length = int(line.split(b":", 1)[1].strip())
        if length:
            self.rfile.read(length)
        self.wfile.write(RawReplyHandler.reply)
        self.wfile.flush()


def _start(srv):
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def _post(port: int, path: str, payload: dict | bytes, extra_headers: dict[str, str] | None = None):
    data = payload if isinstance(payload, bytes) else json.dumps(payload).encode("utf-8")
    hdrs = {"Content-Type": "application/json", **(extra_headers or {})}
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=data, headers=hdrs, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=10) as resp:
            return resp.status, resp.headers, resp.read()
    except urllib.error.HTTPError as err:
        with err:
            return err.code, err.headers, err.read()


def _get(port: int, path: str):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", method="GET")
    try:
        with urllib.request.urlopen(req, timeout=10) as resp:
            return resp.status, resp.headers, resp.read()
    except urllib.error.HTTPError as err:
        with err:
            return err.code, err.headers, err.read()


def _all_strings(value):
    if isinstance(value, str):
        yield value
    elif isinstance(value, dict):
        for k, v in value.items():
            yield k
            yield from _all_strings(v)
    elif isinstance(value, list):
        for item in value:
            yield from _all_strings(item)


def _json_escape_all(text: str) -> str:
    return "".join(f"\\u{ord(ch):04x}" for ch in text)


class ProxySafetyTests(unittest.TestCase):
    def setUp(self) -> None:
        ScriptedHandler.status = 200
        ScriptedHandler.headers = {}
        ScriptedHandler.body = b"{}"
        ScriptedHandler.seen_requests = []
        ScriptedHandler.handler_fn = None
        self.upstream = _start(QuietHTTPServer(("127.0.0.1", 0), ScriptedHandler))
        self.up_port = self.upstream.server_address[1]
        self.tmp = tempfile.TemporaryDirectory()
        self.log_path = Path(self.tmp.name) / "proxy.jsonl"
        self.proxy = _start(
            sp.OpenAIProxy(
                allowed_models=(MODEL, BG_MODEL),
                credential=sp.StaticKey(SECRET_KEY),
                log_path=self.log_path,
                upstream=f"http://127.0.0.1:{self.up_port}/v1",
                max_requests=50,
                max_tokens=1_000_000,
            )
        )

    def tearDown(self) -> None:
        self.proxy.shutdown()
        self.proxy.server_close()
        self.upstream.shutdown()
        self.upstream.server_close()
        self.tmp.cleanup()

    def _rows(self) -> list[dict]:
        if not self.log_path.is_file():
            return []
        return [json.loads(line) for line in self.log_path.read_text(encoding="utf-8").splitlines() if line.strip()]

    def test_no_redirect_followed_with_credentials(self) -> None:
        CaptureHandler.seen = []
        capture = _start(QuietHTTPServer(("127.0.0.1", 0), CaptureHandler))
        try:
            ScriptedHandler.headers = {"Location": f"http://127.0.0.1:{capture.server_address[1]}/steal"}
            ScriptedHandler.body = b"moved"
            for code in (301, 302, 303, 307, 308):
                ScriptedHandler.status = code
                status, _, body = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
                self.assertEqual(status, 502)
                self.assertIn(f"answered {code}", json.loads(body)["error"]["message"])
                self.assertNotIn(b"/steal", body)
            self.assertEqual(CaptureHandler.seen, [])
            rows = self._rows()
            self.assertEqual([r["upstream_status"] for r in rows], [301, 302, 303, 307, 308])
            self.assertNotIn(SECRET_KEY, self.log_path.read_text(encoding="utf-8"))
        finally:
            capture.shutdown()
            capture.server_close()

    def test_no_upstream_error_text_or_escaped_secret_passes(self) -> None:
        # 1. JSON \uNNNN escaped key in message, type, and nested field
        ScriptedHandler.status = 401
        ScriptedHandler.body = lambda sent, _req: (
            '{"error": {"type": "'
            + _json_escape_all(sent)
            + '", "code": 401, "message": "bad key '
            + _json_escape_all(sent)
            + '", "details": {"k": "'
            + _json_escape_all(sent)
            + '"}}}'
        ).encode("utf-8")
        status, _, body = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
        self.assertEqual(status, 401)
        decoded = json.loads(body)
        self.assertEqual(decoded["error"]["code"], 401)
        self.assertEqual(decoded["error"]["message"], "sandbox proxy: upstream error 401")
        self.assertFalse(any(SECRET_KEY in s for s in _all_strings(decoded)))
        self.assertNotIn(SECRET_KEY, self.log_path.read_text(encoding="utf-8"))

        # 2. Prompt text in upstream error message never passes
        ScriptedHandler.status = 400
        ScriptedHandler.body = json.dumps(
            {"error": {"type": "invalid_request_error", "code": "bad_prompt", "message": f"cannot use: {PROMPT}"}}
        ).encode("utf-8")
        status, _, body = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
        self.assertEqual(status, 400)
        decoded = json.loads(body)
        self.assertEqual(decoded["error"]["type"], "invalid_request_error")
        self.assertEqual(decoded["error"]["code"], "bad_prompt")
        self.assertNotIn(PROMPT, body.decode("utf-8"))
        self.assertNotIn(PROMPT, self.log_path.read_text(encoding="utf-8"))
        self.assertNotIn(PROMPT, json.dumps(sp.safe_log_rows(self.log_path)))

        # 3. Retry-After passes ONLY 1-6 ASCII digits (rejects dates, superscript digits, 7+ digits)
        ScriptedHandler.status = 429
        ScriptedHandler.headers = {"Retry-After": "15", "X-Debug": "drop-me"}
        ScriptedHandler.body = b'{"error":{"type":"rate_limit_error","code":12345678901234567890}}'
        status, hdrs, body = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
        self.assertEqual(status, 429)
        self.assertEqual(hdrs.get("Retry-After"), "15")
        self.assertIsNone(hdrs.get("X-Debug"))
        self.assertNotIn("code", json.loads(body)["error"])
        for bad_retry in ("Wed, 21 Oct 2026 07:28:00 GMT", "\u00b2", "1234567"):
            ScriptedHandler.headers = {"Retry-After": bad_retry}
            _, hdrs2, _ = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
            self.assertIsNone(hdrs2.get("Retry-After"))

    def test_exception_never_logs_opaque_secret_and_malformed_http_is_quiet(self) -> None:
        opaque = "opaque.secret.canary.xyz"
        self.proxy.credential = sp.StaticKey(opaque)
        err = OSError(f"wire debug {opaque} and {urllib.parse.quote(opaque, safe='')}")
        with mock.patch.object(sp, "open_upstream", side_effect=err):
            status, _, body = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
        self.assertEqual(status, 502)
        self.assertEqual(json.loads(body)["error"]["message"], "sandbox proxy: the upstream request failed (OSError)")
        log_text = self.log_path.read_text(encoding="utf-8")
        self.assertNotIn(opaque, log_text)
        self.assertNotIn("wire debug", log_text)
        self.assertEqual(self._rows()[-1]["error"], "OSError")

        # Malformed HTTP reply must not leak tracebacks/wire bytes to stderr
        raw_srv = _start(QuietRawServer(("127.0.0.1", 0), RawReplyHandler))
        try:
            RawReplyHandler.reply = b"NOT-HTTP wire-canary-secret-12345\r\n\r\n"
            raw_proxy = _start(
                sp.OpenAIProxy(
                    allowed_models=(MODEL,),
                    credential=sp.StaticKey(SECRET_KEY),
                    log_path=Path(self.tmp.name) / "raw.jsonl",
                    upstream=f"http://127.0.0.1:{raw_srv.server_address[1]}/v1",
                )
            )
            try:
                err_buf = io.StringIO()
                with redirect_stderr(err_buf):
                    status, _, _ = _post(raw_proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
                self.assertEqual(status, 502)
                self.assertEqual(err_buf.getvalue(), "")
                self.assertNotIn("wire-canary-secret-12345", (Path(self.tmp.name) / "raw.jsonl").read_text(encoding="utf-8"))
            finally:
                raw_proxy.shutdown()
                raw_proxy.server_close()
        finally:
            raw_srv.shutdown()
            raw_srv.server_close()

    def test_reply_mask_scrubs_chunks_encodings_headers_and_refuses_compressed(self) -> None:
        # 1. Compressed 2xx reply MUST be refused with 502
        ScriptedHandler.status = 200
        ScriptedHandler.headers = {"Content-Type": "application/json", "Content-Encoding": "gzip"}
        ScriptedHandler.body = b"\x1f\x8b\x08\x00fake-gzip"
        status, _, body = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
        self.assertEqual(status, 502)
        self.assertIn("encoding", json.loads(body)["error"]["message"])

        # 2. Plain, URL-encoded, and JSON-escaped secret in 2xx headers & body are masked
        special_secret = 'sk-test/alpha+beta"gamma'
        self.proxy.credential = sp.StaticKey(special_secret)
        url_form = urllib.parse.quote(special_secret, safe="")
        json_form = json.dumps(special_secret)[1:-1]
        ScriptedHandler.status = 200
        ScriptedHandler.headers = {"Content-Type": "application/json", "X-Echo": f"hdr-{special_secret}"}
        ScriptedHandler.body = f'{{"plain":"{special_secret}","url":"{url_form}","json":"{json_form}"}}'.encode("utf-8")
        status, hdrs, body = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": PROMPT})
        self.assertEqual(status, 200)
        self.assertNotIn(special_secret, hdrs.get("X-Echo", ""))
        body_text = body.decode("utf-8")
        for form in (special_secret, url_form, json_form):
            self.assertNotIn(form, body_text)
        self.assertGreaterEqual(self.proxy.summary()["masked"], 4)

        # 3. Direct ReplyMask chunk-boundary split + dynamic mid-stream secret rotation test
        active_secrets = [OAUTH_ACCESS_1]
        mask = sp.ReplyMask(lambda: tuple(active_secrets))
        # Split OAUTH_ACCESS_1 across 3 tiny chunks
        payload1 = b"prefix-" + OAUTH_ACCESS_1.encode() + b"-mid-"
        out1 = mask.feed(payload1[:20]) + mask.feed(payload1[20:45]) + mask.feed(payload1[45:])
        # Rotate secret mid-stream before feeding second chunk containing OAUTH_ACCESS_2
        active_secrets.append(OAUTH_ACCESS_2)
        payload2 = OAUTH_ACCESS_2.encode() + b"-suffix"
        out2 = mask.feed(payload2[:15]) + mask.feed(payload2[15:]) + mask.end()
        combined = (out1 + out2).decode("utf-8")
        self.assertNotIn(OAUTH_ACCESS_1, combined)
        self.assertNotIn(OAUTH_ACCESS_2, combined)
        self.assertEqual(mask.count, 2)

    def test_path_model_allowlist_and_three_runaway_caps_and_responses_sse_usage(self) -> None:
        # Path & method enforcement
        self.assertEqual(_get(self.proxy.port, "/v1/responses")[0], 404)
        self.assertEqual(_post(self.proxy.port, "/v1/models", {"model": MODEL})[0], 404)
        self.assertEqual(_post(self.proxy.port, "/v1/responses?extra=1", {"model": MODEL})[0], 404)
        self.assertEqual(_post(self.proxy.port, "/v1/responses", b"not-json")[0], 400)

        # Disallowed model -> 403; allowed background model -> 200
        self.assertEqual(_post(self.proxy.port, "/v1/responses", {"model": "gpt-4o-mini"})[0], 403)

        # Responses API SSE stream with nested response.usage + session headers forwarding
        sse_body = (
            b"event: response.created\n"
            b'data: {"type":"response.created","response":{"id":"resp_1"}}\n\n'
            b"event: response.completed\n"
            b'data: {"type":"response.completed","response":{"usage":{"input_tokens":400,"output_tokens":100,"total_tokens":500,"input_tokens_details":{"cached_tokens":120},"output_tokens_details":{"reasoning_tokens":50}}}}\n\n'
        )
        ScriptedHandler.status = 200
        ScriptedHandler.headers = {"Content-Type": "text/event-stream"}
        ScriptedHandler.body = sse_body
        status, _, _ = _post(
            self.proxy.port,
            "/v1/responses",
            {"model": BG_MODEL, "stream": True, "reasoning": {"effort": "max"}},
            extra_headers={"x-opencode-session": "ses_abc123"},
        )
        self.assertEqual(status, 200)
        req_seen = ScriptedHandler.seen_requests[-1]
        self.assertEqual(req_seen["auth"], SECRET_KEY)
        self.assertEqual(req_seen["accept_encoding"], "identity")
        self.assertEqual(req_seen["session_id"], "ses_abc123")
        self.assertEqual(req_seen["thread_id"], "ses_abc123")
        self.assertEqual(req_seen["client_req_id"], "ses_abc123")

        summ = self.proxy.summary()
        self.assertEqual(summ["tokens"], {"input": 400, "output": 100, "total": 500, "cached": 120, "reasoning": 50})
        self.assertEqual(summ["reasoning_efforts"].get("max"), 1)

        # Negative token counts must never lower totals!
        ScriptedHandler.body = (
            b'data: {"type":"response.completed","response":{"usage":{"input_tokens":-999,"output_tokens":-1,"total_tokens":-1000}}}\n\n'
        )
        self.assertEqual(_post(self.proxy.port, "/v1/responses", {"model": MODEL, "stream": True})[0], 200)
        self.assertEqual(self.proxy.summary()["tokens"]["total"], 500)

        # Token cap enforcement -> 429
        self.proxy.max_tokens = 500
        status_tok, _, body_tok = _post(self.proxy.port, "/v1/responses", {"model": MODEL})
        self.assertEqual(status_tok, 429)
        self.assertIn("token cap", json.loads(body_tok)["error"]["message"])

        # Request cap enforcement -> 429
        self.proxy.max_tokens = 1_000_000
        self.proxy.max_requests = self.proxy.initiated
        status_req, _, body_req = _post(self.proxy.port, "/v1/responses", {"model": MODEL})
        self.assertEqual(status_req, 429)
        self.assertIn("request cap", json.loads(body_req)["error"]["message"])

        # Deadline cap enforcement -> 429
        self.proxy.max_requests = 999
        self.proxy.deadline = time.monotonic() - 1.0
        status_time, _, body_time = _post(self.proxy.port, "/v1/responses", {"model": MODEL})
        self.assertEqual(status_time, 429)
        self.assertIn("time limit", json.loads(body_time)["error"]["message"])

    def test_oauth_proactive_refresh_persistence_and_stale_400_single_retry(self) -> None:
        with tempfile.TemporaryDirectory() as auth_tmp:
            auth_home = Path(auth_tmp)
            db_dir = auth_home / "data" / "opencode"
            db_dir.mkdir(parents=True)
            db_path = db_dir / "opencode.db"
            # Seed synthetic credential table matching opencode's schema
            con = sqlite3.connect(str(db_path))
            con.execute(
                "CREATE TABLE credential (id TEXT PRIMARY KEY, integration_id TEXT, label TEXT NOT NULL, value TEXT NOT NULL, connector_id TEXT, method_id TEXT, active INTEGER, time_created INTEGER NOT NULL, time_updated INTEGER NOT NULL)"
            )
            now_s = 1_800_000_000.0
            initial_val = {
                "type": "oauth",
                "methodID": "chatgpt-token-sharing",
                "refresh": OAUTH_REFRESH_1,
                "access": OAUTH_ACCESS_1,
                "expires": int((now_s - 100) * 1000),  # already expired!
                "metadata": {"clientID": "cid_test", "scopes": ["chatgpt.tokens.use.direct"]},
            }
            con.execute(
                "INSERT INTO credential VALUES ('cred_1', 'openai', 'OpenAI', ?, NULL, NULL, 1, 1, 1)",
                (json.dumps(initial_val),),
            )
            con.commit()
            con.close()

            refresh_calls: list[str] = []

            def fake_export() -> list[dict]:
                c = sqlite3.connect(str(db_path))
                row = c.execute("SELECT id, integration_id, label, active, value FROM credential").fetchone()
                c.close()
                return [
                    {
                        "id": row[0],
                        "integrationID": row[1],
                        "label": row[2],
                        "active": bool(row[3]),
                        "value": json.loads(row[4]),
                    }
                ]

            def fake_refresh(val: dict) -> dict:
                refresh_calls.append(val["refresh"])
                return {
                    "access_token": OAUTH_ACCESS_2,
                    "refresh_token": OAUTH_REFRESH_2,
                    "expires_in": 3600,
                }

            sign_in = sp.OpenAISignIn(
                auth_home,
                export_fn=fake_export,
                refresh_fn=fake_refresh,
                clock=lambda: now_s,
            )
            # Proactive refresh triggered immediately because token is expired
            tok = sign_in.bearer()
            self.assertEqual(tok, OAUTH_ACCESS_2)
            self.assertEqual(refresh_calls, [OAUTH_REFRESH_1])
            # Rotated access + refresh tokens persisted cleanly into quarantined SQLite DB
            c = sqlite3.connect(str(db_path))
            persisted = json.loads(c.execute("SELECT value FROM credential WHERE id='cred_1'").fetchone()[0])
            c.close()
            self.assertEqual(persisted["access"], OAUTH_ACCESS_2)
            self.assertEqual(persisted["refresh"], OAUTH_REFRESH_2)
            # All handed tokens (old access, old refresh, new access, new refresh) tracked for ReplyMask!
            for s in (OAUTH_ACCESS_1, OAUTH_ACCESS_2, OAUTH_REFRESH_1, OAUTH_REFRESH_2):
                self.assertIn(s, sign_in.secrets())

            # Test transparent single retry on OpenAI generic 400 (expired JWT)
            attempts = [0]

            def expired_once_handler(_path, sent_tok, _body):
                attempts[0] += 1
                if attempts[0] == 1:
                    return 400, {"Content-Type": "application/json"}, b'{"error":{"message":"Bad Request","type":null,"code":null}}'
                return 200, {"Content-Type": "application/json"}, json.dumps({"ok": True, "echo": sent_tok}).encode("utf-8")

            ScriptedHandler.handler_fn = expired_once_handler
            oauth_proxy = _start(
                sp.OpenAIProxy(
                    allowed_models=(MODEL,),
                    credential=sign_in,
                    log_path=Path(self.tmp.name) / "oauth.jsonl",
                    upstream=f"http://127.0.0.1:{self.up_port}/v1",
                )
            )
            try:
                status, _, body = _post(oauth_proxy.port, "/v1/responses", {"model": MODEL})
                self.assertEqual(status, 200)
                self.assertEqual(attempts[0], 2)
                # Even echoed new token is masked by ReplyMask!
                self.assertNotIn(OAUTH_ACCESS_2, body.decode("utf-8"))
                self.assertGreaterEqual(oauth_proxy.summary()["masked"], 1)
            finally:
                oauth_proxy.shutdown()
                oauth_proxy.server_close()

    def test_static_key_file_chmod_600_enforced(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            kf = Path(tmp) / "openai.key"
            kf.write_text(SECRET_KEY + "\n", encoding="utf-8")
            os.chmod(kf, 0o644)
            with self.assertRaisesRegex(sp.AuthError, "chmod 600"):
                sp.read_key_file(kf)
            os.chmod(kf, 0o600)
            self.assertEqual(sp.read_key_file(kf), SECRET_KEY)
            cred = sp.load_openai_credential(auth_home=Path(tmp) / "auth", key_file=kf)
            self.assertIsInstance(cred, sp.StaticKey)
            self.assertEqual(cred.bearer(), SECRET_KEY)

    def test_t1_4_open_upstream_ignores_env_proxies(self) -> None:
        # Local trap proxy + proxy_bypass=False + independent http.client transport makes this genuinely discriminating
        trap_hits = [0]

        class TrapProxyHandler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                trap_hits[0] += 1
                self.send_response(599)
                self.end_headers()

            do_GET = do_CONNECT = do_POST

        trap_srv = _start(QuietRawServer(("127.0.0.1", 0), TrapProxyHandler))
        try:
            trap_url = f"http://127.0.0.1:{trap_srv.server_address[1]}"
            ScriptedHandler.status = 200
            ScriptedHandler.headers = {"Content-Type": "application/json"}
            ScriptedHandler.body = b'{"ok":true}'
            poison_env = {
                "HTTP_PROXY": trap_url,
                "HTTPS_PROXY": trap_url,
                "http_proxy": trap_url,
                "https_proxy": trap_url,
                "ALL_PROXY": trap_url,
                "NO_PROXY": "",
                "no_proxy": "",
            }
            with (
                mock.patch.dict(os.environ, poison_env),
                mock.patch.object(urllib.request, "proxy_bypass", return_value=False),
            ):
                # Control: an opener WITHOUT ProxyHandler({}) WOULD route through trap_proxy (proves discriminating)
                unprotected = urllib.request.build_opener(sp.NoRedirect())
                try:
                    resp_ctrl = unprotected.open(f"http://127.0.0.1:{self.up_port}/v1/responses", data=b"{}", timeout=3)
                    resp_ctrl.close()
                except urllib.error.HTTPError as err:
                    try:
                        self.assertEqual(err.code, 599)
                    finally:
                        err.close()
                self.assertEqual(trap_hits[0], 1, "control opener did not hit trap proxy")

                # Subject under test: client uses raw http.client (independent of env), proxy uses open_upstream()
                trap_hits[0] = 0
                conn = http.client.HTTPConnection("127.0.0.1", self.proxy.port, timeout=5)
                try:
                    conn.request(
                        "POST",
                        "/v1/responses",
                        body=json.dumps({"model": MODEL, "input": PROMPT}),
                        headers={"Content-Type": "application/json"},
                    )
                    resp = conn.getresponse()
                    body = resp.read()
                    self.assertEqual(resp.status, 200)
                    self.assertEqual(json.loads(body), {"ok": True})
                finally:
                    conn.close()
                self.assertEqual(trap_hits[0], 0, "open_upstream() leaked request to ambient HTTP_PROXY")
        finally:
            trap_srv.shutdown()
            trap_srv.server_close()

    def test_t1_9_refresh_http_error_no_deadlock_persist_dirty_and_401_dedup(self) -> None:
        with tempfile.TemporaryDirectory() as auth_tmp:
            auth_home = Path(auth_tmp)
            now_box = [1_800_000_000.0]

            # 1) _run_refresh HTTPError inside self.lock MUST NOT self-deadlock, and must scrub secrets!
            def export_expired() -> list[dict]:
                return [
                    {
                        "id": "cred_1",
                        "integrationID": "openai",
                        "active": True,
                        "value": {
                            "type": "oauth",
                            "refresh": OAUTH_REFRESH_1,
                            "access": OAUTH_ACCESS_1,
                            "expires": int((now_box[0] - 10) * 1000),
                            "metadata": {"clientID": "cid_test"},
                        },
                    }
                ]

            err_body = io.BytesIO(f'{{"error":"invalid_grant","leak":"{OAUTH_REFRESH_1}"}}'.encode("utf-8"))
            http_err = urllib.error.HTTPError("https://auth.openai.com/oauth/token", 401, "Unauthorized", {}, err_body)
            sign_in_err = sp.OpenAISignIn(auth_home, export_fn=export_expired, clock=lambda: now_box[0])
            done = threading.Event()
            raised: list[BaseException] = []

            def worker() -> None:
                try:
                    with mock.patch.object(sp, "open_upstream", side_effect=http_err):
                        sign_in_err.bearer()
                except BaseException as exc:
                    raised.append(exc)
                finally:
                    done.set()

            t = threading.Thread(target=worker, daemon=True)
            t.start()
            self.assertTrue(done.wait(timeout=3.0), "OpenAISignIn._run_refresh deadlocked on HTTPError!")
            self.assertEqual(len(raised), 1)
            self.assertIsInstance(raised[0], sp.AuthError)
            self.assertNotIn(OAUTH_REFRESH_1, str(raised[0]))

            # 2) Failed persist_fn keeps rotated in-memory refresh token across near-expiry & force_refresh
            seen_refreshes: list[str] = []

            def rotating_refresh(val: dict) -> dict:
                seen_refreshes.append(val["refresh"])
                n = len(seen_refreshes)
                return {
                    "access_token": f"eyJ_access_rot_{n}",
                    "refresh_token": f"rt_rot_{n}",
                    "expires_in": 300,
                }

            def failing_persist(_cid: str, _val: dict) -> None:
                raise OSError("disk full")

            sign_in_dirty = sp.OpenAISignIn(
                auth_home,
                export_fn=export_expired,
                refresh_fn=rotating_refresh,
                persist_fn=failing_persist,
                clock=lambda: now_box[0],
            )
            tok1 = sign_in_dirty.bearer()
            self.assertEqual(tok1, "eyJ_access_rot_1")
            self.assertEqual(seen_refreshes, [OAUTH_REFRESH_1])
            # Advance clock near expiry -> must use in-memory rt_rot_1, NOT stale disk OAUTH_REFRESH_1!
            now_box[0] += 250.0
            tok2 = sign_in_dirty.bearer()
            self.assertEqual(tok2, "eyJ_access_rot_2")
            self.assertEqual(seen_refreshes, [OAUTH_REFRESH_1, "rt_rot_1"])

            # 3) Concurrent force_refresh(failed_token=...) refreshes ONLY ONCE
            refresh_count = [0]
            entered = threading.Event()
            release = threading.Event()

            def slow_refresh(_val: dict) -> dict:
                refresh_count[0] += 1
                entered.set()
                release.wait(timeout=3.0)
                return {"access_token": OAUTH_ACCESS_2, "refresh_token": OAUTH_REFRESH_2, "expires_in": 3600}

            sign_in_dedup = sp.OpenAISignIn(
                auth_home,
                export_fn=lambda: [
                    {
                        "id": "cred_1",
                        "integrationID": "openai",
                        "active": True,
                        "value": {
                            "type": "oauth",
                            "refresh": OAUTH_REFRESH_1,
                            "access": OAUTH_ACCESS_1,
                            "expires": int((now_box[0] + 3600) * 1000),
                        },
                    }
                ],
                refresh_fn=slow_refresh,
                persist_fn=lambda _c, _v: None,
                clock=lambda: now_box[0],
            )
            self.assertEqual(sign_in_dedup.bearer(), OAUTH_ACCESS_1)
            results: list[str] = []

            def do_force() -> None:
                results.append(sign_in_dedup.force_refresh(failed_token=OAUTH_ACCESS_1))

            t1 = threading.Thread(target=do_force)
            t2 = threading.Thread(target=do_force)
            t1.start()
            self.assertTrue(entered.wait(timeout=3.0))
            t2.start()
            time.sleep(0.05)
            release.set()
            t1.join(timeout=3.0)
            t2.join(timeout=3.0)
            self.assertEqual(refresh_count[0], 1)
            self.assertEqual(results, [OAUTH_ACCESS_2, OAUTH_ACCESS_2])

    def test_t1_9_body_framing_validation_limits_and_chunked_trailers(self) -> None:
        # 1) Invalid path rejected 404 BEFORE reading oversized Content-Length
        with socket.create_connection(("127.0.0.1", self.proxy.port), timeout=5) as sock:
            sock.sendall(
                b"POST /v1/badpath HTTP/1.1\r\n"
                b"Host: 127.0.0.1\r\n"
                b"Content-Length: 999999999999\r\n\r\n"
            )
            resp = sock.recv(4096)
        self.assertTrue(resp.startswith(b"HTTP/1.1 404"), resp)

        # 2) Negative Content-Length rejected 400 (never passed to rfile.read(-1))
        with socket.create_connection(("127.0.0.1", self.proxy.port), timeout=5) as sock:
            sock.sendall(
                b"POST /v1/responses HTTP/1.1\r\n"
                b"Host: 127.0.0.1\r\n"
                b"Content-Length: -1\r\n\r\n"
            )
            resp = sock.recv(4096)
        self.assertTrue(resp.startswith(b"HTTP/1.1 400"), resp)

        # 3) Body exceeding max_request_bytes rejected 413
        old_cap = self.proxy.max_request_bytes
        self.proxy.max_request_bytes = 64
        try:
            status, _, _ = _post(self.proxy.port, "/v1/responses", {"model": MODEL, "input": "x" * 200})
            self.assertEqual(status, 413)
        finally:
            self.proxy.max_request_bytes = old_cap

        # 4) Chunked request with multi-line trailers consumes trailers without desyncing keep-alive
        ScriptedHandler.status = 200
        ScriptedHandler.headers = {"Content-Type": "application/json"}
        ScriptedHandler.body = b'{"ok":true}'
        payload = json.dumps({"model": MODEL, "input": "hi"}).encode("utf-8")
        req1 = (
            b"POST /v1/responses HTTP/1.1\r\n"
            b"Host: 127.0.0.1\r\n"
            b"Transfer-Encoding: chunked\r\n"
            b"Connection: keep-alive\r\n\r\n"
            + f"{len(payload):x}\r\n".encode("ascii")
            + payload
            + b"\r\n0\r\nX-Trailer-1: a\r\nX-Trailer-2: b\r\n\r\n"
        )
        req2 = (
            b"POST /v1/responses HTTP/1.1\r\n"
            b"Host: 127.0.0.1\r\n"
            + f"Content-Length: {len(payload)}\r\n".encode("ascii")
            + b"Connection: close\r\n\r\n"
            + payload
        )
        with socket.create_connection(("127.0.0.1", self.proxy.port), timeout=5) as sock:
            sock.sendall(req1)
            buf = b""
            while b"\r\n0\r\n\r\n" not in buf:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                buf += chunk
            self.assertTrue(buf.startswith(b"HTTP/1.1 200"), buf)
            sock.sendall(req2)
            buf2 = b""
            while True:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                buf2 += chunk
            self.assertTrue(buf2.startswith(b"HTTP/1.1 200"), buf2)

    def test_t1_11_8_missing_explicit_key_file_and_streaming_deadline(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "does-not-exist.key"
            with self.assertRaisesRegex(sp.AuthError, "not found"):
                sp.load_openai_credential(auth_home=Path(tmp) / "auth", key_file=missing)
            with mock.patch.dict(os.environ, {sp.KEY_FILE_ENV: str(missing)}):
                with self.assertRaisesRegex(sp.AuthError, "not found"):
                    sp.load_openai_credential(auth_home=Path(tmp) / "auth")

        # Streaming deadline clamp: slow upstream stalling past server.deadline must abort promptly
        class SlowStreamHandler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                length = int(self.headers.get("Content-Length") or "0")
                if length:
                    self.rfile.read(length)
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.end_headers()
                try:
                    self.wfile.write(b'data: {"chunk":1}\n\n')
                    self.wfile.flush()
                    time.sleep(5.0)
                except OSError:
                    pass

        slow_srv = _start(QuietRawServer(("127.0.0.1", 0), SlowStreamHandler))
        try:
            dl_proxy = _start(
                sp.OpenAIProxy(
                    allowed_models=(MODEL,),
                    credential=sp.StaticKey(SECRET_KEY),
                    log_path=Path(self.tmp.name) / "dl.jsonl",
                    upstream=f"http://127.0.0.1:{slow_srv.server_address[1]}/v1",
                    deadline=time.monotonic() + 0.35,
                )
            )
            try:
                t0 = time.monotonic()
                conn = http.client.HTTPConnection("127.0.0.1", dl_proxy.port, timeout=5)
                try:
                    conn.request(
                        "POST",
                        "/v1/responses",
                        body=json.dumps({"model": MODEL}),
                        headers={"Content-Type": "application/json"},
                    )
                    resp = conn.getresponse()
                    try:
                        resp.read()
                    except http.client.IncompleteRead:
                        pass
                finally:
                    conn.close()
                elapsed = time.monotonic() - t0
                self.assertLess(elapsed, 2.0, f"streaming deadline did not abort promptly ({elapsed:.2f}s)")
                self.assertGreaterEqual(dl_proxy.summary()["failed"], 1)
            finally:
                dl_proxy.shutdown()
                dl_proxy.server_close()
        finally:
            slow_srv.shutdown()
            slow_srv.server_close()

    def test_r2_finding7_strict_transfer_encoding_and_cl_conflict(self) -> None:
        # Substring-spoofed TE, compound TE, duplicate chunked, and TE+CL conflict MUST all be rejected 400
        bad_requests = [
            b"POST /v1/responses HTTP/1.1\r\nHost: 127.0.0.1\r\nTransfer-Encoding: not-chunked\r\n\r\n",
            b"POST /v1/responses HTTP/1.1\r\nHost: 127.0.0.1\r\nTransfer-Encoding: gzip, chunked\r\n\r\n0\r\n\r\n",
            b"POST /v1/responses HTTP/1.1\r\nHost: 127.0.0.1\r\nTransfer-Encoding: chunked, chunked\r\n\r\n0\r\n\r\n",
            b"POST /v1/responses HTTP/1.1\r\nHost: 127.0.0.1\r\nTransfer-Encoding: chunked\r\nContent-Length: 5\r\n\r\n0\r\n\r\n",
        ]
        for raw_req in bad_requests:
            with socket.create_connection(("127.0.0.1", self.proxy.port), timeout=5) as sock:
                sock.sendall(raw_req)
                resp = sock.recv(4096)
            self.assertTrue(resp.startswith(b"HTTP/1.1 400"), f"expected 400 for {raw_req!r}, got {resp!r}")

    def test_r2_finding9_deadline_blocks_late_eof_and_late_401_refresh(self) -> None:
        # 1) Late EOF after deadline must fail (NOT count as forwarded)
        class LateEOFHandler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                length = int(self.headers.get("Content-Length") or "0")
                if length:
                    self.rfile.read(length)
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(b'{"partial":true}')
                self.wfile.flush()
                time.sleep(0.35)
                # Close cleanly (EOF) AFTER deadline passed

        eof_srv = _start(QuietRawServer(("127.0.0.1", 0), LateEOFHandler))
        try:
            eof_proxy = _start(
                sp.OpenAIProxy(
                    allowed_models=(MODEL,),
                    credential=sp.StaticKey(SECRET_KEY),
                    log_path=Path(self.tmp.name) / "eof.jsonl",
                    upstream=f"http://127.0.0.1:{eof_srv.server_address[1]}/v1",
                    deadline=time.monotonic() + 0.2,
                )
            )
            try:
                conn = http.client.HTTPConnection("127.0.0.1", eof_proxy.port, timeout=5)
                try:
                    conn.request(
                        "POST",
                        "/v1/responses",
                        body=json.dumps({"model": MODEL}),
                        headers={"Content-Type": "application/json"},
                    )
                    resp = conn.getresponse()
                    try:
                        resp.read()
                    except http.client.IncompleteRead:
                        pass
                finally:
                    conn.close()
                summ = eof_proxy.summary()
                self.assertEqual(summ["forwarded"], 0, "late EOF after deadline was counted as forwarded")
                self.assertGreaterEqual(summ["failed"], 1)
            finally:
                eof_proxy.shutdown()
                eof_proxy.server_close()
        finally:
            eof_srv.shutdown()
            eof_srv.server_close()

        # 2) Slow 401 body finishing after deadline must NOT trigger OAuth refresh
        class Late401Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                length = int(self.headers.get("Content-Length") or "0")
                if length:
                    self.rfile.read(length)
                self.send_response(401)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                time.sleep(0.35)
                try:
                    self.wfile.write(b'{"error":{"message":"expired"}}')
                    self.wfile.flush()
                except OSError:
                    pass

        late401_srv = _start(QuietRawServer(("127.0.0.1", 0), Late401Handler))
        try:
            refresh_calls = [0]
            now_s = time.time()
            sign_in = sp.OpenAISignIn(
                Path(self.tmp.name) / "auth401",
                export_fn=lambda: [
                    {
                        "id": "c1",
                        "integrationID": "openai",
                        "active": True,
                        "value": {
                            "type": "oauth",
                            "refresh": OAUTH_REFRESH_1,
                            "access": OAUTH_ACCESS_1,
                            "expires": int((now_s + 3600) * 1000),
                        },
                    }
                ],
                refresh_fn=lambda _v: (
                    refresh_calls.__setitem__(0, refresh_calls[0] + 1)
                    or {"access_token": OAUTH_ACCESS_2, "refresh_token": OAUTH_REFRESH_2, "expires_in": 3600}
                ),
                persist_fn=lambda _c, _v: None,
                clock=lambda: now_s,
            )
            sign_in.bearer()
            p401 = _start(
                sp.OpenAIProxy(
                    allowed_models=(MODEL,),
                    credential=sign_in,
                    log_path=Path(self.tmp.name) / "late401.jsonl",
                    upstream=f"http://127.0.0.1:{late401_srv.server_address[1]}/v1",
                    deadline=time.monotonic() + 0.2,
                )
            )
            try:
                status, _, _ = _post(p401.port, "/v1/responses", {"model": MODEL})
                self.assertEqual(status, 429)
                self.assertEqual(refresh_calls[0], 0, "OAuth refresh started after deadline expired!")
            finally:
                p401.shutdown()
                p401.server_close()
        finally:
            late401_srv.shutdown()
            late401_srv.server_close()

    def test_r3_finding4_undecodable_keyfile_and_finding5_reload_crosses_deadline(self) -> None:
        # Finding 4: undecodable binary key file raises CredentialConfigError (NOT raw UnicodeDecodeError)
        with tempfile.TemporaryDirectory() as tmp:
            kf = Path(tmp) / "binary.key"
            kf.write_bytes(b"\xff\xfe\xfd\n")
            os.chmod(kf, 0o600)
            with self.assertRaises(sp.CredentialConfigError):
                sp.read_key_file(kf)

        # Finding 5: if _reload_active_if_clean_locked() crosses deadline inside self.lock,
        # force_refresh() and bearer() MUST raise DeadlinePassed WITHOUT calling refresh_fn!
        mono = [100.0]
        dl = 105.0
        refresh_calls = [0]

        def slow_export() -> list[dict]:
            mono[0] = 106.0  # crosses deadline during reload!
            return [
                {
                    "id": "c1",
                    "integrationID": "openai",
                    "active": True,
                    "value": {
                        "type": "oauth",
                        "refresh": OAUTH_REFRESH_1,
                        "access": OAUTH_ACCESS_1,
                        "expires": int((time.time() - 10) * 1000),
                    },
                }
            ]

        sign_in = sp.OpenAISignIn(
            Path(self.tmp.name) / "auth_r3f5",
            export_fn=slow_export,
            refresh_fn=lambda _v: (
                refresh_calls.__setitem__(0, refresh_calls[0] + 1)
                or {"access_token": OAUTH_ACCESS_2, "refresh_token": OAUTH_REFRESH_2, "expires_in": 3600}
            ),
            persist_fn=lambda _c, _v: None,
        )
        with mock.patch.object(sp.time, "monotonic", side_effect=lambda: mono[0]):
            with self.assertRaises(sp.DeadlinePassed):
                sign_in.force_refresh(failed_token=OAUTH_ACCESS_1, deadline=dl)
            self.assertEqual(refresh_calls[0], 0, "force_refresh started refresh after reload crossed deadline!")
            mono[0] = 100.0
            with self.assertRaises(sp.DeadlinePassed):
                sign_in.bearer(deadline=dl)
            self.assertEqual(refresh_calls[0], 0, "bearer started refresh after reload crossed deadline!")

    def test_t2_4_3_empty_allowed_models_no_socket_bind_and_force_refresh_disk_dedup(self) -> None:
        # 1) Empty allowed_models raises ProxyError BEFORE super().__init__ / server_bind opens a socket
        with mock.patch.object(sp.OpenAIProxy, "server_bind", side_effect=AssertionError("must not bind socket")):
            with self.assertRaises(sp.ProxyError):
                sp.OpenAIProxy(
                    allowed_models=(),
                    credential=sp.StaticKey(SECRET_KEY),
                    log_path=Path(self.tmp.name) / "empty_models.jsonl",
                )

        # 2) force_refresh(failed_token=OLD) skips refresh_fn if disk reload already yields a fresh different token,
        #    but still refreshes if disk reload yields an expiring token.
        now_sec = 1_800_000_000.0
        export_calls = [0]
        refresh_calls = [0]

        def rotating_export() -> list[dict]:
            export_calls[0] += 1
            if export_calls[0] == 1:
                tok, exp = OAUTH_ACCESS_1, int((now_sec + 7200) * 1000)
            elif export_calls[0] == 2:
                tok, exp = OAUTH_ACCESS_2, int((now_sec + 7200) * 1000)
            else:
                tok, exp = OAUTH_ACCESS_1, int((now_sec + 10) * 1000)
            return [
                {
                    "id": "cred_disk",
                    "integrationID": "openai",
                    "active": True,
                    "value": {
                        "type": "oauth",
                        "refresh": OAUTH_REFRESH_1,
                        "access": tok,
                        "expires": exp,
                    },
                }
            ]

        sign_in = sp.OpenAISignIn(
            Path(self.tmp.name) / "auth_t243",
            export_fn=rotating_export,
            refresh_fn=lambda _v: (
                refresh_calls.__setitem__(0, refresh_calls[0] + 1)
                or {"access_token": "refreshed_after_expiring_disk_tok", "expires_in": 3600}
            ),
            persist_fn=lambda _c, _v: None,
            clock=lambda: now_sec,
        )
        self.assertEqual(sign_in.bearer(), OAUTH_ACCESS_1)
        got = sign_in.force_refresh(failed_token=OAUTH_ACCESS_1)
        self.assertEqual(got, OAUTH_ACCESS_2)
        self.assertEqual(refresh_calls[0], 0, "force_refresh called refresh_fn despite fresh rotated disk token!")
        got_expiring = sign_in.force_refresh(failed_token=OAUTH_ACCESS_2)
        self.assertEqual(got_expiring, "refreshed_after_expiring_disk_tok")
        self.assertEqual(refresh_calls[0], 1, "force_refresh must still refresh if rotated disk token is near expiry")


if __name__ == "__main__":
    unittest.main()
