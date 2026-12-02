#!/usr/bin/env python3
"""Out-of-sandbox OpenAI credential proxy, ReplyMask secret scrubber, and runaway caps.

Ported from NBA 2K14's `review_sandbox.py` proxy safety model and adapted to RSF RBR's
primary OpenAI OAuth (`chatgpt-token-sharing`) and optional private API-key file flow:
  - Runs strictly OUTSIDE macOS Seatbelt on `127.0.0.1:<ephemeral_port>`.
  - Holds real OAuth / API credentials strictly in memory (exported from quarantined
    `out/opencode-sandbox/auth/` or a `chmod 600` key file; never exposed to sandboxed
    processes, environment variables, error replies, or logs).
  - Enforces exact method/path allowlist (`POST /v1/responses`), exact model allowlist
    (requested model + OpenCode title model), and 3 runaway caps (request count, total
    tokens, and monotonic wall-clock deadline).
  - Never follows upstream 3xx redirects with credentials (`NoRedirect` -> 502).
  - Never passes upstream non-2xx error text to the sandboxed server or logs (only
    verified identifier fields `type`/`code`/`status` and ASCII-digit `Retry-After`).
  - Refuses compressed/unreadable 2xx success replies (`Accept-Encoding: identity`,
    `readable()` check -> 502) and streams all 2xx headers & body chunks through
    `ReplyMask` (plain, URL-encoded, and JSON-escaped spellings across chunk boundaries
    with dynamic secret-history refresh).
  - Proactively refreshes expiring `chatgpt-token-sharing` OAuth tokens via
    `https://auth.openai.com/api/accounts/oauth/token` and persists rotated tokens back
    into quarantined `AUTH_HOME/data/opencode/opencode.db` under an advisory file lock.
"""

from __future__ import annotations

import datetime as dt
import fcntl
import json
import os
import re
import socketserver
import sqlite3
import ssl
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable

PLACEHOLDER_KEY = "sandbox-placeholder-the-proxy-holds-the-key"
OPENAI_UPSTREAM = "https://api.openai.com/v1"
OPENAI_TOKEN_URL = "https://auth.openai.com/api/accounts/oauth/token"
OPENAI_PREFIX = "/v1"
OPENAI_RESPONSES_ENDPOINT = "/v1/responses"
DEFAULT_BACKGROUND_MODEL = "gpt-6-luna"
DEFAULT_USER_AGENT = "opencode/latest/2.4.2/cli"

DEFAULT_MAX_REQUESTS = 2000
DEFAULT_MAX_TOKENS = 200_000_000
DEFAULT_MAX_HOURS = 3.0

SIGN_IN_MARGIN = 600.0  # renew OAuth token when within 10 minutes of expiry
SIGN_IN_TIMEOUT = 60.0
UPSTREAM_TIMEOUT = 900.0
ERROR_BODY_CAP = 1_048_576
DEFAULT_MAX_REQUEST_BYTES = 32 * 1024 * 1024
MAX_CHUNK_TRAILER_LINES = 64
MAX_CHUNK_TRAILER_BYTES = 65_536
DEFAULT_KEY_FILE = Path.home() / ".config" / "rbr-review" / "openai.key"
KEY_FILE_ENV = "RBR_SANDBOX_OPENAI_KEY_FILE"

HOP_HEADERS = frozenset({
    "host",
    "content-length",
    "connection",
    "transfer-encoding",
    "keep-alive",
    "proxy-connection",
    "te",
    "upgrade",
    "authorization",
    "x-api-key",
    "accept-encoding",
})

SAFE_FORWARD_HEADERS = (
    "x-opencode-client",
    "x-opencode-project",
    "x-opencode-session",
    "x-opencode-session-id",
    "x-session-affinity",
    "x-session-id",
)

CREDENTIAL = re.compile(
    r"(?i)\b(?:bearer|basic|token)\s+[A-Za-z0-9._~+/=-]{8,}"
    r"|\b(?:sk|pk|rk|ak|tr|or|key|tok|sess)[-_][A-Za-z0-9._~+/=-]{8,}"
    r"|[A-Za-z0-9_+=-]{32,}"
)
IDENTIFIER = re.compile(r"[A-Za-z][A-Za-z0-9_.:-]{0,63}")
LINE_END = re.compile(rb"\r\n|\r|\n")

USAGE_NUMBERS = frozenset({
    "prompt_tokens",
    "completion_tokens",
    "total_tokens",
    "input_tokens",
    "output_tokens",
    "cache_read_input_tokens",
    "cache_creation_input_tokens",
    "cost",
})
USAGE_FLAGS = frozenset({"usage_estimated"})
USAGE_DETAILS: dict[str, frozenset[str]] = {
    "prompt_tokens_details": frozenset({"cached_tokens", "cache_write_tokens", "audio_tokens"}),
    "completion_tokens_details": frozenset({
        "reasoning_tokens",
        "audio_tokens",
        "accepted_prediction_tokens",
        "rejected_prediction_tokens",
    }),
    "input_tokens_details": frozenset({"cached_tokens", "audio_tokens"}),
    "output_tokens_details": frozenset({"reasoning_tokens", "audio_tokens"}),
}

LOG_FIELDS = (
    "time",
    "method",
    "path",
    "model",
    "status",
    "upstream_status",
    "stream",
    "request_bytes",
    "response_bytes",
    "seconds",
    "refused",
    "error",
    "where",
    "close_error",
    "reasoning_effort",
    "masked",
    "retried_refresh",
)


class ProxyError(Exception):
    pass


class AuthError(ProxyError):
    """Credential missing, expired, or revoked (formatted so review_bridge classifies auth_expired)."""


class CredentialConfigError(AuthError):
    """Explicit key-file configuration/permission/missing error (distinct from expired OAuth sign-in)."""


class DeadlinePassed(ProxyError):
    """Run's monotonic deadline passed between request admission and upstream dispatch."""


class BodyError(ProxyError):
    """Malformed, negative-length, or oversized HTTP request body."""

    def __init__(self, status: int, reason: str) -> None:
        super().__init__(reason)
        self.status = status
        self.reason = reason


def utc_now_iso() -> str:
    return dt.datetime.now(dt.timezone.utc).isoformat()


def past(deadline: float | None) -> bool:
    return deadline is not None and time.monotonic() >= deadline


def finite_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and abs(value) < 1e18


def usage_number(value: Any) -> bool:
    return finite_number(value) and value >= 0


def tls_context() -> ssl.SSLContext:
    """Use macOS system CA bundle (python.org builds may omit bundled certs) before certifi/default."""
    for bundle in ("/etc/ssl/cert.pem",):
        if os.path.isfile(bundle):
            return ssl.create_default_context(cafile=bundle)
    try:
        import certifi  # type: ignore[import-not-found]

        return ssl.create_default_context(cafile=certifi.where())
    except ImportError:
        return ssl.create_default_context()


class NoRedirect(urllib.request.HTTPRedirectHandler):
    """Never follow 3xx redirects when carrying credentials."""

    def redirect_request(self, req: Any, fp: Any, code: int, msg: str, headers: Any, newurl: str) -> None:
        return None


def open_upstream(
    request: urllib.request.Request, context: ssl.SSLContext, timeout: float = UPSTREAM_TIMEOUT
) -> Any:
    return urllib.request.build_opener(
        urllib.request.ProxyHandler({}),
        NoRedirect(),
        urllib.request.HTTPSHandler(context=context),
    ).open(request, timeout=timeout)


def scrub(text: str, hidden: tuple[str, ...] | list[str] = ()) -> str:
    for value in hidden:
        if isinstance(value, str) and len(value) >= 8:
            for form in {value, urllib.parse.quote(value, safe=""), json.dumps(value)[1:-1]}:
                text = text.replace(form, "[redacted]")
    return CREDENTIAL.sub("[redacted]", text)


def identifier(value: Any, hidden: tuple[str, ...] | list[str] = ()) -> str | int | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, int) and 0 <= value < 1_000_000:
        return value
    if isinstance(value, str) and IDENTIFIER.fullmatch(value) and scrub(value, hidden) == value:
        return value
    return None


def error_summary(body: bytes, hidden: tuple[str, ...] | list[str] = ()) -> dict[str, Any]:
    """Extract ONLY validated identifier fields (type, code, status) from upstream error JSON."""
    try:
        data = json.loads(body[:ERROR_BODY_CAP].decode("utf-8", errors="replace"))
    except ValueError:
        return {}
    summary: dict[str, Any] = {}
    if isinstance(data, dict):
        err = data.get("error") if isinstance(data.get("error"), dict) else data
        for field in ("type", "code", "status"):
            val = identifier(err.get(field), hidden)
            if val is not None:
                summary[field] = val
    return summary


def error_reply(status: int, summary: dict[str, Any], message_override: str | None = None) -> bytes:
    message = message_override or (
        f"sandbox proxy: upstream error {status}" + (f" ({summary['type']})" if "type" in summary else "")
    )
    err: dict[str, Any] = {"type": summary.get("type", "upstream_error"), "message": message}
    if "code" in summary:
        err["code"] = summary["code"]
    return json.dumps({"error": err}).encode("utf-8")


def spellings(secrets: tuple[str, ...] | list[str]) -> list[bytes]:
    forms: set[str] = set()
    for value in secrets:
        if isinstance(value, str) and len(value) >= 8:
            forms |= {value, urllib.parse.quote(value, safe=""), json.dumps(value)[1:-1]}
    return sorted((form.encode("utf-8") for form in forms), key=len, reverse=True)


def readable(headers: Any) -> bool:
    """True iff success reply body is unencoded (identity Content-Encoding, empty/chunked Transfer-Encoding)."""

    def codings(name: str) -> list[str]:
        vals = headers.get_all(name) if hasattr(headers, "get_all") else None
        if vals is None:
            single = headers.get(name)
            vals = [single] if single else []
        return [part.strip().lower() for value in vals for part in str(value).split(",")]

    return all(c in ("", "identity") for c in codings("Content-Encoding")) and all(
        c in ("", "chunked") for c in codings("Transfer-Encoding")
    )


class ReplyMask:
    """Streaming secret scrubber for 2xx response headers and body chunks.

    Holds back `longest_spelling - 1` trailing bytes across chunk boundaries and refreshes
    the secret list on every read so mid-stream OAuth rotations are scrubbed too.
    """

    def __init__(self, secrets: tuple[str, ...] | Callable[[], tuple[str, ...]]) -> None:
        self.source: Callable[[], tuple[str, ...]] = (
            secrets if callable(secrets) else (lambda held=tuple(secrets): held)
        )
        self.secrets: tuple[str, ...] | None = None
        self.needles: list[bytes] = []
        self.keep = 0
        self.held = b""
        self.count = 0
        self.refresh()

    def refresh(self) -> None:
        current = tuple(self.source())
        if current != self.secrets:
            self.secrets = current
            self.needles = spellings(current)
            self.keep = max(self.keep, max((len(n) for n in self.needles), default=1) - 1)

    def mask(self, data: bytes) -> bytes:
        for needle in self.needles:
            found = data.count(needle)
            if found:
                self.count += found
                data = data.replace(needle, b"*" * len(needle))
        return data

    def feed(self, chunk: bytes) -> bytes:
        self.refresh()
        data = self.mask(self.held + chunk)
        cut = max(len(data) - self.keep, 0)
        self.held = data[cut:]
        return data[:cut]

    def end(self) -> bytes:
        self.refresh()
        data, self.held = self.mask(self.held), b""
        return data

    def text(self, value: Any) -> str:
        self.refresh()
        return self.mask(str(value).encode("latin-1", errors="replace")).decode("latin-1")


def error_class(error: BaseException | None) -> str:
    if error is None:
        return "unknown"
    number = getattr(error, "errno", None)
    if isinstance(number, int) and not isinstance(number, bool):
        return f"{type(error).__name__} errno {number}"
    return type(error).__name__


def close_quietly(stream: Any) -> str | None:
    try:
        stream.close()
    except Exception as err:
        return error_class(err)
    return None


def usage_fields(usage: Any) -> dict[str, Any] | None:
    if not isinstance(usage, dict):
        return None
    kept: dict[str, Any] = {}
    for key, value in usage.items():
        if key in USAGE_NUMBERS and usage_number(value):
            kept[key] = value
        elif key in USAGE_FLAGS and isinstance(value, bool):
            kept[key] = value
        elif key in USAGE_DETAILS and isinstance(value, dict):
            inner = {k: v for k, v in value.items() if k in USAGE_DETAILS[key] and usage_number(v)}
            if inner:
                kept[key] = inner
    return kept or None


def countable(fields: dict[str, Any]) -> bool:
    return any(key in USAGE_NUMBERS or key in USAGE_DETAILS for key in fields)


def tally(usage: Any, key: str, detail: str | None = None) -> int:
    if detail is not None:
        usage = usage.get(detail) if isinstance(usage, dict) else None
    value = usage.get(key) if isinstance(usage, dict) else None
    return int(value) if usage_number(value) else 0


def _extract_event_usage(event: dict[str, Any]) -> dict[str, Any] | None:
    """Extract usage dict from either Chat Completions (`event.usage`) or Responses API (`event.response.usage`)."""
    u = event.get("usage")
    if isinstance(u, dict):
        return u
    resp = event.get("response")
    if isinstance(resp, dict) and isinstance(resp.get("usage"), dict):
        return resp["usage"]
    return None


def last_usage(text: str) -> dict[str, Any] | None:
    try:
        whole = json.loads(text)
        if isinstance(whole, dict):
            u = _extract_event_usage(whole)
            if u is not None:
                return u
    except ValueError:
        pass
    for line in reversed(text.splitlines()):
        s = line.strip()
        if s.startswith("data:") and "usage" in s:
            try:
                ev = json.loads(s[5:].strip())
            except ValueError:
                continue
            if isinstance(ev, dict):
                u = _extract_event_usage(ev)
                if u is not None:
                    return u
    return None


def reported_usage(data: bytes) -> dict[str, Any] | None:
    try:
        return last_usage(data.decode("utf-8", errors="replace"))
    except Exception:
        return None


class UsageStream:
    """Bounded SSE / JSON usage extractor supporting OpenAI Responses API and Chat Completions."""

    LINE_CAP = 1 << 20

    def __init__(self) -> None:
        self.pending = b""
        self.skipping = False
        self.report: dict[str, Any] | None = None
        self.data: list[bytes] = []
        self.size = 0

    def feed(self, chunk: bytes) -> None:
        data = self.pending + chunk
        held = b"\r" if data.endswith(b"\r") else b""
        lines = LINE_END.split(data[:-1] if held else data)
        self.pending = lines.pop() + held
        for line in lines:
            if self.skipping:
                self.skipping = False
                continue
            if len(line) <= self.LINE_CAP:
                self._line(line)
        held = self.pending[-1:] if self.pending.endswith(b"\r") else b""
        if len(self.pending) - len(held) > self.LINE_CAP:
            self.pending, self.skipping = held, True

    def end(self) -> dict[str, Any] | None:
        if self.pending and not self.skipping:
            self._line(self.pending)
        self.pending, self.skipping = b"", False
        self._dispatch()
        return self.report

    def _line(self, raw: bytes) -> None:
        field = raw.strip()
        if not field:
            self._dispatch()
            return
        if not field.startswith(b"data:"):
            return
        value = field[5:].strip()
        if self.data and self.size + len(value) > self.LINE_CAP:
            self._dispatch(alone=True)
        self.data.append(value)
        self.size += len(value) + 1

    def _dispatch(self, alone: bool = False) -> None:
        data = self.data
        self.data, self.size = [], 0
        joined = b"\n".join(data)
        if not data or b"usage" not in joined:
            return
        if alone or not self._take(joined):
            for value in data:
                self._take(value)

    def _take(self, payload: bytes) -> bool:
        try:
            event = json.loads(payload.decode("utf-8", errors="replace"))
        except Exception:
            return False
        if not isinstance(event, dict):
            return True
        usage = _extract_event_usage(event)
        fields = usage_fields(usage)
        if fields and (countable(fields) or self.report is None):
            self.report = usage
        elif fields and self.report is not None:
            self.report = {**self.report, **{k: fields[k] for k in fields if k in USAGE_FLAGS}}
        return True


def asked_effort(request: Any) -> str | int | None:
    if not isinstance(request, dict):
        return None
    if isinstance(request.get("reasoning_effort"), str):
        return identifier(request["reasoning_effort"])
    nested = request.get("reasoning")
    if isinstance(nested, dict) and isinstance(nested.get("effort"), str):
        return identifier(nested["effort"])
    return None


def safe_log_rows(path: Path, limit: int = 50, cap: int = 262_144, last: bool = False) -> list[dict[str, Any]]:
    """Read bounded scrubbed rows from a proxy JSONL log (never exposes prompts or secrets)."""
    with open(path, "rb") as handle:
        if last:
            size = handle.seek(0, os.SEEK_END)
            start = max(0, size - cap)
            whole = start == 0
            if not whole:
                handle.seek(start - 1)
                whole = handle.read(1) == b"\n"
            handle.seek(start)
            lines = handle.read(cap).decode("utf-8", errors="replace").splitlines()
            lines = (lines if whole else lines[1:])[-limit:]
        else:
            lines = handle.read(cap).decode("utf-8", errors="replace").splitlines()[:limit]
    rows: list[dict[str, Any]] = []
    for line in lines:
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if not isinstance(row, dict):
            continue
        kept: dict[str, Any] = {}
        for field in LOG_FIELDS:
            value = row.get(field)
            if isinstance(value, str):
                kept[field] = scrub(value)[:200]
            elif isinstance(value, (bool, int, float)) or (value is None and field in row):
                kept[field] = value
        err = row.get("error_body")
        if isinstance(err, dict):
            summary = {name: identifier(err.get(name)) for name in ("type", "code", "status")}
            kept["error_body"] = {name: val for name, val in summary.items() if val is not None}
        usage = usage_fields(row.get("usage"))
        if usage is not None:
            kept["usage"] = usage
        rows.append(kept)
    return rows


# ---------------------------------------------------------------------------
# Credentials (strictly outside Seatbelt, held in memory only)


def read_key_file(path: Path) -> str:
    """Read a single-line secret from a private chmod-600 key file."""
    try:
        mode = path.stat().st_mode
        key = path.read_text(encoding="utf-8").strip()
    except (OSError, UnicodeDecodeError) as error:
        raise CredentialConfigError(f"cannot read key file at {path}: {type(error).__name__}") from None
    if mode & 0o077:
        raise CredentialConfigError(f"{path} is readable by other users; run `chmod 600 {path}` first")
    if not key or any(ch.isspace() for ch in key):
        raise CredentialConfigError(f"{path} must hold a single-line API key without whitespace")
    return key


class StaticKey:
    kind = "key_file"

    def __init__(self, key: str) -> None:
        self._key = key

    def bearer(self) -> str:
        return self._key

    def stale(self) -> None:
        pass

    def secrets(self) -> tuple[str, ...]:
        return (self._key,)


def auth_home_env(auth_home: Path, base_env: dict[str, str] | None = None) -> dict[str, str]:
    """Isolated XDG environment pointing strictly to quarantined `AUTH_HOME`."""
    src = base_env if base_env is not None else os.environ
    env: dict[str, str] = {
        "PATH": src.get("PATH", "/opt/homebrew/bin:/usr/local/bin:/usr/bin:/bin"),
        "HOME": str(auth_home / "home"),
        "USER": src.get("USER", ""),
        "LOGNAME": src.get("LOGNAME", src.get("USER", "")),
        "LANG": src.get("LANG", "en_US.UTF-8"),
        "XDG_DATA_HOME": str(auth_home / "data"),
        "XDG_STATE_HOME": str(auth_home / "state"),
        "XDG_CACHE_HOME": str(auth_home / "cache"),
        "XDG_CONFIG_HOME": str(auth_home / "config"),
        "OPENCODE_CONFIG_DIR": str(auth_home / "config" / "opencode"),
        "OPENCODE_DISABLE_AUTOUPDATE": "1",
        "OPENCODE_DISABLE_CLAUDE_CODE": "1",
    }
    return env


class OpenAISignIn:
    """In-memory bearer provider for quarantined `AUTH_HOME`'s OpenAI OAuth (`chatgpt-token-sharing`).

    - Exports ONLY the `openai` integration from `AUTH_HOME` via `opencode auth export --standalone openai`.
    - Tracks every access & refresh token seen in `self.handed` so `ReplyMask` scrubs all of them.
    - Refreshes expiring or stale tokens via `POST https://auth.openai.com/api/accounts/oauth/token`
      (`NoRedirect`, `tls_context()`) and persists rotated tokens back into
      `AUTH_HOME/data/opencode/opencode.db` under `AUTH_HOME/auth.lock`.
    - Never prints, logs, or includes token values in any error message.
    """

    kind = "openai_oauth"

    def __init__(
        self,
        auth_home: Path,
        *,
        opencode_bin: str = "/opt/homebrew/bin/opencode",
        export_fn: Callable[[], list[dict[str, Any]]] | None = None,
        refresh_fn: Callable[[dict[str, Any]], dict[str, Any]] | None = None,
        persist_fn: Callable[[str, dict[str, Any]], None] | None = None,
        clock: Callable[[], float] = time.time,
        token_url: str = OPENAI_TOKEN_URL,
        resource_url: str = OPENAI_UPSTREAM,
    ) -> None:
        self.auth_home = auth_home.resolve()
        self.opencode_bin = opencode_bin
        self.export_fn = export_fn or self._run_export
        self.refresh_fn = refresh_fn or self._run_refresh
        self.persist_fn = persist_fn or self._persist_row
        self.clock = clock
        self.token_url = token_url
        self.resource_url = resource_url
        self.context = tls_context()
        self.lock = threading.Lock()
        self.token: str | None = None
        self.expires = 0.0
        self.cred_id: str | None = None
        self.cred_value: dict[str, Any] | None = None
        self.handed: list[str] = []
        self._persist_dirty: bool = False

    def _remember(self, secret: Any) -> None:
        if isinstance(secret, str) and len(secret) >= 8 and secret not in self.handed:
            self.handed.append(secret)

    def _secrets_locked(self) -> tuple[str, ...]:
        """Snapshot handed secrets when `self.lock` is already held (avoids re-acquiring non-reentrant lock)."""
        return tuple(self.handed)

    def _run_export(self) -> list[dict[str, Any]]:
        for sub in ("home", "data", "state", "cache", "config", "config/opencode"):
            (self.auth_home / sub).mkdir(parents=True, exist_ok=True)
        try:
            done = subprocess.run(
                [self.opencode_bin, "auth", "export", "--standalone", "openai"],
                env=auth_home_env(self.auth_home),
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                timeout=SIGN_IN_TIMEOUT,
            )
        except (OSError, subprocess.TimeoutExpired) as err:
            raise AuthError(f"OpenAI sign-in export failed ({type(err).__name__}); Connect again.") from None
        if done.returncode != 0:
            raise AuthError(
                f"OpenAI sign-in export exited {done.returncode}; run `./scripts/opencode-sandbox auth login`."
            )
        try:
            data = json.loads(done.stdout.decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            raise AuthError("OpenAI sign-in export is not valid JSON; Connect again.") from None
        if not isinstance(data, list):
            raise AuthError("OpenAI sign-in export has unexpected format; Connect again.")
        return data

    def _run_refresh(self, val: dict[str, Any]) -> dict[str, Any]:
        refresh_tok = val.get("refresh")
        meta = val.get("metadata")
        client_id = meta.get("clientID") if isinstance(meta, dict) else None
        if not isinstance(refresh_tok, str) or not refresh_tok:
            raise AuthError("This ChatGPT sign-in has expired or lacks a refresh token. Connect again.")
        if not isinstance(client_id, str) or not client_id:
            raise AuthError("This ChatGPT sign-in has no registered client ID. Connect again.")
        self._remember(refresh_tok)
        form = urllib.parse.urlencode(
            {
                "grant_type": "refresh_token",
                "client_id": client_id,
                "refresh_token": refresh_tok,
                "resource": self.resource_url,
            }
        ).encode("utf-8")
        req = urllib.request.Request(
            self.token_url,
            data=form,
            headers={
                "Content-Type": "application/x-www-form-urlencoded",
                "User-Agent": DEFAULT_USER_AGENT,
                "Accept": "application/json",
                "Accept-Encoding": "identity",
            },
            method="POST",
        )
        try:
            with open_upstream(req, self.context, timeout=SIGN_IN_TIMEOUT) as resp:
                status = resp.status if hasattr(resp, "status") else resp.code
                raw = resp.read(ERROR_BODY_CAP)
        except urllib.error.HTTPError as err:
            status = err.code
            raw = b""
            try:
                raw = err.read(ERROR_BODY_CAP)
            finally:
                close_quietly(err)
            summary = error_summary(raw, self._secrets_locked())
            if status in (400, 401) or summary.get("code") == "invalid_grant":
                raise AuthError(
                    "This ChatGPT sign-in has expired or was revoked. Connect again via `./scripts/opencode-sandbox auth login`."
                ) from None
            raise AuthError(f"OpenAI token refresh failed with HTTP {status}. Connect again.") from None
        except Exception as err:
            raise AuthError(f"OpenAI token refresh failed ({error_class(err)}). Connect again.") from None
        if not 200 <= status < 300:
            raise AuthError(f"OpenAI token refresh answered HTTP {status}. Connect again.")
        try:
            parsed = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            raise AuthError("OpenAI token refresh returned invalid JSON. Connect again.") from None
        if not isinstance(parsed, dict) or not isinstance(parsed.get("access_token"), str) or not parsed["access_token"]:
            raise AuthError("OpenAI token refresh returned no access token. Connect again.")
        return parsed

    def _persist_row(self, cred_id: str, new_value: dict[str, Any]) -> None:
        db_path = self.auth_home / "data" / "opencode" / "opencode.db"
        if not db_path.is_file():
            return
        lock_path = self.auth_home / "auth.lock"
        lock_path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR, 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX)
            con = sqlite3.connect(str(db_path), timeout=15.0)
            try:
                now_ms = int(self.clock() * 1000)
                con.execute(
                    "UPDATE credential SET value = ?, time_updated = ? WHERE id = ? AND integration_id = 'openai'",
                    (json.dumps(new_value, separators=(",", ":")), now_ms, cred_id),
                )
                con.commit()
            finally:
                con.close()
        finally:
            os.close(fd)

    def _read_active(self) -> tuple[str | None, dict[str, Any], str, float]:
        rows = self.export_fn()
        active_rows = [
            row
            for row in rows
            if isinstance(row, dict)
            and row.get("integrationID") == "openai"
            and row.get("active") is True
            and isinstance(row.get("value"), dict)
            and row["value"].get("type") in ("oauth", "api")
        ]
        if len(active_rows) != 1:
            raise AuthError(
                f"Quarantined auth store has {len(active_rows) or 'no'} active OpenAI sign-in(s); "
                "run `./scripts/opencode-sandbox auth login` (or `auth migrate-legacy`). Connect again."
            )
        row = active_rows[0]
        val = dict(row["value"])
        if val.get("type") == "api":
            key = val.get("key")
            if not isinstance(key, str) or not key or any(c.isspace() for c in key):
                raise AuthError("OpenAI stored API credential is empty or malformed. Connect again.")
            self._remember(key)
            return row.get("id"), val, key, float("inf")
        token = val.get("access")
        expires = val.get("expires")
        if (
            not isinstance(token, str)
            or not token
            or any(c.isspace() for c in token)
            or not finite_number(expires)
        ):
            raise AuthError("OpenAI OAuth sign-in holds no usable access token. Connect again.")
        self._remember(token)
        self._remember(val.get("refresh"))
        exp_sec = float(expires) / 1000.0 if float(expires) > 1e11 else float(expires)
        return row.get("id"), val, token, exp_sec

    def _refresh_locked(self, *, deadline: float | None = None) -> str:
        if self.cred_value is None:
            if past(deadline):
                raise DeadlinePassed()
            cred_id, val, token, exp_sec = self._read_active()
            self.cred_id, self.cred_value, self.token, self.expires = cred_id, val, token, exp_sec
        assert self.cred_value is not None
        if self.cred_value.get("type") == "api":
            assert self.token is not None
            return self.token
        if past(deadline):
            raise DeadlinePassed()
        refreshed = self.refresh_fn(self.cred_value)
        new_access = str(refreshed["access_token"])
        if any(c.isspace() for c in new_access):
            raise AuthError("OpenAI token refresh returned malformed access token. Connect again.")
        new_refresh = refreshed.get("refresh_token")
        expires_in = refreshed.get("expires_in")
        ttl = float(expires_in) if finite_number(expires_in) and float(expires_in) > 0 else 3600.0
        new_exp_sec = self.clock() + ttl
        updated = dict(self.cred_value)
        updated["access"] = new_access
        if isinstance(new_refresh, str) and new_refresh:
            updated["refresh"] = new_refresh
            self._remember(new_refresh)
        updated["expires"] = int(new_exp_sec * 1000)
        self._remember(new_access)
        self.token = new_access
        self.expires = new_exp_sec
        self.cred_value = updated
        if isinstance(self.cred_id, str) and self.cred_id:
            try:
                self.persist_fn(self.cred_id, updated)
                self._persist_dirty = False
            except Exception:
                # Keep newer in-memory rotated credentials authoritative for this run instead of
                # overwriting them from stale disk on the next near-expiry bearer() or force_refresh().
                self._persist_dirty = True
        return new_access

    def _reload_active_if_clean_locked(self) -> None:
        if self.cred_value is not None and self._persist_dirty:
            return
        cred_id, val, token, exp_sec = self._read_active()
        if self.cred_value is not None and self.expires > exp_sec and self.token is not None:
            return
        self.cred_id, self.cred_value, self.token, self.expires = cred_id, val, token, exp_sec

    def bearer(self, *, deadline: float | None = None) -> str:
        with self.lock:
            if past(deadline):
                raise DeadlinePassed()
            now = self.clock()
            if self.token is None or self.expires - now < SIGN_IN_MARGIN:
                self._reload_active_if_clean_locked()
                if past(deadline):
                    raise DeadlinePassed()
                if self.expires - self.clock() < SIGN_IN_MARGIN:
                    return self._refresh_locked(deadline=deadline)
            assert self.token is not None
            return self.token

    def force_refresh(self, failed_token: str | None = None, *, deadline: float | None = None) -> str:
        with self.lock:
            if past(deadline):
                raise DeadlinePassed()
            if (
                failed_token is not None
                and self.token is not None
                and self.token != failed_token
                and self.expires - self.clock() >= SIGN_IN_MARGIN
            ):
                return self.token
            self.expires = 0.0
            self._reload_active_if_clean_locked()
            if past(deadline):
                raise DeadlinePassed()
            if (
                failed_token is not None
                and self.token is not None
                and self.token != failed_token
                and self.expires - self.clock() >= SIGN_IN_MARGIN
            ):
                return self.token
            return self._refresh_locked(deadline=deadline)

    def stale(self) -> None:
        with self.lock:
            self.expires = 0.0

    def secrets(self) -> tuple[str, ...]:
        with self.lock:
            return self._secrets_locked()


def load_openai_credential(
    *,
    auth_home: Path,
    opencode_bin: str = "/opt/homebrew/bin/opencode",
    key_file: Path | None = None,
) -> StaticKey | OpenAISignIn:
    """Resolve OpenAI credential outside Seatbelt: private chmod-600 key file wins over quarantined OAuth."""
    explicit = key_file is not None
    chosen = key_file
    if chosen is None:
        env_path = os.environ.get(KEY_FILE_ENV)
        if env_path:
            explicit = True
            chosen = Path(env_path)
        else:
            chosen = DEFAULT_KEY_FILE
    if chosen.exists():
        return StaticKey(read_key_file(chosen))
    if explicit:
        raise CredentialConfigError(f"configured OpenAI key file not found at {chosen}")
    sign_in = OpenAISignIn(auth_home, opencode_bin=opencode_bin)
    sign_in.bearer()  # validate/refresh upfront before launching sandboxed server
    return sign_in


# ---------------------------------------------------------------------------
# External OpenAI HTTP Proxy


class OpenAIProxy(ThreadingHTTPServer):
    """Localhost-only out-of-sandbox OpenAI proxy with ReplyMask, NoRedirect, and 3 runaway caps."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        allowed_models: tuple[str, ...] | set[str] | list[str],
        credential: StaticKey | OpenAISignIn,
        log_path: Path,
        *,
        endpoints: tuple[str, ...] = (OPENAI_RESPONSES_ENDPOINT,),
        prefix: str = OPENAI_PREFIX,
        upstream: str = OPENAI_UPSTREAM,
        max_requests: int = DEFAULT_MAX_REQUESTS,
        max_tokens: int = DEFAULT_MAX_TOKENS,
        max_request_bytes: int = DEFAULT_MAX_REQUEST_BYTES,
        deadline: float | None = None,
        port: int = 0,
    ) -> None:
        for ep in endpoints:
            if not ep.startswith(prefix + "/"):
                raise ProxyError(f"endpoint {ep!r} is not below base path {prefix!r}")
        validated_models = frozenset(m for m in allowed_models if isinstance(m, str) and m)
        if not validated_models:
            raise ProxyError("allowed_models must be non-empty")
        super().__init__(("127.0.0.1", port), OpenAIProxyHandler)
        self.allowed_models = validated_models
        self.credential = credential
        self.log_path = Path(log_path)
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.endpoints = frozenset(endpoints)
        self.prefix = prefix
        self.upstream = upstream.rstrip("/")
        self.max_requests = max_requests
        self.max_tokens = max_tokens
        self.max_request_bytes = max(1, int(max_request_bytes))
        self.deadline = deadline
        self.context = tls_context()
        self.lock = threading.Lock()
        self.initiated = 0
        self.forwarded = 0
        self.refused = 0
        self.failed = 0
        self.log_failures = 0
        self.masked = 0
        self.metered = 0
        self.auth_expired = False
        self.efforts: dict[str, int] = {}
        self.tokens: dict[str, int] = {
            "input": 0,
            "output": 0,
            "total": 0,
            "cached": 0,
            "reasoning": 0,
        }

    def server_bind(self) -> None:
        socketserver.TCPServer.server_bind(self)
        self.server_name, self.server_port = "127.0.0.1", self.server_address[1]

    @property
    def port(self) -> int:
        return int(self.server_address[1])

    def bearer(self) -> str:
        if isinstance(self.credential, OpenAISignIn):
            return self.credential.bearer(deadline=self.deadline)
        return self.credential.bearer()

    def secrets(self) -> tuple[str, ...]:
        return self.credential.secrets()

    def note(self, row: dict[str, Any]) -> None:
        try:
            with self.lock:
                with open(self.log_path, "a", encoding="utf-8") as fh:
                    fh.write(json.dumps(row, sort_keys=True) + "\n")
                try:
                    os.chmod(self.log_path, 0o600)
                except OSError:
                    pass
        except Exception:
            with self.lock:
                self.log_failures += 1

    def handle_error(self, request: Any, client_address: Any) -> None:
        """Never print tracebacks or raw wire bytes to stderr."""
        try:
            err = sys.exc_info()[1]
            if isinstance(err, (ConnectionResetError, BrokenPipeError)):
                return
            with self.lock:
                self.failed += 1
            self.note({"time": utc_now_iso(), "error": error_class(err), "where": "request handling"})
        except Exception:
            pass

    def process_request_thread(self, request: Any, client_address: Any) -> None:
        try:
            self.finish_request(request, client_address)
        except Exception:
            try:
                self.handle_error(request, client_address)
            except Exception:
                pass
        finally:
            try:
                self.shutdown_request(request)
            except Exception:
                try:
                    request.close()
                except Exception:
                    pass

    def admit(self) -> tuple[bool, str]:
        with self.lock:
            if past(self.deadline):
                return False, "the run's time limit is reached"
            if self.initiated >= self.max_requests:
                return False, f"the run's request cap ({self.max_requests}) is reached"
            if self.tokens["total"] >= self.max_tokens:
                return False, f"the run's token cap ({self.max_tokens}) is reached"
            self.initiated += 1
            return True, ""

    def account(self, usage: dict[str, Any]) -> None:
        inp = tally(usage, "input_tokens") or tally(usage, "prompt_tokens")
        out = tally(usage, "output_tokens") or tally(usage, "completion_tokens")
        tot = tally(usage, "total_tokens") or (inp + out)
        cached = tally(usage, "cached_tokens", "input_tokens_details") or tally(
            usage, "cached_tokens", "prompt_tokens_details"
        )
        reasoning = tally(usage, "reasoning_tokens", "output_tokens_details") or tally(
            usage, "reasoning_tokens", "completion_tokens_details"
        )
        with self.lock:
            self.tokens["input"] += inp
            self.tokens["output"] += out
            self.tokens["total"] += tot
            self.tokens["cached"] += cached
            self.tokens["reasoning"] += reasoning
            if tot > 0 or inp > 0 or out > 0:
                self.metered += 1

    def summary(self) -> dict[str, Any]:
        with self.lock:
            return {
                "allowed_models": sorted(self.allowed_models),
                "endpoints": sorted(self.endpoints),
                "initiated": self.initiated,
                "forwarded": self.forwarded,
                "refused": self.refused,
                "failed": self.failed,
                "tokens": dict(self.tokens),
                "metered_requests": self.metered,
                "reasoning_efforts": dict(self.efforts),
                "caps": {"requests": self.max_requests, "tokens": self.max_tokens},
                "credential_kind": getattr(self.credential, "kind", "unknown"),
                "auth_expired": self.auth_expired,
                "masked": self.masked,
                "log": str(self.log_path),
                "log_failures": self.log_failures,
            }


class OpenAIProxyHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server: OpenAIProxy  # type: ignore[assignment]

    def log_message(self, *args: Any) -> None:
        pass

    def _read_body(self) -> bytes:
        max_bytes = getattr(getattr(self, "server", None), "max_request_bytes", DEFAULT_MAX_REQUEST_BYTES)
        te_vals = (
            self.headers.get_all("Transfer-Encoding")
            if hasattr(self.headers, "get_all")
            else ([self.headers.get("Transfer-Encoding")] if self.headers.get("Transfer-Encoding") is not None else [])
        ) or []
        cl_vals = (
            self.headers.get_all("Content-Length")
            if hasattr(self.headers, "get_all")
            else ([self.headers.get("Content-Length")] if self.headers.get("Content-Length") is not None else [])
        ) or []
        if te_vals:
            te_tokens = [tok.strip().lower() for val in te_vals for tok in str(val).split(",") if tok.strip()]
            if te_tokens != ["chunked"]:
                raise BodyError(400, "unsupported or invalid Transfer-Encoding header")
            if cl_vals:
                raise BodyError(400, "ambiguous request with both Transfer-Encoding and Content-Length")
            parts: list[bytes] = []
            total = 0
            while True:
                raw_size_line = self.rfile.readline(4096)
                if not raw_size_line or (len(raw_size_line) == 4096 and not raw_size_line.endswith(b"\n")):
                    raise BodyError(400, "malformed or overly long chunk header")
                size_tok = raw_size_line.split(b";", 1)[0].strip()
                if not re.fullmatch(rb"[0-9a-fA-F]{1,16}", size_tok):
                    raise BodyError(400, "invalid chunk size")
                size = int(size_tok, 16)
                if size == 0:
                    trailer_lines = 0
                    trailer_bytes = 0
                    while True:
                        tline = self.rfile.readline(8192)
                        if not tline:
                            raise BodyError(400, "truncated chunked terminator")
                        if tline in (b"\r\n", b"\n"):
                            break
                        trailer_lines += 1
                        trailer_bytes += len(tline)
                        if trailer_lines > MAX_CHUNK_TRAILER_LINES or trailer_bytes > MAX_CHUNK_TRAILER_BYTES:
                            raise BodyError(400, "chunked trailer section exceeds limit")
                        if len(tline) == 8192 and not tline.endswith(b"\n"):
                            raise BodyError(400, "overly long chunked trailer line")
                    return b"".join(parts)
                if total + size > max_bytes:
                    raise BodyError(413, f"request body exceeds limit ({max_bytes} bytes)")
                chunk = self.rfile.read(size)
                if len(chunk) != size:
                    raise BodyError(400, "truncated chunked request body")
                eol = self.rfile.readline(8)
                if eol not in (b"\r\n", b"\n"):
                    raise BodyError(400, "missing chunk CRLF terminator")
                parts.append(chunk)
                total += size

        if not cl_vals:
            return b""
        cleaned_cls: set[str] = set()
        for raw_cl in cl_vals:
            s = str(raw_cl).strip()
            if not re.fullmatch(r"[0-9]{1,18}", s):
                raise BodyError(400, "invalid Content-Length header")
            cleaned_cls.add(str(int(s)))
        if len(cleaned_cls) != 1:
            raise BodyError(400, "conflicting Content-Length headers")
        length = int(next(iter(cleaned_cls)))
        if length > max_bytes:
            raise BodyError(413, f"request body exceeds limit ({max_bytes} bytes)")
        if length == 0:
            return b""
        data = self.rfile.read(length)
        if len(data) != length:
            raise BodyError(400, "truncated request body")
        return data

    def _reply_json(self, status: int, message: str) -> None:
        body = json.dumps({"error": {"code": status, "message": message}}).encode("utf-8")
        self.send_response(status)
        self.replied = True
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)
        self.close_connection = True

    def _refuse(self, status: int, reason: str, size: int = 0) -> None:
        with self.server.lock:
            self.server.refused += 1
        self.server.note(
            {
                "time": utc_now_iso(),
                "method": self.command,
                "path": self.path.split("?")[0],
                "status": status,
                "refused": reason,
                "request_bytes": size,
            }
        )
        self._reply_json(status, f"sandbox proxy: {reason}")

    def _pass_on(self, data: bytes) -> int:
        if data:
            self.wfile.write(b"%x\r\n%s\r\n" % (len(data), data))
            self.wfile.flush()
        return len(data)

    def _masked_headers(self, headers: Any, mask: ReplyMask) -> list[tuple[str, str]]:
        return [(mask.text(k), mask.text(v)) for k, v in headers.items() if k.lower() not in HOP_HEADERS]

    def _note_masked(self, row: dict[str, Any], mask: ReplyMask | None) -> None:
        if mask is not None and mask.count:
            row["masked"] = mask.count
            with self.server.lock:
                self.server.masked += mask.count

    def _upstream_redirect(self, status: int, size: int = 0, closing: str | None = None) -> None:
        with self.server.lock:
            self.server.failed += 1
        row: dict[str, Any] = {
            "time": utc_now_iso(),
            "method": self.command,
            "path": self.path.split("?")[0],
            "status": 502,
            "upstream_status": status,
            "error": "upstream redirect not followed",
            "request_bytes": size,
        }
        if closing:
            row["close_error"] = closing
        self.server.note(row)
        try:
            self._reply_json(
                502,
                f"sandbox proxy: upstream answered {status}, a redirect, which a request carrying a key never follows",
            )
        except OSError:
            self.close_connection = True

    def _unreadable(self, status: int, size: int = 0, closing: str | None = None) -> None:
        with self.server.lock:
            self.server.failed += 1
        row: dict[str, Any] = {
            "time": utc_now_iso(),
            "method": self.command,
            "path": self.path.split("?")[0],
            "status": 502,
            "upstream_status": status,
            "error": "encoded success reply not passed",
            "request_bytes": size,
        }
        if closing:
            row["close_error"] = closing
        self.server.note(row)
        try:
            self._reply_json(
                502,
                f"sandbox proxy: upstream answered {status} in an encoding the proxy can't read, so the reply isn't passed on",
            )
        except OSError:
            self.close_connection = True

    def _upstream_failed(
        self,
        error: BaseException,
        status: int | None,
        size: int,
        sent: int,
        *,
        closing: str | None = None,
        usage: dict[str, Any] | None = None,
        mask: ReplyMask | None = None,
    ) -> None:
        with self.server.lock:
            self.server.failed += 1
            if isinstance(error, AuthError):
                self.server.auth_expired = True
        row: dict[str, Any] = {
            "time": utc_now_iso(),
            "method": self.command,
            "path": self.path.split("?")[0],
            "status": status,
            "error": error_class(error),
            "request_bytes": size,
            "response_bytes": sent,
        }
        if usage:
            row["usage"] = usage
        if closing:
            row["close_error"] = closing
        self._note_masked(row, mask)
        self.server.note(row)
        if not getattr(self, "replied", False):
            try:
                if isinstance(error, AuthError):
                    self._reply_json(401, scrub(str(error), self.server.secrets()))
                elif isinstance(error, DeadlinePassed):
                    self._reply_json(429, "sandbox proxy: the run's time limit is reached")
                else:
                    self._reply_json(502, f"sandbox proxy: the upstream request failed ({type(error).__name__})")
            except OSError:
                pass
        self.close_connection = True

    @staticmethod
    def _clamp_upstream_socket(resp: Any, deadline: float | None) -> None:
        if deadline is None:
            return
        rem = deadline - time.monotonic()
        if rem <= 0.0:
            raise DeadlinePassed()
        fp = getattr(resp, "fp", None)
        sock = getattr(getattr(fp, "raw", None), "_sock", None)
        if sock is None and fp is not None:
            sock = getattr(getattr(getattr(fp, "fp", None), "raw", None), "_sock", None)
        if sock is not None and hasattr(sock, "settimeout"):
            try:
                sock.settimeout(min(UPSTREAM_TIMEOUT, max(0.05, rem)))
            except OSError:
                pass

    def _upstream_error(
        self, upstream: Any, status: int, hidden: tuple[str, ...], message_override: str | None = None
    ) -> tuple[int, dict[str, Any]]:
        self._clamp_upstream_socket(upstream, self.server.deadline)
        raw = upstream.read(ERROR_BODY_CAP)
        if past(self.server.deadline):
            raise DeadlinePassed()
        summary = error_summary(raw, hidden)
        body = error_reply(status, summary, message_override=message_override)
        self.send_response(status)
        self.replied = True
        self.send_header("Content-Type", "application/json")
        retry = (upstream.headers.get("Retry-After") or "").strip()
        if re.fullmatch(r"[0-9]{1,6}", retry):
            self.send_header("Retry-After", retry)
        self.send_header("Transfer-Encoding", "chunked")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(b"%x\r\n%s\r\n" % (len(body), body))
        self.wfile.flush()
        return len(raw), summary

    def _build_upstream_headers(self, token: str) -> dict[str, str]:
        headers: dict[str, str] = {
            "Authorization": f"Bearer {token}",
            "Content-Type": "application/json",
            "Accept": (self.headers.get("Accept") or "*/*").replace("\r", "").replace("\n", ""),
            "Accept-Encoding": "identity",
            "User-Agent": (self.headers.get("User-Agent") or DEFAULT_USER_AGENT).replace("\r", "").replace("\n", ""),
        }
        sid = (
            self.headers.get("session-id")
            or self.headers.get("x-opencode-session")
            or self.headers.get("x-session-id")
            or ""
        ).replace("\r", "").replace("\n", "")
        if sid:
            headers["session-id"] = sid
            headers["thread-id"] = (self.headers.get("thread-id") or sid).replace("\r", "").replace("\n", "")
            headers["x-client-request-id"] = (
                self.headers.get("x-client-request-id") or sid
            ).replace("\r", "").replace("\n", "")
        for name in SAFE_FORWARD_HEADERS:
            val = self.headers.get(name)
            if val:
                headers[name] = val.replace("\r", "").replace("\n", "")
        return headers

    def do_GET(self) -> None:
        self._refuse(404, f"only POST {', '.join(sorted(self.server.endpoints))} is forwarded")

    do_PUT = do_DELETE = do_PATCH = do_HEAD = do_GET

    def do_POST(self) -> None:
        server = self.server
        path_only = self.path.split("?")[0]
        if path_only not in server.endpoints or "?" in self.path:
            self._refuse(404, f"only POST {', '.join(sorted(server.endpoints))} is forwarded", 0)
            return
        try:
            raw = self._read_body()
        except BodyError as err:
            self._refuse(err.status, err.reason, 0)
            return
        size = len(raw)
        try:
            req_obj = json.loads(raw)
        except ValueError:
            self._refuse(400, "the request isn't JSON", size)
            return
        model = req_obj.get("model") if isinstance(req_obj, dict) else None
        if not isinstance(model, str) or model not in server.allowed_models:
            self._refuse(403, f"model {model!r} is not allowed by this sandbox proxy", size)
            return
        admitted, reason = server.admit()
        if not admitted:
            self._refuse(429, reason, size)
            return

        target = server.upstream + path_only[len(server.prefix) :]
        started = time.monotonic()
        sent = 0
        tail = b""
        status: int | None = None
        upstream: Any = None
        error_body: dict[str, Any] | None = None
        closing: str | None = None
        mask: ReplyMask | None = None
        failure: BaseException | None = None
        stream = UsageStream()
        retried_refresh = False
        self.replied = False

        def _remaining_timeout() -> float:
            if server.deadline is None:
                return UPSTREAM_TIMEOUT
            rem = server.deadline - time.monotonic()
            if rem <= 0.0:
                raise DeadlinePassed()
            return min(UPSTREAM_TIMEOUT, rem)

        try:
            if past(server.deadline):
                raise DeadlinePassed()
            token = server.bearer()
            if past(server.deadline):
                raise DeadlinePassed()
            headers = self._build_upstream_headers(token)

            def _send(hdrs: dict[str, str]) -> Any:
                req_timeout = _remaining_timeout()
                try:
                    return open_upstream(
                        urllib.request.Request(target, data=raw, headers=hdrs, method="POST"),
                        server.context,
                        timeout=req_timeout,
                    )
                except urllib.error.HTTPError as err:
                    return err

            upstream = _send(headers)
            status = upstream.status if hasattr(upstream, "status") else upstream.code

            # OpenAI chatgpt-token-sharing returns 401 or generic 400 (no error type/code) on expired OAuth JWTs.
            # Retry ONCE cleanly after forcing an OAuth token refresh (deduplicated by `failed_token`).
            if isinstance(server.credential, OpenAISignIn) and status in (400, 401):
                self._clamp_upstream_socket(upstream, server.deadline)
                peek_raw = upstream.read(ERROR_BODY_CAP)
                if past(server.deadline):
                    raise DeadlinePassed()
                peek_summary = error_summary(peek_raw, server.secrets())
                should_refresh = status == 401 or (status == 400 and not peek_summary)
                if should_refresh:
                    closing = close_quietly(upstream)
                    upstream = None
                    if past(server.deadline):
                        raise DeadlinePassed()
                    new_token = server.credential.force_refresh(failed_token=token, deadline=server.deadline)
                    if past(server.deadline):
                        raise DeadlinePassed()
                    retried_refresh = True
                    upstream = _send(self._build_upstream_headers(new_token))
                    status = upstream.status if hasattr(upstream, "status") else upstream.code
                else:
                    # Already consumed body; answer error directly using peeked summary
                    retry = (upstream.headers.get("Retry-After") or "").strip() if hasattr(upstream, "headers") else ""
                    closing = close_quietly(upstream)
                    upstream = None
                    body = error_reply(status, peek_summary)
                    self.send_response(status)
                    self.replied = True
                    self.send_header("Content-Type", "application/json")
                    if re.fullmatch(r"[0-9]{1,6}", retry):
                        self.send_header("Retry-After", retry)
                    self.send_header("Transfer-Encoding", "chunked")
                    self.send_header("Cache-Control", "no-cache")
                    self.end_headers()
                    self.wfile.write(b"%x\r\n%s\r\n" % (len(body), body))
                    self.wfile.flush()
                    sent, error_body = len(peek_raw), peek_summary

            if upstream is not None and status is not None:
                if 300 <= status < 400:
                    closing, upstream = close_quietly(upstream), None
                    self._upstream_redirect(status, size=size, closing=closing)
                    return
                if not 200 <= status < 300:
                    msg_override: str | None = None
                    if status == 401 and isinstance(server.credential, OpenAISignIn):
                        server.credential.stale()
                        with server.lock:
                            server.auth_expired = True
                        msg_override = "This ChatGPT sign-in has expired or was revoked. Connect again."
                    sent, error_body = self._upstream_error(
                        upstream, status, server.secrets(), message_override=msg_override
                    )
                else:
                    if not readable(upstream.headers):
                        closing, upstream = close_quietly(upstream), None
                        self._unreadable(status, size=size, closing=closing)
                        return
                    mask = ReplyMask(server.secrets)
                    passed = self._masked_headers(upstream.headers, mask)
                    self.send_response(status)
                    self.replied = True
                    for k, v in passed:
                        self.send_header(k, v)
                    self.send_header("Transfer-Encoding", "chunked")
                    self.end_headers()
                    reader = getattr(upstream, "read1", upstream.read)
                    while True:
                        self._clamp_upstream_socket(upstream, server.deadline)
                        chunk = reader(65536)
                        if past(server.deadline):
                            raise DeadlinePassed()
                        if not chunk:
                            break
                        tail = (tail + chunk)[-262144:]
                        stream.feed(chunk)
                        sent += self._pass_on(mask.feed(chunk))
                    if past(server.deadline):
                        raise DeadlinePassed()
                    sent += self._pass_on(mask.end())
                    if past(server.deadline):
                        raise DeadlinePassed()
        except Exception as err:
            if isinstance(err, TimeoutError) and past(server.deadline):
                failure = DeadlinePassed()
            else:
                failure = err
        finally:
            if upstream is not None:
                closing = close_quietly(upstream)

        reported = (stream.end() or reported_usage(tail)) if status is not None and 200 <= status < 300 else None
        usage = usage_fields(reported)
        if usage:
            server.account(usage)
        if failure is not None:
            self._upstream_failed(failure, status, size, sent, closing=closing, usage=usage, mask=mask)
            return

        effort = asked_effort(req_obj)
        with server.lock:
            server.forwarded += 1
            eff_key = str(effort) if effort is not None else "none"
            server.efforts[eff_key] = server.efforts.get(eff_key, 0) + 1
        row: dict[str, Any] = {
            "time": utc_now_iso(),
            "method": self.command,
            "path": path_only,
            "model": model,
            "status": status,
            "stream": bool(req_obj.get("stream")),
            "request_bytes": size,
            "response_bytes": sent,
            "seconds": round(time.monotonic() - started, 2),
            "usage": usage,
        }
        if effort is not None:
            row["reasoning_effort"] = effort
        if error_body is not None:
            row["error_body"] = error_body
        if closing:
            row["close_error"] = closing
        if retried_refresh:
            row["retried_refresh"] = True
        self._note_masked(row, mask)
        server.note(row)
        try:
            self.wfile.write(b"0\r\n\r\n")
            self.wfile.flush()
        except OSError:
            self.close_connection = True
