#!/usr/bin/env python3
"""Build a reverse-direction CodeQL -> SQLite source map and run a 2-way self-audit
against analysis/recovery/index.sqlite (strictly read-only and rerbr-quarantined).

Usage:
  python3 analysis/tools/build_codeql_map.py [--rebuild-db] [--report-json out/codeql/audit_report.json]
"""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import os
import re
import sqlite3
import subprocess
import sys
import zipfile
from collections import Counter, defaultdict
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
ROOT = TOOLS_DIR.parent.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import map_query  # noqa: E402
import rust_inventory  # noqa: E402

CODEQL_DIR = ROOT / "analysis" / "codeql"
OUT_CODEQL = ROOT / "out" / "codeql"
RECOVERY_DB = ROOT / "analysis" / "recovery" / "index.sqlite"
GAME_DIR = ROOT / "out" / "rbr_game"
REF_DIR = (ROOT / "out" / "ref").resolve()


def default_recovery_db() -> Path:
    env_db = os.environ.get("RBR_RECOVERY_DB", "").strip()
    return Path(env_db) if env_db else RECOVERY_DB


QUERIES = [
    ("functions", "export_functions.ql"),
    ("types", "export_types.ql"),
    ("calls", "export_calls.ql"),
    ("string_keys", "export_string_keys.ql"),
    ("numeric_constants", "export_numeric_constants.ql"),
    ("comments", "export_comments.ql"),
]

ARTIFACT_ALIASES: dict[str, str] = map_query.ARTIFACT_ALIASES

RE_PROV_PAIR = re.compile(
    r"\b([A-Za-z0-9_.]+)\s*(?::|!)\s*0x([0-9a-fA-F]{6,16})\b"
)
RE_RAW_HEX = re.compile(r"\b0x([0-9a-fA-F]{6,16})\b")


def run(cmd: list[str], cwd: Path | None = None) -> None:
    print(f"$ {' '.join(cmd)}", flush=True)
    subprocess.run(cmd, cwd=cwd or ROOT, check=True)


def infer_crate(rel_path: str) -> str:
    parts = Path(rel_path).parts
    if len(parts) >= 2 and parts[0] == "crates":
        return parts[1]
    return parts[0] if parts else ""


_RUST_ESC_MAP = {
    '"': '"',
    "'": "'",
    "\\": "\\",
    "n": "\n",
    "r": "\r",
    "t": "\t",
    "0": "\0",
}
_RUST_RAW_STR_RE = re.compile(r'^(?:b|c)?r(#*)"(.*)"\1$', re.DOTALL)
_RUST_ESC_RE = re.compile(
    r'\\(?:\r?\n[ \t]*|x([0-9a-fA-F]{2})|u\{([0-9a-fA-F_]{1,6})\}|(["\'\\nrt0]))'
)


def _replace_rust_escape(m: re.Match[str]) -> str:
    if m.group(1) is not None:
        return chr(int(m.group(1), 16))
    if m.group(2) is not None:
        cp = int(m.group(2).replace("_", ""), 16)
        return chr(cp) if 0 <= cp <= 0x10FFFF else m.group(0)
    if m.group(3) is not None:
        return _RUST_ESC_MAP[m.group(3)]
    # Line continuation (`\<newline>[ \t]*`) collapses to empty string
    return ""


def unquote_rust_string(raw: str) -> str:
    s = raw.strip()
    m_raw = _RUST_RAW_STR_RE.match(s)
    if m_raw:
        return m_raw.group(2)
    if s.startswith(('b"', 'c"')) and s.endswith('"') and len(s) >= 3:
        return _RUST_ESC_RE.sub(_replace_rust_escape, s[2:-1])
    if s.startswith('"') and s.endswith('"') and len(s) >= 2:
        return _RUST_ESC_RE.sub(_replace_rust_escape, s[1:-1])
    return s


_INT_SUFFIXES = ("u8", "i8", "u16", "i16", "u32", "i32", "u64", "i64", "u128", "i128", "usize", "isize")
_FLOAT_SUFFIXES = ("f32", "f64")


def parse_numeric_literal(raw: str, kind: str) -> float | None:
    s = raw.strip().replace("_", "")
    sign = 1.0
    if s.startswith("-"):
        sign = -1.0
        s = s[1:].strip()
    is_radix_int = s.startswith(("0x", "0X", "0b", "0B", "0o", "0O"))
    if kind == "float" and not is_radix_int:
        for suf in _FLOAT_SUFFIXES:
            if s.endswith(suf):
                s = s[: -len(suf)]
                break
    else:
        for suf in _INT_SUFFIXES:
            if s.endswith(suf):
                s = s[: -len(suf)]
                break
    try:
        if kind == "float" and not is_radix_int:
            return sign * float(s)
        if s.startswith(("0x", "0X")):
            return sign * float(int(s, 16))
        if s.startswith(("0b", "0B")):
            return sign * float(int(s, 2))
        if s.startswith(("0o", "0O")):
            return sign * float(int(s, 8))
        return sign * float(int(s, 10))
    except ValueError:
        return None


_DLL_32_ARTIFACTS: frozenset[str] = frozenset(
    {
        "ngp_dll",
        "hedgehog3d_dll",
        "locomotion_dll",
        "rbr_rx_dll",
        "pacenote_dll",
        "rbrhud_dll",
        "rbrcountdown_dll",
        "rbrcontrols_dll",
        "rsfstub_dll",
    }
)


def _artifact_compatible_with_va(art: str, va: int) -> bool:
    if 0x180000000 <= va <= 0x18FFFFFFF:
        return art == "fmod_dll_x64"
    if 0x140000000 <= va <= 0x14FFFFFFF:
        return art == "ngpfmod_daemon_x64"
    if 0x00400000 <= va <= 0x00800000:
        return art in ("rbr_sse_non4gb", "rbr_sse_4gb", "rbr_sse_4gb_sm3")
    if 0x10000000 <= va <= 0x10FFFFFF:
        return art in _DLL_32_ARTIFACTS
    return False


def infer_artifact_from_va(va: int, text_low: str) -> str | None:
    if 0x180000000 <= va <= 0x18FFFFFFF:
        return "fmod_dll_x64"
    if 0x140000000 <= va <= 0x14FFFFFFF:
        return "ngpfmod_daemon_x64"
    if 0x00400000 <= va <= 0x00800000:
        return "rbr_sse_non4gb"
    if 0x10000000 <= va <= 0x10FFFFFF:
        if "rbr_rx" in text_low or "btb" in text_low or "rxtrack" in text_low:
            return "rbr_rx_dll"
        if "hedgehog" in text_low or "hh3d" in text_low or "sgc" in text_low or "lbs" in text_low:
            return "hedgehog3d_dll"
        if "locomotion" in text_low or "sga" in text_low:
            return "locomotion_dll"
        if "pacenote" in text_low:
            return "pacenote_dll"
        if "rbrhud" in text_low:
            return "rbrhud_dll"
        if "rbrcontrols" in text_low:
            return "rbrcontrols_dll"
        if "rbrcountdown" in text_low:
            return "rbrcountdown_dll"
        if "rsfstub" in text_low:
            return "rsfstub_dll"
        if "ngp" in text_low:
            return "ngp_dll"
        # Ambiguous 0x10000000-base DLL VA without explicit DLL context: never default to ngp_dll.
        return None
    return None


def extract_comment_va_anchors(text: str) -> list[tuple[str, int, str]]:
    """Extract `(artifact_id, va, anchor_kind)` triples from a comment, preserving mixed-line bare VAs
    while never letting unknown explicit `<prefix>!0x...` tokens fall through to `ngp_dll`."""
    text_low = text.lower()
    is_prov = "provenance:" in text_low
    matched_vas: list[tuple[str, int, str]] = []
    covered_spans: list[tuple[int, int]] = []
    known_art_positions: list[tuple[int, str]] = []

    for m in RE_PROV_PAIR.finditer(text):
        covered_spans.append((m.start(), m.end()))
        art_raw = m.group(1).lower()
        art = ARTIFACT_ALIASES.get(art_raw)
        if not art:
            # Explicit unknown prefix: cover span so RE_RAW_HEX will NOT misattribute it.
            continue
        va = int(m.group(2), 16)
        kind = "provenance_tag" if is_prov else "qualified_comment"
        matched_vas.append((art, va, kind))
        known_art_positions.append((m.end(), art))

    for m in RE_RAW_HEX.finditer(text):
        ms, me = m.start(), m.end()
        if any(cs <= ms and me <= ce for cs, ce in covered_spans):
            continue
        va = int(m.group(1), 16)
        # Prefer the most recent preceding explicit artifact on this line if address-band compatible.
        art: str | None = None
        for pos, k_art in reversed(known_art_positions):
            if pos <= ms and _artifact_compatible_with_va(k_art, va):
                art = k_art
                break
        if art is None:
            art = infer_artifact_from_va(va, text_low)
        if art:
            matched_vas.append((art, va, "inline_va"))
    return matched_vas


def sync_ours_source() -> Path:
    src_dir = OUT_CODEQL / "ours-src"
    src_dir.mkdir(parents=True, exist_ok=True)
    run(
        [
            "rsync",
            "-a",
            "--delete",
            str(ROOT / "Cargo.toml"),
            str(ROOT / "Cargo.lock"),
            str(ROOT / "crates"),
            str(src_dir) + "/",
        ]
    )
    return src_dir


def ensure_db(db_dir: Path, rebuild: bool) -> None:
    if db_dir.is_dir() and (db_dir / "codeql-database.yml").is_file() and not rebuild:
        print(f"Reusing existing CodeQL DB: {db_dir}", flush=True)
        return
    src_dir = sync_ours_source()
    target_dir = OUT_CODEQL / "ours-target"
    target_dir.mkdir(parents=True, exist_ok=True)
    run(
        [
            "codeql",
            "database",
            "create",
            str(db_dir),
            "--language=rust",
            f"--source-root={src_dir}",
            "--overwrite",
            f"--extractor-option=cargo_target_dir={target_dir}",
        ]
    )


def run_queries(db_dir: Path, csv_dir: Path) -> dict[str, Path]:
    csv_dir.mkdir(parents=True, exist_ok=True)
    out_csvs: dict[str, Path] = {}
    for name, ql_file in QUERIES:
        ql_path = CODEQL_DIR / ql_file
        bqrs_path = csv_dir / f"{name}.bqrs"
        csv_path = csv_dir / f"{name}.csv"
        run(
            [
                "codeql",
                "query",
                "run",
                f"--database={db_dir}",
                f"--output={bqrs_path}",
                str(ql_path),
            ]
        )
        run(
            [
                "codeql",
                "bqrs",
                "decode",
                "--format=csv",
                f"--output={csv_path}",
                str(bqrs_path),
            ]
        )
        out_csvs[name] = csv_path
    return out_csvs


def extract_rust_doc_comments(text: str) -> list[tuple[int, str, bool]]:
    """Lex Rust source and extract `(1-based lineno, text, is_inner_doc)` for `///`, `//!`, `/**`, `/*!` doc comments.

    Respects normal/byte/C strings, raw strings (`r#"..."#`, `br#"..."#`, `cr#"..."#`), char literals,
    and nested `/* ... */` block comments so string literals and non-doc `////` / `/**/` / `/***` comments are ignored.
    """
    out: list[tuple[int, str, bool]] = []
    n = len(text)
    i = 0
    lineno = 1

    while i < n:
        ch = text[i]
        if ch == "\n":
            lineno += 1
            i += 1
            continue

        # Raw string literal: r"...", r#"..."#, br#"..."#, cr#"..."#
        nxt2 = text[i : i + 2]
        if (ch == "r" or nxt2 in ("br", "cr")) and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == "_")):
            start = i + (2 if nxt2 in ("br", "cr") else 1)
            j = start
            while j < n and text[j] == "#":
                j += 1
            if j < n and text[j] == '"':
                hashes = j - start
                closing = '"' + "#" * hashes
                i = j + 1
                while i < n:
                    if text.startswith(closing, i):
                        i += len(closing)
                        break
                    if text[i] == "\n":
                        lineno += 1
                    i += 1
                continue

        # Normal / byte / C string literal
        if ch == '"':
            i += 1
            while i < n:
                c = text[i]
                if c == "\\":
                    if i + 1 < n and text[i + 1] == "\n":
                        lineno += 1
                    i += 2
                    continue
                if c == "\n":
                    lineno += 1
                elif c == '"':
                    i += 1
                    break
                i += 1
            continue

        # Char literal (avoid confusing Rust lifetimes `'a` / `'static`)
        if ch == "'":
            if i + 1 < n and text[i + 1] == "\\":
                k = i + 2
                while k < n and k < i + 14 and text[k] not in ("'", "\n"):
                    k += 1
                if k < n and text[k] == "'":
                    i = k + 1
                    continue
            elif i + 2 < n and text[i + 1] != "\n" and text[i + 2] == "'":
                i += 3
                continue
            i += 1
            continue

        # Line comment (`//`, `///`, `//!`, `////`)
        if nxt2 == "//":
            eol = text.find("\n", i)
            end = n if eol == -1 else eol
            if text[i : i + 3] == "//!":
                out.append((lineno, text[i:end], True))
            elif text[i : i + 3] == "///" and (i + 3 >= end or text[i + 3] != "/"):
                out.append((lineno, text[i:end], False))
            i = end
            continue

        # Block comment (`/*`, `/**`, `/*!`, nested)
        if nxt2 == "/*":
            is_inner = text[i : i + 3] == "/*!"
            is_outer = text[i : i + 3] == "/**" and i + 3 < n and text[i + 3] not in ("*", "/")
            is_doc = is_inner or is_outer
            buf: list[str] = ["/*"] if is_doc else []
            depth = 1
            i += 2
            while i < n and depth > 0:
                c2 = text[i : i + 2]
                if c2 == "/*":
                    depth += 1
                    if is_doc:
                        buf.append("/*")
                    i += 2
                elif c2 == "*/":
                    depth -= 1
                    if is_doc:
                        buf.append("*/")
                    i += 2
                elif text[i] == "\n":
                    if is_doc and buf:
                        out.append((lineno, "".join(buf), is_inner))
                        buf = []
                    lineno += 1
                    i += 1
                else:
                    if is_doc:
                        buf.append(text[i])
                    i += 1
            if is_doc and buf:
                out.append((lineno, "".join(buf), is_inner))
            continue

        i += 1
    return out


def _resolve_source_info(
    rel: str,
    src_root: Path | None,
    cache: dict[str, tuple[set[int], list[str], str] | None],
) -> tuple[set[int], list[str], str] | None:
    """Return `(prod_lines_set, raw_lines, full_text)` for a `.rs` file if readable from the indexed snapshot."""
    if rel in cache:
        return cache[rel]
    if not rel.endswith(".rs"):
        cache[rel] = None
        return None
    candidates = [src_root / rel] if src_root is not None else [OUT_CODEQL / "ours-src" / rel, ROOT / rel]
    for p in candidates:
        if p.is_file():
            text = p.read_text(encoding="utf-8", errors="replace")
            prod = rust_inventory.split_prod_lines(text, is_rust=True)
            info = ({ln for ln, _ in prod}, text.splitlines(), text)
            cache[rel] = info
            return info
    cache[rel] = None
    return None


def _resolve_prod_lines_for_file(
    rel: str,
    src_root: Path | None,
    cache: dict[str, tuple[set[int], list[str], str] | None],
) -> set[int] | None:
    info = _resolve_source_info(rel, src_root, cache)
    return info[0] if info is not None else None


def build_sqlite(csvs: dict[str, Path], out_db: Path, *, src_root: Path | None = None) -> None:
    tmp_db = out_db.with_suffix(".sqlite.tmp")
    if tmp_db.exists():
        tmp_db.unlink()

    conn = sqlite3.connect(tmp_db)
    cur = conn.cursor()
    cur.executescript(
        """
        PRAGMA journal_mode = OFF;
        PRAGMA synchronous = OFF;

        CREATE TABLE crates (
            name TEXT PRIMARY KEY,
            file_count INTEGER NOT NULL,
            fn_count INTEGER NOT NULL,
            type_count INTEGER NOT NULL
        );

        CREATE TABLE functions (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            crate TEXT NOT NULL,
            file TEXT NOT NULL,
            start_line INTEGER NOT NULL,
            end_line INTEGER NOT NULL,
            name TEXT NOT NULL,
            impl_target TEXT NOT NULL,
            qual_name TEXT NOT NULL,
            visibility TEXT NOT NULL,
            is_test INTEGER NOT NULL
        );
        CREATE INDEX idx_functions_file_line ON functions(file, start_line, end_line);
        CREATE INDEX idx_functions_crate ON functions(crate);

        CREATE TABLE types (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            crate TEXT NOT NULL,
            file TEXT NOT NULL,
            start_line INTEGER NOT NULL,
            end_line INTEGER NOT NULL,
            kind TEXT NOT NULL,
            name TEXT NOT NULL,
            member_count INTEGER NOT NULL
        );
        CREATE INDEX idx_types_crate ON types(crate);

        CREATE TABLE call_edges (
            caller_crate TEXT NOT NULL,
            caller_file TEXT NOT NULL,
            caller_line INTEGER NOT NULL,
            caller_name TEXT NOT NULL,
            callee_crate TEXT NOT NULL,
            callee_file TEXT NOT NULL,
            callee_line INTEGER NOT NULL,
            callee_name TEXT NOT NULL,
            call_line INTEGER NOT NULL
        );
        CREATE INDEX idx_calls_caller ON call_edges(caller_file, caller_name);
        CREATE INDEX idx_calls_callee ON call_edges(callee_file, callee_name);

        CREATE TABLE string_keys (
            crate TEXT NOT NULL,
            file TEXT NOT NULL,
            line INTEGER NOT NULL,
            fn_name TEXT NOT NULL,
            fn_line INTEGER NOT NULL,
            raw_literal TEXT NOT NULL,
            value TEXT NOT NULL,
            is_test INTEGER NOT NULL DEFAULT 0
        );
        CREATE INDEX idx_string_keys_val ON string_keys(value);
        CREATE INDEX idx_string_keys_crate ON string_keys(crate);

        CREATE TABLE numeric_constants (
            crate TEXT NOT NULL,
            file TEXT NOT NULL,
            line INTEGER NOT NULL,
            fn_name TEXT NOT NULL,
            fn_line INTEGER NOT NULL,
            kind TEXT NOT NULL,
            raw_literal TEXT NOT NULL,
            numeric_val REAL
        );
        CREATE INDEX idx_num_consts_crate ON numeric_constants(crate);

        CREATE TABLE va_anchors (
            crate TEXT NOT NULL,
            file TEXT NOT NULL,
            line INTEGER NOT NULL,
            fn_name TEXT NOT NULL,
            artifact_id TEXT NOT NULL,
            va INTEGER NOT NULL,
            va_hex TEXT NOT NULL,
            anchor_kind TEXT NOT NULL,
            raw_comment TEXT NOT NULL,
            is_test INTEGER NOT NULL DEFAULT 0
        );
        CREATE INDEX idx_va_anchors_key ON va_anchors(artifact_id, va);
        CREATE INDEX idx_va_anchors_file ON va_anchors(file, fn_name);
        """
    )

    crate_files: dict[str, set[str]] = defaultdict(set)
    crate_fns: Counter[str] = Counter()
    crate_types: Counter[str] = Counter()
    fns_by_file: dict[str, list[tuple[int, int, str, int]]] = defaultdict(list)
    src_info_cache: dict[str, tuple[set[int], list[str], str] | None] = {}
    indexed_rs_files: set[str] = set()

    def _is_test_path(rel: str) -> bool:
        return "/tests/" in rel or rel.endswith("_test.rs")

    def _line_in_test_fn(rel: str, line: int) -> bool:
        for sline, eline, _qual, it in fns_by_file.get(rel, ()):
            if sline <= line <= eline and it == 1:
                return True
        return False

    with csvs["functions"].open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = []
        for r in reader:
            rel = r["file"]
            crate = infer_crate(rel)
            sline = int(r["start_line"])
            eline = int(r["end_line"])
            name = r["name"]
            impl_t = r["impl_target"]
            qual = f"{impl_t}::{name}" if impl_t else name
            vis = r["visibility"]
            raw_is_test = r.get("is_test")
            ql_is_test = bool(raw_is_test is not None and str(raw_is_test).strip() != "" and int(raw_is_test) != 0)
            prod_lines = _resolve_prod_lines_for_file(rel, src_root, src_info_cache)
            src_is_test = prod_lines is not None and (sline not in prod_lines or eline not in prod_lines)
            is_test = 1 if (ql_is_test or _is_test_path(rel) or src_is_test) else 0
            rows.append((crate, rel, sline, eline, name, impl_t, qual, vis, is_test))
            crate_files[crate].add(rel)
            if rel.endswith(".rs"):
                indexed_rs_files.add(rel)
            crate_fns[crate] += 1
            fns_by_file[rel].append((sline, eline, qual, is_test))
        cur.executemany(
            "INSERT INTO functions (crate,file,start_line,end_line,name,impl_target,qual_name,visibility,is_test) "
            "VALUES (?,?,?,?,?,?,?,?,?)",
            rows,
        )

    for rel in fns_by_file:
        fns_by_file[rel].sort()

    with csvs["types"].open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = []
        for r in reader:
            rel = r["file"]
            crate = infer_crate(rel)
            rows.append(
                (
                    crate,
                    rel,
                    int(r["start_line"]),
                    int(r["end_line"]),
                    r["kind"],
                    r["name"],
                    int(r["member_count"]),
                )
            )
            crate_files[crate].add(rel)
            if rel.endswith(".rs"):
                indexed_rs_files.add(rel)
            crate_types[crate] += 1
        cur.executemany(
            "INSERT INTO types (crate,file,start_line,end_line,kind,name,member_count) "
            "VALUES (?,?,?,?,?,?,?)",
            rows,
        )

    with csvs["calls"].open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = []
        for r in reader:
            cfile = r["caller_file"]
            tfile = r["callee_file"]
            rows.append(
                (
                    infer_crate(cfile),
                    cfile,
                    int(r["caller_line"]),
                    r["caller_name"],
                    infer_crate(tfile),
                    tfile,
                    int(r["callee_line"]),
                    r["callee_name"],
                    int(r["call_line"]),
                )
            )
        cur.executemany(
            "INSERT INTO call_edges VALUES (?,?,?,?,?,?,?,?,?)",
            rows,
        )

    with csvs["string_keys"].open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = []
        for r in reader:
            rel = r["file"]
            line = int(r["line"])
            raw = r["literal"]
            val = unquote_rust_string(raw)
            prod_lines = _resolve_prod_lines_for_file(rel, src_root, src_info_cache)
            if rel.endswith(".rs"):
                indexed_rs_files.add(rel)
            sk_is_test = (
                1
                if (
                    _is_test_path(rel)
                    or (prod_lines is not None and line not in prod_lines)
                    or _line_in_test_fn(rel, line)
                )
                else 0
            )
            rows.append(
                (
                    infer_crate(rel),
                    rel,
                    line,
                    r["fn_name"],
                    int(r["fn_line"]),
                    raw,
                    val,
                    sk_is_test,
                )
            )
        cur.executemany(
            "INSERT INTO string_keys VALUES (?,?,?,?,?,?,?,?)",
            rows,
        )

    with csvs["numeric_constants"].open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = []
        for r in reader:
            rel = r["file"]
            raw = r["literal"]
            kind = r["kind"]
            rows.append(
                (
                    infer_crate(rel),
                    rel,
                    int(r["line"]),
                    r["fn_name"],
                    int(r["fn_line"]),
                    kind,
                    raw,
                    parse_numeric_literal(raw, kind),
                )
            )
        cur.executemany(
            "INSERT INTO numeric_constants VALUES (?,?,?,?,?,?,?,?)",
            rows,
        )

    _RE_INTERVENING_ITEM = re.compile(
        r"^(?:pub(?:\([^)]*\))?\s+)?(?:struct|enum|const|static|type|trait|impl|mod|use|fn|macro_rules!)\b"
    )

    def resolve_fn_for_comment(rel: str, line: int, *, allow_lookahead: bool = True) -> tuple[str, int]:
        # Either enclosed within a function body/doc-span, or directly preceding a function (within 20 lines
        # with no intervening declaration/statement/block terminator when source lines are available).
        best = ""
        best_is_test = 0
        for sline, eline, qual, it in fns_by_file.get(rel, []):
            if sline <= line <= eline:
                best = qual
                best_is_test = it
            elif allow_lookahead and line < sline <= line + 20 and not best:
                sinfo = _resolve_source_info(rel, src_root, src_info_cache)
                if sinfo is not None:
                    raw_lines = sinfo[1]
                    blocked = False
                    for k in range(line + 1, sline):
                        if 1 <= k <= len(raw_lines):
                            ls = raw_lines[k - 1].strip()
                            if not ls or ls.startswith(("//", "/*", "*", "*/", "#[")):
                                continue
                            if _RE_INTERVENING_ITEM.match(ls) or ls.endswith((";", "{", "}")):
                                blocked = True
                                break
                    if blocked:
                        return "", 0
                return qual, it
        return best, best_is_test

    seen_anchors: set[tuple[str, int, str, int]] = set()
    va_rows: list[tuple[str, str, int, str, str, int, str, str, str, int]] = []

    def _record_comment_anchors(rel: str, line: int, text: str, *, is_inner_doc: bool = False) -> None:
        matched_vas = extract_comment_va_anchors(text)
        if not matched_vas:
            return
        crate = infer_crate(rel)
        fn_name, fn_is_test = resolve_fn_for_comment(rel, line, allow_lookahead=not is_inner_doc)
        prod_lines = _resolve_prod_lines_for_file(rel, src_root, src_info_cache)
        va_is_test = (
            1
            if (
                _is_test_path(rel)
                or (prod_lines is not None and line not in prod_lines)
                or fn_is_test == 1
            )
            else 0
        )
        for art, va, kind in matched_vas:
            key = (rel, line, art, va)
            if key in seen_anchors:
                continue
            seen_anchors.add(key)
            va_hex = f"0x{va:08x}" if va <= 0xFFFFFFFF else f"0x{va:09x}"
            va_rows.append((crate, rel, line, fn_name, art, va, va_hex, kind, text.strip(), va_is_test))

    with csvs["comments"].open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rel = r["file"]
            if rel.endswith(".rs"):
                indexed_rs_files.add(rel)
            _record_comment_anchors(rel, int(r["line"]), r["text"], is_inner_doc=False)

    # Supplement `comments.csv` with Rust doc comments (`///`, `//!`, `/**`, `/*!`) because
    # `codeql/rust-all 0.2.26` stores them in `DocComment` (no `text` column) rather than `Comment`.
    if src_root is not None and (src_root / "crates").is_dir():
        for p in sorted((src_root / "crates").rglob("*.rs")):
            if p.is_file():
                indexed_rs_files.add(p.relative_to(src_root).as_posix())

    for rel in sorted(indexed_rs_files):
        sinfo = _resolve_source_info(rel, src_root, src_info_cache)
        if sinfo is None:
            continue
        for doc_line, doc_text, is_inner in extract_rust_doc_comments(sinfo[2]):
            _record_comment_anchors(rel, doc_line, doc_text, is_inner_doc=is_inner)

    cur.executemany(
        "INSERT INTO va_anchors VALUES (?,?,?,?,?,?,?,?,?,?)",
        va_rows,
    )

    all_crates = sorted(set(crate_files.keys()) | set(crate_fns.keys()) | set(crate_types.keys()))
    cur.executemany(
        "INSERT INTO crates VALUES (?,?,?,?)",
        [(c, len(crate_files[c]), crate_fns[c], crate_types[c]) for c in all_crates],
    )

    cur.execute("ANALYZE")
    conn.commit()
    conn.close()
    tmp_db.replace(out_db)
    print(f"Built {out_db} ({out_db.stat().st_size / (1024 * 1024):.2f} MB)", flush=True)


def _strip_lsp_comment(line: str) -> str:
    """Strip `;` comments from a `.lsp` line outside double-quoted strings."""
    in_str = False
    for i, ch in enumerate(line):
        if ch == '"':
            in_str = not in_str
        elif ch == ";" and not in_str:
            return line[:i]
    return line


def parse_lsp_keys_from_text(text: str) -> dict[str, int]:
    """Count uncommented `.lsp` keys (including `(Key ...`, `Key val`, and named sub-blocks `Block ("..."`)."""
    key_counts: Counter[str] = Counter()
    re_key = re.compile(r"^\s*\(\s*([A-Za-z][A-Za-z0-9_]*)\b")
    re_kv = re.compile(r'^\s*([A-Za-z][A-Za-z0-9_]*)\s+[-0-9."(]')
    for raw_line in text.splitlines():
        line = _strip_lsp_comment(raw_line)
        if not line.strip():
            continue
        m = re_key.match(line)
        if m:
            key_counts[m.group(1)] += 1
            continue
        m = re_kv.match(line)
        if m:
            key_counts[m.group(1)] += 1
    return dict(key_counts)


def collect_real_lsp_keys() -> dict[str, int]:
    """Scan all real .lsp files in out/rbr_game/physics.rbz and Physics/ to count keys."""
    key_counts: Counter[str] = Counter()

    def scan_text(text: str) -> None:
        key_counts.update(parse_lsp_keys_from_text(text))

    phys_rbz = GAME_DIR / "physics.rbz"
    if phys_rbz.is_file():
        with zipfile.ZipFile(phys_rbz) as zf:
            for info in zf.infolist():
                if info.filename.lower().endswith(".lsp"):
                    scan_text(zf.read(info.filename).decode("latin-1", "ignore"))

    phys_dir = GAME_DIR / "Physics"
    if phys_dir.is_dir():
        for p in phys_dir.rglob("*.lsp"):
            scan_text(p.read_bytes().decode("latin-1", "ignore"))
        for p in phys_dir.rglob("*.rbz"):
            try:
                with zipfile.ZipFile(p) as zf:
                    for info in zf.infolist():
                        if info.filename.lower().endswith(".lsp"):
                            scan_text(zf.read(info.filename).decode("latin-1", "ignore"))
            except zipfile.BadZipFile:
                pass
    return dict(key_counts)


def open_recovery_ro(db_path: Path | None = None) -> sqlite3.Connection:
    """Open the recovery map strictly read-only, rejecting `out/ref/` and enforcing quarantine + authorizer."""
    resolved = (db_path if db_path is not None else default_recovery_db()).resolve()
    if resolved == REF_DIR or REF_DIR in resolved.parents:
        raise PermissionError(f"Refusing to open holdout path under out/ref/: {resolved}")
    return map_query.open_ro(resolved)


def run_two_way_audit(ours_db: Path, report_json: Path | None) -> None:
    oc = sqlite3.connect(ours_db)
    rc = open_recovery_ro()
    try:
        _run_two_way_audit_impl(oc, rc, report_json)
    finally:
        oc.close()
        rc.close()


def _run_two_way_audit_impl(oc: sqlite3.Connection, rc: sqlite3.Connection, report_json: Path | None) -> None:

    print("\n=== OURS.SQLITE SUMMARY ===")
    for tbl in ("crates", "functions", "types", "call_edges", "string_keys", "numeric_constants", "va_anchors"):
        cnt = oc.execute(f"SELECT COUNT(*) FROM {tbl}").fetchone()[0]
        print(f"  {tbl:20s} {cnt:8d}")

    print("\n=== PER-CRATE BREAKDOWN ===")
    for row in oc.execute("SELECT name, file_count, fn_count, type_count FROM crates ORDER BY name"):
        print(f"  {row[0]:16s} files={row[1]:3d}  fns={row[2]:4d}  types={row[3]:3d}")

    # Restrict anchors to production code (prefer exact source-derived `va_anchors.is_test`, with line-range fallback).
    va_cols = {r[1] for r in oc.execute("PRAGMA table_info(va_anchors)")}
    sk_cols = {r[1] for r in oc.execute("PRAGMA table_info(string_keys)")}
    if "is_test" in va_cols:
        prod_anchor_rows = oc.execute(
            """
            SELECT DISTINCT va.artifact_id, va.va, va.file, va.fn_name
            FROM va_anchors va
            WHERE va.is_test = 0
              AND va.file NOT LIKE '%/tests/%'
              AND va.file NOT LIKE '%_test.rs'
            """
        ).fetchall()
    else:
        prod_anchor_rows = oc.execute(
            """
            SELECT DISTINCT va.artifact_id, va.va, va.file, va.fn_name
            FROM va_anchors va
            WHERE va.file NOT LIKE '%/tests/%'
              AND va.file NOT LIKE '%_test.rs'
              AND NOT EXISTS (
                  SELECT 1 FROM functions fn
                  WHERE fn.file = va.file
                    AND fn.is_test = 1
                    AND (
                        (fn.start_line <= va.line AND va.line <= fn.end_line)
                        OR (va.line < fn.start_line AND fn.start_line <= va.line + 20 AND (fn.qual_name = va.fn_name OR fn.name = va.fn_name))
                    )
              )
            """
        ).fetchall()

    # Load exact non-overlapping function ranges from recovery DB so mid-function prod anchors map to owning entry_va.
    has_fn_ranges = (
        rc.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='function_ranges'").fetchone()
        is not None
    )
    fn_ranges_by_art: dict[str, list[tuple[int, int, int]]] = defaultdict(list)
    if has_fn_ranges:
        for a, rs, re_, entry in rc.execute(
            "SELECT artifact_id, start_va, end_va, entry_va FROM function_ranges ORDER BY artifact_id, start_va"
        ):
            fn_ranges_by_art[a].append((int(rs), int(re_), int(entry)))
    else:
        for a, eva, end_va in rc.execute(
            "SELECT artifact_id, entry_va, end_va FROM functions WHERE address_space = 'ram' AND end_va IS NOT NULL ORDER BY artifact_id, entry_va"
        ):
            fn_ranges_by_art[a].append((int(eva), int(end_va), int(eva)))

    def resolve_anchor_entry(art: str, va: int) -> int:
        rngs = fn_ranges_by_art.get(art)
        if not rngs:
            return va
        idx = bisect.bisect_right(rngs, (va, 1 << 63, 1 << 63)) - 1
        if idx >= 0 and rngs[idx][0] <= va < rngs[idx][1]:
            return rngs[idx][2]
        return va

    ours_anchors: set[tuple[str, int]] = set()
    ours_anchor_files: dict[tuple[str, int], list[str]] = defaultdict(list)
    for art, va, rel, fn_name in prod_anchor_rows:
        va_int = int(va)
        ours_anchors.add((art, va_int))
        ours_anchor_files[(art, va_int)].append(f"{rel}::{fn_name}")
        entry_va = resolve_anchor_entry(art, va_int)
        if entry_va != va_int:
            ours_anchors.add((art, entry_va))
            ours_anchor_files[(art, entry_va)].append(f"{rel}::{fn_name}")

    has_dispositions = (
        rc.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='triage_dispositions'").fetchone()
        is not None
    )
    disp_verdict_map: dict[tuple[str, int], str] = {}
    if has_dispositions:
        for a, eva, vd in rc.execute("SELECT artifact_id, entry_va, verdict FROM triage_dispositions"):
            disp_verdict_map[(a, int(eva))] = vd

    print("\n=== 2-WAY DIFF: BINARY HOOK HANDLERS (NGP.dll & rbr_rx.dll) ===")
    hooks = rc.execute(
        """
        SELECT bh.source_artifact_id, bh.hook_kind, bh.handler_va,
               GROUP_CONCAT(DISTINCT bh.source_module_label) AS modules,
               COUNT(DISTINCT bh.target_va) AS target_cnt,
               MIN(bh.target_va) AS first_target,
               f.name, f.coverage_level, f.subsystem_id, f.notes
        FROM binary_hooks bh
        LEFT JOIN functions f
          ON f.artifact_id = bh.source_artifact_id
         AND f.address_space = 'ram'
         AND f.entry_va = bh.handler_va
        WHERE bh.source_artifact_id IN ('ngp_dll', 'rbr_rx_dll')
          AND bh.handler_va IS NOT NULL
        GROUP BY bh.source_artifact_id, bh.hook_kind, bh.handler_va
        ORDER BY bh.source_artifact_id, bh.hook_kind, bh.handler_va
        """
    ).fetchall()

    anchored_handlers = []
    symbol_only_handlers = []
    non_native_handlers = []
    unmapped_handlers = []
    for row in hooks:
        art, kind, hva, mods, tcnt, first_t, fname, cov, subsys, notes = row
        in_ours = (art, hva) in ours_anchors
        in_syms = cov in ("L3", "L4")
        disp_v = disp_verdict_map.get((art, int(hva)), "")
        notes_low = (notes or "").lower()
        is_non_native = (
            (in_syms and ("non-native:" in notes_low or "subsumed:" in notes_low))
            or disp_v in ("plumbing_irrelevant", "out_of_scope")
        )
        rec = {
            "artifact_id": art,
            "hook_kind": kind,
            "handler_va": f"0x{hva:08x}",
            "modules": mods or "",
            "target_count": tcnt,
            "first_target": f"0x{first_t:08x}" if first_t else "",
            "symbol_name": fname or "",
            "coverage": cov or "L0",
            "subsystem": subsys or "",
            "disposition": disp_v,
            "ours_refs": ours_anchor_files.get((art, hva), []),
            "notes": (notes or "")[:140],
        }
        if in_ours:
            anchored_handlers.append(rec)
        elif is_non_native:
            non_native_handlers.append(rec)
        elif in_syms or disp_v == "ported_unlogged":
            symbol_only_handlers.append(rec)
        else:
            unmapped_handlers.append(rec)

    print(
        f"  Total unique handlers: {len(hooks)} | "
        f"Anchored in ours.sqlite: {len(anchored_handlers)} | "
        f"Curated native/impl: {len(symbol_only_handlers)} | "
        f"Non-native/subsumed: {len(non_native_handlers)} | "
        f"UNMAPPED: {len(unmapped_handlers)}"
    )
    print("\n  Unmapped handlers (ordered by artifact / kind / VA):")
    for rec in unmapped_handlers:
        print(
            f"    {rec['artifact_id']:10s} {rec['hook_kind']:11s} {rec['handler_va']} "
            f"-> target {rec['first_target']} (x{rec['target_count']}) [{rec['modules']}]"
        )

    print("\n=== 2-WAY DIFF: GAP-NGP-DYNAMIC-HOOKS CALLER FUNCTIONS ===")
    dyn_callers = rc.execute(
        """
        SELECT bh.target_artifact_id, bh.source_func_va,
               bh.source_module_label, COUNT(*) AS site_cnt,
               f.name, f.coverage_level
        FROM binary_hooks bh
        LEFT JOIN functions f
          ON f.artifact_id = bh.source_artifact_id
         AND f.address_space = 'ram'
         AND f.entry_va = bh.source_func_va
        WHERE bh.source_artifact_id = 'ngp_dll' AND bh.hook_kind = 'unresolved_dynamic'
        GROUP BY bh.target_artifact_id, bh.source_func_va, bh.source_module_label
        ORDER BY site_cnt DESC
        """
    ).fetchall()
    dyn_list = []
    for target_art, sfva, mod, cnt, fname, cov in dyn_callers:
        va_s = f"0x{sfva:08x}" if sfva else "NULL"
        print(
            f"    ngp_dll:{va_s} -> {target_art:14s} sites={cnt:3d} "
            f"[{mod or ''}] name={fname or '-'} cov={cov or 'L0'}"
        )
        dyn_list.append(
            {
                "source_func_va": va_s,
                "target_artifact_id": target_art,
                "module": mod or "",
                "sites": cnt,
                "name": fname or "",
                "coverage": cov or "L0",
            }
        )

    print("\n=== 2-WAY DIFF: REAL NGP *_NGP .LSP KEYS vs OURS.SQLITE STRING_KEYS ===")
    lsp_keys = collect_real_lsp_keys()
    if "is_test" in sk_cols:
        ours_str_raw = {
            row[0]
            for row in oc.execute(
                """
                SELECT DISTINCT sk.value
                FROM string_keys sk
                WHERE sk.crate IN ('rbr-physics', 'rbr-formats')
                  AND sk.is_test = 0
                  AND sk.file NOT LIKE '%/tests/%'
                  AND sk.file NOT LIKE '%_test.rs'
                """
            )
        }
    else:
        ours_str_raw = {
            row[0]
            for row in oc.execute(
                """
                SELECT DISTINCT sk.value
                FROM string_keys sk
                WHERE sk.crate IN ('rbr-physics', 'rbr-formats')
                  AND sk.file NOT LIKE '%/tests/%'
                  AND sk.file NOT LIKE '%_test.rs'
                  AND NOT EXISTS (
                      SELECT 1 FROM functions fn
                      WHERE fn.file = sk.file
                        AND fn.start_line = sk.fn_line
                        AND fn.is_test = 1
                  )
                """
            )
        }
    ours_str_low = {s.lower() for s in ours_str_raw}
    # Expand Rust `format!()` dynamic key templates ONLY when BOTH the format template literal and
    # the argument prefixes/tags actually exist in CodeQL-extracted `string_keys`.
    brake_tags = [t for t in ("LF", "RF", "LR", "RR") if t.lower() in ours_str_low]
    if brake_tags:
        if "brakepistonarea_{brake_tag}_ngp" in ours_str_low:
            for t in brake_tags:
                ours_str_low.add(f"brakepistonarea_{t.lower()}_ngp")
        if "brakeradiuseff_{brake_tag}_ngp" in ours_str_low:
            for t in brake_tags:
                ours_str_low.add(f"brakeradiuseff_{t.lower()}_ngp")
        if "{prefix}_{brake_tag}_ngp" in ours_str_low:
            for pref in (
                "BrakeMass",
                "BrakeConvFtr",
                "BrakeLayerMassPct",
                "BrakeSpecHeat",
                "BrakeHeatAbsRatio",
                "BrakePlateArea",
                "BrakeVentArea",
                "BrakeIntConvec",
            ):
                if pref.lower() in ours_str_low:
                    for t in brake_tags:
                        ours_str_low.add(f"{pref.lower()}_{t.lower()}_ngp")
    if "tq_{i:02}_ngp" in ours_str_low:
        for i in range(16):
            ours_str_low.add(f"tq_{i:02d}_ngp")
    if "tq_{i:02}_rpm_ngp" in ours_str_low:
        for i in range(16):
            ours_str_low.add(f"tq_{i:02d}_rpm_ngp")
    has_diff_min_tpl = any(
        re.fullmatch(r"\{[^}]*prefix\}diffmaplockpctmin_ngp", s) for s in ours_str_low
    )
    has_diff_max_tpl = any(
        re.fullmatch(r"\{[^}]*prefix\}diffmaplockpctmax_ngp", s) for s in ours_str_low
    )
    for diff_pref in ("Center", "Front", "Rear"):
        if diff_pref.lower() in ours_str_low:
            if has_diff_min_tpl:
                ours_str_low.add(f"{diff_pref.lower()}diffmaplockpctmin_ngp")
            if has_diff_max_tpl:
                ours_str_low.add(f"{diff_pref.lower()}diffmaplockpctmax_ngp")
    for oil_tpl, oil_base in (
        ("maxoilgalleryflowpressure_{i:02}_ngp", "maxoilgalleryflowpressure"),
        ("minoilgalleryflowpressure_{i:02}_ngp", "minoilgalleryflowpressure"),
        ("minoilflowratepercentage_{i:02}_ngp", "minoilflowratepercentage"),
    ):
        if oil_tpl in ours_str_low:
            for i in range(4):
                ours_str_low.add(f"{oil_base}_{i:02d}_ngp")

    ngp_keys = sorted(k for k in lsp_keys if k.endswith("_NGP"))
    present_ngp = [k for k in ngp_keys if k.lower() in ours_str_low]
    missing_ngp = [(k, lsp_keys[k]) for k in ngp_keys if k.lower() not in ours_str_low]
    print(f"  Distinct *_NGP .lsp keys in out/rbr_game: {len(ngp_keys)} | Parsed in ours: {len(present_ngp)} | Missing: {len(missing_ngp)}")
    for k, cnt in sorted(missing_ngp, key=lambda x: (-x[1], x[0]))[:45]:
        print(f"    MISSING {k:42s} (occurrences={cnt})")

    print("\n=== OURS -> BINARY: NON-TEST FUNCTION ANCHOR COVERAGE ===")
    crate_names = [row[0] for row in oc.execute("SELECT name FROM crates ORDER BY name")]
    for crate in crate_names:
        tot = oc.execute(
            "SELECT COUNT(*) FROM functions WHERE crate=? AND is_test=0", (crate,)
        ).fetchone()[0]
        if "is_test" in va_cols:
            anc = oc.execute(
                """
                SELECT COUNT(DISTINCT va.file || '::' || va.fn_name)
                FROM va_anchors va
                WHERE va.crate = ?
                  AND va.fn_name != ''
                  AND va.is_test = 0
                  AND va.file NOT LIKE '%/tests/%'
                  AND va.file NOT LIKE '%_test.rs'
                """,
                (crate,),
            ).fetchone()[0]
        else:
            anc = oc.execute(
                """
                SELECT COUNT(DISTINCT va.file || '::' || va.fn_name)
                FROM va_anchors va
                WHERE va.crate = ?
                  AND va.fn_name != ''
                  AND va.file NOT LIKE '%/tests/%'
                  AND va.file NOT LIKE '%_test.rs'
                  AND NOT EXISTS (
                      SELECT 1 FROM functions fn
                      WHERE fn.file = va.file
                        AND fn.is_test = 1
                        AND (
                            (fn.start_line <= va.line AND va.line <= fn.end_line)
                            OR (va.line < fn.start_line AND fn.start_line <= va.line + 20 AND (fn.qual_name = va.fn_name OR fn.name = va.fn_name))
                        )
                  )
                """,
                (crate,),
            ).fetchone()[0]
        print(f"  {crate:14s} non_test_fns={tot:4d}  anchored_fns={anc:3d}")

    # Schema v2 non-destructive core-engine & subsystem summary (joined downstream with ours.sqlite)
    has_triage = rc.execute(
        "SELECT 1 FROM sqlite_master WHERE type='table' AND name='function_triage'"
    ).fetchone() is not None
    core_summary_list = []
    subsys_summary_list = []
    frontier_count = 0
    if has_triage:
        rust_by_art: dict[str, tuple[int, float]] = {}
        for art_id, eva, bbytes in rc.execute(
            "SELECT artifact_id, entry_va, body_bytes FROM function_triage WHERE triage_bucket = 'in_scope_game'"
        ):
            if (art_id, eva) in ours_anchors:
                prev_c, prev_b = rust_by_art.get(art_id, (0, 0.0))
                rust_by_art[art_id] = (prev_c + 1, prev_b + bbytes / 1024.0)

        print("\n=== SCHEMA V2: CORE ENGINE COVERAGE (v_core_engine_summary + ours.sqlite) ===")
        for art_id, cfns, ckb, sub_fns, sub_kb, l34_fns, l34_kb, l34_pct in rc.execute(
            "SELECT artifact_id, core_fns, core_kb, substantive_fns_gt128, substantive_kb, l34_fns, l34_kb, l34_pct_kb "
            "FROM v_core_engine_summary ORDER BY artifact_id"
        ):
            rfns, rkb = rust_by_art.get(art_id, (0, 0.0))
            print(
                f"  {art_id:20s} core={cfns:5d} ({ckb:6.1f} KB, >128B={sub_fns:4d})  "
                f"L3/L4={l34_fns:3d} ({l34_kb:5.1f} KB / {l34_pct:4.1f}%)  "
                f"Rust-anchored={rfns:3d} ({rkb:5.1f} KB)"
            )
            core_summary_list.append(
                {
                    "artifact_id": art_id,
                    "core_fns": cfns,
                    "core_kb": ckb,
                    "substantive_fns_gt128": sub_fns,
                    "substantive_kb": sub_kb,
                    "l34_fns": l34_fns,
                    "l34_kb": l34_kb,
                    "l34_pct_kb": l34_pct,
                    "rust_anchored_fns": rfns,
                    "rust_anchored_kb": round(rkb, 1),
                }
            )

        print("\n=== SCHEMA V2: SUBSYSTEM COVERAGE (v_subsystem_coverage) ===")
        for sub_id, cfns, ckb, sub_fns, l34_fns, l34_kb, l34_pct in rc.execute(
            "SELECT subsystem_id, core_fns, core_kb, substantive_fns, l34_fns, l34_kb, l34_pct_kb "
            "FROM v_subsystem_coverage"
        ):
            print(
                f"  {sub_id:22s} core={cfns:5d} ({ckb:6.1f} KB, >128B={sub_fns:4d})  "
                f"L3/L4={l34_fns:3d} ({l34_kb:5.1f} KB / {l34_pct:4.1f}%)"
            )
            subsys_summary_list.append(
                {
                    "subsystem_id": sub_id,
                    "core_fns": cfns,
                    "core_kb": ckb,
                    "substantive_fns": sub_fns,
                    "l34_fns": l34_fns,
                    "l34_kb": l34_kb,
                    "l34_pct_kb": l34_pct,
                }
            )

        frontier_count = rc.execute("SELECT COUNT(*) FROM v_l34_frontier").fetchone()[0]
        print(f"\n=== SCHEMA V2: 1-HOP L3/L4 FRONTIER (v_l34_frontier) ===\n  Total >128B uncovered core callees: {frontier_count}")

    consequential_summary_list = []
    has_conseq = (
        rc.execute("SELECT 1 FROM sqlite_master WHERE type='view' AND name='v_consequential_coverage'").fetchone()
        is not None
    )
    if has_conseq:
        print("\n=== STAGE 1A/1C: CONSEQUENTIAL COVERAGE (v_consequential_coverage) ===")
        for r in rc.execute("SELECT * FROM v_consequential_coverage"):
            row_d = dict(r)
            consequential_summary_list.append(row_d)
            cmin = f"{row_d['min_consequential_pct_kb']:>5.1f}%" if row_d.get("min_consequential_pct_kb") is not None else "   n/a"
            cmax = f"{row_d['max_consequential_pct_kb']:>5.1f}%" if row_d.get("max_consequential_pct_kb") is not None else "   n/a"
            print(
                f"  {row_d['artifact_id']:19s} [{row_d['triage_bucket']:16s}] tot={row_d['total_kb']:>6.1f}KB  "
                f"ver={row_d['ported_verified_kb']:>5.1f} unlog={row_d['ported_unlogged_kb']:>5.1f} "
                f"miss={row_d['missing_consequential_kb']:>5.1f} undec={row_d['undecided_kb']:>6.1f}  "
                f"dec={row_d['decided_pct_kb']:>5.1f}% bounds=[{cmin}..{cmax}]"
            )

    if report_json:
        report_json.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "handlers_total": len(hooks),
            "handlers_anchored": anchored_handlers,
            "handlers_symbol_only": symbol_only_handlers,
            "handlers_non_native": non_native_handlers,
            "handlers_unmapped": unmapped_handlers,
            "dynamic_hook_callers": dyn_list,
            "ngp_lsp_keys_total": len(ngp_keys),
            "ngp_lsp_keys_present": len(present_ngp),
            "ngp_lsp_keys_missing": missing_ngp,
            "schema_v2_core_engine": core_summary_list,
            "schema_v2_subsystems": subsys_summary_list,
            "schema_v2_l34_frontier_count": frontier_count,
            "consequential_coverage": consequential_summary_list,
        }
        report_json.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print(f"\nWrote JSON audit report to {report_json}", flush=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--rebuild-db", action="store_true", help="Force rebuilding out/codeql/ours-db")
    ap.add_argument(
        "--report-json",
        type=Path,
        default=OUT_CODEQL / "audit_2way_report.json",
        help="Path to write JSON 2-way audit report",
    )
    args = ap.parse_args()

    db_dir = OUT_CODEQL / "ours-db"
    csv_dir = OUT_CODEQL / "ours-csv"
    out_db = OUT_CODEQL / "ours.sqlite"

    ensure_db(db_dir, rebuild=args.rebuild_db)
    csvs = run_queries(db_dir, csv_dir)
    ours_src = OUT_CODEQL / "ours-src"
    build_sqlite(csvs, out_db, src_root=ours_src if ours_src.is_dir() else ROOT)
    run_two_way_audit(out_db, args.report_json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
