#!/usr/bin/env python3
"""Build a reverse-direction CodeQL -> SQLite source map and run a 2-way self-audit
against analysis/recovery/index.sqlite (zero rerbr access in default --target ours mode).

Usage:
  python3 analysis/tools/build_codeql_map.py [--rebuild-db] [--report-json out/codeql/audit_report.json]
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import re
import sqlite3
import subprocess
import sys
import urllib.parse
import zipfile
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
CODEQL_DIR = ROOT / "analysis" / "codeql"
OUT_CODEQL = ROOT / "out" / "codeql"
RECOVERY_DB = ROOT / "analysis" / "recovery" / "index.sqlite"
GAME_DIR = ROOT / "out" / "rbr_game"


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

ARTIFACT_ALIASES = {
    "rbr_sse_non4gb": "rbr_sse_non4gb",
    "rbr": "rbr_sse_non4gb",
    "richardburnsrally_sse.exe": "rbr_sse_non4gb",
    "ngp_dll": "ngp_dll",
    "ngp": "ngp_dll",
    "ngp.dll": "ngp_dll",
    "hedgehog3d_dll": "hedgehog3d_dll",
    "hh": "hedgehog3d_dll",
    "hedgehog3d.dll": "hedgehog3d_dll",
    "locomotion_dll": "locomotion_dll",
    "locomotion.dll": "locomotion_dll",
    "rbr_rx_dll": "rbr_rx_dll",
    "rbr_rx.dll": "rbr_rx_dll",
    "rx": "rbr_rx_dll",
    "ngpfmod_daemon_x64": "ngpfmod_daemon_x64",
    "ngpfmoddaemon.exe": "ngpfmod_daemon_x64",
    "fmod_dll_x64": "fmod_dll_x64",
}

RE_PROV_PAIR = re.compile(
    r"\b([A-Za-z0-9_.]+)\s*(?::|!)\s*0x([0-9a-fA-F]{6,9})\b"
)
RE_RAW_HEX = re.compile(r"\b0x([0-9a-fA-F]{6,9})\b")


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
_RUST_ESC_RE = re.compile(r'\\(["\'\\nrt0])')


def unquote_rust_string(raw: str) -> str:
    s = raw.strip()
    if s.startswith('r#"') and s.endswith('"#') and len(s) >= 5:
        return s[3:-2]
    if s.startswith('r"') and s.endswith('"') and len(s) >= 3:
        return s[2:-1]
    if s.startswith('"') and s.endswith('"') and len(s) >= 2:
        inner = s[1:-1]
        return _RUST_ESC_RE.sub(lambda m: _RUST_ESC_MAP[m.group(1)], inner)
    return s


def parse_numeric_literal(raw: str, kind: str) -> float | None:
    s = raw.strip().replace("_", "")
    for suf in ("f32", "f64", "u8", "i8", "u16", "i16", "u32", "i32", "u64", "i64", "u128", "i128", "usize", "isize"):
        if s.endswith(suf):
            s = s[: -len(suf)]
            break
    try:
        if kind == "float":
            return float(s)
        if s.startswith(("0x", "0X")):
            return float(int(s, 16))
        if s.startswith(("0b", "0B")):
            return float(int(s, 2))
        if s.startswith(("0o", "0O")):
            return float(int(s, 8))
        return float(int(s, 10))
    except ValueError:
        return None


def infer_artifact_from_va(va: int, text_low: str) -> str | None:
    if 0x140000000 <= va <= 0x14FFFFFFF:
        return "ngpfmod_daemon_x64"
    if 0x00400000 <= va <= 0x00800000:
        return "rbr_sse_non4gb"
    if 0x10000000 <= va <= 0x102FFFFF:
        if "rbr_rx" in text_low or "btb" in text_low or "rxtrack" in text_low:
            return "rbr_rx_dll"
        if "hedgehog" in text_low or "sgc" in text_low or "lbs" in text_low:
            return "hedgehog3d_dll"
        if "locomotion" in text_low or "sga" in text_low:
            return "locomotion_dll"
        return "ngp_dll"
    return None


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


def build_sqlite(csvs: dict[str, Path], out_db: Path) -> None:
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
            value TEXT NOT NULL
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
            raw_comment TEXT NOT NULL
        );
        CREATE INDEX idx_va_anchors_key ON va_anchors(artifact_id, va);
        CREATE INDEX idx_va_anchors_file ON va_anchors(file, fn_name);
        """
    )

    crate_files: dict[str, set[str]] = defaultdict(set)
    crate_fns: Counter[str] = Counter()
    crate_types: Counter[str] = Counter()
    fns_by_file: dict[str, list[tuple[int, int, str]]] = defaultdict(list)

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
            is_test = 1 if ("/tests/" in rel or rel.endswith("_test.rs")) else 0
            rows.append((crate, rel, sline, eline, name, impl_t, qual, vis, is_test))
            crate_files[crate].add(rel)
            crate_fns[crate] += 1
            fns_by_file[rel].append((sline, eline, qual))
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
            raw = r["literal"]
            val = unquote_rust_string(raw)
            rows.append(
                (
                    infer_crate(rel),
                    rel,
                    int(r["line"]),
                    r["fn_name"],
                    int(r["fn_line"]),
                    raw,
                    val,
                )
            )
        cur.executemany(
            "INSERT INTO string_keys VALUES (?,?,?,?,?,?,?)",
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

    def resolve_fn_for_comment(rel: str, line: int) -> str:
        # Either enclosed within a function body, or immediately preceding a function (within 20 lines).
        best = ""
        for sline, eline, qual in fns_by_file.get(rel, []):
            if sline <= line <= eline:
                best = qual
            elif line < sline <= line + 20 and not best:
                return qual
        return best

    with csvs["comments"].open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        seen_anchors: set[tuple[str, int, str, int]] = set()
        rows = []
        for r in reader:
            rel = r["file"]
            crate = infer_crate(rel)
            line = int(r["line"])
            text = r["text"]
            text_low = text.lower()
            is_prov = "provenance:" in text_low
            fn_name = resolve_fn_for_comment(rel, line)

            matched_vas: list[tuple[str, int, str]] = []
            for m in RE_PROV_PAIR.finditer(text):
                art_raw = m.group(1).lower()
                art = ARTIFACT_ALIASES.get(art_raw)
                if not art:
                    continue
                va = int(m.group(2), 16)
                kind = "provenance_tag" if is_prov else "qualified_comment"
                matched_vas.append((art, va, kind))

            if not matched_vas:
                for m in RE_RAW_HEX.finditer(text):
                    va = int(m.group(1), 16)
                    art = infer_artifact_from_va(va, text_low)
                    if art:
                        matched_vas.append((art, va, "inline_va"))

            for art, va, kind in matched_vas:
                key = (rel, line, art, va)
                if key in seen_anchors:
                    continue
                seen_anchors.add(key)
                va_hex = f"0x{va:08x}" if va <= 0xFFFFFFFF else f"0x{va:09x}"
                rows.append((crate, rel, line, fn_name, art, va, va_hex, kind, text.strip()))
        cur.executemany(
            "INSERT INTO va_anchors VALUES (?,?,?,?,?,?,?,?,?)",
            rows,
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


def collect_real_lsp_keys() -> dict[str, int]:
    """Scan all real .lsp files in out/rbr_game/physics.rbz and Physics/ to count keys."""
    key_counts: Counter[str] = Counter()
    re_key = re.compile(r'^\s*\(\s*([A-Za-z][A-Za-z0-9_]*)\b', re.MULTILINE)
    re_kv = re.compile(r'^\s*([A-Za-z][A-Za-z0-9_]*)\s+[-0-9."]', re.MULTILINE)

    def scan_text(text: str) -> None:
        for m in re_key.finditer(text):
            key_counts[m.group(1)] += 1
        for m in re_kv.finditer(text):
            key_counts[m.group(1)] += 1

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
    """Open the recovery map strictly read-only (`?mode=ro` + `PRAGMA query_only = ON`)."""
    resolved = (db_path if db_path is not None else default_recovery_db()).resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"SQLite recovery map not found: {resolved}")
    encoded = urllib.parse.quote(str(resolved), safe="/")
    conn = sqlite3.connect(f"file:{encoded}?mode=ro", uri=True)
    conn.execute("PRAGMA query_only = ON;")
    return conn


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

    ours_anchors = set(
        oc.execute("SELECT artifact_id, va FROM va_anchors").fetchall()
    )
    ours_anchor_files: dict[tuple[str, int], list[str]] = defaultdict(list)
    for art, va, rel, fn_name in oc.execute(
        "SELECT DISTINCT artifact_id, va, file, fn_name FROM va_anchors"
    ):
        ours_anchor_files[(art, va)].append(f"{rel}::{fn_name}")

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
          ON f.artifact_id = bh.source_artifact_id AND f.entry_va = bh.handler_va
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
        notes_low = (notes or "").lower()
        is_non_native = in_syms and (
            "non-native:" in notes_low
            or "subsumed:" in notes_low
            or "d3d9" in notes_low
            or "async" in notes_low
            or "win32" in notes_low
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
            "ours_refs": ours_anchor_files.get((art, hva), []),
            "notes": (notes or "")[:140],
        }
        if in_ours:
            anchored_handlers.append(rec)
        elif is_non_native:
            non_native_handlers.append(rec)
        elif in_syms:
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
          ON f.artifact_id = bh.source_artifact_id AND f.entry_va = bh.source_func_va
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
    ours_str_raw = {
        row[0]
        for row in oc.execute("SELECT DISTINCT value FROM string_keys WHERE crate IN ('rbr-physics','rbr-formats')")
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
    for diff_pref in ("Center", "Front", "Rear"):
        if diff_pref.lower() in ours_str_low:
            if "{opt_prefix}diffmaplockpctmin_ngp" in ours_str_low:
                ours_str_low.add(f"{diff_pref.lower()}diffmaplockpctmin_ngp")
            if "{opt_prefix}diffmaplockpctmax_ngp" in ours_str_low:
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
    for crate in ("rbr-formats", "rbr-physics", "rbr-audio", "rbr-gameplay", "rbr-render"):
        tot = oc.execute(
            "SELECT COUNT(*) FROM functions WHERE crate=? AND is_test=0", (crate,)
        ).fetchone()[0]
        anc = oc.execute(
            "SELECT COUNT(DISTINCT file || '::' || fn_name) FROM va_anchors WHERE crate=? AND fn_name != ''",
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
    build_sqlite(csvs, out_db)
    run_two_way_audit(out_db, args.report_json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
