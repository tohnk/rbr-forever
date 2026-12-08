#!/usr/bin/env python3
"""Read-only Stage 1B Rust codebase inventory & Ours->Binary provenance checker.

Strictly one-way & read-only:
  - Reads `crates/*/src/**/*.{rs,wgsl}`, `analysis/knowledge/rust_module_classifications.jsonl`,
    `analysis/knowledge/symbols.jsonl`, and `analysis/recovery/index.sqlite` (via `map_query.open_ro`).
  - NEVER writes workspace files, NEVER mutates `index.sqlite`, and NEVER touches `out/ref/`.

Subcommands:
  python3 -B analysis/tools/rust_inventory.py summary
  python3 -B analysis/tools/rust_inventory.py slice <1B-1|1B-2|1B-3|1B-4|all> [--crate CRATE]
  python3 -B analysis/tools/rust_inventory.py unlogged [--slice SLICE] [--crate CRATE] [--limit 60]
  python3 -B analysis/tools/rust_inventory.py stale-refs
  python3 -B analysis/tools/rust_inventory.py check
"""

from __future__ import annotations

import argparse
import bisect
import json
import re
import sqlite3
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

TOOLS_DIR = Path(__file__).resolve().parent
ROOT = TOOLS_DIR.parent.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import map_query  # noqa: E402

CRATES_DIR = ROOT / "crates"
CLASSIFICATIONS_PATH = ROOT / "analysis" / "knowledge" / "rust_module_classifications.jsonl"
SYMBOLS_PATH = ROOT / "analysis" / "knowledge" / "symbols.jsonl"

VALID_ROLES: frozenset[str] = frozenset({"retail_behavior", "mixed", "native_rust", "stage_b"})
VALID_STATUSES: frozenset[str] = frozenset({"pending", "in_progress", "verified", "not_applicable"})
VALID_SLICES: frozenset[str] = frozenset({"1B-1", "1B-2", "1B-3", "1B-4", "none"})

KNOWN_ARTIFACT_ALIASES: dict[str, str] = map_query.ARTIFACT_ALIASES

RE_FN_DECL = re.compile(
    r"^\s*(?:pub(?:\([^)]*\))?\s+)?(?:const\s+)?(?:async\s+)?(?:unsafe\s+)?(?:extern\s+(?:\"[^\"]*\"\s+)?)?fn\s+([A-Za-z_][A-Za-z0-9_]*)\b"
)
RE_PROV_TAG = re.compile(r"Provenance\s*:")
_ALIAS_ALT = "|".join(re.escape(k) for k in sorted(KNOWN_ARTIFACT_ALIASES.keys(), key=len, reverse=True))
RE_VA_MENTION = re.compile(
    rf"\b({_ALIAS_ALT})\s*[!:]\s*0x([0-9a-fA-F]{{6,16}})\b",
    re.IGNORECASE,
)
RE_CFG_TEST_ATTR = re.compile(
    r"^\s*#\s*\[\s*cfg\s*\(\s*(?:test|all\s*\((?:[^()]+|\([^()]*\))*\btest\b(?:[^()]+|\([^()]*\))*\))\s*\)\s*\]"
)
RE_MOD_DECL = re.compile(r"^\s*(?:pub(?:\([^)]*\))?\s+)?mod\s+[A-Za-z_][A-Za-z0-9_]*\b")
RE_TEST_ITEM_START = re.compile(
    r"^\s*(?:pub(?:\([^)]*\))?\s+)?(?:(?:const|async|unsafe)\s+)*(?:extern\s+(?:\"[^\"]*\"\s+)?)?"
    r"(?:mod|fn|use|const|static|struct|enum|trait|impl|type|union|macro_rules!)\b"
)


def load_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    if not path.is_file():
        return rows
    for lineno, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        try:
            rows.append(json.loads(s))
        except json.JSONDecodeError as exc:
            raise ValueError(f"Invalid JSON in {path}:{lineno}: {exc}") from exc
    return rows


def discover_src_files(crates_dir: Path, root: Path) -> list[str]:
    found: list[str] = []
    if not crates_dir.is_dir():
        return found
    for crate_path in sorted(crates_dir.iterdir()):
        src_dir = crate_path / "src"
        if not src_dir.is_dir():
            continue
        for p in sorted(src_dir.rglob("*")):
            if p.is_file() and p.suffix in (".rs", ".wgsl"):
                found.append(p.relative_to(root).as_posix())
    return sorted(found)


def _scan_code_line(line: str, state: dict[str, Any]) -> tuple[int, int, str]:
    """Scan a Rust/WGSL line outside comments and normal/raw strings (`r`, `br`, `cr`).

    Returns `(opens, closes, code_without_comments_or_strings)`.
    """
    opens = 0
    closes = 0
    code_buf: list[str] = []
    i = 0
    n = len(line)
    while i < n:
        if state["block_comment"] > 0:
            if line[i : i + 2] == "/*":
                state["block_comment"] += 1
                i += 2
            elif line[i : i + 2] == "*/":
                state["block_comment"] -= 1
                i += 2
            else:
                i += 1
            continue
        if state["raw_hashes"] is not None:
            h = state["raw_hashes"]
            if line[i] == '"' and line[i + 1 : i + 1 + h] == "#" * h:
                state["raw_hashes"] = None
                i += 1 + h
            else:
                i += 1
            continue
        if state["in_str"]:
            if line[i] == "\\":
                i += 2
                continue
            if line[i] == '"':
                state["in_str"] = False
            i += 1
            continue

        ch = line[i]
        nxt = line[i : i + 2]
        if nxt == "//":
            break
        if nxt == "/*":
            state["block_comment"] += 1
            i += 2
            code_buf.append(" ")
            continue
        # Raw string literal: r"...", r#"..."#, br#"..."#, cr#"..."#
        if ch == "r" or nxt in ("br", "cr"):
            start = i + (2 if nxt in ("br", "cr") else 1)
            j = start
            while j < n and line[j] == "#":
                j += 1
            if j < n and line[j] == '"' and (i == 0 or not (line[i - 1].isalnum() or line[i - 1] == "_")):
                state["raw_hashes"] = j - start
                i = j + 1
                code_buf.append(" ")
                continue
        if ch == '"':
            state["in_str"] = True
            i += 1
            code_buf.append(" ")
            continue
        if ch == "'":
            # Skip char literal `'x'` or `'\''` (do not mistake Rust lifetimes `'a` for char literals)
            if i + 2 < n and line[i + 1] == "\\" and i + 3 < n and line[i + 3] == "'":
                i += 4
                code_buf.append(" ")
                continue
            if i + 2 < n and line[i + 1] != "\\" and line[i + 2] == "'":
                i += 3
                code_buf.append(" ")
                continue
            code_buf.append(ch)
            i += 1
            continue
        if ch == "{":
            opens += 1
        elif ch == "}":
            closes += 1
        code_buf.append(ch)
        i += 1
    return opens, closes, "".join(code_buf)


def _count_braces_in_code_line(line: str, state: dict[str, Any]) -> tuple[int, int]:
    """Count `{` and `}` outside Rust/WGSL comments and normal/raw string literals."""
    opens, closes, _ = _scan_code_line(line, state)
    return opens, closes


def _strip_leading_attrs(s: str) -> tuple[str, int]:
    """Strip zero or more balanced `#[...]` attributes from the start of `s`.

    Returns `(remaining_text, unclosed_bracket_depth)`.
    """
    cur = s.lstrip()
    while cur.startswith("#["):
        depth = 0
        closed_at = -1
        for idx in range(1, len(cur)):
            ch = cur[idx]
            if ch == "[":
                depth += 1
            elif ch == "]":
                depth -= 1
                if depth == 0:
                    closed_at = idx
                    break
        if closed_at == -1:
            return "", depth
        cur = cur[closed_at + 1 :].lstrip()
    return cur, 0


def split_prod_lines(text: str, is_rust: bool) -> list[tuple[int, str]]:
    """Return `(1-based lineno, line)` pairs for production code, excluding `#[cfg(test)]` items/blocks."""
    lines = text.splitlines()
    if not is_rust:
        return [(i + 1, line) for i, line in enumerate(lines)]

    prod: list[tuple[int, str]] = []
    brace_state: dict[str, Any] = {"block_comment": 0, "in_str": False, "raw_hashes": None}
    depth = 0
    pending_cfg_test = False
    attr_bracket_depth = 0
    skip_until_depth: int | None = None
    skip_entered_brace = False

    def _begin_skip_item(item_code: str, prev_d: int, cur_d: int, opens_cnt: int) -> None:
        nonlocal pending_cfg_test, skip_until_depth, skip_entered_brace
        pending_cfg_test = False
        if opens_cnt > 0:
            if cur_d > prev_d:
                skip_until_depth = prev_d
                skip_entered_brace = True
            # else single-line `{ ... }` item fully closed on this line
        elif not item_code.rstrip().endswith(";"):
            skip_until_depth = prev_d
            skip_entered_brace = False

    for idx, line in enumerate(lines, 1):
        started_in_code = (
            brace_state["block_comment"] == 0
            and not brace_state["in_str"]
            and brace_state["raw_hashes"] is None
        )
        prev_depth = depth
        opens, closes, code = _scan_code_line(line, brace_state)
        depth = max(0, depth + opens - closes)
        code_stripped = code.strip()

        if skip_until_depth is not None:
            if opens > 0:
                skip_entered_brace = True
            if skip_entered_brace and depth <= skip_until_depth:
                skip_until_depth = None
                skip_entered_brace = False
            elif not skip_entered_brace and code_stripped.endswith(";"):
                skip_until_depth = None
            continue

        if started_in_code:
            m_cfg = RE_CFG_TEST_ATTR.match(code)
            if m_cfg:
                remainder, attr_bracket_depth = _strip_leading_attrs(code[m_cfg.end() :])
                pending_cfg_test = True
                if attr_bracket_depth > 0 or not remainder:
                    continue
                if RE_TEST_ITEM_START.match(remainder):
                    _begin_skip_item(remainder, prev_depth, depth, opens)
                    continue
                continue

        if pending_cfg_test:
            rest = code_stripped
            if attr_bracket_depth > 0:
                closed_pos = -1
                for ci, ch in enumerate(code):
                    if ch == "[":
                        attr_bracket_depth += 1
                    elif ch == "]":
                        attr_bracket_depth = max(0, attr_bracket_depth - 1)
                        if attr_bracket_depth == 0:
                            closed_pos = ci
                            break
                if closed_pos == -1:
                    continue
                rest = code[closed_pos + 1 :].strip()
                if not rest:
                    continue
            if not rest:
                continue
            if rest.startswith("#["):
                rest, attr_bracket_depth = _strip_leading_attrs(rest)
                if attr_bracket_depth > 0 or not rest:
                    continue
            if RE_TEST_ITEM_START.match(rest):
                _begin_skip_item(rest, prev_depth, depth, opens)
                continue
            pending_cfg_test = False

        prod.append((idx, line))
    return prod


@dataclass
class ModuleStats:
    path: str
    crate: str
    role: str
    slice: str
    stage1b_status: str
    target_artifacts: list[str]
    notes: str
    total_lines: int = 0
    prod_lines: int = 0
    prod_fns: int = 0
    prov_tags: int = 0
    va_mentions: dict[tuple[str, int], list[int]] = field(default_factory=lambda: defaultdict(list))
    symbol_impl_refs: list[tuple[str, int, str, str]] = field(default_factory=list)


def scan_module(root: Path, rec: dict[str, Any]) -> ModuleStats:
    rel = rec["path"]
    crate = rel.split("/")[1]
    p = root / rel
    text = p.read_text(encoding="utf-8", errors="replace")
    all_lines = text.splitlines()
    prod = split_prod_lines(text, is_rust=rel.endswith(".rs"))

    raw_tarts = rec.get("target_artifacts")
    tarts = [str(a) for a in raw_tarts] if isinstance(raw_tarts, list) else []
    st = ModuleStats(
        path=rel,
        crate=crate,
        role=str(rec.get("role") or ""),
        slice=str(rec.get("slice") or ""),
        stage1b_status=str(rec.get("stage1b_status") or ""),
        target_artifacts=tarts,
        notes=str(rec.get("notes") or ""),
        total_lines=len(all_lines),
        prod_lines=len(prod),
    )
    for lineno, line in prod:
        if RE_FN_DECL.match(line):
            st.prod_fns += 1
        if RE_PROV_TAG.search(line):
            st.prov_tags += 1
        for m in RE_VA_MENTION.finditer(line):
            raw_art = m.group(1).lower()
            art = KNOWN_ARTIFACT_ALIASES.get(raw_art)
            if art:
                va = int(m.group(2), 16)
                st.va_mentions[(art, va)].append(lineno)
    return st


def validate_classifications(
    crates_dir: Path,
    root: Path,
    classifications: list[dict[str, Any]],
    valid_artifacts: set[str] | None = None,
) -> list[str]:
    """Validate 1:1 bijection between `crates/*/src/**/*.{rs,wgsl}` and classification records."""
    errors: list[str] = []
    disk_files = set(discover_src_files(crates_dir, root))
    seen: set[str] = set()

    for idx, rec in enumerate(classifications, 1):
        path = rec.get("path", "")
        if not isinstance(path, str) or not path.strip():
            errors.append(f"row #{idx}: missing path")
            continue
        if path in seen:
            errors.append(f"row #{idx}: duplicate path {path}")
        seen.add(path)
        if path not in disk_files:
            errors.append(f"row #{idx}: stale path not found under crates/*/src/: {path}")
        role = rec.get("role")
        if role not in VALID_ROLES:
            errors.append(f"{path}: invalid role {role!r}")
        slc = rec.get("slice")
        if slc not in VALID_SLICES:
            errors.append(f"{path}: invalid slice {slc!r}")
        status = rec.get("stage1b_status")
        if status not in VALID_STATUSES:
            errors.append(f"{path}: invalid stage1b_status {status!r}")
        if role in ("native_rust", "stage_b") and status != "not_applicable":
            errors.append(f"{path}: {role} module must have stage1b_status='not_applicable', got {status!r}")
        if role in ("retail_behavior", "mixed") and status == "not_applicable":
            errors.append(f"{path}: {role} module cannot have stage1b_status='not_applicable'")
        if role in ("retail_behavior", "mixed") and slc == "none":
            errors.append(f"{path}: {role} module must be assigned a Stage 1B slice (1B-1..1B-4)")
        if role in ("native_rust", "stage_b") and slc != "none":
            errors.append(f"{path}: {role} module must have slice='none', got {slc!r}")
        raw_tarts = rec.get("target_artifacts")
        if raw_tarts is not None and not isinstance(raw_tarts, list):
            errors.append(f"{path}: target_artifacts must be a JSON list, got {type(raw_tarts).__name__}")
        else:
            tarts = raw_tarts or []
            if role in ("native_rust", "stage_b") and tarts:
                errors.append(f"{path}: {role} module must have empty target_artifacts, got {tarts!r}")
            if valid_artifacts is not None:
                for art in tarts:
                    if not isinstance(art, str) or art not in valid_artifacts:
                        errors.append(f"{path}: unknown target_artifact {art!r}")

    missing = sorted(disk_files - seen)
    for m in missing:
        errors.append(f"unclassified production file under crates/*/src/: {m}")
    return errors


def load_db_index(conn: sqlite3.Connection) -> dict[str, Any]:
    """Load read-only RAM function ranges, hook targets, triage metadata, and dispositions from index.sqlite."""
    artifacts = {r[0] for r in conn.execute("SELECT id FROM artifacts")}
    funcs: dict[tuple[str, int], dict[str, Any]] = {}
    fallback_by_art: dict[str, list[tuple[int, int]]] = defaultdict(list)

    for r in conn.execute(
        """SELECT f.artifact_id, f.entry_va, f.name, f.coverage_level,
                  ft.body_bytes, ft.triage_bucket, ft.display_name, ft.inferred_subsystem,
                  COALESCE(td.verdict, '') AS disp_verdict
           FROM functions f
           LEFT JOIN function_triage ft
             ON ft.artifact_id = f.artifact_id AND ft.entry_va = f.entry_va
           LEFT JOIN triage_dispositions td
             ON td.artifact_id = f.artifact_id AND td.entry_va = f.entry_va
           WHERE f.address_space = 'ram'"""
    ):
        art, va = r[0], int(r[1])
        body = int(r[4]) if r[4] is not None else 0
        funcs[(art, va)] = {
            "name": r[2],
            "coverage_level": r[3],
            "body_bytes": body,
            "triage_bucket": r[5] or "",
            "display_name": r[6] or r[2],
            "inferred_subsystem": r[7] or "",
            "disposition": r[8] or "",
        }
        if body > 0:
            fallback_by_art[art].append((va, body))

    # Prefer exact non-overlapping `function_ranges` table when populated (SQI-4).
    ranges_by_art: dict[str, list[tuple[int, int, int]]] = defaultdict(list)
    has_ranges_tbl = (
        conn.execute("SELECT 1 FROM sqlite_master WHERE type = 'table' AND name = 'function_ranges'").fetchone()
        is not None
    )
    if has_ranges_tbl:
        for art, rs, re_, entry in conn.execute(
            "SELECT artifact_id, start_va, end_va, entry_va FROM function_ranges ORDER BY artifact_id, start_va"
        ):
            ranges_by_art[art].append((int(rs), int(re_), int(entry)))

    # Fallback for test DBs without function_ranges: clamp each interval to next function start so intervals never overlap.
    for art, pairs in fallback_by_art.items():
        if ranges_by_art.get(art):
            continue
        pairs.sort()
        for i, (va, body) in enumerate(pairs):
            nxt = pairs[i + 1][0] if i + 1 < len(pairs) else va + body
            end_va = min(nxt, va + body)
            if end_va > va:
                ranges_by_art[art].append((va, end_va, va))

    # Hook target_va -> target_func_va exact fallback (handles split-function hook VAs in cached exports).
    hook_targets: dict[tuple[str, int], int] = {}
    has_hooks_tbl = (
        conn.execute("SELECT 1 FROM sqlite_master WHERE type = 'table' AND name = 'binary_hooks'").fetchone()
        is not None
    )
    if has_hooks_tbl:
        for art, tva, tfva in conn.execute(
            "SELECT target_artifact_id, target_va, target_func_va FROM binary_hooks WHERE target_va IS NOT NULL AND target_func_va IS NOT NULL"
        ):
            hook_targets.setdefault((art, int(tva)), int(tfva))

    sorted_starts: dict[str, list[int]] = {}
    sorted_ends: dict[str, list[int]] = {}
    sorted_entries: dict[str, list[int]] = {}
    for art, tuples in ranges_by_art.items():
        tuples.sort()
        sorted_starts[art] = [t[0] for t in tuples]
        sorted_ends[art] = [t[1] for t in tuples]
        sorted_entries[art] = [t[2] for t in tuples]

    return {
        "artifacts": artifacts,
        "funcs": funcs,
        "starts": sorted_starts,
        "ends": sorted_ends,
        "entries": sorted_entries,
        "hook_targets": hook_targets,
    }


def resolve_va_in_db(db_idx: dict[str, Any], art: str, va: int) -> tuple[str, int | None, dict[str, Any] | None]:
    """Classify `(art, va)` against index.sqlite: `exact`, `mid_function`, `unindexed_art`, or `not_found`."""
    exact = db_idx["funcs"].get((art, va))
    if exact is not None:
        return "exact", va, exact
    hook_entry = db_idx.get("hook_targets", {}).get((art, va))
    if hook_entry is not None and (art, hook_entry) in db_idx["funcs"]:
        return "mid_function", hook_entry, db_idx["funcs"][(art, hook_entry)]
    starts = db_idx["starts"].get(art)
    if not starts:
        return "unindexed_art", None, None
    pos = bisect.bisect_right(starts, va) - 1
    if pos >= 0 and va < db_idx["ends"][art][pos]:
        entry = db_idx["entries"][art][pos]
        return "mid_function", entry, db_idx["funcs"].get((art, entry))
    return "not_found", None, None


def _extract_prod_code(text: str, is_rust: bool) -> str:
    """Return production-only code with comments and string/char literals stripped."""
    prod = split_prod_lines(text, is_rust=is_rust)
    state: dict[str, Any] = {"block_comment": 0, "in_str": False, "raw_hashes": None}
    stripped_lines = [_scan_code_line(line, state)[2] for _, line in prod]
    return "\n".join(stripped_lines)


def _has_decl_or_member(prod_code: str, leaf: str) -> bool:
    """Check that `leaf` appears in production code as a declaration, field, variant, macro, or `use` import."""
    esc = re.escape(leaf)
    pat = (
        rf"\b(?:fn|struct|enum|trait|type|const|static|mod|var|union|override)\s+{esc}\b"
        rf"|macro_rules!\s*{esc}\b"
        rf"|^\s*(?:pub(?:\([^)]*\))?\s+)?{esc}\s*(?::(?!:)|\{{|,)"
        rf"|^\s*{esc}\s*\([^;\n]*\)\s*(?:,|\s*(?:\}}|$))"
        rf"|^\s*{esc}\s*=(?!=)[^;\n]*(?:,|\s*(?:\}}|$))"
        rf"|\buse\b[^;]*\b{esc}\b"
    )
    return bool(re.search(pat, prod_code, re.MULTILINE))


def find_stale_impl_refs(root: Path, symbols: list[dict[str, Any]]) -> list[tuple[str, str, str]]:
    """Verify every `impl_refs` entry (`file::Item` or `file::Type::method`) exists in production code."""
    file_cache: dict[str, str] = {}
    stale: list[tuple[str, str, str]] = []
    for sym in symbols:
        sym_key = f"{sym['artifact_id']}:{sym['va']}"
        for ref in sym.get("impl_refs") or []:
            parts = ref.split("::")
            rel_file = parts[0]
            fpath = root / rel_file
            if not fpath.is_file():
                stale.append((sym_key, ref, "file_missing"))
                continue
            if len(parts) == 1:
                continue
            if rel_file not in file_cache:
                raw_text = fpath.read_text(encoding="utf-8", errors="replace")
                file_cache[rel_file] = _extract_prod_code(raw_text, is_rust=rel_file.endswith(".rs"))
            prod_code = file_cache[rel_file]
            # Validate intermediate `Type::` / `Trait::` / `mod::` qualifiers in production code
            qual_missing = False
            for qual in parts[1:-1]:
                qtok = qual.split("<", 1)[0].strip()
                if qtok and not re.search(rf"\b{re.escape(qtok)}\b", prod_code):
                    stale.append((sym_key, ref, f"qualifier_not_found({qtok})"))
                    qual_missing = True
                    break
            if qual_missing:
                continue
            # Check final identifier is declared/exported in production code (not comment/test/local var)
            leaf = parts[-1].split("(")[0].split("<", 1)[0].strip()
            if not leaf or leaf == "*":
                continue
            if not _has_decl_or_member(prod_code, leaf):
                stale.append((sym_key, ref, f"symbol_not_found({leaf})"))
    return stale


def build_inventory(
    root: Path,
    crates_dir: Path,
    classifications_path: Path,
    symbols_path: Path,
    conn: sqlite3.Connection,
) -> tuple[list[ModuleStats], dict[str, Any], list[dict[str, Any]], list[str]]:
    classifications = load_jsonl(classifications_path)
    symbols = load_jsonl(symbols_path)
    db_idx = load_db_index(conn)
    errors = validate_classifications(crates_dir, root, classifications, valid_artifacts=db_idx["artifacts"])

    stats_by_path: dict[str, ModuleStats] = {}
    modules: list[ModuleStats] = []
    for rec in classifications:
        rel = rec.get("path")
        if not isinstance(rel, str) or not rel.strip() or rel in stats_by_path:
            continue
        if len(rel.split("/")) < 3:
            continue
        p = root / rel
        if not p.is_file():
            continue
        st = scan_module(root, rec)
        stats_by_path[st.path] = st
        modules.append(st)

    for sym in symbols:
        art = sym["artifact_id"]
        raw_va = sym["va"]
        va = int(raw_va, 16) if isinstance(raw_va, str) else int(raw_va)
        lvl = sym.get("coverage_level", "L4")
        name = sym.get("name", "")
        for ref in sym.get("impl_refs") or []:
            rel_file = ref.split("::", 1)[0]
            if rel_file in stats_by_path:
                stats_by_path[rel_file].symbol_impl_refs.append((art, va, lvl, name))

    return modules, db_idx, symbols, errors


def collect_unlogged_vas(
    modules: list[ModuleStats],
    db_idx: dict[str, Any],
    *,
    slice_filter: str | None = None,
    crate_filter: str | None = None,
) -> list[dict[str, Any]]:
    """Collect every `(artifact_id, entry_va)` cited in Rust production code that is below L3 in index.sqlite."""
    by_target: dict[tuple[str, int], dict[str, Any]] = {}
    for st in modules:
        if slice_filter and slice_filter != "all" and st.slice != slice_filter:
            continue
        if crate_filter and st.crate != crate_filter:
            continue
        for (art, raw_va), lines in st.va_mentions.items():
            kind, entry_va, finfo = resolve_va_in_db(db_idx, art, raw_va)
            if kind not in ("exact", "mid_function") or entry_va is None or finfo is None:
                continue
            if finfo["coverage_level"] in ("L3", "L4"):
                continue
            key = (art, entry_va)
            rec = by_target.get(key)
            if rec is None:
                rec = {
                    "artifact_id": art,
                    "entry_va": entry_va,
                    "match_kind": kind,
                    "coverage_level": finfo["coverage_level"],
                    "body_bytes": finfo["body_bytes"],
                    "triage_bucket": finfo["triage_bucket"],
                    "display_name": finfo["display_name"],
                    "inferred_subsystem": finfo["inferred_subsystem"],
                    "disposition": finfo["disposition"],
                    "citations": [],
                }
                by_target[key] = rec
            elif kind == "exact":
                rec["match_kind"] = "exact"
            rec["citations"].append(f"{st.path}:{lines[0]}" + (f" (raw=0x{raw_va:08x})" if raw_va != entry_va else ""))

    out = list(by_target.values())
    out.sort(key=lambda r: (-r["body_bytes"], r["artifact_id"], r["entry_va"]))
    return out


def cmd_summary(modules: list[ModuleStats], db_idx: dict[str, Any], errors: list[str]) -> int:
    if errors:
        print(f"WARNING: {len(errors)} classification validation error(s) (run `check` for details)", file=sys.stderr)

    print("=== Stage 1B Rust Module Inventory by Slice ===")
    slices = ["1B-1", "1B-2", "1B-3", "1B-4", "none"]
    for slc in slices:
        mods = [m for m in modules if m.slice == slc]
        if not mods:
            continue
        retail = sum(1 for m in mods if m.role in ("retail_behavior", "mixed"))
        ver = sum(1 for m in mods if m.stage1b_status == "verified")
        fns = sum(m.prod_fns for m in mods)
        provs = sum(m.prov_tags for m in mods)
        impls = sum(len(m.symbol_impl_refs) for m in mods)
        unlog = collect_unlogged_vas(mods, db_idx)
        unlog_kb = sum(u["body_bytes"] for u in unlog) / 1024.0
        zero_anchor = sum(1 for m in mods if m.role in ("retail_behavior", "mixed") and not m.va_mentions and not m.symbol_impl_refs)
        print(
            f"  {slc:5s}  files={len(mods):2d} (retail/mixed={retail:2d}, verified={ver:2d})  "
            f"prod_fns={fns:4d}  ProvTags={provs:3d}  impl_refs={impls:3d}  "
            f"cited_L0..L2={len(unlog):3d} ({unlog_kb:5.1f} KB)  zero_anchor_retail={zero_anchor}"
        )

    print("\n=== Per-Crate Summary ===")
    crates = sorted({m.crate for m in modules})
    for c in crates:
        mods = [m for m in modules if m.crate == c]
        retail = sum(1 for m in mods if m.role in ("retail_behavior", "mixed"))
        native = sum(1 for m in mods if m.role in ("native_rust", "stage_b"))
        fns = sum(m.prod_fns for m in mods)
        provs = sum(m.prov_tags for m in mods)
        impls = sum(len(m.symbol_impl_refs) for m in mods)
        unlog = collect_unlogged_vas(mods, db_idx)
        print(
            f"  {c:14s}  files={len(mods):2d} (retail/mixed={retail:2d}, native/stageB={native:2d})  "
            f"prod_fns={fns:4d}  ProvTags={provs:3d}  impl_refs={impls:3d}  cited_L0..L2={len(unlog):3d}"
        )
    return 0


def cmd_slice(modules: list[ModuleStats], db_idx: dict[str, Any], slc: str, crate_filter: str | None) -> int:
    selected = [
        m
        for m in modules
        if (slc == "all" or m.slice == slc) and (not crate_filter or m.crate == crate_filter)
    ]
    print(f"=== Stage 1B Checklist (slice={slc}, crate={crate_filter or 'all'}, {len(selected)} files) ===")
    for m in selected:
        unlog = collect_unlogged_vas([m], db_idx)
        uniq_vas = len(m.va_mentions)
        print(
            f"  [{m.stage1b_status:14s}] [{m.role:15s}] {m.path:48s} "
            f"fns={m.prod_fns:3d} prov={m.prov_tags:2d} va={uniq_vas:3d} impl={len(m.symbol_impl_refs):3d} unlog={len(unlog):2d}"
        )
    return 0


def cmd_unlogged(
    modules: list[ModuleStats],
    db_idx: dict[str, Any],
    *,
    slice_filter: str | None,
    crate_filter: str | None,
    limit: int,
) -> int:
    rows = collect_unlogged_vas(modules, db_idx, slice_filter=slice_filter, crate_filter=crate_filter)
    tot_kb = sum(r["body_bytes"] for r in rows) / 1024.0
    print(
        f"=== Cited Binary VAs Below L3 (slice={slice_filter or 'all'}, crate={crate_filter or 'all'}): "
        f"{len(rows)} functions ({tot_kb:.1f} KB), showing top {min(limit, len(rows))} ==="
    )
    for r in rows[:limit]:
        cites = ", ".join(r["citations"][:3])
        if len(r["citations"]) > 3:
            cites += f" (+{len(r['citations']) - 3} more)"
        disp_tag = f" disp={r['disposition']}" if r["disposition"] else ""
        print(
            f"  {r['artifact_id']}:0x{r['entry_va']:08x} {r['body_bytes']:>5}B "
            f"[{r['coverage_level']} {r['triage_bucket'] or '-'} {r['match_kind']}]{disp_tag} "
            f"{r['display_name']}  <- {cites}"
        )
    return 0


def find_unanchored_active_l34(
    conn: sqlite3.Connection, symbols: list[dict[str, Any]]
) -> list[tuple[str, str, str]]:
    """Return active-pool (`in_scope_game`/`unclassified_app`) L3/L4 symbols whose `impl_refs` is empty."""
    sym_map: dict[tuple[str, int], dict[str, Any]] = {}
    for sym in symbols:
        va_raw = sym.get("va")
        if va_raw is None:
            continue
        va = int(va_raw, 16) if isinstance(va_raw, str) else int(va_raw)
        sym_map[(sym["artifact_id"], va)] = sym
    rows = conn.execute(
        """
        SELECT v.artifact_id, v.entry_va, v.entry_hex, f.coverage_level, f.name
        FROM v_function_effective_verdict v
        JOIN functions f
          ON f.artifact_id = v.artifact_id AND f.address_space = 'ram' AND f.entry_va = v.entry_va
        WHERE v.effective_verdict = 'ported_verified'
        ORDER BY v.artifact_id, v.entry_va
        """
    ).fetchall()
    missing: list[tuple[str, str, str]] = []
    for art_id, va, entry_hex, cov, name in rows:
        sym = sym_map.get((art_id, va))
        if not sym or not sym.get("impl_refs"):
            missing.append((f"{art_id}:{entry_hex}", cov, name))
    return missing


def cmd_stale_refs(
    root: Path, symbols: list[dict[str, Any]], conn: sqlite3.Connection | None = None
) -> int:
    stale = find_stale_impl_refs(root, symbols)
    unanchored = find_unanchored_active_l34(conn, symbols) if conn is not None else []
    print(
        f"=== symbols.jsonl impl_refs check ({len(symbols)} symbols): "
        f"{len(stale)} stale, {len(unanchored)} active L3/L4 missing impl_refs ==="
    )
    for sym_key, ref, reason in stale:
        print(f"  {sym_key:28s} {reason:28s} {ref}")
    for sym_key, cov, name in unanchored:
        print(f"  {sym_key:28s} {'active_' + cov + '_empty_impl_refs':28s} {name}")
    return 0 if (not stale and not unanchored) else 1


def cmd_check(errors: list[str], total_files: int) -> int:
    if errors:
        print(f"rust_inventory check FAILED ({len(errors)} error(s)):", file=sys.stderr)
        for err in errors:
            print(f"  - {err}", file=sys.stderr)
        return 1
    print(f"rust_inventory check PASS ({total_files} production source files classified 1:1)")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--db", type=Path, default=map_query.default_db_path(), help="Path to recovery index.sqlite (opened read-only)")
    sub = p.add_subparsers(dest="command", required=True)

    sub.add_parser("summary", help="Show per-slice and per-crate Stage 1B provenance summary")

    p_slc = sub.add_parser("slice", help="Print per-file checklist for a Stage 1B slice")
    p_slc.add_argument("slice", choices=("1B-1", "1B-2", "1B-3", "1B-4", "none", "all"))
    p_slc.add_argument("--crate", default=None)

    p_un = sub.add_parser("unlogged", help="List binary VAs cited in Rust code that exist in index.sqlite below L3")
    p_un.add_argument("--slice", choices=("1B-1", "1B-2", "1B-3", "1B-4", "none", "all"), default=None)
    p_un.add_argument("--crate", default=None)
    p_un.add_argument("--limit", type=int, default=60)

    sub.add_parser("stale-refs", help="Check that every symbols.jsonl impl_ref still resolves to a real symbol in its file")
    sub.add_parser("check", help="Validate strict 1:1 bijection between crates/*/src/ and rust_module_classifications.jsonl")
    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        conn = map_query.open_ro(args.db)
    except (OSError, sqlite3.Error) as err:
        print(f"rust_inventory: {err}", file=sys.stderr)
        return 2
    try:
        modules, db_idx, symbols, errors = build_inventory(
            ROOT, CRATES_DIR, CLASSIFICATIONS_PATH, SYMBOLS_PATH, conn
        )
        if args.command == "summary":
            return cmd_summary(modules, db_idx, errors)
        if args.command == "slice":
            return cmd_slice(modules, db_idx, args.slice, args.crate)
        if args.command == "unlogged":
            return cmd_unlogged(modules, db_idx, slice_filter=args.slice, crate_filter=args.crate, limit=args.limit)
        if args.command == "stale-refs":
            return cmd_stale_refs(ROOT, symbols, conn)
        if args.command == "check":
            return cmd_check(errors, len(modules))
        return 2
    finally:
        conn.close()


if __name__ == "__main__":
    raise SystemExit(main())
