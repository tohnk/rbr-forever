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

KNOWN_ARTIFACT_ALIASES: dict[str, str] = {
    "rbr": "rbr_sse_non4gb",
    "rbr_sse": "rbr_sse_non4gb",
    "rbr_sse_non4gb": "rbr_sse_non4gb",
    "rbr_sse_4gb": "rbr_sse_4gb",
    "rbr_sse_4gb_sm3": "rbr_sse_4gb_sm3",
    "ngp": "ngp_dll",
    "ngp.dll": "ngp_dll",
    "ngp_dll": "ngp_dll",
    "hh": "hedgehog3d_dll",
    "hh3d": "hedgehog3d_dll",
    "hedgehog": "hedgehog3d_dll",
    "hedgehog3d": "hedgehog3d_dll",
    "hedgehog3d.dll": "hedgehog3d_dll",
    "hedgehog3d_dll": "hedgehog3d_dll",
    "lm": "locomotion_dll",
    "locomotion": "locomotion_dll",
    "locomotion.dll": "locomotion_dll",
    "locomotion_dll": "locomotion_dll",
    "rx": "rbr_rx_dll",
    "rbr_rx": "rbr_rx_dll",
    "rbr_rx.dll": "rbr_rx_dll",
    "rbr_rx_dll": "rbr_rx_dll",
    "ngpfmod": "ngpfmod_daemon_x64",
    "ngpfmoddaemon": "ngpfmod_daemon_x64",
    "ngpfmoddaemon.exe": "ngpfmod_daemon_x64",
    "ngpfmod_daemon_x64": "ngpfmod_daemon_x64",
    "fmod": "fmod_dll_x64",
    "fmod.dll": "fmod_dll_x64",
    "fmod_dll_x64": "fmod_dll_x64",
    "pacenote": "pacenote_dll",
    "pacenote.dll": "pacenote_dll",
    "pacenote_dll": "pacenote_dll",
    "rbrhud": "rbrhud_dll",
    "rbrhud.dll": "rbrhud_dll",
    "rbrhud_dll": "rbrhud_dll",
    "rbrcountdown": "rbrcountdown_dll",
    "rbrcountdown.dll": "rbrcountdown_dll",
    "rbrcountdown_dll": "rbrcountdown_dll",
    "rbrcontrols": "rbrcontrols_dll",
    "rbrcontrols.dll": "rbrcontrols_dll",
    "rbrcontrols_dll": "rbrcontrols_dll",
    "rsfstub": "rsfstub_dll",
    "rsfstub.dll": "rsfstub_dll",
    "rsfstub_dll": "rsfstub_dll",
    "rsf_launcher": "rsf_launcher_dll",
    "rsf_launcher.dll": "rsf_launcher_dll",
    "rsf_launcher_dll": "rsf_launcher_dll",
}

RE_FN_DECL = re.compile(
    r"^\s*(?:pub(?:\([^)]*\))?\s+)?(?:async\s+)?(?:unsafe\s+)?(?:const\s+)?(?:extern\s+(?:\"[^\"]*\"\s+)?)?fn\s+([A-Za-z_][A-Za-z0-9_]*)\b"
)
RE_PROV_TAG = re.compile(r"Provenance\s*:")
RE_VA_MENTION = re.compile(
    r"\b("
    r"rbr_sse_non4gb|rbr_sse_4gb_sm3|rbr_sse_4gb|rbr_sse|RBR"
    r"|ngp_dll|NGP(?:\.dll)?"
    r"|hedgehog3d_dll|HedgeHog3D(?:\.dll)?|HH3D"
    r"|locomotion_dll|LocoMotion(?:\.dll)?"
    r"|rbr_rx_dll|rbr_rx(?:\.dll)?"
    r"|ngpfmod_daemon_x64|NgpFmodDaemon(?:\.exe)?"
    r"|fmod_dll_x64|fmod(?:\.dll)?"
    r"|pacenote_dll|PaceNote(?:\.dll)?"
    r"|rbrhud_dll|RBRHUD(?:\.dll)?"
    r"|rbrcountdown_dll|RBRCountdown(?:\.dll)?"
    r"|rbrcontrols_dll|RBRControls(?:\.dll)?"
    r"|rsfstub_dll|RSFstub(?:\.dll)?"
    r")\s*[!:]\s*0x([0-9a-fA-F]{6,10})\b",
    re.IGNORECASE,
)
RE_CFG_TEST_ATTR = re.compile(r"^\s*#\s*\[\s*cfg\s*\(\s*test\s*\)\s*\]")
RE_MOD_DECL = re.compile(r"^\s*(?:pub(?:\([^)]*\))?\s+)?mod\s+[A-Za-z_][A-Za-z0-9_]*\b")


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


def _count_braces_in_code_line(line: str, state: dict[str, Any]) -> tuple[int, int]:
    """Count `{` and `}` outside Rust/WGSL comments and normal/raw string literals."""
    opens = 0
    closes = 0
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
            continue
        # Raw string literal: r"...", r#"..."#, br#"..."#
        if ch == "r" or (nxt == "br"):
            start = i + (2 if nxt == "br" else 1)
            j = start
            while j < n and line[j] == "#":
                j += 1
            if j < n and line[j] == '"' and (i == 0 or not (line[i - 1].isalnum() or line[i - 1] == "_")):
                state["raw_hashes"] = j - start
                i = j + 1
                continue
        if ch == '"':
            state["in_str"] = True
            i += 1
            continue
        if ch == "'":
            # Skip char literal `'x'` or `'\''` (do not mistake Rust lifetimes `'a` for char literals)
            if i + 2 < n and line[i + 1] == "\\" and i + 3 < n and line[i + 3] == "'":
                i += 4
                continue
            if i + 2 < n and line[i + 1] != "\\" and line[i + 2] == "'":
                i += 3
                continue
            i += 1
            continue
        if ch == "{":
            opens += 1
        elif ch == "}":
            closes += 1
        i += 1
    return opens, closes


def split_prod_lines(text: str, is_rust: bool) -> list[tuple[int, str]]:
    """Return `(1-based lineno, line)` pairs for production code, excluding `#[cfg(test)]` blocks."""
    lines = text.splitlines()
    if not is_rust:
        return [(i + 1, line) for i, line in enumerate(lines)]

    prod: list[tuple[int, str]] = []
    brace_state: dict[str, Any] = {"block_comment": 0, "in_str": False, "raw_hashes": None}
    depth = 0
    pending_cfg_test = False
    skip_until_depth: int | None = None
    skip_entered_brace = False

    for idx, line in enumerate(lines, 1):
        prev_depth = depth
        opens, closes = _count_braces_in_code_line(line, brace_state)
        depth = max(0, depth + opens - closes)

        if skip_until_depth is not None:
            if opens > 0:
                skip_entered_brace = True
            if skip_entered_brace and depth <= skip_until_depth:
                skip_until_depth = None
                skip_entered_brace = False
            elif not skip_entered_brace and line.strip().endswith(";"):
                skip_until_depth = None
            continue

        if RE_CFG_TEST_ATTR.match(line):
            pending_cfg_test = True
            continue

        if pending_cfg_test:
            stripped = line.strip()
            if not stripped or stripped.startswith("//") or stripped.startswith("#["):
                continue
            if RE_MOD_DECL.match(line) or RE_FN_DECL.match(line) or stripped.startswith(("use ", "const ", "static ", "struct ", "enum ", "impl ")):
                pending_cfg_test = False
                if opens > 0:
                    if depth > prev_depth:
                        skip_until_depth = prev_depth
                        skip_entered_brace = True
                elif not stripped.endswith(";"):
                    skip_until_depth = prev_depth
                    skip_entered_brace = False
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

    st = ModuleStats(
        path=rel,
        crate=crate,
        role=rec["role"],
        slice=rec["slice"],
        stage1b_status=rec["stage1b_status"],
        target_artifacts=list(rec.get("target_artifacts") or []),
        notes=rec.get("notes", ""),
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
        if role in ("retail_behavior", "mixed") and slc == "none":
            errors.append(f"{path}: {role} module must be assigned a Stage 1B slice (1B-1..1B-4)")
        if valid_artifacts is not None:
            for art in rec.get("target_artifacts") or []:
                if art not in valid_artifacts:
                    errors.append(f"{path}: unknown target_artifact {art!r}")

    missing = sorted(disk_files - seen)
    for m in missing:
        errors.append(f"unclassified production file under crates/*/src/: {m}")
    return errors


def load_db_index(conn: sqlite3.Connection) -> dict[str, Any]:
    """Load read-only RAM function ranges, triage metadata, and dispositions from index.sqlite."""
    artifacts = {r[0] for r in conn.execute("SELECT id FROM artifacts")}
    funcs: dict[tuple[str, int], dict[str, Any]] = {}
    ranges_by_art: dict[str, list[tuple[int, int]]] = defaultdict(list)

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
            ranges_by_art[art].append((va, va + body))

    sorted_starts: dict[str, list[int]] = {}
    sorted_ends: dict[str, list[int]] = {}
    for art, pairs in ranges_by_art.items():
        pairs.sort()
        sorted_starts[art] = [p[0] for p in pairs]
        sorted_ends[art] = [p[1] for p in pairs]

    return {
        "artifacts": artifacts,
        "funcs": funcs,
        "starts": sorted_starts,
        "ends": sorted_ends,
    }


def resolve_va_in_db(db_idx: dict[str, Any], art: str, va: int) -> tuple[str, int | None, dict[str, Any] | None]:
    """Classify `(art, va)` against index.sqlite: `exact`, `mid_function`, `unindexed_art`, or `not_found`."""
    exact = db_idx["funcs"].get((art, va))
    if exact is not None:
        return "exact", va, exact
    starts = db_idx["starts"].get(art)
    if not starts:
        return "unindexed_art", None, None
    pos = bisect.bisect_right(starts, va) - 1
    if pos >= 0 and va < db_idx["ends"][art][pos]:
        entry = starts[pos]
        return "mid_function", entry, db_idx["funcs"].get((art, entry))
    return "not_found", None, None


def find_stale_impl_refs(root: Path, symbols: list[dict[str, Any]]) -> list[tuple[str, str, str]]:
    """Verify every `impl_refs` entry (`file::Item` or `file::Type::method`) exists in its target file."""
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
                file_cache[rel_file] = fpath.read_text(encoding="utf-8", errors="replace")
            content = file_cache[rel_file]
            # Check final identifier (function, method, const, struct, enum, variant) is present as a token
            leaf = parts[-1].split("(")[0].strip()
            if not leaf or leaf == "*":
                continue
            if not re.search(rf"\b{re.escape(leaf)}\b", content):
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
        p = root / rec["path"]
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


def cmd_stale_refs(root: Path, symbols: list[dict[str, Any]]) -> int:
    stale = find_stale_impl_refs(root, symbols)
    print(f"=== symbols.jsonl impl_refs check ({len(symbols)} symbols): {len(stale)} stale ===")
    for sym_key, ref, reason in stale:
        print(f"  {sym_key:28s} {reason:28s} {ref}")
    return 0 if not stale else 1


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
            return cmd_stale_refs(ROOT, symbols)
        if args.command == "check":
            return cmd_check(errors, len(modules))
        return 2
    finally:
        conn.close()


if __name__ == "__main__":
    raise SystemExit(main())
