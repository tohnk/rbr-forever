#!/usr/bin/env python3
"""Read-only CLI query helper for RSF RBR's SQLite recovery map (`analysis/recovery/index.sqlite`).

Modeled on NBA 2K14's `model_query.py` / `model_show.py` / `model_outline.py` and adapted to
RBR's multi-binary Schema v2 (artifacts, binary_hooks, rtti_classes, function_triage, knowledge_fts).

Always opens the database strictly read-only (`?mode=ro` + `PRAGMA query_only = ON`).

Usage:
  python3 -B analysis/tools/map_query.py show <artifact>:<va>
  python3 -B analysis/tools/map_query.py refs <artifact>:<va>
  python3 -B analysis/tools/map_query.py outline <artifact>:<va> [--depth 3]
  python3 -B analysis/tools/map_query.py class <pattern> [--methods]
  python3 -B analysis/tools/map_query.py hooks [--module PAT] [--target VA] [--unmapped]
  python3 -B analysis/tools/map_query.py strings <pattern> [--artifact ART]
  python3 -B analysis/tools/map_query.py fts <query> [--type claim|gap|symbol|subsystem|asset_format|disposition]
  python3 -B analysis/tools/map_query.py frontier [--kind summary|consequential|l34|decided-1hop|ngp|rtti|rtti-partial|islands|gray]
  python3 -B analysis/tools/map_query.py audit-plumbing [--artifact ART] [--cluster SUBSTR] [--min-bytes 64] [--min-fp 2]
  python3 -B analysis/tools/map_query.py sql "<SELECT ...>"
"""

from __future__ import annotations

import argparse
import os
import re
import sqlite3
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent.parent
DEFAULT_DB = ROOT / "analysis" / "recovery" / "index.sqlite"


def default_db_path() -> Path:
    env_db = os.environ.get("RBR_RECOVERY_DB", "").strip()
    return Path(env_db) if env_db else DEFAULT_DB

ARTIFACT_ALIASES: dict[str, str] = {
    "rbr": "rbr_sse_non4gb",
    "rbr_sse": "rbr_sse_non4gb",
    "rbr_sse_non4gb": "rbr_sse_non4gb",
    "richardburnsrally_sse": "rbr_sse_non4gb",
    "richardburnsrally_sse.exe": "rbr_sse_non4gb",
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
    "fmod_daemon": "ngpfmod_daemon_x64",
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


def resolve_artifact(raw: str | None) -> str | None:
    if raw is None:
        return None
    s = raw.strip()
    if not s:
        return None
    low = s.lower()
    return ARTIFACT_ALIASES.get(low, low)


def _like_escape(pattern: str) -> str:
    """Escape SQLite LIKE wildcards (`\\`, `%`, `_`) for literal substring matching."""
    return pattern.replace("\\", "\\\\").replace("%", "\\%").replace("_", "\\_")


def parse_va(raw: str) -> int:
    s = raw.strip()
    if s.lower().startswith("0x"):
        return int(s, 16)
    return int(s, 16)


def parse_target(spec: str, artifact_opt: str | None = None) -> tuple[str | None, int]:
    """Parse `<artifact>:<va>`, `<artifact>!<va>`, or bare `<va>`."""
    s = spec.strip()
    for sep in (":", "!"):
        if sep in s:
            art_part, va_part = s.split(sep, 1)
            return resolve_artifact(art_part), parse_va(va_part)
    return resolve_artifact(artifact_opt), parse_va(s)


QUARANTINED_RERBR_COLUMNS: frozenset[str] = frozenset(
    {
        "rerbr_reference",
        "rerbr_status",
        "rerbr_comparison",
        "rerbr_notes",
    }
)
_SQLITE_RECURSIVE = getattr(sqlite3, "SQLITE_RECURSIVE", 33)


def _readonly_authorizer(
    action: int,
    arg1: str | None,
    arg2: str | None,
    _db_name: str | None,
    _trigger_name: str | None,
) -> int:
    """Strict read-only SQLite authorizer: blocks ATTACH, PRAGMA, DML/DDL, and quarantined rerbr_* columns."""
    if action in (sqlite3.SQLITE_SELECT, _SQLITE_RECURSIVE):
        return sqlite3.SQLITE_OK
    if action == sqlite3.SQLITE_FUNCTION:
        fn = (arg2 or "").lower()
        if fn == "load_extension":
            return sqlite3.SQLITE_DENY
        return sqlite3.SQLITE_OK
    if action == sqlite3.SQLITE_PRAGMA:
        # FTS5 internally checks read-only `PRAGMA data_version` (no argument) when querying shadow tables.
        if (arg1 or "").lower() == "data_version" and arg2 is None:
            return sqlite3.SQLITE_OK
        return sqlite3.SQLITE_DENY
    if action == sqlite3.SQLITE_READ:
        col = (arg2 or "").lower()
        if col in QUARANTINED_RERBR_COLUMNS or col.startswith("rerbr_"):
            return sqlite3.SQLITE_DENY
        return sqlite3.SQLITE_OK
    return sqlite3.SQLITE_DENY


def open_ro(db_path: Path) -> sqlite3.Connection:
    resolved = db_path.resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"SQLite recovery map not found: {resolved}")
    conn = sqlite3.connect(f"{resolved.as_uri()}?mode=ro", uri=True)
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA query_only = ON;")
    try:
        row = conn.execute("SELECT value FROM metadata WHERE key = 'rerbr_quarantined'").fetchone()
    except sqlite3.Error as err:
        conn.close()
        raise sqlite3.DatabaseError(
            f"SQLite recovery map missing verified quarantine metadata ({err}); "
            "rebuild with `python3 -B analysis/tools/build_map.py`"
        ) from err
    if row is None or str(row[0]) != "true":
        conn.close()
        raise sqlite3.DatabaseError(
            "SQLite recovery map is not verified rerbr-redacted (metadata rerbr_quarantined != 'true'); "
            "rebuild with `python3 -B analysis/tools/build_map.py`"
        )
    conn.set_authorizer(_readonly_authorizer)
    return conn


def _fmt_va(va: int | None) -> str:
    if va is None:
        return "-"
    return f"0x{va:08x}"


def _sanitize_preview(text: str | None) -> str:
    if not text:
        return ""
    return text.replace("\r", "\\r").replace("\n", "\\n")


def _resolve_func_matches(conn: sqlite3.Connection, art: str | None, va: int) -> list[sqlite3.Row]:
    if art:
        return conn.execute(
            """
            SELECT f.artifact_id, f.entry_va, f.entry_hex, f.name, f.size_bytes,
                   f.classification, f.subsystem_id, f.decompile_status, f.coverage_level, f.notes,
                   ft.display_name, ft.body_bytes, ft.insn_count, ft.in_deg, ft.out_deg,
                   ft.rtti_class, ft.rtti_role, ft.rtti_domain, ft.inferred_subsystem,
                   ft.is_ngp_patched, ft.ngp_patch_sites, ft.ngp_patch_modules, ft.ngp_bypass_status,
                   ft.is_hook_handler, ft.triage_bucket, ft.triage_reason, ft.island_id
            FROM functions f
            LEFT JOIN function_triage ft
              ON ft.artifact_id = f.artifact_id AND ft.entry_va = f.entry_va
            WHERE f.artifact_id = ? AND f.address_space = 'ram' AND f.entry_va = ?
            """,
            (art, va),
        ).fetchall()
    return conn.execute(
        """
        SELECT f.artifact_id, f.entry_va, f.entry_hex, f.name, f.size_bytes,
               f.classification, f.subsystem_id, f.decompile_status, f.coverage_level, f.notes,
               ft.display_name, ft.body_bytes, ft.insn_count, ft.in_deg, ft.out_deg,
               ft.rtti_class, ft.rtti_role, ft.rtti_domain, ft.inferred_subsystem,
               ft.is_ngp_patched, ft.ngp_patch_sites, ft.ngp_patch_modules, ft.ngp_bypass_status,
               ft.is_hook_handler, ft.triage_bucket, ft.triage_reason, ft.island_id
        FROM functions f
        LEFT JOIN function_triage ft
          ON ft.artifact_id = f.artifact_id AND ft.entry_va = f.entry_va
        WHERE f.address_space = 'ram' AND f.entry_va = ?
        ORDER BY f.artifact_id
        """,
        (va,),
    ).fetchall()


def cmd_show(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    art, va = parse_target(args.target, args.artifact)
    rows = _resolve_func_matches(conn, art, va)
    if not rows:
        label = f"{art}:{_fmt_va(va)}" if art else _fmt_va(va)
        print(f"Function not found: {label}", file=sys.stderr)
        return 1
    if len(rows) > 1 and not art:
        print(f"Ambiguous VA {_fmt_va(va)} matched {len(rows)} artifacts (pass <artifact>:<va>):")
        for r in rows:
            print(f"  {r['artifact_id']}:{r['entry_hex']}  {r['display_name'] or r['name']}  ({r['coverage_level']})")
        return 2

    row = rows[0]
    a = row["artifact_id"]
    ev = row["entry_va"]
    disp = row["display_name"] or row["name"]
    sz = row["body_bytes"] if row["body_bytes"] is not None else row["size_bytes"]
    print(f"=== {a}:{row['entry_hex']}  {disp} ===")
    print(
        f"name={row['name']}  cov={row['coverage_level']}  decompile={row['decompile_status']}  "
        f"size={sz}B  insns={row['insn_count'] if row['insn_count'] is not None else '-'}  "
        f"deg=({row['in_deg'] or 0} in, {row['out_deg'] or 0} out)"
    )
    print(
        f"subsystem={row['subsystem_id'] or '-'} (inferred={row['inferred_subsystem'] or '-'})  "
        f"bucket={row['triage_bucket'] or '-'} ({row['triage_reason'] or '-'})  island={row['island_id'] or '-'}"
    )
    if row["rtti_class"]:
        print(f"rtti={row['rtti_class']}  role={row['rtti_role']}  domain={row['rtti_domain']}")
    if row["is_ngp_patched"] or row["is_hook_handler"] or row["ngp_bypass_status"]:
        print(
            f"ngp_patched={row['is_ngp_patched']} (sites={row['ngp_patch_sites']}, mods={row['ngp_patch_modules'] or '-'})  "
            f"bypass={row['ngp_bypass_status'] or '-'}  hook_handler={row['is_hook_handler']}"
        )
    if row["notes"]:
        print(f"notes: {row['notes']}")
    disp_row = conn.execute(
        "SELECT verdict, cluster_ref, subsystem_id, rationale, evidence_ref FROM triage_dispositions WHERE artifact_id = ? AND entry_va = ?",
        (a, ev),
    ).fetchone()
    if disp_row:
        print(
            f"disposition={disp_row['verdict']}  cluster={disp_row['cluster_ref'] or '-'}  "
            f"sub={disp_row['subsystem_id'] or '-'}  ev={disp_row['evidence_ref'] or '-'}"
        )
        print(f"  rationale: {disp_row['rationale']}")

    callers = conn.execute(
        """
        SELECT ce.caller_va, ce.edge_kind, COALESCE(ft.display_name, f.name, '') AS name,
               COALESCE(f.coverage_level, 'L0') AS cov
        FROM call_edges ce
        LEFT JOIN functions f
          ON f.artifact_id = ce.artifact_id AND f.address_space = 'ram' AND f.entry_va = ce.caller_va
        LEFT JOIN function_triage ft
          ON ft.artifact_id = ce.artifact_id AND ft.entry_va = ce.caller_va
        WHERE ce.artifact_id = ? AND ce.callee_space = 'ram' AND ce.callee_va = ?
        ORDER BY ce.caller_va
        LIMIT ?
        """,
        (a, ev, args.limit),
    ).fetchall()
    print(f"\nCallers ({len(callers)} shown, limit={args.limit}):")
    for c in callers:
        print(f"  <- {_fmt_va(c['caller_va'])} [{c['edge_kind']}] {c['cov']} {c['name']}")

    callees = conn.execute(
        """
        SELECT ce.callee_space, ce.callee_va, ce.edge_kind,
               COALESCE(NULLIF(ft.display_name, ''), NULLIF(f.name, ''), NULLIF(ce.callee_name, ''), '') AS name,
               ce.callee_ns, COALESCE(f.coverage_level, '') AS cov
        FROM call_edges ce
        LEFT JOIN functions f
          ON f.artifact_id = ce.artifact_id AND f.address_space = ce.callee_space AND f.entry_va = ce.callee_va
        LEFT JOIN function_triage ft
          ON ft.artifact_id = ce.artifact_id AND ce.callee_space = 'ram' AND ft.entry_va = ce.callee_va
        WHERE ce.artifact_id = ? AND ce.caller_va = ?
        ORDER BY ce.callee_space, ce.callee_va
        LIMIT ?
        """,
        (a, ev, args.limit),
    ).fetchall()
    print(f"\nCallees ({len(callees)} shown, limit={args.limit}):")
    for c in callees:
        tgt = _fmt_va(c["callee_va"]) if c["callee_space"] == "ram" else f"EXT:{c['callee_ns']}!{c['name']}"
        lbl = f"{c['cov']} {c['name']}" if c["callee_space"] == "ram" else ""
        print(f"  -> {tgt} [{c['edge_kind']}] {lbl}".rstrip())

    strs = conn.execute(
        "SELECT str_va, value FROM func_strings WHERE artifact_id = ? AND func_va = ? ORDER BY str_va LIMIT ?",
        (a, ev, args.limit),
    ).fetchall()
    if strs:
        print(f"\nStrings ({len(strs)} shown):")
        for s in strs:
            print(f"  {_fmt_va(s['str_va'])}  {s['value']!r}")

    imps = conn.execute(
        "SELECT dll_name, api_name FROM func_imports WHERE artifact_id = ? AND func_va = ? ORDER BY dll_name, api_name LIMIT ?",
        (a, ev, args.limit),
    ).fetchall()
    if imps:
        print(f"\nImports ({len(imps)} shown):")
        for imp in imps:
            print(f"  {imp['dll_name']}!{imp['api_name']}")

    hooks = conn.execute(
        """
        SELECT id, source_artifact_id, source_func_va, target_artifact_id, target_va, target_func_va,
               handler_va, hook_kind, status, source_module_label, summary
        FROM binary_hooks
        WHERE (target_artifact_id = ? AND target_func_va = ?)
           OR (source_artifact_id = ? AND (source_func_va = ? OR handler_va = ?))
        ORDER BY id
        LIMIT ?
        """,
        (a, ev, a, ev, ev, args.limit),
    ).fetchall()
    if hooks:
        print(f"\nBinary hooks ({len(hooks)} shown):")
        for h in hooks:
            print(
                f"  {h['id']} [{h['hook_kind']}/{h['status']}] "
                f"{h['source_artifact_id']}:{_fmt_va(h['handler_va'] or h['source_func_va'])} -> "
                f"{h['target_artifact_id']}:{_fmt_va(h['target_va'])} ({h['source_module_label'] or '-'}) {h['summary']}"
            )

    claims = conn.execute(
        """
        SELECT c.id, c.status, c.subsystem_id, cs.role, c.statement
        FROM claim_subjects cs
        JOIN claims c ON c.id = cs.claim_id
        WHERE cs.artifact_id = ? AND cs.va = ?
        ORDER BY c.id
        """,
        (a, ev),
    ).fetchall()
    if claims:
        print(f"\nClaims ({len(claims)}):")
        for c in claims:
            print(f"  {c['id']} [{c['status']}/{c['subsystem_id']}/{c['role']}]: {c['statement'][:160]}")

    gaps = conn.execute(
        """
        SELECT g.id, g.status, g.impact, g.title
        FROM gap_artifacts ga
        JOIN gaps g ON g.id = ga.gap_id
        WHERE ga.artifact_id = ? AND ga.va = ?
        ORDER BY g.id
        """,
        (a, ev),
    ).fetchall()
    if gaps:
        print(f"\nGaps ({len(gaps)}):")
        for g in gaps:
            print(f"  {g['id']} [{g['status']}/{g['impact']}]: {g['title']}")

    return 0


def cmd_refs(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    """List all incoming references to a virtual address (callers, vtable/ctors, hooks, string xrefs, claims, gaps)."""
    art, va = parse_target(args.target, args.artifact)
    art_filter = " AND artifact_id = ?" if art else ""
    art_params: tuple[Any, ...] = (art,) if art else ()

    print(f"=== References to {(art + ':' if art else '')}{_fmt_va(va)} ===")
    total = 0

    callers = conn.execute(
        f"""
        SELECT ce.artifact_id, ce.caller_va, ce.edge_kind,
               COALESCE(ft.display_name, f.name, '') AS name,
               COALESCE(f.coverage_level, 'L0') AS cov
        FROM call_edges ce
        LEFT JOIN functions f
          ON f.artifact_id = ce.artifact_id AND f.address_space = 'ram' AND f.entry_va = ce.caller_va
        LEFT JOIN function_triage ft
          ON ft.artifact_id = ce.artifact_id AND ft.entry_va = ce.caller_va
        WHERE ce.callee_space = 'ram' AND ce.callee_va = ?{art_filter.replace('artifact_id', 'ce.artifact_id')}
        ORDER BY ce.artifact_id, ce.caller_va
        LIMIT ?
        """,
        (va, *art_params, args.limit),
    ).fetchall()
    if callers:
        total += len(callers)
        print(f"\nCallers ({len(callers)} shown):")
        for c in callers:
            print(f"  {c['artifact_id']}:{_fmt_va(c['caller_va'])} [{c['edge_kind']}] {c['cov']} {c['name']}")

    vslots = conn.execute(
        f"""
        SELECT artifact_id, class_name, vtable_va, slot_idx, func_va
        FROM vtable_slots
        WHERE (vtable_va = ? OR func_va = ?){art_filter}
        ORDER BY artifact_id, vtable_va, slot_idx
        LIMIT ?
        """,
        (va, va, *art_params, args.limit),
    ).fetchall()
    if vslots:
        total += len(vslots)
        print(f"\nVtable slots ({len(vslots)} shown):")
        for v in vslots:
            print(f"  {v['artifact_id']} {v['class_name']} vtable={_fmt_va(v['vtable_va'])}[{v['slot_idx']:02d}] -> {_fmt_va(v['func_va'])}")

    ctors = conn.execute(
        f"""
        SELECT artifact_id, class_name, vtable_va, func_va
        FROM class_ctors
        WHERE (vtable_va = ? OR func_va = ?){art_filter}
        ORDER BY artifact_id, vtable_va, func_va
        LIMIT ?
        """,
        (va, va, *art_params, args.limit),
    ).fetchall()
    if ctors:
        total += len(ctors)
        print(f"\nClass ctors ({len(ctors)} shown):")
        for c in ctors:
            print(f"  {c['artifact_id']} {c['class_name']} vtable={_fmt_va(c['vtable_va'])} ctor={_fmt_va(c['func_va'])}")

    str_refs = conn.execute(
        f"""
        SELECT fs.artifact_id, fs.func_va, fs.value,
               COALESCE(ft.display_name, f.name, '') AS name,
               COALESCE(f.coverage_level, 'L0') AS cov
        FROM func_strings fs
        LEFT JOIN functions f
          ON f.artifact_id = fs.artifact_id AND f.address_space = 'ram' AND f.entry_va = fs.func_va
        LEFT JOIN function_triage ft
          ON ft.artifact_id = fs.artifact_id AND ft.entry_va = fs.func_va
        WHERE fs.str_va = ?{art_filter.replace('artifact_id', 'fs.artifact_id')}
        ORDER BY fs.artifact_id, fs.func_va
        LIMIT ?
        """,
        (va, *art_params, args.limit),
    ).fetchall()
    if str_refs:
        total += len(str_refs)
        print(f"\nString xrefs ({len(str_refs)} shown):")
        for s in str_refs:
            print(f"  {s['artifact_id']}:{_fmt_va(s['func_va'])} [{s['cov']}] {s['name']} -> {s['value']!r}")

    if art:
        hook_cond = (
            "((target_artifact_id = ? AND (target_va = ? OR target_func_va = ?)) "
            "OR (source_artifact_id = ? AND (handler_va = ? OR source_func_va = ? OR source_site_va = ?)))"
        )
        hook_params: list[Any] = [art, va, va, art, va, va, va, args.limit]
    else:
        hook_cond = "(target_va = ? OR target_func_va = ? OR handler_va = ? OR source_func_va = ? OR source_site_va = ?)"
        hook_params = [va, va, va, va, va, args.limit]
    hooks = conn.execute(
        f"""
        SELECT id, source_artifact_id, source_func_va, target_artifact_id, target_va,
               target_func_va, handler_va, hook_kind, status, source_module_label, summary
        FROM binary_hooks
        WHERE {hook_cond}
        ORDER BY id
        LIMIT ?
        """,
        hook_params,
    ).fetchall()
    if hooks:
        total += len(hooks)
        print(f"\nBinary hooks ({len(hooks)} shown):")
        for h in hooks:
            print(
                f"  {h['id']} [{h['hook_kind']}/{h['status']}] "
                f"{h['source_artifact_id']}:{_fmt_va(h['handler_va'] or h['source_func_va'])} -> "
                f"{h['target_artifact_id']}:{_fmt_va(h['target_va'])} ({h['source_module_label'] or '-'}) {h['summary']}"
            )

    claims = conn.execute(
        f"""
        SELECT cs.artifact_id, c.id, c.status, c.subsystem_id, cs.role, c.statement
        FROM claim_subjects cs
        JOIN claims c ON c.id = cs.claim_id
        WHERE cs.va = ?{art_filter.replace('artifact_id', 'cs.artifact_id')}
        ORDER BY c.id
        LIMIT ?
        """,
        (va, *art_params, args.limit),
    ).fetchall()
    if claims:
        total += len(claims)
        print(f"\nClaims ({len(claims)} shown):")
        for c in claims:
            print(f"  {c['artifact_id']} {c['id']} [{c['status']}/{c['subsystem_id']}/{c['role']}]: {c['statement'][:140]}")

    gaps = conn.execute(
        f"""
        SELECT ga.artifact_id, g.id, g.status, g.impact, g.title
        FROM gap_artifacts ga
        JOIN gaps g ON g.id = ga.gap_id
        WHERE ga.va = ?{art_filter.replace('artifact_id', 'ga.artifact_id')}
        ORDER BY g.id
        LIMIT ?
        """,
        (va, *art_params, args.limit),
    ).fetchall()
    if gaps:
        total += len(gaps)
        print(f"\nGaps ({len(gaps)} shown):")
        for g in gaps:
            print(f"  {g['artifact_id']} {g['id']} [{g['status']}/{g['impact']}]: {g['title']}")

    if total == 0:
        print("  (no references found)")
    return 0


def cmd_outline(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    art, va = parse_target(args.target, args.artifact)
    rows = _resolve_func_matches(conn, art, va)
    if not rows:
        print(f"Function not found: {args.target}", file=sys.stderr)
        return 1
    if len(rows) > 1 and not art:
        print(f"Ambiguous VA {_fmt_va(va)}; specify <artifact>:<va>", file=sys.stderr)
        return 2
    a = rows[0]["artifact_id"]

    meta_cache: dict[int, sqlite3.Row | None] = {}

    def get_meta(fva: int) -> sqlite3.Row | None:
        if fva not in meta_cache:
            r = conn.execute(
                """
                SELECT f.entry_va, f.name, f.coverage_level,
                       COALESCE(ft.display_name, f.name) AS display_name,
                       COALESCE(ft.body_bytes, f.size_bytes, 0) AS body_bytes,
                       COALESCE(ft.in_deg, 0) AS in_deg,
                       COALESCE(ft.triage_bucket, '') AS bucket,
                       COALESCE(ft.is_ngp_patched, 0) AS patched,
                       COALESCE(ft.rtti_class, '') AS rtti_class,
                       COALESCE(td.verdict, '') AS disposition
                FROM functions f
                LEFT JOIN function_triage ft
                  ON ft.artifact_id = f.artifact_id AND ft.entry_va = f.entry_va
                LEFT JOIN triage_dispositions td
                  ON td.artifact_id = f.artifact_id AND td.entry_va = f.entry_va
                WHERE f.artifact_id = ? AND f.address_space = 'ram' AND f.entry_va = ?
                """,
                (a, fva),
            ).fetchone()
            meta_cache[fva] = r
        return meta_cache[fva]

    def sample_strings(fva: int) -> str:
        srows = conn.execute(
            "SELECT value FROM func_strings WHERE artifact_id = ? AND func_va = ? ORDER BY str_va LIMIT 2",
            (a, fva),
        ).fetchall()
        return " | ".join(repr(r["value"][:40]) for r in srows)

    # Track the shallowest depth at which each node was actually expanded (`args.depth + 1` if seen unexpanded at leaf depth).
    best_expanded_depth: dict[int, int] = {}
    printed = [0]

    def walk(fva: int, depth: int, edge_kind: str) -> None:
        if printed[0] >= args.max_nodes:
            return
        printed[0] += 1
        indent = "  " * depth
        m = get_meta(fva)
        if m is None:
            print(f"{indent}[{edge_kind}] {_fmt_va(fva)} (not in functions)")
            return
        flags = []
        if m["patched"]:
            flags.append("NGP-PATCHED")
        if m["rtti_class"]:
            flags.append(m["rtti_class"])
        tag = f" ({', '.join(flags)})" if flags else ""
        hints = sample_strings(fva) if args.hints else ""
        hint_s = f"  -- {hints}" if hints else ""
        prefix = f"[{edge_kind}] " if depth > 0 else ""

        prev_depth = best_expanded_depth.get(fva)
        will_expand = not (depth > 0 and m["in_deg"] > args.max_callers) and depth < args.depth
        if prev_depth is not None and (not will_expand or prev_depth <= depth):
            print(f"{indent}{prefix}{_fmt_va(fva)} {m['display_name']} [seen]")
            return
        best_expanded_depth[fva] = depth if will_expand else (prev_depth if prev_depth is not None else args.depth + 1)

        shared = depth > 0 and m["in_deg"] > args.max_callers
        shared_tag = f" [shared in_deg={m['in_deg']}]" if shared else ""
        disp_tag = f" disp={m['disposition']}" if m["disposition"] else ""
        print(
            f"{indent}{prefix}{_fmt_va(fva)} {m['display_name']} "
            f"[{m['coverage_level']} {m['body_bytes']}B {m['bucket'] or '-'}{disp_tag}]{tag}{shared_tag}{hint_s}"
        )
        if not will_expand:
            return

        edges = conn.execute(
            """
            SELECT DISTINCT callee_va, edge_kind
            FROM call_edges
            WHERE artifact_id = ? AND caller_va = ? AND callee_space = 'ram'
              AND edge_kind IN ('direct', 'tail', 'vtable', 'fnptr')
            ORDER BY callee_va
            """,
            (a, fva),
        ).fetchall()
        for e in edges:
            if printed[0] >= args.max_nodes:
                print(f"{indent}  ... (node cap {args.max_nodes} reached)")
                return
            walk(e["callee_va"], depth + 1, e["edge_kind"])

    print(f"=== Call outline: {a}:{_fmt_va(va)} (depth={args.depth}, max_callers={args.max_callers}) ===")
    walk(va, 0, "root")
    return 0


def cmd_class(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    art = resolve_artifact(args.artifact)
    pat = f"%{_like_escape(args.pattern)}%"
    params: list[Any] = [pat, pat]
    where = "(demangled_name LIKE ? ESCAPE '\\' OR raw_mangled LIKE ? ESCAPE '\\')"
    if art:
        where += " AND artifact_id = ?"
        params.append(art)
    params.append(args.limit)
    rows = conn.execute(
        f"""
        SELECT artifact_id, vtable_va, vtable_hex, demangled_name, domain, bases_json,
               slot_count, ctor_count, covered_fns, total_own_bytes
        FROM rtti_classes
        WHERE {where}
        ORDER BY total_own_bytes DESC, demangled_name
        LIMIT ?
        """,
        params,
    ).fetchall()
    print(f"Matched {len(rows)} RTTI classes (limit={args.limit}):")
    shown_priv_classes: set[tuple[str, str]] = set()
    for r in rows:
        act_cov = conn.execute(
            """
            SELECT COUNT(*)
            FROM v_function_effective_verdict
            WHERE artifact_id = ? AND rtti_class = ?
              AND effective_verdict IN ('ported_verified', 'ported_unlogged')
            """,
            (r["artifact_id"], r["demangled_name"]),
        ).fetchone()[0]
        cov_str = f"{act_cov}" if act_cov == r["covered_fns"] else f"{act_cov}(direct={r['covered_fns']})"
        print(
            f"  {r['artifact_id']}:{r['vtable_hex']}  {r['demangled_name']}  "
            f"[{r['domain']}] slots={r['slot_count']} ctors={r['ctor_count']} "
            f"cov={cov_str} own={r['total_own_bytes']}B bases={r['bases_json']}"
        )
        if args.methods:
            ctors = conn.execute(
                """
                SELECT cc.func_va,
                       COALESCE(f.coverage_level, 'L0') AS cov,
                       COALESCE(ft.body_bytes, f.size_bytes, 0) AS body_bytes,
                       COALESCE(ft.triage_bucket, '-') AS bucket,
                       COALESCE(ft.rtti_role, '-') AS rtti_role,
                       COALESCE(ft.display_name, f.name, '') AS display_name,
                       CASE
                           WHEN f.coverage_level IN ('L3', 'L4') THEN 'ported_verified'
                           WHEN td.verdict IS NOT NULL THEN td.verdict
                           WHEN ft.triage_bucket IN ('in_scope_game', 'unclassified_app') THEN 'undecided'
                           ELSE '-'
                       END AS verdict
                FROM class_ctors cc
                LEFT JOIN functions f
                  ON f.artifact_id = cc.artifact_id AND f.address_space = 'ram' AND f.entry_va = cc.func_va
                LEFT JOIN function_triage ft
                  ON ft.artifact_id = cc.artifact_id AND ft.entry_va = cc.func_va
                LEFT JOIN triage_dispositions td
                  ON td.artifact_id = cc.artifact_id AND td.entry_va = cc.func_va
                WHERE cc.artifact_id = ? AND cc.vtable_va = ?
                ORDER BY cc.func_va
                """,
                (r["artifact_id"], r["vtable_va"]),
            ).fetchall()
            for c in ctors:
                print(
                    f"      ctor {_fmt_va(c['func_va'])}  "
                    f"[{c['cov']} {c['verdict']} {c['body_bytes']}B {c['bucket']} {c['rtti_role']}] {c['display_name']}".rstrip()
                )
            slots = conn.execute(
                """
                SELECT vs.slot_idx, vs.func_va,
                       COALESCE(f.coverage_level, 'L0') AS cov,
                       COALESCE(ft.body_bytes, f.size_bytes, 0) AS body_bytes,
                       COALESCE(ft.triage_bucket, '-') AS bucket,
                       COALESCE(ft.rtti_role, '-') AS rtti_role,
                       COALESCE(ft.display_name, f.name, '') AS display_name,
                       CASE
                           WHEN f.coverage_level IN ('L3', 'L4') THEN 'ported_verified'
                           WHEN td.verdict IS NOT NULL THEN td.verdict
                           WHEN ft.triage_bucket IN ('in_scope_game', 'unclassified_app') THEN 'undecided'
                           ELSE '-'
                       END AS verdict
                FROM vtable_slots vs
                LEFT JOIN functions f
                  ON f.artifact_id = vs.artifact_id AND f.address_space = 'ram' AND f.entry_va = vs.func_va
                LEFT JOIN function_triage ft
                  ON ft.artifact_id = vs.artifact_id AND ft.entry_va = vs.func_va
                LEFT JOIN triage_dispositions td
                  ON td.artifact_id = vs.artifact_id AND td.entry_va = vs.func_va
                WHERE vs.artifact_id = ? AND vs.vtable_va = ?
                ORDER BY vs.slot_idx
                """,
                (r["artifact_id"], r["vtable_va"]),
            ).fetchall()
            for s in slots:
                print(
                    f"      vfn[{s['slot_idx']:02d}] {_fmt_va(s['func_va'])}  "
                    f"[{s['cov']} {s['verdict']} {s['body_bytes']}B {s['bucket']} {s['rtti_role']}] {s['display_name']}".rstrip()
                )
            cls_key = (r["artifact_id"], r["demangled_name"])
            if cls_key not in shown_priv_classes:
                shown_priv_classes.add(cls_key)
                privs = conn.execute(
                    """
                    SELECT ft.entry_va,
                           COALESCE(f.coverage_level, 'L0') AS cov,
                           ft.body_bytes,
                           ft.triage_bucket AS bucket,
                           ft.display_name,
                           CASE
                               WHEN f.coverage_level IN ('L3', 'L4') THEN 'ported_verified'
                               WHEN td.verdict IS NOT NULL THEN td.verdict
                               WHEN ft.triage_bucket IN ('in_scope_game', 'unclassified_app') THEN 'undecided'
                               ELSE '-'
                           END AS verdict
                    FROM function_triage ft
                    LEFT JOIN functions f
                      ON f.artifact_id = ft.artifact_id AND f.address_space = 'ram' AND f.entry_va = ft.entry_va
                    LEFT JOIN triage_dispositions td
                      ON td.artifact_id = ft.artifact_id AND td.entry_va = ft.entry_va
                    WHERE ft.artifact_id = ? AND ft.rtti_class = ? AND ft.rtti_role = 'private_helper'
                    ORDER BY ft.body_bytes DESC, ft.entry_va
                    """,
                    cls_key,
                ).fetchall()
                for p in privs:
                    print(
                        f"      priv {_fmt_va(p['entry_va'])}  "
                        f"[{p['cov']} {p['verdict']} {p['body_bytes']}B {p['bucket']} private_helper] {p['display_name']}".rstrip()
                    )
    return 0


def cmd_hooks(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    if args.unmapped:
        if args.handler:
            print("map_query: --handler is not supported with hooks --unmapped", file=sys.stderr)
            return 2
        uconds: list[str] = []
        uparams: list[Any] = []
        art_opt = resolve_artifact(args.artifact)
        if args.target:
            t_art, tva = parse_target(args.target, art_opt)
            if t_art:
                uconds.append("artifact_id = ?")
                uparams.append(t_art)
            uconds.append("entry_hex = ?")
            uparams.append(_fmt_va(tva))
        elif art_opt:
            uconds.append("artifact_id = ?")
            uparams.append(art_opt)
        if args.module:
            uconds.append("ngp_patch_modules LIKE ? ESCAPE '\\'")
            uparams.append(f"%{_like_escape(args.module)}%")
        uwhere = ("WHERE " + " AND ".join(uconds)) if uconds else ""
        uparams.append(args.limit)
        rows = conn.execute(
            f"""
            SELECT artifact_id, entry_hex, body_bytes, ngp_patch_sites, ngp_patch_modules,
                   ngp_bypass_status, triage_bucket, display_name
            FROM v_unmapped_ngp_targets
            {uwhere}
            LIMIT ?
            """,
            uparams,
        ).fetchall()
        print(f"Unmapped NGP targets ({len(rows)} shown, limit={args.limit}):")
        for r in rows:
            print(
                f"  {r['artifact_id']}:{r['entry_hex']} {r['body_bytes']:>5}B sites={r['ngp_patch_sites']} "
                f"[{r['triage_bucket']}] {r['display_name']} ({r['ngp_patch_modules'] or '-'}) "
                f"bypass={r['ngp_bypass_status'] or '-'}"
            )
        return 0

    conds: list[str] = []
    params: list[Any] = []
    if args.artifact:
        art = resolve_artifact(args.artifact)
        conds.append("(source_artifact_id = ? OR target_artifact_id = ?)")
        params.extend([art, art])
    if args.module:
        conds.append("source_module_label LIKE ? ESCAPE '\\'")
        params.append(f"%{_like_escape(args.module)}%")
    if args.target:
        t_art, tva = parse_target(args.target)
        if t_art:
            conds.append("target_artifact_id = ?")
            params.append(t_art)
        conds.append("(target_va = ? OR target_func_va = ?)")
        params.extend([tva, tva])
    if args.handler:
        h_art, hva = parse_target(args.handler)
        if h_art:
            conds.append("source_artifact_id = ?")
            params.append(h_art)
        conds.append("handler_va = ?")
        params.append(hva)
    where = ("WHERE " + " AND ".join(conds)) if conds else ""
    params.append(args.limit)
    rows = conn.execute(
        f"""
        SELECT id, source_artifact_id, source_func_va, target_artifact_id, target_va,
               target_func_va, handler_va, hook_kind, status, source_module_label, summary
        FROM binary_hooks
        {where}
        ORDER BY source_artifact_id, target_va, id
        LIMIT ?
        """,
        params,
    ).fetchall()
    print(f"Matched {len(rows)} binary hooks (limit={args.limit}):")
    for h in rows:
        print(
            f"  {h['id']} [{h['hook_kind']}/{h['status']}] "
            f"{h['source_artifact_id']}:{_fmt_va(h['handler_va'] or h['source_func_va'])} -> "
            f"{h['target_artifact_id']}:{_fmt_va(h['target_va'])} (fn={_fmt_va(h['target_func_va'])}) "
            f"[{h['source_module_label'] or '-'}] {h['summary']}"
        )
    return 0


def cmd_strings(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    art = resolve_artifact(args.artifact)
    esc_pat = f"%{_like_escape(args.pattern)}%"
    params: list[Any] = [esc_pat]
    where = "fs.value LIKE ? ESCAPE '\\'"
    if art:
        where += " AND fs.artifact_id = ?"
        params.append(art)
    params.append(args.limit)
    rows = conn.execute(
        f"""
        SELECT fs.artifact_id, fs.func_va, fs.str_va, fs.value,
               COALESCE(ft.display_name, f.name, '') AS name,
               COALESCE(f.coverage_level, 'L0') AS cov,
               COALESCE(ft.triage_bucket, '') AS bucket
        FROM func_strings fs
        LEFT JOIN functions f
          ON f.artifact_id = fs.artifact_id AND f.address_space = 'ram' AND f.entry_va = fs.func_va
        LEFT JOIN function_triage ft
          ON ft.artifact_id = fs.artifact_id AND ft.entry_va = fs.func_va
        WHERE {where}
        ORDER BY fs.artifact_id, fs.func_va
        LIMIT ?
        """,
        params,
    ).fetchall()
    if rows:
        print(f"Matched {len(rows)} function string xrefs (limit={args.limit}):")
        for r in rows:
            print(
                f"  {r['artifact_id']}:{_fmt_va(r['func_va'])} [{r['cov']} {r['bucket'] or '-'}] "
                f"{r['name']}  @{_fmt_va(r['str_va'])} {r['value']!r}"
            )
        return 0

    # Fallback: raw strings table if no function xref matched
    sparams: list[Any] = [esc_pat]
    swhere = "value LIKE ? ESCAPE '\\'"
    if art:
        swhere += " AND artifact_id = ?"
        sparams.append(art)
    sparams.append(args.limit)
    srows = conn.execute(
        f"SELECT artifact_id, va_hex, value FROM strings WHERE {swhere} ORDER BY artifact_id, va LIMIT ?",
        sparams,
    ).fetchall()
    print(f"No func_strings xrefs matched; {len(srows)} raw strings matched (limit={args.limit}):")
    for r in srows:
        print(f"  {r['artifact_id']}:{r['va_hex']}  {r['value']!r}")
    return 0


def cmd_fts(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    conds = ["knowledge_fts MATCH ?"]
    params: list[Any] = [args.query]
    if args.type:
        conds.append("entity_type = ?")
        params.append(args.type)
    params.append(args.limit)
    rows = conn.execute(
        f"""
        SELECT entity_type, entity_id, title,
               snippet(knowledge_fts, 3, '[', ']', '...', 24) AS snip
        FROM knowledge_fts
        WHERE {' AND '.join(conds)}
        ORDER BY bm25(knowledge_fts)
        LIMIT ?
        """,
        params,
    ).fetchall()
    print(f"FTS matches for {args.query!r} ({len(rows)} shown, limit={args.limit}):")
    for r in rows:
        print(f"  [{r['entity_type']}] {r['entity_id']} — {r['title']}")
        if r["snip"]:
            print(f"      {r['snip']}")
    return 0


def cmd_frontier(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    art = resolve_artifact(args.artifact)
    kind = args.kind
    if kind == "summary":
        print("=== Core Engine Summary (v_core_engine_summary) ===")
        if args.subsystem:
            core_conds = ["ft.triage_bucket = 'in_scope_game'", "COALESCE(ft.inferred_subsystem, '(unassigned)') = ?"]
            core_params: list[Any] = [args.subsystem]
            if art:
                core_conds.append("ft.artifact_id = ?")
                core_params.append(art)
            core_rows = conn.execute(
                f"""
                SELECT ft.artifact_id,
                       COUNT(*) AS core_fns,
                       ROUND(SUM(ft.body_bytes) / 1024.0, 1) AS core_kb,
                       SUM(CASE WHEN ft.body_bytes > 128 THEN 1 ELSE 0 END) AS substantive_fns_gt128,
                       SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN 1 ELSE 0 END) AS l34_fns,
                       ROUND(SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN ft.body_bytes ELSE 0 END) / 1024.0, 1) AS l34_kb,
                       ROUND(100.0 * SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN ft.body_bytes ELSE 0 END) / MAX(SUM(ft.body_bytes), 1), 1) AS l34_pct_kb
                FROM function_triage ft
                LEFT JOIN functions f
                  ON f.artifact_id = ft.artifact_id AND f.address_space = 'ram' AND f.entry_va = ft.entry_va
                WHERE {' AND '.join(core_conds)}
                GROUP BY ft.artifact_id
                ORDER BY ft.artifact_id
                """,
                core_params,
            ).fetchall()
        else:
            core_rows = [
                r
                for r in conn.execute("SELECT * FROM v_core_engine_summary ORDER BY artifact_id")
                if not art or r["artifact_id"] == art
            ]
        for r in core_rows:
            print(
                f"  {r['artifact_id']:20s} fns={r['core_fns']:>5} ({r['core_kb']:>6.1f} KB, >128B={r['substantive_fns_gt128']:>4})  "
                f"L3/L4={r['l34_fns']:>3} ({r['l34_kb']:>5.1f} KB / {r['l34_pct_kb']:>4.1f}%)"
            )
        print("\n=== Subsystem Coverage (v_subsystem_coverage) ===")
        if art:
            sub_conds = ["ft.triage_bucket = 'in_scope_game'", "ft.artifact_id = ?"]
            sub_params: list[Any] = [art]
            if args.subsystem:
                sub_conds.append("COALESCE(ft.inferred_subsystem, '(unassigned)') = ?")
                sub_params.append(args.subsystem)
            sub_rows = conn.execute(
                f"""
                SELECT COALESCE(ft.inferred_subsystem, '(unassigned)') AS subsystem_id,
                       COUNT(*) AS core_fns,
                       ROUND(SUM(ft.body_bytes) / 1024.0, 1) AS core_kb,
                       SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN 1 ELSE 0 END) AS l34_fns,
                       ROUND(SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN ft.body_bytes ELSE 0 END) / 1024.0, 1) AS l34_kb,
                       ROUND(100.0 * SUM(CASE WHEN f.coverage_level IN ('L3', 'L4') THEN ft.body_bytes ELSE 0 END) / MAX(SUM(ft.body_bytes), 1), 1) AS l34_pct_kb
                FROM function_triage ft
                LEFT JOIN functions f
                  ON f.artifact_id = ft.artifact_id AND f.address_space = 'ram' AND f.entry_va = ft.entry_va
                WHERE {' AND '.join(sub_conds)}
                GROUP BY COALESCE(ft.inferred_subsystem, '(unassigned)')
                ORDER BY core_kb DESC
                """,
                sub_params,
            ).fetchall()
        else:
            sub_rows = [
                r
                for r in conn.execute("SELECT * FROM v_subsystem_coverage")
                if not args.subsystem or r["subsystem_id"] == args.subsystem
            ]
        for r in sub_rows:
            print(
                f"  {r['subsystem_id']:22s} fns={r['core_fns']:>5} ({r['core_kb']:>6.1f} KB)  "
                f"L3/L4={r['l34_fns']:>3} ({r['l34_kb']:>5.1f} KB / {r['l34_pct_kb']:>4.1f}%)"
            )
        return 0

    if kind == "consequential":
        def _conseq_agg_sql(group_cols: str, select_prefix: str, where_sql: str, order_sql: str) -> str:
            return f"""
                SELECT {select_prefix},
                       ROUND(SUM(body_bytes) / 1024.0, 1) AS total_kb,
                       ROUND(SUM(CASE WHEN effective_verdict = 'ported_verified' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS ported_verified_kb,
                       ROUND(SUM(CASE WHEN effective_verdict = 'ported_unlogged' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS ported_unlogged_kb,
                       ROUND(SUM(CASE WHEN effective_verdict = 'missing_consequential' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS missing_consequential_kb,
                       ROUND(SUM(CASE WHEN effective_verdict = 'plumbing_irrelevant' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS plumbing_irrelevant_kb,
                       ROUND(SUM(CASE WHEN effective_verdict = 'out_of_scope' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS out_of_scope_kb,
                       ROUND(SUM(CASE WHEN effective_verdict = 'undecided' THEN body_bytes ELSE 0 END) / 1024.0, 1) AS undecided_kb,
                       SUM(CASE WHEN effective_verdict = 'undecided' AND body_bytes > 128 THEN 1 ELSE 0 END) AS undecided_gt128_fns,
                       ROUND(SUM(CASE WHEN effective_verdict = 'undecided' AND body_bytes > 128 THEN body_bytes ELSE 0 END) / 1024.0, 1) AS undecided_gt128_kb,
                       ROUND(100.0 * SUM(CASE WHEN effective_verdict <> 'undecided' THEN body_bytes ELSE 0 END) / MAX(SUM(body_bytes), 1), 1) AS decided_pct_kb,
                       CASE WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END) = 0 THEN NULL
                            ELSE ROUND(100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged') THEN body_bytes ELSE 0 END)
                                       / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END), 1)
                       END AS min_consequential_pct_kb,
                       CASE WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END) = 0 THEN NULL
                            ELSE ROUND(100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'undecided') THEN body_bytes ELSE 0 END)
                                       / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential', 'undecided') THEN body_bytes ELSE 0 END), 1)
                       END AS max_consequential_pct_kb,
                       CASE WHEN SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential') THEN body_bytes ELSE 0 END) = 0 THEN NULL
                            ELSE ROUND(100.0 * SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged') THEN body_bytes ELSE 0 END)
                                       / SUM(CASE WHEN effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential') THEN body_bytes ELSE 0 END), 1)
                       END AS consequential_pct_kb
                FROM v_function_effective_verdict
                {where_sql}
                GROUP BY {group_cols}
                ORDER BY {order_sql}
            """

        print("=== Consequential Coverage by Binary & Bucket (v_consequential_coverage) ===")
        if args.subsystem:
            bconds = ["effective_subsystem = ?"]
            bparams: list[Any] = [args.subsystem]
            if art:
                bconds.append("artifact_id = ?")
                bparams.append(art)
            bin_rows = conn.execute(
                _conseq_agg_sql("artifact_id, triage_bucket", "artifact_id, triage_bucket", "WHERE " + " AND ".join(bconds), "triage_bucket, total_kb DESC"),
                bparams,
            ).fetchall()
        else:
            bin_rows = [
                r
                for r in conn.execute("SELECT * FROM v_consequential_coverage")
                if not art or r["artifact_id"] == art
            ]
        for r in bin_rows:
            cmin = f"{r['min_consequential_pct_kb']:>5.1f}%" if r["min_consequential_pct_kb"] is not None else "   n/a"
            cmax = f"{r['max_consequential_pct_kb']:>5.1f}%" if r["max_consequential_pct_kb"] is not None else "   n/a"
            cdec = f"{r['consequential_pct_kb']:>5.1f}%" if r["consequential_pct_kb"] is not None else "   n/a"
            print(
                f"  {r['artifact_id']:19s} [{r['triage_bucket']:16s}] tot={r['total_kb']:>6.1f}KB  "
                f"ver={r['ported_verified_kb']:>5.1f} unlog={r['ported_unlogged_kb']:>5.1f} "
                f"miss={r['missing_consequential_kb']:>5.1f} plumb={r['plumbing_irrelevant_kb']:>5.1f} "
                f"oos={r['out_of_scope_kb']:>4.1f} undec={r['undecided_kb']:>6.1f} (>128B={r['undecided_gt128_fns']:>4}/{r['undecided_gt128_kb']:>6.1f}KB)  "
                f"dec={r['decided_pct_kb']:>5.1f}% dec_rate={cdec} bounds=[{cmin}..{cmax}]"
            )
        print("\n=== Consequential Coverage by Subsystem (v_consequential_coverage_by_subsystem) ===")
        if art:
            sconds = ["artifact_id = ?"]
            sparams: list[Any] = [art]
            if args.subsystem:
                sconds.append("effective_subsystem = ?")
                sparams.append(args.subsystem)
            sub_rows = conn.execute(
                _conseq_agg_sql("effective_subsystem", "effective_subsystem AS subsystem_id", "WHERE " + " AND ".join(sconds), "undecided_gt128_kb DESC, total_kb DESC"),
                sparams,
            ).fetchall()
        else:
            sub_rows = [
                r
                for r in conn.execute("SELECT * FROM v_consequential_coverage_by_subsystem")
                if not args.subsystem or r["subsystem_id"] == args.subsystem
            ]
        for r in sub_rows:
            cmin = f"{r['min_consequential_pct_kb']:>5.1f}%" if r["min_consequential_pct_kb"] is not None else "   n/a"
            cmax = f"{r['max_consequential_pct_kb']:>5.1f}%" if r["max_consequential_pct_kb"] is not None else "   n/a"
            cdec = f"{r['consequential_pct_kb']:>5.1f}%" if r["consequential_pct_kb"] is not None else "   n/a"
            print(
                f"  {r['subsystem_id']:22s} tot={r['total_kb']:>6.1f}KB  "
                f"ver={r['ported_verified_kb']:>5.1f} unlog={r['ported_unlogged_kb']:>5.1f} "
                f"miss={r['missing_consequential_kb']:>5.1f} plumb={r['plumbing_irrelevant_kb']:>5.1f} "
                f"oos={r['out_of_scope_kb']:>4.1f} undec={r['undecided_kb']:>6.1f} (>128B={r['undecided_gt128_fns']:>4}/{r['undecided_gt128_kb']:>6.1f}KB)  "
                f"dec={r['decided_pct_kb']:>5.1f}% dec_rate={cdec} bounds=[{cmin}..{cmax}]"
            )
        return 0

    if kind == "l34":
        conds: list[str] = []
        params: list[Any] = []
        if art:
            conds.append("artifact_id = ?")
            params.append(art)
        if args.subsystem:
            conds.append("inferred_subsystem = ?")
            params.append(args.subsystem)
        where = ("WHERE " + " AND ".join(conds)) if conds else ""
        params.append(args.limit)
        rows = conn.execute(f"SELECT * FROM v_l34_frontier {where} LIMIT ?", params).fetchall()
        print(f"=== L3/L4 Frontier ({len(rows)} shown) ===")
        for r in rows:
            print(
                f"  {r['artifact_id']}:{r['entry_hex']} {r['body_bytes']:>5}B "
                f"l34_callers={r['called_by_l34_count']} sub={r['inferred_subsystem'] or '-'} "
                f"{r['display_name']}  ({r['calling_l34_fns'] or ''})"
            )
        return 0

    if kind == "decided-1hop":
        conds = ["body_bytes >= ?"]
        params = [args.min_bytes]
        if art:
            conds.append("artifact_id = ?")
            params.append(art)
        if args.subsystem:
            conds.append("effective_subsystem = ?")
            params.append(args.subsystem)
        if args.conseq_only:
            conds.append("conseq_neighbor_count > 0")
        if args.no_handles_only:
            conds.append("has_rtti_or_strings = 0")
        where = "WHERE " + " AND ".join(conds)
        tot_row = conn.execute(
            f"SELECT COUNT(*), ROUND(COALESCE(SUM(body_bytes), 0) / 1024.0, 1) FROM v_decided_frontier {where}",
            params,
        ).fetchone()
        params.append(args.limit)
        rows = conn.execute(f"SELECT * FROM v_decided_frontier {where} LIMIT ?", params).fetchall()
        print(
            f"=== 1-Hop Decided Frontier ({len(rows)} shown / {tot_row[0]} matching, {tot_row[1]} KB, min_bytes={args.min_bytes}) ==="
        )
        for r in rows:
            h_tag = "RS" if r["has_rtti_or_strings"] else "--"
            nbr_preview = _sanitize_preview(r["decided_neighbors"] or "")[:120]
            print(
                f"  {r['artifact_id']}:{r['entry_hex']} {r['body_bytes']:>5}B [{h_tag}] "
                f"nbr={r['decided_neighbor_count']:>2} (conseq={r['conseq_neighbor_count']:>2},plumb={r['plumbing_neighbor_count']:>2}) "
                f"sub={r['effective_subsystem']:18s} {r['display_name']}  <- {nbr_preview}"
            )
        return 0

    if kind == "ngp":
        if art and art != "ngp_dll":
            print(f"map_query: --kind ngp only covers ngp_dll (got --artifact {art})", file=sys.stderr)
            return 2
        conds = []
        params = []
        if args.subsystem:
            conds.append("effective_subsystem = ?")
            params.append(args.subsystem)
        where = ("WHERE " + " AND ".join(conds)) if conds else ""
        params.append(args.limit)
        rows = conn.execute(f"SELECT * FROM v_ngp_core_uncovered {where} LIMIT ?", params).fetchall()
        print(f"=== NGP Core Uncovered ({len(rows)} shown) ===")
        for r in rows:
            print(
                f"  ngp_dll:{r['entry_hex']} {r['body_bytes']:>5}B deg=({r['in_deg']},{r['out_deg']}) "
                f"handler={r['is_hook_handler']} sub={r['effective_subsystem']} {r['display_name']}  {_sanitize_preview(r['sample_strings'])}"
            )
        return 0

    if kind == "rtti":
        conds = []
        params = []
        if art:
            conds.append("r.artifact_id = ?")
            params.append(art)
        if args.subsystem:
            conds.append(
                """EXISTS (
                    SELECT 1 FROM v_function_effective_verdict v
                    WHERE v.artifact_id = r.artifact_id
                      AND v.rtti_class = r.demangled_name
                      AND v.effective_verdict = 'undecided'
                      AND v.effective_subsystem = ?
                )"""
            )
            params.append(args.subsystem)
        where = ("WHERE " + " AND ".join(conds)) if conds else ""
        params.append(args.limit)
        rows = conn.execute(f"SELECT r.* FROM v_uncovered_rtti_classes r {where} LIMIT ?", params).fetchall()
        print(f"=== Uncovered RTTI Classes ({len(rows)} shown) ===")
        for r in rows:
            print(
                f"  {r['artifact_id']}:{r['vtable_hex']} [{r['domain']}] {r['demangled_name']} "
                f"slots={r['slot_count']} ctors={r['ctor_count']} undec={r['undec_fns']} ({r['undec_kb']}KB)"
            )
        return 0

    if kind == "rtti-partial":
        conds = [
            "v.effective_verdict = 'undecided'",
            "v.rtti_class <> ''",
            """EXISTS (
                SELECT 1
                FROM v_function_effective_verdict v2
                WHERE v2.artifact_id = v.artifact_id
                  AND v2.rtti_class = v.rtti_class
                  AND v2.effective_verdict IN ('ported_verified', 'ported_unlogged')
            )""",
        ]
        params = []
        if art:
            conds.append("v.artifact_id = ?")
            params.append(art)
        if args.subsystem:
            conds.append("v.effective_subsystem = ?")
            params.append(args.subsystem)
        params.append(args.limit)
        rows = conn.execute(
            f"""
            SELECT v.artifact_id,
                   v.rtti_class,
                   COUNT(*) AS undec_fns,
                   ROUND(SUM(v.body_bytes) / 1024.0, 1) AS undec_kb,
                   SUM(CASE WHEN substr(v.rtti_role, 1, 4) = 'vfn_' THEN 1 ELSE 0 END) AS vfn_cnt,
                   SUM(CASE WHEN v.rtti_role = 'ctor_dtor' THEN 1 ELSE 0 END) AS ctor_cnt,
                   SUM(CASE WHEN v.rtti_role = 'private_helper' THEN 1 ELSE 0 END) AS priv_cnt
            FROM v_function_effective_verdict v
            WHERE {' AND '.join(conds)}
            GROUP BY v.artifact_id, v.rtti_class
            ORDER BY SUM(v.body_bytes) DESC, v.rtti_class
            LIMIT ?
            """,
            params,
        ).fetchall()
        print(f"=== Illuminated RTTI Classes with Undecided Methods ({len(rows)} shown) ===")
        for r in rows:
            print(
                f"  {r['artifact_id']:19s} {r['undec_kb']:>5.1f}KB ({r['undec_fns']:>3} undec: "
                f"vfn={r['vfn_cnt']:>2} ctor={r['ctor_cnt']:>2} priv={r['priv_cnt']:>2})  {r['rtti_class']}"
            )
        return 0

    if kind == "islands":
        conds = ["ci.fn_count < 200", "v.effective_verdict = 'undecided'"]
        params = []
        if art:
            conds.append("ci.artifact_id = ?")
            params.append(art)
        if args.subsystem:
            conds.append("v.effective_subsystem = ?")
            params.append(args.subsystem)
        params.append(args.limit)
        rows = conn.execute(
            f"""
            SELECT ci.artifact_id,
                   ci.island_id,
                   ci.dominant_bucket,
                   COUNT(*) AS undec_fns,
                   ROUND(SUM(v.body_bytes) / 1024.0, 1) AS undec_kb,
                   ci.top_classes,
                   ci.top_subsystems,
                   ci.top_strings
            FROM call_islands ci
            JOIN v_function_effective_verdict v
              ON v.artifact_id = ci.artifact_id AND v.island_id = ci.island_id
            WHERE {' AND '.join(conds)}
            GROUP BY ci.artifact_id, ci.island_id
            ORDER BY SUM(v.body_bytes) DESC, ci.island_id
            LIMIT ?
            """,
            params,
        ).fetchall()
        print(f"=== Small Undecided Call Islands (<200 fns; {len(rows)} shown) ===")
        for r in rows:
            meta = []
            if r["top_subsystems"]:
                meta.append(f"sub={_sanitize_preview(r['top_subsystems'])}")
            if r["top_classes"]:
                meta.append(f"cls={_sanitize_preview(r['top_classes'])[:80]}")
            if r["top_strings"]:
                meta.append(f"str={_sanitize_preview(r['top_strings'])[:80]}")
            meta_s = "  " + " | ".join(meta) if meta else ""
            print(
                f"  {r['artifact_id']:19s} island={r['island_id']:<4} [{r['dominant_bucket']:16s}] "
                f"{r['undec_kb']:>5.1f}KB ({r['undec_fns']:>3} undec){meta_s}"
            )
        return 0

    conds = []
    params = []
    if art:
        conds.append("artifact_id = ?")
        params.append(art)
    if args.subsystem:
        conds.append("effective_subsystem = ?")
        params.append(args.subsystem)
    where = ("WHERE " + " AND ".join(conds)) if conds else ""
    params.append(args.limit)
    rows = conn.execute(f"SELECT * FROM v_gray_zone_audit {where} LIMIT ?", params).fetchall()
    print(f"=== Gray-Zone Audit ({len(rows)} shown) ===")
    for r in rows:
        print(
            f"  {r['artifact_id']}:{r['entry_hex']} {r['body_bytes']:>5}B deg=({r['in_deg']},{r['out_deg']}) "
            f"island={r['island_id'] or '-'} sub={r['effective_subsystem']} {r['display_name']}  {_sanitize_preview(r['sample_strings'])}"
        )
    return 0


_FP_ARITH_RE = re.compile(
    r"\b(?:addss|subss|mulss|divss|sqrtss|addsd|subsd|mulsd|divsd|sqrtsd|"
    r"addps|subps|mulps|divps|comiss|ucomiss|comisd|ucomisd|"
    r"fadd|faddp|fsub|fsubp|fsubr|fsubrp|fmul|fmulp|fdiv|fdivp|fdivr|fdivrp|"
    r"fsqrt|fcom|fcomp|fcompp|fcomi|fcomip|fucom|fucomp|fucompp|fucomi|fucomip|fsin|fcos)\b"
)
_GLOBAL_WRITE_RE = re.compile(
    r"\b(?:mov|movss|movsd|movaps|movups|fst|fstp|fist|fistp|add|sub|inc|dec|or|and|xor)\s+"
    r"(?:byte|word|dword|qword|xmmword)\s+ptr\s+\[(?:0x)?([0-9a-fA-F]{6,16})\]\s*,"
)
_OBJDUMP_ADDR_RE = re.compile(r"^\s*([0-9a-fA-F]+):\s")


def audit_plumbing_candidates(
    conn: sqlite3.Connection,
    *,
    artifact: str | None = None,
    cluster: str | None = None,
    min_bytes: int = 64,
    max_bytes: int = 0,
    min_fp: int = 2,
    objdump_bin: str = "objdump",
) -> tuple[int, list[dict[str, Any]]]:
    """Scan `plumbing_irrelevant` `in_scope_game` functions (including `<3 KB`) for FP arithmetic,
    writable `.data` global mutations, non-`exe_ref` hooks, and 1-hop consequential neighbors."""
    conds = [
        "d.verdict = 'plumbing_irrelevant'",
        "v.triage_bucket = 'in_scope_game'",
        "v.body_bytes >= ?",
    ]
    params: list[Any] = [min_bytes]
    if max_bytes > 0:
        conds.append("v.body_bytes <= ?")
        params.append(max_bytes)
    if artifact:
        conds.append("d.artifact_id = ?")
        params.append(artifact)
    if cluster:
        conds.append("d.cluster_ref LIKE ?")
        params.append(f"%{cluster}%")

    rows = conn.execute(
        f"""
        SELECT d.artifact_id, d.entry_va, v.entry_hex, v.body_bytes,
               v.effective_subsystem, v.display_name, d.cluster_ref,
               COALESCE(f.end_va, d.entry_va + v.body_bytes) AS end_va
        FROM triage_dispositions d
        JOIN v_function_effective_verdict v
          ON v.artifact_id = d.artifact_id AND v.entry_va = d.entry_va
        LEFT JOIN functions f
          ON f.artifact_id = d.artifact_id AND f.address_space = 'ram' AND f.entry_va = d.entry_va
        WHERE {' AND '.join(conds)}
        """,
        params,
    ).fetchall()
    if not rows:
        return 0, []

    # Pre-index cluster sizes and subsystem fanout for catch-all detection.
    cluster_stats: dict[tuple[str, str], tuple[int, int]] = {}
    for art_id, cref, cnt, nsub in conn.execute(
        """
        SELECT d.artifact_id, d.cluster_ref, COUNT(*), COUNT(DISTINCT v.effective_subsystem)
        FROM triage_dispositions d
        JOIN v_function_effective_verdict v
          ON v.artifact_id = d.artifact_id AND v.entry_va = d.entry_va
        WHERE d.verdict = 'plumbing_irrelevant' AND d.cluster_ref <> ''
        GROUP BY d.artifact_id, d.cluster_ref
        """
    ):
        cluster_stats[(art_id, cref)] = (cnt, nsub)

    # Pre-index non-exe_ref binary hooks targeting candidate functions.
    hook_counts: dict[tuple[str, int], int] = {}
    for art_id, fva, cnt in conn.execute(
        """
        SELECT target_artifact_id, target_func_va, COUNT(*)
        FROM binary_hooks
        WHERE target_func_va IS NOT NULL AND hook_kind <> 'exe_ref'
        GROUP BY target_artifact_id, target_func_va
        """
    ):
        hook_counts[(art_id, fva)] = cnt

    # Pre-index consequential (ported_verified / ported_unlogged / missing_consequential) 1-hop neighbors.
    conseq_nbrs: dict[tuple[str, int], int] = {}
    for art_id, fva, cnt in conn.execute(
        """
        WITH c_edges AS (
            SELECT d.artifact_id, d.entry_va AS pva, n.entry_va AS nva
            FROM triage_dispositions d
            JOIN call_edges ce ON ce.artifact_id = d.artifact_id AND ce.caller_va = d.entry_va
              AND ce.callee_space = 'ram' AND ce.edge_kind IN ('direct', 'tail', 'vtable', 'fnptr')
            JOIN v_function_effective_verdict n ON n.artifact_id = ce.artifact_id AND n.entry_va = ce.callee_va
              AND n.effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential')
            WHERE d.verdict = 'plumbing_irrelevant'
            UNION
            SELECT d.artifact_id, d.entry_va AS pva, n.entry_va AS nva
            FROM triage_dispositions d
            JOIN call_edges ce ON ce.artifact_id = d.artifact_id AND ce.callee_space = 'ram' AND ce.callee_va = d.entry_va
              AND ce.edge_kind IN ('direct', 'tail', 'vtable', 'fnptr')
            JOIN v_function_effective_verdict n ON n.artifact_id = ce.artifact_id AND n.entry_va = ce.caller_va
              AND n.effective_verdict IN ('ported_verified', 'ported_unlogged', 'missing_consequential')
            WHERE d.verdict = 'plumbing_irrelevant'
        )
        SELECT artifact_id, pva, COUNT(DISTINCT nva) FROM c_edges GROUP BY artifact_id, pva
        """
    ):
        conseq_nbrs[(art_id, fva)] = cnt

    # Pre-index writable non-exec segments (.data/.bss) per artifact for global-write checks.
    writable_segs: dict[str, list[tuple[int, int]]] = {}
    for art_id, s_start, s_end in conn.execute(
        "SELECT artifact_id, start_va, end_va FROM segments WHERE writable = 1 AND executable = 0"
    ):
        writable_segs.setdefault(art_id, []).append((s_start, s_end))

    art_paths = dict(conn.execute("SELECT id, rel_path FROM artifacts").fetchall())
    by_art: dict[str, list[sqlite3.Row]] = {}
    for r in rows:
        by_art.setdefault(r["artifact_id"], []).append(r)

    fp_counts: dict[tuple[str, int], int] = {}
    gw_counts: dict[tuple[str, int], int] = {}

    for art_id, rlist in by_art.items():
        rel = art_paths.get(art_id, "")
        bin_path = (ROOT / rel) if rel else None
        if not bin_path or not bin_path.is_file():
            continue
        w_ranges = writable_segs.get(art_id, [])
        # Build sorted non-overlapping range index (preferring function_ranges when present).
        fn_vas = {r["entry_va"] for r in rlist}
        range_rows = conn.execute(
            "SELECT entry_va, start_va, end_va FROM function_ranges WHERE artifact_id = ? ORDER BY start_va",
            (art_id,),
        ).fetchall()
        spans: list[tuple[int, int, int]] = [
            (rr[1], rr[2], rr[0]) for rr in range_rows if rr[0] in fn_vas
        ]
        covered_vas = {sp[2] for sp in spans}
        for r in rlist:
            if r["entry_va"] not in covered_vas:
                spans.append((r["entry_va"], r["end_va"], r["entry_va"]))
        spans.sort()
        if not spans:
            continue
        try:
            with subprocess.Popen(
                [objdump_bin, "-d", "-M", "intel", str(bin_path)],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
            ) as proc:
                idx = 0
                n_spans = len(spans)
                assert proc.stdout is not None
                for line in proc.stdout:
                    m = _OBJDUMP_ADDR_RE.match(line)
                    if not m:
                        continue
                    addr = int(m.group(1), 16)
                    while idx < n_spans and addr >= spans[idx][1]:
                        idx += 1
                    if idx >= n_spans:
                        continue
                    s_start, s_end, fva = spans[idx]
                    if s_start <= addr < s_end:
                        key = (art_id, fva)
                        if _FP_ARITH_RE.search(line):
                            fp_counts[key] = fp_counts.get(key, 0) + 1
                        gm = _GLOBAL_WRITE_RE.search(line)
                        if gm and w_ranges:
                            gva = int(gm.group(1), 16)
                            if any(a <= gva < b for a, b in w_ranges):
                                gw_counts[key] = gw_counts.get(key, 0) + 1
        except OSError:
            continue

    flagged: list[dict[str, Any]] = []
    for r in rows:
        key = (r["artifact_id"], r["entry_va"])
        fp = fp_counts.get(key, 0)
        gw = gw_counts.get(key, 0)
        hk = hook_counts.get(key, 0)
        cn = conseq_nbrs.get(key, 0)
        csz, csubs = cluster_stats.get((r["artifact_id"], r["cluster_ref"]), (1, 1))
        mixed_catchall = csz >= 10 and csubs >= 2
        if hk > 0 or fp >= min_fp or (gw > 0 and (cn > 0 or mixed_catchall)):
            flagged.append(
                {
                    "artifact_id": r["artifact_id"],
                    "entry_va": r["entry_va"],
                    "entry_hex": r["entry_hex"],
                    "body_bytes": r["body_bytes"],
                    "effective_subsystem": r["effective_subsystem"],
                    "display_name": r["display_name"],
                    "cluster_ref": r["cluster_ref"],
                    "cluster_size": csz,
                    "cluster_subsystems": csubs,
                    "mixed_catchall": mixed_catchall,
                    "fp_ops": fp,
                    "global_writes": gw,
                    "non_exeref_hooks": hk,
                    "conseq_neighbors": cn,
                }
            )
    flagged.sort(
        key=lambda x: (
            -(1 if x["non_exeref_hooks"] > 0 else 0),
            -(1 if x["mixed_catchall"] and (x["fp_ops"] > 0 or x["global_writes"] > 0) else 0),
            -x["conseq_neighbors"],
            -x["fp_ops"],
            -x["global_writes"],
            -x["body_bytes"],
        )
    )
    return len(rows), flagged


def cmd_audit_plumbing(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    art = resolve_artifact(args.artifact)
    scanned, flagged = audit_plumbing_candidates(
        conn,
        artifact=art,
        cluster=args.cluster,
        min_bytes=args.min_bytes,
        max_bytes=args.max_bytes,
        min_fp=args.min_fp,
    )
    print(
        f"=== Plumbing Anti-Shortcut Audit ({len(flagged)} flagged / {scanned} scanned in_scope_game "
        f"plumbing_irrelevant fns, min_bytes={args.min_bytes}, max_bytes={args.max_bytes or 'unbounded'}, min_fp={args.min_fp}) ==="
    )
    for item in flagged[: args.limit]:
        tags = []
        if item["non_exeref_hooks"]:
            tags.append(f"hooks={item['non_exeref_hooks']}")
        if item["mixed_catchall"]:
            tags.append(f"CATCHALL({item['cluster_size']}fns/{item['cluster_subsystems']}subs)")
        if item["conseq_neighbors"]:
            tags.append(f"conseq_nbr={item['conseq_neighbors']}")
        if item["fp_ops"]:
            tags.append(f"fp={item['fp_ops']}")
        if item["global_writes"]:
            tags.append(f"gwrite={item['global_writes']}")
        print(
            f"  {item['artifact_id']}:{item['entry_hex']} {item['body_bytes']:>5}B "
            f"sub={item['effective_subsystem']:18s} [{' '.join(tags)}] "
            f"{item['display_name']}  cluster={item['cluster_ref']}"
        )
    return 0


def cmd_sql(conn: sqlite3.Connection, args: argparse.Namespace) -> int:
    cur = conn.execute(args.query)
    cols = [d[0] for d in (cur.description or ())]
    if cols:
        print("\t".join(cols))
    count = 0
    for row in cur:
        if count >= args.limit:
            print(f"... (truncated at --limit {args.limit})")
            break
        print("\t".join("" if v is None else str(v) for v in row))
        count += 1
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--db", type=Path, default=default_db_path(), help="Path to recovery index.sqlite (opened read-only; honors RBR_RECOVERY_DB)")
    sub = p.add_subparsers(dest="command", required=True)

    p_show = sub.add_parser("show", help="Show function details, neighbors, strings, imports, hooks, claims, gaps")
    p_show.add_argument("target", help="<artifact>:<va> or <va> (e.g. ngp:0x10059fe0)")
    p_show.add_argument("--artifact", default=None)
    p_show.add_argument("--limit", type=int, default=30)

    p_refs = sub.add_parser("refs", help="Show all incoming references to a VA (callers, vtables, ctors, string xrefs, hooks, claims, gaps)")
    p_refs.add_argument("target", help="<artifact>:<va> or <va>")
    p_refs.add_argument("--artifact", default=None)
    p_refs.add_argument("--limit", type=int, default=40)

    p_out = sub.add_parser("outline", help="Print a bounded call tree with size, coverage, RTTI, and string hints")
    p_out.add_argument("target", help="<artifact>:<va> or <va>")
    p_out.add_argument("--artifact", default=None)
    p_out.add_argument("--depth", type=int, default=3)
    p_out.add_argument("--max-callers", type=int, default=12)
    p_out.add_argument("--max-nodes", type=int, default=80)
    p_out.add_argument("--no-hints", dest="hints", action="store_false", default=True)

    p_cls = sub.add_parser("class", help="Search RTTI classes, vtables, slots, and constructors")
    p_cls.add_argument("pattern", help="Substring match on demangled or raw RTTI name")
    p_cls.add_argument("--artifact", default=None)
    p_cls.add_argument("--methods", action="store_true", help="Also list vtable slots and constructors")
    p_cls.add_argument("--limit", type=int, default=40)

    p_hooks = sub.add_parser("hooks", help="Query cross-binary hooks or unmapped NGP targets")
    p_hooks.add_argument("--artifact", default=None)
    p_hooks.add_argument("--module", default=None)
    p_hooks.add_argument("--target", default=None)
    p_hooks.add_argument("--handler", default=None)
    p_hooks.add_argument("--unmapped", action="store_true")
    p_hooks.add_argument("--limit", type=int, default=50)

    p_str = sub.add_parser("strings", help="Search string literals and functions referencing them")
    p_str.add_argument("pattern", help="Substring match on string value")
    p_str.add_argument("--artifact", default=None)
    p_str.add_argument("--limit", type=int, default=40)

    p_fts = sub.add_parser("fts", help="Full-text search over knowledge_fts")
    p_fts.add_argument("query", help="FTS5 MATCH query")
    p_fts.add_argument("--type", choices=("subsystem", "claim", "gap", "asset_format", "symbol", "disposition"), default=None)
    p_fts.add_argument("--limit", type=int, default=25)

    p_fr = sub.add_parser("frontier", help="Show Schema v2 coverage summary or gap queues")
    p_fr.add_argument(
        "--kind",
        choices=("summary", "consequential", "l34", "decided-1hop", "ngp", "rtti", "rtti-partial", "islands", "gray"),
        default="summary",
    )
    p_fr.add_argument("--artifact", default=None)
    p_fr.add_argument("--subsystem", default=None)
    p_fr.add_argument("--min-bytes", type=int, default=129, help="Minimum body_bytes for --kind decided-1hop (default: 129)")
    p_fr.add_argument("--conseq-only", action="store_true", help="Only show rows with >=1 ported_verified/missing_consequential neighbor (--kind decided-1hop)")
    p_fr.add_argument("--no-handles-only", action="store_true", help="Only show stringless & RTTI-less functions (--kind decided-1hop)")
    p_fr.add_argument("--limit", type=int, default=40)

    p_ap = sub.add_parser(
        "audit-plumbing",
        help="Scan plumbing_irrelevant in_scope_game functions (including <3 KB) for FP ops, global writes, hooks, and catch-all leaks",
    )
    p_ap.add_argument("--artifact", default=None)
    p_ap.add_argument("--cluster", default=None, help="Substring filter on cluster_ref")
    p_ap.add_argument("--min-bytes", type=int, default=64)
    p_ap.add_argument("--max-bytes", type=int, default=0, help="Upper size bound in bytes (0 = unbounded)")
    p_ap.add_argument("--min-fp", type=int, default=2, help="Minimum SSE/x87 FP arithmetic/cmp ops to flag")
    p_ap.add_argument("--limit", type=int, default=60)

    p_sql = sub.add_parser("sql", help="Run a read-only SQL query against the recovery map")
    p_sql.add_argument("query", help="Read-only SELECT / WITH query (ATTACH, PRAGMA, writes, and rerbr_* columns denied)")
    p_sql.add_argument("--limit", type=int, default=200)

    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        conn = open_ro(args.db)
    except (OSError, sqlite3.Error) as err:
        print(f"map_query: {err}", file=sys.stderr)
        return 2
    try:
        dispatch = {
            "show": cmd_show,
            "refs": cmd_refs,
            "outline": cmd_outline,
            "class": cmd_class,
            "hooks": cmd_hooks,
            "strings": cmd_strings,
            "fts": cmd_fts,
            "frontier": cmd_frontier,
            "audit-plumbing": cmd_audit_plumbing,
            "sql": cmd_sql,
        }
        return dispatch[args.command](conn, args)
    except (ValueError, sqlite3.Error) as err:
        msg = str(err)
        if "not authorized" in msg.lower() or "prohibited" in msg.lower():
            print(f"map_query: readonly authorizer denied query ({msg})", file=sys.stderr)
        else:
            print(f"map_query: {msg}", file=sys.stderr)
        return 2
    finally:
        conn.close()


if __name__ == "__main__":
    raise SystemExit(main())
