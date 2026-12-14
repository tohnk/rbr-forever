#!/usr/bin/env python3
"""Build the RSF RBR SQLite recovery map (analysis/recovery/index.sqlite, Schema v2).

Reads:
  - out/rea_bundles/*.json (REA Ghidra + PE evidence bundles)
  - out/ghidra_exports/*.json (Ghidra 12.2 headless full CFG + string/symbol exports)
  - out/rbr_game/ and out/rbr_binaries/ (read-only static probes, PE RTTI/vtable scan & asset census)
  - analysis/knowledge/*.jsonl (git-tracked curated knowledge & ontology)
  - analysis/recovery/schema.sql (Schema v2 DDL)

Writes atomically to analysis/recovery/index.sqlite and runs PRAGMA checks + ANALYZE.
Strictly one-way: NEVER reads out/codeql/ours.sqlite or out/ref/rerbr/.
"""

from __future__ import annotations

import argparse
import bisect
import hashlib
import json
import os
import re
import sqlite3
import struct
import sys
import zipfile
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import graph_triage

ROOT = Path(__file__).resolve().parent.parent.parent
SCHEMA_PATH = ROOT / "analysis" / "recovery" / "schema.sql"
KNOWLEDGE_DIR = ROOT / "analysis" / "knowledge"
BUNDLES_DIR = ROOT / "out" / "rea_bundles"
GHIDRA_EXPORTS_DIR = ROOT / "out" / "ghidra_exports"
GAME_DIR = ROOT / "out" / "rbr_game"
BINS_DIR = ROOT / "out" / "rbr_binaries"
DB_PATH = ROOT / "analysis" / "recovery" / "index.sqlite"
TMP_DB_PATH = ROOT / "analysis" / "recovery" / "index.sqlite.tmp"

BUILDER_VERSION = "0.4.0"

ARTIFACTS_SPEC = [
    ("rbr_sse_non4gb", "executable", "out/rbr_binaries/vanilla/RichardBurnsRally_SSE.exe", "x86", 32, 0x00400000, "Rally7App.pdb", "Base RBR 1.02 SSE executable (identical to Non4GB)"),
    ("rbr_sse_4gb", "executable", "out/rbr_binaries/exe_variants/4gb/RichardBurnsRally_SSE.exe", "x86", 32, 0x00400000, "Rally7App.pdb", "RBR 1.02 SSE with LAA 4GB flag"),
    ("rbr_sse_4gb_sm3", "executable", "out/rbr_binaries/exe_variants/4gb_sm3/RichardBurnsRally_SSE.exe", "x86", 32, 0x00400000, "Rally7App.pdb", "RBR 1.02 SSE with LAA 4GB + 1-byte SM3 patch at 0x0040b225 (Direct3DCreate9 SDK 31->32)"),
    ("hedgehog3d_dll", "dll", "out/rbr_game/HedgeHog3D.dll", "x86", 32, 0x10000000, "HedgeHog3D.pdb", "RBR 1.02 3D rendering engine DLL (single export HH_Create)"),
    ("locomotion_dll", "dll", "out/rbr_game/LocoMotion.dll", "x86", 32, 0x10000000, "LocoMotion.pdb", "RBR 1.02 skeletal animation DLL (LM_Create/LM_Delete)"),
    ("ngp_dll", "dll", "out/rbr_game/Plugins/NGP.dll", "x86", 32, 0x10000000, "NGP.pdb", "NGP 7.5 rev 779 physics, FixUp, FMOD bridge, telemetry plugin"),
    ("rbr_rx_dll", "dll", "out/rbr_game/Plugins/rbr_rx.dll", "x86", 32, 0x10000000, "Releaserbr_rx.pdb", "BTB/RX custom stage loader & D3D9 renderer plugin"),
    ("rsfstub_dll", "dll", "out/rbr_game/Plugins/RSFstub.dll", "x86", 32, 0x10000000, None, "RSF stub plugin (exports GetValidNGPRevision, RBR_CreatePlugin)"),
    ("pacenote_dll", "dll", "out/rbr_game/Plugins/PaceNote.dll", "x86", 32, 0x10000000, None, "Workerbee Pacenote plugin"),
    ("rbrhud_dll", "dll", "out/rbr_game/Plugins/RBRHUD.dll", "x86", 32, 0x10000000, None, "RBRHUD ImGui gauges/overlays/shaders plugin"),
    ("rbrcontrols_dll", "dll", "out/rbr_game/Plugins/RBRControls.dll", "x86", 32, 0x10000000, None, "RBRControls input/shifter plugin"),
    ("rsf_launcher_dll", "dll", "out/rbr_game/rsf_launcher/RSF_Launcher.dll", "dotnet", 32, None, None, "RSF Launcher .NET assembly (config/catalog reference)"),
    ("physics_rbz_ngp", "archive", "out/rbr_game/physics.rbz", None, None, None, None, "NGP 7.5 physics.rbz (ZIP, 116 entries)"),
    ("physics_rbz_vanilla", "archive", "out/rbr_binaries/vanilla/physics.rbz", None, None, None, None, "Vanilla 1.02 physics.rbz (ZIP, 115 entries)"),
    ("ngpfmod_daemon_x64", "executable", "out/rbr_game/Plugins/NGP/bin/x64/NgpFmodDaemon.exe", "x86_64", 64, 0x140000000, "NgpFmodDaemon.pdb", "NGP 7.5 rev 779 64-bit FMOD Studio audio bridge daemon"),
    ("fmod_dll_x64", "dll", "out/rbr_game/Plugins/NGP/bin/x64/fmod.dll", "x86_64", 64, 0x180000000, None, "FMOD Core 2.03.06 DLL (contains 161 CRC32-indexed Vorbis setup codebook packets)"),
    ("openrbrtriples_dll", "dll", "out/rbr_game/Plugins/openRBRTriples.dll", "x86", 32, 0x10000000, "openRBRTriples.pdb", "openRBRTriples v0.3.2 true triple-screen multi-viewport plugin"),
    ("gaugerplugin_dll", "dll", "out/rbr_game/Plugins/GaugerPlugin.dll", "x86", 32, 0x10000000, None, "GaugerPlugin v0.6 Beta 2-column D3DX9 telemetry bar-graph & shift-LED HUD plugin"),
    ("openrbrvr_dll", "dll", "out/rbr_game/Plugins/openRBRVR.dll", "x86", 32, 0x10000000, "openRBRVR.pdb", "openRBRVR v2.2.4 OpenVR/OpenXR stereo & horizon-lock VR plugin"),
    ("multiviewpatcher_dll", "dll", "out/rbr_game/Plugins/openRBRVR/multiviewpatcher.dll", "x86", 32, 0x10000000, None, "Bundled SPIRV-Tools VK_KHR_multiview shader patcher for openRBRVR"),
    ("obsmirror_layer_dll", "dll", "out/rbr_game/Plugins/openRBRVR/obsmirror/XR_APILAYER_NOVENDOR_OBSMirror_32.dll", "x86", 32, 0x10000000, "XR_APILAYER_NOVENDOR_OBSMirror_32.pdb", "32-bit OpenXR API layer mirroring swapchain output to OBS"),
    ("quad_views_foveated_dll", "dll", "out/rbr_game/Plugins/openRBRVR/quad-views-foveated/XR_APILAYER_MBUCCHIA_quad_views_foveated-32.dll", "x86", 32, 0x10000000, "XR_APILAYER_MBUCCHIA_quad_views_foveated-32.pdb", "32-bit OpenXR API layer emulating XR_VARJO_quad_views + foveated rendering"),
    ("directorscut_dll", "dll", "out/rbr_game/Plugins/DirectorsCut.dll", "x86", 32, 0x10000000, None, "DirectorsCut v1.0.0 cinematic replay camera, recorder, freecam & memorial plugin"),
]

NGP_PATCH_CALLERS: dict[int, str] = {
    0x1003f640: "ngp_patch_0x1003f640_car_physics",
    0x1008c7a0: "ngp_patch_0x1008c7a0_physics_bus",
    0x1008d6d0: "ngp_patch_0x1008d6d0",
    0x10090f10: "ngp_patch_0x10090f10_stage_or_audio",
    0x100d06c0: "ngp_patch_0x100d06c0",
    0x100d07c0: "ngp_patch_0x100d07c0_jmp_hook",
    0x100e6f90: "ngp_patch_0x100e6f90",
    0x100e73a0: "ngp_patch_0x100e73a0",
    0x100e7d00: "ngp_patch_0x100e7d00",
    0x100f1e90: "Aspect Ratio",
    0x100f2790: "Game Stuff",
    0x100f45a0: "Load Data",
    0x100f49d0: "Next Generation Physics",
    0x100fea20: "Sound",
    0x1010d340: "Track Loading",
    0x1010e5f0: "Center Menu",
    0x1010eac0: "ngp_patch_0x1010eac0",
}

FORMAT_META: dict[str, tuple[str, str, str]] = {
    ".rbz": ("archives", "assets_vfs", "Supported in rerbr (standard ZIP)"),
    ".ini": ("config", "assets_vfs", "Supported in rerbr (verify NGP 7.5 *_NGP keys)"),
    ".dds": ("textures", "rendering", "Supported in rerbr"),
    ".lbs": ("stage_geometry", "rendering", "Supported in rerbr"),
    ".col": ("stage_collision", "collision_stage", "Supported in rerbr"),
    ".trk": ("stage_driveline_mesh", "collision_stage", "Supported in rerbr"),
    ".mat": ("surface_materials", "collision_stage", "Supported in rerbr"),
    ".dls": ("stage_driveline", "collision_stage", "Supported in rerbr"),
    ".fnc": ("stage_fences", "rendering", "Supported in rerbr"),
    ".sgc": ("car_geometry", "rendering", "Supported in rerbr"),
    ".sga": ("animation", "animation_locomotion", "Check rerbr"),
    ".sgs": ("scene_objects", "rendering", "Check rerbr"),
    ".bank": ("audio_fmod", "audio_fmod", "FMOD Studio banks (114 in AudioFMOD/)"),
    ".ogg": ("audio_pacenote", "input_ffb_plugins", "Co-driver pacenotes"),
    ".wav": ("audio_sfx", "audio_fmod", "Legacy/plugin SFX"),
    ".vso": ("shaders_d3d", "rendering", "D3D9 compiled vertex shaders -> wgpu WGSL"),
    ".pso": ("shaders_d3d", "rendering", "D3D9 compiled pixel shaders -> wgpu WGSL"),
    ".fx": ("shaders_btb", "btb_rx_stages", "BTB/RX D3DX9 effect shaders"),
    ".hlsl": ("shaders_source", "rendering", "Original RBR HLSL shader source inside .rbz"),
    ".lua": ("scripts_ui", "race_loop_ui", "Menu/UI Lua scripts inside Scripts.rbz"),
    ".lsp": ("physics_tables", "physics_ngp", "Car/tire/common physics parameter tables"),
    ".dat": ("binary_data", "assets_vfs", "trackinfo.dat, season.dat, audio.dat, physics.dat"),
    ".rpl": ("replays", "race_loop_ui", "Replay recordings"),
    ".gho": ("ghosts", "race_loop_ui", "Ghost car recordings"),
}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(1024 * 1024):
            h.update(chunk)
    return h.hexdigest()


def parse_addr(addr: str) -> tuple[str, int]:
    if addr.startswith("EXTERNAL:"):
        return "external", int(addr.split(":", 1)[1], 16)
    if ":" in addr:
        space, hexpart = addr.split(":", 1)
        return space, int(hexpart, 16)
    return "ram", int(addr, 16)


def load_jsonl(path: Path) -> list[dict]:
    rows = []
    if not path.is_file():
        return rows
    for lineno, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        try:
            rows.append(json.loads(s))
        except json.JSONDecodeError as e:
            raise ValueError(f"Invalid JSON in {path}:{lineno}: {e}") from e
    return rows


def file_offset_to_va(pe_bytes: bytes, file_offset: int) -> int | None:
    pe_off = struct.unpack_from("<I", pe_bytes, 0x3C)[0]
    num_sec = struct.unpack_from("<H", pe_bytes, pe_off + 6)[0]
    opt_sz = struct.unpack_from("<H", pe_bytes, pe_off + 20)[0]
    img_base = struct.unpack_from("<I", pe_bytes, pe_off + 24 + 28)[0]
    sec_off = pe_off + 24 + opt_sz
    for s in range(num_sec):
        o = sec_off + s * 40
        _vsz, vaddr, rsz, rptr = struct.unpack_from("<IIII", pe_bytes, o + 8)
        if rptr <= file_offset < rptr + rsz:
            return img_base + vaddr + (file_offset - rptr)
    if file_offset < 0x1000:
        return img_base + file_offset
    return None


def get_text_section(pe_bytes: bytes) -> tuple[int, int, int, int]:
    pe_off = struct.unpack_from("<I", pe_bytes, 0x3C)[0]
    num_sec = struct.unpack_from("<H", pe_bytes, pe_off + 6)[0]
    opt_sz = struct.unpack_from("<H", pe_bytes, pe_off + 20)[0]
    img_base = struct.unpack_from("<I", pe_bytes, pe_off + 24 + 28)[0]
    sec_off = pe_off + 24 + opt_sz
    for s in range(num_sec):
        o = sec_off + s * 40
        name = pe_bytes[o : o + 8].rstrip(b"\x00").decode("ascii", "ignore")
        vsz, vaddr, rsz, rptr = struct.unpack_from("<IIII", pe_bytes, o + 8)
        if name == ".text":
            return img_base, img_base + vaddr, rptr, min(vsz, rsz)
    raise RuntimeError("No .text section found")


def pe_section_and_byte(pe_bytes: bytes, va: int) -> tuple[str, int | None]:
    pe_off = struct.unpack_from("<I", pe_bytes, 0x3C)[0]
    num_sec = struct.unpack_from("<H", pe_bytes, pe_off + 6)[0]
    opt_sz = struct.unpack_from("<H", pe_bytes, pe_off + 20)[0]
    img_base = struct.unpack_from("<I", pe_bytes, pe_off + 24 + 28)[0]
    sec_off = pe_off + 24 + opt_sz
    rva = va - img_base
    for s in range(num_sec):
        o = sec_off + s * 40
        name = pe_bytes[o : o + 8].rstrip(b"\x00").decode("ascii", "ignore")
        vsz, vaddr, rsz, rptr = struct.unpack_from("<IIII", pe_bytes, o + 8)
        if vaddr <= rva < vaddr + max(vsz, rsz):
            bval = pe_bytes[rptr + (rva - vaddr)] if (rva - vaddr) < rsz else None
            return name, bval
    return "?", None


def containing_func(sorted_starts: list[int], text_end: int, va: int) -> int | None:
    if not sorted_starts or va < sorted_starts[0] or va >= text_end:
        return None
    idx = bisect.bisect_right(sorted_starts, va) - 1
    return sorted_starts[idx] if idx >= 0 else None


def containing_func_ranges(sorted_ranges: list[tuple[int, int, int]], va: int) -> int | None:
    """Resolve `va` to its containing function entry VA using exact non-overlapping `(start, end, entry)` intervals."""
    if not sorted_ranges:
        return None
    idx = bisect.bisect_right(sorted_ranges, (va, 1 << 63, 1 << 63)) - 1
    if idx >= 0:
        start_va, end_va, entry_va = sorted_ranges[idx]
        if start_va <= va < end_va:
            return entry_va
    return None


def load_artifact_fn_ranges(
    art_id: str,
    pe_bytes: bytes,
    ghidra_exports_dir: Path,
    fallback_starts: list[int],
    text_end: int,
) -> list[tuple[int, int, int]]:
    """Load exact non-overlapping RAM function ranges from Ghidra export (with PE slack), falling back to REA starts."""
    exp_path = ghidra_exports_dir / f"{art_id}.json"
    if exp_path.is_file():
        exp = json.loads(exp_path.read_text(encoding="utf-8"))
        _, pe_secs = graph_triage.parse_pe_sections(pe_bytes)
        tseg = next((s for s in exp.get("segments") or [] if s.get("name") == ".text"), None)
        exp_text_end = int(tseg["end"]) if tseg and tseg.get("end") else text_end
        return graph_triage.build_ram_fn_ranges(
            exp.get("functions") or [],
            exp_text_end,
            pe_bytes,
            pe_secs,
            allow_split_slack=True,
        )
    out: list[tuple[int, int, int]] = []
    for i, s in enumerate(fallback_starts):
        nxt = fallback_starts[i + 1] if i + 1 < len(fallback_starts) else text_end
        if nxt > s:
            out.append((s, nxt, s))
    return out


def scan_ngp_x86_hooks(
    ngp_bytes: bytes,
    ngp_ranges: list[tuple[int, int, int]],
    rbr_ranges: list[tuple[int, int, int]],
    hh_ranges: list[tuple[int, int, int]],
    probe_ev_ngp: str,
) -> list[tuple[object, ...]]:
    """Scan NGP.dll `.text` for `E8` calls to RbrExeAddress (0x10110B40) and HedgeHog3dAddress (0x100E8B10)."""
    _ngp_base, ngp_text_va, ngp_text_raw, ngp_text_sz = get_text_section(ngp_bytes)
    hook_rows: list[tuple[object, ...]] = []
    for i in range(max(0, ngp_text_sz - 4)):
        if ngp_bytes[ngp_text_raw + i] != 0xE8:
            continue
        call_va = ngp_text_va + i
        rel = struct.unpack_from("<i", ngp_bytes, ngp_text_raw + i + 1)[0]
        dst = (call_va + 5 + rel) & 0xFFFFFFFF
        if dst not in (0x10110B40, 0x100E8B10):
            continue
        src_fn = containing_func_ranges(ngp_ranges, call_va)
        mod_label = NGP_PATCH_CALLERS.get(src_fn, "") if src_fn is not None else ""
        is_patch_installer = src_fn in NGP_PATCH_CALLERS

        if dst == 0x10110B40:
            target_art = "rbr_sse_non4gb"
            lo, hi = 0x00400000, 0x01800000
        else:
            target_art = "hedgehog3d_dll"
            lo, hi = 0x60000000, 0x60200000

        imm = None
        for back in range(5, min(57, i + 1)):
            pos = ngp_text_raw + i - back
            pva = call_va - back
            if src_fn is not None and pva < src_fn:
                break
            if ngp_bytes[pos : pos + 2] == b"\xCC\xCC":
                break
            if ngp_bytes[pos] == 0xE8:
                prel = struct.unpack_from("<i", ngp_bytes, pos + 1)[0]
                pdst = (pva + 5 + prel) & 0xFFFFFFFF
                if pdst in (0x10110B40, 0x100E8B10):
                    break
            if ngp_bytes[pos] == 0x68:
                cand = struct.unpack_from("<I", ngp_bytes, pos + 1)[0]
                if lo <= cand < hi:
                    imm = cand
                    break

        if imm is None:
            hook_kind = "unresolved_dynamic"
            target_va = None
            target_fn = None
            summary = f"Dynamic/non-immediate arg to {'RbrExeAddress' if dst == 0x10110B40 else 'HedgeHog3dAddress'}"
        else:
            hook_kind = "patch_site" if is_patch_installer else "exe_ref"
            if target_art == "hedgehog3d_dll":
                # Normalize 0x60000000 nominal base -> Ghidra HedgeHog3D.dll base 0x10000000
                target_va = 0x10000000 + (imm - 0x60000000)
                target_fn = containing_func_ranges(hh_ranges, target_va)
                summary = f"HedgeHog3D RVA +0x{imm - 0x60000000:x} (raw arg 0x{imm:08x})"
            else:
                target_va = imm
                target_fn = containing_func_ranges(rbr_ranges, target_va)
                summary = f"RBR 1.02 VA 0x{imm:08x}"

        hook_rows.append(
            (
                f"ngp_{target_art}_{call_va:08x}",
                "ngp_dll",
                src_fn,
                call_va,
                mod_label,
                target_art,
                target_va,
                target_fn,
                hook_kind,
                "observed",
                summary,
                probe_ev_ngp,
            )
        )
    return hook_rows


_STACK_VAR_RE = re.compile(r"^(?:local|uStack|auStack|iStack|acStack|sStack)_([0-9a-fA-F]+)$")


def _stack_var_offset(name: str) -> int | None:
    m = _STACK_VAR_RE.match(name)
    return int(m.group(1), 16) if m else None


def decode_ngp_pseudocode_hooks(
    pc: str,
    non4_b: bytes,
    hh_bytes: bytes,
) -> list[dict[str, object]]:
    """Decode `FUN_100e8d20` (`MemoryPatch`) hook targets, handlers, patch lengths, and kinds from NGP pseudocode."""
    decoded: list[dict[str, object]] = []
    var_val: dict[str, tuple[str, object]] = {}
    arr_tgts: dict[str, list[tuple[str, int]]] = {}
    buf_opcode: dict[str, int] = {}
    stack_opcode: dict[int, int] = {}
    stack_rel32: dict[int, int] = {}
    recent_op_writes: dict[tuple[str, int], int] = {}
    target_gen: dict[str, int] = {}
    patch_gen = 0
    last_tgt: tuple[str, int] | None = None
    in_null_alloc_branch = False
    skip_next_null_stmt = False

    def _lookup_handler(expr: str) -> int | None:
        tok = expr.strip()
        if tok.startswith("*"):
            inner = var_val.get(tok[1:].strip())
            if inner and inner[0] == "handler_ptr":
                return int(inner[1])  # type: ignore[arg-type]
            return None
        info = var_val.get(tok)
        if info and info[0] == "handler":
            return int(info[1])  # type: ignore[arg-type]
        return None

    def _bind_var(lhs_base: str, lhs_idx: str | None, value: tuple[str, object]) -> None:
        if lhs_idx is not None:
            var_val[f"{lhs_base}[{lhs_idx}]"] = value
            if lhs_idx == "0":
                var_val[lhs_base] = value
        else:
            var_val[lhs_base] = value
            if value[0] == "rel32":
                soff = _stack_var_offset(lhs_base)
                if soff is not None:
                    stack_rel32[soff] = int(value[1])  # type: ignore[arg-type]

    def _resolve_buf_info(bexpr: str, plen: int) -> tuple[tuple[str, object] | None, int | None]:
        expr = bexpr.strip()
        # Case A: `(int)&var + byte_off`
        m_byte = re.match(r"^(?:\([^)]+\)\s*)&(\w+)\s*\+\s*(0x[0-9a-fA-F]+|\d+)$", expr)
        if m_byte:
            base, off = m_byte.group(1), int(m_byte.group(2), 0)
            if off % 4 == 0 and f"{base}[{off // 4}]" in var_val:
                return var_val[f"{base}[{off // 4}]"], buf_opcode.get(f"{base}[{off // 4}]")
            if f"{base}[{off}]" in var_val:
                return var_val[f"{base}[{off}]"], buf_opcode.get(f"{base}[{off}]")
            return var_val.get(base), buf_opcode.get(base)
        # Case B: `&?var + elem_off`
        m_ptr = re.match(r"^&?(\w+)\s*\+\s*(0x[0-9a-fA-F]+|\d+)$", expr)
        if m_ptr:
            base, off = m_ptr.group(1), int(m_ptr.group(2), 0)
            if f"{base}[{off}]" in var_val:
                return var_val[f"{base}[{off}]"], buf_opcode.get(f"{base}[{off}]")
            if off % 4 == 0 and f"{base}[{off // 4}]" in var_val:
                return var_val[f"{base}[{off // 4}]"], buf_opcode.get(f"{base}[{off // 4}]")
            return var_val.get(base), buf_opcode.get(base)
        # Case C: `&?var[idx]` or `&?var`
        m_simple = re.match(r"^&?(\w+)(?:\[(\d+)\])?$", expr)
        if not m_simple:
            return None, None
        base, idx = m_simple.group(1), m_simple.group(2)
        if idx is not None:
            k = f"{base}[{idx}]"
            return var_val.get(k) or (var_val.get(base) if idx == "0" else None), buf_opcode.get(k)
        binfo = var_val.get(base)
        op = buf_opcode.get(base)
        soff = _stack_var_offset(base)
        if soff is not None and plen > 1:
            if binfo is None:
                for off_cand in range(soff, soff - plen, -1):
                    if off_cand in stack_rel32:
                        binfo = ("rel32", stack_rel32[off_cand])
                        break
            if op is None:
                for off_cand in range(soff, soff - plen, -1):
                    if off_cand in stack_opcode:
                        op = stack_opcode[off_cand]
                        break
        return binfo, op

    def _clear_buf_state(bexpr: str, plen: int) -> None:
        expr = bexpr.strip()
        m_simple = re.match(r"^&?(\w+)(?:\[(\d+)\])?$", expr)
        if not m_simple:
            return
        base, idx = m_simple.group(1), m_simple.group(2)
        if base.startswith("DAT_"):
            return
        if idx is not None:
            k = f"{base}[{idx}]"
            if var_val.get(k, ("", None))[0] == "rel32":
                var_val.pop(k, None)
            buf_opcode.pop(k, None)
            return
        if var_val.get(base, ("", None))[0] == "rel32":
            var_val.pop(base, None)
        buf_opcode.pop(base, None)
        soff = _stack_var_offset(base)
        if soff is not None:
            for off_cand in range(soff, soff - max(plen, 1), -1):
                stack_rel32.pop(off_cand, None)
                stack_opcode.pop(off_cand, None)

    for ln in pc.splitlines():
        s = ln.strip()
        if not s:
            continue
        if skip_next_null_stmt:
            skip_next_null_stmt = False
            continue
        m_null = re.match(r"^if\s*\(\s*\w+\s*==\s*(?:\([^)]+\)\s*)?(?:0x)?0\s*\)\s*(\{)?$", s)
        if m_null:
            if m_null.group(1):
                in_null_alloc_branch = True
            else:
                skip_next_null_stmt = True
            continue
        if in_null_alloc_branch:
            if s.startswith("}"):
                in_null_alloc_branch = False
            continue

        # 1. Wrapper constructor (2+ args): `var = (cast)FUN_10xxxxxx(..., &?FUN_10xxxxxx, ...)`
        m = re.search(
            r"(\w+)\s*=\s*(?:\([^)]+\)\s*)?FUN_10[0-9a-f]{6}\([^()\n]*,\s*&?(FUN_10[0-9a-f]{6})(?:\s*,[^()\n]*)?\)",
            s,
        )
        if m:
            var_val[m.group(1)] = ("handler_ptr", int(m.group(2).split("_")[1], 16))
            continue

        # 2. Deref propagation: `var = (cast)*src;`
        m = re.search(r"(\w+)\s*=\s*(?:\([^)]+\)\s*)?\*(\w+)\s*;", s)
        if m and m.group(2) in var_val:
            tag, val = var_val[m.group(2)]
            if tag == "handler_ptr":
                var_val[m.group(1)] = ("handler", val)
            elif tag == "arr_iter":
                var_val[m.group(1)] = ("target_list", val)
            continue

        # 3. Direct function/data pointer assignment: `var[idx]? = (cast)&?(DAT_|FUN_);`
        m = re.search(r"(\w+)(?:\[(\d+)\])?\s*=\s*(?:\([^)]+\)\s*)?&?(DAT_10[0-9a-f]{6}|FUN_10[0-9a-f]{6})\s*;", s)
        if m:
            sym = m.group(3)
            val_pair: tuple[str, object] = (
                ("handler", int(sym.split("_")[1], 16))
                if sym.startswith("FUN_")
                else ("data_ptr", int(sym.split("_")[1], 16))
            )
            _bind_var(m.group(1), m.group(2), val_pair)
            continue

        # 4. Address resolver call: `var = (cast)FUN_(10110b40|100e8b10)(imm)`
        m = re.search(r"(\w+)\s*=\s*(?:\([^)]+\)\s*)?FUN_(10110b40|100e8b10)\((0x[0-9a-fA-F]+|\d+)\)", s)
        if m:
            raw_va = int(m.group(3), 0)
            last_tgt = (
                ("rbr_sse_non4gb", raw_va)
                if m.group(2) == "10110b40"
                else ("hedgehog3d_dll", 0x10000000 + (raw_va - 0x60000000))
            )
            var_val[m.group(1)] = ("addr_obj", last_tgt)
            continue

        # 5. Array target assignment (with optional outer cast): `arr[idx] = (cast)(**(code **)(*obj + 4))();`
        m = re.search(r"(\w+)\[(\d+)\]\s*=\s*(?:\([^)]+\)\s*)?\(\*\*\(code \*\*\)\(\*(\w+) \+ 4\)\)\(\);", s)
        if m and m.group(3) in var_val and var_val[m.group(3)][0] == "addr_obj":
            if m.group(2) == "0":
                arr_tgts[m.group(1)] = [var_val[m.group(3)][1]]  # type: ignore[list-item]
            else:
                arr_tgts.setdefault(m.group(1), []).append(var_val[m.group(3)][1])  # type: ignore[arg-type]
            continue

        # 6. Scalar target assignment (with optional outer cast): `var = (cast)(**(code **)(*obj + 4))();`
        m = re.search(r"(\w+)\s*=\s*(?:\([^)]+\)\s*)?\(\*\*\(code \*\*\)\(\*(\w+) \+ 4\)\)\(\);", s)
        if m and m.group(2) in var_val and var_val[m.group(2)][0] == "addr_obj":
            var_val[m.group(1)] = ("target", var_val[m.group(2)][1])
            target_gen[m.group(1)] = patch_gen
            continue

        # 7. Address-of consecutive stack locals array iterator: `iter = &local_30;`
        m = re.match(r"^(\w+)\s*=\s*(?:\([^)]+\)\s*)?&(\w+)\s*;$", s)
        if m:
            lhs, base = m.group(1), m.group(2)
            base_off = _stack_var_offset(base)
            if base_off is not None and base in var_val and var_val[base][0] == "target" and target_gen.get(base) == patch_gen:
                seq_tgts: list[tuple[str, int]] = []
                consumed_names: list[str] = []
                off_cur = base_off
                while off_cur >= 0:
                    cand_name = f"local_{off_cur:x}"
                    info = var_val.get(cand_name)
                    if info and info[0] == "target" and target_gen.get(cand_name) == patch_gen:
                        seq_tgts.append(info[1])  # type: ignore[arg-type]
                        consumed_names.append(cand_name)
                        off_cur -= 4
                    else:
                        break
                if seq_tgts:
                    for cn in consumed_names:
                        var_val.pop(cn, None)
                        target_gen.pop(cn, None)
                    var_val[lhs] = ("arr_iter", seq_tgts)
                    continue

        # 8. Simple variable copy propagation (both `arr_tgts` and `var_val`, with optional cast)
        m = re.match(r"^(\w+)\s*=\s*(?:\([^)]+\)\s*)?(\w+)\s*;$", s)
        if m:
            lhs, rhs = m.group(1), m.group(2)
            if rhs in arr_tgts:
                var_val[lhs] = ("arr_iter", arr_tgts[rhs])
                continue
            if rhs in var_val:
                var_val[lhs] = var_val[rhs]
                continue

        # 9. Inline opcode constant into stack buffer (`local_2c = 0xe8;`, `uStack_26 = 0xe9;`)
        m = re.match(r"^(\w+)\s*=\s*(?:\([^)]+\)\s*)?(0x[eE][89])\s*;$", s)
        if m:
            op_v = int(m.group(2), 16)
            buf_opcode[m.group(1)] = op_v
            soff = _stack_var_offset(m.group(1))
            if soff is not None:
                stack_opcode[soff] = op_v
                stack_rel32.pop(soff, None)
            var_val.pop(m.group(1), None)
            continue

        # 10. Sub-field / shifted byte packing of a `rel32` into a stack buffer:
        # `local_2c._1_3_ = (undefined3)iVar4;` or `uStack_25 = (undefined1)local_84;`
        m = re.match(
            r"^(\w+)(?:\._\d+_\d+_)?\s*=\s*(?:\([^)]+\)\s*)*(?:\(?\s*(?:\([^)]+\)\s*)?(\w+)\s*(?:>>\s*(?:0x[0-9a-fA-F]+|\d+))?\s*\)?)\s*;$",
            s,
        )
        if m and m.group(2) in var_val and var_val[m.group(2)][0] == "rel32":
            h_va = int(var_val[m.group(2)][1])  # type: ignore[arg-type]
            lhs_b = m.group(1)
            var_val[lhs_b] = ("rel32", h_va)
            soff = _stack_var_offset(lhs_b)
            if soff is not None:
                stack_rel32[soff] = h_va
            continue

        # 11. Relative displacement computation:
        #   - `(cast)((h - t) + -[457])` / `(h - t) - [457]`
        #   - `(*piVar1 - DAT_...) + -5`
        #   - `(int)h + (-[457] - t)`
        m = re.match(
            r"^(\w+)(?:\[(\d+)\])?\s*=\s*(?:\([^)]+\)\s*)*\(*\s*(?:\([^)]+\)\s*)?(\*?\w+)\s*-\s*(?:\([^)]+\)\s*)?(\w+)\s*\)\s*(?:\+\s*-|-\s*)(?:0x)?([457])\s*\)*\s*;$",
            s,
        )
        if m:
            h_va = _lookup_handler(m.group(3))
            if h_va is not None:
                _bind_var(m.group(1), m.group(2), ("rel32", h_va))
                continue
        m = re.match(
            r"^(\w+)(?:\[(\d+)\])?\s*=\s*(?:\([^)]+\)\s*)*\(*\s*(?:\([^)]+\)\s*)?(\*?\w+)\s*\+\s*\(\s*-(?:0x)?([457])\s*-\s*(?:\([^)]+\)\s*)?(\w+)\s*\)\s*\)*\s*;$",
            s,
        )
        if m:
            h_va = _lookup_handler(m.group(3))
            if h_va is not None:
                _bind_var(m.group(1), m.group(2), ("rel32", h_va))
                continue

        # 12. MemoryPatch call: `FUN_100e8d20(target_expr, buf_expr, patch_len)`
        m = re.search(r"FUN_100e8d20\(([^,]+),\s*([^,]+),\s*(0x[0-9a-fA-F]+|\d+)\)", s)
        if m:
            texpr, bexpr, plen = m.group(1).strip(), m.group(2).strip(), int(m.group(3), 0)
            m_lhs = re.match(r"^(\w+)\s*=", s)
            lhs_var = m_lhs.group(1) if m_lhs else None
            tgt_offset = 0
            m_toff = re.match(r"^(\w+)\s*\+\s*(0x[0-9a-fA-F]+|\d+)$", texpr)
            if m_toff:
                tvar = m_toff.group(1)
                tgt_offset = int(m_toff.group(2), 0)
            else:
                tvar = texpr
            tinfo = var_val.get(tvar)
            binfo, inline_op = _resolve_buf_info(bexpr, plen)
            tgts: list[tuple[str, int]] = []
            if tinfo and tinfo[0] == "target":
                art_t, va_t = tinfo[1]  # type: ignore[misc]
                tgts = [(art_t, va_t + tgt_offset)]
            elif tinfo and tinfo[0] == "target_list":
                tgts = [(a, v + tgt_offset) for a, v in tinfo[1]]  # type: ignore[misc]
            elif last_tgt is not None:
                tgts = [(last_tgt[0], last_tgt[1] + tgt_offset)]
            if lhs_var is not None:
                var_val.pop(lhs_var, None)
            if not tvar.startswith("DAT_"):
                var_val.pop(tvar, None)
            _clear_buf_state(bexpr, plen)
            last_tgt = None
            patch_gen += 1
            for tgt_art, tgt_va in tgts:
                if plen == 1 and inline_op in (0xE8, 0xE9):
                    recent_op_writes[(tgt_art, tgt_va)] = inline_op
                pe_b = non4_b if tgt_art == "rbr_sse_non4gb" else hh_bytes
                sec, _cur_b = pe_section_and_byte(pe_b, tgt_va)
                _, prev_b = pe_section_and_byte(pe_b, tgt_va - 1)
                eff_op = inline_op if inline_op in (0xE8, 0xE9) else recent_op_writes.get((tgt_art, tgt_va - 1), prev_b)
                handler_va: int | None = None
                data_ref_va: int | None = None
                if binfo and binfo[0] == "rel32":
                    handler_va = int(binfo[1])  # type: ignore[arg-type]
                    kind = "call_patch" if eff_op == 0xE8 else ("inline_jmp" if eff_op == 0xE9 else "code_patch")
                elif binfo and binfo[0] == "handler":
                    handler_va = int(binfo[1])  # type: ignore[arg-type]
                    kind = "vtable_swap" if sec != ".text" else "call_patch"
                elif binfo and binfo[0] == "data_ptr":
                    data_ref_va = int(binfo[1])  # type: ignore[arg-type]
                    kind = "data_patch"
                else:
                    kind = "data_patch" if sec != ".text" else "code_patch"
                detail = f"{kind} len={plen} in {sec}"
                if handler_va is not None:
                    detail += f" -> NGP!0x{handler_va:08x}"
                if data_ref_va is not None:
                    detail += f" -> &NGP!DAT_{data_ref_va:08x}"
                decoded.append(
                    {
                        "target_artifact_id": tgt_art,
                        "target_va": tgt_va,
                        "handler_va": handler_va,
                        "patch_len": plen,
                        "hook_kind": kind,
                        "summary": detail,
                    }
                )
            continue

        # 13. Non-opcode scalar constant overwrite of a reused stack local clears stale rel32/opcode state.
        m = re.match(r"^(\w+)\s*=\s*(?:\([^)]+\)\s*)?(?:0x[0-9a-fA-F]+|\d+)\s*;$", s)
        if m:
            lhs = m.group(1)
            var_val.pop(lhs, None)
            buf_opcode.pop(lhs, None)
            soff = _stack_var_offset(lhs)
            if soff is not None:
                stack_rel32.pop(soff, None)
                stack_opcode.pop(soff, None)

        # Any other assignment to a tracked variable invalidates its cached binding
        m_clobber = re.match(r"^(\w+)(?:\[(\d+)\])?\s*=\s*", s)
        if m_clobber:
            cvar, cidx = m_clobber.group(1), m_clobber.group(2)
            if cidx is not None:
                var_val.pop(f"{cvar}[{cidx}]", None)
                buf_opcode.pop(f"{cvar}[{cidx}]", None)
                if cidx == "0":
                    var_val.pop(cvar, None)
            else:
                var_val.pop(cvar, None)
                buf_opcode.pop(cvar, None)
                soff = _stack_var_offset(cvar)
                if soff is not None:
                    stack_opcode.pop(soff, None)
                    stack_rel32.pop(soff, None)
    return decoded


RERBR_COLUMNS_BY_TABLE: dict[str, str] = {
    "subsystems": "rerbr_reference",
    "asset_formats": "rerbr_status",
    "claims": "rerbr_comparison",
    "gaps": "rerbr_notes",
}


def sanitize_rerbr_field(value: str, *, unlock_rerbr: bool = False) -> str:
    """Redact rerbr_* fields when the holdout oracle quarantine is active (default)."""
    return value if unlock_rerbr else ""


def populate_knowledge_fts(cur: sqlite3.Cursor, *, unlock_rerbr: bool = False) -> int:
    """Populate knowledge_fts; excludes rerbr_* columns while quarantine is active."""
    fts_rows: list[tuple[str, str, str, str]] = []
    if unlock_rerbr:
        sub_sql = "SELECT id, title, description || ' ' || rerbr_reference FROM subsystems"
        claim_sql = (
            "SELECT id, subsystem_id || ' ' || status, "
            "statement || ' ' || prediction || ' ' || rerbr_comparison FROM claims"
        )
        gap_sql = "SELECT id, title, description || ' ' || next_check || ' ' || rerbr_notes FROM gaps"
        fmt_sql = "SELECT id, family || ' ' || extension, rerbr_status || ' ' || notes FROM asset_formats"
    else:
        sub_sql = "SELECT id, title, description FROM subsystems"
        claim_sql = "SELECT id, subsystem_id || ' ' || status, statement || ' ' || prediction FROM claims"
        gap_sql = "SELECT id, title, description || ' ' || next_check FROM gaps"
        fmt_sql = "SELECT id, family || ' ' || extension, notes FROM asset_formats"
    for r in cur.execute(sub_sql).fetchall():
        fts_rows.append(("subsystem", r[0], r[1], r[2]))
    for r in cur.execute(claim_sql).fetchall():
        fts_rows.append(("claim", r[0], r[1], r[2]))
    for r in cur.execute(gap_sql).fetchall():
        fts_rows.append(("gap", r[0], r[1], r[2]))
    for r in cur.execute(fmt_sql).fetchall():
        fts_rows.append(("asset_format", r[0], r[1], r[2]))
    for r in cur.execute(
        """SELECT artifact_id || ':' || entry_hex, name, COALESCE(subsystem_id, '') || ' ' || notes
           FROM functions
           WHERE address_space = 'ram' AND name NOT LIKE 'FUN_%' AND notes <> ''"""
    ).fetchall():
        fts_rows.append(("symbol", r[0], r[1], r[2]))
    for r in cur.execute(
        """SELECT artifact_id || ':' || entry_hex,
                  verdict || CASE WHEN cluster_ref <> '' THEN ' ' || cluster_ref ELSE '' END,
                  COALESCE(subsystem_id, '') || ' ' || rationale || ' ' || evidence_ref
           FROM triage_dispositions"""
    ).fetchall():
        fts_rows.append(("disposition", r[0], r[1], r[2]))
    cur.executemany(
        "INSERT INTO knowledge_fts(entity_type, entity_id, title, body) VALUES (?, ?, ?, ?)",
        fts_rows,
    )
    fts_actual = cur.execute("SELECT COUNT(*) FROM knowledge_fts").fetchone()[0]
    if fts_actual != len(fts_rows):
        raise RuntimeError(f"knowledge_fts row count mismatch: expected {len(fts_rows)}, got {fts_actual}")
    return fts_actual


VALID_DISPOSITION_VERDICTS: frozenset[str] = frozenset(
    {"ported_unlogged", "plumbing_irrelevant", "missing_consequential", "out_of_scope"}
)
VALID_DISPOSITION_SCOPES: frozenset[str] = frozenset({"function", "function_group", "rtti_class", "island"})
VALID_RTTI_ROLES: frozenset[str] = frozenset({"vtable", "ctor_dtor", "private_helper"})
_RTTI_ROLE_ORDER: tuple[str, ...] = ("vtable", "ctor_dtor", "private_helper")
_COMMON_DISPOSITION_KEYS: frozenset[str] = frozenset(
    {"scope", "artifact_id", "verdict", "rationale", "subsystem_id", "cluster_ref", "evidence_ref"}
)
_SCOPE_ALLOWED_KEYS: dict[str, frozenset[str]] = {
    "function": _COMMON_DISPOSITION_KEYS | {"va"},
    "function_group": _COMMON_DISPOSITION_KEYS | {"vas"},
    "rtti_class": _COMMON_DISPOSITION_KEYS | {"rtti_class", "roles", "exclude_vas"},
    "island": _COMMON_DISPOSITION_KEYS | {"island_id", "exclude_vas"},
}


def _parse_disposition_va(raw: object, context: str) -> int:
    """Parse a disposition virtual address (non-negative int or `0x...` hex string)."""
    if isinstance(raw, bool) or raw is None:
        raise RuntimeError(f"triage_dispositions.jsonl: invalid VA {raw!r} in {context}")
    if isinstance(raw, int):
        va = raw
    elif isinstance(raw, str):
        s = raw.strip()
        if not s.lower().startswith("0x"):
            raise RuntimeError(
                f"triage_dispositions.jsonl: string VA {raw!r} in {context} must use '0x...' hex prefix"
            )
        try:
            va = int(s, 16)
        except ValueError as err:
            raise RuntimeError(f"triage_dispositions.jsonl: malformed hex VA {raw!r} in {context}") from err
    else:
        raise RuntimeError(
            f"triage_dispositions.jsonl: invalid VA type {type(raw).__name__} in {context}"
        )
    if va < 0 or va >= (1 << 63):
        raise RuntimeError(f"triage_dispositions.jsonl: out-of-range 64-bit VA {va} in {context}")
    return va


def _parse_va_list(raw: object, *, field: str, context: str, allow_empty: bool) -> list[int]:
    """Parse and deduplicate-check a list of virtual addresses."""
    if not isinstance(raw, list):
        raise RuntimeError(f"triage_dispositions.jsonl: {field} in {context} must be a JSON list")
    if not allow_empty and not raw:
        raise RuntimeError(f"triage_dispositions.jsonl: {field} in {context} must be non-empty")
    out: list[int] = []
    seen: set[int] = set()
    for item in raw:
        va = _parse_disposition_va(item, f"{context}.{field}")
        if va in seen:
            raise RuntimeError(
                f"triage_dispositions.jsonl: duplicate VA 0x{va:08x} inside {context}.{field}"
            )
        seen.add(va)
        out.append(va)
    return out


def _parse_rtti_roles(raw: object, context: str) -> list[str] | None:
    """Validate optional `roles` filter on `scope: rtti_class`."""
    if raw is None:
        return None
    if not isinstance(raw, list) or not raw:
        raise RuntimeError(
            f"triage_dispositions.jsonl: roles in {context} must be a non-empty list from {sorted(VALID_RTTI_ROLES)}"
        )
    seen: set[str] = set()
    for item in raw:
        if not isinstance(item, str):
            raise RuntimeError(f"triage_dispositions.jsonl: invalid role {item!r} in {context}")
        tok = item.strip()
        if tok not in VALID_RTTI_ROLES:
            raise RuntimeError(
                f"triage_dispositions.jsonl: invalid role {tok!r} in {context} (allowed: {sorted(VALID_RTTI_ROLES)})"
            )
        if tok in seen:
            raise RuntimeError(f"triage_dispositions.jsonl: duplicate role {tok!r} in {context}")
        seen.add(tok)
    return [r for r in _RTTI_ROLE_ORDER if r in seen]


def _opt_str(row: dict, key: str, context: str) -> str:
    val = row.get(key)
    if val is None:
        return ""
    if not isinstance(val, str):
        raise RuntimeError(f"triage_dispositions.jsonl: {key} in {context} must be a string")
    return val.strip()


def _validate_explicit_disposition_va(
    cur: sqlite3.Cursor,
    art: str,
    va: int,
    source_label: str,
    seen_explicit_keys: dict[tuple[str, int], str],
) -> None:
    """Enforce uniqueness, active-bucket membership, and non-L3/L4 freshness for explicit VAs."""
    key = (art, va)
    prev_src = seen_explicit_keys.get(key)
    if prev_src is not None:
        raise RuntimeError(
            f"triage_dispositions.jsonl: duplicate explicit disposition for {art}:0x{va:08x} "
            f"({prev_src} vs {source_label})"
        )
    seen_explicit_keys[key] = source_label

    trow = cur.execute(
        """SELECT ft.triage_bucket, COALESCE(f.coverage_level, 'L0')
           FROM function_triage ft
           LEFT JOIN functions f
             ON f.artifact_id = ft.artifact_id AND f.address_space = 'ram' AND f.entry_va = ft.entry_va
           WHERE ft.artifact_id = ? AND ft.entry_va = ?""",
        (art, va),
    ).fetchone()
    if trow is None:
        raise RuntimeError(
            f"triage_dispositions.jsonl: function not found in function_triage: {art}:0x{va:08x} ({source_label})"
        )
    bucket, cov = trow[0], trow[1]
    if bucket not in ("in_scope_game", "unclassified_app"):
        raise RuntimeError(
            f"triage_dispositions.jsonl: {art}:0x{va:08x} ({source_label}) is in bucket {bucket!r} "
            "(only in_scope_game/unclassified_app eligible)"
        )
    if cov in ("L3", "L4"):
        raise RuntimeError(
            f"triage_dispositions.jsonl: stale disposition for {art}:0x{va:08x} ({source_label}) "
            f"already covered at {cov} (remove now that it is ported_verified)"
        )


def apply_claim_subject_coverage(
    cur: sqlite3.Cursor,
    claim: dict,
    subj: dict,
    curated_symbol_keys: set[tuple[str, int]],
) -> bool:
    """Promote uncurated claim subjects to L4 only when `claim['status'] == 'supported'`, without overriding `symbols.jsonl`."""
    if claim.get("status") != "supported":
        return False
    raw_va = subj.get("va")
    if raw_va is None or isinstance(raw_va, bool):
        return False
    if isinstance(raw_va, int):
        va_int = raw_va
    elif isinstance(raw_va, str) and raw_va.strip().lower().startswith("0x"):
        va_int = int(raw_va.strip(), 16)
    else:
        raise RuntimeError(f"claims.jsonl: invalid subject VA {raw_va!r}")
    if va_int < 0 or va_int >= (1 << 63):
        raise RuntimeError(f"claims.jsonl: out-of-range subject VA {raw_va!r}")
    art = subj["artifact_id"]
    if (art, va_int) in curated_symbol_keys:
        return False
    cur.execute(
        """UPDATE functions SET coverage_level = 'L4', subsystem_id = COALESCE(subsystem_id, ?)
           WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ?
             AND coverage_level IN ('L0', 'L1', 'L2', 'L3', 'G')""",
        (claim["subsystem_id"], art, va_int),
    )
    return cur.rowcount > 0


def apply_gap_artifact_coverage(cur: sqlite3.Cursor, artifact_id: str, va: int, status: str) -> bool:
    """Tag uncurated L0/L1 gap target functions as 'G' without overwriting curated L2+ symbols."""
    if not va or status not in ("open", "narrowed"):
        return False
    cur.execute(
        "UPDATE functions SET coverage_level = 'G' WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ? AND coverage_level IN ('L0', 'L1')",
        (artifact_id, va),
    )
    return cur.rowcount > 0


def load_triage_dispositions(cur: sqlite3.Cursor, rows: list[dict]) -> int:
    """Validate and load curated Stage 1 semantic dispositions into `triage_dispositions`.

    Supports `scope` values:
      - `rtti_class` (Pass 1 dynamic cluster): expands over non-L3/L4 `in_scope_game`/`unclassified_app`
        functions matching `(artifact_id, rtti_class)`, with optional `roles` filter
        (`["vtable"|"ctor_dtor"|"private_helper"]`) and optional `exclude_vas` list.
      - `island` (Pass 1 dynamic cluster): expands over non-L3/L4 `in_scope_game`/`unclassified_app`
        functions matching `(artifact_id, island_id)`, with optional `exclude_vas` list.
      - `function_group` (Pass 2 explicit VA list): explicit non-empty `vas` list with required
        `cluster_ref`; overrides Pass-1 clusters, rejects duplicates/non-active buckets/L3-L4.
      - `function` (Pass 2 explicit single VA, default): exact `(artifact_id, va)` row; overrides
        Pass-1 clusters, rejects duplicates (including vs `function_group`), non-active buckets,
        and functions already at L3/L4.
    """
    if not rows:
        return 0

    valid_subsystems = {r[0] for r in cur.execute("SELECT id FROM subsystems")}

    cluster_entries: list[tuple[int, dict]] = []
    group_entries: list[tuple[int, dict]] = []
    func_entries: list[tuple[int, dict]] = []
    for idx, row in enumerate(rows, 1):
        if not isinstance(row, dict):
            raise RuntimeError(f"triage_dispositions.jsonl row #{idx}: expected JSON object")
        row_label = f"row #{idx}"
        raw_scope = row.get("scope", "function")
        scope = raw_scope.strip() if isinstance(raw_scope, str) else ""
        if scope not in VALID_DISPOSITION_SCOPES:
            raise RuntimeError(f"triage_dispositions.jsonl {row_label}: invalid scope {raw_scope!r}")
        unknown_keys = sorted(set(row.keys()) - _SCOPE_ALLOWED_KEYS[scope])
        if unknown_keys:
            raise RuntimeError(
                f"triage_dispositions.jsonl {row_label} (scope={scope}): unsupported/misplaced keys {unknown_keys}"
            )
        verdict = _opt_str(row, "verdict", row_label)
        if verdict not in VALID_DISPOSITION_VERDICTS:
            raise RuntimeError(f"triage_dispositions.jsonl {row_label}: invalid verdict {row.get('verdict')!r}")
        rationale = _opt_str(row, "rationale", row_label)
        if not rationale:
            raise RuntimeError(f"triage_dispositions.jsonl {row_label}: empty rationale")
        art = _opt_str(row, "artifact_id", row_label)
        if not art:
            raise RuntimeError(f"triage_dispositions.jsonl {row_label}: missing artifact_id")
        # Validate optional string fields upfront so JSON null/non-string never turns into "None"
        sub_s = _opt_str(row, "subsystem_id", row_label)
        if sub_s and sub_s not in valid_subsystems:
            raise RuntimeError(
                f"triage_dispositions.jsonl {row_label}: unknown subsystem_id {sub_s!r} "
                f"(valid: {sorted(valid_subsystems)})"
            )
        _opt_str(row, "cluster_ref", row_label)
        _opt_str(row, "evidence_ref", row_label)
        if scope == "function":
            func_entries.append((idx, row))
        elif scope == "function_group":
            group_entries.append((idx, row))
        else:
            cluster_entries.append((idx, row))

    # Pass 1: expand dynamic cluster-scoped rules (`rtti_class`, `island`)
    cluster_claims: list[tuple[str, str, str, str | None, str, str, list[int], list[int]]] = []
    cluster_excluded: dict[tuple[str, int], str] = {}
    for idx, row in cluster_entries:
        scope = str(row["scope"]).strip()
        art = _opt_str(row, "artifact_id", f"row #{idx}")
        verdict = _opt_str(row, "verdict", f"row #{idx}")
        sub_s = _opt_str(row, "subsystem_id", f"row #{idx}")
        sub_id = sub_s or None
        rationale = _opt_str(row, "rationale", f"row #{idx}")
        ev_ref = _opt_str(row, "evidence_ref", f"row #{idx}")
        row_ctx = f"row #{idx} ({art})"

        if scope == "rtti_class":
            rtti_cls = _opt_str(row, "rtti_class", row_ctx)
            if not rtti_cls:
                raise RuntimeError(f"triage_dispositions.jsonl: rtti_class scope missing rtti_class for {row_ctx}")
            roles = _parse_rtti_roles(row.get("roles"), f"{row_ctx} rtti:{rtti_cls}")
            role_suffix = f"[{','.join(roles)}]" if roles else ""
            cluster_ref = _opt_str(row, "cluster_ref", row_ctx) or f"rtti:{rtti_cls}{role_suffix}"
            role_clauses: list[str] = []
            if roles:
                if "vtable" in roles:
                    role_clauses.append("substr(ft.rtti_role, 1, 4) = 'vfn_'")
                if "ctor_dtor" in roles:
                    role_clauses.append("ft.rtti_role = 'ctor_dtor'")
                if "private_helper" in roles:
                    role_clauses.append("ft.rtti_role = 'private_helper'")
            role_sql = f" AND ({' OR '.join(role_clauses)})" if role_clauses else ""
            members = cur.execute(
                f"""SELECT ft.entry_va
                    FROM function_triage ft
                    LEFT JOIN functions f
                      ON f.artifact_id = ft.artifact_id AND f.address_space = 'ram' AND f.entry_va = ft.entry_va
                    WHERE ft.artifact_id = ?
                      AND ft.rtti_class = ?{role_sql}
                      AND ft.triage_bucket IN ('in_scope_game', 'unclassified_app')
                      AND COALESCE(f.coverage_level, 'L0') NOT IN ('L3', 'L4')
                    ORDER BY ft.entry_va""",
                (art, rtti_cls),
            ).fetchall()
        else:
            raw_isl = row.get("island_id")
            if isinstance(raw_isl, str) and raw_isl.strip().lower().startswith("0x"):
                try:
                    island_id = int(raw_isl.strip(), 16)
                except ValueError as err:
                    raise RuntimeError(
                        f"triage_dispositions.jsonl: island scope requires positive integer island_id for {row_ctx}"
                    ) from err
            elif raw_isl is None or isinstance(raw_isl, bool) or not isinstance(raw_isl, int):
                raise RuntimeError(
                    f"triage_dispositions.jsonl: island scope requires positive integer island_id for {row_ctx}"
                )
            else:
                island_id = raw_isl
            if island_id < 1 or island_id >= (1 << 63):
                raise RuntimeError(
                    f"triage_dispositions.jsonl: island scope requires positive integer island_id for {row_ctx}"
                )
            cluster_ref = _opt_str(row, "cluster_ref", row_ctx) or f"island:{island_id}"
            members = cur.execute(
                """SELECT ft.entry_va
                   FROM function_triage ft
                   LEFT JOIN functions f
                     ON f.artifact_id = ft.artifact_id AND f.address_space = 'ram' AND f.entry_va = ft.entry_va
                   WHERE ft.artifact_id = ?
                     AND ft.island_id = ?
                     AND ft.triage_bucket IN ('in_scope_game', 'unclassified_app')
                     AND COALESCE(f.coverage_level, 'L0') NOT IN ('L3', 'L4')
                   ORDER BY ft.entry_va""",
                (art, island_id),
            ).fetchall()

        exclude_vas: list[int] = []
        if row.get("exclude_vas") is not None:
            exclude_vas = _parse_va_list(
                row["exclude_vas"], field="exclude_vas", context=f"{art}:{cluster_ref}", allow_empty=True
            )

        eligible_vas = [int(va) for (va,) in members]
        eligible_set = set(eligible_vas)
        for ex_va in exclude_vas:
            if ex_va not in eligible_set:
                raise RuntimeError(
                    f"triage_dispositions.jsonl: exclude_vas entry {art}:0x{ex_va:08x} in {cluster_ref} "
                    "is not an eligible non-L3/L4 member of this cluster (typo, wrong role, or already L3/L4)"
                )

        exclude_set = set(exclude_vas)
        remaining = [va for va in eligible_vas if va not in exclude_set]
        if not remaining:
            suffix = " after exclude_vas" if exclude_set else ""
            raise RuntimeError(
                f"triage_dispositions.jsonl: cluster {art}:{cluster_ref} matched 0 eligible non-L3/L4 functions{suffix}"
            )

        for ex_va in exclude_vas:
            cluster_excluded.setdefault((art, ex_va), cluster_ref)
        cluster_claims.append((art, verdict, cluster_ref, sub_id, rationale, ev_ref, remaining, exclude_vas))

    # Order-independent symmetric check 1: a VA explicitly excluded by one Pass-1 cluster
    # must not be silently claimed by another Pass-1 cluster.
    claimed_by: dict[tuple[str, int], list[tuple[str, str, str | None, str, str]]] = {}
    for art, verdict, cluster_ref, sub_id, rationale, ev_ref, remaining, _ex in cluster_claims:
        for va in remaining:
            claimed_by.setdefault((art, va), []).append((verdict, cluster_ref, sub_id, rationale, ev_ref))

    for key, ex_ref in sorted(cluster_excluded.items()):
        claimants = claimed_by.get(key)
        if claimants:
            raise RuntimeError(
                f"triage_dispositions.jsonl: conflicting cluster exclusion for {key[0]}:0x{key[1]:08x}: "
                f"excluded by {ex_ref} but claimed by {claimants[0][1]}={claimants[0][0]}"
            )

    # Order-independent symmetric check 2: reject ANY overlapping Pass-1 cluster claims
    # (different verdicts OR same verdict with conflicting/ambiguous subsystem/provenance).
    cluster_resolved: dict[tuple[str, int], tuple[str, str, str | None, str, str]] = {}
    for key, claimants in sorted(claimed_by.items()):
        if len(claimants) > 1:
            verdicts = {c[0] for c in claimants}
            desc = " vs ".join(f"{c[1]}={c[0]}" for c in claimants)
            if len(verdicts) > 1:
                raise RuntimeError(
                    f"triage_dispositions.jsonl: conflicting cluster verdicts for {key[0]}:0x{key[1]:08x}: {desc}"
                )
            raise RuntimeError(
                f"triage_dispositions.jsonl: overlapping Pass-1 cluster claims for {key[0]}:0x{key[1]:08x}: {desc} "
                "(disambiguate with exclude_vas)"
            )
        cluster_resolved[key] = claimants[0]

    # Pass 2: validate and apply explicit VA rules (`function_group` and `function`; override Pass-1 clusters)
    resolved: dict[tuple[str, int], tuple[str, str, str | None, str, str]] = dict(cluster_resolved)
    seen_explicit_keys: dict[tuple[str, int], str] = {}

    for idx, row in group_entries:
        row_label = f"row #{idx}"
        art = _opt_str(row, "artifact_id", row_label)
        cluster_ref = _opt_str(row, "cluster_ref", row_label)
        if not cluster_ref:
            raise RuntimeError(
                f"triage_dispositions.jsonl {row_label}: function_group scope requires non-empty cluster_ref for {art}"
            )
        vas = _parse_va_list(
            row.get("vas"), field="vas", context=f"{row_label} ({art}:{cluster_ref})", allow_empty=False
        )
        verdict = _opt_str(row, "verdict", row_label)
        sub_id = _opt_str(row, "subsystem_id", row_label) or None
        rationale = _opt_str(row, "rationale", row_label)
        ev_ref = _opt_str(row, "evidence_ref", row_label)
        src_lbl = f"function_group:{cluster_ref}"
        for va in vas:
            _validate_explicit_disposition_va(cur, art, va, src_lbl, seen_explicit_keys)
            resolved[(art, va)] = (verdict, cluster_ref, sub_id, rationale, ev_ref)

    for idx, row in func_entries:
        row_label = f"row #{idx}"
        art = _opt_str(row, "artifact_id", row_label)
        raw_va = row.get("va")
        if raw_va is None:
            raise RuntimeError(f"triage_dispositions.jsonl {row_label}: function scope missing va for {art}")
        va = _parse_disposition_va(raw_va, f"{row_label} ({art})")
        _validate_explicit_disposition_va(cur, art, va, "function", seen_explicit_keys)
        verdict = _opt_str(row, "verdict", row_label)
        cluster_ref = _opt_str(row, "cluster_ref", row_label)
        sub_id = _opt_str(row, "subsystem_id", row_label) or None
        rationale = _opt_str(row, "rationale", row_label)
        ev_ref = _opt_str(row, "evidence_ref", row_label)
        resolved[(art, va)] = (verdict, cluster_ref, sub_id, rationale, ev_ref)

    # Reject any Pass-1 cluster rule that is 100% shadowed by Pass-2 explicit overrides (dead rule).
    for art, _verdict, cluster_ref, _sub_id, _rationale, _ev_ref, remaining, _ex in cluster_claims:
        if all((art, va) in seen_explicit_keys for va in remaining):
            raise RuntimeError(
                f"triage_dispositions.jsonl: Pass-1 cluster rule {art}:{cluster_ref} is 100% shadowed by Pass-2 explicit overrides"
            )

    for (art, va) in sorted(resolved):
        verdict, cluster_ref, sub_id, rationale, ev_ref = resolved[(art, va)]
        cur.execute(
            """INSERT INTO triage_dispositions
               (artifact_id, entry_va, verdict, cluster_ref, subsystem_id, rationale, evidence_ref)
               VALUES (?, ?, ?, ?, ?, ?, ?)""",
            (art, va, verdict, cluster_ref, sub_id, rationale, ev_ref),
        )
    return len(resolved)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--unlock-rerbr",
        action="store_true",
        help="Populate rerbr_* columns and include them in knowledge_fts (only when holdout quarantine is lifted).",
    )
    args = parser.parse_args(argv)
    unlock_rerbr = bool(args.unlock_rerbr)

    if TMP_DB_PATH.exists():
        TMP_DB_PATH.unlink()

    conn = sqlite3.connect(TMP_DB_PATH)
    conn.execute("PRAGMA foreign_keys = ON;")
    conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
    conn.execute("PRAGMA foreign_keys = ON;")

    cur = conn.cursor()
    cur.execute("INSERT INTO metadata(key, value) VALUES (?, ?)", ("built_at", datetime.now(timezone.utc).isoformat()))
    cur.execute("INSERT INTO metadata(key, value) VALUES (?, ?)", ("builder_version", BUILDER_VERSION))
    cur.execute(
        "INSERT INTO metadata(key, value) VALUES (?, ?)",
        ("rerbr_quarantined", "false" if unlock_rerbr else "true"),
    )

    # 1. Artifacts
    sha_to_art: dict[str, str] = {}
    art_image_base: dict[str, int] = {}
    for art_id, kind, rel_path, arch, bits, image_base, pdb_name, role in ARTIFACTS_SPEC:
        p = ROOT / rel_path
        if not p.is_file():
            raise FileNotFoundError(f"Expected artifact missing: {p}")
        digest = sha256_file(p)
        sha_to_art[digest] = art_id
        if image_base is not None:
            art_image_base[art_id] = image_base
        cur.execute(
            """INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, pdb_name, role)
               VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
            (art_id, kind, rel_path, p.stat().st_size, digest, arch, bits, image_base, pdb_name, role),
        )

    # 2. Subsystems (before functions/claims/gaps)
    subsystems = load_jsonl(KNOWLEDGE_DIR / "subsystems.jsonl")
    for s in subsystems:
        cur.execute(
            "INSERT INTO subsystems(id, title, slice_order, rerbr_reference, description) VALUES (?, ?, ?, ?, ?)",
            (
                s["id"],
                s["title"],
                s["slice_order"],
                sanitize_rerbr_field(s.get("rerbr_reference", ""), unlock_rerbr=unlock_rerbr),
                s["description"],
            ),
        )

    # 3. Load REA Evidence bundles
    revisions_seen: set[tuple[str, str]] = set()
    evidence_seen: set[str] = set()
    text_bounds: dict[str, tuple[int, int]] = {}

    def ensure_revision(art_id: str, tool: str, tool_version: str, profile_digest: str | None) -> str:
        rev_id = f"{art_id}:{tool}:{tool_version}:{(profile_digest or 'none')[:12]}"
        if (rev_id, art_id) not in revisions_seen:
            cur.execute(
                "INSERT OR IGNORE INTO analysis_revisions(id, artifact_id, tool, tool_version, profile_digest) VALUES (?, ?, ?, ?, ?)",
                (rev_id, art_id, tool, tool_version, profile_digest),
            )
            revisions_seen.add((rev_id, art_id))
        return rev_id

    bundle_files = sorted(BUNDLES_DIR.glob("*.json"))
    if not bundle_files:
        raise FileNotFoundError(f"No REA bundles found in {BUNDLES_DIR}")

    for bpath in bundle_files:
        bundle = json.loads(bpath.read_text(encoding="utf-8"))
        rel_bundle = bpath.relative_to(ROOT).as_posix()
        for rec in bundle.get("records", []):
            ev_id = rec.get("evidence_id")
            if not ev_id or ev_id in evidence_seen:
                continue
            subj_sha = rec.get("subject", {}).get("identity", {}).get("sha256")
            art_id = sha_to_art.get(subj_sha)
            if not art_id:
                continue
            prov = rec.get("provider") or {}
            tool = prov.get("id", "rea")
            tool_ver = str(prov.get("version") or "unknown")
            prof = rec.get("analysis_profile") or {}
            prof_digest = prof.get("digest")
            rev_id = ensure_revision(art_id, tool, tool_ver, prof_digest)
            op = rec.get("operation", "unknown")
            conf = rec.get("confidence", "observed")
            basis = conf if conf in ("observed", "derived", "inferred") else "observed"
            lims = "; ".join(rec.get("limitations") or [])[:500]
            cur.execute(
                """INSERT INTO evidence(id, artifact_id, revision_id, origin, rea_evidence_id, operation, locator, basis, coverage, limitations)
                   VALUES (?, ?, ?, 'rea', ?, ?, ?, ?, ?, ?)""",
                (ev_id, art_id, rev_id, ev_id, op, f"{rel_bundle}#{ev_id}", basis, "rea_record", lims),
            )
            evidence_seen.add(ev_id)

            nr = rec.get("normalized_result")
            if op == "list_segments" and isinstance(nr, list):
                for seg in nr:
                    s_space, s_va = parse_addr(seg["start"])
                    _e_space, e_va = parse_addr(seg["end"])
                    if e_va <= s_va:
                        continue
                    cur.execute(
                        """INSERT OR IGNORE INTO segments
                           (artifact_id, revision_id, name, address_space, start_va, end_va, readable, writable, executable, initialized)
                           VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                        (
                            art_id,
                            rev_id,
                            seg["name"],
                            seg.get("address_space", s_space),
                            s_va,
                            e_va,
                            1 if seg.get("readable") else 0,
                            1 if seg.get("writable") else 0,
                            1 if seg.get("executable") else 0,
                            1 if seg.get("initialized") else 0,
                        ),
                    )
                    if seg["name"] == ".text":
                        text_bounds[art_id] = (s_va, e_va)

            elif op == "list_procedures" and isinstance(nr, list):
                rows_to_insert = []
                for item in nr:
                    space, va = parse_addr(item["address"])
                    pmeta = item.get("procedure") or {}
                    is_ext = bool(pmeta.get("external")) or space == "external"
                    is_thunk = bool(pmeta.get("thunk"))
                    cls = "external" if is_ext else ("thunk" if is_thunk else "local")
                    thunk_target = None
                    if pmeta.get("thunk_target"):
                        _ts, tv = parse_addr(pmeta["thunk_target"])
                        thunk_target = tv
                    decomp = "external" if is_ext else "not_attempted"
                    cov = "L1" if (is_ext or is_thunk) else "L0"
                    rows_to_insert.append(
                        (art_id, rev_id, "external" if is_ext else "ram", va, item.get("value") or item["address"], cls, thunk_target, decomp, cov)
                    )
                cur.executemany(
                    """INSERT OR IGNORE INTO functions
                       (artifact_id, revision_id, address_space, entry_va, name, classification, thunk_target_va, decompile_status, coverage_level)
                       VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                    rows_to_insert,
                )

            elif op == "list_strings" and isinstance(nr, list):
                s_rows = []
                for item in nr:
                    _sp, va = parse_addr(item["address"])
                    sm = item.get("string") or {}
                    s_rows.append((art_id, rev_id, va, item["value"], sm.get("encoding") or "US-ASCII", sm.get("byte_length")))
                cur.executemany(
                    "INSERT OR IGNORE INTO strings(artifact_id, revision_id, va, value, encoding, byte_length) VALUES (?, ?, ?, ?, ?, ?)",
                    s_rows,
                )

            elif op == "inspect_pe_imports" and isinstance(nr, dict):
                base = art_image_base.get(art_id, 0x10000000)
                imp_rows = []
                for is_delay, key in [(0, "imports"), (1, "delay_imports")]:
                    for dll in nr.get(key) or []:
                        dll_name = dll["name"]
                        for fn in dll.get("functions") or []:
                            iat_rva = fn["iat_rva"]
                            imp_rows.append(
                                (art_id, dll_name, fn.get("name"), fn.get("ordinal"), is_delay, fn.get("ilt_rva"), iat_rva, base + iat_rva, ev_id)
                            )
                cur.executemany(
                    """INSERT OR IGNORE INTO pe_imports
                       (artifact_id, dll_name, symbol_name, ordinal, is_delay_load, ilt_rva, iat_rva, iat_va, evidence_id)
                       VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                    imp_rows,
                )

            elif op == "inspect_native_exports" and isinstance(nr, dict):
                for ex in nr.get("exports") or []:
                    va = None
                    if ex.get("address"):
                        _sp, va = parse_addr(ex["address"])
                    cur.execute(
                        """INSERT OR IGNORE INTO pe_exports(artifact_id, ordinal, symbol_name, va, forwarder, evidence_id)
                           VALUES (?, ?, ?, ?, ?, ?)""",
                        (art_id, ex["ordinal"], ex.get("name"), va, ex.get("forwarder"), ev_id),
                    )
                    if va is not None:
                        cur.execute(
                            "UPDATE functions SET coverage_level = 'L1' WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ? AND coverage_level = 'L0'",
                            (art_id, va),
                        )

            elif op == "procedure_pseudo_code":
                proc = rec.get("parameters", {}).get("procedure")
                if proc and isinstance(proc, str) and proc.startswith("0x"):
                    _sp, va = parse_addr(proc)
                    status = "ok" if nr else "failed"
                    cur.execute(
                        "UPDATE functions SET decompile_status = ? WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ?",
                        (status, art_id, va),
                    )

            elif op == "batch_decompile" and isinstance(nr, dict):
                for item in nr.get("items") or []:
                    addr = item.get("address")
                    if not addr or not addr.startswith("0x"):
                        continue
                    _sp, va = parse_addr(addr)
                    pcode = item.get("pseudocode")
                    if pcode:
                        st = "ok"
                    else:
                        err = str(item.get("error") or item.get("status") or "").lower()
                        st = "timeout" if ("timeout" in err or va == 0x100fea20) else "failed"
                    cur.execute(
                        "UPDATE functions SET decompile_status = ? WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ?",
                        (st, art_id, va),
                    )

            elif op == "procedure_info" and isinstance(nr, dict):
                body = nr.get("body") or {}
                ranges = body.get("ranges") or []
                if ranges:
                    _sp, start_va = parse_addr(ranges[0]["start"])
                    _sp2, end_va = parse_addr(ranges[-1]["end"])
                    total_b = body.get("total_bytes")
                    cur.execute(
                        "UPDATE functions SET end_va = ?, size_bytes = ? WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ?",
                        (end_va + 1, total_b, art_id, start_va),
                    )

            elif op == "procedure_callees" and isinstance(nr, list):
                proc = rec.get("parameters", {}).get("procedure")
                if proc and proc.startswith("0x"):
                    _sp, caller_va = parse_addr(proc)
                    for tgt in nr:
                        sp, callee_va = parse_addr(tgt)
                        if sp == "ram":
                            cur.execute(
                                "INSERT OR IGNORE INTO call_edges(artifact_id, caller_va, callee_va, edge_kind, evidence_id) VALUES (?, ?, ?, 'direct', ?)",
                                (art_id, caller_va, callee_va, ev_id),
                            )

            elif op == "procedure_callers" and isinstance(nr, list):
                proc = rec.get("parameters", {}).get("procedure")
                if proc and proc.startswith("0x"):
                    _sp, callee_va = parse_addr(proc)
                    for src in nr:
                        sp, caller_va = parse_addr(src)
                        if sp == "ram":
                            cur.execute(
                                "INSERT OR IGNORE INTO call_edges(artifact_id, caller_va, callee_va, edge_kind, evidence_id) VALUES (?, ?, ?, 'direct', ?)",
                                (art_id, caller_va, callee_va, ev_id),
                            )

    # Ensure FUN_100fea20 timeout & size are accurately reflected
    cur.execute(
        "UPDATE functions SET decompile_status = 'timeout', end_va = ?, size_bytes = 59666 WHERE artifact_id = 'ngp_dll' AND address_space = 'ram' AND entry_va = ?",
        (0x1010D332, 0x100FEA20),
    )

    def sorted_ram_funcs(art_id: str) -> list[int]:
        return [r[0] for r in cur.execute("SELECT entry_va FROM functions WHERE artifact_id = ? AND address_space = 'ram' ORDER BY entry_va", (art_id,))]

    non4_b = (BINS_DIR / "exe_variants/non4gb/RichardBurnsRally_SSE.exe").read_bytes()
    gb4_b = (BINS_DIR / "exe_variants/4gb/RichardBurnsRally_SSE.exe").read_bytes()
    sm3_b = (BINS_DIR / "exe_variants/4gb_sm3/RichardBurnsRally_SSE.exe").read_bytes()
    hh_bytes = (GAME_DIR / "HedgeHog3D.dll").read_bytes()
    ngp_bytes = (GAME_DIR / "Plugins/NGP.dll").read_bytes()

    ngp_funcs = sorted_ram_funcs("ngp_dll")
    rbr_funcs = sorted_ram_funcs("rbr_sse_non4gb")
    hh_funcs = sorted_ram_funcs("hedgehog3d_dll")
    rbr_text_end = text_bounds.get("rbr_sse_non4gb", (0x401000, 0x729000))[1]
    hh_text_end = text_bounds.get("hedgehog3d_dll", (0x10001000, 0x10195000))[1]
    _ngp_base, ngp_text_va, _ngp_text_raw, ngp_text_sz = get_text_section(ngp_bytes)
    ngp_text_end = text_bounds.get("ngp_dll", (ngp_text_va, ngp_text_va + ngp_text_sz))[1]

    rbr_ranges = load_artifact_fn_ranges("rbr_sse_non4gb", non4_b, GHIDRA_EXPORTS_DIR, rbr_funcs, rbr_text_end)
    hh_ranges = load_artifact_fn_ranges("hedgehog3d_dll", hh_bytes, GHIDRA_EXPORTS_DIR, hh_funcs, hh_text_end)
    ngp_ranges = load_artifact_fn_ranges("ngp_dll", ngp_bytes, GHIDRA_EXPORTS_DIR, ngp_funcs, ngp_text_end)

    # 4. Exact EXE variant byte diffs -> binary_hooks
    probe_ev_diff = "probe_exe_variant_diff_v1"
    cur.execute(
        """INSERT INTO evidence(id, artifact_id, revision_id, origin, rea_evidence_id, operation, locator, basis, coverage, limitations)
           VALUES (?, 'rbr_sse_non4gb', NULL, 'static_probe', NULL, 'byte_diff', 'analysis/tools/build_map.py#exe_diff', 'observed', 'complete_file_bytes', 'Compares full raw PE bytes across Non4GB, 4GB, and 4GB_SM3.')""",
        (probe_ev_diff,),
    )

    def record_diffs(src_art: str, tag: str, base_b: bytes, var_b: bytes) -> None:
        n = min(len(base_b), len(var_b))
        i = 0
        while i < n:
            if base_b[i] != var_b[i]:
                j = i
                while j < n and base_b[j] != var_b[j]:
                    j += 1
                va = file_offset_to_va(base_b, i)
                tfn = containing_func_ranges(rbr_ranges, va) if va is not None else None
                cur.execute(
                    """INSERT INTO binary_hooks
                       (id, source_artifact_id, source_module_label, target_artifact_id, target_va, target_func_va, patch_len, hook_kind, status, summary, evidence_id)
                       VALUES (?, ?, ?, 'rbr_sse_non4gb', ?, ?, ?, 'exe_variant_diff', 'verified', ?, ?)""",
                    (
                        f"diff_{tag}_{i:08x}",
                        src_art,
                        tag,
                        va,
                        tfn,
                        j - i,
                        f"file_offset=0x{i:x} len={j-i} {base_b[i:j].hex()} -> {var_b[i:j].hex()}",
                        probe_ev_diff,
                    ),
                )
                i = j
            else:
                i += 1
        if len(var_b) != len(base_b):
            cur.execute(
                """INSERT INTO binary_hooks
                   (id, source_artifact_id, source_module_label, target_artifact_id, target_va, patch_len, hook_kind, status, summary, evidence_id)
                   VALUES (?, ?, ?, 'rbr_sse_non4gb', NULL, ?, 'exe_variant_diff', 'verified', ?, ?)""",
                (
                    f"diff_{tag}_eof",
                    src_art,
                    tag,
                    abs(len(var_b) - len(base_b)),
                    f"EOF length delta: {len(base_b)} -> {len(var_b)} (trailing bytes: {var_b[n:].hex()})",
                    probe_ev_diff,
                ),
            )

    record_diffs("rbr_sse_4gb", "non4gb_vs_4gb", non4_b, gb4_b)
    record_diffs("rbr_sse_4gb_sm3", "4gb_vs_sm3", gb4_b, sm3_b)

    # 5. Exact NGP.dll cross-binary hook/reference scan (FUN_10110b40 -> RBR, FUN_100e8b10 -> HedgeHog3D)
    probe_ev_ngp = "probe_ngp_x86_hook_scan_v1"
    cur.execute(
        """INSERT INTO evidence(id, artifact_id, revision_id, origin, rea_evidence_id, operation, locator, basis, coverage, limitations)
           VALUES (?, 'ngp_dll', NULL, 'static_probe', NULL, 'x86_hook_scan', 'analysis/tools/build_map.py#ngp_hooks', 'observed', 'complete_ngp_text_section', 'Scans all E8 relative calls to 0x10110b40 (RbrExeAddress) and 0x100e8b10 (HedgeHog3dAddress); non-immediate arguments remain unresolved_dynamic.')""",
        (probe_ev_ngp,),
    )

    hook_rows = scan_ngp_x86_hooks(ngp_bytes, ngp_ranges, rbr_ranges, hh_ranges, probe_ev_ngp)

    cur.executemany(
        """INSERT INTO binary_hooks
           (id, source_artifact_id, source_func_va, source_site_va, source_module_label,
            target_artifact_id, target_va, target_func_va, hook_kind, status, summary, evidence_id)
           VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
        hook_rows,
    )

    # 5b. Enrich NGP.dll binary_hooks with decoded (handler_va, patch_len, exact hook_kind) from batch_decompile
    ngp_bundle = json.loads((BUNDLES_DIR / "ngp_dll_stage1.json").read_text(encoding="utf-8"))
    ngp_batch_rec = next(r for r in ngp_bundle["records"] if r.get("operation") == "batch_decompile")
    ngp_batch_ev_id = ngp_batch_rec["evidence_id"]
    decoded_ngp_idx = 0
    for item in ngp_batch_rec["normalized_result"]["items"]:
        inst_va = int(item["address"], 16)
        pc = item.get("pseudocode") or ""
        if not pc:
            continue
        mod_label = NGP_PATCH_CALLERS.get(inst_va, "")
        for dec in decode_ngp_pseudocode_hooks(pc, non4_b, hh_bytes):
            tgt_art = str(dec["target_artifact_id"])
            tgt_va = int(dec["target_va"])  # type: ignore[arg-type]
            handler_va = dec["handler_va"]
            plen = int(dec["patch_len"])  # type: ignore[arg-type]
            kind = str(dec["hook_kind"])
            detail = str(dec["summary"])
            existing = cur.execute(
                """SELECT id FROM binary_hooks
                   WHERE source_artifact_id = 'ngp_dll' AND source_func_va = ?
                     AND target_artifact_id = ? AND target_va = ?
                     AND status = 'observed'
                   ORDER BY id LIMIT 1""",
                (inst_va, tgt_art, tgt_va),
            ).fetchone()
            if existing:
                cur.execute(
                    """UPDATE binary_hooks
                       SET handler_va = ?, patch_len = ?, hook_kind = ?, status = 'verified',
                           summary = ?, evidence_id = ?
                       WHERE id = ?""",
                    (handler_va, plen, kind, detail, ngp_batch_ev_id, existing[0]),
                )
            else:
                decoded_ngp_idx += 1
                tfn = containing_func_ranges(rbr_ranges if tgt_art == "rbr_sse_non4gb" else hh_ranges, tgt_va)
                cur.execute(
                    """INSERT INTO binary_hooks
                       (id, source_artifact_id, source_func_va, source_module_label, target_artifact_id,
                        target_va, target_func_va, handler_va, patch_len, hook_kind, status, summary, evidence_id)
                       VALUES (?, 'ngp_dll', ?, ?, ?, ?, ?, ?, ?, ?, 'verified', ?, ?)""",
                    (
                        f"ngp_dec_{inst_va:08x}_{tgt_va:08x}_{decoded_ngp_idx}",
                        inst_va,
                        mod_label,
                        tgt_art,
                        tgt_va,
                        tfn,
                        handler_va,
                        plen,
                        kind,
                        detail,
                        ngp_batch_ev_id,
                    ),
                )

    # 5c. Verified rbr_rx.dll hooks extracted from decompiled installers (rbr_rx_installers_stage1.json + rbr_rx_hh_refs_stage1.json)
    rx_inst_bundle_path = BUNDLES_DIR / "rbr_rx_installers_stage1.json"
    if rx_inst_bundle_path.is_file():
        rx_bundle = json.loads(rx_inst_bundle_path.read_text(encoding="utf-8"))
        rx_batch_recs = [r for r in rx_bundle["records"] if r.get("operation") == "batch_decompile"]
        rx_seen_ids: set[str] = set()
        for rec in rx_batch_recs:
            ev_id = rec["evidence_id"]
            for item in rec["normalized_result"]["items"]:
                src_fn = int(item["address"], 16)
                pc = item.get("pseudocode") or ""
                if not pc:
                    continue
                # WriteCall (0x10003d80) and WriteJmp (0x10003ed0) with immediate RBR VA
                for m in re.finditer(r"FUN_(10003d80|10003ed0)\(\(LPCVOID\)(0x[0-9a-fA-F]+),\s*(0x[0-9a-fA-F]+)\)", pc):
                    kind = "call_patch" if m.group(1) == "10003d80" else "inline_jmp"
                    tva = int(m.group(2), 16)
                    hva = int(m.group(3), 16)
                    hid = f"rx_{src_fn:08x}_{kind}_{tva:08x}"
                    if hid not in rx_seen_ids:
                        rx_seen_ids.add(hid)
                        tfn = containing_func_ranges(rbr_ranges, tva)
                        cur.execute(
                            """INSERT INTO binary_hooks
                               (id, source_artifact_id, source_func_va, source_module_label, target_artifact_id,
                                target_va, target_func_va, handler_va, patch_len, hook_kind, status, summary, evidence_id)
                               VALUES (?, 'rbr_rx_dll', ?, 'rbr_rx', 'rbr_sse_non4gb', ?, ?, ?, 5, ?, 'verified', ?, ?)""",
                            (hid, src_fn, tva, tfn, hva, kind, f"rbr_rx {kind} at RBR 0x{tva:08x} -> rbr_rx!0x{hva:08x}", ev_id),
                        )
                # WriteJmp into HedgeHog3D.dll (DAT_1006090c / DAT_1006004c = HedgeHog3D.dll base, verified in FUN_10003910)
                for m in re.finditer(r"FUN_10003ed0\(\(LPCVOID\)\(DAT_(1006090c|1006004c)\s*\+\s*(0x[0-9a-fA-F]+)\),\s*(0x[0-9a-fA-F]+)\)", pc):
                    rva = int(m.group(2), 16)
                    hva = int(m.group(3), 16)
                    tva = 0x10000000 + rva
                    hid = f"rx_{src_fn:08x}_hh_jmp_{tva:08x}"
                    if hid not in rx_seen_ids:
                        rx_seen_ids.add(hid)
                        tfn = containing_func_ranges(hh_ranges, tva)
                        cur.execute(
                            """INSERT INTO binary_hooks
                               (id, source_artifact_id, source_func_va, source_module_label, target_artifact_id,
                                target_va, target_func_va, handler_va, patch_len, hook_kind, status, summary, evidence_id)
                               VALUES (?, 'rbr_rx_dll', ?, 'rbr_rx_hh', 'hedgehog3d_dll', ?, ?, ?, 5, 'inline_jmp', 'verified', ?, ?)""",
                            (hid, src_fn, tva, tfn, hva, f"rbr_rx WriteJmp at HedgeHog3D+0x{rva:x} -> rbr_rx!0x{hva:08x}", ev_id),
                        )
                # WriteNop loops: for (local_8 = 0; local_8 < N; ...) FUN_10004230((LPVOID)(local_8 + 0x...));
                for m in re.finditer(r"<\s*(0x[0-9a-fA-F]+|\d+);[^\n]*\n\s*FUN_10004230\(\(LPVOID\)\(\w+\s*\+\s*(0x[0-9a-fA-F]+)\)\)", pc):
                    nlen = int(m.group(1), 0)
                    tva = int(m.group(2), 16)
                    hid = f"rx_{src_fn:08x}_nop_{tva:08x}"
                    if hid not in rx_seen_ids:
                        rx_seen_ids.add(hid)
                        tfn = containing_func_ranges(rbr_ranges, tva)
                        cur.execute(
                            """INSERT INTO binary_hooks
                               (id, source_artifact_id, source_func_va, source_module_label, target_artifact_id,
                                target_va, target_func_va, patch_len, hook_kind, status, summary, evidence_id)
                               VALUES (?, 'rbr_rx_dll', ?, 'rbr_rx', 'rbr_sse_non4gb', ?, ?, ?, 'code_patch', 'verified', ?, ?)""",
                            (hid, src_fn, tva, tfn, nlen, f"rbr_rx NOP fill ({nlen} bytes) at RBR 0x{tva:08x}", ev_id),
                        )
                # Single-byte WriteNop (0x10004230) and write_u8 (0x10003cf0) and write_u32 (0x10003c40) with immediate RBR VA
                for m in re.finditer(r"FUN_(10004230|10003cf0|10003c40)\(\(LPVOID\)(0x[0-9a-fA-F]+)(?:,\s*([^)]+))?\)", pc):
                    fn_tag, tva = m.group(1), int(m.group(2), 16)
                    val_str = (m.group(3) or "0x90").strip()
                    plen = 4 if fn_tag == "10003c40" else 1
                    sec, _ = pe_section_and_byte(non4_b, tva)
                    kind = "code_patch" if sec == ".text" else "data_patch"
                    hid = f"rx_{src_fn:08x}_{fn_tag}_{tva:08x}"
                    if hid not in rx_seen_ids:
                        rx_seen_ids.add(hid)
                        tfn = containing_func_ranges(rbr_ranges, tva)
                        cur.execute(
                            """INSERT INTO binary_hooks
                               (id, source_artifact_id, source_func_va, source_module_label, target_artifact_id,
                                target_va, target_func_va, patch_len, hook_kind, status, summary, evidence_id)
                               VALUES (?, 'rbr_rx_dll', ?, 'rbr_rx', 'rbr_sse_non4gb', ?, ?, ?, ?, 'verified', ?, ?)""",
                            (hid, src_fn, tva, tfn, plen, kind, f"rbr_rx {kind} len={plen} val={val_str} in {sec} at RBR 0x{tva:08x}", ev_id),
                        )
                # Microsoft Detours API hooks: FUN_1002c370("dll", "api", (char *)FUN_10xxxxxx)
                for m in re.finditer(r'FUN_1002c370\("([^"]+)",\s*"([^"]+)",\s*\(char \*\)FUN_(10[0-9a-f]{6})\)', pc):
                    dll, api, hhex = m.group(1), m.group(2), m.group(3)
                    hva = int(hhex, 16)
                    hid = f"rx_{src_fn:08x}_detour_{api.lower()}"
                    if hid not in rx_seen_ids:
                        rx_seen_ids.add(hid)
                        cur.execute(
                            """INSERT INTO binary_hooks
                               (id, source_artifact_id, source_func_va, source_module_label, target_artifact_id,
                                target_va, handler_va, hook_kind, status, summary, evidence_id)
                               VALUES (?, 'rbr_rx_dll', ?, 'rbr_rx_detours', 'rbr_sse_non4gb', NULL, ?, 'api_detour', 'verified', ?, ?)""",
                            (hid, src_fn, hva, f"DetourAttach {dll}!{api} -> rbr_rx!0x{hva:08x}", ev_id),
                        )

    # 6. Asset census over out/rbr_game/
    loose_counts: Counter[str] = Counter()
    loose_bytes: Counter[str] = Counter()
    loose_sample: dict[str, tuple[str, int]] = {}
    rbz_counts: Counter[str] = Counter()
    rbz_bytes: Counter[str] = Counter()
    rbz_sample: dict[str, tuple[str, int]] = {}

    for p in sorted(GAME_DIR.rglob("*")):
        if not p.is_file():
            continue
        ext = p.suffix.lower() or "<no_ext>"
        sz = p.stat().st_size
        rel = p.relative_to(ROOT).as_posix()
        loose_counts[ext] += 1
        loose_bytes[ext] += sz
        if ext not in loose_sample:
            loose_sample[ext] = (rel, sz)
        if ext == ".rbz":
            with zipfile.ZipFile(p) as zf:
                for info in zf.infolist():
                    if info.is_dir():
                        continue
                    iext = Path(info.filename).suffix.lower() or "<no_ext>"
                    rbz_counts[iext] += 1
                    rbz_bytes[iext] += info.file_size
                    if iext not in rbz_sample:
                        rbz_sample[iext] = (f"{rel}::{info.filename}", info.file_size)

    for container, counts, bmap, smap in [
        ("loose", loose_counts, loose_bytes, loose_sample),
        ("rbz_inner", rbz_counts, rbz_bytes, rbz_sample),
    ]:
        for ext, cnt in sorted(counts.items()):
            fam, sub, rerbr_st = FORMAT_META.get(ext, ("other", "assets_vfs", ""))
            fid = f"{container}:{ext}"
            pstatus = (
                "structurally_parsed"
                if ext
                in (
                    ".rbz",
                    ".ini",
                    ".lsp",
                    ".mat",
                    ".trk",
                    ".col",
                    ".dls",
                    ".fnc",
                    ".lbs",
                    ".lb2",
                    ".sgc",
                    ".sgs",
                    ".sga",
                    ".dds",
                    ".bank",
                    ".dat",
                    ".rpl",
                    ".gho",
                    ".ghc",
                    ".eng",
                    ".x",
                    ".xform",
                    ".ogg",
                    ".wav",
                )
                else "inventoried"
            )
            cur.execute(
                """INSERT INTO asset_formats(id, extension, container, family, file_count, total_bytes, parse_status, subsystem_id, rerbr_status)
                   VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                (
                    fid,
                    ext,
                    container,
                    fam,
                    cnt,
                    bmap[ext],
                    pstatus,
                    sub,
                    sanitize_rerbr_field(rerbr_st, unlock_rerbr=unlock_rerbr),
                ),
            )
            srel, ssz = smap[ext]
            cur.execute(
                "INSERT INTO asset_samples(id, format_id, rel_path, size_bytes) VALUES (?, ?, ?, ?)",
                (f"sample:{fid}", fid, srel, ssz),
            )

    ref_quarantine_dir = (ROOT / "out" / "ref").resolve()

    def _validate_repo_rel_file(rel_path: str, ctx: str) -> Path:
        p_raw = Path(rel_path)
        if p_raw.is_absolute():
            raise RuntimeError(f"Absolute path disallowed in {ctx}: {rel_path}")
        resolved_p = (ROOT / p_raw).resolve()
        if resolved_p == ref_quarantine_dir or ref_quarantine_dir in resolved_p.parents:
            raise RuntimeError(f"Holdout out/ref/ path disallowed in {ctx}: {rel_path}")
        if not resolved_p.is_relative_to(ROOT.resolve()):
            raise RuntimeError(f"Path escapes repository root in {ctx}: {rel_path}")
        return resolved_p

    # 6a. Backfill RAM functions discovered in Ghidra 12.2 headless exports (e.g. vtable-seeded
    # virtual methods absent from older REA bundles) BEFORE applying curated symbols/claims/gaps.
    ghidra_backfilled_fns = graph_triage.backfill_ghidra_functions(cur, ROOT, GHIDRA_EXPORTS_DIR, ensure_revision)

    # 6b. Curated binary symbol enrichment (analysis/knowledge/symbols.jsonl)
    # Applied BEFORE claim_support resolution so resolved_detail records recovered names.
    symbols = load_jsonl(KNOWLEDGE_DIR / "symbols.jsonl")
    seen_sym_keys: set[tuple[str, int]] = set()
    curated_symbols_applied = 0
    for sym in symbols:
        art = sym["artifact_id"]
        raw_va = sym["va"]
        if isinstance(raw_va, bool):
            raise RuntimeError(f"Invalid boolean VA in symbols.jsonl for {art}: {raw_va!r}")
        if isinstance(raw_va, str):
            s_va = raw_va.strip()
            if not s_va.lower().startswith("0x"):
                raise RuntimeError(f"String VA in symbols.jsonl must use '0x...' hex prefix for {art}: {raw_va!r}")
            va = int(s_va, 16)
        elif isinstance(raw_va, int):
            va = raw_va
        else:
            raise RuntimeError(f"Invalid VA type in symbols.jsonl for {art}: {raw_va!r}")
        if va < 0 or va >= (1 << 63):
            raise RuntimeError(f"Out-of-range VA in symbols.jsonl for {art}: {raw_va!r}")
        key = (art, va)
        if key in seen_sym_keys:
            raise RuntimeError(f"Duplicate symbol entry in symbols.jsonl: {art}:0x{va:08x}")
        seen_sym_keys.add(key)

        name = sym["name"].strip()
        if not name:
            raise RuntimeError(f"Empty symbol name in symbols.jsonl for {art}:0x{va:08x}")
        subsystem = sym["subsystem_id"]
        decompile_status = sym.get("decompile_status", "ok")
        coverage_level = sym.get("coverage_level", "L4")
        notes = sym.get("notes", "").strip()
        impl_refs = sym.get("impl_refs") or []
        for ref in impl_refs:
            rel_file = ref.split("::", 1)[0]
            ref_path = _validate_repo_rel_file(rel_file, f"symbols.jsonl impl_refs ({art}:0x{va:08x})")
            if not ref_path.is_file():
                raise RuntimeError(f"Missing impl_ref file in symbols.jsonl for {art}:0x{va:08x}: {rel_file}")
        if impl_refs:
            refs_tag = "impl=[" + ", ".join(impl_refs) + "]"
            notes = f"{notes} | {refs_tag}" if notes else refs_tag

        updated = cur.execute(
            """UPDATE functions
               SET name = ?, subsystem_id = ?, decompile_status = ?, coverage_level = ?, notes = ?
               WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ?""",
            (name, subsystem, decompile_status, coverage_level, notes, art, va),
        ).rowcount
        if updated == 0:
            # Allow inserting curated naked-trampoline hook handlers that Ghidra missed as formal
            # procedures ONLY when the exact (artifact_id, handler_va) exists in binary_hooks.
            is_hook_handler = cur.execute(
                "SELECT 1 FROM binary_hooks WHERE source_artifact_id = ? AND handler_va = ? LIMIT 1",
                (art, va),
            ).fetchone()
            rev_row = cur.execute(
                "SELECT id FROM analysis_revisions WHERE artifact_id = ? ORDER BY rowid DESC LIMIT 1",
                (art,),
            ).fetchone()
            if is_hook_handler and rev_row:
                cur.execute(
                    """INSERT INTO functions
                       (artifact_id, revision_id, address_space, entry_va, name, classification,
                        subsystem_id, decompile_status, coverage_level, notes)
                       VALUES (?, ?, 'ram', ?, ?, 'thunk', ?, ?, ?, ?)""",
                    (art, rev_row[0], va, name, subsystem, decompile_status, coverage_level, notes),
                )
            else:
                raise RuntimeError(f"Symbol in symbols.jsonl not found in functions table: {art}:0x{va:08x}")
        curated_symbols_applied += 1

    # 7. Curated claims + support resolution (F8) + dependencies (F9)
    def resolve_support(fact_kind: str, fact_key: str) -> tuple[int, str]:
        if fact_kind == "function":
            art, va_hex = fact_key.split(":", 1)
            row = cur.execute(
                "SELECT name, decompile_status FROM functions WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ?",
                (art, int(va_hex, 16)),
            ).fetchone()
            return (1, f"{row[0]} (decompile={row[1]})") if row else (0, "function not found")
        if fact_kind == "pe_export":
            art, sym = fact_key.split(":", 1)
            row = cur.execute(
                "SELECT va_hex FROM pe_exports WHERE artifact_id = ? AND symbol_name = ?",
                (art, sym),
            ).fetchone()
            return (1, f"va={row[0]}") if row else (0, "export not found")
        if fact_kind == "pe_import":
            art, rest = fact_key.split(":", 1)
            dll, sym = rest.split("!", 1)
            row = cur.execute(
                "SELECT iat_hex FROM pe_imports WHERE artifact_id = ? AND lower(dll_name) = lower(?) AND symbol_name = ?",
                (art, dll, sym),
            ).fetchone()
            return (1, f"iat={row[0]}") if row else (0, "import not found")
        if fact_kind == "binary_hook":
            row = cur.execute("SELECT hook_kind, summary FROM binary_hooks WHERE id = ?", (fact_key,)).fetchone()
            return (1, f"{row[0]}: {row[1]}") if row else (0, "binary_hook not found")
        if fact_kind == "asset_format":
            row = cur.execute("SELECT file_count, total_bytes FROM asset_formats WHERE id = ?", (fact_key,)).fetchone()
            return (1, f"count={row[0]} bytes={row[1]}") if row else (0, "asset_format not found")
        if fact_kind == "evidence":
            row = cur.execute("SELECT operation FROM evidence WHERE id = ?", (fact_key,)).fetchone()
            return (1, f"op={row[0]}") if row else (0, "evidence not found")
        if fact_kind == "file":
            p = _validate_repo_rel_file(fact_key, "claim_support(file)")
            return (1, f"size={p.stat().st_size}") if p.is_file() else (0, "file missing")
        if fact_kind == "string":
            art, va_hex = fact_key.split(":", 1)
            row = cur.execute("SELECT value FROM strings WHERE artifact_id = ? AND va = ?", (art, int(va_hex, 16))).fetchone()
            return (1, row[0][:80]) if row else (0, "string not found")
        return (0, f"unsupported fact_kind {fact_kind}")

    claims = load_jsonl(KNOWLEDGE_DIR / "claims.jsonl")
    for c in claims:
        cur.execute(
            """INSERT INTO claims(id, subsystem_id, status, statement, prediction, rerbr_comparison, limitations)
               VALUES (?, ?, ?, ?, ?, ?, ?)""",
            (
                c["id"],
                c["subsystem_id"],
                c["status"],
                c["statement"],
                c.get("prediction", ""),
                sanitize_rerbr_field(c.get("rerbr_comparison", ""), unlock_rerbr=unlock_rerbr),
                c.get("limitations", ""),
            ),
        )
        for subj in c.get("subjects") or []:
            raw_sva = subj.get("va")
            if raw_sva is None:
                sva_int = 0
            elif isinstance(raw_sva, bool):
                raise RuntimeError(f"claims.jsonl {c['id']}: invalid boolean subject VA {raw_sva!r}")
            elif isinstance(raw_sva, str) and raw_sva.strip().lower().startswith("0x"):
                sva_int = int(raw_sva.strip(), 16)
            elif isinstance(raw_sva, int):
                sva_int = raw_sva
            else:
                raise RuntimeError(f"claims.jsonl {c['id']}: invalid subject VA {raw_sva!r}")
            cur.execute(
                "INSERT INTO claim_subjects(claim_id, artifact_id, va, role) VALUES (?, ?, ?, ?)",
                (c["id"], subj["artifact_id"], sva_int, subj.get("role", "subject")),
            )
            apply_claim_subject_coverage(cur, c, subj, seen_sym_keys)
        for sup in c.get("rests_on") or []:
            ok, detail = resolve_support(sup["fact_kind"], sup["fact_key"])
            cur.execute(
                """INSERT INTO claim_support(claim_id, fact_kind, fact_key, role, resolved, resolved_detail)
                   VALUES (?, ?, ?, ?, ?, ?)""",
                (c["id"], sup["fact_kind"], sup["fact_key"], sup["role"], ok, detail),
            )
    for c in claims:
        for dep in c.get("depends_on") or []:
            cur.execute(
                "INSERT INTO claim_dependencies(claim_id, depends_on_id, dep_kind) VALUES (?, ?, ?)",
                (c["id"], dep["id"], dep["kind"]),
            )

    # 8. Curated gaps
    gaps = load_jsonl(KNOWLEDGE_DIR / "gaps.jsonl")
    for g in gaps:
        cur.execute(
            "INSERT INTO gaps(id, status, impact, title, description, next_check, rerbr_notes) VALUES (?, ?, ?, ?, ?, ?, ?)",
            (
                g["id"],
                g["status"],
                g["impact"],
                g["title"],
                g["description"],
                g["next_check"],
                sanitize_rerbr_field(g.get("rerbr_notes", ""), unlock_rerbr=unlock_rerbr),
            ),
        )
        for sub in g.get("subsystems") or []:
            cur.execute("INSERT INTO gap_subsystems(gap_id, subsystem_id) VALUES (?, ?)", (g["id"], sub))
        for ga in g.get("artifacts") or []:
            va = ga.get("va") or 0
            cur.execute("INSERT INTO gap_artifacts(gap_id, artifact_id, va) VALUES (?, ?, ?)", (g["id"], ga["artifact_id"], va))
            apply_gap_artifact_coverage(cur, ga["artifact_id"], va, g["status"])

    # 8b. Schema v2: Ingest Ghidra 12.2 headless exports, PE MSVC RTTI/vtables, and non-destructive triage
    ghidra_stats = graph_triage.ingest_ghidra_and_triage(cur, ROOT, GHIDRA_EXPORTS_DIR, ensure_revision)

    # 8c. Curated Stage 1 semantic dispositions (analysis/knowledge/triage_dispositions.jsonl)
    dispositions_raw = load_jsonl(KNOWLEDGE_DIR / "triage_dispositions.jsonl")
    triage_dispositions_applied = load_triage_dispositions(cur, dispositions_raw)

    # 9. Load ontology + enforce completeness (F4)
    ont = load_jsonl(KNOWLEDGE_DIR / "ontology.jsonl")
    for row in ont:
        if row["record_type"] == "table":
            cur.execute(
                "INSERT INTO ontology_tables(table_name, layer, grain, primary_key_desc, meaning, caveats) VALUES (?, ?, ?, ?, ?, ?)",
                (row["table_name"], row["layer"], row["grain"], row["primary_key_desc"], row["meaning"], row.get("caveats", "")),
            )
        elif row["record_type"] == "edge":
            cur.execute(
                "INSERT INTO ontology_edge_kinds(table_name, edge_kind, source_desc, target_desc, meaning) VALUES (?, ?, ?, ?, ?)",
                (row["table_name"], row["edge_kind"], row["source_desc"], row["target_desc"], row["meaning"]),
            )

    # Update ontology_edge_kinds row counts and verify every present edge kind is documented
    for tbl, col in [("call_edges", "edge_kind"), ("binary_hooks", "hook_kind"), ("claim_dependencies", "dep_kind")]:
        for kind_val, cnt in cur.execute(f"SELECT {col}, COUNT(*) FROM {tbl} GROUP BY {col}").fetchall():
            updated = cur.execute(
                "UPDATE ontology_edge_kinds SET row_count = ? WHERE table_name = ? AND edge_kind = ?",
                (cnt, tbl, kind_val),
            ).rowcount
            if updated == 0:
                raise RuntimeError(f"Undocumented edge kind in ontology: {tbl}.{kind_val}")

    # Verify every user table & view (excluding SQLite internal FTS shadow tables) is documented in ontology_tables
    documented = {r[0] for r in cur.execute("SELECT table_name FROM ontology_tables")}
    actual = {
        r[0]
        for r in cur.execute("SELECT name FROM sqlite_master WHERE type IN ('table', 'view')")
        if not r[0].startswith("sqlite_") and not r[0].startswith("knowledge_fts_")
    }
    missing_ont = sorted(actual - documented)
    if missing_ont:
        raise RuntimeError(f"Undocumented tables/views missing from ontology.jsonl: {missing_ont}")
    stale_ont = sorted(documented - actual)
    if stale_ont:
        raise RuntimeError(f"Stale tables/views in ontology.jsonl absent from schema: {stale_ont}")

    # 10. Populate FTS5 search index (F5)
    populate_knowledge_fts(cur, unlock_rerbr=unlock_rerbr)

    # 11. Integrity checks + ANALYZE (F1)
    fk_errors = cur.execute("PRAGMA foreign_key_check;").fetchall()
    if fk_errors:
        raise RuntimeError(f"Foreign key violations: {fk_errors[:5]}")
    ic = cur.execute("PRAGMA integrity_check;").fetchone()
    if ic != ("ok",):
        raise RuntimeError(f"SQLite integrity_check failed: {ic}")

    conn.commit()
    conn.execute("ANALYZE;")
    conn.commit()
    conn.close()

    os.replace(TMP_DB_PATH, DB_PATH)

    # Print verification report
    vconn = sqlite3.connect(f"{DB_PATH.resolve().as_uri()}?mode=ro", uri=True)
    vconn.execute("PRAGMA query_only = ON;")
    print(f"Built {DB_PATH} ({DB_PATH.stat().st_size / 1e6:.2f} MB)")
    for tbl in [
        "artifacts", "analysis_revisions", "evidence", "segments", "functions", "pe_imports",
        "pe_exports", "strings", "call_edges", "binary_hooks", "static_lib_bands",
        "rtti_classes", "vtable_slots", "class_ctors", "func_strings", "func_imports",
        "function_triage", "call_islands", "triage_dispositions", "asset_formats", "claims", "claim_support",
        "gaps", "ontology_tables", "ontology_edge_kinds",
    ]:
        cnt = vconn.execute(f"SELECT COUNT(*) FROM {tbl}").fetchone()[0]
        print(f"  {tbl:22} {cnt:>7}")
    if ghidra_stats["exports_loaded"] > 0:
        print("\nCore engine summary (v_core_engine_summary, in_scope_game):")
        for row in vconn.execute("SELECT artifact_id, core_fns, core_kb, substantive_fns_gt128, l34_fns, l34_kb, l34_pct_kb FROM v_core_engine_summary ORDER BY artifact_id"):
            print(f"  {row[0]:20} fns={row[1]:>5}  kb={row[2]:>6.1f}  >128B={row[3]:>4}  L3/L4={row[4]:>3} ({row[5]:>5.1f} KB / {row[6]:>4.1f}%)")
        cc = vconn.execute(
            """SELECT
                   SUM(CASE WHEN effective_verdict = 'ported_verified' THEN body_bytes ELSE 0 END),
                   SUM(CASE WHEN effective_verdict = 'ported_unlogged' THEN body_bytes ELSE 0 END),
                   SUM(CASE WHEN effective_verdict = 'missing_consequential' THEN body_bytes ELSE 0 END),
                   SUM(CASE WHEN effective_verdict = 'plumbing_irrelevant' THEN body_bytes ELSE 0 END),
                   SUM(CASE WHEN effective_verdict = 'out_of_scope' THEN body_bytes ELSE 0 END),
                   SUM(CASE WHEN effective_verdict = 'undecided' THEN body_bytes ELSE 0 END),
                   SUM(CASE WHEN effective_verdict = 'undecided' AND body_bytes > 128 THEN 1 ELSE 0 END),
                   SUM(CASE WHEN effective_verdict = 'undecided' AND body_bytes > 128 THEN body_bytes ELSE 0 END),
                   SUM(body_bytes)
               FROM v_function_effective_verdict"""
        ).fetchone()
        if cc and cc[8]:
            ver_b, unlog_b, miss_b, plumb_b, oos_b, undec_b, undec_gt128_fns, undec_gt128_b, tot_b = cc
            decided_pct = 100.0 * (tot_b - undec_b) / tot_b
            conseq_den = ver_b + unlog_b + miss_b
            min_den = conseq_den + undec_b
            conseq_dec = f"{100.0 * (ver_b + unlog_b) / conseq_den:.1f}%" if conseq_den > 0 else "n/a"
            conseq_min = f"{100.0 * (ver_b + unlog_b) / min_den:.1f}%" if min_den > 0 else "n/a"
            conseq_max = f"{100.0 * (ver_b + unlog_b + undec_b) / min_den:.1f}%" if min_den > 0 else "n/a"
            print(
                f"  Consequential triage (in_scope_game + unclassified_app = {tot_b / 1024.0:.1f} KB): "
                f"verified={ver_b / 1024.0:.1f}KB unlogged={unlog_b / 1024.0:.1f}KB missing={miss_b / 1024.0:.1f}KB "
                f"plumbing={plumb_b / 1024.0:.1f}KB oos={oos_b / 1024.0:.1f}KB undecided={undec_b / 1024.0:.1f}KB "
                f"(>128B: {undec_gt128_fns} fns / {undec_gt128_b / 1024.0:.1f}KB) "
                f"| decided={decided_pct:.1f}% decided_rate={conseq_dec} conseq_bounds=[{conseq_min}..{conseq_max}]"
            )
        frontier_cnt = vconn.execute("SELECT COUNT(*) FROM v_l34_frontier").fetchone()[0]
        dec_1hop_cnt = vconn.execute("SELECT COUNT(*) FROM v_decided_frontier WHERE body_bytes > 128").fetchone()[0]
        ngp_unmapped_cnt = vconn.execute("SELECT COUNT(*) FROM v_unmapped_ngp_targets WHERE triage_bucket = 'in_scope_game'").fetchone()[0]
        rtti_uncov_cnt = vconn.execute("SELECT COUNT(*) FROM v_uncovered_rtti_classes").fetchone()[0]
        print(f"  Gap queues: v_l34_frontier={frontier_cnt}, v_decided_frontier(>128B)={dec_1hop_cnt}, v_unmapped_ngp_targets(core)={ngp_unmapped_cnt}, v_uncovered_rtti_classes={rtti_uncov_cnt}")
    print("\nFunctions per binary (ram vs external):")
    for row in vconn.execute("SELECT artifact_id, address_space, COUNT(*) FROM functions GROUP BY artifact_id, address_space ORDER BY artifact_id, address_space"):
        print(f"  {row[0]:20} {row[1]:10} {row[2]:>7}")
    print("\nBinary hooks summary:")
    for row in vconn.execute("SELECT source_artifact_id, target_artifact_id, hook_kind, COUNT(*), COUNT(DISTINCT target_va), COUNT(DISTINCT target_func_va) FROM binary_hooks GROUP BY 1,2,3 ORDER BY 1,2,3"):
        print(f"  {row[0]:16} -> {row[1]:16} {row[2]:18} rows={row[3]:>5} uniq_va={row[4]:>5} uniq_fn={row[5]:>4}")
    unresolved = vconn.execute("SELECT COUNT(*) FROM v_unresolved_claim_support").fetchone()[0]
    print(f"\nCurated symbols applied: {curated_symbols_applied}")
    print(f"Triage dispositions applied: {triage_dispositions_applied}")
    print(f"Unresolved claim_support links: {unresolved}")
    stat1 = vconn.execute("SELECT COUNT(*) FROM sqlite_stat1").fetchone()[0]
    print(f"sqlite_stat1 rows (ANALYZE): {stat1}")
    vconn.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
