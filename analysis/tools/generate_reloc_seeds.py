#!/usr/bin/env python3
"""Generate per-binary function-entry seed lists for headless Ghidra re-export.

Combines five deterministic, read-only sources per binary:
  1. Existing indexed entry VAs from `out/ghidra_exports/<artifact>.json`
     (guarantees zero lost functions across re-exports).
  2. MSVC RTTI `vtable_slots` from `analysis/recovery/index.sqlite`.
  3. Curated verified unindexed VAs (`kind in {'func', 'callback'}`) from
     `analysis/knowledge/ghidra_seed_vas.txt` (explicitly skipping `jtab`/`internal`).
  4. PE `.reloc`-filtered executable pointers (`IMAGE_REL_BASED_HIGHLOW` for x86,
     `IMAGE_REL_BASED_DIR64` for x64) that pass strict anti-noise filters:
       - Rejects jump-table data addresses (targets that are themselves reloc sites).
       - Rejects jump-table case slots (contiguous 4-byte `.text` reloc arrays).
       - Rejects switch byte/word index tables (`0F B6/B7/BE/BF` movzx/movsx).
       - Rejects MSVC C++ EH3 `catch` continuations (`B8 <imm32> C3`),
         SEH frame setups (`68 <imm32> 64 A1 00 00 00 00` / `64 FF 35`),
         `__ehhandler` stubs (`B8 <imm32> E9`), unwind `push 0; push 0; call`
         (`6A 00 6A 00 E8`), and SEH `__except` handlers (`33 C0 40 C3` / `8B 65 E8`).
       - Requires entry alignment/padding (`va % 16 == 0`, or preceded by `0xCC`/`0x90`/`0xC3`/`0xC2 xx xx`),
         or an explicit `.rdata` C++ `this`-adjuster / IAT thunk (`83 E9 xx E9`, `2B 49 FC E9`,
         `48 83 E9 xx E9`, `48 63 41 FC`, `FF 25`).
  5. NGP `binary_hooks` targets (`hook_kind in {'exe_ref', 'code_patch', 'inline_jmp'}`)
     in executable sections that pass alignment/padding, non-padding-byte, non-jtab,
     and non-EH filters (catches NGP-called out-of-line helpers with 0 vanilla callers).

Read-only with respect to all game binaries; writes seed text files only under `--out-dir`
(e.g. `out/tmp/reloc_seeds/`).
"""

from __future__ import annotations

import argparse
import bisect
import json
import sqlite3
import struct
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DB = ROOT / "analysis" / "recovery" / "index.sqlite"
DEFAULT_EXPORTS = ROOT / "out" / "ghidra_exports"
DEFAULT_CURATED_SEEDS = ROOT / "analysis" / "knowledge" / "ghidra_seed_vas.txt"

CORE_BINARIES: dict[str, str] = {
    "rbr_sse_non4gb": "out/rbr_binaries/vanilla/RichardBurnsRally_SSE.exe",
    "hedgehog3d_dll": "out/rbr_game/HedgeHog3D.dll",
    "locomotion_dll": "out/rbr_game/LocoMotion.dll",
    "ngp_dll": "out/rbr_game/Plugins/NGP.dll",
    "rbr_rx_dll": "out/rbr_game/Plugins/rbr_rx.dll",
    "ngpfmod_daemon_x64": "out/rbr_game/Plugins/NGP/bin/x64/NgpFmodDaemon.exe",
}


@dataclass(frozen=True)
class PeSection:
    name: str
    v_rva: int
    v_size: int
    raw_ptr: int
    raw_size: int
    chars: int

    @property
    def is_exec(self) -> bool:
        return bool(self.chars & 0x20000000)

    @property
    def mapped_size(self) -> int:
        return min(self.v_size, self.raw_size) if self.v_size and self.raw_size else max(self.v_size, self.raw_size)


@dataclass(frozen=True)
class PeInfo:
    data: bytes
    is64: bool
    image_base: int
    sections: tuple[PeSection, ...]
    exc_dir: tuple[int, int]
    reloc_dir: tuple[int, int]

    def rva_to_off(self, rva: int) -> int | None:
        for sec in self.sections:
            if sec.v_rva <= rva < sec.v_rva + max(sec.v_size, sec.raw_size):
                off = sec.raw_ptr + (rva - sec.v_rva)
                if off < sec.raw_ptr + sec.raw_size:
                    return off
        return None

    def va_to_off(self, va: int) -> int | None:
        if va < self.image_base:
            return None
        return self.rva_to_off(va - self.image_base)

    def is_exec_va(self, va: int) -> bool:
        if va < self.image_base:
            return False
        rva = va - self.image_base
        return any(sec.is_exec and sec.v_rva <= rva < sec.v_rva + sec.mapped_size for sec in self.sections)

    def section_name_for_rva(self, rva: int) -> str:
        for sec in self.sections:
            if sec.v_rva <= rva < sec.v_rva + max(sec.v_size, sec.raw_size):
                return sec.name
        return "?"


def parse_pe_bytes(data: bytes) -> PeInfo:
    if len(data) < 0x40 or data[:2] != b"MZ":
        raise ValueError("Not a PE file (missing MZ header)")
    pe_off = struct.unpack_from("<I", data, 0x3C)[0]
    if pe_off + 24 > len(data) or data[pe_off : pe_off + 4] != b"PE\0\0":
        raise ValueError("Not a PE file (missing PE\\0\\0 signature)")
    _machine, nsec, _ts, _sym, _nsym, opt_sz, _chars = struct.unpack_from("<HHIIIHH", data, pe_off + 4)
    opt_off = pe_off + 24
    magic = struct.unpack_from("<H", data, opt_off)[0]
    if magic == 0x20B:
        is64 = True
        img_base = struct.unpack_from("<Q", data, opt_off + 24)[0]
        dd_off = opt_off + 112
    elif magic == 0x10B:
        is64 = False
        img_base = struct.unpack_from("<I", data, opt_off + 28)[0]
        dd_off = opt_off + 96
    else:
        raise ValueError(f"Unsupported PE optional header magic 0x{magic:x}")

    exc_dir = struct.unpack_from("<II", data, dd_off + 3 * 8)
    reloc_dir = struct.unpack_from("<II", data, dd_off + 5 * 8)
    sec_off = opt_off + opt_sz
    sections: list[PeSection] = []
    for i in range(nsec):
        off = sec_off + i * 40
        name = data[off : off + 8].rstrip(b"\0").decode("ascii", "replace")
        vsz, vrva, rsz, rptr, _, _, _, _, schars = struct.unpack_from("<IIIIIIHHI", data, off + 8)
        sections.append(PeSection(name=name, v_rva=vrva, v_size=vsz, raw_ptr=rptr, raw_size=rsz, chars=schars))
    return PeInfo(
        data=data,
        is64=is64,
        image_base=img_base,
        sections=tuple(sections),
        exc_dir=exc_dir,
        reloc_dir=reloc_dir,
    )


def _is_entry_aligned_or_padded(data: bytes, toff: int, va: int) -> bool:
    if (va & 0xF) == 0:
        return True
    prev_b = data[toff - 1] if toff >= 1 else 0
    if prev_b in (0xCC, 0x90, 0xC3):
        return True
    prev3_b = data[toff - 3] if toff >= 3 else 0
    return prev3_b == 0xC2


def _is_explicit_rdata_thunk(tbytes: bytes, is64: bool) -> bool:
    """Allow unaligned `.rdata` C++ `this`-adjuster and IAT jump thunks."""
    if is64:
        return (
            tbytes[:3] == b"\x48\x83\xe9"  # sub rcx, imm8; jmp ...
            or tbytes[:4] == b"\x48\x63\x41\xfc"  # movsxd rax, [rcx-4]; sub rcx, rax; jmp ...
            or tbytes[:2] == b"\xff\x25"  # jmp qword ptr [rip+...]
        )
    return (
        (tbytes[:2] == b"\x83\xe9" and len(tbytes) >= 4 and tbytes[3] == 0xE9)  # sub ecx, imm8; jmp
        or (tbytes[:3] == b"\x2b\x49\xfc" and len(tbytes) >= 4 and tbytes[3] == 0xE9)  # sub ecx, [ecx-4]; jmp
        or tbytes[:2] == b"\xff\x25"  # jmp dword ptr [...]
    )


def _is_eh_or_seh_target(tbytes: bytes, is64: bool) -> bool:
    """Reject compiler-generated SEH/EH3 stubs that should never be seeded as user code."""
    if is64:
        return False
    # __ehhandler$...: mov eax, offset FuncInfo; jmp __CxxFrameHandler
    if len(tbytes) >= 6 and tbytes[0] == 0xB8 and tbytes[5] == 0xE9:
        return True
    # EH3 unwind thunk: push 0; push 0; call ...
    if tbytes[:5] == b"\x6a\x00\x6a\x00\xe8":
        return True
    # SEH __except(EXCEPTION_EXECUTE_HANDLER): xor eax, eax; inc eax; ret; mov esp, [ebp-0x18]
    if tbytes[:7] == b"\x33\xc0\x40\xc3\x8b\x65\xe8":
        return True
    # SEH __except handler body: mov esp, [ebp-0x18]
    if tbytes[:3] == b"\x8b\x65\xe8":
        return True
    return False


def _is_valid_x86_code_ptr_ref(
    data: bytes, src_off: int, src_va: int, reloc_src_vas: set[int]
) -> bool:
    """Return True if an x86-32 `.text` relocation encodes a function-pointer immediate (not a switch/EH ref)."""
    # Contiguous 4-byte pointer array inside `.text` -> switch jump-table slot.
    if (src_va & 3) == 0 and (((src_va - 4) in reloc_src_vas) or ((src_va + 4) in reloc_src_vas)):
        return False
    if src_off < 4 or src_off + 4 > len(data):
        return False
    b1 = data[src_off - 1]
    b2 = data[src_off - 2]
    b3 = data[src_off - 3]
    b4 = data[src_off - 4]
    after = data[src_off + 4 : src_off + 10]

    # Switch byte/word index tables: movzx/movsx reg, [reg + disp32] or [sib + disp32]
    if (b3 == 0x0F and b2 in (0xB6, 0xB7, 0xBE, 0xBF)) or (b4 == 0x0F and b3 in (0xB6, 0xB7, 0xBE, 0xBF)):
        return False
    # MSVC C++ EH3 catch continuation: mov eax, <cont_label>; ret
    if b1 == 0xB8 and after[:1] == b"\xc3":
        return False
    # SEH frame installation: push <ehhandler>; mov eax, fs:[0] / push fs:[0]
    if b1 == 0x68 and (after[:6] == b"\x64\xa1\x00\x00\x00\x00" or after[:3] == b"\x64\xff\x35"):
        return False

    # Accept immediate function pointer pushes (`push imm32`), immediate stores (`mov [mem], imm32`),
    # and immediate register loads (`mov reg, imm32`, excluding catch continuations above).
    if b1 == 0x68:
        return True
    if 0xB8 <= b1 <= 0xBF:
        return True
    if (
        (b2 == 0xC7 and (b1 & 0xF8) == 0x00)
        or (b3 == 0xC7 and (b2 & 0xF8) == 0x40)
        or (b4 == 0xC7 and b3 == 0x44)
        or (src_off >= 6 and data[src_off - 6] == 0xC7 and (data[src_off - 5] == 0x05 or (data[src_off - 5] & 0xF8) == 0x80))
        or (src_off >= 7 and data[src_off - 7] == 0xC7 and data[src_off - 6] == 0x84)
    ):
        return True
    return False


def extract_reloc_filtered_seeds(
    pe: PeInfo,
    covered_ranges: list[tuple[int, int]] | None = None,
) -> tuple[set[int], dict[str, int]]:
    """Extract high-precision unindexed function-entry candidate VAs from PE `.reloc`."""
    stats = {
        "reloc_exec_total": 0,
        "skipped_covered": 0,
        "skipped_jtab_data": 0,
        "skipped_eh_target": 0,
        "skipped_ref_filter": 0,
        "skipped_unaligned": 0,
        "accepted": 0,
    }
    rel_rva, rel_sz = pe.reloc_dir
    if not rel_rva or not rel_sz:
        return set(), stats
    ro = pe.rva_to_off(rel_rva)
    if ro is None:
        return set(), stats

    merged: list[tuple[int, int]] = []
    if covered_ranges:
        for s, e in sorted(covered_ranges):
            if merged and s <= merged[-1][1]:
                merged[-1] = (merged[-1][0], max(merged[-1][1], e))
            else:
                merged.append((s, e))
    starts = [s for s, _ in merged]

    def is_covered(va: int) -> bool:
        if not starts:
            return False
        i = bisect.bisect_right(starts, va) - 1
        return i >= 0 and va < merged[i][1]

    reloc_src_vas: set[int] = set()
    reloc_by_target: dict[int, list[tuple[int, str, int]]] = {}
    ptr_fmt = "<Q" if pe.is64 else "<I"
    ptr_size = 8 if pe.is64 else 4
    want_type = 10 if pe.is64 else 3

    pos = ro
    end = min(len(pe.data), ro + rel_sz)
    while pos + 8 <= end:
        page_rva, blk_sz = struct.unpack_from("<II", pe.data, pos)
        if blk_sz < 8 or pos + blk_sz > end:
            break
        n_ent = (blk_sz - 8) // 2
        for j in range(n_ent):
            ent = struct.unpack_from("<H", pe.data, pos + 8 + j * 2)[0]
            if (ent >> 12) != want_type:
                continue
            src_rva = page_rva + (ent & 0xFFF)
            src_off = pe.rva_to_off(src_rva)
            if src_off is None or src_off + ptr_size > len(pe.data):
                continue
            src_va = pe.image_base + src_rva
            reloc_src_vas.add(src_va)
            val = struct.unpack_from(ptr_fmt, pe.data, src_off)[0]
            if pe.is_exec_va(val):
                sec_name = pe.section_name_for_rva(src_rva)
                reloc_by_target.setdefault(val, []).append((src_va, sec_name, src_off))
        pos += blk_sz

    stats["reloc_exec_total"] = len(reloc_by_target)
    accepted: set[int] = set()
    for val, refs in reloc_by_target.items():
        if is_covered(val):
            stats["skipped_covered"] += 1
            continue
        if val in reloc_src_vas:
            stats["skipped_jtab_data"] += 1
            continue
        toff = pe.va_to_off(val)
        if toff is None or toff + 8 > len(pe.data):
            continue
        tbytes = pe.data[toff : toff + 12]
        if _is_eh_or_seh_target(tbytes, pe.is64):
            stats["skipped_eh_target"] += 1
            continue

        has_data_ref = False
        has_valid_code_ref = False
        for src_va, sec_name, src_off in refs:
            if sec_name != ".text":
                has_data_ref = True
            elif pe.is64:
                has_valid_code_ref = True
            elif _is_valid_x86_code_ptr_ref(pe.data, src_off, src_va, reloc_src_vas):
                has_valid_code_ref = True

        if not has_data_ref and not has_valid_code_ref:
            stats["skipped_ref_filter"] += 1
            continue

        if _is_entry_aligned_or_padded(pe.data, toff, val) or (
            has_data_ref and _is_explicit_rdata_thunk(tbytes, pe.is64)
        ):
            accepted.add(val)
        else:
            stats["skipped_unaligned"] += 1

    stats["accepted"] = len(accepted)
    return accepted, stats


def _collect_reloc_src_vas(pe: PeInfo) -> set[int]:
    """Return all relocated source VAs in the PE `.reloc` directory."""
    rel_rva, rel_sz = pe.reloc_dir
    if not rel_rva or not rel_sz:
        return set()
    ro = pe.rva_to_off(rel_rva)
    if ro is None:
        return set()
    ptr_size = 8 if pe.is64 else 4
    want_type = 10 if pe.is64 else 3
    out: set[int] = set()
    pos = ro
    end = min(len(pe.data), ro + rel_sz)
    while pos + 8 <= end:
        page_rva, blk_sz = struct.unpack_from("<II", pe.data, pos)
        if blk_sz < 8 or pos + blk_sz > end:
            break
        n_ent = (blk_sz - 8) // 2
        for j in range(n_ent):
            ent = struct.unpack_from("<H", pe.data, pos + 8 + j * 2)[0]
            if (ent >> 12) != want_type:
                continue
            src_rva = page_rva + (ent & 0xFFF)
            src_off = pe.rva_to_off(src_rva)
            if src_off is None or src_off + ptr_size > len(pe.data):
                continue
            out.add(pe.image_base + src_rva)
        pos += blk_sz
    return out


def extract_binary_hook_seeds(
    pe: PeInfo,
    candidate_vas: set[int],
    covered_ranges: list[tuple[int, int]] | None = None,
    reloc_src_vas: set[int] | None = None,
) -> set[int]:
    """Filter executable `binary_hooks` target VAs down to clean unindexed function entries."""
    merged: list[tuple[int, int]] = []
    if covered_ranges:
        for s, e in sorted(covered_ranges):
            if merged and s <= merged[-1][1]:
                merged[-1] = (merged[-1][0], max(merged[-1][1], e))
            else:
                merged.append((s, e))
    starts = [s for s, _ in merged]

    def is_covered(va: int) -> bool:
        if not starts:
            return False
        i = bisect.bisect_right(starts, va) - 1
        return i >= 0 and va < merged[i][1]

    if reloc_src_vas is None:
        reloc_src_vas = _collect_reloc_src_vas(pe)

    accepted: set[int] = set()
    for va in candidate_vas:
        if not pe.is_exec_va(va) or is_covered(va) or va in reloc_src_vas:
            continue
        toff = pe.va_to_off(va)
        if toff is None or toff + 4 > len(pe.data):
            continue
        if pe.data[toff] in (0x00, 0xCC, 0x90):
            continue
        if not _is_entry_aligned_or_padded(pe.data, toff, va):
            continue
        tbytes = pe.data[toff : toff + 12]
        if _is_eh_or_seh_target(tbytes, pe.is64):
            continue
        accepted.add(va)
    return accepted


def load_curated_seed_vas(path: Path) -> dict[str, set[int]]:
    """Load non-`jtab`/non-`internal` curated seed VAs from `ghidra_seed_vas.txt` grouped by artifact_id."""
    out: dict[str, set[int]] = {}
    if not path.is_file():
        return out
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.split("#", 1)[0].strip()
        if not s:
            continue
        parts = s.split()
        if len(parts) < 3:
            continue
        art, va_s, kind = parts[0], parts[1], parts[2]
        if kind in {"jtab", "internal"}:
            continue
        out.setdefault(art, set()).add(int(va_s, 16))
    return out


def generate_seeds_for_artifact(
    artifact_id: str,
    pe_path: Path,
    db_path: Path,
    exports_dir: Path,
    curated_seeds_path: Path,
) -> tuple[list[int], dict[str, int]]:
    pe = parse_pe_bytes(pe_path.read_bytes())

    existing_vas: set[int] = set()
    exp_file = exports_dir / f"{artifact_id}.json"
    if exp_file.is_file():
        raw = json.loads(exp_file.read_text(encoding="utf-8"))
        for fn in raw.get("functions", []):
            if fn.get("space", "ram") == "ram":
                v = fn.get("va")
                if v is None:
                    v = fn.get("entry")
                if isinstance(v, str):
                    existing_vas.add(int(v, 16))
                elif isinstance(v, int):
                    existing_vas.add(v)

    vtable_vas: set[int] = set()
    hook_candidate_vas: set[int] = set()
    covered_ranges: list[tuple[int, int]] = []
    if db_path.is_file():
        conn = sqlite3.connect(db_path)
        try:
            for (va,) in conn.execute(
                "SELECT DISTINCT func_va FROM vtable_slots WHERE artifact_id=?", (artifact_id,)
            ):
                if pe.is_exec_va(int(va)):
                    vtable_vas.add(int(va))
            for (va,) in conn.execute(
                "SELECT DISTINCT target_va FROM binary_hooks "
                "WHERE target_artifact_id=? AND hook_kind IN ('exe_ref', 'code_patch', 'inline_jmp') "
                "AND target_va IS NOT NULL",
                (artifact_id,),
            ):
                hook_candidate_vas.add(int(va))
            for s, e in conn.execute(
                "SELECT start_va, end_va FROM function_ranges WHERE artifact_id=?", (artifact_id,)
            ):
                covered_ranges.append((int(s), int(e)))
        finally:
            conn.close()

    curated_map = load_curated_seed_vas(curated_seeds_path)
    curated_vas = {va for va in curated_map.get(artifact_id, set()) if pe.is_exec_va(va)}

    reloc_vas, reloc_stats = extract_reloc_filtered_seeds(pe, covered_ranges=covered_ranges)
    hook_vas = extract_binary_hook_seeds(pe, hook_candidate_vas, covered_ranges=covered_ranges)

    # Order: existing + vtable + curated + reloc + binary_hooks (all sorted ascending, deduped)
    combined = sorted(existing_vas | vtable_vas | curated_vas | reloc_vas | hook_vas)
    new_only = (vtable_vas | curated_vas | reloc_vas | hook_vas) - existing_vas
    summary = {
        "existing_vas": len(existing_vas),
        "vtable_vas": len(vtable_vas),
        "curated_vas": len(curated_vas),
        "reloc_new_vas": len(reloc_vas),
        "hooks_new_vas": len(hook_vas),
        "total_new_candidates": len(new_only),
        "total_seeds": len(combined),
        **reloc_stats,
    }
    return combined, summary


def main() -> int:
    ap = argparse.ArgumentParser(description="Generate .reloc + curated + vtable seed files for Ghidra SeedVtables.java")
    ap.add_argument("--out-dir", type=Path, required=True, help="Directory to write <artifact_id>.seeds.txt files")
    ap.add_argument("--artifacts", nargs="*", default=list(CORE_BINARIES.keys()), help="Artifact IDs to process")
    ap.add_argument("--db", type=Path, default=DEFAULT_DB)
    ap.add_argument("--exports-dir", type=Path, default=DEFAULT_EXPORTS)
    ap.add_argument("--curated-seeds", type=Path, default=DEFAULT_CURATED_SEEDS)
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    for art in args.artifacts:
        if art not in CORE_BINARIES:
            raise SystemExit(f"Unknown artifact_id: {art}")
        pe_path = ROOT / CORE_BINARIES[art]
        seeds, summary = generate_seeds_for_artifact(
            art, pe_path, args.db, args.exports_dir, args.curated_seeds
        )
        out_path = args.out_dir / f"{art}.seeds.txt"
        lines = [
            f"# Auto-generated .reloc + curated + vtable + existing seeds for {art}",
            f"# existing={summary['existing_vas']} vtable={summary['vtable_vas']} "
            f"curated={summary['curated_vas']} reloc_new={summary['reloc_new_vas']} "
            f"hooks_new={summary['hooks_new_vas']} "
            f"total_new={summary['total_new_candidates']} total={summary['total_seeds']}",
        ]
        lines.extend(f"0x{va:08x}" for va in seeds)
        out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(
            f"{art:20s} -> {out_path.name}: existing={summary['existing_vas']:5d} "
            f"vtable={summary['vtable_vas']:4d} curated={summary['curated_vas']:3d} "
            f"reloc_new={summary['reloc_new_vas']:4d} hooks_new={summary['hooks_new_vas']:3d} "
            f"total_new={summary['total_new_candidates']:4d} "
            f"(filtered: jtab={summary['skipped_jtab_data']} eh={summary['skipped_eh_target']} "
            f"ref={summary['skipped_ref_filter']} unaligned={summary['skipped_unaligned']})"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
