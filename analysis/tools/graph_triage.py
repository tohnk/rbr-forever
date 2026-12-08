#!/usr/bin/env python3
"""Schema v2 Ghidra 12.2 headless call-graph, direct PE MSVC RTTI/vtable/ctor scanner,
and strictly one-way non-destructive coverage triage module for build_map.py.

Design invariants:
  1. Strictly one-way / anti-circular: NEVER reads out/codeql/ours.sqlite or out/ref/rerbr/.
     All triage buckets and RTTI coverage depend ONLY on shipped binary facts (PE bytes,
     out/ghidra_exports/*.json, binary_hooks) and curated binary knowledge (functions table).
  2. Non-destructive: never deletes raw function or edge rows; records auditable
     (triage_bucket, triage_reason) in function_triage.
  3. True call-edge separation: exclusive-callee exclusion closures (ngp_infra_set,
     ui_exclusive_set, hal_exclusive_set, replaced_by_ngp) traverse ONLY direct calls/tail
     jumps—never fnptr_ref edges—so startup patchers referencing runtime hook callbacks by
     function pointer cannot swallow real NGP runtime handlers into plugin_infra_or_patcher.
"""

from __future__ import annotations

import bisect
import hashlib
import json
import re
import sqlite3
import struct
from collections import Counter, defaultdict, deque
from pathlib import Path
from typing import Any, Callable

GHIDRA_ARTIFACTS = [
    ("rbr_sse_non4gb", "out/rbr_binaries/vanilla/RichardBurnsRally_SSE.exe", 32),
    ("hedgehog3d_dll", "out/rbr_game/HedgeHog3D.dll", 32),
    ("locomotion_dll", "out/rbr_game/LocoMotion.dll", 32),
    ("ngp_dll", "out/rbr_game/Plugins/NGP.dll", 32),
    ("rbr_rx_dll", "out/rbr_game/Plugins/rbr_rx.dll", 32),
    ("ngpfmod_daemon_x64", "out/rbr_game/Plugins/NGP/bin/x64/NgpFmodDaemon.exe", 64),
]

# Known NGP.dll startup patch-installer & PE-patching infrastructure routines (strictly startup
# patchers/infra, excluding real runtime physics/setup routines like 0x1003f640).
NGP_PATCH_INSTALLERS = {
    0x1008C7A0,
    0x1008D6D0,
    0x10090F10,
    0x100D06C0,
    0x100D07C0,
    0x100E6F90,
    0x100E73A0,
    0x100E7D00,
    0x100F1E90,
    0x100F2790,
    0x100F45A0,
    0x100F49D0,
    0x100FEA20,
    0x1010D340,
    0x1010E5F0,
    0x1010EAC0,
    0x100E8B10,
    0x100E8D20,
    0x10110B40,
    0x10113770,
}

# Map ExportGraph.java edge kinds -> Schema v2 canonical (callee_space, edge_kind)
EDGE_KIND_MAP: dict[str, tuple[str, str]] = {
    "call": ("ram", "direct"),
    "call_thunk": ("ram", "direct"),
    "tail_jump": ("ram", "tail"),
    "fnptr_ref": ("ram", "fnptr"),
    "ctor_to_vtable": ("ram", "vtable"),
    "external_call": ("external", "external"),
    "external_tail": ("external", "external"),
    "external_ref": ("external", "external"),
    "iat_call": ("external", "iat"),
    "iat_tail": ("external", "iat"),
}


_MSVC_PRIM_TYPES: dict[str, str] = {
    "C": "signed char",
    "D": "char",
    "E": "unsigned char",
    "F": "short",
    "G": "unsigned short",
    "H": "int",
    "I": "unsigned int",
    "J": "long",
    "K": "unsigned long",
    "M": "float",
    "N": "double",
    "O": "long double",
    "X": "void",
    "_N": "bool",
    "_J": "int64",
    "_K": "uint64",
    "_W": "wchar_t",
}


def demangle_msvc_rtti(raw: str) -> str:
    """Recursively demangle MSVC RTTI type descriptors like .?AVCFoo@NBar@@ -> NBar::CFoo,
    preserving nested templates, back-references, and outer namespaces (std::, boost::, etc.)."""
    s = raw
    if s.startswith((".?AV", ".?AU")):
        s = s[4:]
    elif s.startswith("."):
        s = s[1:]
    n = len(s)

    def parse_name_atom(i: int, backref: list[str]) -> tuple[str, int]:
        if i < n and s[i : i + 2] == "?$":
            return parse_template(i + 2, backref)
        if i < n and s[i].isdigit():
            idx = int(s[i])
            if idx < len(backref):
                return backref[idx], i + 1
            return s[i], i + 1
        at = s.find("@", i)
        if at == -1:
            return s[i:], n
        tok = s[i:at]
        if tok and len(backref) < 10:
            backref.append(tok)
        return tok, at + 1

    def parse_qualified_name(i: int, backref: list[str]) -> tuple[str, int]:
        parts: list[str] = []
        while i < n:
            if s[i] == "@":
                i += 1
                break
            part, i = parse_name_atom(i, backref)
            if part:
                parts.append(part)
        parts.reverse()
        return "::".join(parts), i

    def parse_type(i: int, backref: list[str]) -> tuple[str, int]:
        if i >= n:
            return "", i
        if s[i : i + 2] == "$0":
            i += 2
            if i < n and s[i].isdigit():
                return str(int(s[i]) + 1), i + 1
            neg = False
            if i < n and s[i] == "?":
                neg = True
                i += 1
            at = s.find("@", i)
            if at == -1:
                return "0", n
            val = 0
            for ch in s[i:at]:
                if "A" <= ch <= "P":
                    val = (val << 4) | (ord(ch) - ord("A"))
            return (f"-{val}" if neg else str(val)), at + 1
        if s[i] in ("P", "Q", "R", "A", "B") and i + 1 < n and s[i + 1] in ("A", "B", "C", "D"):
            qual = s[i : i + 2]
            inner, ni = parse_type(i + 2, backref)
            if qual in ("PA", "QA"):
                return f"{inner}*", ni
            if qual in ("PB", "QB"):
                return f"const {inner}*", ni
            if qual == "AA":
                return f"{inner}&", ni
            if qual == "AB":
                return f"const {inner}&", ni
            return f"{inner}*", ni
        if s[i] in ("V", "U", "T"):
            return parse_qualified_name(i + 1, backref)
        if s[i : i + 2] == "W4":
            return parse_qualified_name(i + 2, backref)
        if s[i : i + 2] in ("P6", "P8"):
            j = i + 2
            while j < n and s[j] != "Z":
                j += 1
            return "fn_ptr", min(n, j + 1)
        if s[i] == "_" and i + 1 < n and s[i : i + 2] in _MSVC_PRIM_TYPES:
            return _MSVC_PRIM_TYPES[s[i : i + 2]], i + 2
        if s[i] in _MSVC_PRIM_TYPES:
            return _MSVC_PRIM_TYPES[s[i]], i + 1
        return s[i], i + 1

    def parse_template(i: int, outer_backref: list[str]) -> tuple[str, int]:
        t_backref: list[str] = []
        at = s.find("@", i)
        if at == -1:
            return s[i:], n
        tname = s[i:at]
        t_backref.append(tname)
        i = at + 1
        args: list[str] = []
        while i < n:
            if s[i] == "@":
                i += 1
                break
            arg, ni = parse_type(i, t_backref)
            if ni <= i:
                break
            if arg:
                args.append(arg)
            i = ni
        full = f"{tname}<{', '.join(args)}>"
        if len(outer_backref) < 10:
            outer_backref.append(full)
        return full, i

    top_backref: list[str] = []
    res, _ = parse_qualified_name(0, top_backref)
    return res if res else raw


def parse_pe_sections(pe_bytes: bytes) -> tuple[int, dict[str, tuple[int, int, int]]]:
    pe_off = struct.unpack_from("<I", pe_bytes, 0x3C)[0]
    nsec = struct.unpack_from("<H", pe_bytes, pe_off + 6)[0]
    optsz = struct.unpack_from("<H", pe_bytes, pe_off + 20)[0]
    magic = struct.unpack_from("<H", pe_bytes, pe_off + 24)[0]
    if magic == 0x20B:
        img_base = struct.unpack_from("<Q", pe_bytes, pe_off + 24 + 24)[0]
    else:
        img_base = struct.unpack_from("<I", pe_bytes, pe_off + 24 + 28)[0]
    secoff = pe_off + 24 + optsz
    secs: dict[str, tuple[int, int, int]] = {}
    for s in range(nsec):
        o = secoff + s * 40
        nm = pe_bytes[o : o + 8].rstrip(b"\x00").decode("ascii", "ignore")
        vsz, vaddr, rsz, rptr = struct.unpack_from("<IIII", pe_bytes, o + 8)
        secs[nm] = (img_base + vaddr, rptr, min(vsz, rsz))
    return img_base, secs


def read_pe_va(pe_bytes: bytes, secs: dict[str, tuple[int, int, int]], va: int, n: int) -> bytes | None:
    for sva, srp, ssz in secs.values():
        if sva <= va and va + n <= sva + ssz:
            return pe_bytes[srp + (va - sva) : srp + (va - sva) + n]
    return None


def _mask_x86_32_instructions(arr: bytearray) -> None:
    """Walk x86-32 instruction boundaries and zero only relocation-dependent disp32/rel32/imm32 fields."""
    _PREFIXES = frozenset({0x26, 0x2E, 0x36, 0x3E, 0x64, 0x65, 0x66, 0x67, 0xF0, 0xF2, 0xF3})
    _MODRM_1B = frozenset(
        list(range(0x00, 0x04))
        + list(range(0x08, 0x0C))
        + list(range(0x10, 0x14))
        + list(range(0x18, 0x1C))
        + list(range(0x20, 0x24))
        + list(range(0x28, 0x2C))
        + list(range(0x30, 0x34))
        + list(range(0x38, 0x3C))
        + [0x62, 0x63, 0x69, 0x6B]
        + list(range(0x80, 0x90))
        + [0xC0, 0xC1, 0xC4, 0xC5, 0xC6, 0xC7, 0xD0, 0xD1, 0xD2, 0xD3]
        + list(range(0xD8, 0xE0))
        + [0xF6, 0xF7, 0xFE, 0xFF]
    )
    n = len(arr)
    i = 0

    def consume_modrm(pos: int, addr16: bool) -> int:
        if pos >= n:
            return n
        modrm = arr[pos]
        mod = (modrm >> 6) & 3
        rm = modrm & 7
        pos += 1
        if addr16:
            if mod == 0 and rm == 6:
                return min(n, pos + 2)
            if mod == 1:
                return min(n, pos + 1)
            if mod == 2:
                return min(n, pos + 2)
            return pos
        if mod != 3 and rm == 4:
            if pos >= n:
                return n
            sib = arr[pos]
            pos += 1
            base = sib & 7
            if mod == 0 and base == 5:
                if pos + 4 <= n:
                    arr[pos : pos + 4] = b"\x00\x00\x00\x00"
                return min(n, pos + 4)
        if mod == 0 and rm == 5:
            if pos + 4 <= n:
                arr[pos : pos + 4] = b"\x00\x00\x00\x00"
            return min(n, pos + 4)
        if mod == 1:
            return min(n, pos + 1)
        if mod == 2:
            if pos + 4 <= n:
                arr[pos : pos + 4] = b"\x00\x00\x00\x00"
            return min(n, pos + 4)
        return pos

    while i < n:
        op16 = False
        addr16 = False
        while i < n and arr[i] in _PREFIXES:
            if arr[i] == 0x66:
                op16 = True
            elif arr[i] == 0x67:
                addr16 = True
            i += 1
        if i >= n:
            break
        op = arr[i]
        i += 1
        imm_sz = 2 if op16 else 4

        if op == 0x0F:
            if i >= n:
                break
            op2 = arr[i]
            i += 1
            if 0x80 <= op2 <= 0x8F:
                if i + imm_sz <= n and imm_sz == 4:
                    arr[i : i + 4] = b"\x00\x00\x00\x00"
                i += imm_sz
            elif op2 in (0x05, 0x06, 0x08, 0x09, 0x0B, 0x0E, 0x31, 0x32, 0x33, 0x34, 0x35, 0x77, 0xA0, 0xA1, 0xA2, 0xA8, 0xA9, 0xAA) or (0xC8 <= op2 <= 0xCF):
                continue
            elif op2 in (0x38, 0x3A):
                if i < n:
                    i += 1
                i = consume_modrm(i, addr16)
                if op2 == 0x3A:
                    i = min(n, i + 1)
            else:
                i = consume_modrm(i, addr16)
                if op2 in (0x0F, 0x70, 0x71, 0x72, 0x73, 0xA4, 0xAC, 0xBA, 0xC2, 0xC4, 0xC5, 0xC6):
                    i = min(n, i + 1)
            continue

        if op in (0xE8, 0xE9):
            if i + imm_sz <= n and imm_sz == 4:
                arr[i : i + 4] = b"\x00\x00\x00\x00"
            i += imm_sz
        elif op == 0x68:
            if i + imm_sz <= n and imm_sz == 4:
                arr[i : i + 4] = b"\x00\x00\x00\x00"
            i += imm_sz
        elif 0xB8 <= op <= 0xBF:
            if i + imm_sz <= n and imm_sz == 4:
                arr[i : i + 4] = b"\x00\x00\x00\x00"
            i += imm_sz
        elif op in (0xA0, 0xA1, 0xA2, 0xA3):
            asz = 2 if addr16 else 4
            if i + asz <= n and asz == 4:
                arr[i : i + 4] = b"\x00\x00\x00\x00"
            i += asz
        elif op in (0x04, 0x0C, 0x14, 0x1C, 0x24, 0x2C, 0x34, 0x3C, 0x6A, 0xA8, 0xCD, 0xD4, 0xD5, 0xE0, 0xE1, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xEB) or (0x70 <= op <= 0x7F) or (0xB0 <= op <= 0xB7):
            i = min(n, i + 1)
        elif op in (0x05, 0x0D, 0x15, 0x1D, 0x25, 0x2D, 0x35, 0x3D, 0xA9):
            i = min(n, i + imm_sz)
        elif op in (0xC2, 0xCA):
            i = min(n, i + 2)
        elif op == 0xC8:
            i = min(n, i + 3)
        elif op in (0x9A, 0xEA):
            i = min(n, i + imm_sz + 2)
        elif op in _MODRM_1B:
            reg = ((arr[i] >> 3) & 7) if i < n else 0
            i = consume_modrm(i, addr16)
            if op in (0x6B, 0x80, 0x82, 0x83, 0xC0, 0xC1, 0xC6):
                i = min(n, i + 1)
            elif op in (0x69, 0x81):
                i = min(n, i + imm_sz)
            elif op == 0xC7:
                if i + imm_sz <= n and imm_sz == 4:
                    arr[i : i + 4] = b"\x00\x00\x00\x00"
                i = min(n, i + imm_sz)
            elif op == 0xF6 and reg in (0, 1):
                i = min(n, i + 1)
            elif op == 0xF7 and reg in (0, 1):
                i = min(n, i + imm_sz)


def normalized_x86_fingerprint(
    pe_bytes: bytes,
    secs: dict[str, tuple[int, int, int]],
    va: int,
    body_bytes: int,
    insn_count: int,
    *,
    imports: set[tuple[str, str]] | None = None,
    strings: list[str] | None = None,
) -> tuple[int, int, str] | None:
    """Relocation-invariant x86 opcode+import+string fingerprint for exact cross-binary deduplication."""
    if body_bytes < 48:
        return None
    raw = read_pe_va(pe_bytes, secs, va, body_bytes)
    if not raw or len(raw) < 48:
        return None
    arr = bytearray(raw)
    _mask_x86_32_instructions(arr)
    h = hashlib.sha1(arr)
    if imports:
        for dll, api in sorted((d.upper(), a) for d, a in imports):
            h.update(b"\x01")
            h.update(dll.encode("utf-8", "ignore"))
            h.update(b"!")
            h.update(api.encode("utf-8", "ignore"))
    if strings:
        for s in sorted(set(strings)):
            h.update(b"\x02")
            h.update(s.encode("utf-8", "ignore"))
    return (body_bytes, insn_count, h.hexdigest()[:16])


def build_ram_fn_ranges(
    ram_funcs: list[dict],
    text_end: int = 0,
    pe_bytes: bytes | None = None,
    pe_secs: dict[str, tuple[int, int, int]] | None = None,
    *,
    allow_split_slack: bool = False,
) -> list[tuple[int, int, int]]:
    """Build sorted non-overlapping `(start_va, end_va, entry_va)` function body intervals.

    Uses exact Ghidra `ranges` when exported; otherwise bounds every function strictly to
    `[va, min(nxt, va + body_bytes))` (with optional bounded pre-`int3` alignment slack on
    multi-range functions when `allow_split_slack=True`), eliminating inter-function gap bleed.
    """
    ordered = sorted((f for f in ram_funcs if not f.get("is_external")), key=lambda f: f["va"])
    out: list[tuple[int, int, int]] = []
    for i, f in enumerate(ordered):
        va = int(f["va"])
        exact_ranges = f.get("ranges")
        if exact_ranges:
            for rng in exact_ranges:
                rs, re_ = int(rng[0]), int(rng[1])
                if re_ > rs:
                    out.append((rs, re_, va))
            continue
        nxt = int(ordered[i + 1]["va"]) if i + 1 < len(ordered) else (text_end if text_end > va else va + max(int(f.get("body_bytes") or 0), 1))
        body_b = max(int(f.get("body_bytes") or 0), 1)
        end_va = min(nxt, va + body_b)
        body_ranges = int(f.get("body_ranges") or 1)
        if allow_split_slack and body_ranges > 1 and end_va < nxt and pe_bytes is not None and pe_secs is not None:
            slack = min(16 * (body_ranges - 1), 64, nxt - end_va)
            if slack > 0:
                tail = read_pe_va(pe_bytes, pe_secs, end_va, slack)
                if tail is not None:
                    cc_pos = tail.find(b"\xCC\xCC")
                    if cc_pos != -1:
                        slack = cc_pos
                    else:
                        single_cc = tail.find(b"\xCC")
                        if single_cc != -1:
                            slack = single_cc
                end_va += slack
        if end_va > va:
            out.append((va, end_va, va))
    out.sort()
    return out


def _is_valid_x86_vtable_imm_prefix(tbytes: bytes, pos: int) -> bool:
    """Verify the bytes immediately preceding a 4-byte vtable VA match an x86-32 immediate write/load."""
    if pos >= 1:
        b1 = tbytes[pos - 1]
        if 0xB8 <= b1 <= 0xBF or b1 == 0x68:
            return True
    if pos >= 2 and tbytes[pos - 2] == 0xC7:
        modrm = tbytes[pos - 1]
        if (modrm & 0xF8) == 0x00 and (modrm & 7) not in (4, 5):
            return True
    if pos >= 3 and tbytes[pos - 3] == 0xC7:
        modrm = tbytes[pos - 2]
        if modrm == 0x04 or (0x40 <= modrm <= 0x47 and modrm != 0x44):
            return True
    if pos >= 4 and tbytes[pos - 4] == 0xC7 and tbytes[pos - 3] == 0x44:
        return True
    if pos >= 6 and tbytes[pos - 6] == 0xC7:
        modrm = tbytes[pos - 5]
        if modrm == 0x05 or (0x80 <= modrm <= 0x87 and modrm != 0x84):
            return True
    if pos >= 7 and tbytes[pos - 7] == 0xC7 and tbytes[pos - 6] == 0x84:
        return True
    return False


def parse_msvc32_rtti_and_ctors(
    pe_bytes: bytes,
    ram_fn_set: set[int],
    ram_fn_ranges: list[tuple[int, int]] | list[tuple[int, int, int]],
) -> dict:
    """Recover 32-bit MSVC RTTI TypeDescriptors, CompleteObjectLocators, ClassHierarchyDescriptors,
    vtable slots, and constructor/destructor vtable-write references directly from the PE image."""
    _img_base, secs = parse_pe_sections(pe_bytes)
    rdata = secs.get(".rdata")
    text = secs.get(".text")
    if not rdata or not text:
        return {"classes": [], "vtable_slots": [], "ctors": []}

    r_va, r_rp, r_sz = rdata
    t_va, t_rp, t_sz = text
    rbytes = pe_bytes[r_rp : r_rp + r_sz]
    tbytes = pe_bytes[t_rp : t_rp + t_sz]

    td_vas: dict[int, tuple[str, str]] = {}
    for m in re.finditer(rb"\.\?A[VU][A-Za-z0-9_@$<>?,` ]+@@\x00", pe_bytes):
        fo = m.start()
        for sva, srp, ssz in secs.values():
            if srp <= fo < srp + ssz:
                td_va = sva + (fo - srp) - 8
                raw = m.group(0)[:-1].decode("ascii", "ignore")
                td_vas[td_va] = (raw, demangle_msvc_rtti(raw))
                break

    cols: dict[int, tuple[int, int, str, str, list[str]]] = {}
    for off in range(0, len(rbytes) - 19, 4):
        sig, voff, _cdoff, ptd, pchd = struct.unpack_from("<IIIII", rbytes, off)
        if sig == 0 and ptd in td_vas and r_va <= pchd <= r_va + r_sz - 16:
            chd_off = pchd - r_va
            chd_sig, _chd_attr, num_bases, pbase_arr = struct.unpack_from("<IIII", rbytes, chd_off)
            bases: list[str] = []
            if chd_sig == 0 and 1 <= num_bases <= 64 and r_va <= pbase_arr <= r_va + r_sz - num_bases * 4:
                barr_off = pbase_arr - r_va
                for b in range(num_bases):
                    pbcd = struct.unpack_from("<I", rbytes, barr_off + b * 4)[0]
                    if r_va <= pbcd <= r_va + r_sz - 4:
                        btd = struct.unpack_from("<I", rbytes, pbcd - r_va)[0]
                        if btd in td_vas:
                            bases.append(td_vas[btd][1])
            raw, dem = td_vas[ptd]
            cols[r_va + off] = (voff, ptd, raw, dem, bases)

    classes = []
    vtable_slots = []
    vtable_to_class: dict[int, str] = {}
    col_va_set = set(cols.keys())

    # Validate vtable slots against `.text` bounds (not `ram_fn_set`) so `_purecall`, `this`-adjustor
    # thunks, and unrecovered Ghidra slots never drop entire RTTI classes or truncate vtables.
    meta_offsets = set()
    for off in range(0, len(rbytes) - 7, 4):
        ptr = struct.unpack_from("<I", rbytes, off)[0]
        if ptr in col_va_set:
            first_fn = struct.unpack_from("<I", rbytes, off + 4)[0]
            if t_va <= first_fn < t_va + t_sz:
                meta_offsets.add(off)

    for off in sorted(meta_offsets):
        col_va = struct.unpack_from("<I", rbytes, off)[0]
        voff, _ptd, raw, dem, bases = cols[col_va]
        vtable_va = r_va + off + 4
        slots = []
        k = off + 4
        slot_idx = 0
        while k + 4 <= len(rbytes):
            if k in meta_offsets:
                break
            fp = struct.unpack_from("<I", rbytes, k)[0]
            if t_va <= fp < t_va + t_sz:
                if fp in ram_fn_set:
                    slots.append((slot_idx, fp))
                elif (
                    (fp & 0xFF00FF00) == 0
                    and 0x20 <= (fp & 0xFF) <= 0x7E
                    and 0x20 <= ((fp >> 16) & 0xFF) <= 0x7E
                ):
                    if (fp & 0xF) != 0:
                        break
                    if k + 8 <= len(rbytes):
                        nxt = struct.unpack_from("<I", rbytes, k + 4)[0]
                        if (
                            nxt not in ram_fn_set
                            and (nxt & 0xF) != 0
                            and (nxt & 0xFF00FF00) == 0
                            and 0x20 <= (nxt & 0xFF) <= 0x7E
                            and ((nxt >> 16) == 0 or 0x20 <= ((nxt >> 16) & 0xFF) <= 0x7E)
                        ):
                            break
                slot_idx += 1
                k += 4
            else:
                break
        if slot_idx == 0:
            continue
        vtable_to_class[vtable_va] = dem
        classes.append(
            {
                "raw_mangled": raw,
                "demangled": dem,
                "bases": bases[1:] if (bases and bases[0] == dem) else bases,
                "vtable_offset": voff,
                "col_va": col_va,
                "vtable_va": vtable_va,
                "slot_count": slot_idx,
            }
        )
        for sidx, fp in slots:
            vtable_slots.append((dem, vtable_va, sidx, fp))

    norm_ranges: list[tuple[int, int, int]] = sorted(
        (r[0], r[1], r[2] if len(r) >= 3 else r[0]) for r in ram_fn_ranges
    )
    just_starts = [s for s, _, _ in norm_ranges]

    def containing_fn(va: int) -> int | None:
        idx = bisect.bisect_right(just_starts, va) - 1
        if idx >= 0:
            s, e, entry = norm_ranges[idx]
            if s <= va < e:
                return entry
        return None

    ctor_hits: dict[tuple[int, int], tuple[int, str]] = {}
    for vtable_va, dem in vtable_to_class.items():
        pat = struct.pack("<I", vtable_va)
        pos = tbytes.find(pat)
        while pos != -1:
            if _is_valid_x86_vtable_imm_prefix(tbytes, pos):
                insn_va = t_va + pos
                fva = containing_fn(insn_va)
                if fva is not None:
                    key = (vtable_va, fva)
                    prev = ctor_hits.get(key)
                    if prev is None or insn_va > prev[0]:
                        ctor_hits[key] = (insn_va, dem)
            pos = tbytes.find(pat, pos + 1)

    ctors = [
        (dem, vtable_va, fva)
        for (vtable_va, fva), (insn_va, dem) in sorted(
            ctor_hits.items(), key=lambda kv: (kv[0][1], kv[1][0], kv[0][0])
        )
    ]

    return {"classes": classes, "vtable_slots": vtable_slots, "ctors": ctors}


def parse_msvc64_rtti_and_ctors(
    pe_bytes: bytes,
    ram_fn_set: set[int],
    ram_fn_ranges: list[tuple[int, int]] | list[tuple[int, int, int]],
) -> dict[str, Any]:
    """Direct PE32+ `.rdata` MSVC x64 RTTI (`sig==1` RVA-based COL + 8-byte vtables) and RIP-relative LEA ctor scan."""
    img_base, secs = parse_pe_sections(pe_bytes)
    if ".rdata" not in secs or ".text" not in secs:
        return {"classes": [], "vtable_slots": [], "ctors": []}

    r_va, r_raw, r_sz = secs[".rdata"]
    t_va, t_raw, t_sz = secs[".text"]
    rdata = pe_bytes[r_raw : r_raw + r_sz]
    tbytes = pe_bytes[t_raw : t_raw + t_sz]

    def read_td_name(td_rva: int) -> str | None:
        if td_rva == 0:
            return None
        td_va = img_base + td_rva
        raw = read_pe_va(pe_bytes, secs, td_va + 16, 256)
        if not raw or not raw.startswith((b".?AV", b".?AU")):
            return None
        nul = raw.find(b"\x00")
        if nul <= 4:
            return None
        return raw[:nul].decode("ascii", "ignore")

    def read_bases(chd_rva: int) -> list[str]:
        if chd_rva == 0:
            return []
        hdr = read_pe_va(pe_bytes, secs, img_base + chd_rva, 16)
        if not hdr or len(hdr) < 16:
            return []
        _sig, _attrs, num_bases, barr_rva = struct.unpack_from("<IIII", hdr, 0)
        if num_bases == 0 or num_bases > 64 or barr_rva == 0:
            return []
        raw_arr = read_pe_va(pe_bytes, secs, img_base + barr_rva, num_bases * 4)
        if not raw_arr or len(raw_arr) < num_bases * 4:
            return []
        bases: list[str] = []
        for idx in range(num_bases):
            bcd_rva = struct.unpack_from("<I", raw_arr, idx * 4)[0]
            if bcd_rva == 0:
                continue
            bcd = read_pe_va(pe_bytes, secs, img_base + bcd_rva, 4)
            if not bcd or len(bcd) < 4:
                continue
            btd_rva = struct.unpack_from("<I", bcd, 0)[0]
            bname = read_td_name(btd_rva)
            if bname:
                bases.append(demangle_msvc_rtti(bname))
        return bases

    col_map: dict[int, tuple[str, str, int, list[str]]] = {}
    for off in range(0, max(0, len(rdata) - 24 + 1), 4):
        sig, voff, cd, td_rva, chd_rva, self_rva = struct.unpack_from("<IIIIII", rdata, off)
        if sig != 1 or voff > 0x4000 or cd > 0x4000:
            continue
        col_va = r_va + off
        if self_rva != col_va - img_base:
            continue
        raw_name = read_td_name(td_rva)
        if not raw_name:
            continue
        dem = demangle_msvc_rtti(raw_name)
        bases = read_bases(chd_rva)
        col_map[col_va] = (raw_name, dem, voff, bases)

    classes: list[dict[str, Any]] = []
    vtable_slots: list[tuple[str, int, int, int]] = []
    vtable_to_class: dict[int, str] = {}

    for off in range(0, max(0, len(rdata) - 16 + 1), 8):
        col_va = struct.unpack_from("<Q", rdata, off)[0]
        if col_va not in col_map:
            continue
        raw_name, dem, voff, bases = col_map[col_va]
        vtable_va = r_va + off + 8
        slots: list[tuple[int, int]] = []
        slot_idx = 0
        k = off + 8
        while k + 8 <= len(rdata) and slot_idx < 256:
            fp = struct.unpack_from("<Q", rdata, k)[0]
            if t_va <= fp < t_va + t_sz:
                if fp in ram_fn_set:
                    slots.append((slot_idx, fp))
                slot_idx += 1
                k += 8
            else:
                break
        if slot_idx == 0:
            continue
        vtable_to_class[vtable_va] = dem
        classes.append(
            {
                "raw_mangled": raw_name,
                "demangled": dem,
                "bases": bases[1:] if (bases and bases[0] == dem) else bases,
                "vtable_offset": voff,
                "col_va": col_va,
                "vtable_va": vtable_va,
                "slot_count": slot_idx,
            }
        )
        for sidx, fp in slots:
            vtable_slots.append((dem, vtable_va, sidx, fp))

    norm_ranges: list[tuple[int, int, int]] = sorted(
        (r[0], r[1], r[2] if len(r) >= 3 else r[0]) for r in ram_fn_ranges
    )
    just_starts = [s for s, _, _ in norm_ranges]

    def containing_fn(va: int) -> int | None:
        idx = bisect.bisect_right(just_starts, va) - 1
        if idx >= 0:
            s, e, entry = norm_ranges[idx]
            if s <= va < e:
                return entry
        return None

    ctor_hits: dict[tuple[int, int], tuple[int, str]] = {}
    if vtable_to_class:
        for i in range(0, max(0, len(tbytes) - 6)):
            b0 = tbytes[i]
            if b0 in (0x48, 0x4C) and tbytes[i + 1] == 0x8D and (tbytes[i + 2] & 0xC7) == 0x05:
                disp = struct.unpack_from("<i", tbytes, i + 3)[0]
                target = t_va + i + 7 + disp
                if target in vtable_to_class:
                    insn_va = t_va + i
                    fva = containing_fn(insn_va)
                    if fva is not None:
                        key = (target, fva)
                        prev = ctor_hits.get(key)
                        if prev is None or insn_va > prev[0]:
                            ctor_hits[key] = (insn_va, vtable_to_class[target])

    ctors = [
        (dem, vtable_va, fva)
        for (vtable_va, fva), (insn_va, dem) in sorted(
            ctor_hits.items(), key=lambda kv: (kv[0][1], kv[1][0], kv[0][0])
        )
    ]
    return {"classes": classes, "vtable_slots": vtable_slots, "ctors": ctors}


_CTOR_DOMAIN_PRIORITY: dict[str, int] = {
    "physics_vehicle": 3,
    "rendering_fx": 3,
    "animation": 3,
    "audio_pacenote": 3,
    "input_ffb": 3,
    "replay_ghost": 3,
    "gameplay_world": 3,
    "app_other": 3,
    "ui_menu_hud": 2,
    "platform_hal": 1,
    "out_of_scope_remnant": 1,
    "signal_slot_glue": 0,
    "third_party_stl_boost": 0,
}

_UI_LOGIC_CLASS_KEYWORDS: tuple[str, ...] = (
    "SMenuSettings::",
    "SMenuSetting",
    "Page",
    "ResultsUI",
    "ResultUI",
    "AwardUI",
    "School",
    "Season",
    "Challenge",
    "Daemon",
    "Settings",
    "SelectParts",
    "ProfileLoad",
    "PluginMenu",
    "Map3D",
    "MapInformation",
    "MenuSaving",
    "Retire",
    "Prize",
    "Forecast",
    "Bulletin",
    "InputFilter",
    "InputRemapper",
    "ControlConfig",
    "CarInfo",
    "CarSetup",
    "CarSave",
    "CarSelect",
    "Tweak",
    "Repair",
    "WheelChange",
    "Transmission",
    "GearBox",
    "QuickRace",
    "FilterSlider",
    "CategoryDesc",
    "ExampleDesc",
)

_NON_HAL_ONLY_USER32_APIS: frozenset[str] = frozenset(
    {"MessageBoxA", "MessageBoxW", "PostQuitMessage", "CallWindowProcA", "CallWindowProcW"}
)


_INLINE_THROW_EXCEPTION_KWS: tuple[str, ...] = (
    "Exception",
    "exception",
    "bad_alloc",
    "bad_cast",
    "format_error",
    "too_many_args",
    "too_few_args",
    "length_error",
    "out_of_range",
    "runtime_error",
    "logic_error",
)


def classify_rtti_domain(dem: str) -> str:
    d = dem
    if any(
        k in d
        for k in (
            "std::",
            "boost::",
            "type_info",
            "__non_rtti",
            "bad_alloc",
            "bad_cast",
            "bad_exception",
            "bad_array",
            "exception",
            "ios_base",
            "ctype_base",
            "facet",
            "locale",
            "basic_ios",
            "basic_streambuf",
            "basic_stringbuf",
            "basic_istream",
            "basic_ostream",
            "basic_iostream",
            "basic_stringstream",
        )
    ):
        return "third_party_stl_boost"
    if any(
        k in d
        for k in (
            "CConnection",
            "CFuncConnection",
            "CSignal",
            "CMultiSignal",
            "CLink<",
            "CBinaryFunction",
            "CUnaryFunction",
            "CPlainBinaryFunction",
            "CPlainUnaryFunction",
        )
    ):
        return "signal_slot_glue"
    if any(k in d for k in ("DualShock", "MemoryUnit", "DeveloperSettings", "PhysicsDebugSettings", "CDevEmitterStatsUI")):
        return "out_of_scope_remnant"
    if any(k in d for k in ("MyDirect3D", "IDirect3D", "IUnknown", "CDirectSound", "CDirectInput", "C3DMixer", "CD3DHandler", "CWin", "CPCKeyboard", "CPCMouse", "CPCJoystick")):
        return "platform_hal"
    if d.startswith("SOUND::") or any(k in d for k in ("Sound", "Audio", "Voice", "Music", "FMod", "FMOD", "Pacenote", "COgg", "Speech")):
        return "audio_pacenote"
    if d.startswith(("NHedgehog::", "CHH_")) or any(
        k in d
        for k in (
            "Camera", "Render", "Light", "Shader", "Particle", "Sky", "Weather", "Rain",
            "Fog", "Shadow", "Texture", "Geom", "Mesh", "Water", "EnvMap", "Windscreen",
            "Wiper", "NFilter::", "NStickSystem::", "CVBBase", "CVBVector",
        )
    ):
        return "rendering_fx"
    if d.startswith("CLM_") or any(k in d for k in ("LocoMotion", "Anim", "Skeleton", "Character", "Driver")):
        return "animation"
    if d.startswith("NMrReplay::") or any(k in d for k in ("Replay", "Ghost")):
        return "replay_ghost"
    if d.startswith("SMenuSettings::") or any(
        k in d
        for k in (
            "Menu", "GUI", "Font", "WTEXT", "UIText", "TextItem", "TextBox", "Hud", "HUD",
            "Dialog", "Screen", "Page", "Widget", "ButtonUI", "SliderUI", "HeadingUI", "ListUI", "UI",
        )
    ):
        return "ui_menu_hud"
    d_phys = d.replace("Career", "").replace("Diffuse", "")
    if d.startswith("NPhysics::") or any(
        k in d_phys
        for k in (
            "Car", "Tire", "Tyre", "Wheel", "Engine", "Brake", "Susp", "Diff", "Gear",
            "Physics", "Solid", "Rigid", "Vehicle", "Drivetrain", "Clutch", "Turbo",
            "Aero", "Damage", "Repair", "Spring", "Damper",
        )
    ):
        return "physics_vehicle"
    if any(k in d for k in ("Input", "Controller", "Joystick", "Keyboard", "ForceFeed")):
        return "input_ffb"
    if any(k in d for k in ("Stage", "Track", "Season", "Rally", "School", "AI", "Spectator", "Marshal", "Animal", "GameMode", "Application", "World")):
        return "gameplay_world"
    return "app_other"


def choose_primary_ctor_class(
    clss: list[str],
    bases_map: dict[str, set[str]] | None = None,
) -> str:
    """Pick the strongest owning class from all vtable refs inside a constructor/destructor.

    Excludes inline-throw exception classes when non-exception classes exist, ranks real
    application domains above UI/HAL/OOS/signal-slot/STL subobjects, prefers most-derived
    classes in the RTTI `bases` DAG over their bases, and breaks ties by `.text` construction order.
    """
    non_exc = [i for i, c in enumerate(clss) if not any(k in c for k in _INLINE_THROW_EXCEPTION_KWS)]
    candidates = non_exc if non_exc else list(range(len(clss)))
    max_prio = max(_CTOR_DOMAIN_PRIORITY.get(classify_rtti_domain(clss[i]), 0) for i in candidates)
    top = [i for i in candidates if _CTOR_DOMAIN_PRIORITY.get(classify_rtti_domain(clss[i]), 0) == max_prio]
    if bases_map and len(top) > 1:
        top_names = {clss[i] for i in top}
        is_base_of_other = {
            b for b in top_names if any(b != d and b in bases_map.get(d, ()) for d in top_names)
        }
        most_derived = [i for i in top if clss[i] not in is_base_of_other]
        if most_derived:
            top = most_derived
    return clss[max(top)]


def detect_static_lib_bands(
    artifact_id: str,
    text_start: int,
    text_end: int,
    funcs: list[dict],
    func_strings: dict[int, list[str]],
    rtti_func_domains: dict[int, set[str]],
    curated_vas: set[int],
    ngp_patched_vas: set[int],
    inferred_rtti_domains: dict[int, str] | None = None,
    rev_direct_call: dict[int, set[int]] | None = None,
) -> list[tuple[int, int, str]]:
    """Detect contiguous statically-linked library bands in .text via 16KB windows, trimming outer
    game-adjacent edges strictly past leading/trailing game anchors without carving pure-lib seams."""
    win_sz = 0x4000
    lib_kw = [
        (
            "d3dx9_lib",
            re.compile(
                r"D3DX|d3dx|Direct3DShaderValidator|ps_1_1|vs_1_1|Shader Assembler|d3dxof\.dll|"
                r"DisableMMX|DisablePSGP|Width too large for libpng|PNG_WRITE_FILLER_SUPPORTED|"
                r"Invalid number of colors in palette|internal error:|internal warning:|"
                r"No IDATs written|Valid palette required|program too complex|"
                r"cannot map this dependent|unexpected #elif|literal values outside range|"
                r"array index out of bounds|intrinsic function '.*' is not|shader cannot compile to|"
                r"exceeded maximum constant register|cannot match lerp",
                re.I,
            ),
        ),
        (
            "zlib_lib",
            re.compile(
                r"\bzlib\b|inflate 1\.|deflate 1\.|incorrect header check|invalid block type|unzip 1\.|"
                r"unknown compression method|invalid window size|oversubscribed dynamic bit|"
                r"oversubscribed distance tree|incomplete distance tree|"
                r"invalid distance(?:s set| code| too far back)|Zip-bug:",
                re.I,
            ),
        ),
        ("lua_vm", re.compile(r"tolua_tbl_|tolua_tag_|LUA_|lua_Debug|escape sequence too large|unexpected `\$'|attempt to (call|index|concatenate|perform arithmetic)", re.I)),
        ("detours_lib", re.compile(r"\.detour\b")),
        ("vorbis_ogg_lib", re.compile(r"Xiph\.Org libVorbis|\bvorbis\b", re.I)),
        ("dxerr9_lib", re.compile(r"The requested COM interface is not available|DXGetError", re.I)),
        ("boost_lib", re.compile(r"boost::|libs\\boost\\|asio::detail|property_tree", re.I)),
        ("crt_static", re.compile(r"runtime error|R60\d\d|Microsoft Visual C\+\+ Runtime Library|pure virtual function call|TLOSS error|SING error|LC_COLLATE|Norwegian-Nynorsk|dbghelp\.dll|ImagehlpApiVersionEx", re.I)),
    ]
    game_kw = re.compile(
        r"\.lsp\b|\.lbs\b|\.sgc\b|\.col\b|\.trk\b|\.dls\b|\.rpl\b|\.sga\b|\.sgs\b|\.fnc\b|"
        r"TrackSettings|PhysicsEngine|AudioFMOD|Pacenote|WiperEngine|CarTire|CarRim|"
        r"NHedgehog::|ForceFeedbackSensitivity_NGP|FixUp|Plugins/NGP|MenuGfx|Menusettings|"
        r"RallySchool|Ghosts/|Maps/Tracks\.ini|g_debris_|START_CLOCK|"
        r"DLS_AS|DLS_CAMERA|DLS_SPLINE|DLS_ANIMATED|CINILoader|dls_[^\\/\s]*\.cpp|"
        r"B_spine01|__world_root__|goodsepia\.hlsl",
        re.I,
    )

    wins: dict[int, dict] = {}
    for w in range(text_start // win_sz * win_sz, text_end, win_sz):
        wins[w] = {"lib": Counter(), "game": 0, "fid_crt": 0, "curated": 0, "ngp_patched": 0, "app_rtti": 0, "fns": 0, "total_bytes": 0}

    fn_has_lib_anchor: dict[int, bool] = {}
    fn_has_game_anchor: dict[int, bool] = {}
    ram_in_text: list[dict] = []

    for fn in funcs:
        if fn["is_external"]:
            continue
        va = fn["va"]
        if not (text_start <= va < text_end):
            continue
        ram_in_text.append(fn)
        w = va // win_sz * win_sz
        st = wins.get(w)
        if st is None:
            continue
        if fn["name"].startswith(("Unwind@", "Catch@", "Catch_All@")) or fn["is_thunk"]:
            continue
        st["fns"] += 1
        st["total_bytes"] += fn["body_bytes"]
        is_game_a = False
        is_lib_a = False
        if va in curated_vas:
            st["curated"] += 1
            is_game_a = True
        if va in ngp_patched_vas:
            st["ngp_patched"] += 1
            is_game_a = True
        doms = rtti_func_domains.get(va, set())
        if any(d not in ("third_party_stl_boost", "signal_slot_glue", "platform_hal") for d in doms):
            is_game_a = True
            if fn["body_bytes"] > 64:
                st["app_rtti"] += 1
        elif inferred_rtti_domains is not None:
            inf_dom = inferred_rtti_domains.get(va)
            if inf_dom and inf_dom not in ("third_party_stl_boost", "signal_slot_glue", "platform_hal"):
                is_game_a = True
        if fn["source"] == "ANALYSIS" and any(
            k in (fn["namespace"] + "::" + fn["name"])
            for k in ("std::", "__CRT", "__SEH", "___scrt", "_security", "malloc", "free", "memcpy", "memset", "strlen", "sprintf", "fopen", "FID_conflict:", "_atexit", "__onexit", "eh_vector", "_wmemchr", "report_failure")
        ):
            st["fid_crt"] += 1
            if not fn["name"].startswith("FID_conflict:"):
                is_lib_a = True
        for s in func_strings.get(va, ()):
            for lname, pat in lib_kw:
                if pat.search(s):
                    st["lib"][lname] += 1
                    is_lib_a = True
            if game_kw.search(s):
                st["game"] += 1
                is_game_a = True
        fn_has_lib_anchor[va] = is_lib_a
        fn_has_game_anchor[va] = is_game_a

    ordered = sorted(wins.keys())
    win_label: dict[int, str | None] = {}
    for w in ordered:
        st = wins[w]
        has_strong_game = st["curated"] > 0 or st["ngp_patched"] >= 2 or st["game"] >= 2 or st["app_rtti"] >= 3
        if has_strong_game:
            win_label[w] = None
            continue
        tot_lib_hits = sum(st["lib"].values())
        if tot_lib_hits >= 2:
            win_label[w] = st["lib"].most_common(1)[0][0]
        elif st["fns"] >= 10 and st["fid_crt"] >= max(8, st["fns"] * 0.25):
            win_label[w] = "crt_static"
        else:
            win_label[w] = None

    last_game_idx = -1
    for idx, w in enumerate(ordered):
        st = wins[w]
        is_tiny_init_tail = st["fns"] > 0 and st["total_bytes"] / st["fns"] < 70 and idx > len(ordered) * 0.85
        if is_tiny_init_tail:
            continue
        if st["curated"] > 0 or st["ngp_patched"] >= 2 or st["game"] >= 2 or st["app_rtti"] >= 3:
            last_game_idx = idx

    tail_indices = list(range(last_game_idx + 1, len(ordered)))
    tail_lib_hits = sum(1 for idx in tail_indices if win_label[ordered[idx]] is not None)
    if last_game_idx >= 0 and tail_lib_hits >= 3 and artifact_id != "ngp_dll":
        cur_lbl = None
        for idx in tail_indices:
            if win_label[ordered[idx]] is not None:
                cur_lbl = win_label[ordered[idx]]
                break
        for idx in tail_indices:
            w = ordered[idx]
            st = wins[w]
            if st["fns"] > 0 and st["total_bytes"] / st["fns"] < 70 and idx > len(ordered) * 0.92 and win_label[w] is None:
                continue
            if win_label[w] is not None:
                cur_lbl = win_label[w]
            elif cur_lbl is not None:
                win_label[w] = cur_lbl

    for idx in range(0, last_game_idx + 1):
        w = ordered[idx]
        if win_label[w] is not None:
            st = wins[w]
            if sum(st["lib"].values()) < 4 and st["fid_crt"] < 15:
                win_label[w] = None

    for idx in range(len(ordered)):
        w = ordered[idx]
        if win_label[w] is not None:
            continue
        st = wins[w]
        if st["curated"] > 0 or st["ngp_patched"] > 0 or st["app_rtti"] >= 2 or st["game"] > 0:
            continue
        prev_lbl = None
        for p in range(idx - 1, max(-1, idx - 4), -1):
            if win_label[ordered[p]] is not None:
                prev_lbl = win_label[ordered[p]]
                break
        next_lbl = None
        for n in range(idx + 1, min(len(ordered), idx + 4)):
            if win_label[ordered[n]] is not None:
                next_lbl = win_label[ordered[n]]
                break
        if prev_lbl and prev_lbl == next_lbl:
            win_label[w] = prev_lbl

    raw_bands: list[tuple[int, int, str]] = []
    for w in ordered:
        lbl = win_label[w]
        if not lbl:
            continue
        s = max(text_start, w)
        e = min(text_end, w + win_sz)
        if raw_bands and raw_bands[-1][2] == lbl and raw_bands[-1][1] == s:
            raw_bands[-1] = (raw_bands[-1][0], e, lbl)
        else:
            raw_bands.append((s, e, lbl))

    ram_in_text.sort(key=lambda fn: fn["va"])
    bands: list[tuple[int, int, str]] = []
    for bi, (s, e, lbl) in enumerate(raw_bands):
        band_fns = [fn for fn in ram_in_text if s <= fn["va"] < e]
        if not band_fns:
            continue
        first_lib_i = next((idx for idx, fn in enumerate(band_fns) if fn_has_lib_anchor.get(fn["va"])), None)
        last_lib_i = next((idx for idx in range(len(band_fns) - 1, -1, -1) if fn_has_lib_anchor.get(band_fns[idx]["va"])), None)
        if first_lib_i is None or last_lib_i is None:
            bands.append((s, e, lbl))
            continue
        adj_prev = bi > 0 and raw_bands[bi - 1][1] == s
        adj_next = bi + 1 < len(raw_bands) and raw_bands[bi + 1][0] == e
        start_i = 0
        trim_s = s
        if not adj_prev and first_lib_i > 0:
            lead_game_indices = [k for k in range(first_lib_i) if fn_has_game_anchor.get(band_fns[k]["va"])]
            if lead_game_indices:
                start_i = lead_game_indices[-1] + 1
                trim_s = band_fns[start_i]["va"]
        trim_e = e
        if not adj_next and last_lib_i < len(band_fns) - 1:
            tail_game_indices = [k for k in range(last_lib_i + 1, len(band_fns)) if fn_has_game_anchor.get(band_fns[k]["va"])]
            if tail_game_indices:
                first_tail_g = tail_game_indices[0]
                end_i = last_lib_i
                if rev_direct_call is not None:
                    band_vas = {band_fns[k]["va"] for k in range(start_i, end_i + 1)}
                    while end_i + 1 < first_tail_g:
                        cand_va = band_fns[end_i + 1]["va"]
                        callers = rev_direct_call.get(cand_va, set())
                        if callers and callers.issubset(band_vas):
                            end_i += 1
                            band_vas.add(cand_va)
                        else:
                            break
                trim_e = band_fns[end_i]["va"] + max(int(band_fns[end_i].get("body_bytes") or 0), 1)
        if trim_e > trim_s:
            bands.append((trim_s, trim_e, lbl))
    return bands


def backfill_ghidra_functions(
    cur: sqlite3.Cursor,
    root: Path,
    exports_dir: Path,
    ensure_revision: Callable[[str, str, str, str | None], str],
) -> int:
    """Insert any RAM functions discovered in Ghidra 12.2 headless exports (e.g. vtable-seeded
    virtual methods) that are absent from earlier REA evidence bundles, BEFORE curated
    symbols.jsonl / claims.jsonl / gaps.jsonl are applied."""
    if not exports_dir.is_dir():
        return 0
    inserted = 0
    for art_id, _rel_path, _bits in GHIDRA_ARTIFACTS:
        exp_path = exports_dir / f"{art_id}.json"
        if not exp_path.is_file():
            continue
        d = json.loads(exp_path.read_text(encoding="utf-8"))
        prog = d["program"]
        art_row = cur.execute("SELECT sha256 FROM artifacts WHERE id = ?", (art_id,)).fetchone()
        if not art_row:
            continue
        if prog.get("sha256") and prog["sha256"].lower() != art_row[0].lower():
            raise RuntimeError(f"SHA-256 mismatch for {exp_path}: export={prog['sha256']} vs artifact={art_row[0]}")
        ghidra_ver = str(prog.get("ghidra_version") or "12.2")
        rev_id = ensure_revision(art_id, "ghidra_headless", ghidra_ver, prog.get("sha256"))
        existing = {
            r[0]
            for r in cur.execute(
                "SELECT entry_va FROM functions WHERE artifact_id = ? AND address_space = 'ram'",
                (art_id,),
            )
        }
        to_insert = []
        for f in d.get("functions") or []:
            if f.get("is_external"):
                continue
            va = int(f["va"])
            if va in existing:
                continue
            body_bytes = int(f.get("body_bytes") or 0)
            ranges = f.get("ranges") or []
            end_va = max((int(r[1]) for r in ranges), default=va + max(body_bytes, 1))
            cls = "thunk" if f.get("is_thunk") else "local"
            tva = int(f["thunk_target_va"]) if f.get("is_thunk") and int(f.get("thunk_target_va", -1)) >= 0 else None
            to_insert.append(
                (
                    art_id,
                    rev_id,
                    "ram",
                    va,
                    end_va,
                    body_bytes,
                    f.get("name") or f"FUN_{va:08x}",
                    cls,
                    tva,
                    None,
                    "not_attempted",
                    "L0",
                    "",
                )
            )
        if to_insert:
            cur.executemany(
                """INSERT INTO functions
                   (artifact_id, revision_id, address_space, entry_va, end_va, size_bytes, name,
                    classification, thunk_target_va, subsystem_id, decompile_status, coverage_level, notes)
                   VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                to_insert,
            )
            inserted += len(to_insert)
    return inserted


def ingest_ghidra_and_triage(
    cur: sqlite3.Cursor,
    root: Path,
    exports_dir: Path,
    ensure_revision: Callable[[str, str, str, str | None], str],
) -> dict[str, int]:
    """Ingest cached Ghidra 12.2 headless JSON exports + PE MSVC RTTI/vtable/ctor scanner
    and populate Schema v2 tables strictly from binary + curated index facts."""
    stats = {
        "exports_loaded": 0,
        "call_edges_added": 0,
        "rtti_classes": 0,
        "vtable_slots": 0,
        "class_ctors": 0,
        "triaged_fns": 0,
    }
    if not exports_dir.is_dir():
        return stats

    valid_subsystems = {r[0] for r in cur.execute("SELECT id FROM subsystems")}

    curated_meta: dict[tuple[str, int], tuple[str, str, str, str]] = {}
    for art, va, name, sub, cov, notes in cur.execute(
        "SELECT artifact_id, entry_va, name, COALESCE(subsystem_id,''), coverage_level, COALESCE(notes,'') "
        "FROM functions WHERE address_space='ram' AND (coverage_level != 'L0' OR subsystem_id IS NOT NULL)"
    ):
        curated_meta[(art, va)] = (name, sub, cov, notes)

    ngp_patched_map: dict[tuple[str, int], tuple[int, str]] = {}
    for target_art, tva, cnt, mods in cur.execute(
        "SELECT target_artifact_id, target_func_va, hook_site_count, COALESCE(ngp_modules,'') "
        "FROM v_ngp_patched_rbr_functions"
    ):
        ngp_patched_map[(target_art, tva)] = (cnt, mods)

    ngp_exeref_targets: set[int] = {
        r[0]
        for r in cur.execute(
            "SELECT DISTINCT target_func_va FROM binary_hooks "
            "WHERE source_artifact_id='ngp_dll' AND target_artifact_id='rbr_sse_non4gb' "
            "AND hook_kind='exe_ref' AND target_func_va IS NOT NULL"
        )
    }

    ngp_rbr_code_patches = cur.execute(
        """
        SELECT target_va, target_func_va, hook_kind, patch_len
        FROM binary_hooks
        WHERE source_artifact_id='ngp_dll' AND target_artifact_id='rbr_sse_non4gb'
          AND hook_kind IN ('call_patch','patch_site','code_patch','inline_jmp')
          AND target_va IS NOT NULL AND target_func_va IS NOT NULL
        """
    ).fetchall()

    hook_handlers: dict[tuple[str, int], str] = {}
    for sart, hva, hk, mods in cur.execute(
        "SELECT source_artifact_id, handler_va, GROUP_CONCAT(DISTINCT hook_kind), GROUP_CONCAT(DISTINCT NULLIF(source_module_label,'')) "
        "FROM binary_hooks WHERE handler_va IS NOT NULL GROUP BY source_artifact_id, handler_va"
    ):
        hook_handlers[(sart, hva)] = f"{hk} [{mods or ''}]"

    hal_dlls = {"D3D9.DLL", "DSOUND.DLL", "DINPUT8.DLL", "USER32.DLL", "GDI32.DLL", "WINMM.DLL", "WS2_32.DLL", "OLE32.DLL", "OLEAUT32.DLL"}
    game_str_re = re.compile(
        r"\.lsp\b|\.lbs\b|\.sgc\b|\.col\b|\.trk\b|\.dls\b|\.rpl\b|\.sga\b|\.sgs\b|\.fnc\b|\.mat\b|\.dds\b|\.tga\b|\.wav\b|\.ogg\b|\.bank\b|\.lua\b|\.ini\b|"
        r"TrackSettings|PhysicsEngine|AudioFMOD|Pacenote|Wiper|CarTire|CarRim|Headlight|Windscreen|Suspension|Drivetrain|Clutch|Turbo|Diff|Brake|Damage|Weather|Rain|Snow|Fog|Spectator|Marshal|RallySchool|Stage|Replay|Ghost|NHedgehog|CLM_|_NGP\b|SetDrawCar|LuaRandom|RX_CONTENT|CollisionModel|MrCarCollision",
        re.I,
    )
    lib_str_re = re.compile(
        r"Direct3DShaderValidator|Shader Assembler|\bzlib\b|inflate 1\.|deflate 1\.|incorrect header check|"
        r"Zip-bug:|\.detour\b|Xiph\.Org libVorbis|DXGetError|boost::|libs\\boost\\|tolua_tbl_|LUA_|runtime error|R60\d\d",
        re.I,
    )
    oos_str_re = re.compile(
        r"DualShock|MemoryUnit|PhysicsDebug|DeveloperSettings|rallysimfans\.hu|rsf_online|anticheat|DxDiag_DirectPlay|szNetworkNotes",
        re.I,
    )
    ngp_infra_str_re = re.compile(
        r"File Header\n|Machine:|boost::asio|boost::property_tree|Fullscreen Window|Center Menu|VirtualProtect|WriteProcessMemory",
        re.I,
    )
    re_tolua_fn = re.compile(r"(?:#ferror|invalid 'self') in function '([^']+)'")
    re_ngp_cpp = re.compile(r"\b(rbr::[A-Za-z0-9_]+(?:::[A-Za-z0-9_~]+)+)\b")
    re_hh_cpp = re.compile(r"\b((?:NHedgehog::)?C?HH_[A-Za-z0-9_]+::[A-Za-z0-9_~]+)\b")
    re_rx_cpp = re.compile(r"\b((?:DLS_[A-Za-z0-9_]+|C[A-Z][A-Za-z0-9_]+)::[A-Za-z0-9_~]+)\b")
    tolua_debug_names = {
        "SetDrawQuadTree",
        "SetDrawDebugRL",
        "SetDrawDiffuse",
        "SetDrawWireframe",
        "SetDrawSingleTexture",
        "SetDrawDoubleTexture",
        "SetDrawVertexColor",
        "SetCameraDebug",
        "SetDrawRenderChunkAABB",
        "SetUseQuadTree",
    }

    rbr_fingerprints: dict[tuple[int, int, str], int] = {}

    for art_id, rel_path, bits in GHIDRA_ARTIFACTS:
        exp_path = exports_dir / f"{art_id}.json"
        if not exp_path.is_file():
            continue
        stats["exports_loaded"] += 1
        d = json.loads(exp_path.read_text(encoding="utf-8"))
        prog = d["program"]
        art_sha = cur.execute("SELECT sha256 FROM artifacts WHERE id = ?", (art_id,)).fetchone()[0]
        if prog.get("sha256") and prog["sha256"].lower() != art_sha.lower():
            raise RuntimeError(f"SHA-256 mismatch for {exp_path}: export={prog['sha256']} vs artifact={art_sha}")

        ghidra_ver = str(prog.get("ghidra_version") or "12.2")
        rev_id = ensure_revision(art_id, "ghidra_headless", ghidra_ver, prog.get("sha256"))
        ev_id = f"ghidra_graph_{art_id}_v1"
        rel_exp = exp_path.relative_to(root).as_posix()
        cur.execute(
            """INSERT OR IGNORE INTO evidence
               (id, artifact_id, revision_id, origin, rea_evidence_id, operation, locator, basis, coverage, limitations)
               VALUES (?, ?, ?, 'ghidra_headless', NULL, 'export_graph', ?, 'observed', 'full_binary_cfg_and_pe_rtti',
                       'Static Ghidra 12.2 headless export + direct PE .rdata MSVC RTTI/vtable scan; indirect/dynamic dispatch beyond vtables is incomplete.')""",
            (ev_id, art_id, rev_id, rel_exp),
        )

        pe_bytes = (root / rel_path).read_bytes()
        _img_base, pe_secs = parse_pe_sections(pe_bytes)
        text_seg = next((s for s in d["segments"] if s["name"] == ".text"), None)
        t_start = text_seg["start"] if text_seg else 0
        t_end = text_seg["end"] if text_seg else 0

        ram_funcs = [f for f in d["functions"] if not f["is_external"]]
        ram_funcs.sort(key=lambda f: f["va"])
        ram_fn_set = {f["va"] for f in ram_funcs}
        ram_fn_by_va = {f["va"]: f for f in ram_funcs}

        # Populate exact non-overlapping functions.size_bytes / end_va and function_ranges (SQI-4)
        ram_fn_ranges = build_ram_fn_ranges(ram_funcs, t_end, pe_bytes, pe_secs, allow_split_slack=False)
        ram_fn_ranges_db = build_ram_fn_ranges(ram_funcs, t_end, pe_bytes, pe_secs, allow_split_slack=True)
        fn_end_by_va: dict[int, int] = {}
        for rs, re_, entry in ram_fn_ranges_db:
            prev_e = fn_end_by_va.get(entry)
            if prev_e is None or re_ > prev_e:
                fn_end_by_va[entry] = re_
        cur.executemany(
            """UPDATE functions
               SET size_bytes = ?, end_va = COALESCE(end_va, ?)
               WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ?""",
            [(f["body_bytes"], fn_end_by_va.get(f["va"], f["va"] + max(f["body_bytes"], 1)), art_id, f["va"]) for f in ram_funcs],
        )
        cur.executemany(
            """INSERT OR IGNORE INTO function_ranges(artifact_id, start_va, end_va, entry_va)
               VALUES (?, ?, ?, ?)""",
            [(art_id, rs, re_, entry) for rs, re_, entry in ram_fn_ranges_db],
        )

        # BM-7: backfill missing segments & strings from Ghidra exports (e.g. ngpfmod_daemon_x64)
        seg_rows = [
            (
                art_id,
                rev_id,
                seg["name"],
                "ram",
                int(seg["start"]),
                int(seg["end"]),
                1 if seg.get("r") else 0,
                1 if seg.get("w") else 0,
                1 if seg.get("x") else 0,
                1 if seg.get("init") else 0,
            )
            for seg in d.get("segments") or []
            if int(seg["end"]) > int(seg["start"])
        ]
        if seg_rows:
            has_segs = cur.execute("SELECT 1 FROM segments WHERE artifact_id = ? LIMIT 1", (art_id,)).fetchone()
            if not has_segs:
                cur.executemany(
                    """INSERT OR IGNORE INTO segments
                       (artifact_id, revision_id, name, address_space, start_va, end_va, readable, writable, executable, initialized)
                       VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                    seg_rows,
                )
        raw_str_rows = [
            (art_id, rev_id, int(s["va"]), s["value"], "US-ASCII", len(s["value"].encode("utf-8", "ignore")))
            for s in d.get("strings") or []
            if s.get("value") is not None
        ]
        if raw_str_rows:
            cur.executemany(
                "INSERT OR IGNORE INTO strings(artifact_id, revision_id, va, value, encoding, byte_length) VALUES (?, ?, ?, ?, ?, ?)",
                raw_str_rows,
            )

        str_by_va = {s["va"]: s["value"] for s in d["strings"]}
        func_str_map: dict[int, list[tuple[int, str]]] = defaultdict(list)
        func_str_vals: dict[int, list[str]] = defaultdict(list)
        for fs in d["func_strings"]:
            val = str_by_va.get(fs["str_va"], "")
            if val:
                func_str_map[fs["func_va"]].append((fs["str_va"], val))
                func_str_vals[fs["func_va"]].append(val)

        if bits == 32:
            rtti_data = parse_msvc32_rtti_and_ctors(pe_bytes, ram_fn_set, ram_fn_ranges)
        else:
            rtti_data = parse_msvc64_rtti_and_ctors(pe_bytes, ram_fn_set, ram_fn_ranges)
            known_vtbls = {c["vtable_va"]: c["demangled"] for c in rtti_data["classes"]}
            for s in d["symbols"]:
                if s["name"] == "vftable" and s["va"] not in known_vtbls:
                    known_vtbls[s["va"]] = s["namespace"]
                    rtti_data["classes"].append(
                        {
                            "raw_mangled": s["namespace"],
                            "demangled": s["namespace"],
                            "bases": [],
                            "vtable_offset": 0,
                            "col_va": 0,
                            "vtable_va": s["va"],
                            "slot_count": 0,
                        }
                    )
            seen_ctors64 = {(vva, fva) for _cn, vva, fva in rtti_data["ctors"]}
            for sr in d["func_sym_refs"]:
                if sr["sym_name"] == "vftable" and (sr["sym_va"], sr["func_va"]) not in seen_ctors64:
                    seen_ctors64.add((sr["sym_va"], sr["func_va"]))
                    cls_nm = known_vtbls.get(sr["sym_va"], sr["sym_ns"])
                    rtti_data["ctors"].append((cls_nm, sr["sym_va"], sr["func_va"]))

        fn_vtable_classes: dict[int, list[tuple[str, int]]] = defaultdict(list)
        for cls_name, _vva, sidx, fva in rtti_data["vtable_slots"]:
            fn_vtable_classes[fva].append((cls_name, sidx))

        fn_ctor_classes: dict[int, list[str]] = defaultdict(list)
        vtable_to_ctors: dict[int, set[int]] = defaultdict(set)
        for cls_name, vva, fva in rtti_data["ctors"]:
            fn_ctor_classes[fva].append(cls_name)
            vtable_to_ctors[vva].add(fva)

        vtable_to_slots: dict[int, list[int]] = defaultdict(list)
        for _cls_name, vva, _sidx, fva in rtti_data["vtable_slots"]:
            vtable_to_slots[vva].append(fva)

        class_bases_map: dict[str, set[str]] = defaultdict(set)
        for c in rtti_data["classes"]:
            class_bases_map[c["demangled"]].update(c["bases"])

        fn_rtti_domains: dict[int, set[str]] = defaultdict(set)
        fn_primary_rtti: dict[int, tuple[str, str, str]] = {}
        for fva in ram_fn_set:
            chosen_ctor: str | None = None
            if fva in fn_ctor_classes:
                clss = fn_ctor_classes[fva]
                for c in clss:
                    fn_rtti_domains[fva].add(classify_rtti_domain(c))
                chosen_ctor = choose_primary_ctor_class(clss, class_bases_map)
            vlist = fn_vtable_classes.get(fva)
            if vlist:
                for c, _ in vlist:
                    fn_rtti_domains[fva].add(classify_rtti_domain(c))
            if vlist and (
                chosen_ctor is None
                or any(sidx > 0 for _, sidx in vlist)
                or chosen_ctor not in {c for c, _ in vlist}
            ):
                vlist_sorted = sorted(
                    vlist,
                    key=lambda x: (-_CTOR_DOMAIN_PRIORITY.get(classify_rtti_domain(x[0]), 0), len(x[0]), x[1]),
                )
                chosen_v, sidx = vlist_sorted[0]
                role = f"vfn_{sidx:02d}" + (f"_shared_x{len(vlist)}" if len(vlist) > 1 else "")
                fn_primary_rtti[fva] = (chosen_v, role, classify_rtti_domain(chosen_v))
            elif chosen_ctor is not None:
                fn_primary_rtti[fva] = (chosen_ctor, "ctor_dtor", classify_rtti_domain(chosen_ctor))

        # Separate true call/tail graph (`direct_call_adj`) from full reference graph (`direct_ref_adj`)
        # so exclusive-callee exclusion closures never follow `fnptr_ref` from patch installers!
        direct_call_adj: dict[int, set[int]] = defaultdict(set)
        rev_direct_call: dict[int, set[int]] = defaultdict(set)
        direct_ref_adj: dict[int, set[int]] = defaultdict(set)
        rev_direct_ref: dict[int, set[int]] = defaultdict(set)
        in_deg: Counter[int] = Counter()
        out_deg: Counter[int] = Counter()
        func_imports_map: dict[int, set[tuple[str, str]]] = defaultdict(set)
        call_edge_rows = []

        # Resolve single-hop and multi-hop import thunks transitively (BM-6) so cached exports
        # populate func_imports even when ExportGraph used non-recursive getThunkedFunction(false).
        thunk_to_ext: dict[int, tuple[str, str]] = {}
        for f in ram_funcs:
            if f["is_thunk"] and f["thunk_target_ext"]:
                dll = (f["thunk_target_ns"] or "").split("::")[0].upper()
                thunk_to_ext[f["va"]] = (dll, f["thunk_target_name"] or "")
        for f in ram_funcs:
            if not f["is_thunk"] or f["va"] in thunk_to_ext:
                continue
            cur_va = f.get("thunk_target_va", -1)
            seen_chain = {f["va"]}
            while cur_va is not None and cur_va >= 0 and cur_va not in seen_chain:
                if cur_va in thunk_to_ext:
                    thunk_to_ext[f["va"]] = thunk_to_ext[cur_va]
                    break
                seen_chain.add(cur_va)
                nxt_fn = ram_fn_by_va.get(cur_va)
                if nxt_fn is None or not nxt_fn["is_thunk"]:
                    break
                if nxt_fn["thunk_target_ext"]:
                    dll = (nxt_fn["thunk_target_ns"] or "").split("::")[0].upper()
                    thunk_to_ext[f["va"]] = (dll, nxt_fn["thunk_target_name"] or "")
                    break
                cur_va = nxt_fn.get("thunk_target_va", -1)

        for ce in d["call_edges"]:
            caller = ce["caller"]
            callee = ce["callee"]
            cext = ce["callee_ext"]
            cname = ce.get("callee_name") or ""
            cns = ce.get("callee_ns") or ""
            raw_kind = ce["kind"]
            cspace, schema_kind = EDGE_KIND_MAP.get(raw_kind, ("external" if cext else "ram", "external" if cext else "direct"))
            call_edge_rows.append((art_id, caller, cspace, callee, cname, cns, schema_kind, ev_id))
            if cext:
                dll = cns.split("::")[0].upper() if cns else ""
                if dll:
                    func_imports_map[caller].add((dll, cname))
            elif callee in ram_fn_set:
                if callee in thunk_to_ext:
                    func_imports_map[caller].add(thunk_to_ext[callee])
                direct_ref_adj[caller].add(callee)
                rev_direct_ref[callee].add(caller)
                if raw_kind in ("call", "call_thunk", "tail_jump"):
                    direct_call_adj[caller].add(callee)
                    rev_direct_call[callee].add(caller)
                out_deg[caller] += 1
                in_deg[callee] += 1

        vtable_adj: dict[int, set[int]] = defaultdict(set)
        for u, vs in direct_ref_adj.items():
            vtable_adj[u].update(vs)
        for vva, ctor_vas in vtable_to_ctors.items():
            for cva in ctor_vas:
                for sva in vtable_to_slots.get(vva, ()):
                    if sva != cva:
                        vtable_adj[cva].add(sva)
                        call_edge_rows.append((art_id, cva, "ram", sva, "", "", "vtable", ev_id))

        eps = [ep["va"] for ep in d.get("entry_points", []) if ep["va"] in ram_fn_set]

        def bfs(adj: dict[int, set[int]], seeds: list[int]) -> set[int]:
            vis: set[int] = set()
            q = deque(seeds)
            while q:
                u = q.popleft()
                if u in vis:
                    continue
                vis.add(u)
                for v in adj.get(u, ()):
                    if v not in vis:
                        q.append(v)
            return vis

        ep_direct = bfs(direct_call_adj, eps)
        ep_vtable = bfs(vtable_adj, eps)

        # Layer A: Cross-binary exact duplicate detection (Warthog NLBLib2 in HedgeHog3D & LocoMotion vs RBR.exe)
        # rbr_fingerprints is populated AFTER rbr_sse_non4gb buckets are computed so DLL functions
        # are never deduplicated onto excluded platform_hal / third_party_lib RBR targets.
        duplicate_of: dict[int, str] = {}
        if art_id in ("hedgehog3d_dll", "locomotion_dll"):
            for f in ram_funcs:
                if f["is_thunk"] or f["name"].startswith(("Unwind@", "Catch@", "Catch_All@")):
                    continue
                if (art_id, f["va"]) in ngp_patched_map:
                    continue
                if curated_meta.get((art_id, f["va"]), ("", "", "L0", ""))[2] in ("L2", "L3", "L4", "G"):
                    continue
                fp = normalized_x86_fingerprint(
                    pe_bytes,
                    pe_secs,
                    f["va"],
                    f["body_bytes"],
                    f["insn_count"],
                    imports=func_imports_map.get(f["va"]),
                    strings=func_str_vals.get(f["va"]),
                )
                if fp and fp in rbr_fingerprints:
                    duplicate_of[f["va"]] = f"rbr_sse_non4gb:0x{rbr_fingerprints[fp]:08x}"

        # Layer B: NGP call_patch bypassed vanilla RBR callees (callsite-granular + indirect-caller safe)
        ngp_bypass_status: dict[int, str] = {}
        if art_id == "rbr_sse_non4gb":
            patched_callsites_by_pair: dict[tuple[int, int], set[int]] = defaultdict(set)
            patched_targets: set[int] = set()
            for tva, tfunc, _hk, _plen in ngp_rbr_code_patches:
                for delta in (-1, 0):
                    cs_va = tva + delta
                    b = read_pe_va(pe_bytes, pe_secs, cs_va, 5)
                    if b and b[0] in (0xE8, 0xE9):
                        rel = struct.unpack_from("<i", b, 1)[0]
                        tgt = (cs_va + 5 + rel) & 0xFFFFFFFF
                        if tgt in ram_fn_set and tgt != tfunc:
                            patched_callsites_by_pair[(tfunc, tgt)].add(cs_va)
                            patched_targets.add(tgt)

            ranges_by_entry: dict[int, list[tuple[int, int]]] = defaultdict(list)
            for rs, re_, entry in ram_fn_ranges_db:
                ranges_by_entry[entry].append((rs, re_))

            def caller_callsites_to_target(caller_va: int, target_va: int) -> set[int]:
                fn_rec = ram_fn_by_va.get(caller_va)
                if not fn_rec:
                    return set()
                intervals = ranges_by_entry.get(caller_va) or [(caller_va, caller_va + fn_rec["body_bytes"])]
                sites: set[int] = set()
                for rs, re_ in intervals:
                    cbytes = read_pe_va(pe_bytes, pe_secs, rs, re_ - rs)
                    if not cbytes:
                        continue
                    for off in range(0, max(0, len(cbytes) - 4)):
                        if cbytes[off] in (0xE8, 0xE9):
                            rel = struct.unpack_from("<i", cbytes, off + 1)[0]
                            if ((rs + off + 5 + rel) & 0xFFFFFFFF) == target_va:
                                sites.add(rs + off)
                return sites

            for vva in patched_targets:
                all_c = rev_direct_call.get(vva, set())
                has_indirect_caller = (vva in fn_vtable_classes) or bool(
                    rev_direct_ref.get(vva, set()) - all_c
                )
                bypassed_callers: set[int] = set()
                for caller_va in all_c:
                    psites = patched_callsites_by_pair.get((caller_va, vva))
                    if not psites:
                        continue
                    all_sites = caller_callsites_to_target(caller_va, vva)
                    if all_sites and all_sites.issubset(psites):
                        bypassed_callers.add(caller_va)
                rem = all_c - bypassed_callers
                is_called_back = (vva in ngp_exeref_targets) or ((art_id, vva) in ngp_patched_map)
                if len(rem) == 0 and len(all_c) > 0 and not has_indirect_caller:
                    ngp_bypass_status[vva] = "ngp_wrapped_live" if is_called_back else "ngp_replaced_dead"
                else:
                    ngp_bypass_status[vva] = "ngp_partially_bypassed"

        # 1-hop exclusive private helper RTTI propagation (true call edges only).
        # Computed before static_lib_bands so outer mixed windows can see exclusive game private helpers,
        # then pruned for functions that remain inside contiguous static library bands.
        _no_priv_prop_domains = ("signal_slot_glue", "third_party_stl_boost", "out_of_scope_remnant", "platform_hal")
        fn_inferred_rtti: dict[int, tuple[str, str, str]] = {}
        for f in ram_funcs:
            va = f["va"]
            if va in fn_primary_rtti or va in duplicate_of:
                continue
            if f["is_thunk"] or f["name"].startswith(("Unwind@", "Catch@", "Catch_All@", "thunk_")):
                continue
            callers = rev_direct_call.get(va, set())
            if not callers:
                continue
            if not all(c in fn_primary_rtti for c in callers):
                continue
            if any("_shared_x" in fn_primary_rtti[c][1] for c in callers):
                continue
            caller_doms = {fn_primary_rtti[c][2] for c in callers}
            if any(d in _no_priv_prop_domains for d in caller_doms):
                continue
            caller_classes = {fn_primary_rtti[c][0] for c in callers}
            if len(caller_classes) == 1:
                cls = next(iter(caller_classes))
                fnptr_callers = rev_direct_ref.get(va, set()) - callers
                if any(
                    fc not in fn_primary_rtti
                    or fn_primary_rtti[fc][0] != cls
                    or "_shared_x" in fn_primary_rtti[fc][1]
                    for fc in fnptr_callers
                ):
                    continue
                fn_inferred_rtti[va] = (cls, "private_helper", classify_rtti_domain(cls))

        curated_vas = {va for (a, va), (_, _, cov, _) in curated_meta.items() if a == art_id and cov in ("L2", "L3", "L4", "G")}
        ngp_patched_vas = {va for (a, va) in ngp_patched_map if a == art_id}
        lib_bands = detect_static_lib_bands(
            art_id,
            t_start,
            t_end,
            ram_funcs,
            func_str_vals,
            fn_rtti_domains,
            curated_vas,
            ngp_patched_vas,
            inferred_rtti_domains={va: dom for va, (_, _, dom) in fn_inferred_rtti.items()},
            rev_direct_call=rev_direct_call,
        )

        def in_lib_band(va: int) -> str | None:
            for s, e, lbl in lib_bands:
                if s <= va < e:
                    return lbl
            return None

        for va in list(fn_inferred_rtti.keys()):
            if in_lib_band(va) is not None:
                del fn_inferred_rtti[va]

        # Layer C: Exclusive pure UI widget-chrome closure in rbr_sse_non4gb (true call edges only).
        ui_exclusive_set: set[int] = set()
        if art_id == "rbr_sse_non4gb":
            for f in ram_funcs:
                va = f["va"]
                if (art_id, va) in ngp_patched_map:
                    continue
                if curated_meta.get((art_id, va), ("", "", "L0", ""))[2] in ("L2", "L3", "L4", "G"):
                    continue
                if any(game_str_re.search(s) for s in func_str_vals.get(va, ())):
                    continue
                r_cls, r_role, r_dom = fn_primary_rtti.get(va) or fn_inferred_rtti.get(va) or ("", "", "")
                all_v_ui_pure = all(
                    classify_rtti_domain(c) == "ui_menu_hud"
                    and not any(k in c for k in _UI_LOGIC_CLASS_KEYWORDS)
                    for c, _ in fn_vtable_classes.get(va, ())
                )
                if (
                    r_dom == "ui_menu_hud"
                    and fn_rtti_domains.get(va, set()) <= {"ui_menu_hud"}
                    and not any(k in r_cls for k in _UI_LOGIC_CLASS_KEYWORDS)
                    and all_v_ui_pure
                    and (r_role == "vfn_00" or f["body_bytes"] <= 256)
                ):
                    ui_exclusive_set.add(va)
            while True:
                added = 0
                for u in list(ui_exclusive_set):
                    for v in direct_call_adj.get(u, ()):
                        if v in ui_exclusive_set or (art_id, v) in ngp_patched_map:
                            continue
                        if curated_meta.get((art_id, v), ("", "", "L0", ""))[2] in ("L2", "L3", "L4", "G"):
                            continue
                        if ram_fn_by_va[v]["body_bytes"] > 256:
                            continue
                        if any(game_str_re.search(s) for s in func_str_vals.get(v, ())):
                            continue
                        vr_cls, _, vr_dom = fn_primary_rtti.get(v) or fn_inferred_rtti.get(v) or ("", "", "")
                        if vr_cls and (vr_dom != "ui_menu_hud" or any(k in vr_cls for k in _UI_LOGIC_CLASS_KEYWORDS)):
                            continue
                        if fn_rtti_domains.get(v) and not (fn_rtti_domains[v] <= {"ui_menu_hud"}):
                            continue
                        if any(any(k in c for k in _UI_LOGIC_CLASS_KEYWORDS) for c, _ in fn_vtable_classes.get(v, ())):
                            continue
                        callers = rev_direct_call.get(v, set())
                        fnptr_callers = rev_direct_ref.get(v, set()) - callers
                        if fnptr_callers and not fnptr_callers.issubset(ui_exclusive_set):
                            continue
                        if callers and callers.issubset(ui_exclusive_set):
                            ui_exclusive_set.add(v)
                            added += 1
                if not added:
                    break

        # Exact string-derived function names
        str_derived_name: dict[int, str] = {}
        tolua_fn_names: dict[int, str] = {}
        for f in ram_funcs:
            va = f["va"]
            strs = func_str_vals.get(va, [])
            if not strs:
                continue
            if art_id == "rbr_sse_non4gb":
                for s in strs:
                    m = re_tolua_fn.search(s)
                    if m:
                        tname = m.group(1)
                        tolua_fn_names[va] = tname
                        str_derived_name[va] = f"tolua::{tname}"
                        break
            elif art_id == "ngp_dll":
                for s in strs:
                    m = re_ngp_cpp.search(s)
                    if m:
                        str_derived_name[va] = m.group(1)
                        break
            elif art_id == "hedgehog3d_dll":
                for s in strs:
                    m = re_hh_cpp.search(s)
                    if m:
                        str_derived_name[va] = m.group(1)
                        break
            elif art_id == "rbr_rx_dll":
                for s in strs:
                    m = re_rx_cpp.search(s)
                    if m:
                        str_derived_name[va] = m.group(1)
                        break

        # Layer D: NGP.dll startup patcher / PE-dumper / status overlay / Boost infra closure
        ngp_infra_set: set[int] = set()
        if art_id == "ngp_dll":
            for f in ram_funcs:
                va = f["va"]
                c_name, _c_sub, c_cov, c_notes = curated_meta.get((art_id, va), ("", "", "L0", ""))
                nlow = c_notes.lower()
                strs = func_str_vals.get(va, [])
                str_set = set(strs)
                is_explicit_non_native = c_cov in ("L3", "L4") and any(
                    k in nlow for k in ("non-native:", "memory patch installer")
                )
                is_ngp_status_menu = (
                    "Next Generation Physics" in str_set
                    and "Patch" in str_set
                    and "Status" in str_set
                    and (c_cov not in ("L2", "L3", "L4", "G") or is_explicit_non_native)
                )
                is_runtime_handler = (art_id, va) in hook_handlers
                if va in NGP_PATCH_INSTALLERS or is_ngp_status_menu:
                    ngp_infra_set.add(va)
                elif is_explicit_non_native or c_name.startswith(
                    ("ngp_install_", "ngp_async_signal_emit", "ngp_memory_patch", "ngp_resolve_")
                ):
                    ngp_infra_set.add(va)
                elif (
                    not is_runtime_handler
                    and c_cov not in ("L2", "L3", "L4", "G")
                    and any(ngp_infra_str_re.search(s) for s in strs)
                    and not any(k in s for s in strs for k in ("_NGP", "AudioFMOD", "CAR_WHEEL", "SpringStiffness", "Tire", "Tyre"))
                ):
                    ngp_infra_set.add(va)

            while True:
                added = 0
                for u in list(ngp_infra_set):
                    for v in direct_call_adj.get(u, ()):
                        if v in ngp_infra_set:
                            continue
                        if (art_id, v) in hook_handlers or v in fn_vtable_classes:
                            continue
                        _, _, vc, vn = curated_meta.get((art_id, v), ("", "", "L0", ""))
                        if vc in ("L2", "L3", "L4", "G") and "non-native:" not in vn.lower():
                            continue
                        if any(game_str_re.search(s) or "object block" in s.lower() or "geom block" in s.lower() for s in func_str_vals.get(v, ())):
                            continue
                        if any(
                            curated_meta.get((art_id, w), ("", "", "L0", ""))[2] in ("L2", "L3", "L4", "G")
                            and "non-native:" not in curated_meta.get((art_id, w), ("", "", "L0", ""))[3].lower()
                            and w not in ngp_infra_set
                            for w in direct_call_adj.get(v, ())
                        ):
                            continue
                        game_str_callees = sum(
                            1
                            for w in direct_call_adj.get(v, ())
                            if any(game_str_re.search(s) for s in func_str_vals.get(w, ()))
                        )
                        if game_str_callees >= 2:
                            continue
                        callers = rev_direct_call.get(v, set())
                        fnptr_callers = rev_direct_ref.get(v, set()) - callers
                        if fnptr_callers and not fnptr_callers.issubset(ngp_infra_set):
                            continue
                        if callers and callers.issubset(ngp_infra_set):
                            ngp_infra_set.add(v)
                            added += 1
                if not added:
                    break

        # Layer E: Exclusive COM HAL subtrees (true call edges only, RTTI-domain & indirect-caller guarded)
        hal_exclusive_set: set[int] = set()
        for f in ram_funcs:
            va = f["va"]
            r_cls, _, r_dom = fn_primary_rtti.get(va) or fn_inferred_rtti.get(va) or ("", "", "")
            all_v_hal = all(classify_rtti_domain(c) == "platform_hal" for c, _ in fn_vtable_classes.get(va, ()))
            if r_dom == "platform_hal" and fn_rtti_domains.get(va, set()) <= {"platform_hal"} and all_v_hal:
                if art_id == "rbr_rx_dll" and r_cls.startswith("MyDirect3D") and f["body_bytes"] > 48:
                    continue
                hal_exclusive_set.add(va)
        while True:
            added = 0
            for u in list(hal_exclusive_set):
                for v in direct_call_adj.get(u, ()):
                    if v in hal_exclusive_set or (art_id, v) in ngp_patched_map or (art_id, v) in hook_handlers:
                        continue
                    if curated_meta.get((art_id, v), ("", "", "L0", ""))[2] in ("L2", "L3", "L4", "G"):
                        continue
                    if any(game_str_re.search(s) for s in func_str_vals.get(v, ())):
                        continue
                    vr_cls, _, vr_dom = fn_primary_rtti.get(v) or fn_inferred_rtti.get(v) or ("", "", "")
                    if vr_cls and vr_dom != "platform_hal":
                        continue
                    if fn_rtti_domains.get(v) and not (fn_rtti_domains[v] <= {"platform_hal"}):
                        continue
                    if v in fn_vtable_classes and vr_dom != "platform_hal":
                        continue
                    callers = rev_direct_call.get(v, set())
                    fnptr_callers = rev_direct_ref.get(v, set()) - callers
                    if fnptr_callers and not fnptr_callers.issubset(hal_exclusive_set):
                        continue
                    if callers and callers.issubset(hal_exclusive_set):
                        hal_exclusive_set.add(v)
                        added += 1
            if not added:
                break

        def is_pure_jmp_thunk(va: int, body_b: int, g_is_thunk: int, gname: str) -> bool:
            if not (g_is_thunk or gname.startswith("thunk_")):
                return False
            max_b = 8 if bits == 64 else 6
            if body_b > max_b:
                return False
            b = read_pe_va(pe_bytes, pe_secs, va, min(body_b, 3))
            if not b:
                return True
            if b[0] in (0xE9, 0xEB):
                return True
            if len(b) >= 2 and b[0] == 0xFF and b[1] == 0x25:
                return True
            if bits == 64 and len(b) >= 3 and b[0] == 0x48 and b[1] == 0xFF and b[2] == 0x25:
                return True
            return False

        # First-pass direct classification for every RAM function (purely binary + curated symbols!)
        fn_bucket: dict[int, tuple[str, str]] = {}
        for f in ram_funcs:
            va = f["va"]
            gname = f["name"]
            gns = f["namespace"]
            gsrc = f["source"]
            is_eh = 1 if gname.startswith(("Unwind@", "Catch@", "Catch_All@")) else 0
            body_b = f["body_bytes"]
            is_thunk = 1 if is_pure_jmp_thunk(va, body_b, f["is_thunk"], gname) else 0

            _c_name, _c_sub, c_cov, c_notes = curated_meta.get((art_id, va), ("", "", "L0", ""))
            notes_low = c_notes.lower()
            c_non_native = 1 if (c_cov in ("L3", "L4") and any(k in notes_low for k in ("non-native:", "win32-only", "d3d9-only", "dsound-only"))) else 0
            is_patched = 1 if (art_id, va) in ngp_patched_map else 0
            is_handler = 1 if (art_id, va) in hook_handlers else 0
            bypass = ngp_bypass_status.get(va, "")

            r_cls, _r_role, r_dom = fn_primary_rtti.get(va) or fn_inferred_rtti.get(va) or ("", "", "")
            strs = func_str_vals.get(va, [])
            imps = func_imports_map.get(va, set())
            imp_dlls = {dll for dll, _ in imps}
            hal_apis = {api for dll, api in imps if dll in hal_dlls}
            band = in_lib_band(va)

            has_game_str = any(game_str_re.search(s) for s in strs)
            has_lib_str = any(lib_str_re.search(s) for s in strs)
            has_oos_str = any(oos_str_re.search(s) for s in strs)
            has_str_name = bool(str_derived_name.get(va))
            calls_curated_game = any(
                curated_meta.get((art_id, c), ("", "", "L0", ""))[2] in ("L2", "L3", "L4", "G")
                for c in direct_call_adj.get(va, ())
            )
            calls_game_named = any(
                bool(str_derived_name.get(c)) or (c in fn_primary_rtti and fn_primary_rtti[c][2] not in ("third_party_stl_boost", "signal_slot_glue", "platform_hal"))
                for c in direct_call_adj.get(va, ())
            )
            has_non_hal_user32_only = bool(hal_apis) and hal_apis.issubset(_NON_HAL_ONLY_USER32_APIS)

            if is_eh:
                bucket, reason = "compiler_eh_thunk", "msvc_eh_funclet"
            elif is_thunk and not (c_cov in ("L2", "L3", "L4", "G") and not c_non_native):
                bucket, reason = "compiler_eh_thunk", "jmp_thunk"
            elif gsrc == "ANALYSIS" and not (c_cov in ("L2", "L3", "L4", "G") and not c_non_native) and any(
                k in gname
                for k in ("__SEH_", "__security_", "__CRT_INIT", "_atexit", "__onexit", "__ArrayUnwind", "eh_vector_", "report_failure", "___report_", "__chkstk", "_alloca_probe", "_ftol")
            ):
                bucket, reason = "compiler_eh_thunk", "crt_compiler_helper"
            elif r_dom == "third_party_stl_boost":
                bucket, reason = "third_party_lib", f"rtti_stl_boost:{r_cls}"
            elif (
                band is not None
                and not (r_dom and r_dom not in ("third_party_stl_boost", "signal_slot_glue"))
                and c_cov not in ("L2", "L3", "L4", "G")
                and not has_game_str
                and not has_str_name
                and not is_patched
                and not is_handler
            ):
                bucket, reason = "third_party_lib", f"static_lib_band:{band}"
            elif va in duplicate_of:
                bucket, reason = "cross_binary_duplicate", f"dup_of:{duplicate_of[va]}"
            elif va in ngp_infra_set:
                bucket, reason = "plugin_infra_or_patcher", ("ngp_patch_installer" if va in NGP_PATCH_INSTALLERS else "ngp_infra_telemetry_or_async")
            elif c_cov in ("L2", "L3", "L4", "G") and not c_non_native:
                bucket, reason = "in_scope_game", f"curated_{c_cov}"
            elif c_non_native:
                bucket, reason = "platform_hal", "curated_non_native_or_subsumed"
            elif bypass == "ngp_replaced_dead" and not is_patched:
                bucket, reason = "replaced_by_ngp", "all_static_callers_patched_no_exeref"
            elif tolua_fn_names.get(va) in tolua_debug_names:
                bucket, reason = "out_of_scope", f"tolua_debug_toggle:{tolua_fn_names[va]}"
            elif is_patched:
                bucket, reason = "in_scope_game", "ngp_patched_target"
            elif va in ui_exclusive_set:
                bucket, reason = "ui_menu_widget", (f"ui_rtti:{r_cls}" if r_cls else "ui_exclusive_helper")
            elif r_dom == "out_of_scope_remnant" or (has_oos_str and not has_game_str):
                bucket, reason = "out_of_scope", f"remnant_or_oos:{r_cls or 'string'}"
            elif has_lib_str and not has_game_str and not r_cls:
                bucket, reason = "third_party_lib", "lib_string_ref"
            elif gsrc == "ANALYSIS" and not r_cls and not has_game_str and not calls_curated_game and not calls_game_named and (
                gns.startswith(("std::", "boost::"))
                or (gname.startswith("FID_conflict:") and gns not in ("", "Global"))
                or gname.startswith(("??", "_malloc", "_free", "_memcpy", "_memset", "_memmove", "_strlen", "_strcmp", "_strcpy", "_sprintf", "_fopen", "_fclose"))
                or "std::" in gns
            ):
                bucket, reason = "third_party_lib", f"ghidra_fid:{gns or gname}"
            elif r_dom == "signal_slot_glue" and (_r_role.startswith("vfn_") or body_b <= 96):
                bucket, reason = "trivial_or_signal_glue", f"signal_slot_rtti:{r_cls}"
            elif va in hal_exclusive_set:
                bucket, reason = "platform_hal", f"hal_rtti_or_subtree:{r_cls or 'callee'}"
            elif r_cls:
                bucket, reason = "in_scope_game", (
                    "app_rtti:signal_host_ctor" if r_dom == "signal_slot_glue" else f"app_rtti:{r_dom}"
                )
            elif has_game_str:
                bucket, reason = "in_scope_game", "game_string_ref"
            elif is_handler:
                bucket, reason = "in_scope_game", "plugin_hook_handler"
            elif (imp_dlls & hal_dlls) and not has_game_str and not (body_b > 256 and (calls_curated_game or has_non_hal_user32_only)):
                reason = "hal_import_large_spotcheck" if body_b > 256 else "hal_import_direct"
                bucket = "platform_hal"
            elif body_b <= 24 and out_deg[va] == 0:
                bucket, reason = "trivial_or_signal_glue", "tiny_leaf_<=24B"
            else:
                bucket, reason = "unclassified_app", "no_direct_anchor"

            fn_bucket[va] = (bucket, reason)

        # Call-graph propagation for unclassified_app
        in_scope_seeds = [va for va, (b, _) in fn_bucket.items() if b == "in_scope_game"]
        q = deque(in_scope_seeds)
        seen_prop = set(in_scope_seeds)
        while q:
            u = q.popleft()
            for v in vtable_adj.get(u, ()):
                if v in seen_prop or v not in fn_bucket:
                    continue
                if fn_bucket[v][0] == "unclassified_app":
                    fn_bucket[v] = ("in_scope_game", "callee_of_in_scope")
                    seen_prop.add(v)
                    q.append(v)

        for _ in range(3):
            changed = 0
            for va, (b, _) in list(fn_bucket.items()):
                if b != "unclassified_app":
                    continue
                if any(fn_bucket.get(c, ("", ""))[0] == "in_scope_game" for c in direct_ref_adj.get(va, set())):
                    fn_bucket[va] = ("in_scope_game", "caller_of_in_scope")
                    changed += 1
            if not changed:
                break

        # Propagate replaced_by_ngp to exclusive private callees of dead replaced functions
        if art_id == "rbr_sse_non4gb":
            dead_set = {va for va, (b, _) in fn_bucket.items() if b == "replaced_by_ngp"}
            while True:
                added = 0
                for u in list(dead_set):
                    for v in direct_call_adj.get(u, ()):
                        if v in dead_set or v not in fn_bucket:
                            continue
                        if fn_bucket[v][0] not in ("in_scope_game", "unclassified_app"):
                            continue
                        if (art_id, v) in ngp_patched_map or v in ngp_exeref_targets:
                            continue
                        if curated_meta.get((art_id, v), ("", "", "L0", ""))[2] in ("L2", "L3", "L4", "G"):
                            continue
                        if v in fn_vtable_classes:
                            continue
                        callers = rev_direct_call.get(v, set())
                        if rev_direct_ref.get(v, set()) - callers:
                            continue
                        if callers and callers.issubset(dead_set):
                            fn_bucket[v] = ("replaced_by_ngp", "exclusive_callee_of_replaced")
                            dead_set.add(v)
                            added += 1
                if not added:
                    break

        # Index active rbr_sse_non4gb fingerprints AFTER final buckets are settled (TPE-5)
        if art_id == "rbr_sse_non4gb":
            for f in ram_funcs:
                va = f["va"]
                if fn_bucket[va][0] not in ("in_scope_game", "unclassified_app"):
                    continue
                if f["is_thunk"] or f["name"].startswith(("Unwind@", "Catch@", "Catch_All@")):
                    continue
                fp = normalized_x86_fingerprint(
                    pe_bytes,
                    pe_secs,
                    va,
                    f["body_bytes"],
                    f["insn_count"],
                    imports=func_imports_map.get(va),
                    strings=func_str_vals.get(va),
                )
                if fp and fp not in rbr_fingerprints:
                    rbr_fingerprints[fp] = va

        # Connected components ("islands") strictly over active (in_scope_game, unclassified_app) nodes,
        # keyed by stable content-anchored `island_id = min(comp)` (TGR-2).
        active_nodes = {va for va, (b, _) in fn_bucket.items() if b in ("in_scope_game", "unclassified_app")}
        undir: dict[int, set[int]] = defaultdict(set)
        for u in active_nodes:
            for v in vtable_adj.get(u, ()):
                if v in active_nodes:
                    undir[u].add(v)
                    undir[v].add(u)

        fn_island: dict[int, int] = {}
        islands_rows = []
        for u in sorted(active_nodes):
            if u in fn_island:
                continue
            comp = []
            dq = deque([u])
            seen_comp = {u}
            while dq:
                x = dq.popleft()
                comp.append(x)
                for y in undir.get(x, ()):
                    if y not in seen_comp:
                        seen_comp.add(y)
                        dq.append(y)
            iid = min(comp)
            for x in comp:
                fn_island[x] = iid
            tot_b = sum(ram_fn_by_va[x]["body_bytes"] for x in comp)
            l34_c = sum(1 for x in comp if curated_meta.get((art_id, x), ("", "", "L0", ""))[2] in ("L3", "L4"))
            pat_c = sum(1 for x in comp if (art_id, x) in ngp_patched_map)
            dom_b = Counter(fn_bucket[x][0] for x in comp).most_common(1)[0][0]
            cls_cnt: Counter[str] = Counter()
            sub_cnt: Counter[str] = Counter()
            str_list: list[str] = []
            for x in comp:
                rc = (fn_primary_rtti.get(x) or fn_inferred_rtti.get(x) or ("", "", ""))[0]
                if rc:
                    cls_cnt[rc] += 1
                cs = curated_meta.get((art_id, x), ("", "", "L0", ""))[1]
                if cs:
                    sub_cnt[cs] += 1
                for s in func_str_vals.get(x, ())[:2]:
                    if len(str_list) < 8 and len(s) >= 4:
                        str_list.append(s[:50])
            islands_rows.append(
                (
                    art_id,
                    iid,
                    len(comp),
                    tot_b,
                    l34_c,
                    pat_c,
                    dom_b,
                    ", ".join(f"{k}({v})" for k, v in cls_cnt.most_common(6)),
                    ", ".join(f"{k}({v})" for k, v in sub_cnt.most_common(4)),
                    " | ".join(dict.fromkeys(str_list[:5])),
                )
            )

        # Infer canonical subsystem (mapped strictly onto subsystems.id)
        inferred_sub: dict[int, str] = {}
        rtti_dom_to_sub = {
            "physics_vehicle": "physics_ngp",
            "rendering_fx": "rendering",
            "animation": "animation_locomotion",
            "audio_pacenote": "audio_fmod",
            "input_ffb": "input_ffb_plugins",
            "replay_ghost": "race_loop_ui",
            "gameplay_world": "race_loop_ui",
            "ui_menu_hud": "race_loop_ui",
        }
        for f in ram_funcs:
            va = f["va"]
            _, c_sub, _, _ = curated_meta.get((art_id, va), ("", "", "L0", ""))
            if c_sub and c_sub in valid_subsystems:
                inferred_sub[va] = c_sub
                continue
            r_cls, _, r_dom = fn_primary_rtti.get(va) or fn_inferred_rtti.get(va) or ("", "", "")
            strs_joined = " ".join(func_str_vals.get(va, []))
            p_mods = ngp_patched_map.get((art_id, va), (0, ""))[1]

            if art_id == "rbr_rx_dll":
                inferred_sub[va] = "btb_rx_stages"
            elif art_id == "locomotion_dll":
                inferred_sub[va] = "animation_locomotion"
            elif art_id == "ngpfmod_daemon_x64":
                inferred_sub[va] = "audio_fmod"
            elif art_id == "hedgehog3d_dll":
                if any(k in (r_cls + " " + strs_joined) for k in ("Collision", "AABB")):
                    inferred_sub[va] = "collision_stage"
                elif any(k in r_cls for k in ("DiskLoader", "File")):
                    inferred_sub[va] = "assets_vfs"
                elif "Animation" in r_cls:
                    inferred_sub[va] = "animation_locomotion"
                else:
                    inferred_sub[va] = "rendering"
            elif r_cls.startswith("CCarSound"):
                inferred_sub[va] = "audio_fmod"
            elif "Pacenote" in r_cls or "Pacenote" in strs_joined or "PACENOTES" in strs_joined:
                inferred_sub[va] = "input_ffb_plugins"
            elif r_dom in rtti_dom_to_sub:
                inferred_sub[va] = rtti_dom_to_sub[r_dom]
            elif "Sound" in p_mods or any(k in strs_joined for k in ("AudioFMOD", ".bank", ".ogg", "audio\\cars", "MUSICPC")):
                inferred_sub[va] = "audio_fmod"
            elif any(k in strs_joined for k in ("_NGP", "SpringStiffness", "CenterDiff", "Rebound", "FastBump", "MaxSteeringLock", "WheelInertia")):
                inferred_sub[va] = "physics_ngp"
            elif any(k in strs_joined for k in (".dls", ".trk", ".col", ".mat", "TrackWeather", "TrackSettings", "object block", "geom block")):
                inferred_sub[va] = "collision_stage"
            elif any(k in strs_joined for k in ("DIGIDASH", "FRCFEEDBK", "I_STEER", "ForceFeedback")):
                inferred_sub[va] = "input_ffb_plugins"
            elif any(k in strs_joined for k in (".lbs", ".sgc", ".dds", ".hlsl", "Wiper", "Splash", "g_debris_", "flare", "START_CLOCK")):
                inferred_sub[va] = "rendering"
            elif any(k in strs_joined for k in ("Rally", "Stage", "Season", "Replay", "Ghost", "S_YARD_TRIAL", "RS_RVWL", "CApplication::Tic", "Menu")):
                inferred_sub[va] = "race_loop_ui"
            elif any(k in strs_joined for k in (".ini", ".rbz", ".dat", "Cars.ini", "Tracks.ini")):
                inferred_sub[va] = "assets_vfs"

        for _ in range(2):
            updates: dict[int, str] = {}
            for f in ram_funcs:
                va = f["va"]
                if va in inferred_sub:
                    continue
                if fn_bucket[va][0] not in ("in_scope_game", "unclassified_app"):
                    continue
                nbrs = list(direct_ref_adj.get(va, ())) + list(rev_direct_ref.get(va, ()))
                votes = Counter(
                    inferred_sub[n]
                    for n in nbrs
                    if n in inferred_sub and fn_bucket.get(n, ("", ""))[0] in ("in_scope_game", "unclassified_app")
                )
                if votes:
                    top_sub, top_cnt = votes.most_common(1)[0]
                    if top_cnt / sum(votes.values()) >= 0.6:
                        updates[va] = top_sub
            inferred_sub.update(updates)
            if not updates:
                break

        # Insert mechanical & triage tables
        cur.executemany(
            """INSERT OR IGNORE INTO call_edges
               (artifact_id, caller_va, callee_space, callee_va, callee_name, callee_ns, edge_kind, evidence_id)
               VALUES (?, ?, ?, ?, ?, ?, ?, ?)""",
            call_edge_rows,
        )
        stats["call_edges_added"] += len(call_edge_rows)

        cur.executemany(
            "INSERT OR IGNORE INTO static_lib_bands(artifact_id, start_va, end_va, lib_label) VALUES (?, ?, ?, ?)",
            [(art_id, s, e, lbl) for s, e, lbl in lib_bands],
        )

        rtti_cls_rows = []
        for c in rtti_data["classes"]:
            vva = c["vtable_va"]
            ctors_set = vtable_to_ctors.get(vva, set())
            slots_set = set(vtable_to_slots.get(vva, ()))
            own_fns = ctors_set | slots_set
            cov_c = sum(1 for x in own_fns if curated_meta.get((art_id, x), ("", "", "L0", ""))[2] in ("L3", "L4"))
            own_b = sum(ram_fn_by_va[x]["body_bytes"] for x in own_fns if x in ram_fn_by_va)
            rtti_cls_rows.append(
                (
                    art_id,
                    vva,
                    c["col_va"],
                    c["vtable_offset"],
                    c["demangled"],
                    c["raw_mangled"],
                    classify_rtti_domain(c["demangled"]),
                    json.dumps(c["bases"]),
                    c["slot_count"],
                    len(ctors_set),
                    cov_c,
                    own_b,
                    ev_id,
                )
            )
        cur.executemany(
            """INSERT OR IGNORE INTO rtti_classes
               (artifact_id, vtable_va, col_va, vtable_offset, demangled_name, raw_mangled, domain,
                bases_json, slot_count, ctor_count, covered_fns, total_own_bytes, evidence_id)
               VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
            rtti_cls_rows,
        )
        stats["rtti_classes"] += len(rtti_cls_rows)

        cur.executemany(
            "INSERT OR IGNORE INTO vtable_slots(artifact_id, class_name, vtable_va, slot_idx, func_va, evidence_id) VALUES (?, ?, ?, ?, ?, ?)",
            [(art_id, cn, vva, sidx, fva, ev_id) for cn, vva, sidx, fva in rtti_data["vtable_slots"]],
        )
        stats["vtable_slots"] += len(rtti_data["vtable_slots"])

        cur.executemany(
            "INSERT OR IGNORE INTO class_ctors(artifact_id, class_name, vtable_va, func_va, evidence_id) VALUES (?, ?, ?, ?, ?)",
            [(art_id, cn, vva, fva, ev_id) for cn, vva, fva in rtti_data["ctors"]],
        )
        stats["class_ctors"] += len(rtti_data["ctors"])

        cur.executemany(
            "INSERT OR IGNORE INTO func_strings(artifact_id, func_va, str_va, value, evidence_id) VALUES (?, ?, ?, ?, ?)",
            [(art_id, fva, sva, val, ev_id) for fva, pairs in func_str_map.items() for sva, val in pairs],
        )

        cur.executemany(
            "INSERT OR IGNORE INTO func_imports(artifact_id, func_va, dll_name, api_name, evidence_id) VALUES (?, ?, ?, ?, ?)",
            [(art_id, fva, dll, api, ev_id) for fva, pairs in func_imports_map.items() for dll, api in pairs],
        )

        triage_rows = []
        for f in ram_funcs:
            va = f["va"]
            gname = f["name"]
            gns = f["namespace"]
            gsrc = f["source"]
            is_eh = 1 if gname.startswith(("Unwind@", "Catch@", "Catch_All@")) else 0
            is_thunk = 1 if is_pure_jmp_thunk(va, f["body_bytes"], f["is_thunk"], gname) else 0
            c_name, _c_sub, _c_cov, _c_notes = curated_meta.get((art_id, va), ("", "", "L0", ""))
            p_info = ngp_patched_map.get((art_id, va))
            is_patched = 1 if p_info else 0
            p_sites = p_info[0] if p_info else 0
            p_mods = p_info[1] if p_info else ""
            is_handler = 1 if (art_id, va) in hook_handlers else 0
            r_cls, r_role, r_dom = fn_primary_rtti.get(va) or fn_inferred_rtti.get(va) or ("", "", "")
            s_name = str_derived_name.get(va, "")
            bucket, reason = fn_bucket[va]

            if c_name and not c_name.startswith("FUN_"):
                disp = c_name
            elif s_name:
                disp = s_name
            elif r_cls:
                disp = f"{r_cls}::{r_role}"
            elif gsrc != "DEFAULT" and not gname.startswith("FUN_"):
                disp = f"{gns}::{gname}" if (gns and gns != "Global") else gname
            else:
                disp = gname

            sub_val = inferred_sub.get(va)
            if sub_val not in valid_subsystems:
                sub_val = None

            triage_rows.append(
                (
                    art_id,
                    va,
                    gname,
                    gns,
                    gsrc,
                    is_thunk,
                    is_eh,
                    f["body_bytes"],
                    f["body_ranges"],
                    f["insn_count"],
                    f["indirect_calls"],
                    in_deg[va],
                    out_deg[va],
                    r_cls,
                    r_role,
                    r_dom,
                    s_name,
                    disp,
                    sub_val,
                    is_patched,
                    p_sites,
                    p_mods,
                    ngp_bypass_status.get(va, ""),
                    is_handler,
                    1 if va in ep_direct else 0,
                    1 if va in ep_vtable else 0,
                    duplicate_of.get(va, ""),
                    bucket,
                    reason,
                    fn_island.get(va),
                )
            )
        # Synthesize function_triage rows for curated functions (e.g. rbr_rx_dll naked trampolines)
        # that exist in `functions` but were missed as formal procedures by Ghidra exports (BM-5).
        for (c_art, c_va), (c_name, c_sub, c_cov, c_notes) in sorted(curated_meta.items()):
            if c_art != art_id or c_va in ram_fn_set:
                continue
            notes_low = c_notes.lower()
            c_non_native = c_cov in ("L3", "L4") and any(
                k in notes_low for k in ("non-native:", "win32-only", "d3d9-only", "dsound-only")
            )
            bucket = "platform_hal" if c_non_native else "in_scope_game"
            reason = "curated_non_native_or_subsumed" if c_non_native else f"curated_{c_cov}_synthesized"
            est_bytes = 1
            raw_probe = read_pe_va(pe_bytes, pe_secs, c_va, 64)
            if raw_probe:
                cc_at = raw_probe.find(b"\xCC")
                est_bytes = max(1, cc_at if cc_at > 0 else len(raw_probe))
            sub_val = c_sub if c_sub in valid_subsystems else None
            synth_island = c_va if bucket in ("in_scope_game", "unclassified_app") else None
            if synth_island is not None:
                islands_rows.append(
                    (
                        art_id,
                        synth_island,
                        1,
                        est_bytes,
                        1 if c_cov in ("L3", "L4") else 0,
                        1 if (art_id, c_va) in ngp_patched_map else 0,
                        bucket,
                        "",
                        f"{sub_val}(1)" if sub_val else "",
                        "",
                    )
                )
            triage_rows.append(
                (
                    art_id,
                    c_va,
                    c_name,
                    "Global",
                    "USER_DEFINED",
                    0,
                    0,
                    est_bytes,
                    1,
                    0,
                    0,
                    0,
                    0,
                    "",
                    "",
                    "",
                    "",
                    c_name,
                    sub_val,
                    1 if (art_id, c_va) in ngp_patched_map else 0,
                    ngp_patched_map.get((art_id, c_va), (0, ""))[0],
                    ngp_patched_map.get((art_id, c_va), (0, ""))[1],
                    "",
                    1 if (art_id, c_va) in hook_handlers else 0,
                    0,
                    0,
                    "",
                    bucket,
                    reason,
                    synth_island,
                )
            )
            cur.execute(
                "UPDATE functions SET size_bytes = COALESCE(size_bytes, ?), end_va = COALESCE(end_va, ?) WHERE artifact_id = ? AND address_space = 'ram' AND entry_va = ?",
                (est_bytes, c_va + est_bytes, art_id, c_va),
            )
            cur.execute(
                "INSERT OR IGNORE INTO function_ranges(artifact_id, start_va, end_va, entry_va) VALUES (?, ?, ?, ?)",
                (art_id, c_va, c_va + est_bytes, c_va),
            )

        cur.executemany(
            """INSERT OR IGNORE INTO function_triage
               (artifact_id, entry_va, ghidra_name, ghidra_ns, ghidra_source, is_thunk, is_eh,
                body_bytes, body_ranges, insn_count, indirect_calls, in_deg, out_deg,
                rtti_class, rtti_role, rtti_domain, string_derived_name, display_name,
                inferred_subsystem, is_ngp_patched, ngp_patch_sites, ngp_patch_modules,
                ngp_bypass_status, is_hook_handler, ep_direct_reachable, ep_vtable_reachable,
                duplicate_of, triage_bucket, triage_reason, island_id)
               VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)""",
            triage_rows,
        )
        stats["triaged_fns"] += len(triage_rows)

        cur.executemany(
            """INSERT OR IGNORE INTO call_islands
               (artifact_id, island_id, fn_count, total_bytes, l34_count, ngp_patched_count,
                dominant_bucket, top_classes, top_subsystems, top_strings)
               VALUES (?,?,?,?,?,?,?,?,?,?)""",
            islands_rows,
        )

    return stats
