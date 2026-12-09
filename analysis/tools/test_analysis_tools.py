#!/usr/bin/env python3
"""Fixture-based unit tests for RBR's analysis tooling:
`graph_triage.py`, `build_map.py`, `build_codeql_map.py`, and `map_query.py`.

Strictly self-contained in temporary directories; never mutates tracked files or `analysis/recovery/index.sqlite`.
"""

from __future__ import annotations

import hashlib
import io
import json
import os
import sqlite3
import struct
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest import mock

TOOLS_DIR = Path(__file__).resolve().parent
ROOT = TOOLS_DIR.parent.parent
SCHEMA_PATH = ROOT / "analysis" / "recovery" / "schema.sql"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import build_codeql_map  # noqa: E402
import build_map  # noqa: E402
import graph_triage  # noqa: E402
import map_query  # noqa: E402
import rust_inventory  # noqa: E402


def _build_synthetic_pe32(
    *,
    image_base: int = 0x10000000,
    text_rva: int = 0x1000,
    rdata_rva: int = 0x2000,
    text_payload: bytes = b"\x90" * 0x200,
    rdata_payload: bytes = b"\x00" * 0x400,
) -> bytes:
    """Build a minimal valid PE32 image with `.text` and `.rdata` sections for deterministic unit tests."""
    dos_hdr = bytearray(0x80)
    dos_hdr[0:2] = b"MZ"
    struct.pack_into("<I", dos_hdr, 0x3C, 0x80)

    pe_sig = b"PE\x00\x00"
    coff = struct.pack("<HHIIIHH", 0x014C, 2, 0, 0, 0, 0xE0, 0x0102)
    opt = bytearray(0xE0)
    struct.pack_into("<H", opt, 0, 0x010B)  # PE32 magic
    struct.pack_into("<I", opt, 28, image_base)

    text_off = 0x400
    text_padded = text_payload.ljust(0x400, b"\x00")
    rdata_off = text_off + len(text_padded)
    rdata_padded = rdata_payload.ljust(0x400, b"\x00")

    def sec_hdr(name: bytes, vsz: int, vaddr: int, rsz: int, rptr: int, chars: int) -> bytes:
        return struct.pack("<8sIIIIIIHHI", name.ljust(8, b"\x00"), vsz, vaddr, rsz, rptr, 0, 0, 0, 0, chars)

    secs = (
        sec_hdr(b".text", len(text_padded), text_rva, len(text_padded), text_off, 0x60000020)
        + sec_hdr(b".rdata", len(rdata_padded), rdata_rva, len(rdata_padded), rdata_off, 0x40000040)
    )
    hdrs = bytes(dos_hdr) + pe_sig + coff + bytes(opt) + secs
    assert len(hdrs) <= text_off
    return hdrs.ljust(text_off, b"\x00") + text_padded + rdata_padded


def _build_synthetic_rtti_pe32() -> tuple[bytes, int, int, int, int]:
    """Create a PE32 with a real 32-bit MSVC RTTI class `CBase -> CCarPhysics`, 2 vtable slots, and 1 ctor."""
    image_base = 0x10000000
    text_va = image_base + 0x1000
    rdata_va = image_base + 0x2000

    ctor_va = text_va + 0x00
    vfn0_va = text_va + 0x40
    vfn1_va = text_va + 0x80

    # Lay out .rdata structures:
    # 0x000: TypeDescriptor for CCarPhysics (.?AVCCarPhysics@@\0 at +8)
    # 0x040: TypeDescriptor for CBase (.?AVCBase@@\0 at +8)
    # 0x080: BaseClassDescriptor[0] -> td_derived
    # 0x0A0: BaseClassDescriptor[1] -> td_base
    # 0x0C0: BaseClassArray -> [bcd0, bcd1]
    # 0x0D0: ClassHierarchyDescriptor (sig=0, attr=0, num_bases=2, pBaseArr)
    # 0x0F0: CompleteObjectLocator (sig=0, voff=0, cdoff=0, pTD=td_derived, pCHD=chd)
    # 0x120: vtable meta pointer (col_va), followed at 0x124 by [vfn0_va, vfn1_va, 0]
    rdata = bytearray(0x400)
    td_derived = rdata_va + 0x000
    td_base = rdata_va + 0x040
    bcd0 = rdata_va + 0x080
    bcd1 = rdata_va + 0x0A0
    barr = rdata_va + 0x0C0
    chd = rdata_va + 0x0D0
    col = rdata_va + 0x0F0
    vtable_va = rdata_va + 0x124

    rdata[0x008 : 0x008 + len(b".?AVCCarPhysics@@\x00")] = b".?AVCCarPhysics@@\x00"
    rdata[0x048 : 0x048 + len(b".?AVCBase@@\x00")] = b".?AVCBase@@\x00"
    struct.pack_into("<I", rdata, 0x080, td_derived)
    struct.pack_into("<I", rdata, 0x0A0, td_base)
    struct.pack_into("<II", rdata, 0x0C0, bcd0, bcd1)
    struct.pack_into("<IIII", rdata, 0x0D0, 0, 0, 2, barr)
    struct.pack_into("<IIIII", rdata, 0x0F0, 0, 0, 0, td_derived, chd)
    struct.pack_into("<IIII", rdata, 0x120, col, vfn0_va, vfn1_va, 0)

    # Embed `mov dword ptr [ecx], vtable_va` inside ctor_va
    text = bytearray(b"\x90" * 0x200)
    text[0x04:0x0A] = b"\xC7\x01" + struct.pack("<I", vtable_va)
    text[0x10] = 0xC3
    text[0x40] = 0xC3
    text[0x80] = 0xC3

    pe = _build_synthetic_pe32(
        image_base=image_base,
        text_payload=bytes(text),
        rdata_payload=bytes(rdata),
    )
    return pe, ctor_va, vfn0_va, vfn1_va, vtable_va


class GraphTriageTests(unittest.TestCase):
    def test_demangle_msvc_rtti(self) -> None:
        self.assertEqual(graph_triage.demangle_msvc_rtti(".?AVCCarPhysics@@"), "CCarPhysics")
        self.assertEqual(graph_triage.demangle_msvc_rtti(".?AVCFoo@NBar@@"), "NBar::CFoo")
        self.assertEqual(graph_triage.demangle_msvc_rtti(".?AUSurfaceMat@NGP@@"), "NGP::SurfaceMat")
        self.assertEqual(
            graph_triage.demangle_msvc_rtti(".?AV?$CConnectionBase@ABVCSigTyreNoise@@@@"),
            "CConnectionBase<const CSigTyreNoise&>",
        )

    def test_pe_parsing_and_msvc32_rtti_recovery(self) -> None:
        pe, ctor_va, vfn0_va, vfn1_va, vtable_va = _build_synthetic_rtti_pe32()
        img_base, secs = graph_triage.parse_pe_sections(pe)
        self.assertEqual(img_base, 0x10000000)
        self.assertIn(".text", secs)
        self.assertIn(".rdata", secs)

        raw = graph_triage.read_pe_va(pe, secs, vtable_va, 8)
        self.assertEqual(raw, struct.pack("<II", vfn0_va, vfn1_va))

        ram_set = {ctor_va, vfn0_va, vfn1_va}
        ram_ranges = [(ctor_va, ctor_va + 0x40), (vfn0_va, vfn0_va + 0x40), (vfn1_va, vfn1_va + 0x40)]
        rtti = graph_triage.parse_msvc32_rtti_and_ctors(pe, ram_set, ram_ranges)
        self.assertEqual(len(rtti["classes"]), 1)
        cls = rtti["classes"][0]
        self.assertEqual(cls["demangled"], "CCarPhysics")
        self.assertEqual(cls["bases"], ["CBase"])
        self.assertEqual(cls["vtable_va"], vtable_va)
        self.assertEqual(cls["slot_count"], 2)
        self.assertEqual(rtti["vtable_slots"], [("CCarPhysics", vtable_va, 0, vfn0_va), ("CCarPhysics", vtable_va, 1, vfn1_va)])
        self.assertEqual(rtti["ctors"], [("CCarPhysics", vtable_va, ctor_va)])

    def test_detect_static_lib_bands_protects_game_windows(self) -> None:
        text_start = 0x00400000
        text_end = 0x0040C000
        funcs = [
            {"va": 0x00401000, "name": "FUN_game", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 200},
            {"va": 0x00405000, "name": "FUN_zlib1", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 200},
            {"va": 0x00405200, "name": "FUN_zlib2", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 200},
            {"va": 0x00409000, "name": "FUN_d3dx1", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 200},
            {"va": 0x00409200, "name": "FUN_d3dx2", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 200},
        ]
        fstrs = {
            0x00401000: ["PhysicsEngine", "TrackSettings", "zlib inflate 1.2.3", "incorrect header check"],
            0x00405000: ["inflate 1.2.3"],
            0x00405200: ["incorrect header check"],
            0x00409000: ["Direct3DShaderValidator"],
            0x00409200: ["Shader Assembler"],
        }
        bands = graph_triage.detect_static_lib_bands(
            "rbr_sse_non4gb", text_start, text_end, funcs, fstrs, {}, curated_vas=set(), ngp_patched_vas=set()
        )
        labels = [b[2] for b in bands]
        self.assertIn("zlib_lib", labels)
        self.assertIn("d3dx9_lib", labels)
        # First window holds game strings -> must NOT be labeled a third-party library band
        self.assertFalse(any(s <= 0x00401000 < e for s, e, _ in bands))

    def test_ngp_infra_closure_never_swallows_fnptr_runtime_handler(self) -> None:
        """Verify graph_triage invariant #3: fnptr_ref from an NGP patch installer to a runtime hook handler
        must NOT classify the runtime handler into plugin_infra_or_patcher."""
        with tempfile.TemporaryDirectory() as tmp:
            troot = Path(tmp)
            pe_path = troot / "out" / "rbr_game" / "Plugins" / "NGP.dll"
            pe_path.parent.mkdir(parents=True, exist_ok=True)
            pe_bytes = _build_synthetic_pe32(image_base=0x10000000, text_rva=0x1000, text_payload=b"\x90" * 0x200)
            pe_path.write_bytes(pe_bytes)
            sha = hashlib.sha256(pe_bytes).hexdigest()

            patcher_va = 0x1008C7A0  # In NGP_PATCH_INSTALLERS
            helper_va = 0x1008C900   # Direct exclusive callee of patcher -> should be plugin_infra_or_patcher
            handler_va = 0x10059FE0  # Runtime hook handler referenced via fnptr_ref -> MUST stay in_scope_game

            exp_dir = troot / "out" / "ghidra_exports"
            exp_dir.mkdir(parents=True, exist_ok=True)
            export_json = {
                "program": {"name": "NGP.dll", "ghidra_version": "12.2", "sha256": sha},
                "segments": [{"name": ".text", "start": 0x10001000, "end": 0x10120000}],
                "entry_points": [{"va": patcher_va}],
                "strings": [],
                "symbols": [],
                "func_strings": [],
                "func_sym_refs": [],
                "functions": [
                    {"va": patcher_va, "name": "FUN_patcher", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "thunk_target_ext": False, "thunk_target_ns": "", "thunk_target_name": "", "body_bytes": 200, "body_ranges": 1, "insn_count": 40, "indirect_calls": 0},
                    {"va": helper_va, "name": "FUN_helper", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "thunk_target_ext": False, "thunk_target_ns": "", "thunk_target_name": "", "body_bytes": 120, "body_ranges": 1, "insn_count": 25, "indirect_calls": 0},
                    {"va": handler_va, "name": "FUN_handler", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "thunk_target_ext": False, "thunk_target_ns": "", "thunk_target_name": "", "body_bytes": 300, "body_ranges": 1, "insn_count": 60, "indirect_calls": 0},
                ],
                "call_edges": [
                    {"caller": patcher_va, "callee": helper_va, "callee_ext": False, "kind": "call"},
                    {"caller": patcher_va, "callee": handler_va, "callee_ext": False, "kind": "fnptr_ref"},
                ],
            }
            (exp_dir / "ngp_dll.json").write_text(json.dumps(export_json), encoding="utf-8")

            conn = sqlite3.connect(":memory:")
            conn.execute("PRAGMA foreign_keys = ON;")
            conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
            conn.execute("PRAGMA foreign_keys = ON;")
            cur = conn.cursor()
            cur.execute(
                "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) VALUES (?, 'dll', 'out/rbr_game/Plugins/NGP.dll', ?, ?, 'x86', 32, 268435456, 'test')",
                ("ngp_dll", len(pe_bytes), sha),
            )
            cur.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES ('physics_ngp', 'Physics', 1, 'desc')")
            cur.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES ('rev1', 'ngp_dll', 'test', '1')")
            for va, nm in [(patcher_va, "FUN_patcher"), (helper_va, "FUN_helper"), (handler_va, "FUN_handler")]:
                cur.execute(
                    "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification) VALUES ('ngp_dll', 'rev1', 'ram', ?, ?, 'local')",
                    (va, nm),
                )
            cur.execute(
                "INSERT INTO binary_hooks(id, source_artifact_id, source_func_va, target_artifact_id, target_va, handler_va, hook_kind, status, summary) VALUES ('hk1', 'ngp_dll', ?, 'ngp_dll', ?, ?, 'call_patch', 'verified', 'test hook')",
                (patcher_va, 0x10001000, handler_va),
            )

            def ensure_rev(art_id: str, tool: str, ver: str, digest: str | None) -> str:
                rid = f"{art_id}:{tool}:{ver}"
                cur.execute(
                    "INSERT OR IGNORE INTO analysis_revisions(id, artifact_id, tool, tool_version, profile_digest) VALUES (?, ?, ?, ?, ?)",
                    (rid, art_id, tool, ver, digest),
                )
                return rid

            stats = graph_triage.ingest_ghidra_and_triage(cur, troot, exp_dir, ensure_rev)
            self.assertEqual(stats["exports_loaded"], 1)
            buckets = dict(cur.execute("SELECT entry_va, triage_bucket FROM function_triage WHERE artifact_id='ngp_dll'").fetchall())
            self.assertEqual(buckets[patcher_va], "plugin_infra_or_patcher")
            self.assertEqual(buckets[helper_va], "plugin_infra_or_patcher")
            self.assertEqual(buckets[handler_va], "in_scope_game")
            conn.close()


class BuildMapAndCodeQLHelperTests(unittest.TestCase):
    def test_build_map_helpers(self) -> None:
        self.assertEqual(build_map.parse_addr("0x00535310"), ("ram", 0x00535310))
        self.assertEqual(build_map.parse_addr("EXTERNAL:0x14"), ("external", 0x14))
        self.assertEqual(build_map.containing_func([0x100, 0x200, 0x300], 0x400, 0x250), 0x200)
        self.assertIsNone(build_map.containing_func([0x100, 0x200], 0x400, 0x50))
        self.assertIsNone(build_map.containing_func([0x100, 0x200], 0x400, 0x400))

        pe = _build_synthetic_pe32(image_base=0x00400000, text_rva=0x1000, text_payload=b"\xE8\x11\x22\x33\x44")
        img_base, t_va, t_rp, t_sz = build_map.get_text_section(pe)
        self.assertEqual((img_base, t_va, t_rp, t_sz), (0x00400000, 0x00401000, 0x400, 0x400))
        self.assertEqual(build_map.file_offset_to_va(pe, 0x400), 0x00401000)
        self.assertEqual(build_map.pe_section_and_byte(pe, 0x00401000), (".text", 0xE8))

        with tempfile.TemporaryDirectory() as tmp:
            good = Path(tmp) / "good.jsonl"
            good.write_text("# comment\n\n{\"a\": 1}\n", encoding="utf-8")
            self.assertEqual(build_map.load_jsonl(good), [{"a": 1}])
            bad = Path(tmp) / "bad.jsonl"
            bad.write_text("{not-json}\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                build_map.load_jsonl(bad)

    def test_codeql_map_helpers(self) -> None:
        self.assertEqual(build_codeql_map.infer_crate("crates/rbr-physics/src/tyre.rs"), "rbr-physics")
        self.assertEqual(build_codeql_map.unquote_rust_string('"hello\\nworld"'), "hello\nworld")
        self.assertEqual(build_codeql_map.unquote_rust_string('r#"raw"str"#'), 'raw"str')
        self.assertEqual(build_codeql_map.parse_numeric_literal("3.14_f32", "float"), 3.14)
        self.assertEqual(build_codeql_map.parse_numeric_literal("0x10_u32", "int"), 16.0)
        self.assertEqual(build_codeql_map.parse_numeric_literal("0b1010", "int"), 10.0)

        self.assertEqual(build_codeql_map.infer_artifact_from_va(0x00535310, ""), "rbr_sse_non4gb")
        self.assertEqual(build_codeql_map.infer_artifact_from_va(0x14000A4F0, ""), "ngpfmod_daemon_x64")
        self.assertEqual(build_codeql_map.infer_artifact_from_va(0x10059FE0, "ngp suspension"), "ngp_dll")
        self.assertIsNone(build_codeql_map.infer_artifact_from_va(0x10059FE0, ""))
        self.assertEqual(build_codeql_map.infer_artifact_from_va(0x10012000, "rbr_rx btb loader"), "rbr_rx_dll")
        self.assertEqual(build_codeql_map.infer_artifact_from_va(0x10020000, "hedgehog sgc mesh"), "hedgehog3d_dll")
        self.assertEqual(build_codeql_map.infer_artifact_from_va(0x10030000, "locomotion sga bone"), "locomotion_dll")

        pairs = build_codeql_map.RE_PROV_PAIR.findall("/// Provenance: rbr_sse_non4gb:0x00535310, NGP!0x1005b520")
        self.assertEqual(pairs, [("rbr_sse_non4gb", "00535310"), ("NGP", "1005b520")])


class MapQueryTests(unittest.TestCase):
    def _build_fixture_db(self, path: Path, *, quarantined: bool = True) -> None:
        conn = sqlite3.connect(path)
        conn.execute("PRAGMA foreign_keys = ON;")
        conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
        conn.execute("PRAGMA foreign_keys = ON;")
        if quarantined:
            conn.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
        sha = "a" * 64
        conn.execute(
            "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) VALUES ('ngp_dll', 'dll', 'Plugins/NGP.dll', 1024, ?, 'x86', 32, 268435456, 'NGP physics')",
            (sha,),
        )
        conn.execute(
            "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) VALUES ('rbr_sse_non4gb', 'executable', 'RBR.exe', 2048, ?, 'x86', 32, 4194304, 'RBR exe')",
            ("b" * 64,),
        )
        conn.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES ('physics_ngp', 'NGP Physics', 1, 'Tire and suspension math')")
        conn.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES ('rev_ngp', 'ngp_dll', 'test', '1')")
        conn.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES ('rev_rbr', 'rbr_sse_non4gb', 'test', '1')")
        conn.execute(
            "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, size_bytes, name, classification, subsystem_id, decompile_status, coverage_level, notes) VALUES ('ngp_dll', 'rev_ngp', 'ram', 268804064, 512, 'ngp_eval_suspension', 'local', 'physics_ngp', 'ok', 'L4', 'Verified suspension')"
        )
        conn.execute(
            "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, size_bytes, name, classification, subsystem_id, decompile_status, coverage_level, notes) VALUES ('ngp_dll', 'rev_ngp', 'ram', 268804608, 256, 'FUN_1005a200', 'local', 'physics_ngp', 'not_attempted', 'L0', '')"
        )
        conn.execute(
            "INSERT INTO function_triage(artifact_id, entry_va, ghidra_name, body_bytes, insn_count, in_deg, out_deg, rtti_class, rtti_role, rtti_domain, display_name, inferred_subsystem, is_hook_handler, triage_bucket, triage_reason) VALUES ('ngp_dll', 268804064, 'FUN_10059fe0', 512, 100, 1, 1, 'CSuspension', 'vfn_00', 'physics_vehicle', 'ngp_eval_suspension', 'physics_ngp', 1, 'in_scope_game', 'curated_L4')"
        )
        conn.execute(
            "INSERT INTO function_triage(artifact_id, entry_va, ghidra_name, body_bytes, insn_count, in_deg, out_deg, display_name, inferred_subsystem, triage_bucket, triage_reason) VALUES ('ngp_dll', 268804608, 'FUN_1005a200', 256, 50, 1, 0, 'FUN_1005a200', 'physics_ngp', 'in_scope_game', 'callee_of_in_scope')"
        )
        conn.execute(
            "INSERT INTO call_edges(artifact_id, caller_va, callee_space, callee_va, edge_kind) VALUES ('ngp_dll', 268804064, 'ram', 268804608, 'direct')"
        )
        conn.execute(
            "INSERT INTO func_strings(artifact_id, func_va, str_va, value) VALUES ('ngp_dll', 268804064, 269000000, 'SpringStiffness_NGP')"
        )
        conn.execute(
            "INSERT INTO func_imports(artifact_id, func_va, dll_name, api_name) VALUES ('ngp_dll', 268804064, 'KERNEL32.DLL', 'QueryPerformanceCounter')"
        )
        conn.execute(
            "INSERT INTO rtti_classes(artifact_id, vtable_va, col_va, demangled_name, raw_mangled, domain, bases_json, slot_count, ctor_count, covered_fns, total_own_bytes) VALUES ('ngp_dll', 269100000, 269099900, 'CSuspension', '.?AVCSuspension@@', 'physics_vehicle', '[]', 1, 1, 0, 512)"
        )
        conn.execute(
            "INSERT INTO vtable_slots(artifact_id, class_name, vtable_va, slot_idx, func_va) VALUES ('ngp_dll', 'CSuspension', 269100000, 0, 268804064)"
        )
        conn.execute(
            "INSERT INTO class_ctors(artifact_id, class_name, vtable_va, func_va) VALUES ('ngp_dll', 'CSuspension', 269100000, 268804064)"
        )
        conn.execute(
            "INSERT INTO binary_hooks(id, source_artifact_id, source_func_va, source_module_label, target_artifact_id, target_va, target_func_va, handler_va, hook_kind, status, summary) VALUES ('hk_susp', 'ngp_dll', 268800000, 'Next Generation Physics', 'rbr_sse_non4gb', 5431440, 5431440, 268804064, 'call_patch', 'verified', 'Hooks suspension')"
        )
        conn.execute(
            "INSERT INTO claims(id, subsystem_id, status, statement) VALUES ('CLM-SUSP-1', 'physics_ngp', 'supported', 'Bumpstop progressive curve verified against NGP.dll')"
        )
        conn.execute(
            "INSERT INTO claim_subjects(claim_id, artifact_id, va, role) VALUES ('CLM-SUSP-1', 'ngp_dll', 268804064, 'subject')"
        )
        conn.execute(
            "INSERT INTO knowledge_fts(entity_type, entity_id, title, body) VALUES ('claim', 'CLM-SUSP-1', 'physics_ngp supported', 'Bumpstop progressive curve verified against NGP.dll')"
        )
        conn.commit()
        conn.close()

    def _run_cli(self, db_path: Path, *cli_args: str) -> tuple[int, str, str]:
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            rc = map_query.main(["--db", str(db_path), *cli_args])
        return rc, out.getvalue(), err.getvalue()

    def test_all_subcommands_and_readonly_guard(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            db_path = Path(tmp) / "index.sqlite"
            self._build_fixture_db(db_path)

            rc, out, _ = self._run_cli(db_path, "show", "ngp:0x10059fe0")
            self.assertEqual(rc, 0)
            self.assertIn("ngp_eval_suspension", out)
            self.assertIn("SpringStiffness_NGP", out)
            self.assertIn("hk_susp", out)
            self.assertIn("CLM-SUSP-1", out)

            rc, out, _ = self._run_cli(db_path, "refs", "ngp:0x10059fe0")
            self.assertEqual(rc, 0)
            self.assertIn("Vtable slots", out)
            self.assertIn("Class ctors", out)
            self.assertIn("hk_susp", out)
            self.assertIn("CLM-SUSP-1", out)

            # String VA xref lookup via `refs` (269000000 == 0x10089d40)
            rc, out, _ = self._run_cli(db_path, "refs", "ngp:0x10089d40")
            self.assertEqual(rc, 0)
            self.assertIn("SpringStiffness_NGP", out)

            rc, out, _ = self._run_cli(db_path, "outline", "ngp:0x10059fe0", "--depth", "2")
            self.assertEqual(rc, 0)
            self.assertIn("ngp_eval_suspension", out)
            self.assertIn("FUN_1005a200", out)

            rc, out, _ = self._run_cli(db_path, "class", "Susp", "--methods")
            self.assertEqual(rc, 0)
            self.assertIn("CSuspension", out)
            self.assertIn("vfn[00] 0x10059fe0", out)

            rc, out, _ = self._run_cli(db_path, "hooks", "--module", "Physics")
            self.assertEqual(rc, 0)
            self.assertIn("hk_susp", out)

            rc, out, _ = self._run_cli(db_path, "strings", "SpringStiffness")
            self.assertEqual(rc, 0)
            self.assertIn("0x10059fe0", out)

            rc, out, _ = self._run_cli(db_path, "fts", "Bumpstop")
            self.assertEqual(rc, 0)
            self.assertIn("CLM-SUSP-1", out)

            rc, out, _ = self._run_cli(db_path, "frontier", "--kind", "l34")
            self.assertEqual(rc, 0)
            self.assertIn("FUN_1005a200", out)

            rc, out, _ = self._run_cli(db_path, "sql", "SELECT id FROM claims")
            self.assertEqual(rc, 0)
            self.assertIn("CLM-SUSP-1", out)

            # Read-only enforcement: DML MUST fail and leave DB untouched
            rc, _, err = self._run_cli(db_path, "sql", "DELETE FROM claims")
            self.assertNotEqual(rc, 0)
            self.assertIn("readonly", err.lower())
            conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
            self.assertEqual(conn.execute("SELECT COUNT(*) FROM claims").fetchone()[0], 1)
            conn.close()

    def test_t1_7_build_map_rerbr_redaction_and_fts_exclusion(self) -> None:
        conn = sqlite3.connect(":memory:")
        conn.execute("PRAGMA foreign_keys = ON;")
        conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
        cur = conn.cursor()
        sentinel_sub = "RERBR_SENTINEL_SUBSYSTEM_ALPHA"
        sentinel_fmt = "RERBR_SENTINEL_FORMAT_BETA"
        sentinel_clm = "RERBR_SENTINEL_CLAIM_GAMMA"
        sentinel_gap = "RERBR_SENTINEL_GAP_DELTA"

        # Default quarantined build: sanitize_rerbr_field blanks all 4 fields and populate_knowledge_fts omits them
        self.assertEqual(build_map.sanitize_rerbr_field(sentinel_sub), "")
        self.assertEqual(build_map.sanitize_rerbr_field(sentinel_sub, unlock_rerbr=True), sentinel_sub)

        # Even if a table still has rerbr_* strings populated, populate_knowledge_fts(unlock_rerbr=False) excludes them!
        cur.execute(
            "INSERT INTO subsystems(id, title, slice_order, rerbr_reference, description) VALUES ('s1', 'Sub1', 1, ?, 'Clean sub desc')",
            (sentinel_sub,),
        )
        cur.execute(
            "INSERT INTO asset_formats(id, extension, container, family, file_count, total_bytes, parse_status, subsystem_id, rerbr_status, notes) "
            "VALUES ('loose:.ini', '.ini', 'loose', 'config', 1, 10, 'inventoried', 's1', ?, 'Clean fmt notes')",
            (sentinel_fmt,),
        )
        cur.execute(
            "INSERT INTO claims(id, subsystem_id, status, statement, prediction, rerbr_comparison) "
            "VALUES ('C1', 's1', 'supported', 'Clean statement', 'Clean pred', ?)",
            (sentinel_clm,),
        )
        cur.execute(
            "INSERT INTO gaps(id, status, impact, title, description, next_check, rerbr_notes) "
            "VALUES ('G1', 'open', 'low', 'Gap1', 'Clean gap desc', 'Check next', ?)",
            (sentinel_gap,),
        )
        cnt_q = build_map.populate_knowledge_fts(cur, unlock_rerbr=False)
        self.assertEqual(cnt_q, 4)
        for token in (sentinel_sub, sentinel_fmt, sentinel_clm, sentinel_gap):
            hits = cur.execute("SELECT entity_id FROM knowledge_fts WHERE knowledge_fts MATCH ?", (token,)).fetchall()
            self.assertEqual(hits, [], f"quarantined FTS unexpectedly indexed {token}")

        # Unlocked build DOES index them when explicitly requested
        cur.execute("DELETE FROM knowledge_fts")
        cnt_u = build_map.populate_knowledge_fts(cur, unlock_rerbr=True)
        self.assertEqual(cnt_u, 4)
        for token in (sentinel_sub, sentinel_fmt, sentinel_clm, sentinel_gap):
            hits = cur.execute("SELECT entity_id FROM knowledge_fts WHERE knowledge_fts MATCH ?", (token,)).fetchall()
            self.assertEqual(len(hits), 1, f"unlocked FTS missed {token}")
        conn.close()

    def test_t1_7_t1_11_4_t1_11_7_map_query_authorizer_refs_and_codeql_ro(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            # URI-escaping test: path containing '#' and '?' must open cleanly
            weird_dir = Path(tmp) / "dir#1?q=2"
            weird_dir.mkdir()
            db_path = weird_dir / "index.sqlite"
            self._build_fixture_db(db_path)

            # Seed quarantined rerbr_comparison content in an un-redacted fixture DB to test query-time defense-in-depth
            rw = sqlite3.connect(db_path)
            rw.execute("UPDATE claims SET rerbr_comparison = 'SECRET_RERBR_LEAK' WHERE id = 'CLM-SUSP-1'")
            rw.commit()
            rw.close()

            # 1) ATTACH DATABASE MUST be denied and MUST NOT create a file on disk
            pwn_file = Path(tmp) / "pwn_attached.sqlite"
            rc, _, err = self._run_cli(db_path, "sql", f"ATTACH DATABASE '{pwn_file}' AS pwn")
            self.assertNotEqual(rc, 0)
            self.assertIn("denied", err.lower())
            self.assertFalse(pwn_file.exists(), "ATTACH DATABASE created file on disk!")

            # 2) PRAGMA query_only = OFF MUST be denied
            rc, _, _ = self._run_cli(db_path, "sql", "PRAGMA query_only = OFF")
            self.assertNotEqual(rc, 0)

            # 3) Direct SELECT of quarantined rerbr_* columns and SELECT * FROM claims MUST be denied
            for q in (
                "SELECT rerbr_comparison FROM claims",
                "SELECT * FROM claims",
                "SELECT rerbr_reference FROM subsystems",
                "SELECT rerbr_notes FROM gaps",
                "SELECT rerbr_status FROM asset_formats",
            ):
                rc, out, _ = self._run_cli(db_path, "sql", q)
                self.assertNotEqual(rc, 0, f"quarantined query succeeded: {q}")
                self.assertNotIn("SECRET_RERBR_LEAK", out)

            # 4) WITH RECURSIVE and FTS still work cleanly under authorizer
            rc, out, _ = self._run_cli(
                db_path, "sql", "WITH RECURSIVE c(n) AS (SELECT 1 UNION ALL SELECT n+1 FROM c WHERE n < 3) SELECT n FROM c"
            )
            self.assertEqual(rc, 0)
            self.assertIn("3", out)

            # 5) T1-11.4: refs <art>:<va> pairs artifact with source/target VAs (no cross-artifact false match)
            # hk_susp has source ngp_dll:0x10059fe0 -> target rbr_sse_non4gb:0x0052e090 (5431440 == 0x0052e090)
            rc_wrong, out_wrong, _ = self._run_cli(db_path, "refs", "rbr:0x10059fe0")
            self.assertEqual(rc_wrong, 0)
            self.assertNotIn("hk_susp", out_wrong)
            rc_tgt, out_tgt, _ = self._run_cli(db_path, "refs", f"rbr:0x{5431440:08x}")
            self.assertEqual(rc_tgt, 0)
            self.assertIn("hk_susp", out_tgt)

            # 6) T1-11.7 + CQS-5: build_codeql_map.open_recovery_ro opens strictly read-only with authorizer
            ro_conn = build_codeql_map.open_recovery_ro(db_path)
            try:
                with self.assertRaises((sqlite3.OperationalError, sqlite3.DatabaseError)):
                    ro_conn.execute("DELETE FROM claims")
                with self.assertRaises(sqlite3.DatabaseError):
                    ro_conn.execute("SELECT rerbr_reference FROM subsystems")
            finally:
                ro_conn.close()

            # 7) R4 Finding 1: map_query & build_codeql_map honor RBR_RECOVERY_DB when --db is omitted
            out_env, err_env = io.StringIO(), io.StringIO()
            with (
                mock.patch.dict(os.environ, {"RBR_RECOVERY_DB": str(db_path)}),
                redirect_stdout(out_env),
                redirect_stderr(err_env),
            ):
                rc_env = map_query.main(["sql", "SELECT id FROM claims"])
                rc_conn = build_codeql_map.open_recovery_ro()
                try:
                    c_cnt = rc_conn.execute("SELECT COUNT(*) FROM claims").fetchone()[0]
                finally:
                    rc_conn.close()
            self.assertEqual(rc_env, 0, err_env.getvalue())
            self.assertIn("CLM-SUSP-1", out_env.getvalue())
            self.assertEqual(c_cnt, 1)

    def test_r2_finding3_map_query_rejects_unredacted_or_unversioned_db(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            # 1) Unversioned / legacy DB (missing metadata rerbr_quarantined='true') with legacy FTS content
            legacy_db = Path(tmp) / "legacy_index.sqlite"
            self._build_fixture_db(legacy_db, quarantined=False)
            rw = sqlite3.connect(legacy_db)
            rw.execute(
                "INSERT INTO knowledge_fts(entity_type, entity_id, title, body) "
                "VALUES ('claim', 'CLM-OLD', 'old', 'RERBR_LEGACY_FTS_SECRET_TOKEN')"
            )
            rw.commit()
            rw.close()

            rc_fts, out_fts, err_fts = self._run_cli(legacy_db, "fts", "RERBR_LEGACY_FTS_SECRET_TOKEN")
            self.assertEqual(rc_fts, 2)
            self.assertNotIn("RERBR_LEGACY_FTS_SECRET_TOKEN", out_fts)
            self.assertIn("rerbr-redacted", err_fts)

            rc_sql, out_sql, err_sql = self._run_cli(legacy_db, "sql", "SELECT body FROM knowledge_fts")
            self.assertEqual(rc_sql, 2)
            self.assertNotIn("RERBR_LEGACY_FTS_SECRET_TOKEN", out_sql)
            self.assertIn("build_map.py", err_sql)

            # 2) Explicitly unlocked DB (rerbr_quarantined='false') is ALSO rejected by map_query
            rw2 = sqlite3.connect(legacy_db)
            rw2.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'false')")
            rw2.commit()
            rw2.close()
            rc_u, _, err_u = self._run_cli(legacy_db, "sql", "SELECT id FROM claims")
            self.assertEqual(rc_u, 2)
            self.assertIn("rerbr-redacted", err_u)

    def test_t2_4_1_and_t2_4_7_unquote_rust_string_and_ngp_scan_terminal_bound(self) -> None:
        # T2-4.1: single-pass unescape must NOT turn escaped backslash + n (`\\n`) into newline
        self.assertEqual(build_codeql_map.unquote_rust_string(r'"foo\\nbar"'), r"foo\nbar")
        self.assertEqual(build_codeql_map.unquote_rust_string(r'"a\\t\"b\"\n"'), 'a\\t"b"\n')
        self.assertEqual(build_codeql_map.unquote_rust_string(r'"end\\"'), "end\\")
        self.assertEqual(build_codeql_map.unquote_rust_string('r"raw\\n"'), "raw\\n")
        self.assertEqual(build_codeql_map.unquote_rust_string('r#"raw\\n"#'), "raw\\n")

        # T2-4.7 + BM-9: behavioral test of scan_ngp_x86_hooks covering terminal 5-byte E8 call at offset text_sz - 5
        text_va = 0x10001000
        # Build a 0x100-byte .text with `push 0x00535310` (5B) + `call 0x10110b40` (5B) ending at exact byte 0x100!
        payload = bytearray(b"\x90" * 0x100)
        push_off = 0x100 - 10
        call_off = 0x100 - 5
        call_va = text_va + call_off
        payload[push_off : push_off + 5] = b"\x68" + struct.pack("<I", 0x00535310)
        rel = (0x10110B40 - (call_va + 5)) & 0xFFFFFFFF
        payload[call_off : call_off + 5] = b"\xE8" + struct.pack("<I", rel)
        ngp_pe = _build_synthetic_pe32(image_base=0x10000000, text_rva=0x1000, text_payload=bytes(payload))
        rows = build_map.scan_ngp_x86_hooks(
            ngp_pe,
            ngp_ranges=[(text_va, text_va + 0x100, text_va)],
            rbr_ranges=[(0x00535310, 0x00535380, 0x00535310)],
            hh_ranges=[],
            probe_ev_ngp="ev_test",
        )
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0][3], call_va)
        self.assertEqual(rows[0][6], 0x00535310)
        self.assertEqual(rows[0][7], 0x00535310)


class Stage1ATriageAndRustInventoryTests(unittest.TestCase):
    def _seed_triage_fixture(self, conn: sqlite3.Connection) -> None:
        conn.execute("PRAGMA foreign_keys = ON;")
        conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
        conn.execute("PRAGMA foreign_keys = ON;")
        conn.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
        conn.execute(
            "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) "
            "VALUES ('rbr_sse_non4gb', 'executable', 'RBR.exe', 4096, ?, 'x86', 32, 4194304, 'RBR exe')",
            ("a" * 64,),
        )
        conn.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES ('rendering', 'Rendering', 1, 'Render')")
        conn.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES ('physics_ngp', 'Physics', 2, 'Physics')")
        conn.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES ('rev1', 'rbr_sse_non4gb', 'test', '1')")

        # 5 functions:
        #   0x401000: L4 ported_verified (1024 B, in_scope_game, rendering)
        #   0x402000: L0 uncovered (1024 B, in_scope_game, rendering, rtti=CD3DWrap, island=1)
        #   0x403000: L0 uncovered (1024 B, in_scope_game, rendering, rtti=CD3DWrap, island=1) -> overridden by function scope
        #   0x404000: L0 uncovered (1024 B, unclassified_app, None, rtti='', island=2)
        #   0x405000: L0 excluded  (512 B, third_party_lib)
        fn_rows = [
            (0x00401000, 1024, "rbr_ported_fn", "rendering", "L4", "in_scope_game", "", None),
            (0x00402000, 1024, "FUN_00402000", "rendering", "L0", "in_scope_game", "CD3DWrap", 1),
            (0x00403000, 1024, "FUN_00403000", "rendering", "L0", "in_scope_game", "CD3DWrap", 1),
            (0x00404000, 1024, "FUN_00404000", None, "L0", "unclassified_app", "", 2),
            (0x00405000, 512, "FUN_00405000", None, "L0", "third_party_lib", "", None),
        ]
        for va, sz, nm, sub, cov, bucket, rtti, isl in fn_rows:
            conn.execute(
                "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, size_bytes, name, classification, subsystem_id, decompile_status, coverage_level) "
                "VALUES ('rbr_sse_non4gb', 'rev1', 'ram', ?, ?, ?, 'local', ?, 'ok', ?)",
                (va, sz, nm, sub, cov),
            )
            conn.execute(
                "INSERT INTO function_triage(artifact_id, entry_va, ghidra_name, body_bytes, display_name, inferred_subsystem, rtti_class, island_id, triage_bucket, triage_reason) "
                "VALUES ('rbr_sse_non4gb', ?, ?, ?, ?, ?, ?, ?, ?, 'test')",
                (va, nm, sz, nm, sub, rtti, isl, bucket),
            )

    def test_triage_dispositions_cluster_override_bounds_and_validation(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            db_path = Path(tmp) / "index.sqlite"
            conn = sqlite3.connect(db_path)
            self._seed_triage_fixture(conn)
            cur = conn.cursor()

            # Cluster rule classifies CD3DWrap (0x402000, 0x403000) as plumbing_irrelevant;
            # function-scoped override promotes 0x403000 to missing_consequential;
            # island rule classifies gray-zone 0x404000 as ported_unlogged in physics_ngp.
            loaded = build_map.load_triage_dispositions(
                cur,
                [
                    {
                        "scope": "rtti_class",
                        "artifact_id": "rbr_sse_non4gb",
                        "rtti_class": "CD3DWrap",
                        "verdict": "plumbing_irrelevant",
                        "rationale": "Pure D3D8 COM wrapper",
                        "evidence_ref": "rbr_sse_non4gb:CD3DWrap",
                    },
                    {
                        "scope": "function",
                        "artifact_id": "rbr_sse_non4gb",
                        "va": "0x00403000",
                        "verdict": "missing_consequential",
                        "subsystem_id": "rendering",
                        "cluster_ref": "CD3DWrap",
                        "rationale": "Retail filter pass needed in Rust",
                        "evidence_ref": "rbr_sse_non4gb:0x00403000",
                    },
                    {
                        "scope": "island",
                        "artifact_id": "rbr_sse_non4gb",
                        "island_id": 2,
                        "verdict": "ported_unlogged",
                        "subsystem_id": "physics_ngp",
                        "rationale": "Already implemented in rbr-physics",
                        "evidence_ref": "rbr_sse_non4gb:island=2",
                    },
                ],
            )
            self.assertEqual(loaded, 3)

            # Verify FTS indexes dispositions cleanly
            fts_cnt = build_map.populate_knowledge_fts(cur, unlock_rerbr=False)
            self.assertEqual(fts_cnt, 5)  # 2 subsystems + 3 dispositions

            # Verify exact consequential coverage & collapsed bounds when undecided == 0
            row_core = cur.execute(
                "SELECT total_kb, ported_verified_kb, ported_unlogged_kb, missing_consequential_kb, "
                "plumbing_irrelevant_kb, undecided_kb, decided_pct_kb, min_consequential_pct_kb, consequential_pct_kb "
                "FROM v_consequential_coverage WHERE artifact_id='rbr_sse_non4gb' AND triage_bucket='in_scope_game'"
            ).fetchone()
            # 3 KB total: 1 KB verified + 1 KB missing + 1 KB plumbing + 0 KB undecided -> 1/(1+1) = 50.0%
            self.assertEqual(row_core, (3.0, 1.0, 0.0, 1.0, 1.0, 0.0, 100.0, 50.0, 50.0))

            # Gray-zone 0x404000 moved into physics_ngp in subsystem view!
            sub_phys = cur.execute(
                "SELECT total_kb, ported_unlogged_kb, undecided_kb, min_consequential_pct_kb, consequential_pct_kb "
                "FROM v_consequential_coverage_by_subsystem WHERE subsystem_id='physics_ngp'"
            ).fetchone()
            self.assertEqual(sub_phys, (1.0, 1.0, 0.0, 100.0, 100.0))

            conn.commit()
            conn.close()

            # CLI integration: map_query frontier --kind consequential, show, and fts --type disposition
            out, err = io.StringIO(), io.StringIO()
            with redirect_stdout(out), redirect_stderr(err):
                rc = map_query.main(["--db", str(db_path), "frontier", "--kind", "consequential"])
            self.assertEqual(rc, 0, err.getvalue())
            self.assertIn("bounds=[ 50.0%.. 50.0%]", out.getvalue())

            out2, err2 = io.StringIO(), io.StringIO()
            with redirect_stdout(out2), redirect_stderr(err2):
                rc2 = map_query.main(["--db", str(db_path), "show", "rbr:0x00403000"])
            self.assertEqual(rc2, 0, err2.getvalue())
            self.assertIn("disposition=missing_consequential", out2.getvalue())

            out3, err3 = io.StringIO(), io.StringIO()
            with redirect_stdout(out3), redirect_stderr(err3):
                rc3 = map_query.main(["--db", str(db_path), "fts", "filter", "--type", "disposition"])
            self.assertEqual(rc3, 0, err3.getvalue())
            self.assertIn("0x00403000", out3.getvalue())

    def test_triage_dispositions_rejects_stale_l4_conflicts_and_bad_buckets(self) -> None:
        conn = sqlite3.connect(":memory:")
        self._seed_triage_fixture(conn)
        cur = conn.cursor()

        # 1) Stale function disposition on already-L4 function MUST fail
        with self.assertRaisesRegex(RuntimeError, "stale disposition"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function", "artifact_id": "rbr_sse_non4gb", "va": "0x00401000", "verdict": "ported_unlogged", "rationale": "stale"}],
            )
        # 2) Function in excluded bucket (third_party_lib) MUST fail
        with self.assertRaisesRegex(RuntimeError, "third_party_lib"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function", "artifact_id": "rbr_sse_non4gb", "va": "0x00405000", "verdict": "plumbing_irrelevant", "rationale": "bad bucket"}],
            )
        # 3) Conflicting cluster verdicts on overlapping RTTI class + island MUST fail
        with self.assertRaisesRegex(RuntimeError, "conflicting cluster verdicts"):
            build_map.load_triage_dispositions(
                cur,
                [
                    {"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CD3DWrap", "verdict": "plumbing_irrelevant", "rationale": "a"},
                    {"scope": "island", "artifact_id": "rbr_sse_non4gb", "island_id": 1, "verdict": "missing_consequential", "rationale": "b"},
                ],
            )
        # 4) Empty cluster MUST fail
        with self.assertRaisesRegex(RuntimeError, "matched 0 eligible"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CDoesNotExist", "verdict": "plumbing_irrelevant", "rationale": "empty"}],
            )
        conn.close()

    def test_claim_subjects_never_override_curated_symbol_downgrade(self) -> None:
        conn = sqlite3.connect(":memory:")
        self._seed_triage_fixture(conn)
        cur = conn.cursor()
        # Curated downgrade at L1 (0x402000) vs uncurated subject at L0 (0x403000)
        cur.execute(
            "UPDATE functions SET coverage_level = 'L1' WHERE artifact_id='rbr_sse_non4gb' AND entry_va=?",
            (0x00402000,),
        )
        claim = {"id": "CLM-TEST", "subsystem_id": "rendering", "status": "supported"}
        curated = {("rbr_sse_non4gb", 0x00402000)}

        self.assertFalse(
            build_map.apply_claim_subject_coverage(cur, claim, {"artifact_id": "rbr_sse_non4gb", "va": 0x00402000}, curated)
        )
        self.assertTrue(
            build_map.apply_claim_subject_coverage(cur, claim, {"artifact_id": "rbr_sse_non4gb", "va": 0x00403000}, curated)
        )
        cov = dict(
            cur.execute("SELECT entry_va, coverage_level FROM functions WHERE artifact_id='rbr_sse_non4gb'").fetchall()
        )
        self.assertEqual(cov[0x00402000], "L1")
        self.assertEqual(cov[0x00403000], "L4")
        conn.close()

    def test_rust_inventory_prod_split_unlogged_stale_refs_and_bijection_check(self) -> None:
        sample_rs = '''
//! Retail parser (`RBR!0x00402000`, `RBR!0x00402020`).
/// Provenance: rbr_sse_non4gb:0x00401000
pub fn parse_good() -> &'static str {
    let _s = r#"not a brace } inside raw string"#;
    "ok"
}

#[cfg(test)]
mod tests {
    // Must NOT be counted as production fn or production VA mention: `RBR!0x00404000`
    #[test]
    fn unit_only() {
        let _ = super::parse_good();
    }
}
'''
        prod = rust_inventory.split_prod_lines(sample_rs, is_rust=True)
        prod_text = "\n".join(l for _, l in prod)
        self.assertIn("pub fn parse_good", prod_text)
        self.assertNotIn("fn unit_only", prod_text)
        self.assertNotIn("0x00404000", prod_text)

        with tempfile.TemporaryDirectory() as tmp:
            troot = Path(tmp)
            crates_dir = troot / "crates"
            mod_file = crates_dir / "rbr-formats" / "src" / "demo.rs"
            mod_file.parent.mkdir(parents=True, exist_ok=True)
            mod_file.write_text(sample_rs, encoding="utf-8")

            # Seed DB fixture
            db_path = troot / "index.sqlite"
            conn = sqlite3.connect(db_path)
            self._seed_triage_fixture(conn)
            conn.commit()
            conn.close()

            cls_path = troot / "rust_module_classifications.jsonl"
            cls_path.write_text(
                json.dumps(
                    {
                        "path": "crates/rbr-formats/src/demo.rs",
                        "role": "retail_behavior",
                        "slice": "1B-2",
                        "stage1b_status": "pending",
                        "target_artifacts": ["rbr_sse_non4gb"],
                        "notes": "Demo parser",
                    }
                )
                + "\n",
                encoding="utf-8",
            )
            sym_path = troot / "symbols.jsonl"
            sym_path.write_text(
                json.dumps(
                    {
                        "artifact_id": "rbr_sse_non4gb",
                        "va": "0x00401000",
                        "name": "rbr_ported_fn",
                        "subsystem_id": "rendering",
                        "coverage_level": "L4",
                        "impl_refs": [
                            "crates/rbr-formats/src/demo.rs::parse_good",
                            "crates/rbr-formats/src/demo.rs::renamed_missing_fn",
                        ],
                    }
                )
                + "\n",
                encoding="utf-8",
            )

            ro = map_query.open_ro(db_path)
            try:
                modules, db_idx, symbols, errors = rust_inventory.build_inventory(
                    troot, crates_dir, cls_path, sym_path, ro
                )
                self.assertEqual(errors, [])
                self.assertEqual(len(modules), 1)
                self.assertEqual(modules[0].prod_fns, 1)
                self.assertEqual(modules[0].prov_tags, 1)

                # Both 0x00402000 (exact) and 0x00402020 (mid_function inside 0x00402000) collapse to 1 unlogged L0 fn;
                # 0x00401000 is L4 (excluded); 0x00404000 is inside #[cfg(test)] (excluded).
                unlogged = rust_inventory.collect_unlogged_vas(modules, db_idx)
                self.assertEqual(len(unlogged), 1)
                self.assertEqual(unlogged[0]["entry_va"], 0x00402000)
                self.assertEqual(unlogged[0]["match_kind"], "exact")

                # Stale impl_ref detector catches `renamed_missing_fn` but NOT `parse_good`
                stale = rust_inventory.find_stale_impl_refs(troot, symbols)
                self.assertEqual(len(stale), 1)
                self.assertIn("renamed_missing_fn", stale[0][1])

                # Adding an unclassified file fails strict bijection validation
                (crates_dir / "rbr-formats" / "src" / "extra.rs").write_text("pub fn x() {}\n", encoding="utf-8")
                errs2 = rust_inventory.validate_classifications(
                    crates_dir, troot, rust_inventory.load_jsonl(cls_path), valid_artifacts=db_idx["artifacts"]
                )
                self.assertTrue(any("extra.rs" in e for e in errs2))

                # Unindexed plugin VA mentions (e.g., RBRCountdown.dll) are still parsed cleanly
                cd_matches = rust_inventory.RE_VA_MENTION.findall("/// Provenance: RBRCountdown.dll!0x10001234")
                self.assertEqual(cd_matches, [("RBRCountdown.dll", "10001234")])
                self.assertEqual(
                    rust_inventory.KNOWN_ARTIFACT_ALIASES[cd_matches[0][0].lower()], "rbrcountdown_dll"
                )
            finally:
                ro.close()

    def _seed_pre_stage1c_fixture(self, conn: sqlite3.Connection) -> None:
        conn.execute("PRAGMA foreign_keys = ON;")
        conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
        conn.execute("PRAGMA foreign_keys = ON;")
        conn.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
        conn.execute(
            "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) "
            "VALUES ('rbr_sse_non4gb', 'executable', 'RBR.exe', 4096, ?, 'x86', 32, 4194304, 'RBR exe')",
            ("a" * 64,),
        )
        conn.execute(
            "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) "
            "VALUES ('ngp_dll', 'dll', 'NGP.dll', 4096, ?, 'x86', 32, 268435456, 'NGP dll')",
            ("b" * 64,),
        )
        conn.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES ('rendering', 'Rendering', 1, 'Render')")
        conn.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES ('physics_ngp', 'Physics', 2, 'Physics')")
        conn.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES ('rev_rbr', 'rbr_sse_non4gb', 'test', '1')")
        conn.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES ('rev_ngp', 'ngp_dll', 'test', '1')")

        # (art, rev, va, sz, name, sub, cov, bucket, rtti, role, island, ngp_patched)
        fn_rows = [
            ("rbr_sse_non4gb", "rev_rbr", 0x00401000, 1024, "rbr_mixed_vfn0", "rendering", "L4", "in_scope_game", "CMixed", "vfn_00", 1, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00402000, 512, "FUN_00402000", "rendering", "L0", "in_scope_game", "CMixed", "vfn_01", 1, 1),
            ("rbr_sse_non4gb", "rev_rbr", 0x00402100, 512, "FUN_00402100", "rendering", "L0", "in_scope_game", "CMixed", "vfn_02_shared_x3", 1, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00402200, 512, "FUN_00402200", "rendering", "L0", "in_scope_game", "CMixed", "ctor_dtor", 1, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00402300, 512, "FUN_00402300", "rendering", "L0", "in_scope_game", "CMixed", "private_helper", 1, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00402800, 512, "FUN_00402800", "rendering", "L0", "in_scope_game", "CUncov", "vfn_00", 1, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00403000, 512, "FUN_00403000", None, "L0", "in_scope_game", "", "", 1, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00403100, 512, "FUN_00403100", None, "L0", "in_scope_game", "", "", 1, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00404000, 512, "FUN_00404000", None, "L0", "unclassified_app", "", "", 2, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00404100, 512, "FUN_00404100", None, "L0", "unclassified_app", "", "", 2, 0),
            ("rbr_sse_non4gb", "rev_rbr", 0x00405000, 256, "FUN_00405000", None, "L0", "third_party_lib", "", "", None, 0),
            ("ngp_dll", "rev_ngp", 0x10050000, 512, "FUN_10050000", "physics_ngp", "L0", "in_scope_game", "", "", 3, 0),
        ]
        for art, rev, va, sz, nm, sub, cov, bucket, rtti, role, isl, patched in fn_rows:
            conn.execute(
                "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, size_bytes, name, classification, subsystem_id, decompile_status, coverage_level) "
                "VALUES (?, ?, 'ram', ?, ?, ?, 'local', ?, 'ok', ?)",
                (art, rev, va, sz, nm, sub, cov),
            )
            conn.execute(
                "INSERT INTO function_triage(artifact_id, entry_va, ghidra_name, body_bytes, display_name, inferred_subsystem, rtti_class, rtti_role, island_id, is_ngp_patched, triage_bucket, triage_reason) "
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, 'test')",
                (art, va, nm, sz, nm, sub, rtti, role, isl, patched, bucket),
            )

        # Call edge from L4 0x00401000 -> 0x00402000 (>128B) to exercise v_l34_frontier + outline
        conn.execute(
            "INSERT INTO call_edges(artifact_id, caller_va, callee_space, callee_va, edge_kind) "
            "VALUES ('rbr_sse_non4gb', ?, 'ram', ?, 'direct')",
            (0x00401000, 0x00402000),
        )
        # RTTI metadata for CMixed (covered_fns=1) and CUncov (covered_fns=0)
        conn.execute(
            "INSERT INTO rtti_classes(artifact_id, vtable_va, col_va, demangled_name, raw_mangled, domain, bases_json, slot_count, ctor_count, covered_fns, total_own_bytes) "
            "VALUES ('rbr_sse_non4gb', ?, ?, 'CMixed', '.?AVCMixed@@', 'rendering', '[]', 3, 1, 1, 2560)",
            (0x00700000, 0x006FFFF0),
        )
        conn.execute(
            "INSERT INTO rtti_classes(artifact_id, vtable_va, col_va, demangled_name, raw_mangled, domain, bases_json, slot_count, ctor_count, covered_fns, total_own_bytes) "
            "VALUES ('rbr_sse_non4gb', ?, ?, 'CUncov', '.?AVCUncov@@', 'rendering', '[]', 1, 0, 0, 512)",
            (0x00700100, 0x007000F0),
        )
        for sidx, fva in [(0, 0x00401000), (1, 0x00402000), (2, 0x00402100)]:
            conn.execute(
                "INSERT INTO vtable_slots(artifact_id, class_name, vtable_va, slot_idx, func_va) VALUES ('rbr_sse_non4gb', 'CMixed', ?, ?, ?)",
                (0x00700000, sidx, fva),
            )
        conn.execute(
            "INSERT INTO vtable_slots(artifact_id, class_name, vtable_va, slot_idx, func_va) VALUES ('rbr_sse_non4gb', 'CUncov', ?, 0, ?)",
            (0x00700100, 0x00402800),
        )
        conn.execute(
            "INSERT INTO class_ctors(artifact_id, class_name, vtable_va, func_va) VALUES ('rbr_sse_non4gb', 'CMixed', ?, ?)",
            (0x00700000, 0x00402200),
        )
        # Call islands: island 1 is giant (>=200 fns), island 2 & 3 are small (<200 fns)
        conn.execute(
            "INSERT INTO call_islands(artifact_id, island_id, fn_count, total_bytes, l34_count, ngp_patched_count, dominant_bucket, top_classes, top_subsystems, top_strings) "
            "VALUES ('rbr_sse_non4gb', 1, 500, 5120, 1, 1, 'in_scope_game', 'CMixed(5)', 'rendering(6)', '')"
        )
        conn.execute(
            "INSERT INTO call_islands(artifact_id, island_id, fn_count, total_bytes, l34_count, ngp_patched_count, dominant_bucket, top_classes, top_subsystems, top_strings) "
            "VALUES ('rbr_sse_non4gb', 2, 2, 1024, 0, 0, 'unclassified_app', '', '', 'line1\nline2')"
        )
        conn.execute(
            "INSERT INTO call_islands(artifact_id, island_id, fn_count, total_bytes, l34_count, ngp_patched_count, dominant_bucket, top_classes, top_subsystems, top_strings) "
            "VALUES ('ngp_dll', 3, 1, 512, 0, 0, 'in_scope_game', '', 'physics_ngp(1)', 'ngp_str')"
        )

    def test_pre_stage1c_function_group_exclude_vas_and_rtti_roles(self) -> None:
        conn = sqlite3.connect(":memory:")
        self._seed_pre_stage1c_fixture(conn)
        cur = conn.cursor()

        loaded = build_map.load_triage_dispositions(
            cur,
            [
                # 1) rtti_class filtered to vtable only, excluding shared slot 0x00402100 -> matches ONLY 0x00402000
                {
                    "scope": "rtti_class",
                    "artifact_id": "rbr_sse_non4gb",
                    "rtti_class": "CMixed",
                    "roles": ["vtable"],
                    "exclude_vas": ["0x00402100"],
                    "verdict": "plumbing_irrelevant",
                    "rationale": "Vtable slot 0x402000 verified COM boilerplate; 0x402100 blocked",
                },
                # 2) Disjoint roles on the SAME RTTI class with a different verdict -> matches ONLY 0x00402200
                {
                    "scope": "rtti_class",
                    "artifact_id": "rbr_sse_non4gb",
                    "rtti_class": "CMixed",
                    "roles": ["ctor_dtor"],
                    "verdict": "missing_consequential",
                    "subsystem_id": "rendering",
                    "rationale": "Ctor initializes gameplay render state",
                },
                # 3) island with exclude_vas -> matches 0x00404000, leaves 0x00404100 undecided
                {
                    "scope": "island",
                    "artifact_id": "rbr_sse_non4gb",
                    "island_id": 2,
                    "exclude_vas": ["0x00404100"],
                    "verdict": "plumbing_irrelevant",
                    "rationale": "Small helper island; 0x404100 still under review",
                },
                # 4) function_group over non-RTTI giant-island VAs
                {
                    "scope": "function_group",
                    "artifact_id": "rbr_sse_non4gb",
                    "cluster_ref": "non_rtti_physics_slice",
                    "vas": ["0x00403000", "0x00403100"],
                    "verdict": "missing_consequential",
                    "subsystem_id": "physics_ngp",
                    "rationale": "Verified unported non-RTTI physics helper pair",
                    "evidence_ref": "rbr_sse_non4gb:0x00403000,0x00403100",
                },
            ],
        )
        self.assertEqual(loaded, 5)

        disps = {
            (a, va): (v, cref, sub)
            for a, va, v, cref, sub in cur.execute(
                "SELECT artifact_id, entry_va, verdict, cluster_ref, subsystem_id FROM triage_dispositions"
            ).fetchall()
        }
        self.assertEqual(disps[("rbr_sse_non4gb", 0x00402000)], ("plumbing_irrelevant", "rtti:CMixed[vtable]", None))
        self.assertEqual(disps[("rbr_sse_non4gb", 0x00402200)], ("missing_consequential", "rtti:CMixed[ctor_dtor]", "rendering"))
        self.assertEqual(disps[("rbr_sse_non4gb", 0x00404000)], ("plumbing_irrelevant", "island:2", None))
        self.assertEqual(disps[("rbr_sse_non4gb", 0x00403000)], ("missing_consequential", "non_rtti_physics_slice", "physics_ngp"))
        self.assertEqual(disps[("rbr_sse_non4gb", 0x00403100)], ("missing_consequential", "non_rtti_physics_slice", "physics_ngp"))
        # Excluded VAs (0x402100, 0x404100) and private_helper (0x402300) MUST remain undecided (no row in triage_dispositions)
        for undecided_va in (0x00402100, 0x00402300, 0x00404100):
            self.assertNotIn(("rbr_sse_non4gb", undecided_va), disps)

        # Verify v_function_effective_verdict exposes rtti_role and conserves 100% of active bytes
        verdicts = {
            va: (v, role)
            for va, v, role in cur.execute(
                "SELECT entry_va, effective_verdict, rtti_role FROM v_function_effective_verdict WHERE artifact_id='rbr_sse_non4gb'"
            ).fetchall()
        }
        self.assertEqual(verdicts[0x00401000], ("ported_verified", "vfn_00"))
        self.assertEqual(verdicts[0x00402000], ("plumbing_irrelevant", "vfn_01"))
        self.assertEqual(verdicts[0x00402100], ("undecided", "vfn_02_shared_x3"))
        self.assertEqual(verdicts[0x00402200], ("missing_consequential", "ctor_dtor"))
        self.assertEqual(verdicts[0x00402300], ("undecided", "private_helper"))
        self.assertEqual(verdicts[0x00404100], ("undecided", ""))

        # Verify Pass-2 function_group cleanly overrides a Pass-1 cluster rule and Pass-2 function can claim an excluded VA
        cur.execute("DELETE FROM triage_dispositions")
        loaded2 = build_map.load_triage_dispositions(
            cur,
            [
                {
                    "scope": "rtti_class",
                    "artifact_id": "rbr_sse_non4gb",
                    "rtti_class": "CMixed",
                    "roles": ["vtable", "ctor_dtor"],
                    "exclude_vas": ["0x00402100"],
                    "verdict": "plumbing_irrelevant",
                    "rationale": "Base vtable+ctor rule",
                },
                {
                    "scope": "function_group",
                    "artifact_id": "rbr_sse_non4gb",
                    "cluster_ref": "override_pair",
                    "vas": ["0x00402200", "0x00403000"],
                    "verdict": "missing_consequential",
                    "rationale": "Explicit override of 0x402200 + non-RTTI 0x403000",
                },
                {
                    "scope": "function",
                    "artifact_id": "rbr_sse_non4gb",
                    "va": "0x00402100",
                    "verdict": "out_of_scope",
                    "rationale": "Explicit verdict on previously excluded VA",
                },
            ],
        )
        self.assertEqual(loaded2, 4)
        vmap2 = dict(
            cur.execute("SELECT entry_va, verdict FROM triage_dispositions WHERE artifact_id='rbr_sse_non4gb'").fetchall()
        )
        self.assertEqual(
            vmap2,
            {
                0x00402000: "plumbing_irrelevant",
                0x00402100: "out_of_scope",
                0x00402200: "missing_consequential",
                0x00403000: "missing_consequential",
            },
        )
        conn.close()

    def test_pre_stage1c_disposition_validation_and_conflict_guards(self) -> None:
        conn = sqlite3.connect(":memory:")
        self._seed_pre_stage1c_fixture(conn)
        cur = conn.cursor()

        # 1) function_group errors: missing cluster_ref, empty vas, duplicate VA inside vas, overlap with function, stale L4, bad bucket
        with self.assertRaisesRegex(RuntimeError, "requires non-empty cluster_ref"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function_group", "artifact_id": "rbr_sse_non4gb", "vas": ["0x00403000"], "verdict": "plumbing_irrelevant", "rationale": "x"}],
            )
        with self.assertRaisesRegex(RuntimeError, "must be non-empty"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function_group", "artifact_id": "rbr_sse_non4gb", "cluster_ref": "g1", "vas": [], "verdict": "plumbing_irrelevant", "rationale": "x"}],
            )
        with self.assertRaisesRegex(RuntimeError, "duplicate VA"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function_group", "artifact_id": "rbr_sse_non4gb", "cluster_ref": "g1", "vas": ["0x00403000", "0x00403000"], "verdict": "plumbing_irrelevant", "rationale": "x"}],
            )
        with self.assertRaisesRegex(RuntimeError, "duplicate explicit disposition"):
            build_map.load_triage_dispositions(
                cur,
                [
                    {"scope": "function_group", "artifact_id": "rbr_sse_non4gb", "cluster_ref": "g1", "vas": ["0x00403000"], "verdict": "plumbing_irrelevant", "rationale": "x"},
                    {"scope": "function", "artifact_id": "rbr_sse_non4gb", "va": "0x00403000", "verdict": "missing_consequential", "rationale": "y"},
                ],
            )
        with self.assertRaisesRegex(RuntimeError, "stale disposition"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function_group", "artifact_id": "rbr_sse_non4gb", "cluster_ref": "g1", "vas": ["0x00401000"], "verdict": "plumbing_irrelevant", "rationale": "stale"}],
            )
        with self.assertRaisesRegex(RuntimeError, "third_party_lib"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function_group", "artifact_id": "rbr_sse_non4gb", "cluster_ref": "g1", "vas": ["0x00405000"], "verdict": "plumbing_irrelevant", "rationale": "bad"}],
            )

        # 2) exclude_vas errors: typo/non-member, wrong role, stale L4, emptying cluster, symmetric cluster exclusion conflict
        with self.assertRaisesRegex(RuntimeError, "not an eligible non-L3/L4 member"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CMixed", "exclude_vas": ["0x00409999"], "verdict": "plumbing_irrelevant", "rationale": "typo"}],
            )
        with self.assertRaisesRegex(RuntimeError, "not an eligible non-L3/L4 member"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CMixed", "roles": ["vtable"], "exclude_vas": ["0x00402200"], "verdict": "plumbing_irrelevant", "rationale": "wrong role"}],
            )
        with self.assertRaisesRegex(RuntimeError, "not an eligible non-L3/L4 member"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CMixed", "exclude_vas": ["0x00401000"], "verdict": "plumbing_irrelevant", "rationale": "stale L4"}],
            )
        with self.assertRaisesRegex(RuntimeError, "matched 0 eligible non-L3/L4 functions after exclude_vas"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CUncov", "exclude_vas": ["0x00402800"], "verdict": "plumbing_irrelevant", "rationale": "emptied"}],
            )
        # Order-independent exclusion conflict between rtti_class (excludes 0x402000) and island 1 (claims 0x402000)
        rule_a = {"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CMixed", "roles": ["vtable"], "exclude_vas": ["0x00402000"], "verdict": "plumbing_irrelevant", "rationale": "a"}
        rule_b = {"scope": "island", "artifact_id": "rbr_sse_non4gb", "island_id": 1, "verdict": "plumbing_irrelevant", "rationale": "b"}
        for pair in ([rule_a, rule_b], [rule_b, rule_a]):
            with self.assertRaisesRegex(RuntimeError, "conflicting cluster exclusion"):
                build_map.load_triage_dispositions(cur, pair)

        # 3) roles & key hygiene errors
        with self.assertRaisesRegex(RuntimeError, "invalid role"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CMixed", "roles": ["vtable_only"], "verdict": "plumbing_irrelevant", "rationale": "bad role"}],
            )
        with self.assertRaisesRegex(RuntimeError, "unsupported/misplaced keys"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "island", "artifact_id": "rbr_sse_non4gb", "island_id": 2, "roles": ["vtable"], "verdict": "plumbing_irrelevant", "rationale": "misplaced"}],
            )
        with self.assertRaisesRegex(RuntimeError, "unsupported/misplaced keys"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function_group", "artifact_id": "rbr_sse_non4gb", "cluster_ref": "g", "vas": ["0x00403000"], "exclude_vas": ["0x00403100"], "verdict": "plumbing_irrelevant", "rationale": "misplaced"}],
            )
        with self.assertRaisesRegex(RuntimeError, "must use '0x...' hex prefix"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function", "artifact_id": "rbr_sse_non4gb", "va": "4198400", "verdict": "plumbing_irrelevant", "rationale": "decimal str"}],
            )
        with self.assertRaisesRegex(RuntimeError, "positive integer island_id"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "island", "artifact_id": "rbr_sse_non4gb", "island_id": True, "verdict": "plumbing_irrelevant", "rationale": "bool island"}],
            )
        with self.assertRaisesRegex(RuntimeError, "empty rationale"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function", "artifact_id": "rbr_sse_non4gb", "va": "0x00403000", "verdict": "plumbing_irrelevant", "rationale": None}],
            )
        with self.assertRaisesRegex(RuntimeError, "requires non-empty cluster_ref"):
            build_map.load_triage_dispositions(
                cur,
                [{"scope": "function_group", "artifact_id": "rbr_sse_non4gb", "cluster_ref": None, "vas": ["0x00403000"], "verdict": "plumbing_irrelevant", "rationale": "null cref"}],
            )
        conn.close()

    def test_pre_stage1c_frontier_views_exclude_disposed_and_map_query_wave0_cli(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            db_path = Path(tmp) / "index.sqlite"
            conn = sqlite3.connect(db_path)
            self._seed_pre_stage1c_fixture(conn)
            conn.commit()
            conn.close()

            def run_q(*qargs: str) -> tuple[int, str, str]:
                out, err = io.StringIO(), io.StringIO()
                with redirect_stdout(out), redirect_stderr(err):
                    rc = map_query.main(["--db", str(db_path), *qargs])
                return rc, out.getvalue(), err.getvalue()

            # Before dispositions: every queue shows the undecided rows, plus Wave 0 rtti-partial & islands
            rc, out, err = run_q("frontier", "--kind", "l34")
            self.assertEqual(rc, 0, err)
            self.assertIn("0x00402000", out)

            rc, out, err = run_q("hooks", "--unmapped")
            self.assertEqual(rc, 0, err)
            self.assertIn("0x00402000", out)

            rc, out, err = run_q("frontier", "--kind", "rtti")
            self.assertEqual(rc, 0, err)
            self.assertIn("CUncov", out)

            rc, out, err = run_q("frontier", "--kind", "ngp")
            self.assertEqual(rc, 0, err)
            self.assertIn("0x10050000", out)

            rc, out, err = run_q("frontier", "--kind", "gray")
            self.assertEqual(rc, 0, err)
            self.assertIn("0x00404000", out)
            self.assertIn("island=2", out)

            rc, out, err = run_q("frontier", "--kind", "rtti-partial")
            self.assertEqual(rc, 0, err)
            self.assertIn("CMixed", out)
            self.assertIn("vfn= 2 ctor= 1 priv= 1", out)

            rc, out, err = run_q("frontier", "--kind", "islands")
            self.assertEqual(rc, 0, err)
            self.assertIn("island=2", out)
            self.assertIn("island=3", out)
            self.assertNotIn("island=1", out)  # giant >=200 fn island excluded
            self.assertIn("line1\\nline2", out)  # embedded newline sanitized

            # Now dispose 0x402000, CUncov, island 2 (0x404000+0x404100), and ngp 0x10050000
            rw = sqlite3.connect(db_path)
            rw.execute("PRAGMA foreign_keys = ON;")
            build_map.load_triage_dispositions(
                rw.cursor(),
                [
                    {"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CMixed", "roles": ["vtable"], "exclude_vas": ["0x00402100"], "verdict": "plumbing_irrelevant", "rationale": "vfn1 plumbing"},
                    {"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CUncov", "verdict": "plumbing_irrelevant", "rationale": "uncov plumbing"},
                    {"scope": "island", "artifact_id": "rbr_sse_non4gb", "island_id": 2, "verdict": "plumbing_irrelevant", "rationale": "small island"},
                    {"scope": "function_group", "artifact_id": "ngp_dll", "cluster_ref": "ngp_batch", "vas": ["0x10050000"], "verdict": "missing_consequential", "subsystem_id": "physics_ngp", "rationale": "ngp gap"},
                ],
            )
            rw.commit()
            rw.close()

            # After dispositions: all 5 frontier views & islands drop the decided items cleanly
            for cmd, absent in [
                (("frontier", "--kind", "l34"), "0x00402000"),
                (("hooks", "--unmapped"), "0x00402000"),
                (("frontier", "--kind", "rtti"), "CUncov"),
                (("frontier", "--kind", "ngp"), "0x10050000"),
                (("frontier", "--kind", "gray"), "0x00404000"),
                (("frontier", "--kind", "islands"), "island=2"),
                (("frontier", "--kind", "islands"), "island=3"),
            ]:
                rc, out, err = run_q(*cmd)
                self.assertEqual(rc, 0, err)
                self.assertNotIn(absent, out, f"{cmd} still contained disposed {absent}")

            # rtti-partial still shows CMixed (3 remaining undecided: vfn=1, ctor=1, priv=1)
            rc, out, err = run_q("frontier", "--kind", "rtti-partial")
            self.assertEqual(rc, 0, err)
            self.assertIn("CMixed", out)
            self.assertIn("vfn= 1 ctor= 1 priv= 1", out)

            # outline displays inline disp=plumbing_irrelevant on 0x00402000
            rc, out, err = run_q("outline", "rbr:0x00401000", "--depth", "2")
            self.assertEqual(rc, 0, err)
            self.assertIn("0x00402000", out)
            self.assertIn("disp=plumbing_irrelevant", out)

            # class --methods displays enriched ctor, vfn, and private_helper lines
            rc, out, err = run_q("class", "CMixed", "--methods")
            self.assertEqual(rc, 0, err)
            self.assertIn("ctor 0x00402200", out)
            self.assertIn("vfn[01] 0x00402000", out)
            self.assertIn("plumbing_irrelevant", out)
            self.assertIn("priv 0x00402300", out)
            self.assertIn("private_helper", out)

    def test_audit_pre_wave0_rtti_domain_classification(self) -> None:
        # Texture / TextData classes must NOT match "Text" -> ui_menu_hud
        self.assertEqual(graph_triage.classify_rtti_domain("NHedgehog::NTextureManager::CTextureManager"), "rendering_fx")
        self.assertEqual(graph_triage.classify_rtti_domain("NHedgehog::CHH_ShaderTexture"), "rendering_fx")
        self.assertEqual(graph_triage.classify_rtti_domain("CPC_TextureLoader"), "rendering_fx")
        self.assertEqual(graph_triage.classify_rtti_domain("NLBLib2::CVBBase<SPosNormal, NTextureDefs>"), "rendering_fx")
        self.assertEqual(graph_triage.classify_rtti_domain("NLBLib2::NFileCore::CTextData"), "app_other")
        # Offline Hotseat Multiplayer must NOT be out_of_scope_remnant
        self.assertNotEqual(graph_triage.classify_rtti_domain("CMultiplayerModeDescUI"), "out_of_scope_remnant")
        self.assertNotEqual(graph_triage.classify_rtti_domain("SMenuSettings::SMultiplayerSettings"), "out_of_scope_remnant")
        # Genuine UI widget chrome and dev remnants remain classified accurately
        self.assertEqual(graph_triage.classify_rtti_domain("CButtonMenuItemUI"), "ui_menu_hud")
        self.assertEqual(graph_triage.classify_rtti_domain("SMenuSettings::SDeveloperSettings"), "out_of_scope_remnant")

    def test_audit_pre_wave0_graph_triage_false_exclusions(self) -> None:
        """Discriminating regression test for all Pre-Wave-0 graph_triage false-exclusion fixes."""
        with tempfile.TemporaryDirectory() as tmp:
            troot = Path(tmp)
            exp_dir = troot / "out" / "ghidra_exports"
            exp_dir.mkdir(parents=True, exist_ok=True)

            # Build synthetic RBR.exe with 3 MSVC RTTI classes in .rdata:
            #   1) CConnection<CCar>ABVCSigCarControl (vfn0=0x401000, ctors=[0x401200, 0x401300])
            #   2) CLM_CharacterDriver                (vfn0=0x401380, ctors=[0x401300] — lower vtable VA than CConnection!)
            #   3) CButtonMenuItem                    (vfn0=0x401700 [NGP-patched], vfn1=0x401780 [pure widget])
            #   4) CNewSliderUI<MVCLocaleString>      (vfn0=0x401580, ctors=[0x401500 (400B Options page ctor)])
            image_base = 0x00400000
            text_va = image_base + 0x1000
            rdata_va = image_base + 0x2000

            va_conn_vfn0 = text_va + 0x000      # 0x401000: 28B CConnection::Invoke -> calls 0x401040
            va_conn_cb = text_va + 0x040        # 0x401040: 400B real game signal callback (exclusive callee of vfn0)
            va_nonvirt_ctor = text_va + 0x200   # 0x401200: 300B non-virtual game class ctor referencing only CConnection
            va_driver_ctor = text_va + 0x300    # 0x401300: 200B CLM_CharacterDriver ctor referencing both Driver & CConnection
            va_driver_vfn0 = text_va + 0x380    # 0x401380: 40B CLM_CharacterDriver::vfn_00
            va_tolua_char = text_va + 0x400     # 0x401400: 200B tolua::LoadCharacter
            va_opts_ctor = text_va + 0x500      # 0x401500: 400B Options menu ctor embedding CNewSliderUI
            va_slider_vfn0 = text_va + 0x580    # 0x401580: 40B CNewSliderUI::vfn_00
            va_btn_patched = text_va + 0x700    # 0x401700: 120B NGP-patched CButtonMenuItem::vfn_00
            va_btn_plain = text_va + 0x780      # 0x401780: 40B unpatched CButtonMenuItem::vfn_00
            va_hotseat = text_va + 0x800        # 0x401800: 300B offline Hotseat ("MULTIPLAYER")
            va_caller_pat = text_va + 0x900     # 0x401900: 64B NGP-patched caller with E8 call to 0x401980
            va_curated_l4 = text_va + 0x980     # 0x401980: 300B curated L4 function called only by patched 0x401900

            rdata = bytearray(0x600)
            def write_rtti_class(slot_idx: int, mangled: bytes, vfns: list[int]) -> int:
                base = slot_idx * 0x100
                td = rdata_va + base + 0x00
                bcd = rdata_va + base + 0x60
                barr = rdata_va + base + 0x70
                chd = rdata_va + base + 0x80
                col = rdata_va + base + 0xA0
                vtbl = rdata_va + base + 0xC4
                rdata[base + 8 : base + 8 + len(mangled) + 1] = mangled + b"\x00"
                struct.pack_into("<I", rdata, base + 0x60, td)
                struct.pack_into("<I", rdata, base + 0x70, bcd)
                struct.pack_into("<IIII", rdata, base + 0x80, 0, 0, 1, barr)
                struct.pack_into("<IIIII", rdata, base + 0xA0, 0, 0, 0, td, chd)
                struct.pack_into("<I", rdata, base + 0xC0, col)
                for i, fp in enumerate(vfns):
                    struct.pack_into("<I", rdata, base + 0xC4 + i * 4, fp)
                return vtbl

            # Deliberately put CLM_CharacterDriver at lower vtable VA than CConnection so old `clss[-1]` picks CConnection!
            vtbl_driver = write_rtti_class(0, b".?AVCLM_CharacterDriver@@", [va_driver_vfn0])
            vtbl_conn = write_rtti_class(1, b".?AV?$CConnection@VCCar@@ABVCSigCarControl@@@@", [va_conn_vfn0])
            vtbl_btn = write_rtti_class(2, b".?AVCButtonMenuItem@@", [va_btn_patched, va_btn_plain])
            vtbl_slider = write_rtti_class(3, b".?AV?$CNewSliderUI@MVCLocaleString@@@@", [va_slider_vfn0])

            text = bytearray(b"\x90" * 0xC00)
            # Embed vtable stores in constructors
            text[0x204:0x20A] = b"\xC7\x01" + struct.pack("<I", vtbl_conn)
            text[0x304:0x30A] = b"\xC7\x01" + struct.pack("<I", vtbl_driver)
            text[0x30C:0x312] = b"\xC7\x01" + struct.pack("<I", vtbl_conn)
            text[0x504:0x50A] = b"\xC7\x01" + struct.pack("<I", vtbl_slider)
            # Embed E8 relative call from 0x401908 -> 0x401980 so Layer B sees caller patched!
            call_site = va_caller_pat + 8
            rel = va_curated_l4 - (call_site + 5)
            text[0x908:0x90D] = b"\xE8" + struct.pack("<i", rel)

            rbr_pe = _build_synthetic_pe32(image_base=image_base, text_rva=0x1000, rdata_rva=0x2000, text_payload=bytes(text), rdata_payload=bytes(rdata))
            rbr_path = troot / "out" / "rbr_binaries" / "vanilla" / "RichardBurnsRally_SSE.exe"
            rbr_path.parent.mkdir(parents=True, exist_ok=True)
            rbr_path.write_bytes(rbr_pe)
            rbr_sha = hashlib.sha256(rbr_pe).hexdigest()

            ngp_pe = _build_synthetic_pe32(image_base=0x10000000, text_rva=0x1000, text_payload=b"\x90" * 0x200)
            ngp_path = troot / "out" / "rbr_game" / "Plugins" / "NGP.dll"
            ngp_path.parent.mkdir(parents=True, exist_ok=True)
            ngp_path.write_bytes(ngp_pe)
            ngp_sha = hashlib.sha256(ngp_pe).hexdigest()

            rx_pe = _build_synthetic_pe32(image_base=0x10000000, text_rva=0x1000, text_payload=b"\x90" * 0x200)
            rx_path = troot / "out" / "rbr_game" / "Plugins" / "rbr_rx.dll"
            rx_path.write_bytes(rx_pe)
            rx_sha = hashlib.sha256(rx_pe).hexdigest()

            def mk_fn(va: int, sz: int, name: str | None = None) -> dict:
                return {
                    "va": va,
                    "name": name or f"FUN_{va:08x}",
                    "namespace": "Global",
                    "source": "DEFAULT",
                    "is_external": False,
                    "is_thunk": False,
                    "thunk_target_ext": False,
                    "thunk_target_ns": "",
                    "thunk_target_name": "",
                    "body_bytes": sz,
                    "body_ranges": 1,
                    "insn_count": max(1, sz // 4),
                    "indirect_calls": 0,
                }

            rbr_export = {
                "program": {"name": "RichardBurnsRally_SSE.exe", "ghidra_version": "12.2", "sha256": rbr_sha},
                "segments": [{"name": ".text", "start": text_va, "end": text_va + 0x1000}],
                "entry_points": [{"va": va_conn_vfn0}],
                "strings": [
                    {"va": 0x00402500, "value": "#ferror in function 'LoadCharacter'."},
                    {"va": 0x00402540, "value": "MULTIPLAYER"},
                ],
                "symbols": [],
                "func_strings": [
                    {"func_va": va_tolua_char, "str_va": 0x00402500},
                    {"func_va": va_hotseat, "str_va": 0x00402540},
                ],
                "func_sym_refs": [],
                "functions": [
                    mk_fn(va_conn_vfn0, 28),
                    mk_fn(va_conn_cb, 400),
                    mk_fn(va_nonvirt_ctor, 300),
                    mk_fn(va_driver_ctor, 200),
                    mk_fn(va_driver_vfn0, 40),
                    mk_fn(va_tolua_char, 200),
                    mk_fn(va_opts_ctor, 400),
                    mk_fn(va_slider_vfn0, 40),
                    mk_fn(va_btn_patched, 120),
                    mk_fn(va_btn_plain, 40),
                    mk_fn(va_hotseat, 300),
                    mk_fn(va_caller_pat, 64),
                    mk_fn(va_curated_l4, 300),
                ],
                "call_edges": [
                    {"caller": va_conn_vfn0, "callee": va_conn_cb, "callee_ext": False, "kind": "call"},
                    {"caller": va_caller_pat, "callee": va_curated_l4, "callee_ext": False, "kind": "call"},
                ],
            }
            (exp_dir / "rbr_sse_non4gb.json").write_text(json.dumps(rbr_export), encoding="utf-8")

            ngp_export = {
                "program": {"name": "NGP.dll", "ghidra_version": "12.2", "sha256": ngp_sha},
                "segments": [{"name": ".text", "start": 0x10001000, "end": 0x10100000}],
                "entry_points": [{"va": 0x100499F0}],
                "strings": [{"va": 0x10080000, "value": "Plugins/NGP/telemetry"}],
                "symbols": [],
                "func_strings": [{"func_va": 0x100C3E00, "str_va": 0x10080000}],
                "func_sym_refs": [],
                "functions": [
                    mk_fn(0x100499F0, 26),
                    mk_fn(0x10049D50, 400),
                    mk_fn(0x100C3E00, 400),
                ],
                "call_edges": [
                    {"caller": 0x100499F0, "callee": 0x10049D50, "callee_ext": False, "kind": "call"},
                ],
            }
            (exp_dir / "ngp_dll.json").write_text(json.dumps(ngp_export), encoding="utf-8")

            rx_export = {
                "program": {"name": "rbr_rx.dll", "ghidra_version": "12.2", "sha256": rx_sha},
                "segments": [{"name": ".text", "start": 0x10001000, "end": 0x10030000}],
                "entry_points": [{"va": 0x100107F0}],
                "strings": [],
                "symbols": [],
                "func_strings": [],
                "func_sym_refs": [],
                "functions": [
                    mk_fn(0x100107F0, 500),
                    mk_fn(0x1001D510, 300),
                ],
                "call_edges": [
                    {"caller": 0x100107F0, "callee": 0x1001D510, "callee_ext": False, "kind": "call"},
                    {"caller": 0x100107F0, "callee": 1, "callee_ext": True, "callee_ns": "USER32.DLL", "callee_name": "CallWindowProcA", "kind": "external_call"},
                ],
            }
            (exp_dir / "rbr_rx_dll.json").write_text(json.dumps(rx_export), encoding="utf-8")

            conn = sqlite3.connect(":memory:")
            conn.execute("PRAGMA foreign_keys = ON;")
            conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
            conn.execute("PRAGMA foreign_keys = ON;")
            cur = conn.cursor()
            for art_id, kind, rel_p, pe_b, sha, base in [
                ("rbr_sse_non4gb", "executable", "out/rbr_binaries/vanilla/RichardBurnsRally_SSE.exe", rbr_pe, rbr_sha, image_base),
                ("ngp_dll", "dll", "out/rbr_game/Plugins/NGP.dll", ngp_pe, ngp_sha, 0x10000000),
                ("rbr_rx_dll", "dll", "out/rbr_game/Plugins/rbr_rx.dll", rx_pe, rx_sha, 0x10000000),
            ]:
                cur.execute(
                    "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) VALUES (?, ?, ?, ?, ?, 'x86', 32, ?, 'test')",
                    (art_id, kind, rel_p, len(pe_b), sha, base),
                )
                cur.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES (?, ?, 'test', '1')", (f"rev_{art_id}", art_id))
            for sid in ("physics_ngp", "rendering", "btb_rx_stages", "race_loop_ui"):
                cur.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES (?, ?, 1, 'd')", (sid, sid))

            # Seed curated symbols: L4 in RBR (0x401980), L4 "Subsumed:" in NGP (0x100499f0), L4 in rbr_rx (0x1001d510)
            cur.execute(
                "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification, subsystem_id, decompile_status, coverage_level, notes) "
                "VALUES ('rbr_sse_non4gb', 'rev_rbr_sse_non4gb', 'ram', ?, 'rbr_gearbox_crunch_audio_amplitude', 'local', 'physics_ngp', 'ok', 'L4', 'Verified gearbox crunch')",
                (va_curated_l4,),
            )
            cur.execute(
                "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification, subsystem_id, decompile_status, coverage_level, notes) "
                "VALUES ('ngp_dll', 'rev_ngp_dll', 'ram', ?, 'ngp_ntweak_vtable_parse_drive', 'local', 'physics_ngp', 'ok', 'L4', 'Subsumed: CBase::Parse vtable swap delegating to NGP parser')",
                (0x100499F0,),
            )
            cur.execute(
                "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification, subsystem_id, decompile_status, coverage_level, notes) "
                "VALUES ('rbr_rx_dll', 'rev_rbr_rx_dll', 'ram', ?, 'rx_load_fx_shader_with_track_override', 'local', 'btb_rx_stages', 'ok', 'L4', 'Verified fx loader')",
                (0x1001D510,),
            )
            # NGP hooks: one patching va_btn_patched, one call_patch at call_site inside va_caller_pat -> va_curated_l4
            cur.execute(
                "INSERT INTO binary_hooks(id, source_artifact_id, source_func_va, target_artifact_id, target_va, target_func_va, hook_kind, status, summary) "
                "VALUES ('hk_btn', 'ngp_dll', 269437392, 'rbr_sse_non4gb', ?, ?, 'code_patch', 'verified', 'patch btn')",
                (va_btn_patched, va_btn_patched),
            )
            cur.execute(
                "INSERT INTO binary_hooks(id, source_artifact_id, source_func_va, target_artifact_id, target_va, target_func_va, hook_kind, status, summary) "
                "VALUES ('hk_call', 'ngp_dll', 269437392, 'rbr_sse_non4gb', ?, ?, 'call_patch', 'verified', 'patch call')",
                (call_site + 1, va_caller_pat),
            )

            def ensure_rev(art_id: str, tool: str, ver: str, digest: str | None) -> str:
                rid = f"{art_id}:{tool}:{ver}"
                cur.execute(
                    "INSERT OR IGNORE INTO analysis_revisions(id, artifact_id, tool, tool_version, profile_digest) VALUES (?, ?, ?, ?, ?)",
                    (rid, art_id, tool, ver, digest),
                )
                return rid

            graph_triage.ingest_ghidra_and_triage(cur, troot, exp_dir, ensure_rev)
            rows = {
                (a, va): (b, r, cls)
                for a, va, b, r, cls in cur.execute(
                    "SELECT artifact_id, entry_va, triage_bucket, triage_reason, rtti_class FROM function_triage"
                ).fetchall()
            }

            # 1) signal_slot_glue: 28B Invoke stays trivial_or_signal_glue; 400B callback, 300B non-virtual ctor, and Driver ctor do NOT!
            self.assertEqual(rows[("rbr_sse_non4gb", va_conn_vfn0)][0], "trivial_or_signal_glue")
            self.assertIn(rows[("rbr_sse_non4gb", va_conn_cb)][0], ("in_scope_game", "unclassified_app"))
            self.assertIn(rows[("rbr_sse_non4gb", va_nonvirt_ctor)][0], ("in_scope_game", "unclassified_app"))
            self.assertEqual(rows[("rbr_sse_non4gb", va_driver_ctor)][0], "in_scope_game")
            self.assertEqual(rows[("rbr_sse_non4gb", va_driver_ctor)][2], "CLM_CharacterDriver")

            # 2) ui_menu_widget: tolua::LoadCharacter, >256B Options ctor, and NGP-patched button stay active; plain 40B widget stays excluded
            self.assertIn(rows[("rbr_sse_non4gb", va_tolua_char)][0], ("in_scope_game", "unclassified_app"))
            self.assertIn(rows[("rbr_sse_non4gb", va_opts_ctor)][0], ("in_scope_game", "unclassified_app"))
            self.assertEqual(rows[("rbr_sse_non4gb", va_btn_patched)][0], "in_scope_game")
            self.assertEqual(rows[("rbr_sse_non4gb", va_btn_plain)][0], "ui_menu_widget")

            # 3) out_of_scope: offline Hotseat ("MULTIPLAYER") must NOT be out_of_scope
            self.assertNotEqual(rows[("rbr_sse_non4gb", va_hotseat)][0], "out_of_scope")

            # 4) replaced_by_ngp must NOT override curated L4
            self.assertEqual(rows[("rbr_sse_non4gb", va_curated_l4)][0], "in_scope_game")

            # 5) NGP "Subsumed:" L4 + its exclusive L0 callee + telemetry path must NOT be plugin_infra_or_patcher
            self.assertEqual(rows[("ngp_dll", 0x100499F0)][0], "in_scope_game")
            self.assertEqual(rows[("ngp_dll", 0x10049D50)][0], "in_scope_game")
            self.assertNotEqual(rows[("ngp_dll", 0x100C3E00)][0], "plugin_infra_or_patcher")

            # 6) rbr_rx WndProc (>256B calling curated L4 shader loader) must NOT be platform_hal
            self.assertEqual(rows[("rbr_rx_dll", 0x100107F0)][0], "in_scope_game")
            conn.close()

    def test_audit_pre_wave0_bad_subsystem_and_gap_preserves_l2(self) -> None:
        conn = sqlite3.connect(":memory:")
        self._seed_pre_stage1c_fixture(conn)
        cur = conn.cursor()

        # Unknown subsystem_id must raise a contextual RuntimeError (not a generic IntegrityError)
        with self.assertRaisesRegex(RuntimeError, "unknown subsystem_id"):
            build_map.load_triage_dispositions(
                cur,
                [
                    {
                        "scope": "function",
                        "artifact_id": "rbr_sse_non4gb",
                        "va": "0x00403000",
                        "verdict": "missing_consequential",
                        "subsystem_id": "no_such_subsystem",
                        "rationale": "bad sub",
                    }
                ],
            )

        # Marking a gap on an L2 symbol must preserve L2 (only L0/L1 become 'G')
        cur.execute("UPDATE functions SET coverage_level = 'L2' WHERE artifact_id='rbr_sse_non4gb' AND entry_va=?", (0x00403000,))
        build_map.apply_gap_artifact_coverage(cur, "rbr_sse_non4gb", 0x00403000, "open")
        build_map.apply_gap_artifact_coverage(cur, "rbr_sse_non4gb", 0x00403100, "open")
        cov = dict(
            cur.execute(
                "SELECT entry_va, coverage_level FROM functions WHERE artifact_id='rbr_sse_non4gb' AND entry_va IN (?, ?)",
                (0x00403000, 0x00403100),
            ).fetchall()
        )
        self.assertEqual(cov[0x00403000], "L2")
        self.assertEqual(cov[0x00403100], "G")
        conn.close()

    def test_convergence_r1_tpe_rtti_demangle_vtable_ctor_bands_fingerprint_thunk(self) -> None:
        """Discriminating regression tests for TPE-1..TPE-6 and TGR-6/TGR-8."""
        # TPE-4: nested @@ MSVC templates preserve std:: and outer namespaces without collisions
        sb = graph_triage.demangle_msvc_rtti(
            ".?AV?$basic_stringbuf@DU?$char_traits@D@std@@V?$allocator@D@2@@std@@"
        )
        self.assertTrue(sb.startswith("std::basic_stringbuf<"), sb)
        self.assertEqual(graph_triage.classify_rtti_domain(sb), "third_party_stl_boost")

        # Distinct NMrReplay nested templates and NParticleSystem2D vs NParticleSystem must not collide
        r1 = graph_triage.demangle_msvc_rtti(
            ".?AV?$CStream@USBodyState@NMrReplay@@@NMrReplay@@"
        )
        r2 = graph_triage.demangle_msvc_rtti(
            ".?AV?$CStream@UdriveData@NMrReplay@@@NMrReplay@@"
        )
        self.assertNotEqual(r1, r2)
        p1 = graph_triage.demangle_msvc_rtti(".?AVCEmitter@NParticleSystem@@")
        p2 = graph_triage.demangle_msvc_rtti(".?AVCEmitter@NParticleSystem2D@@")
        self.assertNotEqual(p1, p2)

        # TGR-6: domain classification accuracy
        self.assertEqual(graph_triage.classify_rtti_domain("basic_stringbuf<_traits>"), "third_party_stl_boost")
        self.assertEqual(graph_triage.classify_rtti_domain("SOUND::CEngine"), "audio_pacenote")
        self.assertEqual(graph_triage.classify_rtti_domain("SOUND::CMixer"), "audio_pacenote")
        self.assertEqual(graph_triage.classify_rtti_domain("NHedgehog::CHH_ShaderDiffuse"), "rendering_fx")
        self.assertEqual(graph_triage.classify_rtti_domain("NHedgehog::CShaderCarPaint"), "rendering_fx")
        self.assertEqual(graph_triage.classify_rtti_domain("NMrReplay::CMrReplayCar"), "replay_ghost")
        self.assertEqual(graph_triage.classify_rtti_domain("CLM_CharacterCar"), "animation")
        self.assertEqual(graph_triage.classify_rtti_domain("SMenuSettings::SCareerPageSettings"), "ui_menu_hud")

        # TPE-1 + TPE-2 + TGR-8:
        # Build PE32 with a vtable whose slot 0 is an unrecovered .text pointer (_purecall)
        # followed by 2 recovered ram_fn_set slots, plus a misaligned 0xE8 CALL matching vtable_va.
        image_base = 0x10000000
        text_va = image_base + 0x1000
        rdata_va = image_base + 0x2000
        unrec_slot0 = text_va + 0x10  # inside .text, NOT in ram_fn_set
        vfn1_va = text_va + 0x40
        vfn2_va = text_va + 0x80
        ctor_va = text_va + 0xC0
        bogus_call_fn = text_va + 0x100

        rdata = bytearray(0x400)
        td_base = rdata_va + 0x000
        td_der = rdata_va + 0x040
        bcd0 = rdata_va + 0x080
        bcd1 = rdata_va + 0x0A0
        barr = rdata_va + 0x0C0
        chd = rdata_va + 0x0D0
        col_der = rdata_va + 0x0F0
        # Put vtable_der at 0x124 (lower .rdata VA than base!) to test TGR-8 base-vs-derived tie-break
        vtable_der = rdata_va + 0x124
        # Second COL/vtable for base at higher .rdata VA 0x184
        barr_b = rdata_va + 0x140
        chd_b = rdata_va + 0x150
        col_base = rdata_va + 0x160
        vtable_base = rdata_va + 0x184

        rdata[0x008 : 0x008 + len(b".?AVCCarSetupPageBase@@\x00")] = b".?AVCCarSetupPageBase@@\x00"
        rdata[0x048 : 0x048 + len(b".?AVCSpringsPage@@\x00")] = b".?AVCSpringsPage@@\x00"
        struct.pack_into("<I", rdata, 0x080, td_der)
        struct.pack_into("<I", rdata, 0x0A0, td_base)
        struct.pack_into("<II", rdata, 0x0C0, bcd0, bcd1)
        struct.pack_into("<IIII", rdata, 0x0D0, 0, 0, 2, barr)
        struct.pack_into("<IIIII", rdata, 0x0F0, 0, 0, 0, td_der, chd)
        struct.pack_into("<IIIII", rdata, 0x120, col_der, unrec_slot0, vfn1_va, vfn2_va, 0)

        struct.pack_into("<I", rdata, 0x140, bcd1)
        struct.pack_into("<IIII", rdata, 0x150, 0, 0, 1, barr_b)
        struct.pack_into("<IIIII", rdata, 0x160, 0, 0, 0, td_base, chd_b)
        struct.pack_into("<III", rdata, 0x180, col_base, vfn1_va, 0)

        text = bytearray(b"\x90" * 0x200)
        text[0x10] = 0xC3
        text[0x40] = 0xC3
        text[0x80] = 0xC3
        # ctor writes base first (+0x04) then derived (+0x10)
        text[0xC4:0xCA] = b"\xC7\x01" + struct.pack("<I", vtable_base)
        text[0xD0:0xD6] = b"\xC7\x01" + struct.pack("<I", vtable_der)
        text[0xDC] = 0xC3
        # bogus_call_fn has raw bytes matching vtable_der WITHOUT a valid mov/push immediate prefix
        text[0x104:0x10C] = b"\x55\x8B" + struct.pack("<I", vtable_der) + b"\x5D\xC3"

        pe = _build_synthetic_pe32(image_base=image_base, text_payload=bytes(text), rdata_payload=bytes(rdata))
        ram_set = {vfn1_va, vfn2_va, ctor_va, bogus_call_fn}
        ram_ranges = [
            (vfn1_va, vfn1_va + 0x10),
            (vfn2_va, vfn2_va + 0x10),
            (ctor_va, ctor_va + 0x20),
            (bogus_call_fn, bogus_call_fn + 0x20),
        ]
        rtti = graph_triage.parse_msvc32_rtti_and_ctors(pe, ram_set, ram_ranges)
        by_name = {c["demangled"]: c for c in rtti["classes"]}
        self.assertIn("CSpringsPage", by_name, "TPE-1: unrecovered slot 0 must not drop whole class")
        self.assertEqual(by_name["CSpringsPage"]["slot_count"], 3)
        slots_der = [(sidx, fp) for cn, _vva, sidx, fp in rtti["vtable_slots"] if cn == "CSpringsPage"]
        self.assertEqual(slots_der, [(1, vfn1_va), (2, vfn2_va)])
        ctor_fns = {fva for _cn, _vva, fva in rtti["ctors"]}
        self.assertIn(ctor_va, ctor_fns)
        self.assertNotIn(bogus_call_fn, ctor_fns, "TPE-2: raw non-imm32 bytes must not create bogus ctor")
        # TGR-8: ctor order & bases DAG must pick derived CSpringsPage over base CCarSetupPageBase
        ctor_cls_list = [cn for cn, _vva, fva in rtti["ctors"] if fva == ctor_va]
        bases_map = {c["demangled"]: set(c["bases"]) for c in rtti["classes"]}
        self.assertEqual(
            graph_triage.choose_primary_ctor_class(ctor_cls_list, bases_map),
            "CSpringsPage",
        )

        # TPE-3: detect_static_lib_bands trims leading/trailing game functions inside a 16KB window
        funcs_band = [
            {"va": 0x10028010, "name": "FUN_dls_game", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 400},
            {"va": 0x10029E00, "name": "_malloc", "namespace": "Global", "source": "ANALYSIS", "is_external": False, "is_thunk": False, "body_bytes": 200},
            {"va": 0x10029F00, "name": "_free", "namespace": "Global", "source": "ANALYSIS", "is_external": False, "is_thunk": False, "body_bytes": 200},
        ]
        fstrs_band = {
            0x10028010: ["DLS_AS::~DLS_AS"],
            0x10029E00: ["Microsoft Visual C++ Runtime Library", "runtime error", "R6002", "pure virtual function call"],
        }
        bands = graph_triage.detect_static_lib_bands(
            "rbr_rx_dll", 0x10028000, 0x1002C000, funcs_band, fstrs_band, {}, set(), set()
        )
        self.assertFalse(any(s <= 0x10028010 < e for s, e, _ in bands), "TPE-3: pre-band DLS_AS fn must not be swallowed")

        # TPE-5: normalized_x86_fingerprint distinguishes different imports/strings on identical opcodes
        code_a = (b"\x55\x8B\xEC\x68\x00\x20\x00\x10\xFF\x15\x04\x20\x00\x10" + b"\x90" * 40 + b"\x5D\xC3")
        pe_fp = _build_synthetic_pe32(image_base=0x10000000, text_payload=code_a)
        _, secs_fp = graph_triage.parse_pe_sections(pe_fp)
        fp_str = graph_triage.normalized_x86_fingerprint(
            pe_fp, secs_fp, 0x10001000, len(code_a), 20,
            imports={("MSVCP71.DLL", "basic_string_char")}, strings=["error writing da word"]
        )
        fp_wstr = graph_triage.normalized_x86_fingerprint(
            pe_fp, secs_fp, 0x10001000, len(code_a), 20,
            imports={("MSVCP71.DLL", "basic_string_wchar")}, strings=["error writing da fl00t"]
        )
        self.assertIsNotNone(fp_str)
        self.assertNotEqual(fp_str, fp_wstr, "TPE-5: distinct imports/strings must not collide")

    def test_convergence_r1_tgr_and_bm_contracts(self) -> None:
        """Discriminating regression tests for TGR-1..TGR-5/TGR-7 and BM-1..BM-6."""
        # BM-1: containing_func must respect upper bounds and return None in inter-function padding
        ranges = [(0x00401000, 0x00401050, 0x00401000), (0x00401100, 0x00401140, 0x00401100)]
        self.assertEqual(build_map.containing_func_ranges(ranges, 0x00401020), 0x00401000)
        self.assertIsNone(build_map.containing_func_ranges(ranges, 0x00401060))
        self.assertEqual(build_map.containing_func_ranges(ranges, 0x00401100), 0x00401100)

        # BM-2: Step 5b NGP pseudocode decoder handles all 6 missed patterns
        pe_rbr = _build_synthetic_pe32(
            image_base=0x00400000, text_rva=0x1000,
            text_payload=b"\x90" * 0x10 + b"\xE8\x00\x00\x00\x00" + b"\x90" * 0x100,
        )
        sample_pc = "\n".join([
            # 1) 3-arg wrapper ctor + outer cast + unsigned - 4
            "piVar1 = FUN_100e94a0(local_104c,FUN_10041fe0,0);",
            "iVar2 = *piVar1;",
            "piVar3 = FUN_10110b40(0x00401011);",
            "iVar4 = (int)(**(code **)(*piVar3 + 4))();",
            "local_20[2] = (int *)((iVar2 - iVar4) - 4);",
            "FUN_100e8d20(iVar4,(int)&local_20 + 8,4);",
            # 2) var_val copy propagation + commuted h + (-4 - t) + inline -5
            "local_30 = FUN_1004d360;",
            "piVar5 = local_30;",
            "piVar6 = FUN_10110b40(0x00401010);",
            "iVar7 = (**(code **)(*piVar6 + 4))();",
            "local_40 = piVar5 + (-5 - iVar7);",
            "FUN_100e8d20(iVar7,&local_40,5);",
            # 3) Consecutive stack-local target loops must NOT leak earlier loop's local_* slots
            "piVar8 = FUN_100e9230(local_800,FUN_1005f920);",
            "iVar9 = *piVar8;",
            "piVar6 = FUN_10110b40(0x00401020);",
            "local_6d8 = (**(code **)(*piVar6 + 4))();",
            "piVar6 = FUN_10110b40(0x00401024);",
            "local_6d4 = (**(code **)(*piVar6 + 4))();",
            "local_26c = &local_6d8;",
            "iVar7 = *local_26c;",
            "local_500 = (iVar9 - iVar7) + -4;",
            "if (local_264 == (int *)0x0) {",
            "  iVar7 = 0;",
            "}",
            "else {",
            "  iVar7 = FUN_100e8d20(iVar7,&local_500,4);",
            "}",
            "piVar8 = FUN_100e9230(local_804,FUN_100ee170);",
            "iVar9 = *piVar8;",
            "piVar6 = FUN_10110b40(0x00401028);",
            "local_6e0 = (**(code **)(*piVar6 + 4))();",
            "piVar6 = FUN_10110b40(0x0040102c);",
            "local_6dc = (**(code **)(*piVar6 + 4))();",
            "local_26c = &local_6e0;",
            "iVar7 = *local_26c;",
            "local_504 = (iVar9 - iVar7) + -4;",
            "FUN_100e8d20(iVar7,&local_504,4);",
        ])
        decoded = build_map.decode_ngp_pseudocode_hooks(sample_pc, pe_rbr, pe_rbr)
        handlers = {d["handler_va"] for d in decoded}
        self.assertIn(0x10041FE0, handlers)
        self.assertIn(0x1004D360, handlers)
        tgts_5f920 = [d["target_va"] for d in decoded if d["handler_va"] == 0x1005F920]
        tgts_ee170 = [d["target_va"] for d in decoded if d["handler_va"] == 0x100EE170]
        self.assertEqual(tgts_5f920, [0x00401020, 0x00401024])
        self.assertEqual(tgts_ee170, [0x00401028, 0x0040102C])

        # BM-3 + BM-4: Pass-1 same-verdict overlap rejected symmetrically; proposed/contradicted claim does NOT promote
        conn = sqlite3.connect(":memory:")
        self._seed_pre_stage1c_fixture(conn)
        cur = conn.cursor()
        ov_a = {
            "scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CMixed",
            "roles": ["vtable"], "verdict": "missing_consequential", "subsystem_id": "rendering", "rationale": "a",
        }
        ov_b = {
            "scope": "island", "artifact_id": "rbr_sse_non4gb", "island_id": 1,
            "verdict": "missing_consequential", "subsystem_id": "physics_ngp", "rationale": "b",
        }
        for pair in ([ov_a, ov_b], [ov_b, ov_a]):
            with self.assertRaisesRegex(RuntimeError, "overlapping|conflicting"):
                build_map.load_triage_dispositions(cur, pair)

        for st in ("proposed", "contradicted", "superseded"):
            changed = build_map.apply_claim_subject_coverage(
                cur,
                {"status": st, "subsystem_id": "physics_ngp"},
                {"artifact_id": "rbr_sse_non4gb", "va": "0x00403000"},
                set(),
            )
            self.assertFalse(changed, f"BM-4: status={st} must not promote coverage")
        cov_3000 = cur.execute(
            "SELECT coverage_level FROM functions WHERE artifact_id='rbr_sse_non4gb' AND entry_va=?",
            (0x00403000,),
        ).fetchone()[0]
        self.assertEqual(cov_3000, "L0")
        conn.close()

        # End-to-end graph_triage synthetic test covering TGR-1, TGR-2, TGR-3, TGR-4, TGR-5, TGR-7, TPE-6, BM-5, BM-6
        with tempfile.TemporaryDirectory() as tmp:
            troot = Path(tmp)
            rbr_pe_path = troot / "out" / "rbr_binaries" / "vanilla" / "RichardBurnsRally_SSE.exe"
            ngp_pe_path = troot / "out" / "rbr_game" / "Plugins" / "NGP.dll"
            rx_pe_path = troot / "out" / "rbr_game" / "Plugins" / "rbr_rx.dll"
            for p in (rbr_pe_path, ngp_pe_path, rx_pe_path):
                p.parent.mkdir(parents=True, exist_ok=True)

            # RBR PE: caller (0x00401000) calls callee (0x00401100) TWICE (only 1 patched -> TGR-4);
            # stateful thunk (0x00401200) is 11B `dec [mem]; jmp 0x401220` -> TPE-6;
            # 0x00401220 is 6B pure jmp thunk -> stays compiler_eh_thunk.
            rbr_text = bytearray(b"\x90" * 0x400)
            # Call 1 at 0x00401010 -> 0x00401100 (rel = 0x100 - 0x15 = 0xEB)
            rbr_text[0x10:0x15] = b"\xE8" + struct.pack("<i", 0x00401100 - (0x00401010 + 5))
            # Call 2 at 0x00401020 -> 0x00401100 (rel = 0x100 - 0x25 = 0xDB) -- patched by NGP
            rbr_text[0x20:0x25] = b"\xE8" + struct.pack("<i", 0x00401100 - (0x00401020 + 5))
            rbr_text[0x30] = 0xC3
            rbr_text[0x100] = 0xC3
            # 11B stateful thunk: ff 0d 40 53 8e 00 e9 15 00 00 00
            rbr_text[0x200:0x20B] = b"\xFF\x0D\x40\x53\x8E\x00\xE9" + struct.pack("<i", 0x15)
            # 6B pure IAT jmp thunk: ff 25 00 20 40 00
            rbr_text[0x220:0x226] = b"\xFF\x25\x00\x20\x40\x00"
            rbr_pe = _build_synthetic_pe32(image_base=0x00400000, text_rva=0x1000, text_payload=bytes(rbr_text))
            ngp_pe = _build_synthetic_pe32(image_base=0x10000000, text_rva=0x1000, text_payload=b"\x90" * 0x400)
            rx_pe = _build_synthetic_pe32(image_base=0x10000000, text_rva=0x1000, text_payload=b"\x90" * 0x400)
            rbr_pe_path.write_bytes(rbr_pe)
            ngp_pe_path.write_bytes(ngp_pe)
            rx_pe_path.write_bytes(rx_pe)

            exp_dir = troot / "out" / "ghidra_exports"
            exp_dir.mkdir(parents=True, exist_ok=True)
            rbr_sha = hashlib.sha256(rbr_pe).hexdigest()
            ngp_sha = hashlib.sha256(ngp_pe).hexdigest()
            rx_sha = hashlib.sha256(rx_pe).hexdigest()

            def mk_fn(va: int, name: str, body: int = 160, is_thunk: bool = False, tva: int = -1, text_ext: bool = False, tns: str = "", tname: str = "") -> dict:
                return {
                    "va": va, "name": name, "namespace": "Global", "source": "DEFAULT",
                    "is_external": False, "is_thunk": is_thunk,
                    "thunk_target_va": tva, "thunk_target_ext": text_ext,
                    "thunk_target_ns": tns, "thunk_target_name": tname,
                    "body_bytes": body, "body_ranges": 1, "insn_count": max(1, body // 4), "indirect_calls": 0,
                }

            # RBR: 2 disjoint active components bridged ONLY by tiny_leaf (0x401350, trivial_or_signal_glue) -> TGR-2!
            # Plus multi-hop thunk 0x401200 -> 0x401220 -> MSVCR71.DLL::operator_delete -> BM-6!
            (exp_dir / "rbr_sse_non4gb.json").write_text(json.dumps({
                "program": {"name": "RBR", "ghidra_version": "12.2", "sha256": rbr_sha},
                "segments": [{"name": ".text", "start": 0x00401000, "end": 0x00402000}],
                "entry_points": [{"va": 0x00401000}],
                "strings": [], "symbols": [], "func_strings": [], "func_sym_refs": [],
                "functions": [
                    mk_fn(0x00401000, "FUN_caller", 0x40),
                    mk_fn(0x00401100, "FUN_two_callsites", 0x40),
                    mk_fn(0x00401200, "FUN_stateful_thunk", 11, is_thunk=True, tva=0x00401220, text_ext=False),
                    mk_fn(0x00401220, "thunk_delete", 6, is_thunk=True, tva=0x00729000, text_ext=True, tns="MSVCR71.DLL", tname="operator_delete"),
                    mk_fn(0x00401300, "FUN_comp_a", 160),
                    mk_fn(0x00401350, "FUN_tiny_bridge", 8),  # tiny_leaf <= 24B, out_deg=0 -> trivial_or_signal_glue
                    mk_fn(0x00401400, "FUN_comp_b", 160),
                ],
                "call_edges": [
                    {"caller": 0x00401000, "callee": 0x00401100, "callee_ext": False, "kind": "call"},
                    {"caller": 0x00401000, "callee": 0x00401200, "callee_ext": False, "kind": "call"},
                    {"caller": 0x00401300, "callee": 0x00401350, "callee_ext": False, "kind": "call"},
                    {"caller": 0x00401400, "callee": 0x00401350, "callee_ext": False, "kind": "call"},
                ],
            }), encoding="utf-8")

            # NGP: curated L3 status/telemetry dialog 0x100e1250 + callee 0x100f1990 (TGR-1),
            # plus excluded hub 0x10110b40 (physics_ngp) called by active race_loop fn 0x10020000 (TGR-5)
            (exp_dir / "ngp_dll.json").write_text(json.dumps({
                "program": {"name": "NGP.dll", "ghidra_version": "12.2", "sha256": ngp_sha},
                "segments": [{"name": ".text", "start": 0x10001000, "end": 0x10120000}],
                "entry_points": [{"va": 0x100E1250}],
                "strings": [
                    {"va": 0x10150000, "value": "Next Generation Physics"},
                    {"va": 0x10150020, "value": "Patch"},
                    {"va": 0x10150030, "value": "Status"},
                ],
                "symbols": [], "func_sym_refs": [],
                "func_strings": [
                    {"func_va": 0x100E1250, "str_va": 0x10150000},
                    {"func_va": 0x100E1250, "str_va": 0x10150020},
                    {"func_va": 0x100E1250, "str_va": 0x10150030},
                ],
                "functions": [
                    mk_fn(0x100E1250, "FUN_100e1250", 9150),
                    mk_fn(0x100F1990, "FUN_100f1990", 200),
                    mk_fn(0x10110B40, "FUN_10110b40", 33),
                    mk_fn(0x10020000, "FUN_10020000", 200),
                ],
                "call_edges": [
                    {"caller": 0x100E1250, "callee": 0x100F1990, "callee_ext": False, "kind": "call"},
                    {"caller": 0x10020000, "callee": 0x10110B40, "callee_ext": False, "kind": "call"},
                ],
            }), encoding="utf-8")

            # rbr_rx_dll: minimal export WITHOUT naked trampoline 0x100018c0 (curated L2 in functions -> BM-5)
            (exp_dir / "rbr_rx_dll.json").write_text(json.dumps({
                "program": {"name": "rbr_rx.dll", "ghidra_version": "12.2", "sha256": rx_sha},
                "segments": [{"name": ".text", "start": 0x10001000, "end": 0x10002000}],
                "entry_points": [], "strings": [], "symbols": [], "func_strings": [], "func_sym_refs": [],
                "functions": [mk_fn(0x10001000, "FUN_rx_base", 64)],
                "call_edges": [],
            }), encoding="utf-8")

            conn2 = sqlite3.connect(":memory:")
            conn2.execute("PRAGMA foreign_keys = ON;")
            conn2.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
            conn2.execute("PRAGMA foreign_keys = ON;")
            cur2 = conn2.cursor()
            for sub in ("physics_ngp", "race_loop_ui", "btb_rx_stages"):
                cur2.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES (?, ?, 1, 'd')", (sub, sub))
            for aid, rpath, peb, base in [
                ("rbr_sse_non4gb", "out/rbr_binaries/vanilla/RichardBurnsRally_SSE.exe", rbr_pe, 0x00400000),
                ("ngp_dll", "out/rbr_game/Plugins/NGP.dll", ngp_pe, 0x10000000),
                ("rbr_rx_dll", "out/rbr_game/Plugins/rbr_rx.dll", rx_pe, 0x10000000),
            ]:
                cur2.execute(
                    "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) VALUES (?, 'dll', ?, ?, ?, 'x86', 32, ?, 't')",
                    (aid, rpath, len(peb), hashlib.sha256(peb).hexdigest(), base),
                )
                cur2.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES (?, ?, 't', '1')", (f"rev_{aid}", aid))

            # Seed functions + curated symbols
            for va in (0x00401000, 0x00401100, 0x00401200, 0x00401220, 0x00401300, 0x00401350, 0x00401400):
                cur2.execute(
                    "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification) VALUES ('rbr_sse_non4gb', 'rev_rbr_sse_non4gb', 'ram', ?, ?, 'local')",
                    (va, f"FUN_{va:08x}"),
                )
            for va, nm, sub, cov, notes in [
                (0x100E1250, "ngp_telemetry_dialog_toggles", "race_loop_ui", "L3", "NGP plugin menu handler | impl=[crates/rbr-viewer/src/menu.rs]"),
                (0x100F1990, "FUN_100f1990", None, "L0", ""),
                (0x10110B40, "ngp_resolve_rbr_exe_va", "physics_ngp", "L4", "Computes live RBR pointer."),
                (0x10020000, "FUN_10020000", None, "L0", ""),
            ]:
                cur2.execute(
                    "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification, subsystem_id, coverage_level, notes) VALUES ('ngp_dll', 'rev_ngp_dll', 'ram', ?, ?, 'local', ?, ?, ?)",
                    (va, nm, sub, cov, notes),
                )
            # Curated naked trampoline absent from rbr_rx_dll.json (BM-5)
            cur2.execute(
                "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification, subsystem_id, coverage_level, notes) VALUES ('rbr_rx_dll', 'rev_rbr_rx_dll', 'ram', ?, 'rx_trampoline_camera_render_hook', 'thunk', 'btb_rx_stages', 'L2', 'inline code hook')",
                (0x100018C0,),
            )
            cur2.execute(
                "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification) VALUES ('rbr_rx_dll', 'rev_rbr_rx_dll', 'ram', ?, 'FUN_rx_base', 'local')",
                (0x10001000,),
            )
            # Single NGP call_patch on ONLY call #2 (0x00401021) inside 0x00401000 -> TGR-4 must keep 0x00401100 alive
            cur2.execute(
                "INSERT INTO binary_hooks(id, source_artifact_id, source_func_va, source_module_label, target_artifact_id, target_va, target_func_va, hook_kind, status) VALUES ('h_one_call', 'ngp_dll', ?, 'Next Generation Physics', 'rbr_sse_non4gb', ?, ?, 'call_patch', 'verified')",
                (0x100F1990, 0x00401021, 0x00401000),
            )
            # Hook handler record for rx_trampoline_camera_render_hook
            cur2.execute(
                "INSERT INTO binary_hooks(id, source_artifact_id, source_func_va, target_artifact_id, target_va, handler_va, hook_kind, status) VALUES ('h_rx_tramp', 'rbr_rx_dll', ?, 'rbr_sse_non4gb', ?, ?, 'inline_jmp', 'verified')",
                (0x10001000, 0x00401000, 0x100018C0),
            )

            def ensure_rev2(art_id: str, tool: str, ver: str, digest: str | None) -> str:
                rid = f"{art_id}:{tool}:{ver}"
                cur2.execute(
                    "INSERT OR IGNORE INTO analysis_revisions(id, artifact_id, tool, tool_version, profile_digest) VALUES (?, ?, ?, ?, ?)",
                    (rid, art_id, tool, ver, digest),
                )
                return rid

            graph_triage.ingest_ghidra_and_triage(cur2, troot, exp_dir, ensure_rev2)
            rows2 = {
                (a, va): (b, sub, isl)
                for a, va, b, sub, isl in cur2.execute(
                    "SELECT artifact_id, entry_va, triage_bucket, inferred_subsystem, island_id FROM function_triage"
                ).fetchall()
            }
            # TGR-4: 0x00401100 still has unpatched callsite at 0x00401010 -> NOT replaced_by_ngp
            self.assertNotEqual(rows2[("rbr_sse_non4gb", 0x00401100)][0], "replaced_by_ngp")
            # TPE-6: 11B stateful thunk 0x00401200 must NOT be compiler_eh_thunk; 6B pure thunk 0x00401220 stays excluded
            self.assertNotEqual(rows2[("rbr_sse_non4gb", 0x00401200)][0], "compiler_eh_thunk")
            self.assertEqual(rows2[("rbr_sse_non4gb", 0x00401220)][0], "compiler_eh_thunk")
            # BM-6: multi-hop thunk 0x401200 -> 0x401220 -> MSVCR71.DLL::operator_delete populates func_imports for caller 0x401000
            imps = {
                (d, api)
                for d, api in cur2.execute(
                    "SELECT dll_name, api_name FROM func_imports WHERE artifact_id='rbr_sse_non4gb' AND func_va=?",
                    (0x00401000,),
                ).fetchall()
            }
            self.assertIn(("MSVCR71.DLL", "operator_delete"), imps)
            # TGR-2: tiny_leaf bridge 0x401350 must NOT fuse 0x401300 and 0x401400, and island_id == min(comp)
            self.assertIsNone(rows2[("rbr_sse_non4gb", 0x00401350)][2])
            self.assertEqual(rows2[("rbr_sse_non4gb", 0x00401300)][2], 0x00401300)
            self.assertEqual(rows2[("rbr_sse_non4gb", 0x00401400)][2], 0x00401400)
            # TGR-1: curated L3 ngp_telemetry_dialog_toggles (0x100e1250) and callee 0x100f1990 stay active
            self.assertEqual(rows2[("ngp_dll", 0x100E1250)][0], "in_scope_game")
            self.assertEqual(rows2[("ngp_dll", 0x100F1990)][0], "in_scope_game")
            # TGR-5: excluded hub 0x10110b40 must NOT vote physics_ngp onto active 0x10020000
            self.assertIsNone(rows2[("ngp_dll", 0x10020000)][1])
            # BM-5: curated rbr_rx_dll naked trampoline 0x100018c0 gets a synthesized function_triage row
            self.assertIn(("rbr_rx_dll", 0x100018C0), rows2)
            self.assertEqual(rows2[("rbr_rx_dll", 0x100018C0)][0], "in_scope_game")
            conn2.close()

    def test_convergence_r1_sqi_views_filters_and_rust_inventory(self) -> None:
        """Discriminating regression tests for SQI-1..SQI-9."""
        # SQI-5: canonical ARTIFACT_ALIASES shared across map_query & rust_inventory, including RichardBurnsRally_SSE.exe
        self.assertEqual(map_query.resolve_artifact("NGP.dll"), "ngp_dll")
        self.assertEqual(map_query.resolve_artifact("hh3d"), "hedgehog3d_dll")
        self.assertEqual(map_query.resolve_artifact("RichardBurnsRally_SSE.exe"), "rbr_sse_non4gb")
        self.assertEqual(map_query.resolve_artifact("RBR_SSE_NON4GB"), "rbr_sse_non4gb")
        self.assertIs(rust_inventory.KNOWN_ARTIFACT_ALIASES, map_query.ARTIFACT_ALIASES)

        sample_rs = "\n".join([
            "// RichardBurnsRally_SSE.exe!0x004b0140 and LM!0x1001fca9 and NgpFmodDaemon.exe!0x0000000140001000",
            "pub const unsafe fn fast_step() {}",
            '#[cfg(test)] mod tests { const S: &std::ffi::CStr = cr#"a " { b"#; fn t() {} }',
            '#[cfg(test)] mod external_tests;',
            '#[cfg(all(test, feature = "slow"))] mod slow_tests { fn s() {} }',
            '#[cfg(test)] pub(crate) struct TestOnly { x: u32 }',
            '#[cfg(test)] use super::foo; // trailing comment',
            '#[cfg(test)]',
            '#[allow(',
            '    dead_code,',
            ')]',
            'fn helper_test_only() {}',
            'pub fn real_prod_after() {}',
        ])
        # SQI-6: lexer & split_prod_lines handle cr#, same-line/compound cfg(test), pub struct, trailing comment, multiline attr, const unsafe fn
        prod_lines = rust_inventory.split_prod_lines(sample_rs, is_rust=True)
        prod_text = "\n".join(ln for _, ln in prod_lines)
        self.assertIn("pub const unsafe fn fast_step()", prod_text)
        self.assertIn("pub fn real_prod_after()", prod_text)
        self.assertNotIn("fn t()", prod_text)
        self.assertNotIn("fn s()", prod_text)
        self.assertNotIn("TestOnly", prod_text)
        self.assertNotIn("helper_test_only", prod_text)
        self.assertIsNotNone(rust_inventory.RE_FN_DECL.match("pub const unsafe fn fast_step() {}"))

        mentions = [
            (rust_inventory.KNOWN_ARTIFACT_ALIASES[m.group(1).lower()], int(m.group(2), 16))
            for m in rust_inventory.RE_VA_MENTION.finditer(prod_text)
        ]
        self.assertIn(("rbr_sse_non4gb", 0x004B0140), mentions)
        self.assertIn(("locomotion_dll", 0x1001FCA9), mentions)
        self.assertIn(("ngpfmod_daemon_x64", 0x140001000), mentions)

        # SQI-3: find_stale_impl_refs ignores comments/tests and checks qualifiers + declarations
        with tempfile.TemporaryDirectory() as tmp:
            troot = Path(tmp)
            f = troot / "crates" / "demo" / "src" / "lib.rs"
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_text(
                "\n".join([
                    "// StageSession::step mentioned only in comment",
                    "pub struct StageSession;",
                    "impl StageSession {",
                    "    pub fn update(&mut self) { let _local_only = 1; }",
                    "}",
                    "#[cfg(test)]",
                    "mod tests {",
                    "    fn test_it() { for step in 0..3 {} }",
                    "}",
                ]),
                encoding="utf-8",
            )
            stale = rust_inventory.find_stale_impl_refs(
                troot,
                [
                    {"artifact_id": "rbr_sse_non4gb", "va": "0x00401000", "impl_refs": ["crates/demo/src/lib.rs::StageSession::step"]},
                    {"artifact_id": "rbr_sse_non4gb", "va": "0x00401010", "impl_refs": ["crates/demo/src/lib.rs::NoSuchType::update"]},
                    {"artifact_id": "rbr_sse_non4gb", "va": "0x00401020", "impl_refs": ["crates/demo/src/lib.rs::StageSession::_local_only"]},
                    {"artifact_id": "rbr_sse_non4gb", "va": "0x00401030", "impl_refs": ["crates/demo/src/lib.rs::StageSession::update"]},
                ],
            )
            stale_refs = {r for _, r, _ in stale}
            self.assertIn("crates/demo/src/lib.rs::StageSession::step", stale_refs)
            self.assertIn("crates/demo/src/lib.rs::NoSuchType::update", stale_refs)
            self.assertIn("crates/demo/src/lib.rs::StageSession::_local_only", stale_refs)
            self.assertNotIn("crates/demo/src/lib.rs::StageSession::update", stale_refs)

        # SQI-1, SQI-2, SQI-4, SQI-7, SQI-8, SQI-9 on a synthetic schema v2 DB
        with tempfile.TemporaryDirectory() as tmp:
            db_path = Path(tmp) / "sqi.sqlite"
            conn = sqlite3.connect(db_path)
            conn.execute("PRAGMA foreign_keys = ON;")
            conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
            conn.execute("PRAGMA foreign_keys = ON;")
            cur = conn.cursor()
            cur.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
            for aid, kind in [("rbr_sse_non4gb", "executable"), ("hedgehog3d_dll", "dll"), ("ngp_dll", "dll")]:
                cur.execute(
                    "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) VALUES (?, ?, ?, 100, ?, 'x86', 32, 4194304, 'test')",
                    (aid, kind, f"out/{aid}", "a" * 64),
                )
                cur.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES (?, ?, 't', '1')", (f"rev_{aid}", aid))
            for sid in ("physics_ngp", "rendering"):
                cur.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES (?, ?, 1, 'd')", (sid, sid))

            # SQI-8: artifact-wide claim_subjects row with va=0 (NULL va_hex) must succeed
            cur.execute("INSERT INTO claims(id, subsystem_id, status, statement) VALUES ('CLM-ART', 'physics_ngp', 'supported', 'artifact-wide')")
            cur.execute("INSERT INTO claim_subjects(claim_id, artifact_id, va, role) VALUES ('CLM-ART', 'rbr_sse_non4gb', 0, 'subject')")
            self.assertIsNone(cur.execute("SELECT va_hex FROM claim_subjects WHERE claim_id='CLM-ART'").fetchone()[0])

            # Seed functions & function_triage for SQI-1, SQI-2, SQI-4, SQI-7, SQI-9:
            # 1) CPrivateCov: covered_fns=0 on rtti_classes, but has 1 L4 private_helper + 1 undec vfn -> MUST be in rtti-partial ONLY (not rtti)
            # 2) CSharedBase: covered_fns=1 on rtti_classes (inherited), 0 L4 rows in function_triage, 1 undec vfn -> MUST be in rtti ONLY (not dropped!)
            # 3) CMenuRescued: domain='ui_menu_hud', in_scope_game undec -> MUST appear in rtti (not dropped by stale domain filter!)
            # 4) hedgehog3d_dll NGP-patched active function (0x10048db0) + non-active third_party_lib NGP-patched fn (0x004ad8b0) -> SQI-2
            # 5) plugin_infra_or_patcher L4 caller (0x100f49d0) calling active >128B callee (0x10050000) -> SQI-7
            # 6) Barely-decided unclassified_app with 1KB missing + 9KB undecided -> SQI-9 max_consequential_pct_kb == 90.0
            fn_rows = [
                ("rbr_sse_non4gb", 0x00401000, "priv_l4", "L4", "in_scope_game", 512, "CPrivateCov", "private_helper", "physics_ngp", 0, ""),
                ("rbr_sse_non4gb", 0x00401200, "priv_undec", "L0", "in_scope_game", 512, "CPrivateCov", "vfn_00", "physics_ngp", 0, ""),
                ("rbr_sse_non4gb", 0x00402000, "shared_undec", "L0", "in_scope_game", 1024, "CSharedBase", "vfn_01", "physics_ngp", 0, ""),
                ("rbr_sse_non4gb", 0x00403000, "menu_rescued", "L0", "in_scope_game", 1024, "CMenuRescued", "ctor_dtor", None, 0, ""),
                ("rbr_sse_non4gb", 0x004AD8B0, "stl_len_err", "L0", "third_party_lib", 256, "", "", None, 1, "Sound"),
                ("rbr_sse_non4gb", 0x00405000, "gray_miss", "L0", "unclassified_app", 1024, "", "", None, 0, ""),
                ("rbr_sse_non4gb", 0x00406000, "gray_undec", "L0", "unclassified_app", 9216, "", "", None, 0, ""),
                ("rbr_sse_non4gb", 0x00407000, "oos_fn", "L0", "in_scope_game", 1024, "", "", "rendering", 0, ""),
                ("hedgehog3d_dll", 0x10048DB0, "hh_tex_ini", "L2", "in_scope_game", 2970, "", "", "rendering", 1, "Track Loading"),
                ("ngp_dll", 0x100F49D0, "ngp_inst", "L4", "plugin_infra_or_patcher", 4096, "", "", "physics_ngp", 0, ""),
                ("ngp_dll", 0x10050000, "ngp_core_callee", "L0", "in_scope_game", 512, "", "", None, 0, ""),
            ]
            for aid, va, nm, cov, bkt, bsz, rcls, rrole, sub, is_pat, mods in fn_rows:
                cur.execute(
                    "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification, subsystem_id, coverage_level) VALUES (?, ?, 'ram', ?, ?, 'local', ?, ?)",
                    (aid, f"rev_{aid}", va, nm, sub, cov),
                )
                cur.execute(
                    "INSERT INTO function_triage(artifact_id, entry_va, ghidra_name, body_bytes, body_ranges, display_name, rtti_class, rtti_role, inferred_subsystem, is_ngp_patched, ngp_patch_sites, ngp_patch_modules, triage_bucket, triage_reason) "
                    "VALUES (?, ?, ?, ?, 1, ?, ?, ?, ?, ?, ?, ?, ?, 'test')",
                    (aid, va, nm, bsz, nm, rcls, rrole, sub, is_pat, is_pat, mods, bkt),
                )
            cur.execute(
                "INSERT INTO rtti_classes(artifact_id, vtable_va, demangled_name, raw_mangled, domain, slot_count, ctor_count, covered_fns, total_own_bytes) VALUES "
                "('rbr_sse_non4gb', 4202496, 'CPrivateCov', '.?AVCPrivateCov@@', 'physics', 1, 0, 0, 512),"
                "('rbr_sse_non4gb', 4202752, 'CSharedBase', '.?AVCSharedBase@@', 'physics', 2, 0, 1, 1024),"
                "('rbr_sse_non4gb', 4203008, 'CMenuRescued', '.?AVCMenuRescued@@', 'ui_menu_hud', 1, 1, 0, 1024)"
            )
            cur.execute(
                "INSERT INTO call_edges(artifact_id, caller_va, callee_space, callee_va, edge_kind) VALUES ('ngp_dll', ?, 'ram', ?, 'direct')",
                (0x100F49D0, 0x10050000),
            )
            cur.execute(
                "INSERT INTO triage_dispositions(artifact_id, entry_va, verdict, rationale) VALUES "
                "('rbr_sse_non4gb', ?, 'missing_consequential', 'm'),"
                "('rbr_sse_non4gb', ?, 'out_of_scope', 'oos')",
                (0x00405000, 0x00407000),
            )
            # SQI-4: non-overlapping function_ranges + binary_hooks fallback
            cur.execute(
                "INSERT INTO function_ranges(artifact_id, start_va, end_va, entry_va) VALUES "
                "('rbr_sse_non4gb', ?, ?, ?), ('rbr_sse_non4gb', ?, ?, ?)",
                (0x00402000, 0x00402100, 0x00402000, 0x00402300, 0x00402400, 0x00402000),
            )
            cur.execute(
                "INSERT INTO binary_hooks(id, source_artifact_id, target_artifact_id, target_va, target_func_va, hook_kind, status) VALUES ('hk_split', 'ngp_dll', 'rbr_sse_non4gb', ?, ?, 'code_patch', 'verified')",
                (0x00402550, 0x00402000),
            )
            conn.commit()

            # Check SQI-4 resolution via function_ranges + binary_hooks
            db_idx = rust_inventory.load_db_index(conn)
            self.assertEqual(rust_inventory.resolve_va_in_db(db_idx, "rbr_sse_non4gb", 0x00402320)[:2], ("mid_function", 0x00402000))
            self.assertEqual(rust_inventory.resolve_va_in_db(db_idx, "rbr_sse_non4gb", 0x00402180)[:2], ("not_found", None))
            self.assertEqual(rust_inventory.resolve_va_in_db(db_idx, "rbr_sse_non4gb", 0x00402550)[:2], ("mid_function", 0x00402000))

            # Check SQI-1 partition
            uncov_rtti = {r[0] for r in cur.execute("SELECT demangled_name FROM v_uncovered_rtti_classes").fetchall()}
            self.assertEqual(uncov_rtti, {"CSharedBase", "CMenuRescued"})
            self.assertNotIn("CPrivateCov", uncov_rtti)

            # Check SQI-2 v_unmapped_ngp_targets includes hedgehog3d_dll and drops third_party_lib
            unmap_ngp = {(r[0], r[1]) for r in cur.execute("SELECT artifact_id, entry_hex FROM v_unmapped_ngp_targets").fetchall()}
            self.assertIn(("hedgehog3d_dll", "0x10048db0"), unmap_ngp)
            self.assertNotIn(("rbr_sse_non4gb", "0x004ad8b0"), unmap_ngp)

            # Check SQI-9 max_consequential_pct_kb on barely-decided unclassified_app (P=0, M=1KB, U=9KB -> min=0.0, max=90.0)
            cc_row = cur.execute(
                "SELECT min_consequential_pct_kb, max_consequential_pct_kb, consequential_pct_kb FROM v_consequential_coverage WHERE artifact_id='rbr_sse_non4gb' AND triage_bucket='unclassified_app'"
            ).fetchone()
            self.assertEqual(cc_row, (0.0, 90.0, 0.0))

            # Check SQI-7 v_l34_frontier: includes ngp callee of plugin_infra L4 and uses '(unassigned)'
            l34_rows = cur.execute("SELECT artifact_id, entry_hex, inferred_subsystem FROM v_l34_frontier").fetchall()
            self.assertIn(("ngp_dll", "0x10050000", "(unassigned)"), l34_rows)
            conn.close()

            def run_q(*qargs: str) -> tuple[int, str, str]:
                out, err = io.StringIO(), io.StringIO()
                with redirect_stdout(out), redirect_stderr(err):
                    rc = map_query.main(["--db", str(db_path), *qargs])
                return rc, out.getvalue(), err.getvalue()

            # SQI-2 CLI filters on hooks --unmapped
            rc, out, err = run_q("hooks", "--unmapped", "--artifact", "hh3d", "--module", "Track")
            self.assertEqual(rc, 0, err)
            self.assertIn("hedgehog3d_dll:0x10048db0", out)
            rc_bad, _, err_bad = run_q("hooks", "--unmapped", "--handler", "0x10001000")
            self.assertNotEqual(rc_bad, 0)

            # SQI-7 CLI: consequential subsystem prints oos=, l34 honors '(unassigned)', ngp honors --subsystem
            rc, out, err = run_q("frontier", "--kind", "consequential")
            self.assertEqual(rc, 0, err)
            sub_section = out.split("Consequential Coverage by Subsystem", 1)[1]
            self.assertIn("oos=", sub_section)
            rc, out, err = run_q("frontier", "--kind", "l34", "--subsystem", "(unassigned)")
            self.assertEqual(rc, 0, err)
            self.assertIn("0x10050000", out)
            rc, out, err = run_q("frontier", "--kind", "rtti", "--subsystem", "physics_ngp")
            self.assertEqual(rc, 0, err)
            self.assertIn("CSharedBase", out)
            self.assertNotIn("CMenuRescued", out)
            rc, out, err = run_q("frontier", "--kind", "ngp", "--artifact", "rbr")
            self.assertNotEqual(rc, 0)

    def test_convergence_r1_cqs_codeql_and_scripts(self) -> None:
        """Discriminating regression tests for CQS-1, CQS-3..CQS-10."""
        import importlib.util
        import zipfile

        # CQS-1: unified ARTIFACT_ALIASES, fmod 0x180000000, no silent fallback to ngp_dll, mixed-line bare VAs
        self.assertIs(build_codeql_map.ARTIFACT_ALIASES, map_query.ARTIFACT_ALIASES)
        self.assertEqual(build_codeql_map.infer_artifact_from_va(0x180012340, ""), "fmod_dll_x64")
        self.assertIsNone(build_codeql_map.infer_artifact_from_va(0x10059FE0, ""))
        self.assertEqual(build_codeql_map.infer_artifact_from_va(0x10059FE0, "ngp physics"), "ngp_dll")
        # Unknown explicit prefix must NOT fall through to ngp_dll; known RSF plugins must map accurately; mixed line keeps bare VA
        anchors = build_codeql_map.extract_comment_va_anchors(
            "/// Provenance: PaceNote.dll!0x10033870, UnknownMod.dll!0x10012340, RBR!0x004b0140 / 0x004b0200, fmod.dll!0x180010000"
        )
        art_vas = {(a, v) for a, v, _ in anchors}
        self.assertIn(("pacenote_dll", 0x10033870), art_vas)
        self.assertNotIn(("ngp_dll", 0x10012340), art_vas)
        self.assertNotIn(("ngp_dll", 0x10033870), art_vas)
        self.assertIn(("rbr_sse_non4gb", 0x004B0140), art_vas)
        self.assertIn(("rbr_sse_non4gb", 0x004B0200), art_vas)
        self.assertIn(("fmod_dll_x64", 0x180010000), art_vas)

        # CQS-7: parse_numeric_literal must NOT strip f32/f64 from hex integers
        self.assertEqual(build_codeql_map.parse_numeric_literal("0x10f32", "int"), float(0x10F32))
        self.assertEqual(build_codeql_map.parse_numeric_literal("0xf32", "int"), float(0xF32))
        self.assertEqual(build_codeql_map.parse_numeric_literal("0x0040f64", "int"), float(0x0040F64))

        # CQS-4: collect_real_lsp_keys parses named sub-block `Bendable_01_NGP ("..."` and strips `;` comments
        lsp_counts = build_codeql_map.parse_lsp_keys_from_text(
            '; Commented_NGP 1.0\nBendable_01_NGP ("Bendable_01_NGP"\n  Key_NGP 2.5 ; FakeInComment_NGP 9\n)\n'
        )
        self.assertIn("Bendable_01_NGP", lsp_counts)
        self.assertIn("Key_NGP", lsp_counts)
        self.assertNotIn("Commented_NGP", lsp_counts)
        self.assertNotIn("FakeInComment_NGP", lsp_counts)

        # CQS-5: open_recovery_ro enforces quarantine metadata, authorizer, and out/ref/ path guard
        with tempfile.TemporaryDirectory() as tmp:
            unredacted = Path(tmp) / "unredacted.sqlite"
            c = sqlite3.connect(unredacted)
            c.execute("CREATE TABLE metadata(key TEXT PRIMARY KEY, value TEXT NOT NULL)")
            c.commit()
            c.close()
            with self.assertRaises(sqlite3.DatabaseError):
                build_codeql_map.open_recovery_ro(unredacted)
            with self.assertRaises((PermissionError, sqlite3.DatabaseError)):
                build_codeql_map.open_recovery_ro(ROOT / "out" / "ref" / "anything.sqlite")

        # CQS-6 + CQS-8 + CQS-4 dynamic diff template + is_test handling in _run_two_way_audit_impl
        with tempfile.TemporaryDirectory() as tmp:
            ours_p = Path(tmp) / "ours.sqlite"
            rec_p = Path(tmp) / "rec.sqlite"
            rep_p = Path(tmp) / "rep.json"

            # Build minimal quarantined recovery DB
            rc = sqlite3.connect(rec_p)
            rc.execute("PRAGMA foreign_keys = ON;")
            rc.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
            rc.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
            for aid in ("ngp_dll", "rbr_sse_non4gb"):
                rc.execute(
                    "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) VALUES (?, 'dll', ?, 100, ?, 'x86', 32, 268435456, 't')",
                    (aid, f"out/{aid}", "a" * 64),
                )
                rc.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES (?, ?, 't', '1')", (f"rev_{aid}", aid))
            rc.execute("INSERT INTO subsystems(id, title, slice_order, description) VALUES ('physics_ngp', 'Phys', 1, 'd')")
            # Handler 0x100ee0b0 is native L4 with word "async" in notes (MUST NOT be non_native!)
            rc.execute(
                "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, end_va, size_bytes, name, classification, subsystem_id, coverage_level, notes) "
                "VALUES ('ngp_dll', 'rev_ngp_dll', 'ram', ?, ?, 256, 'ngp_engine_fire_signal_async', 'local', 'physics_ngp', 'L4', 'Native Rust async signal bridge | impl=[crates/rbr-physics/src/a.rs]')",
                (0x100EE0B0, 0x100EE1B0),
            )
            rc.execute(
                "INSERT INTO function_triage(artifact_id, entry_va, ghidra_name, body_bytes, display_name, inferred_subsystem, triage_bucket, triage_reason) "
                "VALUES ('ngp_dll', ?, 'FUN_100ee0b0', 256, 'ngp_engine_fire_signal_async', 'physics_ngp', 'in_scope_game', 'curated_L4')",
                (0x100EE0B0,),
            )
            rc.execute(
                "INSERT INTO function_ranges(artifact_id, start_va, end_va, entry_va) VALUES ('ngp_dll', ?, ?, ?)",
                (0x100EE0B0, 0x100EE1B0, 0x100EE0B0),
            )
            rc.execute(
                "INSERT INTO binary_hooks(id, source_artifact_id, source_func_va, target_artifact_id, target_va, handler_va, hook_kind, status) "
                "VALUES ('hk_async', 'ngp_dll', ?, 'rbr_sse_non4gb', ?, ?, 'call_patch', 'verified')",
                (0x100F49D0, 0x00401000, 0x100EE0B0),
            )
            rc.commit()
            rc.close()

            # Build minimal ours.sqlite with test-only anchor vs mid-function prod anchor + new DiffMap template
            oc = sqlite3.connect(ours_p)
            oc.executescript(
                """
                CREATE TABLE crates(name TEXT PRIMARY KEY, file_count INT, fn_count INT, type_count INT);
                CREATE TABLE functions(id INTEGER PRIMARY KEY, crate TEXT, file TEXT, start_line INT, end_line INT, name TEXT, impl_target TEXT, qual_name TEXT, visibility TEXT, is_test INT);
                CREATE TABLE types(id INTEGER PRIMARY KEY, crate TEXT, file TEXT, start_line INT, end_line INT, kind TEXT, name TEXT, member_count INT);
                CREATE TABLE call_edges(caller_crate TEXT, caller_file TEXT, caller_line INT, caller_name TEXT, callee_crate TEXT, callee_file TEXT, callee_line INT, callee_name TEXT, call_line INT);
                CREATE TABLE string_keys(crate TEXT, file TEXT, line INT, fn_name TEXT, fn_line INT, raw_literal TEXT, value TEXT);
                CREATE TABLE numeric_constants(crate TEXT, file TEXT, line INT, fn_name TEXT, fn_line INT, kind TEXT, raw_literal TEXT, numeric_val REAL);
                CREATE TABLE va_anchors(crate TEXT, file TEXT, line INT, fn_name TEXT, artifact_id TEXT, va INT, va_hex TEXT, anchor_kind TEXT, raw_comment TEXT);
                INSERT INTO crates VALUES ('rbr-viewer', 1, 2, 0), ('rbr-formats', 1, 1, 0);
                INSERT INTO functions VALUES (1, 'rbr-viewer', 'crates/rbr-viewer/src/main.rs', 1, 10, 'prod_fn', '', 'prod_fn', 'pub', 0);
                INSERT INTO functions VALUES (2, 'rbr-viewer', 'crates/rbr-viewer/src/main.rs', 20, 30, 'inline_test_fn', '', 'inline_test_fn', 'private', 1);
                INSERT INTO functions VALUES (3, 'rbr-formats', 'crates/rbr-formats/src/setup.rs', 1, 10, 'parse', '', 'parse', 'pub', 0);
                INSERT INTO string_keys VALUES ('rbr-formats', 'crates/rbr-formats/src/setup.rs', 2, 'parse', 1, '"Center"', 'Center');
                INSERT INTO string_keys VALUES ('rbr-formats', 'crates/rbr-formats/src/setup.rs', 3, 'parse', 1, '"{prefix}DiffMapLockPctMin_NGP"', '{prefix}DiffMapLockPctMin_NGP');
                INSERT INTO string_keys VALUES ('rbr-formats', 'crates/rbr-formats/tests/t.rs', 4, 'test_fn', 1, '"TestOnlyKey_NGP"', 'TestOnlyKey_NGP');
                INSERT INTO va_anchors VALUES ('rbr-viewer', 'crates/rbr-viewer/src/main.rs', 5, 'prod_fn', 'ngp_dll', 269410512, '0x100ee0d0', 'qualified_comment', 'NGP!0x100ee0d0');
                INSERT INTO va_anchors VALUES ('rbr-viewer', 'crates/rbr-viewer/src/main.rs', 25, 'inline_test_fn', 'ngp_dll', 269410480, '0x100ee0b0', 'qualified_comment', 'NGP!0x100ee0b0');
                """
            )
            oc.commit()
            oc.close()

            oc_ro = sqlite3.connect(ours_p)
            rc_ro = build_codeql_map.open_recovery_ro(rec_p)
            out_buf = io.StringIO()
            with mock.patch.object(
                build_codeql_map,
                "collect_real_lsp_keys",
                return_value={"CenterDiffMapLockPctMin_NGP": 10, "TestOnlyKey_NGP": 5},
            ):
                with redirect_stdout(out_buf):
                    build_codeql_map._run_two_way_audit_impl(oc_ro, rc_ro, rep_p)
            oc_ro.close()
            rc_ro.close()

            rep = json.loads(rep_p.read_text(encoding="utf-8"))
            # CQS-6: 0x100ee0b0 must NOT be classified non_native (and mid-fn prod anchor 0x100ee0d0 anchors it!)
            self.assertEqual(len(rep["handlers_non_native"]), 0)
            self.assertEqual(len(rep["handlers_anchored"]), 1)
            # CQS-4: {prefix}DiffMapLockPctMin_NGP resolves CenterDiffMapLockPctMin_NGP; TestOnlyKey_NGP in /tests/ is excluded
            self.assertEqual(rep["ngp_lsp_keys_present"], 1)
            missing_names = [k for k, _ in rep["ngp_lsp_keys_missing"]]
            self.assertNotIn("CenterDiffMapLockPctMin_NGP", missing_names)
            self.assertIn("TestOnlyKey_NGP", missing_names)
            # CQS-8: rbr-viewer appears in non-test anchor breakdown with anchored_fns=1 (excluding inline_test_fn)
            self.assertIn("rbr-viewer", out_buf.getvalue())
            self.assertIn("non_test_fns=   1  anchored_fns=  1", out_buf.getvalue())

        # CQS-3 + CQS-10: scripts/unpack_rsf.py rejects traversal, absolute/drive paths, symlinks, non-contiguous splits
        spec = importlib.util.spec_from_file_location("unpack_rsf", ROOT / "scripts" / "unpack_rsf.py")
        assert spec and spec.loader
        unpack_rsf = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(unpack_rsf)

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            # Symlink zip entry rejected before extraction
            bad_sym_zip = t / "sym.zip"
            with zipfile.ZipFile(bad_sym_zip, "w") as zf:
                zi = zipfile.ZipInfo("evil_link.dll")
                zi.create_system = 3
                zi.external_attr = (0o120777 << 16)
                zf.writestr(zi, "/etc/passwd")
            with self.assertRaisesRegex(RuntimeError, "symlink|unsafe"):
                unpack_rsf.validate_archive_entries(bad_sym_zip)

            # Traversal and Windows drive path rejected
            bad_trav_zip = t / "trav.zip"
            with zipfile.ZipFile(bad_trav_zip, "w") as zf:
                zf.writestr("../escape.dll", b"x")
            with self.assertRaisesRegex(RuntimeError, "unsafe|traversal"):
                unpack_rsf.validate_archive_entries(bad_trav_zip)

            bad_drv_zip = t / "drv.zip"
            with zipfile.ZipFile(bad_drv_zip, "w") as zf:
                zf.writestr("C:\\Windows\\evil.dll", b"x")
            with self.assertRaisesRegex(RuntimeError, "unsafe|absolute|drive"):
                unpack_rsf.validate_archive_entries(bad_drv_zip)

            # Non-contiguous split parts (001, 003) rejected
            src_d = t / "src"
            src_d.mkdir()
            (src_d / "rbr_install.7z.001").write_bytes(b"a")
            (src_d / "rbr_install.7z.003").write_bytes(b"c")
            with mock.patch.object(unpack_rsf, "SRC_DIR", src_d), mock.patch.object(unpack_rsf, "TMP_DIR", t / "tmp"):
                with self.assertRaisesRegex(RuntimeError, "contiguous|missing"):
                    unpack_rsf.assemble_split_rbr_install()

        # CQS-9: clippy-all-os.sh strips CR from rustc/rustup output and uses grep -Fqx
        clippy_sh = (ROOT / "scripts" / "clippy-all-os.sh").read_text(encoding="utf-8")
        self.assertIn("tr -d '\\r'", clippy_sh)
        self.assertIn("grep -Fqx", clippy_sh)

    def test_convergence_r1_low_polish(self) -> None:
        """Discriminating regression tests for Batch-4 Low fixes (TPE-7, TGR-9, BM-7, BM-8, SQI-10, SQI-11, CQS-11, CQS-12)."""
        # CQS-11: unquote_rust_string supports r##"..."##, b"...", c"...", \xHH, \u{...}, \<newline>
        self.assertEqual(build_codeql_map.unquote_rust_string('r##"a "# b"##'), 'a "# b')
        self.assertEqual(build_codeql_map.unquote_rust_string(r'b"\x05vorbis"'), "\x05vorbis")
        self.assertEqual(build_codeql_map.unquote_rust_string(r'"\u{feff}hi"'), "\ufeffhi")
        self.assertEqual(build_codeql_map.unquote_rust_string('"line1\\\n    line2"'), "line1line2")
        self.assertEqual(build_codeql_map.parse_numeric_literal("-3.5_f32", "float"), -3.5)

        # BM-8: VA >= 2**63 rejected; 100%-shadowed Pass-1 rule rejected; vfnX LIKE doesn't match vfn_
        with self.assertRaisesRegex(RuntimeError, "out-of-range|64-bit"):
            build_map._parse_disposition_va(1 << 63, "ctx")

        conn = sqlite3.connect(":memory:")
        self._seed_pre_stage1c_fixture(conn)
        cur = conn.cursor()
        # 100%-shadowed Pass-1 cluster rule (CUncov has only 0x00402800, overridden by Pass-2 function)
        with self.assertRaisesRegex(RuntimeError, "shadowed"):
            build_map.load_triage_dispositions(
                cur,
                [
                    {"scope": "rtti_class", "artifact_id": "rbr_sse_non4gb", "rtti_class": "CUncov", "verdict": "plumbing_irrelevant", "rationale": "cluster"},
                    {"scope": "function", "artifact_id": "rbr_sse_non4gb", "va": "0x00402800", "verdict": "missing_consequential", "rationale": "override all"},
                ],
            )
        conn.close()

        # SQI-10: LIKE escaping, hooks --target <art>:<va>, refs source_site_va, outline max-depth re-expansion
        with tempfile.TemporaryDirectory() as tmp:
            db_path = Path(tmp) / "sqi10.sqlite"
            c = sqlite3.connect(db_path)
            c.execute("PRAGMA foreign_keys = ON;")
            c.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
            c.execute("INSERT INTO metadata(key, value) VALUES ('rerbr_quarantined', 'true')")
            for aid in ("rbr_sse_non4gb", "ngp_dll"):
                c.execute(
                    "INSERT INTO artifacts(id, kind, rel_path, size_bytes, sha256, arch, bits, image_base, role) VALUES (?, 'dll', ?, 100, ?, 'x86', 32, 4194304, 't')",
                    (aid, f"out/{aid}", "a" * 64),
                )
                c.execute("INSERT INTO analysis_revisions(id, artifact_id, tool, tool_version) VALUES (?, ?, 't', '1')", (f"rev_{aid}", aid))
            # root(0x401000) -> mid(0x401100) -> target(0x401200) -> leaf(0x401300), AND root -> target
            for va, nm in [(0x401000, "fn_root"), (0x401100, "fn_mid"), (0x401200, "fn_target"), (0x401300, "fn_leaf")]:
                c.execute(
                    "INSERT INTO functions(artifact_id, revision_id, address_space, entry_va, name, classification) VALUES ('rbr_sse_non4gb', 'rev_rbr_sse_non4gb', 'ram', ?, ?, 'local')",
                    (va, nm),
                )
                c.execute(
                    "INSERT INTO function_triage(artifact_id, entry_va, ghidra_name, body_bytes, display_name, triage_bucket, triage_reason) VALUES ('rbr_sse_non4gb', ?, ?, 64, ?, 'in_scope_game', 't')",
                    (va, nm, nm),
                )
            for u, v in [(0x401000, 0x401100), (0x401100, 0x401200), (0x401200, 0x401300), (0x401000, 0x401200)]:
                c.execute(
                    "INSERT INTO call_edges(artifact_id, caller_va, callee_space, callee_va, edge_kind) VALUES ('rbr_sse_non4gb', ?, 'ram', ?, 'direct')",
                    (u, v),
                )
            c.execute(
                "INSERT INTO func_strings(artifact_id, func_va, str_va, value) VALUES ('rbr_sse_non4gb', ?, 4202496, 'Ambient')",
                (0x401000,),
            )
            c.execute(
                "INSERT INTO rtti_classes(artifact_id, vtable_va, demangled_name, raw_mangled, domain, slot_count, ctor_count, covered_fns, total_own_bytes) VALUES ('rbr_sse_non4gb', 4202500, 'CCarSound', '.?AVCCarSound@@', 'audio_pacenote', 1, 0, 0, 64)"
            )
            c.execute(
                "INSERT INTO binary_hooks(id, source_artifact_id, source_func_va, source_site_va, target_artifact_id, target_va, target_func_va, hook_kind, status) "
                "VALUES ('hk_site', 'ngp_dll', ?, ?, 'rbr_sse_non4gb', ?, ?, 'patch_site', 'observed')",
                (0x10001000, 0x100010BE, 0x401000, 0x401000),
            )
            c.commit()
            c.close()

            def run_q(*qargs: str) -> tuple[int, str, str]:
                out, err = io.StringIO(), io.StringIO()
                with redirect_stdout(out), redirect_stderr(err):
                    rc = map_query.main(["--db", str(db_path), *qargs])
                return rc, out.getvalue(), err.getvalue()

            # LIKE '_' must NOT match arbitrary char
            rc, out, err = run_q("strings", "a_b")
            self.assertEqual(rc, 0, err)
            self.assertNotIn("Ambient", out)
            rc, out, err = run_q("class", "C_r")
            self.assertEqual(rc, 0, err)
            self.assertNotIn("CCarSound", out)
            # hooks --target accepts <art>:<va>
            rc, out, err = run_q("hooks", "--target", "rbr:0x00401000")
            self.assertEqual(rc, 0, err)
            self.assertIn("hk_site", out)
            # refs finds source_site_va
            rc, out, err = run_q("refs", "ngp:0x100010be")
            self.assertEqual(rc, 0, err)
            self.assertIn("hk_site", out)
            # outline depth=2 visits target at depth=2 (unexpanded) then depth=1 (MUST expand leaf!)
            rc, out, err = run_q("outline", "rbr:0x00401000", "--depth", "2")
            self.assertEqual(rc, 0, err)
            self.assertIn("fn_leaf", out)

        # SQI-11: validate_classifications inverse invariants + non-list target_artifacts
        with tempfile.TemporaryDirectory() as tmp:
            troot = Path(tmp)
            f = troot / "crates" / "demo" / "src" / "lib.rs"
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_text("pub fn ok() {}\n", encoding="utf-8")
            errs1 = rust_inventory.validate_classifications(
                troot / "crates",
                troot,
                [{"path": "crates/demo/src/lib.rs", "role": "retail_behavior", "slice": "1B-1", "stage1b_status": "not_applicable", "target_artifacts": []}],
                valid_artifacts={"rbr_sse_non4gb"},
            )
            self.assertTrue(any("not_applicable" in e for e in errs1), errs1)
            errs2 = rust_inventory.validate_classifications(
                troot / "crates",
                troot,
                [{"path": "crates/demo/src/lib.rs", "role": "native_rust", "slice": "1B-1", "stage1b_status": "not_applicable", "target_artifacts": "rbr_sse_non4gb"}],
                valid_artifacts={"rbr_sse_non4gb"},
            )
            self.assertTrue(any("slice" in e for e in errs2), errs2)
            self.assertTrue(any("list" in e for e in errs2), errs2)

        # TPE-7: parse_msvc64_rtti_and_ctors exists and recovers x64 RTTI vtable slots on synthetic PE32+
        self.assertTrue(hasattr(graph_triage, "parse_msvc64_rtti_and_ctors"))
        # ModelSignatures.java skips thunks in pre-pass
        ms_src = (TOOLS_DIR / "ModelSignatures.java").read_text(encoding="utf-8")
        self.assertIn("f.isExternal() || f.isThunk()", ms_src)

    def test_convergence_r2_fixes(self) -> None:
        """Discriminating regression tests for all 15 Round-2 findings."""
        import importlib.util
        import typing
        import zipfile

        # TPE-R2-4: get_type_hints(parse_msvc64_rtti_and_ctors) must not raise NameError('Any')
        hints = typing.get_type_hints(graph_triage.parse_msvc64_rtti_and_ctors)
        self.assertIn("return", hints)

        # TPE-R2-2: AMD 3DNow! 0F 0E (FEMMS) & 0F 0F /r ib (PFMUL) must not desync
        femms_seq = bytearray.fromhex("0f0e8b4424088b54240c")
        graph_triage._mask_x86_32_instructions(femms_seq)
        self.assertEqual(bytes(femms_seq[:6]), bytes.fromhex("0f0e8b442408"))
        pfmul_seq = bytearray.fromhex("0f0fc2b48b442408")
        graph_triage._mask_x86_32_instructions(pfmul_seq)
        self.assertEqual(bytes(pfmul_seq), bytes.fromhex("0f0fc2b48b442408"))

        # TPE-R2-3: UTF-16LE wide string adjacent to vtable in .rdata (even 16B-aligned L"Pl" + L"ug") stops slot_count cleanly
        image_base = 0x00400000
        text_rva = 0x1000
        rdata_rva = 0x2F0000
        fn0_va = image_base + text_rva + 0x10
        td_off = 0x00
        bcd_off = 0x40
        barr_off = 0x60
        chd_off = 0x70
        col_off = 0x90
        vtbl_meta_off = 0xB0
        rdata = bytearray(0x200)
        rdata[td_off + 8 : td_off + 8 + 16] = b".?AVCTestUI@@\x00\x00\x00"
        struct.pack_into("<I", rdata, bcd_off, image_base + rdata_rva + td_off)
        struct.pack_into("<I", rdata, barr_off, image_base + rdata_rva + bcd_off)
        struct.pack_into("<IIII", rdata, chd_off, 0, 0, 1, image_base + rdata_rva + barr_off)
        struct.pack_into(
            "<IIIII",
            rdata,
            col_off,
            0,
            0,
            0,
            image_base + rdata_rva + td_off,
            image_base + rdata_rva + chd_off,
        )
        struct.pack_into("<I", rdata, vtbl_meta_off, image_base + rdata_rva + col_off)
        struct.pack_into("<I", rdata, vtbl_meta_off + 4, fn0_va)
        struct.pack_into("<I", rdata, vtbl_meta_off + 8, 0x006C0050)  # UTF-16LE L"Pl" (16B-aligned!)
        struct.pack_into("<I", rdata, vtbl_meta_off + 12, 0x00670075)  # UTF-16LE L"ug"
        pe_wide = _build_synthetic_pe32(
            image_base=image_base,
            text_rva=text_rva,
            text_payload=b"\x90" * 0x2E0000,
            rdata_rva=rdata_rva,
            rdata_payload=bytes(rdata),
        )
        rtti_wide = graph_triage.parse_msvc32_rtti_and_ctors(pe_wide, {fn0_va}, [(fn0_va, fn0_va + 16, fn0_va)])
        self.assertEqual(len(rtti_wide["classes"]), 1)
        self.assertEqual(rtti_wide["classes"][0]["slot_count"], 1, "TPE-R2-3: UTF-16LE wide string must not inflate slot_count")

        # TPE-R2-1: detect_static_lib_bands must NOT trim pure stringless library bands without game anchors,
        # and COMDAT STL ctors must NOT drag trim past real game code.
        pure_lib_funcs = [
            {"va": 0x10028010, "name": "FUN_lib_math_0", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 0x400},
            {"va": 0x10028500, "name": "FUN_lib_detour", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 0x200},
            {"va": 0x10028800, "name": "FUN_lib_math_1", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 0x400},
        ]
        pure_lib_strs = {0x10028500: [".detour", "Microsoft Visual C++ Runtime Library"]}
        bands_pure = graph_triage.detect_static_lib_bands(
            "rbr_rx_dll", 0x10028000, 0x1002C000, pure_lib_funcs, pure_lib_strs, {}, set(), set()
        )
        self.assertTrue(any(s <= 0x10028010 < e for s, e, _ in bands_pure), "TPE-R2-1: pure lib math before .detour must stay in band")
        self.assertTrue(any(s <= 0x10028800 < e for s, e, _ in bands_pure), "TPE-R2-1: pure lib math after .detour must stay in band")

        # TPE-R2-1 (b): COMDAT STL ctor before <=64B game RTTI must NOT swallow game code before D3DX9
        mixed_lm_funcs = [
            {"va": 0x1003C6B0, "name": "FUN_stl", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 0x100},
            {"va": 0x1003CA70, "name": "FUN_game", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 0x40},
            {"va": 0x1003D0B0, "name": "FUN_ring", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 37},
            {"va": 0x1003D2F3, "name": "FUN_d3dx_math", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 0x200},
            {"va": 0x1003E000, "name": "FUN_d3dx_str", "namespace": "Global", "source": "DEFAULT", "is_external": False, "is_thunk": False, "body_bytes": 0x200},
        ]
        mixed_lm_strs = {0x1003E000: ["DisableMMX", "DisablePSGP"]}
        mixed_lm_rtti = {0x1003C6B0: {"third_party_stl_boost"}, 0x1003D0B0: {"app_other"}}
        bands_lm = graph_triage.detect_static_lib_bands(
            "locomotion_dll", 0x1003C000, 0x10040000, mixed_lm_funcs, mixed_lm_strs, mixed_lm_rtti, set(), set()
        )
        self.assertFalse(any(s <= 0x1003CA70 < e for s, e, _ in bands_lm), "TPE-R2-1: game fn before CRingBuffer must not be swallowed")
        self.assertTrue(any(s <= 0x1003D2F3 < e for s, e, _ in bands_lm), "TPE-R2-1: D3DX9 math right after CRingBuffer must stay in band")

        # TGR2-1 & TGR2-2: _UI_LOGIC_CLASS_KEYWORDS protects CarInfo/SMenuSetting, and domain priority beats shorter HAL base name
        self.assertTrue(any(k in "CCarInfoUI" for k in graph_triage._UI_LOGIC_CLASS_KEYWORDS))
        self.assertTrue(any(k in "SMenuSetting" for k in graph_triage._UI_LOGIC_CLASS_KEYWORDS))
        vlist_mix = [("C3DMixerBase", 2), ("SOUND::CMixer", 2)]
        vlist_sorted = sorted(
            vlist_mix,
            key=lambda x: (-graph_triage._CTOR_DOMAIN_PRIORITY.get(graph_triage.classify_rtti_domain(x[0]), 0), len(x[0]), x[1]),
        )
        self.assertEqual(vlist_sorted[0][0], "SOUND::CMixer")

        # BM-R2-1: decode_ngp_pseudocode_hooks handles `if (iVar5 == 0) {`, brace-less `if (x == 0x0)`, and clears stack_rel32
        pe_rbr = _build_synthetic_pe32(
            image_base=0x00400000, text_rva=0x1000,
            text_payload=b"\x90" * 0x10 + b"\xE8\x00\x00\x00\x00" + b"\x90" * 0x100,
        )
        pc_r2 = "\n".join([
            "piVar4 = (int *)FUN_100e9440(&local_70,FUN_1000c0b0);",
            "iVar6 = *piVar4;",
            "piVar4 = (int *)FUN_10110b40(0x00401011);",
            "local_50[0] = (**(code **)(*piVar4 + 4))();",
            "piVar4 = (int *)FUN_10110b40(0x00401020);",
            "local_50[1] = (**(code **)(*piVar4 + 4))();",
            "local_68 = local_50;",
            "local_6c = (int *)*local_68;",
            "local_74 = (iVar6 - (int)local_6c) + -4;",
            "if (iVar5 == 0) {",
            "  local_6c = (int *)0x0;",
            "}",
            "else {",
            "  uVar3 = FUN_100e8d20(local_6c,&local_74,4);",
            "}",
            # Brace-less if (local_264 == (int *)0x0) must NOT swallow subsequent patches
            "piVar4 = (int *)FUN_10110b40(0x00401030);",
            "iVar7 = (**(code **)(*piVar4 + 4))();",
            "local_74 = 0x90909090;",
            "if (local_264 == (int *)0x0)",
            "  iVar7 = 0;",
            "else",
            "  uVar3 = FUN_100e8d20(iVar7,&local_74,4);",
        ])
        dec_r2 = build_map.decode_ngp_pseudocode_hooks(pc_r2, pe_rbr, pe_rbr)
        tgts_c0b0 = [d["target_va"] for d in dec_r2 if d["handler_va"] == 0x1000C0B0]
        self.assertEqual(tgts_c0b0, [0x00401011, 0x00401020])
        nop_rows = [d for d in dec_r2 if d["target_va"] == 0x00401030]
        self.assertEqual(len(nop_rows), 1)
        self.assertIsNone(nop_rows[0]["handler_va"])

        # SQI-R2-1: nested cfg(all(test, not(...))), cfg(any(test, ...)) stays prod, stacked #[cfg(test)] #[allow(...)] mod tests {
        rs_r2 = "\n".join([
            '#[cfg(all(test, not(target_os = "windows")))]',
            'mod nested_tests { #[test] fn t1() {} }',
            '#[cfg(any(test, feature = "bench"))]',
            'pub fn bench_or_test_prod() {}',
            '#[cfg(test)] #[allow(dead_code)] mod stacked_inline { fn t2() {} }',
            '#[cfg(test)]',
            '#[allow(dead_code)] mod stacked_next { fn t3() {} }',
            '#[cfg(test)]',
            '#[allow(',
            '    dead_code',
            ')] mod stacked_multi { fn t4() {} }',
            '#[cfg(all(not(test), unix))]',
            'pub fn not_test_prod() {}',
            'pub fn prod_end() {}',
        ])
        prod_r2 = "\n".join(ln for _, ln in rust_inventory.split_prod_lines(rs_r2, is_rust=True))
        self.assertNotIn("fn t1()", prod_r2)
        self.assertNotIn("fn t2()", prod_r2)
        self.assertNotIn("fn t3()", prod_r2)
        self.assertNotIn("fn t4()", prod_r2)
        self.assertIn("pub fn bench_or_test_prod()", prod_r2)
        self.assertIn("pub fn not_test_prod()", prod_r2)
        self.assertIn("pub fn prod_end()", prod_r2)

        # SQI-R2-2: _has_decl_or_member rejects standalone calls/assignments, accepts decls/variants; build_inventory handles malformed rows
        self.assertFalse(rust_inventory._has_decl_or_member("fn f() {\n    deleted_helper(1, 2);\n    x = 1;\n}\n", "deleted_helper"))
        self.assertFalse(rust_inventory._has_decl_or_member("fn f() {\n    x = 1;\n}\n", "x"))
        self.assertTrue(rust_inventory._has_decl_or_member("pub enum E {\n    SpectatorFlipStart {\n        x: f32,\n    },\n}\n", "SpectatorFlipStart"))
        with tempfile.TemporaryDirectory() as tmp_inv:
            troot = Path(tmp_inv)
            (troot / "crates" / "demo" / "src").mkdir(parents=True)
            (troot / "crates" / "demo" / "src" / "lib.rs").write_text("pub fn ok() {}\n", encoding="utf-8")
            cls_p = troot / "cls.jsonl"
            cls_p.write_text('{"path": "crates/demo/src/lib.rs"}\n', encoding="utf-8")
            sym_p = troot / "sym.jsonl"
            sym_p.write_text("", encoding="utf-8")
            ic = sqlite3.connect(":memory:")
            ic.executescript((ROOT / "analysis" / "recovery" / "schema.sql").read_text(encoding="utf-8"))
            mods, _, _, errs = rust_inventory.build_inventory(troot, troot / "crates", cls_p, sym_p, ic)
            ic.close()
            self.assertEqual(len(mods), 1)
            self.assertGreaterEqual(len(errs), 3)

        # SQI-R2-3: v_uncovered_rtti_classes deduplicates MI ctor_count and prefers vtable_offset=0 bases_json
        sc = sqlite3.connect(":memory:")
        sc.executescript((ROOT / "analysis" / "recovery" / "schema.sql").read_text(encoding="utf-8"))
        sc.execute(
            "INSERT INTO artifacts (id, kind, rel_path, size_bytes, sha256, arch, bits, role) "
            "VALUES ('rbr_sse_non4gb', 'executable', 'x', 100, ?, 'x86', 32, 'target')",
            ("0" * 64,),
        )
        sc.execute("INSERT INTO analysis_revisions (id, artifact_id, tool, tool_version) VALUES ('rev1', 'rbr_sse_non4gb', 'ghidra', '12.2')")
        sc.execute("INSERT INTO subsystems (id, title, slice_order, description) VALUES ('gameplay_core', 'Gameplay Core', 1, 'desc')")
        sc.execute("INSERT INTO functions (artifact_id, revision_id, address_space, entry_va, name, classification, coverage_level) VALUES ('rbr_sse_non4gb', 'rev1', 'ram', 4198400, 'CMI::ctor', 'local', 'L0')")
        sc.execute(
            "INSERT INTO function_triage (artifact_id, entry_va, ghidra_name, body_bytes, rtti_class, rtti_role, rtti_domain, display_name, inferred_subsystem, triage_bucket, triage_reason) "
            "VALUES ('rbr_sse_non4gb', 4198400, 'FUN', 200, 'CMI', 'ctor_dtor', 'gameplay_world', 'CMI::ctor', 'gameplay_core', 'in_scope_game', 'app_rtti')"
        )
        sc.execute("INSERT INTO rtti_classes (artifact_id, vtable_va, col_va, raw_mangled, demangled_name, vtable_offset, slot_count, ctor_count, covered_fns, total_own_bytes, bases_json, domain) VALUES ('rbr_sse_non4gb', 7000000, 7000004, '.?AVCMI@@', 'CMI', 0, 5, 1, 0, 200, '[\"BaseA\",\"BaseB\"]', 'gameplay_world')")
        sc.execute("INSERT INTO rtti_classes (artifact_id, vtable_va, col_va, raw_mangled, demangled_name, vtable_offset, slot_count, ctor_count, covered_fns, total_own_bytes, bases_json, domain) VALUES ('rbr_sse_non4gb', 7000100, 7000104, '.?AVCMI@@', 'CMI', 4, 2, 1, 0, 200, '[\"ZBaseOnly\"]', 'gameplay_world')")
        sc.execute("INSERT INTO class_ctors (artifact_id, vtable_va, func_va, class_name) VALUES ('rbr_sse_non4gb', 7000000, 4198400, 'CMI')")
        sc.execute("INSERT INTO class_ctors (artifact_id, vtable_va, func_va, class_name) VALUES ('rbr_sse_non4gb', 7000100, 4198400, 'CMI')")
        mi_row = sc.execute("SELECT slot_count, ctor_count, bases_json FROM v_uncovered_rtti_classes WHERE demangled_name='CMI'").fetchone()
        sc.close()
        self.assertEqual(mi_row, (7, 1, '["BaseA","BaseB"]'))

        # CQS-R2-1: build_codeql_map.build_sqlite refines is_test from source (excluding #[cfg(test)] fns & module comments, keeping #[cfg(unix)] mod unix_test_config prod)
        with tempfile.TemporaryDirectory() as tmp_cql:
            t = Path(tmp_cql)
            src = t / "src"
            rs_path = src / "crates" / "rbr-physics" / "src" / "demo.rs"
            rs_path.parent.mkdir(parents=True)
            rs_path.write_text(
                "\n".join([
                    "#[cfg(unix)]",
                    "mod unix_test_config {",
                    "    // rbr_sse_non4gb!0x00401000",
                    "    pub fn prod_unix() { let _ = \"ProdKey_NGP\"; }",
                    "}",
                    "#[cfg(test)]",
                    "fn standalone_cfg_test() { let _ = \"TestOnly_NGP\"; }",
                    "#[cfg(test)]",
                    "mod helpers {",
                    "    // rbr_sse_non4gb!0x00402000",
                    "    fn helper_fn() {}",
                    "}",
                ]) + "\n",
                encoding="utf-8",
            )
            csv_dir = t / "csv"
            csv_dir.mkdir()
            (csv_dir / "functions.csv").write_text(
                "file,start_line,end_line,name,impl_target,visibility,is_test\n"
                "crates/rbr-physics/src/demo.rs,4,4,prod_unix,,pub,0\n"
                "crates/rbr-physics/src/demo.rs,7,7,standalone_cfg_test,,private,0\n"
                "crates/rbr-physics/src/demo.rs,11,11,helper_fn,,private,0\n",
                encoding="utf-8",
            )
            (csv_dir / "types.csv").write_text("file,start_line,end_line,kind,name,member_count\n", encoding="utf-8")
            (csv_dir / "calls.csv").write_text("caller_file,caller_line,caller_name,callee_file,callee_line,callee_name,call_line\n", encoding="utf-8")
            (csv_dir / "string_keys.csv").write_text(
                "file,line,fn_name,fn_line,literal\n"
                'crates/rbr-physics/src/demo.rs,4,prod_unix,4,"""ProdKey_NGP"""\n'
                'crates/rbr-physics/src/demo.rs,7,standalone_cfg_test,7,"""TestOnly_NGP"""\n',
                encoding="utf-8",
            )
            (csv_dir / "numeric_constants.csv").write_text("file,line,fn_name,fn_line,kind,literal\n", encoding="utf-8")
            (csv_dir / "comments.csv").write_text(
                "file,line,text\n"
                "crates/rbr-physics/src/demo.rs,3,// rbr_sse_non4gb!0x00401000\n"
                "crates/rbr-physics/src/demo.rs,10,// rbr_sse_non4gb!0x00402000\n",
                encoding="utf-8",
            )
            out_db = t / "ours.sqlite"
            build_codeql_map.build_sqlite(
                {k: csv_dir / f"{k}.csv" for k in ("functions", "types", "calls", "string_keys", "numeric_constants", "comments")},
                out_db,
                src_root=src,
            )
            oc = sqlite3.connect(out_db)
            fn_flags = dict(oc.execute("SELECT name, is_test FROM functions").fetchall())
            sk_flags = dict(oc.execute("SELECT value, is_test FROM string_keys").fetchall())
            va_flags = dict(oc.execute("SELECT va_hex, is_test FROM va_anchors").fetchall())
            oc.close()
            self.assertEqual(fn_flags, {"prod_unix": 0, "standalone_cfg_test": 1, "helper_fn": 1})
            self.assertEqual(sk_flags, {"ProdKey_NGP": 0, "TestOnly_NGP": 1})
            self.assertEqual(va_flags, {"0x00401000": 0, "0x00402000": 1})

        # CQS-R2-2: unpack_rsf._swap_dir handles live/dangling symlinks and zip extraction overwrites 0444 files
        spec = importlib.util.spec_from_file_location("unpack_rsf", ROOT / "scripts" / "unpack_rsf.py")
        assert spec and spec.loader
        unpack_rsf = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(unpack_rsf)
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            real_old = t / "real_old"
            real_old.mkdir()
            sym_tgt = t / "target_link"
            sym_tgt.symlink_to(real_old)
            stage = t / "stage"
            stage.mkdir()
            (stage / "ok.txt").write_text("ok", encoding="utf-8")
            unpack_rsf._swap_dir(stage, sym_tgt)
            self.assertFalse(sym_tgt.is_symlink())
            self.assertTrue((sym_tgt / "ok.txt").is_file())
            self.assertTrue(real_old.is_dir())

            # Dangling symlink target
            dangling_tgt = t / "dangling_link"
            dangling_tgt.symlink_to(t / "does_not_exist")
            stage2 = t / "stage2"
            stage2.mkdir()
            (stage2 / "ok2.txt").write_text("ok2", encoding="utf-8")
            unpack_rsf._swap_dir(stage2, dangling_tgt)
            self.assertFalse(dangling_tgt.is_symlink())
            self.assertTrue((dangling_tgt / "ok2.txt").is_file())

            # Zip overlay overwriting 0444 file
            dest = t / "zdest"
            (dest / "Maps").mkdir(parents=True)
            ro_file = dest / "Maps" / "TrackSettings.ini"
            ro_file.write_text("old", encoding="utf-8")
            os.chmod(ro_file, 0o444)
            zpath = t / "ov.zip"
            with zipfile.ZipFile(zpath, "w") as zf:
                zf.writestr("Maps/TrackSettings.ini", "new")
            unpack_rsf.extract_archive(zpath, dest)
            self.assertEqual(ro_file.read_text(encoding="utf-8"), "new")

    def test_convergence_r3_codeql_doc_comments_and_cfg_test(self) -> None:
        """Discriminating regression test for CQS-R3-1 (/// //! /** /*! doc comments) and CQS-R3-2 (doc-commented #[cfg(test)] fn)."""
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            src = t / "src"
            rs_path = src / "crates" / "rbr-physics" / "src" / "doc_demo.rs"
            rs_path.parent.mkdir(parents=True)
            rs_path.write_text(
                "\n".join([
                    "//! Module-level provenance: RBR!0x00401000",
                    "",
                    "pub struct Demo;",
                    "",
                    "/// Provenance: NGP!0x10023450",
                    "pub fn prod_doc_fn() {",
                    '    let _s = "/// RBR!0x00409999 not a comment";',
                    "    /** Block doc: RBR!0x00401080 */",
                    "}",
                    "",
                    "/// Test-only helper citing RBR!0x004f22b0",
                    "#[cfg(test)]",
                    "fn doc_before_cfg_test() {",
                    "    let _ = \"TestOnlyKey_NGP\";",
                    "}",
                    "",
                    "/// Plain comment inside cfg(test) module",
                    "#[cfg(test)]",
                    "mod inner_tests {",
                    "    //! Inner doc inside test mod: RBR!0x0040cafe",
                    "    /// Outer doc inside test mod: RBR!0x0040babe",
                    "    fn helper() {}",
                    "}",
                ]) + "\n",
                encoding="utf-8",
            )
            csv_dir = t / "csv"
            csv_dir.mkdir()
            # Simulate CodeQL Rust export: Function start_line includes leading `///` (line 5 for prod_doc_fn, line 11 for doc_before_cfg_test),
            # while CodeQL `from Comment c` emits ZERO `///`/`//!`/`/**` doc comments into comments.csv.
            (csv_dir / "functions.csv").write_text(
                "file,start_line,end_line,name,impl_target,visibility,is_test\n"
                "crates/rbr-physics/src/doc_demo.rs,5,9,prod_doc_fn,,pub,0\n"
                "crates/rbr-physics/src/doc_demo.rs,11,15,doc_before_cfg_test,,private,0\n"
                "crates/rbr-physics/src/doc_demo.rs,21,22,helper,,private,0\n",
                encoding="utf-8",
            )
            (csv_dir / "types.csv").write_text("file,start_line,end_line,kind,name,member_count\n", encoding="utf-8")
            (csv_dir / "calls.csv").write_text("caller_file,caller_line,caller_name,callee_file,callee_line,callee_name,call_line\n", encoding="utf-8")
            (csv_dir / "string_keys.csv").write_text(
                "file,line,fn_name,fn_line,literal\n"
                'crates/rbr-physics/src/doc_demo.rs,14,doc_before_cfg_test,11,"""TestOnlyKey_NGP"""\n',
                encoding="utf-8",
            )
            (csv_dir / "numeric_constants.csv").write_text("file,line,fn_name,fn_line,kind,literal\n", encoding="utf-8")
            (csv_dir / "comments.csv").write_text("file,line,text\n", encoding="utf-8")

            out_db = t / "ours.sqlite"
            build_codeql_map.build_sqlite(
                {k: csv_dir / f"{k}.csv" for k in ("functions", "types", "calls", "string_keys", "numeric_constants", "comments")},
                out_db,
                src_root=src,
            )
            oc = sqlite3.connect(out_db)
            fn_flags = dict(oc.execute("SELECT name, is_test FROM functions").fetchall())
            va_rows = {
                (art, va_hex): (fn_name, is_test)
                for art, va_hex, fn_name, is_test in oc.execute(
                    "SELECT artifact_id, va_hex, fn_name, is_test FROM va_anchors"
                ).fetchall()
            }
            sk_flags = dict(oc.execute("SELECT value, is_test FROM string_keys").fetchall())
            oc.close()

            # CQS-R3-2: doc-commented #[cfg(test)] function must be is_test=1
            self.assertEqual(fn_flags, {"prod_doc_fn": 0, "doc_before_cfg_test": 1, "helper": 1})
            self.assertEqual(sk_flags, {"TestOnlyKey_NGP": 1})

            # CQS-R3-1: ///, //!, /** doc comments extracted; string literal ignored; test-only doc comments marked is_test=1
            self.assertEqual(va_rows.get(("rbr_sse_non4gb", "0x00401000")), ("", 0))
            self.assertEqual(va_rows.get(("ngp_dll", "0x10023450")), ("prod_doc_fn", 0))
            self.assertEqual(va_rows.get(("rbr_sse_non4gb", "0x00401080")), ("prod_doc_fn", 0))
            self.assertNotIn(("rbr_sse_non4gb", "0x00409999"), va_rows)
            self.assertEqual(va_rows.get(("rbr_sse_non4gb", "0x004f22b0")), ("doc_before_cfg_test", 1))
            self.assertEqual(va_rows.get(("rbr_sse_non4gb", "0x0040cafe")), ("", 1))
            self.assertEqual(va_rows.get(("rbr_sse_non4gb", "0x0040babe")), ("helper", 1))


class PreWave3HygieneToolingTests(unittest.TestCase):
    """Discriminating unit tests for vtable-seed backfill, v_decided_frontier,
    audit-plumbing (<3 KB FP/global-write/hook gate), and active L3/L4 impl_refs gate."""

    @staticmethod
    def _new_db() -> sqlite3.Connection:
        conn = sqlite3.connect(":memory:")
        conn.row_factory = sqlite3.Row
        conn.executescript(SCHEMA_PATH.read_text(encoding="utf-8"))
        return conn

    def test_backfill_ghidra_functions_inserts_new_ram_and_checks_sha256(self) -> None:
        conn = self._new_db()
        cur = conn.cursor()
        sha = "a" * 64
        cur.execute(
            "INSERT INTO artifacts (id, kind, rel_path, size_bytes, sha256, arch, bits, role) "
            "VALUES ('locomotion_dll', 'dll', 'LocoMotion.dll', 1000, ?, 'x86', 32, 'engine_dll')",
            (sha,),
        )
        cur.execute(
            "INSERT INTO analysis_revisions (id, artifact_id, tool, tool_version) "
            "VALUES ('rev_orig', 'locomotion_dll', 'rea', '1.0')"
        )
        cur.execute(
            "INSERT INTO functions (artifact_id, revision_id, address_space, entry_va, end_va, size_bytes, name, classification, decompile_status, coverage_level) "
            "VALUES ('locomotion_dll', 'rev_orig', 'ram', ?, ?, 120, 'my_existing', 'local', 'ok', 'L4')",
            (0x10001000, 0x10001078),
        )

        def ensure_rev(art: str, tool: str, ver: str, _sha: str | None) -> str:
            rid = f"rev_{art}_{tool}_{ver}"
            cur.execute(
                "INSERT OR IGNORE INTO analysis_revisions (id, artifact_id, tool, tool_version) VALUES (?, ?, ?, ?)",
                (rid, art, tool, ver),
            )
            return rid

        with tempfile.TemporaryDirectory() as tmp:
            exp_dir = Path(tmp)
            payload = {
                "program": {"sha256": sha, "ghidra_version": "12.2"},
                "functions": [
                    {"va": 0x10001000, "name": "FUN_10001000", "body_bytes": 120, "is_external": False, "is_thunk": False},
                    {
                        "va": 0x10022E30,
                        "name": "FUN_10022e30",
                        "body_bytes": 680,
                        "ranges": [[0x10022E30, 0x100230D8]],
                        "is_external": False,
                        "is_thunk": False,
                    },
                    {
                        "va": 0x100230E0,
                        "name": "thunk_FUN_10022e30",
                        "body_bytes": 5,
                        "is_external": False,
                        "is_thunk": True,
                        "thunk_target_va": 0x10022E30,
                    },
                    {"va": 0x99990000, "name": "EXT_foo", "body_bytes": 4, "is_external": True, "is_thunk": False},
                ],
            }
            (exp_dir / "locomotion_dll.json").write_text(json.dumps(payload), encoding="utf-8")
            inserted = graph_triage.backfill_ghidra_functions(cur, Path(tmp), exp_dir, ensure_rev)
            self.assertEqual(inserted, 2)

            rows = {
                r["entry_va"]: dict(r)
                for r in cur.execute(
                    "SELECT entry_va, end_va, size_bytes, name, classification, thunk_target_va, decompile_status, coverage_level "
                    "FROM functions WHERE artifact_id = 'locomotion_dll' AND address_space = 'ram'"
                )
            }
            self.assertEqual(set(rows.keys()), {0x10001000, 0x10022E30, 0x100230E0})
            self.assertEqual(rows[0x10001000]["name"], "my_existing")
            self.assertEqual(rows[0x10001000]["coverage_level"], "L4")
            self.assertEqual(rows[0x10022E30]["decompile_status"], "not_attempted")
            self.assertEqual(rows[0x10022E30]["end_va"], 0x100230D8)
            self.assertEqual(rows[0x10022E30]["size_bytes"], 680)
            self.assertEqual(rows[0x100230E0]["classification"], "thunk")
            self.assertEqual(rows[0x100230E0]["thunk_target_va"], 0x10022E30)

            # SHA-256 mismatch must fail loudly rather than silently backfilling wrong binary
            payload["program"]["sha256"] = "b" * 64
            (exp_dir / "locomotion_dll.json").write_text(json.dumps(payload), encoding="utf-8")
            with self.assertRaises(RuntimeError):
                graph_triage.backfill_ghidra_functions(cur, Path(tmp), exp_dir, ensure_rev)
        conn.close()

    def test_v_decided_frontier_and_cli_filters(self) -> None:
        conn = self._new_db()
        cur = conn.cursor()
        cur.execute(
            "INSERT INTO artifacts (id, kind, rel_path, size_bytes, sha256, arch, bits, role) "
            "VALUES ('rbr_sse_non4gb', 'executable', 'RBR.exe', 1000, ?, 'x86', 32, 'target')",
            ("0" * 64,),
        )
        cur.execute("INSERT INTO analysis_revisions (id, artifact_id, tool, tool_version) VALUES ('rev1', 'rbr_sse_non4gb', 'ghidra', '12.2')")
        cur.execute("INSERT INTO subsystems (id, title, slice_order, description) VALUES ('gameplay_core', 'Gameplay Core', 1, 'desc')")

        fn_specs = [
            (0x00401000, "ported_anchor", "L4", 400, "", "gameplay_core"),
            (0x00401100, "missing_anchor", "L2", 350, "", "gameplay_core"),
            (0x00401200, "plumb_anchor", "L1", 200, "", "gameplay_core"),
            (0x00402000, "undec_conseq_rtti", "L0", 300, "CWind", "gameplay_core"),
            (0x00402100, "undec_plumb_nohandle", "L0", 250, "", "gameplay_core"),
            (0x00402200, "undec_tiny", "L0", 60, "", "gameplay_core"),
            (0x00402300, "undec_isolated", "L0", 400, "", "gameplay_core"),
        ]
        for va, name, cov, sz, rtti_cls, sub in fn_specs:
            cur.execute(
                "INSERT INTO functions (artifact_id, revision_id, address_space, entry_va, end_va, size_bytes, name, classification, subsystem_id, decompile_status, coverage_level) "
                "VALUES ('rbr_sse_non4gb', 'rev1', 'ram', ?, ?, ?, ?, 'local', ?, 'ok', ?)",
                (va, va + sz, sz, name, sub, cov),
            )
            cur.execute(
                "INSERT INTO function_triage (artifact_id, entry_va, ghidra_name, body_bytes, rtti_class, rtti_role, rtti_domain, display_name, inferred_subsystem, triage_bucket, triage_reason) "
                "VALUES ('rbr_sse_non4gb', ?, ?, ?, ?, ?, ?, ?, ?, 'in_scope_game', 'test')",
                (va, name, sz, rtti_cls, "vfn_00" if rtti_cls else "", "gameplay_world" if rtti_cls else "", name, sub),
            )
        cur.execute(
            "INSERT INTO triage_dispositions (artifact_id, entry_va, verdict, cluster_ref, subsystem_id, rationale, evidence_ref) "
            "VALUES ('rbr_sse_non4gb', ?, 'missing_consequential', '', 'gameplay_core', 'gap', 'ghidra')",
            (0x00401100,),
        )
        cur.execute(
            "INSERT INTO triage_dispositions (artifact_id, entry_va, verdict, cluster_ref, subsystem_id, rationale, evidence_ref) "
            "VALUES ('rbr_sse_non4gb', ?, 'plumbing_irrelevant', '', 'gameplay_core', 'plumb', 'ghidra')",
            (0x00401200,),
        )
        edges = [
            # Mutual bidirectional edge between 0x00402000 and 0x00401000 (must count as 1 decided neighbor, not 2)
            (0x00401000, 0x00402000),
            (0x00402000, 0x00401000),
            # Self-edge on 0x00402000 (must be ignored)
            (0x00402000, 0x00402000),
            # Second consequential neighbor: 0x00402000 -> 0x00401100
            (0x00402000, 0x00401100),
            # Plumbing-only neighbor: 0x00401200 -> 0x00402100
            (0x00401200, 0x00402100),
            # Tiny undecided neighbor: 0x00401000 -> 0x00402200
            (0x00401000, 0x00402200),
        ]
        for caller, callee in edges:
            cur.execute(
                "INSERT INTO call_edges (artifact_id, caller_va, callee_space, callee_va, edge_kind) "
                "VALUES ('rbr_sse_non4gb', ?, 'ram', ?, 'direct')",
                (caller, callee),
            )

        view_rows = {r["entry_va"]: dict(r) for r in cur.execute("SELECT * FROM v_decided_frontier")}
        self.assertEqual(set(view_rows.keys()), {0x00402000, 0x00402100, 0x00402200})
        self.assertNotIn(0x00402300, view_rows)

        r_conseq = view_rows[0x00402000]
        self.assertEqual(r_conseq["decided_neighbor_count"], 2)
        self.assertEqual(r_conseq["conseq_neighbor_count"], 2)
        self.assertEqual(r_conseq["plumbing_neighbor_count"], 0)
        self.assertEqual(r_conseq["has_rtti_or_strings"], 1)

        r_plumb = view_rows[0x00402100]
        self.assertEqual(r_plumb["decided_neighbor_count"], 1)
        self.assertEqual(r_plumb["conseq_neighbor_count"], 0)
        self.assertEqual(r_plumb["plumbing_neighbor_count"], 1)
        self.assertEqual(r_plumb["has_rtti_or_strings"], 0)

        def run_cli(*cli_args: str) -> str:
            parser = map_query.build_parser()
            ns = parser.parse_args(["frontier", "--kind", "decided-1hop", *cli_args])
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = map_query.cmd_frontier(conn, ns)
            self.assertEqual(rc, 0)
            return buf.getvalue()

        out_default = run_cli()
        self.assertIn("0x00402000", out_default)
        self.assertIn("0x00402100", out_default)
        self.assertNotIn("0x00402200", out_default)

        out_conseq = run_cli("--conseq-only")
        self.assertIn("0x00402000", out_conseq)
        self.assertNotIn("0x00402100", out_conseq)

        out_no_handles = run_cli("--no-handles-only")
        self.assertIn("0x00402100", out_no_handles)
        self.assertNotIn("0x00402000", out_no_handles)

        out_all_sizes = run_cli("--min-bytes", "0")
        self.assertIn("0x00402200", out_all_sizes)
        conn.close()

    def test_audit_plumbing_candidates_detects_fp_gwrite_hooks_and_catchalls(self) -> None:
        conn = self._new_db()
        cur = conn.cursor()
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            fake_bin = t / "fake.exe"
            fake_bin.write_bytes(b"MZ" + b"\x00" * 64)
            fake_objdump = t / "stub_objdump.py"
            fake_objdump.write_text(
                "\n".join([
                    "#!/usr/bin/env python3",
                    "lines = [",
                    '    "  4aa474:\tf3 0f 59 c1          \tmulss  xmm0,xmm1",',
                    '    "  4aa478:\tf3 0f 58 c2          \taddss  xmm0,xmm2",',
                    '    "  4aa47c:\tf3 0f 11 05 10 00 80 00\tmovss  dword ptr [0x800010],xmm0",',
                    '    "  4bb004:\t31 c0                \txor    eax,eax",',
                    '    "  4cc004:\t31 c0                \txor    eax,eax",',
                    '    "  4dd004:\tc7 05 20 00 80 00 01 00 00 00\tmov    dword ptr [0x800020],0x1",',
                    '    "  4ee004:\tc7 05 20 00 75 00 01 00 00 00\tmov    dword ptr [0x750020],0x1",',
                    "]",
                    'print("\\n".join(lines))',
                ]) + "\n",
                encoding="utf-8",
            )
            os.chmod(fake_objdump, 0o755)

            cur.execute(
                "INSERT INTO artifacts (id, kind, rel_path, size_bytes, sha256, arch, bits, role) "
                "VALUES ('rbr_sse_non4gb', 'executable', 'fake.exe', 66, ?, 'x86', 32, 'target')",
                ("0" * 64,),
            )
            cur.execute(
                "INSERT INTO artifacts (id, kind, rel_path, size_bytes, sha256, arch, bits, role) "
                "VALUES ('ngp_dll', 'dll', 'NGP.dll', 66, ?, 'x86', 32, 'plugin')",
                ("1" * 64,),
            )
            cur.execute("INSERT INTO analysis_revisions (id, artifact_id, tool, tool_version) VALUES ('rev1', 'rbr_sse_non4gb', 'ghidra', '12.2')")
            cur.execute("INSERT INTO subsystems (id, title, slice_order, description) VALUES ('gameplay_core', 'Gameplay Core', 1, 'desc')")
            cur.execute("INSERT INTO subsystems (id, title, slice_order, description) VALUES ('rendering', 'Rendering', 2, 'desc')")
            # Writable .data (0x800000..0x810000) vs read-only .rdata (0x750000..0x760000)
            cur.execute(
                "INSERT INTO segments (artifact_id, revision_id, name, start_va, end_va, readable, writable, executable, initialized) "
                "VALUES ('rbr_sse_non4gb', 'rev1', '.data', ?, ?, 1, 1, 0, 1)",
                (0x00800000, 0x00810000),
            )
            cur.execute(
                "INSERT INTO segments (artifact_id, revision_id, name, start_va, end_va, readable, writable, executable, initialized) "
                "VALUES ('rbr_sse_non4gb', 'rev1', '.rdata', ?, ?, 1, 0, 0, 1)",
                (0x00750000, 0x00760000),
            )

            # Consequential neighbor anchor
            cur.execute(
                "INSERT INTO functions (artifact_id, revision_id, address_space, entry_va, end_va, size_bytes, name, classification, subsystem_id, decompile_status, coverage_level) "
                "VALUES ('rbr_sse_non4gb', 'rev1', 'ram', ?, ?, 300, 'conseq_anchor', 'local', 'gameplay_core', 'ok', 'L4')",
                (0x00401000, 0x0040112C),
            )
            cur.execute(
                "INSERT INTO function_triage (artifact_id, entry_va, ghidra_name, body_bytes, display_name, inferred_subsystem, triage_bucket, triage_reason) "
                "VALUES ('rbr_sse_non4gb', ?, 'conseq_anchor', 300, 'conseq_anchor', 'gameplay_core', 'in_scope_game', 'test')",
                (0x00401000,),
            )

            # 10-function mixed-subsystem catch-all cluster containing 0x004aa470 (<3 KB FP + .data write)
            plumb_fns = [
                (0x004AA470, 228, "gameplay_core", "mixed_catchall"),
                (0x004BB000, 180, "rendering", "clean_cluster"),
                (0x004CC000, 150, "gameplay_core", "hooked_cluster"),
                (0x004DD000, 140, "gameplay_core", "gwrite_nbr_cluster"),
                (0x004EE000, 140, "gameplay_core", "rdata_only_cluster"),
            ]
            # Add 9 sibling fillers in `mixed_catchall` spanning a second subsystem (`rendering`)
            for i in range(9):
                plumb_fns.append((0x004F0000 + i * 0x40, 40, "rendering", "mixed_catchall"))

            for va, sz, sub, cref in plumb_fns:
                cur.execute(
                    "INSERT INTO functions (artifact_id, revision_id, address_space, entry_va, end_va, size_bytes, name, classification, subsystem_id, decompile_status, coverage_level) "
                    "VALUES ('rbr_sse_non4gb', 'rev1', 'ram', ?, ?, ?, ?, 'local', ?, 'ok', 'L1')",
                    (va, va + sz, sz, f"FUN_{va:08x}", sub),
                )
                cur.execute(
                    "INSERT INTO function_triage (artifact_id, entry_va, ghidra_name, body_bytes, display_name, inferred_subsystem, triage_bucket, triage_reason) "
                    "VALUES ('rbr_sse_non4gb', ?, ?, ?, ?, ?, 'in_scope_game', 'test')",
                    (va, f"FUN_{va:08x}", sz, f"FUN_{va:08x}", sub),
                )
                cur.execute(
                    "INSERT INTO triage_dispositions (artifact_id, entry_va, verdict, cluster_ref, subsystem_id, rationale, evidence_ref) "
                    "VALUES ('rbr_sse_non4gb', ?, 'plumbing_irrelevant', ?, ?, 'plumb', 'ghidra')",
                    (va, cref, sub),
                )

            # Hook on 0x004cc000 and consequential edge into 0x004dd000
            cur.execute(
                "INSERT INTO binary_hooks (id, source_artifact_id, target_artifact_id, target_va, target_func_va, hook_kind, status, summary) "
                "VALUES ('hk_1', 'ngp_dll', 'rbr_sse_non4gb', ?, ?, 'inline_jmp', 'verified', 'test hook')",
                (0x004CC000, 0x004CC000),
            )
            cur.execute(
                "INSERT INTO call_edges (artifact_id, caller_va, callee_space, callee_va, edge_kind) "
                "VALUES ('rbr_sse_non4gb', ?, 'ram', ?, 'direct')",
                (0x00401000, 0x004DD000),
            )

            with mock.patch.object(map_query, "ROOT", t):
                scanned, flagged = map_query.audit_plumbing_candidates(
                    conn, min_bytes=64, max_bytes=3072, min_fp=2, objdump_bin=str(fake_objdump)
                )
            self.assertEqual(scanned, 5)
            flagged_by_va = {item["entry_va"]: item for item in flagged}
            self.assertEqual(set(flagged_by_va.keys()), {0x004AA470, 0x004CC000, 0x004DD000})
            # Hooked function must rank #1
            self.assertEqual(flagged[0]["entry_va"], 0x004CC000)
            self.assertEqual(flagged_by_va[0x004AA470]["fp_ops"], 2)
            self.assertEqual(flagged_by_va[0x004AA470]["global_writes"], 1)
            self.assertTrue(flagged_by_va[0x004AA470]["mixed_catchall"])
            self.assertEqual(flagged_by_va[0x004DD000]["global_writes"], 1)
            self.assertEqual(flagged_by_va[0x004DD000]["conseq_neighbors"], 1)
            self.assertNotIn(0x004BB000, flagged_by_va)
            self.assertNotIn(0x004EE000, flagged_by_va)
        conn.close()

    def test_find_unanchored_active_l34_and_stale_refs_gate(self) -> None:
        conn = self._new_db()
        cur = conn.cursor()
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            rs_file = t / "crates" / "rbr-physics" / "src" / "demo.rs"
            rs_file.parent.mkdir(parents=True)
            rs_file.write_text("pub fn real_fn() {}\n", encoding="utf-8")

            for art_id in ("rbr_sse_non4gb", "ngp_dll"):
                cur.execute(
                    "INSERT INTO artifacts (id, kind, rel_path, size_bytes, sha256, arch, bits, role) "
                    "VALUES (?, 'executable', 'x', 100, ?, 'x86', 32, 'target')",
                    (art_id, "0" * 64),
                )
                cur.execute(
                    "INSERT INTO analysis_revisions (id, artifact_id, tool, tool_version) VALUES (?, ?, 'ghidra', '12.2')",
                    (f"rev_{art_id}", art_id),
                )
            cur.execute("INSERT INTO subsystems (id, title, slice_order, description) VALUES ('physics_ngp', 'Physics', 1, 'desc')")

            for art_id, va, name, bucket in [
                ("rbr_sse_non4gb", 0x00401000, "anchored_fn", "in_scope_game"),
                ("rbr_sse_non4gb", 0x00401100, "unanchored_fn", "in_scope_game"),
                ("ngp_dll", 0x100F49D0, "ngp_installer_fn", "plugin_infra_or_patcher"),
            ]:
                cur.execute(
                    "INSERT INTO functions (artifact_id, revision_id, address_space, entry_va, end_va, size_bytes, name, classification, subsystem_id, decompile_status, coverage_level) "
                    "VALUES (?, ?, 'ram', ?, ?, 200, ?, 'local', 'physics_ngp', 'ok', 'L4')",
                    (art_id, f"rev_{art_id}", va, va + 200, name),
                )
                cur.execute(
                    "INSERT INTO function_triage (artifact_id, entry_va, ghidra_name, body_bytes, display_name, inferred_subsystem, triage_bucket, triage_reason) "
                    "VALUES (?, ?, ?, 200, ?, 'physics_ngp', ?, 'test')",
                    (art_id, va, name, name, bucket),
                )

            symbols = [
                {"artifact_id": "rbr_sse_non4gb", "va": "0x00401000", "name": "anchored_fn", "impl_refs": ["crates/rbr-physics/src/demo.rs::real_fn"]},
                {"artifact_id": "rbr_sse_non4gb", "va": "0x00401100", "name": "unanchored_fn", "impl_refs": []},
                {"artifact_id": "ngp_dll", "va": "0x100f49d0", "name": "ngp_installer_fn", "impl_refs": []},
            ]
            missing = rust_inventory.find_unanchored_active_l34(conn, symbols)
            self.assertEqual(missing, [("rbr_sse_non4gb:0x00401100", "L4", "unanchored_fn")])

            buf = io.StringIO()
            with redirect_stdout(buf):
                rc_fail = rust_inventory.cmd_stale_refs(t, symbols, conn)
            self.assertEqual(rc_fail, 1)
            self.assertIn("active_L4_empty_impl_refs", buf.getvalue())

            symbols[1]["impl_refs"] = ["crates/rbr-physics/src/demo.rs::real_fn"]
            buf2 = io.StringIO()
            with redirect_stdout(buf2):
                rc_ok = rust_inventory.cmd_stale_refs(t, symbols, conn)
            self.assertEqual(rc_ok, 0)
            self.assertIn("0 stale, 0 active L3/L4 missing impl_refs", buf2.getvalue())
        conn.close()


class RelocSeedGeneratorTests(unittest.TestCase):
    def _build_synthetic_pe32(self) -> tuple[bytes, dict[str, int]]:
        """Build a minimal valid PE32 image with .text, .rdata, and .reloc exercising every filter."""
        import struct

        img_base = 0x00400000
        text_rva, text_off, text_sz = 0x1000, 0x200, 0x400
        rdata_rva, rdata_off, rdata_sz = 0x2000, 0x600, 0x200
        reloc_rva, reloc_off, reloc_sz = 0x3000, 0x800, 0x200
        buf = bytearray(0xA00)

        # DOS + PE headers
        buf[0:2] = b"MZ"
        struct.pack_into("<I", buf, 0x3C, 0x80)
        buf[0x80:0x84] = b"PE\0\0"
        struct.pack_into("<HHIIIHH", buf, 0x84, 0x014C, 3, 0, 0, 0, 0xE0, 0x0102)
        opt = 0x98
        struct.pack_into("<H", buf, opt, 0x010B)
        struct.pack_into("<I", buf, opt + 28, img_base)
        struct.pack_into("<II", buf, opt + 96 + 5 * 8, reloc_rva, reloc_sz)

        # Sections: .text (exec), .rdata, .reloc
        sec = opt + 0xE0
        for idx, (name, vrva, vsz, rptr, rsz, chars) in enumerate([
            (b".text\0\0\0", text_rva, text_sz, text_off, text_sz, 0x60000020),
            (b".rdata\0\0", rdata_rva, rdata_sz, rdata_off, rdata_sz, 0x40000040),
            (b".reloc\0\0", reloc_rva, reloc_sz, reloc_off, reloc_sz, 0x42000040),
        ]):
            o = sec + idx * 40
            buf[o : o + 8] = name
            struct.pack_into("<IIIIIIHHI", buf, o + 8, vsz, vrva, rsz, rptr, 0, 0, 0, 0, chars)

        # Fill .text with 0xCC padding so 16B entries look realistic
        buf[text_off : text_off + text_sz] = b"\xcc" * text_sz

        # Targets inside .text:
        t_push_cb = img_base + text_rva + 0x10       # GOOD: pushed callback
        t_movmem_cb = img_base + text_rva + 0x20     # GOOD: mov [esi+0x14], cb
        t_rdata_fn = img_base + text_rva + 0x30      # GOOD: .rdata pointer table fn
        t_this_adj = img_base + text_rva + 0x43      # GOOD: unaligned .rdata this-adjuster thunk
        t_eh_stub = img_base + text_rva + 0x50       # REJECT: __ehhandler (b8 xx xx xx xx e9)
        t_fs0_eh = img_base + text_rva + 0x60        # REJECT: pushed before mov eax, fs:[0]
        t_catch_cont = img_base + text_rva + 0x76    # REJECT: mov eax, <cont>; ret
        t_byte_tbl = img_base + text_rva + 0x80      # REJECT: movzx eax, byte ptr [eax + tbl]
        t_jtab_data = img_base + text_rva + 0xA0     # REJECT: jump table data itself (is a reloc src)
        t_jtab_case = img_base + text_rva + 0xC0     # REJECT: referenced ONLY from jump table slots
        t_seh_except = img_base + text_rva + 0xD3    # REJECT: SEH __except filter (33 c0 40 c3 8b 65 e8)

        # Target payloads
        buf[text_off + 0x10 : text_off + 0x18] = b"\x55\x8b\xec\x83\xec\x08\x5d\xc3"
        buf[text_off + 0x20 : text_off + 0x28] = b"\x8b\x44\x24\x04\x85\xc0\x74\x01"
        buf[text_off + 0x30 : text_off + 0x38] = b"\x56\x8b\xf1\x33\xc0\x5e\xc3\x90"
        buf[text_off + 0x42] = 0x05  # non-pad byte right before unaligned thunk
        buf[text_off + 0x43 : text_off + 0x4B] = b"\x83\xe9\x1c\xe9\x10\x00\x00\x00"
        buf[text_off + 0x50 : text_off + 0x5A] = b"\xb8\x00\x20\x40\x00\xe9\x00\x00\x00\x00"
        buf[text_off + 0x60 : text_off + 0x68] = b"\x55\x8b\xec\x90\x90\x90\x5d\xc3"
        buf[text_off + 0x70 : text_off + 0x76] = b"\xb8" + struct.pack("<I", t_catch_cont) + b"\xc3"
        buf[text_off + 0x76 : text_off + 0x7E] = b"\x8b\x75\x08\x33\xc0\x5d\xc3\x90"
        buf[text_off + 0x80 : text_off + 0x88] = b"\x00\x01\x02\x02\x02\x02\x02\x02"
        buf[text_off + 0xC0 : text_off + 0xC8] = b"\x33\xc0\x5d\xc3\x90\x90\x90\x90"
        buf[text_off + 0xD2] = 0x14
        buf[text_off + 0xD3 : text_off + 0xDB] = b"\x33\xc0\x40\xc3\x8b\x65\xe8\x90"

        # Reference sites inside .text (starting at +0x100)
        reloc_text_rvas: list[int] = []
        # 1. push t_push_cb; call ...
        buf[text_off + 0x100] = 0x68
        struct.pack_into("<I", buf, text_off + 0x101, t_push_cb)
        buf[text_off + 0x105] = 0xE8
        reloc_text_rvas.append(text_rva + 0x101)
        # 2. mov dword ptr [esi+0x14], t_movmem_cb (c7 46 14 <imm32>)
        buf[text_off + 0x110 : text_off + 0x113] = b"\xc7\x46\x14"
        struct.pack_into("<I", buf, text_off + 0x113, t_movmem_cb)
        reloc_text_rvas.append(text_rva + 0x113)
        # 3. push t_eh_stub; call ...
        buf[text_off + 0x120] = 0x68
        struct.pack_into("<I", buf, text_off + 0x121, t_eh_stub)
        reloc_text_rvas.append(text_rva + 0x121)
        # 4. push t_fs0_eh; mov eax, fs:[0]
        buf[text_off + 0x130] = 0x68
        struct.pack_into("<I", buf, text_off + 0x131, t_fs0_eh)
        buf[text_off + 0x135 : text_off + 0x13B] = b"\x64\xa1\x00\x00\x00\x00"
        reloc_text_rvas.append(text_rva + 0x131)
        # 5. mov eax, t_catch_cont; ret (at +0x70, imm at +0x71)
        reloc_text_rvas.append(text_rva + 0x71)
        # 6. movzx eax, byte ptr [eax + t_byte_tbl] (0f b6 80 <imm32>)
        buf[text_off + 0x140 : text_off + 0x143] = b"\x0f\xb6\x80"
        struct.pack_into("<I", buf, text_off + 0x143, t_byte_tbl)
        reloc_text_rvas.append(text_rva + 0x143)
        # 7. jmp [eax*4 + t_jtab_data] (ff 24 85 <imm32>) + 2-slot jump table at +0xA0
        buf[text_off + 0x150 : text_off + 0x153] = b"\xff\x24\x85"
        struct.pack_into("<I", buf, text_off + 0x153, t_jtab_data)
        reloc_text_rvas.append(text_rva + 0x153)
        struct.pack_into("<II", buf, text_off + 0xA0, t_jtab_case, t_jtab_case)
        reloc_text_rvas.extend([text_rva + 0xA0, text_rva + 0xA4])

        # Reference sites inside .rdata
        reloc_rdata_rvas: list[int] = []
        struct.pack_into("<III", buf, rdata_off, t_rdata_fn, t_this_adj, t_seh_except)
        reloc_rdata_rvas.extend([rdata_rva + 0, rdata_rva + 4, rdata_rva + 8])

        # Encode .reloc blocks (page text_rva and page rdata_rva)
        pos = reloc_off
        for page_rva, rvas in [(text_rva, reloc_text_rvas), (rdata_rva, reloc_rdata_rvas)]:
            entries = [(3 << 12) | (r - page_rva) for r in rvas]
            if len(entries) & 1:
                entries.append(0)
            blk_sz = 8 + 2 * len(entries)
            struct.pack_into("<II", buf, pos, page_rva, blk_sz)
            for j, e in enumerate(entries):
                struct.pack_into("<H", buf, pos + 8 + j * 2, e)
            pos += blk_sz
        # Patch actual reloc dir size
        struct.pack_into("<II", buf, opt + 96 + 5 * 8, reloc_rva, pos - reloc_off)

        return bytes(buf), {
            "push_cb": t_push_cb,
            "movmem_cb": t_movmem_cb,
            "rdata_fn": t_rdata_fn,
            "this_adj": t_this_adj,
            "eh_stub": t_eh_stub,
            "fs0_eh": t_fs0_eh,
            "catch_cont": t_catch_cont,
            "byte_tbl": t_byte_tbl,
            "jtab_data": t_jtab_data,
            "jtab_case": t_jtab_case,
            "seh_except": t_seh_except,
        }

    def test_reloc_filter_accepts_real_callbacks_and_rejects_switch_and_eh_noise(self) -> None:
        import generate_reloc_seeds

        pe_bytes, addrs = self._build_synthetic_pe32()
        pe = generate_reloc_seeds.parse_pe_bytes(pe_bytes)
        accepted, stats = generate_reloc_seeds.extract_reloc_filtered_seeds(pe)
        expected = {addrs["push_cb"], addrs["movmem_cb"], addrs["rdata_fn"], addrs["this_adj"]}
        self.assertEqual(accepted, expected)
        self.assertGreaterEqual(stats["skipped_jtab_data"], 1)
        self.assertGreaterEqual(stats["skipped_eh_target"], 2)
        self.assertGreaterEqual(stats["skipped_ref_filter"], 4)

    def test_curated_seed_loader_excludes_jtabs_and_internal_keeps_funcs_and_callbacks(self) -> None:
        import generate_reloc_seeds

        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "seeds.txt"
            p.write_text(
                "# comment\n"
                "rbr_sse_non4gb 0x004ec660 func bundle1 # case 0\n"
                "rbr_sse_non4gb 0x004ef898 jtab bundle1 # switch table\n"
                "rbr_sse_non4gb 0x004ef450 internal bundle1 # internal loop head\n"
                "rbr_sse_non4gb 0x006254f0 callback bundle3 # trail cb\n"
                "ngp_dll 0x10008294 jtab bundle2 # jtab\n"
                "ngp_dll 0x100395b0 internal post_b4 # internal loop\n"
                "ngp_dll 0x1009e150 func bundle2 # proxy\n",
                encoding="utf-8",
            )
            loaded = generate_reloc_seeds.load_curated_seed_vas(p)
            self.assertEqual(loaded["rbr_sse_non4gb"], {0x004EC660, 0x006254F0})
            self.assertEqual(loaded["ngp_dll"], {0x1009E150})

    def test_binary_hook_seed_filter_accepts_aligned_entries_and_rejects_jtabs_and_padding(self) -> None:
        import generate_reloc_seeds

        pe_bytes, addrs = self._build_synthetic_pe32()
        pe = generate_reloc_seeds.parse_pe_bytes(pe_bytes)
        pad_va = addrs["push_cb"] - 1  # 0xCC padding byte before aligned entry
        candidates = {
            addrs["push_cb"],       # valid aligned entry
            addrs["jtab_data"],     # jump-table data (in .reloc) -> reject
            addrs["seh_except"],    # SEH handler -> reject
            pad_va,                 # 0xCC padding -> reject
        }
        accepted = generate_reloc_seeds.extract_binary_hook_seeds(pe, candidates)
        self.assertEqual(accepted, {addrs["push_cb"]})
        # Covering push_cb skips it cleanly.
        covered = [(addrs["push_cb"], addrs["push_cb"] + 8)]
        self.assertEqual(generate_reloc_seeds.extract_binary_hook_seeds(pe, candidates, covered_ranges=covered), set())


if __name__ == "__main__":
    unittest.main()
