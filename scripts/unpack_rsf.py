#!/usr/bin/env python3
"""Reproducible unpacker for RallySimFans RBR installer archives into out/rbr_game/.

Treats rsf_installer_files/ as strictly read-only. Preserves vanilla baseline
binaries and EXE variants under out/rbr_binaries/ and writes a SHA-256 manifest
to out/rbr_game_manifest.json.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = ROOT / "rsf_installer_files"
OUT_GAME = ROOT / "out" / "rbr_game"
OUT_BINS = ROOT / "out" / "rbr_binaries"
TMP_DIR = ROOT / "out" / "_tmp"
MANIFEST_PATH = ROOT / "out" / "rbr_game_manifest.json"

CORE_OVERLAYS = [
    "RichardBurnsRally_SSE_4gb.7z",
    "VanillaTextureFixupPack.7z",
    "Tracksettings_v4.1.zip",
    "Original_English.7z",
    "audio_update.7z",
    "AudioFMOD_v4.7z",
    "Cars.7z",
    "RBR_NGP_v4.1.7z",
    "rsf_updates_v4.7z",
    "rsf_plugin_v4.1.7z",
    "rsf_launcher_v4.1.7z",
    "RBR_PacenotePlugin_v4.1.7z",
    "RBRHUD_v4.1.7z",
    "RBRHUD_overlays_v4.7z",
    "RBRHUD_gauges_v4.1.7z",
    "RBRHUD_mud_textures.7z",
    "RBRControls_v4.1.7z",
    "RBR-DirectorsCut-Plugin_v4.7z",
    "GaugerPlugin06_b.7z",
    "RBRCountdown.7z",
    "openRBRTriples_v4.1.7z",
    "openRBRVR_v4.1.7z",
    "NGP2MoTeC_v4.7z",
    "pfMULLIGATAWNY.7z",
    "Clouds_textures_by_nobody.7z",
    "BTBParticles_by_DonPedro.7z",
    "Particle_mod_by_Kahoo.7z",
]

SAMPLE_MAPS = [
    # Classic RBR Maps/ format custom stages
    "Maps127_v4.1.7z",
    "Maps151_v4.1.7z",
    # BTB / RX_CONTENT/TRACKS/ format stages
    "Maps1032_v4.7z",
    "Maps1033_v4.7z",
]

EXE_VARIANTS = {
    "non4gb": "RichardBurnsRally_SSE_Non4GB.7z",
    "4gb": "RichardBurnsRally_SSE_4gb.7z",
    "4gb_sm3": "RichardBurnsRally_SSE_4gb_SM3.7z",
}

VANILLA_PRESERVE = [
    "RichardBurnsRally_SSE.exe",
    "RichardBurnsRally_NoSSE.exe",
    "HedgeHog3D.dll",
    "LocoMotion.dll",
    "physics.rbz",
]


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(1024 * 1024):
            h.update(chunk)
    return h.hexdigest()


def extract_archive(archive: Path, dest: Path) -> None:
    dest.mkdir(parents=True, exist_ok=True)
    result = subprocess.run(
        ["/usr/bin/tar", "-xf", str(archive), "-C", str(dest)],
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"Failed to extract {archive.name} (rc={result.returncode}): {result.stderr.strip()}"
        )


def assemble_split_rbr_install() -> Path:
    parts = sorted(SRC_DIR.glob("rbr_install.7z.[0-9][0-9][0-9]"))
    if not parts:
        raise FileNotFoundError(f"No rbr_install.7z.* parts found in {SRC_DIR}")
    TMP_DIR.mkdir(parents=True, exist_ok=True)
    combined = TMP_DIR / "rbr_install.7z"
    expected_size = sum(p.stat().st_size for p in parts)
    if not combined.exists() or combined.stat().st_size != expected_size:
        with combined.open("wb") as out_f:
            for part in parts:
                with part.open("rb") as in_f:
                    shutil.copyfileobj(in_f, out_f, length=4 * 1024 * 1024)
    return combined


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--with-all-maps",
        action="store_true",
        help="Also unpack all 487 Maps*.7z archives (~51 GB compressed).",
    )
    parser.add_argument(
        "--keep-temp",
        action="store_true",
        help="Keep concatenated out/_tmp/rbr_install.7z after extraction.",
    )
    args = parser.parse_args()

    if not SRC_DIR.is_dir():
        print(f"ERROR: source directory not found: {SRC_DIR}", file=sys.stderr)
        return 1

    extracted_log: list[dict[str, object]] = []

    print("1) Assembling and extracting base rbr_install.7z.* ...")
    combined_base = assemble_split_rbr_install()
    extract_archive(combined_base, OUT_GAME)
    extracted_log.append(
        {"archive": "rbr_install.7z.001..010", "size_bytes": combined_base.stat().st_size}
    )

    print("2) Preserving pristine vanilla baseline binaries ...")
    vanilla_dir = OUT_BINS / "vanilla"
    vanilla_dir.mkdir(parents=True, exist_ok=True)
    for rel in VANILLA_PRESERVE:
        src = OUT_GAME / rel
        if src.is_file():
            shutil.copy2(src, vanilla_dir / src.name)

    print("3) Preserving EXE variants (Non4GB / 4GB / 4GB SM3) ...")
    for label, arc_name in EXE_VARIANTS.items():
        arc = SRC_DIR / arc_name
        if not arc.is_file():
            raise FileNotFoundError(f"Missing EXE variant archive: {arc}")
        extract_archive(arc, OUT_BINS / "exe_variants" / label)

    print(f"4) Overlaying {len(CORE_OVERLAYS)} core RSF/NGP/plugin/car/audio archives ...")
    for arc_name in CORE_OVERLAYS:
        arc = SRC_DIR / arc_name
        if not arc.is_file():
            raise FileNotFoundError(f"Missing core archive: {arc}")
        print(f"   - {arc_name}")
        extract_archive(arc, OUT_GAME)
        extracted_log.append({"archive": arc_name, "size_bytes": arc.stat().st_size})

    map_archives = (
        sorted(p.name for p in SRC_DIR.glob("Maps*.7z"))
        if args.with_all_maps
        else SAMPLE_MAPS
    )
    print(f"5) Extracting {len(map_archives)} custom map archive(s) ...")
    for arc_name in map_archives:
        arc = SRC_DIR / arc_name
        if not arc.is_file():
            raise FileNotFoundError(f"Missing map archive: {arc}")
        print(f"   - {arc_name}")
        extract_archive(arc, OUT_GAME)
        extracted_log.append({"archive": arc_name, "size_bytes": arc.stat().st_size})

    if not args.keep_temp and combined_base.exists():
        combined_base.unlink()
        try:
            TMP_DIR.rmdir()
        except OSError:
            pass

    print("6) Hashing unpacked binaries and writing manifest ...")
    binaries: list[dict[str, object]] = []
    for base_label, base_dir in [("rbr_game", OUT_GAME), ("rbr_binaries", OUT_BINS)]:
        for p in sorted(base_dir.rglob("*")):
            if not p.is_file():
                continue
            if p.suffix.lower() in {".exe", ".dll", ".rbz"}:
                rel = f"{base_label}/{p.relative_to(base_dir).as_posix()}"
                binaries.append(
                    {
                        "path": rel,
                        "size_bytes": p.stat().st_size,
                        "sha256": sha256_file(p),
                    }
                )

    all_map_count = len(list(SRC_DIR.glob("Maps*.7z")))
    manifest = {
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "source_dir": str(SRC_DIR),
        "output_dir": str(OUT_GAME),
        "maps_extracted": len(map_archives),
        "maps_total_available": all_map_count,
        "extracted_archives": extracted_log,
        "binaries_and_rbz": binaries,
    }
    MANIFEST_PATH.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"Done! Manifest written to {MANIFEST_PATH} ({len(binaries)} exe/dll/rbz hashed).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
