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
import os
import re
import shutil
import stat
import subprocess
import sys
import zipfile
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


_EXTRACTOR_CACHE: tuple[str, str] | None = None
_WIN_DRIVE_RE = re.compile(r"^[A-Za-z]:")


def _resolve_extractor() -> tuple[str, str]:
    """Locate a portable archive extractor (`bsdtar`/libarchive or `7z`/`7zz`)."""
    global _EXTRACTOR_CACHE
    if _EXTRACTOR_CACHE is not None:
        return _EXTRACTOR_CACHE
    bsdtar = shutil.which("bsdtar")
    if bsdtar:
        _EXTRACTOR_CACHE = ("bsdtar", bsdtar)
        return _EXTRACTOR_CACHE
    for cand in (shutil.which("tar"), "/usr/bin/tar"):
        if not cand or not Path(cand).is_file():
            continue
        ver = subprocess.run(
            [cand, "--version"],
            capture_output=True,
            text=True,
            errors="replace",
        )
        out_low = (ver.stdout + "\n" + ver.stderr).lower()
        if ver.returncode == 0 and ("bsdtar" in out_low or "libarchive" in out_low):
            _EXTRACTOR_CACHE = ("bsdtar", cand)
            return _EXTRACTOR_CACHE
    for seven in ("7z", "7zz"):
        p = shutil.which(seven)
        if p:
            _EXTRACTOR_CACHE = ("7z", p)
            return _EXTRACTOR_CACHE
    raise RuntimeError(
        "No supported 7z extractor found: install libarchive (`bsdtar`) or `7z`/`7zz`."
    )


def _validate_entry_path(raw_name: str, archive_name: str) -> None:
    """Reject absolute paths, Windows drive/UNC paths, NUL bytes, and `..` traversal components."""
    if not raw_name or "\x00" in raw_name:
        raise RuntimeError(f"unsafe empty/NUL archive entry in {archive_name}")
    if raw_name.startswith(("/", "\\")) or _WIN_DRIVE_RE.match(raw_name):
        raise RuntimeError(f"unsafe absolute/drive archive entry {raw_name!r} in {archive_name}")
    norm = raw_name.replace("\\", "/")
    if norm.startswith("//"):
        raise RuntimeError(f"unsafe UNC archive entry {raw_name!r} in {archive_name}")
    parts = [p for p in norm.split("/") if p]
    if any(p == ".." for p in parts):
        raise RuntimeError(f"unsafe traversal archive entry {raw_name!r} in {archive_name}")


def validate_archive_entries(archive: Path) -> None:
    """Pre-scan archive metadata and reject symlinks, hardlinks, special files, absolute/drive paths, and `..`."""
    if archive.suffix.lower() == ".zip":
        with zipfile.ZipFile(archive, "r") as zf:
            for info in zf.infolist():
                mode = info.external_attr >> 16
                if mode:
                    if stat.S_ISLNK(mode):
                        raise RuntimeError(f"unsafe symlink entry {info.filename!r} in {archive.name}")
                    if any(
                        check(mode)
                        for check in (stat.S_ISFIFO, stat.S_ISCHR, stat.S_ISBLK, stat.S_ISSOCK)
                    ):
                        raise RuntimeError(f"unsafe special-file entry {info.filename!r} in {archive.name}")
                _validate_entry_path(info.filename, archive.name)
        return

    kind, exe = _resolve_extractor()
    if kind == "bsdtar":
        tv = subprocess.run(
            [exe, "-tvf", str(archive)],
            capture_output=True,
            text=True,
            errors="replace",
        )
        if tv.returncode != 0:
            raise RuntimeError(f"Failed to list {archive.name} (rc={tv.returncode}): {tv.stderr.strip()}")
        for ln in tv.stdout.splitlines():
            if not ln.strip():
                continue
            ftype = ln[0]
            if ftype == "l":
                raise RuntimeError(f"unsafe symlink entry in {archive.name}: {ln}")
            if ftype == "h":
                raise RuntimeError(f"unsafe hardlink entry in {archive.name}: {ln}")
            if ftype not in ("-", "d"):
                raise RuntimeError(f"unsafe special entry ({ftype!r}) in {archive.name}: {ln}")
        tf = subprocess.run(
            [exe, "-tf", str(archive)],
            capture_output=True,
            text=True,
            errors="replace",
        )
        if tf.returncode != 0:
            raise RuntimeError(f"Failed to list paths in {archive.name} (rc={tf.returncode}): {tf.stderr.strip()}")
        for raw_name in tf.stdout.splitlines():
            if raw_name:
                _validate_entry_path(raw_name, archive.name)
    else:
        res = subprocess.run(
            [exe, "l", "-slt", str(archive)],
            capture_output=True,
            text=True,
            errors="replace",
        )
        if res.returncode != 0:
            raise RuntimeError(f"Failed to list {archive.name} (rc={res.returncode}): {res.stderr.strip()}")
        in_entries = False
        cur_path: str | None = None
        for ln in res.stdout.splitlines():
            if ln.strip() == "----------":
                in_entries = True
                continue
            if not in_entries:
                continue
            if ln.startswith("Path = "):
                cur_path = ln[len("Path = ") :]
                _validate_entry_path(cur_path, archive.name)
            elif ln.startswith("Symbolic Link = ") and ln[len("Symbolic Link = ") :].strip():
                raise RuntimeError(f"unsafe symlink entry {cur_path!r} in {archive.name}")
            elif ln.startswith("Hard Link = ") and ln[len("Hard Link = ") :].strip():
                raise RuntimeError(f"unsafe hardlink entry {cur_path!r} in {archive.name}")
            elif ln.startswith("Mode = "):
                m = ln[len("Mode = ") :].strip()
                if m and m[0] not in ("-", "d"):
                    raise RuntimeError(f"unsafe non-regular mode {m!r} for {cur_path!r} in {archive.name}")


def _assert_safe_under_dir(path: Path, base_dir: Path, *, require_regular_file: bool = True) -> Path:
    """Verify `path` is not a symlink, resolves inside `base_dir`, and (optionally) is a regular file."""
    if path.is_symlink():
        raise RuntimeError(f"Refusing to follow symlink inside unpack tree: {path}")
    base_res = base_dir.resolve()
    res = path.resolve()
    if not res.is_relative_to(base_res):
        raise RuntimeError(f"Unpacked path escapes target directory: {path} -> {res}")
    if require_regular_file and not path.is_file():
        raise FileNotFoundError(f"Expected regular file missing: {path}")
    return res


def extract_archive(archive: Path, dest: Path) -> None:
    validate_archive_entries(archive)
    dest.mkdir(parents=True, exist_ok=True)
    if archive.suffix.lower() == ".zip":
        dest_res = dest.resolve()
        with zipfile.ZipFile(archive, "r") as zf:
            for info in zf.infolist():
                norm = info.filename.replace("\\", "/")
                parts = [p for p in norm.split("/") if p and p != "."]
                if not parts:
                    continue
                cur_p = dest
                for part in parts[:-1]:
                    cur_p = cur_p / part
                    if cur_p.is_symlink():
                        raise RuntimeError(f"Refusing to follow symlink inside unpack tree: {cur_p}")
                    cur_p.mkdir(exist_ok=True)
                target = dest.joinpath(*parts)
                if info.is_dir() or norm.endswith("/"):
                    if target.is_symlink():
                        raise RuntimeError(f"Refusing to follow symlink inside unpack tree: {target}")
                    target.mkdir(parents=True, exist_ok=True)
                    continue
                _assert_safe_under_dir(target, dest_res, require_regular_file=False)
                if os.path.lexists(target):
                    if target.is_symlink():
                        raise RuntimeError(f"Refusing to overwrite symlink inside unpack tree: {target}")
                    if target.is_dir():
                        shutil.rmtree(target)
                    else:
                        try:
                            os.chmod(target, stat.S_IRUSR | stat.S_IWUSR)
                        except OSError:
                            pass
                        target.unlink()
                with zf.open(info, "r") as src_f, target.open("wb") as dst_f:
                    shutil.copyfileobj(src_f, dst_f, length=1024 * 1024)
        return
    kind, exe = _resolve_extractor()
    if kind == "bsdtar":
        cmd = [exe, "-xf", str(archive), "-C", str(dest)]
    else:
        cmd = [exe, "x", "-y", f"-o{dest}", str(archive)]
    result = subprocess.run(cmd, capture_output=True, text=True, errors="replace")
    if result.returncode != 0:
        raise RuntimeError(
            f"Failed to extract {archive.name} (rc={result.returncode}): {result.stderr.strip()}"
        )


def assemble_split_rbr_install() -> tuple[Path, str]:
    parts = sorted(SRC_DIR.glob("rbr_install.7z.[0-9][0-9][0-9]"))
    if not parts:
        raise FileNotFoundError(f"No rbr_install.7z.* parts found in {SRC_DIR}")
    nums = [int(p.suffix[1:]) for p in parts]
    expected_nums = list(range(1, len(parts) + 1))
    if nums != expected_nums:
        raise RuntimeError(
            f"Non-contiguous or missing rbr_install.7z.* split parts: found {nums}, expected {expected_nums}"
        )
    range_label = f"rbr_install.7z.{nums[0]:03d}..{nums[-1]:03d}"
    TMP_DIR.mkdir(parents=True, exist_ok=True)
    combined = TMP_DIR / "rbr_install.7z"
    tmp_combined = TMP_DIR / f"rbr_install.7z.tmp.{os.getpid()}"
    try:
        with tmp_combined.open("wb") as out_f:
            for part in parts:
                with part.open("rb") as in_f:
                    shutil.copyfileobj(in_f, out_f, length=4 * 1024 * 1024)
        tmp_combined.replace(combined)
    except BaseException:
        if tmp_combined.exists():
            tmp_combined.unlink()
        raise
    return combined, range_label


def _remove_path(path: Path) -> None:
    """Remove a file, symlink (live or dangling), or directory tree safely."""
    if not os.path.lexists(path):
        return
    if path.is_symlink() or path.is_file():
        path.unlink()
    else:
        shutil.rmtree(path)


def _swap_dir(stage_dir: Path, target_dir: Path) -> None:
    """Replace `target_dir` cleanly with `stage_dir` so re-runs never retain stale files."""
    backup_dir = target_dir.parent / f".{target_dir.name}.old.{os.getpid()}"
    _remove_path(backup_dir)
    if os.path.lexists(target_dir):
        target_dir.rename(backup_dir)
    try:
        stage_dir.rename(target_dir)
    except BaseException:
        if os.path.lexists(backup_dir) and not os.path.lexists(target_dir):
            backup_dir.rename(target_dir)
        raise
    _remove_path(backup_dir)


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

    stage_game = ROOT / "out" / f"_stage_rbr_game.{os.getpid()}"
    stage_bins = ROOT / "out" / f"_stage_rbr_binaries.{os.getpid()}"
    combined_base: Path | None = None
    extracted_log: list[dict[str, object]] = []

    try:
        for d in (stage_game, stage_bins):
            if d.exists():
                shutil.rmtree(d)
            d.mkdir(parents=True, exist_ok=True)

        print("1) Assembling and extracting base rbr_install.7z.* ...")
        combined_base, range_label = assemble_split_rbr_install()
        extract_archive(combined_base, stage_game)
        extracted_log.append(
            {"archive": range_label, "size_bytes": combined_base.stat().st_size}
        )

        print("2) Preserving pristine vanilla baseline binaries ...")
        vanilla_dir = stage_bins / "vanilla"
        vanilla_dir.mkdir(parents=True, exist_ok=True)
        for rel in VANILLA_PRESERVE:
            src = stage_game / rel
            _assert_safe_under_dir(src, stage_game, require_regular_file=True)
            shutil.copy2(src, vanilla_dir / src.name)

        print("3) Preserving EXE variants (Non4GB / 4GB / 4GB SM3) ...")
        for label, arc_name in EXE_VARIANTS.items():
            arc = SRC_DIR / arc_name
            if not arc.is_file():
                raise FileNotFoundError(f"Missing EXE variant archive: {arc}")
            extract_archive(arc, stage_bins / "exe_variants" / label)

        print(f"4) Overlaying {len(CORE_OVERLAYS)} core RSF/NGP/plugin/car/audio archives ...")
        for arc_name in CORE_OVERLAYS:
            arc = SRC_DIR / arc_name
            if not arc.is_file():
                raise FileNotFoundError(f"Missing core archive: {arc}")
            print(f"   - {arc_name}")
            extract_archive(arc, stage_game)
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
            extract_archive(arc, stage_game)
            extracted_log.append({"archive": arc_name, "size_bytes": arc.stat().st_size})

        # Verify zero symlinks exist anywhere in staged outputs before swapping into place.
        for base_dir in (stage_game, stage_bins):
            for p in base_dir.rglob("*"):
                _assert_safe_under_dir(p, base_dir, require_regular_file=False)

        _swap_dir(stage_game, OUT_GAME)
        _swap_dir(stage_bins, OUT_BINS)

        print("6) Hashing unpacked binaries and writing manifest ...")
        binaries: list[dict[str, object]] = []
        for base_label, base_dir in [("rbr_game", OUT_GAME), ("rbr_binaries", OUT_BINS)]:
            for p in sorted(base_dir.rglob("*")):
                _assert_safe_under_dir(p, base_dir, require_regular_file=False)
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
    finally:
        for d in (stage_game, stage_bins):
            if d.exists():
                shutil.rmtree(d, ignore_errors=True)
        if not args.keep_temp and combined_base is not None and combined_base.exists():
            combined_base.unlink(missing_ok=True)
            try:
                TMP_DIR.rmdir()
            except OSError:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
