#!/usr/bin/env python3
"""Deterministic pure-stdlib rally app icon generator for RSF-RBR (.png, .icns, .ico).

Zero third-party dependencies (no PIL/Pillow required). Uses analytic signed-distance fields
with 2x2 supersampling for crisp rendering from 16x16 through 1024x1024.
"""

from __future__ import annotations

import argparse
import math
import shutil
import struct
import subprocess
import sys
import zlib
from pathlib import Path


def clamp(v: float, lo: float = 0.0, hi: float = 1.0) -> float:
    return lo if v < lo else (hi if v > hi else v)


def smoothstep(edge0: float, edge1: float, x: float) -> float:
    if edge0 == edge1:
        return 0.0 if x < edge0 else 1.0
    t = clamp((x - edge0) / (edge1 - edge0))
    return t * t * (3.0 - 2.0 * t)


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def sd_rounded_box(px: float, py: float, bx: float, by: float, r: float) -> float:
    qx = abs(px) - bx + r
    qy = abs(py) - by + r
    out_d = math.hypot(max(qx, 0.0), max(qy, 0.0))
    in_d = min(max(qx, qy), 0.0)
    return out_d + in_d - r


def sd_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    pax = px - ax
    pay = py - ay
    bax = bx - ax
    bay = by - ay
    denom = bax * bax + bay * bay
    h = clamp((pax * bax + pay * bay) / denom) if denom > 1e-12 else 0.0
    return math.hypot(pax - bax * h, pay - bay * h)


def sd_rbr_wordmark(px: float, py: float) -> float:
    """Geometric SDF strokes spelling 'RBR' across y in [-0.74, -0.34] (top half of badge)."""
    # Coordinate space: normalized icon [-1, 1], y increases downward.
    # Place wordmark crisply in the upper panel: y in [-0.60, -0.22].
    y0 = -0.58
    y1 = -0.24
    ym = -0.41
    stroke = 0.036

    def sd_letter_r(x_left: float) -> float:
        w = 0.20
        xr = x_left + w
        # Left vertical stem
        d = sd_segment(px, py, x_left, y0, x_left, y1)
        # Top bar
        d = min(d, sd_segment(px, py, x_left, y0, xr - 0.04, y0))
        # Mid bar
        d = min(d, sd_segment(px, py, x_left, ym, xr - 0.04, ym))
        # Right upper loop arc (vertical + rounded corners)
        d = min(d, sd_segment(px, py, xr, y0 + 0.045, xr, ym - 0.045))
        d = min(d, sd_segment(px, py, xr - 0.04, y0, xr, y0 + 0.045))
        d = min(d, sd_segment(px, py, xr, ym - 0.045, xr - 0.04, ym))
        # Diagonal leg
        d = min(d, sd_segment(px, py, x_left + 0.085, ym, xr + 0.008, y1))
        return d

    def sd_letter_b(x_left: float) -> float:
        w = 0.20
        xr = x_left + w
        d = sd_segment(px, py, x_left, y0, x_left, y1)
        d = min(d, sd_segment(px, py, x_left, y0, xr - 0.045, y0))
        d = min(d, sd_segment(px, py, x_left, ym, xr - 0.035, ym))
        d = min(d, sd_segment(px, py, x_left, y1, xr - 0.045, y1))
        # Upper bowl
        d = min(d, sd_segment(px, py, xr - 0.045, y0, xr - 0.006, y0 + 0.04))
        d = min(d, sd_segment(px, py, xr - 0.006, y0 + 0.04, xr - 0.006, ym - 0.04))
        d = min(d, sd_segment(px, py, xr - 0.006, ym - 0.04, xr - 0.035, ym))
        # Lower bowl (slightly wider)
        d = min(d, sd_segment(px, py, xr - 0.035, ym, xr + 0.006, ym + 0.045))
        d = min(d, sd_segment(px, py, xr + 0.006, ym + 0.045, xr + 0.006, y1 - 0.045))
        d = min(d, sd_segment(px, py, xr + 0.006, y1 - 0.045, xr - 0.045, y1))
        return d

    d_r1 = sd_letter_r(-0.42)
    d_b = sd_letter_b(-0.10)
    d_r2 = sd_letter_r(0.22)
    return min(d_r1, d_b, d_r2) - stroke


def blend_over(
    dst_r: float,
    dst_g: float,
    dst_b: float,
    dst_a: float,
    src_r: float,
    src_g: float,
    src_b: float,
    src_a: float,
) -> tuple[float, float, float, float]:
    out_a = src_a + dst_a * (1.0 - src_a)
    if out_a <= 1e-9:
        return (0.0, 0.0, 0.0, 0.0)
    out_r = (src_r * src_a + dst_r * dst_a * (1.0 - src_a)) / out_a
    out_g = (src_g * src_a + dst_g * dst_a * (1.0 - src_a)) / out_a
    out_b = (src_b * src_a + dst_b * dst_a * (1.0 - src_a)) / out_a
    return (out_r, out_g, out_b, out_a)


def sample_icon(nx: float, ny: float, macos_hig_pad: bool, aa: float) -> tuple[float, float, float, float]:
    """Evaluates one analytic icon sample at normalized coords nx, ny in [-1, 1]."""
    # Apple HIG Dock icon sits inside an ~824/1024 squircle with soft drop shadow.
    scale = 0.805 if macos_hig_pad else 0.925
    bx = scale
    by = scale
    corner_r = scale * 0.225

    r, g, b, a = 0.0, 0.0, 0.0, 0.0

    # Soft external drop shadow for macOS HIG Dock presence.
    if macos_hig_pad:
        sd_sh = sd_rounded_box(nx, ny - 0.028, bx * 0.99, by * 0.99, corner_r)
        if sd_sh < 0.14:
            sh_a = clamp(0.42 * math.exp(-max(sd_sh, 0.0) * 18.0)) * (1.0 - smoothstep(0.06, 0.14, sd_sh))
            r, g, b, a = blend_over(r, g, b, a, 0.02, 0.03, 0.06, sh_a)

    sd_body = sd_rounded_box(nx, ny, bx, by, corner_r)
    body_cov = 1.0 - smoothstep(-aa, aa, sd_body)
    if body_cov <= 1e-6:
        return (r, g, b, a)

    # Interior local coords in [-1, 1] relative to the badge body.
    lx = nx / scale
    ly = ny / scale

    # 1. Carbon-asphalt radial gradient background (#121720 -> #1E2736) with subtle top sheen.
    dist_c = math.hypot(lx * 0.85, (ly + 0.25) * 0.85)
    t_bg = clamp(dist_c)
    br = lerp(34.0 / 255.0, 15.0 / 255.0, t_bg)
    bg = lerp(44.0 / 255.0, 21.0 / 255.0, t_bg)
    bb = lerp(62.0 / 255.0, 32.0 / 255.0, t_bg)

    # Top rally crimson bar (#E63946) + amber racing accent stripe (#F4A261).
    top_bar = 1.0 - smoothstep(-0.83 - aa, -0.83 + aa, ly)
    if top_bar > 0.0:
        br = lerp(br, 228.0 / 255.0, top_bar * 0.95)
        bg = lerp(bg, 50.0 / 255.0, top_bar * 0.95)
        bb = lerp(bb, 42.0 / 255.0, top_bar * 0.95)

    amber_band = smoothstep(-0.83 - aa, -0.83 + aa, ly) * (1.0 - smoothstep(-0.785 - aa, -0.785 + aa, ly))
    if amber_band > 0.0:
        br = lerp(br, 244.0 / 255.0, amber_band * 0.95)
        bg = lerp(bg, 166.0 / 255.0, amber_band * 0.95)
        bb = lerp(bb, 52.0 / 255.0, amber_band * 0.95)

    # 2. Sweeping rally S-bend tarmac road in lower half (ly in [-0.08, 1.02]).
    if ly > -0.14:
        t_road = clamp((ly + 0.08) / 1.08)
        # Perspective S-curve center x(t) and widening half-width w(t).
        cx = 0.24 * math.sin(t_road * 3.8 - 0.55) * (0.45 + 0.55 * t_road)
        half_w = lerp(0.11, 0.58, t_road ** 1.15)
        kerb_w = lerp(0.032, 0.085, t_road)
        dx = lx - cx
        adx = abs(dx)
        road_fade_top = smoothstep(-0.10, 0.02, ly)

        # FIA Red/White apex kerbs along both edges.
        in_kerb = (
            smoothstep(half_w - aa, half_w + aa, adx)
            * (1.0 - smoothstep(half_w + kerb_w - aa, half_w + kerb_w + aa, adx))
            * road_fade_top
        )
        if in_kerb > 0.0:
            stripe_phase = math.sin(t_road * 22.0 + (0.0 if dx >= 0.0 else 1.4))
            is_red = stripe_phase >= 0.0
            kr = 230.0 / 255.0 if is_red else 248.0 / 255.0
            kg = 57.0 / 255.0 if is_red else 250.0 / 255.0
            kb = 70.0 / 255.0 if is_red else 252.0 / 255.0
            br = lerp(br, kr, in_kerb)
            bg = lerp(bg, kg, in_kerb)
            bb = lerp(bb, kb, in_kerb)

        # Asphalt surface with subtle depth shading.
        in_road = (1.0 - smoothstep(half_w - aa, half_w + aa, adx)) * road_fade_top
        if in_road > 0.0:
            asphalt = lerp(0.24, 0.14, clamp(adx / max(half_w, 1e-4)))
            br = lerp(br, asphalt * 0.94, in_road)
            bg = lerp(bg, asphalt * 0.98, in_road)
            bb = lerp(bb, asphalt * 1.12, in_road)

            # White dashed rally centerline.
            dash_w = lerp(0.012, 0.030, t_road)
            dash_on = smoothstep(-0.15, 0.15, math.sin(t_road * 26.0))
            in_dash = (1.0 - smoothstep(dash_w - aa, dash_w + aa, adx)) * dash_on * in_road
            if in_dash > 0.0:
                br = lerp(br, 248.0 / 255.0, in_dash * 0.95)
                bg = lerp(bg, 250.0 / 255.0, in_dash * 0.95)
                bb = lerp(bb, 252.0 / 255.0, in_dash * 0.95)

    # 3. Bold geometric SDF "RBR" wordmark with dark drop shadow + crimson/amber underline.
    sd_text_sh = sd_rbr_wordmark(lx - 0.015, ly - 0.022)
    text_sh = 1.0 - smoothstep(-aa * 2.5, aa * 2.5, sd_text_sh)
    if text_sh > 0.0:
        br = lerp(br, 6.0 / 255.0, text_sh * 0.55)
        bg = lerp(bg, 9.0 / 255.0, text_sh * 0.55)
        bb = lerp(bb, 15.0 / 255.0, text_sh * 0.55)

    sd_text = sd_rbr_wordmark(lx, ly)
    text_cov = 1.0 - smoothstep(-aa, aa, sd_text)
    if text_cov > 0.0:
        # Crisp bright titanium-white gradient on letters.
        gt = clamp((ly + 0.62) / 0.42)
        tr = lerp(255.0 / 255.0, 224.0 / 255.0, gt)
        tg = lerp(255.0 / 255.0, 232.0 / 255.0, gt)
        tb = lerp(255.0 / 255.0, 244.0 / 255.0, gt)
        br = lerp(br, tr, text_cov)
        bg = lerp(bg, tg, text_cov)
        bb = lerp(bb, tb, text_cov)

    # Subtle crimson racing divider under "RBR".
    sd_rule = sd_rounded_box(lx, ly + 0.135, 0.52, 0.016, 0.008)
    rule_cov = 1.0 - smoothstep(-aa, aa, sd_rule)
    if rule_cov > 0.0:
        br = lerp(br, 244.0 / 255.0, rule_cov * 0.92)
        bg = lerp(bg, 162.0 / 255.0, rule_cov * 0.92)
        bb = lerp(bb, 97.0 / 255.0, rule_cov * 0.92)

    # Subtle inner bevel highlight around the squircle rim (smooth top-to-bottom falloff).
    rim = smoothstep(-0.028, -0.004, sd_body) * body_cov
    if rim > 0.0:
        rim_bright = lerp(0.24, 0.10, smoothstep(-0.45, 0.45, ly))
        br = lerp(br, 1.0, rim * rim_bright)
        bg = lerp(bg, 1.0, rim * rim_bright)
        bb = lerp(bb, 1.0, rim * rim_bright)

    return blend_over(r, g, b, a, br, bg, bb, body_cov)


def render_rgba(size: int, macos_hig_pad: bool) -> bytearray:
    """Renders a size x size RGBA8 image with 2x2 supersampling."""
    buf = bytearray(size * size * 4)
    inv_size = 2.0 / float(size)
    aa = max(1.6 / float(size), 0.002)
    offsets = (0.25, 0.75)

    idx = 0
    for y in range(size):
        for x in range(size):
            ar = ag = ab = aa_sum = 0.0
            for oy in offsets:
                ny = (y + oy) * inv_size - 1.0
                for ox in offsets:
                    nx = (x + ox) * inv_size - 1.0
                    sr, sg, sb, sa = sample_icon(nx, ny, macos_hig_pad, aa)
                    ar += sr * sa
                    ag += sg * sa
                    ab += sb * sa
                    aa_sum += sa
            out_a = aa_sum * 0.25
            if out_a > 1e-6:
                out_r = ar / aa_sum
                out_g = ag / aa_sum
                out_b = ab / aa_sum
            else:
                out_r = out_g = out_b = 0.0
            buf[idx] = int(clamp(out_r) * 255.0 + 0.5)
            buf[idx + 1] = int(clamp(out_g) * 255.0 + 0.5)
            buf[idx + 2] = int(clamp(out_b) * 255.0 + 0.5)
            buf[idx + 3] = int(clamp(out_a) * 255.0 + 0.5)
            idx += 4
    return buf


def downsample_box_2x(src: bytes, w: int, h: int) -> tuple[int, int, bytearray]:
    nw = max(1, w // 2)
    nh = max(1, h // 2)
    dst = bytearray(nw * nh * 4)
    for y in range(nh):
        sy0 = min(y * 2, h - 1)
        sy1 = min(sy0 + 1, h - 1)
        for x in range(nw):
            sx0 = min(x * 2, w - 1)
            sx1 = min(sx0 + 1, w - 1)
            i00 = (sy0 * w + sx0) * 4
            i10 = (sy0 * w + sx1) * 4
            i01 = (sy1 * w + sx0) * 4
            i11 = (sy1 * w + sx1) * 4
            o = (y * nw + x) * 4
            # Premultiplied-alpha box downsample to prevent dark halos on edges.
            a00, a10, a01, a11 = src[i00 + 3], src[i10 + 3], src[i01 + 3], src[i11 + 3]
            a_sum = a00 + a10 + a01 + a11
            dst[o + 3] = (a_sum + 2) // 4
            if a_sum > 0:
                for c in range(3):
                    num = (
                        src[i00 + c] * a00
                        + src[i10 + c] * a10
                        + src[i01 + c] * a01
                        + src[i11 + c] * a11
                    )
                    dst[o + c] = (num + a_sum // 2) // a_sum
    return nw, nh, dst


def encode_png(width: int, height: int, rgba: bytes) -> bytes:
    """Encodes tightly-packed RGBA8 bytes as a deterministic PNG (compression level 9)."""

    def chunk(tag: bytes, payload: bytes) -> bytes:
        crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", crc)

    raw_rows = bytearray()
    stride = width * 4
    for y in range(height):
        raw_rows.append(0)  # Filter type 0 (None)
        start = y * stride
        raw_rows.extend(rgba[start : start + stride])

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    idat = zlib.compress(bytes(raw_rows), level=9)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")


def encode_ico_dib(width: int, height: int, rgba: bytes) -> bytes:
    """Encodes a 32-bit BGRA bottom-up DIB + 1-bit AND mask entry for classic Windows ICO."""
    # BITMAPINFOHEADER (40 bytes): height is doubled for XOR + AND masks per ICO spec.
    bih = struct.pack(
        "<IIIHHIIIIII",
        40,
        width,
        height * 2,
        1,
        32,
        0,
        width * height * 4,
        0,
        0,
        0,
        0,
    )
    xor_buf = bytearray(width * height * 4)
    out_i = 0
    for y in range(height - 1, -1, -1):
        row = y * width * 4
        for x in range(width):
            i = row + x * 4
            xor_buf[out_i] = rgba[i + 2]  # B
            xor_buf[out_i + 1] = rgba[i + 1]  # G
            xor_buf[out_i + 2] = rgba[i]  # R
            xor_buf[out_i + 3] = rgba[i + 3]  # A
            out_i += 4

    and_row_bytes = ((width + 31) // 32) * 4
    and_buf = bytearray(and_row_bytes * height)
    for y_idx, y in enumerate(range(height - 1, -1, -1)):
        row = y * width * 4
        and_row = y_idx * and_row_bytes
        for x in range(width):
            alpha = rgba[row + x * 4 + 3]
            if alpha == 0:
                and_buf[and_row + (x // 8)] |= 1 << (7 - (x % 8))
    return bih + bytes(xor_buf) + bytes(and_buf)


def build_ico(entries: list[tuple[int, bytes]]) -> bytes:
    """Packs `(size, payload)` entries into a multi-size Windows `.ico` binary."""
    header = struct.pack("<HHH", 0, 1, len(entries))
    offset = 6 + 16 * len(entries)
    dir_entries = bytearray()
    payloads = bytearray()
    for size, data in entries:
        dim_byte = 0 if size >= 256 else size
        dir_entries.extend(
            struct.pack(
                "<BBBBHHII",
                dim_byte,
                dim_byte,
                0,
                0,
                1,
                32,
                len(data),
                offset,
            )
        )
        payloads.extend(data)
        offset += len(data)
    return header + bytes(dir_entries) + bytes(payloads)


def build_mipmap_dict(master_size: int, macos_hig_pad: bool) -> dict[int, bytes]:
    levels: dict[int, bytes] = {}
    cur_size = master_size
    cur_rgba: bytes = bytes(render_rgba(master_size, macos_hig_pad))
    levels[cur_size] = cur_rgba
    while cur_size > 16:
        nw, _nh, down = downsample_box_2x(cur_rgba, cur_size, cur_size)
        cur_size = nw
        cur_rgba = bytes(down)
        levels[cur_size] = cur_rgba
    return levels


def generate_icns(out_dir: Path) -> Path:
    iconset_dir = out_dir / "AppIcon.iconset"
    if iconset_dir.exists():
        shutil.rmtree(iconset_dir)
    iconset_dir.mkdir(parents=True, exist_ok=True)

    levels = build_mipmap_dict(1024, macos_hig_pad=True)
    apple_sizes = [
        ("icon_16x16.png", 16),
        ("icon_16x16@2x.png", 32),
        ("icon_32x32.png", 32),
        ("icon_32x32@2x.png", 64),
        ("icon_128x128.png", 128),
        ("icon_128x128@2x.png", 256),
        ("icon_256x256.png", 256),
        ("icon_256x256@2x.png", 512),
        ("icon_512x512.png", 512),
        ("icon_512x512@2x.png", 1024),
    ]
    for filename, sz in apple_sizes:
        (iconset_dir / filename).write_bytes(encode_png(sz, sz, levels[sz]))

    icns_path = out_dir / "AppIcon.icns"
    iconutil = shutil.which("iconutil") or "/usr/bin/iconutil"
    if not Path(iconutil).exists():
        raise RuntimeError("iconutil not found (macOS is required to compile .icns)")
    subprocess.run(
        [iconutil, "-c", "icns", str(iconset_dir), "-o", str(icns_path)],
        check=True,
    )
    shutil.rmtree(iconset_dir)
    return icns_path


def generate_pngs(out_dir: Path, levels: dict[int, bytes]) -> list[Path]:
    written: list[Path] = []
    for sz in (256, 512, 1024):
        p = out_dir / f"rsf-rbr-{sz}.png"
        p.write_bytes(encode_png(sz, sz, levels[sz]))
        written.append(p)
    return written


def generate_ico(out_dir: Path, levels: dict[int, bytes]) -> Path:
    entries: list[tuple[int, bytes]] = []
    # Include crisp 24x24 rendered directly plus power-of-2 sizes 16, 32, 48, 64 (DIB) + 256 (PNG).
    for sz in (16, 24, 32, 48, 64):
        rgba = levels[sz] if sz in levels else bytes(render_rgba(sz, macos_hig_pad=False))
        entries.append((sz, encode_ico_dib(sz, sz, rgba)))
    entries.append((256, encode_png(256, 256, levels[256])))
    ico_path = out_dir / "rsf-rbr.ico"
    ico_path.write_bytes(build_ico(entries))
    return ico_path


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Generate RSF-RBR desktop icons (.icns/.png/.ico).")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path("out/dist/icons"),
        help="Output directory for generated icons (default: out/dist/icons)",
    )
    parser.add_argument("--icns", action="store_true", help="Generate macOS AppIcon.icns via iconutil")
    parser.add_argument("--png", action="store_true", help="Generate 256/512/1024 Linux/master PNGs")
    parser.add_argument("--ico", action="store_true", help="Generate multi-size Windows rsf-rbr.ico")
    parser.add_argument("--all", action="store_true", help="Generate .png, .ico, and (on macOS) .icns")
    args = parser.parse_args(argv)

    want_png = args.png or args.all
    want_ico = args.ico or args.all
    want_icns = args.icns or (args.all and sys.platform == "darwin")
    if not (want_png or want_ico or want_icns):
        want_png = True
        want_ico = True
        want_icns = sys.platform == "darwin"

    args.out_dir.mkdir(parents=True, exist_ok=True)
    if want_png or want_ico:
        badge_levels = build_mipmap_dict(1024, macos_hig_pad=False)
        if want_png:
            for p in generate_pngs(args.out_dir, badge_levels):
                print(f"wrote {p}")
        if want_ico:
            p = generate_ico(args.out_dir, badge_levels)
            print(f"wrote {p}")
    if want_icns:
        p = generate_icns(args.out_dir)
        print(f"wrote {p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
