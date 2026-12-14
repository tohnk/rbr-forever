//! Crisp single-channel Signed Distance Field (SDF) typography atlas for the 2D rally HUD & menus.
//!
//! Uses `ab_glyph` + unmodified `DejaVuSans.ttf` (Bitstream Vera / DejaVu license in
//! `assets/fonts/LicenseDejaVu.txt`) baked once per process via exact Felzenszwalb-Huttenlocher
//! linear-time Euclidean Distance Transform (EDT) into a `1024×1024` `R8Unorm` atlas.
//!
//! Metrics are calibrated to `EM_UNIT = 9.6` (`cap_height = 0.7290 * 9.6 = 7.00`), preserving
//! vertical cap-top alignment and tabular-monospaced numerals across all HUD and menu layouts.

use std::collections::HashMap;
use std::sync::OnceLock;

use ab_glyph::{Font, FontRef, GlyphId, ScaleFont};

/// Width and height in texels of the `R8Unorm` SDF glyph atlas.
pub const FONT_ATLAS_SIZE: u32 = 1024;
/// Virtual em-height per `1.0` HUD `px_scale` (`0.7290 * 9.6 = 7.00` exact cap-height parity).
pub const HUD_FONT_EM_UNIT: f32 = 9.6;
/// Virtual cap-height per `1.0` HUD `px_scale` (matches original 7-px cap-top anchor).
pub const HUD_FONT_CAP_UNIT: f32 = 7.0;

/// Baked SDF atlas em height in atlas texels (rasterized at 2× supersampled `80.0 px`).
const SDF_EM_TEXELS: f32 = 40.0;
const HI_SUPERSAMPLE: usize = 2;
const HI_EM_TEXELS: f32 = SDF_EM_TEXELS * HI_SUPERSAMPLE as f32;
/// SDF spread in atlas texels (encoded into `0..=255` with `128 = 0.50` exact edge).
const SDF_SPREAD_TEXELS: usize = 5;
const HI_SPREAD: usize = SDF_SPREAD_TEXELS * HI_SUPERSAMPLE;
/// Zero-filled gutter between shelf-packed glyphs in the atlas to prevent bilinear bleed.
const PACK_GUTTER: u32 = 1;

static DEJAVU_SANS_TTF: &[u8] = include_bytes!("../assets/fonts/DejaVuSans.ttf");

/// Baked metrics and atlas UV rectangle for one SDF glyph.
#[derive(Debug, Clone, Copy)]
pub struct SdfGlyph {
    pub uv0: [f32; 2],
    pub uv1: [f32; 2],
    /// Top-left offset from `(pen_x, baseline_y)` in em units (includes SDF spread padding).
    pub offset_em: [f32; 2],
    /// Quad width and height in em units (includes SDF spread padding).
    pub size_em: [f32; 2],
    /// Horizontal pen advance in em units.
    pub advance_em: f32,
    /// `true` if this glyph emits a visible textured quad (`false` for whitespace).
    pub has_quad: bool,
}

/// Process-wide baked `1024×1024` `R8Unorm` SDF font atlas + glyph metric table.
pub struct HudFontAtlas {
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u8>,
    glyphs: HashMap<char, SdfGlyph>,
    fallback_qmark: SdfGlyph,
    space_advance_em: f32,
}

static FONT_ATLAS_ONCE: OnceLock<HudFontAtlas> = OnceLock::new();

/// Returns the lazily baked, deterministic process-wide SDF font atlas.
#[must_use]
pub fn hud_font_atlas() -> &'static HudFontAtlas {
    FONT_ATLAS_ONCE.get_or_init(HudFontAtlas::bake)
}

impl HudFontAtlas {
    /// Total number of distinct Unicode codepoints baked into the SDF atlas.
    #[must_use]
    pub fn glyph_count(&self) -> usize {
        self.glyphs.len()
    }

    /// Returns the baked glyph entry for `ch` if directly present in the 347-glyph table.
    #[must_use]
    pub fn get_exact(&self, ch: char) -> Option<&SdfGlyph> {
        self.glyphs.get(&ch)
    }

    /// Resolves any Unicode character to a glyph entry (direct hit → ASCII/Latin accent fallback →
    /// `'?'`), returning a zero-quad space entry for whitespace/control characters.
    #[must_use]
    pub fn resolve(&self, ch: char) -> &SdfGlyph {
        if let Some(g) = self.glyphs.get(&ch) {
            return g;
        }
        if ch.is_whitespace() {
            return self.glyphs.get(&' ').unwrap_or(&self.fallback_qmark);
        }
        if let Some(mapped) = fallback_unicode_char(ch)
            && let Some(g) = self.glyphs.get(&mapped)
        {
            return g;
        }
        &self.fallback_qmark
    }

    /// Returns the horizontal advance (pixels) for a single character at `sc`.
    #[must_use]
    pub fn char_advance(&self, ch: char, sc: f32) -> f32 {
        let adv_em = if ch == '\t' {
            self.space_advance_em * 4.0
        } else {
            self.resolve(ch).advance_em
        };
        adv_em * HUD_FONT_EM_UNIT * sc
    }

    /// Measures exact proportional rendered text width in pixels at an already-resolved scale `sc`
    /// without applying the `0.75` readability floor (`R3-A5-1`).
    #[must_use]
    pub fn measure_width_at_scale(&self, text: &str, sc: f32) -> f32 {
        let mut total = 0.0f32;
        for ch in text.chars() {
            total += self.char_advance(ch, sc);
        }
        total
    }

    /// Measures exact proportional rendered text width in pixels at `px_scale`.
    #[must_use]
    pub fn measure_width(&self, text: &str, px_scale: f32) -> f32 {
        self.measure_width_at_scale(text, effective_text_scale(px_scale))
    }

    /// Truncates `text` to fit strictly within `max_w` pixels at `px_scale` using proportional
    /// glyph widths, appending `"..."` when space permits.
    #[must_use]
    pub fn truncate_to_width(&self, text: &str, px_scale: f32, max_w: f32) -> String {
        if max_w <= 0.0 || !max_w.is_finite() {
            return String::new();
        }
        if self.measure_width(text, px_scale) <= max_w + 1e-4 {
            return text.to_string();
        }
        let sc = effective_text_scale(px_scale);
        let ellipsis = "...";
        let ell_w = self.measure_width(ellipsis, px_scale);
        if ell_w <= max_w {
            let budget = max_w - ell_w;
            let mut out = String::new();
            let mut used = 0.0f32;
            for ch in text.chars() {
                let cw = self.char_advance(ch, sc);
                if used + cw > budget + 1e-4 {
                    break;
                }
                out.push(ch);
                used += cw;
            }
            if !out.is_empty() {
                out.push_str(ellipsis);
                return out;
            }
        }
        // Very narrow column where `"..."` itself doesn't fit with any prefix char.
        let mut out = String::new();
        let mut used = 0.0f32;
        for ch in text.chars() {
            let cw = self.char_advance(ch, sc);
            if used + cw > max_w + 1e-4 {
                break;
            }
            out.push(ch);
            used += cw;
        }
        out
    }

    fn bake() -> Self {
        let font = FontRef::try_from_slice(DEJAVU_SANS_TTF).expect("valid embedded DejaVuSans.ttf");
        // `ab_glyph` defines `PxScale` in terms of `height_unscaled` (`ascent - descent`), not
        // `units_per_em`. Rescale so `1.0 em` (`units_per_em`) equals exact `HI_EM_TEXELS`.
        let upem = font.units_per_em().unwrap_or(2048.0);
        let px_scale_for_em = HI_EM_TEXELS * (font.height_unscaled() / upem);
        let scaled_hi = font.as_scaled(px_scale_for_em);

        let chars = collect_glyph_charset();
        let mut pixels = vec![0u8; (FONT_ATLAS_SIZE * FONT_ATLAS_SIZE) as usize];
        let mut glyphs = HashMap::with_capacity(chars.len());

        let mut pen_x = PACK_GUTTER;
        let mut pen_y = PACK_GUTTER;
        let mut row_h = 0u32;

        // Reusable scratch buffers for supersampled coverage and 2-pass Felzenszwalb EDT.
        let mut cov_hi: Vec<f32> = Vec::new();
        let mut dist_out: Vec<f32> = Vec::new();
        let mut dist_in: Vec<f32> = Vec::new();
        let mut edt_v: Vec<usize> = Vec::new();
        let mut edt_z: Vec<f64> = Vec::new();
        let mut edt_f: Vec<f32> = Vec::new();

        for ch in chars {
            let gid: GlyphId = font.glyph_id(ch);
            let advance_em = scaled_hi.h_advance(gid) / HI_EM_TEXELS;
            let raw_glyph = gid.with_scale_and_position(px_scale_for_em, ab_glyph::point(0.0, 0.0));

            let Some(outlined) = font.outline_glyph(raw_glyph) else {
                // Whitespace (e.g. ' ', '\u{00A0}') — advance only, no textured quad.
                glyphs.insert(
                    ch,
                    SdfGlyph {
                        uv0: [0.0, 0.0],
                        uv1: [0.0, 0.0],
                        offset_em: [0.0, 0.0],
                        size_em: [0.0, 0.0],
                        advance_em,
                        has_quad: false,
                    },
                );
                continue;
            };

            let bounds = outlined.px_bounds();
            let raw_w = (bounds.width().ceil() as usize).max(1);
            let raw_h = (bounds.height().ceil() as usize).max(1);
            // Pad hi-res grid so output dimensions are exact multiples of HI_SUPERSAMPLE.
            let mut hi_w = raw_w + 2 * HI_SPREAD;
            let mut hi_h = raw_h + 2 * HI_SPREAD;
            if !hi_w.is_multiple_of(HI_SUPERSAMPLE) {
                hi_w += 1;
            }
            if !hi_h.is_multiple_of(HI_SUPERSAMPLE) {
                hi_h += 1;
            }
            let out_w = (hi_w / HI_SUPERSAMPLE) as u32;
            let out_h = (hi_h / HI_SUPERSAMPLE) as u32;

            cov_hi.clear();
            cov_hi.resize(hi_w * hi_h, 0.0);
            outlined.draw(|gx, gy, c| {
                let x = gx as usize + HI_SPREAD;
                let y = gy as usize + HI_SPREAD;
                if x < hi_w && y < hi_h {
                    // Snap `ab_glyph_rasterizer` scanline floating-point residue (`~1e-7` / `1-1e-7`)
                    // to exact `0.0` / `1.0` so exterior/hollow regions never masquerade as boundary pixels.
                    let snapped = if c <= 0.01 {
                        0.0
                    } else if c >= 0.99 {
                        1.0
                    } else {
                        c
                    };
                    cov_hi[y * hi_w + x] = snapped;
                }
            });

            // Initialize binary squared distance fields for outside (cov < 0.5) and inside
            // (cov >= 0.5). Exact sub-pixel boundary distance `(cov - 0.5)` is applied directly
            // during downsampling while binary pixels subtract `0.5` so the gradient is a clean
            // unit 1.0 across the contour with zero step discontinuity.
            const INF: f32 = 1e12;
            dist_out.clear();
            dist_out.resize(hi_w * hi_h, INF);
            dist_in.clear();
            dist_in.resize(hi_w * hi_h, INF);
            for (idx, &c) in cov_hi.iter().enumerate() {
                if c >= 0.5 {
                    dist_out[idx] = 0.0;
                } else {
                    dist_in[idx] = 0.0;
                }
            }

            edt_2d(&mut dist_out, hi_w, hi_h, &mut edt_v, &mut edt_z, &mut edt_f);
            edt_2d(&mut dist_in, hi_w, hi_h, &mut edt_v, &mut edt_z, &mut edt_f);

            // Shelf-pack into 1024×1024 atlas.
            if pen_x + out_w + PACK_GUTTER > FONT_ATLAS_SIZE {
                pen_x = PACK_GUTTER;
                pen_y += row_h + PACK_GUTTER;
                row_h = 0;
            }
            assert!(
                pen_y + out_h + PACK_GUTTER <= FONT_ATLAS_SIZE,
                "SDF font atlas overflow at char '{ch}' (U+{:04X})",
                ch as u32
            );

            // Downsample 2×2 hi-res signed distance to atlas texels, mapping `[-HI_SPREAD..+HI_SPREAD]`
            // linearly onto `[0..255]` (`0.5` = exact contour edge).
            let inv_2spread = 1.0 / (2.0 * HI_SPREAD as f32);
            for oy in 0..out_h as usize {
                for ox in 0..out_w as usize {
                    let mut sd_sum = 0.0f32;
                    for sy in 0..HI_SUPERSAMPLE {
                        let hy = oy * HI_SUPERSAMPLE + sy;
                        for sx in 0..HI_SUPERSAMPLE {
                            let hx = ox * HI_SUPERSAMPLE + sx;
                            let idx = hy * hi_w + hx;
                            let c = cov_hi[idx];
                            // Positive inside glyph, negative outside glyph, unit gradient across 0.
                            // Only apply direct sub-pixel `(c - 0.5)` on true contour-adjacent pixels.
                            let d_out_sq = dist_out[idx];
                            let d_in_sq = dist_in[idx];
                            let sd = if c > 0.01 && c < 0.99 && (d_out_sq <= 2.5 && d_in_sq <= 2.5) {
                                c - 0.5
                            } else if c >= 0.5 {
                                if d_in_sq < INF * 0.5 {
                                    (d_in_sq.max(0.0).sqrt() - 0.5).max(0.0)
                                } else {
                                    HI_SPREAD as f32
                                }
                            } else if d_out_sq < INF * 0.5 {
                                -((d_out_sq.max(0.0).sqrt() - 0.5).max(0.0))
                            } else {
                                -(HI_SPREAD as f32)
                            };
                            sd_sum += sd;
                        }
                    }
                    let sd = sd_sum * (1.0 / (HI_SUPERSAMPLE * HI_SUPERSAMPLE) as f32);
                    let norm = (0.5 + sd * inv_2spread).clamp(0.0, 1.0);
                    let byte = (norm * 255.0 + 0.5).clamp(0.0, 255.0) as u8;
                    let ax = pen_x as usize + ox;
                    let ay = pen_y as usize + oy;
                    pixels[ay * FONT_ATLAS_SIZE as usize + ax] = byte;
                }
            }

            let inv_atlas = 1.0 / FONT_ATLAS_SIZE as f32;
            let uv0 = [pen_x as f32 * inv_atlas, pen_y as f32 * inv_atlas];
            let uv1 = [
                (pen_x + out_w) as f32 * inv_atlas,
                (pen_y + out_h) as f32 * inv_atlas,
            ];
            let offset_em = [
                (bounds.min.x - HI_SPREAD as f32) / HI_EM_TEXELS,
                (bounds.min.y - HI_SPREAD as f32) / HI_EM_TEXELS,
            ];
            let size_em = [
                (out_w as f32) / SDF_EM_TEXELS,
                (out_h as f32) / SDF_EM_TEXELS,
            ];

            glyphs.insert(
                ch,
                SdfGlyph {
                    uv0,
                    uv1,
                    offset_em,
                    size_em,
                    advance_em,
                    has_quad: true,
                },
            );

            pen_x += out_w + PACK_GUTTER;
            row_h = row_h.max(out_h);
        }

        let fallback_qmark = *glyphs
            .get(&'?')
            .expect("ASCII '?' must exist in DejaVuSans.ttf");
        let space_advance_em = glyphs
            .get(&' ')
            .map_or(0.32, |g| g.advance_em);

        Self {
            width: FONT_ATLAS_SIZE,
            height: FONT_ATLAS_SIZE,
            pixels,
            glyphs,
            fallback_qmark,
            space_advance_em,
        }
    }
}

/// Smooth minimum scale floor for SDF text (replaces the legacy 5×7 nearest-neighbor `<1.25 -> 1.0`
/// snap so lower-res windows stay crisp and proportional).
#[must_use]
pub fn effective_text_scale(px_scale: f32) -> f32 {
    if px_scale.is_finite() {
        px_scale.max(0.75)
    } else {
        1.0
    }
}

/// Returns the deterministic 347-glyph character set baked into the `1024×1024` SDF font atlas:
/// - 95 printable ASCII (`0x20..=0x7E`)
/// - 96 Latin-1 (`0xA0..=0xFF`, including `°`, `±`, `×`, `÷`, `À–ÿ`, `ß`)
/// - 42 Central/Eastern/Western European Latin Extended-A (Czech, Polish, Hungarian, Slovak, French `ŒœŸ`)
/// - 18 typographic punctuation, currency & directional arrows (`‐–—‘’“”•…−←↑→↓„‚€№`)
/// - 96 full Cyrillic BMP block (`U+0400..=U+045F`: Russian `А–Я`, `а–я`, `Ёё`, plus Ukrainian/Serbian/Belarusian)
fn collect_glyph_charset() -> Vec<char> {
    let mut chars = Vec::with_capacity(347);
    for code in 0x20u32..=0x7Eu32 {
        if let Some(ch) = char::from_u32(code) {
            chars.push(ch);
        }
    }
    for code in 0xA0u32..=0xFFu32 {
        if let Some(ch) = char::from_u32(code) {
            chars.push(ch);
        }
    }
    for ch in "ČčĆćĎďĚěŁłŃńŇňŐőŘřŚśŠšŤťŮůŰűŹźŻżŽžĄąĘęıŒœŸ".chars() {
        chars.push(ch);
    }
    for ch in "‐–—‘’“”•…−←↑→↓„‚€№".chars() {
        chars.push(ch);
    }
    for code in 0x0400u32..=0x045Fu32 {
        if let Some(ch) = char::from_u32(code) {
            chars.push(ch);
        }
    }
    chars
}

/// Accent/symbol fallback for Unicode codepoints outside the 347 directly baked glyphs.
fn fallback_unicode_char(ch: char) -> Option<char> {
    match ch {
        'Ā' | 'Ă' => Some('A'),
        'ā' | 'ă' => Some('a'),
        'Ē' | 'Ĕ' | 'Ė' => Some('E'),
        'ē' | 'ĕ' | 'ė' => Some('e'),
        'Ğ' | 'Ĝ' => Some('G'),
        'ğ' | 'ĝ' => Some('g'),
        'Ī' | 'Ĭ' | 'Į' | 'İ' => Some('I'),
        'ī' | 'ĭ' | 'į' => Some('i'),
        'Ō' | 'Ŏ' => Some('O'),
        'ō' | 'ŏ' => Some('o'),
        'Ş' | 'Ș' => Some('S'),
        'ş' | 'ș' => Some('s'),
        'Ţ' | 'Ț' => Some('T'),
        'ţ' | 'ț' => Some('t'),
        'Ū' | 'Ŭ' | 'Ų' => Some('U'),
        'ū' | 'ŭ' | 'ų' => Some('u'),
        'Ґ' => Some('Г'),
        'ґ' => Some('г'),
        '‛' | '′' => Some('\''),
        '‟' | '″' => Some('"'),
        '‒' | '―' => Some('—'),
        '·' | '∙' | '●' => Some('•'),
        '◀' => Some('←'),
        '▶' => Some('→'),
        '▲' => Some('↑'),
        '▼' => Some('↓'),
        _ => None,
    }
}

/// Exact 1D squared Euclidean Distance Transform (Felzenszwalb & Huttenlocher, 2012) in `O(n)`.
///
/// Skips `INF`-valued samples (`>= 1e9`) and computes parabola intersections in `f64` so
/// empty/margin rows never lose floating-point precision or corrupt the lower envelope.
fn edt_1d(
    f: &[f32],
    n: usize,
    out: &mut [f32],
    v: &mut Vec<usize>,
    z64: &mut Vec<f64>,
) {
    const INF_CUTOFF: f32 = 1e9;
    const INF_OUT: f32 = 1e12;

    let Some(first) = f[..n].iter().position(|&val| val < INF_CUTOFF) else {
        out[..n].fill(INF_OUT);
        return;
    };

    v.clear();
    v.resize(n, 0);
    z64.clear();
    z64.resize(n + 1, 0.0);

    let mut k = 0usize;
    v[0] = first;
    z64[0] = f64::NEG_INFINITY;
    z64[1] = f64::INFINITY;

    for q in (first + 1)..n {
        let fq = f[q];
        if fq >= INF_CUTOFF {
            continue;
        }
        let fq64 = f64::from(fq);
        let q64 = q as f64;
        loop {
            let vk = v[k];
            let vk64 = vk as f64;
            let fvk64 = f64::from(f[vk]);
            let s = ((fq64 + q64 * q64) - (fvk64 + vk64 * vk64)) / (2.0 * (q64 - vk64));
            if s <= z64[k] {
                if k == 0 {
                    v[0] = q;
                    z64[0] = f64::NEG_INFINITY;
                    z64[1] = f64::INFINITY;
                    break;
                }
                k -= 1;
            } else {
                k += 1;
                v[k] = q;
                z64[k] = s;
                z64[k + 1] = f64::INFINITY;
                break;
            }
        }
    }

    k = 0;
    for (q, dst) in out.iter_mut().enumerate().take(n) {
        let q64 = q as f64;
        while z64[k + 1] < q64 {
            k += 1;
        }
        let vk = v[k];
        let dx = q64 - vk as f64;
        *dst = (dx * dx + f64::from(f[vk])) as f32;
    }
}

/// Separable 2-pass exact 2D squared Euclidean Distance Transform in `O(w * h)`.
fn edt_2d(
    grid: &mut [f32],
    w: usize,
    h: usize,
    v: &mut Vec<usize>,
    z: &mut Vec<f64>,
    tmp: &mut Vec<f32>,
) {
    let max_dim = w.max(h);
    tmp.clear();
    tmp.resize(max_dim, 0.0);
    let mut out_col = vec![0.0f32; max_dim];

    // Pass 1: transform each column vertically.
    for x in 0..w {
        for y in 0..h {
            tmp[y] = grid[y * w + x];
        }
        edt_1d(&tmp[..h], h, &mut out_col[..h], v, z);
        for y in 0..h {
            grid[y * w + x] = out_col[y];
        }
    }

    // Pass 2: transform each row horizontally.
    for y in 0..h {
        let row = &mut grid[y * w..(y + 1) * w];
        tmp[..w].copy_from_slice(row);
        edt_1d(&tmp[..w], w, row, v, z);
    }
}
