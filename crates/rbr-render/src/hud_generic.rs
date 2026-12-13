//! Packed GPU atlas of shipped retail `Generic/PC_Generic_*.bnk` driving HUD sprites
//! (Digidash/Minidash corners, gears, 27-bar curved RPM arc, turbo bar, amber LCD digits,
//! 6 warning lamps, shift LEDs, stopwatch, progress marker) and retail bitmap fonts
//! (`Font 0`, `Font 1`, `Font 3`).
//!
//! Dynamically packs only the distinct DDS texture sheets referenced by those sprites into a
//! single compact `Rgba8UnormSrgb` GPU atlas (typically `1024×1024` for `PC_Generic_1280.bnk`
//! and `PC_Generic_1024.bnk`, or `1024×512` for `800`/`640`), with exact ink-scanned vertical
//! cap-height metrics so retail bitmap text aligns 1:1 with `DejaVuSans` SDF fallback glyphs.
//!
//! Provenance: rbr_sse_non4gb:0x004c1100, rbr_sse_non4gb:0x004bcbb0, rbr_sse_non4gb:0x004bed90, rbr_sse_non4gb:0x004bedb0, rbr_sse_non4gb:0x0055acb0, rbr_sse_non4gb:0x0055baf0, rbr_sse_non4gb:0x00571ac0

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::Path;

use rbr_formats::dds::DdsImage;
use rbr_formats::generic_bnk::{
    GenericBnk, RETAIL_GENERIC_SPRITE_COUNT, RetailBitmapFont, hud_sprites, menu_sprites,
};
use rbr_formats::vfs::resolve_path_ci;

use crate::hud_font::{HUD_FONT_CAP_UNIT, effective_text_scale, hud_font_atlas};

/// One packed sprite rectangle inside [`GenericHudAtlas`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GenericPackedSprite {
    pub uv0: [f32; 2],
    pub uv1: [f32; 2],
    /// Authored sprite dimensions in pixels inside its source DDS sheet.
    pub size_px: [f32; 2],
}

/// Measured vertical ink metrics for one retail bitmap font inside [`GenericHudAtlas`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RetailBitmapFontMetrics {
    /// Distance in source pixels from sprite top to top of uppercase cap ink (`'H'`, `'A'`, `'0'`).
    pub cap_top_px: f32,
    /// Height in source pixels of uppercase cap ink.
    pub cap_height_px: f32,
    /// Authored reference line height (`'p'` for Font 0/1, `'A'` for Font 3; `RBR!0x0046ff40`).
    pub line_height_px: f32,
    /// Authored space advance width in pixels.
    pub space_width_px: f32,
    /// Fixed tabular digit slot width in pixels (max of `'0'..='9'`, matching `CHUD_timer`'s `'44'` slot).
    pub digit_slot_px: f32,
    /// Retail inter-glyph spacing in pixels (`1.0` for Font 0, `2.0` for Font 1 & Font 3).
    pub letter_spacing_px: f32,
    /// `true` when at least the ASCII alphanumeric core glyphs loaded cleanly.
    pub available: bool,
}

impl Default for RetailBitmapFontMetrics {
    fn default() -> Self {
        Self {
            cap_top_px: 0.0,
            cap_height_px: 16.0,
            line_height_px: 24.0,
            space_width_px: 6.0,
            digit_slot_px: 16.0,
            letter_spacing_px: 1.0,
            available: false,
        }
    }
}

/// Decoded & packed `Rgba8UnormSrgb` GPU atlas for retail `PC_Generic_*.bnk` HUD sprites and
/// bitmap fonts.
///
/// When `game_root` is `None` or lacks `Generic/PC_Generic_*.bnk`, produces a tiny `1×1`
/// transparent placeholder with `available == false` so all HUD surfaces fall back cleanly to
/// vector / SDF rendering with zero VRAM overhead.
pub struct GenericHudAtlas {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    pub available: bool,
    pub bank_name: String,
    pub loaded_sprite_count: usize,
    sprites: Vec<Option<GenericPackedSprite>>,
    font_metrics: [RetailBitmapFontMetrics; 3],
}

impl GenericHudAtlas {
    /// Returns a `1×1` empty placeholder atlas (`available == false`).
    #[must_use]
    pub fn empty() -> Self {
        Self {
            width: 1,
            height: 1,
            rgba: vec![0, 0, 0, 0],
            available: false,
            bank_name: String::new(),
            loaded_sprite_count: 0,
            sprites: Vec::new(),
            font_metrics: [RetailBitmapFontMetrics::default(); 3],
        }
    }

    /// Loads the highest-resolution available `Generic/PC_Generic_*.bnk` and its required `.dds`
    /// sheets from `game_root`.
    #[must_use]
    pub fn load(game_root: Option<&Path>) -> Self {
        let Some(root) = game_root else {
            return Self::empty();
        };
        let Some((generic_dir, bank_name, bank)) = GenericBnk::load_best_from_game_root(root)
        else {
            return Self::empty();
        };
        Self::build_from_bank(&generic_dir, bank_name, &bank)
    }

    /// Loads from one explicit `PC_Generic_*.bnk` filename inside `generic_dir`.
    #[must_use]
    pub fn load_from_bnk(generic_dir: &Path, bnk_filename: &str) -> Self {
        let Some(path) = resolve_path_ci(generic_dir, bnk_filename) else {
            return Self::empty();
        };
        let Ok(bytes) = fs::read(&path) else {
            return Self::empty();
        };
        let Ok(bank) = GenericBnk::parse(&bytes) else {
            return Self::empty();
        };
        Self::build_from_bank(generic_dir, bnk_filename.to_string(), &bank)
    }

    fn build_from_bank(generic_dir: &Path, bank_name: String, bank: &GenericBnk) -> Self {
        // 1. Collect every sprite index needed for Digidash, Minidash, Stage Timer stopwatch,
        //    stage progress / MenuMap3D markers (`0x022`, `0x4df`, `0x4e9`, `0x4eb`, `A5-O1-4`),
        //    all 3 retail bitmap fonts (`Font 0`, `Font 1`, `Font 3`), and the complete Tier 4A
        //    retail menu set (chrome, icons, logos, flags, weather, tyres, keycaps, and all 25
        //    classic stage screenshots `0x520..=0x538`, packing into `2560×2560` on `1280` with
        //    `0` extra GPU pipelines).
        let mut needed_sprites: BTreeSet<usize> = BTreeSet::new();
        for idx in 216..=280 {
            needed_sprites.insert(idx);
        }
        needed_sprites.insert(hud_sprites::MENU_MAP_SPLIT);
        needed_sprites.insert(hud_sprites::STAGE_PROGRESS_MARKER);
        needed_sprites.insert(hud_sprites::MENU_MAP_START);
        needed_sprites.insert(hud_sprites::MENU_MAP_FINISH);
        needed_sprites.insert(hud_sprites::TIMER_STOPWATCH);
        for idx in menu_sprites::all_menu_sprite_ids() {
            needed_sprites.insert(idx);
        }
        for font in RetailBitmapFont::ALL {
            for (_, idx) in font.mapped_glyphs() {
                needed_sprites.insert(idx);
            }
        }

        // 2. Discover distinct texture page IDs referenced by those sprites.
        let mut needed_tex_ids: BTreeSet<usize> = BTreeSet::new();
        for &spr_idx in &needed_sprites {
            if let Some(spr) = bank.get_sprite(spr_idx) {
                needed_tex_ids.insert(spr.tex_id as usize);
            }
        }

        // 3. Decode each required DDS sheet once.
        struct DecodedSheet {
            width: u32,
            height: u32,
            rgba: Vec<u8>,
        }
        let mut sheets: BTreeMap<usize, DecodedSheet> = BTreeMap::new();
        for tid in needed_tex_ids {
            let Some(tex_name) = bank.texture_names.get(tid) else {
                continue;
            };
            let Some(dds_path) = resolve_path_ci(generic_dir, tex_name) else {
                continue;
            };
            let Ok(dds_bytes) = fs::read(&dds_path) else {
                continue;
            };
            let Ok(dds) = DdsImage::parse(&dds_bytes) else {
                continue;
            };
            let Ok(rgba) = dds.decode_rgba8(0) else {
                continue;
            };
            if dds.width == 0 || dds.height == 0 {
                continue;
            }
            sheets.insert(
                tid,
                DecodedSheet {
                    width: dds.width,
                    height: dds.height,
                    rgba,
                },
            );
        }

        if sheets.is_empty() {
            return Self::empty();
        }

        // 4. Pack decoded sheets cleanly in a tight 2D grid (1:1 texel copy, zero resampling).
        let sheet_list: Vec<usize> = sheets.keys().copied().collect();
        let cols = (sheet_list.len() as f32).sqrt().ceil().max(1.0) as usize;
        let rows = sheet_list.len().div_ceil(cols);

        let mut col_widths = vec![0u32; cols];
        let mut row_heights = vec![0u32; rows];
        for (slot, &tid) in sheet_list.iter().enumerate() {
            let c = slot % cols;
            let r = slot / cols;
            let s = &sheets[&tid];
            col_widths[c] = col_widths[c].max(s.width);
            row_heights[r] = row_heights[r].max(s.height);
        }
        let mut col_x = vec![0u32; cols];
        let mut atlas_w = 0u32;
        for c in 0..cols {
            col_x[c] = atlas_w;
            atlas_w = atlas_w.saturating_add(col_widths[c]);
        }
        let mut row_y = vec![0u32; rows];
        let mut atlas_h = 0u32;
        for r in 0..rows {
            row_y[r] = atlas_h;
            atlas_h = atlas_h.saturating_add(row_heights[r]);
        }
        if atlas_w == 0 || atlas_h == 0 || atlas_w > 4096 || atlas_h > 4096 {
            return Self::empty();
        }

        let mut rgba = vec![0u8; (atlas_w as usize) * (atlas_h as usize) * 4];
        let mut sheet_origin: BTreeMap<usize, (u32, u32)> = BTreeMap::new();
        for (slot, &tid) in sheet_list.iter().enumerate() {
            let ox = col_x[slot % cols];
            let oy = row_y[slot / cols];
            sheet_origin.insert(tid, (ox, oy));
            let s = &sheets[&tid];
            for y in 0..s.height {
                let src_row = (y as usize) * (s.width as usize) * 4;
                let dst_row = ((oy + y) as usize * atlas_w as usize + ox as usize) * 4;
                let len = (s.width as usize) * 4;
                rgba[dst_row..dst_row + len].copy_from_slice(&s.rgba[src_row..src_row + len]);
            }
        }

        // 5. Remap every needed sprite into packed atlas UV space (half-texel inset to prevent bleed).
        let mut sprites = vec![None; bank.sprites.len().max(RETAIL_GENERIC_SPRITE_COUNT)];
        let mut loaded_sprite_count = 0usize;
        let inv_w = 1.0 / atlas_w as f32;
        let inv_h = 1.0 / atlas_h as f32;

        for &spr_idx in &needed_sprites {
            let Some(spr) = bank.get_sprite(spr_idx) else {
                continue;
            };
            let tid = spr.tex_id as usize;
            let (Some(&(ox, oy)), Some(sheet)) = (sheet_origin.get(&tid), sheets.get(&tid)) else {
                continue;
            };
            let (raw_uv0, raw_uv1) = spr.uv_bounds();
            let sx0 = (raw_uv0[0].min(raw_uv1[0]) * sheet.width as f32)
                .clamp(0.0, sheet.width as f32);
            let sx1 = (raw_uv0[0].max(raw_uv1[0]) * sheet.width as f32)
                .clamp(0.0, sheet.width as f32);
            let sy0 = (raw_uv0[1].min(raw_uv1[1]) * sheet.height as f32)
                .clamp(0.0, sheet.height as f32);
            let sy1 = (raw_uv0[1].max(raw_uv1[1]) * sheet.height as f32)
                .clamp(0.0, sheet.height as f32);
            let pw = (sx1 - sx0).max(0.0);
            let ph = (sy1 - sy0).max(0.0);
            if pw <= 0.25 || ph <= 0.25 {
                continue;
            }
            let inset_x0 = if pw >= 2.0 { 0.5 } else { 0.0 };
            let inset_x1 = if spr_idx == hud_sprites::CORNER_ARCH_D8
                || spr_idx == hud_sprites::CORNER_SMALL_D9
            {
                1.5
            } else if pw >= 2.0 {
                0.5
            } else {
                0.0
            };
            let inset_y0 = if spr_idx == hud_sprites::CORNER_SMALL_D9 {
                1.5
            } else if ph >= 2.0 {
                0.5
            } else {
                0.0
            };
            let inset_y1 = if spr_idx == hud_sprites::CORNER_ARCH_D8 {
                1.5
            } else if ph >= 2.0 {
                0.5
            } else {
                0.0
            };
            let u0 = (ox as f32 + sx0 + inset_x0) * inv_w;
            let u1 = (ox as f32 + sx1 - inset_x1) * inv_w;
            let v0 = (oy as f32 + sy0 + inset_y0) * inv_h;
            let v1 = (oy as f32 + sy1 - inset_y1) * inv_h;
            sprites[spr_idx] = Some(GenericPackedSprite {
                uv0: [u0, v0],
                uv1: [u1, v1],
                size_px: [pw, ph],
            });
            loaded_sprite_count += 1;
        }

        // 6. Measure exact ink cap-top & cap-height per retail bitmap font so bitmap text aligns
        //    1:1 with `HUD_FONT_CAP_UNIT` and mixes seamlessly with SDF fallback glyphs.
        //    Retail `CPC_View::DrawBitmapText` (`rbr_sse_non4gb:0x00472b50..0x00472b8b`) scales
        //    `GetFontSpacing()` (`0x00470090`: `1.0` Font 0, `2.0` Font 1/3) by `ScaleX`
        //    (`bank_res_w / 640.0` in authored bank pixels).
        let bank_res_w = RetailBitmapFont::bank_res_w_from_filename(&bank_name);
        let mut font_metrics = [RetailBitmapFontMetrics::default(); 3];
        for font in RetailBitmapFont::ALL {
            let mut top_sum = 0.0f32;
            let mut h_sum = 0.0f32;
            let mut cap_samples = 0u32;
            for ch in ['H', 'M', 'A', '0', '8'] {
                if let Some(spr_idx) = font.lookup_sprite(ch)
                    && let Some(packed) = sprites.get(spr_idx).and_then(|s| *s)
                    && let Some((ink_top, ink_bot)) = scan_ink_y_bounds(&rgba, atlas_w, atlas_h, packed)
                {
                    top_sum += ink_top;
                    h_sum += (ink_bot - ink_top).max(1.0);
                    cap_samples += 1;
                }
            }
            let ref_h = font
                .lookup_sprite(font.height_reference_char())
                .and_then(|i| sprites.get(i).and_then(|s| *s))
                .map_or(24.0, |s| s.size_px[1]);
            let space_w = font
                .lookup_sprite(' ')
                .and_then(|i| sprites.get(i).and_then(|s| *s))
                .map_or((ref_h * 0.28).max(4.0), |s| s.size_px[0].max(4.0));
            let mut digit_slot = 0.0f32;
            for d in '0'..='9' {
                if let Some(i) = font.lookup_sprite(d)
                    && let Some(s) = sprites.get(i).and_then(|p| *p)
                {
                    digit_slot = digit_slot.max(s.size_px[0]);
                }
            }
            let (cap_top_px, cap_height_px) = if cap_samples > 0 {
                (top_sum / cap_samples as f32, (h_sum / cap_samples as f32).max(4.0))
            } else {
                (ref_h * 0.15, (ref_h * 0.70).max(4.0))
            };
            let has_core = ['0', '9', 'A', 'Z']
                .iter()
                .all(|&c| font.lookup_sprite(c).and_then(|i| sprites.get(i).and_then(|p| *p)).is_some());
            font_metrics[font as usize] = RetailBitmapFontMetrics {
                cap_top_px,
                cap_height_px,
                line_height_px: ref_h.max(cap_height_px),
                space_width_px: space_w,
                digit_slot_px: if digit_slot > 0.5 { digit_slot } else { cap_height_px * 0.55 },
                letter_spacing_px: font.letter_spacing_bank_px(bank_res_w),
                available: has_core,
            };
        }

        // Consider the atlas available if the core Digidash sprites loaded.
        let dash_ready = sprites
            .get(hud_sprites::GEAR_BACKLIGHT)
            .and_then(|s| *s)
            .is_some()
            && sprites
                .get(hud_sprites::DIGIT_0)
                .and_then(|s| *s)
                .is_some();

        Self {
            width: atlas_w,
            height: atlas_h,
            rgba,
            available: dash_ready,
            bank_name,
            loaded_sprite_count,
            sprites,
            font_metrics,
        }
    }

    /// Returns the packed sprite entry for retail sprite index `idx`, if loaded.
    #[must_use]
    pub fn sprite(&self, idx: usize) -> Option<GenericPackedSprite> {
        self.sprites.get(idx).and_then(|s| *s)
    }

    /// Returns vertical & advance metrics for `font`.
    #[must_use]
    pub fn font_metrics(&self, font: RetailBitmapFont) -> RetailBitmapFontMetrics {
        self.font_metrics[font as usize]
    }

    /// Returns the packed bitmap glyph for `(font, ch)` if `font` is loaded and maps `ch`.
    #[must_use]
    pub fn glyph(&self, font: RetailBitmapFont, ch: char) -> Option<GenericPackedSprite> {
        if !self.font_metrics[font as usize].available {
            return None;
        }
        let idx = font.lookup_sprite(ch)?;
        self.sprite(idx)
    }

    /// Computes the scale factor converting source pixels of `font` into screen pixels at
    /// `px_scale` so uppercase cap height equals `HUD_FONT_CAP_UNIT * effective_text_scale(px_scale)`.
    #[must_use]
    pub fn bitmap_font_px_ratio(&self, font: RetailBitmapFont, px_scale: f32) -> f32 {
        let m = self.font_metrics[font as usize];
        let sc = effective_text_scale(px_scale);
        (HUD_FONT_CAP_UNIT * sc) / m.cap_height_px.max(1.0)
    }

    /// Measures rendered pixel width of `text` using retail bitmap glyphs (with exact SDF fallback
    /// for any unmapped characters), matching [`crate::hud::HudBatch::bitmap_text`].
    #[must_use]
    pub fn measure_bitmap_text(&self, font: RetailBitmapFont, text: &str, px_scale: f32) -> f32 {
        let m = self.font_metrics[font as usize];
        if !m.available {
            return hud_font_atlas().measure_width(text, px_scale);
        }
        let ratio = self.bitmap_font_px_ratio(font, px_scale);
        let sdf = hud_font_atlas();
        let sdf_sc = effective_text_scale(px_scale);
        let spacing = m.letter_spacing_px * ratio;
        let mut total = 0.0f32;
        let mut first = true;
        for ch in text.chars() {
            if !first {
                total += spacing;
            }
            first = false;
            if ch == ' ' {
                total += m.space_width_px * ratio;
            } else if ch == '\t' {
                total += m.space_width_px * ratio * 4.0;
            } else if let Some(g) = self.glyph(font, ch) {
                total += g.size_px[0] * ratio;
            } else {
                total += sdf.char_advance(ch, sdf_sc);
            }
        }
        total
    }
}

/// Scans alpha (`> 40`) inside a packed sprite to find vertical ink bounds `(top_px, bottom_px)`
/// relative to the sprite's top edge.
fn scan_ink_y_bounds(
    rgba: &[u8],
    atlas_w: u32,
    atlas_h: u32,
    spr: GenericPackedSprite,
) -> Option<(f32, f32)> {
    let x0 = (spr.uv0[0] * atlas_w as f32).floor().max(0.0) as u32;
    let x1 = (spr.uv1[0] * atlas_w as f32).ceil().min(atlas_w as f32) as u32;
    let y0 = (spr.uv0[1] * atlas_h as f32).floor().max(0.0) as u32;
    let y1 = (spr.uv1[1] * atlas_h as f32).ceil().min(atlas_h as f32) as u32;
    if x1 <= x0 || y1 <= y0 {
        return None;
    }
    let mut min_y = u32::MAX;
    let mut max_y = 0u32;
    for y in y0..y1 {
        for x in x0..x1 {
            let a = rgba[((y * atlas_w + x) * 4 + 3) as usize];
            if a > 40 {
                min_y = min_y.min(y);
                max_y = max_y.max(y);
            }
        }
    }
    if min_y <= max_y {
        let top = (min_y - y0) as f32;
        let bot = (max_y - y0 + 1) as f32;
        Some((top, bot))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn rbr_game_root() -> Option<PathBuf> {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        p.is_dir().then_some(p)
    }

    #[test]
    fn empty_generic_hud_atlas_is_safe_and_falls_back_to_sdf_metrics() {
        let empty = GenericHudAtlas::load(None);
        assert!(!empty.available);
        assert_eq!((empty.width, empty.height), (1, 1));
        assert!(empty.sprite(hud_sprites::GEAR_BACKLIGHT).is_none());
        assert!(empty.glyph(RetailBitmapFont::LargeFont1, 'A').is_none());
        let w = empty.measure_bitmap_text(RetailBitmapFont::LargeFont1, "01:23.45", 2.0);
        let sdf_w = hud_font_atlas().measure_width("01:23.45", 2.0);
        assert!((w - sdf_w).abs() < 1e-4);
    }

    #[test]
    fn shipped_pc_generic_1280_packs_all_dash_sprites_and_three_bitmap_fonts() {
        let Some(root) = rbr_game_root() else {
            return;
        };
        let atlas = GenericHudAtlas::load(Some(&root));
        assert!(atlas.available, "shipped PC_Generic_1280 atlas must load");
        assert_eq!(atlas.bank_name, "PC_Generic_1280.bnk");
        // All 22 `512×512` sheets (HUD + Fonts 0/1/3 + Tier 4A menu chrome/icons/flags/25 stage screenshots)
        // pack cleanly into a `5×5` grid (`2560×2560`), well below the `4096×4096` cap (`0` extra pipelines).
        assert_eq!((atlas.width, atlas.height), (2560, 2560));
        assert!(atlas.loaded_sprite_count >= 650, "loaded_sprite_count={}", atlas.loaded_sprite_count);

        // Verify Digidash/Minidash/Timer/MenuMap3D + Tier 4A menu sprites exist with non-empty alpha ink.
        for idx in [
            hud_sprites::CORNER_ARCH_D8,
            hud_sprites::CORNER_SMALL_D9,
            hud_sprites::GEAR_BACKLIGHT,
            hud_sprites::GEAR_R,
            hud_sprites::GEAR_N,
            hud_sprites::GEAR_1_TO_6[0],
            hud_sprites::RPM_SEGMENTS[0],
            hud_sprites::RPM_SEGMENTS[12],
            hud_sprites::RPM_SEGMENTS[26],
            hud_sprites::DIGIT_0,
            hud_sprites::TURBO_BAR,
            hud_sprites::WARNING_LAMPS[0],
            hud_sprites::SHIFT_LED,
            hud_sprites::MENU_MAP_SPLIT,
            hud_sprites::STAGE_PROGRESS_MARKER,
            hud_sprites::MENU_MAP_START,
            hud_sprites::MENU_MAP_FINISH,
            hud_sprites::TIMER_STOPWATCH,
            menu_sprites::RBR_LOGO_TOP,
            menu_sprites::RBR_LOGO_BOTTOM,
            menu_sprites::SHADOW_CORNER,
            menu_sprites::ICON_OPTIONS,
            menu_sprites::ICON_MAP3D,
            menu_sprites::ICON_CAR_SETUP,
            menu_sprites::WORLD_MAP,
            menu_sprites::STAGE_SCREENSHOT_FIRST,
            menu_sprites::STAGE_SCREENSHOT_LAST,
        ] {
            let spr = atlas.sprite(idx).unwrap_or_else(|| panic!("missing packed sprite {idx}"));
            assert!(spr.uv0[0] < spr.uv1[0] && spr.uv0[1] < spr.uv1[1]);
            assert!(
                scan_ink_y_bounds(&atlas.rgba, atlas.width, atlas.height, spr).is_some(),
                "sprite {idx} has no visible pixels"
            );
        }
        for idx in menu_sprites::STAGE_SCREENSHOT_FIRST..=menu_sprites::STAGE_SCREENSHOT_LAST {
            let spr = atlas.sprite(idx).unwrap_or_else(|| panic!("missing stage screenshot 0x{idx:03x}"));
            assert!(spr.size_px[0] > 200.0 && spr.size_px[1] > 100.0, "screenshot 0x{idx:03x} size={:?}", spr.size_px);
        }

        // Verify all 3 retail bitmap fonts have valid ink cap metrics, exact `bank_res_w / 640`
        // scaled letter spacing (`T4A-R-5`, `0x00472b50`), and measure non-zero widths.
        assert_eq!(atlas.font_metrics(RetailBitmapFont::SmallFont0).letter_spacing_px, 2.0);
        assert_eq!(atlas.font_metrics(RetailBitmapFont::LargeFont1).letter_spacing_px, 4.0);
        assert_eq!(atlas.font_metrics(RetailBitmapFont::TimerDisplayFont3).letter_spacing_px, 4.0);
        for font in RetailBitmapFont::ALL {
            let m = atlas.font_metrics(font);
            assert!(m.available, "{font:?} must be available");
            assert!(m.cap_height_px >= 8.0 && m.cap_height_px <= 48.0, "{font:?} cap_h={}", m.cap_height_px);
            let w = atlas.measure_bitmap_text(font, "01:23.45 HARWOOD", 2.0);
            assert!(w > 40.0, "{font:?} measured width too small: {w}");
        }

        // Also verify smaller resolution bank (`PC_Generic_640.bnk`) packs all 8 sheets cleanly into `1536×1536`
        // and uses unscaled `1.0` / `2.0` bank-pixel letter spacing (`640 / 640 = 1.0`).
        let atlas_640 = GenericHudAtlas::load_from_bnk(&root.join("Generic"), "PC_Generic_640.bnk");
        assert!(atlas_640.available);
        assert_eq!((atlas_640.width, atlas_640.height), (1536, 1536));
        assert_eq!(atlas_640.font_metrics(RetailBitmapFont::SmallFont0).letter_spacing_px, 1.0);
        assert_eq!(atlas_640.font_metrics(RetailBitmapFont::LargeFont1).letter_spacing_px, 2.0);
        assert_eq!(atlas_640.font_metrics(RetailBitmapFont::TimerDisplayFont3).letter_spacing_px, 2.0);
    }
}
