//! Native `Plugins/RBRCountdown/` start-light overlay loader and exact `RBRCountdown.dll`
//! placement/dot-bar math (`RBRCountdown.dll!0x1000d8d0..0x1000daca`, `0x1000c970..0x1000cbd7`).
//!
//! Decodes `Plugins/RBRCountdown/RBRCountdown.ini` (UTF-8 BOM-safe) and packs the shipped
//! `countdown_0000_0.png..countdown_0005_5.png` digits (downsampled to `256×256` Lanczos3) plus
//! `countdown_dot.png` (`32×32`) into one persistent `1024×512` `Rgba8UnormSrgb` GPU atlas so
//! `HudRenderer` draws start lights on its existing pipeline with `0` extra render pipelines.
//!
//! Provenance: RBRCountdown.dll!0x10003520, RBRCountdown.dll!0x1000cc00..0x1000d069, RBRCountdown.dll!0x1000c970..0x1000cbf0, RBRCountdown.dll!0x1000d8d0..0x1000daf8

use std::fs;
use std::path::{Path, PathBuf};

use image::imageops::FilterType;

/// Fixed GPU atlas width in texels (`4` cells of `256 px`).
pub const COUNTDOWN_ATLAS_WIDTH: u32 = 1024;
/// Fixed GPU atlas height in texels (`2` rows of `256 px`).
pub const COUNTDOWN_ATLAS_HEIGHT: u32 = 512;
/// Per-digit atlas cell size in texels.
pub const COUNTDOWN_CELL_SIZE: u32 = 256;
/// Native shipped `countdown_dot.png` size in texels placed at the top-left of cell 6 `(512, 256)`.
pub const COUNTDOWN_DOT_TEX_SIZE: u32 = 32;
/// Minimum sanitized `Scale` setting from `RBRCountdown.ini`.
pub const COUNTDOWN_SCALE_MIN: f32 = 0.25;
/// Maximum sanitized `Scale` setting from `RBRCountdown.ini`.
pub const COUNTDOWN_SCALE_MAX: f32 = 3.0;

/// Parsed settings from `Plugins/RBRCountdown/RBRCountdown.ini`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RbrCountdownConfig {
    pub centered: bool,
    pub x_offset: i32,
    pub y_offset: i32,
    pub scale: f32,
}

impl Default for RbrCountdownConfig {
    fn default() -> Self {
        Self {
            centered: true,
            x_offset: 0,
            y_offset: 0,
            scale: 1.0,
        }
    }
}

impl RbrCountdownConfig {
    /// Parses `RBRCountdown.ini` text (stripping any leading UTF-8 BOM `\u{feff}` and handling CRLF).
    #[must_use]
    pub fn parse_ini(text: &str) -> Self {
        let mut cfg = Self::default();
        let mut in_settings = true;
        let clean = text.strip_prefix('\u{feff}').unwrap_or(text);
        for raw_line in clean.lines() {
            let line = raw_line.trim();
            if line.is_empty() || line.starts_with(';') || line.starts_with('#') {
                continue;
            }
            if line.starts_with('[') && line.ends_with(']') {
                let sec = line[1..line.len() - 1].trim();
                in_settings = sec.eq_ignore_ascii_case("Settings");
                continue;
            }
            if !in_settings {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else {
                continue;
            };
            let key = k.trim();
            let val = v.trim();
            if key.eq_ignore_ascii_case("Centered") {
                if val.eq_ignore_ascii_case("true") || val == "1" {
                    cfg.centered = true;
                } else if val.eq_ignore_ascii_case("false") || val == "0" {
                    cfg.centered = false;
                }
            } else if key.eq_ignore_ascii_case("XOffset") {
                if let Ok(px) = val.parse::<i32>() {
                    cfg.x_offset = px;
                }
            } else if key.eq_ignore_ascii_case("YOffset") {
                if let Ok(px) = val.parse::<i32>() {
                    cfg.y_offset = px;
                }
            } else if key.eq_ignore_ascii_case("Scale")
                && let Ok(s) = val.parse::<f32>()
            {
                cfg.scale = sanitize_countdown_scale(s);
            }
        }
        cfg
    }

    /// Loads `Plugins/RBRCountdown/RBRCountdown.ini` under `game_root`, falling back to defaults.
    #[must_use]
    pub fn load(game_root: Option<&Path>) -> Self {
        let Some(root) = game_root else {
            return Self::default();
        };
        let Some(dir) = resolve_countdown_dir(root) else {
            return Self::default();
        };
        let Some(path) = find_file_ci(&dir, "RBRCountdown.ini") else {
            return Self::default();
        };
        match fs::read_to_string(path) {
            Ok(txt) => Self::parse_ini(&txt),
            Err(_) => Self::default(),
        }
    }
}

/// Clamps user-supplied `RBRCountdown.ini` `Scale` to safe finite bounds (`0.25..=3.0`).
#[must_use]
pub fn sanitize_countdown_scale(scale: f32) -> f32 {
    if scale.is_finite() && scale > 0.0 {
        scale.clamp(COUNTDOWN_SCALE_MIN, COUNTDOWN_SCALE_MAX)
    } else {
        1.0
    }
}

/// CPU-side `1024×512` `RGBA8` sRGB atlas backing `Plugins/RBRCountdown/` digit and dot sprites.
#[derive(Debug, Clone)]
pub struct HudCountdownAtlas {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    /// `true` iff all 6 digit PNGs (`0..=5`) and `countdown_dot.png` were loaded cleanly.
    pub available: bool,
    pub config: RbrCountdownConfig,
}

impl HudCountdownAtlas {
    /// Returns an empty transparent `1024×512` fallback atlas (`available == false`).
    #[must_use]
    pub fn empty(config: RbrCountdownConfig) -> Self {
        Self {
            width: COUNTDOWN_ATLAS_WIDTH,
            height: COUNTDOWN_ATLAS_HEIGHT,
            rgba: vec![0u8; (COUNTDOWN_ATLAS_WIDTH * COUNTDOWN_ATLAS_HEIGHT * 4) as usize],
            available: false,
            config,
        }
    }

    /// Loads `Plugins/RBRCountdown/` sprites and INI settings from `game_root`.
    /// When the plugin assets are absent, returns an empty transparent atlas with `available = false`
    /// so `HudRenderer` falls back cleanly to its built-in text start banner.
    #[must_use]
    pub fn load(game_root: Option<&Path>) -> Self {
        let config = RbrCountdownConfig::load(game_root);
        let Some(root) = game_root else {
            return Self::empty(config);
        };
        let Some(dir) = resolve_countdown_dir(root) else {
            return Self::empty(config);
        };

        let mut rgba = vec![0u8; (COUNTDOWN_ATLAS_WIDTH * COUNTDOWN_ATLAS_HEIGHT * 4) as usize];
        let digit_files = [
            "countdown_0000_0.png",
            "countdown_0001_1.png",
            "countdown_0002_2.png",
            "countdown_0003_3.png",
            "countdown_0004_4.png",
            "countdown_0005_5.png",
        ];

        for (idx, fname) in digit_files.iter().enumerate() {
            let Some(path) = find_file_ci(&dir, fname) else {
                return Self::empty(config);
            };
            let Ok(bytes) = fs::read(path) else {
                return Self::empty(config);
            };
            let Ok(img) = image::load_from_memory(&bytes) else {
                return Self::empty(config);
            };
            let resized = image::imageops::resize(
                &img.to_rgba8(),
                COUNTDOWN_CELL_SIZE,
                COUNTDOWN_CELL_SIZE,
                FilterType::Lanczos3,
            );
            let cell_x = ((idx % 4) as u32) * COUNTDOWN_CELL_SIZE;
            let cell_y = ((idx / 4) as u32) * COUNTDOWN_CELL_SIZE;
            blit_rgba(&mut rgba, COUNTDOWN_ATLAS_WIDTH, cell_x, cell_y, &resized);
        }

        // Load `countdown_dot.png` into cell 6 (`x = 512, y = 256`, `32×32`).
        let Some(dot_path) = find_file_ci(&dir, "countdown_dot.png") else {
            return Self::empty(config);
        };
        let Ok(dot_bytes) = fs::read(dot_path) else {
            return Self::empty(config);
        };
        let Ok(dot_img) = image::load_from_memory(&dot_bytes) else {
            return Self::empty(config);
        };
        let dot_rgba = if dot_img.width() == COUNTDOWN_DOT_TEX_SIZE
            && dot_img.height() == COUNTDOWN_DOT_TEX_SIZE
        {
            dot_img.to_rgba8()
        } else {
            image::imageops::resize(
                &dot_img.to_rgba8(),
                COUNTDOWN_DOT_TEX_SIZE,
                COUNTDOWN_DOT_TEX_SIZE,
                FilterType::Lanczos3,
            )
        };
        blit_rgba(
            &mut rgba,
            COUNTDOWN_ATLAS_WIDTH,
            2 * COUNTDOWN_CELL_SIZE,
            COUNTDOWN_CELL_SIZE,
            &dot_rgba,
        );

        Self {
            width: COUNTDOWN_ATLAS_WIDTH,
            height: COUNTDOWN_ATLAS_HEIGHT,
            rgba,
            available: true,
            config,
        }
    }
}

/// UV rectangle `[u0, v0, u1, v1]` in the `1024×512` countdown atlas for digit `0 ("GO")..=5`.
#[must_use]
pub fn countdown_digit_uv(digit_idx: u8) -> [f32; 4] {
    let idx = u32::from(digit_idx.min(5));
    let cx = (idx % 4) * COUNTDOWN_CELL_SIZE;
    let cy = (idx / 4) * COUNTDOWN_CELL_SIZE;
    let w = COUNTDOWN_ATLAS_WIDTH as f32;
    let h = COUNTDOWN_ATLAS_HEIGHT as f32;
    let pad = 0.5;
    [
        (cx as f32 + pad) / w,
        (cy as f32 + pad) / h,
        ((cx + COUNTDOWN_CELL_SIZE) as f32 - pad) / w,
        ((cy + COUNTDOWN_CELL_SIZE) as f32 - pad) / h,
    ]
}

/// UV rectangle `[u0, v0, u1, v1]` in the `1024×512` countdown atlas for `countdown_dot.png`.
#[must_use]
pub fn countdown_dot_uv() -> [f32; 4] {
    let cx = 2 * COUNTDOWN_CELL_SIZE;
    let cy = COUNTDOWN_CELL_SIZE;
    let w = COUNTDOWN_ATLAS_WIDTH as f32;
    let h = COUNTDOWN_ATLAS_HEIGHT as f32;
    let pad = 0.5;
    [
        (cx as f32 + pad) / w,
        (cy as f32 + pad) / h,
        ((cx + COUNTDOWN_DOT_TEX_SIZE) as f32 - pad) / w,
        ((cy + COUNTDOWN_DOT_TEX_SIZE) as f32 - pad) / h,
    ]
}

/// Resolved per-frame screen-space layout for the `Plugins/RBRCountdown/` overlay.
#[derive(Debug, Clone, PartialEq)]
pub struct CountdownLayout {
    /// Active sprite index: `0` = `"GO"`, `1..=5` = digits `"1".."5"`.
    pub digit_idx: u8,
    /// `pair_count` (`0..=9`, yielding `0` or `2 * pair_count - 1` distinct symmetric dots).
    pub pair_count: u8,
    /// Screen-space digit quad `[x, y, w, h]` in pixels.
    pub digit_rect: [f32; 4],
    /// Screen-space sub-second progress dot quads `[x, y, w, h]` in pixels (`0..=17`).
    pub dot_rects: Vec<[f32; 4]>,
    /// Top pixel Y of the visible glyph ink (`y = 637..1021` of the `1024×1024` sprite).
    pub visible_glyph_top: f32,
    /// Bottom pixel Y of the entire overlay (dot row when dots present, else digit bottom).
    pub bottom_y: f32,
}

/// Evaluates the exact `RBRCountdown.dll` state machine (`rem ∈ [-1.0, 5.0]`), digit index,
/// symmetric shrinking sub-second dot bar, and viewport-safe `360p..4K` placement clamping.
///
/// Returns `None` when `rem` is outside `[-1.0, 5.0]` or non-finite.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn compute_countdown_layout(
    remaining_s: f32,
    config: RbrCountdownConfig,
    sw: f32,
    sh: f32,
    base_s: f32,
    hud_scale: f32,
    min_top_y: f32,
) -> Option<CountdownLayout> {
    if !remaining_s.is_finite() || !(-1.0..=5.0).contains(&remaining_s) {
        return None;
    }
    let digit_idx = (remaining_s.ceil() as i32).clamp(0, 5) as u8;
    // Exact `RBRCountdown.dll!0x1000c970..0x1000cbd7` dot count: 0 dots during "GO" (`rem < 0`),
    // otherwise `floor(abs(rem - floor(rem)) * 10)` -> 9 down to 0 over each second.
    let pair_count = if remaining_s < 0.0 {
        0u8
    } else {
        (((remaining_s - remaining_s.floor()).abs() * 10.0).floor() as i32).clamp(0, 9) as u8
    };

    // Exact 4:3 UI width reference (`0x1000cee4..0x1000cfc9`: `ui_w / 1440.0 * ini.scale`).
    let ui_w = sw.min(sh * (4.0 / 3.0));
    let safe_hud_scale = if hud_scale.is_finite() && hud_scale > 0.0 {
        hud_scale.clamp(0.5, 2.0)
    } else {
        1.0
    };
    let mut eff_s = (ui_w / 1440.0) * sanitize_countdown_scale(config.scale) * safe_hud_scale;
    // Ensure maximum 17-dot width (`432 * eff_s`) fits cleanly inside `[12*base_s, sw - 12*base_s]`
    // even at 640×360 with oversized HUD scales.
    let max_span_w = (sw - 24.0 * base_s).max(64.0);
    if 432.0 * eff_s > max_span_w {
        eff_s = max_span_w / 432.0;
    }

    let digit_size = (eff_s * 256.0).round().max(16.0);
    let dot_size = (eff_s * 16.0).round().max(3.0);
    let dot_gap = (eff_s * 10.0).round().max(2.0);
    let step = dot_size + dot_gap;
    let dot_offset_y = (eff_s * 50.0).round();

    let (anchor_x, anchor_y) = if config.centered {
        (sw * 0.5, sh * 0.5)
    } else {
        (0.0, 0.0)
    };
    let mut cx = anchor_x + config.x_offset as f32;
    let mut cy = anchor_y + config.y_offset as f32 + (eff_s * 48.5);

    // Visible glyph ink spans rows `637..1021` of `1024` (`~37.8%` from bottom of the quad).
    const VISIBLE_GLYPH_FRAC: f32 = 1.0 - (637.0 / 1024.0);
    if config.centered {
        let min_cy = min_top_y + VISIBLE_GLYPH_FRAC * digit_size;
        let max_cy = (sh - 12.0 * base_s - dot_offset_y - dot_size).max(min_cy);
        cy = cy.clamp(min_cy, max_cy);

        let half_row_w = if pair_count > 0 {
            f32::from(pair_count - 1) * step + dot_size * 0.5
        } else {
            digit_size * 0.5
        };
        let min_cx = (12.0 * base_s + half_row_w).min(sw * 0.5);
        let max_cx = (sw - 12.0 * base_s - half_row_w).max(sw * 0.5);
        cx = cx.clamp(min_cx, max_cx);
    }

    let digit_x = cx - digit_size * 0.5;
    let digit_y = cy - digit_size;
    let visible_glyph_top = digit_y + (1.0 - VISIBLE_GLYPH_FRAC) * digit_size;

    let mut dot_rects = Vec::new();
    let dot_y = cy + dot_offset_y;
    if pair_count > 0 {
        let max_k = i32::from(pair_count - 1);
        dot_rects.reserve((2 * max_k + 1) as usize);
        for k in -max_k..=max_k {
            let dx = cx - dot_size * 0.5 + (k as f32) * step;
            dot_rects.push([dx, dot_y, dot_size, dot_size]);
        }
    }
    let bottom_y = if dot_rects.is_empty() {
        cy
    } else {
        dot_y + dot_size
    };

    Some(CountdownLayout {
        digit_idx,
        pair_count,
        digit_rect: [digit_x, digit_y, digit_size, digit_size],
        dot_rects,
        visible_glyph_top,
        bottom_y,
    })
}

fn blit_rgba(
    dst: &mut [u8],
    dst_w: u32,
    dst_x: u32,
    dst_y: u32,
    src: &image::RgbaImage,
) {
    let sw = src.width();
    let sh = src.height();
    let raw = src.as_raw();
    for y in 0..sh {
        let src_row = (y * sw * 4) as usize;
        let dst_row = (((dst_y + y) * dst_w + dst_x) * 4) as usize;
        let len = (sw * 4) as usize;
        dst[dst_row..dst_row + len].copy_from_slice(&raw[src_row..src_row + len]);
    }
}

fn resolve_countdown_dir(root: &Path) -> Option<PathBuf> {
    let direct = root.join("Plugins").join("RBRCountdown");
    if direct.is_dir() {
        return Some(direct);
    }
    let plugins = find_dir_ci(root, "Plugins")?;
    find_dir_ci(&plugins, "RBRCountdown")
}

fn find_dir_ci(parent: &Path, name: &str) -> Option<PathBuf> {
    let direct = parent.join(name);
    if direct.is_dir() {
        return Some(direct);
    }
    let rd = fs::read_dir(parent).ok()?;
    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_dir()
            && p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.eq_ignore_ascii_case(name))
        {
            return Some(p);
        }
    }
    None
}

fn find_file_ci(parent: &Path, name: &str) -> Option<PathBuf> {
    let direct = parent.join(name);
    if direct.is_file() {
        return Some(direct);
    }
    let rd = fs::read_dir(parent).ok()?;
    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_file()
            && p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.eq_ignore_ascii_case(name))
        {
            return Some(p);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn game_root() -> Option<PathBuf> {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        p.is_dir().then_some(p)
    }

    #[test]
    fn parses_bom_ini_and_sanitizes_values() {
        let bom_ini = "\u{feff}[Settings]\r\nCentered = True\r\nXOffset = 0\r\nYOffset = 0\r\nScale = 1.0\r\n";
        let cfg = RbrCountdownConfig::parse_ini(bom_ini);
        assert_eq!(cfg, RbrCountdownConfig::default());

        let custom = "[settings]\ncentered = false\nxoffset = 120\nyoffset = -40\nscale = 1.5\n";
        let cfg2 = RbrCountdownConfig::parse_ini(custom);
        assert!(!cfg2.centered);
        assert_eq!(cfg2.x_offset, 120);
        assert_eq!(cfg2.y_offset, -40);
        assert!((cfg2.scale - 1.5).abs() < 1e-6);

        let bad_scale = "[Settings]\nScale = NaN\n";
        assert!((RbrCountdownConfig::parse_ini(bad_scale).scale - 1.0).abs() < 1e-6);
        assert!((sanitize_countdown_scale(f32::INFINITY) - 1.0).abs() < 1e-6);
        assert!((sanitize_countdown_scale(-2.0) - 1.0).abs() < 1e-6);
        assert!((sanitize_countdown_scale(0.05) - COUNTDOWN_SCALE_MIN).abs() < 1e-6);
        assert!((sanitize_countdown_scale(9.0) - COUNTDOWN_SCALE_MAX).abs() < 1e-6);

        if let Some(root) = game_root() {
            let loaded = RbrCountdownConfig::load(Some(&root));
            assert_eq!(loaded, RbrCountdownConfig::default());
        }
    }

    #[test]
    fn state_machine_matches_rbr_countdown_dll_digit_and_dot_counts() {
        let cfg = RbrCountdownConfig::default();
        let eval = |rem: f32| compute_countdown_layout(rem, cfg, 1920.0, 1080.0, 1.5, 1.0, 40.0);

        assert!(eval(5.01).is_none());
        assert!(eval(-1.01).is_none());
        assert!(eval(f32::NAN).is_none());

        let l50 = eval(5.0).unwrap();
        assert_eq!((l50.digit_idx, l50.pair_count, l50.dot_rects.len()), (5, 0, 0));

        let l495 = eval(4.95).unwrap();
        assert_eq!((l495.digit_idx, l495.pair_count, l495.dot_rects.len()), (5, 9, 17));

        let l405 = eval(4.05).unwrap();
        assert_eq!((l405.digit_idx, l405.pair_count, l405.dot_rects.len()), (5, 0, 0));

        let l355 = eval(3.55).unwrap();
        assert_eq!((l355.digit_idx, l355.pair_count, l355.dot_rects.len()), (4, 5, 9));

        let l099 = eval(0.99).unwrap();
        assert_eq!((l099.digit_idx, l099.pair_count, l099.dot_rects.len()), (1, 9, 17));

        let l00 = eval(0.0).unwrap();
        assert_eq!((l00.digit_idx, l00.pair_count, l00.dot_rects.len()), (0, 0, 0));

        let lneg = eval(-0.5).unwrap();
        assert_eq!((lneg.digit_idx, lneg.pair_count, lneg.dot_rects.len()), (0, 0, 0));
    }

    #[test]
    fn layout_clears_mirror_pacenote_and_viewport_bounds_from_360p_to_4k() {
        let cfg = RbrCountdownConfig::default();
        let viewports = [
            (640.0f32, 360.0f32),
            (1280.0, 720.0),
            (1920.0, 1080.0),
            (2560.0, 1440.0),
            (3840.0, 2160.0),
        ];
        for (sw, sh) in viewports {
            let base_s = (sw / 1280.0).min(sh / 720.0).clamp(0.5, 2.6);
            // Worst-case top obstacle height (virtual mirror + pacenote card).
            let min_top_y = (sh * 0.24).max(110.0 * base_s);
            for hud_scale in [0.75f32, 1.0, 1.35] {
                let lay = compute_countdown_layout(4.95, cfg, sw, sh, base_s, hud_scale, min_top_y)
                    .expect("active layout");
                assert!(
                    lay.visible_glyph_top >= min_top_y - 0.5,
                    "{sw}x{sh} scale={hud_scale}: glyph top {} < min_top_y {min_top_y}",
                    lay.visible_glyph_top
                );
                assert!(
                    lay.bottom_y <= sh - 11.5 * base_s,
                    "{sw}x{sh} scale={hud_scale}: bottom {} > {}",
                    lay.bottom_y,
                    sh - 12.0 * base_s
                );
                for r in &lay.dot_rects {
                    assert!(
                        r[0] >= 0.0 && r[0] + r[2] <= sw + 0.5,
                        "{sw}x{sh} scale={hud_scale}: dot rect {r:?} out of [0, {sw}]"
                    );
                }
            }
        }
    }

    #[test]
    fn loads_shipped_rbr_countdown_pngs_into_atlas() {
        let Some(root) = game_root() else {
            return;
        };
        let atlas = HudCountdownAtlas::load(Some(&root));
        assert!(atlas.available, "shipped Plugins/RBRCountdown/ assets must load");
        assert_eq!(atlas.width, COUNTDOWN_ATLAS_WIDTH);
        assert_eq!(atlas.height, COUNTDOWN_ATLAS_HEIGHT);
        assert_eq!(
            atlas.rgba.len(),
            (COUNTDOWN_ATLAS_WIDTH * COUNTDOWN_ATLAS_HEIGHT * 4) as usize
        );
        // Verify each of the 6 digit cells and dot cell contain non-transparent ink pixels.
        for idx in 0..6u32 {
            let cx = (idx % 4) * COUNTDOWN_CELL_SIZE;
            let cy = (idx / 4) * COUNTDOWN_CELL_SIZE;
            let mut opaque = 0usize;
            for y in cy..cy + COUNTDOWN_CELL_SIZE {
                for x in cx..cx + COUNTDOWN_CELL_SIZE {
                    let a = atlas.rgba[((y * COUNTDOWN_ATLAS_WIDTH + x) * 4 + 3) as usize];
                    if a > 128 {
                        opaque += 1;
                    }
                }
            }
            assert!(opaque > 500, "digit cell {idx} should contain visible glyph ink (got {opaque})");
        }
        let mut dot_opaque = 0usize;
        for y in COUNTDOWN_CELL_SIZE..COUNTDOWN_CELL_SIZE + COUNTDOWN_DOT_TEX_SIZE {
            for x in 2 * COUNTDOWN_CELL_SIZE..2 * COUNTDOWN_CELL_SIZE + COUNTDOWN_DOT_TEX_SIZE {
                let a = atlas.rgba[((y * COUNTDOWN_ATLAS_WIDTH + x) * 4 + 3) as usize];
                if a > 128 {
                    dot_opaque += 1;
                }
            }
        }
        assert!(dot_opaque > 200, "dot cell should contain visible square ink (got {dot_opaque})");
    }
}
