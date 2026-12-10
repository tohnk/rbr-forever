//! Graphical pacenote corner & hazard icon atlas (`512×512` `Rgba8UnormSrgb`, `4×4` grid of
//! `128×128` padded cells) for the 2D rally HUD.
//!
//! When `game_root` contains RBR/RSF's shipped `Generic/PC_Generic_{1280,1024,800,640}.bnk` +
//! `Generic/PC_*_01.dds` (sprites `1278..=1292`, plus checkered flag `pc_1280_05.dds` `spr[1226]`),
//! loads the authentic color-coded RSF pacenote icons directly. Whenever `game_root` is absent or
//! missing those files, synthesizes crisp 4×-supersampled analytic-SDF fallback icons into the
//! exact same `4×4` atlas layout.
//!
//! Provenance: rbr_sse_non4gb:0x005721c0, rbr_sse_non4gb:0x00574090, rbr_sse_non4gb:0x004b5540, rbr_sse_non4gb:0x004b5760, pacenote_dll:0x1002db3e, pacenote_dll:0x10041480

use std::fs;
use std::path::Path;

use rbr_formats::dds::DdsImage;
use rbr_formats::pacenote::flags as pn_flags;

use crate::hud::{HudNoteDirection, HudNoteSeverity};

/// Dimension in pixels of the `4×4` `Rgba8UnormSrgb` pacenote icon atlas.
pub const ICON_ATLAS_SIZE: u32 = 512;
const ICON_GRID: u32 = 4;
const ICON_CELL_SIZE: u32 = ICON_ATLAS_SIZE / ICON_GRID; // 128
const ICON_CELL_PAD: u32 = 4;

/// 16 graphical pacenote icon types mapped 1-to-1 onto the `4×4` `HudIconAtlas` grid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum HudPacenoteIcon {
    Hairpin = 0,
    Square90 = 1,
    Corner3Tight = 2,
    Corner4Medium = 3,
    Corner5Fast = 4,
    Corner6Easy = 5,
    Flat = 6,
    Straight = 7,
    Twisty = 8,
    Narrows = 9,
    Wideout = 10,
    Crest = 11,
    Bridge = 12,
    Caution = 13,
    WaterSplash = 14,
    Finish = 15,
}

impl HudPacenoteIcon {
    pub const ALL: [Self; 16] = [
        Self::Hairpin,
        Self::Square90,
        Self::Corner3Tight,
        Self::Corner4Medium,
        Self::Corner5Fast,
        Self::Corner6Easy,
        Self::Flat,
        Self::Straight,
        Self::Twisty,
        Self::Narrows,
        Self::Wideout,
        Self::Crest,
        Self::Bridge,
        Self::Caution,
        Self::WaterSplash,
        Self::Finish,
    ];

    /// Cell index in `0..16` inside the `4×4` icon atlas.
    #[must_use]
    pub const fn cell_index(self) -> u32 {
        self as u32
    }

    /// Returns `true` for directional corner curves whose Left icon is a horizontal UV mirror of
    /// the stored Right curve (`PC_*_01.dds` sprites `1281`, `1283..=1288`, `1290`).
    #[must_use]
    pub const fn is_mirrorable_corner(self) -> bool {
        matches!(
            self,
            Self::Hairpin
                | Self::Square90
                | Self::Corner3Tight
                | Self::Corner4Medium
                | Self::Corner5Fast
                | Self::Corner6Easy
                | Self::Flat
                | Self::Twisty
        )
    }

    /// Returns atlas UV bounds `(uv0, uv1)` for this icon cell, swapping `u0 <-> u1` when
    /// `flip_horizontal` is true so Left corners mirror Right corners cleanly.
    #[must_use]
    pub fn cell_uvs(self, flip_horizontal: bool) -> ([f32; 2], [f32; 2]) {
        let idx = self.cell_index();
        let col = idx % ICON_GRID;
        let row = idx / ICON_GRID;
        let inv = 1.0 / ICON_ATLAS_SIZE as f32;
        let pad = ICON_CELL_PAD as f32;
        let x0 = (col * ICON_CELL_SIZE) as f32 + pad;
        let y0 = (row * ICON_CELL_SIZE) as f32 + pad;
        let x1 = ((col + 1) * ICON_CELL_SIZE) as f32 - pad;
        let y1 = ((row + 1) * ICON_CELL_SIZE) as f32 - pad;
        let (u0, u1) = if flip_horizontal {
            (x1 * inv, x0 * inv)
        } else {
            (x0 * inv, x1 * inv)
        };
        ([u0, y0 * inv], [u1, y1 * inv])
    }

    /// Infers the best graphical pacenote icon from RBR/RSF `note_id`, `short_code`, `label`,
    /// `severity`, and `direction`.
    #[must_use]
    pub fn infer(
        note_id: Option<u32>,
        short_code: &str,
        label: &str,
        severity: HudNoteSeverity,
        direction: HudNoteDirection,
    ) -> Self {
        if let Some(id) = note_id {
            match id {
                0 | 11 | 102 | 112 => return Self::Hairpin,
                1 | 10 => return Self::Square90,
                2 | 9 => return Self::Corner3Tight,
                3 | 8 => return Self::Corner4Medium,
                4 | 7 => return Self::Corner5Fast,
                5 | 6 => return Self::Corner6Easy,
                12 | 378 | 392 | 393 => return Self::Twisty,
                14 | 255 | 266 => return Self::Narrows,
                15 | 256 | 267 => return Self::Wideout,
                16 | 19 | 20 | 292 | 300 | 340 => return Self::Crest,
                17 | 388 => return Self::WaterSplash,
                18 | 32 | 303 | 304 => return Self::Caution,
                22 => return Self::Finish,
                25 | 26 => return Self::Flat,
                27 | 200 => return Self::Bridge,
                28..=31 => return Self::Straight,
                _ => {}
            }
        }

        let sc = short_code.to_ascii_uppercase();
        let lbl = label.to_ascii_uppercase();
        if lbl.contains("FINISH") || sc == "FIN" {
            return Self::Finish;
        }
        if lbl.contains("WATER") || lbl.contains("SPLASH") || lbl.contains("FORD") || sc == "WTR" {
            return Self::WaterSplash;
        }
        if lbl.contains("BRIDGE") || sc == "BRG" {
            return Self::Bridge;
        }
        if lbl.contains("CAUTION") || lbl.contains("CARE") || lbl.contains("DANGER") || sc == "!!" {
            return Self::Caution;
        }
        if lbl.contains("CREST") || lbl.contains("JUMP") || lbl.contains("BUMP") || sc == "JMP" || sc == "CRS" {
            return Self::Crest;
        }
        if lbl.contains("NARROW") || sc == "NRW" {
            return Self::Narrows;
        }
        if lbl.contains("WIDEOUT") || lbl.contains("OPENS") || lbl.contains("WIDEN") {
            return Self::Wideout;
        }
        if lbl.contains("TWISTY") || lbl.contains("CHICANE") || sc == "TW" || sc == "CH" {
            return Self::Twisty;
        }
        if lbl.contains("HAIRPIN") || sc.contains("HP") || sc == "1L" || sc == "1R" || sc == "L1" || sc == "R1" {
            return Self::Hairpin;
        }
        if lbl.contains("90") || lbl.contains("SQUARE") || sc.contains("90") || sc == "2L" || sc == "2R" || sc == "L2" || sc == "R2" {
            return Self::Square90;
        }
        if lbl.contains("K LEFT") || lbl.contains("K RIGHT") || lbl.contains("THREE") || sc == "KL" || sc == "KR" || sc == "3L" || sc == "3R" || sc == "L3" || sc == "R3" {
            return Self::Corner3Tight;
        }
        if lbl.contains("MEDIUM") || lbl.contains("FOUR") || sc == "ML" || sc == "MR" || sc == "4L" || sc == "4R" || sc == "L4" || sc == "R4" {
            return Self::Corner4Medium;
        }
        if lbl.contains("FAST") || lbl.contains("FIVE") || sc == "FL" || sc == "FR" || sc == "5L" || sc == "5R" || sc == "L5" || sc == "R5" {
            return Self::Corner5Fast;
        }
        if lbl.contains("EASY") || lbl.contains("SIX") || sc == "EL" || sc == "ER" || sc == "6L" || sc == "6R" || sc == "L6" || sc == "R6" {
            return Self::Corner6Easy;
        }
        if lbl.contains("FLAT") || sc == "FLT" || sc == "FLR" || sc == "FLL" {
            return Self::Flat;
        }
        if matches!(direction, HudNoteDirection::Straight) || lbl.contains("KEEP") || lbl.contains("STRAIGHT") {
            return Self::Straight;
        }
        match severity {
            HudNoteSeverity::HairpinOrTight => Self::Square90,
            HudNoteSeverity::Medium => Self::Corner4Medium,
            HudNoteSeverity::Fast => Self::Corner5Fast,
            HudNoteSeverity::Hazard => Self::Caution,
            HudNoteSeverity::Info => Self::Straight,
        }
    }
}

/// Decoded RBR `.dls` pacenote modifier flags surfaced as compact HUD pills.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HudPacenoteModifiers {
    pub long: bool,
    pub tightens: bool,
    pub tightens_bad: bool,
    pub narrows: bool,
    pub widens: bool,
    pub dont_cut: bool,
    pub cut: bool,
    pub maybe: bool,
}

impl HudPacenoteModifiers {
    /// Converts raw RBR `.dls` pacenote trigger bitflags (`rbr_formats::pacenote::flags::*`).
    #[must_use]
    pub const fn from_dls_flags(bits: u32) -> Self {
        let tightens_bad = (bits & pn_flags::TIGHTENS_BAD) != 0;
        let tightens = !tightens_bad && (bits & pn_flags::TIGHTENS) != 0;
        let narrows = (bits & pn_flags::NARROWS) != 0;
        let widens = !narrows && (bits & pn_flags::WIDEOUT) != 0;
        let dont_cut = (bits & pn_flags::DONT_CUT) != 0;
        let cut = !dont_cut && (bits & pn_flags::CUT) != 0;
        Self {
            long: (bits & pn_flags::LONG) != 0,
            tightens,
            tightens_bad,
            narrows,
            widens,
            dont_cut,
            cut,
            maybe: (bits & pn_flags::MAYBE) != 0,
        }
    }

    #[must_use]
    pub const fn any(self) -> bool {
        self.long
            || self.tightens
            || self.tightens_bad
            || self.narrows
            || self.widens
            || self.dont_cut
            || self.cut
            || self.maybe
    }
}

/// Short connector callout between consecutive notes (`<= 10 m` = `INTO`/`ONTO`, `< 30 m` = `AND`,
/// `RBR!0x004b5760`).
///
/// Provenance: rbr_sse_non4gb:0x004b5760
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudPacenoteLink {
    Into,
    Onto,
    And,
}

impl HudPacenoteLink {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Into => "INTO",
            Self::Onto => "ONTO",
            Self::And => "AND",
        }
    }
}

/// Parsed sprite UV record inside `Generic/PC_Generic_{640,800,1024,1280}.bnk`.
#[derive(Debug, Clone, Copy)]
struct GenericBnkSprite {
    tex_id: u32,
    u0: f32,
    u1: f32,
    v0: f32,
    v2: f32,
}

/// Decoded `512×512` `Rgba8UnormSrgb` pacenote icon atlas ready for GPU upload.
pub struct HudIconAtlas {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    /// Number of icons loaded from authentic shipped `Generic/PC_*` assets (`0` = full procedural fallback).
    pub shipped_icons_loaded: usize,
}

impl HudIconAtlas {
    /// Loads authentic RSF/RBR pacenote icons from `game_root/Generic/PC_Generic_*.bnk` + `.dds`,
    /// falling back per-cell to crisp 4×-supersampled procedural rally icons when unavailable.
    #[must_use]
    pub fn load(game_root: Option<&Path>) -> Self {
        let mut rgba = vec![0u8; (ICON_ATLAS_SIZE * ICON_ATLAS_SIZE * 4) as usize];
        // Pre-populate all 16 cells with crisp procedural fallback icons so any missing sprite
        // still renders cleanly.
        for icon in HudPacenoteIcon::ALL {
            draw_procedural_icon(&mut rgba, icon);
        }

        let Some(root) = game_root else {
            return Self {
                width: ICON_ATLAS_SIZE,
                height: ICON_ATLAS_SIZE,
                rgba,
                shipped_icons_loaded: 0,
            };
        };

        let shipped_icons_loaded = try_overlay_shipped_icons(root, &mut rgba);
        Self {
            width: ICON_ATLAS_SIZE,
            height: ICON_ATLAS_SIZE,
            rgba,
            shipped_icons_loaded,
        }
    }

    /// Loads icons from one explicit `PC_Generic_*.bnk` inside `generic_dir`, falling back per-cell
    /// to procedural icons for any missing sprite.
    #[must_use]
    pub fn load_from_bnk(generic_dir: &Path, bnk_filename: &str) -> Self {
        let mut rgba = vec![0u8; (ICON_ATLAS_SIZE * ICON_ATLAS_SIZE * 4) as usize];
        for icon in HudPacenoteIcon::ALL {
            draw_procedural_icon(&mut rgba, icon);
        }
        let shipped_icons_loaded =
            try_overlay_shipped_icons_from_bnk(generic_dir, bnk_filename, &mut rgba);
        Self {
            width: ICON_ATLAS_SIZE,
            height: ICON_ATLAS_SIZE,
            rgba,
            shipped_icons_loaded,
        }
    }
}

/// Mapping from `PC_Generic_*.bnk` sprite index (`1278..=1292` on `tex_id == 0`) to `HudPacenoteIcon`.
const SHIPPED_SPRITE_MAP: [(usize, HudPacenoteIcon); 15] = [
    (1278, HudPacenoteIcon::Bridge),
    (1279, HudPacenoteIcon::Wideout),
    (1280, HudPacenoteIcon::Crest),
    (1281, HudPacenoteIcon::Flat),
    (1282, HudPacenoteIcon::Narrows),
    (1283, HudPacenoteIcon::Corner6Easy),
    (1284, HudPacenoteIcon::Corner5Fast),
    (1285, HudPacenoteIcon::Corner4Medium),
    (1286, HudPacenoteIcon::Corner3Tight),
    (1287, HudPacenoteIcon::Square90),
    (1288, HudPacenoteIcon::Hairpin),
    (1289, HudPacenoteIcon::Straight),
    (1290, HudPacenoteIcon::Twisty),
    (1291, HudPacenoteIcon::Caution),
    (1292, HudPacenoteIcon::WaterSplash),
];

/// Parses `PC_Generic_{1280,1024,800,640}.bnk` binary sprite table (`<u32 num_tex, u32 num_sprites>`,
/// `num_tex × 64B` NUL-padded texture filenames, `num_sprites × 36B` sprite UV records).
fn parse_generic_bnk(bytes: &[u8]) -> Option<(Vec<String>, Vec<GenericBnkSprite>)> {
    if bytes.len() < 8 {
        return None;
    }
    let num_tex = u32::from_le_bytes(bytes[0..4].try_into().ok()?) as usize;
    let num_sprites = u32::from_le_bytes(bytes[4..8].try_into().ok()?) as usize;
    if num_tex == 0 || num_tex > 256 || num_sprites == 0 || num_sprites > 16_384 {
        return None;
    }
    let tex_table_bytes = num_tex.checked_mul(64)?;
    let spr_table_bytes = num_sprites.checked_mul(36)?;
    let total_needed = 8usize.checked_add(tex_table_bytes)?.checked_add(spr_table_bytes)?;
    if bytes.len() < total_needed {
        return None;
    }

    let mut tex_names = Vec::with_capacity(num_tex);
    for i in 0..num_tex {
        let off = 8 + i * 64;
        let raw = &bytes[off..off + 64];
        let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
        tex_names.push(String::from_utf8_lossy(&raw[..end]).to_string());
    }

    let spr_base = 8 + tex_table_bytes;
    let mut sprites = Vec::with_capacity(num_sprites);
    for i in 0..num_sprites {
        let o = spr_base + i * 36;
        let tex_id = u32::from_le_bytes(bytes[o..o + 4].try_into().ok()?);
        let u0 = f32::from_le_bytes(bytes[o + 4..o + 8].try_into().ok()?);
        let u1 = f32::from_le_bytes(bytes[o + 8..o + 12].try_into().ok()?);
        let v0 = f32::from_le_bytes(bytes[o + 20..o + 24].try_into().ok()?);
        let v2 = f32::from_le_bytes(bytes[o + 28..o + 32].try_into().ok()?);
        sprites.push(GenericBnkSprite {
            tex_id,
            u0,
            u1,
            v0,
            v2,
        });
    }
    Some((tex_names, sprites))
}

fn find_file_case_insensitive(dir: &Path, filename: &str) -> Option<std::path::PathBuf> {
    let direct = dir.join(filename);
    if direct.is_file() {
        return Some(direct);
    }
    let want = filename.to_ascii_lowercase();
    let entries = fs::read_dir(dir).ok()?;
    for entry in entries.flatten() {
        if entry.file_name().to_string_lossy().to_ascii_lowercase() == want {
            return Some(entry.path());
        }
    }
    None
}

fn try_overlay_shipped_icons(game_root: &Path, atlas_rgba: &mut [u8]) -> usize {
    let Some(generic_dir) = rbr_formats::vfs::resolve_path_ci(game_root, "Generic") else {
        return 0;
    };
    if !generic_dir.is_dir() {
        return 0;
    }

    for name in [
        "PC_Generic_1280.bnk",
        "PC_Generic_1024.bnk",
        "PC_Generic_800.bnk",
        "PC_Generic_640.bnk",
    ] {
        let count = try_overlay_shipped_icons_from_bnk(&generic_dir, name, atlas_rgba);
        if count > 0 {
            return count;
        }
    }
    0
}

fn try_overlay_shipped_icons_from_bnk(
    generic_dir: &Path,
    bnk_filename: &str,
    atlas_rgba: &mut [u8],
) -> usize {
    let Some(p) = find_file_case_insensitive(generic_dir, bnk_filename) else {
        return 0;
    };
    let Ok(bytes) = fs::read(&p) else {
        return 0;
    };
    let Some((tex_names, sprites)) = parse_generic_bnk(&bytes) else {
        return 0;
    };

    // Decode primary sheet `tex[0]` (`PC_1280_01.dds` etc.) containing sprites `1278..=1292`.
    let mut loaded_count = 0usize;
    if let Some(sheet0_name) = tex_names.first()
        && let Some(dds_path) = find_file_case_insensitive(generic_dir, sheet0_name)
        && let Ok(dds_bytes) = fs::read(&dds_path)
        && let Ok(dds) = DdsImage::parse(&dds_bytes)
        && let Ok(sheet_rgba) = dds.decode_rgba8(0)
    {
        for &(spr_idx, icon) in &SHIPPED_SPRITE_MAP {
            let Some(spr) = sprites.get(spr_idx) else {
                continue;
            };
            if spr.tex_id != 0 {
                continue;
            }
            if blit_sprite_into_cell(
                &sheet_rgba,
                dds.width,
                dds.height,
                *spr,
                atlas_rgba,
                icon.cell_index(),
            ) {
                loaded_count += 1;
            }
        }
    }

    // Bonus: checkered finish flag (`spr[1226]` on `pc_1280_05.dds` / `tex[spr.tex_id]`).
    if let Some(flag_spr) = sprites.get(1226)
        && let Some(sheet_name) = tex_names.get(flag_spr.tex_id as usize)
        && let Some(dds_path) = find_file_case_insensitive(generic_dir, sheet_name)
        && let Ok(dds_bytes) = fs::read(&dds_path)
        && let Ok(dds) = DdsImage::parse(&dds_bytes)
        && let Ok(sheet_rgba) = dds.decode_rgba8(0)
        && blit_sprite_into_cell(
            &sheet_rgba,
            dds.width,
            dds.height,
            *flag_spr,
            atlas_rgba,
            HudPacenoteIcon::Finish.cell_index(),
        )
    {
        loaded_count += 1;
    }

    loaded_count
}

/// Aspect-preserving bilinear blit of one shipped DDS sprite into a `128×128` atlas cell
/// (with `8 px` inner margin so the icon breathes nicely inside the HUD icon well).
fn blit_sprite_into_cell(
    src_rgba: &[u8],
    src_w: u32,
    src_h: u32,
    spr: GenericBnkSprite,
    dst_atlas: &mut [u8],
    cell_idx: u32,
) -> bool {
    if src_w == 0 || src_h == 0 {
        return false;
    }
    let u_min = spr.u0.min(spr.u1).clamp(0.0, 1.0);
    let u_max = spr.u0.max(spr.u1).clamp(0.0, 1.0);
    let v_min = spr.v0.min(spr.v2).clamp(0.0, 1.0);
    let v_max = spr.v0.max(spr.v2).clamp(0.0, 1.0);
    let sw = (u_max - u_min) * src_w as f32;
    let sh = (v_max - v_min) * src_h as f32;
    if !sw.is_finite() || !sh.is_finite() || sw < 4.0 || sh < 4.0 {
        return false;
    }

    let cell_x = (cell_idx % ICON_GRID) * ICON_CELL_SIZE;
    let cell_y = (cell_idx / ICON_GRID) * ICON_CELL_SIZE;

    let inner_pad = 10.0f32;
    let max_span = ICON_CELL_SIZE as f32 - 2.0 * inner_pad;
    let scale = (max_span / sw).min(max_span / sh);
    let draw_w = sw * scale;
    let draw_h = sh * scale;
    let off_x = (ICON_CELL_SIZE as f32 - draw_w) * 0.5;
    let off_y = (ICON_CELL_SIZE as f32 - draw_h) * 0.5;

    // Blit into a temporary cell first so a blank/corrupt sprite never wipes out the pre-populated
    // procedural SDF fallback cell.
    let mut cell_buf = vec![0u8; (ICON_CELL_SIZE * ICON_CELL_SIZE * 4) as usize];
    let mut non_empty = 0usize;
    for dy in 0..ICON_CELL_SIZE {
        let fy = (dy as f32 + 0.5 - off_y) / draw_h;
        if !(0.0..=1.0).contains(&fy) {
            continue;
        }
        let sv = v_min + fy * (v_max - v_min);
        for dx in 0..ICON_CELL_SIZE {
            let fx = (dx as f32 + 0.5 - off_x) / draw_w;
            if !(0.0..=1.0).contains(&fx) {
                continue;
            }
            let su = u_min + fx * (u_max - u_min);
            let px = sample_bilinear_rgba(src_rgba, src_w, src_h, su, sv);
            if px[3] > 24 {
                non_empty += 1;
            }
            let tmp_o = ((dy * ICON_CELL_SIZE + dx) * 4) as usize;
            cell_buf[tmp_o..tmp_o + 4].copy_from_slice(&px);
        }
    }

    if non_empty < 16 {
        return false;
    }

    for dy in 0..ICON_CELL_SIZE {
        let src_start = (dy * ICON_CELL_SIZE * 4) as usize;
        let dst_start = (((cell_y + dy) * ICON_ATLAS_SIZE + cell_x) * 4) as usize;
        let row_bytes = (ICON_CELL_SIZE * 4) as usize;
        dst_atlas[dst_start..dst_start + row_bytes]
            .copy_from_slice(&cell_buf[src_start..src_start + row_bytes]);
    }
    true
}

fn sample_bilinear_rgba(rgba: &[u8], w: u32, h: u32, u: f32, v: f32) -> [u8; 4] {
    let x = (u * w as f32 - 0.5).clamp(0.0, (w - 1) as f32);
    let y = (v * h as f32 - 0.5).clamp(0.0, (h - 1) as f32);
    let x0 = x.floor() as u32;
    let y0 = y.floor() as u32;
    let x1 = (x0 + 1).min(w - 1);
    let y1 = (y0 + 1).min(h - 1);
    let tx = x - x0 as f32;
    let ty = y - y0 as f32;

    let get = |px: u32, py: u32| -> [f32; 4] {
        let o = ((py * w + px) * 4) as usize;
        [
            f32::from(rgba[o]),
            f32::from(rgba[o + 1]),
            f32::from(rgba[o + 2]),
            f32::from(rgba[o + 3]),
        ]
    };
    let c00 = get(x0, y0);
    let c10 = get(x1, y0);
    let c01 = get(x0, y1);
    let c11 = get(x1, y1);
    let mut out = [0u8; 4];
    for ch in 0..4 {
        let top = c00[ch] + (c10[ch] - c00[ch]) * tx;
        let bot = c01[ch] + (c11[ch] - c01[ch]) * tx;
        out[ch] = (top + (bot - top) * ty + 0.5).clamp(0.0, 255.0) as u8;
    }
    out
}

// ---- Crisp 4x-Supersampled Analytic-SDF Procedural Fallback Icons ----

fn sd_segment(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let pa = [p[0] - a[0], p[1] - a[1]];
    let ba = [b[0] - a[0], b[1] - a[1]];
    let denom = (ba[0] * ba[0] + ba[1] * ba[1]).max(1e-8);
    let h = ((pa[0] * ba[0] + pa[1] * ba[1]) / denom).clamp(0.0, 1.0);
    let dx = pa[0] - ba[0] * h;
    let dy = pa[1] - ba[1] * h;
    (dx * dx + dy * dy).sqrt()
}

fn sd_polyline(p: [f32; 2], pts: &[[f32; 2]]) -> f32 {
    let mut d = f32::INFINITY;
    for win in pts.windows(2) {
        d = d.min(sd_segment(p, win[0], win[1]));
    }
    d
}

fn sd_triangle_filled(p: [f32; 2], a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f32 {
    let e0 = [b[0] - a[0], b[1] - a[1]];
    let e1 = [c[0] - b[0], c[1] - b[1]];
    let e2 = [a[0] - c[0], a[1] - c[1]];
    let v0 = [p[0] - a[0], p[1] - a[1]];
    let v1 = [p[0] - b[0], p[1] - b[1]];
    let v2 = [p[0] - c[0], p[1] - c[1]];
    let pq0 = [
        v0[0] - e0[0] * ((v0[0] * e0[0] + v0[1] * e0[1]) / (e0[0] * e0[0] + e0[1] * e0[1]).max(1e-8)).clamp(0.0, 1.0),
        v0[1] - e0[1] * ((v0[0] * e0[0] + v0[1] * e0[1]) / (e0[0] * e0[0] + e0[1] * e0[1]).max(1e-8)).clamp(0.0, 1.0),
    ];
    let pq1 = [
        v1[0] - e1[0] * ((v1[0] * e1[0] + v1[1] * e1[1]) / (e1[0] * e1[0] + e1[1] * e1[1]).max(1e-8)).clamp(0.0, 1.0),
        v1[1] - e1[1] * ((v1[0] * e1[0] + v1[1] * e1[1]) / (e1[0] * e1[0] + e1[1] * e1[1]).max(1e-8)).clamp(0.0, 1.0),
    ];
    let pq2 = [
        v2[0] - e2[0] * ((v2[0] * e2[0] + v2[1] * e2[1]) / (e2[0] * e2[0] + e2[1] * e2[1]).max(1e-8)).clamp(0.0, 1.0),
        v2[1] - e2[1] * ((v2[0] * e2[0] + v2[1] * e2[1]) / (e2[0] * e2[0] + e2[1] * e2[1]).max(1e-8)).clamp(0.0, 1.0),
    ];
    let s = (e0[0] * e2[1] - e0[1] * e2[0]).signum();
    let d0 = pq0[0] * pq0[0] + pq0[1] * pq0[1];
    let d1 = pq1[0] * pq1[0] + pq1[1] * pq1[1];
    let d2 = pq2[0] * pq2[0] + pq2[1] * pq2[1];
    let s0 = s * (v0[0] * e0[1] - v0[1] * e0[0]);
    let s1 = s * (v1[0] * e1[1] - v1[1] * e1[0]);
    let s2 = s * (v2[0] * e2[1] - v2[1] * e2[0]);
    let d = d0.min(d1).min(d2).sqrt();
    if s0.min(s1).min(s2) > 0.0 { -d } else { d }
}

fn arrow_tip_sdf(p: [f32; 2], tip: [f32; 2], dir: [f32; 2], size: f32) -> f32 {
    let len = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt().max(1e-6);
    let d = [dir[0] / len, dir[1] / len];
    let n = [-d[1], d[0]];
    let a = [tip[0] + d[0] * size * 0.6, tip[1] + d[1] * size * 0.6];
    let b = [
        tip[0] - d[0] * size * 0.9 + n[0] * size * 0.85,
        tip[1] - d[1] * size * 0.9 + n[1] * size * 0.85,
    ];
    let c = [
        tip[0] - d[0] * size * 0.9 - n[0] * size * 0.85,
        tip[1] - d[1] * size * 0.9 - n[1] * size * 0.85,
    ];
    sd_triangle_filled(p, a, b, c)
}

fn draw_procedural_icon(atlas_rgba: &mut [u8], icon: HudPacenoteIcon) {
    let cell_x = (icon.cell_index() % ICON_GRID) * ICON_CELL_SIZE;
    let cell_y = (icon.cell_index() / ICON_GRID) * ICON_CELL_SIZE;
    let ss_offsets: [f32; 2] = [0.25, 0.75];

    for dy in 0..ICON_CELL_SIZE {
        for dx in 0..ICON_CELL_SIZE {
            let mut acc = [0.0f32; 4];
            for &sy in &ss_offsets {
                for &sx in &ss_offsets {
                    // Normalized cell coords in `[-1.0..+1.0]` (`+x` right, `+y` down).
                    let u = ((dx as f32 + sx) / ICON_CELL_SIZE as f32) * 2.0 - 1.0;
                    let v = ((dy as f32 + sy) / ICON_CELL_SIZE as f32) * 2.0 - 1.0;
                    let px = eval_procedural_icon_sample(icon, [u, v]);
                    for c in 0..4 {
                        acc[c] += px[c];
                    }
                }
            }
            let o = (((cell_y + dy) * ICON_ATLAS_SIZE + (cell_x + dx)) * 4) as usize;
            for c in 0..4 {
                atlas_rgba[o + c] = (acc[c] * 0.25 * 255.0 + 0.5).clamp(0.0, 255.0) as u8;
            }
        }
    }
}

fn shade_sdf_stroke(sdf: f32, fill: [f32; 3]) -> [f32; 4] {
    let outline_w = 0.045;
    let aa = 0.02;
    if sdf > outline_w + aa {
        return [0.0, 0.0, 0.0, 0.0];
    }
    let fill_a = ((aa - sdf) / (2.0 * aa)).clamp(0.0, 1.0);
    let out_a = ((outline_w + aa - sdf) / (2.0 * aa)).clamp(0.0, 1.0);
    let dark = [0.06, 0.08, 0.11];
    [
        dark[0] + (fill[0] - dark[0]) * fill_a,
        dark[1] + (fill[1] - dark[1]) * fill_a,
        dark[2] + (fill[2] - dark[2]) * fill_a,
        out_a,
    ]
}

fn eval_procedural_icon_sample(icon: HudPacenoteIcon, p: [f32; 2]) -> [f32; 4] {
    let red = [0.96, 0.22, 0.18];
    let orange = [0.98, 0.56, 0.12];
    let yellow = [0.98, 0.84, 0.12];
    let green = [0.28, 0.86, 0.34];
    let blue = [0.16, 0.56, 0.96];
    let dark_arch = [0.12, 0.14, 0.18];

    let arrow_curve = |pts: &[[f32; 2]], col: [f32; 3]| -> [f32; 4] {
        let stroke = sd_polyline(p, pts) - 0.11;
        let last = pts[pts.len() - 1];
        let prev = pts[pts.len() - 2];
        let head = arrow_tip_sdf(p, last, [last[0] - prev[0], last[1] - prev[1]], 0.28);
        shade_sdf_stroke(stroke.min(head), col)
    };

    match icon {
        HudPacenoteIcon::Hairpin => arrow_curve(
            &[
                [-0.36, 0.72],
                [-0.36, -0.18],
                [-0.24, -0.52],
                [0.04, -0.62],
                [0.32, -0.48],
                [0.42, -0.12],
                [0.42, 0.42],
            ],
            red,
        ),
        HudPacenoteIcon::Square90 => arrow_curve(
            &[[-0.36, 0.72], [-0.36, -0.22], [-0.26, -0.34], [0.46, -0.34]],
            red,
        ),
        HudPacenoteIcon::Corner3Tight => arrow_curve(
            &[[-0.30, 0.72], [-0.28, 0.10], [-0.10, -0.24], [0.44, -0.46]],
            orange,
        ),
        HudPacenoteIcon::Corner4Medium => arrow_curve(
            &[[-0.24, 0.72], [-0.22, 0.12], [-0.02, -0.26], [0.36, -0.54]],
            yellow,
        ),
        HudPacenoteIcon::Corner5Fast => arrow_curve(
            &[[-0.16, 0.72], [-0.14, 0.14], [0.02, -0.28], [0.24, -0.60]],
            green,
        ),
        HudPacenoteIcon::Corner6Easy => arrow_curve(
            &[[-0.10, 0.72], [-0.08, 0.12], [0.04, -0.32], [0.14, -0.64]],
            green,
        ),
        HudPacenoteIcon::Flat => {
            arrow_curve(&[[-0.04, 0.72], [-0.02, 0.05], [0.06, -0.64]], green)
        }
        HudPacenoteIcon::Straight => arrow_curve(&[[0.0, 0.72], [0.0, -0.64]], green),
        HudPacenoteIcon::Twisty => arrow_curve(
            &[
                [-0.18, 0.72],
                [0.22, 0.24],
                [-0.22, -0.20],
                [0.20, -0.62],
            ],
            yellow,
        ),
        HudPacenoteIcon::Narrows => {
            let l = sd_polyline(p, &[[-0.58, 0.70], [-0.58, 0.14], [-0.22, -0.24], [-0.22, -0.70]]) - 0.085;
            let r = sd_polyline(p, &[[0.58, 0.70], [0.58, 0.14], [0.22, -0.24], [0.22, -0.70]]) - 0.085;
            shade_sdf_stroke(l.min(r), yellow)
        }
        HudPacenoteIcon::Wideout => {
            let l = sd_polyline(p, &[[-0.22, 0.70], [-0.22, 0.18], [-0.58, -0.24], [-0.58, -0.70]]) - 0.085;
            let r = sd_polyline(p, &[[0.22, 0.70], [0.22, 0.18], [0.58, -0.24], [0.58, -0.70]]) - 0.085;
            shade_sdf_stroke(l.min(r), green)
        }
        HudPacenoteIcon::Crest => {
            let hump = sd_polyline(
                p,
                &[
                    [-0.74, 0.34],
                    [-0.44, 0.34],
                    [-0.20, -0.22],
                    [0.0, -0.34],
                    [0.20, -0.22],
                    [0.44, 0.34],
                    [0.74, 0.34],
                ],
            ) - 0.11;
            shade_sdf_stroke(hump, yellow)
        }
        HudPacenoteIcon::Bridge => {
            let deck = sd_segment(p, [-0.74, -0.18], [0.74, -0.18]) - 0.11;
            let left_p = sd_segment(p, [-0.56, -0.14], [-0.56, 0.44]) - 0.11;
            let right_p = sd_segment(p, [0.56, -0.14], [0.56, 0.44]) - 0.11;
            let arch = sd_polyline(
                p,
                &[
                    [-0.46, 0.38],
                    [-0.32, 0.06],
                    [0.0, -0.04],
                    [0.32, 0.06],
                    [0.46, 0.38],
                ],
            ) - 0.08;
            shade_sdf_stroke(deck.min(left_p).min(right_p).min(arch), dark_arch)
        }
        HudPacenoteIcon::Caution => {
            let tri = sd_triangle_filled(p, [0.0, -0.70], [0.72, 0.62], [-0.72, 0.62]);
            let border = tri.abs() - 0.075;
            if tri <= 0.0 && border > 0.0 {
                // Yellow interior with bold dark exclamation mark.
                let bar = sd_segment(p, [0.0, -0.30], [0.0, 0.16]) - 0.085;
                let dot = ((p[0] * p[0]) + (p[1] - 0.38) * (p[1] - 0.38)).sqrt() - 0.09;
                if bar.min(dot) <= 0.0 {
                    [0.08, 0.08, 0.10, 1.0]
                } else {
                    [yellow[0], yellow[1], yellow[2], 1.0]
                }
            } else {
                shade_sdf_stroke(border, red)
            }
        }
        HudPacenoteIcon::WaterSplash => {
            let w1 = sd_polyline(
                p,
                &[
                    [-0.72, 0.16],
                    [-0.48, -0.04],
                    [-0.24, 0.16],
                    [0.0, -0.04],
                    [0.24, 0.16],
                    [0.48, -0.04],
                    [0.72, 0.16],
                ],
            ) - 0.085;
            let w2 = sd_polyline(
                p,
                &[
                    [-0.72, 0.48],
                    [-0.48, 0.28],
                    [-0.24, 0.48],
                    [0.0, 0.28],
                    [0.24, 0.48],
                    [0.48, 0.28],
                    [0.72, 0.48],
                ],
            ) - 0.085;
            let drop_l = sd_segment(p, [-0.18, -0.22], [-0.34, -0.52]) - 0.065;
            let drop_m = sd_segment(p, [0.0, -0.24], [0.0, -0.60]) - 0.065;
            let drop_r = sd_segment(p, [0.18, -0.22], [0.34, -0.52]) - 0.065;
            shade_sdf_stroke(w1.min(w2).min(drop_l).min(drop_m).min(drop_r), blue)
        }
        HudPacenoteIcon::Finish => {
            // Crisp 4×4 checkered flag inside a white-rimmed rounded square.
            if p[0].abs() <= 0.66 && p[1].abs() <= 0.56 {
                let cx = ((p[0] + 0.66) / (1.32 / 4.0)).floor() as i32;
                let cy = ((p[1] + 0.56) / (1.12 / 4.0)).floor() as i32;
                let white = (cx + cy) % 2 == 0;
                if white {
                    [0.96, 0.97, 0.99, 1.0]
                } else {
                    [0.08, 0.10, 0.14, 1.0]
                }
            } else if p[0].abs() <= 0.72 && p[1].abs() <= 0.62 {
                [0.90, 0.92, 0.96, 1.0]
            } else {
                [0.0, 0.0, 0.0, 0.0]
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn audit_l9_blank_sprite_preserves_procedural_fallback_cell() {
        let mut atlas = HudIconAtlas::load(None);
        let before = atlas.rgba.clone();
        let blank_src = vec![0u8; 64 * 64 * 4];
        let spr = GenericBnkSprite {
            tex_id: 0,
            u0: 0.0,
            u1: 1.0,
            v0: 0.0,
            v2: 1.0,
        };
        assert!(
            !blit_sprite_into_cell(&blank_src, 64, 64, spr, &mut atlas.rgba, 0),
            "transparent blank sprite must fail coverage threshold"
        );
        assert_eq!(
            atlas.rgba, before,
            "failed blit must leave pre-populated procedural fallback pixels intact"
        );
    }
}
