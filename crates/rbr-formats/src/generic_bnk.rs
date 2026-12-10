//! Retail `Generic/PC_Generic_{1280,1024,800,640}.bnk` 2D HUD sprite bank parser,
//! Digidash/Minidash sprite index constants, and retail bitmap font glyph tables.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `0x004c1100` (`CPC_View::LoadGenericGfx`): loads `GENERIC\PC_Generic_%d.bnk` (`1357` sprites)
//! - `0x004bcbb0`: initializes the 5 retail bitmap font tables (`Font 0, 1, 3, 4, 5`) + sorts the
//!   `> 0xFF` extended Unicode lookup tables (`0x7c4c88` / `0x7c4e38`)
//! - `0x004bed90` / `0x004bedb0`: ASCII & Unicode `(font_id, codepoint) -> sprite_id` lookup
//! - `0x0046ff20` / `0x0046ff40`: `SetFont` (`2 -> 1`) and `GetFontHeight` (`'A'` for Font 3, `'p'` otherwise)
//! - `0x00470900` / `0x004728f0`: retail letter spacing (`1.0 px` Font 0, `2.0 px` Font 1 & Font 3)
//! - `0x0055acb0..0x0055c810` (`CDigiDash`) & `0x00571ac0..0x00577590` (`CHUD`): exact sprite IDs
//!   for Digidash/Minidash corners, gears, 27-bar RPM arc, turbo bars, LCD digits, labels, 6 warning
//!   lamps, shift LEDs, stage progress marker, and stopwatch icon.
//!
//! Provenance: rbr_sse_non4gb:0x004c1100, rbr_sse_non4gb:0x004bcbb0, rbr_sse_non4gb:0x004bed90, rbr_sse_non4gb:0x004bedb0, rbr_sse_non4gb:0x0046ff20, rbr_sse_non4gb:0x0046ff40, rbr_sse_non4gb:0x0055acb0, rbr_sse_non4gb:0x0055adc0, rbr_sse_non4gb:0x0055af30, rbr_sse_non4gb:0x0055b300, rbr_sse_non4gb:0x0055b410, rbr_sse_non4gb:0x0055baf0, rbr_sse_non4gb:0x0055c2d0, rbr_sse_non4gb:0x00571ac0

use std::fs;
use std::path::{Path, PathBuf};

use crate::vfs::resolve_path_ci;
use crate::{FormatError, Result};

/// Maximum retail sprite bank count enforced by `CPC_View::LoadGenericGfx` (`0x004c1380`).
pub const RETAIL_GENERIC_SPRITE_COUNT: usize = 1357;

/// Retail `PC_Generic_*.bnk` filenames ordered from highest to lowest authored resolution.
pub const RETAIL_GENERIC_BNK_CANDIDATES: [&str; 4] = [
    "PC_Generic_1280.bnk",
    "PC_Generic_1024.bnk",
    "PC_Generic_800.bnk",
    "PC_Generic_640.bnk",
];

/// Exact retail `PC_Generic_*.bnk` sprite indices verified from `RichardBurnsRally_SSE.exe`
/// (`CDigiDash` `0x0055acb0..0x0055c810` & `CHUD` `0x00571ac0..0x00577590`).
pub mod hud_sprites {
    /// Rounded large corner arch (`0xd8`, top-left & H-flipped top-right on Digidash; top-left on Minidash).
    pub const CORNER_ARCH_D8: usize = 0x0d8; // 216
    /// Rounded small corner (`0xd9`, bottom corners on Digidash; top-right/bottom corners on Minidash).
    pub const CORNER_SMALL_D9: usize = 0x0d9; // 217
    /// `"DIST"` label (`0xda`).
    pub const LABEL_DIST: usize = 0x0da; // 218
    /// Active gear digit sprites for `1..=6` (`0xdb..=0xe0`).
    pub const GEAR_1_TO_6: [usize; 6] = [0x0db, 0x0dc, 0x0dd, 0x0de, 0x0df, 0x0e0];
    /// Unlit 7-segment gear LCD backlight (`0xe1`).
    pub const GEAR_BACKLIGHT: usize = 0x0e1; // 225
    /// Active gear `'N'` (`0xe2`).
    pub const GEAR_N: usize = 0x0e2; // 226
    /// Active gear `'R'` (`0xe3`).
    pub const GEAR_R: usize = 0x0e3; // 227
    /// `"KM"` trip unit label (`0xe4`).
    pub const LABEL_KM: usize = 0x0e4; // 228
    /// `"KM/H"` speed unit label (`0xe5`).
    pub const LABEL_KMH: usize = 0x0e5; // 229
    /// `"MI"` trip unit label (`0xe6`).
    pub const LABEL_MI: usize = 0x0e6; // 230
    /// `"MPH"` speed unit label (`0xe7`).
    pub const LABEL_MPH: usize = 0x0e7; // 231
    /// `"RPM"` label (`0xe8`).
    pub const LABEL_RPM: usize = 0x0e8; // 232

    /// Exact 27 curved tachometer bar sprites ordered low-RPM (`0`) -> high-RPM (`26`)
    /// matching `CDigiDash::RenderRpmBar` (`rbr_sse_non4gb:0x0055af30`).
    /// Minidash renders the middle 23-bar slice `RPM_SEGMENTS[2..25]`.
    pub const RPM_SEGMENTS: [usize; 27] = [
        0x0f2, 0x0f2, 0x0f2, // 0..3: bottom-left horizontal bars
        0x0f3, 0x0f4, 0x0f5, 0x0f6, 0x0f7, 0x0f8, // 3..9: lower curve
        0x0ea, 0x0eb, 0x0ec, 0x0ed, 0x0ee, 0x0ef, // 9..15: upper curve
        0x0f0, 0x0f0, 0x0f0, 0x0f0, 0x0f0, 0x0f0, // 15..21: top sweep
        0x0f0, 0x0f0, 0x0f0, 0x0f0, 0x0f0, 0x0f0, // 21..27: top sweep
    ];

    /// Amber LCD digits `'0'..='9'` (`0xf9..=0x102`, `rbr_sse_non4gb:0x0055acb0`).
    pub const DIGIT_0: usize = 0x0f9; // 249
    pub const DIGIT_DOT: usize = 0x103; // 259
    pub const DIGIT_MINUS: usize = 0x104; // 260
    pub const DIGIT_PLUS: usize = 0x105; // 261

    /// RPM scale numbers `'1'..='8'` (`0x106..=0x10d`).
    pub const RPM_NUMBERS: [usize; 8] = [0x106, 0x107, 0x108, 0x109, 0x10a, 0x10b, 0x10c, 0x10d];

    /// `"TEMP"` label (`0x10e`).
    pub const LABEL_TEMP: usize = 0x10e; // 270
    /// `"TURBO"` label (`0x10f`).
    pub const LABEL_TURBO: usize = 0x10f; // 271
    /// Single turbo boost bar segment (`0x110`).
    pub const TURBO_BAR: usize = 0x110; // 272

    /// Six retail dashboard warning lamp icons (`0x111..=0x116`, `rbr_sse_non4gb:0x0055b410`).
    pub const WARNING_LAMPS: [usize; 6] = [0x111, 0x112, 0x113, 0x114, 0x115, 0x116];
    /// Gear-change shift indicator LED (`0x117`).
    pub const SHIFT_LED: usize = 0x117; // 279
    /// `"X1000"` tachometer unit label (`0x118`).
    pub const LABEL_X1000: usize = 0x118; // 280

    /// Stage progress bar marker icon (`0x4df`, `rbr_sse_non4gb:0x00577590`).
    pub const STAGE_PROGRESS_MARKER: usize = 0x4df; // 1247
    /// `CPC_MenuMap3D` split-point pin icon (`0x022`, `rbr_sse_non4gb:0x005834c0`).
    pub const MENU_MAP_SPLIT: usize = 0x022; // 34
    /// `CPC_MenuMap3D` stage start flag icon (`0x4e9`, `rbr_sse_non4gb:0x005834c0`).
    pub const MENU_MAP_START: usize = 0x4e9; // 1257
    /// `CPC_MenuMap3D` stage finish flag icon (`0x4eb`, `rbr_sse_non4gb:0x005834c0`).
    pub const MENU_MAP_FINISH: usize = 0x4eb; // 1259
    /// Stage timer stopwatch icon (`0x4ec`, `rbr_sse_non4gb:0x00571ac0`).
    pub const TIMER_STOPWATCH: usize = 0x4ec; // 1260

    /// Maps an ASCII character from a Digidash/Minidash numeric readout to its retail LCD sprite
    /// index (`rbr_sse_non4gb:0x0055acb0` / `0x00572ca0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0055acb0
    #[must_use]
    pub const fn digidash_digit_sprite(ch: char) -> Option<usize> {
        match ch {
            '0'..='9' => Some(DIGIT_0 + (ch as usize - '0' as usize)),
            '.' => Some(DIGIT_DOT),
            '-' => Some(DIGIT_MINUS),
            '+' => Some(DIGIT_PLUS),
            _ => None,
        }
    }

    /// Maps a Digidash/Minidash gear label (`"R"`, `"N"`, `"1"`..=`"6"`) to its retail sprite
    /// index and layout slot index (`0..8`, `rbr_sse_non4gb:0x0055adc0`).
    ///
    /// Provenance: rbr_sse_non4gb:0x0055adc0
    #[must_use]
    pub fn gear_sprite_and_slot(gear_label: &str) -> Option<(usize, usize)> {
        match gear_label.trim() {
            "R" | "r" => Some((GEAR_R, 0)),
            "N" | "n" => Some((GEAR_N, 1)),
            "1" => Some((GEAR_1_TO_6[0], 2)),
            "2" => Some((GEAR_1_TO_6[1], 3)),
            "3" => Some((GEAR_1_TO_6[2], 4)),
            "4" => Some((GEAR_1_TO_6[3], 5)),
            "5" => Some((GEAR_1_TO_6[4], 6)),
            "6" => Some((GEAR_1_TO_6[5], 7)),
            _ => None,
        }
    }
}

/// Retail `CPC_View` bitmap font slots shipped inside `Generic/PC_Generic_*.bnk`
/// (`rbr_sse_non4gb:0x004bcbb0`, `0x0046ff20`, `0x004bed90`, `0x004bedb0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RetailBitmapFont {
    /// Retail `Font 0` (`GEN_BOX_FONT2_*` small HUD/UI font, `spr[560..=821]`, `+1 px` spacing).
    SmallFont0 = 0,
    /// Retail `Font 1` (`GEN_BOX_FONT1_*` large HUD/UI font, `spr[298..=559]`, `+2 px` spacing).
    LargeFont1 = 1,
    /// Retail `Font 3` (condensed display/timer font used by `CHUD_timer`, `spr[822..=921]`, `+2 px` spacing).
    TimerDisplayFont3 = 2,
}

impl RetailBitmapFont {
    pub const ALL: [Self; 3] = [Self::SmallFont0, Self::LargeFont1, Self::TimerDisplayFont3];

    /// Retail inter-glyph horizontal spacing in bank pixels (`rbr_sse_non4gb:0x0047097a`, `0x00472a94`).
    #[must_use]
    pub const fn letter_spacing_px(self) -> f32 {
        match self {
            Self::SmallFont0 => 1.0,
            Self::LargeFont1 | Self::TimerDisplayFont3 => 2.0,
        }
    }

    /// Reference glyph used by `CPC_View::GetFontHeight` (`rbr_sse_non4gb:0x0046ff40`).
    #[must_use]
    pub const fn height_reference_char(self) -> char {
        match self {
            Self::TimerDisplayFont3 => 'A',
            Self::SmallFont0 | Self::LargeFont1 => 'p',
        }
    }

    /// Resolves a Unicode character to its exact retail `PC_Generic_*.bnk` sprite index
    /// (`rbr_sse_non4gb:0x004bcbb0`, `0x004bed90`, `0x004bedb0`), returning `None` if unmapped so
    /// callers can fall back cleanly per-glyph.
    ///
    /// For `TimerDisplayFont3` (which is uppercase-only in retail), ASCII lowercase `'a'..='z'`
    /// folds to `'A'..='Z'`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004bcbb0, rbr_sse_non4gb:0x004bed90, rbr_sse_non4gb:0x004bedb0
    #[must_use]
    pub fn lookup_sprite(self, ch: char) -> Option<usize> {
        let ch = if matches!(self, Self::TimerDisplayFont3) && ch.is_ascii_lowercase() {
            ch.to_ascii_uppercase()
        } else {
            ch
        };
        let cp = ch as u32;
        if (0x20..=0xFF).contains(&cp) {
            let idx = (cp - 0x20) as usize;
            let raw = match self {
                Self::SmallFont0 => FONT0_LATIN1[idx],
                Self::LargeFont1 => FONT1_LATIN1[idx],
                Self::TimerDisplayFont3 => FONT3_LATIN1[idx],
            };
            return (raw != UNMAPPED_GLYPH).then_some(raw as usize);
        }
        if cp <= u16::MAX as u32 {
            let key = cp as u16;
            let table: &[(u16, u16)] = match self {
                Self::SmallFont0 => &FONT0_EXTENDED,
                Self::LargeFont1 => &FONT1_EXTENDED,
                Self::TimerDisplayFont3 => return None,
            };
            if let Ok(pos) = table.binary_search_by_key(&key, |&(k, _)| k) {
                return Some(table[pos].1 as usize);
            }
        }
        None
    }

    /// Returns an iterator over every distinct `(char, sprite_id)` pair defined for this font.
    pub fn mapped_glyphs(self) -> impl Iterator<Item = (char, usize)> {
        let latin1: &'static [u16; 224] = match self {
            Self::SmallFont0 => &FONT0_LATIN1,
            Self::LargeFont1 => &FONT1_LATIN1,
            Self::TimerDisplayFont3 => &FONT3_LATIN1,
        };
        let ext: &'static [(u16, u16)] = match self {
            Self::SmallFont0 => &FONT0_EXTENDED,
            Self::LargeFont1 => &FONT1_EXTENDED,
            Self::TimerDisplayFont3 => &[],
        };
        let l_iter = latin1.iter().enumerate().filter_map(|(i, &spr)| {
            if spr == UNMAPPED_GLYPH {
                None
            } else {
                char::from_u32(0x20 + i as u32).map(|c| (c, spr as usize))
            }
        });
        let e_iter = ext
            .iter()
            .filter_map(|&(cp, spr)| char::from_u32(u32::from(cp)).map(|c| (c, spr as usize)));
        l_iter.chain(e_iter)
    }
}

/// One 36-byte `BnkBox` sprite record inside `PC_Generic_*.bnk` (`Generic/dumpmetrics.cpp:576`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GenericBnkSprite {
    pub tex_id: u32,
    pub u: [f32; 4],
    pub v: [f32; 4],
}

impl GenericBnkSprite {
    /// Normalized top-left and bottom-right UV coordinates `(u0, v0), (u1, v1)`.
    #[must_use]
    pub const fn uv_bounds(self) -> ([f32; 2], [f32; 2]) {
        ([self.u[0], self.v[0]], [self.u[1], self.v[2]])
    }

    /// Authored pixel dimensions `(width, height)` inside a texture of size `(tex_w, tex_h)`.
    #[must_use]
    pub fn pixel_size(self, tex_w: u32, tex_h: u32) -> [f32; 2] {
        let w = ((self.u[1] - self.u[0]).abs() * tex_w as f32).max(0.0);
        let h = ((self.v[2] - self.v[0]).abs() * tex_h as f32).max(0.0);
        [w, h]
    }
}

/// Parsed `Generic/PC_Generic_{1280,1024,800,640}.bnk` sprite bank (`rbr_sse_non4gb:0x004c1100`).
///
/// Provenance: rbr_sse_non4gb:0x004c1100
#[derive(Debug, Clone, PartialEq)]
pub struct GenericBnk {
    pub texture_names: Vec<String>,
    pub sprites: Vec<GenericBnkSprite>,
}

impl GenericBnk {
    /// Parses a binary `PC_Generic_*.bnk` payload (`<u32 n_tex, u32 n_sprites>`,
    /// `n_tex × 64B` NUL-terminated ASCII texture names, `n_sprites × 36B` `BnkBox` UV records).
    ///
    /// Provenance: rbr_sse_non4gb:0x004c1100
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        if bytes.len() < 8 {
            return Err(FormatError::UnexpectedEof {
                offset: 0,
                needed: 8,
                available: bytes.len(),
            });
        }
        let num_tex = u32::from_le_bytes(bytes[0..4].try_into().unwrap()) as usize;
        let num_sprites = u32::from_le_bytes(bytes[4..8].try_into().unwrap()) as usize;
        if num_tex == 0 || num_tex > 256 || num_sprites == 0 || num_sprites > 16_384 {
            return Err(FormatError::InvalidData {
                context: "PC_Generic.bnk",
                detail: format!(
                    "invalid header: num_tex={num_tex}, num_sprites={num_sprites}"
                ),
            });
        }
        let tex_table_bytes = num_tex.checked_mul(64).ok_or_else(|| FormatError::InvalidData {
            context: "PC_Generic.bnk",
            detail: "texture table size overflow".into(),
        })?;
        let spr_table_bytes =
            num_sprites
                .checked_mul(36)
                .ok_or_else(|| FormatError::InvalidData {
                    context: "PC_Generic.bnk",
                    detail: "sprite table size overflow".into(),
                })?;
        let needed = 8usize
            .checked_add(tex_table_bytes)
            .and_then(|v| v.checked_add(spr_table_bytes))
            .ok_or_else(|| FormatError::InvalidData {
                context: "PC_Generic.bnk",
                detail: "bank size overflow".into(),
            })?;
        if bytes.len() < needed {
            return Err(FormatError::UnexpectedEof {
                offset: 0,
                needed,
                available: bytes.len(),
            });
        }

        let mut texture_names = Vec::with_capacity(num_tex);
        for i in 0..num_tex {
            let off = 8 + i * 64;
            let raw = &bytes[off..off + 64];
            let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
            texture_names.push(String::from_utf8_lossy(&raw[..end]).into_owned());
        }

        let spr_base = 8 + tex_table_bytes;
        let mut sprites = Vec::with_capacity(num_sprites);
        for i in 0..num_sprites {
            let o = spr_base + i * 36;
            let tex_id = u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap());
            let mut u = [0.0f32; 4];
            let mut v = [0.0f32; 4];
            for k in 0..4 {
                let uo = o + 4 + k * 4;
                let vo = o + 20 + k * 4;
                u[k] = f32::from_le_bytes(bytes[uo..uo + 4].try_into().unwrap());
                v[k] = f32::from_le_bytes(bytes[vo..vo + 4].try_into().unwrap());
            }
            sprites.push(GenericBnkSprite { tex_id, u, v });
        }

        Ok(Self {
            texture_names,
            sprites,
        })
    }

    /// Loads the highest-resolution available `PC_Generic_*.bnk` from `game_root/Generic/`,
    /// returning `(generic_dir, bank_filename, parsed_bank)`.
    #[must_use]
    pub fn load_best_from_game_root(game_root: &Path) -> Option<(PathBuf, String, Self)> {
        let generic_dir = resolve_path_ci(game_root, "Generic")?;
        if !generic_dir.is_dir() {
            return None;
        }
        for candidate in RETAIL_GENERIC_BNK_CANDIDATES {
            if let Some(path) = resolve_path_ci(&generic_dir, candidate)
                && let Ok(bytes) = fs::read(&path)
                && let Ok(parsed) = Self::parse(&bytes)
            {
                return Some((generic_dir, candidate.to_string(), parsed));
            }
        }
        None
    }

    /// Returns sprite `idx` if in bounds and referencing a valid texture page index.
    #[must_use]
    pub fn get_sprite(&self, idx: usize) -> Option<&GenericBnkSprite> {
        let spr = self.sprites.get(idx)?;
        if (spr.tex_id as usize) < self.texture_names.len() {
            Some(spr)
        } else {
            None
        }
    }
}

const UNMAPPED_GLYPH: u16 = 0xFFFF;

/// Retail `Font 0` (`GEN_BOX_FONT2_*` small font) Latin-1 table (`0x20..=0xFF`),
/// extracted directly from `RichardBurnsRally_SSE.exe!0x004bcbb0` (`case 0: 0x004bcc22`).
const FONT0_LATIN1: [u16; 224] = [
     821,  735,  740,  745,  748,  752,  756,  758,  759,  760,  761,  762,  763,  764,  767,  768,
     769,  770,  771,  772,  773,  774,  775,  776,  777,  778,  650,  780,  781,  782,  783,  784,
     785,  786,  787,  788,  789,  790,  791,  792,  793,  794,  795,  796,  797,  798,  799,  800,
     801,  802,  803,  804,  805,  806,  807,  808,  809,  810,  811,  812,  813,  814,  815,  816,
     817,  818,  819,  820,  560,  561,  563,  564,  575,  586,  597,  608,  619,  630,  636,  637,
     638,  639,  640,  641,  642,  643,  644,  645,  646,  647,  648,  649, 0xFFFF,  651,  652, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  741, 0xFFFF, 0xFFFF, 0xFFFF,  754, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  652,  653,  742, 0xFFFF,  734, 0xFFFF,  755, 0xFFFF,
    0xFFFF,  654, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  655, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  656, 0xFFFF,
     657, 0xFFFF, 0xFFFF, 0xFFFF,  758, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  659, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  660,
     661,  662,  663, 0xFFFF,  664,  665,  666,  667,  668,  669,  670,  671,  672, 0xFFFF, 0xFFFF,  674,
    0xFFFF,  675,  676,  677,  678, 0xFFFF,  679, 0xFFFF,  680,  681,  682,  711,  684,  685, 0xFFFF,  687,
     688,  689,  690, 0xFFFF,  691,  692,  693,  694,  695,  696,  697,  698,  700,  699,  701,  702,
    0xFFFF,  703,  704,  705,  706, 0xFFFF,  707, 0xFFFF,  708,  709,  710,  683,  712,  686, 0xFFFF, 0xFFFF,
];

/// Retail `Font 1` (`GEN_BOX_FONT1_*` large font) Latin-1 table (`0x20..=0xFF`),
/// extracted directly from `RichardBurnsRally_SSE.exe!0x004bcbb0` (`case 1: 0x004bd61e`).
const FONT1_LATIN1: [u16; 224] = [
     559,  473,  478,  483,  486,  490,  494,  496,  497,  498,  499,  500,  501,  502,  505,  506,
     507,  508,  509,  510,  511,  512,  513,  514,  515,  516,  517,  518,  519,  520,  521,  522,
     523,  524,  525,  526,  527,  528,  529,  530,  531,  532,  533,  534,  535,  536,  537,  538,
     539,  540,  541,  542,  543,  544,  545,  546,  547,  548,  549,  550,  551,  552,  553,  554,
     496,  556,  557,  558,  298,  299,  301,  302,  313,  324,  335,  346,  357,  368,  374,  375,
     376,  377,  378,  379,  380,  381,  382,  383,  384,  385,  386,  387, 0xFFFF,  389,  390, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  479, 0xFFFF, 0xFFFF, 0xFFFF,  492, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  390,  391,  480, 0xFFFF,  472, 0xFFFF,  493, 0xFFFF,
    0xFFFF,  392, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  393, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  394, 0xFFFF,
     397, 0xFFFF, 0xFFFF, 0xFFFF,  496, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  395, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  398,
     399,  400,  401, 0xFFFF,  402,  403,  404,  405,  406,  407,  408,  409,  410, 0xFFFF, 0xFFFF,  412,
    0xFFFF,  413,  414,  415,  416, 0xFFFF,  417, 0xFFFF,  418,  419,  420,  449,  422,  423, 0xFFFF,  425,
     426,  427,  428, 0xFFFF,  429,  430,  431,  432,  433,  434,  435,  436,  437,  438,  439,  440,
    0xFFFF,  441,  442,  443,  444, 0xFFFF,  445, 0xFFFF,  446,  447,  448,  421,  450,  424, 0xFFFF, 0xFFFF,
];

/// Retail `Font 3` (condensed display/timer font) Latin-1 table (`0x20..=0xFF`),
/// extracted directly from `RichardBurnsRally_SSE.exe!0x004bcbb0` (`case 3: 0x004bd253`).
const FONT3_LATIN1: [u16; 224] = [
     921,  856,  857,  858,  859,  860,  861,  863,  864,  865,  866,  867,  868,  869,  870,  871,
     872,  873,  874,  875,  876,  877,  878,  879,  880,  881,  882,  883,  884,  885,  886,  887,
     888,  889,  890,  891,  892,  893,  894,  895,  896,  897,  898,  899,  900,  901,  902,  903,
     904,  905,  906,  907,  908,  909,  910,  911,  912,  913,  914,  915,  916,  917,  918,  919,
     863, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  822, 0xFFFF,  824,  825, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  825,  826, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
    0xFFFF,  827, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  828, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  829, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  863, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  830, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,  832,
     833,  834,  835, 0xFFFF,  836,  837,  838,  839,  840,  841,  842,  843,  844, 0xFFFF, 0xFFFF,  846,
    0xFFFF,  847,  848,  849,  851, 0xFFFF,  852, 0xFFFF,  853, 0xFFFF,  850, 0xFFFF,  854, 0xFFFF, 0xFFFF,  855,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
];

/// Retail `Font 0` `> 0xFF` sorted Unicode lookup table (`108` entries at `rbr_sse_non4gb:0x007c4c88`).
const FONT0_EXTENDED: [(u16, u16); 108] = [
    (0x0104,  713), (0x0105,  714), (0x0106,  715), (0x0107,  716), (0x010C,  717), (0x010D,  718),
    (0x010E,  719), (0x010F,  720), (0x0114,  721), (0x0115,  722), (0x0118,  723), (0x0119,  724),
    (0x011A,  721), (0x011B,  722), (0x012C,  725), (0x012D,  726), (0x0141,  727), (0x0142,  728),
    (0x0143,  729), (0x0144,  730), (0x0147,  731), (0x0148,  732), (0x0152,  733), (0x0153,  734),
    (0x0158,  736), (0x0159,  737), (0x015A,  738), (0x015B,  739), (0x0160,  741), (0x0161,  742),
    (0x0164,  743), (0x0165,  744), (0x016E,  746), (0x016F,  747), (0x0179,  749), (0x017A,  750),
    (0x017B,  751), (0x017C,  753), (0x017D,  754), (0x017E,  755), (0x01D3,  765), (0x01D4,  766),
    (0x0400,  565), (0x0401,  562), (0x0411,  566), (0x0412,  567), (0x0413,  568), (0x0414,  569),
    (0x0415,  570), (0x0416,  571), (0x0417,  572), (0x0418,  573), (0x0419,  574), (0x041A,  576),
    (0x041B,  577), (0x041C,  578), (0x041D,  579), (0x041E,  580), (0x041F,  581), (0x0420,  582),
    (0x0421,  583), (0x0422,  584), (0x0423,  585), (0x0424,  587), (0x0425,  588), (0x0426,  589),
    (0x0427,  590), (0x0428,  591), (0x0428,  592), (0x042A,  593), (0x042B,  594), (0x042C,  595),
    (0x042D,  596), (0x042E,  598), (0x042F,  599), (0x0430,  600), (0x0431,  601), (0x0432,  602),
    (0x0433,  603), (0x0434,  604), (0x0435,  605), (0x0436,  606), (0x0437,  607), (0x0438,  609),
    (0x0439,  610), (0x043A,  611), (0x043B,  612), (0x043C,  613), (0x043D,  614), (0x043E,  615),
    (0x043F,  616), (0x0440,  617), (0x0441,  618), (0x0442,  620), (0x0443,  621), (0x0444,  622),
    (0x0445,  623), (0x0446,  624), (0x0447,  625), (0x0448,  626), (0x0449,  627), (0x044A,  628),
    (0x044B,  629), (0x0456,  631), (0x0457,  632), (0x0458,  633), (0x0459,  634), (0x045B,  635),
];

/// Retail `Font 1` `> 0xFF` sorted Unicode lookup table (`111` entries at `rbr_sse_non4gb:0x007c4e38`).
const FONT1_EXTENDED: [(u16, u16); 111] = [
    (0x0104,  451), (0x0105,  452), (0x0106,  453), (0x0107,  454), (0x010C,  455), (0x010D,  456),
    (0x010E,  457), (0x010F,  458), (0x0114,  459), (0x0114,  459), (0x0115,  460), (0x0115,  460),
    (0x0115,  460), (0x0118,  461), (0x0119,  462), (0x011A,  459), (0x011B,  460), (0x012C,  463),
    (0x012D,  464), (0x0141,  465), (0x0142,  466), (0x0143,  467), (0x0144,  468), (0x0147,  469),
    (0x0148,  470), (0x0152,  471), (0x0153,  472), (0x0158,  474), (0x0159,  475), (0x015A,  476),
    (0x015B,  477), (0x0160,  479), (0x0161,  480), (0x0164,  481), (0x0165,  482), (0x016E,  484),
    (0x016F,  485), (0x0179,  487), (0x017A,  488), (0x017B,  489), (0x017C,  491), (0x017D,  492),
    (0x017E,  493), (0x01D3,  503), (0x01D4,  504), (0x0400,  303), (0x0401,  300), (0x0411,  304),
    (0x0412,  305), (0x0413,  306), (0x0414,  307), (0x0415,  308), (0x0416,  309), (0x0417,  310),
    (0x0418,  311), (0x0419,  312), (0x041A,  314), (0x041B,  315), (0x041C,  316), (0x041D,  317),
    (0x041E,  318), (0x041F,  319), (0x0420,  320), (0x0421,  321), (0x0422,  322), (0x0423,  323),
    (0x0424,  325), (0x0425,  326), (0x0426,  327), (0x0427,  328), (0x0428,  329), (0x0428,  330),
    (0x042A,  331), (0x042B,  332), (0x042C,  333), (0x042D,  334), (0x042E,  336), (0x042F,  337),
    (0x0430,  338), (0x0431,  339), (0x0432,  340), (0x0433,  341), (0x0434,  342), (0x0435,  343),
    (0x0436,  344), (0x0437,  345), (0x0438,  347), (0x0439,  348), (0x043A,  349), (0x043B,  350),
    (0x043C,  351), (0x043D,  352), (0x043E,  353), (0x043F,  354), (0x0440,  355), (0x0441,  356),
    (0x0442,  358), (0x0443,  359), (0x0444,  360), (0x0445,  361), (0x0446,  362), (0x0447,  363),
    (0x0448,  364), (0x0449,  365), (0x044A,  366), (0x044B,  367), (0x0456,  369), (0x0457,  370),
    (0x0458,  371), (0x0459,  372), (0x045B,  373),
];

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn rbr_game_root() -> Option<PathBuf> {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        p.is_dir().then_some(p)
    }

    #[test]
    fn retail_font_tables_and_digidash_sprite_constants_are_well_formed() {
        // Extended tables must remain strictly non-decreasing for binary_search_by_key.
        for w in FONT0_EXTENDED.windows(2) {
            assert!(w[0].0 <= w[1].0, "FONT0_EXTENDED unsorted: {:?} > {:?}", w[0], w[1]);
        }
        for w in FONT1_EXTENDED.windows(2) {
            assert!(w[0].0 <= w[1].0, "FONT1_EXTENDED unsorted: {:?} > {:?}", w[0], w[1]);
        }
        assert_eq!(RetailBitmapFont::SmallFont0.lookup_sprite('A'), Some(786));
        assert_eq!(RetailBitmapFont::LargeFont1.lookup_sprite('A'), Some(524));
        assert_eq!(RetailBitmapFont::TimerDisplayFont3.lookup_sprite('0'), Some(872));
        assert_eq!(RetailBitmapFont::TimerDisplayFont3.lookup_sprite(':'), Some(882));
        assert_eq!(RetailBitmapFont::TimerDisplayFont3.lookup_sprite('.'), Some(870));
        assert_eq!(
            RetailBitmapFont::TimerDisplayFont3.lookup_sprite('a'),
            RetailBitmapFont::TimerDisplayFont3.lookup_sprite('A')
        );
        // Unmapped glyphs return None so callers fall back cleanly to SDF.
        assert_eq!(RetailBitmapFont::SmallFont0.lookup_sprite('|'), None);
        assert_eq!(RetailBitmapFont::LargeFont1.lookup_sprite('\u{2603}'), None);

        assert_eq!(hud_sprites::digidash_digit_sprite('0'), Some(249));
        assert_eq!(hud_sprites::digidash_digit_sprite('9'), Some(258));
        assert_eq!(hud_sprites::digidash_digit_sprite('.'), Some(259));
        assert_eq!(hud_sprites::digidash_digit_sprite('-'), Some(260));
        assert_eq!(hud_sprites::digidash_digit_sprite('+'), Some(261));
        assert_eq!(hud_sprites::digidash_digit_sprite('X'), None);
        assert_eq!(hud_sprites::gear_sprite_and_slot("R"), Some((227, 0)));
        assert_eq!(hud_sprites::gear_sprite_and_slot("N"), Some((226, 1)));
        assert_eq!(hud_sprites::gear_sprite_and_slot("1"), Some((219, 2)));
        assert_eq!(hud_sprites::gear_sprite_and_slot("6"), Some((224, 7)));

        // Malformed banks must be rejected cleanly.
        assert!(GenericBnk::parse(&[]).is_err());
        assert!(GenericBnk::parse(&[0u8; 8]).is_err());
        assert!(GenericBnk::parse(&[1, 0, 0, 0, 1, 0, 0, 0]).is_err());
    }

    #[test]
    fn shipped_pc_generic_bnk_corpus_parses_all_four_resolutions_and_fonts() {
        let Some(root) = rbr_game_root() else {
            return;
        };
        let generic_dir = root.join("Generic");
        let expected_tex = [
            ("PC_Generic_1280.bnk", 22usize),
            ("PC_Generic_1024.bnk", 16usize),
            ("PC_Generic_800.bnk", 8usize),
            ("PC_Generic_640.bnk", 8usize),
        ];
        for (name, want_tex) in expected_tex {
            let bytes = fs::read(generic_dir.join(name)).expect("shipped PC_Generic_*.bnk");
            let bank = GenericBnk::parse(&bytes).expect("parse PC_Generic_*.bnk");
            assert_eq!(bank.texture_names.len(), want_tex, "{name} tex count");
            assert_eq!(
                bank.sprites.len(),
                RETAIL_GENERIC_SPRITE_COUNT,
                "{name} sprite count"
            );
            // Every Digidash/Minidash/HUD sprite and every retail bitmap font glyph must resolve.
            for idx in (216..=280).chain([hud_sprites::STAGE_PROGRESS_MARKER, hud_sprites::TIMER_STOPWATCH]) {
                let spr = bank.get_sprite(idx).unwrap_or_else(|| panic!("{name} missing spr {idx}"));
                let sz = spr.pixel_size(512, 512);
                assert!(sz[0] > 0.0 && sz[1] > 0.0, "{name} spr {idx} zero size");
            }
            for font in RetailBitmapFont::ALL {
                for (ch, idx) in font.mapped_glyphs() {
                    assert!(
                        bank.get_sprite(idx).is_some(),
                        "{name} font {font:?} char {ch:?} -> spr {idx} invalid"
                    );
                }
            }
        }
        let (_, best_name, best_bank) =
            GenericBnk::load_best_from_game_root(&root).expect("load best PC_Generic bank");
        assert_eq!(best_name, "PC_Generic_1280.bnk");
        assert_eq!(best_bank.sprites.len(), RETAIL_GENERIC_SPRITE_COUNT);
    }
}
