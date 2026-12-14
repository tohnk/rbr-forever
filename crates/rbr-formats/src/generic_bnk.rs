//! Retail `Generic/PC_Generic_{1280,1024,800,640}.bnk` 2D HUD sprite bank parser,
//! Digidash/Minidash sprite index constants, and retail bitmap font glyph tables.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe`:
//! - `0x004c1100` (`CPC_View::LoadGenericGfx`): loads `GENERIC\PC_Generic_%d.bnk` (`1357` sprites)
//! - `0x004bcbb0`: initializes the 6 retail bitmap font tables (`Font 0..=5`, with `2 -> 1` in
//!   `SetFont` and `4/5` uncalled) + sorts the `> 0xFF` extended Unicode lookup tables
//!   (`0x7c4c88` / `0x7c4e38`)
//! - `0x004bed90` / `0x004bedb0`: ASCII & Unicode `(font_id, codepoint) -> sprite_id` lookup
//! - `0x0046ff20` / `0x0046ff40` / `0x00470090`: `SetFont` (`2 -> 1`), `GetFontHeight` (`'A'` for
//!   Font 3, `'p'` otherwise), and letter spacing (`1.0` Font 0, `2.0` Font 1 & Font 3)
//! - `0x004a86e0` / `0x00411ac0` / `0x00472ee0`: `CView::CView` 8-color retail menu palette
//!   (optional `Misc\Colors.ini` + hardcoded `[0.0..2.0]` fallbacks; `DrawRect` halves RGB by `0.5`)
//! - `0x0053f7d0..0x0053faea` (`CScreenshotUI`): 25 classic stage screenshots (`0x520..=0x538`)
//! - `0x0055acb0..0x0055c810` (`CDigiDash`) & `0x00571ac0..0x00577590` (`CHUD`): exact sprite IDs
//!   for Digidash/Minidash corners, gears, 27-bar RPM arc, turbo bars, LCD digits, labels, 6 warning
//!   lamps, shift LEDs, stage progress marker, and stopwatch icon.
//!
//! Provenance: rbr_sse_non4gb:0x004c1100, rbr_sse_non4gb:0x004bcbb0, rbr_sse_non4gb:0x004bed90, rbr_sse_non4gb:0x004bedb0, rbr_sse_non4gb:0x0046ff20, rbr_sse_non4gb:0x0046ff40, rbr_sse_non4gb:0x00470090, rbr_sse_non4gb:0x004a86e0, rbr_sse_non4gb:0x00411ac0, rbr_sse_non4gb:0x00472ee0, rbr_sse_non4gb:0x0053f7d0, rbr_sse_non4gb:0x0055acb0, rbr_sse_non4gb:0x0055adc0, rbr_sse_non4gb:0x0055af30, rbr_sse_non4gb:0x0055b300, rbr_sse_non4gb:0x0055b410, rbr_sse_non4gb:0x0055baf0, rbr_sse_non4gb:0x0055c2d0, rbr_sse_non4gb:0x00571ac0

use std::fs;
use std::path::{Path, PathBuf};

use crate::splash::retail_base_track_id;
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

/// Exact retail `CFrontEndDaemon` / `CGameMenuDaemon` `PC_Generic_*.bnk` sprite indices
/// verified from `RichardBurnsRally_SSE.exe` (`CPC_View`, `CIconUI`, `CLogoMenuItemUI`,
/// `CScreenshotUI`, `CWheelChangeUI`, `CQuickTeamInfoUI`, `CLanguageSelectionUI`).
pub mod menu_sprites {
    use super::retail_base_track_id;

    /// Solid white `1×1.5` fill primitive (`CPC_View::DrawRect` `0x00472ee0`).
    pub const SOLID_WHITE: usize = 0x129; // 297
    /// Feathered panel drop-shadow masks (`CView::DrawFilledPanelWithShadow` `0x004a2fd0`):
    /// - `0x513`: corner mask (unflipped bottom-right, `flip_h` bottom-left, `flip_v` top-right)
    /// - `0x514`: right edge (`16×2.5`, L→R fade, stretched vertically along right border)
    /// - `0x515`: bottom edge (`2×16.5`, T→B fade, stretched horizontally along bottom border)
    pub const SHADOW_CORNER: usize = 0x513; // 1299
    pub const SHADOW_EDGE_RIGHT: usize = 0x514; // 1300
    pub const SHADOW_EDGE_BOTTOM: usize = 0x515; // 1301
    /// Rounded panel corner quarter-circle masks (`0x004a3100`, `0x004a3360`).
    pub const PANEL_CORNER_LARGE: usize = 0x024; // 36
    pub const PANEL_CORNER_SMALL: usize = 0x517; // 1303
    /// Orange-amber callout pointer triangle (`0x004a3ec0`).
    pub const POINTER_TRIANGLE: usize = 0x518; // 1304
    /// Garage tweaker white `>` caret (`0x0054d470`).
    pub const CARET_RIGHT: usize = 0x00a; // 10
    /// Scroll/slider arrows (`0x00b` ▶, `0x00c` ■, `0x00d` ▲; `0x004a5250`).
    pub const ARROW_RIGHT: usize = 0x00b; // 11
    pub const BOX_SQUARE: usize = 0x00c; // 12
    pub const ARROW_UP: usize = 0x00d; // 13
    /// Solid `2×2` dot (`0x004a34f0`).
    pub const BEVEL_DOT: usize = 0x030; // 48
    /// Light-gray banner plates (`0x00571730`, `0x005732b0`).
    pub const BANNER_PLATE_SM: usize = 0x4e3; // 1251
    pub const BANNER_PLATE_LG: usize = 0x4e4; // 1252
    /// Loading dot (`0x005b3160`) & radar beacon (`0x005401b0`).
    pub const LOADING_DOT: usize = 0x4ea; // 1258
    pub const RADAR_BEACON: usize = 0x4fb; // 1275
    /// 2-part Richard Burns Rally title logo (`CLogoMenuItemUI` `0x005c7510`).
    pub const RBR_LOGO_TOP: usize = 0x4c0; // 1216 (red)
    pub const RBR_LOGO_BOTTOM: usize = 0x4c1; // 1217 (white)
    /// EAX audio badge (`0x005bf610`) & gear shift icon (`CGearsPage`).
    pub const EAX_LOGO: usize = 0x11c; // 284
    pub const GEAR_SHIFT_ICON: usize = 0x4f4; // 1268

    // 31 white alpha-mask menu category / page icons (`0x4c3..=0x4e1`, page 4 `PC_1280_05.dds`)
    pub const ICON_MUSIC: usize = 0x4c3;
    pub const ICON_BRAKES: usize = 0x4c4;
    pub const ICON_CAR_INFO: usize = 0x4c5;
    pub const ICON_CHECKED: usize = 0x4c6;
    pub const ICON_PROFILE_ALT: usize = 0x4c7;
    pub const ICON_DIFF: usize = 0x4c8;
    pub const ICON_LOCKED_Q: usize = 0x4c9;
    pub const ICON_RESULTS: usize = 0x4ca;
    pub const ICON_RALLY_INFO: usize = 0x4cc;
    pub const ICON_FALLBACK: usize = 0x4cd;
    pub const ICON_PLAYER: usize = 0x4ce;
    pub const ICON_PROFILE: usize = 0x4cf;
    pub const ICON_UNCHECKED: usize = 0x4d0;
    pub const ICON_OPTIONS: usize = 0x4d1;
    pub const ICON_TROPHY: usize = 0x4d2;
    pub const ICON_HISTORY: usize = 0x4d3;
    pub const ICON_SAVE: usize = 0x4d4;
    pub const ICON_SCHOOL: usize = 0x4d5;
    pub const ICON_SCHOOL_PASS: usize = 0x4d6;
    pub const ICON_MAP3D: usize = 0x4d7;
    pub const ICON_SCHOOL_GOLD: usize = 0x4d8;
    pub const ICON_SUSPENSION: usize = 0x4d9;
    pub const ICON_TEAM_OFFERS: usize = 0x4da;
    pub const ICON_TYRES: usize = 0x4dc;
    pub const ICON_GEARBOX: usize = 0x4dd;
    pub const ICON_WARNING: usize = 0x4df;
    pub const ICON_WEATHER: usize = 0x4e0;
    pub const ICON_CAR_SETUP: usize = 0x4e1;

    /// Footer PC keycap sprites (`0x005af860`, `.data 0x007d2aa4`).
    pub const KEYCAP_SELECT: usize = 0x015;
    pub const KEYCAP_BACK: usize = 0x016;
    pub const KEYCAP_DEL: usize = 0x01a;
    pub const KEYCAP_ARROWS: usize = 0x021;
    pub const FOOTER_KEYCAPS: [usize; 8] = [0x014, 0x015, 0x016, 0x019, 0x01a, 0x01d, 0x020, 0x021];

    /// Seven weather icons (`0x545..=0x54b`, `CRBCWeatherIcon` / `CForecastUI`).
    pub const WEATHER_ICONS: [usize; 7] = [0x545, 0x546, 0x547, 0x548, 0x549, 0x54a, 0x54b];

    /// Eleven country/language flags (`0x11e..=0x128`).
    pub const LANGUAGE_FLAGS: [usize; 7] = [0x127, 0x121, 0x122, 0x126, 0x123, 0x11f, 0x125];
    pub const SEASON_COUNTRY_FLAGS: [usize; 6] = [0x128, 0x120, 0x127, 0x11e, 0x124, 0x121];

    /// Small manufacturer badges for car slots `0..=7` (`0x519..=0x51f`).
    pub const CAR_SLOT_BADGES: [usize; 8] =
        [0x519, 0x51b, 0x51c, 0x51d, 0x51e, 0x51f, 0x51a, 0x51f];
    /// Large team logos for the 7 Career/Season car slots `[0, 1, 3, 4, 5, 6, 7]`
    /// (`rbr_sse_non4gb:0x005bdee2..0x005bdf0e`, `0x005c62c7..0x005c62f3`: Citroen, Hyundai,
    /// Mitsubishi, Peugeot, Subaru, Toyota, Subaru; MG `0x4ef` is unused in Season builders).
    pub const TEAM_LOGOS: [usize; 7] = [0x4ed, 0x4ee, 0x4f0, 0x4f1, 0x4f2, 0x4f3, 0x4f2];
    /// Unused MG team logo sprite (`0x4ef`) shipped in `PC_Generic_*.bnk` (`0` UI callers).
    pub const TEAM_LOGO_MG: usize = 0x4ef;
    /// Six retail rally emblems (`0x50d..=0x512`, `CSeasonWelcomeUI` `0x005b85a0`).
    pub const RALLY_EMBLEMS: [usize; 6] = [0x511, 0x50f, 0x50d, 0x512, 0x510, 0x50e];
    /// World map backdrop (`0x4f8`, `490×182.5`).
    pub const WORLD_MAP: usize = 0x4f8;
    /// Seven Service Park tyre compound illustrations (`0x53b..=0x541`, `0x005b5bb0`).
    pub const TYRE_COMPOUND_SPRITES: [usize; 7] =
        [0x53c, 0x53e, 0x541, 0x53b, 0x53d, 0x540, 0x53f];

    /// 25 classic stage screenshots (`0x520..=0x538`, `CScreenshotUI` `0x0053f7d0`).
    pub const STAGE_SCREENSHOT_FIRST: usize = 0x520;
    pub const STAGE_SCREENSHOT_LAST: usize = 0x538;

    /// Exact retail `CScreenshotUI` (`rbr_sse_non4gb:0x0053f7d0..0x0053faea`) lookup from
    /// numeric `track_id` (mapping reverse stages via `0x004a1560` first) to its `PC_Generic`
    /// stage screenshot sprite (`0x520..=0x538`), or `None` for non-classic / BTB stages.
    ///
    /// Provenance: rbr_sse_non4gb:0x0053f7d0, rbr_sse_non4gb:0x004a1560
    #[must_use]
    pub const fn stage_screenshot_sprite_for_track_id(track_id: u32) -> Option<usize> {
        let (base_id, _) = retail_base_track_id(track_id);
        match base_id {
            10 => Some(0x520),
            11 => Some(0x521),
            12 => Some(0x522),
            13 => Some(0x523),
            20 => Some(0x524),
            21 => Some(0x525),
            22 => Some(0x526),
            23 => Some(0x527),
            31 => Some(0x528),
            32 => Some(0x529),
            33 => Some(0x52a),
            34 => Some(0x52b),
            41 => Some(0x52c),
            42 => Some(0x52d),
            43 => Some(0x52e),
            44 => Some(0x52f),
            51 => Some(0x530),
            52 => Some(0x531),
            53 => Some(0x532),
            54 => Some(0x533),
            61 => Some(0x534),
            62 => Some(0x535),
            63 => Some(0x536),
            64 => Some(0x537),
            71 => Some(0x538),
            _ => None,
        }
    }

    /// Returns every retail menu sprite index needed for Tier 4A (`PC_Generic_*.bnk`),
    /// including chrome, icons, logos, flags, weather, tyres, keycaps, and all 25 classic
    /// stage screenshots (`0x520..=0x538`).
    #[must_use]
    pub fn all_menu_sprite_ids() -> Vec<usize> {
        let mut out = Vec::with_capacity(180);
        out.extend_from_slice(&[
            SOLID_WHITE,
            SHADOW_CORNER,
            SHADOW_EDGE_RIGHT,
            SHADOW_EDGE_BOTTOM,
            PANEL_CORNER_LARGE,
            PANEL_CORNER_SMALL,
            POINTER_TRIANGLE,
            CARET_RIGHT,
            ARROW_RIGHT,
            BOX_SQUARE,
            ARROW_UP,
            BEVEL_DOT,
            BANNER_PLATE_SM,
            BANNER_PLATE_LG,
            LOADING_DOT,
            RADAR_BEACON,
            RBR_LOGO_TOP,
            RBR_LOGO_BOTTOM,
            EAX_LOGO,
            GEAR_SHIFT_ICON,
            WORLD_MAP,
        ]);
        out.extend_from_slice(&FOOTER_KEYCAPS);
        out.extend(0x4c3..=0x4e1); // 31 category/page icons
        out.extend(0x4e3..=0x4e8); // banner plates & ticks
        out.extend(0x11e..=0x128); // 11 country/language flags
        out.extend(0x519..=0x51f); // 7 small car badges
        out.extend(0x4ed..=0x4f3); // 7 large team logos
        out.extend(0x50d..=0x512); // 6 rally emblems
        out.extend(0x53b..=0x541); // 7 tyre illustrations
        out.extend(0x545..=0x54b); // 7 weather icons
        out.extend(STAGE_SCREENSHOT_FIRST..=STAGE_SCREENSHOT_LAST); // 25 classic stage screenshots
        out
    }
}

/// Warthog 8-color retail menu palette (`rbr_sse_non4gb:0x004a86e0`, `0x00411ac0`,
/// `0x007c3628..0x007c36a4`).
///
/// Colors are stored in Warthog's native PS2-era `[0.0 .. 2.0]` RGBA float space:
/// - `CPC_View::DrawRect` (`0x00472ee0`, vtable `+0xb0`, solid white sprite `0x129` ONLY) multiplies
///   RGB by `0.5` (`[0x795e18]`) before packing via `0x00472490` (leaving A intact).
/// - `CPC_View::BlitSprite` (`0x00472e90`, vtable `+0xa8`, BOTH unscaled & scaled sprites) and
///   `CPC_View::DrawBitmapText` (`0x004728f0`) pass RGB directly into `0x00472490` with NO `* 0.5`;
///   retail `0x00472490` packs `(_ftol2(ch * 255.0f)) & 0xff` unclamped, while
///   [`Self::to_sprite_srgb`] safely clamps `[0.0 .. 1.0]` for linear shader rendering.
///
/// Provenance: rbr_sse_non4gb:0x004a86e0, rbr_sse_non4gb:0x00411ac0, rbr_sse_non4gb:0x00411950, rbr_sse_non4gb:0x00472ee0, rbr_sse_non4gb:0x00472e90, rbr_sse_non4gb:0x00472490
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RetailMenuColors {
    /// Preset 0: `MenuBackground` (`0x007c3668`).
    pub menu_background: [f32; 4],
    /// Preset 1: `MenuSelection` (`0x007c3628`, effective crimson `#B32B2B`).
    pub menu_selection: [f32; 4],
    /// Preset 2: `MenuIcon` (`0x007c3678`, effective `#4E4E4E` sprite / `#272727` rect).
    pub menu_icon: [f32; 4],
    /// Preset 3: `MenuText` (`0x007c3688`, white).
    pub menu_text: [f32; 4],
    /// Preset 4: `MenuHeading` (`0x007c3658`, Warthog heading blue `#3F3F7F` rect / `#7F7FFF` text).
    pub menu_heading: [f32; 4],
    /// Preset 5: `MenuIngame` (`0x007c3698`, `0.5` alpha black pause/modal scrim).
    pub menu_ingame: [f32; 4],
    /// Preset 6: `MenuCellLit` (`0x007c3638`, alternating table row A `#2F2F2F`).
    pub menu_cell_lit: [f32; 4],
    /// Preset 7: `MenuCellUnlit` (`0x007c3648`, alternating table row B `#2A2A2A`).
    pub menu_cell_unlit: [f32; 4],
}

impl Default for RetailMenuColors {
    fn default() -> Self {
        Self::retail_default()
    }
}

impl RetailMenuColors {
    /// Hardcoded retail fallback presets initialized by `CView::CView` (`rbr_sse_non4gb:0x004a86e0`)
    /// when optional `Misc\Colors.ini` is absent (the standard shipped RBR 1.02 / RSF state).
    #[must_use]
    pub const fn retail_default() -> Self {
        Self {
            menu_background: [0.0, 0.0, 0.0, 2.0],
            menu_selection: [1.408_125, 0.343_75, 0.343_75, 2.0],
            menu_icon: [0.309, 0.309, 0.309, 2.0],
            menu_text: [2.0, 2.0, 2.0, 2.0],
            menu_heading: [0.5, 0.5, 1.0, 2.0],
            menu_ingame: [0.0, 0.0, 0.0, 0.5],
            menu_cell_lit: [0.375, 0.375, 0.375, 2.0],
            menu_cell_unlit: [0.335, 0.335, 0.335, 2.0],
        }
    }

    /// Loads optional `Misc/Colors.ini` overrides from `game_root` (matching `0x004a86e0` ->
    /// `0x00411ac0` `CIniFile::GetColor4f`), falling back per key to [`Self::retail_default`].
    #[must_use]
    pub fn load(game_root: Option<&Path>) -> Self {
        let mut out = Self::retail_default();
        let Some(root) = game_root else {
            return out;
        };
        let Some(path) = resolve_path_ci(root, "Misc/Colors.ini") else {
            return out;
        };
        let Ok(bytes) = fs::read(path) else {
            return out;
        };
        out.apply_ini_bytes(&bytes);
        out
    }

    /// Applies valid 4-float color overrides from a `Misc/Colors.ini` payload matching retail
    /// `CIniFile` (`rbr_sse_non4gb:0x00410a70`, `0x00410b10`, `0x00411950`, `0x00411ac0`):
    /// - Raw `line[0] == '['` section headers with non-empty, untrimmed inner name (`[Color]` exact)
    /// - Key/value split on `=`, trimming `" \t\r\n\""` (`0x0078f684`), case-sensitive key match
    /// - Strict whitespace `sscanf(raw, "%f %f %f %f", ...)` requiring the first 4 whitespace tokens
    ///   to parse as finite floats (`eax == 4` at `0x004119d4`); a later malformed duplicate key
    ///   inside `[Color]` overwrites the earlier `std::map` entry and resets the slot to default.
    pub fn apply_ini_bytes(&mut self, bytes: &[u8]) {
        let defaults = Self::retail_default();
        let text = String::from_utf8_lossy(bytes);
        let mut in_color_section = false;
        const TRIM_CHARS: &[char] = &[' ', '\t', '\r', '\n', '"'];
        // Exact `RichardBurnsRally_SSE.exe!0x004119cb` (`A1-O1-7`): `sscanf(raw, "%f %f %f %f", ...)`
        // parses 4 sequential float prefixes separated by optional ASCII whitespace, accepting attached
        // suffixes after the 4th float (e.g. `0.1 0.2 0.3 0.4;comment`) while failing if any of the
        // first 3 floats is followed by non-numeric text (e.g. `0.1 0.2abc 0.3 0.4`).
        let parse_strict_c4 = |raw: &str| -> Option<[f32; 4]> {
            let mut rest = raw;
            let mut vals = [0.0f32; 4];
            for slot in &mut vals {
                rest = rest.trim_start_matches(|c: char| c.is_ascii_whitespace());
                let b = rest.as_bytes();
                let mut i = 0;
                if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
                    i += 1;
                }
                let mut has_digits = false;
                while i < b.len() && b[i].is_ascii_digit() {
                    has_digits = true;
                    i += 1;
                }
                if i < b.len() && b[i] == b'.' {
                    i += 1;
                    while i < b.len() && b[i].is_ascii_digit() {
                        has_digits = true;
                        i += 1;
                    }
                }
                if !has_digits {
                    return None;
                }
                let mut end = i;
                if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
                    let mut j = i + 1;
                    if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
                        j += 1;
                    }
                    let exp_start = j;
                    while j < b.len() && b[j].is_ascii_digit() {
                        j += 1;
                    }
                    if j > exp_start {
                        end = j;
                    }
                }
                let v = rest[..end].parse::<f32>().ok()?;
                if !v.is_finite() {
                    return None;
                }
                *slot = v;
                rest = &rest[end..];
            }
            Some(vals)
        };
        for raw_line in text.lines() {
            let trimmed = raw_line.trim();
            if trimmed.is_empty() || trimmed.starts_with(';') || trimmed.starts_with('#') {
                continue;
            }
            // Retail `0x00410a70`: checks raw `line[0] == '['` without leading or inner trim and
            // requires inner section name length `>= 1` (`[]`, `  [Color]`, `[ Color ]` ignored).
            if let Some(rest) = raw_line.strip_prefix('[')
                && let Some(end_idx) = rest.find(']')
                && end_idx >= 1
            {
                in_color_section = &rest[..end_idx] == "Color";
                continue;
            }
            if !in_color_section {
                continue;
            }
            let Some((k, v)) = raw_line.split_once('=') else {
                continue;
            };
            let key = k.trim_matches(TRIM_CHARS);
            let val = v.trim_matches(TRIM_CHARS);
            let parsed = parse_strict_c4(val);
            match key {
                "MenuBackground" => self.menu_background = parsed.unwrap_or(defaults.menu_background),
                "MenuSelection" => self.menu_selection = parsed.unwrap_or(defaults.menu_selection),
                "MenuIcon" => self.menu_icon = parsed.unwrap_or(defaults.menu_icon),
                "MenuText" => self.menu_text = parsed.unwrap_or(defaults.menu_text),
                "MenuHeading" => self.menu_heading = parsed.unwrap_or(defaults.menu_heading),
                "MenuIngame" => self.menu_ingame = parsed.unwrap_or(defaults.menu_ingame),
                "MenuCellLit" => self.menu_cell_lit = parsed.unwrap_or(defaults.menu_cell_lit),
                "MenuCellUnlit" => self.menu_cell_unlit = parsed.unwrap_or(defaults.menu_cell_unlit),
                _ => {}
            }
        }
    }

    /// Converts a `[0.0..2.0]` retail preset into effective sRGB `[0.0..1.0]` RGBA for
    /// `CPC_View::DrawRect` (`0x00472ee0`, solid sprite `0x129` ONLY: `RGB * 0.5`, `A` clamped `[0, 1]`).
    #[must_use]
    pub fn to_rect_srgb(raw: [f32; 4]) -> [f32; 4] {
        [
            (raw[0] * 0.5).clamp(0.0, 1.0),
            (raw[1] * 0.5).clamp(0.0, 1.0),
            (raw[2] * 0.5).clamp(0.0, 1.0),
            raw[3].clamp(0.0, 1.0),
        ]
    }

    /// Converts a `[0.0..2.0]` retail preset into effective sRGB `[0.0..1.0]` RGBA for
    /// `CPC_View::BlitSprite` (both unscaled & scaled, `0x00472e90`) and `DrawBitmapText`
    /// (`0x004728f0` -> `0x00472490`: NO `* 0.5`; safely clamps `[0, 1]` instead of modulo-256 wrap).
    #[must_use]
    pub fn to_sprite_srgb(raw: [f32; 4]) -> [f32; 4] {
        [
            raw[0].clamp(0.0, 1.0),
            raw[1].clamp(0.0, 1.0),
            raw[2].clamp(0.0, 1.0),
            raw[3].clamp(0.0, 1.0),
        ]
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

    /// Retail inter-glyph horizontal spacing in `640×480` virtual units (`1.0` for Font 0,
    /// `2.0` for Font 1 & Font 3; `rbr_sse_non4gb:0x00470090`, scaled by `ScaleX` in `0x00472b50`).
    #[must_use]
    pub const fn letter_spacing_px(self) -> f32 {
        match self {
            Self::SmallFont0 => 1.0,
            Self::LargeFont1 | Self::TimerDisplayFont3 => 2.0,
        }
    }

    /// Converts [`Self::letter_spacing_px`] from `640×480` virtual units into authored bank pixels
    /// for a `PC_Generic_<bank_res_w>.bnk` sheet (`spacing * (bank_res_w / 640.0)`, matching
    /// `CPC_View::ScaleX` at `rbr_sse_non4gb:0x00472b50..0x00472b8b`).
    #[must_use]
    pub fn letter_spacing_bank_px(self, bank_res_w: f32) -> f32 {
        self.letter_spacing_px() * (bank_res_w.max(640.0) / 640.0)
    }

    /// Infers the authored horizontal bank resolution (`1280`, `1024`, `800`, or `640`) from a
    /// `PC_Generic_*.bnk` filename, defaulting to `640.0` if unrecognized.
    #[must_use]
    pub fn bank_res_w_from_filename(bank_name: &str) -> f32 {
        let lower = bank_name.to_ascii_lowercase();
        if lower.contains("1280") {
            1280.0
        } else if lower.contains("1024") {
            1024.0
        } else if lower.contains("800") {
            800.0
        } else {
            640.0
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

        // Tier 4A: every retail menu sprite + all 25 classic stage screenshots must resolve cleanly.
        for idx in menu_sprites::all_menu_sprite_ids() {
            assert!(
                best_bank.get_sprite(idx).is_some(),
                "PC_Generic_1280.bnk missing Tier 4A menu sprite 0x{idx:03x}"
            );
        }
    }

    #[test]
    fn tier4a_menu_screenshot_lookup_and_colors_ini_parity() {
        // Exact `CScreenshotUI` (`0x0053f7d0..0x0053faea`) forward + reverse stage screenshot mapping.
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(10), Some(0x520));
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(14), Some(0x520)); // reverse -> 10
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(31), Some(0x528));
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(36), Some(0x52b)); // reverse -> 34
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(41), Some(0x52c));
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(46), Some(0x52c)); // reverse -> 41
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(64), Some(0x537));
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(66), Some(0x536)); // reverse -> 63
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(71), Some(0x538));
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(30), None);
        assert_eq!(menu_sprites::stage_screenshot_sprite_for_track_id(999), None);

        // `CView::CView` (`0x004a86e0`) default crimson selection & `DrawRect` `* 0.5` RGB halving.
        let mut colors = RetailMenuColors::retail_default();
        let sel_rect = RetailMenuColors::to_rect_srgb(colors.menu_selection);
        assert!((sel_rect[0] - 0.704_062_5).abs() < 1e-6);
        assert!((sel_rect[1] - 0.171_875).abs() < 1e-6);
        assert!((sel_rect[2] - 0.171_875).abs() < 1e-6);
        assert!((sel_rect[3] - 1.0).abs() < 1e-6);
        let head_sprite = RetailMenuColors::to_sprite_srgb(colors.menu_heading);
        assert!((head_sprite[0] - 0.5).abs() < 1e-6 && (head_sprite[2] - 1.0).abs() < 1e-6);

        // Optional `Misc/Colors.ini` override (`0x00411ac0` -> `0x00411950`: strict `[Color]` + 4 whitespace floats).
        let default_sel = colors.menu_selection;
        // Must ignore sectionless keys, wrong-case, leading-space `[Color]`, padded `[ Color ]`, commas, and leading garbage!
        colors.apply_ini_bytes(
            b"MenuSelection = 0.2 0.8 1.6 2.0\n  [Color]\nMenuSelection = 0.2 0.8 1.6 2.0\n[ Color ]\nMenuSelection = 0.2 0.8 1.6 2.0\n[color]\nMenuSelection = 0.2 0.8 1.6 2.0\n[Color]\nmenuselection = 0.2 0.8 1.6 2.0\nMenuSelection = 0.2, 0.8, 1.6, 2.0\nMenuSelection = bad 0.2 0.8 1.6 2.0\n[Other]\nMenuSelection = 0.2 0.8 1.6 2.0\n",
        );
        assert_eq!(
            colors.menu_selection, default_sel,
            "malformed, wrong-section, wrong-case, indented, or comma-separated Colors.ini entries must not override defaults"
        );
        // Retail `0x00410a70`/`0x00410b10`: `[]` does not exit `[Color]`, quotes (`0x78f684`) are stripped!
        colors.apply_ini_bytes(b"[Color]\n[]\n\"MenuSelection\" = \"0.2 0.8 1.6 2.0\"\n");
        let ov = RetailMenuColors::to_rect_srgb(colors.menu_selection);
        assert!((ov[0] - 0.1).abs() < 1e-6 && (ov[1] - 0.4).abs() < 1e-6 && (ov[2] - 0.8).abs() < 1e-6);
        let ov_spr = RetailMenuColors::to_sprite_srgb(colors.menu_selection);
        assert!((ov_spr[0] - 0.2).abs() < 1e-6 && (ov_spr[1] - 0.8).abs() < 1e-6 && (ov_spr[2] - 1.0).abs() < 1e-6);
        // Duplicate key overwrite (`std::map`): a later malformed override resets the slot back to default.
        colors.apply_ini_bytes(b"[Color]\nMenuSelection = 0.2 0.8 1.6 2.0\nMenuSelection = malformed\n");
        assert_eq!(colors.menu_selection, default_sel);

        // `T4A-F-4`: Retail 7-slot Career/Season team logos skip unused MG (`0x4ef`) and repeat Subaru (`0x4f2`).
        assert_eq!(
            menu_sprites::TEAM_LOGOS,
            [0x4ed, 0x4ee, 0x4f0, 0x4f1, 0x4f2, 0x4f3, 0x4f2]
        );
        assert_eq!(menu_sprites::TEAM_LOGO_MG, 0x4ef);

        // `T4A-R-5`: Retail bitmap letter spacing scales by `bank_res_w / 640.0` (`0x00472b50`).
        assert_eq!(RetailBitmapFont::SmallFont0.letter_spacing_bank_px(1280.0), 2.0);
        assert_eq!(RetailBitmapFont::LargeFont1.letter_spacing_bank_px(1280.0), 4.0);
        assert_eq!(RetailBitmapFont::SmallFont0.letter_spacing_bank_px(640.0), 1.0);
        assert_eq!(RetailBitmapFont::bank_res_w_from_filename("PC_Generic_1280.bnk"), 1280.0);
        assert_eq!(RetailBitmapFont::bank_res_w_from_filename("PC_Generic_1024.bnk"), 1024.0);
    }
}
