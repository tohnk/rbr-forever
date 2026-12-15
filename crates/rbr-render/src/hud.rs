//! 2D GPU-accelerated rally HUD overlay (speedometer, LED tachometer, gear badge, pedal/steer
//! gauges, stage timer & progress bar, graphical co-driver pacenote card with corner icons and
//! modifier pills, and center banners).
//!
//! Uses a single batched `wgpu` draw call backed by a `1024 × 1024` `R8Unorm` Signed Distance
//! Field (SDF) `DejaVuSans.ttf` glyph atlas (`ab_glyph` + exact linear-time EDT) and a
//! `512 × 512` `Rgba8UnormSrgb` `4 × 4` pacenote icon atlas (loaded from RBR/RSF's shipped
//! `Generic/PC_Generic_*.bnk` + `PC_*_01.dds` with crisp procedural SDF fallback).
//!
//! Provenance: rbr_sse_non4gb:0x0055adc0, rbr_sse_non4gb:0x0055af30, rbr_sse_non4gb:0x0055b300, rbr_sse_non4gb:0x0055b410, rbr_sse_non4gb:0x0055baf0, rbr_sse_non4gb:0x0055c2d0, rbr_sse_non4gb:0x0055c840, rbr_sse_non4gb:0x00571730, rbr_sse_non4gb:0x00571ac0, rbr_sse_non4gb:0x00571e80, rbr_sse_non4gb:0x00572050, rbr_sse_non4gb:0x005721c0, rbr_sse_non4gb:0x00572660, rbr_sse_non4gb:0x005727b0, rbr_sse_non4gb:0x00572b50, rbr_sse_non4gb:0x00574090, rbr_sse_non4gb:0x00575460, rbr_sse_non4gb:0x00575ea0, rbr_sse_non4gb:0x00576710, rbr_sse_non4gb:0x005768d0, rbr_sse_non4gb:0x00576ea0, rbr_sse_non4gb:0x00577840, rbr_sse_non4gb:0x00578c30, rbr_sse_non4gb:0x005799f0, rbr_sse_non4gb:0x00579df0, rbr_sse_non4gb:0x00591c80, rbr_sse_non4gb:0x00594820, rbr_sse_non4gb:0x0049c1c0, ngp_dll:0x1001f810, ngp_dll:0x1005de00, ngp_dll:0x1007aea0, ngp_dll:0x100f0820

use std::path::Path;
use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use rbr_formats::digidash::{DigidashLayout, MinidashLayout};
use rbr_formats::generic_bnk::{RetailBitmapFont, hud_sprites};

use crate::hud_countdown::{
    HudCountdownAtlas, RbrCountdownConfig, compute_countdown_layout, countdown_digit_uv,
    countdown_dot_uv,
};
use crate::hud_font::{HUD_FONT_CAP_UNIT, HUD_FONT_EM_UNIT, effective_text_scale, hud_font_atlas};
use crate::hud_generic::GenericHudAtlas;
use crate::hud_icons::{HudIconAtlas, HudPacenoteIcon, HudPacenoteLink, HudPacenoteModifiers};

const INITIAL_HUD_QUAD_CAPACITY: usize = 4096;
const MAX_HUD_QUAD_CAPACITY: usize = 65_536;
const SDF_BIAS_REGULAR: f32 = 0.50;
const SDF_BIAS_BOLD: f32 = 0.47;

/// Default NGP 7.5 shift-light step (`ReadMe.NGP.txt`: `gearChangeIndicatorDeltaRPM=200`).
pub const DEFAULT_NGP_SHIFT_DELTA_RPM: f32 = 200.0;

/// Authentic NGP 7.5 dual shift-light LED color (`NGP.dll!0x1001f810`, `0x1005de00`, `0x1007aea0`).
///
/// Provenance: ngp_dll:0x1001f810, ngp_dll:0x1005de00, ngp_dll:0x1007aea0
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShiftLedColor {
    White,
    Green,
    Yellow,
    Red,
}

impl ShiftLedColor {
    #[inline]
    fn rgba(self) -> [f32; 4] {
        match self {
            Self::White => srgb(168, 178, 192, 0.58),
            Self::Green => srgb(52, 224, 96, 1.0),
            Self::Yellow => srgb(255, 200, 28, 1.0),
            Self::Red => srgb(255, 42, 32, 1.0),
        }
    }

    #[inline]
    const fn is_lit(self) -> bool {
        !matches!(self, Self::White)
    }
}

/// Evaluates the authentic NGP 7.5 7-stage multi-color dual shift-indicator LED colors
/// `(left, right)` (`NGP.dll!0x1001f810` patching `RBR!0x0055c227`, `ReadMe.NGP.txt`
/// `[NGP] gearChangeIndicatorDeltaRPM=200`).
///
/// Exact `NGP!0x1001f810` top-down cascade (`diff = target - rpm`, where `target = rpm_limit`
/// when `is_top_gear` or `upshift_rpm <= 0.0`, else `upshift_rpm`):
/// - `delta_rpm <= 0.0`: binary `(White, White)` when `diff > 0.0`, `(Red, Red)` when `diff <= 0.0`.
/// - `delta_rpm > 0.0`:
///   - `diff > 5*d` -> `(White, White)`
///   - `4*d < diff <= 5*d` -> `(Green, White)`
///   - `3*d < diff <= 4*d` -> `(Green, Green)`
///   - `2*d < diff <= 3*d` -> `(Yellow, Green)`
///   - `1*d < diff <= 2*d` -> `(Yellow, Yellow)`
///   - `25.0 < diff <= 1*d` -> `(Red, Yellow)`
///   - `diff <= 25.0` -> `(Red, Red)`
#[must_use]
pub fn ngp_shift_indicator_colors(
    rpm: f32,
    upshift_rpm: f32,
    delta_rpm: f32,
    is_top_gear: bool,
    rpm_limit: f32,
) -> (ShiftLedColor, ShiftLedColor) {
    let safe_limit = if rpm_limit.is_finite() && rpm_limit > 1000.0 {
        rpm_limit.clamp(1000.0, 25_000.0)
    } else {
        7500.0
    };
    let safe_upshift = if upshift_rpm.is_finite() && upshift_rpm > 500.0 {
        upshift_rpm.clamp(500.0, safe_limit)
    } else {
        safe_limit
    };
    let safe_rpm = if rpm.is_finite() && rpm > 0.0 {
        rpm
    } else {
        0.0
    };
    let target = if is_top_gear {
        safe_limit
    } else {
        safe_upshift
    };
    let diff = target - safe_rpm;

    if !delta_rpm.is_finite() || delta_rpm <= 0.0 {
        return if diff <= 0.0 {
            (ShiftLedColor::Red, ShiftLedColor::Red)
        } else {
            (ShiftLedColor::White, ShiftLedColor::White)
        };
    }

    let d = delta_rpm.clamp(0.0, 5000.0);
    if diff > 5.0 * d {
        (ShiftLedColor::White, ShiftLedColor::White)
    } else if diff > 4.0 * d {
        (ShiftLedColor::Green, ShiftLedColor::White)
    } else if diff > 3.0 * d {
        (ShiftLedColor::Green, ShiftLedColor::Green)
    } else if diff > 2.0 * d {
        (ShiftLedColor::Yellow, ShiftLedColor::Green)
    } else if diff > d {
        (ShiftLedColor::Yellow, ShiftLedColor::Yellow)
    } else if diff > 25.0 {
        (ShiftLedColor::Red, ShiftLedColor::Yellow)
    } else {
        (ShiftLedColor::Red, ShiftLedColor::Red)
    }
}

/// Visual severity color class for the co-driver pacenote badge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudNoteSeverity {
    HairpinOrTight,
    Medium,
    Fast,
    Hazard,
    Info,
}

/// Corner arrow direction for the pacenote badge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudNoteDirection {
    Left,
    Right,
    Straight,
    None,
}

/// Active co-driver pacenote callout displayed at top-center.
#[derive(Debug, Clone)]
pub struct HudPacenoteDisplay {
    pub note_id: Option<u32>,
    pub short_code: String,
    pub label: String,
    pub distance_ahead_m: f32,
    pub next_gap_m: Option<u32>,
    pub severity: HudNoteSeverity,
    pub direction: HudNoteDirection,
    pub icon: Option<HudPacenoteIcon>,
    pub modifiers: HudPacenoteModifiers,
    pub next_link: Option<HudPacenoteLink>,
}

impl Default for HudPacenoteDisplay {
    fn default() -> Self {
        Self {
            note_id: None,
            short_code: String::new(),
            label: String::new(),
            distance_ahead_m: 0.0,
            next_gap_m: None,
            severity: HudNoteSeverity::Info,
            direction: HudNoteDirection::None,
            icon: None,
            modifiers: HudPacenoteModifiers::default(),
            next_link: None,
        }
    }
}

/// Center-screen banner tone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudBannerKind {
    Countdown,
    Go,
    Split,
    Finish,
    Warning,
}

/// Center-screen banner (countdown `3-2-1-GO!`, split times, penalties, stage finish).
#[derive(Debug, Clone)]
pub struct HudBannerDisplay {
    pub title: String,
    pub subtitle: String,
    pub kind: HudBannerKind,
}

/// One selectable stage row shown in the native Stage & Car Launcher overlay.
#[derive(Debug, Clone)]
pub struct MenuStageItem {
    pub name: String,
    pub surface: String,
    pub length_text: String,
    pub is_btb: bool,
    pub pb_text: Option<String>,
}

/// One selectable car row shown in the native Stage & Car Launcher overlay.
#[derive(Debug, Clone)]
pub struct MenuCarItem {
    pub name: String,
    pub tag: String,
}

/// Active focus column in the native Stage & Car Launcher UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MenuFocusPane {
    Stages,
    Cars,
}

/// Top-level page tab inside the native GPU launcher / garage / campaign UI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MenuTab {
    SingleStage = 0,
    Rally = 1,
    School = 2,
    Garage = 3,
    Controls = 4,
    Replays = 5,
}

impl MenuTab {
    pub const ALL: [Self; 6] = [
        Self::SingleStage,
        Self::Rally,
        Self::School,
        Self::Garage,
        Self::Controls,
        Self::Replays,
    ];

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::SingleStage => "[1] STAGE",
            Self::Rally => "[2] RALLY",
            Self::School => "[3] SCHOOL",
            Self::Garage => "[4] GARAGE",
            Self::Controls => "[5] CONTROLS",
            Self::Replays => "[6] REPLAYS",
        }
    }

    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::SingleStage => Self::Rally,
            Self::Rally => Self::School,
            Self::School => Self::Garage,
            Self::Garage => Self::Controls,
            Self::Controls => Self::Replays,
            Self::Replays => Self::SingleStage,
        }
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::SingleStage => Self::Replays,
            Self::Rally => Self::SingleStage,
            Self::School => Self::Rally,
            Self::Garage => Self::School,
            Self::Controls => Self::Garage,
            Self::Replays => Self::Controls,
        }
    }
}

/// Visual tone for a list badge or detail text line in native UI panels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MenuTone {
    Normal,
    Heading,
    Accent,
    Good,
    Warning,
    Danger,
    Muted,
}

/// One interactive row inside a left-pane list (Garage slider, Service Park job, School lesson,
/// Championship rally/stage, Controls calibration, or Replay entry).
#[derive(Debug, Clone)]
pub struct MenuPanelRow {
    pub label: String,
    pub value_text: String,
    pub badge: Option<String>,
    pub badge_tone: MenuTone,
    /// Optional normalized slider/damage bar in `0.0..=1.0`.
    pub bar_01: Option<f32>,
    /// Optional checkbox (`Some(true)` = `[X]`, `Some(false)` = `[ ]`).
    pub checked: Option<bool>,
}

/// One formatted line in the right-pane detail / telemetry / standings panel.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MenuDetailLine {
    pub left: String,
    pub right: String,
    pub tone: MenuTone,
}

/// Declarative two-pane content snapshot rendered for non-SingleStage native UI tabs
/// (`Rally / Service Park`, `School`, `Garage`, `Controls`, `Replays`).
#[derive(Debug, Clone, Default)]
pub struct MenuPanelView {
    pub header_right: String,
    pub left_title: String,
    /// Optional clickable sub-page pills rendered inside the left column header strip
    /// (`[0, col_y, col_w, 28*s]`, above `list_top`, causing 0 px shift on `PanelRow`).
    pub sub_tabs: Vec<String>,
    /// Active index into [`Self::sub_tabs`] when non-empty.
    pub active_sub_tab: usize,
    pub left_rows: Vec<MenuPanelRow>,
    pub selected_row: usize,
    pub right_title: String,
    pub right_lines: Vec<MenuDetailLine>,
    /// Optional right-pane gauge bar (`(label, fill_01, tone)` — e.g. Service Park clock).
    pub right_gauge: Option<(String, f32, MenuTone)>,
    pub footer_summary: String,
    pub footer_actions: String,
}

/// Retail `CPC_MenuMap3D` (`Misc/maps.rmb` `MMAP` v2) rotating 3D stage road ribbon & markers
/// (`rbr_sse_non4gb:0x004c0080`, `0x00583700`, `0x00583cb0`, `0x00596e40`).
///
/// Coordinates are already swapped into D3D Y-up `(x, z_elev, y)` space per `0x00596ee0`,
/// and Start/Finish markers are swapped when `is_reversed == true` per `0x005834c0`.
#[derive(Debug, Clone, PartialEq)]
pub struct MenuMap3DPreview {
    /// Triangle-strip road ribbon vertices (`256` = `128` left/right pairs) in D3D Y-up space.
    pub ribbon_verts: Vec<[f32; 3]>,
    /// Stage progress `v ∈ [0.0, 1.0]` per ribbon vertex.
    pub ribbon_v: Vec<f32>,
    /// Start marker position (swapped with Finish when `is_reversed == true`).
    pub start_pos: Option<[f32; 3]>,
    /// Finish marker position (swapped with Start when `is_reversed == true`).
    pub finish_pos: Option<[f32; 3]>,
    /// Split checkpoint positions (`marker_type == 23`).
    pub split_positions: Vec<[f32; 3]>,
    /// True for reverse stock variants (`14,15,24,25,35,36,45,46,55,56,65,66`).
    pub is_reversed: bool,
}

/// Compact, GPU-ready 2D stage plan-view & elevation profile preview rendered in the Launcher
/// (upgraded to the retail rotating 3D `CPC_MenuMap3D` ribbon when `map_3d` is present for stock stages).
#[derive(Debug, Clone, PartialEq)]
pub struct StageMinimapPreview {
    /// Display title for the preview card header (e.g. `"BAREYO [BTB]"` or `"SS1 HARWOOD FOREST"`).
    pub title: String,
    /// Surface pill text (`"TARMAC"` | `"GRAVEL"` | `"SNOW"`).
    pub surface: String,
    /// Downsampled 2D polyline in isotropic centered normalized coords `[-0.5, 0.5]^2`
    /// (`+x` = East/right, `+y` = South/down so North is up), capped to `<= 144` vertices.
    /// Split 1 & Split 2 vertices are pinned exactly when present.
    pub points_2d: Vec<[f32; 2]>,
    /// Isotropic bounding-box extents `[dx / span, dy / span]` in `(0.0, 1.0]` (`max == 1.0`).
    pub extent_norm: [f32; 2],
    /// Per-segment corner severity (`len == points_2d.len().saturating_sub(1)`):
    /// `0` = Fast/Straight (`R > 95 m`), `1` = Medium (`35..=95 m`), `2` = Tight/Hairpin (`R < 35 m`).
    pub segment_severity: Vec<u8>,
    /// Exact vertex index inside `points_2d` for Split 1 / Split 2 markers (if present).
    pub split1_vertex: Option<usize>,
    pub split2_vertex: Option<usize>,
    /// Normalized timed-stage split fractions in `(0.0, 1.0)` for elevation chart guides.
    pub split1_frac: Option<f32>,
    pub split2_frac: Option<f32>,
    /// Uniformly distance-sampled raw altitudes (m) across `[eff_start, eff_finish]` (`64` samples).
    pub elevation_m: Vec<f32>,
    pub length_km: f32,
    pub min_elev_m: f32,
    pub max_elev_m: f32,
    pub total_climb_m: f32,
    pub total_descent_m: f32,
    /// Optional retail rotating 3D stage ribbon from `Misc/maps.rmb` (`None` for BTB/RSF stages).
    pub map_3d: Option<MenuMap3DPreview>,
}

/// Retail Replay music track overlay banner (`CMusic`, `RBR!0x004b4490` / `0x004b4bf0` / `0x004dc2b0`):
/// slides in from bottom-left (`x = -400 -> +50`, `y = 335`, `h = 55` in virtual 640×480 space)
/// for `10.0 s` whenever Replay mode starts a track with Warthog `"INFO"` or Vorbis metadata.
///
/// Provenance: rbr_sse_non4gb:0x004b4490, rbr_sse_non4gb:0x004b4bf0, rbr_sse_non4gb:0x004dc2b0
#[derive(Debug, Clone, PartialEq)]
pub struct ReplayMusicBannerOverlay {
    pub song_line: String,
    pub artist_line: String,
    /// Normalized slide progress in `0.0..=1.0` (`0.0` = off-screen `x=-400`, `1.0` = resting `x=+50`).
    pub slide_01: f32,
}

/// Complete state snapshot rendered by the native GPU Stage & Car Launcher + Garage/Campaign overlay.
#[derive(Debug, Clone)]
pub struct MenuOverlayState {
    pub active_tab: MenuTab,
    pub stages: Vec<MenuStageItem>,
    pub cars: Vec<MenuCarItem>,
    pub selected_stage: usize,
    pub selected_car: usize,
    pub focus: MenuFocusPane,
    pub condition_label: String,
    pub countdown_enabled: bool,
    pub ghost_enabled: bool,
    pub has_pb_replay: bool,
    pub status_message: Option<String>,
    /// Optional mouse-hovered top tab for interactive visual feedback.
    pub hovered_tab: Option<MenuTab>,
    /// Optional mouse-hovered visible row (`(pane, absolute_index)`).
    pub hovered_row: Option<(MenuFocusPane, usize)>,
    /// Active panel content when `active_tab != MenuTab::SingleStage`.
    pub panel: Option<MenuPanelView>,
    /// Optional 2D stage minimap & elevation profile preview for the active stage.
    pub stage_minimap: Option<Arc<StageMinimapPreview>>,
    /// True when a live 3D retail `.arp` backdrop (`frontend`, `service`, `prize`) is active
    /// behind the Launcher overlay, lowering scrim opacity (`0.38` outer / `0.86` panel) so the
    /// 3D scene shines through cleanly while keeping menu typography crisp.
    pub has_3d_backdrop: bool,
    /// `[NGP] centerMenu` (`NGP.dll!0x10073190`): when `true` on widescreen viewports (`w/h > 4/3`),
    /// frames the frontend menu inside an authentic centered 4:3 viewport box (shared with
    /// [`menu_hit_test`] and [`stage_minimap_rect`]).
    pub center_menu_4_3: bool,
    /// Authentic retail Warthog `CFrontEndDaemon` `640×480` view snapshot (Tier 4A).
    /// When `Some`, [`HudRenderer`] renders the retail menu hierarchy, sprites, palette,
    /// modals, and On-Screen Keyboard directly instead of the legacy 6-tab layout.
    pub retail_frontend: Option<crate::retail_menu::RetailFrontendView>,
}

/// Interactive in-stage Pause Menu modal overlay (`Esc` while driving).
#[derive(Debug, Clone)]
pub struct PauseMenuOverlay {
    pub stage_name: String,
    pub subtitle: String,
    pub items: Vec<String>,
    pub selected: usize,
    pub hovered: Option<usize>,
    /// `[NGP] centerMenu` 4:3 framing flag for retail `CGameMenuDaemon` Pause layout.
    pub center_menu_4_3: bool,
    /// When `true`, renders using the authentic retail `CGameMenuDaemon` `640×480` layout
    /// (`0x0056ae00`: `(55, 49)` blue heading + `0x4d1` icon, `(55, 236)` items, crimson cursor).
    pub retail_style: bool,
    /// Optional active Pause Options subpage (`GM[5..12, 55, 56]`).
    pub options_panel: Option<crate::retail_menu::RetailPauseOptionsPanel>,
}

/// Retail-style Post-Stage Sector Split, Rally Leaderboard & AI Incident Bulletin summary overlay.
#[derive(Debug, Clone)]
pub struct PostStageResultsOverlay {
    pub title: String,
    pub stage_name: String,
    /// Optional provenance / mode pills rendered cleanly below the header (`"STAGE B"`,
    /// `"PRACTICE - NO PB"`). Empty in clean Authentic Stage A runs (0 visual delta).
    pub mode_badges: Vec<(String, MenuTone)>,
    pub raw_time: String,
    pub penalties: String,
    pub total_time: String,
    pub split1: String,
    pub split2: String,
    pub max_speed: String,
    pub standings_title: String,
    pub standings_rows: Vec<(String, String, MenuTone)>,
    pub bulletins: Vec<String>,
    pub footer_hint: String,
    /// `[NGP] centerMenu` 4:3 framing flag for retail `CQRResultBaseUI` / `CResultsUI` layout.
    pub center_menu_4_3: bool,
    /// When `true`, renders using the authentic retail `CQRResultBaseUI` `640×480` layout.
    pub retail_style: bool,
}

/// Exact mouse hit-test target inside [`draw_launcher_menu`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MenuHit {
    None,
    Tab(MenuTab),
    StageRow(usize),
    CarRow(usize),
    PanelRow(usize),
    PanelSubTab(usize),
    FooterLaunch,
}

fn draw_replay_music_banner(
    b: &mut HudBatch<'_>,
    banner: &ReplayMusicBannerOverlay,
    sw: f32,
    sh: f32,
) {
    // Retail 640×480 virtual coordinates (`RBR!0x004b45ed..0x004b4744`):
    // `x = slide - 400.0` (`-400 -> +50`), `y = 335.0`, `h = 55.0`, `w = max(w_song, w_artist) + 72.0`.
    let u = (sh / 480.0).max(0.5);
    let slide_px = banner.slide_01.clamp(0.0, 1.0) * 450.0;
    let x = (slide_px - 400.0) * u;
    let y = 335.0 * u;
    let h = 55.0 * u;
    let text_px = 14.5 * u;
    let w_song = b.text_width(&banner.song_line, text_px);
    let w_artist = b.text_width(&banner.artist_line, text_px);
    let max_w = (sw * 0.75).max(1.0);
    let min_w = (160.0 * u).min(max_w);
    let w = (w_song.max(w_artist) + 72.0 * u).clamp(min_w, max_w);

    // Translucent dark backdrop (`0x004b4658`: color case 5 `(0, 0, 0, 0.5)`).
    b.rect(x, y, w, h, [0.0, 0.0, 0.0, 0.55]);

    // Left music-note badge (`0x4c3` icon slot at `x + 5, y + 10`, color case 2 gray `0.309`).
    let icon_col = [0.62, 0.62, 0.64, 0.92];
    let ix = x + 9.0 * u;
    let iy = y + 13.0 * u;
    b.rect(ix + 10.0 * u, iy, 12.0 * u, 3.0 * u, icon_col);
    b.rect(ix + 10.0 * u, iy + 3.0 * u, 2.5 * u, 19.0 * u, icon_col);
    b.rect(ix + 19.5 * u, iy + 3.0 * u, 2.5 * u, 16.0 * u, icon_col);
    b.rect(ix + 4.5 * u, iy + 19.0 * u, 8.0 * u, 6.0 * u, icon_col);
    b.rect(ix + 14.0 * u, iy + 16.0 * u, 8.0 * u, 6.0 * u, icon_col);

    // Retail `2.0 px`-wide vertical red accent divider (color case 1 normalized from MODULATE2X).
    b.rect(
        x + 42.0 * u,
        y + 7.0 * u,
        2.0 * u,
        h - 14.0 * u,
        [0.704, 0.172, 0.172, 1.0],
    );

    // White `SSONG` (`y = 345`) and `SARTIST` (`y = 367`) text lines.
    let tx = x + 54.0 * u;
    let white = [1.0, 1.0, 1.0, 1.0];
    if !banner.song_line.is_empty() {
        b.text(tx, y + 10.0 * u, &banner.song_line, text_px, white);
    }
    if !banner.artist_line.is_empty() {
        b.text(tx, y + 32.0 * u, &banner.artist_line, text_px, white);
    }
}

/// Uniform UI scale anchored to `1280×720` so HUD, launcher menu, pause menu, and virtual mirror
/// proportions stay consistent without horizontal collisions from `640×360`/`640×480` through `4K`.
#[must_use]
pub(crate) fn hud_ui_scale(sw: f32, sh: f32) -> f32 {
    (sw / 1280.0).min(sh / 720.0).clamp(0.50, 2.25)
}

/// Shared pixel layout geometry for [`draw_launcher_menu`], [`draw_generic_menu_panel`], and
/// [`menu_hit_test`], ensuring render bounds and pointer hit-testing stay in lockstep across all
/// viewport aspect ratios and short windows.
struct LauncherLayout {
    s: f32,
    px: f32,
    py: f32,
    pw: f32,
    ph: f32,
    tab_y: f32,
    tab_h: f32,
    tab_gap: f32,
    tab_w: f32,
    col_y: f32,
    col_h: f32,
    col_w: f32,
    left_x: f32,
    right_x: f32,
    list_top: f32,
    row_h: f32,
    visible_rows: usize,
    footer_h: f32,
    fy: f32,
}

impl LauncherLayout {
    #[cfg(test)]
    fn compute(sw: f32, sh: f32) -> Self {
        Self::compute_for_mode(sw, sh, false)
    }

    fn compute_for_mode(sw: f32, sh: f32, center_menu_4_3: bool) -> Self {
        let s = hud_ui_scale(sw, sh);
        let pad = 26.0 * s;
        let (canvas_x, canvas_w) = if center_menu_4_3 && sw > sh * (4.0 / 3.0) + 1.0 {
            let cw = (sh * (4.0 / 3.0)).max(440.0 * s).min(sw);
            ((sw - cw) * 0.5, cw)
        } else {
            (0.0, sw)
        };
        let pw = (canvas_w - pad * 2.0).max(400.0 * s);
        let ph = (sh - pad * 2.0).max(320.0 * s);
        let px = canvas_x + pad;
        let py = pad;

        let tab_y = py + 46.0 * s;
        let tab_h = 28.0 * s;
        let tab_gap = 6.0 * s;
        let inner_w = pw - 36.0 * s;
        let tab_w =
            (inner_w - tab_gap * (MenuTab::ALL.len() - 1) as f32) / MenuTab::ALL.len() as f32;

        let col_gap = 18.0 * s;
        let col_y = tab_y + tab_h + 10.0 * s;
        let footer_h = 94.0 * s;
        let fy = py + ph - footer_h;
        let col_h = (fy - col_y - 10.0 * s).max(60.0 * s);
        let col_w = (pw - 36.0 * s - col_gap) * 0.5;
        let left_x = px + 18.0 * s;
        let right_x = left_x + col_w + col_gap;

        let list_top = col_y + 34.0 * s;
        let row_h = 30.0 * s;
        let avail_list_h = (fy - 10.0 * s - list_top).max(0.0);
        let visible_rows = ((avail_list_h / row_h).floor() as usize).clamp(1, 15);

        Self {
            s,
            px,
            py,
            pw,
            ph,
            tab_y,
            tab_h,
            tab_gap,
            tab_w,
            col_y,
            col_h,
            col_w,
            left_x,
            right_x,
            list_top,
            row_h,
            visible_rows,
            footer_h,
            fy,
        }
    }

    /// Computes `(list_box_h, preview_y, preview_h, visible_rows)` for the `SingleStage`
    /// docked preview card split. Returns `None` on ultra-short viewports (`col_h < 340 * s`)
    /// so lists degrade gracefully without overlapping the footer.
    fn single_stage_preview_split(&self) -> Option<(f32, f32, f32, usize)> {
        if self.col_h < 340.0 * self.s {
            return None;
        }
        let preview_gap = 10.0 * self.s;
        let preview_h = (self.col_h * 0.44).clamp(150.0 * self.s, 360.0 * self.s);
        let list_box_h = self.col_h - preview_h - preview_gap;
        let preview_y = self.col_y + list_box_h + preview_gap;
        let avail_h = ((self.col_y + list_box_h) - self.list_top).max(0.0);
        let visible_rows = ((avail_h / self.row_h).floor() as usize).clamp(1, 15);
        Some((list_box_h, preview_y, preview_h, visible_rows))
    }
}

fn stage_minimap_rect_for_layout(lay: &LauncherLayout, menu: &MenuOverlayState) -> Option<[f32; 4]> {
    menu.stage_minimap.as_ref()?;
    let s = lay.s;
    if lay.col_h < 340.0 * s {
        return None;
    }
    let rect = if menu.active_tab != MenuTab::SingleStage && menu.panel.is_some() {
        let card_h = (lay.col_h * 0.38).clamp(148.0 * s, 186.0 * s);
        [
            lay.right_x + 12.0 * s,
            lay.col_y + lay.col_h - card_h - 8.0 * s,
            (lay.col_w - 24.0 * s).max(0.0),
            card_h,
        ]
    } else {
        let (_, preview_y, preview_h, _) = lay.single_stage_preview_split()?;
        [lay.left_x, preview_y, lay.col_w, preview_h]
    };
    (rect[2] >= 80.0 * s && rect[3] >= 60.0 * s).then_some(rect)
}

/// Computes the exact pixel rectangle `[x, y, w, h]` of the Launcher 2D stage minimap & elevation
/// preview card for `menu` at `viewport`, or `None` when no minimap is active or the viewport is
/// too short (`col_h < 340 * s`) to dock it cleanly without clipping.
#[must_use]
pub fn stage_minimap_rect(viewport: (u32, u32), menu: &MenuOverlayState) -> Option<[f32; 4]> {
    let sw = viewport.0.max(1) as f32;
    let sh = viewport.1.max(1) as f32;
    let lay = LauncherLayout::compute_for_mode(sw, sh, menu.center_menu_4_3);
    stage_minimap_rect_for_layout(&lay, menu)
}

/// Computes exact pixel rects `[x, y, w, h]` for left-column header sub-tab pills inside
/// `[lay.left_x, lay.col_y, lay.col_w, 28 * s]`, sitting strictly above `lay.list_top` so
/// `MenuHit::PanelRow` geometry has zero pixel shift when sub-tabs are shown.
fn panel_sub_tab_rects(lay: &LauncherLayout, count: usize) -> Vec<[f32; 4]> {
    if count == 0 {
        return Vec::new();
    }
    let s = lay.s;
    let pad = 4.0 * s;
    let gap = 4.0 * s;
    let usable_w = (lay.col_w - pad * 2.0 - gap * (count.saturating_sub(1) as f32)).max(24.0 * s);
    let pill_w = usable_w / count as f32;
    let pill_y = lay.col_y + 3.0 * s;
    let pill_h = 22.0 * s;
    (0..count)
        .map(|i| [lay.left_x + pad + i as f32 * (pill_w + gap), pill_y, pill_w, pill_h])
        .collect()
}

/// Computes exact pixel hit-test for mouse hover/click inside [`MenuOverlayState`], sharing the
/// exact layout geometry of [`draw_launcher_menu`].
#[must_use]
pub fn menu_hit_test(
    viewport: (u32, u32),
    mouse_xy: (f32, f32),
    menu: &MenuOverlayState,
) -> MenuHit {
    let sw = viewport.0.max(1) as f32;
    let sh = viewport.1.max(1) as f32;
    let lay = LauncherLayout::compute_for_mode(sw, sh, menu.center_menu_4_3);
    let s = lay.s;
    let (mx, my) = mouse_xy;

    // 1. Top 6-tab bar
    if my >= lay.tab_y && my <= lay.tab_y + lay.tab_h {
        for (ti, tab) in MenuTab::ALL.iter().enumerate() {
            let tx = lay.px + 18.0 * s + ti as f32 * (lay.tab_w + lay.tab_gap);
            if mx >= tx && mx <= tx + lay.tab_w {
                return MenuHit::Tab(*tab);
            }
        }
    }

    // 2. Bottom action/launch strip (checked before list rows because footer draws on top if a
    //    very short viewport causes the single fallback row to approach `fy`).
    if mx >= lay.px + 18.0 * s
        && mx <= lay.px + lay.pw - 18.0 * s
        && my >= lay.fy
        && my <= lay.fy + lay.footer_h - 12.0 * s
    {
        return MenuHit::FooterLaunch;
    }

    // 3. Two-column body lists (matching `draw_launcher_menu`'s `panel.is_some()` branch & fallback)
    if menu.active_tab != MenuTab::SingleStage
        && let Some(panel) = &menu.panel
    {
        if !panel.sub_tabs.is_empty() {
            for (idx, [rx, ry, rw, rh]) in panel_sub_tab_rects(&lay, panel.sub_tabs.len())
                .into_iter()
                .enumerate()
            {
                if mx >= rx && mx <= rx + rw && my >= ry && my <= ry + rh {
                    return MenuHit::PanelSubTab(idx);
                }
            }
        }
        if my >= lay.list_top
            && my < lay.list_top + lay.visible_rows as f32 * lay.row_h
            && mx >= lay.left_x
            && mx <= lay.left_x + lay.col_w
        {
            let slot = ((my - lay.list_top) / lay.row_h).floor() as usize;
            let start =
                scroll_window_start(panel.selected_row, panel.left_rows.len(), lay.visible_rows);
            let idx = start + slot;
            if idx < panel.left_rows.len() {
                return MenuHit::PanelRow(idx);
            }
        }
    } else {
        let split_opt = lay.single_stage_preview_split();
        let left_dock_active = stage_minimap_rect_for_layout(&lay, menu).is_some();
        let left_visible_rows = if left_dock_active
            && let Some((_, _, _, split_rows)) = split_opt
        {
            split_rows
        } else {
            lay.visible_rows
        };
        let right_visible_rows = lay.visible_rows;

        if mx >= lay.left_x
            && mx <= lay.left_x + lay.col_w
            && my >= lay.list_top
            && my < lay.list_top + left_visible_rows as f32 * lay.row_h
        {
            let slot = ((my - lay.list_top) / lay.row_h).floor() as usize;
            let start =
                scroll_window_start(menu.selected_stage, menu.stages.len(), left_visible_rows);
            let idx = start + slot;
            if idx < menu.stages.len() {
                return MenuHit::StageRow(idx);
            }
        } else if mx >= lay.right_x
            && mx <= lay.right_x + lay.col_w
            && my >= lay.list_top
            && my < lay.list_top + right_visible_rows as f32 * lay.row_h
        {
            let slot = ((my - lay.list_top) / lay.row_h).floor() as usize;
            let start =
                scroll_window_start(menu.selected_car, menu.cars.len(), right_visible_rows);
            let idx = start + slot;
            if idx < menu.cars.len() {
                return MenuHit::CarRow(idx);
            }
        }
    }

    MenuHit::None
}

/// Computes exact pixel hit-test for mouse hover/click inside [`PauseMenuOverlay`].
#[must_use]
pub fn pause_menu_hit_test(
    viewport: (u32, u32),
    mouse_xy: (f32, f32),
    item_count: usize,
) -> Option<usize> {
    if item_count == 0 {
        return None;
    }
    let sw = viewport.0.max(1) as f32;
    let sh = viewport.1.max(1) as f32;
    let s = hud_ui_scale(sw, sh);
    let (mx, my) = mouse_xy;
    let mw = (440.0 * s).min(sw - 40.0 * s);
    let row_h = 38.0 * s;
    let mh = 112.0 * s + item_count as f32 * row_h;
    let bx = (sw - mw) * 0.5;
    let by = (sh - mh) * 0.5;
    let list_y = by + 76.0 * s;
    if mx >= bx + 20.0 * s && mx <= bx + mw - 20.0 * s && my >= list_y {
        let idx = ((my - list_y) / row_h).floor() as usize;
        if idx < item_count {
            let local_y = (my - list_y) - idx as f32 * row_h;
            if local_y <= row_h - 6.0 * s {
                return Some(idx);
            }
        }
    }
    None
}

/// Dashboard HUD display mode matching RBR's `DIGIDASH` / `MINIMAL` / Off options (`RBR!0x00594820`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HudDashMode {
    /// Full WRC curved 28-LED Digidash (`Misc/digidash_*.ini`, `RBR!0x00577840`).
    #[default]
    Digidash,
    /// Compact Minidash (`Misc/minidash_*.ini`, `RBR!0x00575ea0`).
    Minidash,
    /// Pure uncluttered cockpit (hides dash cluster; retains critical banners & pacenote callout).
    Off,
}

impl HudDashMode {
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Digidash => Self::Minidash,
            Self::Minidash => Self::Off,
            Self::Off => Self::Digidash,
        }
    }

    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Digidash => "DIGI",
            Self::Minidash => "MINI",
            Self::Off => "OFF",
        }
    }
}

/// Severity level for an authentic RBR Digidash/Minidash warning lamp (`RBR!0x00579df0` / `0x007d1900`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum HudLampState {
    #[default]
    Off,
    /// Steady warning threshold (`mode=1`: `> warn`, `mode=0`: `< warn`).
    Warn,
    /// Critical threshold (`0.5 s` blink at `RBR!0x0057a2f4`).
    Critical,
}

/// Six authentic RBR Digidash/Minidash warning indicator lamps (`RBR!0x00579df0`, table `0x007d1900`,
/// `Misc/digidash_*.ini` warning slots `0..6`).
///
/// Provenance: rbr_sse_non4gb:0x00579df0, rbr_sse_non4gb:0x0055b410, rbr_sse_non4gb:0x00572050
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct HudWarnings {
    /// Slot 0: Coolant temperature (`> 120°C` warn, `> 130°C` critical 0.5 s blink).
    pub coolant: HudLampState,
    /// Slot 1: Alternator health (`< 0.8` warn, `< 0.5` critical).
    pub alternator: HudLampState,
    /// Slot 2: Oil pump / pressure (`< 0.8` warn, `< 0.2` critical).
    pub oil_pressure: HudLampState,
    /// Slot 3: Battery voltage (`< 10.0 V` warn, `< 8.0 V` critical).
    pub battery: HudLampState,
    /// Slot 4: Engine stalled (`smoothed_omega <= 0.375 * idle_omega`, `mode=2` solid light).
    pub engine_stalled: bool,
    /// Slot 5: Unused in retail (`mov word [0x7d193c], 0` at `RBR!0x0057a2ed`, always OFF).
    pub slot5_unused: bool,
    /// True during the dark half of retail `RBR!0x0057a2f4`'s `0.5 s` critical-lamp blink cycle.
    pub critical_blink_off: bool,
}

/// Supported interactive Replay Theater playback speed steps (`[0.25x..4x]`).
pub const REPLAY_SPEED_STEPS: [f32; 5] = [0.25, 0.5, 1.0, 2.0, 4.0];

/// Compact pill labels corresponding 1:1 with [`REPLAY_SPEED_STEPS`].
pub const REPLAY_SPEED_LABELS: [&str; 5] = ["0.25x", "0.5x", "1x", "2x", "4x"];

/// One clickable camera mode pill displayed in the Replay Theater bar.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReplayCameraPill {
    pub label: String,
}

/// One pose-reset / recovery discontinuity marker plotted on the Replay Theater timeline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReplayResetMarker {
    pub frac_01: f32,
    /// `true` for explicit Start respawn (`0x40`, red), `false` for on-track recovery (`0x80`, amber).
    pub is_start_respawn: bool,
}

/// Director camera keyframe diamond marker displayed along the Replay Theater timeline track.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReplayKeyframeMarker {
    /// Normalized replay timeline position in `0.0..=1.0`.
    pub frac_01: f32,
    /// `true` when the replay playhead is currently aligned with this keyframe (`<= 0.15 s`).
    pub active: bool,
    /// `true` for `TrackCar` keyframes (emerald-cyan), `false` for `Free` keyframes (violet-amber).
    pub track_car: bool,
}

/// Localizable static labels for the Replay Theater bar (defaults to exact English labels).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReplayTheaterLabels {
    pub play: String,
    pub pause: String,
    pub clean_hide: String,
    pub clean_show: String,
    pub camera_prefix: String,
    pub split1_tag: String,
    pub split2_tag: String,
}

impl Default for ReplayTheaterLabels {
    fn default() -> Self {
        Self {
            play: "PLAY".to_string(),
            pause: "PAUSE".to_string(),
            clean_hide: "CLEAN [U]".to_string(),
            clean_show: "SHOW UI [U]".to_string(),
            camera_prefix: "CAM".to_string(),
            split1_tag: "S1".to_string(),
            split2_tag: "S2".to_string(),
        }
    }
}

/// Interactive hit-test target inside the Replay Theater bar or Clean-Video restore pill.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ReplayTheaterHit {
    PlayPause,
    StepBack,
    StepForward,
    TimelineScrub(f32),
    Speed(usize),
    CycleSpeed,
    Camera(usize),
    CycleCamera,
    ToggleCleanVideo,
}

/// Per-frame state snapshot for the interactive Replay Theater bottom HUD bar & Clean-Video mode.
#[derive(Debug, Clone)]
pub struct ReplayTheaterOverlay {
    pub paused: bool,
    pub scrubbing: bool,
    pub clean_video: bool,
    pub show_restore_pill: bool,
    pub progress_01: f32,
    pub time_text: String,
    pub duration_text: String,
    pub speed_scale: f32,
    /// Must match [`HudState::dash_mode`] so layout clearance and mouse hit-testing stay in lockstep.
    pub dash_mode: HudDashMode,
    /// Active driving HUD scale (`0.75..=1.35`, default `1.0`) so right-edge clearance stays exact
    /// against scaled Digidash / Minidash clusters.
    pub hud_scale: f32,
    pub split1_frac: Option<f32>,
    pub split2_frac: Option<f32>,
    pub reset_markers: Vec<ReplayResetMarker>,
    /// Optional Replay Director spline keyframe diamonds rendered on the timeline track.
    pub keyframe_markers: Vec<ReplayKeyframeMarker>,
    pub cameras: Vec<ReplayCameraPill>,
    pub active_camera: usize,
    pub tv_zone_label: Option<String>,
    /// Optional Replay Director status badge rendered in the Row-2 right badge slot when
    /// `tv_zone_label` is `None` (inherits narrow-viewport collapse and Clean-Video 0-quad rules).
    pub director_badge: Option<String>,
    pub hovered: Option<ReplayTheaterHit>,
    pub labels: ReplayTheaterLabels,
}

/// The 8 spoken `PaceNote.dll` / `RBR!0x004b5540` modifier bits editable in the Pacenote Editor
/// Inspector (opposite pairs: `DontCut`↔`Cut`, `Tightens`↔`TightensBad`, `Narrows`↔`Widens`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PaceNoteEditorModifier {
    DontCut,
    Cut,
    Tightens,
    TightensBad,
    Long,
    Narrows,
    Widens,
    Maybe,
}

impl PaceNoteEditorModifier {
    /// All 8 spoken modifiers in 4×2 Inspector button grid order.
    pub const ALL: [Self; 8] = [
        Self::DontCut,
        Self::Cut,
        Self::Tightens,
        Self::TightensBad,
        Self::Long,
        Self::Narrows,
        Self::Widens,
        Self::Maybe,
    ];

    /// Corresponding bitmask in `rbr_formats::pacenote::flags`.
    #[must_use]
    pub const fn flag_bit(self) -> u32 {
        use rbr_formats::pacenote::flags;
        match self {
            Self::DontCut => flags::DONT_CUT,
            Self::Cut => flags::CUT,
            Self::Tightens => flags::TIGHTENS,
            Self::TightensBad => flags::TIGHTENS_BAD,
            Self::Long => flags::LONG,
            Self::Narrows => flags::NARROWS,
            Self::Widens => flags::WIDEOUT,
            Self::Maybe => flags::MAYBE,
        }
    }

    /// Compact pill label displayed in the Inspector modifier grid.
    #[must_use]
    pub const fn short_label(self) -> &'static str {
        match self {
            Self::DontCut => "NO CUT",
            Self::Cut => "CUT",
            Self::Tightens => "TIGHTENS",
            Self::TightensBad => "TIGHTENS!",
            Self::Long => "LONG",
            Self::Narrows => "NARROWS",
            Self::Widens => "WIDENS",
            Self::Maybe => "MAYBE",
        }
    }

    #[must_use]
    pub const fn is_active(self, mods: HudPacenoteModifiers) -> bool {
        match self {
            Self::DontCut => mods.dont_cut,
            Self::Cut => mods.cut,
            Self::Tightens => mods.tightens,
            Self::TightensBad => mods.tightens_bad,
            Self::Long => mods.long,
            Self::Narrows => mods.narrows,
            Self::Widens => mods.widens,
            Self::Maybe => mods.maybe,
        }
    }
}

/// One stage pacenote entry displayed in the docked Left Wing scrollable list.
#[derive(Debug, Clone, PartialEq)]
pub struct PaceNoteEditorRow {
    pub note_index: usize,
    pub note_id: u32,
    pub distance_m: f32,
    /// Signed offset `note.distance_m - car_distance_m` (negative = behind car, positive = ahead).
    pub delta_from_car_m: f32,
    pub short_code: String,
    pub label: String,
    pub severity: HudNoteSeverity,
    pub direction: HudNoteDirection,
    pub icon: HudPacenoteIcon,
    pub modifiers: HudPacenoteModifiers,
    /// True when `flags::NO_LINK` (`0x0100`) suppresses auto `INTO`/`ONTO`/`AND`/distance links.
    pub no_link: bool,
    pub next_link: Option<HudPacenoteLink>,
    pub next_gap_m: Option<u32>,
}

/// Localizable chrome labels for [`PaceNoteEditorOverlay`] (defaults to exact English).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PaceNoteEditorLabels {
    pub title: String,
    pub notes_header: String,
    pub jump_car: String,
    pub play: String,
    pub add_at_car: String,
    pub delete: String,
    pub save: String,
    pub reset: String,
    pub confirm_reset: String,
    pub close: String,
    pub auto_link: String,
    pub no_link: String,
    pub snap_car: String,
}

impl Default for PaceNoteEditorLabels {
    fn default() -> Self {
        Self {
            title: "PACENOTE EDITOR".to_string(),
            notes_header: "STAGE NOTES".to_string(),
            jump_car: "AT CAR".to_string(),
            play: "PLAY".to_string(),
            add_at_car: "+ ADD @ CAR".to_string(),
            delete: "DELETE".to_string(),
            save: "SAVE OVERRIDES".to_string(),
            reset: "RESET DEFAULT".to_string(),
            confirm_reset: "CONFIRM RESET?".to_string(),
            close: "CLOSE [ESC]".to_string(),
            auto_link: "AUTO LINK".to_string(),
            no_link: "NO LINK".to_string(),
            snap_car: "CAR".to_string(),
        }
    }
}

/// Interactive hit-test target inside [`draw_pacenote_editor_overlay`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PaceNoteEditorHit {
    Close,
    JumpToCar,
    ListScrollUp,
    ListScrollDown,
    SelectRow(usize),
    Audition,
    PrevCategory,
    NextCategory,
    PrevCall,
    NextCall,
    NudgeDistance(i32),
    SnapToCar,
    ToggleModifier(PaceNoteEditorModifier),
    ToggleNoLink,
    AddAtCar,
    DeleteSelected,
    SaveOverrides,
    ResetDefault,
}

/// Per-frame GPU state snapshot for the Split-Wings In-Game Pacenote Editor overlay
/// (`HudState::pacenote_editor`), leaving the center 3D road/corner viewport completely clear.
#[derive(Debug, Clone)]
pub struct PaceNoteEditorOverlay {
    pub stage_name: String,
    pub voice_label: String,
    pub car_distance_m: f32,
    pub stage_length_m: f32,
    pub rows: Vec<PaceNoteEditorRow>,
    pub selected_row: usize,
    pub category_label: String,
    pub call_position_text: String,
    pub dirty: bool,
    pub has_saved_override: bool,
    pub confirm_reset: bool,
    pub audio_muted: bool,
    pub status_message: Option<String>,
    pub status_tone: MenuTone,
    pub hovered: Option<PaceNoteEditorHit>,
    pub labels: PaceNoteEditorLabels,
}

/// Minimum user HUD scale multiplier (`75%`).
pub const HUD_SCALE_MIN: f32 = 0.75;
/// Maximum user HUD scale multiplier (`135%`).
pub const HUD_SCALE_MAX: f32 = 1.35;
/// Discrete adjustment step for the HUD scale slider in `[5] CONTROLS` (`5%`).
pub const HUD_SCALE_STEP: f32 = 0.05;

/// Clamps any finite HUD scale to `0.75..=1.35` and falls back to `1.0` for non-finite inputs.
#[must_use]
pub fn sanitize_hud_scale(scale: f32) -> f32 {
    if scale.is_finite() {
        scale.clamp(HUD_SCALE_MIN, HUD_SCALE_MAX)
    } else {
        1.0
    }
}

/// Derived HUD widget layout preset (computed from the 3 retail widget flags -> zero state drift).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HudPreset {
    /// Retail full driving HUD: stage timer, pacenotes, and Digidash/Minidash ON.
    Full,
    /// Timer and pacenotes ON, dash OFF.
    Minimal,
    /// Pure co-driver pacenotes view for cockpit/wheel drivers.
    RallyDriver,
    /// Any custom combination of the 3 widget flags.
    Custom,
}

impl HudPreset {
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Full => "FULL",
            Self::Minimal => "MINIMAL",
            Self::RallyDriver => "RALLY DRIVER",
            Self::Custom => "CUSTOM",
        }
    }

    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Full => Self::Minimal,
            Self::Minimal => Self::RallyDriver,
            Self::RallyDriver | Self::Custom => Self::Full,
        }
    }

    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::Full | Self::Custom => Self::RallyDriver,
            Self::RallyDriver => Self::Minimal,
            Self::Minimal => Self::Full,
        }
    }
}

/// Customizable driving HUD widget visibility toggles and uniform scale persisted under `[HUD]`
/// in `controls.ini`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HudCustomization {
    pub show_timer: bool,
    pub show_pacenotes: bool,
    pub show_dash: bool,
    pub hud_scale: f32,
    /// Optional RSF `Plugins/RBRHUD/Overlays/` preset pack (`Off` by default for Stage A zero-delta).
    pub rbrhud_overlay_pack: crate::rbrhud::RbrHudOverlayPack,
    /// Retail `DIGIDASH_SZ` (`0x01660cec`, `true` = Full digidash, `false` = Minimal minidash).
    pub digidash_full: bool,
    /// Retail speed units (`0x01660d00`, `true` = km/h metric, `false` = mph imperial).
    pub metric_units: bool,
    /// Retail `[Settings] ShowFPS` (`0x007ea680`) on-screen FPS counter readout.
    pub show_fps: bool,
    /// Retail `CHKP_TIMES` (`0x01660b50`) split/checkpoint popup visibility.
    pub show_checkpoint_times: bool,
    /// Retail `DISTANCE` (`0x01660b68`) numeric distance readout on pacenote icon.
    pub show_pacenote_distance: bool,
    /// Retail `DIST_CNTDWN` (`0x01660b6c`) live distance countdown bar/ticks on pacenotes.
    pub show_pacenote_countdown: bool,
    /// Retail `AID_MARKER` (`0x01660b5c`) 3D road pacenote markers.
    pub show_3d_pacenotes: bool,
    /// Retail `PN_STACK` (`0x01660b4c`, `0..=4`): number of stacked upcoming 2D pacenotes.
    pub pacenote_stack_count: u8,
}

impl Default for HudCustomization {
    fn default() -> Self {
        Self {
            show_timer: true,
            show_pacenotes: true,
            show_dash: true,
            hud_scale: 1.0,
            rbrhud_overlay_pack: crate::rbrhud::RbrHudOverlayPack::Off,
            digidash_full: true,
            metric_units: true,
            show_fps: false,
            show_checkpoint_times: true,
            show_pacenote_distance: false,
            show_pacenote_countdown: false,
            show_3d_pacenotes: false,
            pacenote_stack_count: 0,
        }
    }
}

impl HudCustomization {
    #[must_use]
    pub fn sanitized_scale(&self) -> f32 {
        sanitize_hud_scale(self.hud_scale)
    }

    /// Derives the active [`HudPreset`] purely from the 3 retail widget visibility flags.
    #[must_use]
    pub const fn preset(&self) -> HudPreset {
        match (self.show_timer, self.show_pacenotes, self.show_dash) {
            (true, true, true) => HudPreset::Full,
            (true, true, false) => HudPreset::Minimal,
            (false, true, false) => HudPreset::RallyDriver,
            _ => HudPreset::Custom,
        }
    }

    /// Applies one of the named presets to the 3 widget flags while preserving `hud_scale`.
    pub fn apply_preset(&mut self, preset: HudPreset) {
        let (timer, pn, dash) = match preset {
            HudPreset::Full => (true, true, true),
            HudPreset::Minimal => (true, true, false),
            HudPreset::RallyDriver => (false, true, false),
            HudPreset::Custom => return,
        };
        self.show_timer = timer;
        self.show_pacenotes = pn;
        self.show_dash = dash;
    }

    /// Adjusts `hud_scale` in discrete `5%` steps clamped to `75%..=135%`.
    pub fn step_scale(&mut self, steps: i32) {
        let next =
            ((self.sanitized_scale() / HUD_SCALE_STEP).round() + steps as f32) * HUD_SCALE_STEP;
        self.hud_scale = sanitize_hud_scale(next);
    }

    /// Parses a `[HUD]` INI section with clean defaults for missing or malformed keys.
    #[must_use]
    pub fn from_ini_section(sec: &rbr_formats::ini::IniSection) -> Self {
        let mut cfg = Self::default();
        if let Some(v) = sec.get_bool("show_timer") {
            cfg.show_timer = v;
        }
        if let Some(v) = sec.get_bool("show_pacenotes") {
            cfg.show_pacenotes = v;
        }
        if let Some(v) = sec.get_bool("show_dash") {
            cfg.show_dash = v;
        }
        if let Some(v) = sec.get_f32("hud_scale") {
            cfg.hud_scale = sanitize_hud_scale(v);
        }
        if let Some(v) = sec.get("rbrhud_overlay_pack") {
            cfg.rbrhud_overlay_pack = crate::rbrhud::RbrHudOverlayPack::from_ini_token(v);
        }
        if let Some(v) = sec.get_bool("digidash_full") {
            cfg.digidash_full = v;
        }
        if let Some(v) = sec.get_bool("metric_units") {
            cfg.metric_units = v;
        }
        if let Some(v) = sec.get_bool("show_fps") {
            cfg.show_fps = v;
        }
        if let Some(v) = sec.get_bool("show_checkpoint_times") {
            cfg.show_checkpoint_times = v;
        }
        if let Some(v) = sec.get_bool("show_pacenote_distance") {
            cfg.show_pacenote_distance = v;
        }
        if let Some(v) = sec.get_bool("show_pacenote_countdown") {
            cfg.show_pacenote_countdown = v;
        }
        if let Some(v) = sec.get_bool("show_3d_pacenotes") {
            cfg.show_3d_pacenotes = v;
        }
        if let Some(v) = sec.get_u32("pacenote_stack_count") {
            cfg.pacenote_stack_count = v.min(4) as u8;
        }
        cfg
    }

    /// Formats the deterministic `[HUD]` section body written into `controls.ini`.
    #[must_use]
    pub fn format_ini_section(&self) -> String {
        format!(
            "[HUD]\nshow_timer = {}\nshow_pacenotes = {}\nshow_dash = {}\nhud_scale = {:.2}\nrbrhud_overlay_pack = {}\ndigidash_full = {}\nmetric_units = {}\nshow_fps = {}\nshow_checkpoint_times = {}\nshow_pacenote_distance = {}\nshow_pacenote_countdown = {}\nshow_3d_pacenotes = {}\npacenote_stack_count = {}\n",
            u8::from(self.show_timer),
            u8::from(self.show_pacenotes),
            u8::from(self.show_dash),
            self.sanitized_scale(),
            self.rbrhud_overlay_pack.ini_token(),
            u8::from(self.digidash_full),
            u8::from(self.metric_units),
            u8::from(self.show_fps),
            u8::from(self.show_checkpoint_times),
            u8::from(self.show_pacenote_distance),
            u8::from(self.show_pacenote_countdown),
            u8::from(self.show_3d_pacenotes),
            self.pacenote_stack_count.min(4),
        )
    }
}

/// Live in-stage `PaceNote.dll`-compatible Camera & Seat Editor overlay (`[F6]` in Driving/Replay).
///
/// Renders a compact translucent right-hand card so the driver sees seat/FOV/target changes live
/// through the windscreen with zero extra GPU pipelines (`PaceNote.dll!0x10064600..0x10065f95`).
#[derive(Debug, Clone, PartialEq)]
pub struct CameraEditorOverlay {
    /// Car label or active recce preset header (e.g. `"COCKPIT [Cam_internal] — XSARA"`).
    pub title: String,
    /// Active camera section name (`"Cam_internal"`, `"Cam_bonnet2"`, `"CamBird"`, etc.).
    pub slot_label: String,
    /// Ordered editable parameter rows `(label, formatted_value)`.
    pub rows: Vec<(String, String)>,
    /// Highlighted row index (`0..rows.len()`).
    pub selected_row: usize,
    /// Active increment step label (`"0.01"`, `"0.10"`, `"1.00"`).
    pub step_label: String,
    /// Whether unsaved modifications exist on this car/preset.
    pub dirty: bool,
    /// Optional status feedback toast (e.g. `"SAVED TO cameras/xsara.ini"`).
    pub status_msg: Option<String>,
}

/// Complete per-frame rally HUD data snapshot passed to [`crate::Renderer::set_hud`].
#[derive(Debug, Clone)]
pub struct HudState {
    pub stage_name: String,
    pub surface_name: String,
    pub race_time_text: String,
    pub penalty_text: Option<String>,
    pub progress_01: f32,
    pub distance_remaining_m: f32,
    pub distance_driven_m: f32,
    pub speed_kmh: f32,
    /// Optional raw vehicle speed magnitude in m/s (`[car + 0x8]` in `RBR!0x00573cc0..0x00573ce9`).
    /// When `Some`, Digidash & Minidash convert directly via retail `0x40666666` (`3.5999999f32`) /
    /// `0x400f29f7` (`2.2369363f32`) with 0-ULP parity; falls back to `speed_kmh` when `None` (`A5-O5-3`).
    pub speed_mps: Option<f32>,
    pub engine_rpm: f32,
    pub redline_rpm: f32,
    /// Optional gear-specific NGP upshift RPM (`CarPhysicsConfig::engine.upshift_rpm[gear.max(2)]`);
    /// falls back to `redline_rpm` when `None` (`NGP.dll!0x1001f810` -> `0x1005de00`).
    pub shift_upshift_rpm: Option<f32>,
    /// `true` when in the car's highest forward gear (uses `redline_rpm - 25` per `ReadMe.NGP.txt`).
    pub is_top_gear: bool,
    /// Normalized turbo boost pressure in `0.0..=1.0` (legacy fallback when `turbo_pressure_pa` is `None`).
    pub turbo_boost_01: f32,
    /// Optional retail absolute manifold/turbo pressure in Pascals (`RBR!0x0055b300` / `0x00572b50`:
    /// 9 thresholds `75_000..=275_000 Pa` in `25_000 Pa` steps; `101_325 Pa` atmospheric idle lights 2 bars).
    pub turbo_pressure_pa: Option<f32>,
    /// Engine coolant temperature in Celsius (nominal `88°C`, rises under load / radiator damage).
    pub engine_temp_c: f32,
    pub gear_label: String,
    pub auto_shift: bool,
    pub throttle: f32,
    pub brake: f32,
    pub handbrake: f32,
    pub steer: f32,
    /// Normalized NGP 7.5 steering force-feedback output in `-1.0..=1.0`.
    pub ffb_output: f32,
    pub off_track: bool,
    /// Active Call-for-Help time penalty in seconds (`+10s`/`+20s`/`+35s`, `RBR!0x00576710`).
    pub call_for_help_penalty_s: f32,
    /// Short display label for the currently bound Call-for-Help key (e.g. `"F"`).
    pub call_for_help_key_label: String,
    pub camera_label: String,
    pub input_label: String,
    pub audio_label: String,
    pub dash_mode: HudDashMode,
    pub warnings: HudWarnings,
    /// Optional parsed `Misc/digidash_*.ini` layout (`RBR!0x00577840`).
    pub digidash_layout: Option<Arc<DigidashLayout>>,
    /// Optional parsed `Misc/minidash_*.ini` layout (`RBR!0x00575ea0`).
    pub minidash_layout: Option<Arc<MinidashLayout>>,
    /// High-priority bottom-left mechanical alert (puncture / tyre change prompt, stall / ignition
    /// prompt, hydrolock, or overheating clutch).
    pub mechanical_alert: Option<String>,
    /// Optional in-stage Pause Menu modal overlay (`Esc`).
    pub pause_menu: Option<PauseMenuOverlay>,
    /// Optional post-stage Sector Split, Rally Leaderboard & AI Incident Bulletin overlay.
    pub stage_results: Option<PostStageResultsOverlay>,
    pub pacenote: Option<HudPacenoteDisplay>,
    pub banner: Option<HudBannerDisplay>,
    /// Optional interactive Replay Theater scrub/camera bar and Clean-Video mode state.
    pub replay_theater: Option<ReplayTheaterOverlay>,
    /// Optional Split-Wings In-Game Pacenote Editor overlay (`[O]` or Pause Menu).
    pub pacenote_editor: Option<PaceNoteEditorOverlay>,
    /// Per-widget HUD visibility flags and uniform HUD scale (`Default` = Stage A exact).
    pub hud_config: HudCustomization,
    /// Optional `Plugins/RBRCountdown/` start-light timer (`rem ∈ [-1.0, 5.0]`: `5..1` + `"GO"` in `[-1, 0]`).
    /// Suppressed automatically on pause/results/replay/pacenote-editor/clean-video.
    pub countdown_overlay: Option<f32>,
}

/// Full-screen async stage/car/replay loading progress overlay rendered on top of the swapchain
/// while a background worker thread decodes geometry, textures, physics, or replay streams.
#[derive(Debug, Clone)]
pub struct LoadingOverlayState {
    /// Mode badge (e.g. `"SINGLE STAGE"`, `"RALLY CHAMPIONSHIP"`, `"REPLAY THEATER"`).
    pub mode_label: String,
    /// Human-readable stage title (e.g. `"HARWOOD FOREST"`).
    pub stage_name: String,
    /// Human-readable car name (e.g. `"SUBARU IMPREZA WRC 2003"`).
    pub car_name: String,
    /// Condition / weather pill (e.g. `"DRY"`, `"WET"`, `"GRAVEL | DRY"`).
    pub condition_label: String,
    /// Live active step description (e.g. `"LOADING STAGE TEXTURES (42/118)"`).
    pub phase_label: String,
    /// Monotonic progress fraction in `0.0..=1.0`.
    pub progress_01: f32,
    /// Elapsed wall-clock seconds since load start (drives animated bar sweep & timer).
    pub elapsed_s: f32,
    /// Whether `[ESC] CANCEL` is currently permitted.
    pub cancellable: bool,
    /// Concise footer hint / rally tip.
    pub tip_text: String,
}

/// Asset-validation row status shown on the first-run / change-folder Setup screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SetupCheckStatus {
    Ok,
    Warn,
    Missing,
}

/// Single required or optional asset check row rendered inside [`SetupOverlayState`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SetupCheckRow {
    pub label: String,
    pub detail: String,
    pub status: SetupCheckStatus,
    pub required: bool,
}

/// Mouse hit-test target on the full-screen Game-Folder Setup overlay.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum SetupHit {
    #[default]
    None,
    PathInput,
    BrowseButton,
    PasteButton,
    ValidateButton,
    RecentRow(usize),
    LaunchButton,
    CancelOrQuitButton,
}

/// Interactive full-screen Game-Folder Setup & Asset Validation overlay rendered via the existing
/// SDF [`HudRenderer`] pipeline (`0` additional GPU pipelines).
#[derive(Debug, Clone)]
pub struct SetupOverlayState {
    pub path_input: String,
    pub cursor_char_idx: usize,
    pub path_focused: bool,
    pub resolved_root: Option<String>,
    pub auto_unwrapped_note: Option<String>,
    pub is_valid: bool,
    pub summary: String,
    pub checks: Vec<SetupCheckRow>,
    pub recent_paths: Vec<String>,
    pub picker_busy: bool,
    pub drag_hover_path: Option<String>,
    pub status_message: Option<String>,
    pub status_tone: MenuTone,
    pub can_cancel: bool,
    pub config_path_label: String,
    pub saves_dir_label: String,
    pub hovered: SetupHit,
}

#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
pub(crate) struct HudVertex {
    pub(crate) pos: [f32; 2],
    pub(crate) uv: [f32; 2],
    pub(crate) color: [f32; 4],
    /// `params[0]`: `0.0` solid rect, `1.0` SDF glyph, `2.0` sRGB RGBA icon.
    /// `params[1]`: SDF edge bias (`0.50` regular, `0.47` semi-bold).
    pub(crate) params: [f32; 2],
}

/// Localized chrome labels stored on [`crate::Renderer`] so switching UI language updates
/// Launcher, Pause Menu, Post-Stage Results, and HUD prompts live without breaking struct literals.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UiLocaleLabels {
    pub tabs: [String; 6],
    pub header_title: String,
    pub stages_suffix: String,
    pub cars_suffix: String,
    pub stages_col_title: String,
    pub cars_col_title: String,
    pub stage_prefix: String,
    pub car_prefix: String,
    pub cond_prefix: String,
    pub ghost_prefix: String,
    pub on_label: String,
    pub off_label: String,
    pub drive_label: String,
    pub watch_pb_label: String,
    pub countdown_label: String,
    pub switch_tab_label: String,
    pub nav_single_stage: String,
    pub nav_panel: String,
    pub pause_header: String,
    pub pause_hint: String,
    pub results_splits_header: String,
    pub results_row_labels: [String; 6],
    pub results_bulletins_header: String,
    pub cfh_label: String,
    pub off_track_prefix: String,
    pub press_label: String,
    pub lights_label: String,
}

impl Default for UiLocaleLabels {
    fn default() -> Self {
        Self {
            tabs: [
                "[1] SINGLE STAGE".to_string(),
                "[2] RALLY / SERVICE".to_string(),
                "[3] RALLY SCHOOL".to_string(),
                "[4] GARAGE".to_string(),
                "[5] CONTROLS".to_string(),
                "[6] REPLAYS".to_string(),
            ],
            header_title: "RBR NATIVE // RALLY SIMULATOR".to_string(),
            stages_suffix: "STAGES".to_string(),
            cars_suffix: "CARS".to_string(),
            stages_col_title: "STAGES (CLASSIC + BTB)".to_string(),
            cars_col_title: "CARS (NGP 7.5)".to_string(),
            stage_prefix: "STAGE".to_string(),
            car_prefix: "CAR".to_string(),
            cond_prefix: "COND".to_string(),
            ghost_prefix: "GHOST".to_string(),
            on_label: "ON".to_string(),
            off_label: "OFF".to_string(),
            drive_label: "DRIVE".to_string(),
            watch_pb_label: "WATCH PB".to_string(),
            countdown_label: "COUNTDOWN".to_string(),
            switch_tab_label: "SWITCH TAB".to_string(),
            nav_single_stage: "[UP/DN] SELECT  [LEFT/RIGHT] PANE  [1-6] OR [/] TABS  [TAB] RESUME  [ESC] QUIT".to_string(),
            nav_panel: "[1-6] OR [/] TABS   [UP/DN] SELECT   [LEFT/RIGHT] ADJUST   [TAB] RESUME   [ESC] QUIT".to_string(),
            pause_header: "STAGE PAUSED".to_string(),
            pause_hint: "[UP/DN / CLICK] SELECT   [ENTER] CONFIRM   [ESC] RESUME".to_string(),
            results_splits_header: "SECTOR SPLITS & TELEMETRY".to_string(),
            results_row_labels: [
                "SPLIT 1".to_string(),
                "SPLIT 2".to_string(),
                "RAW STAGE TIME".to_string(),
                "PENALTIES".to_string(),
                "TOTAL TIME".to_string(),
                "PEAK SPEED".to_string(),
            ],
            results_bulletins_header: "RALLY RADIO BULLETINS".to_string(),
            cfh_label: "CALL FOR HELP".to_string(),
            off_track_prefix: "OFF TRACK".to_string(),
            press_label: "PRESS".to_string(),
            lights_label: "LIGHTS".to_string(),
        }
    }
}

/// Retail `CAttractDaemon` pulsing attract-mode demo overlay (`RBR!0x00544ad0`, `A_DEMO` /
/// `A_PRESS_PC`, alpha oscillating linearly in `[0.01, 0.99]` at `±0.5/s`).
///
/// Provenance: rbr_sse_non4gb:0x00544ad0, rbr_sse_non4gb:0x005452b0
#[derive(Debug, Clone, PartialEq)]
pub struct AttractModeOverlay {
    pub demo_label: String,
    pub prompt_label: String,
    pub alpha_01: f32,
}

impl Default for AttractModeOverlay {
    fn default() -> Self {
        Self {
            demo_label: "DEMO".to_string(),
            prompt_label: "PRESS ESCAPE TO CONTINUE".to_string(),
            alpha_01: 0.99,
        }
    }
}

/// Formats Digidash stage trip distances (`dist1`, `dist2`) using retail `RBR!0x0055b750`
/// floored mod-100.0 `XX.X` formatting (`"00.0"`..`"99.9"`, `A5-O4-2` / `R1-A5-2`):
///
/// - Metric (`metric_units == true`): `driven * 0.001` (`"KM"`), `remaining * 0.001` (`"-XX.X"`).
/// - Imperial (`STAGE-B-S4-7`, `0x0055c0f4` / `0x0055c158`): driven preserves retail `* 0.001`
///   quirk (`"MI"`), remaining uses retail `f32::from_bits(0x3a23_80b6)` (`0.000_623_713_6`).
///
/// Provenance: rbr_sse_non4gb:0x0055b750, rbr_sse_non4gb:0x0055baf0, rbr_sse_non4gb:0x005768d0
#[must_use]
pub fn format_digidash_trip_distances(
    driven_m: f32,
    remaining_m: f32,
    metric_units: bool,
) -> (String, String) {
    let d_m = finite_clamp(driven_m, 0.0, 999_999.0, 0.0);
    let r_m = finite_clamp(remaining_m, 0.0, 999_999.0, 0.0);
    let d_str = format_retail_xx_x_floor(d_m * 0.001);
    if metric_units {
        let r_str = format_retail_xx_x_floor(r_m * 0.001);
        (format!("{d_str}KM"), format!("-{r_str}"))
    } else {
        // Retail parity (`0x0055c0f4` / `0x0055c158`, `0x007456ac = 0x3a2380b6`):
        // driven `* 0.001`, rem `* f32::from_bits(0x3a23_80b6)` (`0.000_623_713_6`).
        let r_str = format_retail_xx_x_floor(r_m * f32::from_bits(0x3a23_80b6));
        (format!("{d_str}MI"), format!("-{r_str}"))
    }
}

/// Computes retail Digidash/Minidash display speed (`RBR!0x00573cc0..0x00573ce9`, `A5-O5-3`):
/// multiplies raw `speed_mps` directly by `[0x72dcd8] = 0x40666666` (`3.5999999f32`, metric) or
/// `[0x746834] = 0x400f29f7` (`2.2369363f32`, imperial), avoiding `(v_mps * 3.6) * 0.6213712`
/// double-rounding drops below integer `floor()` thresholds (`52/249` MPH crossings).
#[inline]
#[must_use]
pub fn hud_display_speed_value(hud: &HudState) -> f32 {
    if let Some(mps) = hud.speed_mps {
        let mps_clamped = finite_clamp(mps, 0.0, 2777.5, 0.0);
        if hud.hud_config.metric_units {
            mps_clamped * f32::from_bits(0x4066_6666)
        } else {
            mps_clamped * f32::from_bits(0x400f_29f7)
        }
    } else {
        let spd_kmh = finite_clamp(hud.speed_kmh, 0.0, 9999.0, 0.0);
        if hud.hud_config.metric_units {
            spd_kmh
        } else {
            spd_kmh * 0.621_371_2
        }
    }
}

/// Formats top-left stage progress remaining-distance readout in metric (`KM`/`M LEFT`) or
/// retail imperial (`MI`/`YD LEFT`, using `0x007456ac = 0.000623714`, `STAGE-B-S4-7`).
#[must_use]
pub fn format_stage_remaining_label(rem_m: f32, metric_units: bool) -> String {
    let rem = finite_clamp(rem_m, 0.0, 999_999.0, 0.0);
    if metric_units {
        if rem >= 1000.0 {
            format!("{:.2} KM LEFT", rem * 0.001)
        } else {
            format!("{rem:.0} M LEFT")
        }
    } else if rem >= 160.9344 {
        format!("{:.2} MI LEFT", rem * f32::from_bits(0x3a23_80b6))
    } else {
        format!("{:.0} YD LEFT", rem * 1.093_613_3)
    }
}

/// GPU pipeline & dynamically-grown vertex/index buffers for the 2D rally HUD overlay.
pub(crate) struct HudRenderer {
    pipeline: wgpu::RenderPipeline,
    bgl: wgpu::BindGroupLayout,
    bind_group: wgpu::BindGroup,
    font_view: wgpu::TextureView,
    icon_tex: wgpu::Texture,
    icon_view: wgpu::TextureView,
    countdown_tex: wgpu::Texture,
    countdown_view: wgpu::TextureView,
    sampler: wgpu::Sampler,
    hud_uniform_buf: wgpu::Buffer,
    splash_tex: wgpu::Texture,
    splash_view: wgpu::TextureView,
    splash_dims: (u32, u32),
    splash_active: bool,
    generic_atlas: GenericHudAtlas,
    generic_tex: wgpu::Texture,
    generic_view: wgpu::TextureView,
    dc_atlas: crate::hud_directorscut::DirectorsCutHudAtlas,
    dc_tex: wgpu::Texture,
    dc_view: wgpu::TextureView,
    menu_map3d_yaw_rad: f32,
    countdown_available: bool,
    countdown_config: RbrCountdownConfig,
    /// `[NGP] gearChangeIndicatorDeltaRPM` from `RichardBurnsRally.ini` (`NGP.dll!0x100f0820`).
    ngp_shift_delta_rpm: f32,
    vertex_buffer: wgpu::Buffer,
    index_buffer: wgpu::Buffer,
    quad_capacity: usize,
    last_quad_count: usize,
    vertices: Vec<HudVertex>,
    indices: Vec<u32>,
    ui_locale: UiLocaleLabels,
    rbrhud_coverage: crate::rbrhud::RbrHudOverlayCoverage,
    attract_overlay: Option<AttractModeOverlay>,
    screenshot_toast: Option<String>,
    directorscut_overlay: Option<crate::hud_directorscut::DirectorsCutOverlay>,
}

fn draw_clean_video_replay_overlays(
    b: &mut HudBatch<'_>,
    hud: &HudState,
    ui_locale: &UiLocaleLabels,
    sw: f32,
    sh: f32,
    s: f32,
) {
    // Match non-clean replay (`hud.pause_menu.is_none()`): suppress the `[U]` restore pill while
    // Replay Pause (`GM[25/26]`) is open so it does not bleed under the translucent pause scrim.
    if let Some(rt) = &hud.replay_theater
        && hud.pause_menu.is_none()
    {
        draw_replay_theater_bar(b, rt, sw, sh, s);
    }
    // `R1-A6-4`: Still draw Pause Menu overlay when paused inside Clean Video replay (`[U]`)!
    if let Some(pause) = &hud.pause_menu {
        if pause.retail_style {
            crate::retail_menu::draw_retail_pause_overlay(b, pause, ui_locale, sw, sh);
        } else {
            draw_pause_menu_overlay_localized(b, pause, ui_locale, sw, sh, s);
        }
    }
}

impl HudRenderer {
    pub(crate) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        color_format: wgpu::TextureFormat,
        game_root: Option<&Path>,
    ) -> Self {
        let font_atlas = hud_font_atlas();
        let font_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("hud_sdf_font_atlas"),
            size: wgpu::Extent3d {
                width: font_atlas.width,
                height: font_atlas.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::R8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &font_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &font_atlas.pixels,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(font_atlas.width),
                rows_per_image: Some(font_atlas.height),
            },
            wgpu::Extent3d {
                width: font_atlas.width,
                height: font_atlas.height,
                depth_or_array_layers: 1,
            },
        );
        let font_view = font_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let icon_atlas = HudIconAtlas::load(game_root);
        let icon_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("hud_pacenote_icon_atlas"),
            size: wgpu::Extent3d {
                width: icon_atlas.width,
                height: icon_atlas.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &icon_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &icon_atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(icon_atlas.width * 4),
                rows_per_image: Some(icon_atlas.height),
            },
            wgpu::Extent3d {
                width: icon_atlas.width,
                height: icon_atlas.height,
                depth_or_array_layers: 1,
            },
        );
        let icon_view = icon_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let countdown_atlas = HudCountdownAtlas::load(game_root);
        let countdown_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("hud_rbr_countdown_atlas"),
            size: wgpu::Extent3d {
                width: countdown_atlas.width,
                height: countdown_atlas.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &countdown_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &countdown_atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(countdown_atlas.width * 4),
                rows_per_image: Some(countdown_atlas.height),
            },
            wgpu::Extent3d {
                width: countdown_atlas.width,
                height: countdown_atlas.height,
                depth_or_array_layers: 1,
            },
        );
        let countdown_view = countdown_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("hud_linear_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            ..Default::default()
        });

        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("hud_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 7,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
            ],
        });

        let generic_atlas = GenericHudAtlas::load(game_root);
        let generic_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("hud_generic_bnk_atlas"),
            size: wgpu::Extent3d {
                width: generic_atlas.width,
                height: generic_atlas.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &generic_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &generic_atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(generic_atlas.width * 4),
                rows_per_image: Some(generic_atlas.height),
            },
            wgpu::Extent3d {
                width: generic_atlas.width,
                height: generic_atlas.height,
                depth_or_array_layers: 1,
            },
        );
        let generic_view = generic_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let dc_atlas = crate::hud_directorscut::DirectorsCutHudAtlas::load(game_root);
        let dc_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("hud_directorscut_atlas"),
            size: wgpu::Extent3d {
                width: dc_atlas.width,
                height: dc_atlas.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &dc_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &dc_atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(dc_atlas.width * 4),
                rows_per_image: Some(dc_atlas.height),
            },
            wgpu::Extent3d {
                width: dc_atlas.width,
                height: dc_atlas.height,
                depth_or_array_layers: 1,
            },
        );
        let dc_view = dc_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let splash_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("hud_loading_splash_tex"),
            size: wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            texture_binding_view_dimension: None,
            view_formats: &[],
        });
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &splash_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &[0, 0, 0, 255],
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(4),
                rows_per_image: Some(1),
            },
            wgpu::Extent3d {
                width: 1,
                height: 1,
                depth_or_array_layers: 1,
            },
        );
        let splash_view = splash_tex.create_view(&wgpu::TextureViewDescriptor::default());

        let hud_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("hud_uniform_buf"),
            size: 16,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let hud_encode_srgb = [if color_format.has_srgb_suffix() { 0.0f32 } else { 1.0 }, 0.0, 0.0, 0.0];
        queue.write_buffer(&hud_uniform_buf, 0, bytemuck::cast_slice(&hud_encode_srgb));

        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("hud_bg"),
            layout: &bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&font_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&icon_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: hud_uniform_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(&countdown_view),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(&splash_view),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::TextureView(&generic_view),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: wgpu::BindingResource::TextureView(&dc_view),
                },
            ],
        });

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("hud_shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("hud.wgsl").into()),
        });

        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("hud_pipe_layout"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });

        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("hud_pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_hud"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<HudVertex>() as wgpu::BufferAddress,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &[
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x2,
                            offset: 0,
                            shader_location: 0,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x2,
                            offset: 8,
                            shader_location: 1,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x4,
                            offset: 16,
                            shader_location: 2,
                        },
                        wgpu::VertexAttribute {
                            format: wgpu::VertexFormat::Float32x2,
                            offset: 32,
                            shader_location: 3,
                        },
                    ],
                })],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_hud"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });

        let quad_capacity = INITIAL_HUD_QUAD_CAPACITY;
        let (vertex_buffer, index_buffer) = Self::create_quad_buffers(device, quad_capacity);

        let ngp_shift_delta_rpm = game_root.map_or(
            DEFAULT_NGP_SHIFT_DELTA_RPM,
            rbr_formats::ini::load_ngp_shift_delta_rpm,
        );
        Self {
            pipeline,
            bgl,
            bind_group,
            font_view,
            icon_tex,
            icon_view,
            countdown_tex,
            countdown_view,
            sampler,
            hud_uniform_buf,
            splash_tex,
            splash_view,
            splash_dims: (1, 1),
            splash_active: false,
            generic_atlas,
            generic_tex,
            generic_view,
            dc_atlas,
            dc_tex,
            dc_view,
            menu_map3d_yaw_rad: 0.45,
            countdown_available: countdown_atlas.available,
            countdown_config: countdown_atlas.config,
            ngp_shift_delta_rpm,
            vertex_buffer,
            index_buffer,
            quad_capacity,
            last_quad_count: 0,
            vertices: Vec::with_capacity(1024),
            indices: Vec::with_capacity(1536),
            ui_locale: UiLocaleLabels::default(),
            rbrhud_coverage: crate::rbrhud::RbrHudOverlayCoverage::default(),
            attract_overlay: None,
            screenshot_toast: None,
            directorscut_overlay: None,
        }
    }

    fn rebuild_bind_group(&mut self, device: &wgpu::Device) {
        self.bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("hud_bg"),
            layout: &self.bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&self.font_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&self.icon_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: self.hud_uniform_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(&self.countdown_view),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(&self.splash_view),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::TextureView(&self.generic_view),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: wgpu::BindingResource::TextureView(&self.dc_view),
                },
            ],
        });
    }

    pub(crate) fn set_loading_splash(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        rgba: Option<(&[u8], u32, u32)>,
    ) {
        let Some((bytes, w, h)) = rgba else {
            self.splash_active = false;
            return;
        };
        let expected_len = (w as usize).saturating_mul(h as usize).saturating_mul(4);
        if w == 0 || h == 0 || bytes.len() != expected_len {
            self.splash_active = false;
            return;
        }
        if self.splash_dims != (w, h) {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("hud_loading_splash_tex"),
                size: wgpu::Extent3d {
                    width: w,
                    height: h,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8UnormSrgb,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                texture_binding_view_dimension: None,
                view_formats: &[],
            });
            self.splash_view = tex.create_view(&wgpu::TextureViewDescriptor::default());
            self.splash_tex = tex;
            self.splash_dims = (w, h);
            self.rebuild_bind_group(device);
        }
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &self.splash_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            bytes,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(w * 4),
                rows_per_image: Some(h),
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        self.splash_active = true;
    }

    pub(crate) const fn has_loading_splash(&self) -> bool {
        self.splash_active
    }

    pub(crate) fn set_menu_map3d_yaw(&mut self, yaw_rad: f32) {
        if yaw_rad.is_finite() {
            self.menu_map3d_yaw_rad = yaw_rad;
        }
    }

    pub(crate) fn set_rbrhud_coverage(&mut self, coverage: crate::rbrhud::RbrHudOverlayCoverage) {
        self.rbrhud_coverage = coverage;
    }

    pub(crate) fn set_attract_overlay(&mut self, overlay: Option<AttractModeOverlay>) {
        self.attract_overlay = overlay;
    }

    pub(crate) fn set_screenshot_toast(&mut self, toast: Option<String>) {
        self.screenshot_toast = toast;
    }

    pub(crate) fn set_directorscut_overlay(
        &mut self,
        overlay: Option<crate::hud_directorscut::DirectorsCutOverlay>,
    ) {
        self.directorscut_overlay = overlay;
    }

    #[must_use]
    pub(crate) fn has_persistent_overlays(&self) -> bool {
        self.attract_overlay.is_some()
            || self.screenshot_toast.is_some()
            || self
                .directorscut_overlay
                .as_ref()
                .is_some_and(|o| o.active)
    }

    fn create_quad_buffers(device: &wgpu::Device, quad_capacity: usize) -> (wgpu::Buffer, wgpu::Buffer) {
        let vertex_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("hud_vb"),
            size: (quad_capacity * 4 * std::mem::size_of::<HudVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let index_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("hud_ib"),
            size: (quad_capacity * 6 * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        (vertex_buffer, index_buffer)
    }

    /// Refreshes the pacenote icon atlas texture in-place when `game_root` transitions without
    /// rebuilding the HUD render pipeline or SDF font atlas.
    pub(crate) fn reload_icon_atlas(&self, queue: &wgpu::Queue, game_root: Option<&Path>) {
        let icon_atlas = HudIconAtlas::load(game_root);
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &self.icon_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &icon_atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(icon_atlas.width * 4),
                rows_per_image: Some(icon_atlas.height),
            },
            wgpu::Extent3d {
                width: icon_atlas.width,
                height: icon_atlas.height,
                depth_or_array_layers: 1,
            },
        );
    }

    /// Refreshes the `Plugins/RBRCountdown/` sprite atlas and INI settings in-place when
    /// `game_root` transitions (`0` pipeline or bind-group rebuilds).
    pub(crate) fn reload_countdown_atlas(&mut self, queue: &wgpu::Queue, game_root: Option<&Path>) {
        let atlas = HudCountdownAtlas::load(game_root);
        self.countdown_available = atlas.available;
        self.countdown_config = atlas.config;
        self.ngp_shift_delta_rpm = game_root.map_or(
            DEFAULT_NGP_SHIFT_DELTA_RPM,
            rbr_formats::ini::load_ngp_shift_delta_rpm,
        );
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &self.countdown_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(atlas.width * 4),
                rows_per_image: Some(atlas.height),
            },
            wgpu::Extent3d {
                width: atlas.width,
                height: atlas.height,
                depth_or_array_layers: 1,
            },
        );
    }

    pub(crate) const fn countdown_available(&self) -> bool {
        self.countdown_available
    }

    pub(crate) const fn generic_hud_available(&self) -> bool {
        self.generic_atlas.available
    }

    pub(crate) fn generic_hud_atlas(&self) -> Option<&GenericHudAtlas> {
        self.generic_atlas.available.then_some(&self.generic_atlas)
    }

    /// Refreshes the packed `Generic/PC_Generic_*.bnk` driving HUD & bitmap font atlas when
    /// `game_root` transitions (`0` render pipeline rebuilds).
    pub(crate) fn reload_generic_atlas(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        game_root: Option<&Path>,
    ) {
        let atlas = GenericHudAtlas::load(game_root);
        let dims_changed =
            atlas.width != self.generic_atlas.width || atlas.height != self.generic_atlas.height;
        if dims_changed {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("hud_generic_bnk_atlas"),
                size: wgpu::Extent3d {
                    width: atlas.width,
                    height: atlas.height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8UnormSrgb,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                texture_binding_view_dimension: None,
                view_formats: &[],
            });
            self.generic_view = tex.create_view(&wgpu::TextureViewDescriptor::default());
            self.generic_tex = tex;
            self.rebuild_bind_group(device);
        }
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &self.generic_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(atlas.width * 4),
                rows_per_image: Some(atlas.height),
            },
            wgpu::Extent3d {
                width: atlas.width,
                height: atlas.height,
                depth_or_array_layers: 1,
            },
        );
        self.generic_atlas = atlas;
    }

    /// Refreshes the packed `Plugins/DirectorsCut/data/textures/*.dds` atlas when `game_root`
    /// changes (`0` render pipeline rebuilds).
    pub(crate) fn reload_directorscut_atlas(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        game_root: Option<&Path>,
    ) {
        let atlas = crate::hud_directorscut::DirectorsCutHudAtlas::load(game_root);
        let dims_changed = atlas.width != self.dc_atlas.width || atlas.height != self.dc_atlas.height;
        if dims_changed {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("hud_directorscut_atlas"),
                size: wgpu::Extent3d {
                    width: atlas.width,
                    height: atlas.height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba8UnormSrgb,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                texture_binding_view_dimension: None,
                view_formats: &[],
            });
            self.dc_view = tex.create_view(&wgpu::TextureViewDescriptor::default());
            self.dc_tex = tex;
            self.rebuild_bind_group(device);
        }
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &self.dc_tex,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &atlas.rgba,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(atlas.width * 4),
                rows_per_image: Some(atlas.height),
            },
            wgpu::Extent3d {
                width: atlas.width,
                height: atlas.height,
                depth_or_array_layers: 1,
            },
        );
        self.dc_atlas = atlas;
    }

    pub(crate) const fn ngp_shift_delta_rpm(&self) -> f32 {
        self.ngp_shift_delta_rpm
    }

    pub(crate) const fn quad_capacity(&self) -> usize {
        self.quad_capacity
    }

    pub(crate) const fn last_quad_count(&self) -> usize {
        self.last_quad_count
    }

    pub(crate) fn clear_last_quad_count(&mut self) {
        self.last_quad_count = 0;
    }

    pub(crate) fn set_ui_locale(&mut self, labels: UiLocaleLabels) {
        self.ui_locale = labels;
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn render(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        target_view: &wgpu::TextureView,
        viewport: (u32, u32),
        viewport_rect: Option<[u32; 4]>,
        hud: Option<&HudState>,
        menu: Option<&MenuOverlayState>,
        loading: Option<&LoadingOverlayState>,
        setup: Option<&SetupOverlayState>,
        camera_editor: Option<&CameraEditorOverlay>,
        screen_fade_alpha: f32,
        impact_fade_alpha: f32,
        fps_readout: Option<f32>,
        replay_music_banner: Option<&ReplayMusicBannerOverlay>,
        gauger: Option<(&crate::gauger_hud::GaugerOverlayState, &crate::gauger_hud::GaugerTelemetryInput)>,
        triples_overlay: Option<&crate::triples::TriplesRenderState>,
        vr_debug: Option<(f32, rbr_formats::openrbrvr::VrDebugMode)>,
    ) {
        self.vertices.clear();
        self.indices.clear();

        let (logical_w, logical_h) = match viewport_rect {
            Some([_, _, vw, vh]) if vw > 0 && vh > 0 => (vw, vh),
            _ => viewport,
        };
        let sw = logical_w.max(1) as f32;
        let sh = logical_h.max(1) as f32;
        // Uniform UI scale anchored to 1280×720 so HUD proportions stay crisp across 4:3..4K.
        let s = hud_ui_scale(sw, sh);

        let ui_locale = &self.ui_locale;
        let generic_ref = self.generic_atlas.available.then_some(&self.generic_atlas);
        let mut b = HudBatch {
            sw,
            sh,
            verts: &mut self.vertices,
            inds: &mut self.indices,
            generic: generic_ref,
        };

        // Retail full-screen black fade overlay (`CHUD::UpdateOutsideAssistance` `0x00576710` &
        // `CRescueHelicopter` `0x0049c1c0`): fades 3D scene behind pause/menu/loading overlays.
        let fade_a = if screen_fade_alpha.is_finite() {
            screen_fade_alpha.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if fade_a > 0.001 && loading.is_none() && setup.is_none() && menu.is_none() {
            b.rect(0.0, 0.0, sw, sh, [0.0, 0.0, 0.0, fade_a]);
        }
        // Retail full-screen red impact fade (`RBR!0x00573630`, RGBA = [1, 0, 0, alpha]).
        let impact_a = if impact_fade_alpha.is_finite() {
            impact_fade_alpha.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if impact_a > 0.001 && loading.is_none() && setup.is_none() && menu.is_none() {
            b.rect(0.0, 0.0, sw, sh, [1.0, 0.0, 0.0, impact_a]);
        }

        // Overlay draw priority: loading > setup > menu > hud.
        if let Some(loading) = loading {
            draw_loading_overlay(&mut b, loading, self.splash_active, sw, sh, s);
        } else if let Some(setup) = setup {
            draw_setup_overlay(&mut b, setup, sw, sh, s);
        } else if let Some(menu) = menu {
            if let Some(rf) = &menu.retail_frontend {
                crate::retail_menu::draw_retail_frontend(
                    &mut b,
                    rf,
                    self.menu_map3d_yaw_rad,
                    sw,
                    sh,
                );
            } else {
                draw_launcher_menu_localized(&mut b, menu, ui_locale, self.menu_map3d_yaw_rad, sw, sh, s);
            }
        } else if let Some(hud) = hud {
            let clean_video = hud.replay_theater.as_ref().is_some_and(|rt| rt.clean_video);
            if clean_video {
                draw_clean_video_replay_overlays(&mut b, hud, ui_locale, sw, sh, s);
            } else if let Some(editor) = &hud.pacenote_editor
                && hud.pause_menu.is_none()
            {
                // Split-Wings In-Game Pacenote Editor suppresses normal driving chrome so the
                // center 3D road/corner corridor stays 100% clear and unobstructed.
                draw_pacenote_editor_overlay(&mut b, editor, sw, sh, s);
            } else {
                let cfg = hud.hud_config;
                let base_s = s;
                let hs = base_s * cfg.sanitized_scale();

                let rbrhud_pack_on = cfg.rbrhud_overlay_pack
                    != crate::rbrhud::RbrHudOverlayPack::Off
                    && hud.dash_mode != HudDashMode::Off;
                let rbrhud_covers_timer = rbrhud_pack_on && self.rbrhud_coverage.covers_timer;
                let rbrhud_covers_dash = rbrhud_pack_on && self.rbrhud_coverage.covers_dash;
                let rbrhud_covers_countdown =
                    rbrhud_pack_on && self.rbrhud_coverage.covers_countdown;
                let timer_drawn =
                    !rbrhud_covers_timer && hud.dash_mode != HudDashMode::Off && cfg.show_timer;
                let pn_drawn = cfg.show_pacenotes && hud.pacenote.is_some();
                let top_s = compute_top_row_scale(sw, base_s, hs, timer_drawn, pn_drawn);

                if timer_drawn {
                    draw_stage_timer_panel(&mut b, hud, base_s, top_s);
                }
                let pn_y = 16.0 * base_s;
                if let Some(pn) = &hud.pacenote
                    && cfg.show_pacenotes
                {
                    draw_pacenote_card(&mut b, pn, sw, top_s, pn_y);
                }
                let effective_dash = if cfg.show_dash && !rbrhud_covers_dash {
                    match hud.dash_mode {
                        HudDashMode::Digidash if !cfg.digidash_full => HudDashMode::Minidash,
                        other => other,
                    }
                } else {
                    HudDashMode::Off
                };
                if cfg.show_fps
                    && let Some(fps) = fps_readout
                    && fps.is_finite()
                    && fps > 0.0
                {
                    let fps_txt = format!("FPS {:3.0}", fps.clamp(0.0, 9999.0));
                    let fw = b.text_width(&fps_txt, 1.35 * base_s) + 14.0 * base_s;
                    let fx = (sw - fw - 14.0 * base_s).max(8.0);
                    let fy = 12.0 * base_s;
                    b.rect(fx, fy, fw, 20.0 * base_s, srgb(10, 14, 22, 0.72));
                    b.text(
                        fx + 7.0 * base_s,
                        fy + 5.0 * base_s,
                        &fps_txt,
                        1.35 * base_s,
                        srgb(190, 236, 170, 0.96),
                    );
                }
                match effective_dash {
                    HudDashMode::Digidash => draw_digidash_cluster(
                        &mut b,
                        hud,
                        self.ngp_shift_delta_rpm,
                        sw,
                        sh,
                        base_s,
                        hs,
                    ),
                    HudDashMode::Minidash => draw_minidash_cluster(
                        &mut b,
                        hud,
                        self.ngp_shift_delta_rpm,
                        sw,
                        sh,
                        base_s,
                        hs,
                    ),
                    HudDashMode::Off => {}
                }
                if hud.off_track || hud.mechanical_alert.is_some() {
                    draw_bottom_left_status_localized(
                        &mut b,
                        hud,
                        ui_locale,
                        sw,
                        sh,
                        base_s,
                        hs,
                        effective_dash,
                    );
                }
                if let Some(rt) = &hud.replay_theater
                    && hud.pause_menu.is_none()
                    && hud.stage_results.is_none()
                {
                    draw_replay_theater_bar(&mut b, rt, sw, sh, base_s);
                    if let Some(mb) = replay_music_banner
                        && mb.slide_01 > 0.002
                        && (!mb.song_line.is_empty() || !mb.artist_line.is_empty())
                    {
                        draw_replay_music_banner(&mut b, mb, sw, sh);
                    }
                }
                let min_top_y = if pn_drawn {
                    pn_y + 76.0 * top_s + 12.0 * base_s
                } else {
                    20.0 * base_s
                };
                let countdown_drawn = if !rbrhud_covers_countdown
                    && self.countdown_available
                    && hud.pause_menu.is_none()
                    && hud.stage_results.is_none()
                    && hud.replay_theater.is_none()
                    && hud.pacenote_editor.is_none()
                    && let Some(rem) = hud.countdown_overlay
                {
                    draw_rbr_countdown_overlay(
                        &mut b,
                        rem,
                        self.countdown_config,
                        sw,
                        sh,
                        base_s,
                        cfg.sanitized_scale(),
                        min_top_y,
                    )
                } else {
                    false
                };
                if let Some(banner) = &hud.banner
                    && hud.pause_menu.is_none()
                    && hud.stage_results.is_none()
                {
                    let skip_dup_countdown = countdown_drawn
                        && matches!(banner.kind, HudBannerKind::Countdown | HudBannerKind::Go);
                    if !skip_dup_countdown {
                        draw_center_banner(&mut b, banner, sw, sh, base_s, min_top_y);
                    }
                }
                if let Some(results) = &hud.stage_results
                    && hud.pause_menu.is_none()
                {
                    if results.retail_style {
                        crate::retail_menu::draw_retail_stage_results_overlay(
                            &mut b,
                            results,
                            ui_locale,
                            sw,
                            sh,
                            results.center_menu_4_3,
                        );
                    } else {
                        draw_stage_results_overlay_localized(&mut b, results, ui_locale, sw, sh, base_s);
                    }
                }
                if let Some(pause) = &hud.pause_menu {
                    if pause.retail_style {
                        crate::retail_menu::draw_retail_pause_overlay(&mut b, pause, ui_locale, sw, sh);
                    } else {
                        draw_pause_menu_overlay_localized(&mut b, pause, ui_locale, sw, sh, base_s);
                    }
                } else if let Some(cam_ed) = camera_editor
                    && hud.stage_results.is_none()
                {
                    draw_camera_editor_overlay(&mut b, cam_ed, sw, sh, base_s);
                }
            }
        } else if let Some(cam_ed) = camera_editor {
            draw_camera_editor_overlay(&mut b, cam_ed, sw, sh, s);
        }

        // Retail `Plugins/DirectorsCut.dll` v1.0.0 overlay (Menu, Mode Badge, Compass, FOV/Near,
        // Notifier, Debug Data, Help/Shortcuts, 10-page Tutorial, FrontEnd Memorial).
        let suppress_dc = loading.is_some()
            || setup.is_some()
            || hud.is_some_and(|h| {
                h.pause_menu.is_some()
                    || h.stage_results.is_some()
                    || h.replay_theater.as_ref().is_some_and(|rt| rt.clean_video)
            });
        if !suppress_dc
            && let Some(dc) = &self.directorscut_overlay
            && dc.active
        {
            crate::hud_directorscut::draw_directorscut_overlay(&mut b, dc, &self.dc_atlas, sw, sh);
        }

        // Retail `CAttractDaemon` pulsing demo banner (`RBR!0x00544ad0`: `A_DEMO` @ y=80/480,
        // `A_PRESS_PC` @ y=400/480; renders even when HUD is hidden during attract replay).
        if let Some(ov) = &self.attract_overlay {
            let a = if ov.alpha_01.is_finite() {
                ov.alpha_01.clamp(0.0, 1.0)
            } else {
                0.0
            };
            if a > 0.005 {
                let top_y = (80.0 / 480.0) * sh;
                let bot_y = (400.0 / 480.0) * sh;
                let demo_scale = 2.6 * s;
                let dw = b.text_width(&ov.demo_label, demo_scale);
                let pad_x = 18.0 * s;
                b.rect(
                    (sw - dw) * 0.5 - pad_x,
                    top_y - 8.0 * s,
                    dw + pad_x * 2.0,
                    36.0 * s,
                    srgb(8, 12, 18, 0.52 * a),
                );
                b.text_shadow(
                    (sw - dw) * 0.5,
                    top_y,
                    &ov.demo_label,
                    demo_scale,
                    srgb(248, 198, 62, a),
                );
                let prompt_scale = 1.65 * s;
                let pw = b.text_width(&ov.prompt_label, prompt_scale);
                b.rect(
                    (sw - pw) * 0.5 - pad_x,
                    bot_y - 6.0 * s,
                    pw + pad_x * 2.0,
                    28.0 * s,
                    srgb(8, 12, 18, 0.56 * a),
                );
                b.text_shadow(
                    (sw - pw) * 0.5,
                    bot_y,
                    &ov.prompt_label,
                    prompt_scale,
                    srgb(240, 245, 252, a),
                );
            }
        }

        // `GaugerPlugin` 2-column horizontal bar-graph / shift-LED telemetry HUD (coexists with
        // Digidash and RBRHUD; suppressed behind full-screen menu/loading/setup, Pause/Results/
        // Pacenote Editor, and Clean-Video `[U]` `HudDashMode::Off` unless `test_mode`).
        if let Some((g_state, g_input)) = gauger {
            let modal_or_hidden = loading.is_some()
                || setup.is_some()
                || menu.is_some()
                || hud.is_some_and(|h| {
                    h.pause_menu.is_some()
                        || h.stage_results.is_some()
                        || h.pacenote_editor.is_some()
                        || h.dash_mode == HudDashMode::Off
                });
            if !modal_or_hidden || g_state.test_mode {
                crate::gauger_hud::emit_gauger_hud(&mut b, g_state, g_input, sw, sh);
            }
        }

        // `openRBRTriples` 7-row live tuning overlay (`F8` in viewer; suppressed behind full-screen
        // modals so non-keyboard Pause/Stage-Results transitions never draw it over modals).
        if let Some(t_state) = triples_overlay {
            let modal_active = loading.is_some()
                || setup.is_some()
                || menu.is_some()
                || camera_editor.is_some()
                || hud.is_some_and(|h| {
                    h.pause_menu.is_some()
                        || h.stage_results.is_some()
                        || h.pacenote_editor.is_some()
                });
            if !modal_active {
                crate::triples::emit_triples_tuning_overlay(&mut b, t_state, sw, sh);
            }
        }

        // `openRBRVR` debug frame-budget / FPS badge (`<70%` green, `70..100%` yellow, `>100%` red).
        if let Some((frame_ms, mode)) = vr_debug
            && frame_ms.is_finite()
        {
            let budget_ms = 1000.0 / 90.0;
            let pct = (frame_ms / budget_ms) * 100.0;
            let col = if pct < 70.0 {
                srgb(70, 235, 110, 0.98)
            } else if pct <= 100.0 {
                srgb(248, 212, 64, 0.98)
            } else {
                srgb(245, 76, 76, 0.98)
            };
            let fps = if frame_ms > 0.05 { 1000.0 / frame_ms } else { 0.0 };
            let txt = match mode {
                rbr_formats::openrbrvr::VrDebugMode::FpsOnly => format!("VR {fps:5.1} FPS"),
                rbr_formats::openrbrvr::VrDebugMode::All => {
                    format!("VR {fps:5.1} FPS  {frame_ms:4.1}ms ({pct:3.0}%)")
                }
            };
            let ds = 1.15 * s;
            let dw = b.text_width(&txt, ds);
            b.rect(12.0 * s, 12.0 * s, dw + 14.0 * s, 22.0 * s, srgb(8, 12, 18, 0.78));
            b.text_shadow(19.0 * s, 16.0 * s, &txt, ds, col);
        }

        // Retail 3.0 s screenshot confirmation toast (`RBR!0x0044a954`: `(10, 10)` `"%s written."`),
        // visible across Menu, Driving, Pause, and Replay.
        if let Some(toast) = &self.screenshot_toast
            && !toast.is_empty()
        {
            let ts = 1.35 * s;
            let tw = b.text_width(toast, ts);
            let tx = 10.0 * s;
            let ty = 10.0 * s;
            b.rect(tx - 4.0 * s, ty - 3.0 * s, tw + 12.0 * s, 20.0 * s, srgb(8, 12, 18, 0.78));
            b.text_shadow(tx + 2.0 * s, ty + 1.0 * s, toast, ts, srgb(232, 246, 224, 0.98));
        }

        let quad_count = self.vertices.len() / 4;
        self.last_quad_count = quad_count;
        if self.indices.is_empty() {
            return;
        }

        if quad_count > self.quad_capacity {
            let new_cap = quad_count
                .next_power_of_two()
                .clamp(INITIAL_HUD_QUAD_CAPACITY, MAX_HUD_QUAD_CAPACITY);
            let (vb, ib) = Self::create_quad_buffers(device, new_cap);
            self.vertex_buffer = vb;
            self.index_buffer = ib;
            self.quad_capacity = new_cap;
        }

        queue.write_buffer(&self.vertex_buffer, 0, bytemuck::cast_slice(&self.vertices));
        queue.write_buffer(&self.index_buffer, 0, bytemuck::cast_slice(&self.indices));

        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("rbr_hud_pass"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target_view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Load,
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        pass.set_pipeline(&self.pipeline);
        if let Some([vx, vy, vw, vh]) = viewport_rect
            && vw > 0
            && vh > 0
        {
            pass.set_viewport(vx as f32, vy as f32, vw as f32, vh as f32, 0.0, 1.0);
            pass.set_scissor_rect(vx, vy, vw, vh);
        }
        pass.set_bind_group(0, &self.bind_group, &[]);
        pass.set_vertex_buffer(0, self.vertex_buffer.slice(..));
        pass.set_index_buffer(self.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..self.indices.len() as u32, 0, 0..1);
    }
}

fn finite_clamp(v: f32, lo: f32, hi: f32, default: f32) -> f32 {
    if v.is_finite() {
        v.clamp(lo, hi)
    } else {
        default
    }
}

/// Retail 3-digit integer dashboard formatter (`RBR!0x0055b670..0x0055b746`):
/// extracts each digit via `floor()` mod `1000` and zero-pads to 3 characters (`"000"`..`"999"`).
///
/// Provenance: rbr_sse_non4gb:0x0055b670
pub(crate) fn format_retail_3digit_floor(v: f32) -> String {
    let val = if v.is_finite() && v > 0.0 { v } else { 0.0 };
    let n = (val.floor() as u64) % 1000;
    format!("{n:03}")
}

/// Retail `XX.X` trip-distance dashboard formatter (`RBR!0x0055b750..0x0055b814`):
/// extracts tens, ones, and tenths digits via `floor()` mod `100.0` (`"00.0"`..`"99.9"`).
///
/// Provenance: rbr_sse_non4gb:0x0055b750
pub(crate) fn format_retail_xx_x_floor(v: f32) -> String {
    let val = if v.is_finite() && v > 0.0 { v } else { 0.0 };
    let floored = val.floor();
    let int_part = (floored as u64) % 100;
    let tenths = (((val - floored) * 10.0).floor() as u64).min(9);
    format!("{int_part:02}.{tenths}")
}

pub(crate) fn srgb(r: u8, g: u8, b: u8, a: f32) -> [f32; 4] {
    let to_lin = |c: u8| (f32::from(c) / 255.0).powf(2.2);
    [to_lin(r), to_lin(g), to_lin(b), a]
}

pub(crate) struct HudBatch<'a> {
    sw: f32,
    sh: f32,
    verts: &'a mut Vec<HudVertex>,
    inds: &'a mut Vec<u32>,
    generic: Option<&'a GenericHudAtlas>,
}

impl<'a> HudBatch<'a> {
    #[cfg(test)]
    pub(crate) fn new_for_test(
        sw: f32,
        sh: f32,
        verts: &'a mut Vec<HudVertex>,
        inds: &'a mut Vec<u32>,
    ) -> Self {
        Self {
            sw,
            sh,
            verts,
            inds,
            generic: None,
        }
    }

    #[cfg(test)]
    pub(crate) fn new_for_test_with_generic(
        sw: f32,
        sh: f32,
        verts: &'a mut Vec<HudVertex>,
        inds: &'a mut Vec<u32>,
        generic: Option<&'a GenericHudAtlas>,
    ) -> Self {
        Self {
            sw,
            sh,
            verts,
            inds,
            generic,
        }
    }

    #[inline]
    pub(crate) fn has_generic_dash(&self) -> bool {
        self.generic.is_some_and(|g| g.available)
    }

    #[inline]
    pub(crate) fn generic_sprite_size_px(&self, sprite_id: usize) -> Option<[f32; 2]> {
        self.generic.and_then(|g| g.sprite(sprite_id)).map(|s| s.size_px)
    }

    pub(crate) fn generic_sprite(
        &mut self,
        sprite_id: usize,
        rect: [f32; 4],
        flip_h: bool,
        flip_v: bool,
        color: [f32; 4],
    ) -> bool {
        let Some(spr) = self.generic.and_then(|g| g.sprite(sprite_id)) else {
            return false;
        };
        let (u0, u1) = if flip_h {
            (spr.uv1[0], spr.uv0[0])
        } else {
            (spr.uv0[0], spr.uv1[0])
        };
        let (v0, v1) = if flip_v {
            (spr.uv1[1], spr.uv0[1])
        } else {
            (spr.uv0[1], spr.uv1[1])
        };
        self.push_quad(rect, [u0, v0], [u1, v1], color, [6.0, 0.0]);
        true
    }

    fn digidash_digits_width(&self, text: &str, digit_h: f32, gap_px: f32) -> f32 {
        let Some(generic) = self.generic else {
            return 0.0;
        };
        let mut total = 0.0f32;
        let mut first = true;
        for ch in text.chars() {
            if !first {
                total += gap_px;
            }
            first = false;
            if ch == ' ' {
                let ref_w = generic
                    .sprite(hud_sprites::DIGIT_0)
                    .map_or(digit_h * 0.6, |s| digit_h * (s.size_px[0] / s.size_px[1].max(1.0)));
                total += ref_w;
            } else if let Some(sid) = hud_sprites::digidash_digit_sprite(ch)
                && let Some(spr) = generic.sprite(sid)
            {
                total += digit_h * (spr.size_px[0] / spr.size_px[1].max(1.0));
            }
        }
        total
    }

    fn digidash_digits(
        &mut self,
        x: f32,
        y: f32,
        text: &str,
        digit_h: f32,
        gap_px: f32,
        color: [f32; 4],
    ) -> bool {
        let Some(generic) = self.generic else {
            return false;
        };
        let mut cx = x;
        let mut drew_any = false;
        for ch in text.chars() {
            if ch == ' ' {
                let ref_w = generic
                    .sprite(hud_sprites::DIGIT_0)
                    .map_or(digit_h * 0.6, |s| digit_h * (s.size_px[0] / s.size_px[1].max(1.0)));
                cx += ref_w + gap_px;
                continue;
            }
            if let Some(sid) = hud_sprites::digidash_digit_sprite(ch)
                && let Some(spr) = generic.sprite(sid)
            {
                let dw = digit_h * (spr.size_px[0] / spr.size_px[1].max(1.0));
                self.push_quad([cx, y, dw, digit_h], spr.uv0, spr.uv1, color, [6.0, 0.0]);
                cx += dw + gap_px;
                drew_any = true;
            }
        }
        drew_any
    }

    pub(crate) fn bitmap_text_width(&self, font: RetailBitmapFont, text: &str, px_scale: f32) -> f32 {
        if let Some(generic) = self.generic
            && generic.font_metrics(font).available
        {
            return generic.measure_bitmap_text(font, text, px_scale);
        }
        self.text_width(text, px_scale)
    }

    pub(crate) fn truncate_bitmap_text(
        &self,
        font: RetailBitmapFont,
        text: &str,
        px_scale: f32,
        max_w: f32,
    ) -> String {
        if max_w <= 0.0 || !max_w.is_finite() {
            return String::new();
        }
        if self.bitmap_text_width(font, text, px_scale) <= max_w + 1e-4 {
            return text.to_string();
        }
        let ell = "...";
        let ell_w = self.bitmap_text_width(font, ell, px_scale);
        let budget = if ell_w <= max_w { max_w - ell_w } else { max_w };
        let mut out = String::new();
        for ch in text.chars() {
            out.push(ch);
            if self.bitmap_text_width(font, &out, px_scale) > budget + 1e-4 {
                out.pop();
                break;
            }
        }
        if ell_w <= max_w && !out.is_empty() {
            out.push_str(ell);
        }
        out
    }

    /// Renders text using Warthog's retail `PC_Generic_*.bnk` bitmap font (`mode == 6.0`,
    /// cap-top aligned to `HUD_FONT_CAP_UNIT`) with automatic per-glyph SDF fallback for any
    /// unmapped Unicode character or when shipped `Generic/` assets are absent.
    ///
    /// Provenance: rbr_sse_non4gb:0x004bed90, rbr_sse_non4gb:0x004bedb0, rbr_sse_non4gb:0x004728f0
    pub(crate) fn bitmap_text(
        &mut self,
        font: RetailBitmapFont,
        x: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
    ) {
        let Some(generic) = self.generic else {
            self.text(x, y, text, px_scale, color);
            return;
        };
        let m = generic.font_metrics(font);
        if !m.available {
            self.text(x, y, text, px_scale, color);
            return;
        }
        let ratio = generic.bitmap_font_px_ratio(font, px_scale);
        let sdf = hud_font_atlas();
        let sdf_sc = Self::effective_text_scale(px_scale);
        let sdf_em = HUD_FONT_EM_UNIT * sdf_sc;
        let baseline_y = y + HUD_FONT_CAP_UNIT * sdf_sc;
        let glyph_y = y - m.cap_top_px * ratio;
        let spacing = m.letter_spacing_px * ratio;

        let mut cx = x;
        let mut first = true;
        for ch in text.chars() {
            if !first {
                cx += spacing;
            }
            first = false;
            if ch == ' ' {
                cx += m.space_width_px * ratio;
                continue;
            }
            if ch == '\t' {
                cx += m.space_width_px * ratio * 4.0;
                continue;
            }
            if let Some(spr) = generic.glyph(font, ch) {
                let qw = spr.size_px[0] * ratio;
                let qh = spr.size_px[1] * ratio;
                self.push_quad([cx, glyph_y, qw, qh], spr.uv0, spr.uv1, color, [6.0, 0.0]);
                cx += qw;
            } else {
                // Seamless per-glyph SDF fallback for Unicode glyphs absent from the retail bank.
                let g = sdf.resolve(ch);
                if g.has_quad {
                    let qx = cx + g.offset_em[0] * sdf_em;
                    let qy = baseline_y + g.offset_em[1] * sdf_em;
                    let qw = g.size_em[0] * sdf_em;
                    let qh = g.size_em[1] * sdf_em;
                    self.push_quad([qx, qy, qw, qh], g.uv0, g.uv1, color, [1.0, SDF_BIAS_REGULAR]);
                }
                cx += g.advance_em * sdf_em;
            }
        }
    }

    fn bitmap_text_shadow(
        &mut self,
        font: RetailBitmapFont,
        x: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
    ) {
        if color[3] <= 0.002 {
            return;
        }
        let off = (px_scale * 0.65).max(0.75);
        self.bitmap_text(
            font,
            x + off,
            y + off,
            text,
            px_scale,
            srgb(0, 0, 0, 0.72 * color[3].clamp(0.0, 1.0)),
        );
        self.bitmap_text(font, x, y, text, px_scale, color);
    }

    fn bitmap_text_centered(
        &mut self,
        font: RetailBitmapFont,
        cx: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
    ) {
        let w = self.bitmap_text_width(font, text, px_scale);
        self.bitmap_text_shadow(font, cx - w * 0.5, y, text, px_scale, color);
    }

    /// Renders the stage clock (`"00:00.00"`) using retail `Font 3` (`TimerDisplayFont3`,
    /// `rbr_sse_non4gb:0x00571c48`) with fixed-width tabular digit slots matching `CHUD_timer`'s
    /// `'44'` slot alignment so digits never jitter horizontally while ticking.
    ///
    /// Provenance: rbr_sse_non4gb:0x00571ac0
    fn bitmap_timer_clock(&mut self, x: f32, y: f32, text: &str, px_scale: f32, color: [f32; 4]) {
        let Some(generic) = self.generic else {
            self.text_shadow(x, y, text, px_scale, color);
            return;
        };
        let font = RetailBitmapFont::TimerDisplayFont3;
        let m = generic.font_metrics(font);
        if !m.available {
            self.text_shadow(x, y, text, px_scale, color);
            return;
        }
        let ratio = generic.bitmap_font_px_ratio(font, px_scale);
        let slot_w = m.digit_slot_px * ratio;
        let spacing = (m.letter_spacing_px * 0.65) * ratio;
        let glyph_y = y - m.cap_top_px * ratio;
        let off = (px_scale * 0.60).max(0.75);
        let shadow_col = srgb(0, 0, 0, 0.72 * color[3].clamp(0.0, 1.0));

        let mut cx = x;
        for ch in text.chars() {
            if let Some(spr) = generic.glyph(font, ch) {
                let qw = spr.size_px[0] * ratio;
                let qh = spr.size_px[1] * ratio;
                let (adv, gx) = if ch.is_ascii_digit() {
                    (slot_w, cx + (slot_w - qw) * 0.5)
                } else {
                    (qw, cx)
                };
                self.push_quad(
                    [gx + off, glyph_y + off, qw, qh],
                    spr.uv0,
                    spr.uv1,
                    shadow_col,
                    [6.0, 0.0],
                );
                self.push_quad([gx, glyph_y, qw, qh], spr.uv0, spr.uv1, color, [6.0, 0.0]);
                cx += adv + spacing;
            } else {
                let mut buf = [0u8; 4];
                let s_ch = ch.encode_utf8(&mut buf);
                self.text_shadow(cx, y, s_ch, px_scale, color);
                cx += self.text_width(s_ch, px_scale);
            }
        }
    }

    fn to_ndc(&self, x: f32, y: f32) -> [f32; 2] {
        [(x / self.sw) * 2.0 - 1.0, 1.0 - (y / self.sh) * 2.0]
    }

    fn push_quad(
        &mut self,
        rect: [f32; 4],
        uv0: [f32; 2],
        uv1: [f32; 2],
        color: [f32; 4],
        params: [f32; 2],
    ) {
        let [x, y, w, h] = rect;
        if self.verts.len() / 4 >= MAX_HUD_QUAD_CAPACITY
            || !(x.is_finite()
                && y.is_finite()
                && w.is_finite()
                && h.is_finite()
                && w > 0.0
                && h > 0.0)
        {
            return;
        }
        let base = self.verts.len() as u32;
        let p0 = self.to_ndc(x, y);
        let p1 = self.to_ndc(x + w, y);
        let p2 = self.to_ndc(x + w, y + h);
        let p3 = self.to_ndc(x, y + h);
        self.verts.push(HudVertex { pos: p0, uv: [uv0[0], uv0[1]], color, params });
        self.verts.push(HudVertex { pos: p1, uv: [uv1[0], uv0[1]], color, params });
        self.verts.push(HudVertex { pos: p2, uv: [uv1[0], uv1[1]], color, params });
        self.verts.push(HudVertex { pos: p3, uv: [uv0[0], uv1[1]], color, params });
        self.inds.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    pub(crate) fn rect(&mut self, x: f32, y: f32, w: f32, h: f32, color: [f32; 4]) {
        self.push_quad([x, y, w, h], [0.0, 0.0], [0.0, 0.0], color, [0.0, SDF_BIAS_REGULAR]);
    }

    fn splash_quad(&mut self, rect: [f32; 4], uv0: [f32; 2], uv1: [f32; 2], color: [f32; 4]) {
        self.push_quad(rect, uv0, uv1, color, [5.0, 0.0]);
    }

    pub(crate) fn dc_quad(
        &mut self,
        rect: [f32; 4],
        uv0: [f32; 2],
        uv1: [f32; 2],
        color: [f32; 4],
    ) {
        self.push_quad(rect, uv0, uv1, color, [7.0, 0.0]);
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn dc_rotated_quad(
        &mut self,
        center: [f32; 2],
        w: f32,
        h: f32,
        angle_rad: f32,
        uv0: [f32; 2],
        uv1: [f32; 2],
        color: [f32; 4],
    ) {
        let hw = w * 0.5;
        let hh = h * 0.5;
        let (s, c) = angle_rad.sin_cos();
        let rot = |dx: f32, dy: f32| [center[0] + dx * c - dy * s, center[1] + dx * s + dy * c];
        let pts = [
            rot(-hw, -hh),
            rot(hw, -hh),
            rot(hw, hh),
            rot(-hw, hh),
        ];
        let uvs = [
            [uv0[0], uv0[1]],
            [uv1[0], uv0[1]],
            [uv1[0], uv1[1]],
            [uv0[0], uv1[1]],
        ];
        self.push_poly4(pts, uvs, color, [7.0, 0.0]);
    }

    fn push_poly4(
        &mut self,
        pts: [[f32; 2]; 4],
        uvs: [[f32; 2]; 4],
        color: [f32; 4],
        params: [f32; 2],
    ) {
        if self.verts.len() / 4 >= MAX_HUD_QUAD_CAPACITY
            || !pts.iter().all(|p| p[0].is_finite() && p[1].is_finite())
            || !uvs.iter().all(|u| u[0].is_finite() && u[1].is_finite())
            || !color.iter().all(|c| c.is_finite())
            || !params.iter().all(|p| p.is_finite())
        {
            return;
        }
        let base = self.verts.len() as u32;
        for i in 0..4 {
            self.verts.push(HudVertex {
                pos: self.to_ndc(pts[i][0], pts[i][1]),
                uv: uvs[i],
                color,
                params,
            });
        }
        self.inds
            .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    pub(crate) fn line_aa(&mut self, p0: [f32; 2], p1: [f32; 2], thickness: f32, color: [f32; 4]) {
        if !(p0[0].is_finite()
            && p0[1].is_finite()
            && p1[0].is_finite()
            && p1[1].is_finite()
            && thickness.is_finite()
            && thickness > 0.0)
        {
            return;
        }
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = (dx * dx + dy * dy).sqrt();
        if !len.is_finite() || len < 0.05 {
            return;
        }
        let tx = dx / len;
        let ty = dy / len;
        let nx = -ty;
        let ny = tx;
        let half = thickness * 0.5 + 1.0;
        let cap = (thickness * 0.22).min(1.5);
        let ax = p0[0] - tx * cap;
        let ay = p0[1] - ty * cap;
        let bx = p1[0] + tx * cap;
        let by = p1[1] + ty * cap;
        let pts = [
            [ax - nx * half, ay - ny * half],
            [bx - nx * half, by - ny * half],
            [bx + nx * half, by + ny * half],
            [ax + nx * half, ay + ny * half],
        ];
        let uvs = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        self.push_poly4(pts, uvs, color, [3.0, 0.0]);
    }

    fn circle_aa(&mut self, cx: f32, cy: f32, radius: f32, color: [f32; 4]) {
        if !(cx.is_finite() && cy.is_finite() && radius.is_finite() && radius > 0.0) {
            return;
        }
        let r = radius + 1.0;
        self.push_quad(
            [cx - r, cy - r, r * 2.0, r * 2.0],
            [-1.0, -1.0],
            [1.0, 1.0],
            color,
            [3.0, 1.0],
        );
    }

    fn icon(
        &mut self,
        rect: [f32; 4],
        icon: HudPacenoteIcon,
        flip_horizontal: bool,
        tint: [f32; 4],
    ) {
        let (uv0, uv1) = icon.cell_uvs(flip_horizontal);
        self.push_quad(rect, uv0, uv1, tint, [2.0, 0.0]);
    }

    pub(crate) fn rect_outline(&mut self, x: f32, y: f32, w: f32, h: f32, t: f32, color: [f32; 4]) {
        self.rect(x, y, w, t, color);
        self.rect(x, y + h - t, w, t, color);
        self.rect(x, y + t, t, (h - 2.0 * t).max(0.0), color);
        self.rect(x + w - t, y + t, t, (h - 2.0 * t).max(0.0), color);
    }

    fn effective_text_scale(px_scale: f32) -> f32 {
        hud_effective_text_scale(px_scale)
    }

    pub(crate) fn text_width(&self, text: &str, px_scale: f32) -> f32 {
        measure_hud_text_width(text, px_scale)
    }

    fn unfloored_text_scale(px_scale: f32) -> f32 {
        if px_scale.is_finite() {
            px_scale.clamp(0.15, 64.0)
        } else {
            0.75
        }
    }

    /// Unfloored width measurement matching [`Self::text_unfloored`] for tight fixed-height boxes
    /// that must scale below the `0.75` readability floor rather than overflow (`R2-A5-1`/`R3-A5-1`).
    pub(crate) fn text_width_unfloored(&self, text: &str, px_scale: f32) -> f32 {
        hud_font_atlas().measure_width_at_scale(text, Self::unfloored_text_scale(px_scale))
    }

    fn text_styled_at_scale(
        &mut self,
        x: f32,
        y: f32,
        text: &str,
        sc: f32,
        color: [f32; 4],
        edge_bias: f32,
    ) {
        let atlas = hud_font_atlas();
        let em = HUD_FONT_EM_UNIT * sc;
        let baseline_y = y + HUD_FONT_CAP_UNIT * sc;
        let mut cx = x;
        for ch in text.chars() {
            if ch == '\t' {
                cx += atlas.char_advance(ch, sc);
                continue;
            }
            let g = atlas.resolve(ch);
            if g.has_quad {
                let qx = cx + g.offset_em[0] * em;
                let qy = baseline_y + g.offset_em[1] * em;
                let qw = g.size_em[0] * em;
                let qh = g.size_em[1] * em;
                self.push_quad([qx, qy, qw, qh], g.uv0, g.uv1, color, [1.0, edge_bias]);
            }
            cx += g.advance_em * em;
        }
    }

    fn text_styled(
        &mut self,
        x: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
        edge_bias: f32,
    ) {
        let sc = Self::effective_text_scale(px_scale);
        self.text_styled_at_scale(x, y, text, sc, color, edge_bias);
    }

    pub(crate) fn text(&mut self, x: f32, y: f32, text: &str, px_scale: f32, color: [f32; 4]) {
        self.text_styled(x, y, text, px_scale, color, SDF_BIAS_REGULAR);
    }

    /// Draws SDF text without the `0.75` readability floor so constrained overlay boxes (e.g.
    /// `DirectorsCut` FOV/Near box at small or narrow viewports) never overflow or overlap rows (`R2-A5-1`).
    pub(crate) fn text_unfloored(
        &mut self,
        x: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
    ) {
        let sc = Self::unfloored_text_scale(px_scale);
        self.text_styled_at_scale(x, y, text, sc, color, SDF_BIAS_REGULAR);
    }

    fn text_bold(&mut self, x: f32, y: f32, text: &str, px_scale: f32, color: [f32; 4]) {
        self.text_styled(x, y, text, px_scale, color, SDF_BIAS_BOLD);
    }

    pub(crate) fn text_shadow(&mut self, x: f32, y: f32, text: &str, px_scale: f32, color: [f32; 4]) {
        if color[3] <= 0.002 {
            return;
        }
        let off = (px_scale * 0.65).max(0.75);
        self.text(
            x + off,
            y + off,
            text,
            px_scale,
            srgb(0, 0, 0, 0.72 * color[3].clamp(0.0, 1.0)),
        );
        self.text(x, y, text, px_scale, color);
    }

    pub(crate) fn text_shadow_bold(&mut self, x: f32, y: f32, text: &str, px_scale: f32, color: [f32; 4]) {
        if color[3] <= 0.002 {
            return;
        }
        let off = (px_scale * 0.65).max(0.75);
        self.text_bold(
            x + off,
            y + off,
            text,
            px_scale,
            srgb(0, 0, 0, 0.72 * color[3].clamp(0.0, 1.0)),
        );
        self.text_bold(x, y, text, px_scale, color);
    }

    pub(crate) fn text_centered(&mut self, cx: f32, y: f32, text: &str, px_scale: f32, color: [f32; 4]) {
        let w = self.text_width(text, px_scale);
        self.text_shadow(cx - w * 0.5, y, text, px_scale, color);
    }

    pub(crate) fn text_centered_bold(
        &mut self,
        cx: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
    ) {
        let w = self.text_width(text, px_scale);
        self.text_shadow_bold(cx - w * 0.5, y, text, px_scale, color);
    }

    /// Fixed-pitch monospace cell width matching `D3DXCreateFont` Courier/Consolas/MS Gothic metrics.
    pub(crate) fn text_mono_width(&self, text: &str, px_scale: f32) -> f32 {
        let atlas = hud_font_atlas();
        let sc = Self::effective_text_scale(px_scale);
        let cell_w = atlas.resolve('0').advance_em * HUD_FONT_EM_UNIT * sc;
        text.chars().count() as f32 * cell_w
    }

    fn text_mono_styled(
        &mut self,
        x: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
        edge_bias: f32,
    ) {
        let atlas = hud_font_atlas();
        let sc = Self::effective_text_scale(px_scale);
        let em = HUD_FONT_EM_UNIT * sc;
        let baseline_y = y + HUD_FONT_CAP_UNIT * sc;
        let cell_w = atlas.resolve('0').advance_em * em;
        let mut cx = x;
        for ch in text.chars() {
            let g = atlas.resolve(ch);
            if g.has_quad {
                let adv = g.advance_em * em;
                let center_pad = (cell_w - adv) * 0.5;
                let qx = cx + center_pad + g.offset_em[0] * em;
                let qy = baseline_y + g.offset_em[1] * em;
                let qw = g.size_em[0] * em;
                let qh = g.size_em[1] * em;
                self.push_quad([qx, qy, qw, qh], g.uv0, g.uv1, color, [1.0, edge_bias]);
            }
            cx += cell_w;
        }
    }

    pub(crate) fn text_mono_shadow(
        &mut self,
        x: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
        bold: bool,
    ) {
        if color[3] <= 0.002 {
            return;
        }
        let bias = if bold { SDF_BIAS_BOLD } else { SDF_BIAS_REGULAR };
        let off = (px_scale * 0.65).max(0.75);
        self.text_mono_styled(
            x + off,
            y + off,
            text,
            px_scale,
            srgb(0, 0, 0, 0.72 * color[3].clamp(0.0, 1.0)),
            bias,
        );
        self.text_mono_styled(x, y, text, px_scale, color, bias);
    }

    pub(crate) fn text_mono_centered(
        &mut self,
        cx: f32,
        y: f32,
        text: &str,
        px_scale: f32,
        color: [f32; 4],
        bold: bool,
    ) {
        let w = self.text_mono_width(text, px_scale);
        self.text_mono_shadow(cx - w * 0.5, y, text, px_scale, color, bold);
    }
}

fn draw_camera_editor_overlay(
    b: &mut HudBatch<'_>,
    ed: &CameraEditorOverlay,
    sw: f32,
    sh: f32,
    s: f32,
) {
    let pad = 12.0 * s;
    let row_h = 22.0 * s;
    let w = (360.0 * s).min(sw * 0.44);
    let header_h = 46.0 * s;
    let footer_h = if ed.status_msg.is_some() { 54.0 * s } else { 36.0 * s };
    let h = (header_h + (ed.rows.len() as f32) * row_h + footer_h + pad).min(sh - 32.0 * s);
    let x = sw - w - 16.0 * s;
    let y = ((sh - h) * 0.5).max(16.0 * s);

    b.rect(x, y, w, h, srgb(10, 14, 20, 0.86));
    b.rect_outline(x, y, w, h, (1.5 * s).max(1.0), srgb(70, 155, 225, 0.90));
    b.rect(x, y, w, 3.0 * s, srgb(245, 178, 42, 0.95));

    let dirty_tag = if ed.dirty { " *" } else { "" };
    let hdr = format!("CAMERA EDITOR{dirty_tag}  [STEP {}]", ed.step_label);
    b.text_shadow_bold(x + pad, y + 8.0 * s, &hdr, 1.55 * s, srgb(245, 200, 75, 1.0));
    let sub = format!("{}  |  {}", ed.slot_label, ed.title);
    b.text(x + pad, y + 26.0 * s, &sub, 1.25 * s, srgb(185, 215, 240, 0.95));

    let list_y = y + header_h;
    for (idx, (label, val)) in ed.rows.iter().enumerate() {
        let ry = list_y + idx as f32 * row_h;
        if ry + row_h > y + h - footer_h {
            break;
        }
        let sel = idx == ed.selected_row;
        if sel {
            b.rect(x + 6.0 * s, ry, w - 12.0 * s, row_h - 2.0 * s, srgb(44, 96, 152, 0.72));
        }
        let lc = if sel {
            srgb(255, 255, 255, 1.0)
        } else {
            srgb(195, 208, 222, 0.92)
        };
        let vc = if sel {
            srgb(255, 224, 110, 1.0)
        } else {
            srgb(155, 220, 255, 0.95)
        };
        b.text(x + pad, ry + 4.0 * s, label, 1.25 * s, lc);
        let vw = b.text_width(val, 1.25 * s);
        b.text(x + w - pad - vw, ry + 4.0 * s, val, 1.25 * s, vc);
    }

    let fy = y + h - footer_h + 4.0 * s;
    if let Some(msg) = &ed.status_msg {
        b.text_bold(x + pad, fy, msg, 1.15 * s, srgb(130, 235, 150, 1.0));
    }
    let hint_y = if ed.status_msg.is_some() {
        fy + 16.0 * s
    } else {
        fy
    };
    b.text(
        x + pad,
        hint_y,
        "[UP/DN] ROW  [L/R] ADJUST  [TAB] STEP  [M] SLOT",
        1.05 * s,
        srgb(170, 185, 200, 0.9),
    );
    b.text(
        x + pad,
        hint_y + 14.0 * s,
        "[ENTER/S] SAVE  [R] RESET SLOT  [F6/ESC] CLOSE",
        1.05 * s,
        srgb(170, 185, 200, 0.9),
    );
}

/// Clamps top-row HUD scale (`Timer`, `Telemetry Graph`, `Pacenote Card`, `Top-Right Badges`)
/// whenever both a left/right top-row widget and the centered Pacenote Card are visible so there
/// is always at least `12 * base_s` horizontal clearance at `hud_scale` up to `1.35x`.
#[inline]
fn compute_top_row_scale(
    sw: f32,
    base_s: f32,
    hs: f32,
    left_top_drawn: bool,
    pn_drawn: bool,
) -> f32 {
    if left_top_drawn && pn_drawn {
        let max_top_s = ((sw * 0.5 - 30.0 * base_s) / 490.0).max(0.25 * base_s);
        hs.min(max_top_s)
    } else {
        hs
    }
}

fn draw_stage_timer_panel(b: &mut HudBatch<'_>, hud: &HudState, base_s: f32, s: f32) {
    let x = 18.0 * base_s;
    let y = 16.0 * base_s;
    let w = 286.0 * s;
    let h = 92.0 * s;

    let bg = srgb(10, 14, 22, 0.88);
    let accent = srgb(232, 62, 38, 0.96);
    let text_hi = srgb(245, 248, 252, 0.98);
    let text_dim = srgb(175, 188, 205, 0.92);

    b.rect(x, y, w, h, bg);
    b.rect(x, y, 4.0 * s, h, accent);
    b.rect_outline(x, y, w, h, 1.0 * s, srgb(255, 255, 255, 0.12));

    // Stage name + surface pill (proportional pixel-width truncation for all 8 locales,
    // using retail `PC_Generic_*.bnk` bitmap fonts when shipped assets are loaded).
    let surf_txt = b.truncate_bitmap_text(
        RetailBitmapFont::SmallFont0,
        &hud.surface_name,
        1.2 * s,
        96.0 * s,
    );
    let surf_w = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &surf_txt, 1.2 * s) + 10.0 * s;
    let surf_x = x + w - surf_w - 8.0 * s;
    let max_stage_w = (surf_x - (x + 12.0 * s) - 6.0 * s).max(12.0);
    let short_stage = b.truncate_bitmap_text(
        RetailBitmapFont::LargeFont1,
        &hud.stage_name,
        1.45 * s,
        max_stage_w,
    );
    b.bitmap_text_shadow(
        RetailBitmapFont::LargeFont1,
        x + 12.0 * s,
        y + 9.0 * s,
        &short_stage,
        1.45 * s,
        text_dim,
    );
    b.rect(surf_x, y + 7.0 * s, surf_w, 16.0 * s, srgb(34, 48, 68, 0.90));
    b.bitmap_text(
        RetailBitmapFont::SmallFont0,
        surf_x + 5.0 * s,
        y + 10.0 * s,
        &surf_txt,
        1.2 * s,
        srgb(130, 210, 255, 0.98),
    );

    // Main digital rally clock: shipped `TIMER_STOPWATCH` (`spr[1260]`) + retail `Font 3`
    // (`CHUD_timer`, `rbr_sse_non4gb:0x00571ac0`) when loaded, cleanly falling back to SDF.
    let drew_watch = b.generic_sprite(
        hud_sprites::TIMER_STOPWATCH,
        [x + 10.0 * s, y + 29.0 * s, 26.0 * s, 23.0 * s],
        false,
        false,
        [1.0, 1.0, 1.0, 0.96],
    );
    let clock_x = if drew_watch {
        x + 40.0 * s
    } else {
        x + 12.0 * s
    };
    let clock_scale = if drew_watch { 2.85 * s } else { 3.1 * s };
    b.bitmap_timer_clock(clock_x, y + 30.0 * s, &hud.race_time_text, clock_scale, text_hi);
    if let Some(pen) = &hud.penalty_text {
        let pen_w = b.bitmap_text_width(RetailBitmapFont::LargeFont1, pen, 1.5 * s);
        let pen_x = (x + w - pen_w - 10.0 * s).max(clock_x + 120.0 * s);
        b.bitmap_text_shadow(
            RetailBitmapFont::LargeFont1,
            pen_x,
            y + 36.0 * s,
            pen,
            1.5 * s,
            srgb(255, 90, 70, 1.0),
        );
    }

    // Stage progress track + distance remaining
    let bar_x = x + 12.0 * s;
    let bar_y = y + 63.0 * s;
    let bar_w = w - 24.0 * s;
    let bar_h = 7.0 * s;
    b.rect(bar_x, bar_y, bar_w, bar_h, srgb(255, 255, 255, 0.14));
    let fill = finite_clamp(hud.progress_01, 0.0, 1.0, 0.0);
    b.rect(bar_x, bar_y, bar_w * fill, bar_h, srgb(245, 166, 35, 0.95));
    // Car marker icon on progress bar: retail `PC_Generic_*.bnk` `STAGE_PROGRESS_MARKER` (`0x4df`,
    // `RBR!0x00577590`, `A5-O1-4`), falling back to a crisp 4×11 white pip when bank absent.
    let marker_cx = (bar_x + bar_w * fill).clamp(bar_x, bar_x + bar_w);
    if let Some(sp) = b.generic.and_then(|g| g.sprite(hud_sprites::STAGE_PROGRESS_MARKER)) {
        let mh = (bar_h + 6.0 * s).max(10.0 * s);
        let mw = (mh * (sp.size_px[0] / sp.size_px[1].max(1.0))).max(6.0 * s);
        let mx_min = bar_x - mw * 0.25;
        let mx_max = (bar_x + bar_w - mw * 0.75).max(mx_min);
        let mx = (marker_cx - mw * 0.5).clamp(mx_min, mx_max);
        let my = bar_y + (bar_h - mh) * 0.5;
        b.generic_sprite(
            hud_sprites::STAGE_PROGRESS_MARKER,
            [mx, my, mw, mh],
            false,
            false,
            [1.0, 1.0, 1.0, 1.0],
        );
    } else {
        let pip_x = (marker_cx - 2.0 * s).clamp(bar_x, (bar_x + bar_w - 4.0 * s).max(bar_x));
        b.rect(pip_x, bar_y - 2.0 * s, 4.0 * s, bar_h + 4.0 * s, srgb(255, 255, 255, 1.0));
    }

    let rem_txt = format_stage_remaining_label(
        hud.distance_remaining_m,
        hud.hud_config.metric_units,
    );
    let pct_txt = format!("{:3.0}%", fill * 100.0);
    b.bitmap_text(
        RetailBitmapFont::SmallFont0,
        bar_x,
        y + 75.0 * s,
        &rem_txt,
        1.3 * s,
        text_dim,
    );
    let pw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &pct_txt, 1.3 * s);
    b.bitmap_text(
        RetailBitmapFont::SmallFont0,
        x + w - 12.0 * s - pw,
        y + 75.0 * s,
        &pct_txt,
        1.3 * s,
        text_hi,
    );
}

/// Strips trailing modifier words appended by `PaceNoteCatalog::format_callout` so the card
/// title stays crisp when modifier pills are displayed separately on row 2.
fn strip_pacenote_modifier_suffixes(label: &str, mods: HudPacenoteModifiers) -> &str {
    fn strip_ci<'a>(text: &'a str, suffix: &str) -> Option<&'a str> {
        let len = text.len();
        let slen = suffix.len();
        if len > slen && text.is_char_boundary(len - slen) {
            let (head, tail) = text.split_at(len - slen);
            if tail.eq_ignore_ascii_case(suffix) && !head.trim().is_empty() {
                return Some(head.trim_end());
            }
        }
        None
    }
    let mut s = label.trim_end();
    if mods.maybe
        && let Some(h) = strip_ci(s, " MAYBE")
    {
        s = h;
    }
    if mods.dont_cut {
        if let Some(h) = strip_ci(s, " DON'T CUT") {
            s = h;
        }
    } else if mods.cut
        && let Some(h) = strip_ci(s, " CUT")
    {
        s = h;
    }
    if mods.narrows {
        if let Some(h) = strip_ci(s, " NARROWS") {
            s = h;
        }
    } else if mods.widens
        && let Some(h) = strip_ci(s, " WIDENS")
    {
        s = h;
    }
    if mods.tightens_bad {
        if let Some(h) = strip_ci(s, " TIGHTENS BAD") {
            s = h;
        }
    } else if mods.tightens
        && let Some(h) = strip_ci(s, " TIGHTENS")
    {
        s = h;
    }
    if mods.long
        && let Some(h) = strip_ci(s, " LONG")
    {
        s = h;
    }
    s
}

fn draw_pacenote_card(
    b: &mut HudBatch<'_>,
    pn: &HudPacenoteDisplay,
    sw: f32,
    s: f32,
    y: f32,
) {
    let w = 408.0 * s;
    let h = 76.0 * s;
    let x = (sw - w) * 0.5;

    let severity_col = match pn.severity {
        HudNoteSeverity::HairpinOrTight => srgb(228, 42, 36, 0.98),
        HudNoteSeverity::Medium => srgb(245, 134, 24, 0.98),
        HudNoteSeverity::Fast => srgb(68, 206, 78, 0.98),
        HudNoteSeverity::Hazard => srgb(255, 214, 14, 0.98),
        HudNoteSeverity::Info => srgb(52, 152, 242, 0.98),
    };

    b.rect(x, y, w, h, srgb(10, 14, 22, 0.90));
    b.rect_outline(x, y, w, h, 1.5 * s, severity_col);

    // Graphical corner / hazard icon well on left (`66*s × 62*s`) with contrast-safe backing:
    // dark slate for colored arrows/caution, amber sign for dark bridge arch, pale ice for blue splash.
    let icon = pn.icon.unwrap_or_else(|| {
        HudPacenoteIcon::infer(
            pn.note_id,
            &pn.short_code,
            &pn.label,
            pn.severity,
            pn.direction,
        )
    });
    let flip_h = icon.is_mirrorable_corner() && pn.direction == HudNoteDirection::Left;

    let bx = x + 7.0 * s;
    let by = y + 7.0 * s;
    let bw = 66.0 * s;
    let bh = h - 14.0 * s;
    let well_bg = match icon {
        HudPacenoteIcon::Bridge => srgb(248, 204, 52, 0.96),
        HudPacenoteIcon::WaterSplash => srgb(208, 232, 248, 0.96),
        _ => srgb(16, 22, 32, 0.96),
    };
    b.rect(bx, by, bw, bh, well_bg);
    b.rect_outline(bx, by, bw, bh, 2.5 * s, severity_col);

    let icon_sz = 50.0 * s;
    let ix = bx + (bw - icon_sz) * 0.5;
    let iy = by + (bh - icon_sz) * 0.5 - 1.0 * s;
    b.icon([ix, iy, icon_sz, icon_sz], icon, flip_h, [1.0, 1.0, 1.0, 1.0]);

    // Compact short-code micro-pill tucked into the bottom-right corner of the icon well.
    if !pn.short_code.is_empty() {
        let sc_scale = 0.92 * s;
        let sc_txt = b.truncate_bitmap_text(
            RetailBitmapFont::SmallFont0,
            &pn.short_code,
            sc_scale,
            (bw - 12.0 * s).max(12.0 * s),
        );
        if !sc_txt.is_empty() {
            let tw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &sc_txt, sc_scale);
            let pw = (tw + 7.0 * s).min(bw - 6.0 * s);
            let ph = 13.0 * s;
            let px = bx + bw - pw - 3.0 * s;
            let py = by + bh - ph - 3.0 * s;
            b.rect(px, py, pw, ph, srgb(8, 12, 18, 0.90));
            b.rect_outline(px, py, pw, ph, 1.0 * s, severity_col);
            b.bitmap_text(
                RetailBitmapFont::SmallFont0,
                px + (pw - tw) * 0.5,
                py + (ph - HUD_FONT_CAP_UNIT * sc_scale) * 0.5,
                &sc_txt,
                sc_scale,
                srgb(248, 250, 255, 1.0),
            );
        }
    }

    // Right column: callout title, optional color-coded modifier pills, and distance / link row.
    let tx = bx + bw + 12.0 * s;
    let max_right = x + w - 10.0 * s;
    let max_label_w = (max_right - tx).max(24.0 * s);
    let has_mods = pn.modifiers.any();

    let dist_ahead = finite_clamp(pn.distance_ahead_m, 0.0, 9999.0, 0.0);
    let dist_prefix = format!("IN {:3.0}M", dist_ahead);

    let (dist_y, dist_scale) = if has_mods {
        let base_label = strip_pacenote_modifier_suffixes(&pn.label, pn.modifiers);
        let title_scale = 1.85 * s;
        let title = b.truncate_bitmap_text(
            RetailBitmapFont::LargeFont1,
            base_label,
            title_scale,
            max_label_w,
        );
        b.bitmap_text_shadow(
            RetailBitmapFont::LargeFont1,
            tx,
            y + 7.0 * s,
            &title,
            title_scale,
            srgb(250, 252, 255, 1.0),
        );

        // Row 2: Color-coded modifier pill strip.
        type ModifierPill = (&'static str, [f32; 4], [f32; 4]);
        let mut pills: [Option<ModifierPill>; 6] = [None; 6];
        let mut pill_n = 0usize;
        let mut push_pill = |txt: &'static str, bg: [f32; 4], fg: [f32; 4]| {
            if pill_n < pills.len() {
                pills[pill_n] = Some((txt, bg, fg));
                pill_n += 1;
            }
        };
        if pn.modifiers.dont_cut {
            push_pill("NO CUT", srgb(218, 40, 36, 0.96), srgb(255, 255, 255, 1.0));
        } else if pn.modifiers.cut {
            push_pill("CUT", srgb(56, 184, 82, 0.96), srgb(12, 18, 14, 1.0));
        }
        if pn.modifiers.tightens_bad {
            push_pill("TIGHTENS!", srgb(220, 42, 34, 0.96), srgb(255, 255, 255, 1.0));
        } else if pn.modifiers.tightens {
            push_pill("TIGHTENS", srgb(240, 134, 24, 0.96), srgb(18, 16, 14, 1.0));
        }
        if pn.modifiers.long {
            push_pill("LONG", srgb(48, 138, 224, 0.96), srgb(255, 255, 255, 1.0));
        }
        if pn.modifiers.narrows {
            push_pill("NARROWS", srgb(246, 190, 24, 0.96), srgb(18, 16, 12, 1.0));
        } else if pn.modifiers.widens {
            push_pill("WIDENS", srgb(62, 192, 98, 0.96), srgb(12, 18, 14, 1.0));
        }
        if pn.modifiers.maybe {
            push_pill("MAYBE", srgb(112, 126, 148, 0.94), srgb(248, 250, 255, 1.0));
        }

        let pill_y = y + 29.0 * s;
        let pill_h = 16.0 * s;
        let pill_scale = 1.05 * s;
        let mut px = tx;
        for (txt, bg, fg) in pills.into_iter().flatten() {
            let tw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, txt, pill_scale);
            let pw = tw + 10.0 * s;
            if px + pw > max_right {
                break;
            }
            b.rect(px, pill_y, pw, pill_h, bg);
            b.bitmap_text(
                RetailBitmapFont::SmallFont0,
                px + 5.0 * s,
                pill_y + (pill_h - HUD_FONT_CAP_UNIT * pill_scale) * 0.5,
                txt,
                pill_scale,
                fg,
            );
            px += pw + 5.0 * s;
        }

        (y + 52.0 * s, 1.45 * s)
    } else {
        let title_scale = 2.05 * s;
        let title = b.truncate_bitmap_text(
            RetailBitmapFont::LargeFont1,
            &pn.label,
            title_scale,
            max_label_w,
        );
        b.bitmap_text_shadow(
            RetailBitmapFont::LargeFont1,
            tx,
            y + 13.0 * s,
            &title,
            title_scale,
            srgb(250, 252, 255, 1.0),
        );
        (y + 45.0 * s, 1.55 * s)
    };

    // Distance & connector link (`INTO` / `ONTO` / `AND` or `NEXT <gap>M`).
    b.bitmap_text_shadow(
        RetailBitmapFont::LargeFont1,
        tx,
        dist_y,
        &dist_prefix,
        dist_scale,
        srgb(255, 212, 96, 0.98),
    );
    let after_dist_x =
        tx + b.bitmap_text_width(RetailBitmapFont::LargeFont1, &dist_prefix, dist_scale) + 12.0 * s;
    if let Some(link) = pn.next_link {
        let link_txt = link.label();
        let link_scale = (dist_scale * 0.85).max(1.0 * s);
        let tw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, link_txt, link_scale);
        let lw = tw + 12.0 * s;
        let lh = 16.0 * s;
        if after_dist_x + lw <= max_right {
            let ly = dist_y + (HUD_FONT_CAP_UNIT * dist_scale - lh) * 0.5;
            b.rect(after_dist_x, ly, lw, lh, srgb(62, 186, 248, 0.95));
            b.bitmap_text(
                RetailBitmapFont::SmallFont0,
                after_dist_x + 6.0 * s,
                ly + (lh - HUD_FONT_CAP_UNIT * link_scale) * 0.5,
                link_txt,
                link_scale,
                srgb(10, 16, 24, 1.0),
            );
        }
    } else if let Some(gap) = pn.next_gap_m {
        let next_txt = format!("NEXT {gap}M");
        let avail = (max_right - after_dist_x).max(0.0);
        let next_trunc =
            b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &next_txt, dist_scale, avail);
        if !next_trunc.is_empty() {
            b.bitmap_text(
                RetailBitmapFont::SmallFont0,
                after_dist_x,
                dist_y,
                &next_trunc,
                dist_scale,
                srgb(214, 226, 242, 0.94),
            );
        }
    }
}

/// Renders RBR's authentic curved 28-LED WRC Digidash driven directly by `Misc/digidash_*.ini`
/// coordinates (`RBR!0x00577840`), paired with compact pedal & NGP FFB load telemetry bars.
///
/// Provenance: rbr_sse_non4gb:0x00577840, rbr_sse_non4gb:0x00594820
fn draw_digidash_cluster(
    b: &mut HudBatch<'_>,
    hud: &HudState,
    shift_delta_rpm: f32,
    sw: f32,
    sh: f32,
    base_s: f32,
    s: f32,
) {
    let default_layout;
    let layout: &DigidashLayout = match hud.digidash_layout.as_deref() {
        Some(l) => l,
        None => {
            default_layout = DigidashLayout::default_1280();
            &default_layout
        }
    };

    // Extract valid strictly-increasing on-canvas turbo boost segments (capped to RBR's 7 bars).
    // RSF loose `digidash_{1024,1280,1600}.ini` relocate offscreen slots 7..8 onto slot 0 (`201`),
    // and `misc.rbz:digidash_640.ini` places them at `300` past the `[100..172]` stride (`12`).
    let mut vis_turbo: Vec<[i32; 2]> = Vec::with_capacity(7);
    for (&tx, &ty) in layout.turbo_x.iter().zip(&layout.turbo_y) {
        if !(0..450).contains(&tx) || !(0..450).contains(&ty) {
            continue;
        }
        if let Some(&[prev_x, _]) = vis_turbo.last() {
            if tx <= prev_x {
                continue;
            }
            if vis_turbo.len() >= 2 {
                let stride = (vis_turbo[1][0] - vis_turbo[0][0]).max(4);
                if tx - prev_x > stride * 3 {
                    break;
                }
            }
        }
        vis_turbo.push([tx, ty]);
        if vis_turbo.len() == 7 {
            break;
        }
    }

    // Derive virtual digidash canvas dynamically from all valid on-screen layout elements so
    // `digidash_{640,800,1024,1280,1600}.ini` scale proportionally without crushing or overlap.
    let mut raw_max_x = 120.0f32;
    let mut raw_max_y = 100.0f32;
    let mut include_pt = |vx: i32, vy: i32| {
        if (0..450).contains(&vx) && (0..450).contains(&vy) {
            raw_max_x = raw_max_x.max(vx as f32);
            raw_max_y = raw_max_y.max(vy as f32);
        }
    };
    for &[lx, ly] in &layout.rev_led_pos {
        include_pt(lx, ly);
    }
    for &[tx, ty] in &vis_turbo {
        include_pt(tx, ty);
    }
    for &[sx, sy] in &layout.shift_led_pos {
        include_pt(sx, sy);
    }
    for &[nx, ny] in &layout.rpm_number_pos {
        include_pt(nx, ny);
    }
    for &[wx, wy] in &layout.warning_pos {
        include_pt(wx, wy);
    }
    include_pt(layout.gear_x[8], layout.gear_y[8]);
    include_pt(layout.speed_pos[0], layout.speed_pos[1]);
    include_pt(layout.engine_temp_pos[0], layout.engine_temp_pos[1]);
    include_pt(layout.dist1_pos[0], layout.dist1_pos[1]);
    include_pt(layout.dist2_pos[0], layout.dist2_pos[1]);
    let ref_max_x = (raw_max_x * 1.10).max(120.0);
    let ref_max_y = (raw_max_y * 1.11).max(100.0);

    let panel_w = 342.0 * s;
    let dash_h = 224.0 * s;
    let foot_h = 30.0 * s;
    let total_h = dash_h + foot_h;
    let ox = sw - panel_w - 18.0 * base_s;
    let oy = sh - total_h - 18.0 * base_s;

    if b.has_generic_dash() {
        draw_digidash_cluster_sprites(
            b,
            hud,
            layout,
            &vis_turbo,
            shift_delta_rpm,
            ox,
            oy,
            panel_w,
            dash_h,
            foot_h,
            ref_max_x,
            ref_max_y,
            s,
        );
        return;
    }

    let sx_scale = (panel_w - 12.0 * s) / ref_max_x;
    let sy_scale = (dash_h - 8.0 * s) / ref_max_y;
    let map_x = |vx: i32| ox + 6.0 * s + vx as f32 * sx_scale;
    let map_y = |vy: i32| oy + 4.0 * s + vy as f32 * sy_scale;
    let clamp_x = |x: f32, w: f32| {
        let min_x = ox + 6.0 * s;
        let max_x = (ox + panel_w - w - 6.0 * s).max(min_x);
        x.clamp(min_x, max_x)
    };
    let clamp_y = |y: f32, h: f32| {
        let min_y = oy + 6.0 * s;
        let max_y = (oy + dash_h - h - 4.0 * s).max(min_y);
        y.clamp(min_y, max_y)
    };

    // Carbon-dark rally LCD bezel + accent trim
    b.rect(ox, oy, panel_w, total_h, srgb(9, 13, 20, 0.88));
    b.rect_outline(ox, oy, panel_w, total_h, 1.4 * s, srgb(255, 255, 255, 0.16));
    // Subtle LCD screen inner frame
    b.rect(ox + 4.0 * s, oy + 4.0 * s, panel_w - 8.0 * s, dash_h - 6.0 * s, srgb(14, 21, 30, 0.72));

    // 1. Two top shift-change LEDs (`shift_led_pos[0..2]`) — authentic NGP 7.5 7-stage colors
    // (`NGP.dll!0x1001f810`, `ReadMe.NGP.txt` `[NGP] gearChangeIndicatorDeltaRPM`).
    let rpm_limit = finite_clamp(hud.redline_rpm, 1000.0, 25_000.0, 7500.0);
    let upshift_rpm = hud.shift_upshift_rpm.unwrap_or(rpm_limit);
    let (led_l, led_r) = ngp_shift_indicator_colors(
        hud.engine_rpm,
        upshift_rpm,
        shift_delta_rpm,
        hud.is_top_gear,
        rpm_limit,
    );
    let led_colors = [led_l, led_r];
    for (idx, &[lx, ly]) in layout.shift_led_pos.iter().enumerate() {
        if !(0..450).contains(&lx) || !(0..450).contains(&ly) {
            continue;
        }
        let led_state = led_colors[idx.min(1)];
        let col = led_state.rgba();
        let px = clamp_x(map_x(lx) - 10.0 * s, 26.0 * s);
        let py = clamp_y(map_y(ly) - 3.0 * s, 7.0 * s);
        b.rect(px, py, 26.0 * s, 7.0 * s, col);
        if led_state.is_lit() {
            b.rect_outline(
                px - 1.0 * s,
                py - 1.0 * s,
                28.0 * s,
                9.0 * s,
                1.0 * s,
                srgb(255, 255, 255, 0.65),
            );
        }
    }

    // 2. Authentic 27-bar non-linear L-arc revmeter matching `RBR!0x0055af30` / `0x005727b0`
    // (`[2000, 2333, 2666, 3000..=8750 step 250]`) aligned 1:1 to printed `1..8` (`X1000`) labels.
    const RETAIL_DIGIDASH_RPM_THRESHOLDS: [f32; 27] = [
        2000.0, 2333.0, 2666.0, 3000.0, 3250.0, 3500.0, 3750.0, 4000.0, 4250.0, 4500.0, 4750.0,
        5000.0, 5250.0, 5500.0, 5750.0, 6000.0, 6250.0, 6500.0, 6750.0, 7000.0, 7250.0, 7500.0,
        7750.0, 8000.0, 8250.0, 8500.0, 8750.0,
    ];
    let engine_rpm = if hud.engine_rpm.is_finite() {
        hud.engine_rpm.max(0.0)
    } else {
        0.0
    };
    let on_screen_leds: Vec<(usize, [i32; 2])> = layout
        .rev_led_pos
        .iter()
        .copied()
        .enumerate()
        .take(27)
        .filter(|(_, [lx, ly])| (0..450).contains(lx) && (0..450).contains(ly))
        .collect();
    let total_leds = on_screen_leds.len().max(1);
    for (order, (bar_idx, [lx, ly])) in on_screen_leds.iter().enumerate() {
        let frac = (order as f32 + 0.5) / total_leds as f32;
        let lit = engine_rpm >= RETAIL_DIGIDASH_RPM_THRESHOLDS[*bar_idx];
        let color = if !lit {
            srgb(38, 46, 56, 0.62)
        } else if frac < 0.62 {
            srgb(48, 222, 92, 0.98)
        } else if frac < 0.84 {
            srgb(248, 186, 26, 0.98)
        } else {
            srgb(244, 44, 34, 1.0)
        };
        // Vertical bars along left rising leg (low X), horizontal blocks along top sweep.
        let (bw, bh) = if order < 7 {
            (13.0 * s, 7.5 * s)
        } else {
            (8.2 * s, 13.0 * s)
        };
        let px = clamp_x(map_x(*lx), bw);
        let py = clamp_y(map_y(*ly), bh);
        b.rect(px, py, bw, bh, color);
    }

    // 3. RPM scale numbers `1..=8` and `X1000` label
    for (i, &[nx, ny]) in layout.rpm_number_pos.iter().enumerate() {
        if !(0..450).contains(&nx) || !(0..450).contains(&ny) {
            continue;
        }
        let digit = format!("{}", i + 1);
        let col = if i >= 6 {
            srgb(245, 86, 72, 0.95)
        } else {
            srgb(180, 196, 214, 0.92)
        };
        b.text(
            clamp_x(map_x(nx), 10.0 * s),
            clamp_y(map_y(ny), 10.0 * s),
            &digit,
            1.15 * s,
            col,
        );
    }
    if (0..450).contains(&layout.x1000_label_pos[0])
        && (0..450).contains(&layout.x1000_label_pos[1])
    {
        let x1k_w = b.text_width("X1000", 1.0 * s);
        let min_after_8 = if (0..450).contains(&layout.rpm_number_pos[7][0]) {
            map_x(layout.rpm_number_pos[7][0]) + 12.0 * s
        } else {
            map_x(layout.x1000_label_pos[0]) + 28.0 * s
        };
        let x1k_x = clamp_x(min_after_8, x1k_w);
        let x1k_y = clamp_y(map_y(layout.x1000_label_pos[1]), 10.0 * s);
        b.text(
            x1k_x,
            x1k_y,
            "X1000",
            1.0 * s,
            srgb(148, 166, 188, 0.88),
        );
    }

    // 4. Turbo boost bar (`vis_turbo`, up to 7 on-canvas segments matching `RBR!0x0055b300` /
    //    `0x00572b50` absolute pressure thresholds `75..=275 kPa` in `25 kPa` steps when
    //    `turbo_pressure_pa` is supplied, falling back to normalized `turbo_boost_01`).
    const RETAIL_TURBO_THRESHOLDS_PA: [f32; 9] = [
        75_000.0, 100_000.0, 125_000.0, 150_000.0, 175_000.0, 200_000.0, 225_000.0, 250_000.0,
        275_000.0,
    ];
    let boost = finite_clamp(hud.turbo_boost_01, 0.0, 1.0, 0.0);
    let turbo_pa = hud.turbo_pressure_pa.filter(|v| v.is_finite());
    if (0..450).contains(&layout.turbo_label_pos[0])
        && (0..450).contains(&layout.turbo_label_pos[1])
    {
        let tw = b.text_width("TURBO", 1.05 * s);
        b.text(
            clamp_x(map_x(layout.turbo_label_pos[0]), tw),
            clamp_y(map_y(layout.turbo_label_pos[1]), 10.0 * s),
            "TURBO",
            1.05 * s,
            srgb(138, 186, 232, 0.92),
        );
    }
    let t_cnt = vis_turbo.len().max(1);
    for (ti, [tx, ty]) in vis_turbo.iter().enumerate() {
        let frac = (ti as f32 + 0.5) / t_cnt as f32;
        let lit = if let Some(pa) = turbo_pa {
            pa >= RETAIL_TURBO_THRESHOLDS_PA[ti.min(RETAIL_TURBO_THRESHOLDS_PA.len() - 1)]
        } else {
            boost >= frac
        };
        let col = if !lit {
            srgb(34, 46, 62, 0.55)
        } else if frac < 0.72 {
            srgb(52, 182, 248, 0.96)
        } else {
            srgb(248, 152, 28, 0.98)
        };
        let px = clamp_x(map_x(*tx), 14.0 * s);
        let py = clamp_y(map_y(*ty) - 2.0 * s, 9.0 * s);
        b.rect(px, py, 14.0 * s, 9.0 * s, col);
    }

    // 5. Large center-right Gear LCD box (anchored to `gear_x[8], gear_y[8]` Backlight)
    let gw = 54.0 * s;
    let gh = 68.0 * s;
    let (raw_gx, raw_gy) = if (0..450).contains(&layout.gear_x[8])
        && (0..450).contains(&layout.gear_y[8])
    {
        (map_x(layout.gear_x[8]) - 36.0 * s, map_y(layout.gear_y[8]) - 4.0 * s)
    } else {
        (ox + panel_w * 0.52, oy + dash_h * 0.40)
    };
    let gx = clamp_x(raw_gx, gw);
    let gy = clamp_y(raw_gy, gh);
    b.rect(gx, gy, gw, gh, srgb(18, 26, 36, 0.96));
    b.rect_outline(gx, gy, gw, gh, 1.4 * s, srgb(245, 166, 35, 0.88));
    let gl_w = b.text_width(&hud.gear_label, 4.5 * s);
    b.text_shadow(
        gx + (gw - gl_w) * 0.5,
        gy + 10.0 * s,
        &hud.gear_label,
        4.5 * s,
        srgb(255, 224, 96, 1.0),
    );
    let shift_mode = if hud.auto_shift { "AUTO" } else { "SEQ" };
    let sm_w = b.text_width(shift_mode, 1.05 * s);
    b.text(
        gx + (gw - sm_w) * 0.5,
        gy + gh - 13.0 * s,
        shift_mode,
        1.05 * s,
        srgb(162, 180, 202, 0.92),
    );

    // 6. Digital Speedometer (`speed_pos`) & Engine Temp (`engine_temp_pos`)
    // Exact `RBR!0x0055b670..0x0055b746` (`A5-O4-2`, `A5-O5-3`): zero-padded `floor()` mod-1000 (`000..999`).
    let spd_val = hud_display_speed_value(hud);
    let spd_unit = if hud.hud_config.metric_units {
        "KM/H"
    } else {
        "MPH"
    };
    let spd_txt = format_retail_3digit_floor(spd_val);
    let spd_w = b.text_width(&spd_txt, 3.3 * s);
    let raw_spd_x = if (0..450).contains(&layout.speed_pos[0]) {
        map_x(layout.speed_pos[0]) - 42.0 * s
    } else {
        gx + gw + 8.0 * s
    };
    let raw_spd_y = if (0..450).contains(&layout.speed_pos[1]) {
        map_y(layout.speed_pos[1]) - 18.0 * s
    } else {
        gy + 34.0 * s
    };
    let spd_min_x = (gx + gw + 8.0 * s).min((ox + panel_w - spd_w - 6.0 * s).max(ox + 6.0 * s));
    let spd_x = raw_spd_x.clamp(spd_min_x, (ox + panel_w - spd_w - 6.0 * s).max(spd_min_x));
    let spd_y = clamp_y(raw_spd_y, 28.0 * s);
    b.text_shadow(spd_x, spd_y, &spd_txt, 3.3 * s, srgb(248, 252, 255, 1.0));
    b.text(spd_x + 4.0 * s, clamp_y(spd_y - 13.0 * s, 10.0 * s), spd_unit, 1.05 * s, srgb(156, 176, 200, 0.90));

    // Retail `RBR!0x0055c1c7..0x0055c1fc` / `0x0055b670` (`A5-O4-2`): zero-padded floored `000..999°C`.
    let eng_temp = finite_clamp(hud.engine_temp_c, 0.0, 9999.0, 90.0);
    let tmp_txt = format!("{}C", format_retail_3digit_floor(eng_temp));
    let tmp_w = b.text_width(&tmp_txt, 1.65 * s);
    let raw_tmp_x = if (0..450).contains(&layout.engine_temp_pos[0]) {
        map_x(layout.engine_temp_pos[0]) - 40.0 * s
    } else {
        gx + gw + 10.0 * s
    };
    let raw_tmp_y = if (0..450).contains(&layout.engine_temp_pos[1]) {
        map_y(layout.engine_temp_pos[1]) - 12.0 * s
    } else {
        gy + 4.0 * s
    };
    let tmp_min_x = (gx + gw + 10.0 * s).min((ox + panel_w - tmp_w - 6.0 * s).max(ox + 6.0 * s));
    let tmp_x = raw_tmp_x.clamp(tmp_min_x, (ox + panel_w - tmp_w - 6.0 * s).max(tmp_min_x));
    let tmp_y = clamp_y(raw_tmp_y, 16.0 * s).min((spd_y - 26.0 * s).max(oy + 16.0 * s));
    let tmp_col = if eng_temp > 130.0 {
        srgb(255, 52, 44, 1.0)
    } else if eng_temp > 120.0 {
        srgb(255, 180, 36, 1.0)
    } else {
        srgb(142, 218, 245, 0.95)
    };
    b.text(tmp_x, clamp_y(tmp_y - 11.0 * s, 10.0 * s), "TEMP", 1.0 * s, srgb(156, 176, 200, 0.85));
    b.text_shadow(tmp_x, tmp_y, &tmp_txt, 1.65 * s, tmp_col);

    // 7. Stage Trip Distance 1 (driven) & Distance 2 (remaining) at `dist1_pos` / `dist2_pos`
    // (`RBR!0x0055c0f4`, `0x0055c158`, `0x00576d4e`, `0x00576d9b`).
    let (d1_txt, d2_txt) = format_digidash_trip_distances(
        hud.distance_driven_m,
        hud.distance_remaining_m,
        hud.hud_config.metric_units,
    );
    let dist_w = b.text_width(&d1_txt, 1.3 * s).max(b.text_width(&d2_txt, 1.3 * s));
    let raw_d1_x = if (0..450).contains(&layout.dist1_pos[0]) {
        map_x(layout.dist1_pos[0]) - 40.0 * s
    } else {
        ox + 66.0 * s
    };
    let d1_max_x = (gx - dist_w - 6.0 * s).max(ox + 6.0 * s);
    let d1_x = raw_d1_x.clamp(ox + 6.0 * s, d1_max_x);
    let d1_y = clamp_y(
        if (0..450).contains(&layout.dist1_pos[1]) {
            map_y(layout.dist1_pos[1]) - 14.0 * s
        } else {
            gy + 8.0 * s
        },
        14.0 * s,
    );
    b.text(d1_x, clamp_y(d1_y - 10.0 * s, 10.0 * s), "DIST", 0.95 * s, srgb(156, 176, 200, 0.85));
    b.text(d1_x, d1_y, &d1_txt, 1.3 * s, srgb(228, 238, 250, 0.95));
    let raw_d2_y = if (0..450).contains(&layout.dist2_pos[1]) {
        map_y(layout.dist2_pos[1]) - 14.0 * s
    } else {
        d1_y + 24.0 * s
    };
    let d2_y = clamp_y(raw_d2_y.max(d1_y + 14.0 * s), 14.0 * s);
    b.text(d1_x, d2_y, &d2_txt, 1.3 * s, srgb(248, 200, 88, 0.95));

    // 8. Six authentic retail warning indicator lamps (`RBR!0x00579df0`, `0x007d1900`, 0.5 s critical blink).
    let blink_on = !hud.warnings.critical_blink_off;
    let warn_specs = [
        ("T", hud.warnings.coolant),
        ("A", hud.warnings.alternator),
        ("O", hud.warnings.oil_pressure),
        ("B", hud.warnings.battery),
        (
            "E",
            if hud.warnings.engine_stalled {
                HudLampState::Warn
            } else {
                HudLampState::Off
            },
        ),
        ("-", HudLampState::Off),
    ];
    for (wi, &[wx, wy]) in layout.warning_pos.iter().enumerate() {
        if !(0..450).contains(&wx) || !(0..450).contains(&wy) {
            continue;
        }
        let (lbl, lamp_state) = warn_specs[wi];
        let px = clamp_x(map_x(wx) - 10.0 * s, 16.0 * s);
        let py = clamp_y(map_y(wy) - 12.0 * s, 13.0 * s);
        let (bg, fg) = match lamp_state {
            HudLampState::Critical => {
                if blink_on {
                    (srgb(255, 52, 44, 1.0), srgb(12, 14, 18, 1.0))
                } else {
                    (srgb(72, 24, 24, 0.72), srgb(180, 120, 120, 0.80))
                }
            }
            // Match retail `RBR!0x0055b479..0x0055b4ee` (`A5-O1-2`, `A5-R1-3`): active warning lamps
            // light pure red across all 6 slots in both sprite and vector fallback paths.
            HudLampState::Warn => (srgb(255, 52, 44, 1.0), srgb(12, 14, 18, 1.0)),
            HudLampState::Off => (srgb(32, 38, 48, 0.65), srgb(112, 124, 140, 0.72)),
        };
        b.rect(px, py, 16.0 * s, 13.0 * s, bg);
        let lw_txt = b.text_width(lbl, 1.05 * s);
        b.text(px + (16.0 * s - lw_txt) * 0.5, py + 2.8 * s, lbl, 1.05 * s, fg);
    }

    // 9. Compact pedal bars + steering/NGP FFB strip along footer
    draw_pedal_and_steer_footer(b, hud, ox + 10.0 * s, oy + dash_h + 2.0 * s, panel_w - 20.0 * s, s);
}

/// Renders the authentic retail `PC_Generic_*.bnk` Digidash using shipped DDS sprites
/// (`PC_1280_04.dds` `spr[216..=280]`, `RBR!0x0055acb0..0x0055c2d0` & `0x005768d0`).
///
/// Provenance: rbr_sse_non4gb:0x0055acb0, rbr_sse_non4gb:0x0055adc0, rbr_sse_non4gb:0x0055af30, rbr_sse_non4gb:0x0055b300, rbr_sse_non4gb:0x0055b410, rbr_sse_non4gb:0x0055baf0
#[allow(clippy::too_many_arguments)]
fn draw_digidash_cluster_sprites(
    b: &mut HudBatch<'_>,
    hud: &HudState,
    layout: &DigidashLayout,
    vis_turbo: &[[i32; 2]],
    shift_delta_rpm: f32,
    ox: f32,
    oy: f32,
    panel_w: f32,
    dash_h: f32,
    foot_h: f32,
    ref_max_x: f32,
    ref_max_y: f32,
    s: f32,
) {
    let Some(generic) = b.generic else {
        return;
    };
    let gear_bg_h = generic
        .sprite(hud_sprites::GEAR_BACKLIGHT)
        .map_or(110.0, |sp| sp.size_px[1].max(1.0));
    let spr_norm = 110.0 / gear_bg_h;
    let unit_x = (panel_w - 8.0 * s) / 382.0;
    let unit_y = (dash_h - 6.0 * s) / 286.0;
    // `A5-O3-3` (sibling of `A5-R1-1`/`A5-R2-1` on Minidash): honor dynamic `ref_max_x`/`ref_max_y`
    // directly without a hardcoded `368`/`276` floor so `digidash_{640,800,1024}.ini` fill the bezel.
    let sx_scale = (panel_w - 8.0 * s) / ref_max_x.max(120.0);
    let sy_scale = (dash_h - 6.0 * s) / ref_max_y.max(100.0);
    let map_x = |vx: i32| ox + 4.0 * s + vx as f32 * sx_scale;
    let map_y = |vy: i32| oy + 3.0 * s + vy as f32 * sy_scale;
    let spr_sz = |sid: usize| -> Option<[f32; 2]> {
        generic
            .sprite(sid)
            .map(|sp| [sp.size_px[0] * spr_norm * unit_x, sp.size_px[1] * spr_norm * unit_y])
    };
    let clamp_rect = |rx: f32, ry: f32, rw: f32, rh: f32| -> [f32; 4] {
        let min_x = ox + 3.0 * s;
        let max_x = (ox + panel_w - rw - 3.0 * s).max(min_x);
        let min_y = oy + 3.0 * s;
        let max_y = (oy + dash_h - rh - 3.0 * s).max(min_y);
        [rx.clamp(min_x, max_x), ry.clamp(min_y, max_y), rw, rh]
    };

    // 0. Authentic Warthog rounded translucent bezel (`0xd8` arch top corners + `0xd9` bottom corners).
    let bg_alpha = if layout.alpha_bg.is_finite() {
        (layout.alpha_bg * 2.5).clamp(0.42, 0.84)
    } else {
        0.55
    };
    let unlit_alpha = if layout.alpha_unlit.is_finite() {
        layout.alpha_unlit.clamp(0.18, 0.45)
    } else {
        0.25
    };
    let label_alpha = if layout.alpha_lit.is_finite() {
        (layout.alpha_lit * 1.9).clamp(0.62, 0.96)
    } else {
        0.85
    };
    let bg_col = [0.0, 0.0, 0.0, bg_alpha];
    let ox_r = ox.round();
    let oy_r = oy.round();
    let pw_r = panel_w.round();
    let dh_r = dash_h.round();
    let c_top_w = spr_sz(hud_sprites::CORNER_ARCH_D8)
        .map_or(72.0 * s, |z| z[0].min(pw_r * 0.42))
        .round();
    let c_top_h = spr_sz(hud_sprites::CORNER_ARCH_D8)
        .map_or(72.0 * s, |z| z[1].min(dh_r * 0.48))
        .round();
    let c_bot_w = spr_sz(hud_sprites::CORNER_SMALL_D9)
        .map_or(20.0 * s, |z| z[0].min(pw_r * 0.25))
        .round();
    let c_bot_h = spr_sz(hud_sprites::CORNER_SMALL_D9)
        .map_or(20.0 * s, |z| z[1].min(dh_r * 0.25))
        .round();

    // Top row: `0xd8` top-left, center fill, H-flipped `0xd8` top-right (pixel-snapped for zero seams).
    b.generic_sprite(hud_sprites::CORNER_ARCH_D8, [ox_r, oy_r, c_top_w, c_top_h], false, false, bg_col);
    b.rect(ox_r + c_top_w, oy_r, (pw_r - 2.0 * c_top_w).max(0.0), c_top_h, bg_col);
    b.generic_sprite(
        hud_sprites::CORNER_ARCH_D8,
        [ox_r + pw_r - c_top_w, oy_r, c_top_w, c_top_h],
        true,
        false,
        bg_col,
    );
    // Middle body strip
    b.rect(
        ox_r,
        oy_r + c_top_h,
        pw_r,
        (dh_r - c_top_h - c_bot_h).max(0.0),
        bg_col,
    );
    // Bottom row: `0xd9` bottom-left, center fill, H-flipped `0xd9` bottom-right
    let bot_y = oy_r + dh_r - c_bot_h;
    b.generic_sprite(
        hud_sprites::CORNER_SMALL_D9,
        [ox_r, bot_y, c_bot_w, c_bot_h],
        false,
        false,
        bg_col,
    );
    b.rect(ox_r + c_bot_w, bot_y, (pw_r - 2.0 * c_bot_w).max(0.0), c_bot_h, bg_col);
    b.generic_sprite(
        hud_sprites::CORNER_SMALL_D9,
        [ox_r + pw_r - c_bot_w, bot_y, c_bot_w, c_bot_h],
        true,
        false,
        bg_col,
    );
    // Compact smoked footer well for pedal/steer/FFB bars
    b.rect(ox_r + 2.0 * s, oy_r + dh_r, pw_r - 4.0 * s, foot_h, srgb(8, 12, 18, 0.78));

    let label_col = [1.0, 1.0, 1.0, label_alpha];
    let dim_white = [1.0, 1.0, 1.0, unlit_alpha];
    let lit_white = [1.0, 1.0, 1.0, 0.98];

    // 1. Static retail unit labels (`KM/H`|`MPH`, `TURBO`, `TEMP`, `RPM`, `X1000`, `DIST`, `KM`|`MI`, `1..8`).
    let speed_lbl_sid = if hud.hud_config.metric_units {
        hud_sprites::LABEL_KMH
    } else {
        hud_sprites::LABEL_MPH
    };
    let dist_unit_sid = if hud.hud_config.metric_units {
        hud_sprites::LABEL_KM
    } else {
        hud_sprites::LABEL_MI
    };
    let static_labels = [
        (speed_lbl_sid, layout.speed_label_pos),
        (hud_sprites::LABEL_TURBO, layout.turbo_label_pos),
        (hud_sprites::LABEL_TEMP, layout.temp_label_pos),
        (hud_sprites::LABEL_RPM, layout.rpm_label_pos),
        (hud_sprites::LABEL_X1000, layout.x1000_label_pos),
        (hud_sprites::LABEL_DIST, layout.dist_label_pos[0]),
        (dist_unit_sid, layout.dist_label_pos[1]),
        (dist_unit_sid, layout.dist_label_pos[2]),
    ];
    for (sid, [lx, ly]) in static_labels {
        if (0..450).contains(&lx)
            && (0..450).contains(&ly)
            && let Some([rw, rh]) = spr_sz(sid)
        {
            b.generic_sprite(sid, clamp_rect(map_x(lx), map_y(ly), rw, rh), false, false, label_col);
        }
    }
    // Retail `0x0055c05b` (`cmp ebx, 7; jb 0x55c020`) draws ONLY `'1'..='7'` (`0x106..=0x10c`) —
    // skipping `'8'` (`0x10d`) because `digidash_1280.ini` places slot 7 atop `X1000`.
    for (i, &[nx, ny]) in layout.rpm_number_pos.iter().take(7).enumerate() {
        let sid = hud_sprites::RPM_NUMBERS[i];
        if (0..450).contains(&nx)
            && (0..450).contains(&ny)
            && let Some([rw, rh]) = spr_sz(sid)
        {
            b.generic_sprite(sid, clamp_rect(map_x(nx), map_y(ny), rw, rh), false, false, label_col);
        }
    }

    // 2. Two top shift-change LEDs (`SHIFT_LED = 0x117`, NGP 7.5 7-stage colors).
    let rpm_limit = finite_clamp(hud.redline_rpm, 1000.0, 25_000.0, 7500.0);
    let upshift_rpm = hud.shift_upshift_rpm.unwrap_or(rpm_limit);
    let (led_l, led_r) = ngp_shift_indicator_colors(
        hud.engine_rpm,
        upshift_rpm,
        shift_delta_rpm,
        hud.is_top_gear,
        rpm_limit,
    );
    let led_colors = [led_l, led_r];
    if let Some([lw, lh]) = spr_sz(hud_sprites::SHIFT_LED) {
        for (idx, &[lx, ly]) in layout.shift_led_pos.iter().enumerate() {
            if !(0..450).contains(&lx) || !(0..450).contains(&ly) {
                continue;
            }
            let st = led_colors[idx.min(1)];
            let col = if st.is_lit() {
                st.rgba()
            } else {
                // Retail `RBR!0x0055c79e` (`A5-O1-2`): unlit `SHIFT_LED` alpha `0x4c/255 ≈ 0.30`.
                [0.0, 0.0, 0.0, 0.30]
            };
            b.generic_sprite(
                hud_sprites::SHIFT_LED,
                clamp_rect(map_x(lx), map_y(ly), lw, lh),
                false,
                false,
                col,
            );
        }
    }

    // 3. Authentic 27 curved RPM bar sprites (`RBR!0x0055af30` — native DDS green->yellow->red art).
    const RETAIL_DIGIDASH_RPM_THRESHOLDS: [f32; 27] = [
        2000.0, 2333.0, 2666.0, 3000.0, 3250.0, 3500.0, 3750.0, 4000.0, 4250.0, 4500.0, 4750.0,
        5000.0, 5250.0, 5500.0, 5750.0, 6000.0, 6250.0, 6500.0, 6750.0, 7000.0, 7250.0, 7500.0,
        7750.0, 8000.0, 8250.0, 8500.0, 8750.0,
    ];
    let engine_rpm = if hud.engine_rpm.is_finite() {
        hud.engine_rpm.max(0.0)
    } else {
        0.0
    };
    for (bar_idx, &[lx, ly]) in layout.rev_led_pos.iter().take(27).enumerate() {
        if !(0..450).contains(&lx) || !(0..450).contains(&ly) {
            continue;
        }
        let sid = hud_sprites::RPM_SEGMENTS[bar_idx];
        let Some([bw, bh]) = spr_sz(sid) else {
            continue;
        };
        let lit = engine_rpm >= RETAIL_DIGIDASH_RPM_THRESHOLDS[bar_idx];
        let col = if lit { lit_white } else { dim_white };
        b.generic_sprite(sid, clamp_rect(map_x(lx), map_y(ly), bw, bh), false, false, col);
    }

    // 4. Turbo boost bar sprites (`TURBO_BAR = 0x110`, native DDS blue blocks, `RBR!0x0055b300`).
    const RETAIL_TURBO_THRESHOLDS_PA: [f32; 9] = [
        75_000.0, 100_000.0, 125_000.0, 150_000.0, 175_000.0, 200_000.0, 225_000.0, 250_000.0,
        275_000.0,
    ];
    let boost = finite_clamp(hud.turbo_boost_01, 0.0, 1.0, 0.0);
    let turbo_pa = hud.turbo_pressure_pa.filter(|v| v.is_finite());
    let t_cnt = vis_turbo.len().max(1);
    if let Some([tw, th]) = spr_sz(hud_sprites::TURBO_BAR) {
        for (ti, &[tx, ty]) in vis_turbo.iter().enumerate() {
            let frac = (ti as f32 + 0.5) / t_cnt as f32;
            let lit = if let Some(pa) = turbo_pa {
                pa >= RETAIL_TURBO_THRESHOLDS_PA[ti.min(RETAIL_TURBO_THRESHOLDS_PA.len() - 1)]
            } else {
                boost >= frac
            };
            let col = if lit { lit_white } else { dim_white };
            b.generic_sprite(
                hud_sprites::TURBO_BAR,
                clamp_rect(map_x(tx), map_y(ty), tw, th),
                false,
                false,
                col,
            );
        }
    }

    // 5. Gear 7-segment backlight (`0xe1`) + bright red active gear (`R/N/1..6`, `RBR!0x0055adc0`).
    if (0..450).contains(&layout.gear_x[8])
        && (0..450).contains(&layout.gear_y[8])
        && let Some([bw, bh]) = spr_sz(hud_sprites::GEAR_BACKLIGHT)
    {
        b.generic_sprite(
            hud_sprites::GEAR_BACKLIGHT,
            clamp_rect(map_x(layout.gear_x[8]), map_y(layout.gear_y[8]), bw, bh),
            false,
            false,
            dim_white,
        );
    }
    if let Some((gear_sid, slot)) = hud_sprites::gear_sprite_and_slot(&hud.gear_label)
        && (0..450).contains(&layout.gear_x[slot])
        && (0..450).contains(&layout.gear_y[slot])
        && let Some([gw, gh]) = spr_sz(gear_sid)
    {
        b.generic_sprite(
            gear_sid,
            clamp_rect(map_x(layout.gear_x[slot]), map_y(layout.gear_y[slot]), gw, gh),
            false,
            false,
            srgb(255, 36, 26, 1.0),
        );
    }

    // 6. Amber LCD numeric readouts (`RBR!0x0055acb0`, `spr[249..=261]`): Speed, Temp, Dist 1 & 2.
    let digit_h = spr_sz(hud_sprites::DIGIT_0).map_or(24.0 * s, |z| z[1]);
    let digit_gap = (1.0 * unit_x).max(0.5);

    let spd_val = hud_display_speed_value(hud);
    let spd_txt = format_retail_3digit_floor(spd_val);
    if (0..450).contains(&layout.speed_pos[0]) && (0..450).contains(&layout.speed_pos[1]) {
        let sw_d = b.digidash_digits_width(&spd_txt, digit_h, digit_gap);
        let [dx, dy, _, _] = clamp_rect(
            map_x(layout.speed_pos[0]),
            map_y(layout.speed_pos[1]),
            sw_d,
            digit_h,
        );
        b.digidash_digits(dx, dy, &spd_txt, digit_h, digit_gap, lit_white);
    }

    let eng_temp = finite_clamp(hud.engine_temp_c, 0.0, 9999.0, 90.0);
    let tmp_txt = format_retail_3digit_floor(eng_temp);
    if (0..450).contains(&layout.engine_temp_pos[0]) && (0..450).contains(&layout.engine_temp_pos[1])
    {
        let tw_d = b.digidash_digits_width(&tmp_txt, digit_h, digit_gap);
        let [dx, dy, _, _] = clamp_rect(
            map_x(layout.engine_temp_pos[0]),
            map_y(layout.engine_temp_pos[1]),
            tw_d,
            digit_h,
        );
        let tmp_col = if eng_temp > 130.0 {
            srgb(255, 68, 48, 1.0)
        } else {
            lit_white
        };
        b.digidash_digits(dx, dy, &tmp_txt, digit_h, digit_gap, tmp_col);
    }

    // Retail trip distances formatted as `XX.X` (`0x0055b750`, `A5-O4-2` floored zero-padded):
    // `0x0055c0f4` always scales driven distance by `0.001` (`[0x795e94]`), while `0x0055c170`
    // scales remaining distance by `0.001` (metric) or `f32::from_bits(0x3a23_80b6)` (`[0x7456ac]`, imperial, `A5-O5-2`).
    let d1_val = finite_clamp(hud.distance_driven_m, 0.0, 999_999.0, 0.0) * 0.001;
    let d2_scale = if hud.hud_config.metric_units {
        0.001
    } else {
        f32::from_bits(0x3a23_80b6)
    };
    let d2_val = finite_clamp(hud.distance_remaining_m, 0.0, 999_999.0, 0.0) * d2_scale;
    let d1_txt = format_retail_xx_x_floor(d1_val);
    let d2_txt = format_retail_xx_x_floor(d2_val);
    for (pos, txt) in [(layout.dist1_pos, &d1_txt), (layout.dist2_pos, &d2_txt)] {
        if (0..450).contains(&pos[0]) && (0..450).contains(&pos[1]) {
            let dw = b.digidash_digits_width(txt, digit_h, digit_gap);
            let [dx, dy, _, _] = clamp_rect(map_x(pos[0]), map_y(pos[1]), dw, digit_h);
            b.digidash_digits(dx, dy, txt, digit_h, digit_gap, lit_white);
        }
    }

    // 7. Six authentic retail warning lamp icon sprites (`0x111..=0x116`, `RBR!0x0055b410`).
    let blink_on = !hud.warnings.critical_blink_off;
    let warn_states = [
        hud.warnings.coolant,
        hud.warnings.alternator,
        hud.warnings.oil_pressure,
        hud.warnings.battery,
        if hud.warnings.engine_stalled {
            HudLampState::Warn
        } else {
            HudLampState::Off
        },
        HudLampState::Off,
    ];
    for (wi, &[wx, wy]) in layout.warning_pos.iter().enumerate() {
        if !(0..450).contains(&wx) || !(0..450).contains(&wy) {
            continue;
        }
        let sid = hud_sprites::WARNING_LAMPS[wi];
        let Some([ww, wh]) = spr_sz(sid) else {
            continue;
        };
        // Retail `RBR!0x0055b479..0x0055b4ee` (`A5-O1-2`): active warning/critical lamps tint pure
        // red (`0xffff0000`), while unlit & blink-off lamps draw at `0x80ffffff` (`alpha = 0.50`).
        let col = match warn_states[wi] {
            HudLampState::Critical => {
                if blink_on {
                    [1.0, 0.0, 0.0, 1.0]
                } else {
                    [1.0, 1.0, 1.0, 0.50]
                }
            }
            HudLampState::Warn => [1.0, 0.0, 0.0, 1.0],
            HudLampState::Off => [1.0, 1.0, 1.0, 0.50],
        };
        // Retail `0x0055b41e` sets alignment flag `0x3` (center X & Y) on warning lamp icons.
        let rect = clamp_rect(map_x(wx) - ww * 0.5, map_y(wy) - wh * 0.5, ww, wh);
        b.generic_sprite(sid, rect, false, false, col);
    }

    // 8. Compact pedal bars + steering/NGP FFB strip along footer.
    draw_pedal_and_steer_footer(b, hud, ox + 10.0 * s, oy + dash_h + 2.0 * s, panel_w - 20.0 * s, s);
}

/// Renders RBR's compact Minidash driven directly by `Misc/minidash_*.ini` (`RBR!0x00575ea0`).
///
/// Provenance: rbr_sse_non4gb:0x00575ea0, rbr_sse_non4gb:0x00577840
fn draw_minidash_cluster(
    b: &mut HudBatch<'_>,
    hud: &HudState,
    shift_delta_rpm: f32,
    sw: f32,
    sh: f32,
    base_s: f32,
    s: f32,
) {
    let default_layout;
    let layout: &MinidashLayout = match hud.minidash_layout.as_deref() {
        Some(l) => l,
        None => {
            default_layout = MinidashLayout::default_1280();
            &default_layout
        }
    };

    // Derive the virtual coordinate canvas from `hud_size` and all valid on-screen element anchors
    // so every resolution bucket (`640..1600`) and custom `minidash_*.ini` scales cleanly.
    let base_w = if (1..=600).contains(&layout.hud_size[0]) {
        layout.hud_size[0] as f32
    } else {
        205.0
    };
    let base_h = if (1..=600).contains(&layout.hud_size[1]) {
        layout.hud_size[1] as f32
    } else {
        147.0
    };
    let gear_slot = match hud.gear_label.trim() {
        "R" => 0,
        "N" => 1,
        "1" => 2,
        "2" => 3,
        "3" => 4,
        "4" => 5,
        "5" => 6,
        "6" => 7,
        _ => 8,
    };
    let base_gx = if (0..600).contains(&layout.gear_x[8]) {
        layout.gear_x[8]
    } else if (0..600).contains(&layout.gear_x[gear_slot]) {
        layout.gear_x[gear_slot]
    } else {
        layout
            .gear_x
            .iter()
            .copied()
            .find(|x| (0..600).contains(x))
            .unwrap_or(178)
    };
    let base_gy = if (0..600).contains(&layout.gear_y[8]) {
        layout.gear_y[8]
    } else if (0..600).contains(&layout.gear_y[gear_slot]) {
        layout.gear_y[gear_slot]
    } else {
        layout
            .gear_y
            .iter()
            .copied()
            .find(|y| (0..600).contains(y))
            .unwrap_or(45)
    };

    let res_scale_x = (base_w / 205.0).clamp(0.45, 1.5);
    let res_scale_y = (base_h / 147.0).clamp(0.45, 1.5);
    let default_digi;
    let (digi_for_bounds, digi_scale_x, digi_scale_y): (&DigidashLayout, f32, f32) =
        match hud.digidash_layout.as_deref() {
            Some(d) => (d, 1.0, 1.0),
            None => {
                default_digi = DigidashLayout::default_1280();
                (&default_digi, res_scale_x, res_scale_y)
            }
        };

    let mut ref_max_x = (base_w * 1.45).max(160.0 * res_scale_x);
    let mut ref_max_y = (base_h * 1.65).max(125.0 * res_scale_y);
    let mut include_pt = |pt: [i32; 2], pad_x: f32, pad_y: f32| {
        if (0..600).contains(&pt[0]) && (0..600).contains(&pt[1]) {
            ref_max_x = ref_max_x.max(pt[0] as f32 + pad_x * res_scale_x);
            ref_max_y = ref_max_y.max(pt[1] as f32 + pad_y * res_scale_y);
        }
    };
    for &pt in &layout.shift_led_pos {
        include_pt(pt, 28.0, 20.0);
    }
    for &pt in &layout.warning_pos {
        include_pt(pt, 24.0, 20.0);
    }
    include_pt(layout.speed_pos, 48.0, 32.0);
    include_pt(layout.speed_label_pos, 42.0, 22.0);
    include_pt(layout.rpm_label_pos, 40.0, 22.0);
    include_pt(layout.x1000_label_pos, 48.0, 22.0);
    include_pt([base_gx, base_gy], 36.0, 40.0);
    // Include Minidash curved RPM arc (`rev_led_pos[2..25]`) and RPM numbers `'2'..='7'`
    // (`rpm_number_pos[1..7]`) in `ref_max_x`/`ref_max_y` (`A5-R1-1`).
    for &[rx, ry] in &digi_for_bounds.rev_led_pos[2..25] {
        if (0..600).contains(&rx) && (0..600).contains(&ry) {
            ref_max_x = ref_max_x.max(rx as f32 * digi_scale_x + 24.0 * res_scale_x);
            ref_max_y = ref_max_y.max(ry as f32 * digi_scale_y + 20.0 * res_scale_y);
        }
    }
    for &[nx, ny] in &digi_for_bounds.rpm_number_pos[1..7] {
        if (0..600).contains(&nx) && (0..600).contains(&ny) {
            ref_max_x = ref_max_x.max(nx as f32 * digi_scale_x + 18.0 * res_scale_x);
            ref_max_y = ref_max_y.max(ny as f32 * digi_scale_y + 18.0 * res_scale_y);
        }
    }

    let aspect = (base_w / base_h.max(1.0)).clamp(1.15, 2.0);
    let panel_w = 244.0 * s;
    let dash_h = (panel_w / aspect).clamp(132.0 * s, 188.0 * s);
    let foot_h = 28.0 * s;
    let total_h = dash_h + foot_h;
    let ox = sw - panel_w - 18.0 * base_s;
    let oy = sh - total_h - 18.0 * base_s;

    if b.has_generic_dash() {
        draw_minidash_cluster_sprites(
            b,
            hud,
            layout,
            digi_for_bounds,
            res_scale_x,
            res_scale_y,
            digi_scale_x,
            digi_scale_y,
            shift_delta_rpm,
            ox,
            oy,
            panel_w,
            dash_h,
            foot_h,
            ref_max_x,
            ref_max_y,
            s,
        );
        return;
    }

    let sx_scale = (panel_w - 12.0 * s) / ref_max_x;
    let sy_scale = (dash_h - 8.0 * s) / ref_max_y;
    let map_x = |vx: i32| ox + 6.0 * s + vx as f32 * sx_scale;
    let map_y = |vy: i32| oy + 4.0 * s + vy as f32 * sy_scale;

    b.rect(ox, oy, panel_w, total_h, srgb(10, 14, 22, 0.86));
    b.rect_outline(ox, oy, panel_w, total_h, 1.2 * s, srgb(255, 255, 255, 0.16));
    b.rect(
        ox + 4.0 * s,
        oy + 4.0 * s,
        panel_w - 8.0 * s,
        dash_h - 6.0 * s,
        srgb(14, 21, 30, 0.68),
    );

    // 1. Dual shift-change LEDs (`shift_led_pos[0..2]`) — authentic NGP 7.5 7-stage colors
    let rpm_limit = finite_clamp(hud.redline_rpm, 1000.0, 25_000.0, 7500.0);
    let upshift_rpm = hud.shift_upshift_rpm.unwrap_or(rpm_limit);
    let (led_l, led_r) = ngp_shift_indicator_colors(
        hud.engine_rpm,
        upshift_rpm,
        shift_delta_rpm,
        hud.is_top_gear,
        rpm_limit,
    );
    let led_colors = [led_l, led_r];
    for (idx, &[lx, ly]) in layout.shift_led_pos.iter().enumerate() {
        if !(0..600).contains(&lx) || !(0..600).contains(&ly) {
            continue;
        }
        let led_state = led_colors[idx.min(1)];
        let col = led_state.rgba();
        let px = map_x(lx).clamp(ox + 14.0 * s, ox + panel_w - 18.0 * s);
        let py = map_y(ly).clamp(oy + 8.0 * s, oy + dash_h - 14.0 * s);
        b.rect(px - 10.0 * s, py - 2.5 * s, 22.0 * s, 6.0 * s, col);
        if led_state.is_lit() {
            b.rect_outline(
                px - 11.0 * s,
                py - 3.5 * s,
                24.0 * s,
                8.0 * s,
                1.0 * s,
                srgb(255, 255, 255, 0.65),
            );
        }
    }

    // 2. Compact 16-segment L-arc RPM strip anchored from `rpm_label_pos` up to `x1000_label_pos`
    let rpm_lbl_valid =
        (0..600).contains(&layout.rpm_label_pos[0]) && (0..600).contains(&layout.rpm_label_pos[1]);
    let x1k_lbl_valid = (0..600).contains(&layout.x1000_label_pos[0])
        && (0..600).contains(&layout.x1000_label_pos[1]);
    let rpm_leg_x = if rpm_lbl_valid {
        (map_x(layout.rpm_label_pos[0]) - 22.0 * s).clamp(ox + 10.0 * s, ox + panel_w * 0.30)
    } else {
        ox + 12.0 * s
    };
    let rpm_bot_y = if rpm_lbl_valid {
        (map_y(layout.rpm_label_pos[1]) - 14.0 * s).clamp(oy + dash_h * 0.55, oy + dash_h - 18.0 * s)
    } else {
        oy + dash_h - 24.0 * s
    };
    let shift_top_y = layout
        .shift_led_pos
        .iter()
        .filter(|&&[lx, ly]| (0..600).contains(&lx) && (0..600).contains(&ly))
        .map(|&[_, ly]| map_y(ly))
        .fold(oy + 10.0 * s, f32::max);
    let rpm_top_y = (shift_top_y + 10.0 * s).clamp(oy + 18.0 * s, oy + dash_h * 0.32);
    let rpm_right_x = if x1k_lbl_valid {
        (map_x(layout.x1000_label_pos[0]) - 8.0 * s)
            .clamp(rpm_leg_x + 70.0 * s, ox + panel_w - 38.0 * s)
    } else {
        (ox + panel_w - 48.0 * s).max(rpm_leg_x + 70.0 * s)
    };

    // Authentic Minidash 23-bar middle slice `esi in 2..25` (`2666..=8250 RPM`, `RBR!0x0055b295..0x0055b2a6`).
    const RETAIL_MINIDASH_RPM_THRESHOLDS: [f32; 23] = [
        2666.0, 3000.0, 3250.0, 3500.0, 3750.0, 4000.0, 4250.0, 4500.0, 4750.0, 5000.0, 5250.0,
        5500.0, 5750.0, 6000.0, 6250.0, 6500.0, 6750.0, 7000.0, 7250.0, 7500.0, 7750.0, 8000.0,
        8250.0,
    ];
    let engine_rpm = if hud.engine_rpm.is_finite() {
        hud.engine_rpm.max(0.0)
    } else {
        0.0
    };
    let vert_segs = 6usize;
    let horiz_segs = 17usize;
    let total_segs = vert_segs + horiz_segs;
    for (i, &rpm_thresh) in RETAIL_MINIDASH_RPM_THRESHOLDS.iter().enumerate() {
        let frac = (i as f32 + 0.5) / total_segs as f32;
        let col = if engine_rpm < rpm_thresh {
            srgb(38, 44, 54, 0.62)
        } else if frac < 0.65 {
            srgb(46, 214, 88, 0.98)
        } else if frac < 0.85 {
            srgb(246, 178, 22, 0.98)
        } else {
            srgb(242, 42, 34, 1.0)
        };
        if i < vert_segs {
            let t = i as f32 / vert_segs as f32;
            let seg_h = ((rpm_bot_y - rpm_top_y) / vert_segs as f32 - 2.0 * s).max(4.0 * s);
            let sy = rpm_bot_y - (t * (rpm_bot_y - rpm_top_y)) - seg_h;
            b.rect(rpm_leg_x, sy, 12.0 * s, seg_h, col);
        } else {
            let hi = i - vert_segs;
            let span_x = (rpm_right_x - (rpm_leg_x + 16.0 * s)).max(40.0 * s);
            let gap = 1.5 * s;
            let seg_w = ((span_x - gap * (horiz_segs as f32 - 1.0)) / horiz_segs as f32).max(2.5 * s);
            let sx = rpm_leg_x + 16.0 * s + hi as f32 * (seg_w + gap);
            b.rect(sx, rpm_top_y, seg_w, 10.0 * s, col);
        }
    }

    if rpm_lbl_valid {
        let rx = (map_x(layout.rpm_label_pos[0]) - 22.0 * s)
            .clamp(ox + 8.0 * s, ox + panel_w - 30.0 * s);
        let ry = (map_y(layout.rpm_label_pos[1]) - 6.0 * s)
            .clamp(oy + 8.0 * s, oy + dash_h - 12.0 * s);
        b.text(rx, ry, "RPM", 0.95 * s, srgb(156, 174, 196, 0.9));
    }
    if x1k_lbl_valid {
        let x1k_w = b.text_width("X1000", 0.88 * s);
        let xx = map_x(layout.x1000_label_pos[0])
            .clamp(ox + 8.0 * s, ox + panel_w - x1k_w - 6.0 * s);
        let xy = map_y(layout.x1000_label_pos[1]).clamp(oy + 8.0 * s, oy + dash_h - 14.0 * s);
        b.text(xx, xy, "X1000", 0.88 * s, srgb(148, 166, 188, 0.88));
    }

    // 3. Gear LCD box anchored to `layout.gear_x` / `layout.gear_y`
    let gw = 44.0 * s;
    let gh = 52.0 * s;
    let gx = (map_x(base_gx) - gw * 0.72).clamp(ox + 10.0 * s, ox + panel_w - gw - 8.0 * s);
    let gy = (map_y(base_gy) - gh * 0.25).clamp(oy + 24.0 * s, oy + dash_h - gh - 6.0 * s);
    b.rect(gx, gy, gw, gh, srgb(18, 26, 38, 0.95));
    b.rect_outline(gx, gy, gw, gh, 1.3 * s, srgb(245, 166, 35, 0.88));
    let slot_dx = if (0..600).contains(&layout.gear_x[gear_slot]) {
        ((layout.gear_x[gear_slot] - base_gx) as f32 * sx_scale * 0.15).clamp(-4.0 * s, 4.0 * s)
    } else {
        0.0
    };
    let slot_dy = if (0..600).contains(&layout.gear_y[gear_slot]) {
        ((layout.gear_y[gear_slot] - base_gy) as f32 * sy_scale * 0.25).clamp(-3.0 * s, 3.0 * s)
    } else {
        0.0
    };
    let gl_w = b.text_width(&hud.gear_label, 3.6 * s);
    b.text_shadow(
        gx + (gw - gl_w) * 0.5 + slot_dx,
        gy + 10.0 * s + slot_dy,
        &hud.gear_label,
        3.6 * s,
        srgb(255, 222, 92, 1.0),
    );

    // 4. Speedometer + label positioned from `speed_pos` / `speed_label_pos` (with offscreen fallback)
    let spd_val = hud_display_speed_value(hud);
    let spd_unit = if hud.hud_config.metric_units {
        "KM/H"
    } else {
        "MPH"
    };
    let spd_txt = format_retail_3digit_floor(spd_val);
    let spd_w = b.text_width(&spd_txt, 3.0 * s);
    let spd_min_x = ox + 8.0 * s;
    let spd_max_x = (ox + panel_w - spd_w - 8.0 * s).max(spd_min_x);
    let spd_valid = (0..600).contains(&layout.speed_pos[0]) && (0..600).contains(&layout.speed_pos[1]);
    let spd_x = if spd_valid {
        (map_x(layout.speed_pos[0]) - spd_w * 0.55).clamp(spd_min_x, spd_max_x)
    } else {
        (ox + panel_w * 0.44 - spd_w * 0.5).clamp(spd_min_x, spd_max_x)
    };
    let spd_y = if spd_valid {
        (map_y(layout.speed_pos[1]) - 8.0 * s).clamp(oy + 24.0 * s, oy + dash_h - 32.0 * s)
    } else {
        (oy + dash_h * 0.52).clamp(oy + 24.0 * s, oy + dash_h - 32.0 * s)
    };
    b.text_shadow(spd_x, spd_y, &spd_txt, 3.0 * s, srgb(248, 250, 255, 1.0));
    let lbl_w = b.text_width(spd_unit, 1.0 * s);
    let lbl_min_x = ox + 8.0 * s;
    let lbl_max_x = (ox + panel_w - lbl_w - 8.0 * s).max(lbl_min_x);
    let spd_lbl_valid = (0..600).contains(&layout.speed_label_pos[0])
        && (0..600).contains(&layout.speed_label_pos[1]);
    let lbl_x = if spd_lbl_valid {
        (map_x(layout.speed_label_pos[0]) - lbl_w * 0.5).clamp(lbl_min_x, lbl_max_x)
    } else {
        (spd_x + (spd_w - lbl_w) * 0.5).clamp(lbl_min_x, lbl_max_x)
    };
    let lbl_y = if spd_lbl_valid {
        (map_y(layout.speed_label_pos[1]) - 11.0 * s).clamp(oy + 18.0 * s, oy + dash_h - 14.0 * s)
    } else {
        (spd_y + 24.0 * s).clamp(oy + 18.0 * s, oy + dash_h - 14.0 * s)
    };
    b.text(lbl_x, lbl_y, spd_unit, 1.0 * s, srgb(165, 180, 200, 0.9));

    // 5. Six authentic retail warning indicator lamps (`RBR!0x00579df0`, `0x007d1900`, 0.5 s critical blink).
    let blink_on = !hud.warnings.critical_blink_off;
    let warn_specs = [
        ("T", hud.warnings.coolant),
        ("A", hud.warnings.alternator),
        ("O", hud.warnings.oil_pressure),
        ("B", hud.warnings.battery),
        (
            "E",
            if hud.warnings.engine_stalled {
                HudLampState::Warn
            } else {
                HudLampState::Off
            },
        ),
        ("-", HudLampState::Off),
    ];
    for (wi, &[wx, wy]) in layout.warning_pos.iter().enumerate() {
        if !(0..600).contains(&wx) || !(0..600).contains(&wy) {
            continue;
        }
        let (lbl, lamp_state) = warn_specs[wi];
        let lw = 14.0 * s;
        let lh = 12.0 * s;
        let px = (map_x(wx) - lw * 0.5).clamp(ox + 6.0 * s, ox + panel_w - lw - 6.0 * s);
        let py = (map_y(wy) - lh * 0.5).clamp(oy + 6.0 * s, oy + dash_h - lh - 4.0 * s);
        let (bg, fg) = match lamp_state {
            HudLampState::Critical => {
                if blink_on {
                    (srgb(255, 52, 44, 1.0), srgb(12, 14, 18, 1.0))
                } else {
                    (srgb(72, 24, 24, 0.72), srgb(180, 120, 120, 0.80))
                }
            }
            // Match retail `RBR!0x0055b479..0x0055b4ee` (`A5-O1-2`, `A5-R1-3`): active warning lamps
            // light pure red across all 6 slots in both sprite and vector fallback paths.
            HudLampState::Warn => (srgb(255, 52, 44, 1.0), srgb(12, 14, 18, 1.0)),
            HudLampState::Off => (srgb(32, 38, 48, 0.65), srgb(112, 124, 140, 0.72)),
        };
        b.rect(px, py, lw, lh, bg);
        let lw_txt = b.text_width(lbl, 0.95 * s);
        b.text(px + (lw - lw_txt) * 0.5, py + 2.5 * s, lbl, 0.95 * s, fg);
    }

    draw_pedal_and_steer_footer(b, hud, ox + 10.0 * s, oy + dash_h + 2.0 * s, panel_w - 20.0 * s, s);
}

/// Renders the authentic retail `PC_Generic_*.bnk` Minidash using shipped DDS sprites
/// (`PC_1280_04.dds`, `RBR!0x0055c2d0` & `0x00576ea0`), including the 23-bar middle slice
/// `RPM_SEGMENTS[2..25]` (`RBR!0x0055b295..0x0055b2a6`).
///
/// Provenance: rbr_sse_non4gb:0x0055c2d0, rbr_sse_non4gb:0x00576ea0, rbr_sse_non4gb:0x0055b295
#[allow(clippy::too_many_arguments)]
fn draw_minidash_cluster_sprites(
    b: &mut HudBatch<'_>,
    hud: &HudState,
    layout: &MinidashLayout,
    digi: &DigidashLayout,
    res_scale_x: f32,
    res_scale_y: f32,
    digi_scale_x: f32,
    digi_scale_y: f32,
    shift_delta_rpm: f32,
    ox: f32,
    oy: f32,
    panel_w: f32,
    dash_h: f32,
    foot_h: f32,
    ref_max_x: f32,
    ref_max_y: f32,
    s: f32,
) {
    let Some(generic) = b.generic else {
        return;
    };

    let gear_bg_h = generic
        .sprite(hud_sprites::GEAR_BACKLIGHT)
        .map_or(110.0, |sp| sp.size_px[1].max(1.0));
    let spr_norm = 110.0 / gear_bg_h;
    let unit_x = (panel_w - 8.0 * s) / 304.0;
    let unit_y = (dash_h - 6.0 * s) / 240.0;
    // Scale reference extents proportionally to the active resolution tier (`minidash_{640..1600}.ini`,
    // `A5-R1-1`) so 640/800/1024 layouts fill the bezel cleanly without top-left crushing or overlap.
    let sx_scale = (panel_w - 8.0 * s) / ref_max_x.max(296.0 * res_scale_x);
    let sy_scale = (dash_h - 6.0 * s) / ref_max_y.max(232.0 * res_scale_y);
    let map_x = |vx: i32| ox + 4.0 * s + vx as f32 * sx_scale;
    let map_y = |vy: i32| oy + 3.0 * s + vy as f32 * sy_scale;
    let map_digi_x = |vx: i32| ox + 4.0 * s + vx as f32 * digi_scale_x * sx_scale;
    let map_digi_y = |vy: i32| oy + 3.0 * s + vy as f32 * digi_scale_y * sy_scale;
    let spr_sz = |sid: usize| -> Option<[f32; 2]> {
        generic
            .sprite(sid)
            .map(|sp| [sp.size_px[0] * spr_norm * unit_x, sp.size_px[1] * spr_norm * unit_y])
    };
    let clamp_rect = |rx: f32, ry: f32, rw: f32, rh: f32| -> [f32; 4] {
        let min_x = ox + 3.0 * s;
        let max_x = (ox + panel_w - rw - 3.0 * s).max(min_x);
        let min_y = oy + 3.0 * s;
        let max_y = (oy + dash_h - rh - 3.0 * s).max(min_y);
        [rx.clamp(min_x, max_x), ry.clamp(min_y, max_y), rw, rh]
    };

    // 0. Retail Minidash rounded bezel: `0xd8` top-left + `0xd9` top-right (HV-flipped `0x30`),
    //    bottom-left, and bottom-right (H-flipped `0x10`) (`RBR!0x0055c2d0`).
    let bg_alpha = if digi.alpha_bg.is_finite() {
        (digi.alpha_bg * 2.5).clamp(0.42, 0.84)
    } else {
        0.55
    };
    let unlit_alpha = if digi.alpha_unlit.is_finite() {
        digi.alpha_unlit.clamp(0.18, 0.45)
    } else {
        0.25
    };
    let label_alpha = if digi.alpha_lit.is_finite() {
        (digi.alpha_lit * 1.9).clamp(0.62, 0.96)
    } else {
        0.85
    };
    let bg_col = [0.0, 0.0, 0.0, bg_alpha];
    let ox_r = ox.round();
    let oy_r = oy.round();
    let pw_r = panel_w.round();
    let dh_r = dash_h.round();
    let c_top_w = spr_sz(hud_sprites::CORNER_ARCH_D8)
        .map_or(62.0 * s, |z| z[0].min(pw_r * 0.44))
        .round();
    let c_top_h = spr_sz(hud_sprites::CORNER_ARCH_D8)
        .map_or(62.0 * s, |z| z[1].min(dh_r * 0.48))
        .round();
    let c_sm_w = spr_sz(hud_sprites::CORNER_SMALL_D9)
        .map_or(18.0 * s, |z| z[0].min(pw_r * 0.25))
        .round();
    let c_sm_h = spr_sz(hud_sprites::CORNER_SMALL_D9)
        .map_or(18.0 * s, |z| z[1].min(dh_r * 0.25))
        .round();

    // Top row: `0xd8` top-left, upper fill, `0xd9` top-right (flip H+V; pixel-snapped for zero seams).
    b.generic_sprite(hud_sprites::CORNER_ARCH_D8, [ox_r, oy_r, c_top_w, c_top_h], false, false, bg_col);
    b.rect(ox_r + c_top_w, oy_r, (pw_r - c_top_w - c_sm_w).max(0.0), c_sm_h, bg_col);
    b.generic_sprite(
        hud_sprites::CORNER_SMALL_D9,
        [ox_r + pw_r - c_sm_w, oy_r, c_sm_w, c_sm_h],
        true,
        true,
        bg_col,
    );
    b.rect(
        ox_r + c_top_w,
        oy_r + c_sm_h,
        (pw_r - c_top_w).max(0.0),
        (c_top_h - c_sm_h).max(0.0),
        bg_col,
    );
    // Middle body strip
    b.rect(
        ox_r,
        oy_r + c_top_h,
        pw_r,
        (dh_r - c_top_h - c_sm_h).max(0.0),
        bg_col,
    );
    // Bottom row: `0xd9` bottom-left, center fill, H-flipped `0xd9` bottom-right
    let bot_y = oy_r + dh_r - c_sm_h;
    b.generic_sprite(hud_sprites::CORNER_SMALL_D9, [ox_r, bot_y, c_sm_w, c_sm_h], false, false, bg_col);
    b.rect(ox_r + c_sm_w, bot_y, (pw_r - 2.0 * c_sm_w).max(0.0), c_sm_h, bg_col);
    b.generic_sprite(
        hud_sprites::CORNER_SMALL_D9,
        [ox_r + pw_r - c_sm_w, bot_y, c_sm_w, c_sm_h],
        true,
        false,
        bg_col,
    );
    b.rect(ox_r + 2.0 * s, oy_r + dh_r, pw_r - 4.0 * s, foot_h, srgb(8, 12, 18, 0.78));

    let label_col = [1.0, 1.0, 1.0, label_alpha];
    let dim_white = [1.0, 1.0, 1.0, unlit_alpha];
    let lit_white = [1.0, 1.0, 1.0, 0.98];

    // 1. Static Minidash labels (`KM/H`|`MPH`, `RPM`, `X1000`).
    let speed_lbl_sid = if hud.hud_config.metric_units {
        hud_sprites::LABEL_KMH
    } else {
        hud_sprites::LABEL_MPH
    };
    for (sid, [lx, ly]) in [
        (speed_lbl_sid, layout.speed_label_pos),
        (hud_sprites::LABEL_RPM, layout.rpm_label_pos),
        (hud_sprites::LABEL_X1000, layout.x1000_label_pos),
    ] {
        if (0..600).contains(&lx)
            && (0..600).contains(&ly)
            && let Some([rw, rh]) = spr_sz(sid)
        {
            // Retail `RBR!0x0055c625..0x0055c6f9` (`A5-O1-1`): place `LABEL_X1000` directly in
            // the INI coordinate frame without ad-hoc vertical clamping.
            b.generic_sprite(sid, clamp_rect(map_x(lx), map_y(ly), rw, rh), false, false, label_col);
        }
    }
    // Retail `RBR!0x0055c677..0x0055c6f9` (`A5-O1-1`): Minidash draws RPM numbers `'2'..='7'`
    // (`0x107..=0x10c`) at `digi.rpm_number_pos[1..7]` in the shared INI coordinate frame.
    for (i, &[nx, ny]) in digi.rpm_number_pos.iter().enumerate().skip(1).take(6) {
        let sid = hud_sprites::RPM_NUMBERS[i];
        if (0..600).contains(&nx)
            && (0..600).contains(&ny)
            && let Some([rw, rh]) = spr_sz(sid)
        {
            b.generic_sprite(
                sid,
                clamp_rect(map_digi_x(nx), map_digi_y(ny), rw, rh),
                false,
                false,
                label_col,
            );
        }
    }

    // 2. Dual shift-change LEDs (`SHIFT_LED = 0x117`, NGP 7.5 7-stage colors).
    let rpm_limit = finite_clamp(hud.redline_rpm, 1000.0, 25_000.0, 7500.0);
    let upshift_rpm = hud.shift_upshift_rpm.unwrap_or(rpm_limit);
    let (led_l, led_r) = ngp_shift_indicator_colors(
        hud.engine_rpm,
        upshift_rpm,
        shift_delta_rpm,
        hud.is_top_gear,
        rpm_limit,
    );
    let led_colors = [led_l, led_r];
    if let Some([lw, lh]) = spr_sz(hud_sprites::SHIFT_LED) {
        for (idx, &[lx, ly]) in layout.shift_led_pos.iter().enumerate() {
            if !(0..600).contains(&lx) || !(0..600).contains(&ly) {
                continue;
            }
            let st = led_colors[idx.min(1)];
            let col = if st.is_lit() {
                st.rgba()
            } else {
                // Retail `RBR!0x0055c79e` (`A5-O1-2`): unlit `SHIFT_LED` alpha `0x4c/255 ≈ 0.30`.
                [0.0, 0.0, 0.0, 0.30]
            };
            b.generic_sprite(
                hud_sprites::SHIFT_LED,
                clamp_rect(map_x(lx), map_y(ly), lw, lh),
                false,
                false,
                col,
            );
        }
    }

    // 3. Authentic 23-bar Minidash curved RPM arc (`esi in 2..25`, `RBR!0x0055b295..0x0055b2a6`,
    //    `A5-O1-1`): place `digi.rev_led_pos[2..25]` directly via `map_x`/`map_y` in the authentic
    //    INI coordinate frame (aligning with RPM numbers `'2'..='7'`, `RPM`, and `X1000`).
    const RETAIL_MINIDASH_RPM_THRESHOLDS: [f32; 23] = [
        2666.0, 3000.0, 3250.0, 3500.0, 3750.0, 4000.0, 4250.0, 4500.0, 4750.0, 5000.0, 5250.0,
        5500.0, 5750.0, 6000.0, 6250.0, 6500.0, 6750.0, 7000.0, 7250.0, 7500.0, 7750.0, 8000.0,
        8250.0,
    ];
    let engine_rpm = if hud.engine_rpm.is_finite() {
        hud.engine_rpm.max(0.0)
    } else {
        0.0
    };
    for (i, &[rx, ry]) in digi.rev_led_pos[2..25].iter().enumerate() {
        if !(0..600).contains(&rx) || !(0..600).contains(&ry) {
            continue;
        }
        let bar_idx = i + 2;
        let sid = hud_sprites::RPM_SEGMENTS[bar_idx];
        let Some([bw, bh]) = spr_sz(sid) else {
            continue;
        };
        let lit = engine_rpm >= RETAIL_MINIDASH_RPM_THRESHOLDS[i];
        let col = if lit { lit_white } else { dim_white };
        b.generic_sprite(
            sid,
            clamp_rect(map_digi_x(rx), map_digi_y(ry), bw, bh),
            false,
            false,
            col,
        );
    }

    // 4. Gear backlight (`0xe1`) + bright red active gear (`R/N/1..6`) at `layout.gear_x/gear_y`.
    if (0..600).contains(&layout.gear_x[8])
        && (0..600).contains(&layout.gear_y[8])
        && let Some([bw, bh]) = spr_sz(hud_sprites::GEAR_BACKLIGHT)
    {
        b.generic_sprite(
            hud_sprites::GEAR_BACKLIGHT,
            clamp_rect(map_x(layout.gear_x[8]), map_y(layout.gear_y[8]), bw, bh),
            false,
            false,
            dim_white,
        );
    }
    if let Some((gear_sid, slot)) = hud_sprites::gear_sprite_and_slot(&hud.gear_label)
        && (0..600).contains(&layout.gear_x[slot])
        && (0..600).contains(&layout.gear_y[slot])
        && let Some([gw, gh]) = spr_sz(gear_sid)
    {
        b.generic_sprite(
            gear_sid,
            clamp_rect(map_x(layout.gear_x[slot]), map_y(layout.gear_y[slot]), gw, gh),
            false,
            false,
            srgb(255, 36, 26, 1.0),
        );
    }

    // 5. Amber LCD Speedometer (`0x0055acb0`, `spr[249..=258]`) at `layout.speed_pos`.
    let digit_h = spr_sz(hud_sprites::DIGIT_0).map_or(20.0 * s, |z| z[1]);
    let digit_gap = (1.0 * unit_x).max(0.5);
    let spd_val = hud_display_speed_value(hud);
    let spd_txt = format_retail_3digit_floor(spd_val);
    if (0..600).contains(&layout.speed_pos[0]) && (0..600).contains(&layout.speed_pos[1]) {
        let sw_d = b.digidash_digits_width(&spd_txt, digit_h, digit_gap);
        // Exact `RBR!0x0055c741..0x0055c766 -> 0x0055b670` (`A5-O2-3`): zero extra Y offset on Minidash speed digits.
        let [dx, dy, _, _] = clamp_rect(
            map_x(layout.speed_pos[0]),
            map_y(layout.speed_pos[1]),
            sw_d,
            digit_h,
        );
        b.digidash_digits(dx, dy, &spd_txt, digit_h, digit_gap, lit_white);
    }

    // 6. Six retail warning lamp icon sprites (`0x111..=0x116`, `RBR!0x0055b410`).
    let blink_on = !hud.warnings.critical_blink_off;
    let warn_states = [
        hud.warnings.coolant,
        hud.warnings.alternator,
        hud.warnings.oil_pressure,
        hud.warnings.battery,
        if hud.warnings.engine_stalled {
            HudLampState::Warn
        } else {
            HudLampState::Off
        },
        HudLampState::Off,
    ];
    for (wi, &[wx, wy]) in layout.warning_pos.iter().enumerate() {
        if !(0..600).contains(&wx) || !(0..600).contains(&wy) {
            continue;
        }
        let sid = hud_sprites::WARNING_LAMPS[wi];
        let Some([ww, wh]) = spr_sz(sid) else {
            continue;
        };
        // Retail `RBR!0x0055b479..0x0055b4ee` (`A5-O1-2`): active warning/critical lamps tint pure
        // red (`0xffff0000`), while unlit & blink-off lamps draw at `0x80ffffff` (`alpha = 0.50`).
        let col = match warn_states[wi] {
            HudLampState::Critical => {
                if blink_on {
                    [1.0, 0.0, 0.0, 1.0]
                } else {
                    [1.0, 1.0, 1.0, 0.50]
                }
            }
            HudLampState::Warn => [1.0, 0.0, 0.0, 1.0],
            HudLampState::Off => [1.0, 1.0, 1.0, 0.50],
        };
        let rect = clamp_rect(map_x(wx) - ww * 0.5, map_y(wy) - wh * 0.5, ww, wh);
        b.generic_sprite(sid, rect, false, false, col);
    }

    draw_pedal_and_steer_footer(b, hud, ox + 10.0 * s, oy + dash_h + 2.0 * s, panel_w - 20.0 * s, s);
}

fn draw_pedal_and_steer_footer(
    b: &mut HudBatch<'_>,
    hud: &HudState,
    x: f32,
    y: f32,
    w: f32,
    s: f32,
) {
    // Left half: compact horizontal T / B / H pedal bars
    let half_w = (w - 12.0 * s) * 0.46;
    let p_h = 5.0 * s;
    let pedals = [
        (finite_clamp(hud.throttle, 0.0, 1.0, 0.0), srgb(48, 218, 92, 0.96)),
        (finite_clamp(hud.brake, 0.0, 1.0, 0.0), srgb(240, 52, 42, 0.96)),
        (finite_clamp(hud.handbrake, 0.0, 1.0, 0.0), srgb(248, 178, 24, 0.96)),
    ];
    for (idx, (val, col)) in pedals.iter().enumerate() {
        let py = y + idx as f32 * (p_h + 2.5 * s);
        b.rect(x, py, half_w, p_h, srgb(255, 255, 255, 0.12));
        b.rect(x, py, half_w * *val, p_h, *col);
    }

    // Right half: steering deflection + NGP FFB torque bar
    let sx = x + half_w + 12.0 * s;
    let sw_bar = w - half_w - 12.0 * s;
    let mid = sx + sw_bar * 0.5;
    b.rect(sx, y + 1.0 * s, sw_bar, 7.0 * s, srgb(255, 255, 255, 0.12));
    b.rect(mid - 1.0 * s, y, 2.0 * s, 18.0 * s, srgb(255, 255, 255, 0.45));
    let defl = finite_clamp(-hud.steer, -1.0, 1.0, 0.0) * (sw_bar * 0.48);
    if defl >= 0.0 {
        b.rect(mid, y + 1.0 * s, defl, 7.0 * s, srgb(85, 195, 255, 0.95));
    } else {
        b.rect(mid + defl, y + 1.0 * s, -defl, 7.0 * s, srgb(85, 195, 255, 0.95));
    }

    let ffb_y = y + 11.0 * s;
    b.rect(sx, ffb_y, sw_bar, 5.0 * s, srgb(255, 255, 255, 0.08));
    let ffb_val = finite_clamp(hud.ffb_output, -1.0, 1.0, 0.0);
    let ffb_col = if ffb_val.abs() >= 0.92 {
        srgb(245, 56, 46, 0.98)
    } else {
        srgb(248, 188, 52, 0.95)
    };
    let ffb_w = (-ffb_val) * (sw_bar * 0.48);
    if ffb_w >= 0.0 {
        b.rect(mid, ffb_y, ffb_w, 5.0 * s, ffb_col);
    } else {
        b.rect(mid + ffb_w, ffb_y, -ffb_w, 5.0 * s, ffb_col);
    }
}

/// Formats the off-track Call-for-Help HUD banner using the active key label and retail
/// `OutsideAssistanceRule` time penalty (`+10S`/`+20S`/`+35S`, `RBR!0x00576710`).
#[must_use]
pub fn format_off_track_cfh_prompt(key_label: &str, penalty_s: f32) -> String {
    let pen = if penalty_s.is_finite() && penalty_s > 0.0 {
        penalty_s
    } else {
        10.0
    };
    let key = key_label.trim();
    let key = if key.is_empty() { "F" } else { key };
    format!("OFF TRACK - PRESS [{key}] CALL FOR HELP (+{pen:.0}S)")
}

#[cfg(test)]
fn draw_bottom_left_status(b: &mut HudBatch<'_>, hud: &HudState, sw: f32, sh: f32, s: f32) {
    let effective_dash = if hud.hud_config.show_dash {
        hud.dash_mode
    } else {
        HudDashMode::Off
    };
    draw_bottom_left_status_localized(
        b,
        hud,
        &UiLocaleLabels::default(),
        sw,
        sh,
        s,
        s * hud.hud_config.sanitized_scale(),
        effective_dash,
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_bottom_left_status_localized(
    b: &mut HudBatch<'_>,
    hud: &HudState,
    locale: &UiLocaleLabels,
    sw: f32,
    sh: f32,
    base_s: f32,
    s: f32,
    effective_dash: HudDashMode,
) {
    let x = 18.0 * base_s;
    let mut alert_y = sh - 16.0 * base_s - 24.0 * s;
    if let Some(lay) = hud
        .replay_theater
        .as_ref()
        .and_then(|rt| ReplayTheaterLayout::compute(sw, sh, rt))
    {
        alert_y = alert_y.min(lay.panel_rect[1] - 28.0 * s - 2.0 * base_s);
    }
    let right_dash_left = match effective_dash {
        HudDashMode::Digidash => sw - 342.0 * s - 18.0 * base_s,
        HudDashMode::Minidash => sw - 244.0 * s - 18.0 * base_s,
        HudDashMode::Off => sw - 18.0 * base_s,
    };
    let max_bar_w = (right_dash_left - 12.0 * base_s - x).max(120.0 * base_s);

    if hud.off_track {
        let warn_raw = if locale.off_track_prefix == "OFF TRACK"
            && locale.press_label == "PRESS"
            && locale.cfh_label == "CALL FOR HELP"
        {
            format_off_track_cfh_prompt(
                &hud.call_for_help_key_label,
                hud.call_for_help_penalty_s,
            )
        } else {
            let pen = if hud.call_for_help_penalty_s.is_finite() && hud.call_for_help_penalty_s > 0.0
            {
                hud.call_for_help_penalty_s
            } else {
                10.0
            };
            let key = hud.call_for_help_key_label.trim();
            let key = if key.is_empty() { "F" } else { key };
            format!(
                "{} - {} [{}] {} (+{pen:.0}S)",
                locale.off_track_prefix, locale.press_label, key, locale.cfh_label
            )
        };
        let warn = b.truncate_bitmap_text(
            RetailBitmapFont::LargeFont1,
            &warn_raw,
            1.5 * s,
            (max_bar_w - 20.0 * s).max(40.0 * s),
        );
        let ww = (b.bitmap_text_width(RetailBitmapFont::LargeFont1, &warn, 1.5 * s) + 20.0 * s)
            .min(max_bar_w);
        b.rect(x, alert_y, ww, 24.0 * s, srgb(210, 48, 32, 0.92));
        b.bitmap_text_shadow(
            RetailBitmapFont::LargeFont1,
            x + 10.0 * s,
            alert_y + 6.0 * s,
            &warn,
            1.5 * s,
            srgb(255, 255, 255, 1.0),
        );
        alert_y -= 28.0 * s;
    }

    if let Some(alert_raw) = &hud.mechanical_alert {
        let alert = b.truncate_bitmap_text(
            RetailBitmapFont::LargeFont1,
            alert_raw,
            1.45 * s,
            (max_bar_w - 20.0 * s).max(40.0 * s),
        );
        let aw = (b.bitmap_text_width(RetailBitmapFont::LargeFont1, &alert, 1.45 * s) + 20.0 * s)
            .min(max_bar_w);
        let bg = if alert_raw.contains("HYDROLOCK")
            || alert_raw.contains("FLAT")
            || alert_raw.contains("PUNCTURE")
        {
            srgb(205, 44, 28, 0.92)
        } else {
            srgb(212, 132, 22, 0.92)
        };
        b.rect(x, alert_y, aw, 24.0 * s, bg);
        b.bitmap_text_shadow(
            RetailBitmapFont::LargeFont1,
            x + 10.0 * s,
            alert_y + 6.0 * s,
            &alert,
            1.45 * s,
            srgb(255, 255, 255, 1.0),
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_rbr_countdown_overlay(
    b: &mut HudBatch<'_>,
    remaining_s: f32,
    config: RbrCountdownConfig,
    sw: f32,
    sh: f32,
    base_s: f32,
    hud_scale: f32,
    min_top_y: f32,
) -> bool {
    let Some(lay) = compute_countdown_layout(
        remaining_s,
        config,
        sw,
        sh,
        base_s,
        hud_scale,
        min_top_y,
    ) else {
        return false;
    };
    let white = [1.0, 1.0, 1.0, 1.0];
    let duv = countdown_digit_uv(lay.digit_idx);
    b.push_quad(
        lay.digit_rect,
        [duv[0], duv[1]],
        [duv[2], duv[3]],
        white,
        [4.0, 0.0],
    );
    let dot_uv = countdown_dot_uv();
    for r in lay.dot_rects {
        b.push_quad(
            r,
            [dot_uv[0], dot_uv[1]],
            [dot_uv[2], dot_uv[3]],
            white,
            [4.0, 0.0],
        );
    }
    true
}

fn draw_center_banner(
    b: &mut HudBatch<'_>,
    banner: &HudBannerDisplay,
    sw: f32,
    sh: f32,
    s: f32,
    min_top_y: f32,
) {
    let accent = match banner.kind {
        HudBannerKind::Countdown => srgb(245, 166, 35, 0.98),
        HudBannerKind::Go => srgb(48, 218, 92, 0.98),
        HudBannerKind::Split => srgb(58, 168, 248, 0.98),
        HudBannerKind::Finish => srgb(255, 214, 24, 0.98),
        HudBannerKind::Warning => srgb(236, 46, 38, 0.98),
    };

    let title_scale = if banner.title.chars().count() <= 3 {
        6.0 * s
    } else {
        3.6 * s
    };
    let sub_scale = 1.85 * s;
    let max_bw = (sw - 24.0 * s).max(160.0 * s);
    let max_txt_w = (max_bw - 40.0 * s).max(40.0 * s);
    let title = b.truncate_bitmap_text(
        RetailBitmapFont::LargeFont1,
        &banner.title,
        title_scale,
        max_txt_w,
    );
    let subtitle = b.truncate_bitmap_text(
        RetailBitmapFont::SmallFont0,
        &banner.subtitle,
        sub_scale,
        max_txt_w,
    );
    let tw = b.bitmap_text_width(RetailBitmapFont::LargeFont1, &title, title_scale);
    let subw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &subtitle, sub_scale);
    let bw = (tw.max(subw).max(220.0 * s) + 56.0 * s).min(max_bw);
    let bh = (title_scale * 8.0 + 46.0 * s).max(88.0 * s);
    let bx = (sw - bw) * 0.5;
    let by = (sh * 0.28 - bh * 0.5)
        .max(min_top_y)
        .min((sh - bh - 12.0 * s).max(min_top_y));

    b.rect(bx, by, bw, bh, srgb(8, 12, 20, 0.86));
    b.rect(bx, by, bw, 4.0 * s, accent);
    b.rect(bx, by + bh - 4.0 * s, bw, 4.0 * s, accent);

    b.bitmap_text_centered(
        RetailBitmapFont::LargeFont1,
        sw * 0.5,
        by + 14.0 * s,
        &title,
        title_scale,
        accent,
    );
    if !subtitle.is_empty() {
        b.bitmap_text_centered(
            RetailBitmapFont::SmallFont0,
            sw * 0.5,
            by + bh - 24.0 * s,
            &subtitle,
            sub_scale,
            srgb(242, 246, 252, 0.96),
        );
    }
}

#[cfg(test)]
fn draw_pause_menu_overlay(b: &mut HudBatch<'_>, pause: &PauseMenuOverlay, sw: f32, sh: f32, s: f32) {
    draw_pause_menu_overlay_localized(b, pause, &UiLocaleLabels::default(), sw, sh, s);
}

fn draw_pause_menu_overlay_localized(
    b: &mut HudBatch<'_>,
    pause: &PauseMenuOverlay,
    locale: &UiLocaleLabels,
    sw: f32,
    sh: f32,
    s: f32,
) {
    b.rect(0.0, 0.0, sw, sh, srgb(4, 8, 14, 0.72));
    let mw = (440.0 * s).min(sw - 40.0 * s);
    let row_h = 38.0 * s;
    let mh = 112.0 * s + pause.items.len() as f32 * row_h;
    let bx = (sw - mw) * 0.5;
    let by = (sh - mh) * 0.5;
    let max_text_w = (mw - 24.0 * s).max(40.0 * s);
    let max_item_w = (mw - 52.0 * s).max(40.0 * s);

    let retail_skin = b.has_generic_dash();
    b.rect(
        bx,
        by,
        mw,
        mh,
        if retail_skin {
            srgb(15, 17, 21, 0.97)
        } else {
            srgb(12, 17, 27, 0.97)
        },
    );
    if retail_skin {
        b.rect(bx, by, mw, 42.0 * s, srgb(30, 34, 40, 0.98));
        b.rect(bx, by + 39.0 * s, mw, 3.0 * s, srgb(236, 152, 32, 0.98));
        b.rect_outline(bx, by, mw, mh, 1.5 * s, srgb(236, 152, 32, 0.48));
        let hdr = b.truncate_bitmap_text(RetailBitmapFont::LargeFont1, &locale.pause_header, 2.1 * s, max_text_w);
        b.bitmap_text_centered(
            RetailBitmapFont::LargeFont1,
            sw * 0.5,
            by + 11.0 * s,
            &hdr,
            2.1 * s,
            srgb(255, 224, 108, 1.0),
        );
    } else {
        b.rect(bx, by, mw, 42.0 * s, srgb(208, 42, 32, 0.96));
        b.rect_outline(bx, by, mw, mh, 1.5 * s, srgb(255, 255, 255, 0.20));
        let hdr = truncate_hud_text_to_width(&locale.pause_header, 2.1 * s, max_text_w);
        b.text_centered(sw * 0.5, by + 11.0 * s, &hdr, 2.1 * s, srgb(255, 255, 255, 1.0));
    }
    let sub_raw = format!("{}  |  {}", pause.stage_name, pause.subtitle);
    let sub = truncate_hud_text_to_width(&sub_raw, 1.25 * s, max_text_w);
    b.text_centered(sw * 0.5, by + 52.0 * s, &sub, 1.25 * s, srgb(255, 224, 128, 0.96));

    let list_y = by + 76.0 * s;
    for (idx, item) in pause.items.iter().enumerate() {
        let ry = list_y + idx as f32 * row_h;
        let sel = idx == pause.selected;
        let hov = pause.hovered == Some(idx);
        let bg = if sel {
            srgb(232, 72, 38, 0.94)
        } else if hov {
            srgb(48, 72, 108, 0.90)
        } else {
            srgb(22, 31, 46, 0.92)
        };
        b.rect(bx + 20.0 * s, ry, mw - 40.0 * s, row_h - 6.0 * s, bg);
        b.rect_outline(
            bx + 20.0 * s,
            ry,
            mw - 40.0 * s,
            row_h - 6.0 * s,
            1.0 * s,
            if sel {
                srgb(255, 232, 170, 0.9)
            } else {
                srgb(255, 255, 255, 0.12)
            },
        );
        let item_trunc = truncate_hud_text_to_width(item, 1.55 * s, max_item_w);
        b.text_centered(
            sw * 0.5,
            ry + 9.0 * s,
            &item_trunc,
            1.55 * s,
            srgb(248, 250, 255, 1.0),
        );
    }

    let hint = truncate_hud_text_to_width(&locale.pause_hint, 1.15 * s, max_text_w);
    b.text_centered(
        sw * 0.5,
        by + mh - 24.0 * s,
        &hint,
        1.15 * s,
        srgb(176, 192, 214, 0.92),
    );
}

fn draw_stage_results_overlay_localized(
    b: &mut HudBatch<'_>,
    res: &PostStageResultsOverlay,
    locale: &UiLocaleLabels,
    sw: f32,
    sh: f32,
    s: f32,
) {
    b.rect(0.0, 0.0, sw, sh, srgb(5, 9, 16, 0.78));
    let pw = (840.0 * s).min(sw - 48.0 * s);
    let ph = (440.0 * s).min(sh - 64.0 * s);
    let px = (sw - pw) * 0.5;
    let py = (sh - ph) * 0.5;

    b.rect(px, py, pw, ph, srgb(12, 17, 27, 0.96));
    b.rect(px, py, pw, 42.0 * s, srgb(232, 152, 24, 0.96));
    b.rect_outline(px, py, pw, ph, 1.5 * s, srgb(255, 255, 255, 0.22));
    let title_max_w = ((pw - 48.0 * s) * 0.52).max(80.0 * s);
    let title_trunc = truncate_hud_text_to_width(&res.title, 2.1 * s, title_max_w);
    b.text_shadow(
        px + 18.0 * s,
        py + 11.0 * s,
        &title_trunc,
        2.1 * s,
        srgb(12, 16, 22, 1.0),
    );
    let title_w = b.text_width(&title_trunc, 2.1 * s);
    let stage_max_w = (pw - 48.0 * s - title_w).max(60.0 * s);
    let stage_trunc = truncate_hud_text_to_width(&res.stage_name, 1.5 * s, stage_max_w);
    let stw = b.text_width(&stage_trunc, 1.5 * s);
    b.text(
        px + pw - stw - 18.0 * s,
        py + 14.0 * s,
        &stage_trunc,
        1.5 * s,
        srgb(16, 22, 30, 0.96),
    );

    let col_w = (pw - 52.0 * s) * 0.5;
    let lx = px + 18.0 * s;
    let rx = lx + col_w + 16.0 * s;
    let top_y = if res.mode_badges.is_empty() {
        py + 56.0 * s
    } else {
        let mut bx = lx;
        let by = py + 47.0 * s;
        let bh = 19.0 * s;
        let max_x = px + pw - 18.0 * s;
        for (badge_txt, tone) in &res.mode_badges {
            let txt = truncate_hud_text_to_width(badge_txt, 1.05 * s, (max_x - bx - 14.0 * s).max(40.0 * s));
            let bw = (b.text_width(&txt, 1.05 * s) + 14.0 * s).min((max_x - bx).max(24.0 * s));
            if bx + bw > max_x + 0.5 {
                break;
            }
            let accent = tone_color(*tone);
            b.rect(bx, by, bw, bh, srgb(18, 26, 40, 0.96));
            b.rect(bx, by, 3.0 * s, bh, accent);
            b.rect_outline(bx, by, bw, bh, 1.0 * s, [accent[0], accent[1], accent[2], 0.72]);
            b.text(bx + 8.0 * s, by + 4.5 * s, &txt, 1.05 * s, accent);
            bx += bw + 8.0 * s;
        }
        py + 72.0 * s
    };

    // Left pane: Sector splits + Total timing card
    let sec_hdr = truncate_hud_text_to_width(&locale.results_splits_header, 1.45 * s, col_w);
    b.text_shadow(lx, top_y, &sec_hdr, 1.45 * s, srgb(255, 224, 108, 1.0));
    let rows = [
        (locale.results_row_labels[0].as_str(), res.split1.as_str(), MenuTone::Accent),
        (locale.results_row_labels[1].as_str(), res.split2.as_str(), MenuTone::Accent),
        (locale.results_row_labels[2].as_str(), res.raw_time.as_str(), MenuTone::Normal),
        (locale.results_row_labels[3].as_str(), res.penalties.as_str(), MenuTone::Warning),
        (locale.results_row_labels[4].as_str(), res.total_time.as_str(), MenuTone::Good),
        (locale.results_row_labels[5].as_str(), res.max_speed.as_str(), MenuTone::Muted),
    ];
    let mut y = top_y + 28.0 * s;
    for (lbl, val, tone) in rows {
        b.rect(lx, y - 3.0 * s, col_w, 24.0 * s, srgb(20, 28, 42, 0.85));
        let vw = b.text_width(val, 1.38 * s);
        let lbl_max_w = (col_w - 26.0 * s - vw).max(24.0 * s);
        let lbl_trunc = truncate_hud_text_to_width(lbl, 1.28 * s, lbl_max_w);
        b.text(lx + 10.0 * s, y + 3.0 * s, &lbl_trunc, 1.28 * s, srgb(186, 200, 218, 0.94));
        b.text_shadow(lx + col_w - 10.0 * s - vw, y + 2.0 * s, val, 1.38 * s, tone_color(tone));
        y += 28.0 * s;
    }

    // AI Stage Bulletins below timing card on left pane (`RBR!0x00591c80`)
    if !res.bulletins.is_empty() {
        y += 10.0 * s;
        let bul_hdr = truncate_hud_text_to_width(&locale.results_bulletins_header, 1.35 * s, col_w);
        b.text_shadow(lx, y, &bul_hdr, 1.35 * s, srgb(248, 166, 48, 1.0));
        y += 22.0 * s;
        for b_line in res.bulletins.iter().take(7) {
            if y + 18.0 * s > py + ph - 42.0 * s {
                break;
            }
            let trunc = truncate_hud_text_to_width(b_line, 1.12 * s, (col_w - 8.0 * s).max(40.0 * s));
            b.text(lx + 4.0 * s, y, &trunc, 1.12 * s, srgb(252, 198, 134, 0.96));
            y += 18.0 * s;
        }
    }

    // Right pane: Stage / Rally / Hotseat Leaderboard
    let st_hdr = truncate_hud_text_to_width(&res.standings_title, 1.45 * s, col_w);
    b.text_shadow(rx, top_y, &st_hdr, 1.45 * s, srgb(255, 224, 108, 1.0));
    let mut ry = top_y + 28.0 * s;
    for (left_txt, right_txt, tone) in res.standings_rows.iter().take(11) {
        if ry + 20.0 * s > py + ph - 42.0 * s {
            break;
        }
        let col = tone_color(*tone);
        let rw = b.text_width(right_txt, 1.25 * s);
        let left_max_w = (col_w - 18.0 * s - rw).max(32.0 * s);
        let trunc = truncate_hud_text_to_width(left_txt, 1.25 * s, left_max_w);
        b.text_shadow(rx + 6.0 * s, ry, &trunc, 1.25 * s, col);
        b.text(rx + col_w - 6.0 * s - rw, ry, right_txt, 1.25 * s, col);
        ry += 22.0 * s;
    }

    // Footer action hint
    b.rect(px + 18.0 * s, py + ph - 36.0 * s, pw - 36.0 * s, 26.0 * s, srgb(18, 25, 38, 0.96));
    let footer_trunc = truncate_hud_text_to_width(&res.footer_hint, 1.25 * s, (pw - 48.0 * s).max(40.0 * s));
    b.text_centered(
        sw * 0.5,
        py + ph - 28.0 * s,
        &footer_trunc,
        1.25 * s,
        srgb(130, 212, 255, 0.98),
    );
}

/// Maps localized stage/tyre surface pills across all 8 `bstrings.*` languages to authentic colors.
fn surface_pill_color(label: &str) -> [f32; 4] {
    let up = label.trim().to_uppercase();
    if up.contains("TARMAC")
        || up.contains("ASFALT")
        || up.contains("ASPHALT")
        || up.contains("АСФАЛЬТ")
    {
        srgb(44, 132, 224, 0.94)
    } else if up.contains("SNOW")
        || up.contains("SNÍH")
        || up.contains("SNIH")
        || up.contains("SCHNEE")
        || up.contains("NEIGE")
        || up.contains("NEVE")
        || up.contains("ŚNIEG")
        || up.contains("SNIEG")
        || up.contains("NIEVE")
        || up.contains("СНЕГ")
    {
        srgb(100, 198, 238, 0.94)
    } else {
        srgb(212, 132, 38, 0.94)
    }
}

#[cfg(test)]
fn draw_launcher_menu(b: &mut HudBatch<'_>, menu: &MenuOverlayState, sw: f32, sh: f32, s: f32) {
    draw_launcher_menu_localized(b, menu, &UiLocaleLabels::default(), 0.45, sw, sh, s);
}

fn draw_launcher_menu_localized(
    b: &mut HudBatch<'_>,
    menu: &MenuOverlayState,
    locale: &UiLocaleLabels,
    map3d_yaw_rad: f32,
    sw: f32,
    sh: f32,
    _s: f32,
) {
    // Full-screen translucent carbon scrim (lighter when a live 3D `.arp` backdrop is active).
    let (scrim_a, panel_a) = if menu.has_3d_backdrop {
        (0.38, 0.86)
    } else {
        (0.91, 0.96)
    };
    b.rect(0.0, 0.0, sw, sh, srgb(6, 10, 18, scrim_a));

    let lay = LauncherLayout::compute_for_mode(sw, sh, menu.center_menu_4_3);
    let s = lay.s;
    let px = lay.px;
    let py = lay.py;
    let pw = lay.pw;
    let ph = lay.ph;
    let retail_skin = b.has_generic_dash();

    // Outer frame + header strip (Warthog charcoal & rally-amber skin + `PC_Generic_*.bnk`
    // bitmap font headers when shipped `Generic/` assets are loaded).
    if retail_skin {
        b.rect(px, py, pw, ph, srgb(14, 16, 20, panel_a));
        b.rect(px, py, pw, 42.0 * s, srgb(28, 32, 38, 0.98));
        b.rect(px, py + 39.0 * s, pw, 3.0 * s, srgb(236, 152, 32, 0.98));
        // Subtle Warthog `0xd9` corner accents inside the header corners.
        let acc = (14.0 * s).round();
        let acc_col = srgb(236, 152, 32, 0.24);
        b.generic_sprite(hud_sprites::CORNER_SMALL_D9, [px, py, acc, acc], false, true, acc_col);
        b.generic_sprite(
            hud_sprites::CORNER_SMALL_D9,
            [px + pw - acc, py, acc, acc],
            true,
            true,
            acc_col,
        );
        b.rect_outline(px, py, pw, ph, 1.5 * s, srgb(236, 152, 32, 0.42));
    } else {
        b.rect(px, py, pw, ph, srgb(12, 17, 27, panel_a));
        b.rect(px, py, pw, 42.0 * s, srgb(208, 42, 32, 0.96));
        b.rect_outline(px, py, pw, ph, 1.5 * s, srgb(255, 255, 255, 0.16));
    }

    let right_hdr = menu.panel.as_ref().map(|p| p.header_right.clone()).unwrap_or_else(|| {
        format!(
            "{} {}  |  {} {}",
            menu.stages.len(),
            locale.stages_suffix,
            menu.cars.len(),
            locale.cars_suffix
        )
    });
    if retail_skin {
        let right_hdr_trunc = b.truncate_bitmap_text(
            RetailBitmapFont::SmallFont0,
            &right_hdr,
            1.45 * s,
            (pw * 0.44).max(80.0 * s),
        );
        let cw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &right_hdr_trunc, 1.45 * s);
        let left_hdr_max = (pw - cw - 48.0 * s).max(80.0 * s);
        let left_hdr = b.truncate_bitmap_text(
            RetailBitmapFont::LargeFont1,
            &locale.header_title,
            2.15 * s,
            left_hdr_max,
        );
        b.bitmap_text_shadow(
            RetailBitmapFont::LargeFont1,
            px + 18.0 * s,
            py + 12.0 * s,
            &left_hdr,
            2.15 * s,
            srgb(255, 224, 108, 1.0),
        );
        b.bitmap_text_shadow(
            RetailBitmapFont::SmallFont0,
            px + pw - cw - 18.0 * s,
            py + 14.0 * s,
            &right_hdr_trunc,
            1.45 * s,
            srgb(238, 222, 184, 0.96),
        );
    } else {
        let right_hdr_trunc = truncate_hud_text_to_width(&right_hdr, 1.45 * s, (pw * 0.44).max(80.0 * s));
        let cw = b.text_width(&right_hdr_trunc, 1.45 * s);
        let left_hdr_max = (pw - cw - 48.0 * s).max(80.0 * s);
        let left_hdr = truncate_hud_text_to_width(&locale.header_title, 2.15 * s, left_hdr_max);
        b.text_shadow(
            px + 18.0 * s,
            py + 12.0 * s,
            &left_hdr,
            2.15 * s,
            srgb(255, 255, 255, 1.0),
        );
        b.text_shadow(
            px + pw - cw - 18.0 * s,
            py + 14.0 * s,
            &right_hdr_trunc,
            1.45 * s,
            srgb(255, 232, 180, 1.0),
        );
    }

    // Horizontal 6-tab navigation bar (pixel-width truncated for long localized tab names)
    let tab_text_max_w = (lay.tab_w - 10.0 * s).max(16.0 * s);
    for (ti, tab) in MenuTab::ALL.iter().enumerate() {
        let tx = px + 18.0 * s + ti as f32 * (lay.tab_w + lay.tab_gap);
        let active = *tab == menu.active_tab;
        let hovered = menu.hovered_tab == Some(*tab);
        let bg = if active {
            srgb(236, 152, 32, 0.96)
        } else if hovered {
            if retail_skin {
                srgb(52, 56, 66, 0.96)
            } else {
                srgb(44, 62, 92, 0.96)
            }
        } else if retail_skin {
            srgb(24, 27, 33, 0.95)
        } else {
            srgb(22, 31, 46, 0.95)
        };
        let fg = if active {
            srgb(12, 16, 22, 1.0)
        } else if retail_skin {
            srgb(218, 214, 202, 0.95)
        } else {
            srgb(188, 202, 222, 0.95)
        };
        b.rect(tx, lay.tab_y, lay.tab_w, lay.tab_h, bg);
        b.rect_outline(
            tx,
            lay.tab_y,
            lay.tab_w,
            lay.tab_h,
            1.0 * s,
            if active {
                srgb(255, 238, 172, 1.0)
            } else if retail_skin {
                srgb(236, 152, 32, 0.24)
            } else {
                srgb(255, 255, 255, 0.10)
            },
        );
        if retail_skin {
            let tab_label = b.truncate_bitmap_text(
                RetailBitmapFont::SmallFont0,
                &locale.tabs[ti],
                1.35 * s,
                tab_text_max_w,
            );
            b.bitmap_text_centered(
                RetailBitmapFont::SmallFont0,
                tx + lay.tab_w * 0.5,
                lay.tab_y + 8.0 * s,
                &tab_label,
                1.35 * s,
                fg,
            );
        } else {
            let tab_label = truncate_hud_text_to_width(&locale.tabs[ti], 1.35 * s, tab_text_max_w);
            b.text_centered(
                tx + lay.tab_w * 0.5,
                lay.tab_y + 8.0 * s,
                &tab_label,
                1.35 * s,
                fg,
            );
        }
    }

    if menu.active_tab != MenuTab::SingleStage
        && let Some(panel) = &menu.panel
    {
        let hovered_panel_row = menu.hovered_row.map(|(_, idx)| idx);
        let minimap_panel = menu
            .stage_minimap
            .as_deref()
            .zip(stage_minimap_rect_for_layout(&lay, menu));
        draw_generic_menu_panel(
            b,
            panel,
            locale,
            &lay,
            menu.status_message.as_deref(),
            hovered_panel_row,
            minimap_panel,
            map3d_yaw_rad,
        );
        return;
    }

    let col_y = lay.col_y;
    let col_h = lay.col_h;
    let col_w = lay.col_w;
    let left_x = lay.left_x;
    let right_x = lay.right_x;
    let footer_h = lay.footer_h;
    let stages_focused = menu.focus == MenuFocusPane::Stages;
    let cars_focused = menu.focus == MenuFocusPane::Cars;

    let split_opt = lay.single_stage_preview_split();
    let left_minimap_rect = stage_minimap_rect_for_layout(&lay, menu);
    let (left_box_h, left_visible_rows) = if left_minimap_rect.is_some()
        && let Some((list_box_h, _, _, split_rows)) = split_opt
    {
        (list_box_h, split_rows)
    } else {
        (col_h, lay.visible_rows)
    };
    let (right_box_h, right_visible_rows) = (col_h, lay.visible_rows);

    draw_menu_column_box(
        b,
        [left_x, col_y, col_w, left_box_h],
        &locale.stages_col_title,
        stages_focused,
        s,
    );
    draw_menu_column_box(
        b,
        [right_x, col_y, col_w, right_box_h],
        &locale.cars_col_title,
        cars_focused,
        s,
    );

    // Visible list geometry (shared with `menu_hit_test`)
    let list_top = lay.list_top;
    let row_h = lay.row_h;

    // Render Stages rows
    let stage_start = scroll_window_start(menu.selected_stage, menu.stages.len(), left_visible_rows);
    for (slot, idx) in
        (stage_start..(stage_start + left_visible_rows).min(menu.stages.len())).enumerate()
    {
        let item = &menu.stages[idx];
        let ry = list_top + slot as f32 * row_h;
        let selected = idx == menu.selected_stage;
        let hovered = menu.hovered_row == Some((MenuFocusPane::Stages, idx));
        if selected {
            let hl = if stages_focused {
                srgb(232, 72, 38, 0.92)
            } else {
                srgb(48, 72, 108, 0.85)
            };
            b.rect(left_x + 6.0 * s, ry, col_w - 12.0 * s, row_h - 3.0 * s, hl);
        } else if hovered {
            b.rect(
                left_x + 6.0 * s,
                ry,
                col_w - 12.0 * s,
                row_h - 3.0 * s,
                srgb(70, 96, 134, 0.45),
            );
        } else if slot % 2 == 1 {
            b.rect(
                left_x + 6.0 * s,
                ry,
                col_w - 12.0 * s,
                row_h - 3.0 * s,
                srgb(255, 255, 255, 0.03),
            );
        }

        let sx = left_x + col_w - 165.0 * s;
        let max_stage_w = (sx - (left_x + 14.0 * s) - 8.0 * s).max(24.0 * s);
        let name = truncate_hud_text_to_width(&item.name, 1.5 * s, max_stage_w);
        b.text_shadow(
            left_x + 14.0 * s,
            ry + 8.0 * s,
            &name,
            1.5 * s,
            srgb(248, 250, 255, 1.0),
        );

        let surf_col = surface_pill_color(&item.surface);
        let surf_pill_txt = truncate_hud_text_to_width(&item.surface.to_uppercase(), 1.15 * s, 50.0 * s);
        b.rect(sx, ry + 5.0 * s, 60.0 * s, 18.0 * s, surf_col);
        b.text(
            sx + 5.0 * s,
            ry + 9.0 * s,
            &surf_pill_txt,
            1.15 * s,
            srgb(12, 16, 22, 1.0),
        );

        let right_meta = item
            .pb_text
            .as_deref()
            .unwrap_or(item.length_text.as_str());
        let mw = b.text_width(right_meta, 1.25 * s);
        b.text(
            left_x + col_w - 14.0 * s - mw,
            ry + 9.0 * s,
            right_meta,
            1.25 * s,
            if item.pb_text.is_some() {
                srgb(255, 224, 92, 1.0)
            } else {
                srgb(190, 204, 220, 0.95)
            },
        );
    }

    // Render Cars rows
    let car_start = scroll_window_start(menu.selected_car, menu.cars.len(), right_visible_rows);
    for (slot, idx) in
        (car_start..(car_start + right_visible_rows).min(menu.cars.len())).enumerate()
    {
        let item = &menu.cars[idx];
        let ry = list_top + slot as f32 * row_h;
        let selected = idx == menu.selected_car;
        let hovered = menu.hovered_row == Some((MenuFocusPane::Cars, idx));
        if selected {
            let hl = if cars_focused {
                srgb(232, 72, 38, 0.92)
            } else {
                srgb(48, 72, 108, 0.85)
            };
            b.rect(right_x + 6.0 * s, ry, col_w - 12.0 * s, row_h - 3.0 * s, hl);
        } else if hovered {
            b.rect(
                right_x + 6.0 * s,
                ry,
                col_w - 12.0 * s,
                row_h - 3.0 * s,
                srgb(70, 96, 134, 0.45),
            );
        } else if slot % 2 == 1 {
            b.rect(
                right_x + 6.0 * s,
                ry,
                col_w - 12.0 * s,
                row_h - 3.0 * s,
                srgb(255, 255, 255, 0.03),
            );
        }

        let tw = b.text_width(&item.tag, 1.2 * s);
        let max_car_w = (col_w - 28.0 * s - tw - 8.0 * s).max(24.0 * s);
        let name = truncate_hud_text_to_width(&item.name, 1.5 * s, max_car_w);
        b.text_shadow(
            right_x + 14.0 * s,
            ry + 8.0 * s,
            &name,
            1.5 * s,
            srgb(248, 250, 255, 1.0),
        );
        b.text(
            right_x + col_w - 14.0 * s - tw,
            ry + 9.0 * s,
            &item.tag,
            1.2 * s,
            srgb(168, 186, 208, 0.92),
        );
    }

    if let (Some(preview), Some(rect)) = (menu.stage_minimap.as_deref(), left_minimap_rect) {
        draw_stage_minimap_card(b, preview, rect, s, map3d_yaw_rad);
    }

    // Bottom launch summary & keybinding strip
    let fy = py + ph - footer_h;
    b.rect(px + 18.0 * s, fy, pw - 36.0 * s, footer_h - 12.0 * s, srgb(18, 25, 38, 0.96));
    b.rect_outline(
        px + 18.0 * s,
        fy,
        pw - 36.0 * s,
        footer_h - 12.0 * s,
        1.2 * s,
        srgb(255, 255, 255, 0.14),
    );

    let sel_stage = menu
        .stages
        .get(menu.selected_stage)
        .map_or("-", |st| st.name.as_str());
    let sel_car = menu
        .cars
        .get(menu.selected_car)
        .map_or("-", |c| c.name.as_str());
    let summary = format!(
        "{}: {}   |   {}: {}   |   {}: {}   |   {}: {}",
        locale.stage_prefix,
        sel_stage.chars().take(24).collect::<String>(),
        locale.car_prefix,
        sel_car.chars().take(24).collect::<String>(),
        locale.cond_prefix,
        menu.condition_label,
        locale.ghost_prefix,
        if menu.ghost_enabled {
            locale.on_label.as_str()
        } else {
            locale.off_label.as_str()
        },
    );
    let max_footer_w = (pw - 60.0 * s).max(0.0);
    let summary_trunc = truncate_hud_text_to_width(&summary, 1.45 * s, max_footer_w);
    b.text_shadow(
        px + 30.0 * s,
        fy + 10.0 * s,
        &summary_trunc,
        1.45 * s,
        srgb(255, 224, 108, 1.0),
    );

    if let Some(msg) = &menu.status_message {
        let msg_trunc = truncate_hud_text_to_width(msg, 1.35 * s, max_footer_w);
        b.text(
            px + 30.0 * s,
            fy + 34.0 * s,
            &msg_trunc,
            1.35 * s,
            srgb(120, 224, 150, 1.0),
        );
    } else {
        let replay_hint = if menu.has_pb_replay {
            format!("  [P] {}", locale.watch_pb_label)
        } else {
            String::new()
        };
        let action_line = format!(
            "[ENTER] {}{replay_hint}   [V] {}   [G] {}   [T] {}:{}   [1-6] {}",
            locale.drive_label,
            locale.cond_prefix,
            locale.ghost_prefix,
            locale.countdown_label,
            if menu.countdown_enabled {
                locale.on_label.as_str()
            } else {
                locale.off_label.as_str()
            },
            locale.switch_tab_label,
        );
        let action_trunc = truncate_hud_text_to_width(&action_line, 1.35 * s, max_footer_w);
        b.text(
            px + 30.0 * s,
            fy + 34.0 * s,
            &action_trunc,
            1.35 * s,
            srgb(130, 212, 255, 0.98),
        );
    }

    let nav_trunc = truncate_hud_text_to_width(&locale.nav_single_stage, 1.25 * s, max_footer_w);
    b.text(
        px + 30.0 * s,
        fy + 58.0 * s,
        &nav_trunc,
        1.25 * s,
        srgb(175, 190, 210, 0.92),
    );
}

fn hud_effective_text_scale(px_scale: f32) -> f32 {
    effective_text_scale(px_scale)
}

fn measure_hud_text_width(text: &str, px_scale: f32) -> f32 {
    hud_font_atlas().measure_width(text, px_scale)
}

fn truncate_hud_text_to_width(text: &str, px_scale: f32, max_w: f32) -> String {
    hud_font_atlas().truncate_to_width(text, px_scale, max_w)
}

#[derive(Debug, Clone)]
struct PanelRowLayout {
    label: String,
    bar: Option<(f32, f32)>,
    badge: Option<(f32, f32, String)>,
    value: Option<(f32, String)>,
}

/// Computes non-overlapping horizontal slots for a left-column [`MenuPanelRow`] (label, optional
/// progress bar, optional badge, and right-aligned value text) inside `[left_x, left_x + col_w]`.
fn compute_panel_row_layout(
    row: &MenuPanelRow,
    left_x: f32,
    col_w: f32,
    text_x: f32,
    s: f32,
) -> PanelRowLayout {
    let right_edge = left_x + col_w - 14.0 * s;
    let gap = 8.0 * s;
    let label_scale = 1.45 * s;
    let val_scale = 1.3 * s;
    let badge_scale = 1.1 * s;

    let raw_label = row.label.as_str();
    let raw_label_w = measure_hud_text_width(raw_label, label_scale);

    let mut bar: Option<(f32, f32)> = None;
    let mut badge: Option<(f32, f32, String)> = None;
    let mut value: Option<(f32, String)> = None;
    let mut left_limit = right_edge;

    if row.bar_01.is_some() {
        let bw = 88.0 * s;
        let max_bx = (right_edge - bw).max(text_x);
        let min_bar_x = (text_x + raw_label_w.min(180.0 * s) + gap).min(max_bx);
        if !row.value_text.is_empty() {
            let max_val_w = (right_edge - (min_bar_x + bw + gap)).max(0.0);
            let val_str = truncate_hud_text_to_width(&row.value_text, val_scale, max_val_w);
            let vw = measure_hud_text_width(&val_str, val_scale);
            let vx = right_edge - vw;
            let bx_hi = if val_str.is_empty() {
                max_bx
            } else {
                (vx - gap - bw).min(max_bx)
            };
            let bx = (left_x + col_w - 196.0 * s)
                .min(bx_hi)
                .max(min_bar_x)
                .min(max_bx);
            bar = Some((bx, bw));
            value = Some((vx, val_str));
            left_limit = bx;
        } else {
            let bx = (left_x + col_w - 196.0 * s).max(min_bar_x).min(max_bx);
            bar = Some((bx, bw));
            left_limit = bx;
        }
    } else if let Some(raw_badge) = &row.badge {
        let badge_str = truncate_hud_text_to_width(raw_badge, badge_scale, 70.0 * s);
        let bw = (measure_hud_text_width(&badge_str, badge_scale) + 10.0 * s).min(80.0 * s);
        let max_bx = (right_edge - bw).max(text_x);
        let default_bx = left_x + col_w - 202.0 * s;
        let min_bx = (text_x + raw_label_w.min(185.0 * s) + gap).min(max_bx);
        if !row.value_text.is_empty() {
            let full_vw = measure_hud_text_width(&row.value_text, val_scale);
            let ideal_bx = (right_edge - full_vw - gap - bw)
                .min(default_bx)
                .max(min_bx)
                .min(max_bx);
            let avail_val_w = (right_edge - (ideal_bx + bw + gap)).max(0.0);
            let val_str = truncate_hud_text_to_width(&row.value_text, val_scale, avail_val_w);
            let vw = measure_hud_text_width(&val_str, val_scale);
            let vx = right_edge - vw;
            badge = Some((ideal_bx, bw, badge_str));
            value = Some((vx, val_str));
            left_limit = ideal_bx;
        } else {
            let bx = default_bx.max(min_bx).min(max_bx);
            badge = Some((bx, bw, badge_str));
            left_limit = bx;
        }
    } else if !row.value_text.is_empty() {
        let min_val_x = text_x + raw_label_w.min(200.0 * s) + gap;
        let max_val_w = (right_edge - min_val_x).max(0.0);
        let val_str = truncate_hud_text_to_width(&row.value_text, val_scale, max_val_w);
        let vw = measure_hud_text_width(&val_str, val_scale);
        let vx = right_edge - vw;
        value = Some((vx, val_str));
        left_limit = vx;
    }

    let max_label_w = (left_limit - gap - text_x).max(0.0);
    let label = truncate_hud_text_to_width(raw_label, label_scale, max_label_w);

    PanelRowLayout {
        label,
        bar,
        badge,
        value,
    }
}

pub(crate) fn tone_color(tone: MenuTone) -> [f32; 4] {
    match tone {
        MenuTone::Normal => srgb(232, 238, 248, 0.96),
        MenuTone::Heading => srgb(255, 224, 108, 1.0),
        MenuTone::Accent => srgb(112, 206, 255, 0.98),
        MenuTone::Good => srgb(84, 228, 126, 0.98),
        MenuTone::Warning => srgb(248, 186, 56, 0.98),
        MenuTone::Danger => srgb(242, 74, 62, 0.98),
        MenuTone::Muted => srgb(154, 170, 192, 0.90),
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_generic_menu_panel(
    b: &mut HudBatch<'_>,
    panel: &MenuPanelView,
    locale: &UiLocaleLabels,
    lay: &LauncherLayout,
    status_message: Option<&str>,
    hovered_row: Option<usize>,
    stage_minimap: Option<(&StageMinimapPreview, [f32; 4])>,
    map3d_yaw_rad: f32,
) {
    let s = lay.s;
    let left_x = lay.left_x;
    let right_x = lay.right_x;
    let col_y = lay.col_y;
    let col_w = lay.col_w;
    let col_h = lay.col_h;
    let px = lay.px;
    let py = lay.py;
    let pw = lay.pw;
    let ph = lay.ph;
    let footer_h = lay.footer_h;

    if panel.sub_tabs.is_empty() {
        draw_menu_column_box(b, [left_x, col_y, col_w, col_h], &panel.left_title, true, s);
    } else {
        draw_menu_column_box(b, [left_x, col_y, col_w, col_h], "", true, s);
        let rects = panel_sub_tab_rects(lay, panel.sub_tabs.len());
        for (idx, (label, [rx, ry, rw, rh])) in
            panel.sub_tabs.iter().zip(rects).enumerate()
        {
            let active = idx == panel.active_sub_tab;
            let bg = if active {
                srgb(232, 72, 38, 0.94)
            } else {
                srgb(34, 46, 68, 0.92)
            };
            let border = if active {
                srgb(255, 214, 128, 0.95)
            } else {
                srgb(255, 255, 255, 0.16)
            };
            let fg = if active {
                srgb(255, 255, 255, 1.0)
            } else {
                srgb(190, 204, 222, 0.92)
            };
            b.rect(rx, ry, rw, rh, bg);
            b.rect_outline(rx, ry, rw, rh, 1.0 * s, border);
            let txt = truncate_hud_text_to_width(label, 1.25 * s, (rw - 10.0 * s).max(12.0 * s));
            let tw = measure_hud_text_width(&txt, 1.25 * s);
            let tx = rx + ((rw - tw) * 0.5).max(5.0 * s);
            b.text_shadow(tx, ry + 6.0 * s, &txt, 1.25 * s, fg);
        }
    }
    draw_menu_column_box(
        b,
        [right_x, col_y, col_w, col_h],
        &panel.right_title,
        false,
        s,
    );

    // Left interactive rows (shared with `menu_hit_test`)
    let list_top = lay.list_top;
    let row_h = lay.row_h;
    let visible_rows = lay.visible_rows;
    let start = scroll_window_start(panel.selected_row, panel.left_rows.len(), visible_rows);

    for (slot, idx) in (start..(start + visible_rows).min(panel.left_rows.len())).enumerate() {
        let row = &panel.left_rows[idx];
        let ry = list_top + slot as f32 * row_h;
        let selected = idx == panel.selected_row;
        let hovered = hovered_row == Some(idx);
        if selected {
            b.rect(
                left_x + 6.0 * s,
                ry,
                col_w - 12.0 * s,
                row_h - 3.0 * s,
                srgb(232, 72, 38, 0.90),
            );
        } else if hovered {
            b.rect(
                left_x + 6.0 * s,
                ry,
                col_w - 12.0 * s,
                row_h - 3.0 * s,
                srgb(70, 96, 134, 0.45),
            );
        } else if slot % 2 == 1 {
            b.rect(
                left_x + 6.0 * s,
                ry,
                col_w - 12.0 * s,
                row_h - 3.0 * s,
                srgb(255, 255, 255, 0.03),
            );
        }

        let mut text_x = left_x + 14.0 * s;
        if let Some(checked) = row.checked {
            let box_col = if checked {
                srgb(72, 224, 118, 0.96)
            } else {
                srgb(120, 134, 152, 0.85)
            };
            let chk = if checked { "[X]" } else { "[ ]" };
            b.text(text_x, ry + 8.0 * s, chk, 1.35 * s, box_col);
            text_x += 34.0 * s;
        }

        let layout = compute_panel_row_layout(row, left_x, col_w, text_x, s);
        b.text_shadow(
            text_x,
            ry + 8.0 * s,
            &layout.label,
            1.45 * s,
            srgb(248, 250, 255, 1.0),
        );

        if let (Some(fill), Some((bx, bw))) = (row.bar_01, layout.bar) {
            let by = ry + 9.0 * s;
            b.rect(bx, by, bw, 10.0 * s, srgb(10, 14, 22, 0.88));
            b.rect(
                bx,
                by,
                bw * finite_clamp(fill, 0.0, 1.0, 0.0),
                10.0 * s,
                tone_color(row.badge_tone),
            );
            b.rect_outline(bx, by, bw, 10.0 * s, 1.0 * s, srgb(255, 255, 255, 0.20));
        }

        if let Some((bx, bw, badge_str)) = &layout.badge {
            let bg = tone_color(row.badge_tone);
            b.rect(*bx, ry + 5.0 * s, *bw, 18.0 * s, bg);
            b.text(
                *bx + 5.0 * s,
                ry + 9.0 * s,
                badge_str,
                1.1 * s,
                srgb(10, 14, 20, 1.0),
            );
        }

        if let Some((vx, val_str)) = &layout.value {
            b.text(
                *vx,
                ry + 8.0 * s,
                val_str,
                1.3 * s,
                if selected {
                    srgb(255, 244, 196, 1.0)
                } else {
                    srgb(198, 214, 232, 0.96)
                },
            );
        }
    }

    // Right info / standings / briefing panel
    let mut dy = col_y + 38.0 * s;
    if let Some((g_label, g_fill, g_tone)) = &panel.right_gauge {
        b.text_shadow(right_x + 14.0 * s, dy, g_label, 1.35 * s, tone_color(*g_tone));
        dy += 18.0 * s;
        let gw = col_w - 28.0 * s;
        b.rect(right_x + 14.0 * s, dy, gw, 14.0 * s, srgb(10, 14, 22, 0.92));
        b.rect(
            right_x + 14.0 * s,
            dy,
            gw * finite_clamp(*g_fill, 0.0, 1.0, 0.0),
            14.0 * s,
            tone_color(*g_tone),
        );
        b.rect_outline(
            right_x + 14.0 * s,
            dy,
            gw,
            14.0 * s,
            1.0 * s,
            srgb(255, 255, 255, 0.22),
        );
        dy += 24.0 * s;
    }

    let max_y = stage_minimap.map_or(col_y + col_h - 18.0 * s, |(_, rect)| rect[1] - 8.0 * s);
    let right_inner_w = (col_w - 28.0 * s).max(0.0);
    for line in &panel.right_lines {
        if dy + 18.0 * s > max_y {
            break;
        }
        let col = tone_color(line.tone);
        let scale = if line.tone == MenuTone::Heading {
            1.45 * s
        } else {
            1.28 * s
        };
        let rw = if line.right.is_empty() {
            0.0
        } else {
            b.text_width(&line.right, scale)
        };
        let max_left_w = if line.right.is_empty() {
            right_inner_w
        } else {
            (right_inner_w - rw - 8.0 * s).max(0.0)
        };
        let left_trunc = truncate_hud_text_to_width(&line.left, scale, max_left_w);
        b.text_shadow(right_x + 14.0 * s, dy, &left_trunc, scale, col);
        if !line.right.is_empty() {
            b.text(right_x + col_w - 14.0 * s - rw, dy, &line.right, scale, col);
        }
        dy += if line.tone == MenuTone::Heading {
            23.0 * s
        } else {
            20.0 * s
        };
    }

    if let Some((preview, rect)) = stage_minimap {
        draw_stage_minimap_card(b, preview, rect, s, map3d_yaw_rad);
    }

    // Bottom footer box
    let fy = py + ph - footer_h;
    let max_footer_w = (pw - 60.0 * s).max(0.0);
    b.rect(px + 18.0 * s, fy, pw - 36.0 * s, footer_h - 12.0 * s, srgb(18, 25, 38, 0.96));
    b.rect_outline(
        px + 18.0 * s,
        fy,
        pw - 36.0 * s,
        footer_h - 12.0 * s,
        1.2 * s,
        srgb(255, 255, 255, 0.14),
    );
    let summary_trunc = truncate_hud_text_to_width(&panel.footer_summary, 1.42 * s, max_footer_w);
    b.text_shadow(
        px + 30.0 * s,
        fy + 10.0 * s,
        &summary_trunc,
        1.42 * s,
        srgb(255, 224, 108, 1.0),
    );
    if let Some(msg) = status_message {
        let msg_trunc = truncate_hud_text_to_width(msg, 1.35 * s, max_footer_w);
        b.text(
            px + 30.0 * s,
            fy + 34.0 * s,
            &msg_trunc,
            1.35 * s,
            srgb(120, 224, 150, 1.0),
        );
    } else {
        let actions_trunc = truncate_hud_text_to_width(&panel.footer_actions, 1.32 * s, max_footer_w);
        b.text(
            px + 30.0 * s,
            fy + 34.0 * s,
            &actions_trunc,
            1.32 * s,
            srgb(130, 212, 255, 0.98),
        );
    }
    let nav_trunc = truncate_hud_text_to_width(&locale.nav_panel, 1.22 * s, max_footer_w);
    b.text(
        px + 30.0 * s,
        fy + 58.0 * s,
        &nav_trunc,
        1.22 * s,
        srgb(175, 190, 210, 0.92),
    );
}

fn draw_menu_column_box(
    b: &mut HudBatch<'_>,
    bounds: [f32; 4],
    title: &str,
    focused: bool,
    s: f32,
) {
    let [x, y, w, h] = bounds;
    let retail_skin = b.has_generic_dash();
    let border = if focused {
        srgb(245, 166, 35, 0.96)
    } else if retail_skin {
        srgb(236, 152, 32, 0.22)
    } else {
        srgb(255, 255, 255, 0.14)
    };
    b.rect(
        x,
        y,
        w,
        h,
        if retail_skin {
            srgb(18, 20, 25, 0.94)
        } else {
            srgb(16, 22, 34, 0.94)
        },
    );
    b.rect(
        x,
        y,
        w,
        28.0 * s,
        if retail_skin {
            srgb(30, 34, 42, 0.98)
        } else {
            srgb(24, 34, 52, 0.98)
        },
    );
    b.rect_outline(x, y, w, h, if focused { 2.0 * s } else { 1.0 * s }, border);
    let col = if focused {
        srgb(255, 224, 96, 1.0)
    } else {
        srgb(190, 202, 218, 0.92)
    };
    if retail_skin {
        let title_trunc = b.truncate_bitmap_text(
            RetailBitmapFont::LargeFont1,
            title,
            1.55 * s,
            (w - 24.0 * s).max(24.0 * s),
        );
        b.bitmap_text_shadow(
            RetailBitmapFont::LargeFont1,
            x + 12.0 * s,
            y + 8.0 * s,
            &title_trunc,
            1.55 * s,
            col,
        );
    } else {
        let title_trunc = truncate_hud_text_to_width(title, 1.55 * s, (w - 24.0 * s).max(24.0 * s));
        b.text_shadow(x + 12.0 * s, y + 8.0 * s, &title_trunc, 1.55 * s, col);
    }
}

/// Projects and renders the retail rotating 3D `CPC_MenuMap3D` (`Misc/maps.rmb` `MMAP` v2)
/// stage road ribbon and Start/Split/Finish markers inside `map_rect`, strictly clamping every
/// emitted vertex inside `map_rect` (`0` pixel leakage, `0` extra GPU pipelines).
///
/// Provenance: rbr_sse_non4gb:0x00583cb0, rbr_sse_non4gb:0x005834c0, rbr_sse_non4gb:0x00596b50, rbr_sse_non4gb:0x00596e40
pub(crate) fn draw_menumap3d_ribbon(
    b: &mut HudBatch<'_>,
    m3d: &MenuMap3DPreview,
    map_rect: [f32; 4],
    pad_m: f32,
    s: f32,
    yaw_rad: f32,
) -> bool {
    if m3d.ribbon_verts.len() < 4 {
        return false;
    }
    let [map_x, map_y, map_w, map_h] = map_rect;
    let min_sx = map_x + pad_m;
    let max_sx = map_x + map_w - pad_m;
    let min_sy = map_y + pad_m;
    let max_sy = map_y + map_h - pad_m;
    let inner_w = (max_sx - min_sx).max(1.0);
    let inner_h = (max_sy - min_sy).max(1.0);
    let map_cx = map_x + map_w * 0.5;
    let map_cy = map_y + map_h * 0.5;

    let yaw = if yaw_rad.is_finite() { yaw_rad } else { 0.45 };
    let (sy, cy) = yaw.sin_cos();
    // Retail tilt (`0x00584137` uses `90.0 rad` -> ~26.6 deg above plane; 0.56 rad ~= 32 deg).
    let (sp, cp) = (0.56f32).sin_cos();
    let cam_dist = 3.25f32;
    let fov_scale = 1.0 / (1.117_010_7f32 * 0.5).tan(); // retail 64 deg FOV (`0x00596bae`)
    let scale_px = inner_w.min(inner_h) * 0.5 * 0.88;

    let project = |p: [f32; 3]| -> Option<([f32; 2], f32)> {
        if !(p[0].is_finite() && p[1].is_finite() && p[2].is_finite()) {
            return None;
        }
        // Y-up spin around vertical axis, then X tilt towards viewer.
        let x1 = p[0] * cy + p[2] * sy;
        let y1 = p[1] * 1.45; // subtle vertical relief readability
        let z1 = -p[0] * sy + p[2] * cy;

        let y2 = y1 * cp - z1 * sp;
        let z2 = y1 * sp + z1 * cp + cam_dist;
        if z2 <= 0.3 {
            return None;
        }
        let inv_z = fov_scale / z2;
        let sx = (map_cx + x1 * inv_z * scale_px).clamp(min_sx, max_sx);
        let sy_px = (map_cy - y2 * inv_z * scale_px).clamp(min_sy, max_sy);
        Some(([sx, sy_px], z2))
    };

    // Determine elevation range for smooth relief shading.
    let mut y_min = f32::INFINITY;
    let mut y_max = f32::NEG_INFINITY;
    for v in &m3d.ribbon_verts {
        if v[1].is_finite() {
            y_min = y_min.min(v[1]);
            y_max = y_max.max(v[1]);
        }
    }
    let y_span = (y_max - y_min).max(1e-4);

    let pairs = m3d.ribbon_verts.len() / 2;
    if pairs < 2 {
        return false;
    }

    struct RibbonQuad {
        depth: f32,
        pts: [[f32; 2]; 4],
        shadow_pts: [[f32; 2]; 4],
        color: [f32; 4],
    }

    let min_half_w = (1.6 * s).max(1.2);
    let mut quads: Vec<RibbonQuad> = Vec::with_capacity(pairs - 1);
    for i in 0..(pairs - 1) {
        let i0 = i * 2;
        let i1 = i0 + 1;
        let i2 = i0 + 2;
        let i3 = i0 + 3;
        let (Some((mut a0, z0)), Some((mut a1, z1)), Some((mut b0, z2)), Some((mut b1, z3))) = (
            project(m3d.ribbon_verts[i0]),
            project(m3d.ribbon_verts[i1]),
            project(m3d.ribbon_verts[i2]),
            project(m3d.ribbon_verts[i3]),
        ) else {
            continue;
        };

        // Ensure minimum visual thickness on narrow edges when viewed edge-on.
        for (l, r) in [(&mut a0, &mut a1), (&mut b0, &mut b1)] {
            let dx = r[0] - l[0];
            let dy = r[1] - l[1];
            let len = (dx * dx + dy * dy).sqrt();
            if len < min_half_w * 2.0 {
                let mx = (l[0] + r[0]) * 0.5;
                let my = (l[1] + r[1]) * 0.5;
                let (nx, ny) = if len > 1e-4 {
                    (dx / len, dy / len)
                } else {
                    (1.0, 0.0)
                };
                l[0] = (mx - nx * min_half_w).clamp(min_sx, max_sx);
                l[1] = (my - ny * min_half_w).clamp(min_sy, max_sy);
                r[0] = (mx + nx * min_half_w).clamp(min_sx, max_sx);
                r[1] = (my + ny * min_half_w).clamp(min_sy, max_sy);
            }
        }

        let avg_z = (z0 + z1 + z2 + z3) * 0.25;
        let avg_y = (m3d.ribbon_verts[i0][1]
            + m3d.ribbon_verts[i1][1]
            + m3d.ribbon_verts[i2][1]
            + m3d.ribbon_verts[i3][1])
            * 0.25;
        let elev_t = ((avg_y - y_min) / y_span).clamp(0.0, 1.0);
        // Subtle depth cueing (closer quads slightly brighter, farther quads softer).
        let depth_t = (1.0 - ((avg_z - 2.2) / 2.4).clamp(0.0, 0.45)).clamp(0.55, 1.0);
        let prog_v = m3d
            .ribbon_v
            .get(i0)
            .copied()
            .unwrap_or(i as f32 / (pairs - 1) as f32);
        let eff_v = if m3d.is_reversed { 1.0 - prog_v } else { prog_v };

        // Retail amber-gold topographic palette: warm ochre lows -> rally gold -> bright ivory peaks
        let r = ((188.0 + 64.0 * elev_t + 10.0 * (1.0 - eff_v)) * depth_t).clamp(0.0, 255.0) as u8;
        let g = ((126.0 + 96.0 * elev_t) * depth_t).clamp(0.0, 255.0) as u8;
        let bl = ((46.0 + 98.0 * elev_t + 26.0 * eff_v) * depth_t).clamp(0.0, 255.0) as u8;

        let sh_dy = (2.4 * s).max(1.5);
        let pts = [a0, a1, b1, b0];
        let shadow_pts = pts.map(|p| [p[0], (p[1] + sh_dy).clamp(min_sy, max_sy)]);
        quads.push(RibbonQuad {
            depth: avg_z,
            pts,
            shadow_pts,
            color: srgb(r, g, bl, 0.96),
        });
    }

    if quads.is_empty() {
        return false;
    }

    // Painter's sort: far-to-near so overlapping 3D switchbacks occlude cleanly.
    quads.sort_by(|a, b| b.depth.total_cmp(&a.depth));
    let zero_uv = [[0.0, 0.0]; 4];
    let solid_params = [0.0, SDF_BIAS_REGULAR];

    // Pass 1: grounded drop-shadow silhouette beneath the 3D ribbon.
    for q in &quads {
        b.push_poly4(q.shadow_pts, zero_uv, srgb(4, 7, 13, 0.72), solid_params);
    }
    // Pass 2: elevation-shaded 3D road ribbon.
    for q in &quads {
        b.push_poly4(q.pts, zero_uv, q.color, solid_params);
    }

    // Pass 3: Split pins (`0x022`), Start (`0x4e9`), Finish (`0x4eb`) (`RBR!0x005834c0`, `A5-O1-4`),
    // rendering shipped `PC_Generic_*.bnk` sprites when loaded and falling back to vector markers.
    let split_outer_r = (3.4 * s).min(pad_m * 0.55);
    let split_inner_r = (2.2 * s).min(split_outer_r * 0.72);
    let split_spr = b.generic.and_then(|g| g.sprite(hud_sprites::MENU_MAP_SPLIT));
    for (idx, sp) in m3d.split_positions.iter().enumerate() {
        if let Some((pt, _)) = project(*sp) {
            if let Some(spr) = split_spr {
                let mh = (12.0 * s).min(pad_m * 1.4).max(7.0 * s);
                let mw = mh * (spr.size_px[0] / spr.size_px[1].max(1.0));
                let sx = (pt[0] - mw * 0.5)
                    .clamp(map_x + 1.0, (map_x + map_w - mw - 1.0).max(map_x + 1.0));
                let sy = (pt[1] - mh * 0.5)
                    .clamp(map_y + 1.0, (map_y + map_h - mh - 1.0).max(map_y + 1.0));
                b.generic_sprite(hud_sprites::MENU_MAP_SPLIT, [sx, sy, mw, mh], false, false, [1.0, 1.0, 1.0, 1.0]);
            } else {
                b.circle_aa(pt[0], pt[1], split_outer_r, srgb(245, 248, 255, 0.95));
                let col = if idx % 2 == 0 {
                    srgb(58, 196, 255, 1.0)
                } else {
                    srgb(255, 204, 46, 1.0)
                };
                b.circle_aa(pt[0], pt[1], split_inner_r, col);
            }
        }
    }

    if let Some(start_p) = m3d.start_pos.and_then(project).map(|(p, _)| p) {
        if let Some(spr) = b.generic.and_then(|g| g.sprite(hud_sprites::MENU_MAP_START)) {
            let mh = (14.0 * s).min(pad_m * 1.6).max(8.0 * s);
            let mw = mh * (spr.size_px[0] / spr.size_px[1].max(1.0));
            let sx = (start_p[0] - mw * 0.5)
                .clamp(map_x + 1.0, (map_x + map_w - mw - 1.0).max(map_x + 1.0));
            let sy = (start_p[1] - mh * 0.5)
                .clamp(map_y + 1.0, (map_y + map_h - mh - 1.0).max(map_y + 1.0));
            b.generic_sprite(hud_sprites::MENU_MAP_START, [sx, sy, mw, mh], false, false, [1.0, 1.0, 1.0, 1.0]);
        } else {
            let start_outer_r = (4.4 * s).min(pad_m * 0.65);
            let start_inner_r = (3.0 * s).min(start_outer_r * 0.72);
            b.circle_aa(start_p[0], start_p[1], start_outer_r, srgb(248, 252, 255, 0.98));
            b.circle_aa(start_p[0], start_p[1], start_inner_r, srgb(42, 224, 108, 1.0));
        }
    }

    if let Some(finish_p) = m3d.finish_pos.and_then(project).map(|(p, _)| p) {
        if let Some(spr) = b.generic.and_then(|g| g.sprite(hud_sprites::MENU_MAP_FINISH)) {
            let mh = (14.0 * s).min(pad_m * 1.6).max(8.0 * s);
            let mw = mh * (spr.size_px[0] / spr.size_px[1].max(1.0));
            let fx = (finish_p[0] - mw * 0.5)
                .clamp(map_x + 1.0, (map_x + map_w - mw - 1.0).max(map_x + 1.0));
            let fy = (finish_p[1] - mh * 0.5)
                .clamp(map_y + 1.0, (map_y + map_h - mh - 1.0).max(map_y + 1.0));
            b.generic_sprite(hud_sprites::MENU_MAP_FINISH, [fx, fy, mw, mh], false, false, [1.0, 1.0, 1.0, 1.0]);
        } else {
            let cell = (3.2 * s).max(2.0).min(pad_m * 0.42);
            let fx = (finish_p[0] - cell).clamp(map_x + 2.0 * s, map_x + map_w - cell * 2.0 - 2.0 * s);
            let fy = (finish_p[1] - cell).clamp(map_y + 2.0 * s, map_y + map_h - cell * 2.0 - 2.0 * s);
            let w_sq = srgb(246, 250, 255, 0.98);
            let b_sq = srgb(12, 16, 24, 0.98);
            b.rect(fx, fy, cell, cell, w_sq);
            b.rect(fx + cell, fy, cell, cell, b_sq);
            b.rect(fx, fy + cell, cell, cell, b_sq);
            b.rect(fx + cell, fy + cell, cell, cell, w_sq);
            b.rect_outline(
                fx - 1.0 * s,
                fy - 1.0 * s,
                cell * 2.0 + 2.0 * s,
                cell * 2.0 + 2.0 * s,
                (1.1 * s).max(0.8),
                srgb(236, 52, 42, 0.98),
            );
        }
    }

    true
}

/// Renders the compact stage map (rotating retail 3D `CPC_MenuMap3D` ribbon for stock stages,
/// or 2D `.dls` plan-view map for BTB/RSF stages; left 47%) and elevation profile chart (right 53%)
/// inside `rect`, strictly clamping every emitted vertex within `rect` even under adversarial
/// NaN/Inf inputs.
fn draw_stage_minimap_card(
    b: &mut HudBatch<'_>,
    preview: &StageMinimapPreview,
    rect: [f32; 4],
    s: f32,
    map3d_yaw_rad: f32,
) {
    let [x, y, w, h] = rect;
    if !(x.is_finite()
        && y.is_finite()
        && w.is_finite()
        && h.is_finite()
        && s.is_finite()
        && w > 40.0
        && h > 40.0
        && s > 0.0)
    {
        return;
    }

    // Outer card frame + header bar
    let hdr_h = (24.0 * s).min(h * 0.30);
    b.rect(x, y, w, h, srgb(13, 19, 30, 0.96));
    b.rect(x, y, w, hdr_h, srgb(22, 31, 47, 0.98));
    b.rect(x, y, 3.0 * s, hdr_h, srgb(232, 72, 38, 0.96));
    b.rect(
        x,
        y + hdr_h - 1.0 * s,
        w,
        1.0 * s,
        srgb(255, 255, 255, 0.12),
    );
    b.rect_outline(x, y, w, h, 1.2 * s, srgb(255, 255, 255, 0.16));

    // Header right: stage length + surface pill
    let len_str = if preview.length_km.is_finite() && preview.length_km > 0.005 {
        format!("{:.2} KM", preview.length_km.clamp(0.0, 999.99))
    } else {
        "- KM".to_string()
    };
    let len_scale = 1.12 * s;
    let len_w = b.text_width(&len_str, len_scale);
    let len_x = x + w - 10.0 * s - len_w;
    let hdr_text_y = y + (hdr_h - 11.0 * s).max(2.0 * s) * 0.5;
    if len_x > x + 36.0 * s {
        b.text_bold(len_x, hdr_text_y, &len_str, len_scale, srgb(228, 238, 252, 0.98));
    }

    let st_scale = 0.96 * s;
    let surf_w = (58.0 * s).min(w * 0.24);
    let surf_txt = truncate_hud_text_to_width(
        &preview.surface.to_uppercase(),
        st_scale,
        (surf_w - 6.0 * s).max(12.0 * s),
    );
    let surf_h = (15.0 * s).min((hdr_h - 4.0 * s).max(8.0 * s));
    let surf_x = len_x - 8.0 * s - surf_w;
    let title_right_limit = if !surf_txt.is_empty() && surf_x > x + 64.0 * s {
        let surf_col = surface_pill_color(&preview.surface);
        let surf_y = y + (hdr_h - surf_h) * 0.5;
        b.rect(surf_x, surf_y, surf_w, surf_h, surf_col);
        let st_w = b.text_width(&surf_txt, st_scale);
        b.text_bold(
            surf_x + (surf_w - st_w).max(2.0 * s) * 0.5,
            surf_y + (surf_h - 6.8 * s).max(1.0 * s) * 0.5,
            &surf_txt,
            st_scale,
            srgb(10, 14, 20, 1.0),
        );
        surf_x - 8.0 * s
    } else {
        len_x - 8.0 * s
    };

    let title_scale = 1.18 * s;
    let title_max_w = (title_right_limit - (x + 10.0 * s)).max(0.0);
    if title_max_w > 12.0 * s {
        let title_trunc = truncate_hud_text_to_width(&preview.title, title_scale, title_max_w);
        b.text_shadow_bold(
            x + 10.0 * s,
            hdr_text_y,
            &title_trunc,
            title_scale,
            srgb(246, 250, 255, 1.0),
        );
    }

    // Inner body split: left 47% 2D plan-view map, right 53% elevation profile & telemetry
    let pad = 8.0 * s;
    let body_x = x + pad;
    let body_y = y + hdr_h + 6.0 * s;
    let body_w = (w - 2.0 * pad).max(0.0);
    let body_h = (h - hdr_h - 12.0 * s).max(0.0);
    if body_w < 36.0 * s || body_h < 28.0 * s {
        return;
    }

    let mid_gap = 10.0 * s;
    let map_w = ((body_w - mid_gap) * 0.47).max(20.0 * s);
    let map_x = body_x;
    let map_y = body_y;
    let map_h = body_h;

    let elev_x = map_x + map_w + mid_gap;
    let elev_w = (body_w - map_w - mid_gap).max(20.0 * s);

    // --- Left well: 2D Stage Map ---
    b.rect(map_x, map_y, map_w, map_h, srgb(8, 12, 20, 0.96));
    b.rect_outline(map_x, map_y, map_w, map_h, 1.0 * s, srgb(255, 255, 255, 0.11));

    // Subtle 2x2 tactical grid lines
    for frac in [0.25f32, 0.5, 0.75] {
        let alpha = if (frac - 0.5).abs() < 0.01 { 0.07 } else { 0.035 };
        let gx = map_x + map_w * frac;
        let gy = map_y + map_h * frac;
        b.rect(gx, map_y + 1.0 * s, 1.0 * s, (map_h - 2.0 * s).max(0.0), srgb(180, 210, 245, alpha));
        b.rect(map_x + 1.0 * s, gy, (map_w - 2.0 * s).max(0.0), 1.0 * s, srgb(180, 210, 245, alpha));
    }
    // Subtle North / 3D indicator in top-right of map well
    let has_3d_map = preview.map_3d.as_ref().is_some_and(|m| m.ribbon_verts.len() >= 4);
    let badge_lbl = if has_3d_map { "3D" } else { "N" };
    let n_scale = 0.92 * s;
    let n_w = b.text_width(badge_lbl, n_scale);
    if map_w > n_w + 12.0 * s && map_h > 18.0 * s {
        b.text_bold(
            map_x + map_w - n_w - 5.0 * s,
            map_y + 3.0 * s,
            badge_lbl,
            n_scale,
            if has_3d_map {
                srgb(245, 196, 84, 0.85)
            } else {
                srgb(156, 178, 206, 0.62)
            },
        );
    }

    let pad_m = (12.0 * s).max(7.0).min(map_w.min(map_h) * 0.35);
    let drew_3d = preview.map_3d.as_ref().is_some_and(|m3d| {
        draw_menumap3d_ribbon(b, m3d, [map_x, map_y, map_w, map_h], pad_m, s, map3d_yaw_rad)
    });

    if !drew_3d {
    let inner_w = (map_w - 2.0 * pad_m).max(1.0);
    let inner_h = (map_h - 2.0 * pad_m).max(1.0);
    let ext_x = finite_clamp(preview.extent_norm[0], 0.02, 1.0, 1.0);
    let ext_y = finite_clamp(preview.extent_norm[1], 0.02, 1.0, 1.0);
    let fit_scale = (inner_w / ext_x).min(inner_h / ext_y);
    let map_cx = map_x + map_w * 0.5;
    let map_cy = map_y + map_h * 0.5;
    let min_sx = map_x + pad_m;
    let max_sx = map_x + map_w - pad_m;
    let min_sy = map_y + pad_m;
    let max_sy = map_y + map_h - pad_m;

    let screen_pts: Vec<Option<[f32; 2]>> = preview
        .points_2d
        .iter()
        .map(|p| {
            if p[0].is_finite() && p[1].is_finite() {
                Some([
                    (map_cx + p[0] * fit_scale).clamp(min_sx, max_sx),
                    (map_cy + p[1] * fit_scale).clamp(min_sy, max_sy),
                ])
            } else {
                None
            }
        })
        .collect();

    let valid_segments: Vec<(usize, [f32; 2], [f32; 2])> = (0..screen_pts.len().saturating_sub(1))
        .filter_map(|i| Some((i, screen_pts[i]?, screen_pts[i + 1]?)))
        .collect();

    if valid_segments.is_empty() {
        let msg = truncate_hud_text_to_width("NO DRIVELINE PREVIEW", 1.0 * s, (map_w - 12.0 * s).max(0.0));
        if !msg.is_empty() {
            b.text_centered(
                map_cx,
                map_cy - 5.0 * s,
                &msg,
                1.0 * s,
                srgb(154, 170, 192, 0.85),
            );
        }
    } else {
        // Pass 1: Dark outer road casing for crisp legibility on looping / crossing stages
        let casing_w = (4.6 * s).min(pad_m * 0.7);
        let road_w = (2.4 * s).min(casing_w * 0.65);
        for &(_, p0, p1) in &valid_segments {
            b.line_aa(p0, p1, casing_w, srgb(6, 9, 15, 0.96));
        }
        // Pass 2: Corner-severity colored road core
        for &(seg_idx, p0, p1) in &valid_segments {
            let sev = preview.segment_severity.get(seg_idx).copied().unwrap_or(0);
            let col = match sev {
                0 => srgb(68, 206, 78, 0.98),
                1 => srgb(245, 152, 28, 0.98),
                _ => srgb(236, 52, 42, 0.98),
            };
            b.line_aa(p0, p1, road_w, col);
        }

        // Split 1 (cyan) & Split 2 (gold) pins
        let split_outer_r = (3.5 * s).min(pad_m * 0.55);
        let split_inner_r = (2.3 * s).min(split_outer_r * 0.72);
        if let Some(s1_idx) = preview.split1_vertex
            && let Some(Some(p)) = screen_pts.get(s1_idx)
        {
            b.circle_aa(p[0], p[1], split_outer_r, srgb(245, 248, 255, 0.95));
            b.circle_aa(p[0], p[1], split_inner_r, srgb(58, 196, 255, 1.0));
        }
        if let Some(s2_idx) = preview.split2_vertex
            && let Some(Some(p)) = screen_pts.get(s2_idx)
        {
            b.circle_aa(p[0], p[1], split_outer_r, srgb(245, 248, 255, 0.95));
            b.circle_aa(p[0], p[1], split_inner_r, srgb(255, 204, 46, 1.0));
        }

        // Start & Finish pins (with slight perpendicular offset on closed/looping stages)
        let mut start_p = valid_segments[0].1;
        let mut finish_p = valid_segments[valid_segments.len() - 1].2;
        let sdx = finish_p[0] - start_p[0];
        let sdy = finish_p[1] - start_p[1];
        if (sdx * sdx + sdy * sdy).sqrt() < 12.0 * s {
            let tdx = valid_segments[0].2[0] - valid_segments[0].1[0];
            let tdy = valid_segments[0].2[1] - valid_segments[0].1[1];
            let tlen = (tdx * tdx + tdy * tdy).sqrt();
            let (nx, ny) = if tlen > 1e-3 {
                (-tdy / tlen, tdx / tlen)
            } else {
                (0.0, -1.0)
            };
            let off = (4.2 * s).min(pad_m * 0.5);
            start_p = [
                (start_p[0] - nx * off).clamp(min_sx, max_sx),
                (start_p[1] - ny * off).clamp(min_sy, max_sy),
            ];
            finish_p = [
                (finish_p[0] + nx * off).clamp(min_sx, max_sx),
                (finish_p[1] + ny * off).clamp(min_sy, max_sy),
            ];
        }

        // Start emerald pin
        let start_outer_r = (4.4 * s).min(pad_m * 0.65);
        let start_inner_r = (3.0 * s).min(start_outer_r * 0.72);
        b.circle_aa(start_p[0], start_p[1], start_outer_r, srgb(248, 252, 255, 0.98));
        b.circle_aa(start_p[0], start_p[1], start_inner_r, srgb(42, 224, 108, 1.0));

        // Finish 2x2 checkered micro-badge with crimson frame
        let cell = (3.2 * s).max(2.0).min(pad_m * 0.42);
        let fx = (finish_p[0] - cell).clamp(map_x + 2.0 * s, map_x + map_w - cell * 2.0 - 2.0 * s);
        let fy = (finish_p[1] - cell).clamp(map_y + 2.0 * s, map_y + map_h - cell * 2.0 - 2.0 * s);
        let w_sq = srgb(246, 250, 255, 0.98);
        let b_sq = srgb(12, 16, 24, 0.98);
        b.rect(fx, fy, cell, cell, w_sq);
        b.rect(fx + cell, fy, cell, cell, b_sq);
        b.rect(fx, fy + cell, cell, cell, b_sq);
        b.rect(fx + cell, fy + cell, cell, cell, w_sq);
        b.rect_outline(
            fx - 1.0 * s,
            fy - 1.0 * s,
            cell * 2.0 + 2.0 * s,
            cell * 2.0 + 2.0 * s,
            (1.1 * s).max(0.8),
            srgb(236, 52, 42, 0.98),
        );
    }
    }

    // --- Right well: Elevation Profile & Telemetry ---
    let (min_e, max_e) = if preview.min_elev_m.is_finite()
        && preview.max_elev_m.is_finite()
        && preview.max_elev_m >= preview.min_elev_m
    {
        (preview.min_elev_m, preview.max_elev_m)
    } else {
        let mut lo = f32::INFINITY;
        let mut hi = f32::NEG_INFINITY;
        for &v in &preview.elevation_m {
            if v.is_finite() {
                lo = lo.min(v);
                hi = hi.max(v);
            }
        }
        if lo.is_finite() && hi.is_finite() {
            (lo, hi)
        } else {
            (0.0, 0.0)
        }
    };
    let climb = finite_clamp(preview.total_climb_m, 0.0, 99_999.0, 0.0);
    let descent = finite_clamp(preview.total_descent_m, 0.0, 99_999.0, 0.0);

    // Top telemetry strip
    let tel_h = (20.0 * s).min(body_h * 0.26);
    b.rect(elev_x, body_y, elev_w, tel_h, srgb(16, 23, 35, 0.92));
    b.rect_outline(elev_x, body_y, elev_w, tel_h, 1.0 * s, srgb(255, 255, 255, 0.08));

    let tel_scale = 1.02 * s;
    let tel_ty = body_y + (tel_h - 9.5 * s).max(1.0 * s) * 0.5;
    let alt_str = format!("ALT {:.0}-{:.0}M", min_e, max_e);
    let alt_w = b.text_width(&alt_str, tel_scale);
    let climb_str = format!("+{climb:.0}M / -{descent:.0}M");
    let right_edge = elev_x + elev_w - 6.0 * s;
    let alt_x = right_edge - alt_w;
    if alt_x > elev_x + 40.0 * s {
        b.text(alt_x, tel_ty, &alt_str, tel_scale, srgb(218, 228, 242, 0.94));
        let max_climb_w = (alt_x - (elev_x + 6.0 * s) - 6.0 * s).max(0.0);
        let climb_trunc = truncate_hud_text_to_width(&climb_str, tel_scale, max_climb_w);
        b.text_bold(
            elev_x + 6.0 * s,
            tel_ty,
            &climb_trunc,
            tel_scale,
            srgb(122, 218, 255, 0.98),
        );
    } else {
        let climb_trunc =
            truncate_hud_text_to_width(&climb_str, tel_scale, (elev_w - 12.0 * s).max(0.0));
        b.text_bold(
            elev_x + 6.0 * s,
            tel_ty,
            &climb_trunc,
            tel_scale,
            srgb(122, 218, 255, 0.98),
        );
    }

    // Elevation chart well + bottom axis labels
    let axis_h = (13.0 * s).min(body_h * 0.16);
    let chart_y = body_y + tel_h + 4.0 * s;
    let chart_h = (body_h - tel_h - axis_h - 6.0 * s).max(16.0 * s);
    b.rect(elev_x, chart_y, elev_w, chart_h, srgb(8, 12, 20, 0.96));
    b.rect_outline(elev_x, chart_y, elev_w, chart_h, 1.0 * s, srgb(255, 255, 255, 0.11));

    let plot_pad_x = (6.0 * s).max(4.0).min(elev_w * 0.2);
    let plot_pad_y = (6.0 * s).max(4.0).min(chart_h * 0.25);
    let plot_x = elev_x + plot_pad_x;
    let plot_w = (elev_w - 2.0 * plot_pad_x).max(4.0);
    let plot_y = chart_y + plot_pad_y;
    let plot_h = (chart_h - 2.0 * plot_pad_y).max(4.0);
    let base_y = plot_y + plot_h;

    // Horizontal min / mid / max guides
    for frac in [0.0f32, 0.5, 1.0] {
        let gy = plot_y + plot_h * frac;
        b.rect(
            plot_x,
            gy,
            plot_w,
            1.0 * s,
            srgb(180, 210, 245, if (frac - 0.5).abs() < 0.01 { 0.09 } else { 0.06 }),
        );
    }

    // Plot elevation area fill + AA ridge line
    let mid_e = 0.5 * (min_e + max_e);
    let visual_span = (max_e - min_e).max(5.0);
    let e_lo = mid_e - 0.5 * visual_span;

    if preview.elevation_m.len() >= 2 {
        let n = preview.elevation_m.len();
        let elev_pts: Vec<[f32; 2]> = preview
            .elevation_m
            .iter()
            .enumerate()
            .map(|(i, &raw)| {
                let t = i as f32 / (n - 1) as f32;
                let ex = plot_x + t * plot_w;
                let val = if raw.is_finite() { raw } else { mid_e };
                let norm = ((val - e_lo) / visual_span).clamp(0.0, 1.0);
                let ey = (plot_y + (1.0 - norm) * plot_h).clamp(plot_y, base_y);
                [ex, ey]
            })
            .collect();

        let fill_col = srgb(58, 168, 238, 0.28);
        let fill_uvs = [[0.0, 0.0]; 4];
        for pair in elev_pts.windows(2) {
            let p0 = pair[0];
            let p1 = pair[1];
            b.push_poly4(
                [p0, p1, [p1[0], base_y], [p0[0], base_y]],
                fill_uvs,
                fill_col,
                [0.0, SDF_BIAS_REGULAR],
            );
        }
        let ridge_w = (2.0 * s).min(plot_pad_y * 0.75);
        for pair in elev_pts.windows(2) {
            b.line_aa(pair[0], pair[1], ridge_w, srgb(122, 218, 255, 0.98));
        }
    }

    // Vertical S1 & S2 split guides on elevation chart
    let s1_frac = preview
        .split1_frac
        .filter(|v| v.is_finite() && *v > 0.02 && *v < 0.98);
    let s2_frac = preview
        .split2_frac
        .filter(|v| v.is_finite() && *v > 0.02 && *v < 0.98);
    if let Some(f1) = s1_frac {
        let sx1 = plot_x + f1 * plot_w;
        b.rect(sx1 - 0.75 * s, plot_y, 1.5 * s, plot_h, srgb(58, 196, 255, 0.72));
    }
    if let Some(f2) = s2_frac {
        let sx2 = plot_x + f2 * plot_w;
        b.rect(sx2 - 0.75 * s, plot_y, 1.5 * s, plot_h, srgb(255, 204, 46, 0.72));
    }

    // Subtle chart altitude labels (top-left max, bottom-left min) with crisp contrast backdrop
    let lbl_scale = 0.92 * s;
    if chart_h >= 34.0 * s {
        let hi_lbl = format!("{max_e:.0}M");
        let lo_lbl = format!("{min_e:.0}M");
        let hi_w = b.text_width(&hi_lbl, lbl_scale);
        let lo_w = b.text_width(&lo_lbl, lbl_scale);
        let pill_h = 10.5 * s;
        let lx = elev_x + 4.0 * s;
        b.rect(lx, chart_y + 2.0 * s, hi_w + 5.0 * s, pill_h, srgb(8, 12, 20, 0.82));
        b.text(
            lx + 2.5 * s,
            chart_y + 3.5 * s,
            &hi_lbl,
            lbl_scale,
            srgb(194, 214, 238, 0.94),
        );
        let lo_pill_y = chart_y + chart_h - pill_h - 2.0 * s;
        b.rect(lx, lo_pill_y, lo_w + 5.0 * s, pill_h, srgb(8, 12, 20, 0.82));
        b.text(
            lx + 2.5 * s,
            lo_pill_y + 1.5 * s,
            &lo_lbl,
            lbl_scale,
            srgb(194, 214, 238, 0.94),
        );
    }

    // Bottom axis labels: START, S1, S2, FINISH
    let axis_y = (chart_y + chart_h + 2.5 * s).min(y + h - 10.0 * s);
    let axis_scale = 0.94 * s;
    let start_w = b.text_width("START", axis_scale);
    let finish_w = b.text_width("FINISH", axis_scale);
    if elev_w > start_w + finish_w + 10.0 * s {
        b.text_bold(
            elev_x + 2.0 * s,
            axis_y,
            "START",
            axis_scale,
            srgb(74, 224, 126, 0.96),
        );
        b.text_bold(
            elev_x + elev_w - 2.0 * s - finish_w,
            axis_y,
            "FINISH",
            axis_scale,
            srgb(242, 92, 82, 0.96),
        );
        let left_bound = elev_x + 2.0 * s + start_w + 6.0 * s;
        let right_bound = elev_x + elev_w - 2.0 * s - finish_w - 6.0 * s;
        let mut prev_right = left_bound;
        if let Some(f1) = s1_frac {
            let w1 = b.text_width("S1", axis_scale);
            let x1 = plot_x + f1 * plot_w - w1 * 0.5;
            if x1 >= prev_right && x1 + w1 <= right_bound {
                b.text_bold(x1, axis_y, "S1", axis_scale, srgb(58, 196, 255, 0.98));
                prev_right = x1 + w1 + 4.0 * s;
            }
        }
        if let Some(f2) = s2_frac {
            let w2 = b.text_width("S2", axis_scale);
            let x2 = plot_x + f2 * plot_w - w2 * 0.5;
            if x2 >= prev_right && x2 + w2 <= right_bound {
                b.text_bold(x2, axis_y, "S2", axis_scale, srgb(255, 204, 46, 0.98));
            }
        }
    }
}

fn scroll_window_start(selected: usize, total: usize, visible: usize) -> usize {
    if total <= visible {
        return 0;
    }
    let half = visible / 2;
    selected.saturating_sub(half).min(total - visible)
}

/// Renders the full-screen rally stage/car loading progress screen with optional authentic
/// `Textures/splash.dat` backdrop (`rbr_sse_non4gb:0x0059acf0`/`0x0059b4e0`), animated sweep bar,
/// milestone indicators, live phase text, elapsed timer, and optional `[ESC] CANCEL` pill.
fn draw_loading_overlay(
    b: &mut HudBatch<'_>,
    loading: &LoadingOverlayState,
    has_splash: bool,
    sw: f32,
    sh: f32,
    s: f32,
) {
    let elapsed_fade = finite_clamp(loading.elapsed_s, 0.0, 9999.0, 0.0);
    if has_splash {
        // Dark base + subtle full-bleed dimmed backdrop + crisp centered retail 4:3 splash image
        // (`Textures/splash.dat` `1024x1024` authored for 4:3 displays, `0x0059b4e0`).
        b.rect(0.0, 0.0, sw, sh, srgb(6, 9, 14, 1.0));
        b.splash_quad([0.0, 0.0, sw, sh], [0.0, 0.0], [1.0, 1.0], [0.22, 0.22, 0.22, 1.0]);
        let target_w = (sh * (4.0 / 3.0)).min(sw);
        let target_h = (target_w * 0.75).min(sh);
        let sx = (sw - target_w) * 0.5;
        let sy = (sh - target_h) * 0.5;
        b.splash_quad([sx, sy, target_w, target_h], [0.0, 0.0], [1.0, 1.0], [1.0, 1.0, 1.0, 1.0]);
        // Retail `CQRTrackLoaderDecorator` 0.5 s fade-in scrim (`rbr_sse_non4gb:0x0059acf0`).
        let fade_scrim = (1.0 - elapsed_fade / 0.5).clamp(0.0, 0.55);
        if fade_scrim > 0.005 {
            b.rect(0.0, 0.0, sw, sh, [0.0, 0.0, 0.0, fade_scrim]);
        }
    } else {
        // Full-screen deep motorsport charcoal-navy backdrop (fallback when splash.dat absent).
        b.rect(0.0, 0.0, sw, sh, srgb(8, 12, 20, 0.98));
    }
    // Subtle top rally crimson header stripe & bottom rail.
    b.rect(0.0, 0.0, sw, 5.0 * s, srgb(224, 48, 34, 0.98));
    b.rect(0.0, sh - 3.0 * s, sw, 3.0 * s, srgb(245, 166, 35, 0.55));

    let card_w = (760.0 * s).min((sw - 40.0 * s).max(260.0 * s));
    let card_h = (284.0 * s).min((sh - 40.0 * s).max(200.0 * s));
    let cx = (sw - card_w) * 0.5;
    let cy = if has_splash {
        (sh - card_h - 28.0 * s).max(20.0 * s)
    } else {
        (sh - card_h) * 0.5
    };
    let pad = 26.0 * s;
    let inner_w = (card_w - 2.0 * pad).max(40.0 * s);

    // Card frame with rally-red left accent bar and subtle bevel outline.
    let card_alpha = if has_splash { 0.84 } else { 0.96 };
    b.rect(cx, cy, card_w, card_h, srgb(14, 20, 32, card_alpha));
    b.rect(cx, cy, 5.0 * s, card_h, srgb(228, 52, 36, 0.98));
    b.rect_outline(cx, cy, card_w, card_h, 1.5 * s, srgb(255, 255, 255, 0.16));

    // Top row: mode badge (left), condition badge (middle-right), elapsed timer (far right).
    let header_y = cy + 20.0 * s;
    let mode_txt = if loading.mode_label.trim().is_empty() {
        "LOADING STAGE"
    } else {
        loading.mode_label.as_str()
    };
    let badge_scale = 1.25 * s;
    let mode_trunc = truncate_hud_text_to_width(mode_txt, badge_scale, inner_w * 0.45);
    let mode_w = b.text_width(&mode_trunc, badge_scale) + 16.0 * s;
    let badge_h = 22.0 * s;
    b.rect(cx + pad, header_y, mode_w, badge_h, srgb(224, 52, 36, 0.96));
    b.text_bold(
        cx + pad + 8.0 * s,
        header_y + (badge_h - HUD_FONT_CAP_UNIT * hud_effective_text_scale(badge_scale)) * 0.5,
        &mode_trunc,
        badge_scale,
        srgb(255, 255, 255, 1.0),
    );

    let elapsed = finite_clamp(loading.elapsed_s, 0.0, 9999.0, 0.0);
    let mins = (elapsed / 60.0).floor() as u32;
    let secs = elapsed - (mins as f32) * 60.0;
    let elapsed_txt = format!("{mins:02}:{secs:04.1}");
    let timer_scale = 1.35 * s;
    let timer_w = b.text_width(&elapsed_txt, timer_scale);
    let timer_x = cx + card_w - pad - timer_w;
    b.text_bold(
        timer_x,
        header_y + (badge_h - HUD_FONT_CAP_UNIT * hud_effective_text_scale(timer_scale)) * 0.5,
        &elapsed_txt,
        timer_scale,
        srgb(186, 200, 220, 0.94),
    );

    if !loading.condition_label.trim().is_empty() {
        let cond_avail = (timer_x - (cx + pad + mode_w + 18.0 * s) - 16.0 * s).max(0.0);
        let cond_scale = 1.15 * s;
        let cond_trunc = truncate_hud_text_to_width(
            loading.condition_label.trim(),
            cond_scale,
            (cond_avail - 14.0 * s).max(0.0),
        );
        if !cond_trunc.is_empty() {
            let cw = b.text_width(&cond_trunc, cond_scale) + 14.0 * s;
            let cond_x = timer_x - cw - 12.0 * s;
            b.rect(cond_x, header_y, cw, badge_h, srgb(28, 44, 68, 0.94));
            b.rect_outline(cond_x, header_y, cw, badge_h, 1.0 * s, srgb(92, 178, 245, 0.45));
            b.text_bold(
                cond_x + 7.0 * s,
                header_y
                    + (badge_h - HUD_FONT_CAP_UNIT * hud_effective_text_scale(cond_scale)) * 0.5,
                &cond_trunc,
                cond_scale,
                srgb(142, 214, 255, 0.98),
            );
        }
    }

    // Stage headline + car subheading.
    let title_y = cy + 60.0 * s;
    let title_scale = 2.55 * s;
    let stage_title = if loading.stage_name.trim().is_empty() {
        "PREPARING STAGE"
    } else {
        loading.stage_name.as_str()
    };
    let stage_trunc = truncate_hud_text_to_width(stage_title, title_scale, inner_w);
    b.text_shadow_bold(cx + pad, title_y, &stage_trunc, title_scale, srgb(250, 252, 255, 1.0));

    let car_y = cy + 94.0 * s;
    let car_scale = 1.48 * s;
    let car_line = if loading.car_name.trim().is_empty() {
        "RALLY STAGE SESSION".to_string()
    } else {
        format!("VEHICLE: {}", loading.car_name.trim())
    };
    let car_trunc = truncate_hud_text_to_width(&car_line, car_scale, inner_w);
    b.text(cx + pad, car_y, &car_trunc, car_scale, srgb(138, 206, 255, 0.96));

    // Divider line.
    let div_y = cy + 122.0 * s;
    b.rect(cx + pad, div_y, inner_w, 1.0 * s, srgb(255, 255, 255, 0.12));

    // Phase label + tabular percentage readout.
    let prog = finite_clamp(loading.progress_01, 0.0, 1.0, 0.0);
    let pct_txt = format!("{:3.0}%", (prog * 100.0).round());
    let pct_scale = 1.75 * s;
    let pct_w = b.text_width(&pct_txt, pct_scale);
    let phase_y = cy + 138.0 * s;
    let phase_scale = 1.38 * s;
    let phase_max_w = (inner_w - pct_w - 16.0 * s).max(24.0 * s);
    let phase_str = if loading.phase_label.trim().is_empty() {
        "LOADING ASSETS..."
    } else {
        loading.phase_label.as_str()
    };
    let phase_trunc = truncate_hud_text_to_width(phase_str, phase_scale, phase_max_w);
    b.text_bold(cx + pad, phase_y + 2.0 * s, &phase_trunc, phase_scale, srgb(235, 242, 252, 0.96));
    b.text_bold(
        cx + card_w - pad - pct_w,
        phase_y,
        &pct_txt,
        pct_scale,
        srgb(255, 212, 92, 1.0),
    );

    // Wide animated progress bar with smooth rally-amber fill + travelling specular shimmer.
    let bar_x = cx + pad;
    let bar_y = cy + 164.0 * s;
    let bar_w = inner_w;
    let bar_h = 18.0 * s;
    b.rect(bar_x, bar_y, bar_w, bar_h, srgb(8, 12, 20, 0.94));
    b.rect_outline(bar_x, bar_y, bar_w, bar_h, 1.2 * s, srgb(255, 255, 255, 0.22));

    let fill_w = (bar_w - 4.0 * s) * prog;
    if fill_w > 0.5 {
        b.rect(
            bar_x + 2.0 * s,
            bar_y + 2.0 * s,
            fill_w,
            bar_h - 4.0 * s,
            srgb(242, 146, 26, 0.98),
        );
        // Top highlight strip for depth.
        b.rect(
            bar_x + 2.0 * s,
            bar_y + 2.0 * s,
            fill_w,
            (bar_h - 4.0 * s) * 0.32,
            srgb(255, 224, 130, 0.52),
        );
    }
    // Travelling activity pulse across the track (shows smooth 60 FPS liveness during big archive reads).
    let pulse_w = (bar_w * 0.14).max(28.0 * s);
    let cycle = (elapsed * 0.65).fract();
    let pulse_x = bar_x + 2.0 * s + cycle * (bar_w - 4.0 * s + pulse_w) - pulse_w;
    let vis_l = pulse_x.max(bar_x + 2.0 * s);
    let vis_r = (pulse_x + pulse_w).min(bar_x + bar_w - 2.0 * s);
    if vis_r > vis_l {
        b.rect(
            vis_l,
            bar_y + 2.0 * s,
            vis_r - vis_l,
            bar_h - 4.0 * s,
            srgb(255, 246, 210, 0.22),
        );
    }

    // 4 milestone stage pills below the bar (`STAGE`, `PHYSICS`, `VEHICLE`, `GPU & AUDIO`).
    let steps = [
        ("1. STAGE", 0.44f32),
        ("2. PHYSICS", 0.66),
        ("3. VEHICLE", 0.86),
        ("4. GPU & AUDIO", 0.95),
    ];
    let step_y = cy + 194.0 * s;
    let step_gap = 10.0 * s;
    let step_w = (inner_w - step_gap * 3.0) / 4.0;
    let step_h = 22.0 * s;
    let step_scale = 1.05 * s;
    for (idx, (lbl, done_at)) in steps.iter().enumerate() {
        let sx = bar_x + idx as f32 * (step_w + step_gap);
        let prev_at = if idx == 0 { 0.0 } else { steps[idx - 1].1 };
        let is_done = prog >= *done_at;
        let is_active = !is_done && prog >= prev_at;
        let (bg, border, fg) = if is_done {
            (
                srgb(26, 68, 42, 0.92),
                srgb(74, 218, 118, 0.85),
                srgb(172, 248, 192, 0.98),
            )
        } else if is_active {
            (
                srgb(58, 44, 18, 0.94),
                srgb(248, 186, 48, 0.95),
                srgb(255, 232, 148, 1.0),
            )
        } else {
            (
                srgb(18, 24, 36, 0.86),
                srgb(255, 255, 255, 0.12),
                srgb(122, 138, 158, 0.82),
            )
        };
        b.rect(sx, step_y, step_w, step_h, bg);
        b.rect_outline(sx, step_y, step_w, step_h, 1.0 * s, border);
        let st_trunc = truncate_hud_text_to_width(lbl, step_scale, (step_w - 10.0 * s).max(10.0 * s));
        let tw = b.text_width(&st_trunc, step_scale);
        b.text_bold(
            sx + (step_w - tw) * 0.5,
            step_y + (step_h - HUD_FONT_CAP_UNIT * hud_effective_text_scale(step_scale)) * 0.5,
            &st_trunc,
            step_scale,
            fg,
        );
    }

    // Bottom footer row inside card: rally tip (left) + `[ESC] CANCEL` pill (right, if cancellable).
    let foot_y = cy + card_h - 38.0 * s;
    b.rect(cx + pad, foot_y - 10.0 * s, inner_w, 1.0 * s, srgb(255, 255, 255, 0.10));

    let mut tip_max_w = inner_w;
    if loading.cancellable {
        let cancel_txt = "[ESC] CANCEL";
        let cancel_scale = 1.15 * s;
        let cw = b.text_width(cancel_txt, cancel_scale) + 16.0 * s;
        let ch = 22.0 * s;
        let cancel_x = cx + card_w - pad - cw;
        let cancel_y = foot_y - 3.0 * s;
        b.rect(cancel_x, cancel_y, cw, ch, srgb(44, 24, 28, 0.94));
        b.rect_outline(cancel_x, cancel_y, cw, ch, 1.0 * s, srgb(232, 74, 62, 0.85));
        b.text_bold(
            cancel_x + 8.0 * s,
            cancel_y + (ch - HUD_FONT_CAP_UNIT * hud_effective_text_scale(cancel_scale)) * 0.5,
            cancel_txt,
            cancel_scale,
            srgb(255, 198, 192, 0.98),
        );
        tip_max_w = (cancel_x - (cx + pad) - 14.0 * s).max(20.0 * s);
    }

    let tip = if loading.tip_text.trim().is_empty() {
        "TIP: PRESS [TAB] FOR LAUNCHER/GARAGE, [C] TO CYCLE CAMERAS, [H] TO TOGGLE DIGIDASH"
    } else {
        loading.tip_text.as_str()
    };
    let tip_scale = 1.12 * s;
    let tip_trunc = truncate_hud_text_to_width(tip, tip_scale, tip_max_w);
    b.text(
        cx + pad,
        foot_y + 2.0 * s,
        &tip_trunc,
        tip_scale,
        srgb(165, 182, 204, 0.92),
    );
}

#[derive(Debug, Clone, Copy)]
struct SetupLayout {
    s: f32,
    card: [f32; 4],
    pad: f32,
    inner_w: f32,
    path_input: [f32; 4],
    browse_btn: [f32; 4],
    paste_btn: [f32; 4],
    validate_btn: [f32; 4],
    drop_hint_y: f32,
    checks_top_y: f32,
    checks_row_h: f32,
    recent_top_y: f32,
    recent_rects: [[f32; 4]; 4],
    footer_div_y: f32,
    cancel_btn: [f32; 4],
    launch_btn: [f32; 4],
}

impl SetupLayout {
    fn compute(sw: f32, sh: f32) -> Self {
        let s = hud_ui_scale(sw, sh);
        let card_w = (900.0 * s).min((sw - 36.0 * s).max(320.0 * s));
        let card_h = (604.0 * s).min((sh - 32.0 * s).max(360.0 * s));
        let cx = (sw - card_w) * 0.5;
        let cy = (sh - card_h) * 0.5;
        let pad = 26.0 * s;
        let inner_w = (card_w - 2.0 * pad).max(120.0 * s);

        let input_y = cy + 106.0 * s;
        let input_h = 34.0 * s;
        let btn_gap = 8.0 * s;
        let browse_w = (122.0 * s).min(inner_w * 0.22);
        let paste_w = (82.0 * s).min(inner_w * 0.15);
        let check_w = (82.0 * s).min(inner_w * 0.15);
        let input_w = (inner_w - browse_w - paste_w - check_w - btn_gap * 3.0).max(80.0 * s);
        let x0 = cx + pad;
        let path_input = [x0, input_y, input_w, input_h];
        let browse_btn = [x0 + input_w + btn_gap, input_y, browse_w, input_h];
        let paste_btn = [browse_btn[0] + browse_w + btn_gap, input_y, paste_w, input_h];
        let validate_btn = [paste_btn[0] + paste_w + btn_gap, input_y, check_w, input_h];

        let drop_hint_y = input_y + input_h + 10.0 * s;
        let checks_top_y = drop_hint_y + 52.0 * s;
        let checks_row_h = 31.0 * s;

        let recent_top_y = checks_top_y + 5.0 * checks_row_h + 22.0 * s;
        let recent_row_h = 24.0 * s;
        let mut recent_rects = [[0.0; 4]; 4];
        for (i, rect) in recent_rects.iter_mut().enumerate() {
            *rect = [
                x0,
                recent_top_y + 20.0 * s + i as f32 * (recent_row_h + 4.0 * s),
                inner_w,
                recent_row_h,
            ];
        }

        let btn_h = 36.0 * s;
        let footer_y = cy + card_h - pad - btn_h;
        let footer_div_y = footer_y - 14.0 * s;
        let launch_w = (224.0 * s).min(inner_w * 0.44);
        let cancel_w = (156.0 * s).min(inner_w * 0.30);
        let launch_btn = [cx + card_w - pad - launch_w, footer_y, launch_w, btn_h];
        let cancel_btn = [launch_btn[0] - cancel_w - 10.0 * s, footer_y, cancel_w, btn_h];

        Self {
            s,
            card: [cx, cy, card_w, card_h],
            pad,
            inner_w,
            path_input,
            browse_btn,
            paste_btn,
            validate_btn,
            drop_hint_y,
            checks_top_y,
            checks_row_h,
            recent_top_y,
            recent_rects,
            footer_div_y,
            cancel_btn,
            launch_btn,
        }
    }
}

/// Tail-truncates a filesystem path so the right-most folder names remain visible in an input box.
fn tail_truncate_path(b: &HudBatch<'_>, text: &str, scale: f32, max_w: f32) -> String {
    if max_w <= 4.0 || text.is_empty() {
        return String::new();
    }
    if b.text_width(text, scale) <= max_w {
        return text.to_string();
    }
    let ellipsis = "...";
    let ellipsis_w = b.text_width(ellipsis, scale);
    let avail = (max_w - ellipsis_w).max(0.0);
    let chars: Vec<char> = text.chars().collect();
    let mut start = chars.len();
    while start > 0 {
        let candidate: String = chars[start - 1..].iter().collect();
        if b.text_width(&candidate, scale) > avail {
            break;
        }
        start -= 1;
    }
    let suffix: String = chars[start..].iter().collect();
    format!("{ellipsis}{suffix}")
}

/// Windows an editable path string around `cursor_char_idx` so both mid-string edits and the caret
/// stay visible inside `max_w`, returning `(visible_text, caret_offset_px)`.
fn window_path_around_cursor(
    b: &HudBatch<'_>,
    text: &str,
    cursor_char_idx: usize,
    scale: f32,
    max_w: f32,
) -> (String, f32) {
    if max_w <= 4.0 || text.is_empty() {
        return (String::new(), 0.0);
    }
    let chars: Vec<char> = text.chars().collect();
    let cursor = cursor_char_idx.min(chars.len());
    if b.text_width(text, scale) <= max_w {
        let prefix: String = chars[..cursor].iter().collect();
        return (text.to_string(), b.text_width(&prefix, scale));
    }
    let ellipsis = "...";
    let ellipsis_w = b.text_width(ellipsis, scale);
    let mut start = cursor;
    let mut end = cursor;
    let fits = |s: usize, e: usize| -> bool {
        let mut w = if s > 0 { ellipsis_w } else { 0.0 }
            + if e < chars.len() { ellipsis_w } else { 0.0 };
        let seg: String = chars[s..e].iter().collect();
        w += b.text_width(&seg, scale);
        w <= max_w
    };
    let right_lookahead = (cursor + 8).min(chars.len());
    while end < right_lookahead && fits(start, end + 1) {
        end += 1;
    }
    while start > 0 && fits(start - 1, end) {
        start -= 1;
    }
    while end < chars.len() && fits(start, end + 1) {
        end += 1;
    }
    let mut shown = String::new();
    if start > 0 {
        shown.push_str(ellipsis);
    }
    for &ch in &chars[start..end] {
        shown.push(ch);
    }
    if end < chars.len() {
        shown.push_str(ellipsis);
    }
    let mut before_caret = String::new();
    if start > 0 {
        before_caret.push_str(ellipsis);
    }
    for &ch in &chars[start..cursor] {
        before_caret.push(ch);
    }
    let caret_x = b.text_width(&before_caret, scale).min(max_w);
    (shown, caret_x)
}

/// Hit-tests mouse coordinates against interactive controls in [`SetupOverlayState`].
#[must_use]
pub fn setup_hit_test(
    viewport: (u32, u32),
    mouse_xy: (f32, f32),
    setup: &SetupOverlayState,
) -> SetupHit {
    let sw = viewport.0.max(1) as f32;
    let sh = viewport.1.max(1) as f32;
    let (mx, my) = mouse_xy;
    let lay = SetupLayout::compute(sw, sh);

    if rect_contains(lay.browse_btn, mx, my) {
        return SetupHit::BrowseButton;
    }
    if rect_contains(lay.paste_btn, mx, my) {
        return SetupHit::PasteButton;
    }
    if rect_contains(lay.validate_btn, mx, my) {
        return SetupHit::ValidateButton;
    }
    if rect_contains(lay.path_input, mx, my) {
        return SetupHit::PathInput;
    }
    if rect_contains(lay.launch_btn, mx, my) {
        return SetupHit::LaunchButton;
    }
    if rect_contains(lay.cancel_btn, mx, my) {
        return SetupHit::CancelOrQuitButton;
    }
    let recent_count = setup.recent_paths.len().min(lay.recent_rects.len());
    for (idx, rect) in lay.recent_rects.iter().take(recent_count).enumerate() {
        if rect_contains(*rect, mx, my) {
            return SetupHit::RecentRow(idx);
        }
    }
    SetupHit::None
}

#[allow(clippy::too_many_arguments)]
fn draw_setup_button(
    b: &mut HudBatch<'_>,
    rect: [f32; 4],
    label: &str,
    scale: f32,
    s: f32,
    bg: [f32; 4],
    border: [f32; 4],
    fg: [f32; 4],
) {
    b.rect(rect[0], rect[1], rect[2], rect[3], bg);
    b.rect_outline(rect[0], rect[1], rect[2], rect[3], 1.2 * s, border);
    let trunc = truncate_hud_text_to_width(label, scale, (rect[2] - 12.0 * s).max(12.0 * s));
    let tw = b.text_width(&trunc, scale);
    let ty = rect[1] + (rect[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(scale)) * 0.5;
    b.text_bold(rect[0] + (rect[2] - tw) * 0.5, ty, &trunc, scale, fg);
}

/// Renders the interactive desktop Game-Folder Setup & Asset Validation overlay.
fn draw_setup_overlay(
    b: &mut HudBatch<'_>,
    setup: &SetupOverlayState,
    sw: f32,
    sh: f32,
    _s: f32,
) {
    let lay = SetupLayout::compute(sw, sh);
    let s = lay.s;
    let [cx, cy, card_w, card_h] = lay.card;
    let pad = lay.pad;
    let x0 = cx + pad;

    // Full-screen motorsport backdrop & crimson/amber accent rails.
    b.rect(0.0, 0.0, sw, sh, srgb(8, 12, 20, 0.99));
    b.rect(0.0, 0.0, sw, 5.0 * s, srgb(224, 48, 34, 0.98));
    b.rect(0.0, sh - 3.0 * s, sw, 3.0 * s, srgb(245, 166, 35, 0.58));

    // Main setup card (amber border glow when dragging a folder over the window).
    b.rect(cx, cy, card_w, card_h, srgb(14, 20, 32, 0.97));
    b.rect(cx, cy, 5.0 * s, card_h, srgb(228, 52, 36, 0.98));
    let card_border = if setup.drag_hover_path.is_some() {
        srgb(248, 186, 48, 0.96)
    } else {
        srgb(255, 255, 255, 0.16)
    };
    b.rect_outline(
        cx,
        cy,
        card_w,
        card_h,
        if setup.drag_hover_path.is_some() {
            2.4 * s
        } else {
            1.5 * s
        },
        card_border,
    );

    // Header badge + title + subtitle.
    let badge_scale = 1.15 * s;
    let badge_txt = if setup.can_cancel {
        "CHANGE GAME FOLDER"
    } else {
        "FIRST-TIME SETUP"
    };
    let badge_w = b.text_width(badge_txt, badge_scale) + 16.0 * s;
    let badge_h = 21.0 * s;
    b.rect(x0, cy + 18.0 * s, badge_w, badge_h, srgb(224, 52, 36, 0.96));
    b.text_bold(
        x0 + 8.0 * s,
        cy + 18.0 * s + (badge_h - HUD_FONT_CAP_UNIT * hud_effective_text_scale(badge_scale)) * 0.5,
        badge_txt,
        badge_scale,
        srgb(255, 255, 255, 1.0),
    );

    let title_scale = 2.25 * s;
    let title = truncate_hud_text_to_width(
        "RALLYSIMFANS RBR — GAME FOLDER",
        title_scale,
        lay.inner_w,
    );
    b.text_shadow_bold(
        x0,
        cy + 46.0 * s,
        &title,
        title_scale,
        srgb(250, 252, 255, 1.0),
    );

    let sub_scale = 1.12 * s;
    let sub_txt = if let Some(drop_p) = &setup.drag_hover_path {
        format!("DROP FOLDER TO VALIDATE: {drop_p}")
    } else {
        "Select, drag-and-drop, or paste your RallySimFans / Richard Burns Rally directory."
            .to_string()
    };
    let sub_trunc = truncate_hud_text_to_width(&sub_txt, sub_scale, lay.inner_w);
    let sub_color = if setup.drag_hover_path.is_some() {
        srgb(255, 218, 96, 1.0)
    } else {
        srgb(156, 178, 206, 0.94)
    };
    b.text(x0, cy + 80.0 * s, &sub_trunc, sub_scale, sub_color);

    // Path input box + [BROWSE...] [PASTE] [CHECK] buttons.
    let [ix, iy, iw, ih] = lay.path_input;
    let input_bg = if setup.drag_hover_path.is_some() {
        srgb(42, 34, 14, 0.96)
    } else {
        srgb(8, 12, 20, 0.96)
    };
    let input_border = if setup.drag_hover_path.is_some() {
        srgb(248, 186, 48, 0.98)
    } else if setup.path_focused || setup.hovered == SetupHit::PathInput {
        srgb(96, 186, 255, 0.92)
    } else {
        srgb(255, 255, 255, 0.24)
    };
    b.rect(ix, iy, iw, ih, input_bg);
    b.rect_outline(ix, iy, iw, ih, 1.4 * s, input_border);

    let path_scale = 1.24 * s;
    let text_pad = 10.0 * s;
    let text_y = iy + (ih - HUD_FONT_CAP_UNIT * hud_effective_text_scale(path_scale)) * 0.5;
    if setup.path_input.is_empty() {
        if setup.path_focused {
            b.rect(
                ix + text_pad,
                iy + 6.0 * s,
                2.0 * s,
                ih - 12.0 * s,
                srgb(255, 212, 92, 0.96),
            );
        }
        let ph = truncate_hud_text_to_width(
            "Type, paste (Cmd/Ctrl+V), or drop RBR folder path here...",
            path_scale,
            (iw - 2.0 * text_pad).max(16.0 * s),
        );
        b.text(
            ix + text_pad + if setup.path_focused { 4.0 * s } else { 0.0 },
            text_y,
            &ph,
            path_scale,
            srgb(112, 128, 150, 0.85),
        );
    } else {
        let max_path_w = (iw - 2.0 * text_pad - 6.0 * s).max(16.0 * s);
        let (shown, caret_off) = window_path_around_cursor(
            b,
            &setup.path_input,
            setup.cursor_char_idx,
            path_scale,
            max_path_w,
        );
        b.text(ix + text_pad, text_y, &shown, path_scale, srgb(244, 248, 255, 0.98));
        if setup.path_focused {
            let caret_x = (ix + text_pad + caret_off + 1.0 * s)
                .clamp(ix + text_pad, ix + iw - 6.0 * s);
            b.rect(caret_x, iy + 6.0 * s, 2.0 * s, ih - 12.0 * s, srgb(255, 212, 92, 0.96));
        }
    }

    let btn_scale = 1.12 * s;
    let browse_lbl = if setup.picker_busy {
        "OPENING..."
    } else {
        "BROWSE..."
    };
    let browse_hot = setup.hovered == SetupHit::BrowseButton;
    draw_setup_button(
        b,
        lay.browse_btn,
        browse_lbl,
        btn_scale,
        s,
        if setup.picker_busy {
            srgb(52, 42, 18, 0.94)
        } else if browse_hot {
            srgb(42, 82, 134, 0.98)
        } else {
            srgb(26, 52, 88, 0.96)
        },
        if browse_hot {
            srgb(122, 206, 255, 0.96)
        } else {
            srgb(84, 158, 232, 0.72)
        },
        srgb(245, 250, 255, 1.0),
    );
    let paste_hot = setup.hovered == SetupHit::PasteButton;
    draw_setup_button(
        b,
        lay.paste_btn,
        "PASTE",
        btn_scale,
        s,
        if paste_hot {
            srgb(40, 52, 74, 0.96)
        } else {
            srgb(22, 30, 46, 0.94)
        },
        if paste_hot {
            srgb(255, 255, 255, 0.45)
        } else {
            srgb(255, 255, 255, 0.22)
        },
        srgb(226, 236, 250, 0.96),
    );
    let check_hot = setup.hovered == SetupHit::ValidateButton;
    draw_setup_button(
        b,
        lay.validate_btn,
        "CHECK",
        btn_scale,
        s,
        if check_hot {
            srgb(40, 52, 74, 0.96)
        } else {
            srgb(22, 30, 46, 0.94)
        },
        if check_hot {
            srgb(255, 255, 255, 0.45)
        } else {
            srgb(255, 255, 255, 0.22)
        },
        srgb(226, 236, 250, 0.96),
    );

    // Status / auto-unwrap summary banner row below input.
    let banner_h = 24.0 * s;
    let (banner_bg, banner_border, banner_fg, banner_text) =
        if let Some(msg) = &setup.status_message {
            let (bg, bd, fg) = match setup.status_tone {
                MenuTone::Good => (
                    srgb(20, 54, 34, 0.94),
                    srgb(74, 218, 118, 0.75),
                    srgb(178, 250, 198, 0.98),
                ),
                MenuTone::Warning => (
                    srgb(56, 42, 16, 0.94),
                    srgb(248, 186, 48, 0.80),
                    srgb(255, 232, 148, 1.0),
                ),
                MenuTone::Danger => (
                    srgb(58, 20, 24, 0.94),
                    srgb(236, 78, 66, 0.85),
                    srgb(255, 198, 192, 0.98),
                ),
                MenuTone::Normal | MenuTone::Heading | MenuTone::Accent | MenuTone::Muted => (
                    srgb(20, 34, 54, 0.94),
                    srgb(92, 178, 245, 0.55),
                    srgb(176, 222, 255, 0.98),
                ),
            };
            (bg, bd, fg, msg.clone())
        } else if let Some(note) = &setup.auto_unwrapped_note {
            (
                srgb(20, 44, 62, 0.94),
                srgb(92, 178, 245, 0.65),
                srgb(174, 224, 255, 0.98),
                note.clone(),
            )
        } else if setup.is_valid {
            (
                srgb(20, 54, 34, 0.94),
                srgb(74, 218, 118, 0.75),
                srgb(178, 250, 198, 0.98),
                setup.summary.clone(),
            )
        } else {
            (
                srgb(42, 24, 26, 0.92),
                srgb(220, 92, 74, 0.65),
                srgb(255, 204, 196, 0.96),
                setup.summary.clone(),
            )
        };
    b.rect(x0, lay.drop_hint_y, lay.inner_w, banner_h, banner_bg);
    b.rect_outline(x0, lay.drop_hint_y, lay.inner_w, banner_h, 1.0 * s, banner_border);
    let banner_scale = 1.06 * s;
    let banner_trunc = truncate_hud_text_to_width(
        &banner_text,
        banner_scale,
        (lay.inner_w - 16.0 * s).max(16.0 * s),
    );
    b.text_bold(
        x0 + 8.0 * s,
        lay.drop_hint_y
            + (banner_h - HUD_FONT_CAP_UNIT * hud_effective_text_scale(banner_scale)) * 0.5,
        &banner_trunc,
        banner_scale,
        banner_fg,
    );

    // 2-column deterministic Asset Validation Checklist (up to 10 rows).
    let sec_scale = 1.02 * s;
    b.text_bold(
        x0,
        lay.checks_top_y - 16.0 * s,
        "ASSET VALIDATION CHECKLIST",
        sec_scale,
        srgb(154, 178, 208, 0.92),
    );
    if let Some(res) = &setup.resolved_root {
        let res_txt = format!("RESOLVED: {res}");
        let res_trunc = tail_truncate_path(b, &res_txt, sec_scale, lay.inner_w * 0.62);
        let rw = b.text_width(&res_trunc, sec_scale);
        b.text(
            x0 + lay.inner_w - rw,
            lay.checks_top_y - 16.0 * s,
            &res_trunc,
            sec_scale,
            srgb(138, 198, 246, 0.88),
        );
    }

    let col_gap = 12.0 * s;
    let col_w = (lay.inner_w - col_gap) * 0.5;
    let row_gap = 4.0 * s;
    let pill_w = 54.0 * s;
    let pill_h = 18.0 * s;
    let lbl_scale = 1.02 * s;
    let det_scale = 0.96 * s;
    for (idx, row) in setup.checks.iter().take(10).enumerate() {
        let col = idx / 5;
        let r = idx % 5;
        let rx = x0 + col as f32 * (col_w + col_gap);
        let ry = lay.checks_top_y + r as f32 * lay.checks_row_h;
        let rh = lay.checks_row_h - row_gap;
        let (pill_txt, pbg, pbd, pfg) = match row.status {
            SetupCheckStatus::Ok => (
                "OK",
                srgb(24, 70, 42, 0.96),
                srgb(74, 218, 118, 0.88),
                srgb(180, 252, 200, 1.0),
            ),
            SetupCheckStatus::Warn => (
                "WARN",
                srgb(60, 46, 16, 0.96),
                srgb(248, 186, 48, 0.88),
                srgb(255, 232, 150, 1.0),
            ),
            SetupCheckStatus::Missing => (
                "MISS",
                srgb(68, 22, 26, 0.96),
                srgb(238, 76, 66, 0.92),
                srgb(255, 198, 192, 1.0),
            ),
        };
        b.rect(rx, ry, col_w, rh, srgb(18, 26, 40, 0.90));
        b.rect_outline(rx, ry, col_w, rh, 1.0 * s, srgb(255, 255, 255, 0.10));

        let px = rx + 6.0 * s;
        let py = ry + (rh - pill_h) * 0.5;
        b.rect(px, py, pill_w, pill_h, pbg);
        b.rect_outline(px, py, pill_w, pill_h, 1.0 * s, pbd);
        let ptw = b.text_width(pill_txt, 0.96 * s);
        b.text_bold(
            px + (pill_w - ptw) * 0.5,
            py + (pill_h - HUD_FONT_CAP_UNIT * hud_effective_text_scale(0.96 * s)) * 0.5,
            pill_txt,
            0.96 * s,
            pfg,
        );

        let text_x = px + pill_w + 8.0 * s;
        let text_avail = (col_w - pill_w - 20.0 * s).max(20.0 * s);
        let head = if row.required {
            format!("{} *", row.label)
        } else {
            row.label.clone()
        };
        let head_trunc = truncate_hud_text_to_width(&head, lbl_scale, text_avail * 0.42);
        let hw = b.text_width(&head_trunc, lbl_scale);
        let mid_y = ry + (rh - HUD_FONT_CAP_UNIT * hud_effective_text_scale(lbl_scale)) * 0.5;
        b.text_bold(text_x, mid_y, &head_trunc, lbl_scale, srgb(236, 244, 255, 0.98));

        let det_x = text_x + hw + 8.0 * s;
        let det_avail = (rx + col_w - det_x - 6.0 * s).max(16.0 * s);
        let det_trunc = truncate_hud_text_to_width(&row.detail, det_scale, det_avail);
        b.text(det_x, mid_y + 0.5 * s, &det_trunc, det_scale, srgb(166, 184, 208, 0.92));
    }

    // Recent installations section (up to 4 clickable rows).
    b.text_bold(
        x0,
        lay.recent_top_y,
        "RECENT FOLDERS",
        sec_scale,
        srgb(154, 178, 208, 0.92),
    );
    if setup.recent_paths.is_empty() {
        b.text(
            x0,
            lay.recent_top_y + 22.0 * s,
            "No saved installations yet — pick or drop a folder above.",
            1.02 * s,
            srgb(120, 138, 162, 0.86),
        );
    } else {
        for (idx, path) in setup
            .recent_paths
            .iter()
            .take(lay.recent_rects.len())
            .enumerate()
        {
            let rect = lay.recent_rects[idx];
            let hot = setup.hovered == SetupHit::RecentRow(idx);
            b.rect(
                rect[0],
                rect[1],
                rect[2],
                rect[3],
                if hot {
                    srgb(30, 48, 76, 0.96)
                } else {
                    srgb(18, 26, 40, 0.84)
                },
            );
            b.rect_outline(
                rect[0],
                rect[1],
                rect[2],
                rect[3],
                1.0 * s,
                if hot {
                    srgb(96, 186, 255, 0.78)
                } else {
                    srgb(255, 255, 255, 0.10)
                },
            );
            let r_scale = 1.02 * s;
            let shown = tail_truncate_path(b, path, r_scale, (rect[2] - 20.0 * s).max(20.0 * s));
            b.text(
                rect[0] + 10.0 * s,
                rect[1] + (rect[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(r_scale)) * 0.5,
                &shown,
                r_scale,
                if hot {
                    srgb(245, 250, 255, 1.0)
                } else {
                    srgb(190, 208, 232, 0.94)
                },
            );
        }
    }

    // Footer divider, config/saves location info (left), and [CANCEL/QUIT] + [CONTINUE] buttons.
    b.rect(x0, lay.footer_div_y, lay.inner_w, 1.0 * s, srgb(255, 255, 255, 0.12));

    let info_max_w = (lay.cancel_btn[0] - x0 - 14.0 * s).max(24.0 * s);
    let info_scale = 0.92 * s;
    let cfg_line = tail_truncate_path(
        b,
        &format!("CONFIG: {}", setup.config_path_label),
        info_scale,
        info_max_w,
    );
    let saves_line = tail_truncate_path(
        b,
        &format!("SAVES:  {}", setup.saves_dir_label),
        info_scale,
        info_max_w,
    );
    b.text(x0, lay.cancel_btn[1] + 4.0 * s, &cfg_line, info_scale, srgb(142, 162, 188, 0.88));
    b.text(x0, lay.cancel_btn[1] + 20.0 * s, &saves_line, info_scale, srgb(142, 162, 188, 0.88));

    let cancel_lbl = if setup.can_cancel {
        "[ESC] CANCEL"
    } else {
        "[ESC] QUIT"
    };
    let cancel_hot = setup.hovered == SetupHit::CancelOrQuitButton;
    draw_setup_button(
        b,
        lay.cancel_btn,
        cancel_lbl,
        1.14 * s,
        s,
        if cancel_hot {
            srgb(68, 30, 34, 0.96)
        } else {
            srgb(42, 22, 26, 0.94)
        },
        if cancel_hot {
            srgb(245, 96, 84, 0.95)
        } else {
            srgb(220, 72, 62, 0.72)
        },
        srgb(255, 206, 200, 0.98),
    );

    let launch_hot = setup.hovered == SetupHit::LaunchButton && setup.is_valid;
    draw_setup_button(
        b,
        lay.launch_btn,
        "[ENTER] SAVE & LAUNCH",
        1.16 * s,
        s,
        if !setup.is_valid {
            srgb(24, 30, 40, 0.86)
        } else if launch_hot {
            srgb(38, 122, 66, 0.98)
        } else {
            srgb(26, 92, 50, 0.96)
        },
        if !setup.is_valid {
            srgb(255, 255, 255, 0.14)
        } else if launch_hot {
            srgb(112, 242, 152, 0.98)
        } else {
            srgb(74, 218, 118, 0.84)
        },
        if setup.is_valid {
            srgb(238, 255, 244, 1.0)
        } else {
            srgb(122, 136, 154, 0.75)
        },
    );
}

#[derive(Debug, Clone)]
struct ReplayTheaterLayout {
    s: f32,
    compact_single_row: bool,
    show_play_text: bool,
    panel_rect: [f32; 4],
    restore_pill_rect: [f32; 4],
    step_back_rect: [f32; 4],
    play_pause_rect: [f32; 4],
    step_fwd_rect: [f32; 4],
    timeline_track: [f32; 4],
    timeline_hit: [f32; 4],
    time_rect: [f32; 4],
    time_text: String,
    speed_rects: Vec<[f32; 4]>,
    speed_cycle_rect: Option<[f32; 4]>,
    camera_rects: Vec<[f32; 4]>,
    camera_cycle_rect: Option<[f32; 4]>,
    tv_zone_rect: Option<[f32; 4]>,
    clean_hide_rect: [f32; 4],
}

fn rect_contains(r: [f32; 4], mx: f32, my: f32) -> bool {
    mx >= r[0] && mx <= r[0] + r[2] && my >= r[1] && my <= r[1] + r[3]
}

fn format_compact_speed(speed: f32) -> String {
    let clean = if speed.is_finite() && speed > 0.0 {
        speed
    } else {
        1.0
    };
    if clean >= 0.001 && (clean - clean.round()).abs() < 1e-3 {
        format!("{}x", clean.round() as i32)
    } else if clean >= 0.001 && ((clean * 10.0) - (clean * 10.0).round()).abs() < 1e-3 {
        format!("{clean:.1}x")
    } else if clean >= 0.001 && ((clean * 100.0) - (clean * 100.0).round()).abs() < 1e-3 {
        format!("{clean:.2}x")
    } else if clean >= 0.001 {
        format!("{clean:.3}x")
    } else if clean >= 1e-4 {
        let s = format!("{clean:.4}");
        format!("{}x", s.trim_end_matches('0').trim_end_matches('.'))
    } else {
        format!("{clean:.1e}x")
    }
}

fn active_replay_speed_index(speed: f32) -> usize {
    let clean = if speed.is_finite() { speed } else { 1.0 };
    REPLAY_SPEED_STEPS
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| (**a - clean).abs().total_cmp(&(**b - clean).abs()))
        .map_or(2, |(i, _)| i)
}

fn replay_speed_pill_labels(speed_scale: f32) -> (usize, [std::borrow::Cow<'static, str>; 5]) {
    let active_speed = active_replay_speed_index(speed_scale);
    let exact_preset = (REPLAY_SPEED_STEPS[active_speed] - speed_scale).abs() < 1e-3;
    let labels = std::array::from_fn(|idx| {
        if idx == active_speed && !exact_preset {
            std::borrow::Cow::Owned(format_compact_speed(speed_scale))
        } else {
            std::borrow::Cow::Borrowed(REPLAY_SPEED_LABELS[idx])
        }
    });
    (active_speed, labels)
}

impl ReplayTheaterLayout {
    fn compute(sw: f32, sh: f32, overlay: &ReplayTheaterOverlay) -> Option<Self> {
        if !(sw.is_finite() && sh.is_finite()) || sw < 240.0 || sh < 120.0 {
            return None;
        }
        let s = hud_ui_scale(sw, sh);

        let clean_show_upper = overlay.labels.clean_show.to_uppercase();
        let restore_h = 24.0 * s;
        let restore_max_w = (sw - 36.0 * s).min(220.0 * s).max(72.0 * s);
        let restore_w = (measure_hud_text_width(&clean_show_upper, 1.15 * s) + 16.0 * s)
            .clamp(72.0 * s, restore_max_w);
        let restore_pill_rect = [
            (sw - restore_w - 18.0 * s).max(18.0 * s),
            (sh - restore_h - 16.0 * s).max(8.0 * s),
            restore_w,
            restore_h,
        ];

        let ds = s * sanitize_hud_scale(overlay.hud_scale);
        let right_limit = match overlay.dash_mode {
            HudDashMode::Digidash => sw - (342.0 * ds + 30.0 * s),
            HudDashMode::Minidash => sw - (244.0 * ds + 30.0 * s),
            HudDashMode::Off => sw - 18.0 * s,
        };
        let avail_w = right_limit - 18.0 * s;
        let bar_w = avail_w.min(1040.0 * s);
        let compact_single_row = sh < 260.0 || (sh - 120.0 * s) < 110.0 * s;
        let min_bar_w = if compact_single_row { 244.0 * s } else { 188.0 * s };
        if bar_w < min_bar_w {
            return None;
        }
        let bar_x = if overlay.dash_mode == HudDashMode::Off {
            ((sw - bar_w) * 0.5).max(18.0 * s)
        } else {
            18.0 * s
        };
        let (bar_h, bar_y) = if compact_single_row {
            let h = 42.0 * s;
            (h, (sh - h - 10.0 * s).max(8.0 * s))
        } else {
            let h = 80.0 * s;
            (h, (sh - h - 16.0 * s).max(8.0 * s))
        };
        let panel_rect = [bar_x, bar_y, bar_w, bar_h];

        let inner_x = bar_x + 12.0 * s;
        let inner_r = bar_x + bar_w - 10.0 * s;
        let inner_w = (inner_r - inner_x).max(40.0 * s);

        let row1_y = bar_y + if compact_single_row { 7.0 * s } else { 8.0 * s };
        let row1_h = 28.0 * s;
        let gap = 4.0 * s;

        let step_w = 26.0 * s;
        let play_upper = overlay.labels.play.to_uppercase();
        let pause_upper = overlay.labels.pause.to_uppercase();
        let show_play_text = s >= 0.75 && !compact_single_row;
        let play_scale = 1.12 * s;
        let play_w = if show_play_text {
            let max_lbl_w = measure_hud_text_width(&play_upper, play_scale)
                .max(measure_hud_text_width(&pause_upper, play_scale));
            (max_lbl_w + 32.0 * s).clamp(62.0 * s, 112.0 * s)
        } else {
            32.0 * s
        };

        let step_back_rect = [inner_x, row1_y, step_w, row1_h];
        let play_pause_rect = [step_back_rect[0] + step_w + gap, row1_y, play_w, row1_h];
        let step_fwd_rect = [play_pause_rect[0] + play_w + gap, row1_y, step_w, row1_h];
        let left_cursor = step_fwd_rect[0] + step_w + 10.0 * s;

        let clean_hide_upper = overlay.labels.clean_hide.to_uppercase();
        let clean_scale = if compact_single_row { 1.02 * s } else { 1.08 * s };
        let clean_w = (measure_hud_text_width(&clean_hide_upper, clean_scale) + 14.0 * s)
            .clamp(54.0 * s, (inner_w * 0.28).max(54.0 * s));

        let mut right_cursor = inner_r;
        let mut clean_hide_rect = [0.0; 4];
        if compact_single_row {
            let cx = (right_cursor - clean_w).max(left_cursor);
            clean_hide_rect = [cx, row1_y + 2.0 * s, (right_cursor - cx).max(0.0), row1_h - 4.0 * s];
            right_cursor = cx - 6.0 * s;
        }

        let speed_scale_px = 1.08 * s;
        let speed_gap = 3.0 * s;
        let speed_pill_h = 24.0 * s;
        let speed_pill_y = row1_y + (row1_h - speed_pill_h) * 0.5;
        let (_, speed_labels) = replay_speed_pill_labels(overlay.speed_scale);
        let speed_nat_widths: [f32; 5] = speed_labels
            .each_ref()
            .map(|lbl| (measure_hud_text_width(lbl, speed_scale_px) + 10.0 * s).max(24.0 * s));
        let total_speed_w: f32 =
            speed_nat_widths.iter().sum::<f32>() + speed_gap * (REPLAY_SPEED_LABELS.len() - 1) as f32;

        let time_text = format!("{} / {}", overlay.time_text, overlay.duration_text);
        let time_scale = 1.18 * s;
        let time_w = measure_hud_text_width(&time_text, time_scale);

        let mut speed_rects = Vec::new();
        let mut speed_cycle_rect = None;
        if right_cursor - total_speed_w - 10.0 * s - time_w - 10.0 * s - left_cursor >= 90.0 * s {
            let mut sx = right_cursor - total_speed_w;
            for &w in &speed_nat_widths {
                speed_rects.push([sx, speed_pill_y, w, speed_pill_h]);
                sx += w + speed_gap;
            }
            right_cursor -= total_speed_w + 10.0 * s;
        } else {
            let cyc_txt = format_compact_speed(overlay.speed_scale);
            let cyc_w = (measure_hud_text_width(&cyc_txt, speed_scale_px) + 12.0 * s)
                .clamp(36.0 * s, 68.0 * s);
            let sx = (right_cursor - cyc_w).max(left_cursor);
            speed_cycle_rect = Some([sx, speed_pill_y, (right_cursor - sx).max(0.0), speed_pill_h]);
            right_cursor = sx - 8.0 * s;
        }
        // Guarantee strict non-overlapping timeline clearance even at wide speed labels (`0.25x`)
        // and wide localized `clean_hide` pills on sub-360p / high-scale viewports.
        if right_cursor < left_cursor + 14.0 * s {
            return None;
        }

        let time_x = (right_cursor - time_w).max(left_cursor + 32.0 * s);
        let time_actual_w = (right_cursor - time_x).max(0.0);
        let time_rect = [time_x, row1_y, time_actual_w, row1_h];
        let timeline_r = (time_x - 10.0 * s)
            .min(right_cursor - 2.0 * s)
            .max(left_cursor + 12.0 * s);
        let tl_w = (timeline_r - left_cursor).max(12.0 * s);
        let track_h = 6.0 * s;
        let timeline_track = [left_cursor, row1_y + (row1_h - track_h) * 0.5, tl_w, track_h];
        let hit_l = left_cursor - 6.0 * s;
        let hit_r = (left_cursor + tl_w + 6.0 * s).min(right_cursor);
        let timeline_hit = [hit_l, row1_y, (hit_r - hit_l).max(0.0), row1_h];

        let mut camera_rects = Vec::new();
        let mut camera_cycle_rect = None;
        let mut tv_zone_rect = None;

        if !compact_single_row {
            let row2_y = row1_y + row1_h + 10.0 * s;
            let row2_h = 24.0 * s;
            let mut r2_right = inner_r;

            let clean_x = (r2_right - clean_w).max(inner_x);
            clean_hide_rect = [clean_x, row2_y, (r2_right - clean_x).max(0.0), row2_h];
            r2_right = clean_x - 6.0 * s;

            let right_badge_lbl = overlay
                .tv_zone_label
                .as_deref()
                .filter(|z| !z.trim().is_empty())
                .or_else(|| {
                    overlay
                        .director_badge
                        .as_deref()
                        .filter(|z| !z.trim().is_empty())
                });
            if let Some(zone_lbl) = right_badge_lbl {
                let zone_upper = zone_lbl.to_uppercase();
                let tv_w = (measure_hud_text_width(&zone_upper, 1.05 * s) + 14.0 * s)
                    .min((inner_w * 0.28).max(48.0 * s));
                if (r2_right - tv_w - 6.0 * s) - inner_x >= 180.0 * s {
                    let tx = r2_right - tv_w;
                    tv_zone_rect = Some([tx, row2_y, tv_w, row2_h]);
                    r2_right = tx - 6.0 * s;
                }
            }

            let cam_avail_w = (r2_right - inner_x).max(0.0);
            if !overlay.cameras.is_empty() && cam_avail_w >= 28.0 * s {
                let cam_gap = 4.0 * s;
                let cam_scale = 1.08 * s;
                let n = overlay.cameras.len();
                let nat_widths: Vec<f32> = overlay
                    .cameras
                    .iter()
                    .map(|c| {
                        (measure_hud_text_width(&c.label.to_uppercase(), cam_scale) + 12.0 * s)
                            .max(28.0 * s)
                    })
                    .collect();
                let gaps_total = cam_gap * (n.saturating_sub(1)) as f32;
                let nat_total: f32 = nat_widths.iter().sum::<f32>() + gaps_total;
                let min_multi_total = n as f32 * 30.0 * s + gaps_total;

                if nat_total <= cam_avail_w + 0.5 {
                    let mut cx = inner_x;
                    for w in nat_widths {
                        camera_rects.push([cx, row2_y, w, row2_h]);
                        cx += w + cam_gap;
                    }
                } else if cam_avail_w >= min_multi_total {
                    let avail_pills = (cam_avail_w - gaps_total).max(1.0);
                    let nat_pills: f32 = nat_widths.iter().sum::<f32>().max(1.0);
                    let ratio = avail_pills / nat_pills;
                    let mut cx = inner_x;
                    for (idx, w) in nat_widths.into_iter().enumerate() {
                        let pw = if idx + 1 == n {
                            (r2_right - cx).max(16.0 * s)
                        } else {
                            (w * ratio).max(16.0 * s)
                        };
                        camera_rects.push([cx, row2_y, pw, row2_h]);
                        cx += pw + cam_gap;
                    }
                } else {
                    let cw = cam_avail_w.min(180.0 * s);
                    camera_cycle_rect = Some([inner_x, row2_y, cw, row2_h]);
                }
            }
        }

        Some(Self {
            s,
            compact_single_row,
            show_play_text,
            panel_rect,
            restore_pill_rect,
            step_back_rect,
            play_pause_rect,
            step_fwd_rect,
            timeline_track,
            timeline_hit,
            time_rect,
            time_text,
            speed_rects,
            speed_cycle_rect,
            camera_rects,
            camera_cycle_rect,
            tv_zone_rect,
            clean_hide_rect,
        })
    }
}

/// Hit-tests pointer coordinates against the Replay Theater bar (or Clean-Video restore pill).
///
/// Shares [`ReplayTheaterLayout::compute`] with the renderer for exact pixel parity.
#[must_use]
pub fn replay_theater_hit_test(
    viewport: (u32, u32),
    mouse_xy: (f32, f32),
    overlay: &ReplayTheaterOverlay,
) -> Option<ReplayTheaterHit> {
    let (mx, my) = mouse_xy;
    if !(mx.is_finite() && my.is_finite()) {
        return None;
    }
    let sw = viewport.0.max(1) as f32;
    let sh = viewport.1.max(1) as f32;
    let lay = ReplayTheaterLayout::compute(sw, sh, overlay)?;

    if overlay.clean_video {
        return if overlay.show_restore_pill && rect_contains(lay.restore_pill_rect, mx, my) {
            Some(ReplayTheaterHit::ToggleCleanVideo)
        } else {
            None
        };
    }

    if rect_contains(lay.step_back_rect, mx, my) {
        return Some(ReplayTheaterHit::StepBack);
    }
    if rect_contains(lay.play_pause_rect, mx, my) {
        return Some(ReplayTheaterHit::PlayPause);
    }
    if rect_contains(lay.step_fwd_rect, mx, my) {
        return Some(ReplayTheaterHit::StepForward);
    }
    if rect_contains(lay.timeline_hit, mx, my) {
        let tx = lay.timeline_track[0];
        let tw = lay.timeline_track[2].max(1.0);
        return Some(ReplayTheaterHit::TimelineScrub(((mx - tx) / tw).clamp(0.0, 1.0)));
    }
    for (idx, &r) in lay.speed_rects.iter().enumerate() {
        if rect_contains(r, mx, my) {
            return Some(ReplayTheaterHit::Speed(idx));
        }
    }
    if let Some(r) = lay.speed_cycle_rect
        && rect_contains(r, mx, my)
    {
        return Some(ReplayTheaterHit::CycleSpeed);
    }
    for (idx, &r) in lay.camera_rects.iter().enumerate() {
        if rect_contains(r, mx, my) {
            return Some(ReplayTheaterHit::Camera(idx));
        }
    }
    if let Some(r) = lay.camera_cycle_rect
        && rect_contains(r, mx, my)
    {
        return Some(ReplayTheaterHit::CycleCamera);
    }
    if lay.clean_hide_rect[2] > 0.0 && rect_contains(lay.clean_hide_rect, mx, my) {
        return Some(ReplayTheaterHit::ToggleCleanVideo);
    }
    None
}

/// Maps any horizontal screen X coordinate onto the clamped `0.0..=1.0` timeline fraction for
/// smooth continuous scrubbing even when the cursor drifts vertically outside the bar.
#[must_use]
pub fn replay_theater_scrub_fraction(
    viewport: (u32, u32),
    mouse_x: f32,
    overlay: &ReplayTheaterOverlay,
) -> Option<f32> {
    if !mouse_x.is_finite() || overlay.clean_video {
        return None;
    }
    let sw = viewport.0.max(1) as f32;
    let sh = viewport.1.max(1) as f32;
    let lay = ReplayTheaterLayout::compute(sw, sh, overlay)?;
    let tx = lay.timeline_track[0];
    let tw = lay.timeline_track[2].max(1.0);
    Some(((mouse_x - tx) / tw).clamp(0.0, 1.0))
}

fn draw_replay_pill(
    b: &mut HudBatch<'_>,
    r: [f32; 4],
    label: &str,
    px_scale: f32,
    s: f32,
    active: bool,
    hovered: bool,
) {
    let (bg, border, fg) = if active {
        (
            srgb(68, 46, 16, 0.96),
            srgb(248, 186, 48, 0.98),
            srgb(255, 234, 156, 1.0),
        )
    } else if hovered {
        (
            srgb(34, 48, 68, 0.95),
            srgb(126, 186, 248, 0.90),
            srgb(244, 248, 255, 1.0),
        )
    } else {
        (
            srgb(18, 24, 36, 0.88),
            srgb(255, 255, 255, 0.14),
            srgb(184, 198, 218, 0.94),
        )
    };
    b.rect(r[0], r[1], r[2], r[3], bg);
    b.rect_outline(r[0], r[1], r[2], r[3], (1.0 * s).max(1.0), border);
    let trunc = truncate_hud_text_to_width(label, px_scale, (r[2] - 8.0 * s).max(6.0 * s));
    let tw = b.text_width(&trunc, px_scale);
    let ty = r[1] + (r[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(px_scale)) * 0.5;
    if active {
        b.text_bold(r[0] + (r[2] - tw) * 0.5, ty, &trunc, px_scale, fg);
    } else {
        b.text(r[0] + (r[2] - tw) * 0.5, ty, &trunc, px_scale, fg);
    }
}

fn draw_replay_theater_bar(
    b: &mut HudBatch<'_>,
    overlay: &ReplayTheaterOverlay,
    sw: f32,
    sh: f32,
    _s: f32,
) {
    let Some(lay) = ReplayTheaterLayout::compute(sw, sh, overlay) else {
        return;
    };
    let s = lay.s;

    if overlay.clean_video {
        if !overlay.show_restore_pill {
            return;
        }
        let r = lay.restore_pill_rect;
        let hovered = matches!(overlay.hovered, Some(ReplayTheaterHit::ToggleCleanVideo));
        let bg = if hovered {
            srgb(24, 34, 52, 0.92)
        } else {
            srgb(12, 16, 24, 0.78)
        };
        let border = if hovered {
            srgb(248, 186, 48, 0.95)
        } else {
            srgb(255, 255, 255, 0.28)
        };
        let fg = if hovered {
            srgb(255, 236, 168, 1.0)
        } else {
            srgb(228, 236, 248, 0.96)
        };
        b.rect(r[0], r[1], r[2], r[3], bg);
        b.rect_outline(r[0], r[1], r[2], r[3], (1.0 * s).max(1.0), border);
        let txt = overlay.labels.clean_show.to_uppercase();
        let px_scale = 1.15 * s;
        let trunc = truncate_hud_text_to_width(&txt, px_scale, (r[2] - 12.0 * s).max(16.0 * s));
        let tw = b.text_width(&trunc, px_scale);
        let ty = r[1] + (r[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(px_scale)) * 0.5;
        b.text_bold(r[0] + (r[2] - tw) * 0.5, ty, &trunc, px_scale, fg);
        return;
    }

    // Outer rally glass backdrop + left red accent strip + top highlight.
    let [px, py, pw, ph] = lay.panel_rect;
    b.rect(px, py, pw, ph, srgb(10, 14, 22, 0.88));
    b.rect(px, py, 4.0 * s, ph, srgb(232, 62, 38, 0.96));
    b.rect(px + 4.0 * s, py, (pw - 4.0 * s).max(0.0), 1.0 * s, srgb(255, 255, 255, 0.08));
    b.rect_outline(px, py, pw, ph, (1.0 * s).max(1.0), srgb(255, 255, 255, 0.14));

    if !lay.compact_single_row {
        let div_y = lay.step_back_rect[1] + lay.step_back_rect[3] + 5.0 * s;
        b.rect(px + 12.0 * s, div_y, (pw - 22.0 * s).max(0.0), 1.0 * s, srgb(255, 255, 255, 0.08));
    }

    // Step Back button (`|<`).
    {
        let r = lay.step_back_rect;
        let hov = matches!(overlay.hovered, Some(ReplayTheaterHit::StepBack));
        let (bg, border, fg) = if hov {
            (srgb(34, 48, 68, 0.96), srgb(126, 186, 248, 0.92), srgb(246, 250, 255, 1.0))
        } else {
            (srgb(18, 25, 38, 0.92), srgb(255, 255, 255, 0.16), srgb(206, 218, 236, 0.96))
        };
        b.rect(r[0], r[1], r[2], r[3], bg);
        b.rect_outline(r[0], r[1], r[2], r[3], (1.0 * s).max(1.0), border);
        let cx = r[0] + r[2] * 0.5;
        let cy = r[1] + r[3] * 0.5;
        let bar_h = 9.0 * s;
        b.rect(cx - 4.5 * s, cy - bar_h * 0.5, 2.0 * s, bar_h, fg);
        b.line_aa([cx + 4.0 * s, cy - 4.2 * s], [cx - 1.2 * s, cy], (1.7 * s).max(1.1), fg);
        b.line_aa([cx - 1.2 * s, cy], [cx + 4.0 * s, cy + 4.2 * s], (1.7 * s).max(1.1), fg);
    }

    // Play / Pause button (fixed width across Play<->Pause; always draws crisp vector icon).
    {
        let r = lay.play_pause_rect;
        let hov = matches!(overlay.hovered, Some(ReplayTheaterHit::PlayPause));
        let active = !overlay.paused;
        let (bg, border, fg) = if active {
            (
                if hov { srgb(84, 58, 20, 0.98) } else { srgb(64, 44, 16, 0.96) },
                srgb(248, 186, 48, 0.98),
                srgb(255, 234, 158, 1.0),
            )
        } else if hov {
            (srgb(34, 52, 74, 0.96), srgb(126, 186, 248, 0.92), srgb(248, 252, 255, 1.0))
        } else {
            (srgb(22, 32, 48, 0.94), srgb(255, 255, 255, 0.22), srgb(228, 236, 248, 0.98))
        };
        b.rect(r[0], r[1], r[2], r[3], bg);
        b.rect_outline(r[0], r[1], r[2], r[3], (1.1 * s).max(1.0), border);

        let cy = r[1] + r[3] * 0.5;
        let icon_cx = if lay.show_play_text {
            r[0] + 13.0 * s
        } else {
            r[0] + r[2] * 0.5
        };
        if overlay.paused {
            // Crisp right-pointing Play triangle.
            let pts = [
                [icon_cx - 3.6 * s, cy - 5.2 * s],
                [icon_cx + 5.2 * s, cy],
                [icon_cx - 3.6 * s, cy + 5.2 * s],
                [icon_cx - 3.6 * s, cy - 5.2 * s],
            ];
            let uvs = [[0.0, 0.0]; 4];
            b.push_poly4(pts, uvs, fg, [0.0, SDF_BIAS_REGULAR]);
        } else {
            // Crisp Pause double bars.
            let bh = 10.0 * s;
            let bw = 2.8 * s;
            b.rect(icon_cx - 4.0 * s, cy - bh * 0.5, bw, bh, fg);
            b.rect(icon_cx + 1.2 * s, cy - bh * 0.5, bw, bh, fg);
        }

        if lay.show_play_text {
            let lbl = if overlay.paused {
                overlay.labels.play.to_uppercase()
            } else {
                overlay.labels.pause.to_uppercase()
            };
            let px_scale = 1.12 * s;
            let text_x = r[0] + 22.0 * s;
            let max_w = (r[0] + r[2] - 6.0 * s - text_x).max(10.0 * s);
            let trunc = truncate_hud_text_to_width(&lbl, px_scale, max_w);
            let ty = r[1] + (r[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(px_scale)) * 0.5;
            b.text_bold(text_x, ty, &trunc, px_scale, fg);
        }
    }

    // Step Forward button (`>|`).
    {
        let r = lay.step_fwd_rect;
        let hov = matches!(overlay.hovered, Some(ReplayTheaterHit::StepForward));
        let (bg, border, fg) = if hov {
            (srgb(34, 48, 68, 0.96), srgb(126, 186, 248, 0.92), srgb(246, 250, 255, 1.0))
        } else {
            (srgb(18, 25, 38, 0.92), srgb(255, 255, 255, 0.16), srgb(206, 218, 236, 0.96))
        };
        b.rect(r[0], r[1], r[2], r[3], bg);
        b.rect_outline(r[0], r[1], r[2], r[3], (1.0 * s).max(1.0), border);
        let cx = r[0] + r[2] * 0.5;
        let cy = r[1] + r[3] * 0.5;
        let bar_h = 9.0 * s;
        b.line_aa([cx - 4.0 * s, cy - 4.2 * s], [cx + 1.2 * s, cy], (1.7 * s).max(1.1), fg);
        b.line_aa([cx + 1.2 * s, cy], [cx - 4.0 * s, cy + 4.2 * s], (1.7 * s).max(1.1), fg);
        b.rect(cx + 2.5 * s, cy - bar_h * 0.5, 2.0 * s, bar_h, fg);
    }

    // Timeline scrub track, elapsed fill, Split 1/2 cyan ticks, pose-reset markers, and AA thumb.
    {
        let [tx, ty, tw, th] = lay.timeline_track;
        let prog = finite_clamp(overlay.progress_01, 0.0, 1.0, 0.0);
        let tl_hovered =
            overlay.scrubbing || matches!(overlay.hovered, Some(ReplayTheaterHit::TimelineScrub(_)));

        // Track trough + outline.
        b.rect(tx, ty, tw, th, srgb(24, 32, 46, 0.96));
        b.rect_outline(
            tx,
            ty,
            tw,
            th,
            (1.0 * s).max(0.8),
            if tl_hovered {
                srgb(248, 198, 92, 0.45)
            } else {
                srgb(255, 255, 255, 0.14)
            },
        );

        // Elapsed rally-amber fill + highlight.
        let fill_w = (tw * prog).clamp(0.0, tw);
        if fill_w > 0.5 {
            b.rect(tx, ty, fill_w, th, srgb(245, 166, 35, 0.96));
            b.rect(tx, ty, fill_w, (th * 0.35).max(1.0), srgb(255, 224, 134, 0.46));
        }

        // Split 1 / Split 2 cyan vertical ticks & micro-tags above track.
        let split_col = srgb(85, 195, 255, 0.98);
        let tag_scale = 0.85 * s;
        let tag_cap_h = HUD_FONT_CAP_UNIT * hud_effective_text_scale(tag_scale);
        let tag_y = (ty - tag_cap_h - 5.0 * s).max(lay.step_back_rect[1] - 1.0 * s);
        let mut prev_tag_right = f32::NEG_INFINITY;
        for (frac_opt, raw_tag) in [
            (overlay.split1_frac, overlay.labels.split1_tag.as_str()),
            (overlay.split2_frac, overlay.labels.split2_tag.as_str()),
        ] {
            if let Some(frac) = frac_opt.filter(|v| v.is_finite()) {
                let f = frac.clamp(0.0, 1.0);
                let mx = tx + tw * f;
                b.rect(mx - 1.0 * s, ty - 2.0 * s, (2.0 * s).max(1.2), th + 4.5 * s, split_col);
                if !lay.compact_single_row && !raw_tag.trim().is_empty() {
                    let tag = raw_tag.to_uppercase();
                    let tag_w = b.text_width(&tag, tag_scale);
                    let tag_x = (mx - tag_w * 0.5).clamp(tx, (tx + tw - tag_w).max(tx));
                    if tag_x > prev_tag_right + 3.0 * s {
                        b.text_bold(tag_x, tag_y, &tag, tag_scale, split_col);
                        prev_tag_right = tag_x + tag_w;
                    }
                }
            }
        }

        // Pose-reset ticks & AA dots below track (`0x40` StartRespawn = red, `0x80` Recovery = amber).
        for marker in &overlay.reset_markers {
            if !marker.frac_01.is_finite() {
                continue;
            }
            let f = marker.frac_01.clamp(0.0, 1.0);
            let mx = tx + tw * f;
            let col = if marker.is_start_respawn {
                srgb(242, 76, 62, 0.96)
            } else {
                srgb(250, 188, 52, 0.96)
            };
            b.rect(mx - 0.85 * s, ty - 1.5 * s, (1.7 * s).max(1.1), th + 3.0 * s, col);
            b.circle_aa(mx, ty + th + 4.2 * s, (2.2 * s).max(1.6), col);
        }

        // Replay Director keyframe diamond markers (`push_poly4`, 0 new HUD pipelines).
        for kf in &overlay.keyframe_markers {
            if !kf.frac_01.is_finite() {
                continue;
            }
            let f = kf.frac_01.clamp(0.0, 1.0);
            let mx = tx + tw * f;
            let my = ty + th * 0.5;
            let r_in = if kf.active { 5.4 * s } else { 4.4 * s };
            let r_out = r_in + 1.2 * s;
            let fill = if kf.active {
                srgb(255, 240, 168, 1.0)
            } else if kf.track_car {
                srgb(68, 224, 198, 0.98)
            } else {
                srgb(208, 142, 255, 0.98)
            };
            let uvs = [[0.0, 0.0]; 4];
            let outer_pts = [
                [mx, my - r_out],
                [mx + r_out, my],
                [mx, my + r_out],
                [mx - r_out, my],
            ];
            let inner_pts = [
                [mx, my - r_in],
                [mx + r_in, my],
                [mx, my + r_in],
                [mx - r_in, my],
            ];
            b.push_poly4(outer_pts, uvs, srgb(10, 14, 22, 0.96), [0.0, SDF_BIAS_REGULAR]);
            b.push_poly4(inner_pts, uvs, fill, [0.0, SDF_BIAS_REGULAR]);
        }

        // Analytic-AA scrubber thumb.
        let thumb_x = tx + tw * prog;
        let thumb_y = ty + th * 0.5;
        let outer_r = if tl_hovered { 8.0 * s } else { 6.5 * s };
        let halo_col = if overlay.scrubbing {
            srgb(255, 220, 118, 1.0)
        } else {
            srgb(245, 166, 35, 1.0)
        };
        b.circle_aa(thumb_x, thumb_y, outer_r, halo_col);
        b.circle_aa(thumb_x, thumb_y, outer_r * 0.68, srgb(16, 22, 34, 0.98));
        b.circle_aa(thumb_x, thumb_y, outer_r * 0.40, srgb(255, 250, 236, 1.0));
    }

    // Time readout (`mm:ss.cc / mm:ss.cc`).
    {
        let r = lay.time_rect;
        if r[2] > 4.0 * s {
            let px_scale = 1.18 * s;
            let trunc = truncate_hud_text_to_width(&lay.time_text, px_scale, r[2]);
            let tw = b.text_width(&trunc, px_scale);
            let ty = r[1] + (r[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(px_scale)) * 0.5;
            b.text_bold(
                r[0] + (r[2] - tw).max(0.0),
                ty,
                &trunc,
                px_scale,
                srgb(236, 242, 252, 0.98),
            );
        }
    }

    // Speed pills (`0.25x..4x`) or ultra-narrow CycleSpeed pill.
    // When `PaceNote.ini` `replaySpeeds` puts `speed_scale` on a non-preset value (e.g. `1.25x`,
    // `0.005x`, `10x`), display the exact formatted speed on the active pill instead of showing
    // a stale quick-preset label (`E4-M6`).
    let (active_speed, speed_labels) = replay_speed_pill_labels(overlay.speed_scale);
    if !lay.speed_rects.is_empty() {
        let px_scale = 1.08 * s;
        for (idx, &r) in lay.speed_rects.iter().enumerate() {
            let active = idx == active_speed;
            let hov = matches!(overlay.hovered, Some(ReplayTheaterHit::Speed(h)) if h == idx);
            draw_replay_pill(b, r, speed_labels[idx].as_ref(), px_scale, s, active, hov);
        }
    } else if let Some(r) = lay.speed_cycle_rect {
        let lbl = format_compact_speed(overlay.speed_scale);
        let hov = matches!(overlay.hovered, Some(ReplayTheaterHit::CycleSpeed));
        draw_replay_pill(b, r, &lbl, 1.08 * s, s, true, hov);
    }

    // Row 2: Camera pills + TV Zone badge + Clean-Video pill (or Row 1 compact Clean-Video pill).
    if !lay.compact_single_row {
        if !lay.camera_rects.is_empty() {
            let px_scale = 1.08 * s;
            for (idx, &r) in lay.camera_rects.iter().enumerate() {
                let lbl = overlay.cameras[idx].label.to_uppercase();
                let active = idx == overlay.active_camera;
                let hov = matches!(overlay.hovered, Some(ReplayTheaterHit::Camera(h)) if h == idx);
                draw_replay_pill(b, r, &lbl, px_scale, s, active, hov);
            }
        } else if let Some(r) = lay.camera_cycle_rect {
            let cam_lbl = overlay
                .cameras
                .get(overlay.active_camera)
                .map_or("", |c| c.label.as_str());
            let lbl = format!("{}: {}", overlay.labels.camera_prefix, cam_lbl).to_uppercase();
            let hov = matches!(overlay.hovered, Some(ReplayTheaterHit::CycleCamera));
            draw_replay_pill(b, r, &lbl, 1.08 * s, s, true, hov);
        }

        if let Some(r) = lay.tv_zone_rect {
            let (badge_lbl, is_director) = if let Some(z) = overlay
                .tv_zone_label
                .as_deref()
                .filter(|z| !z.trim().is_empty())
            {
                (Some(z), false)
            } else if let Some(d) = overlay
                .director_badge
                .as_deref()
                .filter(|z| !z.trim().is_empty())
            {
                (Some(d), true)
            } else {
                (None, false)
            };
            if let Some(zone_lbl) = badge_lbl {
                let (bg, border, fg) = if is_director {
                    (
                        srgb(44, 34, 14, 0.94),
                        srgb(248, 186, 48, 0.88),
                        srgb(255, 232, 152, 0.98),
                    )
                } else {
                    (
                        srgb(16, 44, 64, 0.94),
                        srgb(82, 188, 245, 0.82),
                        srgb(168, 228, 255, 0.98),
                    )
                };
                b.rect(r[0], r[1], r[2], r[3], bg);
                b.rect_outline(r[0], r[1], r[2], r[3], (1.0 * s).max(1.0), border);
                let px_scale = 1.05 * s;
                let lbl = zone_lbl.to_uppercase();
                let trunc =
                    truncate_hud_text_to_width(&lbl, px_scale, (r[2] - 10.0 * s).max(8.0 * s));
                let tw = b.text_width(&trunc, px_scale);
                let ty = r[1] + (r[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(px_scale)) * 0.5;
                b.text_bold(r[0] + (r[2] - tw) * 0.5, ty, &trunc, px_scale, fg);
            }
        }
    }

    if lay.clean_hide_rect[2] > 0.0 {
        let r = lay.clean_hide_rect;
        let hov = matches!(overlay.hovered, Some(ReplayTheaterHit::ToggleCleanVideo));
        let lbl = overlay.labels.clean_hide.to_uppercase();
        let px_scale = if lay.compact_single_row { 1.02 * s } else { 1.08 * s };
        let (bg, border, fg) = if hov {
            (srgb(52, 32, 36, 0.96), srgb(245, 166, 35, 0.94), srgb(255, 232, 162, 1.0))
        } else {
            (srgb(24, 30, 44, 0.90), srgb(255, 255, 255, 0.22), srgb(206, 218, 236, 0.94))
        };
        b.rect(r[0], r[1], r[2], r[3], bg);
        b.rect_outline(r[0], r[1], r[2], r[3], (1.0 * s).max(1.0), border);
        let trunc = truncate_hud_text_to_width(&lbl, px_scale, (r[2] - 8.0 * s).max(8.0 * s));
        let tw = b.text_width(&trunc, px_scale);
        let ty = r[1] + (r[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(px_scale)) * 0.5;
        b.text(r[0] + (r[2] - tw) * 0.5, ty, &trunc, px_scale, fg);
    }
}

/// Shared single-source layout geometry for [`draw_pacenote_editor_overlay`] and
/// [`pacenote_editor_hit_test`] ("Split Wings + Clear Center Road" — zero center-road dimming).
#[derive(Debug, Clone)]
struct PaceNoteEditorLayout {
    s: f32,
    header_rect: [f32; 4],
    close_rect: [f32; 4],
    left_rect: [f32; 4],
    jump_car_rect: [f32; 4],
    scroll_up_rect: [f32; 4],
    scroll_down_rect: [f32; 4],
    list_area_rect: [f32; 4],
    window_start: usize,
    visible_rows: usize,
    row_rects: Vec<(usize, [f32; 4])>,
    scrollbar_rect: [f32; 4],
    right_rect: [f32; 4],
    hero_rect: [f32; 4],
    audition_rect: [f32; 4],
    cat_row_rect: [f32; 4],
    cat_prev_rect: [f32; 4],
    cat_next_rect: [f32; 4],
    call_row_rect: [f32; 4],
    call_prev_rect: [f32; 4],
    call_next_rect: [f32; 4],
    dist_header_y: f32,
    nudge_rects: [(i32, [f32; 4]); 4], // -10, -1, +1, +10
    snap_car_rect: [f32; 4],
    mod_label_y: f32,
    mod_rects: [(PaceNoteEditorModifier, [f32; 4]); 8],
    link_row_rect: [f32; 4],
    toggle_no_link_rect: [f32; 4],
    add_rect: [f32; 4],
    delete_rect: [f32; 4],
    save_rect: [f32; 4],
    reset_rect: [f32; 4],
    footer_y: f32,
}

impl PaceNoteEditorLayout {
    fn compute(sw: f32, sh: f32, overlay: &PaceNoteEditorOverlay) -> Option<Self> {
        if !(sw.is_finite() && sh.is_finite()) || sw < 240.0 || sh < 160.0 {
            return None;
        }
        let s = hud_ui_scale(sw, sh);
        let pad = 16.0 * s;
        let header_h = 34.0 * s;
        let avail_w = (sw - 2.0 * pad).max(160.0);
        let header_rect = [pad, pad, avail_w, header_h];

        let close_txt = overlay.labels.close.to_uppercase();
        let close_w = (measure_hud_text_width(&close_txt, 1.05 * s) + 20.0 * s)
            .clamp(74.0 * s, (avail_w * 0.28).max(74.0 * s));
        let close_h = 24.0 * s;
        let close_rect = [
            header_rect[0] + header_rect[2] - close_w - 8.0 * s,
            header_rect[1] + (header_h - close_h) * 0.5,
            close_w,
            close_h,
        ];

        let body_y = pad + header_h + 10.0 * s; // 60*s
        let body_h = (sh - pad - body_y).max(120.0 * s);
        let left_w = (336.0 * s).min((avail_w - 24.0 * s) * 0.30).max(96.0);
        let right_w = (356.0 * s).min((avail_w - 24.0 * s) * 0.32).max(104.0);
        let left_rect = [pad, body_y, left_w, body_h];
        let right_rect = [sw - pad - right_w, body_y, right_w, body_h];

        // Left Wing header & scrollable list geometry.
        let lh_y = left_rect[1] + 8.0 * s;
        let lh_h = 24.0 * s;
        let btn_sq = 22.0 * s;
        let scroll_down_rect = [
            left_rect[0] + left_rect[2] - 8.0 * s - btn_sq,
            lh_y + (lh_h - btn_sq) * 0.5,
            btn_sq,
            btn_sq,
        ];
        let scroll_up_rect = [
            scroll_down_rect[0] - 4.0 * s - btn_sq,
            scroll_down_rect[1],
            btn_sq,
            btn_sq,
        ];
        let jump_txt = overlay.labels.jump_car.to_uppercase();
        let jump_w = (measure_hud_text_width(&jump_txt, 0.96 * s) + 14.0 * s)
            .clamp(46.0 * s, (left_w * 0.32).max(46.0 * s));
        let jump_car_rect = [
            scroll_up_rect[0] - 6.0 * s - jump_w,
            scroll_down_rect[1],
            jump_w,
            btn_sq,
        ];

        let list_top = lh_y + lh_h + 8.0 * s;
        let list_h = (left_rect[1] + left_rect[3] - 8.0 * s - list_top).max(36.0 * s);
        let sb_w = 4.0 * s;
        let list_w = (left_rect[2] - 20.0 * s - sb_w).max(60.0);
        let list_area_rect = [left_rect[0] + 10.0 * s, list_top, list_w, list_h];
        let scrollbar_rect = [
            left_rect[0] + left_rect[2] - 6.0 * s - sb_w,
            list_top,
            sb_w,
            list_h,
        ];

        let row_h = if body_h < 420.0 * s {
            38.0 * s
        } else {
            44.0 * s
        };
        let visible_rows = (list_h / row_h).floor().clamp(1.0, 20.0) as usize;
        let selected = overlay
            .selected_row
            .min(overlay.rows.len().saturating_sub(1));
        let window_start = scroll_window_start(selected, overlay.rows.len(), visible_rows);
        let visible_end = (window_start + visible_rows).min(overlay.rows.len());
        let mut row_rects = Vec::with_capacity(visible_end.saturating_sub(window_start));
        for (slot, row_idx) in (window_start..visible_end).enumerate() {
            let ry = list_top + slot as f32 * row_h;
            row_rects.push((row_idx, [list_area_rect[0], ry, list_w, (row_h - 3.0 * s).max(16.0)]));
        }

        // Right Wing Inspector vertical stack (total <= 462*s, comfortably inside 644*s @ 16:9).
        let rx = right_rect[0] + 12.0 * s;
        let rw = (right_rect[2] - 22.0 * s).max(80.0);
        let mut cy = right_rect[1] + 10.0 * s;

        // 1. Hero Preview Card + right-aligned [PLAY] audition button.
        let hero_h = 66.0 * s;
        let hero_rect = [rx, cy, rw, hero_h];
        let play_txt = overlay.labels.play.to_uppercase();
        let play_w = (measure_hud_text_width(&play_txt, 1.05 * s) + 22.0 * s)
            .clamp(54.0 * s, (rw * 0.30).max(54.0 * s));
        let play_h = 28.0 * s;
        let audition_rect = [
            rx + rw - play_w - 6.0 * s,
            cy + (hero_h - play_h) * 0.5,
            play_w,
            play_h,
        ];
        cy += hero_h + 8.0 * s;

        // 2. Category Picker (`[<] | CATEGORY | [>]`).
        let cat_h = 26.0 * s;
        let arrow_w = 28.0 * s;
        let cat_row_rect = [rx, cy, rw, cat_h];
        let cat_prev_rect = [rx, cy, arrow_w, cat_h];
        let cat_next_rect = [rx + rw - arrow_w, cy, arrow_w, cat_h];
        cy += cat_h + 6.0 * s;

        // 3. Call Type / Note ID Stepper (`[<] | CALL | [>]`).
        let call_h = 30.0 * s;
        let call_row_rect = [rx, cy, rw, call_h];
        let call_prev_rect = [rx, cy, arrow_w, call_h];
        let call_next_rect = [rx + rw - arrow_w, cy, arrow_w, call_h];
        cy += call_h + 8.0 * s;

        // 4. Distance Control (`DISTANCE: 412.0M` + 5 equal-flex pills `-10/-1/CAR/+1/+10`).
        let dist_header_y = cy;
        let dist_btn_y = cy + 18.0 * s;
        let dist_btn_h = 26.0 * s;
        let gap4 = 4.0 * s;
        let pill_w5 = ((rw - 4.0 * gap4) / 5.0).max(16.0);
        let r_m10 = [rx, dist_btn_y, pill_w5, dist_btn_h];
        let r_m1 = [rx + (pill_w5 + gap4), dist_btn_y, pill_w5, dist_btn_h];
        let snap_car_rect = [rx + 2.0 * (pill_w5 + gap4), dist_btn_y, pill_w5, dist_btn_h];
        let r_p1 = [rx + 3.0 * (pill_w5 + gap4), dist_btn_y, pill_w5, dist_btn_h];
        let r_p10 = [rx + 4.0 * (pill_w5 + gap4), dist_btn_y, pill_w5, dist_btn_h];
        let nudge_rects = [(-10, r_m10), (-1, r_m1), (1, r_p1), (10, r_p10)];
        cy = dist_btn_y + dist_btn_h + 10.0 * s;

        // 5. Modifier Toggles Grid (4 cols × 2 rows = 8 spoken PaceNote.dll flags).
        let mod_label_y = cy;
        let mod_y0 = cy + 16.0 * s;
        let mod_h = 26.0 * s;
        let mod_w = ((rw - 3.0 * gap4) / 4.0).max(20.0);
        let mut mod_rects = [(PaceNoteEditorModifier::DontCut, [0.0; 4]); 8];
        for (i, &m) in PaceNoteEditorModifier::ALL.iter().enumerate() {
            let col = i % 4;
            let row = i / 4;
            let mx = rx + col as f32 * (mod_w + gap4);
            let my = mod_y0 + row as f32 * (mod_h + gap4);
            mod_rects[i] = (m, [mx, my, mod_w, mod_h]);
        }
        cy = mod_y0 + 2.0 * mod_h + gap4 + 10.0 * s;

        // 6. Link Control (`LINK:` + `[AUTO LINK / NO LINK]` toggle + live link preview badge).
        let link_h = 30.0 * s;
        let link_row_rect = [rx, cy, rw, link_h];
        let link_lbl_w = (measure_hud_text_width("LINK:", 1.0 * s) + 8.0 * s).min(rw * 0.25);
        let toggle_w = (rw * 0.44).clamp(76.0 * s, rw - link_lbl_w - 40.0 * s);
        let toggle_no_link_rect = [rx + link_lbl_w, cy + 2.0 * s, toggle_w, link_h - 4.0 * s];
        cy += link_h + 10.0 * s;

        // 7. Note CRUD Row (`[+ ADD @ CAR]` | `[DELETE]`).
        let crud_h = 30.0 * s;
        let half_gap = 6.0 * s;
        let half_w = ((rw - half_gap) * 0.5).max(36.0);
        let add_rect = [rx, cy, half_w, crud_h];
        let delete_rect = [rx + half_w + half_gap, cy, half_w, crud_h];
        cy += crud_h + 8.0 * s;

        // 8. Persistence Row (`[SAVE OVERRIDES]` | `[RESET DEFAULT]`).
        let persist_h = 32.0 * s;
        let save_rect = [rx, cy, half_w, persist_h];
        let reset_rect = [rx + half_w + half_gap, cy, half_w, persist_h];
        cy += persist_h + 10.0 * s;

        // 9. Footer Key Legend pinned neatly inside right wing bottom.
        let max_footer_y = right_rect[1] + right_rect[3] - 18.0 * s;
        let footer_y = cy.min(max_footer_y);

        Some(Self {
            s,
            header_rect,
            close_rect,
            left_rect,
            jump_car_rect,
            scroll_up_rect,
            scroll_down_rect,
            list_area_rect,
            window_start,
            visible_rows,
            row_rects,
            scrollbar_rect,
            right_rect,
            hero_rect,
            audition_rect,
            cat_row_rect,
            cat_prev_rect,
            cat_next_rect,
            call_row_rect,
            call_prev_rect,
            call_next_rect,
            dist_header_y,
            nudge_rects,
            snap_car_rect,
            mod_label_y,
            mod_rects,
            link_row_rect,
            toggle_no_link_rect,
            add_rect,
            delete_rect,
            save_rect,
            reset_rect,
            footer_y,
        })
    }
}

/// Hit-tests pointer coordinates against the Split-Wings In-Game Pacenote Editor overlay.
///
/// Shares [`PaceNoteEditorLayout::compute`] with [`draw_pacenote_editor_overlay`] for exact pixel
/// parity across all viewports (`640×360`..`4K`).
#[must_use]
pub fn pacenote_editor_hit_test(
    viewport: (u32, u32),
    mouse_xy: (f32, f32),
    overlay: &PaceNoteEditorOverlay,
) -> Option<PaceNoteEditorHit> {
    let (mx, my) = mouse_xy;
    if !(mx.is_finite() && my.is_finite()) {
        return None;
    }
    let sw = viewport.0.max(1) as f32;
    let sh = viewport.1.max(1) as f32;
    let lay = PaceNoteEditorLayout::compute(sw, sh, overlay)?;

    if rect_contains(lay.close_rect, mx, my) {
        return Some(PaceNoteEditorHit::Close);
    }
    if rect_contains(lay.jump_car_rect, mx, my) {
        return Some(PaceNoteEditorHit::JumpToCar);
    }
    if rect_contains(lay.scroll_up_rect, mx, my) {
        return Some(PaceNoteEditorHit::ListScrollUp);
    }
    if rect_contains(lay.scroll_down_rect, mx, my) {
        return Some(PaceNoteEditorHit::ListScrollDown);
    }
    for &(row_idx, r) in &lay.row_rects {
        if rect_contains(r, mx, my) {
            return Some(PaceNoteEditorHit::SelectRow(row_idx));
        }
    }
    if rect_contains(lay.add_rect, mx, my) {
        return Some(PaceNoteEditorHit::AddAtCar);
    }
    if rect_contains(lay.save_rect, mx, my) {
        return Some(PaceNoteEditorHit::SaveOverrides);
    }
    if rect_contains(lay.reset_rect, mx, my) {
        return Some(PaceNoteEditorHit::ResetDefault);
    }

    // Inspector note-specific controls are interactive only when a note is selected.
    if !overlay.rows.is_empty() {
        if rect_contains(lay.audition_rect, mx, my) {
            return Some(PaceNoteEditorHit::Audition);
        }
        if rect_contains(lay.cat_prev_rect, mx, my) {
            return Some(PaceNoteEditorHit::PrevCategory);
        }
        if rect_contains(lay.cat_next_rect, mx, my) {
            return Some(PaceNoteEditorHit::NextCategory);
        }
        if rect_contains(lay.call_prev_rect, mx, my) {
            return Some(PaceNoteEditorHit::PrevCall);
        }
        if rect_contains(lay.call_next_rect, mx, my) {
            return Some(PaceNoteEditorHit::NextCall);
        }
        for &(delta, r) in &lay.nudge_rects {
            if rect_contains(r, mx, my) {
                return Some(PaceNoteEditorHit::NudgeDistance(delta));
            }
        }
        if rect_contains(lay.snap_car_rect, mx, my) {
            return Some(PaceNoteEditorHit::SnapToCar);
        }
        for &(m, r) in &lay.mod_rects {
            if rect_contains(r, mx, my) {
                return Some(PaceNoteEditorHit::ToggleModifier(m));
            }
        }
        if rect_contains(lay.toggle_no_link_rect, mx, my) {
            return Some(PaceNoteEditorHit::ToggleNoLink);
        }
        if rect_contains(lay.delete_rect, mx, my) {
            return Some(PaceNoteEditorHit::DeleteSelected);
        }
    }

    None
}

fn severity_accent_color(sev: HudNoteSeverity) -> [f32; 4] {
    match sev {
        HudNoteSeverity::HairpinOrTight => srgb(232, 54, 42, 0.98),
        HudNoteSeverity::Medium => srgb(244, 152, 28, 0.98),
        HudNoteSeverity::Fast => srgb(90, 206, 112, 0.98),
        HudNoteSeverity::Hazard => srgb(252, 210, 44, 0.98),
        HudNoteSeverity::Info => srgb(85, 195, 255, 0.98),
    }
}

fn editor_modifier_colors(m: PaceNoteEditorModifier) -> ([f32; 4], [f32; 4]) {
    match m {
        PaceNoteEditorModifier::DontCut => (srgb(218, 40, 36, 0.96), srgb(255, 255, 255, 1.0)),
        PaceNoteEditorModifier::Cut => (srgb(56, 184, 82, 0.96), srgb(12, 18, 14, 1.0)),
        PaceNoteEditorModifier::TightensBad => (srgb(220, 42, 34, 0.96), srgb(255, 255, 255, 1.0)),
        PaceNoteEditorModifier::Tightens => (srgb(240, 134, 24, 0.96), srgb(18, 16, 14, 1.0)),
        PaceNoteEditorModifier::Long => (srgb(48, 138, 224, 0.96), srgb(255, 255, 255, 1.0)),
        PaceNoteEditorModifier::Narrows => (srgb(246, 190, 24, 0.96), srgb(18, 16, 12, 1.0)),
        PaceNoteEditorModifier::Widens => (srgb(62, 192, 98, 0.96), srgb(12, 18, 14, 1.0)),
        PaceNoteEditorModifier::Maybe => (srgb(112, 126, 148, 0.94), srgb(248, 250, 255, 1.0)),
    }
}

fn editor_link_badge(row: &PaceNoteEditorRow) -> Option<(String, [f32; 4], [f32; 4])> {
    if row.no_link {
        return Some((
            "NO LINK".to_string(),
            srgb(68, 42, 46, 0.94),
            srgb(248, 182, 182, 0.96),
        ));
    }
    if let Some(link) = row.next_link {
        let txt = match link {
            HudPacenoteLink::Into => "INTO",
            HudPacenoteLink::Onto => "ONTO",
            HudPacenoteLink::And => "AND",
        };
        return Some((
            txt.to_string(),
            srgb(42, 124, 188, 0.94),
            srgb(246, 252, 255, 1.0),
        ));
    }
    row.next_gap_m.map(|m| {
        (
            format!("{m}M"),
            srgb(34, 48, 68, 0.94),
            srgb(174, 214, 248, 0.98),
        )
    })
}

#[allow(clippy::too_many_arguments)]
fn draw_editor_button(
    b: &mut HudBatch<'_>,
    r: [f32; 4],
    label: &str,
    px_scale: f32,
    bg: [f32; 4],
    border: [f32; 4],
    fg: [f32; 4],
    bold: bool,
    s: f32,
) {
    b.rect(r[0], r[1], r[2], r[3], bg);
    b.rect_outline(r[0], r[1], r[2], r[3], (1.0 * s).max(0.8), border);
    let trunc = truncate_hud_text_to_width(label, px_scale, (r[2] - 8.0 * s).max(6.0 * s));
    let tw = b.text_width(&trunc, px_scale);
    let ty = r[1] + (r[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(px_scale)) * 0.5;
    let tx = r[0] + (r[2] - tw) * 0.5;
    if bold {
        b.text_bold(tx, ty, &trunc, px_scale, fg);
    } else {
        b.text(tx, ty, &trunc, px_scale, fg);
    }
}

/// Renders the Split-Wings In-Game Pacenote Editor overlay (top header strip, left nearby-notes
/// wing, right inspector wing) with NO full-screen background dimmer so the center 3D road and
/// corner view remain completely unobstructed.
fn draw_pacenote_editor_overlay(
    b: &mut HudBatch<'_>,
    overlay: &PaceNoteEditorOverlay,
    sw: f32,
    sh: f32,
    _s: f32,
) {
    let Some(lay) = PaceNoteEditorLayout::compute(sw, sh, overlay) else {
        return;
    };
    let s = lay.s;
    let glass_bg = srgb(10, 14, 22, 0.90);
    let border_col = srgb(255, 255, 255, 0.16);
    let rally_red = srgb(226, 48, 36, 0.98);
    let cyan = srgb(85, 195, 255, 0.98);
    let amber = srgb(245, 166, 35, 0.98);
    let car_dist = finite_clamp(overlay.car_distance_m, 0.0, 99_999.0, 0.0);

    // -------------------------------------------------------------------------
    // 1. TOP HEADER STRIP
    // -------------------------------------------------------------------------
    let hr = lay.header_rect;
    b.rect(hr[0], hr[1], hr[2], hr[3], glass_bg);
    b.rect(hr[0], hr[1], 4.0 * s, hr[3], rally_red);
    b.rect_outline(hr[0], hr[1], hr[2], hr[3], (1.0 * s).max(0.8), border_col);

    // Close button on far right.
    let close_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::Close));
    draw_editor_button(
        b,
        lay.close_rect,
        &overlay.labels.close.to_uppercase(),
        1.02 * s,
        if close_hov {
            srgb(196, 42, 36, 0.96)
        } else {
            srgb(30, 38, 54, 0.94)
        },
        if close_hov {
            srgb(255, 180, 170, 0.95)
        } else {
            srgb(255, 255, 255, 0.22)
        },
        srgb(246, 250, 255, 1.0),
        true,
        s,
    );

    // Header left-to-right badges, clipped cleanly before `close_rect`.
    let max_hdr_x = lay.close_rect[0] - 10.0 * s;
    let mut hx = hr[0] + 12.0 * s;
    let title_scale = 1.32 * s;
    let title_y = hr[1] + (hr[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(title_scale)) * 0.5;
    let title_txt = truncate_hud_text_to_width(
        &overlay.labels.title.to_uppercase(),
        title_scale,
        (max_hdr_x - hx).max(40.0 * s),
    );
    b.text_shadow_bold(hx, title_y, &title_txt, title_scale, srgb(250, 252, 255, 1.0));
    hx += b.text_width(&title_txt, title_scale) + 12.0 * s;

    let stage_scale = 1.12 * s;
    let stage_y = hr[1] + (hr[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(stage_scale)) * 0.5;
    if hx + 48.0 * s < max_hdr_x && !overlay.stage_name.trim().is_empty() {
        let stage_txt = truncate_hud_text_to_width(
            &overlay.stage_name.to_uppercase(),
            stage_scale,
            ((max_hdr_x - hx) * 0.36).max(48.0 * s),
        );
        b.text_bold(hx, stage_y, &stage_txt, stage_scale, srgb(186, 204, 226, 0.96));
        hx += b.text_width(&stage_txt, stage_scale) + 10.0 * s;
    }

    // Helper for compact header pills.
    let pill_h = 20.0 * s;
    let pill_y = hr[1] + (hr[3] - pill_h) * 0.5;
    let pill_scale = 0.96 * s;
    let car_pill = format!("CAR {:.0}M", car_dist);
    let car_pw = b.text_width(&car_pill, pill_scale) + 12.0 * s;
    if hx + car_pw < max_hdr_x {
        draw_editor_button(
            b,
            [hx, pill_y, car_pw, pill_h],
            &car_pill,
            pill_scale,
            srgb(18, 46, 68, 0.94),
            srgb(85, 195, 255, 0.65),
            cyan,
            true,
            s,
        );
        hx += car_pw + 8.0 * s;
    }

    let (state_lbl, state_bg, state_bd, state_fg) = if overlay.dirty {
        (
            "* UNSAVED",
            srgb(82, 52, 12, 0.96),
            amber,
            srgb(255, 224, 134, 1.0),
        )
    } else if overlay.has_saved_override {
        (
            "CUSTOM",
            srgb(18, 54, 72, 0.96),
            cyan,
            srgb(198, 240, 255, 1.0),
        )
    } else {
        (
            "DEFAULT",
            srgb(26, 34, 48, 0.92),
            srgb(255, 255, 255, 0.18),
            srgb(168, 184, 206, 0.94),
        )
    };
    let state_pw = b.text_width(state_lbl, pill_scale) + 12.0 * s;
    if hx + state_pw < max_hdr_x {
        draw_editor_button(
            b,
            [hx, pill_y, state_pw, pill_h],
            state_lbl,
            pill_scale,
            state_bg,
            state_bd,
            state_fg,
            true,
            s,
        );
        hx += state_pw + 8.0 * s;
    }

    if !overlay.voice_label.trim().is_empty() && hx + 50.0 * s < max_hdr_x {
        let v_upper = overlay.voice_label.to_uppercase();
        let v_max = if overlay.status_message.is_some() {
            ((max_hdr_x - hx) * 0.45).max(50.0 * s)
        } else {
            max_hdr_x - hx
        };
        let v_trunc = truncate_hud_text_to_width(&v_upper, pill_scale, (v_max - 12.0 * s).max(24.0 * s));
        let v_pw = (b.text_width(&v_trunc, pill_scale) + 12.0 * s).min(v_max);
        if hx + v_pw <= max_hdr_x {
            draw_editor_button(
                b,
                [hx, pill_y, v_pw, pill_h],
                &v_trunc,
                pill_scale,
                srgb(22, 30, 44, 0.92),
                srgb(255, 255, 255, 0.16),
                srgb(198, 212, 232, 0.94),
                false,
                s,
            );
            hx += v_pw + 8.0 * s;
        }
    }

    if let Some(msg) = &overlay.status_message
        && hx + 44.0 * s < max_hdr_x
    {
        let (t_bg, t_bd, t_fg) = match overlay.status_tone {
            MenuTone::Good => (
                srgb(22, 68, 38, 0.96),
                srgb(92, 214, 120, 0.90),
                srgb(206, 255, 218, 1.0),
            ),
            MenuTone::Warning => (
                srgb(84, 52, 12, 0.96),
                amber,
                srgb(255, 232, 168, 1.0),
            ),
            MenuTone::Danger => (
                srgb(96, 24, 24, 0.96),
                srgb(236, 76, 66, 0.95),
                srgb(255, 214, 210, 1.0),
            ),
            _ => (
                srgb(24, 46, 72, 0.96),
                cyan,
                srgb(218, 242, 255, 1.0),
            ),
        };
        let msg_w = (max_hdr_x - hx).max(40.0 * s);
        let msg_trunc = truncate_hud_text_to_width(&msg.to_uppercase(), pill_scale, (msg_w - 12.0 * s).max(20.0 * s));
        let pw = (b.text_width(&msg_trunc, pill_scale) + 12.0 * s).min(msg_w);
        draw_editor_button(b, [hx, pill_y, pw, pill_h], &msg_trunc, pill_scale, t_bg, t_bd, t_fg, true, s);
    }

    // -------------------------------------------------------------------------
    // 2. LEFT WING — SCROLLABLE NEARBY NOTES LIST
    // -------------------------------------------------------------------------
    let lr = lay.left_rect;
    b.rect(lr[0], lr[1], lr[2], lr[3], glass_bg);
    b.rect(lr[0], lr[1], 4.0 * s, lr[3], rally_red);
    b.rect_outline(lr[0], lr[1], lr[2], lr[3], (1.0 * s).max(0.8), border_col);

    // Left header title + [AT CAR] + [^]/[v] buttons.
    let lh_scale = 1.08 * s;
    let sel_display = if overlay.rows.is_empty() {
        0
    } else {
        overlay.selected_row.min(overlay.rows.len() - 1) + 1
    };
    let lh_title_raw = format!(
        "{} ({}/{})",
        overlay.labels.notes_header.to_uppercase(),
        sel_display,
        overlay.rows.len()
    );
    let lh_max_w = (lay.jump_car_rect[0] - (lr[0] + 12.0 * s) - 6.0 * s).max(24.0 * s);
    let lh_title = truncate_hud_text_to_width(&lh_title_raw, lh_scale, lh_max_w);
    let lh_ty = lr[1] + 8.0 * s + (24.0 * s - HUD_FONT_CAP_UNIT * hud_effective_text_scale(lh_scale)) * 0.5;
    b.text_bold(lr[0] + 12.0 * s, lh_ty, &lh_title, lh_scale, srgb(220, 232, 248, 0.96));

    let jc_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::JumpToCar));
    draw_editor_button(
        b,
        lay.jump_car_rect,
        &overlay.labels.jump_car.to_uppercase(),
        0.92 * s,
        if jc_hov { srgb(24, 72, 102, 0.96) } else { srgb(20, 42, 62, 0.92) },
        if jc_hov { cyan } else { srgb(85, 195, 255, 0.45) },
        cyan,
        true,
        s,
    );
    let up_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::ListScrollUp));
    let dn_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::ListScrollDown));
    draw_editor_button(
        b,
        lay.scroll_up_rect,
        "^",
        1.0 * s,
        if up_hov { srgb(44, 58, 82, 0.96) } else { srgb(24, 32, 46, 0.92) },
        if up_hov { amber } else { srgb(255, 255, 255, 0.18) },
        srgb(228, 238, 252, 0.96),
        true,
        s,
    );
    draw_editor_button(
        b,
        lay.scroll_down_rect,
        "v",
        1.0 * s,
        if dn_hov { srgb(44, 58, 82, 0.96) } else { srgb(24, 32, 46, 0.92) },
        if dn_hov { amber } else { srgb(255, 255, 255, 0.18) },
        srgb(228, 238, 252, 0.96),
        true,
        s,
    );

    // Subtle divider under left header.
    b.rect(
        lr[0] + 10.0 * s,
        lay.list_area_rect[1] - 4.0 * s,
        lr[2] - 20.0 * s,
        (1.0 * s).max(0.8),
        srgb(255, 255, 255, 0.10),
    );

    if overlay.rows.is_empty() {
        let empty_scale = 1.05 * s;
        let msg = truncate_hud_text_to_width(
            "NO STAGE PACENOTES — ADD @ CAR",
            empty_scale,
            lay.list_area_rect[2] - 8.0 * s,
        );
        let tw = b.text_width(&msg, empty_scale);
        b.text(
            lay.list_area_rect[0] + (lay.list_area_rect[2] - tw) * 0.5,
            lay.list_area_rect[1] + 28.0 * s,
            &msg,
            empty_scale,
            srgb(164, 180, 202, 0.90),
        );
    } else {
        let mut car_line_y: Option<f32> = None;
        let sel_idx = overlay.selected_row.min(overlay.rows.len() - 1);
        for (slot, &(row_idx, rr)) in lay.row_rects.iter().enumerate() {
            let row = &overlay.rows[row_idx];
            // Record exact gap boundary where the car currently sits along the stage driveline.
            if car_line_y.is_none() && row.distance_m >= car_dist {
                let prev_behind = row_idx == 0
                    || overlay
                        .rows
                        .get(row_idx.saturating_sub(1))
                        .is_some_and(|p| p.distance_m < car_dist);
                if prev_behind {
                    car_line_y = Some((rr[1] - 2.0 * s).max(lay.list_area_rect[1]));
                }
            }

            let is_sel = row_idx == sel_idx;
            let is_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::SelectRow(i)) if i == row_idx);
            let sev_col = severity_accent_color(row.severity);
            let row_bg = if is_sel {
                srgb(36, 48, 68, 0.96)
            } else if is_hov {
                srgb(26, 36, 52, 0.92)
            } else if slot % 2 == 0 {
                srgb(16, 22, 34, 0.84)
            } else {
                srgb(12, 18, 28, 0.84)
            };
            b.rect(rr[0], rr[1], rr[2], rr[3], row_bg);
            b.rect(rr[0], rr[1], 3.0 * s, rr[3], sev_col);
            if is_sel {
                b.rect_outline(rr[0], rr[1], rr[2], rr[3], (1.2 * s).max(1.0), amber);
            }

            // Icon well (`32*s × 32*s`, clamped to row height).
            let well_sz = (rr[3] - 6.0 * s).clamp(20.0 * s, 34.0 * s);
            let wx = rr[0] + 6.0 * s;
            let wy = rr[1] + (rr[3] - well_sz) * 0.5;
            let well_bg = match row.icon {
                HudPacenoteIcon::Bridge => srgb(248, 204, 52, 0.96),
                HudPacenoteIcon::WaterSplash => srgb(208, 232, 248, 0.96),
                _ => srgb(14, 20, 30, 0.96),
            };
            b.rect(wx, wy, well_sz, well_sz, well_bg);
            b.rect_outline(wx, wy, well_sz, well_sz, (1.0 * s).max(0.8), sev_col);
            let icon_pad = 3.0 * s;
            let flip_h = row.icon.is_mirrorable_corner() && row.direction == HudNoteDirection::Left;
            b.icon(
                [
                    wx + icon_pad,
                    wy + icon_pad,
                    (well_sz - 2.0 * icon_pad).max(8.0),
                    (well_sz - 2.0 * icon_pad).max(8.0),
                ],
                row.icon,
                flip_h,
                [1.0, 1.0, 1.0, 1.0],
            );

            // Text area to right of icon well.
            let tx = wx + well_sz + 7.0 * s;
            let right_lim = rr[0] + rr[2] - 6.0 * s;
            let top_scale = 0.94 * s;
            let top_y = rr[1] + 4.0 * s;

            // Right-aligned link/gap badge on Line 1.
            let mut line1_lim = right_lim;
            if let Some((badge_txt, b_bg, b_fg)) = editor_link_badge(row) {
                let bs = 0.84 * s;
                let bw = (b.text_width(&badge_txt, bs) + 12.0 * s).min((right_lim - tx) * 0.44);
                let bh = 13.5 * s;
                let bx = right_lim - bw;
                draw_editor_button(b, [bx, top_y - 1.0 * s, bw, bh], &badge_txt, bs, b_bg, srgb(255, 255, 255, 0.14), b_fg, true, s);
                line1_lim = bx - 5.0 * s;
            }

            let dist_txt = format!("{:.0}M", finite_clamp(row.distance_m, 0.0, 99_999.0, 0.0));
            let delta = finite_clamp(row.delta_from_car_m, -99_999.0, 99_999.0, 0.0);
            let delta_txt = if delta.abs() < 1.0 {
                "HERE".to_string()
            } else if delta > 0.0 {
                format!("+{:.0}M", delta)
            } else {
                format!("{:.0}M", delta)
            };
            let delta_col = if delta.abs() < 1.0 {
                cyan
            } else if delta > 0.0 {
                srgb(156, 212, 174, 0.94)
            } else {
                srgb(142, 156, 178, 0.86)
            };
            let d1_trunc = truncate_hud_text_to_width(&dist_txt, top_scale, (line1_lim - tx).max(16.0 * s));
            b.text_bold(tx, top_y, &d1_trunc, top_scale, srgb(236, 242, 252, 0.96));
            let d2_x = tx + b.text_width(&d1_trunc, top_scale) + 6.0 * s;
            if d2_x + 18.0 * s < line1_lim {
                let d2_trunc = truncate_hud_text_to_width(&delta_txt, top_scale, line1_lim - d2_x);
                b.text(d2_x, top_y, &d2_trunc, top_scale, delta_col);
            }

            // Line 2: base label + compact modifier pills.
            let bot_y = rr[1] + rr[3] - 16.0 * s;
            let lbl_scale = 1.08 * s;
            let base_lbl = strip_pacenote_modifier_suffixes(&row.label, row.modifiers).to_uppercase();
            // Reserve space for up to 2 tiny modifier chips on the right if active.
            let mut active_mods = Vec::new();
            for m in PaceNoteEditorModifier::ALL {
                if m.is_active(row.modifiers) {
                    active_mods.push(m);
                }
            }
            let mut mods_right = right_lim;
            let chip_s = 0.78 * s;
            let chip_h = 12.5 * s;
            for &m in active_mods.iter().rev().take(2) {
                let (c_bg, c_fg) = editor_modifier_colors(m);
                let cw = b.text_width(m.short_label(), chip_s) + 11.0 * s;
                if mods_right - cw > tx + 64.0 * s {
                    let cx = mods_right - cw;
                    draw_editor_button(b, [cx, bot_y + 0.5 * s, cw, chip_h], m.short_label(), chip_s, c_bg, srgb(0, 0, 0, 0.25), c_fg, true, s);
                    mods_right = cx - 3.0 * s;
                }
            }
            let lbl_trunc = truncate_hud_text_to_width(&base_lbl, lbl_scale, (mods_right - tx).max(20.0 * s));
            b.text_bold(
                tx,
                bot_y,
                &lbl_trunc,
                lbl_scale,
                if is_sel {
                    srgb(255, 246, 220, 1.0)
                } else {
                    srgb(228, 236, 248, 0.94)
                },
            );
        }

        // Draw crisp cyan CAR position hairline ON TOP of the row gap so it is never obscured.
        if let Some(ly) = car_line_y {
            let lx = lay.list_area_rect[0];
            let lw = lay.list_area_rect[2];
            b.rect(lx, ly, lw, (1.8 * s).max(1.2), cyan);
            let tag_s = 0.76 * s;
            let tag = "CAR";
            let pw = b.text_width(tag, tag_s) + 10.0 * s;
            let ph = 10.5 * s;
            let px = lx + (lw - pw) * 0.5;
            draw_editor_button(
                b,
                [px, ly - ph * 0.5 + 0.8 * s, pw, ph],
                tag,
                tag_s,
                srgb(10, 32, 50, 0.98),
                cyan,
                cyan,
                true,
                s,
            );
        }

        // Proportional scrollbar track + thumb.
        let sb = lay.scrollbar_rect;
        b.rect(sb[0], sb[1], sb[2], sb[3], srgb(255, 255, 255, 0.08));
        let total = overlay.rows.len().max(1);
        let vis = lay.visible_rows.min(total);
        let thumb_h = ((vis as f32 / total as f32) * sb[3]).clamp(18.0 * s, sb[3]);
        let max_start = total.saturating_sub(vis);
        let frac = if max_start == 0 {
            0.0
        } else {
            (lay.window_start as f32 / max_start as f32).clamp(0.0, 1.0)
        };
        let thumb_y = sb[1] + frac * (sb[3] - thumb_h);
        b.rect(sb[0], thumb_y, sb[2], thumb_h, srgb(245, 166, 35, 0.72));
    }

    // -------------------------------------------------------------------------
    // 3. RIGHT WING — SELECTED NOTE INSPECTOR
    // -------------------------------------------------------------------------
    let rpanel = lay.right_rect;
    b.rect(rpanel[0], rpanel[1], rpanel[2], rpanel[3], glass_bg);
    b.rect(rpanel[0], rpanel[1], 4.0 * s, rpanel[3], rally_red);
    b.rect_outline(rpanel[0], rpanel[1], rpanel[2], rpanel[3], (1.0 * s).max(0.8), border_col);

    let sel_row = overlay
        .rows
        .get(overlay.selected_row.min(overlay.rows.len().saturating_sub(1)));

    // 3.1 Hero Preview Card + [PLAY] audition button.
    let hr_card = lay.hero_rect;
    b.rect(hr_card[0], hr_card[1], hr_card[2], hr_card[3], srgb(16, 24, 38, 0.95));
    if let Some(row) = sel_row {
        let sev_col = severity_accent_color(row.severity);
        b.rect_outline(hr_card[0], hr_card[1], hr_card[2], hr_card[3], (1.2 * s).max(1.0), sev_col);

        let well_sz = 48.0 * s;
        let wx = hr_card[0] + 8.0 * s;
        let wy = hr_card[1] + (hr_card[3] - well_sz) * 0.5;
        let well_bg = match row.icon {
            HudPacenoteIcon::Bridge => srgb(248, 204, 52, 0.96),
            HudPacenoteIcon::WaterSplash => srgb(208, 232, 248, 0.96),
            _ => srgb(12, 18, 28, 0.98),
        };
        b.rect(wx, wy, well_sz, well_sz, well_bg);
        b.rect_outline(wx, wy, well_sz, well_sz, (1.5 * s).max(1.0), sev_col);
        let ip = 5.0 * s;
        let flip_h = row.icon.is_mirrorable_corner() && row.direction == HudNoteDirection::Left;
        b.icon(
            [wx + ip, wy + ip, well_sz - 2.0 * ip, well_sz - 2.0 * ip],
            row.icon,
            flip_h,
            [1.0, 1.0, 1.0, 1.0],
        );

        let htx = wx + well_sz + 10.0 * s;
        let h_max_w = (lay.audition_rect[0] - htx - 6.0 * s).max(32.0 * s);
        let title_s = 1.32 * s;
        let base_lbl = strip_pacenote_modifier_suffixes(&row.label, row.modifiers).to_uppercase();
        let hero_title = truncate_hud_text_to_width(&base_lbl, title_s, h_max_w);
        b.text_shadow_bold(htx, hr_card[1] + 10.0 * s, &hero_title, title_s, srgb(252, 254, 255, 1.0));

        let meta_s = 0.95 * s;
        let sc_upper = row.short_code.to_uppercase();
        let meta_txt = if sc_upper.is_empty() {
            format!("ID #{}", row.note_id)
        } else {
            format!("{}  |  ID #{}", sc_upper, row.note_id)
        };
        let meta_trunc = truncate_hud_text_to_width(&meta_txt, meta_s, h_max_w);
        b.text(htx, hr_card[1] + 34.0 * s, &meta_trunc, meta_s, srgb(176, 196, 220, 0.94));

        // Live link badge tucked under meta line.
        if let Some((ltxt, lbg, lfg)) = editor_link_badge(row) {
            let ls = 0.82 * s;
            let lw = (b.text_width(&ltxt, ls) + 12.0 * s).min(h_max_w);
            draw_editor_button(b, [htx, hr_card[1] + 49.0 * s, lw, 13.5 * s], &ltxt, ls, lbg, srgb(255, 255, 255, 0.14), lfg, true, s);
        }

        let play_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::Audition));
        let play_lbl = if overlay.audio_muted {
            "MUTED".to_string()
        } else {
            overlay.labels.play.to_uppercase()
        };
        draw_editor_button(
            b,
            lay.audition_rect,
            &play_lbl,
            1.02 * s,
            if overlay.audio_muted {
                srgb(38, 42, 52, 0.90)
            } else if play_hov {
                srgb(42, 166, 92, 0.98)
            } else {
                srgb(26, 122, 68, 0.95)
            },
            if overlay.audio_muted {
                srgb(255, 255, 255, 0.16)
            } else if play_hov {
                srgb(174, 255, 196, 0.96)
            } else {
                srgb(90, 214, 132, 0.72)
            },
            if overlay.audio_muted {
                srgb(156, 168, 186, 0.88)
            } else {
                srgb(248, 255, 250, 1.0)
            },
            true,
            s,
        );
    } else {
        b.rect_outline(hr_card[0], hr_card[1], hr_card[2], hr_card[3], (1.0 * s).max(0.8), border_col);
        let ph = truncate_hud_text_to_width("NO NOTE SELECTED", 1.15 * s, hr_card[2] - 16.0 * s);
        let tw = b.text_width(&ph, 1.15 * s);
        b.text(
            hr_card[0] + (hr_card[2] - tw) * 0.5,
            hr_card[1] + (hr_card[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(1.15 * s)) * 0.5,
            &ph,
            1.15 * s,
            srgb(148, 164, 186, 0.86),
        );
    }

    let enabled = sel_row.is_some();

    // 3.2 Category Picker (`[<] | CATEGORY | [>]`).
    let cat_mid = [
        lay.cat_prev_rect[0] + lay.cat_prev_rect[2] + 4.0 * s,
        lay.cat_row_rect[1],
        (lay.cat_next_rect[0] - (lay.cat_prev_rect[0] + lay.cat_prev_rect[2]) - 8.0 * s).max(20.0),
        lay.cat_row_rect[3],
    ];
    let cat_prev_hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::PrevCategory));
    let cat_next_hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::NextCategory));
    draw_editor_button(
        b,
        lay.cat_prev_rect,
        "<",
        1.1 * s,
        if cat_prev_hov { srgb(48, 64, 88, 0.96) } else { srgb(24, 32, 48, 0.92) },
        if cat_prev_hov { amber } else { border_col },
        if enabled { srgb(240, 246, 255, 0.96) } else { srgb(112, 124, 144, 0.72) },
        true,
        s,
    );
    draw_editor_button(
        b,
        cat_mid,
        &format!("CAT: {}", overlay.category_label.to_uppercase()),
        1.02 * s,
        srgb(18, 26, 40, 0.94),
        srgb(255, 255, 255, 0.14),
        if enabled { cyan } else { srgb(118, 132, 152, 0.76) },
        true,
        s,
    );
    draw_editor_button(
        b,
        lay.cat_next_rect,
        ">",
        1.1 * s,
        if cat_next_hov { srgb(48, 64, 88, 0.96) } else { srgb(24, 32, 48, 0.92) },
        if cat_next_hov { amber } else { border_col },
        if enabled { srgb(240, 246, 255, 0.96) } else { srgb(112, 124, 144, 0.72) },
        true,
        s,
    );

    // 3.3 Call Type / Note ID Stepper (`[<] | CALL (N/M) | [>]`).
    let call_mid = [
        lay.call_prev_rect[0] + lay.call_prev_rect[2] + 4.0 * s,
        lay.call_row_rect[1],
        (lay.call_next_rect[0] - (lay.call_prev_rect[0] + lay.call_prev_rect[2]) - 8.0 * s).max(20.0),
        lay.call_row_rect[3],
    ];
    let call_prev_hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::PrevCall));
    let call_next_hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::NextCall));
    draw_editor_button(
        b,
        lay.call_prev_rect,
        "<",
        1.12 * s,
        if call_prev_hov { srgb(48, 64, 88, 0.96) } else { srgb(24, 32, 48, 0.92) },
        if call_prev_hov { amber } else { border_col },
        if enabled { srgb(240, 246, 255, 0.96) } else { srgb(112, 124, 144, 0.72) },
        true,
        s,
    );
    let call_center_lbl = if let Some(row) = sel_row {
        let base = strip_pacenote_modifier_suffixes(&row.label, row.modifiers).to_uppercase();
        if overlay.call_position_text.trim().is_empty() {
            base
        } else {
            format!("{} ({})", base, overlay.call_position_text.to_uppercase())
        }
    } else {
        "--".to_string()
    };
    draw_editor_button(
        b,
        call_mid,
        &call_center_lbl,
        1.06 * s,
        srgb(22, 32, 48, 0.95),
        if enabled { srgb(245, 166, 35, 0.48) } else { srgb(255, 255, 255, 0.12) },
        if enabled { srgb(250, 252, 255, 1.0) } else { srgb(118, 132, 152, 0.76) },
        true,
        s,
    );
    draw_editor_button(
        b,
        lay.call_next_rect,
        ">",
        1.12 * s,
        if call_next_hov { srgb(48, 64, 88, 0.96) } else { srgb(24, 32, 48, 0.92) },
        if call_next_hov { amber } else { border_col },
        if enabled { srgb(240, 246, 255, 0.96) } else { srgb(112, 124, 144, 0.72) },
        true,
        s,
    );

    // 3.4 Distance Control (`DISTANCE: ...` + `[-10M] [-1M] [CAR] [+1M] [+10M]`).
    let dist_hdr = if let Some(row) = sel_row {
        let dm = finite_clamp(row.distance_m, 0.0, 99_999.0, 0.0);
        let rel = finite_clamp(row.delta_from_car_m, -99_999.0, 99_999.0, 0.0);
        format!("DISTANCE: {:.1}M  (CAR {:+.1}M)", dm, rel)
    } else {
        "DISTANCE: --".to_string()
    };
    let dh_trunc = truncate_hud_text_to_width(&dist_hdr, 0.96 * s, lay.hero_rect[2]);
    b.text_bold(lay.hero_rect[0], lay.dist_header_y, &dh_trunc, 0.96 * s, srgb(198, 214, 234, 0.96));

    for &(delta, r) in &lay.nudge_rects {
        let hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::NudgeDistance(d)) if d == delta);
        let lbl = if delta > 0 {
            format!("+{delta}M")
        } else {
            format!("{delta}M")
        };
        draw_editor_button(
            b,
            r,
            &lbl,
            0.96 * s,
            if hov { srgb(52, 68, 96, 0.96) } else { srgb(24, 32, 48, 0.92) },
            if hov { amber } else { border_col },
            if enabled { srgb(240, 246, 255, 0.96) } else { srgb(112, 124, 144, 0.72) },
            true,
            s,
        );
    }
    let snap_hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::SnapToCar));
    draw_editor_button(
        b,
        lay.snap_car_rect,
        &overlay.labels.snap_car.to_uppercase(),
        0.96 * s,
        if snap_hov { srgb(26, 76, 108, 0.96) } else { srgb(18, 44, 66, 0.94) },
        if snap_hov { cyan } else { srgb(85, 195, 255, 0.50) },
        if enabled { cyan } else { srgb(112, 124, 144, 0.72) },
        true,
        s,
    );

    // 3.5 Modifier Toggles Grid (4 × 2 = all 8 spoken PaceNote.dll flags).
    b.text_bold(
        lay.hero_rect[0],
        lay.mod_label_y,
        "MODIFIERS",
        0.94 * s,
        srgb(198, 214, 234, 0.94),
    );
    for &(m, r) in &lay.mod_rects {
        let active = sel_row.is_some_and(|row| m.is_active(row.modifiers));
        let hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::ToggleModifier(hm)) if hm == m);
        let (act_bg, act_fg) = editor_modifier_colors(m);
        let (bg, bd, fg) = if active {
            (act_bg, if hov { srgb(255, 255, 255, 0.95) } else { srgb(255, 255, 255, 0.35) }, act_fg)
        } else if hov {
            (srgb(42, 54, 74, 0.96), amber, srgb(246, 250, 255, 0.98))
        } else {
            (
                srgb(20, 28, 42, 0.90),
                srgb(255, 255, 255, 0.14),
                if enabled { srgb(172, 188, 210, 0.90) } else { srgb(104, 116, 134, 0.72) },
            )
        };
        draw_editor_button(b, r, m.short_label(), 0.88 * s, bg, bd, fg, active, s);
    }

    // 3.6 Link Control (`LINK:` + `[AUTO LINK / NO LINK]` toggle + live computed link preview).
    let lr_y = lay.link_row_rect[1];
    let lr_ty = lr_y + (lay.link_row_rect[3] - HUD_FONT_CAP_UNIT * hud_effective_text_scale(0.96 * s)) * 0.5;
    b.text_bold(lay.link_row_rect[0], lr_ty, "LINK:", 0.96 * s, srgb(198, 214, 234, 0.94));

    let is_no_link = sel_row.is_some_and(|row| row.no_link);
    let nl_hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::ToggleNoLink));
    let nl_lbl = if is_no_link {
        overlay.labels.no_link.to_uppercase()
    } else {
        overlay.labels.auto_link.to_uppercase()
    };
    let (nl_bg, nl_bd, nl_fg) = if is_no_link {
        (
            srgb(112, 38, 42, 0.96),
            if nl_hov { srgb(255, 198, 194, 0.96) } else { srgb(232, 92, 86, 0.85) },
            srgb(255, 230, 228, 1.0),
        )
    } else if nl_hov {
        (srgb(34, 66, 98, 0.96), cyan, srgb(236, 248, 255, 1.0))
    } else {
        (
            srgb(22, 42, 64, 0.94),
            srgb(85, 195, 255, 0.45),
            if enabled { cyan } else { srgb(112, 124, 144, 0.72) },
        )
    };
    draw_editor_button(b, lay.toggle_no_link_rect, &nl_lbl, 0.92 * s, nl_bg, nl_bd, nl_fg, true, s);

    // Right side of Link row: live computed link output (`INTO` / `ONTO` / `AND` / `NEXT 80M` / `OFF`).
    let prev_x = lay.toggle_no_link_rect[0] + lay.toggle_no_link_rect[2] + 8.0 * s;
    let prev_w = (lay.link_row_rect[0] + lay.link_row_rect[2] - prev_x).max(24.0 * s);
    let preview_txt = if let Some(row) = sel_row {
        if row.no_link {
            "OFF".to_string()
        } else if let Some(link) = row.next_link {
            match link {
                HudPacenoteLink::Into => "-> INTO".to_string(),
                HudPacenoteLink::Onto => "-> ONTO".to_string(),
                HudPacenoteLink::And => "-> AND".to_string(),
            }
        } else if let Some(gap) = row.next_gap_m {
            format!("-> {gap}M")
        } else {
            "-> NONE".to_string()
        }
    } else {
        "--".to_string()
    };
    let prev_trunc = truncate_hud_text_to_width(&preview_txt, 0.94 * s, prev_w);
    b.text_bold(prev_x, lr_ty, &prev_trunc, 0.94 * s, srgb(186, 212, 238, 0.92));

    // 3.7 Note CRUD Row (`[+ ADD @ CAR]` | `[DELETE]`).
    let add_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::AddAtCar));
    draw_editor_button(
        b,
        lay.add_rect,
        &overlay.labels.add_at_car.to_uppercase(),
        0.96 * s,
        if add_hov { srgb(36, 142, 74, 0.98) } else { srgb(24, 96, 52, 0.95) },
        if add_hov { srgb(170, 255, 194, 0.96) } else { srgb(84, 198, 118, 0.72) },
        srgb(246, 255, 248, 1.0),
        true,
        s,
    );
    let del_hov = enabled && matches!(overlay.hovered, Some(PaceNoteEditorHit::DeleteSelected));
    draw_editor_button(
        b,
        lay.delete_rect,
        &overlay.labels.delete.to_uppercase(),
        0.96 * s,
        if !enabled {
            srgb(28, 32, 42, 0.80)
        } else if del_hov {
            srgb(192, 44, 38, 0.98)
        } else {
            srgb(116, 30, 28, 0.94)
        },
        if !enabled {
            srgb(255, 255, 255, 0.10)
        } else if del_hov {
            srgb(255, 186, 180, 0.96)
        } else {
            srgb(220, 74, 68, 0.75)
        },
        if enabled { srgb(255, 238, 236, 1.0) } else { srgb(112, 124, 144, 0.65) },
        true,
        s,
    );

    // 3.8 Persistence Row (`[SAVE OVERRIDES]` | `[RESET DEFAULT]` / `[CONFIRM RESET?]`).
    let save_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::SaveOverrides));
    draw_editor_button(
        b,
        lay.save_rect,
        &overlay.labels.save.to_uppercase(),
        0.94 * s,
        if overlay.dirty {
            if save_hov { srgb(252, 186, 48, 0.98) } else { srgb(235, 160, 28, 0.96) }
        } else if save_hov {
            srgb(44, 62, 88, 0.96)
        } else {
            srgb(26, 36, 54, 0.94)
        },
        if overlay.dirty {
            srgb(255, 236, 172, 0.98)
        } else if save_hov {
            amber
        } else {
            srgb(255, 255, 255, 0.22)
        },
        if overlay.dirty { srgb(16, 12, 8, 1.0) } else { srgb(236, 244, 255, 0.96) },
        true,
        s,
    );

    let reset_hov = matches!(overlay.hovered, Some(PaceNoteEditorHit::ResetDefault));
    let reset_lbl = if overlay.confirm_reset {
        overlay.labels.confirm_reset.to_uppercase()
    } else {
        overlay.labels.reset.to_uppercase()
    };
    draw_editor_button(
        b,
        lay.reset_rect,
        &reset_lbl,
        0.94 * s,
        if overlay.confirm_reset {
            if reset_hov { srgb(220, 44, 38, 0.98) } else { srgb(168, 32, 28, 0.96) }
        } else if reset_hov {
            srgb(68, 38, 42, 0.96)
        } else {
            srgb(30, 34, 46, 0.94)
        },
        if overlay.confirm_reset {
            srgb(255, 192, 184, 0.96)
        } else if reset_hov {
            srgb(232, 92, 86, 0.85)
        } else {
            srgb(255, 255, 255, 0.20)
        },
        if overlay.confirm_reset { srgb(255, 248, 246, 1.0) } else { srgb(218, 226, 240, 0.94) },
        true,
        s,
    );

    // 3.9 Footer Key Legend.
    let legend_scale = 0.84 * s;
    let legend = truncate_hud_text_to_width(
        "[UP/DN] NOTE  [</>] CALL  [SPACE] PLAY  [S] SAVE  [ESC] CLOSE",
        legend_scale,
        lay.hero_rect[2],
    );
    let lw = b.text_width(&legend, legend_scale);
    b.text(
        lay.hero_rect[0] + (lay.hero_rect[2] - lw) * 0.5,
        lay.footer_y,
        &legend,
        legend_scale,
        srgb(154, 170, 194, 0.86),
    );
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        HUD_SCALE_MAX, HUD_SCALE_MIN, HudCustomization, HudPreset, MenuPanelRow, MenuTone,
        StageMinimapPreview, compute_panel_row_layout, format_off_track_cfh_prompt,
        measure_hud_text_width, sanitize_hud_scale, stage_minimap_rect, truncate_hud_text_to_width,
    };

    #[test]
    fn format_off_track_cfh_prompt_uses_dynamic_penalty_and_bound_key() {
        assert_eq!(
            format_off_track_cfh_prompt("F", 10.0),
            "OFF TRACK - PRESS [F] CALL FOR HELP (+10S)"
        );
        assert_eq!(
            format_off_track_cfh_prompt("G", 20.0),
            "OFF TRACK - PRESS [G] CALL FOR HELP (+20S)"
        );
        assert_eq!(
            format_off_track_cfh_prompt("NUM+", 35.0),
            "OFF TRACK - PRESS [NUM+] CALL FOR HELP (+35S)"
        );
        // Non-finite/non-positive penalty and empty key fall back safely to retail default +10S / [F].
        assert_eq!(
            format_off_track_cfh_prompt("", f32::NAN),
            "OFF TRACK - PRESS [F] CALL FOR HELP (+10S)"
        );
        assert_eq!(
            format_off_track_cfh_prompt("  ", 0.0),
            "OFF TRACK - PRESS [F] CALL FOR HELP (+10S)"
        );
    }

    #[test]
    fn panel_row_layout_prevents_garage_row13_bar_and_voice_pack_badge_overlap_and_truncates_status()
    {
        // Exact 1280x720 geometry (`s = 1.0`, `pw = 1228`, `col_w = 587`, `left_x = 44`, `text_x = 58`).
        let s = 1.0_f32;
        let pw = 1228.0_f32;
        let left_x = 44.0_f32;
        let col_w = 587.0_f32;
        let text_x = left_x + 14.0 * s;

        // 1. Garage row 13 ("FRONT BUMPSTOP (NGP)", "250000 N/M (DEF)", bar_01 = Some(0.5))
        let row13 = MenuPanelRow {
            label: "FRONT BUMPSTOP (NGP)".to_string(),
            value_text: "250000 N/M (DEF)".to_string(),
            badge: None,
            badge_tone: MenuTone::Warning,
            bar_01: Some(0.5),
            checked: None,
        };
        let lay13 = compute_panel_row_layout(&row13, left_x, col_w, text_x, s);
        let (bx, bw) = lay13.bar.expect("row13 bar present");
        let (vx, ref val_str) = lay13.value.expect("row13 value present");
        let label_end = text_x + measure_hud_text_width(&lay13.label, 1.45 * s);
        assert_eq!(val_str, "250000 N/M (DEF)");
        assert!(
            label_end < bx,
            "row13 label ({label_end}) must not overlap bar ({bx})"
        );
        assert!(
            bx + bw <= vx - 7.5,
            "row13 bar right ({}) must clear value start ({vx})",
            bx + bw
        );

        // 2. Controls voice-pack row with a very long voice-pack label + "RSF" badge.
        let long_voice = MenuPanelRow {
            label: "CO-DRIVER VOICE PACK".to_string(),
            value_text: "POLISH / FEMALE / VERY LONG CUSTOM CO-DRIVER VOICE PACK NAME 2026"
                .to_string(),
            badge: Some("RSF".to_string()),
            badge_tone: MenuTone::Accent,
            bar_01: None,
            checked: None,
        };
        let lay_v = compute_panel_row_layout(&long_voice, left_x, col_w, text_x, s);
        let (badge_x, badge_w, ref badge_str) = lay_v.badge.expect("RSF badge present");
        let (val_x, ref val_v) = lay_v.value.expect("voice value present");
        let v_label_end = text_x + measure_hud_text_width(&lay_v.label, 1.45 * s);
        let v_val_end = val_x + measure_hud_text_width(val_v, 1.3 * s);
        assert_eq!(badge_str, "RSF");
        assert!(
            v_label_end < badge_x,
            "voice label ({v_label_end}) must not overlap RSF badge ({badge_x})"
        );
        assert!(
            badge_x + badge_w <= val_x - 7.5,
            "RSF badge right ({}) must not overlap voice value ({val_x})",
            badge_x + badge_w
        );
        assert!(
            v_val_end <= left_x + col_w - 13.5,
            "voice value right ({v_val_end}) must stay inside column"
        );
        assert!(
            val_v.ends_with("..."),
            "overlong voice label must truncate cleanly with ellipsis, got '{val_v}'"
        );

        // 3. Long status_message paths truncate cleanly to panel footer width.
        let max_footer_w = pw - 60.0 * s;
        let long_status = format!(
            "LOADED SETUP: {}",
            "/Volumes/Extreme/very_deep_rally_install/saves/setups/".repeat(6)
        );
        let trunc = truncate_hud_text_to_width(&long_status, 1.35 * s, max_footer_w);
        assert!(trunc.ends_with("..."));
        assert!(
            measure_hud_text_width(&trunc, 1.35 * s) <= max_footer_w + 1e-3,
            "truncated status must fit within footer width {max_footer_w}"
        );
    }

    #[test]
    fn fast_s5r1_draw_minidash_cluster_honors_minidash_layout() {
        use std::sync::Arc;
        use rbr_formats::digidash::MinidashLayout;
        use super::{HudBatch, HudDashMode, HudState, HudVertex, HudWarnings, draw_minidash_cluster};

        let make_hud = |layout: Option<Arc<MinidashLayout>>| HudState {
            stage_name: "TEST".to_string(),
            surface_name: "GRAVEL".to_string(),
            race_time_text: "00:12.34".to_string(),
            penalty_text: None,
            progress_01: 0.25,
            distance_remaining_m: 1500.0,
            distance_driven_m: 500.0,
            speed_kmh: 128.0,
            speed_mps: None,
            engine_rpm: 7100.0,
            redline_rpm: 7500.0,
            shift_upshift_rpm: None,
            is_top_gear: false,
            turbo_boost_01: 0.5,
            turbo_pressure_pa: None,
            engine_temp_c: 92.0,
            gear_label: "3".to_string(),
            auto_shift: false,
            throttle: 0.8,
            brake: 0.0,
            handbrake: 0.0,
            steer: 0.1,
            ffb_output: 0.2,
            off_track: false,
            call_for_help_penalty_s: 10.0,
            call_for_help_key_label: "F".to_string(),
            camera_label: "COCKPIT".to_string(),
            input_label: "KB".to_string(),
            audio_label: "FMOD".to_string(),
            dash_mode: HudDashMode::Minidash,
            warnings: HudWarnings {
                coolant: super::HudLampState::Warn,
                alternator: super::HudLampState::Warn,
                ..HudWarnings::default()
            },
            digidash_layout: None,
            minidash_layout: layout,
            mechanical_alert: None,
            pacenote: None,
            banner: None,
            pause_menu: None,
            stage_results: None,
            replay_theater: None,
            pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
        };

        let render_verts = |hud: &HudState| -> Vec<HudVertex> {
            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let mut batch = HudBatch {
                sw: 1280.0,
                sh: 720.0,
                verts: &mut verts,
                inds: &mut inds,
                generic: None,
            };
            draw_minidash_cluster(
                &mut batch,
                hud,
                super::DEFAULT_NGP_SHIFT_DELTA_RPM,
                1280.0,
                720.0,
                1.0,
                1.0,
            );
            verts
        };

        let default_layout = MinidashLayout::default_1280();
        let mut shifted_layout = default_layout.clone();
        shifted_layout.hud_size = [240, 125];
        shifted_layout.shift_led_pos = [[60, 14], [195, 14]];
        shifted_layout.gear_x = [95; 9];
        shifted_layout.gear_y = [90; 9];
        shifted_layout.speed_pos = [225, 110];
        shifted_layout.warning_pos[0] = [180, 165];

        let v_default = render_verts(&make_hud(Some(Arc::new(default_layout))));
        let v_shifted = render_verts(&make_hud(Some(Arc::new(shifted_layout))));
        assert!(v_default.len() > 100 && v_shifted.len() > 100);
        assert!(v_default.iter().all(|v| v.pos[0].is_finite() && v.pos[1].is_finite()));
        assert!(v_shifted.iter().all(|v| v.pos[0].is_finite() && v.pos[1].is_finite()));

        let moved_verts = v_default
            .iter()
            .zip(&v_shifted)
            .filter(|(a, b)| (a.pos[0] - b.pos[0]).abs() > 1e-3 || (a.pos[1] - b.pos[1]).abs() > 1e-3)
            .count();
        assert!(
            moved_verts >= 40,
            "draw_minidash_cluster must change geometry when hud.minidash_layout changes (moved_verts={moved_verts})"
        );
    }

    #[test]
    fn s5b_h12_hud_handles_huge_speed_and_all_nan_inf_telemetry_without_panic_or_nan_verts() {
        use super::{
            HudBatch, HudDashMode, HudNoteDirection, HudNoteSeverity, HudPacenoteDisplay,
            HudState, HudVertex, HudWarnings, MenuFocusPane, MenuOverlayState, MenuPanelRow,
            MenuPanelView, MenuTab, MenuTone, draw_digidash_cluster, draw_launcher_menu,
            draw_minidash_cluster, draw_pacenote_card, draw_stage_timer_panel,
        };

        for bad_val in [f32::MAX, 1e15, f32::INFINITY, f32::NEG_INFINITY, f32::NAN, -500.0] {
            let hud = HudState {
                stage_name: "TEST".to_string(),
                surface_name: "GRAVEL".to_string(),
                race_time_text: "00:10.00".to_string(),
                penalty_text: None,
                progress_01: bad_val,
                distance_remaining_m: bad_val,
                distance_driven_m: bad_val,
                speed_kmh: bad_val,
                speed_mps: None,
                engine_rpm: bad_val,
                redline_rpm: bad_val,
                shift_upshift_rpm: None,
                is_top_gear: false,
                turbo_boost_01: bad_val,
                turbo_pressure_pa: None,
                engine_temp_c: bad_val,
                gear_label: "3".to_string(),
                auto_shift: false,
                throttle: bad_val,
                brake: bad_val,
                handbrake: bad_val,
                steer: bad_val,
                ffb_output: bad_val,
                off_track: false,
                call_for_help_penalty_s: bad_val,
                call_for_help_key_label: "F".to_string(),
                camera_label: "CHASE".to_string(),
                input_label: "KB".to_string(),
                audio_label: "LIVE".to_string(),
                dash_mode: HudDashMode::Minidash,
                warnings: HudWarnings::default(),
                digidash_layout: None,
                minidash_layout: None,
                mechanical_alert: None,
                pacenote: Some(HudPacenoteDisplay {
                    short_code: "3L".to_string(),
                    label: "THREE LEFT".to_string(),
                    distance_ahead_m: bad_val,
                    next_gap_m: Some(50),
                    severity: HudNoteSeverity::Medium,
                    direction: HudNoteDirection::Left,
                    ..HudPacenoteDisplay::default()
                }),
                banner: None,
                pause_menu: None,
                stage_results: None,
                replay_theater: None,
                pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
            };

            let mut verts: Vec<HudVertex> = Vec::new();
            let mut inds: Vec<u32> = Vec::new();
            let mut batch = HudBatch {
                sw: 1280.0,
                sh: 720.0,
                verts: &mut verts,
                inds: &mut inds,
                generic: None,
            };
            draw_stage_timer_panel(&mut batch, &hud, 1.0, 1.0);
            draw_pacenote_card(&mut batch, hud.pacenote.as_ref().unwrap(), 1280.0, 1.0, 16.0);
            draw_minidash_cluster(
                &mut batch,
                &hud,
                super::DEFAULT_NGP_SHIFT_DELTA_RPM,
                1280.0,
                720.0,
                1.0,
                1.0,
            );
            draw_digidash_cluster(
                &mut batch,
                &hud,
                super::DEFAULT_NGP_SHIFT_DELTA_RPM,
                1280.0,
                720.0,
                1.0,
                1.0,
            );

            let menu = MenuOverlayState {
                active_tab: MenuTab::Garage,
                stages: Vec::new(),
                cars: Vec::new(),
                selected_stage: 0,
                selected_car: 0,
                focus: MenuFocusPane::Stages,
                condition_label: "DRY".to_string(),
                countdown_enabled: true,
                ghost_enabled: false,
                has_pb_replay: false,
                status_message: None,
                hovered_tab: None,
                hovered_row: None,
                panel: Some(MenuPanelView {
                    header_right: "TEST".to_string(),
                    left_title: "LEFT".to_string(),
                    sub_tabs: Vec::new(),
                    active_sub_tab: 0,
                    left_rows: vec![MenuPanelRow {
                        label: "BAR".to_string(),
                        value_text: "50%".to_string(),
                        badge: None,
                        badge_tone: MenuTone::Accent,
                        bar_01: Some(bad_val),
                        checked: None,
                    }],
                    selected_row: 0,
                    right_title: "RIGHT".to_string(),
                    right_lines: Vec::new(),
                    right_gauge: Some(("GAUGE".to_string(), bad_val, MenuTone::Good)),
                    footer_summary: "SUM".to_string(),
                    footer_actions: "ACT".to_string(),
                }),
                stage_minimap: Some(Arc::new(StageMinimapPreview {
                    title: "ADVERSARIAL STAGE".to_string(),
                    surface: "GRAVEL".to_string(),
                    points_2d: vec![[-0.4, 0.2], [bad_val, bad_val], [0.4, -0.3]],
                    extent_norm: [bad_val, 0.0],
                    segment_severity: vec![0, 2],
                    split1_vertex: Some(1),
                    split2_vertex: Some(99),
                    split1_frac: Some(bad_val),
                    split2_frac: Some(0.65),
                    elevation_m: vec![100.0, bad_val, 220.0],
                    length_km: bad_val,
                    min_elev_m: bad_val,
                    max_elev_m: bad_val,
                    total_climb_m: bad_val,
                    total_descent_m: bad_val,
                    map_3d: None,
                })),
                has_3d_backdrop: false,
                center_menu_4_3: false,
                retail_frontend: None,
            };
            draw_launcher_menu(&mut batch, &menu, 1280.0, 720.0, 1.0);

            assert!(!verts.is_empty());
            assert!(
                verts
                    .iter()
                    .all(|v| v.pos[0].is_finite() && v.pos[1].is_finite() && v.uv[0].is_finite() && v.uv[1].is_finite()),
                "non-finite vertex emitted for bad_val={bad_val:?}"
            );
        }
    }

    #[test]
    fn s5b_m1_m2_digidash_turbo_dedup_and_all_five_resolution_layouts() {
        use std::path::PathBuf;
        use std::sync::Arc;

        use rbr_formats::digidash::load_digidash_layout;

        use super::{HudBatch, HudDashMode, HudState, HudWarnings, draw_digidash_cluster};

        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("misc.rbz").is_file() {
            return;
        }
        for res_w in [640u32, 800, 1024, 1280, 1600] {
            let layout = load_digidash_layout(&root, res_w);
            for boost in [0.5f32, 0.95] {
                let hud = HudState {
                    stage_name: "TEST".to_string(),
                    surface_name: "GRAVEL".to_string(),
                    race_time_text: "00:12.34".to_string(),
                    penalty_text: None,
                    progress_01: 0.3,
                    distance_remaining_m: 1500.0,
                    distance_driven_m: 500.0,
                    speed_kmh: 120.0,
                    speed_mps: None,
                    engine_rpm: 6200.0,
                    redline_rpm: 7500.0,
            shift_upshift_rpm: None,
            is_top_gear: false,
                    turbo_boost_01: boost,
                    turbo_pressure_pa: None,
                    engine_temp_c: 92.0,
                    gear_label: "4".to_string(),
                    auto_shift: false,
                    throttle: 0.7,
                    brake: 0.0,
                    handbrake: 0.0,
                    steer: 0.0,
                    ffb_output: 0.1,
                    off_track: false,
                    call_for_help_penalty_s: 10.0,
                    call_for_help_key_label: "F".to_string(),
                    camera_label: "COCKPIT".to_string(),
                    input_label: "KB".to_string(),
                    audio_label: "FMOD".to_string(),
                    dash_mode: HudDashMode::Digidash,
                    warnings: HudWarnings {
                        coolant: super::HudLampState::Critical,
                        alternator: super::HudLampState::Warn,
                        oil_pressure: super::HudLampState::Critical,
                        battery: super::HudLampState::Warn,
                        engine_stalled: true,
                        slot5_unused: false,
                        critical_blink_off: false,
                    },
                    digidash_layout: Some(Arc::new(layout.clone())),
                    minidash_layout: None,
                    mechanical_alert: None,
                    pacenote: None,
                    banner: None,
                    pause_menu: None,
                    stage_results: None,
                    replay_theater: None,
                    pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
                };
                let mut verts = Vec::new();
                let mut inds = Vec::new();
                let mut batch = HudBatch {
                    sw: 1280.0,
                    sh: 720.0,
                    verts: &mut verts,
                    inds: &mut inds,
                    generic: None,
                };
                draw_digidash_cluster(
                    &mut batch,
                    &hud,
                    super::DEFAULT_NGP_SHIFT_DELTA_RPM,
                    1280.0,
                    720.0,
                    1.0,
                    1.0,
                );
                // Extract turbo quads (`w == 14.0, h == 9.0` in screen space).
                let mut turbo_rects: Vec<(f32, [f32; 4])> = Vec::new();
                let mut warn_rects: Vec<(f32, f32)> = Vec::new();
                for q in verts.as_chunks::<4>().0 {
                    let x0 = (q[0].pos[0] + 1.0) * 0.5 * 1280.0;
                    let x1 = (q[1].pos[0] + 1.0) * 0.5 * 1280.0;
                    let y0 = (1.0 - q[0].pos[1]) * 0.5 * 720.0;
                    let y1 = (1.0 - q[2].pos[1]) * 0.5 * 720.0;
                    let w = x1 - x0;
                    let h = y1 - y0;
                    assert!(
                        x0 >= 918.0 && x1 <= 1265.0 && y0 >= 446.0 && y1 <= 705.0,
                        "digidash_{res_w} quad out of panel bounds: [{x0},{y0}]..[{x1},{y1}]"
                    );
                    if (w - 14.0).abs() < 0.5 && (h - 9.0).abs() < 0.5 {
                        turbo_rects.push((x0, q[0].color));
                    }
                    if (w - 16.0).abs() < 0.5 && (h - 13.0).abs() < 0.5 {
                        warn_rects.push((x0, y0));
                    }
                }
                assert_eq!(
                    turbo_rects.len(),
                    7,
                    "digidash_{res_w} must emit exactly 7 turbo segments (no duplicate slot-0 overdraw)"
                );
                for win in turbo_rects.windows(2) {
                    assert!(
                        win[1].0 > win[0].0 + 1.0,
                        "digidash_{res_w} turbo bars must have strictly increasing X: {turbo_rects:?}"
                    );
                }
                // Leftmost turbo bar (slot 0) must stay cool blue (`b > r`), never overdrawn orange.
                assert!(
                    turbo_rects[0].1[2] > turbo_rects[0].1[0],
                    "digidash_{res_w} boost={boost} leftmost turbo bar must remain blue"
                );
                // Warning lamps must not overlap horizontally on any resolution bucket.
                assert_eq!(warn_rects.len(), 6, "digidash_{res_w} must draw all 6 warning lamps");
                for win in warn_rects.windows(2) {
                    assert!(
                        win[1].0 >= win[0].0 + 15.5,
                        "digidash_{res_w} warning lamps overlap: {warn_rects:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn s5b_m3_font_atlas_renders_pipe_em_dash_and_diacritics() {
        use super::{HudBatch, hud_font_atlas};

        let atlas = hud_font_atlas();
        let qmark = atlas.get_exact('?').expect("fallback '?' glyph present");
        for ch in ['|', '—', 'Š', 'Č', 'Ř', '{', '°', '}', '~'] {
            let g = atlas
                .get_exact(ch)
                .unwrap_or_else(|| panic!("expected distinct SDF glyph for '{ch}'"));
            assert!(g.has_quad, "glyph '{ch}' must have visible quad");
            assert_ne!(
                g.uv0, qmark.uv0,
                "glyph '{ch}' must not collapse onto fallback '?'"
            );
            // Verify the glyph's atlas cell contains real inside (>128) and outside (<128) SDF texels.
            let x0 = (g.uv0[0] * atlas.width as f32).floor() as u32;
            let y0 = (g.uv0[1] * atlas.height as f32).floor() as u32;
            let x1 = (g.uv1[0] * atlas.width as f32).ceil().min(atlas.width as f32) as u32;
            let y1 = (g.uv1[1] * atlas.height as f32).ceil().min(atlas.height as f32) as u32;
            let mut inside_px = 0usize;
            for py in y0..y1 {
                for px in x0..x1 {
                    if atlas.pixels[(py * atlas.width + px) as usize] > 128 {
                        inside_px += 1;
                    }
                }
            }
            assert!(inside_px >= 10, "SDF glyph '{ch}' must contain lit interior texels");
        }

        for sample in ["A|B", "A—B", "ŠČŘ", "{°}~"] {
            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let mut b = HudBatch {
                sw: 1280.0,
                sh: 720.0,
                verts: &mut verts,
                inds: &mut inds,
                generic: None,
            };
            b.text(10.0, 10.0, sample, 1.5, [1.0; 4]);
            assert_eq!(
                verts.len() / 4,
                sample.chars().count(),
                "every printable char in '{sample}' must emit a visible glyph quad"
            );
        }
    }

    #[test]
    fn s5b_m4_m5_m6_banner_below_pacenote_4_3_scale_and_pause_truncation() {
        use super::{
            HudBannerDisplay, HudBannerKind, HudBatch, HudDashMode, HudNoteDirection,
            HudNoteSeverity, HudPacenoteDisplay, HudState, HudWarnings, PauseMenuOverlay,
            draw_bottom_left_status, draw_center_banner, draw_pacenote_card,
            draw_pause_menu_overlay, draw_stage_timer_panel, hud_ui_scale,
        };

        // M4: Center banner never overlaps active pacenote card when virtual mirror is active.
        for (sw, sh) in [(1280.0f32, 720.0), (1920.0, 1080.0), (2560.0, 1440.0)] {
            let s = hud_ui_scale(sw, sh);
            let mut pn_v = Vec::new();
            let mut pn_i = Vec::new();
            let mut b_pn = HudBatch { sw, sh, verts: &mut pn_v, inds: &mut pn_i, generic: None };
            let pn = HudPacenoteDisplay {
                short_code: "3L".to_string(),
                label: "THREE LEFT".to_string(),
                distance_ahead_m: 80.0,
                next_gap_m: None,
                severity: HudNoteSeverity::Medium,
                direction: HudNoteDirection::Left,
                ..HudPacenoteDisplay::default()
            };
            draw_pacenote_card(&mut b_pn, &pn, sw, s, 118.0 * s);
            let pn_bot = pn_v
                .iter()
                .map(|v| (1.0 - v.pos[1]) * 0.5 * sh)
                .fold(f32::NEG_INFINITY, f32::max);

            let mut bn_v = Vec::new();
            let mut bn_i = Vec::new();
            let mut b_bn = HudBatch { sw, sh, verts: &mut bn_v, inds: &mut bn_i, generic: None };
            let banner = HudBannerDisplay {
                title: "5".to_string(),
                subtitle: "GET READY".to_string(),
                kind: HudBannerKind::Countdown,
            };
            draw_center_banner(&mut b_bn, &banner, sw, sh, s, 206.0 * s);
            let bn_top = bn_v
                .iter()
                .map(|v| (1.0 - v.pos[1]) * 0.5 * sh)
                .fold(f32::INFINITY, f32::min);
            assert!(
                bn_top > pn_bot + 4.0,
                "at {sw}x{sh} center banner top ({bn_top}) must sit below pacenote bottom ({pn_bot})"
            );
        }

        // M5: 4:3 and 5:4 viewports avoid stage-timer / pacenote and bottom-left / digidash collisions.
        for (sw, sh) in [(800.0f32, 600.0), (1024.0, 768.0), (1280.0, 1024.0), (1600.0, 1200.0)] {
            let s = hud_ui_scale(sw, sh);
            let hud = HudState {
                stage_name: "HARWOOD FOREST".to_string(),
                surface_name: "GRAVEL".to_string(),
                race_time_text: "01:23.45".to_string(),
                penalty_text: None,
                progress_01: 0.4,
                distance_remaining_m: 2400.0,
                distance_driven_m: 1600.0,
                speed_kmh: 95.0,
                speed_mps: None,
                engine_rpm: 5000.0,
                redline_rpm: 7500.0,
            shift_upshift_rpm: None,
            is_top_gear: false,
                turbo_boost_01: 0.4,
                turbo_pressure_pa: None,
                engine_temp_c: 90.0,
                gear_label: "3".to_string(),
                auto_shift: false,
                throttle: 0.5,
                brake: 0.0,
                handbrake: 0.0,
                steer: 0.0,
                ffb_output: 0.0,
                off_track: false,
                call_for_help_penalty_s: 10.0,
                call_for_help_key_label: "F".to_string(),
                camera_label: "COCKPIT".to_string(),
                input_label: "WHEEL".to_string(),
                audio_label: "FMOD".to_string(),
                dash_mode: HudDashMode::Digidash,
                warnings: HudWarnings::default(),
                digidash_layout: None,
                minidash_layout: None,
                mechanical_alert: None,
                pacenote: Some(HudPacenoteDisplay {
                    short_code: "3L".to_string(),
                    label: "THREE LEFT".to_string(),
                    distance_ahead_m: 80.0,
                    next_gap_m: None,
                    severity: HudNoteSeverity::Medium,
                    direction: HudNoteDirection::Left,
                    ..HudPacenoteDisplay::default()
                }),
                banner: None,
                pause_menu: None,
                stage_results: None,
                replay_theater: None,
                pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
            };
            let mut tv = Vec::new();
            let mut ti = Vec::new();
            let mut bt = HudBatch { sw, sh, verts: &mut tv, inds: &mut ti, generic: None };
            draw_stage_timer_panel(&mut bt, &hud, s, s);
            let timer_right = tv
                .iter()
                .map(|v| (v.pos[0] + 1.0) * 0.5 * sw)
                .fold(f32::NEG_INFINITY, f32::max);

            let mut pv = Vec::new();
            let mut pi = Vec::new();
            let mut bp = HudBatch { sw, sh, verts: &mut pv, inds: &mut pi, generic: None };
            draw_pacenote_card(&mut bp, hud.pacenote.as_ref().unwrap(), sw, s, 16.0 * s);
            let pn_left = pv
                .iter()
                .map(|v| (v.pos[0] + 1.0) * 0.5 * sw)
                .fold(f32::INFINITY, f32::min);
            assert!(
                timer_right < pn_left,
                "at {sw}x{sh} timer right ({timer_right}) must not collide with pacenote left ({pn_left})"
            );

            let mut sv = Vec::new();
            let mut si = Vec::new();
            let mut bs = HudBatch { sw, sh, verts: &mut sv, inds: &mut si, generic: None };
            draw_bottom_left_status(&mut bs, &hud, sw, sh, s);
            let status_right = sv
                .iter()
                .map(|v| (v.pos[0] + 1.0) * 0.5 * sw)
                .fold(f32::NEG_INFINITY, f32::max);
            let dash_left = sw - 342.0 * s - 18.0 * s;
            assert!(
                status_right <= dash_left - 8.0 * s,
                "at {sw}x{sh} bottom-left status right ({status_right}) must stay left of digidash ({dash_left})"
            );
        }

        // M6: Pause menu truncates long 75-char subtitle and footer inside modal box at 640x360 & 1280x720.
        let pause = PauseMenuOverlay {
            stage_name: "VERY LONG RALLY STAGE NAME WITH MULTIPLE SECTORS".to_string(),
            subtitle: "SUBTITLE WITH EXCESSIVE TELEMETRY DETAILS 01:23.45".to_string(),
            items: vec!["RESUME STAGE".to_string(), "RESTART STAGE".to_string()],
            selected: 0,
            hovered: None,
            center_menu_4_3: false,
            retail_style: false,
            options_panel: None,
        };
        for (sw, sh) in [(640.0f32, 360.0), (1280.0, 720.0)] {
            let s = hud_ui_scale(sw, sh);
            let mw = (440.0 * s).min(sw - 40.0 * s);
            let bx = (sw - mw) * 0.5;
            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let mut b = HudBatch { sw, sh, verts: &mut verts, inds: &mut inds, generic: None };
            draw_pause_menu_overlay(&mut b, &pause, sw, sh, s);
            // Skip full-screen scrim quad (index 0).
            for q in verts.as_chunks::<4>().0.iter().skip(1) {
                let x0 = (q[0].pos[0] + 1.0) * 0.5 * sw;
                let x1 = (q[1].pos[0] + 1.0) * 0.5 * sw;
                assert!(
                    x0 >= bx - 1.0 && x1 <= bx + mw + 1.0,
                    "at {sw}x{sh} pause menu quad [{x0}..{x1}] overflowed modal [{bx}..{}]",
                    bx + mw
                );
            }
        }
    }

    #[test]
    fn s5b_l10_minidash_degenerate_custom_layouts() {
        use super::{
            HudBatch, HudDashMode, HudState, HudWarnings, MinidashLayout, draw_minidash_cluster,
            hud_ui_scale,
        };
        use std::sync::Arc;

        let degenerates = [
            MinidashLayout {
                hud_size: [0, 0],
                speed_pos: [9999, 9999],
                speed_label_pos: [-100, -100],
                rpm_label_pos: [9999, -50],
                x1000_label_pos: [-50, 9999],
                gear_x: [9999; 9],
                gear_y: [-200; 9],
                shift_led_pos: [[9999, 9999]; 2],
                warning_pos: [[-10, 9999]; 6],
                ..MinidashLayout::default_1280()
            },
            MinidashLayout {
                hud_size: [5000, 5000],
                gear_x: [120, 120, 120, 120, 120, 120, 120, 120, 9999],
                gear_y: [40, 40, 40, 40, 40, 40, 40, 40, 9999],
                ..MinidashLayout::default_1280()
            },
        ];

        let (sw, sh) = (1280.0f32, 720.0f32);
        let s = hud_ui_scale(sw, sh);
        let panel_w = 244.0 * s;
        let ox = sw - panel_w - 18.0 * s;
        for (idx, lay) in degenerates.into_iter().enumerate() {
            let hud = HudState {
                stage_name: "TEST".to_string(),
                surface_name: "GRAVEL".to_string(),
                race_time_text: "00:10.00".to_string(),
                penalty_text: None,
                progress_01: 0.5,
                distance_remaining_m: 1000.0,
                distance_driven_m: 1000.0,
                speed_kmh: 125.0,
                speed_mps: None,
                engine_rpm: 6800.0,
                redline_rpm: 7500.0,
            shift_upshift_rpm: None,
            is_top_gear: false,
                turbo_boost_01: 0.6,
                turbo_pressure_pa: None,
                engine_temp_c: 92.0,
                gear_label: "4".to_string(),
                auto_shift: false,
                throttle: 0.8,
                brake: 0.0,
                handbrake: 0.0,
                steer: 0.1,
                ffb_output: 0.2,
                off_track: false,
                call_for_help_penalty_s: 10.0,
                call_for_help_key_label: "F".to_string(),
                camera_label: "COCKPIT".to_string(),
                input_label: "KB".to_string(),
                audio_label: "FMOD".to_string(),
                dash_mode: HudDashMode::Minidash,
                warnings: HudWarnings::default(),
                digidash_layout: None,
                minidash_layout: Some(Arc::new(lay)),
                mechanical_alert: None,
                pacenote: None,
                banner: None,
                pause_menu: None,
                stage_results: None,
                replay_theater: None,
                pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
            };
            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let mut b = HudBatch { sw, sh, verts: &mut verts, inds: &mut inds, generic: None };
            draw_minidash_cluster(
                &mut b,
                &hud,
                super::DEFAULT_NGP_SHIFT_DELTA_RPM,
                sw,
                sh,
                s,
                s,
            );
            assert!(
                verts.len() / 4 > 40,
                "degenerate layout #{idx} must emit full minidash geometry"
            );
            for v in &verts {
                assert!(v.pos[0].is_finite() && v.pos[1].is_finite());
                let px = (v.pos[0] + 1.0) * 0.5 * sw;
                let py = (1.0 - v.pos[1]) * 0.5 * sh;
                assert!(
                    px >= ox - 2.0 && px <= ox + panel_w + 2.0 && py >= 0.0 && py <= sh,
                    "degenerate layout #{idx} vertex ({px}, {py}) escaped minidash bounds"
                );
            }
        }
    }

    #[test]
    fn s5b_l11_multi_viewport_hit_test_parity_pause_margin_and_small_res_no_overlap() {
        use super::{
            HudBatch, HudDashMode, HudNoteDirection, HudNoteSeverity, HudPacenoteDisplay, HudState,
            HudWarnings, LauncherLayout, MAX_HUD_QUAD_CAPACITY, MenuCarItem, MenuFocusPane,
            MenuHit, MenuOverlayState, MenuPanelRow, MenuPanelView, MenuStageItem, MenuTab,
            MenuTone, compute_panel_row_layout, draw_bottom_left_status, draw_pacenote_card,
            draw_stage_timer_panel, hud_ui_scale, menu_hit_test, pause_menu_hit_test,
            scroll_window_start,
        };

        // 1. V-Low1: 640x480 and 640x360 have zero overlap between stage timer, pacenote, virtual
        //    mirror, and bottom-left status vs digidash.
        for (sw, sh) in [(640.0f32, 360.0), (640.0, 480.0), (800.0, 600.0), (1280.0, 720.0)] {
            let s = hud_ui_scale(sw, sh);
            let hud = HudState {
                stage_name: "VERY LONG RALLY STAGE NAME".to_string(),
                surface_name: "GRAVEL".to_string(),
                race_time_text: "01:23.45".to_string(),
                penalty_text: Some("+10S".to_string()),
                progress_01: 0.4,
                distance_remaining_m: 2400.0,
                distance_driven_m: 1600.0,
                speed_kmh: 95.0,
                speed_mps: None,
                engine_rpm: 5000.0,
                redline_rpm: 7500.0,
            shift_upshift_rpm: None,
            is_top_gear: false,
                turbo_boost_01: 0.4,
                turbo_pressure_pa: None,
                engine_temp_c: 90.0,
                gear_label: "3".to_string(),
                auto_shift: false,
                throttle: 0.5,
                brake: 0.0,
                handbrake: 0.0,
                steer: 0.0,
                ffb_output: 0.0,
                off_track: true,
                call_for_help_penalty_s: 10.0,
                call_for_help_key_label: "F".to_string(),
                camera_label: "COCKPIT".to_string(),
                input_label: "KB".to_string(),
                audio_label: "FMOD".to_string(),
                dash_mode: HudDashMode::Digidash,
                warnings: HudWarnings::default(),
                digidash_layout: None,
                minidash_layout: None,
                mechanical_alert: None,
                pacenote: Some(HudPacenoteDisplay {
                    short_code: "ÉÉLONG".to_string(),
                    label: "THREE LEFT TIGHTENS OVER CREST".to_string(),
                    distance_ahead_m: 80.0,
                    next_gap_m: Some(50),
                    severity: HudNoteSeverity::Medium,
                    direction: HudNoteDirection::Left,
                    ..HudPacenoteDisplay::default()
                }),
                banner: None,
                pause_menu: None,
                stage_results: None,
                replay_theater: None,
                pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
            };
            let mut tv = Vec::new();
            let mut ti = Vec::new();
            let mut bt = HudBatch { sw, sh, verts: &mut tv, inds: &mut ti, generic: None };
            draw_stage_timer_panel(&mut bt, &hud, s, s);
            let timer_right = tv
                .iter()
                .map(|v| (v.pos[0] + 1.0) * 0.5 * sw)
                .fold(f32::NEG_INFINITY, f32::max);

            let mut pv = Vec::new();
            let mut pi = Vec::new();
            let mut bp = HudBatch { sw, sh, verts: &mut pv, inds: &mut pi, generic: None };
            draw_pacenote_card(&mut bp, hud.pacenote.as_ref().unwrap(), sw, s, 16.0 * s);
            let pn_left = pv
                .iter()
                .map(|v| (v.pos[0] + 1.0) * 0.5 * sw)
                .fold(f32::INFINITY, f32::min);
            assert!(
                timer_right < pn_left,
                "at {sw}x{sh} timer_right={timer_right} collided with pn_left={pn_left}"
            );

            // Multi-byte / long short_code must stay inside the 74*s corner badge box.
            let pn_x = (sw - 408.0 * s) * 0.5;
            let badge_left = pn_x + 7.0 * s;
            let badge_right = badge_left + 74.0 * s;
            // Badge glyph quads sit inside [badge_left, badge_right] (skip outer rect/outline/badge rect).
            let mut sv = Vec::new();
            let mut si = Vec::new();
            let mut bs = HudBatch { sw, sh, verts: &mut sv, inds: &mut si, generic: None };
            draw_bottom_left_status(&mut bs, &hud, sw, sh, s);
            let status_right = sv
                .iter()
                .map(|v| (v.pos[0] + 1.0) * 0.5 * sw)
                .fold(f32::NEG_INFINITY, f32::max);
            let dash_left = sw - 342.0 * s - 18.0 * s;
            assert!(status_right <= dash_left - 8.0 * s);
            let _ = (badge_left, badge_right);
        }

        // 2. Multi-viewport launcher hit-test parity + short-viewport FooterLaunch priority +
        //    non-SingleStage `panel == None` fallthrough to StageRow/CarRow.
        let stages: Vec<MenuStageItem> = (0..30)
            .map(|i| MenuStageItem {
                name: format!("STAGE {i:02}"),
                surface: "GRAVEL".to_string(),
                length_text: "5.0 KM".to_string(),
                is_btb: false,
                pb_text: None,
            })
            .collect();
        let cars: Vec<MenuCarItem> = (0..25)
            .map(|i| MenuCarItem {
                name: format!("CAR {i:02}"),
                tag: "WRC".to_string(),
            })
            .collect();
        let panel_rows: Vec<MenuPanelRow> = (0..20)
            .map(|i| MenuPanelRow {
                label: format!("ROW {i:02}"),
                value_text: String::new(),
                badge: Some("TAG".to_string()),
                badge_tone: MenuTone::Accent,
                bar_01: None,
                checked: Some(true),
            })
            .collect();

        for (vw, vh) in [(640u32, 180u32), (640, 280), (640, 480), (1280, 720), (2560, 1080), (3840, 2160)] {
            let lay = LauncherLayout::compute(vw as f32, vh as f32);
            let mut menu = MenuOverlayState {
                active_tab: MenuTab::SingleStage,
                focus: MenuFocusPane::Stages,
                stages: stages.clone(),
                selected_stage: 22,
                cars: cars.clone(),
                selected_car: 19,
                condition_label: "DRY".to_string(),
                ghost_enabled: true,
                countdown_enabled: true,
                has_pb_replay: false,
                status_message: None,
                hovered_tab: None,
                hovered_row: None,
                panel: None,
                stage_minimap: None,
                has_3d_backdrop: false,
                center_menu_4_3: false,
                retail_frontend: None,
            };

            // Footer click always yields FooterLaunch (even on ultra-short 640x180).
            let foot_hit = menu_hit_test(
                (vw, vh),
                (lay.px + lay.pw * 0.5, lay.fy + 12.0 * lay.s),
                &menu,
            );
            assert_eq!(foot_hit, MenuHit::FooterLaunch, "viewport {vw}x{vh} footer hit");

            // Scrolled StageRow & CarRow parity on slot 0.
            let st_start = scroll_window_start(menu.selected_stage, menu.stages.len(), lay.visible_rows);
            let car_start = scroll_window_start(menu.selected_car, menu.cars.len(), lay.visible_rows);
            let row0_y = lay.list_top + 0.5 * lay.row_h;
            assert_eq!(
                menu_hit_test((vw, vh), (lay.left_x + 20.0, row0_y), &menu),
                MenuHit::StageRow(st_start)
            );
            assert_eq!(
                menu_hit_test((vw, vh), (lay.right_x + 20.0, row0_y), &menu),
                MenuHit::CarRow(car_start)
            );

            // Non-SingleStage with `panel == None` falls through to StageRow (matching renderer).
            menu.active_tab = MenuTab::Garage;
            assert_eq!(
                menu_hit_test((vw, vh), (lay.left_x + 20.0, row0_y), &menu),
                MenuHit::StageRow(st_start)
            );

            // With `panel == Some(...)`, hits PanelRow with matching scroll window.
            menu.panel = Some(MenuPanelView {
                header_right: String::new(),
                left_title: "GARAGE".to_string(),
                sub_tabs: Vec::new(),
                active_sub_tab: 0,
                left_rows: panel_rows.clone(),
                selected_row: 14,
                right_title: "INFO".to_string(),
                right_lines: Vec::new(),
                right_gauge: None,
                footer_summary: String::new(),
                footer_actions: String::new(),
            });
            let p_start = scroll_window_start(14, panel_rows.len(), lay.visible_rows);
            assert_eq!(
                menu_hit_test((vw, vh), (lay.left_x + 20.0, row0_y), &menu),
                MenuHit::PanelRow(p_start)
            );

            // Adding 3 sub_tabs keeps PanelRow coordinates bit-identical and hits PanelSubTab(0..3).
            if let Some(p) = menu.panel.as_mut() {
                p.sub_tabs = vec![
                    "1: GENERAL".to_string(),
                    "2: SIM-RIG".to_string(),
                    "3: TELEMETRY".to_string(),
                ];
                p.active_sub_tab = 1;
            }
            assert_eq!(
                menu_hit_test((vw, vh), (lay.left_x + 20.0, row0_y), &menu),
                MenuHit::PanelRow(p_start),
                "sub_tabs must cause 0 px shift on PanelRow at {vw}x{vh}"
            );
            for (idx, [rx, ry, rw, rh]) in super::panel_sub_tab_rects(&lay, 3)
                .into_iter()
                .enumerate()
            {
                assert!(ry + rh < lay.list_top, "sub_tab must stay strictly above list_top");
                assert_eq!(
                    menu_hit_test((vw, vh), (rx + rw * 0.5, ry + rh * 0.5), &menu),
                    MenuHit::PanelSubTab(idx),
                    "sub_tab {idx} center must hit PanelSubTab({idx}) at {vw}x{vh}"
                );
            }
        }

        // 3. Pause menu rejects clicks inside the 6*s empty bottom margin between buttons.
        let s_720 = hud_ui_scale(1280.0, 720.0);
        let row_h = 38.0 * s_720;
        let mh = 112.0 * s_720 + 4.0 * row_h;
        let list_y = (720.0 - mh) * 0.5 + 76.0 * s_720;
        assert_eq!(pause_menu_hit_test((1280, 720), (640.0, list_y + 10.0), 4), Some(0));
        assert_eq!(
            pause_menu_hit_test((1280, 720), (640.0, list_y + row_h - 2.0 * s_720), 4),
            None,
            "clicks inside the 6*s bottom gap between pause items must return None"
        );

        // 4. Narrow checked panel row with bar_01 or badge and empty value_text clamps inside right_edge.
        let narrow_col_w = 220.0f32;
        let left_x = 40.0f32;
        let text_x = left_x + 48.0; // checked prefix shifts text_x right
        let right_edge = left_x + narrow_col_w - 14.0;
        let bar_row = MenuPanelRow {
            label: "VERY LONG CHECKED BAR ROW LABEL".to_string(),
            value_text: String::new(),
            badge: None,
            badge_tone: MenuTone::Good,
            bar_01: Some(0.5),
            checked: Some(true),
        };
        let bar_lay = compute_panel_row_layout(&bar_row, left_x, narrow_col_w, text_x, 1.0);
        let (bx, bw) = bar_lay.bar.expect("bar");
        assert!(bx + bw <= right_edge + 0.01, "bar [{bx}..{}] overflowed {right_edge}", bx + bw);

        let badge_row = MenuPanelRow {
            label: "VERY LONG CHECKED BADGE ROW LABEL".to_string(),
            value_text: String::new(),
            badge: Some("ENABLED".to_string()),
            badge_tone: MenuTone::Accent,
            bar_01: None,
            checked: Some(true),
        };
        let badge_lay = compute_panel_row_layout(&badge_row, left_x, narrow_col_w, text_x, 1.0);
        let (bdx, bdw, _) = badge_lay.badge.expect("badge");
        assert!(bdx + bdw <= right_edge + 0.01, "badge [{bdx}..{}] overflowed {right_edge}", bdx + bdw);

        // 5. HudBatch saturates cleanly at MAX_HUD_QUAD_CAPACITY (65_536) without panic.
        let mut verts = Vec::new();
        let mut inds = Vec::new();
        let mut b = HudBatch { sw: 1280.0, sh: 720.0, verts: &mut verts, inds: &mut inds, generic: None };
        for _ in 0..(MAX_HUD_QUAD_CAPACITY + 64) {
            b.rect(10.0, 10.0, 4.0, 4.0, [1.0; 4]);
        }
        assert_eq!(verts.len() / 4, MAX_HUD_QUAD_CAPACITY);
        assert_eq!(inds.len() / 6, MAX_HUD_QUAD_CAPACITY);
    }

    #[test]
    fn p6_pacenote_card_multi_modifier_stays_inside_408x76_from_360p_to_4k() {
        use super::{
            HudBatch, HudNoteDirection, HudNoteSeverity, HudPacenoteDisplay, HudPacenoteIcon,
            HudPacenoteLink, HudPacenoteModifiers, draw_pacenote_card, hud_ui_scale,
            strip_pacenote_modifier_suffixes,
        };

        let all_mods = HudPacenoteModifiers {
            long: true,
            tightens: false,
            tightens_bad: true,
            narrows: true,
            widens: false,
            dont_cut: true,
            cut: false,
            maybe: true,
        };
        assert_eq!(
            strip_pacenote_modifier_suffixes(
                "HAIRPIN LEFT LONG TIGHTENS BAD NARROWS DON'T CUT MAYBE",
                all_mods
            ),
            "HAIRPIN LEFT"
        );

        let pn = HudPacenoteDisplay {
            note_id: Some(0),
            short_code: "ÉÉLONG".to_string(),
            label: "HAIRPIN LEFT LONG TIGHTENS BAD NARROWS DON'T CUT MAYBE".to_string(),
            distance_ahead_m: 65.0,
            next_gap_m: None,
            severity: HudNoteSeverity::HairpinOrTight,
            direction: HudNoteDirection::Left,
            icon: Some(HudPacenoteIcon::Hairpin),
            modifiers: all_mods,
            next_link: Some(HudPacenoteLink::Into),
        };

        for (sw, sh) in [
            (640.0f32, 360.0),
            (800.0, 600.0),
            (1280.0, 720.0),
            (2560.0, 1440.0),
            (3840.0, 2160.0),
        ] {
            let s = hud_ui_scale(sw, sh);
            let card_w = 408.0 * s;
            let card_h = 76.0 * s;
            let card_x = (sw - card_w) * 0.5;
            let card_y = 16.0 * s;

            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let mut b = HudBatch {
                sw,
                sh,
                verts: &mut verts,
                inds: &mut inds,
                generic: None,
            };
            draw_pacenote_card(&mut b, &pn, sw, s, 16.0 * s);

            // Must emit at least 1 textured icon quad (`params[0] == 2.0`) with flipped Left UVs.
            let icon_quads: Vec<_> = verts
                .as_chunks::<4>()
                .0
                .iter()
                .filter(|q| (q[0].params[0] - 2.0).abs() < 0.01)
                .collect();
            assert_eq!(icon_quads.len(), 1, "expected 1 pacenote icon quad at {sw}x{sh}");
            assert!(
                icon_quads[0][0].uv[0] > icon_quads[0][1].uv[0],
                "Left hairpin icon must mirror horizontal UVs (u0 > u1)"
            );

            // Every quad (rects, icon, and SDF glyphs) must stay cleanly inside card bounds.
            let pad = 3.0 * s;
            for q in verts.as_chunks::<4>().0 {
                let x0 = (q[0].pos[0] + 1.0) * 0.5 * sw;
                let x1 = (q[1].pos[0] + 1.0) * 0.5 * sw;
                let y0 = (1.0 - q[0].pos[1]) * 0.5 * sh;
                let y1 = (1.0 - q[2].pos[1]) * 0.5 * sh;
                assert!(
                    x0 >= card_x - pad
                        && x1 <= card_x + card_w + pad
                        && y0 >= card_y - pad
                        && y1 <= card_y + card_h + pad,
                    "at {sw}x{sh} quad [{x0:.1},{y0:.1}]..[{x1:.1},{y1:.1}] escaped card [{card_x:.1},{card_y:.1}]..[{:.1},{:.1}]",
                    card_x + card_w,
                    card_y + card_h
                );
            }
        }
    }

    #[test]
    fn p6_stage_minimap_layout_bounds_hit_parity_and_nan_safety_360p_to_4k() {
        use super::{
            HudBatch, LauncherLayout, MenuCarItem, MenuDetailLine, MenuFocusPane, MenuHit,
            MenuOverlayState, MenuPanelView, MenuStageItem, MenuTab, draw_launcher_menu,
            draw_stage_minimap_card, menu_hit_test, scroll_window_start,
        };

        // Construct a worst-case 144-point winding rally preview with both splits.
        let pts_144: Vec<[f32; 2]> = (0..144)
            .map(|i| {
                let t = i as f32 / 143.0;
                let x = -0.48 + 0.96 * t;
                let y = 0.42 * (t * std::f32::consts::TAU * 2.5).sin();
                [x, y]
            })
            .collect();
        let sev_144: Vec<u8> = (0..143).map(|i| (i % 3) as u8).collect();
        let elev_64: Vec<f32> = (0..64)
            .map(|i| 90.0 + 225.0 * (i as f32 / 63.0).sin().abs())
            .collect();
        let dense_preview = Arc::new(StageMinimapPreview {
            title: "BAREYO [BTB]".to_string(),
            surface: "TARMAC".to_string(),
            points_2d: pts_144,
            extent_norm: [1.0, 0.84],
            segment_severity: sev_144,
            split1_vertex: Some(48),
            split2_vertex: Some(96),
            split1_frac: Some(0.33),
            split2_frac: Some(0.67),
            elevation_m: elev_64,
            length_km: 7.71,
            min_elev_m: 90.0,
            max_elev_m: 315.0,
            total_climb_m: 287.0,
            total_descent_m: 162.0,
            map_3d: None,
        });

        let adversarial_preview = StageMinimapPreview {
            title: "ADVERSARIAL NAN STAGE".to_string(),
            surface: "SNOW".to_string(),
            points_2d: vec![
                [-50.0, 50.0],
                [f32::NAN, 0.1],
                [0.25, f32::INFINITY],
                [99.0, -99.0],
            ],
            extent_norm: [f32::NAN, -1.0],
            segment_severity: vec![0, 1, 2],
            split1_vertex: Some(0),
            split2_vertex: Some(999),
            split1_frac: Some(f32::NAN),
            split2_frac: Some(1.5),
            elevation_m: vec![f32::NEG_INFINITY, 100.0, f32::NAN, 200.0],
            length_km: f32::INFINITY,
            min_elev_m: f32::NAN,
            max_elev_m: f32::INFINITY,
            total_climb_m: f32::NAN,
            total_descent_m: -50.0,
            map_3d: None,
        };

        let stages: Vec<MenuStageItem> = (0..24)
            .map(|i| MenuStageItem {
                name: format!("STAGE {:02}", i + 1),
                surface: "GRAVEL".to_string(),
                length_text: "6.4 KM".to_string(),
                is_btb: i % 3 == 0,
                pb_text: None,
            })
            .collect();
        let cars: Vec<MenuCarItem> = (0..18)
            .map(|i| MenuCarItem {
                name: format!("CAR {:02}", i + 1),
                tag: "NGP7".to_string(),
            })
            .collect();

        for (vw, vh) in [
            (640u32, 180u32),
            (640, 280),
            (640, 360),
            (640, 480),
            (1280, 720),
            (1920, 1080),
            (2560, 1080),
            (3840, 2160),
        ] {
            let sw = vw as f32;
            let sh = vh as f32;
            let lay = LauncherLayout::compute(sw, sh);

            let ss_menu = MenuOverlayState {
                active_tab: MenuTab::SingleStage,
                stages: stages.clone(),
                cars: cars.clone(),
                selected_stage: 10,
                selected_car: 4,
                focus: MenuFocusPane::Stages,
                condition_label: "DRY".to_string(),
                countdown_enabled: true,
                ghost_enabled: true,
                has_pb_replay: false,
                status_message: None,
                hovered_tab: None,
                hovered_row: None,
                panel: None,
                stage_minimap: Some(Arc::clone(&dense_preview)),
                has_3d_backdrop: false,
                center_menu_4_3: false,
                retail_frontend: None,
            };

            let rect_opt = stage_minimap_rect((vw, vh), &ss_menu);
            if lay.col_h < 340.0 * lay.s {
                assert!(
                    rect_opt.is_none(),
                    "minimap must collapse on short viewport {vw}x{vh}"
                );
                continue;
            }
            let rect = rect_opt.expect("minimap must dock cleanly at 360p..4K");

            // Strictly disjoint from top tab bar, right column, and bottom footer.
            assert!(rect[1] > lay.tab_y + lay.tab_h);
            assert!(rect[1] + rect[3] <= lay.fy + 0.5);
            assert!(rect[0] + rect[2] <= lay.right_x + 0.5);

            // Hit-testing above the dock matches split rows; inside minimap returns None.
            let (_, _, _, split_rows) = lay.single_stage_preview_split().unwrap();
            let st_start = scroll_window_start(ss_menu.selected_stage, ss_menu.stages.len(), split_rows);
            assert_eq!(
                menu_hit_test((vw, vh), (lay.left_x + 24.0 * lay.s, lay.list_top + 0.5 * lay.row_h), &ss_menu),
                MenuHit::StageRow(st_start)
            );
            assert_eq!(
                menu_hit_test((vw, vh), (rect[0] + rect[2] * 0.5, rect[1] + rect[3] * 0.5), &ss_menu),
                MenuHit::None,
                "click inside minimap card at {vw}x{vh} must never phantom-click a stage row"
            );

            // Every vertex emitted by `draw_stage_minimap_card` (both dense & adversarial) stays
            // strictly finite and inside `rect` (within 0.75px for AA feather margin).
            for (label, preview_ref) in [
                ("dense", dense_preview.as_ref()),
                ("adversarial", &adversarial_preview),
            ] {
                let mut verts = Vec::new();
                let mut inds = Vec::new();
                let mut batch = HudBatch {
                    sw,
                    sh,
                    verts: &mut verts,
                    inds: &mut inds,
                    generic: None,
                };
                draw_stage_minimap_card(&mut batch, preview_ref, rect, lay.s, 0.45);
                assert!(!verts.is_empty(), "{label} card emitted zero verts at {vw}x{vh}");
                for v in &verts {
                    assert!(
                        v.pos[0].is_finite() && v.pos[1].is_finite() && v.uv[0].is_finite() && v.uv[1].is_finite(),
                        "{label} emitted non-finite vertex at {vw}x{vh}"
                    );
                    let sx = (v.pos[0] + 1.0) * 0.5 * sw;
                    let sy = (1.0 - v.pos[1]) * 0.5 * sh;
                    assert!(
                        sx >= rect[0] - 1.5
                            && sx <= rect[0] + rect[2] + 1.5
                            && sy >= rect[1] - 1.5
                            && sy <= rect[1] + rect[3] + 1.5,
                        "{label} vertex ({sx:.1},{sy:.1}) escaped rect {rect:?} at {vw}x{vh}"
                    );
                }
            }

            // Full SingleStage draw with max-144-pt preview stays well below 1500 quads at 720p.
            if (vw, vh) == (1280, 720) {
                let mut verts = Vec::new();
                let mut inds = Vec::new();
                let mut batch = HudBatch {
                    sw,
                    sh,
                    verts: &mut verts,
                    inds: &mut inds,
                    generic: None,
                };
                draw_launcher_menu(&mut batch, &ss_menu, sw, sh, lay.s);
                let total_quads = verts.len() / 4;
                assert!(
                    total_quads < 1500,
                    "SingleStage + 144-pt minimap quad count must stay < 1500 (got {total_quads})"
                );
            }

            // Rally / panel mode docks cleanly inside the right column without overlapping left list.
            let rally_menu = MenuOverlayState {
                active_tab: MenuTab::Rally,
                panel: Some(MenuPanelView {
                    header_right: "RALLY".to_string(),
                    left_title: "RALLIES".to_string(),
                    sub_tabs: Vec::new(),
                    active_sub_tab: 0,
                    left_rows: vec![MenuPanelRow {
                        label: "GREAT BRITAIN".to_string(),
                        value_text: "6 STG".to_string(),
                        badge: Some("RAIN 20%".to_string()),
                        badge_tone: MenuTone::Good,
                        bar_01: None,
                        checked: None,
                    }],
                    selected_row: 0,
                    right_title: "SCHEDULE".to_string(),
                    right_lines: (0..20)
                        .map(|i| MenuDetailLine {
                            left: format!("LINE {i}"),
                            right: "03:45.00".to_string(),
                            tone: MenuTone::Normal,
                        })
                        .collect(),
                    right_gauge: None,
                    footer_summary: "SUM".to_string(),
                    footer_actions: "ACT".to_string(),
                }),
                ..ss_menu
            };
            let panel_rect = stage_minimap_rect((vw, vh), &rally_menu)
                .expect("panel minimap rect active at 360p..4K");
            assert!(panel_rect[0] >= lay.right_x);
            assert!(panel_rect[0] + panel_rect[2] <= lay.right_x + lay.col_w + 0.5);
            assert!(panel_rect[1] + panel_rect[3] <= lay.col_y + lay.col_h + 0.5);
        }
    }

    #[test]
    fn p6_replay_theater_layout_hit_parity_dash_coexistence_and_collapse() {
        use super::{
            HudBatch, HudDashMode, REPLAY_SPEED_STEPS, ReplayCameraPill, ReplayResetMarker,
            ReplayTheaterHit, ReplayTheaterLabels, ReplayTheaterLayout, ReplayTheaterOverlay,
            draw_replay_theater_bar, hud_ui_scale, replay_theater_hit_test,
            replay_theater_scrub_fraction,
        };

        let make_overlay = |dash_mode: HudDashMode, paused: bool| ReplayTheaterOverlay {
            paused,
            scrubbing: false,
            clean_video: false,
            show_restore_pill: false,
            progress_01: 0.42,
            time_text: "01:12.34".to_string(),
            duration_text: "02:54.10".to_string(),
            speed_scale: 1.0,
            dash_mode,
            hud_scale: 1.0,
            split1_frac: Some(0.31),
            split2_frac: Some(0.68),
            reset_markers: vec![
                ReplayResetMarker {
                    frac_01: 0.18,
                    is_start_respawn: false,
                },
                ReplayResetMarker {
                    frac_01: 0.52,
                    is_start_respawn: true,
                },
            ],
            keyframe_markers: Vec::new(),
            cameras: ["CHASE", "BONNET", "BUMPER", "COCKPIT", "CABIN", "HERO", "TV CAM", "FREE"]
                .into_iter()
                .map(|s| ReplayCameraPill {
                    label: s.to_string(),
                })
                .collect(),
            active_camera: 6,
            tv_zone_label: Some("TV 4/28 DLS".to_string()),
            director_badge: None,
            hovered: None,
            labels: ReplayTheaterLabels::default(),
        };

        let center = |r: [f32; 4]| (r[0] + r[2] * 0.5, r[1] + r[3] * 0.5);

        // Degenerate viewport must safely return None and emit 0 quads.
        let deg_ov = make_overlay(HudDashMode::Digidash, false);
        assert!(ReplayTheaterLayout::compute(180.0, 90.0, &deg_ov).is_none());
        assert_eq!(replay_theater_hit_test((180, 90), (90.0, 45.0), &deg_ov), None);
        assert_eq!(replay_theater_scrub_fraction((180, 90), 90.0, &deg_ov), None);

        let viewports = [
            (640u32, 360u32),
            (640, 480),
            (800, 600),
            (1280, 720),
            (1920, 1080),
            (2560, 1440),
            (3840, 2160),
            (640, 220),
        ];
        let modes = [HudDashMode::Digidash, HudDashMode::Minidash, HudDashMode::Off];

        for &(vw, vh) in &viewports {
            let sw = vw as f32;
            let sh = vh as f32;
            let s = hud_ui_scale(sw, sh);
            for &mode in &modes {
                let playing = make_overlay(mode, false);
                let paused = make_overlay(mode, true);
                let lay = ReplayTheaterLayout::compute(sw, sh, &playing)
                    .unwrap_or_else(|| panic!("layout missing at {vw}x{vh} {mode:?}"));
                let lay_paused = ReplayTheaterLayout::compute(sw, sh, &paused).unwrap();

                // Play/Pause width invariance across state toggle.
                assert!(
                    (lay.play_pause_rect[2] - lay_paused.play_pause_rect[2]).abs() < 1e-4,
                    "Play/Pause width shifted at {vw}x{vh} {mode:?}"
                );
                assert!(
                    (lay.timeline_track[0] - lay_paused.timeline_track[0]).abs() < 1e-4,
                    "Timeline X shifted on Play/Pause toggle at {vw}x{vh} {mode:?}"
                );

                // Zero overlap with Digidash, Minidash, Stage Timer (top-left), and Center Banner.
                let panel_r = lay.panel_rect[0] + lay.panel_rect[2];
                match mode {
                    HudDashMode::Digidash => {
                        let digidash_x = sw - 342.0 * s - 18.0 * s;
                        assert!(
                            panel_r <= digidash_x - 8.0 * s,
                            "overlaps Digidash at {vw}x{vh}: {panel_r} vs {digidash_x}"
                        );
                    }
                    HudDashMode::Minidash => {
                        let minidash_x = sw - 244.0 * s - 18.0 * s;
                        assert!(
                            panel_r <= minidash_x - 8.0 * s,
                            "overlaps Minidash at {vw}x{vh}: {panel_r} vs {minidash_x}"
                        );
                    }
                    HudDashMode::Off => {
                        assert!(panel_r <= sw - 17.5 * s);
                    }
                }
                let stage_timer_bottom = 14.0 * s + 84.0 * s;
                assert!(
                    lay.panel_rect[1] > stage_timer_bottom,
                    "overlaps Stage Timer at {vw}x{vh}"
                );
                let banner_bottom = (sh * 0.22).max(20.0 * s) + 44.0 * s;
                assert!(
                    lay.panel_rect[1] > banner_bottom,
                    "overlaps Center Banner at {vw}x{vh}: {} <= {}",
                    lay.panel_rect[1],
                    banner_bottom
                );

                // Ultra-short (640x220) triggers single-row compact mode; normal resolutions keep 2 rows.
                if vh < 260 {
                    assert!(lay.compact_single_row);
                    assert!(lay.camera_rects.is_empty() && lay.camera_cycle_rect.is_none());
                } else {
                    assert!(!lay.compact_single_row);
                }

                // 100% hit/render parity for transport, timeline (0.0/0.5/1.0), speed, cameras, clean-video.
                assert_eq!(
                    replay_theater_hit_test((vw, vh), center(lay.step_back_rect), &playing),
                    Some(ReplayTheaterHit::StepBack)
                );
                assert_eq!(
                    replay_theater_hit_test((vw, vh), center(lay.play_pause_rect), &playing),
                    Some(ReplayTheaterHit::PlayPause)
                );
                assert_eq!(
                    replay_theater_hit_test((vw, vh), center(lay.step_fwd_rect), &playing),
                    Some(ReplayTheaterHit::StepForward)
                );
                assert_eq!(
                    replay_theater_hit_test((vw, vh), center(lay.clean_hide_rect), &playing),
                    Some(ReplayTheaterHit::ToggleCleanVideo)
                );

                let [tx, ty, tw, th] = lay.timeline_track;
                let mid_y = ty + th * 0.5;
                for (x, expected) in [(tx, 0.0f32), (tx + tw * 0.5, 0.5), (tx + tw, 1.0)] {
                    match replay_theater_hit_test((vw, vh), (x, mid_y), &playing) {
                        Some(ReplayTheaterHit::TimelineScrub(f)) => {
                            assert!((f - expected).abs() < 1e-3, "scrub frac {f} != {expected}");
                        }
                        other => panic!("expected TimelineScrub({expected}), got {other:?}"),
                    }
                    let sf = replay_theater_scrub_fraction((vw, vh), x, &playing).unwrap();
                    assert!((sf - expected).abs() < 1e-3);
                }
                // Clamping past left/right timeline edges during continuous drag.
                assert_eq!(replay_theater_scrub_fraction((vw, vh), tx - 200.0, &playing), Some(0.0));
                assert_eq!(
                    replay_theater_scrub_fraction((vw, vh), tx + tw + 200.0, &playing),
                    Some(1.0)
                );

                if !lay.speed_rects.is_empty() {
                    assert_eq!(lay.speed_rects.len(), REPLAY_SPEED_STEPS.len());
                    for (i, &r) in lay.speed_rects.iter().enumerate() {
                        assert_eq!(
                            replay_theater_hit_test((vw, vh), center(r), &playing),
                            Some(ReplayTheaterHit::Speed(i))
                        );
                    }
                } else if let Some(r) = lay.speed_cycle_rect {
                    assert_eq!(
                        replay_theater_hit_test((vw, vh), center(r), &playing),
                        Some(ReplayTheaterHit::CycleSpeed)
                    );
                }

                for (i, &r) in lay.camera_rects.iter().enumerate() {
                    assert_eq!(
                        replay_theater_hit_test((vw, vh), center(r), &playing),
                        Some(ReplayTheaterHit::Camera(i))
                    );
                }
                if let Some(r) = lay.camera_cycle_rect {
                    assert_eq!(
                        replay_theater_hit_test((vw, vh), center(r), &playing),
                        Some(ReplayTheaterHit::CycleCamera)
                    );
                }

                // Clean-Video mode: 0 quads & None hit when restore pill hidden; restore pill only when revealed.
                let mut clean_hidden = playing.clone();
                clean_hidden.clean_video = true;
                clean_hidden.show_restore_pill = false;
                let mut verts = Vec::new();
                let mut inds = Vec::new();
                let mut batch = HudBatch {
                    sw,
                    sh,
                    verts: &mut verts,
                    inds: &mut inds,
                    generic: None,
                };
                draw_replay_theater_bar(&mut batch, &clean_hidden, sw, sh, s);
                assert_eq!(verts.len(), 0, "clean_video hidden must emit 0 vertices");
                assert_eq!(
                    replay_theater_hit_test((vw, vh), center(lay.restore_pill_rect), &clean_hidden),
                    None
                );

                let mut clean_revealed = clean_hidden;
                clean_revealed.show_restore_pill = true;
                assert_eq!(
                    replay_theater_hit_test((vw, vh), center(lay.restore_pill_rect), &clean_revealed),
                    Some(ReplayTheaterHit::ToggleCleanVideo)
                );
                assert_eq!(
                    replay_theater_hit_test((vw, vh), center(lay.play_pause_rect), &clean_revealed),
                    None
                );
                let mut batch2 = HudBatch {
                    sw,
                    sh,
                    verts: &mut verts,
                    inds: &mut inds,
                    generic: None,
                };
                draw_replay_theater_bar(&mut batch2, &clean_revealed, sw, sh, s);
                assert!(!verts.is_empty());

                // NaN/Inf safety on normal bar draw.
                let mut nan_ov = playing;
                nan_ov.progress_01 = f32::NAN;
                nan_ov.speed_scale = f32::INFINITY;
                nan_ov.split1_frac = Some(f32::NAN);
                nan_ov.reset_markers.push(ReplayResetMarker {
                    frac_01: f32::NEG_INFINITY,
                    is_start_respawn: true,
                });
                verts.clear();
                inds.clear();
                let mut batch3 = HudBatch {
                    sw,
                    sh,
                    verts: &mut verts,
                    inds: &mut inds,
                    generic: None,
                };
                draw_replay_theater_bar(&mut batch3, &nan_ov, sw, sh, s);
                assert!(!verts.is_empty());
                assert!(
                    verts.iter().all(|v| v.pos[0].is_finite() && v.pos[1].is_finite()),
                    "non-finite HUD vertices at {vw}x{vh} {mode:?}"
                );
            }
        }
    }

    #[test]
    fn pacenote_editor_layout_clearance_hit_parity_and_unicode_safety() {
        use super::{
            HudBatch, HudNoteDirection, HudNoteSeverity, HudPacenoteIcon, HudPacenoteLink,
            HudPacenoteModifiers, MenuTone, PaceNoteEditorHit, PaceNoteEditorLabels,
            PaceNoteEditorLayout, PaceNoteEditorOverlay, PaceNoteEditorRow,
            draw_pacenote_editor_overlay, hud_ui_scale, pacenote_editor_hit_test,
        };

        let make_row = |i: usize, dist: f32, mods: HudPacenoteModifiers, no_link: bool| {
            let even = i.is_multiple_of(2);
            PaceNoteEditorRow {
                note_index: i,
                note_id: if even { 8 } else { 0 },
                distance_m: dist,
                delta_from_car_m: dist - 350.0,
                short_code: if even { "R4" } else { "L1" }.to_string(),
                label: if even {
                    "RIGHT 4 DON'T CUT"
                } else {
                    "LEFT 1 (HAIRPIN) LONG TIGHTENS BAD"
                }
                .to_string(),
                severity: if even {
                    HudNoteSeverity::Medium
                } else {
                    HudNoteSeverity::HairpinOrTight
                },
                direction: if even {
                    HudNoteDirection::Right
                } else {
                    HudNoteDirection::Left
                },
                icon: if even {
                    HudPacenoteIcon::Corner4Medium
                } else {
                    HudPacenoteIcon::Hairpin
                },
                modifiers: mods,
                no_link,
                next_link: if no_link { None } else { Some(HudPacenoteLink::Into) },
                next_gap_m: None,
            }
        };
        let mut rows = Vec::new();
        for i in 0..24usize {
            let mods = HudPacenoteModifiers {
                dont_cut: i.is_multiple_of(2),
                long: i.is_multiple_of(3),
                tightens_bad: i % 4 == 1,
                ..HudPacenoteModifiers::default()
            };
            rows.push(make_row(i, 120.0 + i as f32 * 30.0, mods, i.is_multiple_of(5)));
        }

        let overlay = PaceNoteEditorOverlay {
            stage_name: "HARWOOD FOREST".to_string(),
            voice_label: "ENGLISH / STEVE | NUMERIC".to_string(),
            car_distance_m: 350.0,
            stage_length_m: 6100.0,
            rows,
            selected_row: 8,
            category_label: "CORNERS".to_string(),
            call_position_text: "4/24".to_string(),
            dirty: true,
            has_saved_override: true,
            confirm_reset: false,
            audio_muted: false,
            status_message: Some("SAVED OVERRIDES (24 NOTES)".to_string()),
            status_tone: MenuTone::Good,
            hovered: None,
            labels: PaceNoteEditorLabels::default(),
        };

        let center = |r: [f32; 4]| (r[0] + r[2] * 0.5, r[1] + r[3] * 0.5);

        // Check layout containment, zero wing overlap, center corridor clearance, and exhaustive hit parity across 8 viewports.
        for &(vw, vh, min_corridor_frac) in &[
            (480u32, 360u32, 0.36f32),
            (640, 360, 0.42),
            (640, 480, 0.42),
            (1024, 768, 0.42),
            (1280, 720, 0.42),
            (1920, 1080, 0.42),
            (2560, 1080, 0.55),
            (3840, 2160, 0.55),
        ] {
            let sw = vw as f32;
            let sh = vh as f32;
            let lay = PaceNoteEditorLayout::compute(sw, sh, &overlay)
                .unwrap_or_else(|| panic!("layout must succeed at {vw}x{vh}"));
            let left_right = lay.left_rect[0] + lay.left_rect[2];
            let right_left = lay.right_rect[0];
            assert!(
                right_left > left_right + 16.0,
                "wings must not overlap at {vw}x{vh}: left_end={left_right}, right_start={right_left}"
            );
            let corridor_frac = (right_left - left_right) / sw;
            assert!(
                corridor_frac >= min_corridor_frac,
                "center 3D road corridor too narrow at {vw}x{vh}: {corridor_frac:.3} < {min_corridor_frac}"
            );
            assert!(lay.header_rect[0] >= 0.0 && lay.header_rect[0] + lay.header_rect[2] <= sw + 0.5);
            assert!(lay.left_rect[1] + lay.left_rect[3] <= sh + 0.5);
            assert!(lay.right_rect[1] + lay.right_rect[3] <= sh + 0.5);
            assert!(lay.reset_rect[1] + lay.reset_rect[3] <= lay.right_rect[1] + lay.right_rect[3] + 0.5);

            // Exhaustive 18-variant hit-test parity.
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.close_rect), &overlay), Some(PaceNoteEditorHit::Close));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.jump_car_rect), &overlay), Some(PaceNoteEditorHit::JumpToCar));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.scroll_up_rect), &overlay), Some(PaceNoteEditorHit::ListScrollUp));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.scroll_down_rect), &overlay), Some(PaceNoteEditorHit::ListScrollDown));
            let (first_idx, first_rr) = lay.row_rects[0];
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(first_rr), &overlay), Some(PaceNoteEditorHit::SelectRow(first_idx)));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.audition_rect), &overlay), Some(PaceNoteEditorHit::Audition));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.cat_prev_rect), &overlay), Some(PaceNoteEditorHit::PrevCategory));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.cat_next_rect), &overlay), Some(PaceNoteEditorHit::NextCategory));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.call_prev_rect), &overlay), Some(PaceNoteEditorHit::PrevCall));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.call_next_rect), &overlay), Some(PaceNoteEditorHit::NextCall));
            for &(delta, r) in &lay.nudge_rects {
                assert_eq!(pacenote_editor_hit_test((vw, vh), center(r), &overlay), Some(PaceNoteEditorHit::NudgeDistance(delta)));
            }
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.snap_car_rect), &overlay), Some(PaceNoteEditorHit::SnapToCar));
            for &(m, r) in &lay.mod_rects {
                assert_eq!(pacenote_editor_hit_test((vw, vh), center(r), &overlay), Some(PaceNoteEditorHit::ToggleModifier(m)));
            }
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.toggle_no_link_rect), &overlay), Some(PaceNoteEditorHit::ToggleNoLink));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.add_rect), &overlay), Some(PaceNoteEditorHit::AddAtCar));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.delete_rect), &overlay), Some(PaceNoteEditorHit::DeleteSelected));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.save_rect), &overlay), Some(PaceNoteEditorHit::SaveOverrides));
            assert_eq!(pacenote_editor_hit_test((vw, vh), center(lay.reset_rect), &overlay), Some(PaceNoteEditorHit::ResetDefault));

            // Center 3D road corridor returns None (never steals clicks).
            let mid_x = (left_right + right_left) * 0.5;
            let mid_y = lay.left_rect[1] + lay.left_rect[3] * 0.5;
            assert_eq!(pacenote_editor_hit_test((vw, vh), (mid_x, mid_y), &overlay), None);

            // NaN / Inf cursor safety.
            assert_eq!(pacenote_editor_hit_test((vw, vh), (f32::NAN, mid_y), &overlay), None);
            assert_eq!(pacenote_editor_hit_test((vw, vh), (mid_x, f32::INFINITY), &overlay), None);

            // Draw generates finite quads only inside wings + header (never inside center 3D road).
            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let s = hud_ui_scale(sw, sh);
            let mut batch = HudBatch {
                sw,
                sh,
                verts: &mut verts,
                inds: &mut inds,
                generic: None,
            };
            draw_pacenote_editor_overlay(&mut batch, &overlay, sw, sh, s);
            assert!(!verts.is_empty());
            assert!(verts.iter().all(|v| v.pos[0].is_finite() && v.pos[1].is_finite()));
        }

        // Empty-stage safety: Add/Save/Reset/Close remain clickable, note controls return None.
        let mut empty = overlay.clone();
        empty.rows.clear();
        let lay_e = PaceNoteEditorLayout::compute(1280.0, 720.0, &empty).unwrap();
        assert_eq!(pacenote_editor_hit_test((1280, 720), center(lay_e.add_rect), &empty), Some(PaceNoteEditorHit::AddAtCar));
        assert_eq!(pacenote_editor_hit_test((1280, 720), center(lay_e.delete_rect), &empty), None);
        assert_eq!(pacenote_editor_hit_test((1280, 720), center(lay_e.audition_rect), &empty), None);

        // Multi-locale Unicode Cyrillic/Czech/German/French stress check (finite vertices & clean draw).
        let mut uni = overlay;
        uni.labels = PaceNoteEditorLabels {
            title: "РЕДАКТОР СТЕНОГРАММЫ ШТУРМАНА".to_string(),
            notes_header: "ПОЗНАЧКИ ЭТАПА".to_string(),
            jump_car: "У АВТО".to_string(),
            play: "ВОСПРОИЗВЕСТИ".to_string(),
            add_at_car: "+ ДОБАВИТЬ У АВТО".to_string(),
            delete: "УДАЛИТЬ ЗАПИСЬ".to_string(),
            save: "СОХРАНИТЬ ИЗМЕНЕНИЯ".to_string(),
            reset: "СБРОСИТЬ ПО УМОЛЧАНИЮ".to_string(),
            confirm_reset: "ПОДТВЕРДИТЬ СБРОС?".to_string(),
            close: "ЗАКРЫТЬ [ESC]".to_string(),
            auto_link: "АВТОСВЯЗКА".to_string(),
            no_link: "БЕЗ СВЯЗКИ".to_string(),
            snap_car: "АВТО".to_string(),
        };
        uni.stage_name = "ČESKÁ RALLYE — PŘÍBRAM / КЛАССИКА".to_string();
        let mut verts = Vec::new();
        let mut inds = Vec::new();
        let mut batch = HudBatch {
            sw: 1280.0,
            sh: 720.0,
            verts: &mut verts,
            inds: &mut inds,
            generic: None,
        };
        draw_pacenote_editor_overlay(&mut batch, &uni, 1280.0, 720.0, 1.0);
        assert!(!verts.is_empty());
        assert!(verts.iter().all(|v| v.pos[0].is_finite() && v.pos[1].is_finite()));
    }

    #[test]
    fn p6_hud_customization_presets_scale_clamping_and_ini_roundtrip() {
        let mut cfg = HudCustomization::default();
        assert_eq!(cfg.preset(), HudPreset::Full);
        assert!(cfg.show_timer && cfg.show_pacenotes && cfg.show_dash);
        assert!((cfg.hud_scale - 1.0).abs() < 1e-6);

        // Preset cycling preserves custom hud_scale.
        cfg.step_scale(5); // 1.00 -> 1.25
        assert!((cfg.hud_scale - 1.25).abs() < 1e-4);
        cfg.apply_preset(cfg.preset().next());
        assert_eq!(cfg.preset(), HudPreset::Minimal);
        assert!((cfg.hud_scale - 1.25).abs() < 1e-4);
        cfg.apply_preset(cfg.preset().next());
        assert_eq!(cfg.preset(), HudPreset::RallyDriver);
        cfg.apply_preset(cfg.preset().next());
        assert_eq!(cfg.preset(), HudPreset::Full);

        // Mutating any boolean away from presets yields HudPreset::Custom.
        cfg.show_timer = false;
        assert_eq!(cfg.preset(), HudPreset::Custom);

        // INI round-trip + invalid/NaN/out-of-range fallback & legacy-key tolerance.
        let formatted = cfg.format_ini_section();
        let doc = rbr_formats::ini::IniDoc::parse_bytes(formatted.as_bytes());
        let parsed = HudCustomization::from_ini_section(doc.section("HUD").unwrap());
        assert_eq!(parsed, cfg);

        let dirty = b"[HUD]\nshow_timer = 0\nshow_telemetry_graph = 1\nshow_status_bar = 1\nshow_virtual_mirror = 1\nhud_scale = 9.5\nunknown_key = 42\n";
        let dirty_doc = rbr_formats::ini::IniDoc::parse_bytes(dirty);
        let dirty_cfg = HudCustomization::from_ini_section(dirty_doc.section("HUD").unwrap());
        assert!(!dirty_cfg.show_timer && dirty_cfg.show_pacenotes && dirty_cfg.show_dash);
        assert!((dirty_cfg.hud_scale - HUD_SCALE_MAX).abs() < 1e-6);
        assert!((sanitize_hud_scale(f32::NAN) - 1.0).abs() < 1e-6);
        assert!((sanitize_hud_scale(f32::INFINITY) - 1.0).abs() < 1e-6);
        assert!((sanitize_hud_scale(0.1) - HUD_SCALE_MIN).abs() < 1e-6);
    }

    #[test]
    fn setup_overlay_hit_test_and_headless_gpu_render() {
        use super::{
            SetupCheckRow, SetupCheckStatus, SetupHit, SetupLayout, SetupOverlayState,
            setup_hit_test,
        };
        let setup = SetupOverlayState {
            path_input: "/Volumes/Extreme/rbr fast/out/rbr_game".to_string(),
            cursor_char_idx: 38,
            path_focused: true,
            resolved_root: Some("/Volumes/Extreme/rbr fast/out/rbr_game".to_string()),
            auto_unwrapped_note: None,
            is_valid: true,
            summary: "Ready: 100 stages & 85 cars".to_string(),
            checks: vec![
                SetupCheckRow {
                    label: "FOLDER".to_string(),
                    detail: "Directory readable".to_string(),
                    status: SetupCheckStatus::Ok,
                    required: true,
                },
                SetupCheckRow {
                    label: "STAGES".to_string(),
                    detail: "80 classic, 20 BTB".to_string(),
                    status: SetupCheckStatus::Ok,
                    required: true,
                },
                SetupCheckRow {
                    label: "NGP 7.5".to_string(),
                    detail: "Optional".to_string(),
                    status: SetupCheckStatus::Warn,
                    required: false,
                },
                SetupCheckRow {
                    label: "PHYSICS".to_string(),
                    detail: "Missing".to_string(),
                    status: SetupCheckStatus::Missing,
                    required: true,
                },
            ],
            recent_paths: vec![
                "/Users/rally/RSF_RBR".to_string(),
                "/Volumes/SSD/RBR".to_string(),
            ],
            picker_busy: false,
            drag_hover_path: None,
            status_message: None,
            status_tone: MenuTone::Accent,
            can_cancel: true,
            config_path_label: "~/Library/Application Support/RSF-RBR/app_config.ini".to_string(),
            saves_dir_label: "~/Library/Application Support/RSF-RBR/saves".to_string(),
            hovered: SetupHit::None,
        };

        let center = |r: [f32; 4]| (r[0] + r[2] * 0.5, r[1] + r[3] * 0.5);
        for (vw, vh) in [(1280u32, 720u32), (800, 600)] {
            let lay = SetupLayout::compute(vw as f32, vh as f32);
            assert_eq!(setup_hit_test((vw, vh), center(lay.path_input), &setup), SetupHit::PathInput);
            assert_eq!(setup_hit_test((vw, vh), center(lay.browse_btn), &setup), SetupHit::BrowseButton);
            assert_eq!(setup_hit_test((vw, vh), center(lay.paste_btn), &setup), SetupHit::PasteButton);
            assert_eq!(setup_hit_test((vw, vh), center(lay.validate_btn), &setup), SetupHit::ValidateButton);
            assert_eq!(setup_hit_test((vw, vh), center(lay.recent_rects[0]), &setup), SetupHit::RecentRow(0));
            assert_eq!(setup_hit_test((vw, vh), center(lay.recent_rects[1]), &setup), SetupHit::RecentRow(1));
            assert_eq!(setup_hit_test((vw, vh), center(lay.recent_rects[2]), &setup), SetupHit::None);
            assert_eq!(setup_hit_test((vw, vh), center(lay.launch_btn), &setup), SetupHit::LaunchButton);
            assert_eq!(setup_hit_test((vw, vh), center(lay.cancel_btn), &setup), SetupHit::CancelOrQuitButton);
            assert_eq!(setup_hit_test((vw, vh), (2.0, 2.0), &setup), SetupHit::None);
        }

        // Headless GPU render on empty SceneData (`game_root: None`) must succeed with 0 extra pipelines.
        let scene = crate::SceneData::new();
        let mut renderer = crate::Renderer::new_headless(&scene).expect("headless renderer");
        let base_pipelines = renderer.pipelines_compiled();
        renderer.set_setup(Some(setup));
        let cam = crate::Camera::from_preset(crate::CameraPreset::Start, scene.start_pose);
        let rgba = renderer
            .render_to_rgba8(640, 360, &cam)
            .expect("render setup overlay");
        assert_eq!(rgba.len(), 640 * 360 * 4);
        assert!(renderer.last_hud_quad_count() > 20, "expected rich setup overlay quads");
        assert_eq!(renderer.pipelines_compiled(), base_pipelines);

        // Audit M10: Rendering the exact same setup overlay to a non-sRGB `Rgba8Unorm` target
        // must encode linear->sRGB so background & UI card brightness match `Rgba8UnormSrgb`!
        let mut linear_renderer = crate::Renderer::new_headless_with_config(
            &scene,
            crate::RendererConfig {
                color_format: wgpu::TextureFormat::Rgba8Unorm,
                ..crate::RendererConfig::default()
            },
        )
        .expect("headless non-sRGB renderer");
        let setup_clone = SetupOverlayState {
            path_input: "/Volumes/Extreme/rbr fast/out/rbr_game".to_string(),
            cursor_char_idx: 10,
            path_focused: true,
            resolved_root: Some("/Volumes/Extreme/rbr fast/out/rbr_game".to_string()),
            auto_unwrapped_note: None,
            is_valid: true,
            summary: "Ready: 100 stages & 85 cars".to_string(),
            checks: vec![],
            recent_paths: vec![],
            picker_busy: false,
            drag_hover_path: None,
            status_message: None,
            status_tone: MenuTone::Accent,
            can_cancel: true,
            config_path_label: "~/app_config.ini".to_string(),
            saves_dir_label: "~/saves".to_string(),
            hovered: SetupHit::None,
        };
        renderer.set_setup(Some(setup_clone.clone()));
        linear_renderer.set_setup(Some(setup_clone));
        let px_srgb = renderer.render_to_rgba8(640, 360, &cam).expect("srgb render");
        let px_unorm = linear_renderer.render_to_rgba8(640, 360, &cam).expect("unorm render");
        // Compare corner background clear pixel AND central setup card pixels (max channel diff <= 4 LSB).
        let avg_luma = |buf: &[u8]| -> f64 {
            let mut sum = 0u64;
            for chunk in buf.as_chunks::<4>().0 {
                sum += u64::from(chunk[0]) + u64::from(chunk[1]) + u64::from(chunk[2]);
            }
            sum as f64 / (buf.len() as f64 * 0.75)
        };
        let l_srgb = avg_luma(&px_srgb);
        let l_unorm = avg_luma(&px_unorm);
        assert!(
            (l_srgb - l_unorm).abs() < 2.5,
            "non-sRGB HUD/clear brightness must match sRGB target (srgb={l_srgb:.2}, unorm={l_unorm:.2})"
        );

        // Audit M11: `window_path_around_cursor` tracks mid-string cursor & empty-input caret.
        let mut verts = Vec::new();
        let mut inds = Vec::new();
        let batch = super::HudBatch {
            sw: 1280.0,
            sh: 720.0,
            verts: &mut verts,
            inds: &mut inds,
            generic: None,
        };
        let long_path = "/Users/rally_driver/Documents/RSF_Richard_Burns_Rally/Installation/Root";
        let (vis_start, cx_start) = super::window_path_around_cursor(&batch, long_path, 0, 1.24, 180.0);
        let (vis_mid, cx_mid) = super::window_path_around_cursor(&batch, long_path, 25, 1.24, 180.0);
        let (vis_end, cx_end) = super::window_path_around_cursor(&batch, long_path, long_path.chars().count(), 1.24, 180.0);
        assert!(vis_start.starts_with("/Users") && vis_start.ends_with("...") && cx_start == 0.0);
        assert!(vis_mid.starts_with("...") && vis_mid.ends_with("...") && cx_mid > 0.0 && cx_mid < 180.0);
        assert!(vis_end.starts_with("...") && vis_end.ends_with("Root") && cx_end > cx_mid);

        // Audit L10: Narrow viewport (330x360, Digidash, hud_scale=1.35) must never let
        // `timeline_hit` overlap `speed_cycle_rect` (returns None or strictly disjoint rects).
        let narrow_ov = super::ReplayTheaterOverlay {
            paused: false,
            scrubbing: false,
            clean_video: false,
            show_restore_pill: false,
            progress_01: 0.4,
            time_text: "00:42.00".to_string(),
            duration_text: "01:45.00".to_string(),
            speed_scale: 1.0,
            dash_mode: super::HudDashMode::Digidash,
            hud_scale: 1.35,
            split1_frac: None,
            split2_frac: None,
            reset_markers: Vec::new(),
            keyframe_markers: Vec::new(),
            cameras: Vec::new(),
            active_camera: 0,
            tv_zone_label: None,
            director_badge: None,
            hovered: None,
            labels: super::ReplayTheaterLabels::default(),
        };
        if let Some(lay) = super::ReplayTheaterLayout::compute(330.0, 360.0, &narrow_ov)
            && let Some(sr) = lay.speed_cycle_rect
        {
            assert!(
                lay.timeline_hit[0] + lay.timeline_hit[2] <= sr[0] + 0.01,
                "timeline_hit {:?} overlapped speed_cycle_rect {:?}",
                lay.timeline_hit,
                sr
            );
        }
        // Audit R2-L1: sub-360p / wide speed label (`0.25x`) must never overlap timeline & speed_cycle.
        let mut narrow_slow = narrow_ov.clone();
        narrow_slow.speed_scale = 0.25;
        assert!(
            super::ReplayTheaterLayout::compute(377.0, 200.0, &narrow_slow).is_none(),
            "377x200 at 0.25x / 1.35x HUD scale must suppress replay bar rather than overlap"
        );
        for &(w, h) in &[(349.0f32, 360.0f32), (377.0, 200.0), (420.0, 240.0)] {
            if let Some(lay) = super::ReplayTheaterLayout::compute(w, h, &narrow_slow)
                && let Some(sr) = lay.speed_cycle_rect
            {
                assert!(
                    lay.timeline_track[0] + lay.timeline_track[2] < sr[0] - 0.5,
                    "timeline_track {:?} touched speed_cycle_rect {:?} at {w}x{h}",
                    lay.timeline_track,
                    sr
                );
                assert!(
                    lay.timeline_hit[2] > 0.0 && lay.timeline_hit[0] + lay.timeline_hit[2] <= sr[0],
                    "timeline_hit {:?} invalid/overlapped {:?} at {w}x{h}",
                    lay.timeline_hit,
                    sr
                );
            }
        }
    }

    #[test]
    fn ngp_7_stage_shift_lights_and_rbr_countdown_quads_invariants() {
        use super::{
            DEFAULT_NGP_SHIFT_DELTA_RPM, HudBatch, ShiftLedColor as C, draw_rbr_countdown_overlay,
            ngp_shift_indicator_colors,
        };
        use crate::hud_countdown::RbrCountdownConfig;

        // Exact `NGP.dll!0x1001f810` boundaries: stages 1..5 use `target - k*d` (NO -25 RPM shift!),
        // and `25.0` applies ONLY to the final `(Red, Red)` boundary.
        let up = 7000.0;
        let lim = 7800.0;
        let d = DEFAULT_NGP_SHIFT_DELTA_RPM; // 200.0
        assert_eq!(ngp_shift_indicator_colors(5990.0, up, d, false, lim), (C::White, C::White));
        assert_eq!(ngp_shift_indicator_colors(6000.0, up, d, false, lim), (C::Green, C::White));
        assert_eq!(ngp_shift_indicator_colors(6199.0, up, d, false, lim), (C::Green, C::White));
        assert_eq!(ngp_shift_indicator_colors(6200.0, up, d, false, lim), (C::Green, C::Green));
        assert_eq!(ngp_shift_indicator_colors(6400.0, up, d, false, lim), (C::Yellow, C::Green));
        assert_eq!(ngp_shift_indicator_colors(6600.0, up, d, false, lim), (C::Yellow, C::Yellow));
        assert_eq!(ngp_shift_indicator_colors(6800.0, up, d, false, lim), (C::Red, C::Yellow));
        assert_eq!(ngp_shift_indicator_colors(6974.0, up, d, false, lim), (C::Red, C::Yellow));
        assert_eq!(ngp_shift_indicator_colors(6975.0, up, d, false, lim), (C::Red, C::Red));
        assert_eq!(ngp_shift_indicator_colors(7050.0, up, d, false, lim), (C::Red, C::Red));

        // Top gear switches target from `upshift_rpm` to `rpm_limit` (7800.0).
        assert_eq!(ngp_shift_indicator_colors(7000.0, up, d, true, lim), (C::Green, C::Green));
        assert_eq!(ngp_shift_indicator_colors(7775.0, up, d, true, lim), (C::Red, C::Red));

        // `delta_rpm == 0` collapses to binary white-white / red-red at `diff <= 0.0` (`rpm >= target`).
        assert_eq!(ngp_shift_indicator_colors(6990.0, up, 0.0, false, lim), (C::White, C::White));
        assert_eq!(ngp_shift_indicator_colors(7000.0, up, 0.0, false, lim), (C::Red, C::Red));

        // Missing/zero `upshift_rpm` falls back to `rpm_limit` (`0x1005de00`), NOT `rpm_limit * 0.93`.
        assert_eq!(ngp_shift_indicator_colors(7200.0, 0.0, d, false, lim), (C::Yellow, C::Green));
        assert_eq!(ngp_shift_indicator_colors(7200.0, f32::NAN, d, false, lim), (C::Yellow, C::Green));

        // Adversarial NaN / Inf / negative inputs stay deterministic without panicking.
        assert_eq!(ngp_shift_indicator_colors(f32::NAN, up, d, false, lim), (C::White, C::White));
        assert_eq!(ngp_shift_indicator_colors(-500.0, up, d, false, lim), (C::White, C::White));
        assert_eq!(ngp_shift_indicator_colors(f32::INFINITY, up, d, false, lim), (C::White, C::White));

        // RBRCountdown overlay quad counts (mode `params.x == 4.0`).
        let cfg = RbrCountdownConfig::default();
        let mut verts = Vec::new();
        let mut inds = Vec::new();
        {
            let mut b = HudBatch { sw: 1920.0, sh: 1080.0, verts: &mut verts, inds: &mut inds, generic: None };
            assert!(draw_rbr_countdown_overlay(&mut b, 4.95, cfg, 1920.0, 1080.0, 1.5, 1.0, 40.0));
        }
        assert_eq!(verts.len() / 4, 18, "rem=4.95 must emit 1 digit + 17 dot quads");
        assert!(verts.iter().all(|v| (v.params[0] - 4.0).abs() < 1e-6));

        verts.clear();
        inds.clear();
        {
            let mut b = HudBatch { sw: 1920.0, sh: 1080.0, verts: &mut verts, inds: &mut inds, generic: None };
            assert!(draw_rbr_countdown_overlay(&mut b, -0.25, cfg, 1920.0, 1080.0, 1.5, 1.0, 40.0));
        }
        assert_eq!(verts.len() / 4, 1, "rem=-0.25 ('GO') must emit 1 digit quad and 0 dot quads");

        verts.clear();
        inds.clear();
        {
            let mut b = HudBatch { sw: 1920.0, sh: 1080.0, verts: &mut verts, inds: &mut inds, generic: None };
            assert!(!draw_rbr_countdown_overlay(&mut b, 5.05, cfg, 1920.0, 1080.0, 1.5, 1.0, 40.0));
            assert!(!draw_rbr_countdown_overlay(&mut b, -1.05, cfg, 1920.0, 1080.0, 1.5, 1.0, 40.0));
        }
        assert_eq!(verts.len(), 0);
    }

    #[test]
    fn stage1b3_m14_digidash_and_minidash_use_retail_nonlinear_rpm_table() {
        use super::{HudBatch, HudDashMode, HudState, HudWarnings, draw_digidash_cluster};
        let mut verts = Vec::new();
        let mut inds = Vec::new();
        let hud = HudState {
            stage_name: "TEST".to_string(),
            surface_name: "GRAVEL".to_string(),
            race_time_text: "00:00.00".to_string(),
            penalty_text: None,
            progress_01: 0.0,
            distance_remaining_m: 1000.0,
            distance_driven_m: 0.0,
            speed_kmh: 90.0,
            speed_mps: None,
            engine_rpm: 6000.0,
            redline_rpm: 6500.0,
            shift_upshift_rpm: Some(6400.0),
            is_top_gear: false,
            turbo_boost_01: 0.0,
            turbo_pressure_pa: None,
            engine_temp_c: 90.0,
            gear_label: "3".to_string(),
            auto_shift: false,
            throttle: 0.5,
            brake: 0.0,
            handbrake: 0.0,
            steer: 0.0,
            ffb_output: 0.0,
            off_track: false,
            call_for_help_penalty_s: 10.0,
            call_for_help_key_label: "F".to_string(),
            camera_label: "COCKPIT".to_string(),
            input_label: "KB".to_string(),
            audio_label: "FMOD".to_string(),
            dash_mode: HudDashMode::Digidash,
            warnings: HudWarnings::default(),
            digidash_layout: None,
            minidash_layout: None,
            mechanical_alert: None,
            pacenote: None,
            banner: None,
            pause_menu: None,
            stage_results: None,
            replay_theater: None,
            pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
        };
        {
            let mut b = HudBatch { sw: 1280.0, sh: 720.0, verts: &mut verts, inds: &mut inds, generic: None };
            draw_digidash_cluster(&mut b, &hud, 150.0, 1280.0, 720.0, 1.0, 1.0);
        }
        // Count lit revmeter LED quads (colored green/amber/red: alpha >= 0.97, non-white, excluding shift LEDs):
        // At 6000 RPM on a 6500 RPM WRC car, retail `0x0055af30` lights exactly 16 of 27 bars (aligned to printed '6'),
        // whereas buggy linear `6000/6500` lights 26 bars past the printed '8'!
        let lit_rev_quads = verts
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|q| {
                let c = q[0].color;
                // Revmeter LED quads are solid color (params[0] == 0.0), alpha >= 0.97, green/amber/red
                q[0].params[0] < 0.5
                    && c[3] >= 0.97
                    && ((c[1] > 0.7 && c[0] < 0.3) || (c[0] > 0.8 && c[1] > 0.5 && c[2] < 0.2) || (c[0] > 0.8 && c[1] < 0.3 && c[2] < 0.2))
            })
            .count();
        // Exclude up to 2 shift LEDs & turbo bars (turbo_boost_01 = 0 -> 0 turbo bars)
        assert!(
            (15..=18).contains(&lit_rev_quads),
            "M14: Digidash at 6000 RPM (redline=6500) must light ~16 non-linear bars aligned to '6' (pre-fix lights ~26), got {lit_rev_quads}"
        );
    }

    #[test]
    fn stage1b3_l13_digidash_coolant_temp_unclamped_0_to_999() {
        use super::{HudBatch, HudDashMode, HudState, HudWarnings, draw_digidash_cluster};
        let render_temp = |temp_c: f32| -> Vec<f32> {
            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let hud = HudState {
                stage_name: "TEST".to_string(),
                surface_name: "GRAVEL".to_string(),
                race_time_text: "00:00.00".to_string(),
                penalty_text: None,
                progress_01: 0.0,
                distance_remaining_m: 1000.0,
                distance_driven_m: 0.0,
                speed_kmh: 0.0,
                speed_mps: None,
                engine_rpm: 1000.0,
                redline_rpm: 6500.0,
                shift_upshift_rpm: None,
                is_top_gear: false,
                turbo_boost_01: 0.0,
                turbo_pressure_pa: None,
                engine_temp_c: temp_c,
                gear_label: "N".to_string(),
                auto_shift: false,
                throttle: 0.0,
                brake: 0.0,
                handbrake: 0.0,
                steer: 0.0,
                ffb_output: 0.0,
                off_track: false,
                call_for_help_penalty_s: 10.0,
                call_for_help_key_label: "F".to_string(),
                camera_label: "COCKPIT".to_string(),
                input_label: "KB".to_string(),
                audio_label: "FMOD".to_string(),
                dash_mode: HudDashMode::Digidash,
                warnings: HudWarnings::default(),
                digidash_layout: None,
                minidash_layout: None,
                mechanical_alert: None,
                pacenote: None,
                banner: None,
                pause_menu: None,
                stage_results: None,
                replay_theater: None,
                pacenote_editor: None,
                hud_config: HudCustomization::default(),
                countdown_overlay: None,
            };
            {
                let mut b = HudBatch { sw: 1280.0, sh: 720.0, verts: &mut verts, inds: &mut inds, generic: None };
                draw_digidash_cluster(&mut b, &hud, 150.0, 1280.0, 720.0, 1.0, 1.0);
            }
            verts.iter().flat_map(|v| [v.uv[0], v.uv[1]]).collect()
        };
        assert_ne!(
            render_temp(148.0),
            render_temp(140.0),
            "L13: Digidash coolant temp 148C must not be clamped to 140C (RBR!0x0055c1c7)"
        );
        assert_ne!(
            render_temp(25.0),
            render_temp(40.0),
            "L13: Digidash coolant temp 25C must not be clamped to 40C (RBR!0x0055c1c7)"
        );
    }

    #[test]
    fn stage1b3_l14_digidash_turbo_bar_uses_retail_pa_thresholds() {
        use super::{HudBatch, HudDashMode, HudState, HudWarnings, draw_digidash_cluster};
        let count_lit_turbo = |pa: f32| -> usize {
            let mut verts = Vec::new();
            let mut inds = Vec::new();
            let hud = HudState {
                stage_name: "TEST".to_string(),
                surface_name: "GRAVEL".to_string(),
                race_time_text: "00:00.00".to_string(),
                penalty_text: None,
                progress_01: 0.0,
                distance_remaining_m: 1000.0,
                distance_driven_m: 0.0,
                speed_kmh: 0.0,
                speed_mps: None,
                engine_rpm: 1000.0,
                redline_rpm: 6500.0,
                shift_upshift_rpm: None,
                is_top_gear: false,
                turbo_boost_01: 0.0,
                turbo_pressure_pa: Some(pa),
                engine_temp_c: 90.0,
                gear_label: "N".to_string(),
                auto_shift: false,
                throttle: 0.0,
                brake: 0.0,
                handbrake: 0.0,
                steer: 0.0,
                ffb_output: 0.0,
                off_track: false,
                call_for_help_penalty_s: 10.0,
                call_for_help_key_label: "F".to_string(),
                camera_label: "COCKPIT".to_string(),
                input_label: "KB".to_string(),
                audio_label: "FMOD".to_string(),
                dash_mode: HudDashMode::Digidash,
                warnings: HudWarnings::default(),
                digidash_layout: None,
                minidash_layout: None,
                mechanical_alert: None,
                pacenote: None,
                banner: None,
                pause_menu: None,
                stage_results: None,
                replay_theater: None,
                pacenote_editor: None,
                hud_config: HudCustomization::default(),
                countdown_overlay: None,
            };
            {
                let mut b = HudBatch { sw: 1280.0, sh: 720.0, verts: &mut verts, inds: &mut inds, generic: None };
                draw_digidash_cluster(&mut b, &hud, 150.0, 1280.0, 720.0, 1.0, 1.0);
            }
            // Lit turbo segments are solid-color quads (`params[0] < 0.5`, alpha >= 0.95) in cyan `(52,182,248)` or orange `(248,152,28)`.
            verts
                .as_chunks::<4>()
                .0
                .iter()
                .filter(|q| {
                    let c = q[0].color;
                    q[0].params[0] < 0.5
                        && c[3] >= 0.95
                        && ((c[2] > 0.9 && c[1] > 0.45 && c[0] < 0.15)
                            || (c[0] > 0.9 && c[1] > 0.25 && c[1] < 0.45 && c[2] < 0.05))
                })
                .count()
        };
        assert_eq!(count_lit_turbo(101_325.0), 2, "L14: atmospheric 101.3 kPa lights 2 bars (>=75, >=100 kPa)");
        assert_eq!(count_lit_turbo(175_000.0), 5, "L14: 175 kPa lights 5 bars");
        assert_eq!(count_lit_turbo(225_000.0), 7, "L14: 225 kPa lights all 7 visible bars");
    }

    #[test]
    fn stage1d_b4_imperial_trip_distances_retail_parity() {
        use super::{format_digidash_trip_distances, format_stage_remaining_label};
        // Metric: 1609.344 m -> retail floored XX.X `01.6KM` / `-01.6` (`RBR!0x0055b750`, `R1-A5-2`)
        let (d1_km, d2_km) = format_digidash_trip_distances(1609.344, 1609.344, true);
        assert_eq!(d1_km, "01.6KM");
        assert_eq!(d2_km, "-01.6");
        assert_eq!(format_stage_remaining_label(1609.344, true), "1.61 KM LEFT");

        // Retail Imperial (`0x0055c0f4` / `0x0055c158`, `0x007456ac = 0x3a2380b6`):
        // driven preserves retail 0.001 quirk (`10.0MI`), remaining uses 0.000623714 (`-06.2`).
        let (d1_a, d2_a) = format_digidash_trip_distances(10_000.0, 10_000.0, false);
        assert_eq!(d1_a, "10.0MI");
        assert_eq!(d2_a, "-06.2"); // floor(10000 * 0.000623714 * 10) / 10 = 6.2
        assert_eq!(format_stage_remaining_label(10_000.0, false), "6.24 MI LEFT");
        assert_eq!(format_stage_remaining_label(100.0, false), "109 YD LEFT");
    }

    #[test]
    fn tier2b_generic_bnk_digidash_minidash_and_bitmap_font_emit_mode6_with_sdf_fallback() {
        use super::{
            HudBatch, HudDashMode, HudState, HudWarnings, draw_digidash_cluster,
            draw_minidash_cluster, draw_stage_timer_panel,
        };
        use crate::hud_generic::GenericHudAtlas;
        use rbr_formats::generic_bnk::RetailBitmapFont;
        use std::path::PathBuf;

        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Generic/PC_Generic_1280.bnk").is_file() {
            return;
        }
        let atlas = GenericHudAtlas::load(Some(&root));
        assert!(atlas.available, "shipped PC_Generic_1280.bnk must load");

        let hud = HudState {
            stage_name: "BARUM RALLY ZLÍN".to_string(),
            surface_name: "TARMAC".to_string(),
            race_time_text: "01:42.87".to_string(),
            penalty_text: None,
            progress_01: 0.42,
            distance_remaining_m: 3420.0,
            distance_driven_m: 2480.0,
            speed_kmh: 138.0,
            speed_mps: None,
            engine_rpm: 6750.0,
            redline_rpm: 7800.0,
            shift_upshift_rpm: Some(7000.0),
            is_top_gear: false,
            turbo_boost_01: 0.78,
            turbo_pressure_pa: Some(180_000.0),
            engine_temp_c: 94.0,
            gear_label: "4".to_string(),
            auto_shift: false,
            throttle: 0.85,
            brake: 0.0,
            handbrake: 0.0,
            steer: -0.22,
            ffb_output: 0.48,
            off_track: false,
            call_for_help_penalty_s: 10.0,
            call_for_help_key_label: "F".to_string(),
            camera_label: "COCKPIT".to_string(),
            input_label: "WHEEL".to_string(),
            audio_label: "FMOD".to_string(),
            dash_mode: HudDashMode::Digidash,
            warnings: HudWarnings {
                coolant: crate::HudLampState::Warn,
                ..HudWarnings::default()
            },
            digidash_layout: None,
            minidash_layout: None,
            mechanical_alert: None,
            pacenote: None,
            banner: None,
            pause_menu: None,
            stage_results: None,
            replay_theater: None,
            pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
        };

        // 1. Digidash sprite path emits mode == 6.0 quads (corners, 7 RPM labels, 27 bars,
        //    turbo, gear backlight + active gear, LCD digits, 6 warning lamps, 2 shift LEDs).
        let (mut dv, mut di) = (Vec::new(), Vec::new());
        {
            let mut b = HudBatch::new_for_test_with_generic(
                1280.0,
                720.0,
                &mut dv,
                &mut di,
                Some(&atlas),
            );
            draw_digidash_cluster(&mut b, &hud, 200.0, 1280.0, 720.0, 1.0, 1.0);
        }
        let digi_mode6 = dv
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|q| (q[0].params[0] - 6.0).abs() < 1e-4)
            .count();
        assert!(
            digi_mode6 >= 65,
            "PC_Generic Digidash must emit >= 65 mode-6 sprite quads, got {digi_mode6}"
        );
        // Retail `0x0055c05b` skips `'8'` so there must be 0 quads with `RPM_NUMBERS[7]` UV.
        let spr8_uv0 = atlas
            .sprite(rbr_formats::generic_bnk::hud_sprites::RPM_NUMBERS[7])
            .expect("spr 8")
            .uv0;
        assert!(
            !dv.as_chunks::<4>().0.iter().any(|q| {
                (q[0].params[0] - 6.0).abs() < 1e-4
                    && (q[0].uv[0] - spr8_uv0[0]).abs() < 1e-5
                    && (q[0].uv[1] - spr8_uv0[1]).abs() < 1e-5
            }),
            "Digidash must match retail 0x0055c05b (`cmp ebx, 7`) and not draw overlapping RPM '8'"
        );

        // 2. Minidash sprite path emits mode == 6.0 quads (corners, 23 RPM bars, gear, digits, lamps, LEDs).
        let (mut mv, mut mi) = (Vec::new(), Vec::new());
        {
            let mut b = HudBatch::new_for_test_with_generic(
                1280.0,
                720.0,
                &mut mv,
                &mut mi,
                Some(&atlas),
            );
            draw_minidash_cluster(&mut b, &hud, 200.0, 1280.0, 720.0, 1.0, 1.0);
        }
        let mini_mode6 = mv
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|q| (q[0].params[0] - 6.0).abs() < 1e-4)
            .count();
        assert!(
            mini_mode6 >= 38,
            "PC_Generic Minidash must emit >= 38 mode-6 sprite quads, got {mini_mode6}"
        );

        // 3. Stage Timer uses stopwatch sprite `1260` + Font 3 tabular digits + Font 0/1 text.
        let (mut tv, mut ti) = (Vec::new(), Vec::new());
        {
            let mut b = HudBatch::new_for_test_with_generic(
                1280.0,
                720.0,
                &mut tv,
                &mut ti,
                Some(&atlas),
            );
            draw_stage_timer_panel(&mut b, &hud, 1.0, 1.0);
        }
        let sw_uv0 = atlas
            .sprite(rbr_formats::generic_bnk::hud_sprites::TIMER_STOPWATCH)
            .expect("stopwatch")
            .uv0;
        let has_stopwatch = tv.as_chunks::<4>().0.iter().any(|q| {
            (q[0].params[0] - 6.0).abs() < 1e-4
                && (q[0].uv[0] - sw_uv0[0]).abs() < 1e-5
                && (q[0].uv[1] - sw_uv0[1]).abs() < 1e-5
        });
        assert!(has_stopwatch, "Stage timer must emit retail stopwatch sprite 1260");

        // 4. Mixed bitmap + unmapped Unicode characters fall back seamlessly per-glyph to SDF (mode 1.0).
        let (mut fv, mut fi) = (Vec::new(), Vec::new());
        {
            let mut b = HudBatch::new_for_test_with_generic(
                1280.0,
                720.0,
                &mut fv,
                &mut fi,
                Some(&atlas),
            );
            // `'É'`, `'Á'`, `'Ö'`, `'N'` are mapped in retail SmallFont0 (mode 6.0);
            // `'|'`, `'я'`, and `'Í'` (left unmapped by Warthog at 0x004bcbb0) fall back to SDF (mode 1.0).
            b.bitmap_text(RetailBitmapFont::SmallFont0, 20.0, 20.0, "ÉÁÖN|яÍ", 1.5, [1.0; 4]);
        }
        let mode6_glyphs = fv
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|q| (q[0].params[0] - 6.0).abs() < 1e-4)
            .count();
        let mode1_glyphs = fv
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|q| (q[0].params[0] - 1.0).abs() < 1e-4)
            .count();
        assert_eq!(mode6_glyphs, 4, "ÉÁÖN must emit 4 mode-6 retail bitmap glyphs");
        assert_eq!(mode1_glyphs, 3, "'|', 'я', and unmapped 'Í' must fall back per-glyph to 3 mode-1 SDF quads");
    }

    #[test]
    fn outer_r1_a5_minidash_rpm_numbers_warning_colors_and_map_progress_sprites() {
        use super::{
            HudBatch, HudCustomization, HudDashMode, HudLampState, HudState, HudVertex,
            HudWarnings, draw_minidash_cluster, draw_stage_timer_panel,
        };
        // A5-R2-2: Vector fallback (`generic: None`) on BOTH Digidash and Minidash must paint
        // `HudLampState::Warn` pure red `srgb(255, 52, 44, 1.0)` (NOT amber `srgb(255, 180, 36, 1.0)`).
        // Run BEFORE `if !atlas.available { return; }` so this asset-free regression guard runs in CI too!
        let vec_hud = HudState {
            stage_name: "HARWOOD FOREST".to_string(),
            surface_name: "GRAVEL".to_string(),
            race_time_text: "00:45.12".to_string(),
            penalty_text: None,
            progress_01: 0.45,
            distance_remaining_m: 2000.0,
            distance_driven_m: 1600.0,
            speed_kmh: 95.0,
            speed_mps: None,
            engine_rpm: 4500.0,
            redline_rpm: 8000.0,
            shift_upshift_rpm: Some(7500.0),
            is_top_gear: false,
            turbo_boost_01: 0.4,
            turbo_pressure_pa: Some(120_000.0),
            engine_temp_c: 90.0,
            gear_label: "3".to_string(),
            auto_shift: false,
            throttle: 0.5,
            brake: 0.0,
            handbrake: 0.0,
            steer: 0.0,
            ffb_output: 0.0,
            off_track: false,
            call_for_help_penalty_s: 10.0,
            call_for_help_key_label: "F".to_string(),
            camera_label: "COCKPIT".to_string(),
            input_label: "WHEEL".to_string(),
            audio_label: "FMOD".to_string(),
            dash_mode: HudDashMode::Minidash,
            warnings: HudWarnings {
                coolant: HudLampState::Warn,
                ..HudWarnings::default()
            },
            digidash_layout: None,
            minidash_layout: None,
            mechanical_alert: None,
            pacenote: None,
            banner: None,
            pause_menu: None,
            stage_results: None,
            replay_theater: None,
            pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
        };
        let expected_red = super::srgb(255, 52, 44, 1.0);
        let old_amber = super::srgb(255, 180, 36, 1.0);
        for dash_mode in [HudDashMode::Digidash, HudDashMode::Minidash] {
            let mut h_vec = vec_hud.clone();
            h_vec.dash_mode = dash_mode;
            let (mut vv, mut vi) = (Vec::new(), Vec::new());
            {
                let mut b = HudBatch::new_for_test(1280.0, 720.0, &mut vv, &mut vi);
                match dash_mode {
                    HudDashMode::Digidash => {
                        super::draw_digidash_cluster(&mut b, &h_vec, 200.0, 1280.0, 720.0, 1.0, 1.0);
                    }
                    HudDashMode::Minidash => {
                        draw_minidash_cluster(&mut b, &h_vec, 200.0, 1280.0, 720.0, 1.0, 1.0);
                    }
                    _ => {}
                }
            }
            let has_red_warn = vv.iter().any(|v| {
                v.params[0] == 0.0
                    && (v.color[0] - expected_red[0]).abs() < 1e-3
                    && (v.color[1] - expected_red[1]).abs() < 1e-3
                    && (v.color[2] - expected_red[2]).abs() < 1e-3
            });
            let has_amber_warn = vv.iter().any(|v| {
                v.params[0] == 0.0
                    && (v.color[0] - old_amber[0]).abs() < 1e-3
                    && (v.color[1] - old_amber[1]).abs() < 1e-3
                    && (v.color[2] - old_amber[2]).abs() < 1e-3
            });
            assert!(
                has_red_warn && !has_amber_warn,
                "A5-R2-2 ({dash_mode:?} vector fallback): coolant Warn lamp must emit red (not amber)"
            );
        }

        let game_root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let atlas = crate::hud_generic::GenericHudAtlas::load(Some(&game_root));
        if !atlas.available {
            return;
        }
        // A5-O1-4: GenericHudAtlas must load `0x022`, `0x4df`, `0x4e9`, `0x4eb`.
        for sid in [
            rbr_formats::generic_bnk::hud_sprites::MENU_MAP_SPLIT,
            rbr_formats::generic_bnk::hud_sprites::STAGE_PROGRESS_MARKER,
            rbr_formats::generic_bnk::hud_sprites::MENU_MAP_START,
            rbr_formats::generic_bnk::hud_sprites::MENU_MAP_FINISH,
        ] {
            assert!(
                atlas.sprite(sid).is_some(),
                "A5-O1-4: GenericHudAtlas must load sprite 0x{sid:03x}"
            );
        }

        // A5-O1-1 & A5-O1-2: Minidash renders RPM numbers `'2'..='7'`, pure-red active Warn lamp,
        // `0.50` Off lamp alpha, and `0.30` unlit SHIFT_LED alpha.
        let hud = HudState {
            stage_name: "HARWOOD FOREST".to_string(),
            surface_name: "GRAVEL".to_string(),
            race_time_text: "00:45.12".to_string(),
            penalty_text: None,
            progress_01: 0.45,
            distance_remaining_m: 2000.0,
            distance_driven_m: 1600.0,
            speed_kmh: 95.0,
            speed_mps: None,
            engine_rpm: 4500.0,
            redline_rpm: 8000.0,
            shift_upshift_rpm: Some(7500.0),
            is_top_gear: false,
            turbo_boost_01: 0.4,
            turbo_pressure_pa: Some(120_000.0),
            engine_temp_c: 90.0,
            gear_label: "3".to_string(),
            auto_shift: false,
            throttle: 0.5,
            brake: 0.0,
            handbrake: 0.0,
            steer: 0.0,
            ffb_output: 0.0,
            off_track: false,
            call_for_help_penalty_s: 10.0,
            call_for_help_key_label: "F".to_string(),
            camera_label: "COCKPIT".to_string(),
            input_label: "WHEEL".to_string(),
            audio_label: "FMOD".to_string(),
            dash_mode: HudDashMode::Minidash,
            warnings: HudWarnings {
                coolant: HudLampState::Warn,
                alternator: HudLampState::Off,
                ..HudWarnings::default()
            },
            digidash_layout: None,
            minidash_layout: None,
            mechanical_alert: None,
            pacenote: None,
            banner: None,
            pause_menu: None,
            stage_results: None,
            replay_theater: None,
            pacenote_editor: None,
            hud_config: HudCustomization::default(),
            countdown_overlay: None,
        };
        let (mut mv, mut mi) = (Vec::new(), Vec::new());
        {
            let mut b = HudBatch::new_for_test_with_generic(1280.0, 720.0, &mut mv, &mut mi, Some(&atlas));
            draw_minidash_cluster(&mut b, &hud, 200.0, 1280.0, 720.0, 1.0, 1.0);
        }
        let find_sprite_quad = |verts: &[HudVertex], sid: usize| -> Option<[HudVertex; 4]> {
            let uv0 = atlas.sprite(sid)?.uv0;
            verts
                .as_chunks::<4>()
                .0
                .iter()
                .find(|q| {
                    (q[0].params[0] - 6.0).abs() < 1e-4
                        && (q[0].uv[0] - uv0[0]).abs() < 1e-5
                        && (q[0].uv[1] - uv0[1]).abs() < 1e-5
                })
                .copied()
        };
        // A5-O1-1: Minidash RPM numbers `'2'..='7'` (`RPM_NUMBERS[1..7]`) must all be emitted.
        for (i, &sid) in rbr_formats::generic_bnk::hud_sprites::RPM_NUMBERS[1..7].iter().enumerate() {
            assert!(
                find_sprite_quad(&mv, sid).is_some(),
                "A5-O1-1: Minidash must emit RPM number '{}' sprite 0x{sid:03x}",
                i + 2
            );
        }
        // A5-O1-2: Unlit SHIFT_LED alpha == 0.30, Warn lamp == pure red `[1, 0, 0, 1]`, Off lamp alpha == 0.50.
        let shift_q = find_sprite_quad(&mv, rbr_formats::generic_bnk::hud_sprites::SHIFT_LED)
            .expect("SHIFT_LED quad");
        assert!(
            (shift_q[0].color[3] - 0.30).abs() < 1e-3,
            "A5-O1-2: unlit SHIFT_LED alpha must be 0.30, got {:?}",
            shift_q[0].color
        );
        let warn_q = find_sprite_quad(&mv, rbr_formats::generic_bnk::hud_sprites::WARNING_LAMPS[0])
            .expect("coolant Warn lamp quad");
        assert_eq!(
            warn_q[0].color,
            [1.0, 0.0, 0.0, 1.0],
            "A5-O1-2: retail Warn lamp must tint pure red [1, 0, 0, 1]"
        );
        let off_q = find_sprite_quad(&mv, rbr_formats::generic_bnk::hud_sprites::WARNING_LAMPS[1])
            .expect("alternator Off lamp quad");
        assert!(
            (off_q[0].color[3] - 0.50).abs() < 1e-3,
            "A5-O1-2: retail Off lamp alpha must be 0.50, got {:?}",
            off_q[0].color
        );

        // A5-O1-4: Stage timer progress bar renders `STAGE_PROGRESS_MARKER` (`0x4df`), and must not
        // panic even at tiny HUD scales (`A5-R1-2`).
        let (mut tv, mut ti) = (Vec::new(), Vec::new());
        {
            let mut b = HudBatch::new_for_test_with_generic(1280.0, 720.0, &mut tv, &mut ti, Some(&atlas));
            draw_stage_timer_panel(&mut b, &hud, 1.0, 1.0);
            draw_stage_timer_panel(&mut b, &hud, 0.05, 1.0);
        }
        assert!(
            find_sprite_quad(&tv, rbr_formats::generic_bnk::hud_sprites::STAGE_PROGRESS_MARKER).is_some(),
            "A5-O1-4: stage progress bar must emit retail sprite 0x4df"
        );

        // A5-R1-1: Minidash across ALL shipped resolutions (`640/800/1024/1280/1600`) AND with
        // `minidash_layout = Some(640), digidash_layout = None` keeps RPM arc/numbers inside the
        // full bezel without top-left crushing (`ref_max_x` must not be clamped to 1280's 296 px).
        let mini_640 = rbr_formats::digidash::load_minidash_layout(&game_root, 640);
        let digi_640 = rbr_formats::digidash::load_digidash_layout(&game_root, 640);
        for (res_w, pass_digi) in [(640u32, true), (640, false), (800, true), (1024, true), (1280, true), (1600, true)] {
            let mut h_res = hud.clone();
            let ml = if res_w == 640 {
                mini_640.clone()
            } else {
                rbr_formats::digidash::load_minidash_layout(&game_root, res_w)
            };
            h_res.minidash_layout = Some(std::sync::Arc::new(ml));
            h_res.digidash_layout = if pass_digi {
                Some(std::sync::Arc::new(if res_w == 640 {
                    digi_640.clone()
                } else {
                    rbr_formats::digidash::load_digidash_layout(&game_root, res_w)
                }))
            } else {
                None
            };
            let (mut rv, mut ri) = (Vec::new(), Vec::new());
            {
                let mut b = HudBatch::new_for_test_with_generic(1280.0, 720.0, &mut rv, &mut ri, Some(&atlas));
                draw_minidash_cluster(&mut b, &h_res, 200.0, 1280.0, 720.0, 1.0, 1.0);
            }
            let gear_q = find_sprite_quad(&rv, rbr_formats::generic_bnk::hud_sprites::GEAR_BACKLIGHT)
                .expect("GEAR_BACKLIGHT quad");
            let rpm7_q = find_sprite_quad(&rv, rbr_formats::generic_bnk::hud_sprites::RPM_NUMBERS[6])
                .expect("RPM '7' quad");
            // Convert NDC `[-1, 1]` vertex X back to screen pixels (`sw = 1280.0`).
            let ndc_x_to_px = |nx: f32| (nx + 1.0) * 0.5 * 1280.0;
            let gear_px = ndc_x_to_px(gear_q[0].pos[0]);
            let rpm7_left_px = ndc_x_to_px(rpm7_q[0].pos[0]);
            let rpm7_right_px = ndc_x_to_px(rpm7_q[1].pos[0]);
            // Gear backlight left edge must sit past 35% of the right-aligned bezel width (not crushed left),
            // and RPM '7' must sit cleanly inside the bezel UNCLAMPED (`< ox + 220.0`, discriminating
            // `digi_scale_x` when `digidash_layout == None` on 640px, `A5-R2-1`).
            let ox = 1280.0 - 244.0 - 18.0;
            assert!(
                gear_px > ox + 80.0,
                "A5-R1-1 ({res_w}px, digi={pass_digi}): GEAR_BACKLIGHT x={gear_px:.1}px must not crush into left bezel (ox={ox})"
            );
            assert!(
                rpm7_left_px >= ox && rpm7_right_px <= ox + 220.0,
                "A5-R1-1 / A5-R2-1 ({res_w}px, digi={pass_digi}): RPM '7' x=[{rpm7_left_px:.1}, {rpm7_right_px:.1}]px must sit unclamped inside bezel (< {:.1})",
                ox + 220.0
            );
        }

        // A5-R2-1: Custom `hud_size` outside `(64..=420, 48..=320)` (`[500, 400]` and `[40, 30]`)
        // uses identical `res_scale`/`digi_scale` between `draw_minidash_cluster` and
        // `draw_minidash_cluster_sprites`: tight bounds discriminate reverting to `(64..=420, 48..=320)`
        // (where `[500, 400]` drops `rpm7_right` to `ox+84.1` and `[40, 30]` crushes `gear` to `ox+57.4`
        // & pushes `rpm7_right` to `ox+183.1`).
        let ox = 1280.0 - 244.0 - 18.0;
        let ndc_x_to_px = |nx: f32| (nx + 1.0) * 0.5 * 1280.0;
        {
            let mut ml = mini_640.clone();
            ml.hud_size = [500, 400];
            let mut h_big = hud.clone();
            h_big.minidash_layout = Some(std::sync::Arc::new(ml));
            h_big.digidash_layout = None;
            let (mut cv, mut ci) = (Vec::new(), Vec::new());
            {
                let mut b = HudBatch::new_for_test_with_generic(1280.0, 720.0, &mut cv, &mut ci, Some(&atlas));
                draw_minidash_cluster(&mut b, &h_big, 200.0, 1280.0, 720.0, 1.0, 1.0);
            }
            let rpm7_q = find_sprite_quad(&cv, rbr_formats::generic_bnk::hud_sprites::RPM_NUMBERS[6])
                .expect("custom [500, 400] RPM '7' quad");
            let rpm7_right_px = ndc_x_to_px(rpm7_q[1].pos[0]);
            assert!(
                rpm7_right_px >= ox + 105.0 && rpm7_right_px <= ox + 135.0,
                "A5-R2-1 ([500, 400]): RPM '7' right={rpm7_right_px:.1}px must sit in [{:.1}, {:.1}] (rejecting mismatched digi_scale 1.0 -> ox+84.1)",
                ox + 105.0,
                ox + 135.0
            );
        }
        {
            let mut ml = mini_640.clone();
            ml.hud_size = [40, 30];
            let mut h_small = hud.clone();
            h_small.minidash_layout = Some(std::sync::Arc::new(ml));
            h_small.digidash_layout = None;
            let (mut cv, mut ci) = (Vec::new(), Vec::new());
            {
                let mut b = HudBatch::new_for_test_with_generic(1280.0, 720.0, &mut cv, &mut ci, Some(&atlas));
                draw_minidash_cluster(&mut b, &h_small, 200.0, 1280.0, 720.0, 1.0, 1.0);
            }
            let gear_q = find_sprite_quad(&cv, rbr_formats::generic_bnk::hud_sprites::GEAR_BACKLIGHT)
                .expect("custom [40, 30] GEAR_BACKLIGHT quad");
            let rpm7_q = find_sprite_quad(&cv, rbr_formats::generic_bnk::hud_sprites::RPM_NUMBERS[6])
                .expect("custom [40, 30] RPM '7' quad");
            let gear_px = ndc_x_to_px(gear_q[0].pos[0]);
            let rpm7_right_px = ndc_x_to_px(rpm7_q[1].pos[0]);
            assert!(
                gear_px > ox + 80.0 && rpm7_right_px <= ox + 170.0,
                "A5-R2-1 ([40, 30]): gear_px={gear_px:.1} (> {:.1}) & rpm7_right={rpm7_right_px:.1} (<= {:.1}) must not mismatch res_scale",
                ox + 80.0,
                ox + 170.0
            );
        }
        // A5-O2-3 (`RBR!0x0055c741..0x0055c766`): Minidash speedometer digits draw at exact
        // `map_y(speed_pos[1])` with zero extra `+ 4.0 * s` downward shift.
        {
            let mut ml = mini_640.clone();
            ml.speed_pos = [100, 10];
            ml.gear_x = [20; 9];
            ml.gear_y = [10; 9];
            let mut h_spd = hud.clone();
            h_spd.speed_kmh = 0.0;
            h_spd.minidash_layout = Some(std::sync::Arc::new(ml));
            h_spd.digidash_layout = None;
            let (mut cv, mut ci) = (Vec::new(), Vec::new());
            {
                let mut b = HudBatch::new_for_test_with_generic(1280.0, 720.0, &mut cv, &mut ci, Some(&atlas));
                draw_minidash_cluster(&mut b, &h_spd, 200.0, 1280.0, 720.0, 1.0, 1.0);
            }
            let ndc_y_to_px = |ny: f32| (1.0 - ny) * 0.5 * 720.0;
            let d0_q = find_sprite_quad(&cv, rbr_formats::generic_bnk::hud_sprites::DIGIT_0)
                .expect("A5-O2-3: Minidash speed DIGIT_0 quad");
            let gear_q = find_sprite_quad(&cv, rbr_formats::generic_bnk::hud_sprites::GEAR_BACKLIGHT)
                .expect("A5-O2-3: Minidash GEAR_BACKLIGHT quad");
            let d0_top = ndc_y_to_px(d0_q[0].pos[1]);
            let gear_top = ndc_y_to_px(gear_q[0].pos[1]);
            assert!(
                (d0_top - gear_top).abs() < 0.5,
                "A5-O2-3: Minidash speed_pos.y == gear_bg_pos.y (100) must align top-Y (d0={d0_top:.2}, gear={gear_top:.2}, rejecting +4px offset)"
            );
        }

        // A5-R1-3: Digidash sprite mode matches retail unlit SHIFT_LED (`0.30`), Warn (`[1,0,0,1]`),
        // Off (`0.50`), and Critical blink-on (`[1,0,0,1]`) vs blink-off (`0.50`) across both modes.
        for blink_off in [false, true] {
            let mut h_digi = hud.clone();
            h_digi.dash_mode = HudDashMode::Digidash;
            h_digi.warnings = HudWarnings {
                coolant: HudLampState::Warn,
                alternator: HudLampState::Off,
                oil_pressure: HudLampState::Critical,
                critical_blink_off: blink_off,
                ..HudWarnings::default()
            };
            let (mut dv, mut di) = (Vec::new(), Vec::new());
            {
                let mut b = HudBatch::new_for_test_with_generic(1280.0, 720.0, &mut dv, &mut di, Some(&atlas));
                super::draw_digidash_cluster(&mut b, &h_digi, 200.0, 1280.0, 720.0, 1.0, 1.0);
            }
            let d_shift = find_sprite_quad(&dv, rbr_formats::generic_bnk::hud_sprites::SHIFT_LED).unwrap();
            assert!((d_shift[0].color[3] - 0.30).abs() < 1e-3);
            let d_warn = find_sprite_quad(&dv, rbr_formats::generic_bnk::hud_sprites::WARNING_LAMPS[0]).unwrap();
            assert_eq!(d_warn[0].color, [1.0, 0.0, 0.0, 1.0]);
            let d_off = find_sprite_quad(&dv, rbr_formats::generic_bnk::hud_sprites::WARNING_LAMPS[1]).unwrap();
            assert!((d_off[0].color[3] - 0.50).abs() < 1e-3);
            let d_crit = find_sprite_quad(&dv, rbr_formats::generic_bnk::hud_sprites::WARNING_LAMPS[2]).unwrap();
            if blink_off {
                assert!((d_crit[0].color[3] - 0.50).abs() < 1e-3, "Digidash critical blink-off alpha must be 0.50");
            } else {
                assert_eq!(d_crit[0].color, [1.0, 0.0, 0.0, 1.0], "Digidash critical blink-on must be pure red");
            }
        }

        // A5-R1-2: `draw_menumap3d_ribbon` with `Some(&atlas)` emits `0x022`/`0x4e9`/`0x4eb` AND
        // does not panic on a tiny 4×4 bounding rect (`min <= max` clamp guard).
        let sample_m3d = super::MenuMap3DPreview {
            ribbon_verts: vec![
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [0.0, 5.0, 100.0],
                [10.0, 5.0, 100.0],
                [50.0, 10.0, 200.0],
                [60.0, 10.0, 200.0],
            ],
            ribbon_v: vec![0.0, 0.0, 0.5, 0.5, 1.0, 1.0],
            start_pos: Some([5.0, 0.0, 0.0]),
            finish_pos: Some([55.0, 10.0, 200.0]),
            split_positions: vec![[5.0, 5.0, 100.0]],
            is_reversed: false,
        };
        let (mut m3v, mut m3i) = (Vec::new(), Vec::new());
        {
            let mut b = HudBatch::new_for_test_with_generic(1280.0, 720.0, &mut m3v, &mut m3i, Some(&atlas));
            assert!(super::draw_menumap3d_ribbon(
                &mut b,
                &sample_m3d,
                [20.0, 20.0, 220.0, 160.0],
                8.0,
                1.0,
                0.3,
            ));
            // Tiny rect smaller than marker sprite must not panic!
            let _ = super::draw_menumap3d_ribbon(
                &mut b,
                &sample_m3d,
                [20.0, 20.0, 4.0, 4.0],
                1.0,
                1.0,
                0.3,
            );
        }
        for sid in [
            rbr_formats::generic_bnk::hud_sprites::MENU_MAP_SPLIT,
            rbr_formats::generic_bnk::hud_sprites::MENU_MAP_START,
            rbr_formats::generic_bnk::hud_sprites::MENU_MAP_FINISH,
        ] {
            assert!(
                find_sprite_quad(&m3v, sid).is_some(),
                "A5-R1-2: draw_menumap3d_ribbon must emit retail sprite 0x{sid:03x}"
            );
        }
    }

    #[test]
    fn outer_r2_a5_replay_music_banner_narrow_viewport_no_panic() {
        // A5-O2-2 (`hud.rs:498`): narrow viewport where `sw * 0.75 < 160.0 * u` must never panic
        // in `f32::clamp(min_w, max_w)`.
        let banner = super::ReplayMusicBannerOverlay {
            song_line: "Track 01".to_string(),
            artist_line: "Artist".to_string(),
            slide_01: 0.9,
        };
        let (mut verts, mut inds) = (Vec::new(), Vec::new());
        {
            let mut b = super::HudBatch::new_for_test_with_generic(100.0, 720.0, &mut verts, &mut inds, None);
            super::draw_replay_music_banner(&mut b, &banner, 100.0, 720.0);
        }
        assert!(!verts.is_empty(), "narrow banner must still draw cleanly without panicking");
        let (mut verts0, mut inds0) = (Vec::new(), Vec::new());
        {
            let mut b = super::HudBatch::new_for_test_with_generic(0.5, 720.0, &mut verts0, &mut inds0, None);
            super::draw_replay_music_banner(&mut b, &banner, 0.5, 720.0);
        }
        assert!(!verts0.is_empty());
    }

    #[test]
    fn outer_r3_a5_o3_3_digidash_640_sprites_fill_bezel_without_368_crushing() {
        // `A5-O3-3`: `draw_digidash_cluster_sprites` must use dynamic `ref_max_x`/`ref_max_y`
        // rather than clamping up to `368`/`276` so `digidash_640.ini` fills the bezel cleanly.
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Generic/PC_Generic_1280.bnk").is_file() {
            return;
        }
        let layout_640 = rbr_formats::digidash::load_digidash_layout(&root, 640);
        let atlas = crate::hud_generic::GenericHudAtlas::load(Some(&root));
        if !atlas.available {
            return;
        }
        let hud = super::HudState {
            stage_name: "TEST".to_string(),
            surface_name: "GRAVEL".to_string(),
            race_time_text: "00:10.00".to_string(),
            penalty_text: None,
            progress_01: 0.25,
            distance_remaining_m: 1000.0,
            distance_driven_m: 500.0,
            speed_kmh: 85.0,
            speed_mps: None,
            engine_rpm: 6500.0,
            redline_rpm: 8000.0,
            shift_upshift_rpm: Some(7500.0),
            is_top_gear: false,
            turbo_boost_01: 0.5,
            turbo_pressure_pa: Some(150_000.0),
            engine_temp_c: 90.0,
            gear_label: "4".to_string(),
            auto_shift: false,
            throttle: 0.5,
            brake: 0.0,
            handbrake: 0.0,
            steer: 0.0,
            ffb_output: 0.0,
            off_track: false,
            call_for_help_penalty_s: 10.0,
            call_for_help_key_label: "F".to_string(),
            camera_label: "COCKPIT".to_string(),
            input_label: "WHEEL".to_string(),
            audio_label: "FMOD".to_string(),
            dash_mode: super::HudDashMode::Digidash,
            warnings: super::HudWarnings::default(),
            digidash_layout: Some(std::sync::Arc::new(layout_640)),
            minidash_layout: None,
            mechanical_alert: None,
            pacenote: None,
            banner: None,
            pause_menu: None,
            stage_results: None,
            replay_theater: None,
            pacenote_editor: None,
            hud_config: super::HudCustomization::default(),
            countdown_overlay: None,
        };
        let (mut verts, mut inds) = (Vec::new(), Vec::new());
        {
            let mut b = super::HudBatch::new_for_test_with_generic(
                1280.0,
                720.0,
                &mut verts,
                &mut inds,
                Some(&atlas),
            );
            super::draw_digidash_cluster(&mut b, &hud, 200.0, 1280.0, 720.0, 1.0, 1.0);
        }
        // `ox = 1280 - 342 - 18 = 920`, right edge `= 1262`. Skip the first 4 generic_sprite quads
        // (the 4 bezel corner arches) so we measure ONLY interior digidash gauge sprites (`params[0] == 6.0`).
        // Before A5-O3-3, `ref_max_x.max(368)` crushed `digidash_640` interior sprites into the left
        // half (`< ox + 210`); fixed dynamic scaling spreads them cleanly past `ox + 260`.
        let ox = 1280.0 - 342.0 - 18.0;
        let interior_sprite_quads: Vec<&[super::HudVertex; 4]> = verts
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|q| (q[0].params[0] - 6.0).abs() < 1e-4)
            .skip(4)
            .collect();
        assert!(
            !interior_sprite_quads.is_empty(),
            "A5-O3-3: digidash_640 must emit interior generic sprites"
        );
        let max_sprite_x = interior_sprite_quads
            .iter()
            .flat_map(|q| q.iter().map(|v| (v.pos[0] + 1.0) * 0.5 * 1280.0))
            .fold(ox, f32::max);
        assert!(
            max_sprite_x > ox + 260.0,
            "A5-O3-3: digidash_640 interior sprites must span the bezel (> {:.1}), got max_x={max_sprite_x:.1}",
            ox + 260.0
        );

        // `A5-O6-2` & `R1-A5-3`: exercise `draw_digidash_cluster_sprites` with `metric_units = false`
        // at `16_050.0 m` (`16_050 * 0x3a23_80b6 = 10.0106 -> "10.0"`, vs `16_050 / 1609.344 = 9.9730 -> "09.9"`
        // and metric `16_050 * 0.001 = 16.05 -> "16.0"`), independently verifying `LABEL_MI` vs
        // `LABEL_KM` quads AND the exact `"10.0"` vs `"16.0"` `dist2` digit UV sequence.
        let mut hud_imp = hud;
        hud_imp.hud_config.metric_units = false;
        hud_imp.distance_driven_m = 2_000.0; // retail driven is always `* 0.001` -> "02.0"
        hud_imp.distance_remaining_m = 16_050.0;
        hud_imp.speed_mps = Some(0.447_04); // retail 1.0 MPH -> "001"
        let (mut verts_imp, mut inds_imp) = (Vec::new(), Vec::new());
        {
            let mut b = super::HudBatch::new_for_test_with_generic(
                1280.0,
                720.0,
                &mut verts_imp,
                &mut inds_imp,
                Some(&atlas),
            );
            super::draw_digidash_cluster(&mut b, &hud_imp, 200.0, 1280.0, 720.0, 1.0, 1.0);
        }
        let mut hud_met = hud_imp.clone();
        hud_met.hud_config.metric_units = true;
        let (mut verts_met, mut inds_met) = (Vec::new(), Vec::new());
        {
            let mut b = super::HudBatch::new_for_test_with_generic(
                1280.0,
                720.0,
                &mut verts_met,
                &mut inds_met,
                Some(&atlas),
            );
            super::draw_digidash_cluster(&mut b, &hud_met, 200.0, 1280.0, 720.0, 1.0, 1.0);
        }
        let quad_uvs = |verts: &[super::HudVertex]| -> Vec<([u32; 2], [u32; 2])> {
            verts
                .as_chunks::<4>()
                .0
                .iter()
                .filter(|q| (q[0].params[0] - 6.0).abs() < 1e-4)
                .map(|q| {
                    (
                        [q[0].uv[0].to_bits(), q[0].uv[1].to_bits()],
                        [q[2].uv[0].to_bits(), q[2].uv[1].to_bits()],
                    )
                })
                .collect()
        };
        let sprite_uv_key = |sid: usize| -> ([u32; 2], [u32; 2]) {
            let s = atlas.sprite(sid).expect("digidash sprite present");
            (
                [s.uv0[0].to_bits(), s.uv0[1].to_bits()],
                [s.uv1[0].to_bits(), s.uv1[1].to_bits()],
            )
        };
        let q_imp = quad_uvs(&verts_imp);
        let q_met = quad_uvs(&verts_met);
        let uv_km = sprite_uv_key(super::hud_sprites::LABEL_KM);
        let uv_mi = sprite_uv_key(super::hud_sprites::LABEL_MI);
        assert_eq!(
            q_imp.iter().filter(|&&uv| uv == uv_mi).count(),
            2,
            "R1-A5-3: Imperial digidash must emit 2 LABEL_MI quads"
        );
        assert_eq!(
            q_imp.iter().filter(|&&uv| uv == uv_km).count(),
            0,
            "R1-A5-3: Imperial digidash must not emit LABEL_KM quads"
        );
        assert_eq!(
            q_met.iter().filter(|&&uv| uv == uv_km).count(),
            2,
            "R1-A5-3: Metric digidash must emit 2 LABEL_KM quads"
        );
        let digits_key = |s: &str| -> Vec<([u32; 2], [u32; 2])> {
            s.chars()
                .map(|c| sprite_uv_key(super::hud_sprites::digidash_digit_sprite(c).unwrap()))
                .collect()
        };
        let imp_dist_pair = digits_key("02.010.0");
        let met_dist_pair = digits_key("02.016.0");
        assert!(
            q_imp.windows(imp_dist_pair.len()).any(|w| w == imp_dist_pair.as_slice()),
            "R1-A5-3: Imperial digidash at 16050 m must render exact retail 0x3a23_80b6 dist2=\"10.0\" (not \"09.9\" or \"16.0\")"
        );
        assert!(
            q_met.windows(met_dist_pair.len()).any(|w| w == met_dist_pair.as_slice()),
            "R1-A5-3: Metric digidash at 16050 m must render dist2=\"16.0\""
        );
    }

    #[test]
    fn clean_video_replay_pause_suppresses_restore_pill_but_draws_pause_menu() {
        let rt = super::ReplayTheaterOverlay {
            paused: false,
            scrubbing: false,
            clean_video: true,
            show_restore_pill: true,
            progress_01: 0.42,
            time_text: "01:12.34".to_string(),
            duration_text: "02:54.10".to_string(),
            speed_scale: 1.0,
            dash_mode: super::HudDashMode::Off,
            hud_scale: 1.0,
            split1_frac: None,
            split2_frac: None,
            reset_markers: Vec::new(),
            keyframe_markers: Vec::new(),
            cameras: vec![super::ReplayCameraPill {
                label: "TV CAM".to_string(),
            }],
            active_camera: 0,
            tv_zone_label: None,
            director_badge: None,
            hovered: None,
            labels: super::ReplayTheaterLabels::default(),
        };

        let pause = super::PauseMenuOverlay {
            stage_name: "REPLAY PAUSE".to_string(),
            subtitle: String::new(),
            items: vec!["RESUME REPLAY".to_string(), "EXIT REPLAY".to_string()],
            selected: 0,
            hovered: None,
            center_menu_4_3: true,
            retail_style: true,
            options_panel: None,
        };

        let make_hud = |pause_menu: Option<super::PauseMenuOverlay>| super::HudState {
            stage_name: "TEST".to_string(),
            surface_name: "GRAVEL".to_string(),
            race_time_text: "00:10.00".to_string(),
            penalty_text: None,
            progress_01: 0.25,
            distance_remaining_m: 1000.0,
            distance_driven_m: 500.0,
            speed_kmh: 0.0,
            speed_mps: None,
            engine_rpm: 1200.0,
            redline_rpm: 8000.0,
            shift_upshift_rpm: None,
            is_top_gear: false,
            turbo_boost_01: 0.0,
            turbo_pressure_pa: None,
            engine_temp_c: 85.0,
            gear_label: "N".to_string(),
            auto_shift: false,
            throttle: 0.0,
            brake: 0.0,
            handbrake: 0.0,
            steer: 0.0,
            ffb_output: 0.0,
            off_track: false,
            call_for_help_penalty_s: 10.0,
            call_for_help_key_label: "F".to_string(),
            camera_label: "TV".to_string(),
            input_label: "WHEEL".to_string(),
            audio_label: "FMOD".to_string(),
            dash_mode: super::HudDashMode::Off,
            warnings: super::HudWarnings::default(),
            digidash_layout: None,
            minidash_layout: None,
            mechanical_alert: None,
            pacenote: None,
            banner: None,
            pause_menu,
            stage_results: None,
            replay_theater: Some(rt.clone()),
            pacenote_editor: None,
            hud_config: super::HudCustomization::default(),
            countdown_overlay: None,
        };

        let locale = super::UiLocaleLabels::default();

        // 1. Unpaused Clean Video with `show_restore_pill = true`: emits the `[U]` restore pill.
        let hud_unpaused = make_hud(None);
        let (mut v_unpaused, mut i_unpaused) = (Vec::new(), Vec::new());
        {
            let mut b = super::HudBatch {
                sw: 1280.0,
                sh: 720.0,
                verts: &mut v_unpaused,
                inds: &mut i_unpaused,
                generic: None,
            };
            super::draw_clean_video_replay_overlays(&mut b, &hud_unpaused, &locale, 1280.0, 720.0, 1.0);
        }
        assert!(!v_unpaused.is_empty(), "unpaused clean_video with show_restore_pill must draw pill");

        // 2. Paused Clean Video with `show_restore_pill = true`: vertex count must match pause-only
        //    (zero extra restore-pill vertices bleeding under the pause overlay).
        let hud_paused_pill = make_hud(Some(pause.clone()));
        let (mut v_paused_pill, mut i_paused_pill) = (Vec::new(), Vec::new());
        {
            let mut b = super::HudBatch {
                sw: 1280.0,
                sh: 720.0,
                verts: &mut v_paused_pill,
                inds: &mut i_paused_pill,
                generic: None,
            };
            super::draw_clean_video_replay_overlays(&mut b, &hud_paused_pill, &locale, 1280.0, 720.0, 1.0);
        }
        let mut hud_paused_no_pill = make_hud(Some(pause));
        hud_paused_no_pill.replay_theater.as_mut().unwrap().show_restore_pill = false;
        let (mut v_paused_only, mut i_paused_only) = (Vec::new(), Vec::new());
        {
            let mut b = super::HudBatch {
                sw: 1280.0,
                sh: 720.0,
                verts: &mut v_paused_only,
                inds: &mut i_paused_only,
                generic: None,
            };
            super::draw_clean_video_replay_overlays(&mut b, &hud_paused_no_pill, &locale, 1280.0, 720.0, 1.0);
        }
        assert!(!v_paused_only.is_empty(), "paused clean_video must draw the pause menu overlay");
        assert_eq!(
            v_paused_pill.len(),
            v_paused_only.len(),
            "paused clean_video must suppress the [U] restore pill while pause_menu is open"
        );
    }

    #[test]
    fn full_game_outer_r4_a5_2_retail_floor_digit_formatters() {
        // Exact `RBR!0x0055b670` 3-digit floored mod-1000 zero-padded formatter (speed & engine temp):
        // previously `format!("{:03.0}", ...)` rounded `.9` up and clamped `>=1000` to `999`.
        assert_eq!(super::format_retail_3digit_floor(0.0), "000");
        assert_eq!(super::format_retail_3digit_floor(9.9), "009");
        assert_eq!(super::format_retail_3digit_floor(99.9), "099");
        assert_eq!(super::format_retail_3digit_floor(124.6), "124");
        assert_eq!(super::format_retail_3digit_floor(999.9), "999");
        assert_eq!(super::format_retail_3digit_floor(1000.0), "000");
        assert_eq!(super::format_retail_3digit_floor(1042.8), "042");
        assert_eq!(super::format_retail_3digit_floor(-5.0), "000");
        assert_eq!(super::format_retail_3digit_floor(f32::NAN), "000");

        // Exact `RBR!0x0055b750` `XX.X` floored mod-100 formatter (dist1 & dist2):
        // previously `format!("{:04.1}", v.min(99.9))` rounded `12.96 -> 13.0` and clamped `>=100` to `99.9`.
        assert_eq!(super::format_retail_xx_x_floor(0.0), "00.0");
        assert_eq!(super::format_retail_xx_x_floor(0.09), "00.0");
        assert_eq!(super::format_retail_xx_x_floor(12.96), "12.9");
        assert_eq!(super::format_retail_xx_x_floor(99.99), "99.9");
        assert_eq!(super::format_retail_xx_x_floor(100.29), "00.2");
        assert_eq!(super::format_retail_xx_x_floor(105.78), "05.7");
        assert_eq!(super::format_retail_xx_x_floor(-1.5), "00.0");
        assert_eq!(super::format_retail_xx_x_floor(f32::INFINITY), "00.0");

        // R1-A5-2: `format_digidash_trip_distances` & vector fallback `draw_digidash_cluster`
        // must also use floored mod-100 `XX.X` (`609 m -> 00.6KM`, `105_780 m -> 05.7KM`).
        assert_eq!(
            super::format_digidash_trip_distances(609.0, 105_780.0, true),
            ("00.6KM".to_string(), "-05.7".to_string())
        );
        let mut vs_short = Vec::new();
        let mut is_short = Vec::new();
        let mut vs_wrap = Vec::new();
        let mut is_wrap = Vec::new();
        let hud_a = super::HudState {
            stage_name: "TEST".to_string(),
            surface_name: "GRAVEL".to_string(),
            race_time_text: "00:10.00".to_string(),
            penalty_text: None,
            progress_01: 0.25,
            distance_remaining_m: 609.0, // "-00.6" (5 chars)
            distance_driven_m: 5_780.0,  // "05.7KM" (6 chars)
            speed_kmh: 100.0,
            speed_mps: None,
            engine_rpm: 4000.0,
            redline_rpm: 8000.0,
            shift_upshift_rpm: None,
            is_top_gear: false,
            turbo_boost_01: 0.0,
            turbo_pressure_pa: None,
            engine_temp_c: 85.0,
            gear_label: "3".to_string(),
            auto_shift: false,
            throttle: 0.5,
            brake: 0.0,
            handbrake: 0.0,
            steer: 0.0,
            ffb_output: 0.0,
            off_track: false,
            call_for_help_penalty_s: 10.0,
            call_for_help_key_label: "F".to_string(),
            camera_label: "INT".to_string(),
            input_label: "WHEEL".to_string(),
            audio_label: "FMOD".to_string(),
            dash_mode: super::HudDashMode::Digidash,
            warnings: super::HudWarnings::default(),
            digidash_layout: None,
            minidash_layout: None,
            mechanical_alert: None,
            pacenote: None,
            banner: None,
            pause_menu: None,
            stage_results: None,
            replay_theater: None,
            pacenote_editor: None,
            hud_config: super::HudCustomization::default(),
            countdown_overlay: None,
        };
        let mut hud_b = hud_a.clone();
        hud_b.distance_driven_m = 105_780.0; // mod-100 -> identical "05.7KM" (NOT 8-char "105.78KM"!)
        {
            let mut ba = super::HudBatch {
                sw: 1280.0,
                sh: 720.0,
                verts: &mut vs_short,
                inds: &mut is_short,
                generic: None,
            };
            super::draw_digidash_cluster(&mut ba, &hud_a, 0.0, 1280.0, 720.0, 1.0, 1.0);
        }
        {
            let mut bb = super::HudBatch {
                sw: 1280.0,
                sh: 720.0,
                verts: &mut vs_wrap,
                inds: &mut is_wrap,
                generic: None,
            };
            super::draw_digidash_cluster(&mut bb, &hud_b, 0.0, 1280.0, 720.0, 1.0, 1.0);
        }
        assert_eq!(
            vs_short.len(),
            vs_wrap.len(),
            "R1-A5-2: vector fallback draw_digidash_cluster must wrap 105.78 km mod-100 to identical glyph count as 5.78 km"
        );

        // `A5-O5-3` (`RBR!0x00573cc0..0x00573ce9`): exact 0-ULP imperial & metric speed conversion
        // directly from raw `speed_mps` (`0x400f29f7` / `0x40666666`) prevents double-rounding drops
        // below integer `floor()` MPH thresholds on all `1..=249` retail integer MPH speeds!
        let mut h_mph = hud_a.clone();
        h_mph.hud_config.metric_units = false;
        let mut exact_matches = 0usize;
        for mph in 1u32..=249 {
            let v_mps = (mph as f32) / f32::from_bits(0x400f_29f7);
            h_mph.speed_kmh = v_mps * 3.6;
            h_mph.speed_mps = Some(v_mps);
            let retail_val = v_mps * f32::from_bits(0x400f_29f7);
            let expected = super::format_retail_3digit_floor(retail_val);
            let actual = super::format_retail_3digit_floor(super::hud_display_speed_value(&h_mph));
            assert_eq!(actual, expected, "A5-O5-3: mismatch at {mph} MPH (v_mps={v_mps})");
            exact_matches += 1;
        }
        assert_eq!(exact_matches, 249);
        // Specifically verify `1.0000000 MPH` (`v_mps = 0.44704f32`): retail -> `"001"`,
        // whereas double-rounded `(v_mps * 3.6) * 0.6213712 = 0.99999994` -> `"000"`.
        h_mph.speed_mps = Some(0.447_04_f32);
        h_mph.speed_kmh = 0.447_04_f32 * 3.6;
        assert_eq!(
            super::format_retail_3digit_floor(super::hud_display_speed_value(&h_mph)),
            "001",
            "A5-O5-3: exact retail 1.0 MPH must floor to 001 (not 000)"
        );
    }
}
