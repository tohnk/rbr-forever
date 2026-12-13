//! Authentic retail Warthog `CFrontEndDaemon` & `CGameMenuDaemon` 2D menu renderer,
//! virtual `640×480` layout projection (`[NGP] centerMenu`), and mouse hit-testing.
//!
//! Independently derived from `RichardBurnsRally_SSE.exe` and `Plugins/NGP.dll`:
//! - `0x00471c00`, `0x004a1c30..0x004a1c70`: `CPC_View` `640×480` virtual coordinate transform
//! - `NGP!0x10082410`, `0x1007d650`, `0x100e3ab0`: `[NGP] centerMenu` 4:3 widescreen centering
//! - `0x004a86e0`, `0x00472ee0`: 8-slot `CView` retail menu palette (`RGB * 0.5` on `DrawRect`)
//! - `0x00540930`, `0x00540dc0`: 26 `CClipAnimUI` backdrop panel presets (`0.28 s` linear wipe)
//! - `0x00540e7e`, `0x005c7ed1`, `0x0074c038`: `CSelectionCursorUI` (`h=21`, `y-2`, `0.06 s` slide)
//! - `0x00564c30`, `0x005c7510`: Main Menu layout (Preset 0, RBR logo `(150,105)`, 9 items `x=312`)
//! - `0x00541850`, `0x00541b80`, `0x00541d60`, `0x0056ae00`: Standard/Options/Pause/Garage builders
//! - `0x00589bc0`, `0x0058a170`: `CMessageBoxDaemon` modal scrim & confirm dialog
//! - `0x0057ce90..0x0057d7bf`: `COnScreenKeyboard` 45-key grid & direct ASCII input
//! - `0x005af860`: Footer help bar at `(55.0, 452.0)` with `10.0` gap and PC keycap sprites
//! - `0x005c4aa0..0x005bb7b0`: `CQRResultBaseUI` / `CResultsUI` post-stage results layout
//!
//! Provenance: rbr_sse_non4gb:0x00471c00, rbr_sse_non4gb:0x004a86e0, rbr_sse_non4gb:0x00540930, rbr_sse_non4gb:0x00541850, rbr_sse_non4gb:0x00564c30, rbr_sse_non4gb:0x0056ae00, rbr_sse_non4gb:0x0057ce90, rbr_sse_non4gb:0x00589bc0, rbr_sse_non4gb:0x005af860, rbr_sse_non4gb:0x005c4aa0, ngp_dll:0x10082410, ngp_dll:0x1007d650

use std::sync::Arc;

use rbr_formats::generic_bnk::{RetailBitmapFont, RetailMenuColors, menu_sprites};

use crate::hud::{
    HudBatch, MenuDetailLine, MenuTone, PauseMenuOverlay, PostStageResultsOverlay,
    StageMinimapPreview, UiLocaleLabels, draw_menumap3d_ribbon, srgb, tone_color,
};

/// Retail Warthog virtual canvas dimensions (`rbr_sse_non4gb:0x0072d7f8`, `0x0072d7f4`).
pub const VIRTUAL_W: f32 = 640.0;
pub const VIRTUAL_H: f32 = 480.0;

/// Retail `CSelectionCursorUI` slide duration in seconds (`rbr_sse_non4gb:0x0074c038`).
pub const RETAIL_CURSOR_SLIDE_S: f32 = 0.06;

/// Retail `CClipAnimUI` panel wipe duration in seconds (`rbr_sse_non4gb:0x00540930`).
pub const RETAIL_PANEL_WIPE_S: f32 = 0.28;

/// Retail `CPCKeyboard` menu navigation repeat debounce in seconds (`rbr_sse_non4gb:0x0072c07c`).
pub const RETAIL_KEY_REPEAT_DEBOUNCE_S: f32 = 0.07;

/// All 26 exact `CClipAnimUI` backdrop panel presets in `640×480` virtual coordinates
/// (`rbr_sse_non4gb:0x00540930`, `[x, y, w, h]`).
pub const RETAIL_BACKDROP_PRESETS: [[f32; 4]; 26] = [
    [325.0, 0.0, 264.0, 481.0],   // P0: Main Menu right column
    [0.0, 250.0, 640.0, 170.0],   // P1: Lower horizontal band
    [433.0, 0.0, 167.0, 481.0],   // P2: Right sidebar (Stage/Car select)
    [0.0, 330.0, 641.0, 90.0],    // P3: Bottom narrow band
    [0.0, 200.0, 641.0, 220.0],   // P4: Mid-lower band
    [300.0, 0.0, 250.0, 481.0],   // P5: Right column wide
    [300.0, 0.0, 250.0, 481.0],   // P6: Right column wide
    [0.0, 280.0, 641.0, 140.0],   // P7: Lower band
    [0.0, 313.0, 641.0, 105.0],   // P8: Compact bottom band
    [0.0, 313.0, 641.0, 107.0],   // P9: Compact bottom band
    [0.0, 0.0, 641.0, 481.0],     // P10: Full frame
    [0.0, 0.0, 0.0, 0.0],         // P11: Empty (unmasked 3D backdrop)
    [0.0, 0.0, 641.0, 481.0],     // P12: Full frame
    [428.0, 0.0, 250.0, 481.0],   // P13: Right edge column
    [0.0, 370.0, 641.0, 50.0],    // P14: Thin footer band
    [0.0, 270.0, 641.0, 150.0],   // P15: Results band
    [443.0, 0.0, 187.0, 481.0],   // P16: Narrow right column
    [252.0, 0.0, 412.0, 481.0],   // P17: Wide right panel (Options/Garage/Tables)
    [0.0, 0.0, 213.0, 481.0],     // P18: Left navigation column
    [0.0, 0.0, 415.0, 481.0],     // P19: Wide left column
    [465.0, 0.0, 475.0, 481.0],   // P20: Far-right column
    [0.0, 163.0, 640.0, 257.0],   // P21: Upper-lower wide band
    [0.0, 280.0, 641.0, 140.0],   // P22: Lower band
    [370.0, 0.0, 180.0, 481.0],   // P23: Right column
    [449.0, 0.0, 640.0, 481.0],   // P24: Far-right flush
    [0.0, 120.0, 641.0, 300.0],   // P25: Large center band
];

/// Exact 45-key Warthog `COnScreenKeyboard` grid (`rbr_sse_non4gb:0x0165fef8`, 9 cols × 5 rows).
pub const OSK_COLS: usize = 9;
pub const OSK_ROWS: usize = 5;
pub const OSK_KEYS: [&str; 45] = [
    "A", "B", "C", "D", "E", "F", "G", "H", "I",
    "J", "K", "L", "M", "N", "O", "P", "Q", "R",
    "S", "T", "U", "V", "W", "X", "Y", "Z", "0",
    "1", "2", "3", "4", "5", "6", "7", "8", "9",
    "_", "-", ".", "SPC", "DEL", "CLR", "OK", "ESC", " ",
];

/// Exact Warthog `640×480` virtual-to-screen projection honoring `[NGP] centerMenu`
/// (`rbr_sse_non4gb:0x00471c00`, `ngp_dll:0x10082410`, `0x1007d650`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RetailMenuViewport {
    pub sw: f32,
    pub sh: f32,
    pub offset_x: f32,
    pub view_w: f32,
    pub sx: f32,
    pub sy: f32,
}

impl RetailMenuViewport {
    #[must_use]
    pub fn compute(sw: f32, sh: f32, center_menu_4_3: bool) -> Self {
        let sw = sw.max(1.0);
        let sh = sh.max(1.0);
        let (view_w, offset_x) = if center_menu_4_3 && sw > sh * (4.0 / 3.0) + 1.0 {
            let vw = (sh * (4.0 / 3.0)).floor().min(sw).max(1.0);
            let ox = ((sw - vw) * 0.5).floor();
            (vw, ox)
        } else {
            (sw, 0.0)
        };
        Self {
            sw,
            sh,
            offset_x,
            view_w,
            sx: view_w / VIRTUAL_W,
            sy: sh / VIRTUAL_H,
        }
    }

    #[inline]
    #[must_use]
    pub fn vx(&self, x: f32) -> f32 {
        self.offset_x + (x * self.sx).trunc()
    }

    #[inline]
    #[must_use]
    pub fn vy(&self, y: f32) -> f32 {
        (y * self.sy).trunc()
    }

    #[inline]
    #[must_use]
    pub fn vw(&self, w: f32) -> f32 {
        (w * self.sx).max(0.0)
    }

    #[inline]
    #[must_use]
    pub fn vh(&self, h: f32) -> f32 {
        (h * self.sy).max(0.0)
    }

    #[inline]
    #[must_use]
    pub fn rect(&self, x: f32, y: f32, w: f32, h: f32) -> [f32; 4] {
        [self.vx(x), self.vy(y), self.vw(w), self.vh(h)]
    }

    /// Converts screen pixel coordinates into `640×480` virtual coordinates.
    #[must_use]
    pub fn px_to_virtual(&self, px: f32, py: f32) -> Option<(f32, f32)> {
        if px < self.offset_x
            || px > self.offset_x + self.view_w
            || py < 0.0
            || py > self.sh
        {
            return None;
        }
        let vx = (px - self.offset_x) / self.sx.max(1e-6);
        let vy = py / self.sy.max(1e-6);
        Some((vx, vy))
    }

    #[inline]
    #[must_use]
    pub fn font0_scale(&self) -> f32 {
        (self.sy * 0.96).clamp(0.45, 3.2)
    }

    #[inline]
    #[must_use]
    pub fn font0_small_scale(&self) -> f32 {
        (self.sy * 0.84).clamp(0.42, 2.8)
    }

    #[inline]
    #[must_use]
    pub fn font1_item_scale(&self) -> f32 {
        (self.sy * 1.18).clamp(0.55, 3.6)
    }

    #[inline]
    #[must_use]
    pub fn font1_heading_scale(&self) -> f32 {
        (self.sy * 1.44).clamp(0.65, 4.2)
    }
}

/// Retail page layout family controlling item anchor coordinates, pitch, and split geometry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RetailPageLayoutKind {
    /// `FE[0]` Main Menu: Preset 0 backdrop, RBR 2-part logo `(150, 105)`, 9 items at `x = 312`.
    MainMenu,
    /// `FE[82]` / `FE[81]` / `FE[83]` Profile select & list pages.
    ProfileSelect,
    /// Standard left-column list (`0x00541850`/`0x00541d60`: heading `(73, 49)`, pitch `21.0`).
    StandardList,
    /// Stage select (`FE[4..9]`, `FE[15]`) with right-side `CScreenshotUI` + `CPC_MenuMap3D`.
    StageSelect,
    /// Car select (`FE[2]`, `FE[14]`) with right-side `CCarInfoUI` + badges/team logo.
    CarSelect,
    /// Options & Plugins subpages (`0x00541d60`, sliders `h = 13.0` + right description/status).
    OptionsPage,
    /// Garage `CCarSetupPageBase` (`0x0054b670`: compact `16.5` tweaker pitch + right readouts).
    GaragePage,
    /// Season/Hotseat standings, history, schedule, or Trophy Room table layout.
    ResultsPage,
    /// `FE[22]` `CCreditsDaemon` (`Misc/credz_E.txt` 28-page auto-advancing Credits).
    CreditsPage,
}

/// Interactive widget archetype matching Warthog's `CMenuItem` subclasses.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RetailMenuItemKind {
    Button,
    Slider { fill_01: f32 },
    Toggle { on: bool },
    ListCycle,
    SubHeading,
    Disabled,
}

/// One selectable or informational row in a retail `CFrontEndDaemon` page.
#[derive(Debug, Clone, PartialEq)]
pub struct RetailMenuItem {
    pub label: String,
    pub value_text: String,
    pub kind: RetailMenuItemKind,
    pub icon_sprite: Option<usize>,
    pub checked: Option<bool>,
    pub badge: Option<(String, MenuTone)>,
    pub help_text: Option<String>,
}

impl RetailMenuItem {
    #[must_use]
    pub fn button(label: impl Into<String>) -> Self {
        Self {
            label: label.into(),
            value_text: String::new(),
            kind: RetailMenuItemKind::Button,
            icon_sprite: None,
            checked: None,
            badge: None,
            help_text: None,
        }
    }

    #[must_use]
    pub fn is_selectable(&self) -> bool {
        !matches!(
            self.kind,
            RetailMenuItemKind::SubHeading | RetailMenuItemKind::Disabled
        )
    }
}

/// Right-hand visual panel displayed alongside retail list/setup pages.
#[derive(Debug, Clone, PartialEq)]
pub enum RetailRightPanel {
    InfoCard {
        title: String,
        icon_sprite: Option<usize>,
        rows: Vec<MenuDetailLine>,
        description: Option<String>,
        gauge: Option<(String, f32, MenuTone)>,
        /// Optional decorative emblem/logo sprite (e.g., rally emblem `0x50d..0x512`, tyre `0x53b..0x541`,
        /// world map `0x4f8`, weather icon `0x545..0x54b`, or flag `0x11e..0x128`).
        feature_sprite: Option<usize>,
    },
    StagePreview {
        title: String,
        icon_sprite: Option<usize>,
        /// Retail `PC_Generic` stage screenshot (`0x520..=0x538`, `CScreenshotUI` `0x0053f7d0`).
        screenshot_sprite: Option<usize>,
        /// Retail rotating 3D `CPC_MenuMap3D` ribbon or 2D `.dls` fallback for BTB/RSF stages.
        map_preview: Option<Arc<StageMinimapPreview>>,
        stats: Vec<MenuDetailLine>,
        description: Option<String>,
    },
    CarStats {
        title: String,
        icon_sprite: Option<usize>,
        badge_sprite: Option<usize>,
        team_logo: Option<usize>,
        surface_label: Option<String>,
        stats: Vec<MenuDetailLine>,
    },
    Table {
        title: String,
        icon_sprite: Option<usize>,
        columns: Vec<String>,
        rows: Vec<(Vec<String>, MenuTone)>,
        selected_row: Option<usize>,
        footer: Option<String>,
    },
    Credits {
        page_idx: usize,
        total_pages: usize,
        paused: bool,
        /// `(text, style_tag)` where tag `0` = normal, `1` = section heading (`@`), `2` = subheading (`£`),
        /// `3` = accent (`*`/`#`), `4` = dim (`$`).
        lines: Vec<(String, u8)>,
    },
}

/// Retail `CMessageBoxDaemon` modal confirm/alert dialog (`rbr_sse_non4gb:0x00589bc0`, `0x0058dc60`).
#[derive(Debug, Clone, PartialEq)]
pub struct RetailModalDialog {
    pub title: String,
    pub body_lines: Vec<String>,
    pub buttons: Vec<String>,
    pub selected_btn: usize,
    pub hovered_btn: Option<usize>,
    pub icon_sprite: Option<usize>,
}

/// Retail `COnScreenKeyboard` text-entry modal (`rbr_sse_non4gb:0x0057ce90..0x0057d7bf`).
#[derive(Debug, Clone, PartialEq)]
pub struct RetailOnScreenKeyboard {
    pub title: String,
    pub input_text: String,
    pub max_len: usize,
    pub selected_key: usize,
    pub hovered_key: Option<usize>,
}

/// Complete declarative snapshot of the active retail `CFrontEndDaemon` screen.
#[derive(Debug, Clone, PartialEq)]
pub struct RetailFrontendView {
    pub layout_kind: RetailPageLayoutKind,
    /// `0..=25` index into [`RETAIL_BACKDROP_PRESETS`].
    pub backdrop_preset: u8,
    /// `0.0..=1.0` linear clip-wipe animation progress (`0.28 s`).
    pub backdrop_wipe_01: f32,
    pub heading: String,
    pub subheading: Option<String>,
    /// Breadcrumb trail shown subtly above the page heading (e.g., `MAIN MENU > QUICK RALLY > STAGE`).
    pub breadcrumb: String,
    pub page_icon: Option<usize>,
    pub items: Vec<RetailMenuItem>,
    pub selected_idx: usize,
    pub hovered_idx: Option<usize>,
    /// Smoothly interpolated visual cursor row index (`0.06 s` linear slide toward `selected_idx`).
    pub cursor_slot_anim: f32,
    pub scroll_offset: usize,
    pub max_visible_rows: usize,
    /// Optional sub-page / category filter bar (e.g., car class filter, Garage sub-page tabs,
    /// or Service Park / Controls shortcuts) clickable via mouse or `Q`/`E`.
    pub sub_tabs: Vec<String>,
    pub active_sub_tab: usize,
    pub hovered_sub_tab: Option<usize>,
    pub right_panel: Option<RetailRightPanel>,
    pub modal: Option<RetailModalDialog>,
    pub osk: Option<RetailOnScreenKeyboard>,
    /// Retail footer keycap + text prompts rendered at `(55.0, 452.0)` with `10.0` gap.
    pub footer_prompts: Vec<(Option<usize>, String)>,
    pub status_message: Option<String>,
    pub palette: RetailMenuColors,
    pub has_3d_backdrop: bool,
    pub center_menu_4_3: bool,
}

/// Interactive in-game Pause Options subpage snapshot (`CGameMenuDaemon` `GM[5..12, 55, 56]`).
#[derive(Debug, Clone, PartialEq)]
pub struct RetailPauseOptionsPanel {
    pub title: String,
    pub icon_sprite: Option<usize>,
    pub items: Vec<RetailMenuItem>,
    pub selected_idx: usize,
    pub hovered_idx: Option<usize>,
}

/// Exact mouse hit-test target inside [`draw_retail_frontend`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RetailMenuHit {
    None,
    Item(usize),
    Slider(usize, f32),
    SubTab(usize),
    ModalButton(usize),
    OskKey(usize),
    ScrollUp,
    ScrollDown,
    BackPrompt,
}

/// Computed virtual-space item list geometry shared 1:1 between renderer and mouse hit-tester.
#[derive(Debug, Clone, Copy)]
struct ListGeometry {
    list_x: f32,
    list_y: f32,
    list_w: f32,
    pitch: f32,
    row_h: f32,
    cursor_x: f32,
    cursor_w: f32,
    subtab_rect: Option<[f32; 4]>,
    right_rect: Option<[f32; 4]>,
    divider_x: Option<f32>,
}

fn compute_list_geometry(view: &RetailFrontendView) -> ListGeometry {
    match view.layout_kind {
        RetailPageLayoutKind::MainMenu => {
            // Exact `FE[0]` Main Menu (`0x00564c30..0x00564cf5`):
            // 9 items at x=312 (right-aligned or left-aligned inside left half), y=189..419 (`230 / n`),
            // cursor `(0, y - 2, 325, 21)`.
            let n = view.items.len().max(1) as f32;
            let pitch = (230.0 / n).clamp(21.0, 26.0);
            ListGeometry {
                list_x: 55.0,
                list_y: 189.0,
                list_w: 257.0,
                pitch,
                row_h: 21.0,
                cursor_x: 0.0,
                cursor_w: 325.0,
                subtab_rect: None,
                right_rect: None,
                divider_x: Some(325.0),
            }
        }
        RetailPageLayoutKind::CreditsPage => ListGeometry {
            list_x: 55.0,
            list_y: 92.0,
            list_w: 530.0,
            pitch: 21.0,
            row_h: 21.0,
            cursor_x: 55.0,
            cursor_w: 530.0,
            subtab_rect: None,
            right_rect: Some([55.0, 88.0, 530.0, 344.0]),
            divider_x: None,
        },
        RetailPageLayoutKind::GaragePage => {
            // Compact `CCarSetupPageBase` (`0x00547cb0`): 15.0 row h + 1.5 gap = 16.5 pitch.
            let has_tabs = !view.sub_tabs.is_empty();
            let list_y = if has_tabs { 108.0 } else { 88.0 };
            ListGeometry {
                list_x: 42.0,
                list_y,
                list_w: 318.0,
                pitch: 17.5,
                row_h: 16.0,
                cursor_x: 38.0,
                cursor_w: 324.0,
                subtab_rect: has_tabs.then_some([42.0, 82.0, 556.0, 20.0]),
                right_rect: view.right_panel.as_ref().map(|_| [372.0, list_y, 226.0, 326.0]),
                divider_x: Some(365.0),
            }
        }
        RetailPageLayoutKind::StageSelect => {
            // `0x00541850` + `CMenuMap3DUI` / `CScreenshotUI`: left stage list + right preview & 3D map.
            let has_tabs = !view.sub_tabs.is_empty();
            let list_y = if has_tabs { 112.0 } else { 90.0 };
            ListGeometry {
                list_x: 46.0,
                list_y,
                list_w: 228.0,
                pitch: 21.0,
                row_h: 20.0,
                cursor_x: 42.0,
                cursor_w: 234.0,
                subtab_rect: has_tabs.then_some([46.0, 84.0, 548.0, 20.0]),
                right_rect: Some([286.0, list_y, 310.0, 326.0]),
                divider_x: Some(279.0),
            }
        }
        RetailPageLayoutKind::CarSelect => {
            // `0x005a79a0` + `CCarInfoUI` (`0x00545670`): left car list + right specs/logo.
            let has_tabs = !view.sub_tabs.is_empty();
            let list_y = if has_tabs { 112.0 } else { 90.0 };
            ListGeometry {
                list_x: 46.0,
                list_y,
                list_w: 244.0,
                pitch: 21.0,
                row_h: 20.0,
                cursor_x: 42.0,
                cursor_w: 250.0,
                subtab_rect: has_tabs.then_some([46.0, 84.0, 548.0, 20.0]),
                right_rect: Some([302.0, list_y, 294.0, 326.0]),
                divider_x: Some(295.0),
            }
        }
        RetailPageLayoutKind::OptionsPage => {
            let has_tabs = !view.sub_tabs.is_empty();
            let list_y = if has_tabs { 112.0 } else { 90.0 };
            let has_right = view.right_panel.is_some();
            let list_w = if has_right { 318.0 } else { 548.0 };
            ListGeometry {
                list_x: 46.0,
                list_y,
                list_w,
                pitch: 20.5,
                row_h: 19.5,
                cursor_x: 42.0,
                cursor_w: list_w + 6.0,
                subtab_rect: has_tabs.then_some([46.0, 84.0, 548.0, 20.0]),
                right_rect: has_right.then_some([376.0, list_y, 220.0, 326.0]),
                divider_x: has_right.then_some(369.0),
            }
        }
        RetailPageLayoutKind::ResultsPage => {
            let has_tabs = !view.sub_tabs.is_empty();
            let list_y = if has_tabs { 112.0 } else { 90.0 };
            let has_right = view.right_panel.is_some();
            let list_w = if has_right { 236.0 } else { 548.0 };
            ListGeometry {
                list_x: 46.0,
                list_y,
                list_w,
                pitch: 21.0,
                row_h: 20.0,
                cursor_x: 42.0,
                cursor_w: list_w + 6.0,
                subtab_rect: has_tabs.then_some([46.0, 84.0, 548.0, 20.0]),
                right_rect: has_right.then_some([294.0, list_y, 302.0, 326.0]),
                divider_x: has_right.then_some(287.0),
            }
        }
        RetailPageLayoutKind::StandardList | RetailPageLayoutKind::ProfileSelect => {
            let has_tabs = !view.sub_tabs.is_empty();
            let has_right = view.right_panel.is_some();
            let list_y = if has_tabs {
                112.0
            } else if view.layout_kind == RetailPageLayoutKind::ProfileSelect {
                148.0
            } else {
                94.0
            };
            let list_w = if has_right { 246.0 } else { 320.0 };
            ListGeometry {
                list_x: 52.0,
                list_y,
                list_w,
                pitch: 21.0,
                row_h: 20.0,
                cursor_x: 48.0,
                cursor_w: list_w + 6.0,
                subtab_rect: has_tabs.then_some([52.0, 84.0, 542.0, 20.0]),
                right_rect: has_right.then_some([310.0, list_y, 286.0, 322.0]),
                divider_x: has_right.then_some(303.0),
            }
        }
    }
}

/// Draws text in `640×480` virtual coordinates with Warthog's exact `(+1.5, +1.5)` virtual-px
/// drop shadow (`rbr_sse_non4gb:0x004729c3..0x00472ae4`, black alpha `a * 0.5`).
#[allow(clippy::too_many_arguments)]
fn draw_vtext(
    b: &mut HudBatch<'_>,
    vp: &RetailMenuViewport,
    font: RetailBitmapFont,
    vx: f32,
    vy: f32,
    text: &str,
    px_scale: f32,
    color: [f32; 4],
    shadow: bool,
) {
    if text.is_empty() || color[3] <= 0.002 {
        return;
    }
    let px = vp.vx(vx);
    let py = vp.vy(vy);
    if shadow {
        let sx = vp.vx(vx + 1.5);
        let sy = vp.vy(vy + 1.5);
        b.bitmap_text(
            font,
            sx,
            sy,
            text,
            px_scale,
            [0.0, 0.0, 0.0, (color[3] * 0.5).clamp(0.0, 1.0)],
        );
    }
    b.bitmap_text(font, px, py, text, px_scale, color);
}

/// Draws right-aligned text ending at virtual `vx_right`.
#[allow(clippy::too_many_arguments)]
fn draw_vtext_right(
    b: &mut HudBatch<'_>,
    vp: &RetailMenuViewport,
    font: RetailBitmapFont,
    vx_right: f32,
    vy: f32,
    text: &str,
    px_scale: f32,
    color: [f32; 4],
    shadow: bool,
) {
    if text.is_empty() || color[3] <= 0.002 {
        return;
    }
    let w_px = b.bitmap_text_width(font, text, px_scale);
    let x_px = vp.vx(vx_right) - w_px;
    let y_px = vp.vy(vy);
    if shadow {
        b.bitmap_text(
            font,
            x_px + (1.5 * vp.sx).max(0.75),
            y_px + (1.5 * vp.sy).max(0.75),
            text,
            px_scale,
            [0.0, 0.0, 0.0, (color[3] * 0.5).clamp(0.0, 1.0)],
        );
    }
    b.bitmap_text(font, x_px, y_px, text, px_scale, color);
}

/// Draws a Warthog panel with feathered `PC_Generic` drop-shadow masks (`0x513..=0x515`,
/// `CView::DrawFilledPanelWithShadow` `rbr_sse_non4gb:0x004a2fd0`).
#[allow(clippy::too_many_arguments)]
fn draw_feathered_panel(
    b: &mut HudBatch<'_>,
    vp: &RetailMenuViewport,
    vx: f32,
    vy: f32,
    vw: f32,
    vh: f32,
    fill: [f32; 4],
    shadow_alpha: f32,
) {
    if vw <= 0.5 || vh <= 0.5 {
        return;
    }
    let rect = vp.rect(vx, vy, vw, vh);
    if shadow_alpha > 0.01 && b.has_generic_dash() {
        let pad = 8.0;
        let sc = [0.0, 0.0, 0.0, shadow_alpha.clamp(0.0, 1.0)];
        // Bottom & right feathered drop-shadow edges + corner.
        b.generic_sprite(
            menu_sprites::SHADOW_EDGE_H,
            vp.rect(vx + pad * 0.5, vy + vh, (vw - pad * 0.5).max(1.0), pad),
            false,
            false,
            sc,
        );
        b.generic_sprite(
            menu_sprites::SHADOW_EDGE_V,
            vp.rect(vx + vw, vy + pad * 0.5, pad, (vh - pad * 0.5).max(1.0)),
            false,
            false,
            sc,
        );
        b.generic_sprite(
            menu_sprites::SHADOW_CORNER,
            vp.rect(vx + vw, vy + vh, pad, pad),
            false,
            false,
            sc,
        );
    }
    b.rect(rect[0], rect[1], rect[2], rect[3], fill);
}

/// Draws a `PC_Generic` sprite fit cleanly inside virtual rect `(vx, vy, vw, vh)` preserving
/// aspect ratio (`centered`), falling back silently if sprite is unloaded.
#[allow(clippy::too_many_arguments)]
fn draw_sprite_fit(
    b: &mut HudBatch<'_>,
    vp: &RetailMenuViewport,
    sprite_id: usize,
    vx: f32,
    vy: f32,
    vw: f32,
    vh: f32,
    color: [f32; 4],
) -> bool {
    let Some(size_px) = b.generic_sprite_size_px(sprite_id) else {
        return false;
    };
    let sw = size_px[0].max(1.0);
    let sh = size_px[1].max(1.0);
    let box_w_px = vp.vw(vw).max(1.0);
    let box_h_px = vp.vh(vh).max(1.0);
    let scale = (box_w_px / sw).min(box_h_px / sh);
    let dw = sw * scale;
    let dh = sh * scale;
    let dx = vp.vx(vx) + (box_w_px - dw) * 0.5;
    let dy = vp.vy(vy) + (box_h_px - dh) * 0.5;
    b.generic_sprite(sprite_id, [dx, dy, dw, dh], false, false, color)
}

/// Draws Warthog's `CLineSeparatorUI` crimson vertical divider (`w = 3.0`, `rbr_sse_non4gb:0x00540070`).
fn draw_crimson_divider(
    b: &mut HudBatch<'_>,
    vp: &RetailMenuViewport,
    vx: f32,
    vy: f32,
    vh: f32,
    crimson: [f32; 4],
) {
    let r = vp.rect(vx, vy, 3.0, vh);
    b.rect(r[0], r[1], r[2].max(2.0), r[3], crimson);
}

/// Renders the authentic retail Warthog `CFrontEndDaemon` screen (`640×480` virtual canvas,
/// `[NGP] centerMenu`, `PC_Generic_*.bnk` icons/logos/screenshots/fonts, sliding crimson cursor,
/// modals, and On-Screen Keyboard).
#[inline]
fn srgb_rgba_to_linear(c: [f32; 4]) -> [f32; 4] {
    [
        c[0].clamp(0.0, 1.0).powf(2.2),
        c[1].clamp(0.0, 1.0).powf(2.2),
        c[2].clamp(0.0, 1.0).powf(2.2),
        c[3].clamp(0.0, 1.0),
    ]
}

pub(crate) fn draw_retail_frontend(
    b: &mut HudBatch<'_>,
    view: &RetailFrontendView,
    map3d_yaw_rad: f32,
    sw: f32,
    sh: f32,
) {
    let vp = RetailMenuViewport::compute(sw, sh, view.center_menu_4_3);
    let crimson = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(view.palette.menu_selection));
    let heading_blue = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(view.palette.menu_heading));
    let text_white = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(view.palette.menu_text));
    let icon_gray = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(view.palette.menu_icon));
    let cell_lit = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(view.palette.menu_cell_lit));
    let cell_unlit = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(view.palette.menu_cell_unlit));
    let scrim_col = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(view.palette.menu_ingame));
    let disabled_text = srgb(127, 127, 127, 1.0);

    // 1. Subtle outer screen scrim when no 3D `.arp` scene is loaded, or very light framing over 3D.
    if !view.has_3d_backdrop {
        b.rect(0.0, 0.0, sw, sh, srgb(8, 10, 14, 0.94));
    } else if view.center_menu_4_3 && vp.offset_x > 1.0 {
        // Subtle translucent edge bars outside the 4:3 menu canvas so the 3D scene still breathes cleanly.
        b.rect(0.0, 0.0, vp.offset_x, sh, srgb(0, 0, 0, 0.22));
        b.rect(
            vp.offset_x + vp.view_w,
            0.0,
            (sw - (vp.offset_x + vp.view_w)).max(0.0),
            sh,
            srgb(0, 0, 0, 0.22),
        );
    }

    // 2. Retail `CClipAnimUI` backdrop panel (`0x00540930`, 26 presets, `0.28 s` linear clip wipe).
    let preset_idx = (view.backdrop_preset as usize).min(RETAIL_BACKDROP_PRESETS.len() - 1);
    let [bx, by, bw, bh] = RETAIL_BACKDROP_PRESETS[preset_idx];
    let wipe = view.backdrop_wipe_01.clamp(0.05, 1.0);
    let bg_alpha = if view.has_3d_backdrop { 0.78 } else { 0.92 };
    if bw > 1.0 && bh > 1.0 {
        let cur_h = bh * wipe;
        draw_feathered_panel(
            b,
            &vp,
            bx,
            by,
            bw,
            cur_h,
            srgb(24, 26, 32, bg_alpha),
            0.42,
        );
    }

    // For non-MainMenu pages, draw the authentic Warthog full-content dark slate panel so text
    // stays razor-sharp against bright 3D `.arp` backdrops while leaving left/top/bottom margins.
    if view.layout_kind != RetailPageLayoutKind::MainMenu {
        let panel_alpha = if view.has_3d_backdrop { 0.80 } else { 0.94 };
        let panel_h = 408.0 * wipe;
        draw_feathered_panel(
            b,
            &vp,
            28.0,
            34.0,
            584.0,
            panel_h,
            srgb(22, 24, 30, panel_alpha),
            0.48,
        );
        // Subtle top crimson rule framing the page header.
        let rule = vp.rect(28.0, 34.0, 584.0, 2.5);
        b.rect(rule[0], rule[1], rule[2], rule[3], crimson);
    } else {
        // Main Menu left translucent backdrop column behind the 9 retail items + RBR logo.
        let left_alpha = if view.has_3d_backdrop { 0.66 } else { 0.90 };
        let r = vp.rect(0.0, 0.0, 325.0, 480.0 * wipe);
        b.rect(r[0], r[1], r[2], r[3], srgb(16, 18, 22, left_alpha));
    }

    // 3. Page Header / RBR Title Logo.
    let f1_hdr = vp.font1_heading_scale();
    let f1_item = vp.font1_item_scale();
    let f0 = vp.font0_scale();
    let f0_sm = vp.font0_small_scale();

    if view.layout_kind == RetailPageLayoutKind::MainMenu {
        // Retail 2-part RBR Title Logo (`CLogoMenuItemUI` `0x005c7510`, sprites `0x4c0`/`0x4c1`).
        let drew_top = draw_sprite_fit(
            b,
            &vp,
            menu_sprites::RBR_LOGO_TOP,
            42.0,
            26.0,
            246.0,
            92.0,
            [1.0, 1.0, 1.0, 1.0],
        );
        let drew_bot = draw_sprite_fit(
            b,
            &vp,
            menu_sprites::RBR_LOGO_BOTTOM,
            42.0,
            116.0,
            246.0,
            54.0,
            [1.0, 1.0, 1.0, 1.0],
        );
        if !drew_top && !drew_bot {
            draw_vtext(
                b,
                &vp,
                RetailBitmapFont::LargeFont1,
                55.0,
                72.0,
                "RICHARD BURNS RALLY",
                f1_hdr,
                text_white,
                true,
            );
            draw_vtext(
                b,
                &vp,
                RetailBitmapFont::SmallFont0,
                55.0,
                98.0,
                "NGP 7.5  |  RSF EDITION",
                f0,
                crimson,
                true,
            );
        }
        // Subtle active profile tag on the right Preset 0 strip.
        if let Some(sub) = &view.subheading {
            let sub_trunc = b.truncate_bitmap_text(
                RetailBitmapFont::SmallFont0,
                sub,
                f0_sm,
                vp.vw(240.0),
            );
            draw_vtext(
                b,
                &vp,
                RetailBitmapFont::SmallFont0,
                338.0,
                42.0,
                &sub_trunc,
                f0_sm,
                [0.86, 0.88, 0.94, 0.94],
                true,
            );
        }
        draw_crimson_divider(b, &vp, 325.0, 178.0, 250.0, crimson);
    } else {
        // Retail Page Heading (`CNewHeadingUI` `0x00540f60`: Font 1 palette `[4]` blue at `(73, 49)`
        // + category icon `0x4c3..0x4e1`).
        let mut head_x = 46.0;
        if let Some(icon_id) = view.page_icon
            && draw_sprite_fit(b, &vp, icon_id, 42.0, 42.0, 32.0, 32.0, icon_gray)
        {
            // Draw subtle crisp white pass over dark gray watermark for legibility.
            let _ = draw_sprite_fit(
                b,
                &vp,
                icon_id,
                41.0,
                41.0,
                32.0,
                32.0,
                [0.92, 0.94, 1.0, 0.95],
            );
            head_x = 82.0;
        }
        if !view.breadcrumb.is_empty() {
            let bc = b.truncate_bitmap_text(
                RetailBitmapFont::SmallFont0,
                &view.breadcrumb,
                f0_sm * 0.92,
                vp.vw(380.0),
            );
            draw_vtext(
                b,
                &vp,
                RetailBitmapFont::SmallFont0,
                head_x,
                40.0,
                &bc,
                f0_sm * 0.92,
                [0.64, 0.70, 0.84, 0.88],
                true,
            );
        }
        let hdr_trunc = b.truncate_bitmap_text(
            RetailBitmapFont::LargeFont1,
            &view.heading,
            f1_hdr,
            vp.vw(360.0),
        );
        draw_vtext(
            b,
            &vp,
            RetailBitmapFont::LargeFont1,
            head_x,
            52.0,
            &hdr_trunc,
            f1_hdr,
            heading_blue,
            true,
        );
        if let Some(sub) = &view.subheading {
            let sub_trunc = b.truncate_bitmap_text(
                RetailBitmapFont::SmallFont0,
                sub,
                f0_sm,
                vp.vw(210.0),
            );
            draw_vtext_right(
                b,
                &vp,
                RetailBitmapFont::SmallFont0,
                596.0,
                55.0,
                &sub_trunc,
                f0_sm,
                [0.88, 0.90, 0.95, 0.94],
                true,
            );
        }
        let hline = vp.rect(42.0, 77.0, 556.0, 1.5);
        b.rect(hline[0], hline[1], hline[2], hline[3], [heading_blue[0], heading_blue[1], heading_blue[2], 0.45]);
    }

    let geom = compute_list_geometry(view);

    // 4. Optional Sub-Tabs / Category Filter Pills (`subtab_rect`).
    if let Some([tx, ty, tw, th]) = geom.subtab_rect
        && !view.sub_tabs.is_empty()
    {
        let n = view.sub_tabs.len();
        let gap = 3.0;
        let tab_w = ((tw - gap * (n.saturating_sub(1) as f32)) / n as f32).max(20.0);
        for (i, label) in view.sub_tabs.iter().enumerate() {
            let x = tx + i as f32 * (tab_w + gap);
            let active = i == view.active_sub_tab;
            let hovered = view.hovered_sub_tab == Some(i);
            let bg = if active {
                crimson
            } else if hovered {
                [cell_lit[0] + 0.10, cell_lit[1] + 0.10, cell_lit[2] + 0.14, 0.95]
            } else {
                [cell_unlit[0], cell_unlit[1], cell_unlit[2], 0.88]
            };
            let tr = vp.rect(x, ty, tab_w, th);
            b.rect(tr[0], tr[1], tr[2], tr[3], bg);
            let trunc = b.truncate_bitmap_text(
                RetailBitmapFont::SmallFont0,
                label,
                f0_sm,
                (tr[2] - vp.vw(6.0)).max(8.0),
            );
            let lw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &trunc, f0_sm);
            let lx = tr[0] + (tr[2] - lw) * 0.5;
            let ly = tr[1] + (tr[3] - vp.vh(9.0)) * 0.5;
            b.bitmap_text(
                RetailBitmapFont::SmallFont0,
                lx,
                ly,
                &trunc,
                f0_sm,
                if active { text_white } else { [0.82, 0.84, 0.88, 0.94] },
            );
        }
    }

    // 5. Left Interactive Menu List (`CMenuPage::Draw` + `CSelectionCursorUI` `0.06 s` slide).
    if view.layout_kind != RetailPageLayoutKind::CreditsPage {
        let max_vis = view.max_visible_rows.max(1);
        let start = view.scroll_offset.min(view.items.len());
        let end = (start + max_vis).min(view.items.len());
        let vis_count = end.saturating_sub(start);

        // Retail crimson vertical divider (`CLineSeparatorUI`, w=3.0).
        if let Some(div_x) = geom.divider_x
            && view.layout_kind != RetailPageLayoutKind::MainMenu
        {
            draw_crimson_divider(b, &vp, div_x, geom.list_y, 320.0, crimson);
        }

        // Retail `CSelectionCursorUI`: `0.06 s` linear vertical slide (`item_y - 2.0`, `h = 21.0`).
        if view.selected_idx >= start && view.selected_idx < end {
            let rel_slot = (view.cursor_slot_anim - start as f32)
                .clamp(0.0, vis_count.saturating_sub(1) as f32);
            let cur_y = geom.list_y + rel_slot * geom.pitch - 2.0;
            let cur_r = vp.rect(geom.cursor_x, cur_y, geom.cursor_w, geom.row_h + 1.0);
            let cur_fill = if view.modal.is_some() || view.osk.is_some() {
                // Inactive crimson cursor (`rbr_sse_non4gb:0x005c7ed1`: `(1.0, 0.0, 0.0, 0.3)`).
                [1.0, 0.0, 0.0, 0.30]
            } else {
                crimson
            };
            b.rect(cur_r[0], cur_r[1], cur_r[2], cur_r[3], cur_fill);
        }

        // Scroll up / down arrow indicators (`0x00d` ▲, `rbr_sse_non4gb:0x004a5250`).
        if start > 0 {
            let ax = geom.list_x + geom.list_w * 0.5 - 5.0;
            let ay = geom.list_y - 10.0;
            if !draw_sprite_fit(b, &vp, menu_sprites::ARROW_UP, ax, ay, 10.0, 8.0, text_white) {
                draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, ax, ay - 1.0, "^", f0_sm, text_white, true);
            }
        }
        if end < view.items.len() {
            let ax = geom.list_x + geom.list_w * 0.5 - 5.0;
            let ay = geom.list_y + max_vis as f32 * geom.pitch + 1.0;
            if let Some(spr_sz) = b.generic_sprite_size_px(menu_sprites::ARROW_UP) {
                let _ = spr_sz;
                b.generic_sprite(
                    menu_sprites::ARROW_UP,
                    vp.rect(ax, ay, 10.0, 8.0),
                    false,
                    true,
                    text_white,
                );
            } else {
                draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, ax, ay - 1.0, "v", f0_sm, text_white, true);
            }
        }

        let item_font = if view.layout_kind == RetailPageLayoutKind::MainMenu {
            RetailBitmapFont::LargeFont1
        } else {
            RetailBitmapFont::SmallFont0
        };
        let item_scale = if view.layout_kind == RetailPageLayoutKind::MainMenu {
            f1_item
        } else if view.layout_kind == RetailPageLayoutKind::GaragePage {
            f0_sm
        } else {
            f0
        };

        for (slot, idx) in (start..end).enumerate() {
            let item = &view.items[idx];
            let ry = geom.list_y + slot as f32 * geom.pitch;
            let selected = idx == view.selected_idx;
            let hovered = view.hovered_idx == Some(idx);

            // Alternating Warthog cell fill on dense Garage/Options/List tables when not selected.
            if !selected && view.layout_kind != RetailPageLayoutKind::MainMenu {
                if hovered && item.is_selectable() {
                    let hr = vp.rect(geom.cursor_x, ry - 1.0, geom.cursor_w, geom.row_h);
                    b.rect(hr[0], hr[1], hr[2], hr[3], [0.28, 0.30, 0.38, 0.72]);
                } else if item.kind == RetailMenuItemKind::SubHeading {
                    let hr = vp.rect(geom.cursor_x, ry - 1.0, geom.cursor_w, geom.row_h);
                    b.rect(hr[0], hr[1], hr[2], hr[3], [heading_blue[0] * 0.35, heading_blue[1] * 0.35, heading_blue[2] * 0.45, 0.55]);
                } else if slot % 2 == 1 {
                    let hr = vp.rect(geom.cursor_x, ry - 1.0, geom.cursor_w, geom.row_h);
                    b.rect(hr[0], hr[1], hr[2], hr[3], [cell_lit[0], cell_lit[1], cell_lit[2], 0.38]);
                } else {
                    let hr = vp.rect(geom.cursor_x, ry - 1.0, geom.cursor_w, geom.row_h);
                    b.rect(hr[0], hr[1], hr[2], hr[3], [cell_unlit[0], cell_unlit[1], cell_unlit[2], 0.32]);
                }
            } else if hovered && !selected && item.is_selectable() {
                let hr = vp.rect(geom.cursor_x, ry - 2.0, geom.cursor_w, geom.row_h + 1.0);
                b.rect(hr[0], hr[1], hr[2], hr[3], [0.35, 0.14, 0.14, 0.55]);
            }

            let mut text_x = geom.list_x + 4.0;
            // Optional checkbox sprite (`0x4c6` checked / `0x4d0` unchecked) or row icon.
            if let Some(chk) = item.checked {
                let sid = if chk {
                    menu_sprites::ICON_CHECKED
                } else {
                    menu_sprites::ICON_UNCHECKED
                };
                if draw_sprite_fit(b, &vp, sid, text_x, ry + 1.5, 13.0, 13.0, text_white) {
                    text_x += 16.0;
                }
            } else if let Some(sid) = item.icon_sprite
                && draw_sprite_fit(b, &vp, sid, text_x, ry + 1.0, 14.0, 14.0, text_white)
            {
                text_x += 17.0;
            }

            let txt_col = match item.kind {
                RetailMenuItemKind::SubHeading => heading_blue,
                RetailMenuItemKind::Disabled => disabled_text,
                _ if selected => text_white,
                _ => [0.90, 0.91, 0.94, 0.96],
            };

            let right_edge = geom.list_x + geom.list_w - 4.0;
            let val_reserve = match item.kind {
                RetailMenuItemKind::Slider { .. } => 104.0,
                _ if !item.value_text.is_empty() => 88.0,
                _ if item.badge.is_some() => 54.0,
                _ => 0.0,
            };
            let label_max_w = vp.vw((right_edge - text_x - val_reserve).max(40.0));
            let lbl_trunc = b.truncate_bitmap_text(item_font, &item.label, item_scale, label_max_w);

            if view.layout_kind == RetailPageLayoutKind::MainMenu {
                // Retail Main Menu items right-align cleanly near `x = 304` (matching `0x00564c30`).
                draw_vtext_right(
                    b,
                    &vp,
                    item_font,
                    304.0,
                    ry + 4.0,
                    &lbl_trunc,
                    item_scale,
                    txt_col,
                    true,
                );
            } else {
                draw_vtext(
                    b,
                    &vp,
                    item_font,
                    text_x,
                    ry + 4.0,
                    &lbl_trunc,
                    item_scale,
                    txt_col,
                    true,
                );
            }

            // Right-side widget value / slider bar / toggle / badge.
            match item.kind {
                RetailMenuItemKind::Slider { fill_01 } => {
                    // Retail `CNewSliderUI` (`0x0055efd0`): `h = 13.0`, track gray + dark fill + value.
                    let bar_w = 56.0;
                    let bar_x = right_edge - bar_w - 42.0;
                    let bar_y = ry + 3.0;
                    let bar_h = (geom.row_h - 6.0).clamp(8.0, 13.0);
                    let tr = vp.rect(bar_x, bar_y, bar_w, bar_h);
                    b.rect(tr[0], tr[1], tr[2], tr[3], [0.25, 0.25, 0.27, 0.95]);
                    let fw = bar_w * fill_01.clamp(0.0, 1.0);
                    let fr = vp.rect(bar_x + 1.0, bar_y + 1.0, (fw - 2.0).max(0.0), (bar_h - 2.0).max(1.0));
                    b.rect(
                        fr[0],
                        fr[1],
                        fr[2],
                        fr[3],
                        if selected { [0.95, 0.85, 0.45, 0.98] } else { [0.68, 0.72, 0.80, 0.95] },
                    );
                    b.rect_outline(tr[0], tr[1], tr[2], tr[3], 1.0, [0.45, 0.48, 0.55, 0.75]);
                    if !item.value_text.is_empty() {
                        let vt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &item.value_text, f0_sm, vp.vw(40.0));
                        draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, right_edge, ry + 4.0, &vt, f0_sm, txt_col, true);
                    }
                }
                RetailMenuItemKind::Toggle { on } => {
                    let val = if !item.value_text.is_empty() {
                        item.value_text.as_str()
                    } else if on {
                        "ON"
                    } else {
                        "OFF"
                    };
                    let col = if on {
                        [0.45, 0.95, 0.55, 1.0]
                    } else {
                        [0.72, 0.74, 0.80, 0.92]
                    };
                    draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, right_edge, ry + 4.0, val, f0_sm, col, true);
                }
                RetailMenuItemKind::ListCycle => {
                    if !item.value_text.is_empty() {
                        let vt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &item.value_text, f0_sm, vp.vw(94.0));
                        let decorated = if selected { format!("< {vt} >") } else { vt };
                        draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, right_edge, ry + 4.0, &decorated, f0_sm, [1.0, 0.90, 0.56, 1.0], true);
                    }
                }
                _ => {
                    if let Some((badge_txt, tone)) = &item.badge {
                        let bc = tone_color(*tone);
                        let bt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, badge_txt, f0_sm * 0.92, vp.vw(54.0));
                        draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, right_edge, ry + 4.0, &bt, f0_sm * 0.92, bc, true);
                    } else if !item.value_text.is_empty() {
                        let vt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &item.value_text, f0_sm, vp.vw(94.0));
                        draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, right_edge, ry + 4.0, &vt, f0_sm, [0.85, 0.88, 0.95, 0.95], true);
                    }
                }
            }
        }
    }

    // 6. Right-Hand Retail Visual Panel (Stage Screenshot + 3D Map / Car Stats / Info Card / Table / Credits).
    if let (Some(panel), Some(rrect)) = (&view.right_panel, geom.right_rect) {
        draw_retail_right_panel(b, &vp, panel, rrect, view, map3d_yaw_rad);
    }

    // 7. Status Toast (above footer bar).
    if let Some(msg) = &view.status_message {
        let tr = vp.rect(42.0, 424.0, 556.0, 18.0);
        b.rect(tr[0], tr[1], tr[2], tr[3], [crimson[0] * 0.55, crimson[1] * 0.45, crimson[2] * 0.45, 0.92]);
        let trunc = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, msg, f0_sm, vp.vw(544.0));
        draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, 48.0, 428.0, &trunc, f0_sm, [1.0, 0.93, 0.65, 1.0], true);
    }

    // 8. Retail Footer Help Bar (`0x005af860`: start `(55.0, 452.0)`, `10.0` horizontal gap, PC keycaps).
    {
        let fr = vp.rect(0.0, 446.0, 640.0, 34.0);
        b.rect(fr[0], fr[1], fr[2], fr[3], [0.02, 0.025, 0.035, 0.82]);
        let mut cx = 55.0;
        for (keycap_opt, label) in &view.footer_prompts {
            if cx > 575.0 {
                break;
            }
            if let Some(kid) = *keycap_opt
                && draw_sprite_fit(b, &vp, kid, cx, 450.0, 18.0, 16.0, text_white)
            {
                cx += 20.0;
            }
            let trunc = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, label, f0_sm, vp.vw((590.0 - cx).max(20.0)));
            draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, cx, 453.0, &trunc, f0_sm, text_white, true);
            let w_v = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &trunc, f0_sm) / vp.sx.max(1e-6);
            cx += w_v + 12.0;
        }
    }

    // 9. Modal `CMessageBoxDaemon` Overlay (`0x00589bc0`: full-screen `0.5` scrim, `(73,164)` blue title,
    //    buttons `x=73, y=190 + i*20`, crimson divider + warning icon `0x4df`).
    if let Some(modal) = &view.modal {
        b.rect(0.0, 0.0, sw, sh, scrim_col);
        let box_h = 116.0 + (modal.body_lines.len() as f32 * 14.0).min(84.0) + modal.buttons.len() as f32 * 22.0;
        draw_feathered_panel(
            b,
            &vp,
            52.0,
            148.0,
            536.0,
            box_h.min(260.0),
            [0.05, 0.055, 0.07, 0.96],
            0.60,
        );
        let top_rule = vp.rect(52.0, 148.0, 536.0, 3.0);
        b.rect(top_rule[0], top_rule[1], top_rule[2], top_rule[3], crimson);

        draw_vtext(
            b,
            &vp,
            RetailBitmapFont::LargeFont1,
            73.0,
            164.0,
            &modal.title,
            f1_hdr * 0.92,
            heading_blue,
            true,
        );

        let btn_y0 = 192.0;
        let mut max_btn_w = 122.0f32;
        for btxt in &modal.buttons {
            let bw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, btxt, f0) / vp.sx.max(1e-6);
            max_btn_w = max_btn_w.max(bw + 24.0);
        }
        let div_x = (max_btn_w + 78.0).clamp(200.0, 310.0);
        draw_crimson_divider(b, &vp, div_x, 164.0, 100.0, crimson);
        let icon_id = modal.icon_sprite.unwrap_or(menu_sprites::ICON_WARNING);
        let _ = draw_sprite_fit(b, &vp, icon_id, div_x + 12.0, 164.0, 32.0, 32.0, text_white);

        // Right-side explanation lines beside the crimson divider.
        let body_x = div_x + 50.0;
        let body_w = (576.0 - body_x).max(60.0);
        for (li, line) in modal.body_lines.iter().take(6).enumerate() {
            let lt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, line, f0_sm, vp.vw(body_w));
            draw_vtext(
                b,
                &vp,
                RetailBitmapFont::SmallFont0,
                body_x,
                168.0 + li as f32 * 15.0,
                &lt,
                f0_sm,
                [0.90, 0.92, 0.96, 0.96],
                true,
            );
        }

        // Modal buttons (`x = 73`, `y = 192 + i * 20`).
        for (bi, btxt) in modal.buttons.iter().enumerate() {
            let by = btn_y0 + bi as f32 * 20.0;
            let sel = bi == modal.selected_btn;
            let hov = modal.hovered_btn == Some(bi);
            let br = vp.rect(69.0, by - 2.0, (div_x - 75.0).max(80.0), 19.0);
            if sel {
                b.rect(br[0], br[1], br[2], br[3], crimson);
            } else if hov {
                b.rect(br[0], br[1], br[2], br[3], [0.28, 0.30, 0.38, 0.85]);
            }
            draw_vtext(
                b,
                &vp,
                RetailBitmapFont::SmallFont0,
                73.0,
                by + 2.0,
                btxt,
                f0,
                text_white,
                true,
            );
        }
    }

    // 10. Retail `COnScreenKeyboard` Overlay (`0x0057ce90`: heading `(65,50)`, divider `(295,50)`,
    //     icon `0x4cf` at `(307,50)`, 45-key grid + direct ASCII input).
    if let Some(osk) = &view.osk {
        b.rect(0.0, 0.0, sw, sh, scrim_col);
        draw_feathered_panel(b, &vp, 48.0, 38.0, 544.0, 354.0, [0.045, 0.05, 0.065, 0.97], 0.60);
        let top_r = vp.rect(48.0, 38.0, 544.0, 3.0);
        b.rect(top_r[0], top_r[1], top_r[2], top_r[3], crimson);
        draw_vtext(b, &vp, RetailBitmapFont::LargeFont1, 65.0, 50.0, &osk.title, f1_hdr * 0.9, heading_blue, true);
        draw_crimson_divider(b, &vp, 295.0, 50.0, 43.0, crimson);
        let _ = draw_sprite_fit(b, &vp, menu_sprites::ICON_PROFILE, 307.0, 50.0, 36.0, 36.0, text_white);

        // Live text input field.
        let ir = vp.rect(65.0, 102.0, 510.0, 28.0);
        b.rect(ir[0], ir[1], ir[2], ir[3], [0.10, 0.11, 0.14, 0.98]);
        b.rect_outline(ir[0], ir[1], ir[2], ir[3], 1.5, crimson);
        let disp = format!("{}_", osk.input_text);
        draw_vtext(b, &vp, RetailBitmapFont::LargeFont1, 74.0, 109.0, &disp, f1_item, text_white, true);
        let cap_info = format!("{}/{}", osk.input_text.chars().count(), osk.max_len);
        draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, 568.0, 111.0, &cap_info, f0_sm, [0.70, 0.74, 0.82, 0.9], false);

        // 9×5 = 45-key grid (`0x0165fef8`).
        let gx0 = 65.0;
        let gy0 = 148.0;
        let cell_w = 54.0;
        let cell_h = 34.0;
        let gap = 3.0;
        for (ki, klabel) in OSK_KEYS.iter().enumerate() {
            let col = ki % OSK_COLS;
            let row = ki / OSK_COLS;
            let kx = gx0 + col as f32 * (cell_w + gap);
            let ky = gy0 + row as f32 * (cell_h + gap);
            let sel = ki == osk.selected_key;
            let hov = osk.hovered_key == Some(ki);
            let kr = vp.rect(kx, ky, cell_w, cell_h);
            let bg = if sel {
                crimson
            } else if hov {
                [0.30, 0.32, 0.40, 0.95]
            } else if (row + col).is_multiple_of(2) {
                cell_lit
            } else {
                cell_unlit
            };
            b.rect(kr[0], kr[1], kr[2], kr[3], bg);
            let lw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, klabel, f0);
            b.bitmap_text(
                RetailBitmapFont::SmallFont0,
                kr[0] + (kr[2] - lw) * 0.5,
                kr[1] + (kr[3] - vp.vh(10.0)) * 0.5,
                klabel,
                f0,
                text_white,
            );
        }
        draw_vtext(
            b,
            &vp,
            RetailBitmapFont::SmallFont0,
            65.0,
            344.0,
            "TYPE DIRECTLY ON KEYBOARD OR SELECT GRID  |  ENTER: CONFIRM  |  ESC: CANCEL",
            f0_sm * 0.92,
            [0.78, 0.82, 0.90, 0.92],
            true,
        );
    }
}

fn draw_retail_right_panel(
    b: &mut HudBatch<'_>,
    vp: &RetailMenuViewport,
    panel: &RetailRightPanel,
    [rx, ry, rw, rh]: [f32; 4],
    view: &RetailFrontendView,
    map3d_yaw_rad: f32,
) {
    let heading_blue = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(view.palette.menu_heading));
    let text_white = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(view.palette.menu_text));
    let cell_lit = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(view.palette.menu_cell_lit));
    let cell_unlit = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(view.palette.menu_cell_unlit));
    let crimson = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(view.palette.menu_selection));
    let f0 = vp.font0_scale();
    let f0_sm = vp.font0_small_scale();
    let f1 = vp.font1_item_scale();

    match panel {
        RetailRightPanel::StagePreview {
            title,
            icon_sprite,
            screenshot_sprite,
            map_preview,
            stats,
            description,
        } => {
            let mut tx = rx;
            if let Some(icon) = *icon_sprite
                && draw_sprite_fit(b, vp, icon, rx, ry, 20.0, 20.0, text_white)
            {
                tx += 24.0;
            }
            let t_trunc = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, title, f0, vp.vw(rw - (tx - rx)));
            draw_vtext(b, vp, RetailBitmapFont::SmallFont0, tx, ry + 4.0, &t_trunc, f0, heading_blue, true);

            let mut cy = ry + 22.0;
            // 1. Classic stage screenshot (`CScreenshotUI` `0x520..=0x538`, 384×184.5 -> 2.08:1 aspect).
            if let Some(shot_id) = *screenshot_sprite {
                let sh_h = 114.0;
                let sr = vp.rect(rx, cy, rw, sh_h);
                b.rect(sr[0], sr[1], sr[2], sr[3], [0.02, 0.02, 0.03, 0.92]);
                if draw_sprite_fit(b, vp, shot_id, rx + 2.0, cy + 2.0, rw - 4.0, sh_h - 4.0, [1.0, 1.0, 1.0, 1.0]) {
                    b.rect_outline(sr[0], sr[1], sr[2], sr[3], 1.0, [crimson[0], crimson[1], crimson[2], 0.72]);
                    cy += sh_h + 6.0;
                }
            }

            // 2. Rotating 3D `CPC_MenuMap3D` ribbon (`Misc/maps.rmb`) or 2D `.dls` fallback for BTB stages.
            if let Some(preview) = map_preview {
                let map_h = if screenshot_sprite.is_some() { 104.0 } else { 158.0 };
                let mr = vp.rect(rx, cy, rw, map_h);
                b.rect(mr[0], mr[1], mr[2], mr[3], [0.03, 0.04, 0.06, 0.88]);
                b.rect_outline(mr[0], mr[1], mr[2], mr[3], 1.0, [heading_blue[0], heading_blue[1], heading_blue[2], 0.45]);
                let pad_px = (6.0 * vp.sy).max(3.0);
                if let Some(m3d) = preview.map_3d.as_ref() {
                    let _ = draw_menumap3d_ribbon(b, m3d, mr, pad_px, vp.sy, map3d_yaw_rad);
                } else {
                    draw_compact_2d_stage_map(b, preview, mr, pad_px, crimson);
                }
                cy += map_h + 6.0;
            }

            // 3. Stage stats (`0x005b6ce0`: Font 0, row step `16.0`, value right-aligned).
            for (i, line) in stats.iter().enumerate() {
                if cy + 14.0 > ry + rh {
                    break;
                }
                let bg = if i % 2 == 0 { cell_lit } else { cell_unlit };
                let rr = vp.rect(rx, cy, rw, 15.0);
                b.rect(rr[0], rr[1], rr[2], rr[3], [bg[0], bg[1], bg[2], 0.62]);
                let lt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &line.left, f0_sm, vp.vw(rw * 0.52));
                let rt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &line.right, f0_sm, vp.vw(rw * 0.46));
                draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 4.0, cy + 3.0, &lt, f0_sm, [0.80, 0.84, 0.92, 0.96], false);
                draw_vtext_right(b, vp, RetailBitmapFont::SmallFont0, rx + rw - 4.0, cy + 3.0, &rt, f0_sm, tone_color(line.tone), true);
                cy += 16.0;
            }
            if let Some(desc) = description
                && cy + 12.0 <= ry + rh
            {
                let dt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, desc, f0_sm * 0.92, vp.vw(rw - 4.0));
                draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 2.0, cy + 2.0, &dt, f0_sm * 0.92, [0.76, 0.80, 0.88, 0.90], false);
            }
        }
        RetailRightPanel::CarStats {
            title,
            icon_sprite,
            badge_sprite,
            team_logo,
            surface_label,
            stats,
        } => {
            let mut tx = rx;
            if let Some(icon) = *icon_sprite
                && draw_sprite_fit(b, vp, icon, rx, ry, 20.0, 20.0, text_white)
            {
                tx += 24.0;
            }
            if let Some(badge) = *badge_sprite
                && draw_sprite_fit(b, vp, badge, rx + rw - 24.0, ry, 22.0, 22.0, [1.0, 1.0, 1.0, 1.0])
            {}
            let t_trunc = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, title, f0, vp.vw(rw - (tx - rx) - 26.0));
            draw_vtext(b, vp, RetailBitmapFont::SmallFont0, tx, ry + 4.0, &t_trunc, f0, heading_blue, true);

            let mut cy = ry + 26.0;
            if let Some(logo) = *team_logo
                && draw_sprite_fit(b, vp, logo, rx + 12.0, cy, rw - 24.0, 74.0, [1.0, 1.0, 1.0, 0.95])
            {
                cy += 80.0;
            }
            if let Some(surf) = surface_label {
                draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 4.0, cy, surf, f0_sm, [1.0, 0.88, 0.45, 0.98], true);
                cy += 16.0;
            }
            for (i, line) in stats.iter().enumerate() {
                if cy + 16.0 > ry + rh {
                    break;
                }
                let bg = if i % 2 == 0 { cell_lit } else { cell_unlit };
                let rr = vp.rect(rx, cy, rw, 16.5);
                b.rect(rr[0], rr[1], rr[2], rr[3], [bg[0], bg[1], bg[2], 0.65]);
                let lt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &line.left, f0_sm, vp.vw(rw * 0.48));
                let rt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &line.right, f0_sm, vp.vw(rw * 0.50));
                draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 4.0, cy + 3.5, &lt, f0_sm, [0.80, 0.84, 0.92, 0.96], false);
                draw_vtext_right(b, vp, RetailBitmapFont::SmallFont0, rx + rw - 4.0, cy + 3.5, &rt, f0_sm, tone_color(line.tone), true);
                cy += 18.0;
            }
        }
        RetailRightPanel::InfoCard {
            title,
            icon_sprite,
            rows,
            description,
            gauge,
            feature_sprite,
        } => {
            let mut tx = rx;
            if let Some(icon) = *icon_sprite
                && draw_sprite_fit(b, vp, icon, rx, ry, 20.0, 20.0, text_white)
            {
                tx += 24.0;
            }
            let t_trunc = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, title, f0, vp.vw(rw - (tx - rx)));
            draw_vtext(b, vp, RetailBitmapFont::SmallFont0, tx, ry + 4.0, &t_trunc, f0, heading_blue, true);
            let mut cy = ry + 24.0;

            if let Some(fspr) = *feature_sprite
                && draw_sprite_fit(b, vp, fspr, rx + 8.0, cy, rw - 16.0, 80.0, [1.0, 1.0, 1.0, 0.95])
            {
                cy += 86.0;
            }

            if let Some((glbl, gfill, gtone)) = gauge {
                let gt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, glbl, f0_sm, vp.vw(rw));
                draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 2.0, cy, &gt, f0_sm, tone_color(*gtone), true);
                cy += 13.0;
                let tr = vp.rect(rx, cy, rw, 11.0);
                b.rect(tr[0], tr[1], tr[2], tr[3], [0.14, 0.16, 0.20, 0.95]);
                let fr = vp.rect(rx + 1.0, cy + 1.0, ((rw - 2.0) * gfill.clamp(0.0, 1.0)).max(0.0), 9.0);
                b.rect(fr[0], fr[1], fr[2], fr[3], tone_color(*gtone));
                cy += 16.0;
            }

            for (i, line) in rows.iter().enumerate() {
                if cy + 15.0 > ry + rh - 24.0 {
                    break;
                }
                if line.left.is_empty() && line.right.is_empty() {
                    cy += 7.0;
                    continue;
                }
                let bg = if i % 2 == 0 { cell_lit } else { cell_unlit };
                let rr = vp.rect(rx, cy, rw, 15.5);
                b.rect(rr[0], rr[1], rr[2], rr[3], [bg[0], bg[1], bg[2], 0.52]);
                let col = tone_color(line.tone);
                if line.right.is_empty() {
                    let lt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &line.left, f0_sm, vp.vw(rw - 8.0));
                    draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 4.0, cy + 3.0, &lt, f0_sm, col, true);
                } else {
                    let rw_px = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &line.right, f0_sm).min(vp.vw(rw * 0.48));
                    let lw_px = (vp.vw(rw - 12.0) - rw_px).max(vp.vw(40.0));
                    let lt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &line.left, f0_sm, lw_px);
                    let rt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &line.right, f0_sm, rw_px + 2.0);
                    draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 4.0, cy + 3.0, &lt, f0_sm, [0.84, 0.87, 0.93, 0.96], false);
                    draw_vtext_right(b, vp, RetailBitmapFont::SmallFont0, rx + rw - 4.0, cy + 3.0, &rt, f0_sm, col, true);
                }
                cy += 16.5;
            }

            if let Some(desc) = description
                && cy + 12.0 <= ry + rh
            {
                let dt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, desc, f0_sm * 0.92, vp.vw(rw - 4.0));
                draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 2.0, cy + 4.0, &dt, f0_sm * 0.92, [0.76, 0.80, 0.88, 0.92], false);
            }
        }
        RetailRightPanel::Table {
            title,
            icon_sprite,
            columns,
            rows,
            selected_row,
            footer,
        } => {
            let mut tx = rx;
            if let Some(icon) = *icon_sprite
                && draw_sprite_fit(b, vp, icon, rx, ry, 20.0, 20.0, text_white)
            {
                tx += 24.0;
            }
            let t_trunc = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, title, f0, vp.vw(rw - (tx - rx)));
            draw_vtext(b, vp, RetailBitmapFont::SmallFont0, tx, ry + 4.0, &t_trunc, f0, heading_blue, true);

            let mut cy = ry + 24.0;
            let ncols = columns.len().max(1);
            let col_w = rw / ncols as f32;
            if !columns.is_empty() {
                let hr = vp.rect(rx, cy, rw, 16.0);
                b.rect(hr[0], hr[1], hr[2], hr[3], [heading_blue[0] * 0.40, heading_blue[1] * 0.40, heading_blue[2] * 0.55, 0.85]);
                for (ci, col_hdr) in columns.iter().enumerate() {
                    let ct = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, col_hdr, f0_sm, vp.vw(col_w - 6.0));
                    draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + ci as f32 * col_w + 3.0, cy + 3.0, &ct, f0_sm, text_white, true);
                }
                cy += 17.5;
            }
            for (ri, (cells, tone)) in rows.iter().enumerate() {
                if cy + 15.0 > ry + rh - 18.0 {
                    break;
                }
                let is_sel = *selected_row == Some(ri);
                let bg = if is_sel {
                    crimson
                } else if ri % 2 == 0 {
                    cell_lit
                } else {
                    cell_unlit
                };
                let rr = vp.rect(rx, cy, rw, 15.5);
                b.rect(rr[0], rr[1], rr[2], rr[3], [bg[0], bg[1], bg[2], if is_sel { 0.92 } else { 0.65 }]);
                let tc = if is_sel { text_white } else { tone_color(*tone) };
                for (ci, cell) in cells.iter().take(ncols).enumerate() {
                    let ct = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, cell, f0_sm, vp.vw(col_w - 6.0));
                    draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + ci as f32 * col_w + 3.0, cy + 3.0, &ct, f0_sm, tc, true);
                }
                cy += 16.5;
            }
            if let Some(ft) = footer {
                let f_trunc = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, ft, f0_sm * 0.92, vp.vw(rw));
                draw_vtext(b, vp, RetailBitmapFont::SmallFont0, rx + 2.0, ry + rh - 14.0, &f_trunc, f0_sm * 0.92, [0.80, 0.84, 0.92, 0.92], false);
            }
        }
        RetailRightPanel::Credits {
            page_idx,
            total_pages,
            paused,
            lines,
        } => {
            let hdr = format!(
                "PAGE {} / {}{}",
                page_idx + 1,
                (*total_pages).max(1),
                if *paused { "  [PAUSED]" } else { "" }
            );
            draw_vtext_right(b, vp, RetailBitmapFont::SmallFont0, rx + rw, ry, &hdr, f0_sm, [0.82, 0.86, 0.94, 0.94], true);
            let mut cy = ry + 20.0;
            for (text, style) in lines {
                if cy + 16.0 > ry + rh {
                    break;
                }
                let (font, sc, col) = match *style {
                    1 => (RetailBitmapFont::LargeFont1, f1, heading_blue),
                    2 => (RetailBitmapFont::SmallFont0, f0, [1.0, 0.86, 0.45, 1.0]),
                    3 => (RetailBitmapFont::SmallFont0, f0, crimson),
                    4 => (RetailBitmapFont::SmallFont0, f0_sm, [0.70, 0.74, 0.82, 0.92]),
                    _ => (RetailBitmapFont::SmallFont0, f0, text_white),
                };
                let lt = b.truncate_bitmap_text(font, text, sc, vp.vw(rw - 16.0));
                let lw = b.bitmap_text_width(font, &lt, sc);
                let cx_px = vp.vx(rx) + (vp.vw(rw) - lw) * 0.5;
                let cy_px = vp.vy(cy);
                b.bitmap_text(font, cx_px + 1.5 * vp.sx, cy_px + 1.5 * vp.sy, &lt, sc, [0.0, 0.0, 0.0, 0.5]);
                b.bitmap_text(font, cx_px, cy_px, &lt, sc, col);
                cy += if *style == 1 { 22.0 } else { 17.5 };
            }
        }
    }
}

/// Compact 2D stage polyline preview inside a retail StagePreview box for BTB/RSF stages
/// that do not ship a stock `Misc/maps.rmb` `MenuMap3D` ribbon.
fn draw_compact_2d_stage_map(
    b: &mut HudBatch<'_>,
    preview: &StageMinimapPreview,
    rect: [f32; 4],
    pad: f32,
    accent: [f32; 4],
) {
    if preview.points_2d.len() < 2 {
        return;
    }
    let ix = rect[0] + pad;
    let iy = rect[1] + pad;
    let iw = (rect[2] - pad * 2.0).max(8.0);
    let ih = (rect[3] - pad * 2.0).max(8.0);
    let scale = (iw / preview.extent_norm[0].max(0.05)).min(ih / preview.extent_norm[1].max(0.05));
    let cx = ix + iw * 0.5;
    let cy = iy + ih * 0.5;
    let to_px = |p: [f32; 2]| [cx + p[0] * scale, cy + p[1] * scale];
    for (i, w) in preview.points_2d.windows(2).enumerate() {
        let sev = preview.segment_severity.get(i).copied().unwrap_or(0);
        let col = match sev {
            2 => [0.95, 0.30, 0.24, 0.96],
            1 => [0.98, 0.78, 0.26, 0.96],
            _ => [0.88, 0.92, 0.98, 0.94],
        };
        b.line_aa(to_px(w[0]), to_px(w[1]), 2.0, col);
    }
    let p0 = to_px(preview.points_2d[0]);
    let p1 = to_px(*preview.points_2d.last().unwrap_or(&preview.points_2d[0]));
    b.rect(p0[0] - 3.5, p0[1] - 3.5, 7.0, 7.0, [0.22, 0.90, 0.40, 1.0]);
    b.rect(p1[0] - 3.5, p1[1] - 3.5, 7.0, 7.0, accent);
}

/// Exact mouse hit-testing matching [`draw_retail_frontend`] 1:1 across all resolutions and
/// `[NGP] centerMenu` states.
#[must_use]
pub fn retail_menu_hit_test(
    viewport: (u32, u32),
    cursor_px: (f32, f32),
    view: &RetailFrontendView,
) -> RetailMenuHit {
    let vp = RetailMenuViewport::compute(
        viewport.0.max(1) as f32,
        viewport.1.max(1) as f32,
        view.center_menu_4_3,
    );
    let Some((vx, vy)) = vp.px_to_virtual(cursor_px.0, cursor_px.1) else {
        return RetailMenuHit::None;
    };

    // 1. On-Screen Keyboard captures all clicks when open.
    if view.osk.is_some() {
        let gx0 = 65.0;
        let gy0 = 148.0;
        let cell_w = 54.0;
        let cell_h = 34.0;
        let gap = 3.0;
        for ki in 0..OSK_KEYS.len() {
            let col = ki % OSK_COLS;
            let row = ki / OSK_COLS;
            let kx = gx0 + col as f32 * (cell_w + gap);
            let ky = gy0 + row as f32 * (cell_h + gap);
            if vx >= kx && vx <= kx + cell_w && vy >= ky && vy <= ky + cell_h {
                return RetailMenuHit::OskKey(ki);
            }
        }
        return RetailMenuHit::None;
    }

    // 2. Modal dialog captures all clicks when open.
    if let Some(modal) = &view.modal {
        let btn_y0 = 192.0;
        for bi in 0..modal.buttons.len() {
            let by = btn_y0 + bi as f32 * 20.0;
            if (69.0..=280.0).contains(&vx) && vy >= by - 2.0 && vy <= by + 17.0 {
                return RetailMenuHit::ModalButton(bi);
            }
        }
        return RetailMenuHit::None;
    }

    let geom = compute_list_geometry(view);

    // 3. Sub-tabs strip.
    if let Some([tx, ty, tw, th]) = geom.subtab_rect
        && !view.sub_tabs.is_empty()
        && vy >= ty
        && vy <= ty + th
        && vx >= tx
        && vx <= tx + tw
    {
        let n = view.sub_tabs.len();
        let gap = 3.0;
        let tab_w = ((tw - gap * (n.saturating_sub(1) as f32)) / n as f32).max(20.0);
        for i in 0..n {
            let x = tx + i as f32 * (tab_w + gap);
            if vx >= x && vx <= x + tab_w {
                return RetailMenuHit::SubTab(i);
            }
        }
    }

    // 4. List items, sliders, and scroll arrows.
    if view.layout_kind != RetailPageLayoutKind::CreditsPage {
        let max_vis = view.max_visible_rows.max(1);
        let start = view.scroll_offset.min(view.items.len());
        let end = (start + max_vis).min(view.items.len());

        if start > 0
            && vx >= geom.list_x
            && vx <= geom.list_x + geom.list_w
            && vy >= geom.list_y - 14.0
            && vy < geom.list_y - 1.0
        {
            return RetailMenuHit::ScrollUp;
        }
        let bottom_y = geom.list_y + max_vis as f32 * geom.pitch;
        if end < view.items.len()
            && vx >= geom.list_x
            && vx <= geom.list_x + geom.list_w
            && vy >= bottom_y
            && vy <= bottom_y + 14.0
        {
            return RetailMenuHit::ScrollDown;
        }

        for (slot, idx) in (start..end).enumerate() {
            let item = &view.items[idx];
            if !item.is_selectable() {
                continue;
            }
            let ry = geom.list_y + slot as f32 * geom.pitch;
            if vx >= geom.cursor_x
                && vx <= geom.cursor_x + geom.cursor_w
                && vy >= ry - 2.0
                && vy <= ry + geom.row_h
            {
                if matches!(item.kind, RetailMenuItemKind::Slider { .. }) {
                    let right_edge = geom.list_x + geom.list_w - 4.0;
                    let bar_w = 56.0;
                    let bar_x = right_edge - bar_w - 42.0;
                    if vx >= bar_x && vx <= bar_x + bar_w {
                        let frac = ((vx - bar_x) / bar_w).clamp(0.0, 1.0);
                        return RetailMenuHit::Slider(idx, frac);
                    }
                }
                return RetailMenuHit::Item(idx);
            }
        }
    }

    // 5. Footer back prompt area (clickable Escape/Back convenience on right half of footer).
    if (446.0..=480.0).contains(&vy) && (420.0..=620.0).contains(&vx) {
        return RetailMenuHit::BackPrompt;
    }

    RetailMenuHit::None
}

/// Renders the authentic retail Warthog `CGameMenuDaemon` Pause Menu (`rbr_sse_non4gb:0x0056ae00`,
/// `0x00541d60`: `0.5` black scrim, heading `(55, 49)` blue + icon `0x4d1`, items at `(55, 236)`
/// pitch `21.0`, crimson cursor `y - 2.0`, optional Pause Options subpage panel `GM[5..12,55,56]`).
pub(crate) fn draw_retail_pause_overlay(
    b: &mut HudBatch<'_>,
    pause: &PauseMenuOverlay,
    locale: &UiLocaleLabels,
    sw: f32,
    sh: f32,
) {
    let vp = RetailMenuViewport::compute(sw, sh, pause.center_menu_4_3);
    let palette = RetailMenuColors::retail_default();
    let crimson = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(palette.menu_selection));
    let heading_blue = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(palette.menu_heading));
    let text_white = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(palette.menu_text));
    let scrim = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(palette.menu_ingame));
    let cell_lit = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(palette.menu_cell_lit));
    let cell_unlit = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(palette.menu_cell_unlit));
    let f1_hdr = vp.font1_heading_scale();
    let f0 = vp.font0_scale();
    let f0_sm = vp.font0_small_scale();

    // Full-screen retail `MenuIngame` scrim (`alpha = 0.5`).
    b.rect(0.0, 0.0, sw, sh, scrim);

    // Left pause column panel (`Preset 18` / `CGameMenuDaemon` style).
    let panel_w = if pause.options_panel.is_some() { 564.0 } else { 310.0 };
    draw_feathered_panel(b, &vp, 38.0, 36.0, panel_w, 398.0, srgb(22, 24, 30, 0.90), 0.52);
    let top_rule = vp.rect(38.0, 36.0, panel_w, 3.0);
    b.rect(top_rule[0], top_rule[1], top_rule[2], top_rule[3], crimson);

    // Heading at `(55, 49)` + active subpage icon or `0x4d1` (`CGameMenuDaemon` `0x0056eb40`).
    let mut hx = 55.0;
    let icon_id = pause
        .options_panel
        .as_ref()
        .and_then(|p| p.icon_sprite)
        .unwrap_or(menu_sprites::ICON_OPTIONS);
    if draw_sprite_fit(b, &vp, icon_id, 52.0, 46.0, 30.0, 30.0, text_white) {
        hx = 90.0;
    }
    let header_txt = pause
        .options_panel
        .as_ref()
        .map_or(locale.pause_header.as_str(), |p| p.title.as_str());
    draw_vtext(b, &vp, RetailBitmapFont::LargeFont1, hx, 52.0, header_txt, f1_hdr, heading_blue, true);

    let sub_raw = format!("{}  |  {}", pause.stage_name, pause.subtitle);
    let sub_trunc = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &sub_raw, f0_sm, vp.vw(panel_w - 34.0));
    draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, 55.0, 86.0, &sub_trunc, f0_sm, [0.92, 0.88, 0.70, 0.96], true);

    let div_h = vp.rect(55.0, 104.0, panel_w - 34.0, 1.5);
    b.rect(div_h[0], div_h[1], div_h[2], div_h[3], [heading_blue[0], heading_blue[1], heading_blue[2], 0.45]);

    if let Some(opt) = &pause.options_panel {
        // Active in-game Pause Options subpage (`GM[5..12, 55, 56]`).
        let list_x = 55.0;
        let list_y = 120.0;
        let list_w = 528.0;
        let pitch = 21.0;
        for (idx, item) in opt.items.iter().take(13).enumerate() {
            let ry = list_y + idx as f32 * pitch;
            let sel = idx == opt.selected_idx;
            let hov = opt.hovered_idx == Some(idx);
            let rr = vp.rect(list_x - 4.0, ry - 2.0, list_w + 8.0, 20.0);
            if sel {
                b.rect(rr[0], rr[1], rr[2], rr[3], crimson);
            } else if hov {
                b.rect(rr[0], rr[1], rr[2], rr[3], [0.28, 0.30, 0.38, 0.78]);
            } else {
                let bg = if idx % 2 == 0 { cell_lit } else { cell_unlit };
                b.rect(rr[0], rr[1], rr[2], rr[3], [bg[0], bg[1], bg[2], 0.45]);
            }
            let lbl = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &item.label, f0, vp.vw(320.0));
            draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, list_x + 2.0, ry + 3.0, &lbl, f0, text_white, true);
            match item.kind {
                RetailMenuItemKind::Slider { fill_01 } => {
                    let bx = list_x + list_w - 130.0;
                    let tr = vp.rect(bx, ry + 3.0, 74.0, 12.0);
                    b.rect(tr[0], tr[1], tr[2], tr[3], [0.24, 0.25, 0.28, 0.95]);
                    let fr = vp.rect(bx + 1.0, ry + 4.0, (72.0 * fill_01.clamp(0.0, 1.0)).max(0.0), 10.0);
                    b.rect(fr[0], fr[1], fr[2], fr[3], [0.95, 0.85, 0.45, 0.98]);
                    draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, list_x + list_w - 2.0, ry + 3.0, &item.value_text, f0_sm, text_white, true);
                }
                _ if !item.value_text.is_empty() => {
                    draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, list_x + list_w - 2.0, ry + 3.0, &item.value_text, f0_sm, [1.0, 0.90, 0.56, 1.0], true);
                }
                _ => {}
            }
        }
    } else {
        // Authentic `CGameMenuDaemon` Pause item list starting at `(55, 236)` (`0x0056ae00`), pitch `21.0`.
        // Shifts up slightly if more than 8 items so all rows fit above footer `y = 446`.
        let list_y = if pause.items.len() > 8 {
            (416.0 - pause.items.len() as f32 * 21.0).max(120.0)
        } else {
            236.0
        };
        let pitch = 21.0;
        draw_crimson_divider(b, &vp, 48.0, list_y - 2.0, pause.items.len().max(1) as f32 * pitch + 2.0, crimson);
        for (idx, item) in pause.items.iter().enumerate() {
            let ry = list_y + idx as f32 * pitch;
            let sel = idx == pause.selected;
            let hov = pause.hovered == Some(idx);
            let rr = vp.rect(52.0, ry - 2.0, 282.0, 20.5);
            if sel {
                b.rect(rr[0], rr[1], rr[2], rr[3], crimson);
            } else if hov {
                b.rect(rr[0], rr[1], rr[2], rr[3], [0.28, 0.30, 0.38, 0.72]);
            }
            let it = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, item, f0, vp.vw(272.0));
            draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, 58.0, ry + 3.0, &it, f0, text_white, true);
        }
    }

    // Footer bar (`y = 452`).
    let fr = vp.rect(0.0, 446.0, 640.0, 34.0);
    b.rect(fr[0], fr[1], fr[2], fr[3], [0.02, 0.025, 0.035, 0.85]);
    let hint = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &locale.pause_hint, f0_sm, vp.vw(540.0));
    draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, 55.0, 453.0, &hint, f0_sm, text_white, true);
}

/// Exact mouse hit-test matching [`draw_retail_pause_overlay`].
#[must_use]
pub fn retail_pause_hit_test(
    viewport: (u32, u32),
    cursor_px: (f32, f32),
    pause: &PauseMenuOverlay,
) -> Option<usize> {
    let vp = RetailMenuViewport::compute(
        viewport.0.max(1) as f32,
        viewport.1.max(1) as f32,
        pause.center_menu_4_3,
    );
    let (vx, vy) = vp.px_to_virtual(cursor_px.0, cursor_px.1)?;
    if let Some(opt) = &pause.options_panel {
        let list_x = 55.0;
        let list_y = 120.0;
        let list_w = 528.0;
        let pitch = 21.0;
        for idx in 0..opt.items.len().min(13) {
            let ry = list_y + idx as f32 * pitch;
            if vx >= list_x - 4.0 && vx <= list_x + list_w + 4.0 && vy >= ry - 2.0 && vy <= ry + 18.0 {
                return Some(idx);
            }
        }
        return None;
    }
    let list_y = if pause.items.len() > 8 {
        (416.0 - pause.items.len() as f32 * 21.0).max(120.0)
    } else {
        236.0
    };
    let pitch = 21.0;
    for idx in 0..pause.items.len() {
        let ry = list_y + idx as f32 * pitch;
        if (52.0..=334.0).contains(&vx) && vy >= ry - 2.0 && vy <= ry + 18.5 {
            return Some(idx);
        }
    }
    None
}

/// Renders the authentic retail Warthog `CQRResultBaseUI` / `CResultsUI` Post-Stage Results overlay
/// (`rbr_sse_non4gb:0x005c4aa0..0x005bb7b0`) in `640×480` virtual space with crimson divider `(73,49)`,
/// checkered results icon `0x4ca`, alternating `#2F2F2F`/`#2A2A2A` rows, and `y = 452` footer.
pub(crate) fn draw_retail_stage_results_overlay(
    b: &mut HudBatch<'_>,
    res: &PostStageResultsOverlay,
    locale: &UiLocaleLabels,
    sw: f32,
    sh: f32,
    center_menu_4_3: bool,
) {
    let vp = RetailMenuViewport::compute(sw, sh, center_menu_4_3);
    let palette = RetailMenuColors::retail_default();
    let crimson = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(palette.menu_selection));
    let heading_blue = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(palette.menu_heading));
    let text_white = srgb_rgba_to_linear(RetailMenuColors::to_sprite_srgb(palette.menu_text));
    let scrim = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(palette.menu_ingame));
    let cell_lit = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(palette.menu_cell_lit));
    let cell_unlit = srgb_rgba_to_linear(RetailMenuColors::to_rect_srgb(palette.menu_cell_unlit));
    let f1_hdr = vp.font1_heading_scale();
    let f0 = vp.font0_scale();
    let f0_sm = vp.font0_small_scale();

    b.rect(0.0, 0.0, sw, sh, scrim);
    draw_feathered_panel(b, &vp, 28.0, 34.0, 584.0, 404.0, srgb(22, 24, 30, 0.92), 0.56);
    let top_rule = vp.rect(28.0, 34.0, 584.0, 3.0);
    b.rect(top_rule[0], top_rule[1], top_rule[2], top_rule[3], crimson);

    // Retail `CQRResultBaseUI` crimson vertical bar + checkered results icon `0x4ca` (`0x005c4aa0`).
    draw_crimson_divider(b, &vp, 46.0, 46.0, 32.0, crimson);
    let mut tx = 56.0;
    if draw_sprite_fit(b, &vp, menu_sprites::ICON_RESULTS, 56.0, 45.0, 32.0, 32.0, text_white) {
        tx = 94.0;
    }
    let title_t = b.truncate_bitmap_text(RetailBitmapFont::LargeFont1, &res.title, f1_hdr, vp.vw(310.0));
    draw_vtext(b, &vp, RetailBitmapFont::LargeFont1, tx, 50.0, &title_t, f1_hdr, heading_blue, true);
    let stage_t = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &res.stage_name, f0, vp.vw(185.0));
    draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, 596.0, 54.0, &stage_t, f0, text_white, true);

    let mut top_y = 88.0;
    if !res.mode_badges.is_empty() {
        let mut bx = 46.0;
        for (badge_txt, tone) in &res.mode_badges {
            let accent = tone_color(*tone);
            let bt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, badge_txt, f0_sm, vp.vw(160.0));
            let bw = b.bitmap_text_width(RetailBitmapFont::SmallFont0, &bt, f0_sm) / vp.sx.max(1e-6) + 12.0;
            let br = vp.rect(bx, top_y, bw, 16.0);
            b.rect(br[0], br[1], br[2], br[3], [0.10, 0.12, 0.16, 0.94]);
            b.rect(br[0], br[1], vp.vw(3.0).max(2.0), br[3], accent);
            draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, bx + 6.0, top_y + 3.0, &bt, f0_sm, accent, false);
            bx += bw + 6.0;
        }
        top_y += 22.0;
    }

    // Left column: Retail splits + crimson total-time highlight row (`0x005c4aa0`) + AI bulletins.
    let lx = 46.0;
    let col_w = 266.0;
    let rx = 328.0;
    draw_crimson_divider(b, &vp, 319.0, top_y, 310.0, crimson);
    draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, lx, top_y, &locale.results_splits_header, f0, heading_blue, true);

    let rows = [
        (locale.results_row_labels[0].as_str(), res.split1.as_str(), MenuTone::Accent, false),
        (locale.results_row_labels[1].as_str(), res.split2.as_str(), MenuTone::Accent, false),
        (locale.results_row_labels[2].as_str(), res.raw_time.as_str(), MenuTone::Normal, false),
        (locale.results_row_labels[3].as_str(), res.penalties.as_str(), MenuTone::Warning, false),
        (locale.results_row_labels[4].as_str(), res.total_time.as_str(), MenuTone::Good, true),
        (locale.results_row_labels[5].as_str(), res.max_speed.as_str(), MenuTone::Muted, false),
    ];
    let mut y = top_y + 20.0;
    for (i, (lbl, val, tone, is_total)) in rows.into_iter().enumerate() {
        let rr = vp.rect(lx, y, col_w, 19.0);
        let bg = if is_total {
            crimson
        } else if i % 2 == 0 {
            cell_lit
        } else {
            cell_unlit
        };
        b.rect(rr[0], rr[1], rr[2], rr[3], [bg[0], bg[1], bg[2], if is_total { 0.94 } else { 0.72 }]);
        let lt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, lbl, f0_sm, vp.vw(col_w * 0.55));
        draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, lx + 5.0, y + 4.0, &lt, f0_sm, text_white, is_total);
        draw_vtext_right(
            b,
            &vp,
            RetailBitmapFont::SmallFont0,
            lx + col_w - 5.0,
            y + 4.0,
            val,
            f0,
            if is_total { text_white } else { tone_color(tone) },
            true,
        );
        y += 21.0;
    }

    if !res.bulletins.is_empty() {
        y += 6.0;
        draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, lx, y, &locale.results_bulletins_header, f0_sm, [1.0, 0.78, 0.36, 1.0], true);
        y += 15.0;
        for bline in res.bulletins.iter().take(6) {
            if y + 13.0 > 426.0 {
                break;
            }
            let bt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, bline, f0_sm * 0.90, vp.vw(col_w - 4.0));
            draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, lx + 2.0, y, &bt, f0_sm * 0.90, [0.96, 0.80, 0.56, 0.95], false);
            y += 13.5;
        }
    }

    // Right column: Retail `CResultsUI` alternating table (`0x005bb680`, row h = 19.0).
    draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, rx, top_y, &res.standings_title, f0, heading_blue, true);
    let mut ry = top_y + 20.0;
    for (i, (left_txt, right_txt, tone)) in res.standings_rows.iter().take(14).enumerate() {
        if ry + 18.0 > 428.0 {
            break;
        }
        let rr = vp.rect(rx, ry, col_w, 17.5);
        let bg = if i % 2 == 0 { cell_lit } else { cell_unlit };
        b.rect(rr[0], rr[1], rr[2], rr[3], [bg[0], bg[1], bg[2], 0.68]);
        let col = tone_color(*tone);
        let rw_px = b.bitmap_text_width(RetailBitmapFont::SmallFont0, right_txt, f0_sm);
        let lt = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, left_txt, f0_sm, (vp.vw(col_w - 14.0) - rw_px).max(vp.vw(40.0)));
        draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, rx + 4.0, ry + 3.5, &lt, f0_sm, col, true);
        draw_vtext_right(b, &vp, RetailBitmapFont::SmallFont0, rx + col_w - 4.0, ry + 3.5, right_txt, f0_sm, col, false);
        ry += 19.0;
    }

    // Footer bar (`y = 452`).
    let fr = vp.rect(0.0, 446.0, 640.0, 34.0);
    b.rect(fr[0], fr[1], fr[2], fr[3], [0.02, 0.025, 0.035, 0.86]);
    let ft = b.truncate_bitmap_text(RetailBitmapFont::SmallFont0, &res.footer_hint, f0_sm, vp.vw(540.0));
    draw_vtext(b, &vp, RetailBitmapFont::SmallFont0, 55.0, 453.0, &ft, f0_sm, text_white, true);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_main_menu() -> RetailFrontendView {
        RetailFrontendView {
            layout_kind: RetailPageLayoutKind::MainMenu,
            backdrop_preset: 0,
            backdrop_wipe_01: 1.0,
            heading: "MAIN MENU".to_string(),
            subheading: Some("PROFILE: MULLIGATAWNY".to_string()),
            breadcrumb: String::new(),
            page_icon: None,
            items: [
                "RALLY SCHOOL",
                "QUICK RALLY",
                "RALLY SEASON",
                "MULTIPLAYER",
                "RICHARD BURNS CHALLENGE",
                "DRIVER PROFILE",
                "OPTIONS",
                "CREDITS",
                "EXIT",
            ]
            .into_iter()
            .map(RetailMenuItem::button)
            .collect(),
            selected_idx: 1,
            hovered_idx: None,
            cursor_slot_anim: 1.0,
            scroll_offset: 0,
            max_visible_rows: 9,
            sub_tabs: Vec::new(),
            active_sub_tab: 0,
            hovered_sub_tab: None,
            right_panel: None,
            modal: None,
            osk: None,
            footer_prompts: vec![
                (Some(menu_sprites::KEYCAP_ARROWS), "NAVIGATE".to_string()),
                (Some(menu_sprites::KEYCAP_SELECT), "SELECT".to_string()),
                (Some(menu_sprites::KEYCAP_BACK), "BACK".to_string()),
            ],
            status_message: None,
            palette: RetailMenuColors::retail_default(),
            has_3d_backdrop: true,
            center_menu_4_3: true,
        }
    }

    #[test]
    fn retail_viewport_640x480_and_center_menu_roundtrip() {
        let vp43 = RetailMenuViewport::compute(1024.0, 768.0, true);
        assert_eq!(vp43.offset_x, 0.0);
        assert_eq!(vp43.view_w, 1024.0);
        assert_eq!(vp43.vx(320.0), 512.0);
        assert_eq!(vp43.vy(240.0), 384.0);

        // 1920x1080 widescreen with `[NGP] centerMenu = 1`: view_w = 1440, offset_x = 240.
        let vp169 = RetailMenuViewport::compute(1920.0, 1080.0, true);
        assert_eq!(vp169.view_w, 1440.0);
        assert_eq!(vp169.offset_x, 240.0);
        assert!(vp169.px_to_virtual(100.0, 500.0).is_none());
        let (vx, vy) = vp169.px_to_virtual(240.0 + 720.0, 540.0).unwrap();
        assert!((vx - 320.0).abs() < 0.1 && (vy - 240.0).abs() < 0.1);

        // Stretched mode (`centerMenu = 0`) uses full 1920 width.
        let vp_wide = RetailMenuViewport::compute(1920.0, 1080.0, false);
        assert_eq!(vp_wide.offset_x, 0.0);
        assert_eq!(vp_wide.view_w, 1920.0);
    }

    #[test]
    fn retail_hit_test_matches_main_menu_modal_and_osk_geometry() {
        let mut view = sample_main_menu();
        let vp = RetailMenuViewport::compute(1920.0, 1080.0, true);
        // Click outside the centered 4:3 frame returns None.
        assert_eq!(retail_menu_hit_test((1920, 1080), (50.0, 500.0), &view), RetailMenuHit::None);
        // Click on item 0 ("RALLY SCHOOL") and item 8 ("EXIT").
        let pitch = 230.0 / 9.0;
        let hit0 = retail_menu_hit_test((1920, 1080), (vp.vx(180.0), vp.vy(189.0 + 8.0)), &view);
        assert_eq!(hit0, RetailMenuHit::Item(0));
        let hit8 = retail_menu_hit_test((1920, 1080), (vp.vx(180.0), vp.vy(189.0 + 8.0 * pitch + 8.0)), &view);
        assert_eq!(hit8, RetailMenuHit::Item(8));

        // Modal dialog captures clicks and hits button 1 ("NO").
        view.modal = Some(RetailModalDialog {
            title: "EXIT".to_string(),
            body_lines: vec!["QUIT TO DESKTOP?".to_string()],
            buttons: vec!["YES".to_string(), "NO".to_string()],
            selected_btn: 0,
            hovered_btn: None,
            icon_sprite: Some(menu_sprites::ICON_WARNING),
        });
        assert_eq!(
            retail_menu_hit_test((1920, 1080), (vp.vx(180.0), vp.vy(189.0 + 8.0 * pitch + 8.0)), &view),
            RetailMenuHit::None,
            "modal must block background item clicks"
        );
        assert_eq!(
            retail_menu_hit_test((1920, 1080), (vp.vx(110.0), vp.vy(192.0 + 20.0 + 6.0)), &view),
            RetailMenuHit::ModalButton(1)
        );

        // On-screen keyboard captures clicks and hits key 0 ('A') and key 42 ('OK').
        view.osk = Some(RetailOnScreenKeyboard {
            title: "ENTER NAME".to_string(),
            input_text: "RBR".to_string(),
            max_len: 16,
            selected_key: 0,
            hovered_key: None,
        });
        assert_eq!(
            retail_menu_hit_test((1920, 1080), (vp.vx(80.0), vp.vy(160.0)), &view),
            RetailMenuHit::OskKey(0)
        );
        // Key 42 = row 4, col 6 -> x = 65 + 6*57 = 407, y = 148 + 4*37 = 296.
        assert_eq!(
            retail_menu_hit_test((1920, 1080), (vp.vx(420.0), vp.vy(310.0)), &view),
            RetailMenuHit::OskKey(42)
        );
    }

    #[test]
    fn retail_frontend_emits_mode6_logo_icons_screenshot_and_cursor_quads() {
        use crate::hud::{HudBatch, HudVertex};
        use crate::hud_generic::GenericHudAtlas;
        use std::path::PathBuf;

        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let atlas = if root.join("Generic/PC_Generic_1280.bnk").is_file() {
            GenericHudAtlas::load(Some(&root))
        } else {
            GenericHudAtlas::empty()
        };

        // 1. Main Menu renders cleanly with RBR logo & crimson selection cursor.
        let main_view = sample_main_menu();
        let mut verts: Vec<HudVertex> = Vec::new();
        let mut inds: Vec<u32> = Vec::new();
        {
            let mut b = HudBatch::new_for_test_with_generic(
                1920.0,
                1080.0,
                &mut verts,
                &mut inds,
                atlas.available.then_some(&atlas),
            );
            draw_retail_frontend(&mut b, &main_view, 0.35, 1920.0, 1080.0);
        }
        assert!(!verts.is_empty() && !inds.is_empty());
        if atlas.available {
            let mode6 = verts.iter().filter(|v| (v.params[0] - 6.0).abs() < 0.01).count() / 4;
            assert!(mode6 >= 20, "expected >= 20 PC_Generic mode-6 quads on Main Menu, got {mode6}");
        }

        // 2. Stage Select renders classic stage screenshot `0x52c` + modal cleanly.
        let mut stage_view = sample_main_menu();
        stage_view.layout_kind = RetailPageLayoutKind::StageSelect;
        stage_view.page_icon = Some(menu_sprites::ICON_MAP3D);
        stage_view.right_panel = Some(RetailRightPanel::StagePreview {
            title: "COTE D'ARBROZ".to_string(),
            icon_sprite: Some(menu_sprites::ICON_MAP3D),
            screenshot_sprite: menu_sprites::stage_screenshot_sprite_for_track_id(41),
            map_preview: None,
            stats: vec![MenuDetailLine {
                left: "SURFACE".to_string(),
                right: "TARMAC".to_string(),
                tone: MenuTone::Accent,
            }],
            description: Some("FAST ALPINE TARMAC".to_string()),
        });
        verts.clear();
        inds.clear();
        {
            let mut b = HudBatch::new_for_test_with_generic(
                1280.0,
                720.0,
                &mut verts,
                &mut inds,
                atlas.available.then_some(&atlas),
            );
            draw_retail_frontend(&mut b, &stage_view, 0.35, 1280.0, 720.0);
        }
        assert!(!verts.is_empty());
        if atlas.available {
            let shot = atlas.sprite(0x52c).expect("track 41 screenshot sprite 0x52c");
            let has_shot = verts.iter().any(|v| {
                (v.params[0] - 6.0).abs() < 0.01
                    && (v.uv[0] - shot.uv0[0]).abs() < 1e-4
                    && (v.uv[1] - shot.uv0[1]).abs() < 1e-4
            });
            assert!(has_shot, "Stage Select must emit track 41 classic screenshot sprite 0x52c");
        }
    }
}
